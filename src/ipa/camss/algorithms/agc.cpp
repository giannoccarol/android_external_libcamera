/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto exposure and gain
 *
 * Mean luminance AGC on the Bayer grid statistics, with the white balance
 * gains of the frame applied, and the green Bayer histogram for the
 * constraint modes.
 */

#include "agc.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/colours.h"
#include "libipa/histogram.h"

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssAgc)

/* Histogram bins handed to the AGC (the hardware has 4096) */
static constexpr unsigned int kHistBins = 256;

/*
 * Auto exposure has converged by this frame of a session: don't remember the
 * values of a camera closed before that
 */
static constexpr uint32_t kRememberFromFrame = 20;

/* Starting point of a camera that hasn't run yet: dim indoor light */
static constexpr utils::Duration kDefaultStartExposure = std::chrono::milliseconds(66);

/* Weight of the part of the picture the user chose, against the whole */
static constexpr double kWindowWeight = 0.8;

/* Frames to measure a scene with the light in, before going by what there is */
static constexpr unsigned int kMeteringFrames = 24;
/* Frames after which the scene has to be measured again */
static constexpr uint32_t kMeasureKept = 300;
/* A picture with the light: no more than this share of it above this level */
static constexpr double kBrightShare = 0.05;
static constexpr double kBrightLevel = 0.7;

/* Longest frame to start with, until a request asks for a shorter one */
static constexpr utils::Duration kStartFrameDuration = std::chrono::microseconds(33333);

static constexpr utils::Duration fromSeconds(double seconds)
{
	return std::chrono::duration<double>(seconds);
}

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	/* flickerPeriod: microseconds, 8333 for 60 Hz mains, 10000 for 50 Hz */
	flickerPeriod_ = std::chrono::microseconds(
		tuningData["flickerPeriod"].get<uint32_t>().value_or(0));

	context.ctrlMap[&controls::draft::AeWindows] =
		ControlInfo(Rectangle{}, Rectangle(65535, 65535, 65535, 65535), Rectangle{});

	int ret = initFlash(context, tuningData["flash"]);
	if (ret)
		return ret;

	ret = metering_.init(tuningData["metering"]);
	if (ret)
		return ret;

	const auto target = tuningData["relativeLuminanceTarget"].get<Pwl>();
	yTarget_ = target && !target->empty() ? target->eval(target->domain().start) : 0.16;

	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

int Agc::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	int ret = agc_.configure(context.configuration.agc, context.activeState.agc, {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
	if (ret)
		return ret;

	seed(context.configuration.agc, context.activeState.agc,
	     kStartFrameDuration);

	window_ = {};
	crop_ = {};

	context.activeState.flash.ratio = flash_.ratio;
	precapture_ = {};
	ambient_.clear();
	pictureExposure_.reset();

	return 0;
}

/*
 * Start from where auto exposure last was, instead of the lowest gain and the
 * sensor's default exposure, which leave the first second of the picture
 * nearly black. The total is split again for the limits of this mode and for
 * frames of at most frameDuration.
 */
void Agc::seed(const agc::Session &session, agc::ActiveState &state,
	       utils::Duration frameDuration) const
{
	if (!session.autoAllowed)
		return;

	utils::Duration total = lastExposure_ ? lastExposure_ : kDefaultStartExposure;

	/*
	 * Leave room within the frame. The mode may be capable of shorter
	 * frames than are asked for: the frame is lengthened to suit.
	 */
	utils::Duration maxTime =
		std::max(frameDuration, session.minFrameDuration) * 0.9;
	utils::Duration time = std::clamp(total, session.minExposureTime,
					  std::max(maxTime, session.minExposureTime));

	uint32_t lines = std::max<uint32_t>(1, time / session.lineDuration);
	time = lines * session.lineDuration;

	double gain = std::clamp(total / time, session.minAnalogueGain,
				 session.maxAnalogueGain);

	state.automatic.exposure = lines;
	state.automatic.gain = gain;
	state.automatic.digitalGain = std::max(1.0, total / (time * gain));
}

/*
 * Lamps on the mains flicker at twice its frequency. An exposure time that
 * is not a whole number of flicker periods catches a different share of the
 * flicker in every frame, and as the frame rate is never exactly a divisor
 * of the flicker frequency the picture pulses at the beat frequency. Round
 * the exposure time down to whole periods and make up the difference with
 * gain, analogue first. Exposures shorter than one period (bright daylight)
 * are left alone.
 */
void Agc::avoidFlicker(const agc::Session &session, agc::ActiveState &state) const
{
	if (!flickerPeriod_ || !state.automatic.exposure)
		return;

	const utils::Duration time = state.automatic.exposure * session.lineDuration;
	if (time < flickerPeriod_)
		return;

	/* A limit of whole periods comes here less than a line short of them */
	const unsigned int periods = static_cast<unsigned int>(
		(time + session.lineDuration) / flickerPeriod_);
	const uint32_t lines = std::max<uint32_t>(1, std::lround(
		periods * flickerPeriod_ / session.lineDuration));
	if (lines >= state.automatic.exposure)
		return;

	double gain = state.automatic.gain * state.automatic.exposure / lines;
	double digital = state.automatic.digitalGain;
	if (gain > session.maxAnalogueGain) {
		digital *= gain / session.maxAnalogueGain;
		gain = session.maxAnalogueGain;
	}

	state.automatic.exposure = lines;
	state.automatic.gain = gain;
	state.automatic.digitalGain = digital;
}

void Agc::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	/* A start asking for a high frame rate needs a shorter exposure */
	const auto &limits = controls.get(controls::FrameDurationLimits);
	if (frame == 0 && limits) {
		const utils::Duration longest =
			std::chrono::microseconds((*limits).back());
		if (longest > utils::Duration(0) && longest < kStartFrameDuration)
			seed(context.configuration.agc, context.activeState.agc,
			     longest);
	}

	const auto &windows = controls.get(controls::draft::AeWindows);
	if (windows)
		window_ = windows->empty() ? Rectangle{} : (*windows)[0];
	const auto &crop = controls.get(controls::ScalerCrop);
	if (crop)
		crop_ = *crop;

	agc_.queueRequest(context.configuration.agc, context.activeState.agc,
			  frameContext.agc, controls);

	/* A gain set by hand goes on where that of the sensor ends */
	const double most = context.configuration.agc.maxAnalogueGain;
	frameContext.beyond = 1.0;
	if (!frameContext.agc.autoGainEnabled && frameContext.agc.gain > most) {
		frameContext.beyond = frameContext.agc.gain / most;
		frameContext.agc.gain = most;
	}

	/* Manual without values is a lock, until the application gives some */
	auto &hold = context.activeState.agcHold;
	if (frameContext.agc.autoExposureEnabled || frameContext.agc.autoGainEnabled)
		hold.locked = true;
	else if (controls.contains(controls::ExposureTime.id()) ||
		 controls.contains(controls::AnalogueGain.id()))
		hold.locked = false;
	frameContext.locked = hold.locked && !frameContext.agc.autoExposureEnabled &&
			      !frameContext.agc.autoGainEnabled;

	if (flash_.picture)
		queueFlash(context, frame, frameContext, controls);
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] Vfe46Params *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);

	if (frameContext.flash.level)
		prepareFlash(context, frame, frameContext);
}

/*
 * Tuning data:
 *
 * flash:
 *   metering: 3             level of the light to measure the scene with
 *   picture: 7              and for a picture
 *   ratio: 4.83             how many times the light of the first one it has
 *   darkFrom: 300           total exposure, in ms times gain, from which on a
 *                           picture needs the light
 *   unmeasured: 40          and that of a picture nobody measured the scene for
 *   exposureTime: 33333     the longest one of a picture with the light, in us
 */
int Agc::initFlash(IPAContext &context, const ValueNode &tuningData)
{
	if (!tuningData)
		return 0;

	using ms = std::chrono::duration<double, std::milli>;

	flash_.metering = tuningData["metering"].get<uint32_t>(0);
	flash_.picture = tuningData["picture"].get<uint32_t>(0);
	flash_.ratio = tuningData["ratio"].get<double>(0.0);
	flash_.darkFrom = ms(tuningData["darkFrom"].get<double>(0.0));
	flash_.unmeasured = ms(tuningData["unmeasured"].get<double>(0.0));
	flash_.longest = std::chrono::microseconds(
		tuningData["exposureTime"].get<uint32_t>(33333));

	if (!flash_.metering || !flash_.picture || flash_.ratio < 1.0 ||
	    !flash_.darkFrom || !flash_.unmeasured) {
		LOG(CamssAgc, Error) << "Invalid flash";
		return -EINVAL;
	}

	context.ctrlMap[&controls::draft::AeFlashMode] =
		ControlInfo(controls::draft::AeFlashModeValues);
	context.ctrlMap[&controls::draft::FlashMode] =
		ControlInfo(controls::draft::FlashModeValues);
	context.ctrlMap[&controls::draft::AePrecaptureTrigger] =
		ControlInfo(controls::draft::AePrecaptureTriggerValues);

	return 0;
}

/* The exposure automatic exposure has got to: its time by all the gains */
utils::Duration Agc::ambientExposure(const IPAContext &context) const
{
	const auto &automatic = context.activeState.agc.automatic;

	return automatic.exposure * context.configuration.agc.lineDuration *
	       automatic.gain * std::max(automatic.quantizationGain, 1.0) *
	       std::max(automatic.digitalGain, 1.0);
}

/*
 * Split a total exposure into time, which goes first, and gain. Returns what is
 * left for the digital gain.
 */
double Agc::split(const agc::Session &session, utils::Duration total,
		  utils::Duration longest, uint32_t *lines, double *gain) const
{
	longest = std::clamp(longest, session.minExposureTime, session.maxExposureTime);
	utils::Duration time = std::clamp(total, session.minExposureTime, longest);
	if (flickerPeriod_ && time >= flickerPeriod_)
		time = static_cast<unsigned int>(time / flickerPeriod_) * flickerPeriod_;

	*lines = std::max<uint32_t>(1, time / session.lineDuration);
	time = *lines * session.lineDuration;
	*gain = std::clamp(total / time, session.minAnalogueGain, session.maxAnalogueGain);

	return std::max(1.0, total / (time * *gain));
}

void Agc::queueFlash(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const ControlList &controls)
{
	auto &flash = context.activeState.flash;

	flash.mode = controls.get(controls::draft::AeFlashMode).value_or(flash.mode);
	flash.direct = controls.get(controls::draft::FlashMode).value_or(flash.direct);

	const bool light = flash.mode == controls::draft::AeFlashModeAlways ||
			   (flash.mode == controls::draft::AeFlashModeAuto && flash.dark);

	switch (controls.get(controls::draft::AePrecaptureTrigger)
			.value_or(controls::draft::AePrecaptureTriggerIdle)) {
	case controls::draft::AePrecaptureTriggerStart:
		precapture_ = { precapture_.Brief, frame, 0 };
		if (!light || !frameContext.agc.autoExposureEnabled ||
		    !frameContext.agc.autoGainEnabled)
			break;

		/*
		 * The light makes the scene brighter: a bit in the distance,
		 * by a lot from close up.
		 */
		precapture_.state = precapture_.Metering;
		pictureExposure_.reset();
		flash.lit.valid = false;
		flash.picture.clear();
		setMetering(context, std::min(ambientExposure(context) / 2,
					      flash_.unmeasured * flash_.ratio));
		break;

	case controls::draft::AePrecaptureTriggerCancel:
		precapture_ = {};
		flash.metering = 0;
		break;

	default:
		break;
	}

	const bool picture = controls.get(controls::draft::StillCapture).value_or(false);
	if ((light && picture) ||
	    (flash.mode == controls::draft::AeFlashModeOff &&
	     flash.direct == controls::draft::FlashModeSingle))
		frameContext.flash.level = flash_.picture;
}

void Agc::setMetering(IPAContext &context, utils::Duration total) const
{
	auto &flash = context.activeState.flash;

	flash.metering = flash_.metering;
	split(context.configuration.agc, total, flash_.longest,
	      &flash.exposure, &flash.gain);
}

/* The exposure of a picture with the light, unless the application gives one */
void Agc::prepareFlash(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext) const
{
	auto &agc = frameContext.agc;
	if (!(agc.autoExposureEnabled && agc.autoGainEnabled) && !frameContext.locked)
		return;

	utils::Duration total;
	if (pictureExposure_ && frame - pictureFrame_ < kMeasureKept) {
		total = *pictureExposure_;
	} else {
		/* The light there is, and that of a subject at a usual distance */
		const utils::Duration ambient = ambientExposure(context);
		total = ambient ? fromSeconds(1.0 / (1.0 / ambient.get<std::ratio<1>>() +
						     1.0 / flash_.unmeasured.get<std::ratio<1>>()))
				: flash_.unmeasured;
	}

	frameContext.flash.digital = split(context.configuration.agc, total,
					   flash_.longest, &agc.exposure, &agc.gain);

	LOG(CamssAgc, Debug) << "Picture " << frame << " with the light: "
			     << total << ", " << agc.exposure << " lines, gain "
			     << agc.gain << " x " << frameContext.flash.digital;
}

/*
 * The scene with the light on. The sensor is linear: one frame that is neither
 * clipped nor dark is enough to tell what each region gets from the light, and
 * so what a picture gets with more of it.
 */
void Agc::meterFlash(IPAContext &context, const uint32_t frame,
		     const IPAFrameContext &frameContext, const Vfe46Stats &stats)
{
	const agc::Session &session = context.configuration.agc;
	const utils::Duration total = frameContext.sensor.exposure *
				      session.lineDuration * frameContext.sensor.gain;
	const std::vector<double> lit =
		bgLuminance(context, stats, frameContext.awb.gains);
	const std::vector<double> weights =
		bgWeights(context, crop_, window_, kWindowWeight);
	const double target = std::max(context.activeState.agc.automatic.yTarget, 0.05);

	if (!total || lit.size() != weights.size())
		return;

	double mean = 0.0;
	unsigned int regions = 0, clipped = 0;
	for (size_t i = 0; i < lit.size(); i++) {
		if (!weights[i])
			continue;
		mean += lit[i] * weights[i];
		regions++;
		clipped += lit[i] > 0.9;
	}

	/* Measure again with another exposure, while there are frames left */
	if (precapture_.frames < kMeteringFrames) {
		double scale = 1.0;
		if (mean > 0.5 || clipped > regions * kBrightShare)
			scale = 0.2;
		else if (mean < target / 3)
			scale = std::min(target / std::max(mean, 1e-3), 10.0);

		uint32_t lines;
		double gain;
		split(session, total * scale, flash_.longest, &lines, &gain);
		const double change = lines * gain /
				      (frameContext.sensor.exposure * frameContext.sensor.gain);
		if (change < 0.8 || change > 1.25) {
			setMetering(context, total * scale);
			return;
		}
	}

	/* A second of exposure, with as many times the light a picture has */
	const double seconds = total.get<std::ratio<1>>();
	std::vector<double> &pictures = context.activeState.flash.picture;
	std::vector<double> bright;
	double needed = 0.0;
	pictures.clear();
	for (size_t i = 0; i < lit.size(); i++) {
		const double ambient = i < ambient_.size() ? ambient_[i] : 0.0;
		const double picture =
			ambient + std::max(lit[i] / seconds - ambient, 0.0) * flash_.ratio;
		pictures.push_back(picture);
		if (!weights[i])
			continue;

		needed += picture * weights[i];
		bright.push_back(picture);
	}

	const size_t rank = bright.size() * (1.0 - kBrightShare);
	std::nth_element(bright.begin(), bright.begin() + rank, bright.end());

	pictureExposure_ = fromSeconds(std::min(target / std::max(needed, 1e-6),
						kBrightLevel / std::max(bright[rank], 1e-6)));
	pictureFrame_ = frame;
	context.activeState.flash.metering = 0;
	/* Requests come early: tell the application with the one it asked with */
	precapture_.state = frame < precapture_.frame ? precapture_.Brief
						      : precapture_.Idle;

	LOG(CamssAgc, Debug) << "Scene measured in " << precapture_.frames
			     << " frames: " << total << " for " << mean
			     << ", a picture takes " << *pictureExposure_;
}

void Agc::processFlash(IPAContext &context, const uint32_t frame,
		       const IPAFrameContext &frameContext, const Vfe46Stats *stats,
		       ControlList &metadata)
{
	auto &flash = context.activeState.flash;
	const bool valid = stats && stats->valid(CAMSS_VFE46_STATS_BG);
	const bool getting = precapture_.state != precapture_.Idle &&
			     frame >= precapture_.frame;

	/* What there is without the light, to tell what it adds */
	if (frame > 0 && valid && !frameContext.light) {
		const double seconds = utils::Duration(
			frameContext.sensor.exposure *
			context.configuration.agc.lineDuration *
			frameContext.sensor.gain).get<std::ratio<1>>();
		if (seconds > 0.0) {
			ambient_ = bgLuminance(context, *stats, frameContext.awb.gains);
			for (double &luminance : ambient_)
				luminance /= seconds;
		}
		flash.dark = ambientExposure(context) >= flash_.darkFrom;
	}

	if (precapture_.state == precapture_.Metering) {
		if (getting)
			precapture_.frames++;

		if (valid && frameContext.light == flash_.metering) {
			meterFlash(context, frame, frameContext, *stats);
		} else if (precapture_.frames > kMeteringFrames) {
			LOG(CamssAgc, Warning) << "The light does not come on";
			precapture_.state = precapture_.Idle;
			flash.metering = 0;
		}
	} else if (getting) {
		precapture_.state = precapture_.Idle;
	}

	metadata.set(controls::draft::AeFlashState,
		     getting ? controls::draft::AeFlashStateMetering
			     : flash.dark ? controls::draft::AeFlashStateNeeded
					  : controls::draft::AeFlashStateNotNeeded);
	metadata.set(controls::draft::FlashState,
		     !frameContext.light ? controls::draft::FlashStateReady
		     : frameContext.light == frameContext.flash.level
			     ? controls::draft::FlashStateFired
			     : controls::draft::FlashStatePartial);
}

namespace {

class AgcTraits final : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const RGB<double> &means)
		: means_(means)
	{
	}

	double estimateLuminance(double gain) const override
	{
		RGB<double> m = means_ * gain;
		return std::min(rec601LuminanceFromRGB(m.min(1.0)), 1.0);
	}

private:
	RGB<double> means_;
};

/* A scene that takes this gain to get to its target */
class SceneTraits final : public AgcMeanLuminance::Traits
{
public:
	SceneTraits(double target, double gain)
		: slope_(target / gain)
	{
	}

	double estimateLuminance(double gain) const override
	{
		return slope_ * gain;
	}

private:
	double slope_;
};

} /* namespace */

/*
 * What the picture shows, which a zoom makes smaller than the frame, or mostly
 * the part of it the user is interested in.
 */
RGB<double> Agc::meter(const IPAContext &context, const Vfe46Stats &stats) const
{
	BgMeans all = bgMeans(context, stats, false, crop_);
	if (window_.isNull())
		return all.rgb;

	BgMeans window = bgMeans(context, stats, false, window_);
	if (!window.regions)
		return all.rgb;

	return window.rgb * kWindowWeight + all.rgb * (1.0 - kWindowWeight);
}

/*
 * How many times the exposure of this frame the scene takes. The picture is what
 * a zoom leaves of the frame, with more weight on the part of it that the user
 * is interested in.
 */
double Agc::sceneGain(IPAContext &context, const IPAFrameContext &frameContext,
		      const Vfe46Stats &stats) const
{
	const RGB<double> &wb = frameContext.awb.gains;
	const double part = window_.isNull() ? 0.0 : metering_.windowWeight();
	std::vector<double> levels(Metering::kBins, 0.0);

	if (!bgCovers(context, crop_) || !bhistLevels(stats, wb, 1.0 - part, levels))
		bgLevels(context, stats, wb, crop_, 1.0 - part, levels);
	if (part)
		bgLevels(context, stats, wb, window_, part, levels);

	const auto &automatic = context.activeState.agc.automatic;
	const Metering::Scene scene = Metering::measure(levels);
	const utils::Duration exposure = frameContext.sensor.exposure *
					 context.configuration.agc.lineDuration *
					 frameContext.sensor.gain;
	const double target = metering_.target(
		scene, exposure,
		std::max(automatic.digitalGain * automatic.quantizationGain, 1.0));

	context.activeState.lux = metering_.illuminance(scene, exposure);

	return target / std::max(scene.mean, 0.1);
}

void Agc::process(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, const Vfe46Stats *stats,
		  ControlList &metadata)
{
	const bool manual = !frameContext.agc.autoExposureEnabled &&
			    !frameContext.agc.autoGainEnabled;

	/*
	 * The first frame after stream-on need not follow the programmed
	 * exposure: the OV5648 returns a near-white one. Don't steer by it, nor
	 * by the frames that have an exposure or a light of their own:
	 * automatic exposure goes on from where it was.
	 */
	if (frame > 0 && !manual && !frameContext.light && !frameContext.flash.level &&
	    stats && stats->valid(CAMSS_VFE46_STATS_BG)) {
		/* The image the user sees has the white balance applied */
		RGB<double> means = meter(context, *stats);
		const RGB<double> &wb = frameContext.awb.gains;
		means = RGB<double>({ means.r() * wb.r(), means.g() * wb.g(),
				      means.b() * wb.b() });

		std::vector<uint32_t> bins(kHistBins, 0);
		std::span<const uint32_t> bh = stats->get<uint32_t>(CAMSS_VFE46_STATS_BHIST);
		if (!window_.isNull()) {
			/* The rest of the picture has no say in it */
			bins[std::clamp<int>(means.g() * kHistBins, 0, kHistBins - 1)] = 1;
		} else if (bh.size() >= kVfe46BhistBins * 4) {
			/* Gr and Gb counts, interleaved after R and B */
			for (unsigned int i = 0; i < kVfe46BhistBins; i++)
				bins[i * kHistBins / kVfe46BhistBins] +=
					bh[i * 4 + 2] + bh[i * 4 + 3];
		} else {
			bins[0] = 1;
		}
		Histogram yHist(bins);
		const AgcTraits meanTraits(means);
		const SceneTraits sceneTraits(
			yTarget_, metering_.enabled()
					  ? sceneGain(context, frameContext, *stats)
					  : 1.0);
		const AgcMeanLuminance::Traits &traits =
			metering_.enabled()
				? static_cast<const AgcMeanLuminance::Traits &>(sceneTraits)
				: meanTraits;

		/*
		 * ProcessParams holds references, some to temporaries: build
		 * it in the call so they live until it returns.
		 */
		agc_.process(context.configuration.agc, context.activeState.agc,
			     frameContext.agc, { {
				     .traits = traits,
				     .yHist = yHist,
				     .exposure = frameContext.sensor.exposure,
				     .gain = frameContext.sensor.gain,
			     } }, metadata);

		if (frameContext.agc.autoExposureEnabled && frameContext.agc.autoGainEnabled)
			avoidFlicker(context.configuration.agc, context.activeState.agc);

		const auto &state = context.activeState.agc;
		if (frameContext.agc.autoExposureEnabled && frameContext.agc.autoGainEnabled) {
			context.activeState.agcHold.digital =
				state.automatic.digitalGain *
				state.automatic.quantizationGain;
		}

		if (frame >= kRememberFromFrame && state.autoExposureEnabled &&
		    state.autoGainEnabled)
			lastExposure_ = state.automatic.exposure *
					context.configuration.agc.lineDuration *
					state.automatic.gain *
					state.automatic.quantizationGain *
					state.automatic.digitalGain;
	} else {
		agc_.process(context.configuration.agc, context.activeState.agc,
			     frameContext.agc, std::nullopt, metadata);
	}

	if (flash_.picture)
		processFlash(context, frame, frameContext, stats, metadata);

	/* What the frame was captured with, which its request may not know */
	const auto &sensor = frameContext.sensor;
	if (sensor.exposure && sensor.gain > 0.0) {
		const utils::Duration line = context.configuration.agc.lineDuration;

		metadata.set(controls::AnalogueGain, static_cast<float>(sensor.gain));
		metadata.set(controls::ExposureTime,
			     static_cast<int32_t>(std::lround(
				     utils::Duration(sensor.exposure * line).get<std::micro>())));
		if (sensor.frameLines)
			metadata.set(controls::FrameDuration,
				     static_cast<int64_t>(std::lround(
					     utils::Duration(sensor.frameLines * line)
						     .get<std::micro>())));
	}
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
