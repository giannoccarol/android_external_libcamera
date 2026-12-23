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

/* Longest frame to start with, until a request asks for a shorter one */
static constexpr utils::Duration kStartFrameDuration = std::chrono::microseconds(33333);

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	/* flickerPeriod: microseconds, 8333 for 60 Hz mains, 10000 for 50 Hz */
	flickerPeriod_ = std::chrono::microseconds(
		tuningData["flickerPeriod"].get<uint32_t>().value_or(0));

	context.ctrlMap[&controls::draft::AeWindows] =
		ControlInfo(Rectangle{}, Rectangle(65535, 65535, 65535, 65535), Rectangle{});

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

	const unsigned int periods = static_cast<unsigned int>(time / flickerPeriod_);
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

	/* Manual without values is a lock, until the application gives some */
	auto &hold = context.activeState.agcHold;
	if (frameContext.agc.autoExposureEnabled || frameContext.agc.autoGainEnabled)
		hold.locked = true;
	else if (controls.contains(controls::ExposureTime.id()) ||
		 controls.contains(controls::AnalogueGain.id()))
		hold.locked = false;
	frameContext.locked = hold.locked && !frameContext.agc.autoExposureEnabled &&
			      !frameContext.agc.autoGainEnabled;
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] Vfe46Params *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);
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

void Agc::process(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, const Vfe46Stats *stats,
		  ControlList &metadata)
{
	const bool manual = !frameContext.agc.autoExposureEnabled &&
			    !frameContext.agc.autoGainEnabled;

	/*
	 * The first frame after stream-on need not follow the programmed
	 * exposure: the OV5648 returns a near-white one. Don't steer by it, nor
	 * by the frames that have an exposure of their own: automatic exposure
	 * goes on from where it was.
	 */
	if (frame > 0 && !manual && stats && stats->valid(CAMSS_VFE46_STATS_BG)) {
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
		AgcTraits traits(means);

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
