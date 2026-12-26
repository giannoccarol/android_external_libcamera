/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto white balance
 *
 * Grey world over the Bayer grid regions that are neither dark nor clipped
 * and, when the tuning data has the colours of white of the sensor, that may
 * be grey under one of the lights they cover. The gains go to the
 * demosaic block (which uses them for its interpolation classifier) and to
 * the white balance block, as the stock camera does.
 */

#include "awb.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssAwb)

static constexpr unsigned int kDefaultLux = 500;

/* Demosaic 0x5DC block: WB gains and reciprocals, Q7, 9 bits each */
static constexpr uint32_t kDemosaicWbGain = 0x5e0;
static constexpr uint32_t kDemosaicWbInvGain = 0x5e4;
/* White balance block: G, B in the first word, R in the second, Q7 12 bits */
static constexpr uint32_t kWbGain0 = 0x63c;
static constexpr uint32_t kWbGain1 = 0x640;

/* Share of each new measure in the gains */
static constexpr double kSpeed = 0.2;
/* The picture must be grey by one part in as many to go by its greys */
static constexpr unsigned int kMinGreyShare = 50;

namespace {

class CamssAwbStats final : public AwbStats
{
public:
	CamssAwbStats(const RGB<double> &means)
		: means_(means)
	{
		double g = std::max(means.g(), 1e-6);
		rg_ = means.r() / g;
		bg_ = means.b() / g;
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;
		return deltaR * deltaR + deltaB * deltaB;
	}

	RGB<double> rgbMeans() const override
	{
		return means_;
	}

	bool valid() const override
	{
		return means_.g() > 0.0;
	}

private:
	RGB<double> means_;
	double rg_;
	double bg_;
};

uint32_t q7(double v, unsigned int bits)
{
	long q = std::lround(v * 128.0);
	return std::clamp<long>(q, 0, (1L << bits) - 1);
}

} /* namespace */

int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	maxDigitalGain_ = tuningData["maxDigitalGain"].get<double>().value_or(1.0);
	/* An application may ask for it as part of the gain, see Agc::queueRequest() */
	if (maxDigitalGain_ > 1.0)
		context.ctrlMap[&controls::DigitalGain] =
			ControlInfo(1.0f, static_cast<float>(maxDigitalGain_), 1.0f);

	int ret = parseWhites(tuningData);
	if (ret)
		return ret;

	const auto flash = tuningData["flashWhite"].get<std::vector<double>>();
	if (flash && flash->size() == 2 && (*flash)[0] > 0.0 && (*flash)[1] > 0.0)
		flashWhite_ = { (*flash)[0], (*flash)[1] };

	return awbAlgo_.init(tuningData, context.ctrlMap);
}

/*
 * Tuning data:
 *
 * whites:
 *   - ct: 2833
 *     ratios: [ 0.8047, 0.4023, 0.8359, 0.4492, 0.7539, 0.3203 ]
 *   ...
 *
 * by growing colour temperature: the R/G and B/G ratios of white, then those
 * of the limits of the greys on the side of magenta and on that of green.
 * Without the list the average of the picture is taken for grey.
 */
int Awb::parseWhites(const ValueNode &tuningData)
{
	for (const auto &node : tuningData["whites"].asList()) {
		double ct = node["ct"].get<double>(0.0);
		auto v = node["ratios"].get<std::vector<double>>();

		if (!v || v->size() != 6 || ct <= 0.0 ||
		    *std::min_element(v->begin(), v->end()) <= 0.0 ||
		    (!whites_.empty() && ct <= whites_.back().ct)) {
			LOG(CamssAwb, Error) << "Invalid white at " << ct << " K";
			return -EINVAL;
		}

		whites_.push_back({ ct, { (*v)[0], (*v)[1] }, { (*v)[2], (*v)[3] },
				    { (*v)[4], (*v)[5] } });
	}

	if (whites_.size() == 1)
		return -EINVAL;

	return 0;
}

/* Whether a colour is between the two limits */
bool Awb::isGrey(const Ratios &c) const
{
	auto side = [&c](const Ratios &a, const Ratios &b) {
		return (b.r - a.r) * (c.b - a.b) - (b.b - a.b) * (c.r - a.r);
	};

	for (unsigned int i = 1; i < whites_.size(); i++) {
		const White &a = whites_[i - 1];
		const White &b = whites_[i];
		const double s[] = {
			side(a.low, b.low), side(b.low, b.high),
			side(b.high, a.high), side(a.high, a.low),
		};

		if (std::all_of(std::begin(s), std::end(s), [](double v) { return v >= 0; }) ||
		    std::all_of(std::begin(s), std::end(s), [](double v) { return v <= 0; }))
			return true;
	}

	return false;
}

/* The point of the curve nearest to a colour, on a logarithmic scale */
Awb::Estimate Awb::nearestWhite(const Ratios &c) const
{
	const double x = std::log(c.r), y = std::log(c.b);
	double best = std::numeric_limits<double>::max();
	Estimate estimate = {};

	for (unsigned int i = 1; i < whites_.size(); i++) {
		const White &a = whites_[i - 1];
		const White &b = whites_[i];
		const double ax = std::log(a.curve.r), ay = std::log(a.curve.b);
		const double dx = std::log(b.curve.r) - ax, dy = std::log(b.curve.b) - ay;
		const double t = std::clamp(((x - ax) * dx + (y - ay) * dy) /
					    std::max(dx * dx + dy * dy, 1e-12), 0.0, 1.0);
		const double ex = x - ax - t * dx, ey = y - ay - t * dy;
		const double distance = ex * ex + ey * ey;

		if (distance < best) {
			best = distance;
			estimate.white = { std::exp(ax + t * dx), std::exp(ay + t * dy) };
			/* Even steps of reciprocal temperature are even in colour */
			estimate.ct = 1.0 / ((1.0 - t) / a.ct + t / b.ct);
		}
	}

	return estimate;
}

/*
 * The average of the regions that may be grey under some light. A coloured
 * wall or a lawn is not mistaken for a coloured light, as the average of the
 * whole picture would.
 */
std::optional<Awb::Estimate> Awb::findWhite(const IPAContext &context,
					    const Vfe46Stats &stats) const
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const size_t num = std::min<size_t>(context.configuration.bg.hNum *
					    context.configuration.bg.vNum, bg.size());
	double r = 0, g = 0, b = 0, allR = 0, allG = 0, allB = 0;
	unsigned int used = 0, greys = 0;

	for (const Vfe46BgRegion &reg : bg.first(num)) {
		if (!reg.rCount || !reg.bCount || !reg.grCount || !reg.gbCount)
			continue;

		const double rm = static_cast<double>(reg.rSum) / reg.rCount;
		const double bm = static_cast<double>(reg.bSum) / reg.bCount;
		const double gm = (static_cast<double>(reg.grSum) / reg.grCount +
				   static_cast<double>(reg.gbSum) / reg.gbCount) / 2;

		/* Clipped or too dark to tell its colour */
		if (std::max({ rm, gm, bm }) > 0.9 * kBgMaxValue ||
		    std::min({ rm, gm, bm }) < 0.002 * kBgMaxValue)
			continue;

		used++;
		allR += rm;
		allG += gm;
		allB += bm;

		if (isGrey({ rm / gm, bm / gm })) {
			greys++;
			r += rm;
			g += gm;
			b += bm;
		}
	}

	if (!used)
		return std::nullopt;

	/* Nothing grey: the light the colours are nearest to, on the average */
	if (greys * kMinGreyShare < used)
		return nearestWhite({ allR / allG, allB / allG });

	const Ratios white = { r / g, b / g };
	return Estimate{ white, nearestWhite(white).ct };
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	measured_ = false;

	return awbAlgo_.configure(context.activeState.awb);
}

void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	auto &state = context.activeState.awb;
	const auto &enable = controls.get(controls::AwbEnable);
	const auto &colourGains = controls.get(controls::ColourGains);

	/* Turned off with nothing in its place: hold what it has got to */
	if (state.autoEnabled && enable && !*enable && !colourGains &&
	    !controls.contains(controls::ColourTemperature.id()))
		state.manual = state.automatic;

	awbAlgo_.queueRequest(state, frame, frameContext.awb, controls);

	/* The falloff of the lens depends on the light the gains are for */
	if (!frameContext.awb.autoEnabled && colourGains && !whites_.empty() &&
	    (*colourGains)[0] > 0.0f && (*colourGains)[1] > 0.0f) {
		state.manual.colourTemperature =
			nearestWhite({ 1.0 / (*colourGains)[0], 1.0 / (*colourGains)[1] }).ct;
		frameContext.awb.colourTemperature = state.manual.colourTemperature;
	}
}

/*
 * White in a picture with the light: that of the scene and that of the light,
 * each for its share. The measures before the picture tell both apart.
 */
void Awb::lightWithFlash(const IPAActiveState &state,
			 IPAFrameContext &frameContext) const
{
	const auto &flash = state.flash;
	RGB<double> white({ 0.0, 0.0, 0.0 });

	if (flash.ambient.valid && flash.lit.valid)
		white = flash.ambient.rgb +
			(flash.lit.rgb - flash.ambient.rgb).max(0.0) * flash.ratio;
	else if (flashWhite_)
		white = RGB<double>({ flashWhite_->r, 1.0, flashWhite_->b });

	if (std::min({ white.r(), white.g(), white.b() }) <= 0.0)
		return;

	frameContext.awb.gains = RGB<double>({ white.g() / white.r(), 1.0,
					       white.g() / white.b() });
	if (!whites_.empty())
		frameContext.awb.colourTemperature =
			nearestWhite({ white.r() / white.g(), white.b() / white.g() }).ct;
}

void Awb::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, Vfe46Params *params)
{
	awbAlgo_.prepare(context.activeState.awb, frameContext.awb);

	if (frameContext.flash.level && frameContext.awb.autoEnabled)
		lightWithFlash(context.activeState, frameContext);

	/*
	 * A gain below one would leave the clipped highlights coloured: raise
	 * all of them. The AGC takes the change into account.
	 */
	auto &gains = frameContext.awb.gains;
	const double low = std::min({ gains.r(), gains.g(), gains.b() });
	if (low > 0.0 && low < 1.0)
		gains = gains / low;

	double r = frameContext.awb.gains.r() / frameContext.awb.gains.g();
	double b = frameContext.awb.gains.b() / frameContext.awb.gains.g();

	params->write(kDemosaicWbGain,
		      1U << 31 | q7(b, 9) << 15 | 9U << 9 | q7(r, 9));
	params->write(kDemosaicWbInvGain,
		      q7(1.0 / b, 9) << 15 | q7(1.0 / r, 9));
	/*
	 * The digital gain the AGC asks for beyond the sensor's analogue gain
	 * goes through the white balance gains, which follow the statistics
	 * the AGC measures.
	 */
	const auto &automatic = context.activeState.agc.automatic;
	double d = 1.0;
	if (frameContext.flash.level)
		d = std::clamp(frameContext.flash.digital, 1.0, maxDigitalGain_);
	else if (frameContext.agc.autoExposureEnabled && frameContext.agc.autoGainEnabled)
		d = std::clamp(automatic.digitalGain * automatic.quantizationGain,
			       1.0, maxDigitalGain_);
	else if (frameContext.locked)
		d = std::clamp(context.activeState.agcHold.digital, 1.0, maxDigitalGain_);
	else
		d = std::clamp(frameContext.beyond, 1.0, maxDigitalGain_);

	frameContext.digitalGain = d;
	d *= frameContext.awb.gains.g();

	params->write(kWbGain0, q7(b * d, 12) << 16 | q7(d, 12));
	params->write(kWbGain1, q7(r * d, 12));
}

void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const Vfe46Stats *stats,
		  ControlList &metadata)
{
	RGB<double> means({ 0.0, 0.0, 0.0 });

	/* The CPP filters noise by the total gain, and Android reports it */
	if (frameContext.digitalGain > 0.0)
		metadata.set(controls::DigitalGain,
			     static_cast<float>(frameContext.digitalGain));

	if (stats && stats->valid(CAMSS_VFE46_STATS_BG))
		means = bgMeans(context, *stats, true).rgb;

	auto &state = context.activeState.awb;
	const RGB<double> previous = state.automatic.gains;
	const double previousCt = state.automatic.colourTemperature;

	CamssAwbStats awbStats(means);
	awbAlgo_.process(state, frameContext.awb, awbStats, kDefaultLux, metadata);

	/* In the dark too, and as they may have been raised together */
	const RGB<double> &gains = frameContext.awb.gains;
	metadata.set(controls::ColourGains,
		     { static_cast<float>(gains.r() / gains.g()),
		       static_cast<float>(gains.b() / gains.g()) });

	/* The light of a picture and of the measures before it is not the scene's */
	const bool lit = frameContext.light || frameContext.flash.level;
	if (!awbStats.valid() || (whites_.empty() && !lit))
		return;

	/* In place of the grey world's result, and with gains under one too */
	state.automatic.gains = previous;
	state.automatic.colourTemperature = previousCt;

	if (whites_.empty())
		return;

	/* White as this frame has it, for a unit of exposure */
	const double exposure = frameContext.sensor.exposure * frameContext.sensor.gain;
	const double green = exposure > 0.0
				   ? bgMeans(context, *stats, false).rgb.g() / exposure
				   : 0.0;
	const auto estimate = findWhite(context, *stats);
	auto &flash = context.activeState.flash;

	if (lit) {
		if (frameContext.light != kLightMixed && !frameContext.flash.level && estimate)
			flash.lit = { RGB<double>({ estimate->white.r, 1.0,
						    estimate->white.b }) * green, true };
		return;
	}

	if (estimate) {
		const RGB<double> target({ 1.0 / estimate->white.r, 1.0,
					   1.0 / estimate->white.b });
		/* Go straight to the first one, then follow slowly */
		const double speed = measured_ ? kSpeed : 1.0;

		state.automatic.gains = target * speed + previous * (1.0 - speed);
		state.automatic.colourTemperature =
			1.0 / (speed / estimate->ct + (1.0 - speed) / previousCt);
		measured_ = true;
	}

	const RGB<double> &now = state.automatic.gains;
	flash.ambient = { RGB<double>({ now.g() / now.r(), 1.0, now.g() / now.b() }) * green,
			  std::min({ now.r(), now.g(), now.b() }) > 0.0 && green > 0.0 };

	LOG(CamssAwb, Debug) << "Gains " << state.automatic.gains << ", "
			     << state.automatic.colourTemperature << " K";
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
