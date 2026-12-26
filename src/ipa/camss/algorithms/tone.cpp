/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone curve
 *
 * The curve of the camera (tuning), the one a scene takes, or one an
 * application brings.
 */

#include "tone.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/value_node.h"

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssTone)

/*
 * The table of each colour is a DMI RAM of 512 words on the VFE 4.6: the
 * output at 14 bits, and above it the difference from that of the next step.
 * It is of 256 words, at 12 bits, on the VFE 4.4. There are two for each
 * colour, G, B and R, and a register with a bit for each one to choose which
 * the block reads.
 */
static constexpr uint32_t kToneBankAll = 7;
static constexpr unsigned int kToneColours[] = { 1, 2, 0 };

/* The curve of the camera, as applications get to see it */
static constexpr unsigned int kPublished = 64;

/*
 * How much of the way to the curve of the scene each frame goes, after the
 * first ones, in which the exposure is on its way too: little when it is near,
 * as the measures of a scene that stands still go up and down by a few levels,
 * and the most from this far on. Less than a quarter of a level of 255 away the
 * block stays as it is.
 */
static constexpr float kSlowest = 0.03f;
static constexpr float kFastest = 0.2f;
static constexpr float kFar = 24.0f / 255;
static constexpr unsigned int kStartFrames = 10;
static constexpr float kAlike = 0.25f / 255;

/* The levels where noise shows the most */
static constexpr float kDarkest = 30.0f / 255;
static constexpr float kDark = 80.0f / 255;

/*
 * Tuning data, one of the first two, and what makes a curve of its own for each
 * scene (tone_mapping.cpp), which videos and manual exposures go without:
 *
 * curve: [ 0.0, 0.0, 0.18, 0.478, 1.0, 1.0 ]   # inputs and outputs
 * gamma: 0.45                                  # outputs are inputs to this power
 * mapping: ...
 */
int Tone::init(IPAContext &context, const ValueNode &tuningData)
{
	const auto gamma = tuningData["gamma"].get<double>();
	int ret = gamma ? setPower(*gamma) : setPoints(tuningData["curve"]);
	if (ret)
		return ret;

	ret = mapping_.init(tuningData["mapping"]);
	if (ret)
		return ret;

	std::vector<float> published;
	for (unsigned int c = 0; c < 3; c++) {
		for (unsigned int k = 0; k < kPublished; k++) {
			const float at = static_cast<float>(k) * kSteps / (kPublished - 1);
			const unsigned int step = std::min<unsigned int>(at, kSteps - 1);
			published.push_back(std::lerp(tuned_[step], tuned_[step + 1],
						      at - step));
		}
	}
	context.ctrlMap[&controls::draft::ToneCurve] =
		ControlInfo(0.0f, 1.0f, std::span<const float>(published));

	return 0;
}

/*
 * A power has no slope to start from: it goes straight to the first of 255
 * levels, as it does between the others.
 */
int Tone::setPower(double gamma)
{
	static constexpr unsigned int kLevels = 255;

	if (gamma <= 0.0 || gamma > 1.0) {
		LOG(CamssTone, Error) << "Invalid gamma";
		return -EINVAL;
	}

	for (unsigned int step = 0; step <= kSteps; step++) {
		const double at = std::min(step / 2.0, static_cast<double>(kLevels));
		const unsigned int level = std::min<unsigned int>(at, kLevels - 1);

		tuned_[step] = std::lerp(std::pow(level / static_cast<double>(kLevels), gamma),
					 std::pow((level + 1) / static_cast<double>(kLevels), gamma),
					 at - level);
	}

	return 0;
}

int Tone::setPoints(const ValueNode &tuningData)
{
	const std::vector<float> points =
		tuningData.get<std::vector<float>>().value_or(std::vector<float>{});
	const unsigned int n = points.size() / 2;
	if (n < 3 || points.size() % 2 || points[0] != 0.0f || points[2 * n - 2] != 1.0f) {
		LOG(CamssTone, Error) << "Invalid curve";
		return -EINVAL;
	}

	/* A monotone cubic through the points (Fritsch-Carlson) */
	std::vector<double> h(n - 1), d(n - 1), m(n);
	for (unsigned int i = 0; i < n - 1; i++) {
		h[i] = points[2 * i + 2] - points[2 * i];
		if (h[i] <= 0.0) {
			LOG(CamssTone, Error) << "Points out of order";
			return -EINVAL;
		}
		d[i] = (points[2 * i + 3] - points[2 * i + 1]) / h[i];
	}
	m[0] = d[0];
	m[n - 1] = d[n - 2];
	for (unsigned int i = 1; i < n - 1; i++)
		m[i] = d[i - 1] * d[i] <= 0.0
			     ? 0.0
			     : 3 * (h[i - 1] + h[i]) /
				       ((2 * h[i] + h[i - 1]) / d[i - 1] +
					(h[i] + 2 * h[i - 1]) / d[i]);

	unsigned int i = 0;
	for (unsigned int step = 0; step <= kSteps; step++) {
		const double v = static_cast<double>(step) / kSteps;
		while (i < n - 2 && v > points[2 * i + 2])
			i++;

		const double t = (v - points[2 * i]) / h[i];
		const double t2 = t * t, t3 = t2 * t;
		tuned_[step] = std::clamp((2 * t3 - 3 * t2 + 1) * points[2 * i + 1] +
						  (t3 - 2 * t2 + t) * h[i] * m[i] +
						  (3 * t2 - 2 * t3) * points[2 * i + 3] +
						  (t3 - t2) * h[i] * m[i + 1],
					  0.0, 1.0);
	}

	return 0;
}

int Tone::configure([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	custom_ = false;
	changed_ = false;
	bank_ = 0;
	scene_ = tuned_;
	measured_ = 0;
	video_ = false;
	crop_ = {};

	return 0;
}

/* The curve at each step, from its values at evenly spaced inputs */
Tone::Curve Tone::sample(std::span<const float> points)
{
	Curve curve;

	for (unsigned int step = 0; step <= kSteps; step++) {
		const float at = static_cast<float>(step) * (points.size() - 1) / kSteps;
		const size_t i = std::min<size_t>(at, points.size() - 2);
		curve[step] = std::clamp(std::lerp(points[i], points[i + 1], at - i),
					 0.0f, 1.0f);
	}

	return curve;
}

void Tone::queueRequest([[maybe_unused]] IPAContext &context,
			[[maybe_unused]] const uint32_t frame,
			[[maybe_unused]] IPAFrameContext &frameContext,
			const ControlList &controls)
{
	video_ = controls.get(controls::draft::VideoCapture).value_or(video_);
	const auto &crop = controls.get(controls::ScalerCrop);
	if (crop)
		crop_ = *crop;

	const auto &curve = controls.get(controls::draft::ToneCurve);
	if (!curve)
		return;

	const size_t points = curve->size() / 3;
	if (points < 2) {
		changed_ |= custom_;
		custom_ = false;
		return;
	}

	/* Applications send it with every request */
	for (unsigned int c = 0; c < 3; c++) {
		const Curve sampled = sample(curve->subspan(c * points, points));
		changed_ |= !custom_ || sampled != curves_[c];
		curves_[c] = sampled;
	}
	custom_ = true;
}

/* The levels of the scene are the ones of the encoding, before its curve */
void Tone::encode(double exponent)
{
	if (levels_.exponent == exponent)
		return;

	levels_.exponent = exponent;
	for (unsigned int i = 0; i <= kLights; i++)
		levels_.of[i] = std::lround(ToneMapping::encode(
			static_cast<double>(i) / kLights, exponent) * 255.0);
}

uint8_t Tone::level(double light) const
{
	return levels_.of[std::clamp<int>(light * kLights + 0.5, 0, kLights)];
}

Tone::Curve Tone::map(const std::vector<ToneMapping::Region> &regions, double gain,
		      double exponent) const
{
	const ToneMapping::Curve curve = mapping_.map(regions, gain);
	Curve steps;

	for (unsigned int step = 0; step <= kSteps; step++) {
		const double light = static_cast<double>(step) / kSteps;
		steps[step] = curve(ToneMapping::encode(light, exponent) * 255.0) / 255.0;
	}

	return steps;
}

/* A picture with the light on, from what the measures say it looks like */
std::optional<Tone::Curve> Tone::flashCurve(const IPAContext &context,
					    const IPAFrameContext &frameContext)
{
	const auto &luminance = context.activeState.flash.picture;
	const int columns = context.configuration.bg.hNum;
	const int rows = context.configuration.bg.vNum;
	if (!mapping_.enabled() || video_ || luminance.empty() ||
	    luminance.size() != static_cast<size_t>(columns) * rows)
		return std::nullopt;

	const double digital = std::max(frameContext.flash.digital, 1.0);
	const double gain = frameContext.agc.gain * digital;
	const utils::Duration time =
		frameContext.agc.exposure * context.configuration.agc.lineDuration;
	const double exposure = time.get<std::ratio<1>>() * gain *
				std::pow(2.0, -frameContext.agc.exposureValue);
	const double exponent = mapping_.exponent(frameContext.agc.gain, digital);
	encode(exponent);

	std::vector<ToneMapping::Region> regions;
	for (int row = 0; row < rows; row++) {
		for (int column = 0; column < columns; column++) {
			const uint8_t shown = level(luminance[row * columns + column] *
						    exposure);
			regions.push_back({ { shown, shown, shown },
					    ToneMapping::weight(column, row, columns, rows) });
		}
	}

	return map(regions, gain, exponent);
}

void Tone::process(IPAContext &context, const uint32_t frame,
		   IPAFrameContext &frameContext, const Vfe46Stats *stats,
		   ControlList &metadata)
{
	metadata.set(controls::draft::ShadowContrast,
		     static_cast<float>(frameContext.contrast));

	const bool automatic = frameContext.agc.autoExposureEnabled &&
			       frameContext.agc.autoGainEnabled;

	/* A picture with a light of its own says nothing of the scene without it */
	if (!mapping_.enabled() || frame == 0 || frameContext.locked ||
	    frameContext.light || frameContext.flash.level ||
	    !stats || !stats->valid(CAMSS_VFE46_STATS_BG))
		return;

	Curve wanted = tuned_;
	if (!video_ && automatic) {
		/*
		 * The scene as it shows, but for the exposure the user wants more
		 * or less of: that is for them to see.
		 */
		const double digital = std::max(frameContext.digitalGain, 1.0);
		const double exponent = mapping_.exponent(frameContext.sensor.gain, digital);
		const BgRegions scene = bgRegions(
			context, *stats,
			frameContext.awb.gains * digital *
				std::pow(2.0, -frameContext.agc.exposureValue), crop_);
		if (scene.means.empty())
			return;

		encode(exponent);
		std::vector<ToneMapping::Region> regions(scene.means.size());
		for (size_t i = 0; i < regions.size(); i++) {
			const RGB<double> shown = frameContext.ccm.ccm * scene.means[i].min(1.0);
			regions[i].rgb = { level(shown.r()), level(shown.g()), level(shown.b()) };
			regions[i].weight = ToneMapping::weight(i % scene.columns,
								i / scene.columns,
								scene.columns, scene.rows);
		}
		wanted = map(regions, frameContext.sensor.gain * digital, exponent);
	}

	float away = 0.0f;
	for (unsigned int step = 0; step <= kSteps; step++)
		away = std::max(away, std::abs(wanted[step] - scene_[step]));

	const float speed = measured_ < kStartFrames
				    ? 1.0f
				    : std::lerp(kSlowest, kFastest, std::min(away / kFar, 1.0f));
	for (unsigned int step = 0; step <= kSteps; step++)
		scene_[step] = std::lerp(scene_[step], wanted[step], speed);
	measured_++;
}

/*
 * How much steeper a curve is than the one of the camera, from the light it
 * shows as the first of these levels to that of the second.
 */
double Tone::contrast(const Curve &curve) const
{
	auto step = [&](float level) {
		return std::lower_bound(curve.begin(), std::prev(curve.end()), level) -
		       curve.begin();
	};
	const size_t from = step(kDarkest), to = step(kDark);
	const double rise = tuned_[to] - tuned_[from];

	return rise > 0.0 ? std::clamp((curve[to] - curve[from]) / rise, 0.5, 4.0) : 4.0;
}

void Tone::write(const IspHw &hw, unsigned int bank,
		 const std::array<const Curve *, 3> &curves, Vfe46Params *params) const
{
	std::vector<uint32_t> table(hw.toneSteps);
	const unsigned int stride = kSteps / hw.toneSteps;
	const int full = (1 << hw.toneBits) - 1;

	for (unsigned int ram = 0; ram < 3; ram++) {
		const Curve &curve = *curves[kToneColours[ram]];
		int value = std::lround(curve[0] * full);

		for (unsigned int step = 0; step < hw.toneSteps; step++) {
			const int next = std::lround(curve[(step + 1) * stride] * full);
			table[step] = static_cast<uint32_t>(next - value) << hw.toneBits | value;
			value = next;
		}
		params->dmi32(hw.toneRam + 2 * ram + bank, table);
	}
}

void Tone::prepare(IPAContext &context, const uint32_t frame,
		   IPAFrameContext &frameContext, Vfe46Params *params)
{
	std::array<const Curve *, 3> curves{ &curves_[0], &curves_[1], &curves_[2] };

	/* The state of the blocks has a curve of its own in both banks */
	bool changed = changed_ || frame == 0;
	if (!custom_) {
		const std::optional<Curve> flash =
			frameContext.flash.level ? flashCurve(context, frameContext)
						 : scene_;
		const Curve &curve = flash ? *flash : tuned_;

		float apart = 0.0f;
		for (unsigned int step = 0; step <= kSteps; step++)
			apart = std::max(apart, std::abs(curve[step] - written_[step]));
		if (changed || apart > kAlike) {
			written_ = curve;
			changed = true;
		}
		curves.fill(&written_);
	}
	if (changed)
		contrast_ = contrast(*curves[1]);
	frameContext.contrast = contrast_;
	if (!changed)
		return;

	bank_ = frame == 0 ? 0 : bank_ ^ 1;
	write(*context.hw, bank_, curves, params);
	params->write(context.hw->tone, bank_ ? kToneBankAll : 0);
	changed_ = false;
}

REGISTER_IPA_ALGORITHM(Tone, "Tone")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
