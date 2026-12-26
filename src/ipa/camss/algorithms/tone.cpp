/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone curve
 *
 * The state of the blocks has the curve of the camera in it. What is here is
 * for the applications that bring one of their own.
 */

#include "tone.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/value_node.h"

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
 * Tuning data:
 *
 * curve: [ 0.0, 0.0, 0.18, 0.478, 1.0, 1.0 ]   # inputs and outputs
 *
 * The points of the curve in the records of the Base algorithm, for a request
 * to go back to it.
 */
int Tone::init(IPAContext &context, const ValueNode &tuningData)
{
	const std::vector<float> points =
		tuningData["curve"].get<std::vector<float>>().value_or(std::vector<float>{});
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

int Tone::configure([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	custom_ = false;
	changed_ = false;
	bank_ = 0;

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

void Tone::write(const IspHw &hw, unsigned int bank, Vfe46Params *params) const
{
	std::vector<uint32_t> table(hw.toneSteps);
	const unsigned int stride = kSteps / hw.toneSteps;
	const int full = (1 << hw.toneBits) - 1;

	for (unsigned int ram = 0; ram < 3; ram++) {
		const Curve &curve = custom_ ? curves_[kToneColours[ram]] : tuned_;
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
		   [[maybe_unused]] IPAFrameContext &frameContext,
		   Vfe46Params *params)
{
	if (frame == 0) {
		/* Bank 0 has the curve of the camera, from the Base algorithm */
		bank_ = 0;
		changed_ = false;
		if (custom_)
			write(*context.hw, bank_, params);
		params->write(context.hw->tone, 0);
		return;
	}

	if (!changed_)
		return;

	bank_ ^= 1;
	write(*context.hw, bank_, params);
	params->write(context.hw->tone, bank_ ? kToneBankAll : 0);
	changed_ = false;
}

REGISTER_IPA_ALGORITHM(Tone, "Tone")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
