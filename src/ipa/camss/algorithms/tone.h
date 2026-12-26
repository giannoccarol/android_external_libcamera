/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone curve
 */

#pragma once

#include <array>
#include <span>
#include <stdint.h>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Tone : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Vfe46Params *params) override;

private:
	static constexpr unsigned int kSteps = 512;
	/* One step more: the end of the last one */
	using Curve = std::array<float, kSteps + 1>;

	static Curve sample(std::span<const float> points);
	void write(const IspHw &hw, unsigned int bank, Vfe46Params *params) const;

	/* The curve of the tuning file, and those of a request: R, G, B */
	Curve tuned_{};
	std::array<Curve, 3> curves_;
	bool custom_ = false;
	bool changed_ = false;
	unsigned int bank_ = 0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
