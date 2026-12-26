/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone curve
 */

#pragma once

#include <array>
#include <optional>
#include <span>
#include <stdint.h>
#include <vector>

#include <libcamera/geometry.h>

#include "algorithm.h"
#include "tone_mapping.h"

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
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, const Vfe46Stats *stats,
		     ControlList &metadata) override;

private:
	static constexpr unsigned int kSteps = 512;
	/* One step more: the end of the last one */
	using Curve = std::array<float, kSteps + 1>;

	int setPower(double gamma);
	int setPoints(const ValueNode &tuningData);
	/* The levels light is shown as, for the exponent they were made with */
	static constexpr unsigned int kLights = 4096;
	struct Levels {
		double exponent = 0.0;
		std::array<uint8_t, kLights + 1> of;
	};

	static Curve sample(std::span<const float> points);
	void encode(double exponent);
	uint8_t level(double light) const;
	Curve map(const std::vector<ToneMapping::Region> &regions, double gain,
		  double exponent) const;
	std::optional<Curve> flashCurve(const IPAContext &context,
					const IPAFrameContext &frameContext);
	double contrast(const Curve &curve) const;
	void write(const IspHw &hw, unsigned int bank,
		   const std::array<const Curve *, 3> &curves, Vfe46Params *params) const;

	/* The curve of the tuning file, and those of a request: R, G, B */
	Curve tuned_{};
	std::array<Curve, 3> curves_;
	bool custom_ = false;
	bool changed_ = false;
	unsigned int bank_ = 0;

	/* The curve of the scene, and the one the block has */
	ToneMapping mapping_;
	Levels levels_;
	Curve scene_{};
	Curve written_{};
	double contrast_ = 1.0;
	unsigned int measured_ = 0;
	bool video_ = false;
	Rectangle crop_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
