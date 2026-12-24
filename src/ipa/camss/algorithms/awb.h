/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto white balance
 */

#pragma once

#include <optional>
#include <vector>

#include <libipa/awb.h>
#include <libipa/fixedpoint.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Awb : public Algorithm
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
		     IPAFrameContext &frameContext,
		     const Vfe46Stats *stats,
		     ControlList &metadata) override;

private:
	/* The R/G and B/G ratios of a colour in the statistics */
	struct Ratios {
		double r;
		double b;
	};

	/* White at a colour temperature, and the limits of what may be a grey */
	struct White {
		double ct;
		Ratios curve;
		Ratios high;
		Ratios low;
	};

	struct Estimate {
		Ratios white;
		double ct;
	};

	int parseWhites(const ValueNode &tuningData);
	bool isGrey(const Ratios &colour) const;
	Estimate nearestWhite(const Ratios &colour) const;
	std::optional<Estimate> findWhite(const IPAContext &context,
					  const Vfe46Stats &stats) const;

	void lightWithFlash(const IPAActiveState &state,
			    IPAFrameContext &frameContext) const;

	std::vector<White> whites_;
	/* White under the light beside the camera (tuning) */
	std::optional<Ratios> flashWhite_;
	/* Whether the gains come from a picture, since the start */
	bool measured_ = false;

	/* WB gains are Q7 in the demosaic block (9 bits) */
	AwbAlgorithm<UQ<2, 7>> awbAlgo_;
	/* Most digital gain applied through the WB gains (tuning) */
	double maxDigitalGain_ = 1.0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
