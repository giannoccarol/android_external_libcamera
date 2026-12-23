/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto exposure and gain
 */

#pragma once

#include <libipa/agc.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Agc : public Algorithm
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
	void seed(const agc::Session &session, agc::ActiveState &state,
		  utils::Duration frameDuration) const;
	RGB<double> meter(const IPAContext &context, const Vfe46Stats &stats) const;

	AgcAlgorithm agc_;
	/*
	 * Total exposure (time times all gains) auto exposure last settled on.
	 * The algorithm lives as long as the camera is registered, so it
	 * carries over to the next time this camera is opened or configured.
	 */
	utils::Duration lastExposure_{};
	/* The part of the picture to expose for, and what a zoom leaves of it */
	Rectangle window_;
	Rectangle crop_;
	/* Mains light flicker period the exposure time is kept a multiple of */
	utils::Duration flickerPeriod_{};

	void avoidFlicker(const agc::Session &session, agc::ActiveState &state) const;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
