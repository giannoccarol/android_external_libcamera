/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 colour correction
 */

#pragma once

#include <libipa/ccm.h>
#include <libipa/fixedpoint.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Ccm : public Algorithm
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
	void setParameters(const IPAContext &context, Vfe46Params *params,
			   const IPAFrameContext &frameContext);

	/* 12-bit signed Q7 coefficients */
	CcmAlgorithm<Q<5, 7>> ccmAlgo_;
	unsigned int lastCt_ = 0;
	/* Automatic white balance is off since an earlier request */
	bool held_ = false;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
