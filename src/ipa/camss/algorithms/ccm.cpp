/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 colour correction
 *
 * The matrix follows the colour temperature found by the white balance,
 * interpolated between the calibrated illuminants.
 */

#include "ccm.h"

#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssCcm)

/*
 * Colour correction block: 9 coefficients, then the offsets. Channels are
 * in the hardware order G, B, R for both the inputs and the outputs.
 */
static constexpr unsigned int kCcmWords = 13;

int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	return ccmAlgo_.init(tuningData, context.ctrlMap);
}

int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	lastCt_ = context.activeState.awb.automatic.colourTemperature;
	held_ = false;
	return ccmAlgo_.configure(context.activeState.ccm, lastCt_);
}

void Ccm::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	auto &state = context.activeState.ccm;

	if (frameContext.awb.autoEnabled) {
		held_ = false;
		return;
	}

	/* White balance on hold: so is the matrix that goes with it */
	if (!held_)
		state.manual = state.automatic;
	held_ = true;

	ccmAlgo_.queueRequest(state, frameContext.ccm, controls);
}

void Ccm::setParameters(const IPAContext &context, Vfe46Params *params,
			const IPAFrameContext &frameContext)
{
	/* libcamera order R, G, B -> hardware order G, B, R */
	static constexpr unsigned int hw[3] = { 1, 2, 0 };
	const Matrix<float, 3, 3> &ccm = frameContext.ccm.ccm;
	uint32_t words[kCcmWords] = {};

	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++) {
			long v = std::lround(ccm[hw[i]][hw[j]] * 128.0);
			v = std::clamp<long>(v, -2048, 2047);
			words[i * 3 + j] = static_cast<uint32_t>(v) & 0xfff;
		}

	params->write(context.hw->ccm, words);
}

void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, Vfe46Params *params)
{
	if (!frameContext.awb.autoEnabled) {
		setParameters(context, params, frameContext);
		return;
	}

	unsigned int ct = frameContext.awb.colourTemperature;
	if (frame > 0 && ct < lastCt_ * 1.05 && ct > lastCt_ * 0.95) {
		frameContext.ccm.ccm = context.activeState.ccm.automatic.ccm;
		frameContext.ccm.offsets = context.activeState.ccm.automatic.offsets;
		return;
	}

	ccmAlgo_.prepare(context.activeState.ccm, frameContext.ccm, frame, ct);
	setParameters(context, params, frameContext);
	lastCt_ = ct;
}

void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const Vfe46Stats *stats,
		  ControlList &metadata)
{
	ccmAlgo_.process(frameContext.ccm, metadata);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
