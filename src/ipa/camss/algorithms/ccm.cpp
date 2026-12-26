/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 colour correction
 *
 * The matrix follows the white found by the white balance, between those of the
 * lights the module was measured under when the tuning data tells how to choose
 * (colour_matrices.cpp), or else by its colour temperature. The colours are let
 * go a little when they would be noise for the most part.
 */

#include "ccm.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssCcm)

/*
 * Colour correction block: 9 coefficients, then the offsets. Channels are
 * in the hardware order G, B, R for both the inputs and the outputs.
 */
/* Share of the matrix of each new frame, once the first ones are past */
static constexpr double kSpeed = 0.1;
static constexpr unsigned int kStartFrames = 10;

int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	int ret = matrices_.init(tuningData);
	if (ret)
		return ret;

	return ccmAlgo_.init(tuningData, context.ctrlMap);
}

int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	lastCt_ = context.activeState.awb.automatic.colourTemperature;
	held_ = false;
	video_ = false;
	written_.reset();
	return ccmAlgo_.configure(context.activeState.ccm, lastCt_);
}

void Ccm::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	auto &state = context.activeState.ccm;

	video_ = controls.get(controls::draft::VideoCapture).value_or(video_);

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
	Words words = {};

	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++) {
			long v = std::lround(ccm[hw[i]][hw[j]] * 128.0);
			v = std::clamp<long>(v, -2048, 2047);
			words[i * 3 + j] = static_cast<uint32_t>(v) & 0xfff;
		}

	if (words == written_)
		return;

	params->write(context.hw->ccm, words);
	written_ = words;
}

/* The matrix for the white of the frame, reached a step at a time */
void Ccm::follow(IPAContext &context, const uint32_t frame,
		 IPAFrameContext &frameContext) const
{
	const RGB<double> &gains = frameContext.awb.gains;
	auto &state = context.activeState.ccm.automatic;

	frameContext.ccm = state;
	if (std::min({ gains.r(), gains.g(), gains.b() }) <= 0.0)
		return;

	const double analogue = frameContext.agc.autoGainEnabled
				? context.activeState.agc.automatic.gain
				: frameContext.agc.gain;
	/* Awb, which comes before, has set the digital gain by now */
	const double colourless = matrices_.desaturation(
		video_, analogue, std::max(frameContext.digitalGain, 1.0),
		context.activeState.lux);
	const ColourMatrices::Values target = ColourMatrices::desaturate(
		matrices_.matrix(gains.g() / gains.r(), gains.g() / gains.b()), colourless);

	/* A picture with the light has colours of its own, for the one frame */
	const double speed = frameContext.flash.level || frame < kStartFrames ? 1.0 : kSpeed;
	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++)
			frameContext.ccm.ccm[i][j] +=
				(target[i][j] - frameContext.ccm.ccm[i][j]) * speed;

	if (!frameContext.flash.level)
		state = frameContext.ccm;
}

void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, Vfe46Params *params)
{
	if (!frameContext.awb.autoEnabled) {
		setParameters(context, params, frameContext);
		return;
	}

	if (matrices_.enabled()) {
		follow(context, frame, frameContext);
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
