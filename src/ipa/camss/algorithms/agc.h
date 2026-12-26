/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto exposure and gain
 */

#pragma once

#include <optional>
#include <vector>

#include <libipa/agc.h>

#include "algorithm.h"
#include "metering.h"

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
	double sceneGain(IPAContext &context, const IPAFrameContext &frameContext,
			 const Vfe46Stats &stats) const;

	int initFlash(IPAContext &context, const ValueNode &tuningData);
	void queueFlash(IPAContext &context, const uint32_t frame,
			IPAFrameContext &frameContext, const ControlList &controls);
	void prepareFlash(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext) const;
	void processFlash(IPAContext &context, const uint32_t frame,
			  const IPAFrameContext &frameContext, const Vfe46Stats *stats,
			  ControlList &metadata);
	void meterFlash(IPAContext &context, const uint32_t frame,
			const IPAFrameContext &frameContext, const Vfe46Stats &stats);
	void setMetering(IPAContext &context, utils::Duration total) const;
	utils::Duration ambientExposure(const IPAContext &context) const;
	double split(const agc::Session &session, utils::Duration total,
		     utils::Duration longest, uint32_t *lines, double *gain) const;

	AgcAlgorithm agc_;
	/* How to expose a scene (tuning), and the target of the mean without it */
	Metering metering_;
	double yTarget_ = 0.0;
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

	/* The light beside the camera (tuning). No picture level without one */
	struct {
		/* Its level to measure the scene with, and for a picture */
		uint32_t metering = 0;
		uint32_t picture = 0;
		/* How many times the light of the first the second one has */
		double ratio = 1.0;
		/*
		 * Total exposures: the one from which on a picture needs it,
		 * and that of a picture of a scene that nobody has measured
		 */
		utils::Duration darkFrom{};
		utils::Duration unmeasured{};
		/* The longest exposure time of a picture with it */
		utils::Duration longest{};
	} flash_;

	/* Getting ready for a picture, from the request that asks for it on */
	struct {
		enum { Idle, Brief, Metering } state = Idle;
		uint32_t frame = 0;
		unsigned int frames = 0;
	} precapture_;

	/* The luminance of each region without the light, for a second of exposure */
	std::vector<double> ambient_;
	/* Total exposure for a picture of the scene last measured, and when */
	std::optional<utils::Duration> pictureExposure_;
	uint32_t pictureFrame_ = 0;

	void avoidFlicker(const agc::Session &session, agc::ActiveState &state) const;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
