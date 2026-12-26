/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus on the VFE 4.6 Bayer focus statistics
 */

#pragma once

#include <libcamera/geometry.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context,
			  const uint32_t frame,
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
	enum class Phase {
		Idle,
		Coarse,
		Fine,
	};

	double measure(const IPAContext &context, const Vfe46Stats *stats) const;
	void startScan(IPAContext &context);
	void moveTo(IPAContext &context, int32_t pos);
	void finishScan(IPAContext &context);
	int32_t clampPos(int32_t pos) const;
	int32_t dioptresToPos(float dioptres) const;
	float posToDioptres(int32_t pos) const;
	bool setWindow(const Rectangle &window);

	/* Tuning */
	int32_t infinity_ = 0;
	int32_t macro_ = 0;
	float macroDioptres_ = 10.0f;
	int32_t coarseStep_ = 32;
	int32_t fineStep_ = 6;
	double dropRatio_ = 0.8;
	double rescanRatio_ = 0.7;
	unsigned int rescanFrames_ = 3;
	double minContrast_ = 0.15;
	double minSharpness_ = 20.0;

	/* Configuration */
	bool enabled_ = false;
	int32_t lensMin_ = 0;
	int32_t lensMax_ = 0;
	int32_t searchMin_ = 0;
	int32_t searchMax_ = 0;
	Rectangle analogCrop_;
	Size inputSize_;
	/* Regions on a side of the grid over the focus window, and their largest size */
	unsigned int grid_ = 4;
	Size maxRegion_;

	/* State */
	int mode_ = 0;
	int state_ = 0;
	Phase phase_ = Phase::Idle;
	int32_t pos_ = 0;
	int32_t bestPos_ = 0;
	/* Where the lens last came to rest, restored if a scan finds nothing */
	int32_t restPos_ = 0;
	/* Duration of the last frame, in microseconds */
	double frameDurationUs_ = 0.0;
	double best_ = 0;
	double worst_ = 0;
	int32_t fineEnd_ = 0;
	unsigned int settle_ = 0;
	double focused_ = 0;
	unsigned int dropCount_ = 0;
	bool paused_ = false;
	bool lensValid_ = false;
	/* Focus window as requested, in sensor coordinates */
	Rectangle window_;
	/* First BF region (offset and size) in VFE input pixels */
	Rectangle bfRegion_;
	bool bfPending_ = false;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
