/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS VFE 4.6 IPA context
 */

#pragma once

#include <optional>
#include <string>

#include <libcamera/base/utils.h>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>

#include <libipa/agc.h>
#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/ccm.h>
#include <libipa/fc_queue.h>

namespace libcamera {

namespace ipa::camss {

struct IPASessionConfiguration {
	agc::Session agc;

	struct {
		Size outputSize;
		Rectangle analogCrop;
	} sensor;

	/* Sensor mode the block state is chosen for, "WxH" */
	std::string mode;

	/* Bayer grid statistics layout, set by the Base algorithm */
	struct {
		unsigned int hNum;
		unsigned int vNum;
	} bg;

	/* Size of the processed output and the sensor area it covers */
	Size outputSize;
	Rectangle inputCrop;

	bool lens;
};

struct IPAActiveState {
	agc::ActiveState agc;
	awb::ActiveState awb;
	ccm::ActiveState ccm;

	struct {
		unsigned int ct;
		bool valid;
		unsigned int bank;
	} lsc;

	struct {
		unsigned int bank;
	} gamma;

	struct {
		bool autoEnabled;
		int32_t position;
		int32_t manualPosition;
	} af;

	/*
	 * The digital gain automatic exposure last got to, so that locking it
	 * keeps the picture as it was, and whether manual exposure means that.
	 */
	struct {
		double digital = 1.0;
		bool locked = true;
	} agcHold;
};

struct IPAFrameContext : public FrameContext {
	agc::FrameContext agc;

	/* What the frame was captured with */
	struct {
		uint32_t exposure;
		double gain;
		uint32_t frameLines;
	} sensor;

	/* Automatic exposure locked, not values of the application */
	bool locked;

	/* Gain applied after the sensor, through the white balance gains */
	double digitalGain;

	awb::FrameContext awb;
	ccm::FrameContext ccm;

	struct {
		int32_t position;
	} af;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	IPASessionConfiguration configuration;
	IPAActiveState activeState;

	FCQueue<IPAFrameContext> frameContexts;

	ControlInfoMap sensorControls;
	ControlInfoMap lensControls;
	std::unique_ptr<CameraSensorHelper> camHelper;
	ControlInfoMap::Map ctrlMap;

	/* Directory of the tuning file, for the data files it refers to */
	std::string tuningDir;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
