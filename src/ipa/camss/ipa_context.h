/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS VFE 4.6 IPA context
 */

#pragma once

#include <limits>
#include <optional>
#include <stdint.h>
#include <string>
#include <vector>

#include <libcamera/base/utils.h>

#include <libcamera/controls.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>

#include <libipa/agc.h>
#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/ccm.h>
#include <libipa/fc_queue.h>

#include "hw.h"

namespace libcamera {

namespace ipa::camss {

/* The light changed while the frame was captured: its statistics are no use */
static constexpr uint32_t kLightMixed = std::numeric_limits<uint32_t>::max();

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

	/* The light on the scene as last measured, in lux, below 0 when unknown */
	double lux = -1.0;

	/* The light beside the camera, for the pictures of a dark scene */
	struct Flash {
		/* The colour of white under a light, times its brightness */
		struct White {
			RGB<double> rgb{ { 0.0, 0.0, 0.0 } };
			bool valid = false;
		};

		/* As the application asked for last */
		int32_t mode = 0;
		int32_t direct = 0;
		/* Whether the scene is too dark for a picture without it */
		bool dark = false;

		/*
		 * Measuring the scene with the light on: its level, 0 when not
		 * at it, and the exposure to do it with.
		 */
		uint32_t metering = 0;
		uint32_t exposure = 0;
		double gain = 1.0;

		/*
		 * What the scene looks like without the light and with that of
		 * the measures, of which a picture has this many times as much.
		 */
		White ambient;
		White lit;
		double ratio = 1.0;

		/*
		 * The luminance of each region of a picture, by the last
		 * measures and for a second of exposure at a gain of 1.
		 */
		std::vector<double> picture;
	} flash;
};

struct IPAFrameContext : public FrameContext {
	agc::FrameContext agc;

	/* What the frame was captured with */
	struct {
		uint32_t exposure;
		double gain;
		uint32_t frameLines;
	} sensor;

	/* The light it was captured with */
	uint32_t light;

	/* The light its images need, 0 for none, and the digital gain with it */
	struct {
		uint32_t level;
		double digital;
	} flash;

	/* Automatic exposure locked, not values of the application */
	bool locked;

	/* What a gain set by hand asks beyond the highest of the sensor */
	double beyond;

	/* Gain applied after the sensor, through the white balance gains */
	double digitalGain;

	awb::FrameContext awb;
	ccm::FrameContext ccm;

	/* What its tone curve makes of the noise in the darks */
	double contrast = 1.0;

	struct {
		int32_t position;
	} af;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	const IspHw *hw = nullptr;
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
