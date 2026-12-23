/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Camera HAL configuration file manager
 */

#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

#include <libcamera/base/class.h>

/* How the colours of the raw frames relate to those of the world, in one light */
struct CameraColourData {
	/* Light source, numbered as in EXIF */
	uint8_t illuminant;
	/* From XYZ to the sensor, by rows */
	std::array<float, 9> transform;
	/* From the sensor after white balance to XYZ in D50, by rows */
	std::array<float, 9> forward;
};

struct CameraConfigData {
	int facing = -1;
	int rotation = -1;
	/* LED class device of the torch, empty when there is none */
	std::string flash;
	/* Focal length in millimetres and f-number, zero when not known */
	float focalLength = 0.0f;
	float aperture = 0.0f;
	/*
	 * What applications need to process raw frames: the level of black,
	 * the colours in one light or two, and the noise: the variance of a
	 * signal x (white is 1.0) at a gain g is n[0] g x + n[1] g^2 + n[2].
	 */
	int blackLevel = 0;
	std::vector<CameraColourData> colours;
	std::array<double, 3> noise = {};
};

class CameraHalConfig final : public libcamera::Extensible
{
	LIBCAMERA_DECLARE_PRIVATE()

public:
	CameraHalConfig();

	bool exists() const { return exists_; }
	bool isValid() const { return valid_; }

	const CameraConfigData *cameraConfigData(const std::string &cameraId) const;

private:
	bool exists_;
	bool valid_;
	std::map<std::string, CameraConfigData> cameras_;

	int parseConfigurationFile();
};
