/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Camera static properties manager
 */

#pragma once

#include <map>
#include <memory>
#include <set>
#include <vector>

#include <libcamera/base/class.h>

#include <libcamera/camera.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>

#include "camera_hal_config.h"
#include "camera_metadata.h"

class CameraCapabilities
{
public:
	CameraCapabilities() = default;

	int initialize(std::shared_ptr<libcamera::Camera> camera,
		       int orientation, int facing,
		       const CameraConfigData &config = {});

	CameraMetadata *staticMetadata() const { return staticMetadata_.get(); }
	libcamera::PixelFormat toPixelFormat(int format) const;
	bool needConversion(int format) const;
	std::pair<libcamera::PixelFormat, libcamera::PixelFormat>
		conversionFormats(int format) const;
	unsigned int maxJpegBufferSize() const { return maxJpegBufferSize_; }

	/* The lens, with a made up one when the configuration doesn't have it */
	float focalLength() const { return config_.focalLength > 0 ? config_.focalLength : 1.0f; }
	float aperture() const { return config_.aperture > 0 ? config_.aperture : 0.0253f; }
	/* Noise of the raw frames, see CameraConfigData */
	const std::array<double, 3> &noise() const { return config_.noise; }

	/* Exposure compensation: a third of a stop for each step */
	static constexpr int kCompensationSteps = 3;
	static constexpr int kMaxCompensation = 3 * kCompensationSteps;

	/* Nodes of the lens shading map, as LensShadingMap has them */
	static constexpr unsigned int kShadingMapWidth = 17;
	static constexpr unsigned int kShadingMapHeight = 13;

	/* Colour temperature of a white balance mode, 0 for the others */
	static int32_t whiteBalanceTemperature(uint8_t mode);

	bool manualWhiteBalance() const { return manualAwb_; }

	std::unique_ptr<CameraMetadata> requestTemplateManual() const;
	std::unique_ptr<CameraMetadata> requestTemplatePreview() const;
	std::unique_ptr<CameraMetadata> requestTemplateStill() const;
	std::unique_ptr<CameraMetadata> requestTemplateVideo() const;

private:
	LIBCAMERA_DISABLE_COPY_AND_MOVE(CameraCapabilities)

	struct Camera3StreamConfiguration {
		libcamera::Size resolution;
		int androidFormat;
		int64_t minFrameDurationNsec;
		int64_t maxFrameDurationNsec;
	};

	bool validateManualSensorCapability();
	bool validateManualPostProcessingCapability();
	bool validateBurstCaptureCapability();

	std::set<camera_metadata_enum_android_request_available_capabilities>
		computeCapabilities();

	void computeHwLevel(
		const std::set<camera_metadata_enum_android_request_available_capabilities> &caps);

	std::vector<libcamera::Size>
	initializeYUVResolutions(const libcamera::PixelFormat &pixelFormat,
				 const std::vector<libcamera::Size> &resolutions);
	std::vector<libcamera::Size>
	initializeRawResolutions(const libcamera::PixelFormat &pixelFormat);
	int initializeStreamConfigurations();

	int initializeStaticMetadata();

	std::shared_ptr<libcamera::Camera> camera_;

	int facing_;
	bool hasFlash_;
	CameraConfigData config_;
	int orientation_;
	bool rawStreamAvailable_;
	bool highSpeedVideoAvailable_ = false;
	int64_t maxFrameDuration_;
	camera_metadata_enum_android_info_supported_hardware_level hwLevel_;
	std::set<camera_metadata_enum_android_request_available_capabilities> capabilities_;

	std::vector<Camera3StreamConfiguration> streamConfigurations_;
	std::map<int, libcamera::PixelFormat> formatsMap_;
	std::map<int, std::pair<libcamera::PixelFormat, libcamera::PixelFormat>> conversionMap_;
	std::unique_ptr<CameraMetadata> staticMetadata_;
	unsigned int maxJpegBufferSize_;

	std::set<int32_t> availableCharacteristicsKeys_;
	std::set<int32_t> availableRequestKeys_;
	std::set<int32_t> availableResultKeys_;

	bool afSupported_ = false;
	bool manualAwb_ = false;
	float minFocusDistance_ = 0.0f;
};
