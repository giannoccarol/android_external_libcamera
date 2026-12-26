/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Camera static properties manager
 */

#include "camera_capabilities.h"
#include "torch_led.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <span>
#include <stdint.h>
#include <type_traits>

#include <hardware/camera3.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/property_ids.h>

#include "libcamera/internal/formats.h"

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace {

/*
 * \var camera3Resolutions
 * \brief The list of image resolutions commonly supported by Android
 *
 * The following are defined as mandatory to be supported by the Android
 * Camera3 specification: (320x240), (640x480), (1280x720), (1920x1080).
 *
 * The following 4:3 resolutions are defined as optional, but commonly
 * supported by Android devices: (1280x960), (1600x1200).
 */
const std::vector<Size> camera3Resolutions = {
	{ 320, 240 },
	{ 640, 480 },
	{ 1280, 720 },
	{ 1280, 960 },
	{ 1600, 1200 },
	{ 1920, 1080 },
	/*
	 * Larger 4:3 and 16:9 sizes, as phone cameras list them (the OnePlus 2
	 * vendor HAL offered these): apps pick the largest size of the aspect
	 * ratio they want, and the sensor's own maximum is rarely an exact
	 * ratio once the software ISP has trimmed its borders.
	 */
	{ 2048, 1536 },
	{ 2560, 1440 },
	{ 2592, 1944 },
	{ 3264, 2448 },
	{ 3840, 2160 },
	{ 4096, 2160 },
	{ 4160, 3120 },
	{ 4992, 3744 },
	{ 5344, 3008 },
};

/*
 * \struct Camera3Format
 * \brief Data associated with an Android format identifier
 * \var libcameraFormats List of libcamera pixel formats compatible with the
 * Android format
 * \var name The human-readable representation of the Android format code
 */
struct Camera3Format {
	std::vector<PixelFormat> libcameraFormats;
	bool mandatory;
	const char *name;
};

/*
 * \var camera3FormatsMap
 * \brief Associate Android format code with ancillary data
 */
const std::map<int, const Camera3Format> camera3FormatsMap = {
	{
		HAL_PIXEL_FORMAT_BLOB, {
			{ formats::MJPEG },
			true,
			"BLOB"
		}
	}, {
		HAL_PIXEL_FORMAT_YCbCr_420_888, {
			{ formats::NV12, formats::NV21 },
			true,
			"YCbCr_420_888"
		}
	}, {
		/*
		 * \todo Translate IMPLEMENTATION_DEFINED inspecting the gralloc
		 * usage flag. For now, copy the YCbCr_420 configuration.
		 */
		HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED, {
			{ formats::NV12, formats::NV21 },
			true,
			"IMPLEMENTATION_DEFINED"
		}
	}, {
		HAL_PIXEL_FORMAT_RAW10, {
			{
				formats::SBGGR10_CSI2P,
				formats::SGBRG10_CSI2P,
				formats::SGRBG10_CSI2P,
				formats::SRGGB10_CSI2P
			},
			false,
			"RAW10"
		}
	}, {
		HAL_PIXEL_FORMAT_RAW12, {
			{
				formats::SBGGR12_CSI2P,
				formats::SGBRG12_CSI2P,
				formats::SGRBG12_CSI2P,
				formats::SRGGB12_CSI2P
			},
			false,
			"RAW12"
		}
	}, {
		HAL_PIXEL_FORMAT_RAW16, {
			{
				formats::SBGGR16,
				formats::SGBRG16,
				formats::SGRBG16,
				formats::SRGGB16
			},
			false,
			"RAW16"
		}
	},
};

/**
 * \var yuvConversions
 * \brief list of supported pixel formats for an input pixel format
 *
 * \todo This should be retrieved statically from yuv/post_processor_yuv instead
 */
const std::map<PixelFormat, const std::vector<PixelFormat>> yuvConversions = {
	{ formats::YUYV, { formats::NV12 } },
	{ formats::XRGB8888, { formats::NV12 } },
};

/*
 * Sensors send their pixels packed, which the raw post-processor spreads over
 * the 16 bits each that Android's RAW16 has.
 */
const std::map<PixelFormat, PixelFormat> rawConversions = {
	{ formats::SBGGR10_CSI2P, formats::SBGGR16 },
	{ formats::SGBRG10_CSI2P, formats::SGBRG16 },
	{ formats::SGRBG10_CSI2P, formats::SGRBG16 },
	{ formats::SRGGB10_CSI2P, formats::SRGGB16 },
};

const std::map<camera_metadata_enum_android_info_supported_hardware_level, std::string>
hwLevelStrings = {
	{ ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED,  "LIMITED" },
	{ ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_FULL,     "FULL" },
	{ ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY,   "LEGACY" },
	{ ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_3,        "LEVEL_3" },
	{ ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_EXTERNAL, "EXTERNAL" },
};

enum class ControlRange {
	Min,
	Def,
	Max,
};

/**
 * \brief Set Android metadata from libcamera ControlInfo or a default value
 * \tparam T Type of the control in libcamera
 * \tparam U Type of the metadata in Android
 * \param[in] metadata Android metadata pack to add the control value to
 * \param[in] tag Android metadata tag
 * \param[in] controlsInfo libcamera ControlInfoMap from which to find the control info
 * \param[in] control libcamera ControlId to find from \a controlsInfo
 * \param[in] controlRange Whether to use the min, def, or max value from the control info
 * \param[in] defaultValue The value to set in \a metadata if \a control is not found
 *
 * Set the Android metadata entry in \a metadata with tag \a tag based on the
 * control info found for the libcamera control \a control in the libcamera
 * ControlInfoMap \a controlsInfo. If no libcamera ControlInfo is found, then
 * the Android metadata entry is set to \a defaultValue.
 *
 * This function is for scalar values.
 */
template<typename T, typename U>
U setMetadata(CameraMetadata *metadata, uint32_t tag,
	      const ControlInfoMap &controlsInfo, const Control<T> &control,
	      enum ControlRange controlRange, const U defaultValue)
{
	U value = defaultValue;

	const auto &info = controlsInfo.find(&control);
	if (info != controlsInfo.end()) {
		switch (controlRange) {
		case ControlRange::Min:
			value = static_cast<U>(info->second.min().template get<T>());
			break;
		case ControlRange::Def:
			value = static_cast<U>(info->second.def().template get<T>());
			break;
		case ControlRange::Max:
			value = static_cast<U>(info->second.max().template get<T>());
			break;
		}
	}

	metadata->addEntry(tag, value);
	return value;
}

/**
 * \brief Set Android metadata from libcamera ControlInfo or a default value
 * \tparam T Type of the control in libcamera
 * \tparam U Type of the metadata in Android
 * \param[in] metadata Android metadata pack to add the control value to
 * \param[in] tag Android metadata tag
 * \param[in] controlsInfo libcamera ControlInfoMap from which to find the control info
 * \param[in] control libcamera ControlId to find from \a controlsInfo
 * \param[in] defaultVector The value to set in \a metadata if \a control is not found
 *
 * Set the Android metadata entry in \a metadata with tag \a tag based on the
 * control info found for the libcamera control \a control in the libcamera
 * ControlInfoMap \a controlsInfo. If no libcamera ControlInfo is found, then
 * the Android metadata entry is set to \a defaultVector.
 *
 * This function is for vector values.
 */
template<typename T, typename U>
std::vector<U> setMetadata(CameraMetadata *metadata, uint32_t tag,
			   const ControlInfoMap &controlsInfo,
			   const Control<T> &control,
			   const std::vector<U> &defaultVector)
{
	const auto &info = controlsInfo.find(&control);
	if (info == controlsInfo.end()) {
		metadata->addEntry(tag, defaultVector);
		return defaultVector;
	}

	std::vector<U> values(info->second.values().size());
	for (const auto &value : info->second.values())
		values.push_back(static_cast<U>(value.template get<T>()));
	metadata->addEntry(tag, values);

	return values;
}

/* A matrix as Android has them, in rational numbers */
std::vector<camera_metadata_rational_t> rationals(std::span<const float> matrix)
{
	constexpr int32_t denominator = 10000;
	std::vector<camera_metadata_rational_t> values;

	for (float v : matrix)
		values.push_back({ static_cast<int32_t>(std::lround(v * denominator)),
				   denominator });

	return values;
}

/* The lights of the white balance modes */
const std::map<uint8_t, int32_t> whiteBalanceModes = {
	{ ANDROID_CONTROL_AWB_MODE_INCANDESCENT, 2850 },
	{ ANDROID_CONTROL_AWB_MODE_WARM_FLUORESCENT, 3000 },
	{ ANDROID_CONTROL_AWB_MODE_FLUORESCENT, 4000 },
	{ ANDROID_CONTROL_AWB_MODE_DAYLIGHT, 5500 },
	{ ANDROID_CONTROL_AWB_MODE_CLOUDY_DAYLIGHT, 6500 },
	{ ANDROID_CONTROL_AWB_MODE_SHADE, 7500 },
	{ ANDROID_CONTROL_AWB_MODE_TWILIGHT, 10000 },
};

} /* namespace */

int32_t CameraCapabilities::whiteBalanceTemperature(uint8_t mode)
{
	auto it = whiteBalanceModes.find(mode);
	return it == whiteBalanceModes.end() ? 0 : it->second;
}

bool CameraCapabilities::validateManualSensorCapability()
{
	const char *noMode = "Manual sensor capability unavailable: ";

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AE_AVAILABLE_MODES,
						     ANDROID_CONTROL_AE_MODE_OFF)) {
		LOG(HAL, Info) << noMode << "missing AE mode off";
		return false;
	}

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AE_LOCK_AVAILABLE,
						     ANDROID_CONTROL_AE_LOCK_AVAILABLE_TRUE)) {
		LOG(HAL, Info) << noMode << "missing AE lock";
		return false;
	}

	/*
	 * \todo Return true here after we satisfy all the requirements:
	 * https://developer.android.com/reference/android/hardware/camera2/CameraMetadata#REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR
	 * Manual frame duration control
	 *     android.sensor.frameDuration
	 *     android.sensor.info.maxFrameDuration
	 * Manual exposure control
	 *     android.sensor.exposureTime
	 *     android.sensor.info.exposureTimeRange
	 * Manual sensitivity control
	 *     android.sensor.sensitivity
	 *     android.sensor.info.sensitivityRange
	 * Manual lens control (if the lens is adjustable)
	 *     android.lens.*
	 * Manual flash control (if a flash unit is present)
	 *     android.flash.*
	 * Manual black level locking
	 *     android.blackLevel.lock
	 * Auto exposure lock
	 *     android.control.aeLock
	 *
	 * Exposure time, sensitivity and frame duration come from the camera's
	 * own controls and the lock holds the last auto values. There is no
	 * black level lock and the camera has no adjustable lens or flash
	 * power.
	 */
	return true;
}

bool CameraCapabilities::validateManualPostProcessingCapability()
{
	const char *noMode = "Manual post processing capability unavailable: ";

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AWB_AVAILABLE_MODES,
						     ANDROID_CONTROL_AWB_MODE_OFF)) {
		LOG(HAL, Info) << noMode << "missing AWB mode off";
		return false;
	}

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AWB_LOCK_AVAILABLE,
						     ANDROID_CONTROL_AWB_LOCK_AVAILABLE_TRUE)) {
		LOG(HAL, Info) << noMode << "missing AWB lock";
		return false;
	}

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_TONEMAP_AVAILABLE_TONE_MAP_MODES,
						     ANDROID_TONEMAP_MODE_CONTRAST_CURVE)) {
		LOG(HAL, Info) << noMode << "missing tone curve";
		return false;
	}

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_SHADING_AVAILABLE_MODES,
						     ANDROID_SHADING_MODE_OFF) ||
	    !staticMetadata_->entryContains<uint8_t>(ANDROID_STATISTICS_INFO_AVAILABLE_LENS_SHADING_MAP_MODES,
						     ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_ON)) {
		LOG(HAL, Info) << noMode << "missing lens shading map";
		return false;
	}

	/*
	 * The gains and the matrix of the colour correction come with the
	 * white balance, and there is no correction of the aberrations. See
	 * https://developer.android.com/reference/android/hardware/camera2/CameraMetadata#REQUEST_AVAILABLE_CAPABILITIES_MANUAL_POST_PROCESSING
	 */
	return true;
}

bool CameraCapabilities::validateBurstCaptureCapability()
{
	camera_metadata_ro_entry_t entry;
	bool found;

	const char *noMode = "Burst capture capability unavailable: ";

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AE_LOCK_AVAILABLE,
						     ANDROID_CONTROL_AE_LOCK_AVAILABLE_TRUE)) {
		LOG(HAL, Info) << noMode << "missing AE lock";
		return false;
	}

	if (!staticMetadata_->entryContains<uint8_t>(ANDROID_CONTROL_AWB_LOCK_AVAILABLE,
						     ANDROID_CONTROL_AWB_LOCK_AVAILABLE_TRUE)) {
		LOG(HAL, Info) << noMode << "missing AWB lock";
		return false;
	}

	found = staticMetadata_->getEntry(ANDROID_SYNC_MAX_LATENCY, &entry);
	if (!found || *entry.data.i32 < 0 || 4 < *entry.data.i32) {
		LOG(HAL, Info)
			<< noMode << "max sync latency is "
			<< (found ? std::to_string(*entry.data.i32) : "not present");
		return false;
	}

	/*
	 * \todo return true here after we satisfy all the requirements
	 * https://developer.android.com/reference/android/hardware/camera2/CameraMetadata#REQUEST_AVAILABLE_CAPABILITIES_BURST_CAPTURE
	 */
	return false;
}

std::set<camera_metadata_enum_android_request_available_capabilities>
CameraCapabilities::computeCapabilities()
{
	std::set<camera_metadata_enum_android_request_available_capabilities>
		capabilities;

	capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_BACKWARD_COMPATIBLE);

	if (validateManualSensorCapability()) {
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR);
		/* The requirements for READ_SENSOR_SETTINGS are a subset of MANUAL_SENSOR */
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_READ_SENSOR_SETTINGS);
	}

	if (validateManualPostProcessingCapability())
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_MANUAL_POST_PROCESSING);

	if (validateBurstCaptureCapability())
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_BURST_CAPTURE);

	if (rawStreamAvailable_)
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_RAW);

	if (highSpeedVideoAvailable_)
		capabilities.insert(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_CONSTRAINED_HIGH_SPEED_VIDEO);

	return capabilities;
}

void CameraCapabilities::computeHwLevel(
	const std::set<camera_metadata_enum_android_request_available_capabilities> &caps)
{
	const char *noFull = "Hardware level FULL unavailable: ";
	camera_metadata_ro_entry_t entry;
	bool found;

	camera_metadata_enum_android_info_supported_hardware_level
		hwLevel = ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_FULL;

	if (!caps.count(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR)) {
		LOG(HAL, Info) << noFull << "missing manual sensor";
		hwLevel = ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED;
	}

	if (!caps.count(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_MANUAL_POST_PROCESSING)) {
		LOG(HAL, Info) << noFull << "missing manual post processing";
		hwLevel = ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED;
	}

	if (!caps.count(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_BURST_CAPTURE)) {
		LOG(HAL, Info) << noFull << "missing burst capture";
		hwLevel = ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED;
	}

	found = staticMetadata_->getEntry(ANDROID_SYNC_MAX_LATENCY, &entry);
	if (!found || *entry.data.i32 != 0) {
		LOG(HAL, Info) << noFull << "missing or invalid max sync latency";
		hwLevel = ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED;
	}

	hwLevel_ = hwLevel;
}

int CameraCapabilities::initialize(std::shared_ptr<Camera> camera,
				   int orientation, int facing,
				   const CameraConfigData &config)
{
	camera_ = camera;
	orientation_ = orientation;
	facing_ = facing;
	config_ = config;
	hasFlash_ = !config.flash.empty();
	rawStreamAvailable_ = false;
	maxFrameDuration_ = 0;

	/* Acquire the camera and initialize available stream configurations. */
	int ret = camera_->acquire();
	if (ret) {
		LOG(HAL, Error) << "Failed to temporarily acquire the camera";
		return ret;
	}

	ret = initializeStreamConfigurations();
	if (ret) {
		camera_->release();
		return ret;
	}

	ret = initializeStaticMetadata();
	camera_->release();
	return ret;
}

std::vector<Size>
CameraCapabilities::initializeYUVResolutions(const PixelFormat &pixelFormat,
					     const std::vector<Size> &resolutions)
{
	std::vector<Size> supportedResolutions;
	std::unique_ptr<CameraConfiguration> cameraConfig =
		camera_->generateConfiguration({ StreamRole::Viewfinder });
	if (!cameraConfig) {
		LOG(HAL, Error) << "Failed to get supported YUV resolutions";
		return supportedResolutions;
	}

	StreamConfiguration &cfg = cameraConfig->at(0);

	for (const Size &res : resolutions) {
		cfg.pixelFormat = pixelFormat;
		cfg.size = res;

		CameraConfiguration::Status status = cameraConfig->validate();
		if (status != CameraConfiguration::Valid) {
			LOG(HAL, Debug) << cfg.toString() << " not supported";
			continue;
		}

		LOG(HAL, Debug) << cfg.toString() << " supported";

		supportedResolutions.push_back(res);
	}

	return supportedResolutions;
}

std::vector<Size>
CameraCapabilities::initializeRawResolutions(const PixelFormat &pixelFormat)
{
	std::vector<Size> supportedResolutions;
	std::unique_ptr<CameraConfiguration> cameraConfig =
		camera_->generateConfiguration({ StreamRole::Raw });
	if (!cameraConfig) {
		LOG(HAL, Error) << "Failed to get supported Raw resolutions";
		return supportedResolutions;
	}

	StreamConfiguration &cfg = cameraConfig->at(0);
	const StreamFormats &formats = cfg.formats();
	supportedResolutions = formats.sizes(pixelFormat);

	/* Android wants whole frames of the sensor */
	if (supportedResolutions.size() > 1)
		supportedResolutions = { *std::max_element(supportedResolutions.begin(),
							   supportedResolutions.end()) };

	return supportedResolutions;
}

/*
 * Initialize the format conversion map to translate from Android format
 * identifier to libcamera pixel formats and fill in the list of supported
 * stream configurations to be reported to the Android camera framework through
 * the camera static metadata.
 */
int CameraCapabilities::initializeStreamConfigurations()
{
	/*
	 * Get the maximum output resolutions
	 * \todo Get this from the camera properties once defined
	 */
	std::unique_ptr<CameraConfiguration> cameraConfig =
		camera_->generateConfiguration({ StreamRole::StillCapture });
	if (!cameraConfig) {
		LOG(HAL, Error) << "Failed to get maximum resolution";
		return -EINVAL;
	}
	StreamConfiguration &cfg = cameraConfig->at(0);

	/*
	 * Ask for the fastest sensor mode of each size: the frame duration
	 * limits the camera then reports are the shortest that size can run
	 * at, which configureStreams() gets back by passing the frame rate
	 * the session wants.
	 */
	cameraConfig->minFrameDuration = 1;

	/*
	 * \todo JPEG - Adjust the maximum available resolution by taking the
	 * JPEG encoder requirements into account (alignment and aspect ratio).
	 */
	const Size maxRes = cfg.size;
	LOG(HAL, Debug) << "Maximum supported resolution: " << maxRes;

	/*
	 * Build the list of supported image resolutions.
	 *
	 * The resolutions listed in camera3Resolution are supported, up to the
	 * camera maximum resolution.
	 *
	 * Augment the list by adding resolutions calculated from the camera
	 * maximum one.
	 */
	std::vector<Size> cameraResolutions;
	std::copy_if(camera3Resolutions.begin(), camera3Resolutions.end(),
		     std::back_inserter(cameraResolutions),
		     [&](const Size &res) {
			     return res.width <= maxRes.width &&
				    res.height <= maxRes.height;
		     });

	/*
	 * The Camera3 specification suggests adding 1/2 and 1/4 of the maximum
	 * resolution.
	 */
	for (unsigned int divider = 2;; divider <<= 1) {
		Size derivedSize{
			maxRes.width / divider,
			maxRes.height / divider,
		};

		if (derivedSize.width < 320 ||
		    derivedSize.height < 240)
			break;

		cameraResolutions.push_back(derivedSize);
	}
	cameraResolutions.push_back(maxRes);

	/* Remove duplicated entries from the list of supported resolutions. */
	std::sort(cameraResolutions.begin(), cameraResolutions.end());
	auto last = std::unique(cameraResolutions.begin(), cameraResolutions.end());
	cameraResolutions.erase(last, cameraResolutions.end());

	/*
	 * Build the list of supported camera formats.
	 *
	 * To each Android format a list of compatible libcamera formats is
	 * associated. The first libcamera format that tests successful is added
	 * to the format translation map used when configuring the streams.
	 * It is then tested against the list of supported camera resolutions to
	 * build the stream configuration map reported through the camera static
	 * metadata.
	 */
	Size maxJpegSize;
	for (const auto &format : camera3FormatsMap) {
		int androidFormat = format.first;
		const Camera3Format &camera3Format = format.second;
		const std::vector<PixelFormat> &libcameraFormats =
			camera3Format.libcameraFormats;

		LOG(HAL, Debug) << "Trying to map Android format "
				<< camera3Format.name;

		/*
		 * JPEG is always supported, either produced directly by the
		 * camera, or encoded in the HAL. Try to find MJPEG support first,
		 * but allow fallback to software encoding via conversion.
		 */
		bool formatMapped = false;
		PixelFormat mappedFormat;
		
		if (androidFormat == HAL_PIXEL_FORMAT_BLOB) {
			/* First try to find direct MJPEG support */
			for (const PixelFormat &pixelFormat : libcameraFormats) {
				if (pixelFormat == formats::MJPEG) {
					cfg.pixelFormat = pixelFormat;
					CameraConfiguration::Status status = cameraConfig->validate();
					if (status != CameraConfiguration::Invalid &&
					    cfg.pixelFormat == pixelFormat) {
						formatsMap_[androidFormat] = formats::MJPEG;
						LOG(HAL, Debug) << "Mapped Android format "
								<< camera3Format.name << " to "
								<< formats::MJPEG
								<< " (direct support)";
						formatMapped = true;
						break;
					}
				}
			}
			
			/*
			 * Then a format the JPEG encoder takes as it is, produced
			 * by the camera itself (a hardware ISP outputs NV12).
			 */
			for (const PixelFormat &pixelFormat : { formats::NV12, formats::NV21 }) {
				if (formatMapped)
					break;

				cfg.pixelFormat = pixelFormat;
				CameraConfiguration::Status status = cameraConfig->validate();
				if (status != CameraConfiguration::Invalid &&
				    cfg.pixelFormat == pixelFormat) {
					mappedFormat = pixelFormat;
					formatsMap_[androidFormat] = pixelFormat;
					formatMapped = true;
					LOG(HAL, Debug) << "Mapped Android format "
							<< camera3Format.name << " to "
							<< pixelFormat << " (JPEG encoder input)";
				}
			}

			/* If no direct MJPEG support, try conversion for JPEG-compatible formats */
			if (!formatMapped) {
				for (const auto &[inputFormat, outputFormats] : yuvConversions) {
					for (const PixelFormat &outputFormat : outputFormats) {
						/* Check if output format is supported by JPEG encoder */
						if (outputFormat == formats::NV12 || outputFormat == formats::NV21 ||
						    outputFormat == formats::RGB888 || outputFormat == formats::BGR888) {
							
							/* Check if camera can produce the input format */
							cfg.pixelFormat = inputFormat;
							CameraConfiguration::Status status = cameraConfig->validate();

							if (status != CameraConfiguration::Invalid && cfg.pixelFormat == inputFormat) {
								mappedFormat = inputFormat;
								formatsMap_[androidFormat] = inputFormat;
								conversionMap_[androidFormat] = std::make_pair(inputFormat, outputFormat);
								formatMapped = true;
								LOG(HAL, Debug) << "BLOB format: Will convert " << inputFormat
										<< " to " << outputFormat << " for JPEG encoding";
								break;
							}
						}
					}
					if (formatMapped)
						break;
				}
			}
		} else {
			/* For non-BLOB formats, use the existing logic */
			
			/*
			 * Test the libcamera formats that can produce images
			 * compatible with the format defined by Android.
			 */
			for (const PixelFormat &pixelFormat : libcameraFormats) {
				/*
				 * The stream configuration size can be adjusted.
				 * The pixel format might be converted via libyuv.
				 * Conversion check is done in another loop after
				 * testing native supported formats.
				 *
				 * \todo This could be simplified once all pipeline
				 * handlers will report the StreamFormats list of
				 * supported formats.
				 */
				cfg.pixelFormat = pixelFormat;

				CameraConfiguration::Status status = cameraConfig->validate();
				if (status != CameraConfiguration::Invalid &&
				    cfg.pixelFormat == pixelFormat) {
					mappedFormat = pixelFormat;
					break;
				}
			}

			/* Raw frames come packed from the sensor */
			if (!mappedFormat.isValid() && androidFormat == HAL_PIXEL_FORMAT_RAW16) {
				for (const auto &[packed, unpacked] : rawConversions) {
					cfg.pixelFormat = packed;

					CameraConfiguration::Status status = cameraConfig->validate();
					if (status != CameraConfiguration::Invalid &&
					    cfg.pixelFormat == packed) {
						mappedFormat = packed;
						conversionMap_[androidFormat] = { packed, unpacked };
						break;
					}
				}
			}

			if (!mappedFormat.isValid()) {
				/* If the format is not mandatory, skip it. */
				if (!camera3Format.mandatory)
					continue;
			}

			/*
			 * Test if we can map the format via a software conversion.
			 * This means that the converter can produce an "output" that is
			 * compatible with the format defined in Android.
			 */
			if (!mappedFormat.isValid()) {
				for (const PixelFormat &pixelFormat : libcameraFormats) {
					LOG(HAL, Debug) << "Trying " << pixelFormat << " using conversion";

					/* \todo move this into a separate function */
					for (const auto &[inputFormat, outputFormats] : yuvConversions) {
						/* check if the converter can produce pixelFormat */
						auto it = std::find(outputFormats.begin(), outputFormats.end(), pixelFormat);
						if (it == outputFormats.end())
							continue;

						/*
						 * The converter can produce output pixelFormat, see if we can configure
						 * the camera with the associated input pixelFormat.
						 */
						cfg.pixelFormat = inputFormat;
						CameraConfiguration::Status status = cameraConfig->validate();

						if (status != CameraConfiguration::Invalid && cfg.pixelFormat == inputFormat) {
							mappedFormat = inputFormat;
							conversionMap_[androidFormat] = std::make_pair(inputFormat, *it);
							break;
						}
					}
					
					/* We found a valid conversion format, so bail out */
					if (mappedFormat.isValid())
						break;
				}
			}
		}

		if (!formatMapped && !mappedFormat.isValid()) {
			LOG(HAL, Error)
				<< "Failed to map mandatory Android format "
				<< camera3Format.name << " ("
				<< utils::hex(androidFormat) << "): aborting";
			return -EINVAL;
		}

		/*
		 * Record the mapping and then proceed to generate the
		 * stream configurations map, by testing the image resolutions.
		 */
		if (!formatMapped) {
			formatsMap_[androidFormat] = mappedFormat;
			LOG(HAL, Debug) << "Mapped Android format "
					<< camera3Format.name << " to "
					<< mappedFormat;
		}

		std::vector<Size> resolutions;
		const PixelFormatInfo &info = PixelFormatInfo::info(mappedFormat);
		switch (info.colourEncoding) {
		case PixelFormatInfo::ColourEncodingRAW:
			if (androidFormat != HAL_PIXEL_FORMAT_RAW16)
				continue;

			resolutions = initializeRawResolutions(mappedFormat);
			rawStreamAvailable_ = !resolutions.empty();
			break;

		case PixelFormatInfo::ColourEncodingYUV:
		case PixelFormatInfo::ColourEncodingRGB:
			/*
			 * We support enumerating RGB streams here to allow
			 * mapping IMPLEMENTATION_DEFINED format to RGB.
			 */
			resolutions = initializeYUVResolutions(mappedFormat,
							       cameraResolutions);
			break;
		}

		for (const Size &res : resolutions) {
			/*
			 * Configure the Camera with the collected format and
			 * resolution to get an updated list of controls.
			 *
			 * \todo Avoid the need to configure the camera when
			 * redesigning the configuration API.
			 */
			cfg.size = res;
			int ret = camera_->configure(cameraConfig.get());
			if (ret)
				return ret;

			int64_t minFrameDuration = 1e9 / 30.0;
			int64_t maxFrameDuration = 1e9 / 1.0;

			const ControlInfoMap &controls = camera_->controls();
			const auto frameDurations = controls.find(
				&controls::FrameDurationLimits);
			if (frameDurations == controls.end()) {
				LOG(HAL, Warning)
					<< "Camera does not report frame durations";
			} else {
				minFrameDuration = frameDurations->second.min().get<int64_t>() * 1000;
				maxFrameDuration = frameDurations->second.max().get<int64_t>() * 1000;
			}

			/*
			 * Calculate FPS as CTS does and adjust the minimum
			 * frame duration accordingly: see
			 * Camera2SurfaceViewTestCase.java:getSuitableFpsRangeForDuration()
			 */
			minFrameDuration =
				1e9 / static_cast<unsigned int>(floor(1e9 / minFrameDuration + 0.05f));

			streamConfigurations_.push_back({
				res, androidFormat, minFrameDuration, maxFrameDuration,
			});

			/*
			 * If the format is HAL_PIXEL_FORMAT_YCbCr_420_888
			 * from which JPEG is produced, add an entry for
			 * the JPEG stream.
			 *
			 * \todo Wire the JPEG encoder to query the supported
			 * sizes provided a list of formats it can encode.
			 *
			 * \todo Support JPEG streams produced by the camera
			 * natively.
			 *
			 * \todo HAL_PIXEL_FORMAT_BLOB is a 'stalling' format,
			 * its duration should take into account the time
			 * required for the YUV to JPEG encoding. For now
			 * use the same frame durations as collected for
			 * the YUV/RGB streams.
			 */
			if (androidFormat == HAL_PIXEL_FORMAT_YCbCr_420_888) {
				/* The JPEG encoder runs in software: 30 fps at most */
				streamConfigurations_.push_back({
					res, HAL_PIXEL_FORMAT_BLOB,
					std::max<int64_t>(minFrameDuration, 1e9 / 30),
					maxFrameDuration,
				});
				maxJpegSize = std::max(maxJpegSize, res);
			}

			maxFrameDuration_ = std::max(maxFrameDuration_,
						     maxFrameDuration);
		}

		/*
		 * \todo Calculate the maximum JPEG buffer size by asking the
		 * encoder giving the maximum frame size required.
		 */
		maxJpegBufferSize_ = maxJpegSize.width * maxJpegSize.height * 1.5;
	}

	LOG(HAL, Debug) << "Collected stream configuration map: ";
	for (const auto &entry : streamConfigurations_)
		LOG(HAL, Debug) << "{ " << entry.resolution << " - "
				<< utils::hex(entry.androidFormat) << " }";

	return 0;
}

int CameraCapabilities::initializeStaticMetadata()
{
	staticMetadata_ = std::make_unique<CameraMetadata>(64, 1024);
	if (!staticMetadata_->isValid()) {
		LOG(HAL, Error) << "Failed to allocate static metadata";
		staticMetadata_.reset();
		return -EINVAL;
	}

	/*
	 * Generate and apply a new configuration for the Viewfinder role to
	 * collect control limits and properties from a known state.
	 */
	std::unique_ptr<CameraConfiguration> cameraConfig =
		camera_->generateConfiguration({ StreamRole::Viewfinder });
	if (!cameraConfig) {
		LOG(HAL, Error) << "Failed to generate camera configuration";
		staticMetadata_.reset();
		return -ENODEV;
	}

	int ret = camera_->configure(cameraConfig.get());
	if (ret) {
		LOG(HAL, Error) << "Failed to initialize the camera state";
		staticMetadata_.reset();
		return ret;
	}

	const ControlInfoMap &controlsInfo = camera_->controls();
	const ControlList &properties = camera_->properties();

	availableCharacteristicsKeys_ = {
		ANDROID_COLOR_CORRECTION_AVAILABLE_ABERRATION_MODES,
		ANDROID_CONTROL_AE_AVAILABLE_ANTIBANDING_MODES,
		ANDROID_CONTROL_AE_AVAILABLE_MODES,
		ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES,
		ANDROID_CONTROL_AE_COMPENSATION_RANGE,
		ANDROID_CONTROL_AE_COMPENSATION_STEP,
		ANDROID_CONTROL_AE_LOCK_AVAILABLE,
		ANDROID_CONTROL_AF_AVAILABLE_MODES,
		ANDROID_CONTROL_AVAILABLE_EFFECTS,
		ANDROID_CONTROL_AVAILABLE_MODES,
		ANDROID_CONTROL_AVAILABLE_SCENE_MODES,
		ANDROID_CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES,
		ANDROID_CONTROL_AWB_AVAILABLE_MODES,
		ANDROID_CONTROL_AWB_LOCK_AVAILABLE,
		ANDROID_CONTROL_MAX_REGIONS,
		ANDROID_CONTROL_SCENE_MODE_OVERRIDES,
		ANDROID_DISTORTION_CORRECTION_AVAILABLE_MODES,
		ANDROID_FLASH_INFO_AVAILABLE,
		ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL,
		ANDROID_JPEG_AVAILABLE_THUMBNAIL_SIZES,
		ANDROID_JPEG_MAX_SIZE,
		ANDROID_LENS_FACING,
		ANDROID_LENS_INFO_AVAILABLE_APERTURES,
		ANDROID_LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
		ANDROID_LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION,
		ANDROID_LENS_INFO_HYPERFOCAL_DISTANCE,
		ANDROID_LENS_INFO_MINIMUM_FOCUS_DISTANCE,
		ANDROID_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES,
		ANDROID_REQUEST_AVAILABLE_CAPABILITIES,
		ANDROID_REQUEST_MAX_NUM_INPUT_STREAMS,
		ANDROID_REQUEST_MAX_NUM_OUTPUT_STREAMS,
		ANDROID_REQUEST_PARTIAL_RESULT_COUNT,
		ANDROID_REQUEST_PIPELINE_MAX_DEPTH,
		ANDROID_SCALER_AVAILABLE_MAX_DIGITAL_ZOOM,
		ANDROID_SCALER_AVAILABLE_MIN_FRAME_DURATIONS,
		ANDROID_SCALER_AVAILABLE_STALL_DURATIONS,
		ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS,
		ANDROID_SCALER_CROPPING_TYPE,
		ANDROID_SENSOR_AVAILABLE_TEST_PATTERN_MODES,
		ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE,
		ANDROID_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT,
		ANDROID_SENSOR_INFO_EXPOSURE_TIME_RANGE,
		ANDROID_SENSOR_INFO_MAX_FRAME_DURATION,
		ANDROID_SENSOR_INFO_PHYSICAL_SIZE,
		ANDROID_SENSOR_INFO_PIXEL_ARRAY_SIZE,
		ANDROID_SENSOR_INFO_SENSITIVITY_RANGE,
		ANDROID_SENSOR_INFO_TIMESTAMP_SOURCE,
		ANDROID_SENSOR_ORIENTATION,
		ANDROID_STATISTICS_INFO_AVAILABLE_FACE_DETECT_MODES,
		ANDROID_STATISTICS_INFO_MAX_FACE_COUNT,
		ANDROID_SYNC_MAX_LATENCY,
	};

	availableRequestKeys_ = {
		ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
		ANDROID_CONTROL_AE_ANTIBANDING_MODE,
		ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
		ANDROID_CONTROL_AE_LOCK,
		ANDROID_CONTROL_AE_MODE,
		ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER,
		ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
		ANDROID_CONTROL_AF_MODE,
		ANDROID_CONTROL_AF_TRIGGER,
		ANDROID_CONTROL_AWB_LOCK,
		ANDROID_CONTROL_AWB_MODE,
		ANDROID_CONTROL_CAPTURE_INTENT,
		ANDROID_CONTROL_EFFECT_MODE,
		ANDROID_CONTROL_MODE,
		ANDROID_CONTROL_SCENE_MODE,
		ANDROID_CONTROL_VIDEO_STABILIZATION_MODE,
		ANDROID_DISTORTION_CORRECTION_MODE,
		ANDROID_FLASH_MODE,
		ANDROID_JPEG_ORIENTATION,
		ANDROID_JPEG_QUALITY,
		ANDROID_JPEG_THUMBNAIL_QUALITY,
		ANDROID_JPEG_THUMBNAIL_SIZE,
		ANDROID_LENS_APERTURE,
		ANDROID_LENS_FOCAL_LENGTH,
		ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
		ANDROID_NOISE_REDUCTION_MODE,
		ANDROID_SCALER_CROP_REGION,
		ANDROID_STATISTICS_FACE_DETECT_MODE
	};

	availableResultKeys_ = {
		ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
		ANDROID_CONTROL_AE_ANTIBANDING_MODE,
		ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
		ANDROID_CONTROL_AE_LOCK,
		ANDROID_CONTROL_AE_MODE,
		ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER,
		ANDROID_CONTROL_AE_STATE,
		ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
		ANDROID_CONTROL_AF_MODE,
		ANDROID_CONTROL_AF_STATE,
		ANDROID_CONTROL_AF_TRIGGER,
		ANDROID_CONTROL_AWB_LOCK,
		ANDROID_CONTROL_AWB_MODE,
		ANDROID_CONTROL_AWB_STATE,
		ANDROID_CONTROL_CAPTURE_INTENT,
		ANDROID_CONTROL_EFFECT_MODE,
		ANDROID_CONTROL_MODE,
		ANDROID_CONTROL_SCENE_MODE,
		ANDROID_CONTROL_VIDEO_STABILIZATION_MODE,
		ANDROID_DISTORTION_CORRECTION_MODE,
		ANDROID_FLASH_MODE,
		ANDROID_FLASH_STATE,
		ANDROID_JPEG_GPS_COORDINATES,
		ANDROID_JPEG_GPS_PROCESSING_METHOD,
		ANDROID_JPEG_GPS_TIMESTAMP,
		ANDROID_JPEG_ORIENTATION,
		ANDROID_JPEG_QUALITY,
		ANDROID_JPEG_SIZE,
		ANDROID_JPEG_THUMBNAIL_QUALITY,
		ANDROID_JPEG_THUMBNAIL_SIZE,
		ANDROID_LENS_APERTURE,
		ANDROID_LENS_FOCAL_LENGTH,
		ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
		ANDROID_LENS_STATE,
		ANDROID_NOISE_REDUCTION_MODE,
		ANDROID_REQUEST_PIPELINE_DEPTH,
		ANDROID_SCALER_CROP_REGION,
		ANDROID_SENSOR_EXPOSURE_TIME,
		ANDROID_SENSOR_FRAME_DURATION,
		ANDROID_SENSOR_ROLLING_SHUTTER_SKEW,
		ANDROID_SENSOR_SENSITIVITY,
		ANDROID_SENSOR_TEST_PATTERN_MODE,
		ANDROID_SENSOR_TIMESTAMP,
		ANDROID_STATISTICS_FACE_DETECT_MODE,
		ANDROID_STATISTICS_LENS_SHADING_MAP_MODE,
		ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE,
		ANDROID_STATISTICS_SCENE_FLICKER,
	};

	/* Color correction static metadata. */
	{
		std::vector<uint8_t> data;
		data.reserve(3);
		const auto &infoMap = controlsInfo.find(&controls::draft::ColorCorrectionAberrationMode);
		if (infoMap != controlsInfo.end()) {
			for (const auto &value : infoMap->second.values())
				data.push_back(value.get<int32_t>());
		} else {
			data.push_back(ANDROID_COLOR_CORRECTION_ABERRATION_MODE_OFF);
		}
		staticMetadata_->addEntry(ANDROID_COLOR_CORRECTION_AVAILABLE_ABERRATION_MODES,
					  data);
	}

	/* Control static metadata. */
	std::vector<uint8_t> aeAvailableAntiBandingModes = {
		ANDROID_CONTROL_AE_ANTIBANDING_MODE_OFF,
		ANDROID_CONTROL_AE_ANTIBANDING_MODE_50HZ,
		ANDROID_CONTROL_AE_ANTIBANDING_MODE_60HZ,
		ANDROID_CONTROL_AE_ANTIBANDING_MODE_AUTO,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_AVAILABLE_ANTIBANDING_MODES,
				  aeAvailableAntiBandingModes);

	/*
	 * Manual exposure needs the camera to switch exposure time and gain
	 * between auto and manual, and to set both and the frame duration.
	 */
	const ControlInfoMap &camControls = camera_->controls();
	const bool manualAe = camControls.count(controls::ExposureTimeMode.id()) &&
			      camControls.count(controls::AnalogueGainMode.id()) &&
			      camControls.count(controls::ExposureTime.id()) &&
			      camControls.count(controls::AnalogueGain.id()) &&
			      camControls.count(controls::FrameDurationLimits.id());

	std::vector<uint8_t> aeAvailableModes = {
		ANDROID_CONTROL_AE_MODE_ON,
	};
	if (manualAe) {
		aeAvailableModes.push_back(ANDROID_CONTROL_AE_MODE_OFF);
		availableRequestKeys_.insert(ANDROID_SENSOR_EXPOSURE_TIME);
		availableRequestKeys_.insert(ANDROID_SENSOR_FRAME_DURATION);
		availableRequestKeys_.insert(ANDROID_SENSOR_SENSITIVITY);
	}
	if (hasFlash_ && camControls.count(controls::draft::AeFlashMode.id())) {
		aeAvailableModes.push_back(ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH);
		aeAvailableModes.push_back(ANDROID_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
	}
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_AVAILABLE_MODES,
				  aeAvailableModes);

	const bool compensation = camControls.count(controls::ExposureValue.id());
	std::vector<int32_t> aeCompensationRange = {
		compensation ? -kMaxCompensation : 0,
		compensation ? kMaxCompensation : 0,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_COMPENSATION_RANGE,
				  aeCompensationRange);

	const camera_metadata_rational_t aeCompensationStep[] = {
		{ compensation ? 1 : 0, compensation ? kCompensationSteps : 1 }
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_COMPENSATION_STEP,
				  aeCompensationStep);

	std::vector<uint8_t> availableAfModes = {
		ANDROID_CONTROL_AF_MODE_OFF,
	};
	auto afModeInfo = controlsInfo.find(controls::AfMode.id());
	afSupported_ = afModeInfo != controlsInfo.end();
	if (afSupported_) {
		availableAfModes.push_back(ANDROID_CONTROL_AF_MODE_AUTO);
		availableAfModes.push_back(ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO);
		availableAfModes.push_back(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE);

		auto lensInfo = controlsInfo.find(controls::LensPosition.id());
		minFocusDistance_ = lensInfo != controlsInfo.end()
				  ? lensInfo->second.max().get<float>() : 10.0f;

		availableRequestKeys_.insert(ANDROID_CONTROL_AF_REGIONS);
		availableRequestKeys_.insert(ANDROID_LENS_FOCUS_DISTANCE);
		availableResultKeys_.insert(ANDROID_CONTROL_AF_REGIONS);
		availableResultKeys_.insert(ANDROID_LENS_FOCUS_DISTANCE);
		availableCharacteristicsKeys_.insert(ANDROID_LENS_INFO_FOCUS_DISTANCE_CALIBRATION);
	}
	staticMetadata_->addEntry(ANDROID_CONTROL_AF_AVAILABLE_MODES,
				  availableAfModes);

	std::vector<uint8_t> availableEffects = {
		ANDROID_CONTROL_EFFECT_MODE_OFF,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AVAILABLE_EFFECTS,
				  availableEffects);

	std::vector<uint8_t> availableSceneModes = {
		ANDROID_CONTROL_SCENE_MODE_DISABLED,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AVAILABLE_SCENE_MODES,
				  availableSceneModes);

	std::vector<uint8_t> availableStabilizationModes = {
		ANDROID_CONTROL_VIDEO_STABILIZATION_MODE_OFF,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_AVAILABLE_VIDEO_STABILIZATION_MODES,
				  availableStabilizationModes);

	/*
	 * White balance for lights of a known colour, and with gains and a
	 * matrix of the application, for the cameras that take both.
	 */
	manualAwb_ = camControls.count(controls::AwbEnable.id()) &&
		     camControls.count(controls::ColourTemperature.id()) &&
		     camControls.count(controls::ColourGains.id());
	std::vector<uint8_t> availableAwbModes = {
		ANDROID_CONTROL_AWB_MODE_AUTO,
	};
	if (manualAwb_) {
		availableAwbModes.push_back(ANDROID_CONTROL_AWB_MODE_OFF);
		for (const auto &[mode, temperature] : whiteBalanceModes)
			availableAwbModes.push_back(mode);
		for (int32_t key : { ANDROID_COLOR_CORRECTION_MODE,
				     ANDROID_COLOR_CORRECTION_GAINS,
				     ANDROID_COLOR_CORRECTION_TRANSFORM }) {
			availableRequestKeys_.insert(key);
			availableResultKeys_.insert(key);
		}
	}
	staticMetadata_->addEntry(ANDROID_CONTROL_AWB_AVAILABLE_MODES,
				  availableAwbModes);

	const bool aeRegions = camControls.count(controls::draft::AeWindows.id());
	std::vector<int32_t> availableMaxRegions = {
		aeRegions ? 1 : 0, 0, afSupported_ ? 1 : 0,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_MAX_REGIONS,
				  availableMaxRegions);
	if (aeRegions) {
		availableRequestKeys_.insert(ANDROID_CONTROL_AE_REGIONS);
		availableResultKeys_.insert(ANDROID_CONTROL_AE_REGIONS);
	}

	std::vector<uint8_t> sceneModesOverride = {
		ANDROID_CONTROL_AE_MODE_ON,
		ANDROID_CONTROL_AWB_MODE_AUTO,
		ANDROID_CONTROL_AF_MODE_OFF,
	};
	staticMetadata_->addEntry(ANDROID_CONTROL_SCENE_MODE_OVERRIDES,
				  sceneModesOverride);

	uint8_t aeLockAvailable = manualAe ? ANDROID_CONTROL_AE_LOCK_AVAILABLE_TRUE :
					     ANDROID_CONTROL_AE_LOCK_AVAILABLE_FALSE;
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_LOCK_AVAILABLE,
				  aeLockAvailable);

	uint8_t awbLockAvailable = manualAwb_ ? ANDROID_CONTROL_AWB_LOCK_AVAILABLE_TRUE :
						ANDROID_CONTROL_AWB_LOCK_AVAILABLE_FALSE;
	staticMetadata_->addEntry(ANDROID_CONTROL_AWB_LOCK_AVAILABLE,
				  awbLockAvailable);

	/* The control mode off means that exposure and white balance are too */
	std::vector<uint8_t> availableControlModes = {
		ANDROID_CONTROL_MODE_AUTO,
	};
	if (manualAe)
		availableControlModes.insert(availableControlModes.begin(),
					     ANDROID_CONTROL_MODE_OFF);
	staticMetadata_->addEntry(ANDROID_CONTROL_AVAILABLE_MODES,
				  availableControlModes);

	/* JPEG static metadata. */

	/*
	 * Create the list of supported thumbnail sizes by inspecting the
	 * available JPEG resolutions collected in streamConfigurations_ and
	 * generate one entry for each aspect ratio.
	 *
	 * The JPEG thumbnailer can freely scale, so pick an arbitrary
	 * (160, 160) size as the bounding rectangle, which is then cropped to
	 * the different supported aspect ratios.
	 */
	constexpr Size maxJpegThumbnail(160, 160);
	std::vector<Size> thumbnailSizes;
	thumbnailSizes.push_back({ 0, 0 });
	for (const auto &entry : streamConfigurations_) {
		if (entry.androidFormat != HAL_PIXEL_FORMAT_BLOB)
			continue;

		Size thumbnailSize = maxJpegThumbnail
				     .boundedToAspectRatio({ entry.resolution.width,
							     entry.resolution.height });
		thumbnailSizes.push_back(thumbnailSize);
	}

	std::sort(thumbnailSizes.begin(), thumbnailSizes.end());
	auto last = std::unique(thumbnailSizes.begin(), thumbnailSizes.end());
	thumbnailSizes.erase(last, thumbnailSizes.end());

	/* Transform sizes in to a list of integers that can be consumed. */
	std::vector<int32_t> thumbnailEntries;
	thumbnailEntries.reserve(thumbnailSizes.size() * 2);
	for (const auto &size : thumbnailSizes) {
		thumbnailEntries.push_back(size.width);
		thumbnailEntries.push_back(size.height);
	}
	staticMetadata_->addEntry(ANDROID_JPEG_AVAILABLE_THUMBNAIL_SIZES,
				  thumbnailEntries);

	staticMetadata_->addEntry(ANDROID_JPEG_MAX_SIZE, maxJpegBufferSize_);

	/* Sensor static metadata. */
	std::array<int32_t, 2> pixelArraySize;
	{
		const Rectangle &area = properties.get(properties::PixelArrayArea).value_or(utils::defopt);
		pixelArraySize[0] = area.width;
		pixelArraySize[1] = area.height;
		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_PIXEL_ARRAY_SIZE,
					  pixelArraySize);
	}

	const auto &cellSize = properties.get<Size>(properties::UnitCellSize);
	if (cellSize) {
		std::array<float, 2> physicalSize{
			cellSize->width * pixelArraySize[0] / 1e6f,
			cellSize->height * pixelArraySize[1] / 1e6f
		};
		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_PHYSICAL_SIZE,
					  physicalSize);
	}

	{
		const std::span<const Rectangle> rects =
			properties.get(properties::PixelArrayActiveAreas).value_or(utils::defopt);
		std::vector<int32_t> data{
			static_cast<int32_t>(rects[0].x),
			static_cast<int32_t>(rects[0].y),
			static_cast<int32_t>(rects[0].width),
			static_cast<int32_t>(rects[0].height),
		};
		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE,
					  data);
	}

	/* ISO 100 at unity gain, as the results report it */
	int32_t sensitivityRange[] = {
		100, 1600,
	};
	const auto &gainInfo = controlsInfo.find(&controls::AnalogueGain);
	if (gainInfo != controlsInfo.end()) {
		sensitivityRange[0] = std::min<int32_t>(
			100, std::lround(gainInfo->second.min().get<float>() * 100.0f));
		sensitivityRange[1] = std::lround(gainInfo->second.max().get<float>() * 100.0f);
	}
	const int32_t maxAnalogSensitivity = sensitivityRange[1];
	/* The highest gains go on after the sensor, where there is one for them */
	const auto &digitalInfo = controlsInfo.find(&controls::DigitalGain);
	if (digitalInfo != controlsInfo.end())
		sensitivityRange[1] = std::lround(sensitivityRange[1] *
						  digitalInfo->second.max().get<float>());
	staticMetadata_->addEntry(ANDROID_SENSOR_INFO_SENSITIVITY_RANGE,
				  sensitivityRange);

	/* Report the color filter arrangement if the camera reports it. */
	const auto &filterArr = properties.get(properties::draft::ColorFilterArrangement);
	if (filterArr)
		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT,
					  *filterArr);

	const auto &exposureInfo = controlsInfo.find(&controls::ExposureTime);
	if (exposureInfo != controlsInfo.end()) {
		int64_t exposureTimeRange[2] = {
			exposureInfo->second.min().get<int32_t>() * 1000LL,
			exposureInfo->second.max().get<int32_t>() * 1000LL,
		};
		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_EXPOSURE_TIME_RANGE,
					  exposureTimeRange, 2);
	}

	staticMetadata_->addEntry(ANDROID_SENSOR_ORIENTATION, orientation_);

	std::vector<int32_t> testPatternModes = {
		ANDROID_SENSOR_TEST_PATTERN_MODE_OFF
	};
	const auto &testPatternsInfo =
		controlsInfo.find(&controls::draft::TestPatternMode);
	if (testPatternsInfo != controlsInfo.end()) {
		const auto &values = testPatternsInfo->second.values();
		ASSERT(!values.empty());
		for (const auto &value : values) {
			switch (value.get<int32_t>()) {
			case controls::draft::TestPatternModeOff:
				/*
				 * ANDROID_SENSOR_TEST_PATTERN_MODE_OFF is
				 * already in testPatternModes.
				 */
				break;

			case controls::draft::TestPatternModeSolidColor:
				testPatternModes.push_back(
					ANDROID_SENSOR_TEST_PATTERN_MODE_SOLID_COLOR);
				break;

			case controls::draft::TestPatternModeColorBars:
				testPatternModes.push_back(
					ANDROID_SENSOR_TEST_PATTERN_MODE_COLOR_BARS);
				break;

			case controls::draft::TestPatternModeColorBarsFadeToGray:
				testPatternModes.push_back(
					ANDROID_SENSOR_TEST_PATTERN_MODE_COLOR_BARS_FADE_TO_GRAY);
				break;

			case controls::draft::TestPatternModePn9:
				testPatternModes.push_back(
					ANDROID_SENSOR_TEST_PATTERN_MODE_PN9);
				break;

			case controls::draft::TestPatternModeCustom1:
				/* We don't support this yet. */
				break;

			default:
				LOG(HAL, Error) << "Unknown test pattern mode: "
						<< value.get<int32_t>();
				continue;
			}
		}
	}
	staticMetadata_->addEntry(ANDROID_SENSOR_AVAILABLE_TEST_PATTERN_MODES,
				  testPatternModes);

	uint8_t timestampSource = ANDROID_SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN;
	staticMetadata_->addEntry(ANDROID_SENSOR_INFO_TIMESTAMP_SOURCE,
				  timestampSource);

	staticMetadata_->addEntry(ANDROID_SENSOR_INFO_MAX_FRAME_DURATION,
				  maxFrameDuration_);

	/* Statistics static metadata. */
	int32_t maxFaceCount = 0;
	auto iter = camera_->controls().find(controls::draft::FaceDetectMode.id());
	if (iter != camera_->controls().end()) {
		const ControlInfo &faceDetectCtrlInfo = iter->second;
		std::vector<uint8_t> faceDetectModes;
		bool hasFaceDetection = false;

		for (const auto &value : faceDetectCtrlInfo.values()) {
			int32_t mode = value.get<int32_t>();
			uint8_t androidMode = 0;

			switch (mode) {
			case controls::draft::FaceDetectModeOff:
				androidMode = ANDROID_STATISTICS_FACE_DETECT_MODE_OFF;
				break;
			case controls::draft::FaceDetectModeSimple:
				androidMode = ANDROID_STATISTICS_FACE_DETECT_MODE_SIMPLE;
				hasFaceDetection = true;
				break;
			default:
				LOG(HAL, Fatal) << "Received invalid face detect mode: " << mode;
			}
			faceDetectModes.push_back(androidMode);
		}
		if (hasFaceDetection) {
			/*
			 * \todo Create new libcamera controls to query max
			 * possible faces detected.
			 */
			maxFaceCount = 10;
			staticMetadata_->addEntry(
				ANDROID_STATISTICS_INFO_AVAILABLE_FACE_DETECT_MODES,
				faceDetectModes.data(), faceDetectModes.size());
		}
	} else {
		uint8_t faceDetectMode = ANDROID_STATISTICS_FACE_DETECT_MODE_OFF;
		staticMetadata_->addEntry(ANDROID_STATISTICS_INFO_AVAILABLE_FACE_DETECT_MODES,
					  faceDetectMode);
	}

	staticMetadata_->addEntry(ANDROID_STATISTICS_INFO_MAX_FACE_COUNT,
				  maxFaceCount);

	/*
	 * Lens shading: a camera whose correction can be turned off also tells
	 * its map, in the metadata of every request.
	 */
	{
		const bool shading = controlsInfo.count(controls::LensShadingCorrectionEnable.id());
		std::vector<uint8_t> mapModes = {
			ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF,
		};
		std::vector<uint8_t> modes = {
			ANDROID_SHADING_MODE_FAST,
			ANDROID_SHADING_MODE_HIGH_QUALITY,
		};

		if (shading) {
			const int32_t mapSize[] = { kShadingMapWidth, kShadingMapHeight };

			mapModes.push_back(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_ON);
			modes.push_back(ANDROID_SHADING_MODE_OFF);
			staticMetadata_->addEntry(ANDROID_LENS_INFO_SHADING_MAP_SIZE, mapSize);
			staticMetadata_->addEntry(ANDROID_SHADING_AVAILABLE_MODES, modes);
			availableCharacteristicsKeys_.insert(ANDROID_LENS_INFO_SHADING_MAP_SIZE);
			availableCharacteristicsKeys_.insert(ANDROID_SHADING_AVAILABLE_MODES);
			availableRequestKeys_.insert(ANDROID_SHADING_MODE);
			availableRequestKeys_.insert(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE);
			availableResultKeys_.insert(ANDROID_SHADING_MODE);
			availableResultKeys_.insert(ANDROID_STATISTICS_LENS_SHADING_MAP);
		}
		staticMetadata_->addEntry(ANDROID_STATISTICS_INFO_AVAILABLE_LENS_SHADING_MAP_MODES,
					  mapModes);
		availableCharacteristicsKeys_.insert(
			ANDROID_STATISTICS_INFO_AVAILABLE_LENS_SHADING_MAP_MODES);
	}

	/* Tone curves of the applications */
	if (controlsInfo.count(controls::draft::ToneCurve.id())) {
		const uint8_t modes[] = {
			ANDROID_TONEMAP_MODE_CONTRAST_CURVE,
			ANDROID_TONEMAP_MODE_FAST,
			ANDROID_TONEMAP_MODE_HIGH_QUALITY,
		};
		const int32_t maxPoints = 128;

		staticMetadata_->addEntry(ANDROID_TONEMAP_AVAILABLE_TONE_MAP_MODES, modes);
		staticMetadata_->addEntry(ANDROID_TONEMAP_MAX_CURVE_POINTS, maxPoints);
		availableCharacteristicsKeys_.insert(ANDROID_TONEMAP_AVAILABLE_TONE_MAP_MODES);
		availableCharacteristicsKeys_.insert(ANDROID_TONEMAP_MAX_CURVE_POINTS);
		for (int32_t key : { ANDROID_TONEMAP_MODE, ANDROID_TONEMAP_CURVE_RED,
				     ANDROID_TONEMAP_CURVE_GREEN, ANDROID_TONEMAP_CURVE_BLUE }) {
			availableRequestKeys_.insert(key);
			availableResultKeys_.insert(key);
		}
	}

	/* What it takes to develop the raw frames, beside the frames */
	if (rawStreamAvailable_ && !config_.colours.empty()) {
		const int32_t whiteLevel = 1023;
		const std::vector<int32_t> blackLevel(4, config_.blackLevel);
		const std::vector<float> identity = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };

		staticMetadata_->addEntry(ANDROID_SENSOR_INFO_WHITE_LEVEL, whiteLevel);
		staticMetadata_->addEntry(ANDROID_SENSOR_BLACK_LEVEL_PATTERN, blackLevel);
		availableCharacteristicsKeys_.insert(ANDROID_SENSOR_INFO_WHITE_LEVEL);
		availableCharacteristicsKeys_.insert(ANDROID_SENSOR_BLACK_LEVEL_PATTERN);

		static constexpr uint32_t tags[2][4] = {
			{ ANDROID_SENSOR_REFERENCE_ILLUMINANT1,
			  ANDROID_SENSOR_COLOR_TRANSFORM1,
			  ANDROID_SENSOR_FORWARD_MATRIX1,
			  ANDROID_SENSOR_CALIBRATION_TRANSFORM1 },
			{ ANDROID_SENSOR_REFERENCE_ILLUMINANT2,
			  ANDROID_SENSOR_COLOR_TRANSFORM2,
			  ANDROID_SENSOR_FORWARD_MATRIX2,
			  ANDROID_SENSOR_CALIBRATION_TRANSFORM2 },
		};
		for (const auto &[i, colour] : utils::enumerate(config_.colours)) {
			staticMetadata_->addEntry(tags[i][0], colour.illuminant);
			staticMetadata_->addEntry(tags[i][1], rationals(colour.transform));
			staticMetadata_->addEntry(tags[i][2], rationals(colour.forward));
			staticMetadata_->addEntry(tags[i][3], rationals(identity));
			for (uint32_t tag : tags[i])
				availableCharacteristicsKeys_.insert(tag);
		}

		staticMetadata_->addEntry(ANDROID_SENSOR_MAX_ANALOG_SENSITIVITY,
					  maxAnalogSensitivity);
		availableCharacteristicsKeys_.insert(ANDROID_SENSOR_MAX_ANALOG_SENSITIVITY);

		availableResultKeys_.insert(ANDROID_SENSOR_NEUTRAL_COLOR_POINT);
		if (config_.noise[0] > 0.0)
			availableResultKeys_.insert(ANDROID_SENSOR_NOISE_PROFILE);
	}

	/* Bad pixels are replaced in the images, but there is no list of them */
	{
		const uint8_t mapModes[] = { ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE_OFF };
		staticMetadata_->addEntry(ANDROID_STATISTICS_INFO_AVAILABLE_HOT_PIXEL_MAP_MODES,
					  mapModes);
		availableCharacteristicsKeys_.insert(
			ANDROID_STATISTICS_INFO_AVAILABLE_HOT_PIXEL_MAP_MODES);
	}

	/* Sync static metadata. */
	setMetadata(staticMetadata_.get(), ANDROID_SYNC_MAX_LATENCY,
		    controlsInfo, controls::draft::MaxLatency,
		    ControlRange::Def,
		    ANDROID_SYNC_MAX_LATENCY_UNKNOWN);

	/* Flash static metadata. */
	/*
	 * A torch driven by the HAL (see CameraHalManager::setTorchMode()), and
	 * by the pipeline handler for the capture requests.
	 */
	char flashAvailable = hasFlash_ ? ANDROID_FLASH_INFO_AVAILABLE_TRUE
					: ANDROID_FLASH_INFO_AVAILABLE_FALSE;
	staticMetadata_->addEntry(ANDROID_FLASH_INFO_AVAILABLE,
				  flashAvailable);

	/* A torch with more than one level gets a strength control */
	auto [torchMax, torchDefault] = torchLevels(config_.flash);
	if (torchMax > 1) {
		int32_t max = torchMax;
		int32_t def = torchDefault;
		staticMetadata_->addEntry(ANDROID_FLASH_TORCH_STRENGTH_MAX_LEVEL, max);
		staticMetadata_->addEntry(ANDROID_FLASH_TORCH_STRENGTH_DEFAULT_LEVEL, def);
		availableCharacteristicsKeys_.insert(ANDROID_FLASH_TORCH_STRENGTH_MAX_LEVEL);
		availableCharacteristicsKeys_.insert(ANDROID_FLASH_TORCH_STRENGTH_DEFAULT_LEVEL);

		/*
		 * The same levels under the keys behind the public
		 * FLASH_INFO_STRENGTH_* characteristics, which apps and the
		 * flashlight tile of SystemUI read.
		 */
		staticMetadata_->addEntry(ANDROID_FLASH_INFO_STRENGTH_MAXIMUM_LEVEL, max);
		staticMetadata_->addEntry(ANDROID_FLASH_INFO_STRENGTH_DEFAULT_LEVEL, def);
		availableCharacteristicsKeys_.insert(ANDROID_FLASH_INFO_STRENGTH_MAXIMUM_LEVEL);
		availableCharacteristicsKeys_.insert(ANDROID_FLASH_INFO_STRENGTH_DEFAULT_LEVEL);
	}

	/* Lens static metadata. */
	std::vector<float> lensApertures = {
		aperture(),
	};
	staticMetadata_->addEntry(ANDROID_LENS_INFO_AVAILABLE_APERTURES,
				  lensApertures);

	uint8_t lensFacing;
	switch (facing_) {
	default:
	case CAMERA_FACING_FRONT:
		lensFacing = ANDROID_LENS_FACING_FRONT;
		break;
	case CAMERA_FACING_BACK:
		lensFacing = ANDROID_LENS_FACING_BACK;
		break;
	case CAMERA_FACING_EXTERNAL:
		lensFacing = ANDROID_LENS_FACING_EXTERNAL;
		break;
	}
	staticMetadata_->addEntry(ANDROID_LENS_FACING, lensFacing);

	std::vector<float> lensFocalLengths = {
		focalLength(),
	};
	staticMetadata_->addEntry(ANDROID_LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
				  lensFocalLengths);

	std::vector<uint8_t> opticalStabilizations = {
		ANDROID_LENS_OPTICAL_STABILIZATION_MODE_OFF,
	};
	staticMetadata_->addEntry(ANDROID_LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION,
				  opticalStabilizations);

	/* Fixed-focus lenses report 0; with AF, a typical phone module value */
	float hypeFocalDistance = afSupported_ ? 0.5f : 0.0f;
	staticMetadata_->addEntry(ANDROID_LENS_INFO_HYPERFOCAL_DISTANCE,
				  hypeFocalDistance);

	float minFocusDistance = minFocusDistance_;
	staticMetadata_->addEntry(ANDROID_LENS_INFO_MINIMUM_FOCUS_DISTANCE,
				  minFocusDistance);

	if (afSupported_) {
		uint8_t calibration = ANDROID_LENS_INFO_FOCUS_DISTANCE_CALIBRATION_APPROXIMATE;
		staticMetadata_->addEntry(ANDROID_LENS_INFO_FOCUS_DISTANCE_CALIBRATION,
					  calibration);
	}

	/* Noise reduction modes. */
	{
		std::vector<uint8_t> data;
		data.reserve(5);
		const auto &infoMap = controlsInfo.find(&controls::draft::NoiseReductionMode);
		if (infoMap != controlsInfo.end()) {
			for (const auto &value : infoMap->second.values())
				data.push_back(value.get<int32_t>());
		} else {
			data.push_back(ANDROID_NOISE_REDUCTION_MODE_OFF);
		}
		staticMetadata_->addEntry(ANDROID_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES,
					  data);
	}

	/* Sharpening modes. */
	if (controlsInfo.count(&controls::Sharpness)) {
		const std::vector<uint8_t> modes = {
			ANDROID_EDGE_MODE_OFF,
			ANDROID_EDGE_MODE_FAST,
			ANDROID_EDGE_MODE_HIGH_QUALITY,
		};
		staticMetadata_->addEntry(ANDROID_EDGE_AVAILABLE_EDGE_MODES, modes);
		availableCharacteristicsKeys_.insert(ANDROID_EDGE_AVAILABLE_EDGE_MODES);
		availableRequestKeys_.insert(ANDROID_EDGE_MODE);
		availableResultKeys_.insert(ANDROID_EDGE_MODE);
	}

	/* Distortion correction is not implemented. */
	{
		std::vector<uint8_t> data = {
			ANDROID_DISTORTION_CORRECTION_MODE_OFF,
		};
		staticMetadata_->addEntry(ANDROID_DISTORTION_CORRECTION_AVAILABLE_MODES,
					  data);
	}

	/* Scaler static metadata. */

	/*
	 * \todo The digital zoom factor is a property that depends on the
	 * desired output configuration and the sensor frame size input to the
	 * ISP. This information is not available to the Android HAL, not at
	 * initialization time at least.
	 *
	 * As a workaround rely on pipeline handlers initializing the
	 * ScalerCrop control with the camera default configuration and use the
	 * maximum and minimum crop rectangles to calculate the digital zoom
	 * factor.
	 */
	float maxZoom = 1.0f;
	const auto scalerCrop = controlsInfo.find(&controls::ScalerCrop);
	if (scalerCrop != controlsInfo.end()) {
		Rectangle min = scalerCrop->second.min().get<Rectangle>();
		Rectangle max = scalerCrop->second.max().get<Rectangle>();
		maxZoom = std::min(1.0f * max.width / min.width,
				   1.0f * max.height / min.height);
	}
	staticMetadata_->addEntry(ANDROID_SCALER_AVAILABLE_MAX_DIGITAL_ZOOM,
				  maxZoom);

	std::vector<uint32_t> availableStreamConfigurations;
	std::vector<int64_t> minFrameDurations;
	int maxYUVFps = 0;
	Size maxYUVSize;

	availableStreamConfigurations.reserve(streamConfigurations_.size() * 4);
	minFrameDurations.reserve(streamConfigurations_.size() * 4);

	for (const auto &entry : streamConfigurations_) {
		/*
		 * Filter out YUV streams not capable of running at 30 FPS.
		 *
		 * This requirement comes from CTS RecordingTest failures most
		 * probably related to a requirement of the camcoder video
		 * recording profile. Inspecting the Intel IPU3 HAL
		 * implementation confirms this but no reference has been found
		 * in the metadata documentation.
		 */
		unsigned int fps =
			static_cast<unsigned int>(floor(1e9 / entry.minFrameDurationNsec));

		if (entry.androidFormat != HAL_PIXEL_FORMAT_BLOB &&
		    entry.androidFormat != HAL_PIXEL_FORMAT_RAW16 && fps < 30)
			continue;

		/*
		 * Collect the FPS of the maximum YUV output size to populate
		 * AE_AVAILABLE_TARGET_FPS_RANGE
		 */
		if (entry.androidFormat == HAL_PIXEL_FORMAT_YCbCr_420_888 &&
		    entry.resolution > maxYUVSize) {
			maxYUVSize = entry.resolution;
			maxYUVFps = fps;
		}

		/* Stream configuration map. */
		availableStreamConfigurations.push_back(entry.androidFormat);
		availableStreamConfigurations.push_back(entry.resolution.width);
		availableStreamConfigurations.push_back(entry.resolution.height);
		availableStreamConfigurations.push_back(
			ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT);

		/* Per-stream durations. */
		minFrameDurations.push_back(entry.androidFormat);
		minFrameDurations.push_back(entry.resolution.width);
		minFrameDurations.push_back(entry.resolution.height);
		minFrameDurations.push_back(entry.minFrameDurationNsec);

		LOG(HAL, Debug)
			<< "Output Stream: " << utils::hex(entry.androidFormat)
			<< " (" << entry.resolution << ")["
			<< entry.minFrameDurationNsec << "]"
			<< "@" << fps;
	}
	staticMetadata_->addEntry(ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS,
				  availableStreamConfigurations);

	staticMetadata_->addEntry(ANDROID_SCALER_AVAILABLE_MIN_FRAME_DURATIONS,
				  minFrameDurations);

	/*
	 * Register to the camera service {min, max} and {max, max} with
	 * 'max' being the larger YUV stream maximum frame rate and 'min' being
	 * the globally minimum frame rate rounded to the next largest integer
	 * as the camera service expects the camera maximum frame duration to be
	 * smaller than 10^9 / minFps.
	 */
	int32_t minFps = std::ceil(1e9 / maxFrameDuration_);

	/*
	 * The frame rate of each video size, from the fastest sensor mode
	 * that produces it.
	 */
	std::map<Size, unsigned int> videoFps;
	for (const auto &entry : streamConfigurations_) {
		if (entry.androidFormat != HAL_PIXEL_FORMAT_IMPLEMENTATION_DEFINED)
			continue;

		unsigned int fps = static_cast<unsigned int>(
			floor(1e9 / entry.minFrameDurationNsec + 0.05f));
		videoFps[entry.resolution] = std::max(videoFps[entry.resolution], fps);
	}

	/*
	 * Beside {min, max} and {max, max}, the fixed rates video recording
	 * uses where a size reaches them (24 fps for DCI 4K, 60 fps for
	 * 1080p) and a 15-30 fps preview range. Faster fixed rates are for
	 * normal sessions at the sizes that reach them; the high speed rates
	 * are listed with the high speed video configurations instead.
	 *
	 * The request templates take the first two ranges: {min, max} for
	 * preview and stills, {max, max} for video recording.
	 */
	/*
	 * The preview range starts at 15 fps, as on stock: a lower floor lets
	 * the frame length, and with it the preview, stretch in low light
	 * where the exposure is already at the longest the tuning allows.
	 */
	const int32_t previewMinFps = std::min(std::max(minFps, 15), maxYUVFps);
	/*
	 * A sensor mode that reaches a bit more than 30 fps is one for 30: on a
	 * display of 60 Hz the rates between them stutter, and a session faster
	 * than 30 fps takes more buffers, each a frame of delay.
	 */
	const int32_t previewMaxFps = maxYUVFps < 60 ? std::min(maxYUVFps, 30) : maxYUVFps;
	std::vector<std::pair<int32_t, int32_t>> fpsRanges = {
		{ previewMinFps, previewMaxFps }, { previewMaxFps, previewMaxFps },
	};
	auto addRange = [&](int32_t min, int32_t max) {
		if (std::find(fpsRanges.begin(), fpsRanges.end(),
			      std::make_pair(min, max)) == fpsRanges.end())
			fpsRanges.emplace_back(min, max);
	};
	/* 30 first: camera apps take the first fixed rate as the default */
	for (int32_t fps : { 30, 24, 60 }) {
		bool reached = std::any_of(videoFps.begin(), videoFps.end(),
					   [&](const auto &v) {
						   return v.first.height >= 720 &&
							  static_cast<int32_t>(v.second) >= fps;
					   });
		if (reached && fps >= minFps)
			addRange(fps, fps);
	}

	std::vector<int32_t> availableAeFpsTarget;
	for (const auto &[min, max] : fpsRanges) {
		availableAeFpsTarget.push_back(min);
		availableAeFpsTarget.push_back(max);
	}
	staticMetadata_->addEntry(ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES,
				  availableAeFpsTarget);

	/*
	 * Constrained high speed video: 120 fps sizes, in batches of 4
	 * requests, a fixed 120 fps range for recording and a 30-120 fps one
	 * for the preview before it.
	 */
	std::vector<int32_t> highSpeedConfigs;
	for (const auto &[size, fps] : videoFps) {
		if (fps < 120 || size.width < 1280 || size.height < 720)
			continue;

		for (int32_t min : { 30, 120 }) {
			highSpeedConfigs.insert(highSpeedConfigs.end(), {
				static_cast<int32_t>(size.width),
				static_cast<int32_t>(size.height),
				min, 120, 120 / 30,
			});
		}
	}
	highSpeedVideoAvailable_ = !highSpeedConfigs.empty();
	if (highSpeedVideoAvailable_) {
		staticMetadata_->addEntry(ANDROID_CONTROL_AVAILABLE_HIGH_SPEED_VIDEO_CONFIGURATIONS,
					  highSpeedConfigs);
		availableCharacteristicsKeys_.insert(
			ANDROID_CONTROL_AVAILABLE_HIGH_SPEED_VIDEO_CONFIGURATIONS);
	}

	/*
	 * The frame rate range of a session picks the sensor mode, so the
	 * camera service passes it when it configures the streams, and
	 * reconfigures them when it changes.
	 */
	const int32_t sessionKeys[] = { ANDROID_CONTROL_AE_TARGET_FPS_RANGE };
	staticMetadata_->addEntry(ANDROID_REQUEST_AVAILABLE_SESSION_KEYS, sessionKeys);
	availableCharacteristicsKeys_.insert(ANDROID_REQUEST_AVAILABLE_SESSION_KEYS);

	std::vector<int64_t> availableStallDurations;
	for (const auto &entry : streamConfigurations_) {
		if (entry.androidFormat != HAL_PIXEL_FORMAT_BLOB &&
		    entry.androidFormat != HAL_PIXEL_FORMAT_RAW16)
			continue;

		availableStallDurations.push_back(entry.androidFormat);
		availableStallDurations.push_back(entry.resolution.width);
		availableStallDurations.push_back(entry.resolution.height);
		availableStallDurations.push_back(entry.minFrameDurationNsec);
	}
	staticMetadata_->addEntry(ANDROID_SCALER_AVAILABLE_STALL_DURATIONS,
				  availableStallDurations);

	uint8_t croppingType = ANDROID_SCALER_CROPPING_TYPE_CENTER_ONLY;
	staticMetadata_->addEntry(ANDROID_SCALER_CROPPING_TYPE, croppingType);

	/* Request static metadata. */
	int32_t partialResultCount = 1;
	staticMetadata_->addEntry(ANDROID_REQUEST_PARTIAL_RESULT_COUNT,
				  partialResultCount);

	{
		/* Default the value to 2 if not reported by the camera. */
		uint8_t maxPipelineDepth = 2;
		const auto &infoMap = controlsInfo.find(&controls::draft::PipelineDepth);
		if (infoMap != controlsInfo.end())
			maxPipelineDepth = infoMap->second.max().get<int32_t>();
		staticMetadata_->addEntry(ANDROID_REQUEST_PIPELINE_MAX_DEPTH,
					  maxPipelineDepth);
	}

	/* LIMITED does not support reprocessing. */
	uint32_t maxNumInputStreams = 0;
	staticMetadata_->addEntry(ANDROID_REQUEST_MAX_NUM_INPUT_STREAMS,
				  maxNumInputStreams);

	/* Number of { RAW, YUV, JPEG } supported output streams */
	int32_t numOutStreams[] = { rawStreamAvailable_, 2, 1 };
	staticMetadata_->addEntry(ANDROID_REQUEST_MAX_NUM_OUTPUT_STREAMS,
				  numOutStreams);

	/* Check capabilities */
	capabilities_ = computeCapabilities();
	/* This *must* be uint8_t. */
	std::vector<uint8_t> capsVec(capabilities_.begin(), capabilities_.end());
	staticMetadata_->addEntry(ANDROID_REQUEST_AVAILABLE_CAPABILITIES, capsVec);

	computeHwLevel(capabilities_);
	staticMetadata_->addEntry(ANDROID_INFO_SUPPORTED_HARDWARE_LEVEL, hwLevel_);

	LOG(HAL, Info)
		<< "Hardware level: " << hwLevelStrings.find(hwLevel_)->second;

	staticMetadata_->addEntry(ANDROID_REQUEST_AVAILABLE_CHARACTERISTICS_KEYS,
				  std::vector<int32_t>(availableCharacteristicsKeys_.begin(),
						       availableCharacteristicsKeys_.end()));

	staticMetadata_->addEntry(ANDROID_REQUEST_AVAILABLE_REQUEST_KEYS,
				  std::vector<int32_t>(availableRequestKeys_.begin(),
						       availableRequestKeys_.end()));

	staticMetadata_->addEntry(ANDROID_REQUEST_AVAILABLE_RESULT_KEYS,
				  std::vector<int32_t>(availableResultKeys_.begin(),
						       availableResultKeys_.end()));

	if (!staticMetadata_->isValid()) {
		LOG(HAL, Error) << "Failed to construct static metadata";
		staticMetadata_.reset();
		return -EINVAL;
	}

	if (staticMetadata_->resized()) {
		auto [entryCount, dataCount] = staticMetadata_->usage();
		LOG(HAL, Info)
			<< "Static metadata resized: " << entryCount
			<< " entries and " << dataCount << " bytes used";
	}

	return 0;
}

/* Translate Android format code to libcamera pixel format. */
PixelFormat CameraCapabilities::toPixelFormat(int format) const
{
	auto it = formatsMap_.find(format);
	if (it == formatsMap_.end()) {
		LOG(HAL, Error) << "Requested format " << utils::hex(format)
				<< " not supported";
		return PixelFormat();
	}

	return it->second;
}

/*
 * Check if we need to do software conversion via a post-processor
 * for an Android format code
 */
bool CameraCapabilities::needConversion(int format) const
{
	return conversionMap_.find(format) != conversionMap_.end();
}

/*
 * Returns a conversion (input,output) pair for a given Android format code
 */
std::pair<PixelFormat, PixelFormat> CameraCapabilities::conversionFormats(int format) const
{
	auto it = conversionMap_.find(format);
	if (it == conversionMap_.end()) {
		LOG(HAL, Error) << "Requested format " << utils::hex(format)
				<< " not supported for conversion";
	}

	return it->second;
}

std::unique_ptr<CameraMetadata> CameraCapabilities::requestTemplateManual() const
{
	if (!capabilities_.count(ANDROID_REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR)) {
		LOG(HAL, Error) << "Manual template not supported";
		return nullptr;
	}

	std::unique_ptr<CameraMetadata> manualTemplate = requestTemplatePreview();
	if (!manualTemplate)
		return nullptr;

	/* Manual exposure with sensible values to start from */
	uint8_t aeMode = ANDROID_CONTROL_AE_MODE_OFF;
	manualTemplate->updateEntry(ANDROID_CONTROL_AE_MODE, aeMode);
	uint8_t captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_MANUAL;
	manualTemplate->updateEntry(ANDROID_CONTROL_CAPTURE_INTENT, captureIntent);
	int64_t exposureTime = 10 * 1000 * 1000;
	manualTemplate->addEntry(ANDROID_SENSOR_EXPOSURE_TIME, exposureTime);
	int32_t sensitivity = 100;
	manualTemplate->addEntry(ANDROID_SENSOR_SENSITIVITY, sensitivity);
	int64_t frameDuration = 1000 * 1000 * 1000 / 30;
	manualTemplate->addEntry(ANDROID_SENSOR_FRAME_DURATION, frameDuration);

	return manualTemplate;
}

std::unique_ptr<CameraMetadata> CameraCapabilities::requestTemplatePreview() const
{
	/*
	 * Give initial hint of entries and number of bytes to be allocated.
	 * It is deliberate that the hint is slightly larger than required, to
	 * avoid resizing the container.
	 *
	 * CameraMetadata is capable of resizing the container on the fly, if
	 * adding a new entry will exceed its capacity.
	 */
	auto requestTemplate = std::make_unique<CameraMetadata>(22, 38);
	if (!requestTemplate->isValid()) {
		return nullptr;
	}

	/* Get the FPS range registered in the static metadata. */
	camera_metadata_ro_entry_t entry;
	bool found = staticMetadata_->getEntry(ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES,
					       &entry);
	if (!found) {
		LOG(HAL, Error) << "Cannot create capture template without FPS range";
		return nullptr;
	}

	/*
	 * Assume the AE_AVAILABLE_TARGET_FPS_RANGE static metadata
	 * has been assembled as {{min, max} {max, max}}.
	 */
	requestTemplate->addEntry(ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
				  entry.data.i32, 2);

	/*
	 * Get thumbnail sizes from static metadata and add the first non-zero
	 * size to the template.
	 */
	found = staticMetadata_->getEntry(ANDROID_JPEG_AVAILABLE_THUMBNAIL_SIZES,
					  &entry);
	ASSERT(found && entry.count >= 4);
	requestTemplate->addEntry(ANDROID_JPEG_THUMBNAIL_SIZE,
				  entry.data.i32 + 2, 2);

	uint8_t aeMode = ANDROID_CONTROL_AE_MODE_ON;
	requestTemplate->addEntry(ANDROID_CONTROL_AE_MODE, aeMode);

	int32_t aeExposureCompensation = 0;
	requestTemplate->addEntry(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
				  aeExposureCompensation);

	uint8_t aePrecaptureTrigger = ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE;
	requestTemplate->addEntry(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER,
				  aePrecaptureTrigger);

	uint8_t aeLock = ANDROID_CONTROL_AE_LOCK_OFF;
	requestTemplate->addEntry(ANDROID_CONTROL_AE_LOCK, aeLock);

	uint8_t aeAntibandingMode = ANDROID_CONTROL_AE_ANTIBANDING_MODE_AUTO;
	requestTemplate->addEntry(ANDROID_CONTROL_AE_ANTIBANDING_MODE,
				  aeAntibandingMode);

	uint8_t afMode = afSupported_ ? ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE
				      : ANDROID_CONTROL_AF_MODE_OFF;
	requestTemplate->addEntry(ANDROID_CONTROL_AF_MODE, afMode);

	uint8_t afTrigger = ANDROID_CONTROL_AF_TRIGGER_IDLE;
	requestTemplate->addEntry(ANDROID_CONTROL_AF_TRIGGER, afTrigger);

	uint8_t awbMode = ANDROID_CONTROL_AWB_MODE_AUTO;
	requestTemplate->addEntry(ANDROID_CONTROL_AWB_MODE, awbMode);

	uint8_t awbLock = ANDROID_CONTROL_AWB_LOCK_OFF;
	requestTemplate->addEntry(ANDROID_CONTROL_AWB_LOCK, awbLock);

	uint8_t flashMode = ANDROID_FLASH_MODE_OFF;
	requestTemplate->addEntry(ANDROID_FLASH_MODE, flashMode);

	uint8_t faceDetectMode = ANDROID_STATISTICS_FACE_DETECT_MODE_OFF;
	requestTemplate->addEntry(ANDROID_STATISTICS_FACE_DETECT_MODE,
				  faceDetectMode);

	uint8_t noiseReduction =
		staticMetadata_->entryContains<uint8_t>(
			ANDROID_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES,
			ANDROID_NOISE_REDUCTION_MODE_FAST)
			? ANDROID_NOISE_REDUCTION_MODE_FAST
			: ANDROID_NOISE_REDUCTION_MODE_OFF;
	requestTemplate->addEntry(ANDROID_NOISE_REDUCTION_MODE,
				  noiseReduction);

	if (availableRequestKeys_.count(ANDROID_COLOR_CORRECTION_MODE)) {
		uint8_t colourMode = ANDROID_COLOR_CORRECTION_MODE_FAST;
		requestTemplate->addEntry(ANDROID_COLOR_CORRECTION_MODE, colourMode);
	}

	if (availableRequestKeys_.count(ANDROID_EDGE_MODE)) {
		uint8_t edgeMode = ANDROID_EDGE_MODE_FAST;
		requestTemplate->addEntry(ANDROID_EDGE_MODE, edgeMode);
	}

	if (availableRequestKeys_.count(ANDROID_TONEMAP_MODE)) {
		uint8_t tonemapMode = ANDROID_TONEMAP_MODE_FAST;
		requestTemplate->addEntry(ANDROID_TONEMAP_MODE, tonemapMode);
	}

	if (availableRequestKeys_.count(ANDROID_SHADING_MODE)) {
		uint8_t shadingMode = ANDROID_SHADING_MODE_FAST;
		requestTemplate->addEntry(ANDROID_SHADING_MODE, shadingMode);
		uint8_t mapMode = ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
		requestTemplate->addEntry(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE, mapMode);
	}

	/* The whole frame, for the framework to apply its zoom ratio to */
	found = staticMetadata_->getEntry(ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE, &entry);
	if (found && entry.count == 4) {
		const int32_t crop[] = { 0, 0, entry.data.i32[2], entry.data.i32[3] };
		requestTemplate->addEntry(ANDROID_SCALER_CROP_REGION, crop);
	}

	uint8_t aberrationMode = ANDROID_COLOR_CORRECTION_ABERRATION_MODE_OFF;
	requestTemplate->addEntry(ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
				  aberrationMode);

	uint8_t distortionCorrectionMode = ANDROID_DISTORTION_CORRECTION_MODE_OFF;
	requestTemplate->addEntry(ANDROID_DISTORTION_CORRECTION_MODE,
				  distortionCorrectionMode);

	uint8_t controlMode = ANDROID_CONTROL_MODE_AUTO;
	requestTemplate->addEntry(ANDROID_CONTROL_MODE, controlMode);

	float lensAperture = aperture();
	requestTemplate->addEntry(ANDROID_LENS_APERTURE, lensAperture);

	float lensFocalLength = focalLength();
	requestTemplate->addEntry(ANDROID_LENS_FOCAL_LENGTH, lensFocalLength);

	uint8_t opticalStabilization = ANDROID_LENS_OPTICAL_STABILIZATION_MODE_OFF;
	requestTemplate->addEntry(ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
				  opticalStabilization);

	uint8_t captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_PREVIEW;
	requestTemplate->addEntry(ANDROID_CONTROL_CAPTURE_INTENT,
				  captureIntent);

	return requestTemplate;
}

std::unique_ptr<CameraMetadata> CameraCapabilities::requestTemplateStill() const
{
	std::unique_ptr<CameraMetadata> stillTemplate = requestTemplatePreview();
	if (!stillTemplate)
		return nullptr;

	uint8_t captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
	stillTemplate->updateEntry(ANDROID_CONTROL_CAPTURE_INTENT, captureIntent);

	if (staticMetadata_->entryContains<uint8_t>(
		    ANDROID_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES,
		    ANDROID_NOISE_REDUCTION_MODE_HIGH_QUALITY)) {
		uint8_t noiseReduction = ANDROID_NOISE_REDUCTION_MODE_HIGH_QUALITY;
		stillTemplate->updateEntry(ANDROID_NOISE_REDUCTION_MODE, noiseReduction);
	}

	if (availableRequestKeys_.count(ANDROID_EDGE_MODE)) {
		uint8_t edgeMode = ANDROID_EDGE_MODE_HIGH_QUALITY;
		stillTemplate->updateEntry(ANDROID_EDGE_MODE, edgeMode);
	}

	/* Raw frames need the map to be developed */
	if (rawStreamAvailable_ && availableRequestKeys_.count(ANDROID_SHADING_MODE)) {
		uint8_t mapMode = ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_ON;
		stillTemplate->updateEntry(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE, mapMode);
	}

	return stillTemplate;
}

std::unique_ptr<CameraMetadata> CameraCapabilities::requestTemplateVideo() const
{
	std::unique_ptr<CameraMetadata> previewTemplate = requestTemplatePreview();
	if (!previewTemplate)
		return nullptr;

	/*
	 * The video template requires a fixed FPS range. Everything else
	 * stays the same as the preview template.
	 */
	camera_metadata_ro_entry_t entry;
	staticMetadata_->getEntry(ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES,
				  &entry);

	/*
	 * Assume the AE_AVAILABLE_TARGET_FPS_RANGE static metadata
	 * has been assembled as {{min, max} {max, max}}.
	 */
	previewTemplate->updateEntry(ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
				     entry.data.i32 + 2, 2);

	uint8_t captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_RECORD;
	previewTemplate->updateEntry(ANDROID_CONTROL_CAPTURE_INTENT, captureIntent);

	if (afSupported_) {
		uint8_t afMode = ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
		previewTemplate->updateEntry(ANDROID_CONTROL_AF_MODE, afMode);
	}

	return previewTemplate;
}
