/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2019, Google Inc.
 *
 * libcamera Android Camera Device
 */

#include "camera_device.h"

#include <algorithm>
#include <cmath>
#include <array>
#include <fstream>
#include <set>
#include <sys/mman.h>
#include <sys/stat.h>
#ifdef __ANDROID__
#include <sys/system_properties.h>
#endif
#include <unistd.h>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/span.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/fence.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/property_ids.h>

#include "system/graphics.h"

#include "libcamera/internal/formats.h"

#include "camera_buffer.h"
#include "camera_hal_config.h"
#include "camera_hal_manager.h"
#include "camera_ops.h"
#include "camera_request.h"
#include "frame_buffer_allocator.h"
#include "hal_framebuffer.h"

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace {

/*
 * \struct Camera3StreamConfig
 * \brief Data to store StreamConfiguration associated with camera3_stream(s)
 * \var streams List of the pairs of a stream requested by Android HAL client
 * and CameraStream::Type associated with the stream
 * \var config StreamConfiguration for streams
 */
struct Camera3StreamConfig {
	struct Camera3Stream {
		camera3_stream_t *stream;
		CameraStream::Type type;
	};

	std::vector<Camera3Stream> streams;
	StreamConfiguration config;
};

/*
 * Reorder the configurations so that libcamera::Camera can accept them as much
 * as possible. The sort rule is as follows.
 * 1.) The configuration for NV12 request whose resolution is the largest.
 * 2.) The configuration for JPEG request.
 * 3.) Others. Larger resolutions and different formats are put earlier.
 */
void sortCamera3StreamConfigs(std::vector<Camera3StreamConfig> &unsortedConfigs,
			      const camera3_stream_t *jpegStream)
{
	const Camera3StreamConfig *jpegConfig = nullptr;

	std::map<PixelFormat, std::vector<const Camera3StreamConfig *>> formatToConfigs;
	for (const auto &streamConfig : unsortedConfigs) {
		if (jpegStream && !jpegConfig) {
			const auto &streams = streamConfig.streams;
			if (std::find_if(streams.begin(), streams.end(),
					 [jpegStream](const auto &stream) {
						 return stream.stream == jpegStream;
					 }) != streams.end()) {
				jpegConfig = &streamConfig;
				continue;
			}
		}
		formatToConfigs[streamConfig.config.pixelFormat].push_back(&streamConfig);
	}

	if (jpegStream && !jpegConfig)
		LOG(HAL, Fatal) << "No Camera3StreamConfig is found for JPEG";

	for (auto &fmt : formatToConfigs) {
		auto &streamConfigs = fmt.second;

		/* Sorted by resolution. Smaller is put first. */
		std::sort(streamConfigs.begin(), streamConfigs.end(),
			  [](const auto *streamConfigA, const auto *streamConfigB) {
				  const Size &sizeA = streamConfigA->config.size;
				  const Size &sizeB = streamConfigB->config.size;
				  return sizeA < sizeB;
			  });
	}

	std::vector<Camera3StreamConfig> sortedConfigs;
	sortedConfigs.reserve(unsortedConfigs.size());

	/*
	 * NV12 is the most prioritized format. Put the configuration with NV12
	 * and the largest resolution first.
	 */
	const auto nv12It = formatToConfigs.find(formats::NV12);
	if (nv12It != formatToConfigs.end()) {
		auto &nv12Configs = nv12It->second;
		const Camera3StreamConfig *nv12Largest = nv12Configs.back();

		/*
		 * If JPEG will be created from NV12 and the size is larger than
		 * the largest NV12 configurations, then put the NV12
		 * configuration for JPEG first.
		 */
		if (jpegConfig && jpegConfig->config.pixelFormat == formats::NV12) {
			const Size &nv12SizeForJpeg = jpegConfig->config.size;
			const Size &nv12LargestSize = nv12Largest->config.size;

			if (nv12LargestSize < nv12SizeForJpeg) {
				LOG(HAL, Debug) << "Insert " << jpegConfig->config.toString();
				sortedConfigs.push_back(std::move(*jpegConfig));
				jpegConfig = nullptr;
			}
		}

		LOG(HAL, Debug) << "Insert " << nv12Largest->config.toString();
		sortedConfigs.push_back(*nv12Largest);
		nv12Configs.pop_back();

		if (nv12Configs.empty())
			formatToConfigs.erase(nv12It);
	}

	/* If the configuration for JPEG is there, then put it. */
	if (jpegConfig) {
		LOG(HAL, Debug) << "Insert " << jpegConfig->config.toString();
		sortedConfigs.push_back(std::move(*jpegConfig));
		jpegConfig = nullptr;
	}

	/*
	 * Put configurations with different formats and larger resolutions
	 * earlier.
	 */
	while (!formatToConfigs.empty()) {
		for (auto it = formatToConfigs.begin(); it != formatToConfigs.end();) {
			auto &configs = it->second;
			LOG(HAL, Debug) << "Insert " << configs.back()->config.toString();
			sortedConfigs.push_back(*configs.back());
			configs.pop_back();

			if (configs.empty())
				it = formatToConfigs.erase(it);
			else
				it++;
		}
	}

	ASSERT(sortedConfigs.size() == unsortedConfigs.size());

	unsortedConfigs = sortedConfigs;
}

bool isRaw(const Camera3StreamConfig &config)
{
	return PixelFormatInfo::info(config.config.pixelFormat).colourEncoding ==
	       PixelFormatInfo::ColourEncodingRAW;
}

/*
 * Make room for the streams a camera can't produce: the smallest YUV stream is
 * scaled down in software from the smallest of the others that covers it, the
 * viewfinder as a rule. The streams of JPEG, of the video encoder and of raw
 * frames are left alone.
 */
bool deriveSmallestStreamConfig(std::vector<Camera3StreamConfig> &streamConfigs)
{
	auto area = [](const Camera3StreamConfig &config) {
		return config.config.size.width * config.config.size.height;
	};
	auto isViewOrYuv = [](const Camera3StreamConfig &config) {
		return !isRaw(config) &&
		       std::none_of(config.streams.begin(), config.streams.end(),
				    [](const auto &stream) {
					    return stream.stream->format == HAL_PIXEL_FORMAT_BLOB ||
						   stream.stream->usage & GRALLOC_USAGE_HW_VIDEO_ENCODER;
				    });
	};

	auto smallest = streamConfigs.end();
	for (auto it = streamConfigs.begin(); it != streamConfigs.end(); ++it) {
		if (isViewOrYuv(*it) &&
		    (smallest == streamConfigs.end() || area(*it) < area(*smallest)))
			smallest = it;
	}
	if (smallest == streamConfigs.end())
		return false;

	auto source = streamConfigs.end();
	for (auto it = streamConfigs.begin(); it != streamConfigs.end(); ++it) {
		if (it == smallest || !isViewOrYuv(*it) ||
		    it->config.pixelFormat != smallest->config.pixelFormat ||
		    it->config.size.width < smallest->config.size.width ||
		    it->config.size.height < smallest->config.size.height)
			continue;
		if (source == streamConfigs.end() || area(*it) < area(*source))
			source = it;
	}
	if (source == streamConfigs.end())
		return false;

	source->streams[0].stream->usage |= GRALLOC_USAGE_SW_READ_OFTEN;
	for (const auto &stream : smallest->streams) {
		stream.stream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;
		source->streams.push_back({ stream.stream, CameraStream::Type::Mapped });
	}

	streamConfigs.erase(smallest);
	return true;
}

/*
 * Derive all streams from the largest one, for cameras that produce a single
 * processed stream. A JPEG stream needs a source of its own size. Raw frames
 * come from the sensor, beside it.
 */
bool deriveCamera3StreamConfigs(std::vector<Camera3StreamConfig> &streamConfigs)
{
	const auto end = std::stable_partition(streamConfigs.begin(), streamConfigs.end(),
					       [](const auto &config) { return !isRaw(config); });
	if (end - streamConfigs.begin() < 2)
		return false;

	auto largest = std::max_element(streamConfigs.begin(), end,
					[](const auto &a, const auto &b) {
						return a.config.size.width * a.config.size.height <
						       b.config.size.width * b.config.size.height;
					});
	Camera3StreamConfig derived = *largest;

	for (auto it = streamConfigs.begin(); it != end; ++it) {
		if (it == largest)
			continue;

		const StreamConfiguration &cfg = it->config;
		if (cfg.pixelFormat != derived.config.pixelFormat ||
		    cfg.size.width > derived.config.size.width ||
		    cfg.size.height > derived.config.size.height)
			return false;

		for (const auto &stream : it->streams) {
			if (stream.stream->format == HAL_PIXEL_FORMAT_BLOB)
				return false;

			derived.streams.push_back({ stream.stream, CameraStream::Type::Mapped });
		}
	}

	derived.streams[0].stream->usage |= GRALLOC_USAGE_SW_READ_OFTEN;
	for (const auto &stream : derived.streams) {
		if (stream.type == CameraStream::Type::Mapped)
			stream.stream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;
	}

	streamConfigs.erase(streamConfigs.begin() + 1, end);
	streamConfigs.front() = std::move(derived);
	return true;
}

/*
 * The tone curves of a request, one for each colour as a list of inputs and
 * outputs, for the ToneCurve control: outputs only, at evenly spaced inputs.
 */
std::vector<float> toneCurve(const CameraMetadata &settings)
{
	constexpr unsigned int kPoints = 513;
	std::vector<float> curve;
	curve.reserve(3 * kPoints);

	for (uint32_t tag : { ANDROID_TONEMAP_CURVE_RED, ANDROID_TONEMAP_CURVE_GREEN,
			      ANDROID_TONEMAP_CURVE_BLUE }) {
		camera_metadata_ro_entry_t entry;
		if (!settings.getEntry(tag, &entry) || entry.count < 4)
			return {};

		const float *points = entry.data.f;
		const size_t last = entry.count / 2 - 1;
		size_t i = 0;
		for (unsigned int k = 0; k < kPoints; k++) {
			const float in = static_cast<float>(k) / (kPoints - 1);
			while (i + 1 < last && points[2 * i + 2] <= in)
				i++;

			const float width = points[2 * i + 2] - points[2 * i];
			const float t = width > 0.0f
					      ? std::clamp((in - points[2 * i]) / width, 0.0f, 1.0f)
					      : 1.0f;
			curve.push_back(std::lerp(points[2 * i + 1], points[2 * i + 3], t));
		}
	}

	return curve;
}

const char *rotationToString(int rotation)
{
	switch (rotation) {
	case CAMERA3_STREAM_ROTATION_0:
		return "0";
	case CAMERA3_STREAM_ROTATION_90:
		return "90";
	case CAMERA3_STREAM_ROTATION_180:
		return "180";
	case CAMERA3_STREAM_ROTATION_270:
		return "270";
	}
	return "INVALID";
}

const char *directionToString(int stream_type)
{
	switch (stream_type) {
	case CAMERA3_STREAM_OUTPUT:
		return "Output";
	case CAMERA3_STREAM_INPUT:
		return "Input";
	case CAMERA3_STREAM_BIDIRECTIONAL:
		return "Bidirectional";
	default:
		LOG(HAL, Warning) << "Unknown stream type: " << stream_type;
		return "Unknown";
	}
}

#if defined(OS_CHROMEOS)
/*
 * Check whether the crop_rotate_scale_degrees values for all streams in
 * the list are valid according to the Chrome OS camera HAL API.
 */
bool validateCropRotate(const camera3_stream_configuration_t &streamList)
{
	ASSERT(streamList.num_streams > 0);
	const int cropRotateScaleDegrees =
		streamList.streams[0]->crop_rotate_scale_degrees;
	for (unsigned int i = 0; i < streamList.num_streams; ++i) {
		const camera3_stream_t &stream = *streamList.streams[i];

		switch (stream.crop_rotate_scale_degrees) {
		case CAMERA3_STREAM_ROTATION_0:
		case CAMERA3_STREAM_ROTATION_90:
		case CAMERA3_STREAM_ROTATION_270:
			break;

		/* 180° rotation is specified by Chrome OS as invalid. */
		case CAMERA3_STREAM_ROTATION_180:
		default:
			LOG(HAL, Error) << "Invalid crop_rotate_scale_degrees: "
					<< stream.crop_rotate_scale_degrees;
			return false;
		}

		if (cropRotateScaleDegrees != stream.crop_rotate_scale_degrees) {
			LOG(HAL, Error) << "crop_rotate_scale_degrees in all "
					<< "streams are not identical";
			return false;
		}
	}

	return true;
}
#endif

} /* namespace */

/*
 * \class CameraDevice
 *
 * The CameraDevice class wraps a libcamera::Camera instance, and implements
 * the camera3_device_t interface, bridging calls received from the Android
 * camera service to the CameraDevice.
 *
 * The class translates parameters and operations from the Camera HALv3 API to
 * the libcamera API to provide static information for a Camera, create request
 * templates for it, process capture requests and then deliver capture results
 * back to the framework using the designated callbacks.
 */

CameraDevice::CameraDevice(unsigned int id, std::shared_ptr<Camera> camera)
	: id_(id), state_(State::Stopped), camera_(std::move(camera)),
	  facing_(CAMERA_FACING_FRONT), orientation_(0)
{
	camera_->requestCompleted.connect(this, &CameraDevice::requestComplete);

	maker_ = "libcamera";
	model_ = "cameraModel";

#ifdef __ANDROID__
	/* Written in the Exif data of the pictures */
	char value[PROP_VALUE_MAX];

	if (__system_property_get("ro.product.manufacturer", value) > 0)
		maker_ = value;
	if (__system_property_get("ro.product.model", value) > 0)
		model_ = value;

	return;
#endif

	std::ifstream fstream("/var/cache/camera/camera.prop");
	if (!fstream.is_open())
		return;

	std::string line;
	while (std::getline(fstream, line)) {
		std::string::size_type delimPos = line.find("=");
		if (delimPos == std::string::npos)
			continue;
		std::string key = line.substr(0, delimPos);
		std::string val = line.substr(delimPos + 1);

		if (!key.compare("ro.product.model"))
			model_ = val;
		else if (!key.compare("ro.product.manufacturer"))
			maker_ = val;
	}
}

CameraDevice::~CameraDevice() = default;

std::unique_ptr<CameraDevice> CameraDevice::create(unsigned int id,
						   std::shared_ptr<Camera> cam)
{
	return std::unique_ptr<CameraDevice>(
		new CameraDevice(id, std::move(cam)));
}

/*
 * Initialize the camera static information retrieved from the
 * Camera::properties or from the cameraConfigData.
 *
 * cameraConfigData is optional for external camera devices and can be
 * nullptr.
 *
 * This function is called before the camera device is opened.
 */
int CameraDevice::initialize(const CameraConfigData *cameraConfigData)
{
	/*
	 * Initialize orientation and facing side of the camera.
	 *
	 * If the libcamera::Camera provides those information as retrieved
	 * from firmware use them, otherwise fallback to values parsed from
	 * the configuration file. If the configuration file is not available
	 * the camera is external so its location and rotation can be safely
	 * defaulted.
	 */
	const ControlList &properties = camera_->properties();

	const auto &location = properties.get(properties::Location);
	if (location) {
		switch (*location) {
		case properties::LocationFront:
			facing_ = CAMERA_FACING_FRONT;
			break;
		case properties::LocationBack:
			facing_ = CAMERA_FACING_BACK;
			break;
		case properties::LocationExternal:
			/*
			 * If the camera is reported as external, but the
			 * CameraHalManager has overriden it, use what is
			 * reported in the configuration file. This typically
			 * happens for UVC cameras reported as 'External' by
			 * libcamera but installed in fixed position on the
			 * device.
			 */
			if (cameraConfigData && cameraConfigData->facing != -1)
				facing_ = cameraConfigData->facing;
			else
				facing_ = CAMERA_FACING_EXTERNAL;
			break;
		}

		if (cameraConfigData && cameraConfigData->facing != -1 &&
		    facing_ != cameraConfigData->facing) {
			LOG(HAL, Warning)
				<< "Camera location does not match"
				<< " configuration file. Using " << facing_;
		}
	} else if (cameraConfigData) {
		if (cameraConfigData->facing == -1) {
			LOG(HAL, Error)
				<< "Camera facing not in configuration file";
			return -EINVAL;
		}
		facing_ = cameraConfigData->facing;
	} else {
		facing_ = CAMERA_FACING_EXTERNAL;
	}

	/*
	 * The Android orientation metadata specifies its rotation correction
	 * value in clockwise direction whereas libcamera specifies the
	 * rotation property in anticlockwise direction. Read the libcamera's
	 * rotation property (anticlockwise) and compute the corresponding
	 * value for clockwise direction as required by the Android orientation
	 * metadata.
	 */
	const auto &rotation = properties.get(properties::Rotation);
	if (rotation) {
		orientation_ = (360 - *rotation) % 360;
		if (cameraConfigData && cameraConfigData->rotation != -1 &&
		    orientation_ != cameraConfigData->rotation) {
			LOG(HAL, Warning)
				<< "Camera orientation does not match"
				<< " configuration file. Using " << orientation_;
		}
	} else if (cameraConfigData) {
		if (cameraConfigData->rotation == -1) {
			LOG(HAL, Error)
				<< "Camera rotation not in configuration file";
			return -EINVAL;
		}
		orientation_ = cameraConfigData->rotation;
	} else {
		orientation_ = 0;
	}

	if (cameraConfigData)
		flashLed_ = cameraConfigData->flash;

	return capabilities_.initialize(camera_, orientation_, facing_,
					cameraConfigData ? *cameraConfigData
							 : CameraConfigData{});
}

/*
 * Open a camera device. The static information on the camera shall have been
 * initialized with a call to CameraDevice::initialize().
 */
int CameraDevice::open(const hw_module_t *hardwareModule)
{
	int ret = camera_->acquire();
	if (ret) {
		LOG(HAL, Error) << "Failed to acquire the camera";
		return ret;
	}

	/* Initialize the hw_device_t in the instance camera3_module_t. */
	camera3Device_.common.tag = HARDWARE_DEVICE_TAG;
	camera3Device_.common.version = CAMERA_DEVICE_API_VERSION_3_3;
	camera3Device_.common.module = (hw_module_t *)hardwareModule;
	camera3Device_.common.close = hal_dev_close;

	/*
	 * The camera device operations. These actually implement
	 * the Android Camera HALv3 interface.
	 */
	camera3Device_.ops = &hal_dev_ops;
	camera3Device_.priv = this;
	open_ = true;

	return 0;
}

void CameraDevice::close()
{
	stop();

	camera_->release();
	open_ = false;

	CameraHalManager::instance()->cameraClosed(id_);
}

void CameraDevice::flush()
{
	{
		MutexLocker stateLock(stateMutex_);
		if (state_ != State::Running)
			return;

		state_ = State::Flushing;
	}

	camera_->stop();

	MutexLocker stateLock(stateMutex_);
	state_ = State::Stopped;
}

void CameraDevice::stop()
{
	MutexLocker stateLock(stateMutex_);

	camera_->stop();

	{
		MutexLocker descriptorsLock(descriptorsMutex_);
		descriptors_ = {};
	}

	streams_.clear();

	state_ = State::Stopped;
}

unsigned int CameraDevice::maxJpegBufferSize() const
{
	return capabilities_.maxJpegBufferSize();
}

void CameraDevice::setCallbacks(const camera3_callback_ops_t *callbacks)
{
	callbacks_ = callbacks;
}

const camera_metadata_t *CameraDevice::getStaticMetadata()
{
	return capabilities_.staticMetadata()->getMetadata();
}

/*
 * Produce a metadata pack to be used as template for a capture request.
 */
const camera_metadata_t *CameraDevice::constructDefaultRequestSettings(int type)
{
	auto it = requestTemplates_.find(type);
	if (it != requestTemplates_.end())
		return it->second->getMetadata();

	/* Use the capture intent matching the requested template type. */
	std::unique_ptr<CameraMetadata> requestTemplate;
	uint8_t captureIntent;
	switch (type) {
	case CAMERA3_TEMPLATE_PREVIEW:
		captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_PREVIEW;
		requestTemplate = capabilities_.requestTemplatePreview();
		break;
	case CAMERA3_TEMPLATE_STILL_CAPTURE:
		/*
		 * Use the preview template for still capture, they only differ
		 * for the torch mode we currently do not support.
		 */
		captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
		requestTemplate = capabilities_.requestTemplateStill();
		break;
	case CAMERA3_TEMPLATE_VIDEO_RECORD:
		captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_RECORD;
		requestTemplate = capabilities_.requestTemplateVideo();
		break;
	case CAMERA3_TEMPLATE_VIDEO_SNAPSHOT:
		captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT;
		requestTemplate = capabilities_.requestTemplateVideo();
		break;
	case CAMERA3_TEMPLATE_MANUAL:
		captureIntent = ANDROID_CONTROL_CAPTURE_INTENT_MANUAL;
		requestTemplate = capabilities_.requestTemplateManual();
		break;
	/* \todo Implement templates generation for the remaining use cases. */
	case CAMERA3_TEMPLATE_ZERO_SHUTTER_LAG:
	default:
		LOG(HAL, Error) << "Unsupported template request type: " << type;
		return nullptr;
	}

	if (!requestTemplate || !requestTemplate->isValid()) {
		LOG(HAL, Error) << "Failed to construct request template";
		return nullptr;
	}

	requestTemplate->updateEntry(ANDROID_CONTROL_CAPTURE_INTENT,
				     captureIntent);

	requestTemplates_[type] = std::move(requestTemplate);
	return requestTemplates_[type]->getMetadata();
}

/*
 * Inspect the stream_list to produce a list of StreamConfiguration to
 * be use to configure the Camera.
 */
int CameraDevice::configureStreams(camera3_stream_configuration_t *stream_list)
{
	/* Before any configuration attempt, stop the camera. */
	stop();

	/* It forgets the curve when it is configured */
	toneCurve_.clear();

	if (stream_list->num_streams == 0) {
		LOG(HAL, Error) << "No streams in configuration";
		return -EINVAL;
	}

#if defined(OS_CHROMEOS)
	if (!validateCropRotate(*stream_list))
		return -EINVAL;
#endif

	/*
	 * Generate an empty configuration, and construct a StreamConfiguration
	 * for each camera3_stream to add to it.
	 */
	std::unique_ptr<CameraConfiguration> config = camera_->generateConfiguration();
	if (!config) {
		LOG(HAL, Error) << "Failed to generate camera configuration";
		return -EINVAL;
	}

	/* Android rotates images by the sensor orientation it reports. */
	const auto &rotation = camera_->properties().get(properties::Rotation);
	const std::optional<Orientation> native =
		rotation ? orientationFromRotation(*rotation) : std::nullopt;
	if (native)
		config->orientation = *native;

	/*
	 * The highest frame rate of the session picks the sensor mode: the
	 * frame rate range it is configured with, else 120 fps for a
	 * constrained high speed session. Without either the camera runs
	 * its usual modes, up to 30 fps.
	 */
	int32_t sessionMaxFps = 0;
	camera_metadata_ro_entry_t fpsEntry;
	if (stream_list->session_parameters &&
	    !find_camera_metadata_ro_entry(stream_list->session_parameters,
					   ANDROID_CONTROL_AE_TARGET_FPS_RANGE, &fpsEntry) &&
	    fpsEntry.count == 2)
		sessionMaxFps = fpsEntry.data.i32[1];
	if (!sessionMaxFps &&
	    stream_list->operation_mode == CAMERA3_STREAM_CONFIGURATION_CONSTRAINED_HIGH_SPEED_MODE)
		sessionMaxFps = 120;
	if (sessionMaxFps > 0) {
		config->minFrameDuration = 1000000 / sessionMaxFps;
		LOG(HAL, Info) << "Session frame rate up to " << sessionMaxFps << " fps";
	}

	/*
	 * Clear and remove any existing configuration from previous calls, and
	 * ensure the required entries are available without further
	 * reallocation.
	 */
	streams_.clear();
	streams_.reserve(stream_list->num_streams);

	std::vector<Camera3StreamConfig> streamConfigs;
	streamConfigs.reserve(stream_list->num_streams);

	/* First handle all non-MJPEG streams. */
	camera3_stream_t *jpegStream = nullptr;
	for (unsigned int i = 0; i < stream_list->num_streams; ++i) {
		camera3_stream_t *stream = stream_list->streams[i];
		Size size(stream->width, stream->height);

		PixelFormat format = capabilities_.toPixelFormat(stream->format);

		LOG(HAL, Info) << "Stream #" << i
			       << ", direction: " << directionToString(stream->stream_type)
			       << ", width: " << stream->width
			       << ", height: " << stream->height
			       << ", format: " << utils::hex(stream->format)
			       << ", rotation: " << rotationToString(stream->rotation)
#if defined(OS_CHROMEOS)
			       << ", crop_rotate_scale_degrees: "
			       << rotationToString(stream->crop_rotate_scale_degrees)
#endif
			       << " (" << format << ")";

		if (!format.isValid())
			return -EINVAL;

		/* \todo Support rotation. */
		if (stream->rotation != CAMERA3_STREAM_ROTATION_0) {
			LOG(HAL, Error) << "Rotation is not supported";
			return -EINVAL;
		}
#if defined(OS_CHROMEOS)
		if (stream->crop_rotate_scale_degrees != CAMERA3_STREAM_ROTATION_0) {
			LOG(HAL, Error) << "Rotation is not supported";
			return -EINVAL;
		}
#endif

		/* Defer handling of MJPEG streams until all others are known. */
		if (stream->format == HAL_PIXEL_FORMAT_BLOB) {
			if (jpegStream) {
				LOG(HAL, Error)
					<< "Multiple JPEG streams are not supported";
				return -EINVAL;
			}

			jpegStream = stream;
			continue;
		}

		/*
		 * While gralloc usage flags are supposed to report usage
		 * patterns to select a suitable buffer allocation strategy, in
		 * practice they're also used to make other decisions, such as
		 * selecting the actual format for the IMPLEMENTATION_DEFINED
		 * HAL pixel format. To avoid issues, we thus have to set the
		 * GRALLOC_USAGE_HW_CAMERA_WRITE flag unconditionally, even for
		 * streams that will be produced in software.
		 */
		stream->usage |= GRALLOC_USAGE_HW_CAMERA_WRITE;

		/*
		 * If a CameraStream with the same size and format as the
		 * current stream has already been requested, associate the two.
		 */
		/*
		 * Video encoder buffers are laid out unlike the others (padded
		 * lines), so a camera with a second output writes them as a
		 * stream of their own rather than copying from a shared one.
		 * Cameras with a single output derive them all again below.
		 */
		const bool encoder = stream->usage & GRALLOC_USAGE_HW_VIDEO_ENCODER;
		auto iter = std::find_if(
			streamConfigs.begin(), streamConfigs.end(),
			[&size, &format, encoder](const Camera3StreamConfig &streamConfig) {
				const camera3_stream_t *first = streamConfig.streams[0].stream;
				return streamConfig.config.size == size &&
				       streamConfig.config.pixelFormat == format &&
				       !!(first->usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) == encoder;
			});
		if (iter != streamConfigs.end()) {
			/* Add usage to copy the buffer in streams[0] to stream. */
			iter->streams[0].stream->usage |= GRALLOC_USAGE_SW_READ_OFTEN;
			stream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;
			iter->streams.push_back({ stream, CameraStream::Type::Mapped });
			continue;
		}

		CameraStream::Type type = CameraStream::Type::Direct;
		if (capabilities_.needConversion(stream->format)) {
			type = CameraStream::Type::Internal;
			stream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;
		}

		Camera3StreamConfig streamConfig;
		streamConfig.streams = { { stream, type } };
		streamConfig.config.size = size;
		streamConfig.config.pixelFormat = format;
		if (type == CameraStream::Type::Direct)
			streamConfig.config.lumaLines = androidLumaLines(stream, format);
		streamConfigs.push_back(std::move(streamConfig));
	}

	/* Now handle the MJPEG streams, adding a new stream if required. */
	if (jpegStream) {
		CameraStream::Type type;
		int index = -1;

		/* Search for a compatible stream in the non-JPEG ones. */
		for (size_t i = 0; i < streamConfigs.size(); ++i) {
			Camera3StreamConfig &streamConfig = streamConfigs[i];
			const auto &cfg = streamConfig.config;

			/*
			 * \todo The PixelFormat must also be compatible with
			 * the encoder: raw frames aren't.
			 */
			if (cfg.size.width != jpegStream->width ||
			    cfg.size.height != jpegStream->height ||
			    PixelFormatInfo::info(cfg.pixelFormat).colourEncoding ==
				    PixelFormatInfo::ColourEncodingRAW)
				continue;

			LOG(HAL, Info)
				<< "Android JPEG stream mapped to libcamera stream " << i;

			type = CameraStream::Type::Mapped;
			index = i;

			/*
			 * The source stream will be read by software to
			 * produce the JPEG stream.
			 */
			camera3_stream_t *stream = streamConfig.streams[0].stream;
			stream->usage |= GRALLOC_USAGE_SW_READ_OFTEN;
			break;
		}

		/*
		 * Without a compatible match for JPEG encoding we must
		 * introduce a new stream to satisfy the request requirements.
		 */
		if (index < 0) {
			/*
			 * \todo The pixelFormat should be a 'best-fit' choice
			 * and may require a validation cycle. This is not yet
			 * handled, and should be considered as part of any
			 * stream configuration reworks.
			 */
			Camera3StreamConfig streamConfig;
			streamConfig.config.size.width = jpegStream->width;
			streamConfig.config.size.height = jpegStream->height;
			if (capabilities_.needConversion(HAL_PIXEL_FORMAT_BLOB))
				streamConfig.config.pixelFormat =
					capabilities_.conversionFormats(HAL_PIXEL_FORMAT_BLOB).first;
			else
				streamConfig.config.pixelFormat = formats::NV12;
			streamConfigs.push_back(std::move(streamConfig));

			LOG(HAL, Info) << "Adding " << streamConfig.config.toString()
				       << " for MJPEG support";

			type = CameraStream::Type::Internal;
			index = streamConfigs.size() - 1;
		}

		/* The JPEG stream will be produced by software. */
		jpegStream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;

		streamConfigs[index].streams.push_back({ jpegStream, type });
	}

	while (streamConfigs.size() > 1) {
		std::unique_ptr<CameraConfiguration> test = camera_->generateConfiguration();
		for (const Camera3StreamConfig &streamConfig : streamConfigs)
			test->addConfiguration(streamConfig.config);

		/*
		 * A camera that can only produce fewer streams than requested
		 * may either reject the configuration or adjust it by dropping
		 * or resizing streams. If it only drops some, derive the
		 * smallest ones until the others fit. Otherwise derive them all
		 * from one.
		 */
		CameraConfiguration::Status status = test->validate();
		bool unusable = status == CameraConfiguration::Invalid ||
				test->size() != streamConfigs.size();
		for (unsigned int i = 0; !unusable && i < test->size(); i++)
			unusable = test->at(i).size != streamConfigs[i].config.size ||
				   test->at(i).pixelFormat != streamConfigs[i].config.pixelFormat;
		if (!unusable)
			break;

		if (status != CameraConfiguration::Invalid && test->size() > 1 &&
		    test->size() < streamConfigs.size() &&
		    deriveSmallestStreamConfig(streamConfigs)) {
			LOG(HAL, Info) << "Scaling a stream down from another one";
			continue;
		}

		if (deriveCamera3StreamConfigs(streamConfigs))
			LOG(HAL, Info) << "Deriving all streams from one";
		break;
	}

	sortCamera3StreamConfigs(streamConfigs, jpegStream);
	for (const auto &streamConfig : streamConfigs)
		config->addConfiguration(streamConfig.config);

	switch (config->validate()) {
	case CameraConfiguration::Valid:
		break;
	case CameraConfiguration::Adjusted: {
		LOG(HAL, Info) << "Camera configuration adjusted";

		bool sameStreams = config->size() == streamConfigs.size();
		for (const auto &[i, cfg] : utils::enumerate(*config)) {
			LOG(HAL, Info) << " - " << cfg.toString();
			sameStreams &= cfg.size == streamConfigs[i].config.size &&
				       cfg.pixelFormat == streamConfigs[i].config.pixelFormat;
		}

		/* Let the camera pick the color space, as Android leaves it open. */
		if (sameStreams)
			break;

		return -EINVAL;
	}
	case CameraConfiguration::Invalid:
		LOG(HAL, Info) << "Camera configuration invalid";
		return -EINVAL;
	}

	for (unsigned int index = 0; index < streamConfigs.size(); index++) {
		const StreamConfiguration &cfg = config->at(index);

		CameraStream *sourceStream = nullptr;
		for (auto &stream : streamConfigs[index].streams) {
			CameraStream::Type type = stream.type;

			/*
			 * The camera can only write to Android's buffers if
			 * gralloc lays them out as the camera writes. If not,
			 * the camera writes to buffers of the HAL, copied to
			 * Android's by the YUV post-processor.
			 */
			if (type == CameraStream::Type::Direct &&
			    !androidLayoutMatches(stream.stream, cfg)) {
				LOG(HAL, Info) << "Android buffers for " << cfg.toString()
					       << " are laid out unlike the camera's:"
					       << " copying the frames";
				type = CameraStream::Type::Internal;
				stream.stream->usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;
			}

			streams_.emplace_back(this, config.get(), type,
					      stream.stream, sourceStream, index);
			stream.stream->priv = static_cast<void *>(&streams_.back());

			/*
			 * The streamConfig.streams vector contains as its first
			 * element a Direct (or Internal) stream, and then an
			 * optional set of Mapped streams derived from the
			 * Direct stream. Cache the Direct stream pointer, to
			 * be used when constructing the subsequent mapped
			 * streams.
			 */
			if (type == CameraStream::Type::Direct ||
			    type == CameraStream::Type::Internal)
				sourceStream = &streams_.back();
		}
	}

	/*
	 * Once the CameraConfiguration has been adjusted/validated
	 * it can be applied to the camera.
	 */
	int ret = camera_->configure(config.get());
	if (ret) {
		LOG(HAL, Error) << "Failed to configure camera '"
				<< camera_->id() << "'";
		return ret;
	}

	/*
	 * Configure the HAL CameraStream instances using the associated
	 * StreamConfiguration and set the number of required buffers in
	 * the Android camera3_stream_t.
	 */
	for (CameraStream &cameraStream : streams_) {
		ret = cameraStream.configure();
		if (ret) {
			LOG(HAL, Error) << "Failed to configure camera stream";
			return ret;
		}
	}

	config_ = std::move(config);
	return 0;
}

/*
 * Whether gralloc lays out buffers for an Android stream as the camera
 * writes the libcamera stream: the same strides, the planes one after the
 * other from the start, each large enough. Probed once per stream geometry
 * and usage, with a buffer allocated and freed at once. A layout gralloc
 * can't report is assumed to match, as nothing else could be done with it.
 */
bool CameraDevice::androidLayoutMatches(const camera3_stream_t *stream,
					const StreamConfiguration &cfg)
{
	const LayoutKey key{ stream->width, stream->height, stream->format,
			     stream->usage, cfg.pixelFormat.fourcc(), cfg.stride,
			     cfg.lumaLines };
	auto it = layoutMatches_.find(key);
	if (it != layoutMatches_.end())
		return it->second;

	const Size size(stream->width, stream->height);
	const PixelFormatInfo &info = PixelFormatInfo::info(cfg.pixelFormat);

	PlatformFrameBufferAllocator allocator(this);
	auto layouts = allocator.probeLayout(stream->format, size, stream->usage);

	bool matches;
	if (!layouts) {
		LOG(HAL, Warning) << "No buffer layout for " << size
				  << " " << utils::hex(stream->format)
				  << ": using Android's buffers directly";
		matches = true;
	} else if (!info.isValid() || layouts->size() != info.numPlanes() ||
		   cfg.size != size) {
		matches = false;
	} else {
		matches = true;
		unsigned int offset = 0;
		for (unsigned int i = 0; i < info.numPlanes(); i++) {
			const unsigned int stride = cfg.stride * info.stride(size.width, i, 1) /
						    info.stride(size.width, 0, 1);
			const unsigned int planeSize = info.planeSize(size.height, i, stride);
			/* Luma lines padded on request (lumaLines) */
			const unsigned int planeSpan = i == 0 && cfg.lumaLines > size.height
							       ? stride * cfg.lumaLines
							       : planeSize;
			const auto &layout = (*layouts)[i];

			if (layout.offset != offset || layout.stride != stride ||
			    layout.size < planeSize)
				matches = false;

			offset += planeSpan;
		}
	}

	layoutMatches_[key] = matches;

	return matches;
}

/*
 * The luma lines of the NV12 buffers gralloc allocates for an Android stream,
 * when it pads them past the image height (video encoder buffers), else 0.
 * Asked of the camera before validation so it can write such buffers.
 */
unsigned int CameraDevice::androidLumaLines(const camera3_stream_t *stream,
					     const PixelFormat &format)
{
	if (format != formats::NV12)
		return 0;

	const Size size(stream->width, stream->height);
	PlatformFrameBufferAllocator allocator(this);
	auto layouts = allocator.probeLayout(stream->format, size, stream->usage);
	if (!layouts || layouts->size() != 2)
		return 0;

	const auto &luma = (*layouts)[0];
	const auto &chroma = (*layouts)[1];
	if (luma.offset != 0 || !luma.stride || chroma.offset % luma.stride)
		return 0;

	const unsigned int lines = chroma.offset / luma.stride;
	return lines > size.height ? lines : 0;
}

std::unique_ptr<HALFrameBuffer>
CameraDevice::createFrameBuffer(const buffer_handle_t camera3buffer,
				PixelFormat pixelFormat, const Size &size)
{
	CameraBuffer buf(camera3buffer, pixelFormat, size, PROT_READ);
	if (!buf.isValid()) {
		LOG(HAL, Fatal) << "Failed to create CameraBuffer";
		return nullptr;
	}

	/*
	 * Gralloc gives a descriptor for each plane, usually of one and the
	 * same buffer: share it, for those who work on whole buffers.
	 */
	auto sameBuffer = [](int a, int b) {
		struct stat sa, sb;
		return !fstat(a, &sa) && !fstat(b, &sb) &&
		       sa.st_dev == sb.st_dev && sa.st_ino == sb.st_ino;
	};

	std::vector<FrameBuffer::Plane> planes(buf.numPlanes());
	for (size_t i = 0; i < buf.numPlanes(); ++i) {
		SharedFD fd;
		if (i && sameBuffer(camera3buffer->data[0], camera3buffer->data[i]))
			fd = planes[0].fd;
		else
			fd = SharedFD{ camera3buffer->data[i] };
		if (!fd.isValid()) {
			LOG(HAL, Fatal) << "No valid fd";
			return nullptr;
		}

		planes[i].fd = fd;
		planes[i].offset = buf.offset(i);
		planes[i].length = buf.size(i);
	}

	return std::make_unique<HALFrameBuffer>(planes, camera3buffer);
}

/*
 * White balance: automatic, held where it is, for a light of a known colour,
 * or the gains and the matrix of the application.
 */
void CameraDevice::processWhiteBalance(Camera3RequestDescriptor *descriptor)
{
	const CameraMetadata &settings = descriptor->settings_;
	ControlList &controls = descriptor->request_->controls();
	camera_metadata_ro_entry_t entry;

	if (settings.getEntry(ANDROID_CONTROL_AWB_MODE, &entry))
		awbMode_ = entry.data.u8[0];
	if (settings.getEntry(ANDROID_CONTROL_AWB_LOCK, &entry))
		awbLock_ = entry.data.u8[0] == ANDROID_CONTROL_AWB_LOCK_ON;

	descriptor->awbMode_ = awbMode_;
	descriptor->awbLock_ = awbLock_;

	if (controlMode_ != ANDROID_CONTROL_MODE_OFF &&
	    awbMode_ != ANDROID_CONTROL_AWB_MODE_OFF) {
		const int32_t temperature =
			CameraCapabilities::whiteBalanceTemperature(awbMode_);

		controls.set(controls::AwbEnable, !temperature && !awbLock_);
		if (temperature)
			controls.set(controls::ColourTemperature, temperature);
		return;
	}

	controls.set(controls::AwbEnable, false);

	if (!settings.getEntry(ANDROID_COLOR_CORRECTION_MODE, &entry) ||
	    entry.data.u8[0] != ANDROID_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX)
		return;

	if (settings.getEntry(ANDROID_COLOR_CORRECTION_GAINS, &entry) && entry.count == 4) {
		/* Red, the two greens, blue */
		const float *gains = entry.data.f;
		const float green = (gains[1] + gains[2]) / 2;
		if (gains[0] > 0.0f && green > 0.0f && gains[3] > 0.0f)
			controls.set(controls::ColourGains,
				     { gains[0] / green, gains[3] / green });
	}

	if (settings.getEntry(ANDROID_COLOR_CORRECTION_TRANSFORM, &entry) && entry.count == 9) {
		std::array<float, 9> matrix;
		for (const auto &[i, v] : utils::enumerate(matrix)) {
			const camera_metadata_rational_t &r = entry.data.r[i];
			v = r.denominator ? static_cast<float>(r.numerator) / r.denominator : 0.0f;
		}
		controls.set(controls::ColourCorrectionMatrix,
			     libcamera::Span<const float, 9>(matrix));
	}
}

int CameraDevice::processControls(Camera3RequestDescriptor *descriptor)
{
	const CameraMetadata &settings = descriptor->settings_;
	if (!settings.isValid())
		return 0;

	/* Translate the Android request settings to libcamera controls. */
	ControlList &controls = descriptor->request_->controls();
	camera_metadata_ro_entry_t entry;
	/*
	 * The frame rate range bounds the frame duration, and so the exposure
	 * time: a fixed range (video) keeps the frame rate, a wide one
	 * (preview, stills) lets the exposure grow in low light.
	 */
	if (settings.getEntry(ANDROID_CONTROL_AE_TARGET_FPS_RANGE, &entry) &&
	    entry.count == 2 && entry.data.i32[0] > 0 && entry.data.i32[1] > 0) {
		int64_t minDuration = 1000000 / entry.data.i32[1];
		int64_t maxDuration = 1000000 / entry.data.i32[0];
		controls.set(controls::FrameDurationLimits,
			     { minDuration, maxDuration });
	}

	/*
	 * Manual exposure: with AE off (or the control mode off) the request's
	 * exposure time, sensitivity and frame duration apply. A lock holds
	 * what auto exposure had settled on: both modes go manual without
	 * values, and the algorithm keeps the last ones.
	 */
	if (camera_->controls().count(controls::ExposureTimeMode.id()) &&
	    camera_->controls().count(controls::AnalogueGainMode.id())) {
		if (settings.getEntry(ANDROID_CONTROL_MODE, &entry))
			controlMode_ = entry.data.u8[0];
		if (settings.getEntry(ANDROID_CONTROL_AE_MODE, &entry))
			aeMode_ = entry.data.u8[0];
		if (settings.getEntry(ANDROID_CONTROL_AE_LOCK, &entry))
			aeLock_ = entry.data.u8[0] == ANDROID_CONTROL_AE_LOCK_ON;

		const bool manual = controlMode_ == ANDROID_CONTROL_MODE_OFF ||
				    aeMode_ == ANDROID_CONTROL_AE_MODE_OFF;
		if (manual) {
			controls.set(controls::ExposureTimeMode,
				     controls::ExposureTimeModeManual);
			controls.set(controls::AnalogueGainMode,
				     controls::AnalogueGainModeManual);

			if (settings.getEntry(ANDROID_SENSOR_EXPOSURE_TIME, &entry))
				controls.set(controls::ExposureTime,
					     static_cast<int32_t>(entry.data.i64[0] / 1000));

			if (settings.getEntry(ANDROID_SENSOR_SENSITIVITY, &entry))
				controls.set(controls::AnalogueGain,
					     std::max(entry.data.i32[0], 100) / 100.0f);

			if (settings.getEntry(ANDROID_SENSOR_FRAME_DURATION, &entry) &&
			    entry.data.i64[0] > 0) {
				int64_t duration = entry.data.i64[0] / 1000;
				controls.set(controls::FrameDurationLimits,
					     { duration, duration });
			}
		} else if (aeLock_) {
			controls.set(controls::ExposureTimeMode,
				     controls::ExposureTimeModeManual);
			controls.set(controls::AnalogueGainMode,
				     controls::AnalogueGainModeManual);
		} else {
			controls.set(controls::ExposureTimeMode,
				     controls::ExposureTimeModeAuto);
			controls.set(controls::AnalogueGainMode,
				     controls::AnalogueGainModeAuto);
		}

		descriptor->aeMode_ = aeMode_;
		descriptor->aeLock_ = aeLock_;
		descriptor->controlMode_ = controlMode_;
	}

	const ControlInfoMap &supported = camera_->controls();

	if (supported.count(controls::draft::StillCapture.id()) &&
	    settings.getEntry(ANDROID_CONTROL_CAPTURE_INTENT, &entry))
		controls.set(controls::draft::StillCapture,
			     entry.data.u8[0] == ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);

	if (supported.count(controls::draft::VideoCapture.id()) &&
	    settings.getEntry(ANDROID_CONTROL_CAPTURE_INTENT, &entry))
		controls.set(controls::draft::VideoCapture,
			     entry.data.u8[0] == ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_RECORD ||
			     entry.data.u8[0] == ANDROID_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT);

	if (supported.count(controls::draft::AeFlashMode.id())) {
		int32_t mode = controls::draft::AeFlashModeOff;
		if (controlMode_ != ANDROID_CONTROL_MODE_OFF) {
			if (aeMode_ == ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH)
				mode = controls::draft::AeFlashModeAuto;
			else if (aeMode_ == ANDROID_CONTROL_AE_MODE_ON_ALWAYS_FLASH)
				mode = controls::draft::AeFlashModeAlways;
		}
		controls.set(controls::draft::AeFlashMode, mode);

		/* The other modes of automatic exposure leave it alone */
		if (settings.getEntry(ANDROID_FLASH_MODE, &entry))
			flashMode_ = entry.data.u8[0];
		descriptor->flashMode_ = mode == controls::draft::AeFlashModeOff
						 ? flashMode_
						 : ANDROID_FLASH_MODE_OFF;
		controls.set(controls::draft::FlashMode,
			     static_cast<int32_t>(descriptor->flashMode_));

		if (settings.getEntry(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER, &entry) &&
		    *entry.data.u8 != ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE)
			controls.set(controls::draft::AePrecaptureTrigger,
				     static_cast<int32_t>(*entry.data.u8));
	}

	if (supported.count(controls::ExposureValue.id()) &&
	    settings.getEntry(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, &entry))
		controls.set(controls::ExposureValue,
			     static_cast<float>(entry.data.i32[0]) /
				     CameraCapabilities::kCompensationSteps);

	if (supported.count(controls::draft::AeWindows.id())) {
		std::array<Rectangle, 1> windows;
		if (settings.getEntry(ANDROID_CONTROL_AE_REGIONS, &entry) &&
		    entry.count >= 5 && entry.data.i32[4] > 0) {
			const int32_t *r = entry.data.i32;
			windows[0] = { r[0], r[1],
				       static_cast<unsigned int>(std::max(r[2] - r[0], 1)),
				       static_cast<unsigned int>(std::max(r[3] - r[1], 1)) };
		}
		controls.set(controls::draft::AeWindows,
			     libcamera::Span<const Rectangle>(windows));
	}

	if (capabilities_.manualWhiteBalance())
		processWhiteBalance(descriptor);

	if (supported.count(controls::draft::NoiseReductionMode.id()) &&
	    settings.getEntry(ANDROID_NOISE_REDUCTION_MODE, &entry))
		controls.set(controls::draft::NoiseReductionMode,
			     std::min<int32_t>(entry.data.u8[0],
					       controls::draft::NoiseReductionModeHighQuality));

	if (supported.count(controls::Sharpness.id()) &&
	    settings.getEntry(ANDROID_EDGE_MODE, &entry))
		controls.set(controls::Sharpness,
			     entry.data.u8[0] == ANDROID_EDGE_MODE_OFF ? 0.0f : 1.0f);

	if (supported.count(controls::LensShadingCorrectionEnable.id()) &&
	    settings.getEntry(ANDROID_SHADING_MODE, &entry))
		controls.set(controls::LensShadingCorrectionEnable,
			     entry.data.u8[0] != ANDROID_SHADING_MODE_OFF);

	if (supported.count(controls::draft::ToneCurve.id()) &&
	    settings.getEntry(ANDROID_TONEMAP_MODE, &entry)) {
		std::vector<float> curve;
		if (entry.data.u8[0] == ANDROID_TONEMAP_MODE_CONTRAST_CURVE)
			curve = toneCurve(settings);

		/* The camera keeps the last one */
		if (curve != toneCurve_) {
			controls.set(controls::draft::ToneCurve,
				     libcamera::Span<const float>(curve));
			toneCurve_ = std::move(curve);
		}
	}

	if (settings.getEntry(ANDROID_SCALER_CROP_REGION, &entry)) {
		/* Only set the control if the camera supports it */
		auto iter = camera_->controls().find(controls::ScalerCrop.id());
		if (iter != camera_->controls().end()) {
			const int32_t *data = entry.data.i32;
			Rectangle cropRegion{ data[0], data[1],
					      static_cast<unsigned int>(data[2]),
					      static_cast<unsigned int>(data[3]) };
			controls.set(controls::ScalerCrop, cropRegion);
		}
	}

	if (camera_->controls().find(controls::AfMode.id()) != camera_->controls().end()) {
		if (settings.getEntry(ANDROID_CONTROL_AF_MODE, &entry))
			afMode_ = entry.data.u8[0];

		int32_t mode;
		switch (afMode_) {
		case ANDROID_CONTROL_AF_MODE_OFF:
		case ANDROID_CONTROL_AF_MODE_EDOF:
			mode = controls::AfModeManual;
			break;
		case ANDROID_CONTROL_AF_MODE_AUTO:
		case ANDROID_CONTROL_AF_MODE_MACRO:
			mode = controls::AfModeAuto;
			break;
		default:
			mode = controls::AfModeContinuous;
			break;
		}
		controls.set(controls::AfMode, mode);

		/*
		 * Apps may send AF_TRIGGER_START while the mode is still
		 * continuous and switch to auto in the next request, as tap to
		 * focus commonly does. Carry the lock request over to a scan in
		 * auto mode, or the app waits for a lock that never comes.
		 */
		bool startPending = afLocked_ && mode == controls::AfModeAuto;
		if (mode != controls::AfModeContinuous)
			afLocked_ = false;
		if (startPending)
			controls.set(controls::AfTrigger, controls::AfTriggerStart);

		if (settings.getEntry(ANDROID_CONTROL_AF_TRIGGER, &entry)) {
			uint8_t trigger = entry.data.u8[0];

			if (mode == controls::AfModeAuto) {
				if (trigger == ANDROID_CONTROL_AF_TRIGGER_START)
					controls.set(controls::AfTrigger, controls::AfTriggerStart);
				else if (trigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL)
					controls.set(controls::AfTrigger, controls::AfTriggerCancel);
			} else if (mode == controls::AfModeContinuous) {
				/* START locks the continuous search, CANCEL releases it */
				if (trigger == ANDROID_CONTROL_AF_TRIGGER_START) {
					afLocked_ = true;
					controls.set(controls::AfPause, controls::AfPauseDeferred);
				} else if (trigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL) {
					afLocked_ = false;
					controls.set(controls::AfPause, controls::AfPauseResume);
				}
			}
		}

		if (settings.getEntry(ANDROID_CONTROL_AF_REGIONS, &entry) &&
		    entry.count >= 5 && entry.data.i32[4] > 0) {
			const int32_t *r = entry.data.i32;
			Rectangle window{ r[0], r[1],
					  static_cast<unsigned int>(std::max(r[2] - r[0], 1)),
					  static_cast<unsigned int>(std::max(r[3] - r[1], 1)) };
			controls.set(controls::AfMetering, controls::AfMeteringWindows);
			const std::array<Rectangle, 1> windows{ window };
			controls.set(controls::AfWindows,
				     libcamera::Span<const Rectangle>(windows));
		} else {
			controls.set(controls::AfMetering, controls::AfMeteringAuto);
		}

		if (mode == controls::AfModeManual &&
		    settings.getEntry(ANDROID_LENS_FOCUS_DISTANCE, &entry))
			controls.set(controls::LensPosition, entry.data.f[0]);

		descriptor->afMode_ = afMode_;
		descriptor->afLocked_ = afLocked_;
	}

	if (settings.getEntry(ANDROID_STATISTICS_FACE_DETECT_MODE, &entry)) {
		/* Only set the control if the camera supports it */
		auto iter = camera_->controls().find(controls::draft::FaceDetectMode.id());
		if (iter != camera_->controls().end()) {
			const uint8_t *data = entry.data.u8;
			controls.set(controls::draft::FaceDetectMode, data[0]);
		}
	}

	if (settings.getEntry(ANDROID_SENSOR_TEST_PATTERN_MODE, &entry)) {
		const int32_t data = *entry.data.i32;
		int32_t testPatternMode = controls::draft::TestPatternModeOff;
		switch (data) {
		case ANDROID_SENSOR_TEST_PATTERN_MODE_OFF:
			testPatternMode = controls::draft::TestPatternModeOff;
			break;

		case ANDROID_SENSOR_TEST_PATTERN_MODE_SOLID_COLOR:
			testPatternMode = controls::draft::TestPatternModeSolidColor;
			break;

		case ANDROID_SENSOR_TEST_PATTERN_MODE_COLOR_BARS:
			testPatternMode = controls::draft::TestPatternModeColorBars;
			break;

		case ANDROID_SENSOR_TEST_PATTERN_MODE_COLOR_BARS_FADE_TO_GRAY:
			testPatternMode = controls::draft::TestPatternModeColorBarsFadeToGray;
			break;

		case ANDROID_SENSOR_TEST_PATTERN_MODE_PN9:
			testPatternMode = controls::draft::TestPatternModePn9;
			break;

		case ANDROID_SENSOR_TEST_PATTERN_MODE_CUSTOM1:
			testPatternMode = controls::draft::TestPatternModeCustom1;
			break;

		default:
			LOG(HAL, Error)
				<< "Unknown test pattern mode: " << data;

			return -EINVAL;
		}

		controls.set(controls::draft::TestPatternMode, testPatternMode);
	}

	return 0;
}

void CameraDevice::abortRequest(Camera3RequestDescriptor *descriptor) const
{
	notifyError(descriptor->frameNumber_, nullptr, CAMERA3_MSG_ERROR_REQUEST);

	for (auto &buffer : descriptor->buffers_)
		buffer.status = Camera3RequestDescriptor::Status::Error;

	descriptor->status_ = Camera3RequestDescriptor::Status::Error;
}

bool CameraDevice::isValidRequest(camera3_capture_request_t *camera3Request) const
{
	if (!camera3Request) {
		LOG(HAL, Error) << "No capture request provided";
		return false;
	}

	if (!camera3Request->num_output_buffers ||
	    !camera3Request->output_buffers) {
		LOG(HAL, Error) << "No output buffers provided";
		return false;
	}

	/* configureStreams() has not been called or has failed. */
	if (streams_.empty() || !config_) {
		LOG(HAL, Error) << "No stream is configured";
		return false;
	}

	for (uint32_t i = 0; i < camera3Request->num_output_buffers; i++) {
		const camera3_stream_buffer_t &outputBuffer =
			camera3Request->output_buffers[i];
		if (!outputBuffer.buffer || !(*outputBuffer.buffer)) {
			LOG(HAL, Error) << "Invalid native handle";
			return false;
		}

		const native_handle_t *handle = *outputBuffer.buffer;
		constexpr int kNativeHandleMaxFds = 1024;
		if (handle->numFds < 0 || handle->numFds > kNativeHandleMaxFds) {
			LOG(HAL, Error)
				<< "Invalid number of fds (" << handle->numFds
				<< ") in buffer " << i;
			return false;
		}

		constexpr int kNativeHandleMaxInts = 1024;
		if (handle->numInts < 0 || handle->numInts > kNativeHandleMaxInts) {
			LOG(HAL, Error)
				<< "Invalid number of ints (" << handle->numInts
				<< ") in buffer " << i;
			return false;
		}

		const camera3_stream *camera3Stream = outputBuffer.stream;
		if (!camera3Stream)
			return false;

		const CameraStream *cameraStream =
			static_cast<CameraStream *>(camera3Stream->priv);

		auto found = std::find_if(streams_.begin(), streams_.end(),
					  [cameraStream](const CameraStream &stream) {
						  return &stream == cameraStream;
					  });
		if (found == streams_.end()) {
			LOG(HAL, Error)
				<< "No corresponding configured stream found";
			return false;
		}
	}

	return true;
}

int CameraDevice::processCaptureRequest(camera3_capture_request_t *camera3Request)
{
	if (!isValidRequest(camera3Request))
		return -EINVAL;

	/*
	 * Save the request descriptors for use at completion time.
	 * The descriptor and the associated memory reserved here are freed
	 * at request complete time.
	 */
	auto descriptor = std::make_unique<Camera3RequestDescriptor>(camera_.get(),
								     camera3Request);

	/*
	 * \todo The Android request model is incremental, settings passed in
	 * previous requests are to be effective until overridden explicitly in
	 * a new request. Do we need to cache settings incrementally here, or is
	 * it handled by the Android camera service ?
	 */
	if (camera3Request->settings)
		lastSettings_ = camera3Request->settings;

	descriptor->settings_ = lastSettings_;

	LOG(HAL, Debug) << "Queueing request " << descriptor->request_->cookie()
			<< " with " << descriptor->buffers_.size() << " streams";

	/*
	 * Process all the Direct and Internal streams first, they map directly
	 * to a libcamera stream. Streams of type Mapped will be handled later.
	 *
	 * Collect the CameraStream associated to each requested capture stream.
	 * Since requestedStreams is an std:set<>, no duplications can happen.
	 */
	std::set<CameraStream *> requestedStreams;
	for (const auto &[i, buffer] : utils::enumerate(descriptor->buffers_)) {
		CameraStream *cameraStream = buffer.stream;
		camera3_stream_t *camera3Stream = cameraStream->camera3Stream();

		std::stringstream ss;
		ss << i << " - (" << camera3Stream->width << "x"
		   << camera3Stream->height << ")"
		   << "[" << utils::hex(camera3Stream->format) << "] -> "
		   << "(" << cameraStream->configuration().size << ")["
		   << cameraStream->configuration().pixelFormat << "]";

		/*
		 * Inspect the camera stream type, create buffers opportunely
		 * and add them to the Request if required.
		 */
		FrameBuffer *frameBuffer = nullptr;
		UniqueFD acquireFence;

		MutexLocker lock(descriptor->streamsProcessMutex_);

		switch (cameraStream->type()) {
		case CameraStream::Type::Mapped:
			/* Mapped streams will be handled in the next loop. */
			continue;

		case CameraStream::Type::Direct:
			/*
			 * Create a libcamera buffer using the dmabuf
			 * descriptors of the camera3Buffer for each stream and
			 * associate it with the Camera3RequestDescriptor for
			 * lifetime management only.
			 */
			buffer.frameBuffer =
				createFrameBuffer(*buffer.camera3Buffer,
						  cameraStream->configuration().pixelFormat,
						  cameraStream->configuration().size);
			frameBuffer = buffer.frameBuffer.get();
			acquireFence = std::move(buffer.fence);
			LOG(HAL, Debug) << ss.str() << " (direct)";
			break;

		case CameraStream::Type::Internal:
			/*
			 * Get the frame buffer from the CameraStream internal
			 * buffer pool.
			 *
			 * The buffer has to be returned to the CameraStream
			 * once it has been processed.
			 */
			frameBuffer = cameraStream->getBuffer();
			buffer.internalBuffer = frameBuffer;
			LOG(HAL, Debug) << ss.str() << " (internal)";

			descriptor->pendingStreamsToProcess_.insert(
				{ cameraStream, &buffer });
			break;
		}

		if (!frameBuffer) {
			LOG(HAL, Error) << "Failed to create frame buffer";
			return -ENOMEM;
		}

		auto fence = std::make_unique<Fence>(std::move(acquireFence));
		descriptor->request_->addBuffer(cameraStream->stream(),
						frameBuffer, std::move(fence));

		requestedStreams.insert(cameraStream);
	}

	/*
	 * Now handle the Mapped streams. If no buffer has been added for them
	 * because their corresponding direct source stream is not part of this
	 * particular request, add one here.
	 */
	for (const auto &[i, buffer] : utils::enumerate(descriptor->buffers_)) {
		CameraStream *cameraStream = buffer.stream;
		camera3_stream_t *camera3Stream = cameraStream->camera3Stream();

		if (cameraStream->type() != CameraStream::Type::Mapped)
			continue;

		LOG(HAL, Debug) << i << " - (" << camera3Stream->width << "x"
				<< camera3Stream->height << ")"
				<< "[" << utils::hex(camera3Stream->format) << "] -> "
				<< "(" << cameraStream->configuration().size << ")["
				<< cameraStream->configuration().pixelFormat << "]"
				<< " (mapped)";

		MutexLocker lock(descriptor->streamsProcessMutex_);
		descriptor->pendingStreamsToProcess_.insert({ cameraStream, &buffer });

		/*
		 * Make sure the CameraStream this stream is mapped on has been
		 * added to the request.
		 */
		CameraStream *sourceStream = cameraStream->sourceStream();
		ASSERT(sourceStream);
		if (requestedStreams.find(sourceStream) != requestedStreams.end())
			continue;

		/*
		 * If that's not the case, we need to add a buffer to the request
		 * for this stream.
		 */
		FrameBuffer *frameBuffer = cameraStream->getBuffer();
		buffer.internalBuffer = frameBuffer;

		descriptor->request_->addBuffer(sourceStream->stream(),
						frameBuffer);

		requestedStreams.insert(sourceStream);
	}

	/*
	 * Translate controls from Android to libcamera and queue the request
	 * to the camera.
	 */
	int ret = processControls(descriptor.get());
	if (ret)
		return ret;

	/*
	 * If flush is in progress set the request status to error and place it
	 * on the queue to be later completed. If the camera has been stopped we
	 * have to re-start it to be able to process the request.
	 */
	MutexLocker stateLock(stateMutex_);

	if (state_ == State::Flushing) {
		Camera3RequestDescriptor *rawDescriptor = descriptor.get();
		{
			MutexLocker descriptorsLock(descriptorsMutex_);
			descriptors_.push(std::move(descriptor));
		}
		abortRequest(rawDescriptor);
		completeDescriptor(rawDescriptor);

		return 0;
	}

	if (state_ == State::Stopped) {
		ret = camera_->start();
		if (ret) {
			LOG(HAL, Error) << "Failed to start camera";
			return ret;
		}

		state_ = State::Running;
	}

	Request *request = descriptor->request_.get();

	{
		MutexLocker descriptorsLock(descriptorsMutex_);
		descriptors_.push(std::move(descriptor));
	}

	camera_->queueRequest(request);

	return 0;
}

void CameraDevice::requestComplete(Request *request)
{
	Camera3RequestDescriptor *descriptor =
		reinterpret_cast<Camera3RequestDescriptor *>(request->cookie());

	/*
	 * Prepare the capture result for the Android camera stack.
	 *
	 * The buffer status is set to Success and later changed to Error if
	 * post-processing/compression fails.
	 */
	for (auto &buffer : descriptor->buffers_) {
		CameraStream *stream = buffer.stream;

		/*
		 * Streams of type Direct have been queued to the
		 * libcamera::Camera and their acquire fences have
		 * already been waited on by the library.
		 *
		 * Acquire fences of streams of type Internal and Mapped
		 * will be handled during post-processing.
		 */
		if (stream->type() == CameraStream::Type::Direct) {
			/* If handling of the fence has failed restore buffer.fence. */
			std::unique_ptr<Fence> fence = buffer.frameBuffer->releaseFence();
			if (fence)
				buffer.fence = fence->release();
		}
		buffer.status = Camera3RequestDescriptor::Status::Success;
	}

	/*
	 * If the Request has failed, abort the request by notifying the error
	 * and complete the request with all buffers in error state.
	 */
	if (request->status() != Request::RequestComplete) {
		/* The requests that are left when the camera stops are no error */
		if (request->status() == Request::RequestCancelled)
			LOG(HAL, Debug) << "Request " << request->cookie()
					<< " cancelled";
		else
			LOG(HAL, Error) << "Request " << request->cookie()
					<< " not successfully completed: "
					<< request->status();

		abortRequest(descriptor);
		completeDescriptor(descriptor);

		return;
	}

	/*
	 * Notify shutter as soon as we have verified we have a valid request.
	 *
	 * \todo The shutter event notification should be sent to the framework
	 * as soon as possible, earlier than request completion time.
	 */
	uint64_t sensorTimestamp = static_cast<uint64_t>(request->metadata()
								 .get(controls::SensorTimestamp)
								 .value_or(0));
	notifyShutter(descriptor->frameNumber_, sensorTimestamp);

	LOG(HAL, Debug) << "Request " << request->cookie() << " completed with "
			<< descriptor->request_->buffers().size() << " streams";

	/*
	 * Generate the metadata associated with the captured buffers.
	 *
	 * Notify if the metadata generation has failed, but continue processing
	 * buffers and return an empty metadata pack.
	 */
	descriptor->resultMetadata_ = getResultMetadata(*descriptor);
	if (!descriptor->resultMetadata_) {
		notifyError(descriptor->frameNumber_, nullptr, CAMERA3_MSG_ERROR_RESULT);

		/*
		 * The camera framework expects an empty metadata pack on error.
		 *
		 * \todo Check that the post-processor code handles this situation
		 * correctly.
		 */
		descriptor->resultMetadata_ = std::make_unique<CameraMetadata>(0, 0);
	}

	/*
	 * Drop frames the pipeline marks as unfit for display, unless the
	 * request also has streams generated from them, such as a still.
	 */
	if (descriptor->pendingStreamsToProcess_.empty()) {
		for (auto &buffer : descriptor->buffers_) {
			if (buffer.stream->type() != CameraStream::Type::Direct ||
			    buffer.frameBuffer->metadata().status !=
				    FrameMetadata::FrameStartup)
				continue;

			LOG(HAL, Debug) << "Dropping startup frame "
					<< descriptor->frameNumber_;
			buffer.status = Camera3RequestDescriptor::Status::Error;
			notifyError(descriptor->frameNumber_,
				    buffer.stream->camera3Stream(),
				    CAMERA3_MSG_ERROR_BUFFER);
		}
	}

	/* Handle post-processing. */
	MutexLocker locker(descriptor->streamsProcessMutex_);

	/*
	 * Queue all the post-processing streams request at once. The completion
	 * slot streamProcessingComplete() can only execute when we are out
	 * this critical section. This helps to handle synchronous errors here
	 * itself.
	 */
	auto iter = descriptor->pendingStreamsToProcess_.begin();
	while (iter != descriptor->pendingStreamsToProcess_.end()) {
		CameraStream *stream = iter->first;
		Camera3RequestDescriptor::StreamBuffer *buffer = iter->second;

		FrameBuffer *src = request->findBuffer(stream->stream());
		if (!src) {
			LOG(HAL, Error) << "Failed to find a source stream buffer";
			setBufferStatus(*buffer, Camera3RequestDescriptor::Status::Error);
			iter = descriptor->pendingStreamsToProcess_.erase(iter);
			continue;
		}

		buffer->srcBuffer = src;

		++iter;
		int ret = stream->process(buffer);
		if (ret) {
			setBufferStatus(*buffer, Camera3RequestDescriptor::Status::Error);
			descriptor->pendingStreamsToProcess_.erase(stream);

			/*
			 * If the framebuffer is internal to CameraStream return
			 * it back now that we're done processing it.
			 */
			if (buffer->internalBuffer)
				stream->putBuffer(buffer->internalBuffer);
		}
	}

	if (descriptor->pendingStreamsToProcess_.empty()) {
		locker.unlock();
		completeDescriptor(descriptor);
	}
}

/**
 * \brief Complete the Camera3RequestDescriptor
 * \param[in] descriptor The Camera3RequestDescriptor that has completed
 *
 * The function marks the Camera3RequestDescriptor as 'complete'. It shall be
 * called when all the streams in the Camera3RequestDescriptor have completed
 * capture (or have been generated via post-processing) and the request is ready
 * to be sent back to the framework.
 *
 * \context This function is \threadsafe.
 */
void CameraDevice::completeDescriptor(Camera3RequestDescriptor *descriptor)
{
	MutexLocker lock(descriptorsMutex_);
	descriptor->complete_ = true;

	sendCaptureResults();
}

/**
 * \brief Sequentially send capture results to the framework
 *
 * Iterate over the descriptors queue to send completed descriptors back to the
 * framework, in the same order as they have been queued. For each complete
 * descriptor, populate a locally-scoped camera3_capture_result_t from the
 * descriptor, send the capture result back by calling the
 * process_capture_result() callback, and remove the descriptor from the queue.
 * Stop iterating if the descriptor at the front of the queue is not complete.
 *
 * This function should never be called directly in the codebase. Use
 * completeDescriptor() instead.
 */
void CameraDevice::sendCaptureResults()
{
	while (!descriptors_.empty() && !descriptors_.front()->isPending()) {
		auto descriptor = std::move(descriptors_.front());
		descriptors_.pop();

		camera3_capture_result_t captureResult = {};

		captureResult.frame_number = descriptor->frameNumber_;

		if (descriptor->resultMetadata_)
			captureResult.result =
				descriptor->resultMetadata_->getMetadata();

		std::vector<camera3_stream_buffer_t> resultBuffers;
		resultBuffers.reserve(descriptor->buffers_.size());

		for (auto &buffer : descriptor->buffers_) {
			camera3_buffer_status status = CAMERA3_BUFFER_STATUS_ERROR;

			if (buffer.status == Camera3RequestDescriptor::Status::Success)
				status = CAMERA3_BUFFER_STATUS_OK;

			/*
			 * Pass the buffer fence back to the camera framework as
			 * a release fence. This instructs the framework to wait
			 * on the acquire fence in case we haven't done so
			 * ourselves for any reason.
			 */
			resultBuffers.push_back({ buffer.stream->camera3Stream(),
						  buffer.camera3Buffer, status,
						  -1, buffer.fence.release() });
		}

		captureResult.num_output_buffers = resultBuffers.size();
		captureResult.output_buffers = resultBuffers.data();

		if (descriptor->status_ == Camera3RequestDescriptor::Status::Success)
			captureResult.partial_result = 1;

		callbacks_->process_capture_result(callbacks_, &captureResult);
	}
}

void CameraDevice::setBufferStatus(Camera3RequestDescriptor::StreamBuffer &streamBuffer,
				   Camera3RequestDescriptor::Status status)
{
	streamBuffer.status = status;
	if (status != Camera3RequestDescriptor::Status::Success) {
		notifyError(streamBuffer.request->frameNumber_,
			    streamBuffer.stream->camera3Stream(),
			    CAMERA3_MSG_ERROR_BUFFER);

		/* Also set error status on entire request descriptor. */
		streamBuffer.request->status_ =
			Camera3RequestDescriptor::Status::Error;
	}
}

/**
 * \brief Handle post-processing completion of a stream in a capture request
 * \param[in] streamBuffer The StreamBuffer for which processing is complete
 * \param[in] status Stream post-processing status
 *
 * This function is called from the post-processor's thread whenever a camera
 * stream has finished post processing. The corresponding entry is dropped from
 * the descriptor's pendingStreamsToProcess_ map.
 *
 * If the pendingStreamsToProcess_ map is then empty, all streams requiring to
 * be generated from post-processing have been completed. Mark the descriptor as
 * complete using completeDescriptor() in that case.
 */
void CameraDevice::streamProcessingComplete(Camera3RequestDescriptor::StreamBuffer *streamBuffer,
					    Camera3RequestDescriptor::Status status)
{
	setBufferStatus(*streamBuffer, status);

	/*
	 * If the framebuffer is internal to CameraStream return it back now
	 * that we're done processing it.
	 */
	if (streamBuffer->internalBuffer)
		streamBuffer->stream->putBuffer(streamBuffer->internalBuffer);

	Camera3RequestDescriptor *request = streamBuffer->request;

	{
		MutexLocker locker(request->streamsProcessMutex_);

		request->pendingStreamsToProcess_.erase(streamBuffer->stream);
		if (!request->pendingStreamsToProcess_.empty())
			return;
	}

	completeDescriptor(streamBuffer->request);
}

std::string CameraDevice::logPrefix() const
{
	return "'" + camera_->id() + "'";
}

void CameraDevice::notifyShutter(uint32_t frameNumber, uint64_t timestamp)
{
	camera3_notify_msg_t notify = {};

	notify.type = CAMERA3_MSG_SHUTTER;
	notify.message.shutter.frame_number = frameNumber;
	notify.message.shutter.timestamp = timestamp;

	callbacks_->notify(callbacks_, &notify);
}

void CameraDevice::notifyError(uint32_t frameNumber, camera3_stream_t *stream,
			       camera3_error_msg_code code) const
{
	camera3_notify_msg_t notify = {};

	notify.type = CAMERA3_MSG_ERROR;
	notify.message.error.error_stream = stream;
	notify.message.error.frame_number = frameNumber;
	notify.message.error.error_code = code;

	callbacks_->notify(callbacks_, &notify);
}

/*
 * Produce a set of fixed result metadata.
 */
std::unique_ptr<CameraMetadata>
CameraDevice::getResultMetadata(const Camera3RequestDescriptor &descriptor) const
{
	const ControlList &metadata = descriptor.request_->metadata();
	const CameraMetadata &settings = descriptor.settings_;
	camera_metadata_ro_entry_t entry;
	bool found;

	/*
	 * \todo Keep this in sync with the actual number of entries.
	 * Currently: 41 entries, 157 bytes
	 *
	 * Reserve more space for the JPEG metadata set by the post-processor.
	 * Currently:
	 * ANDROID_JPEG_GPS_COORDINATES (double x 3) = 24 bytes
	 * ANDROID_JPEG_GPS_PROCESSING_METHOD (byte x 32) = 32 bytes
	 * ANDROID_JPEG_GPS_TIMESTAMP (int64) = 8 bytes
	 * ANDROID_JPEG_SIZE (int32_t) = 4 bytes
	 * ANDROID_JPEG_QUALITY (byte) = 1 byte
	 * ANDROID_JPEG_ORIENTATION (int32_t) = 4 bytes
	 * ANDROID_JPEG_THUMBNAIL_QUALITY (byte) = 1 byte
	 * ANDROID_JPEG_THUMBNAIL_SIZE (int32 x 2) = 8 bytes
	 * Total bytes for JPEG metadata: 82
	 */
	std::unique_ptr<CameraMetadata> resultMetadata =
		std::make_unique<CameraMetadata>(110, 6000);
	if (!resultMetadata->isValid()) {
		LOG(HAL, Error) << "Failed to allocate result metadata";
		return nullptr;
	}

	/*
	 * \todo The value of the results metadata copied from the settings
	 * will have to be passed to the libcamera::Camera and extracted
	 * from libcamera::Request::metadata.
	 */

	uint8_t value = ANDROID_COLOR_CORRECTION_ABERRATION_MODE_OFF;
	resultMetadata->addEntry(ANDROID_COLOR_CORRECTION_ABERRATION_MODE,
				 value);

	/* The settings the camera follows, as they were asked for */
	auto echo = [&](uint32_t tag, uint8_t fallback) {
		value = settings.getEntry(tag, &entry) ? *entry.data.u8 : fallback;
		resultMetadata->addEntry(tag, value);
		return value;
	};

	echo(ANDROID_CONTROL_AE_ANTIBANDING_MODE, ANDROID_CONTROL_AE_ANTIBANDING_MODE_AUTO);

	const ControlInfoMap &supported = camera_->controls();
	int32_t value32 = 0;
	if (supported.count(controls::ExposureValue.id()) &&
	    settings.getEntry(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, &entry))
		value32 = *entry.data.i32;
	resultMetadata->addEntry(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION,
				 value32);

	if (supported.count(controls::draft::AeWindows.id()) &&
	    settings.getEntry(ANDROID_CONTROL_AE_REGIONS, &entry))
		resultMetadata->addEntry(ANDROID_CONTROL_AE_REGIONS, entry.data.i32, entry.count);

	value = descriptor.aeLock_ ? ANDROID_CONTROL_AE_LOCK_ON :
				     ANDROID_CONTROL_AE_LOCK_OFF;
	resultMetadata->addEntry(ANDROID_CONTROL_AE_LOCK, value);

	value = descriptor.aeMode_;
	resultMetadata->addEntry(ANDROID_CONTROL_AE_MODE, value);

	if (settings.getEntry(ANDROID_CONTROL_AE_TARGET_FPS_RANGE, &entry))
		/*
		 * \todo Retrieve the AE FPS range from the libcamera metadata.
		 * As libcamera does not support that control, as a temporary
		 * workaround return what the framework asked.
		 */
		resultMetadata->addEntry(ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
					 entry.data.i32, 2);

	found = settings.getEntry(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER, &entry);
	value = found ? *entry.data.u8 :
			(uint8_t)ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE;
	resultMetadata->addEntry(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER, value);

	const auto &aeFlash = metadata.get(controls::draft::AeFlashState);
	if (descriptor.controlMode_ == ANDROID_CONTROL_MODE_OFF ||
	    descriptor.aeMode_ == ANDROID_CONTROL_AE_MODE_OFF)
		value = ANDROID_CONTROL_AE_STATE_INACTIVE;
	else if (aeFlash == controls::draft::AeFlashStateMetering)
		value = ANDROID_CONTROL_AE_STATE_PRECAPTURE;
	else if (descriptor.aeLock_)
		value = ANDROID_CONTROL_AE_STATE_LOCKED;
	else if (aeFlash == controls::draft::AeFlashStateNeeded &&
		 descriptor.aeMode_ == ANDROID_CONTROL_AE_MODE_ON_AUTO_FLASH)
		value = ANDROID_CONTROL_AE_STATE_FLASH_REQUIRED;
	else
		value = ANDROID_CONTROL_AE_STATE_CONVERGED;
	resultMetadata->addEntry(ANDROID_CONTROL_AE_STATE, value);

	const auto &afState = metadata.get(controls::AfState);
	value = afState ? descriptor.afMode_ : (uint8_t)ANDROID_CONTROL_AF_MODE_OFF;
	resultMetadata->addEntry(ANDROID_CONTROL_AF_MODE, value);

	value = ANDROID_CONTROL_AF_STATE_INACTIVE;
	if (afState) {
		bool continuous = descriptor.afMode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE ||
				  descriptor.afMode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
		bool autoMode = descriptor.afMode_ == ANDROID_CONTROL_AF_MODE_AUTO ||
				descriptor.afMode_ == ANDROID_CONTROL_AF_MODE_MACRO;

		if (continuous && descriptor.afLocked_) {
			switch (*afState) {
			case controls::AfStateFocused:
				value = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
				break;
			case controls::AfStateFailed:
				value = ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
				break;
			default:
				value = ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
				break;
			}
		} else if (continuous) {
			switch (*afState) {
			case controls::AfStateScanning:
				value = ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
				break;
			case controls::AfStateFocused:
				value = ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED;
				break;
			case controls::AfStateFailed:
				value = ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
				break;
			default:
				break;
			}
		} else if (autoMode) {
			switch (*afState) {
			case controls::AfStateScanning:
				value = ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN;
				break;
			case controls::AfStateFocused:
				value = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
				break;
			case controls::AfStateFailed:
				value = ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
				break;
			default:
				break;
			}
		}
	}
	resultMetadata->addEntry(ANDROID_CONTROL_AF_STATE, value);

	found = settings.getEntry(ANDROID_CONTROL_AF_TRIGGER, &entry);
	value = found ? *entry.data.u8 : (uint8_t)ANDROID_CONTROL_AF_TRIGGER_IDLE;
	resultMetadata->addEntry(ANDROID_CONTROL_AF_TRIGGER, value);

	if (afState && settings.getEntry(ANDROID_CONTROL_AF_REGIONS, &entry))
		resultMetadata->addEntry(ANDROID_CONTROL_AF_REGIONS, entry.data.i32, entry.count);

	const auto &lensPosition = metadata.get(controls::LensPosition);
	if (lensPosition)
		resultMetadata->addEntry(ANDROID_LENS_FOCUS_DISTANCE, *lensPosition);

	value = descriptor.awbMode_;
	resultMetadata->addEntry(ANDROID_CONTROL_AWB_MODE, value);

	value = descriptor.awbLock_ ? ANDROID_CONTROL_AWB_LOCK_ON :
				      ANDROID_CONTROL_AWB_LOCK_OFF;
	resultMetadata->addEntry(ANDROID_CONTROL_AWB_LOCK, value);

	if (descriptor.controlMode_ == ANDROID_CONTROL_MODE_OFF ||
	    descriptor.awbMode_ != ANDROID_CONTROL_AWB_MODE_AUTO)
		value = ANDROID_CONTROL_AWB_STATE_INACTIVE;
	else if (descriptor.awbLock_)
		value = ANDROID_CONTROL_AWB_STATE_LOCKED;
	else
		value = ANDROID_CONTROL_AWB_STATE_CONVERGED;
	resultMetadata->addEntry(ANDROID_CONTROL_AWB_STATE, value);

	/* What the white balance is and what it makes of the colours */
	const auto &colourGains = metadata.get(controls::ColourGains);
	const auto &colourMatrix = metadata.get(controls::ColourCorrectionMatrix);
	if (capabilities_.manualWhiteBalance() && colourGains && colourMatrix) {
		echo(ANDROID_COLOR_CORRECTION_MODE, ANDROID_COLOR_CORRECTION_MODE_FAST);

		const float gains[] = { (*colourGains)[0], 1.0f, 1.0f, (*colourGains)[1] };
		resultMetadata->addEntry(ANDROID_COLOR_CORRECTION_GAINS, gains);

		constexpr int32_t denominator = 10000;
		std::vector<camera_metadata_rational_t> matrix;
		for (float v : *colourMatrix)
			matrix.push_back({ static_cast<int32_t>(std::lround(v * denominator)),
					   denominator });
		resultMetadata->addEntry(ANDROID_COLOR_CORRECTION_TRANSFORM, matrix);

		/* White as the sensor sees it, the brightest colour at one */
		const float red = 1.0f / std::max(gains[0], 0.01f);
		const float blue = 1.0f / std::max(gains[3], 0.01f);
		const float brightest = std::max({ red, 1.0f, blue });
		std::vector<camera_metadata_rational_t> neutral;
		for (float v : { red, 1.0f, blue })
			neutral.push_back({ static_cast<int32_t>(std::lround(v / brightest * denominator)),
					    denominator });
		resultMetadata->addEntry(ANDROID_SENSOR_NEUTRAL_COLOR_POINT, neutral);
	}

	echo(ANDROID_CONTROL_CAPTURE_INTENT, ANDROID_CONTROL_CAPTURE_INTENT_PREVIEW);

	value = ANDROID_CONTROL_EFFECT_MODE_OFF;
	resultMetadata->addEntry(ANDROID_CONTROL_EFFECT_MODE, value);

	value = descriptor.controlMode_;
	resultMetadata->addEntry(ANDROID_CONTROL_MODE, value);

	value = ANDROID_CONTROL_SCENE_MODE_DISABLED;
	resultMetadata->addEntry(ANDROID_CONTROL_SCENE_MODE, value);

	value = ANDROID_CONTROL_VIDEO_STABILIZATION_MODE_OFF;
	resultMetadata->addEntry(ANDROID_CONTROL_VIDEO_STABILIZATION_MODE, value);

	value = descriptor.flashMode_;
	resultMetadata->addEntry(ANDROID_FLASH_MODE, value);

	/* The values of the control are those of Android */
	const auto &flashState = metadata.get(controls::draft::FlashState);
	if (!flashState)
		value = ANDROID_FLASH_STATE_UNAVAILABLE;
	else if (descriptor.flashMode_ == ANDROID_FLASH_MODE_TORCH)
		value = ANDROID_FLASH_STATE_FIRED;
	else
		value = *flashState;
	resultMetadata->addEntry(ANDROID_FLASH_STATE, value);

	resultMetadata->addEntry(ANDROID_LENS_APERTURE, capabilities_.aperture());
	resultMetadata->addEntry(ANDROID_LENS_FOCAL_LENGTH, capabilities_.focalLength());

	value = afState && *afState == controls::AfStateScanning
			? (uint8_t)ANDROID_LENS_STATE_MOVING
			: (uint8_t)ANDROID_LENS_STATE_STATIONARY;
	resultMetadata->addEntry(ANDROID_LENS_STATE, value);

	value = ANDROID_LENS_OPTICAL_STABILIZATION_MODE_OFF;
	resultMetadata->addEntry(ANDROID_LENS_OPTICAL_STABILIZATION_MODE,
				 value);

	value32 = ANDROID_SENSOR_TEST_PATTERN_MODE_OFF;
	resultMetadata->addEntry(ANDROID_SENSOR_TEST_PATTERN_MODE, value32);

	if (settings.getEntry(ANDROID_STATISTICS_FACE_DETECT_MODE, &entry))
		resultMetadata->addEntry(ANDROID_STATISTICS_FACE_DETECT_MODE,
					 entry.data.u8, 1);

	const auto &shadingMap = metadata.get(controls::draft::LensShadingMap);
	if (shadingMap && !shadingMap->empty()) {
		echo(ANDROID_SHADING_MODE, ANDROID_SHADING_MODE_FAST);
		if (echo(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE,
			 ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF) ==
		    ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_ON)
			resultMetadata->addEntry(ANDROID_STATISTICS_LENS_SHADING_MAP,
						 shadingMap->data(), shadingMap->size());
	} else {
		value = ANDROID_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
		resultMetadata->addEntry(ANDROID_STATISTICS_LENS_SHADING_MAP_MODE, value);
	}

	if (supported.count(controls::draft::ToneCurve.id()) &&
	    echo(ANDROID_TONEMAP_MODE, ANDROID_TONEMAP_MODE_FAST) ==
		    ANDROID_TONEMAP_MODE_CONTRAST_CURVE) {
		for (uint32_t tag : { ANDROID_TONEMAP_CURVE_RED, ANDROID_TONEMAP_CURVE_GREEN,
				      ANDROID_TONEMAP_CURVE_BLUE }) {
			if (settings.getEntry(tag, &entry))
				resultMetadata->addEntry(tag, entry.data.f, entry.count);
		}
	}

	value = ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE_OFF;
	resultMetadata->addEntry(ANDROID_STATISTICS_HOT_PIXEL_MAP_MODE, value);

	value = ANDROID_STATISTICS_SCENE_FLICKER_NONE;
	resultMetadata->addEntry(ANDROID_STATISTICS_SCENE_FLICKER, value);

	if (supported.count(controls::draft::NoiseReductionMode.id())) {
		echo(ANDROID_NOISE_REDUCTION_MODE, ANDROID_NOISE_REDUCTION_MODE_FAST);
	} else {
		value = ANDROID_NOISE_REDUCTION_MODE_OFF;
		resultMetadata->addEntry(ANDROID_NOISE_REDUCTION_MODE, value);
	}

	if (supported.count(controls::Sharpness.id()))
		echo(ANDROID_EDGE_MODE, ANDROID_EDGE_MODE_FAST);

	value = ANDROID_DISTORTION_CORRECTION_MODE_OFF;
	resultMetadata->addEntry(ANDROID_DISTORTION_CORRECTION_MODE, value);

	/* 33.3 msec */
	const int64_t rolling_shutter_skew = 33300000;
	resultMetadata->addEntry(ANDROID_SENSOR_ROLLING_SHUTTER_SKEW,
				 rolling_shutter_skew);

	/* Add metadata tags reported by libcamera. */
	const int64_t timestamp = metadata.get(controls::SensorTimestamp).value_or(0);
	resultMetadata->addEntry(ANDROID_SENSOR_TIMESTAMP, timestamp);

	const auto &pipelineDepth = metadata.get(controls::draft::PipelineDepth);
	if (pipelineDepth)
		resultMetadata->addEntry(ANDROID_REQUEST_PIPELINE_DEPTH,
					 *pipelineDepth);

	const auto &exposureTime = metadata.get(controls::ExposureTime);
	if (exposureTime)
		resultMetadata->addEntry(ANDROID_SENSOR_EXPOSURE_TIME,
					 *exposureTime * 1000ULL);

	/* ISO 100 at unity gain, as the sensitivity range advertises */
	const auto &analogueGain = metadata.get(controls::AnalogueGain);
	if (analogueGain) {
		const auto &digitalGain = metadata.get(controls::DigitalGain);
		float gain = *analogueGain * (digitalGain ? *digitalGain : 1.0f);
		int32_t sensitivity = std::lround(gain * 100.0f);
		resultMetadata->addEntry(ANDROID_SENSOR_SENSITIVITY, sensitivity);

		/* All of the gain is in the sensitivity */
		const int32_t boost = 100;
		resultMetadata->addEntry(ANDROID_CONTROL_POST_RAW_SENSITIVITY_BOOST, boost);

		/* Variance of the raw frames, in proportion to the signal and fixed */
		const std::array<double, 3> &noise = capabilities_.noise();
		if (noise[0] > 0.0) {
			std::vector<double> profile;
			for (unsigned int i = 0; i < 4; i++) {
				profile.push_back(noise[0] * *analogueGain);
				profile.push_back(noise[1] * *analogueGain * *analogueGain +
						  noise[2]);
			}
			resultMetadata->addEntry(ANDROID_SENSOR_NOISE_PROFILE, profile);
		}
	}

	const auto &frameDuration = metadata.get(controls::FrameDuration);
	if (frameDuration)
		resultMetadata->addEntry(ANDROID_SENSOR_FRAME_DURATION,
					 *frameDuration * 1000);

	const auto &faceDetectRectangles =
		metadata.get(controls::draft::FaceDetectFaceRectangles);
	if (faceDetectRectangles) {
		std::vector<int32_t> flatRectangles;
		for (const Rectangle &rect : *faceDetectRectangles) {
			flatRectangles.push_back(rect.x);
			flatRectangles.push_back(rect.y);
			flatRectangles.push_back(rect.x + rect.width);
			flatRectangles.push_back(rect.y + rect.height);
		}
		resultMetadata->addEntry(
			ANDROID_STATISTICS_FACE_RECTANGLES, flatRectangles);
	}

	const auto &faceDetectFaceScores =
		metadata.get(controls::draft::FaceDetectFaceScores);
	if (faceDetectRectangles && faceDetectFaceScores) {
		if (faceDetectFaceScores->size() != faceDetectRectangles->size()) {
			LOG(HAL, Error) << "Pipeline returned wrong number of face scores; "
					<< "Expected: " << faceDetectRectangles->size()
					<< ", got: " << faceDetectFaceScores->size();
		}
		resultMetadata->addEntry(ANDROID_STATISTICS_FACE_SCORES,
					 *faceDetectFaceScores);
	}

	const auto &faceDetectFaceLandmarks =
		metadata.get(controls::draft::FaceDetectFaceLandmarks);
	if (faceDetectRectangles && faceDetectFaceLandmarks) {
		size_t expectedLandmarks = faceDetectRectangles->size() * 3;
		if (faceDetectFaceLandmarks->size() != expectedLandmarks) {
			LOG(HAL, Error) << "Pipeline returned wrong number of face landmarks; "
					<< "Expected: " << expectedLandmarks
					<< ", got: " << faceDetectFaceLandmarks->size();
		}

		std::vector<int32_t> androidLandmarks;
		for (const Point &landmark : *faceDetectFaceLandmarks) {
			androidLandmarks.push_back(landmark.x);
			androidLandmarks.push_back(landmark.y);
		}
		resultMetadata->addEntry(
			ANDROID_STATISTICS_FACE_LANDMARKS, androidLandmarks);
	}

	const auto &faceDetectFaceIds = metadata.get(controls::draft::FaceDetectFaceIds);
	if (faceDetectRectangles && faceDetectFaceIds) {
		if (faceDetectFaceIds->size() != faceDetectRectangles->size()) {
			LOG(HAL, Error) << "Pipeline returned wrong number of face ids; "
					<< "Expected: " << faceDetectRectangles->size()
					<< ", got: " << faceDetectFaceIds->size();
		}
		resultMetadata->addEntry(ANDROID_STATISTICS_FACE_IDS, *faceDetectFaceIds);
	}

	const auto &scalerCrop = metadata.get(controls::ScalerCrop);
	if (scalerCrop) {
		const Rectangle &crop = *scalerCrop;
		int32_t cropRect[] = {
			crop.x, crop.y, static_cast<int32_t>(crop.width),
			static_cast<int32_t>(crop.height),
		};
		resultMetadata->addEntry(ANDROID_SCALER_CROP_REGION, cropRect);
	}

	const auto &testPatternMode = metadata.get(controls::draft::TestPatternMode);
	if (testPatternMode)
		resultMetadata->addEntry(ANDROID_SENSOR_TEST_PATTERN_MODE,
					 *testPatternMode);

	/*
	 * Return the result metadata pack even is not valid: get() will return
	 * nullptr.
	 */
	if (!resultMetadata->isValid()) {
		LOG(HAL, Error) << "Failed to construct result metadata";
	}

	if (resultMetadata->resized()) {
		auto [entryCount, dataCount] = resultMetadata->usage();
		LOG(HAL, Info)
			<< "Result metadata resized: " << entryCount
			<< " entries and " << dataCount << " bytes used";
	}

	return resultMetadata;
}
