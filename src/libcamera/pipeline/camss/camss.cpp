/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pipeline handler for the Qualcomm CAMSS VFE 4.6 hardware ISP (MSM8994)
 *
 * Each sensor runs through its own csiphy -> csid -> ispif -> VFE PIX line,
 * which debayers and processes the frame. Two output paths of the PIX line
 * scale, crop and write NV12: the encoder path (msm_vfeN_pix, first stream)
 * and the viewfinder path (msm_vfeN_pix_view, second stream). The ISP blocks
 * are programmed through the VFE parameters node and report statistics
 * through the VFE statistics node, both driven by the camss IPA.
 */

#include <algorithm>
#include <array>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/qcom-camss-vfe46.h>
#include <linux/qcom-cpp.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/camss_ipa_proxy.h>
#include <libcamera/ipa/core_ipa_interface.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/camera.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "cpp_message.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Camss)

namespace {

/*
 * Params and stats buffers per camera, and the most requests in flight. The
 * buffer counts of the streams, which bound what Android keeps in flight,
 * stay below it.
 */
constexpr unsigned int kCamssBufferCount = 16;
/*
 * Internal buffers the VFE writes for the CPP: each is filtered and free
 * again as soon as the VFE is done with it, so a few keep the VFE busy
 * (and a 13 MP stream does not take sixteen 20 MB buffers).
 */
constexpr unsigned int kCamssCppBufferCount = 4;

/*
 * Image buffers a stream asks Android for. A request holds its buffer from
 * before its parameters are computed until its statistics are processed, a
 * frame after the image is written. At 30 fps six keep one queued on the
 * video node at every frame start; faster sessions take the maximum.
 */
constexpr unsigned int kCamssStreamBufferCount = 6;
constexpr unsigned int kCamssMaxStreamBufferCount = 16;

constexpr Size kCamssMinSize = { 160, 120 };

/* The PIX write master writes lines in multiples of 16 pixels */
constexpr unsigned int kCamssWidthAlign = 16;
constexpr unsigned int kCamssHeightAlign = 2;

/* NV12 line stride, as Android's gralloc (minigbm msm) lays out NV12 */
constexpr unsigned int kCamssStrideAlign = 128;

/* Largest downscale of the PIX scaler, per direction */
constexpr unsigned int kCamssScalerRatioMax = 16;

constexpr unsigned int kCamssStatsBufferSize = 0x17e000;

/* camss entity pads */
constexpr unsigned int kSinkPad = 0;
constexpr unsigned int kSourcePad = 1;

constexpr unsigned int kPixOutputCode = MEDIA_BUS_FMT_YUYV8_1_5X8;

constexpr unsigned int divRoundUp(uint64_t num, uint64_t den)
{
	return (num + den - 1) / den;
}

uint64_t area(const Size &size)
{
	return static_cast<uint64_t>(size.width) * size.height;
}

/*
 * The VFE whose PIX line processes the sensor on a csiphy: the rear sensor
 * (csiphy0) on VFE0, the others on VFE1, so that each camera has an ISP of
 * its own.
 */
unsigned int vfeForCsiphy(unsigned int csiphy)
{
	return csiphy == 0 ? 0 : 1;
}

} /* namespace */

/* Output paths of the PIX line */
enum CamssPathId : unsigned int {
	kPathEnc = 0,
	kPathView = 1,
	kNumPaths = 2,
};

struct CamssPath {
	std::unique_ptr<V4L2Subdevice> subdev;
	std::unique_ptr<V4L2VideoDevice> video;
	/* ispif -> subdev */
	MediaLink *link = nullptr;
	Stream stream;
	/* Part of the current configuration */
	bool enabled = false;

	/*
	 * Noise reduction in the CPP: the VFE writes internal buffers, the
	 * CPP filters each into the request's buffer.
	 */
	bool cpp = false;
	std::vector<std::unique_ptr<FrameBuffer>> cppBuffers;
	std::queue<FrameBuffer *> cppFree;
	/* internal buffer -> the request buffer it is for */
	std::map<FrameBuffer *, FrameBuffer *> cppTargets;
	/* request buffers waiting for an internal buffer */
	std::queue<FrameBuffer *> cppPending;
};

/* Stock wavelet noise reduction words per gain, from the chromatix */
struct CamssCppDenoise {
	std::vector<std::pair<float, camss::CppDenoiseWords>> entries;

	int load(const std::string &path);
	const camss::CppDenoiseWords &forGain(double gain) const;
};

int CamssCppDenoise::load(const std::string &path)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly))
		return -ENOENT;

	std::vector<uint8_t> data(file.size());
	if (file.read(data) != static_cast<ssize_t>(data.size()) || data.size() < 12)
		return -EINVAL;

	uint32_t header[3];
	memcpy(header, data.data(), sizeof(header));
	const size_t entrySize = 4 + 63 * 4;
	if (memcmp(data.data(), "CPPW", 4) || header[1] != 1 ||
	    data.size() < 12 + header[2] * entrySize || !header[2])
		return -EINVAL;

	entries.resize(header[2]);
	for (unsigned int i = 0; i < header[2]; i++) {
		const uint8_t *e = data.data() + 12 + i * entrySize;
		memcpy(&entries[i].first, e, 4);
		memcpy(entries[i].second.data(), e + 4, 63 * 4);
	}

	return 0;
}

const camss::CppDenoiseWords &CamssCppDenoise::forGain(double gain) const
{
	/* The closest gain: the table steps are fine (about 9 %) */
	size_t best = 0;
	for (size_t i = 1; i < entries.size(); i++)
		if (std::abs(entries[i].first - gain) < std::abs(entries[best].first - gain))
			best = i;
	return entries[best].second;
}

/* A sensor mode: a frame size, and a frame interval set after the format */
struct CamssSensorMode {
	Size size;
	std::optional<struct v4l2_fract> interval;
	/* Shortest frame duration, in microseconds */
	int64_t minFrameDuration;
	/* Area of the pixel array the mode reads out */
	Rectangle analogCrop;
};

struct CamssFrameInfo {
	Request *request;
	FrameBuffer *paramsBuffer;
	FrameBuffer *statsBuffer;

	bool paramsDone;
	bool metadataDone;
};

class CamssCameraData : public Camera::Private
{
public:
	CamssCameraData(PipelineHandler *pipe, unsigned int csid, unsigned int vfe)
		: Camera::Private(pipe), csidIndex_(csid), vfeIndex_(vfe),
		  running_(false), videoStreaming_(false)
	{
	}

	int init(MediaDevice *media, MediaEntity *sensor, MediaEntity *csiphy);
	int loadIPA();

	unsigned int bayerCode() const;
	void probeSensorModes();
	const CamssSensorMode *sensorModeFor(const Size &output,
					     int64_t minFrameDuration) const;
	int applySensorMode(const CamssSensorMode &mode);
	Size maxOutputSize() const;
	unsigned int linePadding() const;

	bool hasView() const { return paths_[kPathView].video != nullptr; }
	CamssPath *pathOf(const Stream *stream);

	int enableRoute(bool view);
	int configurePath(CamssPath &path, const StreamConfiguration &cfg,
			  const V4L2SubdeviceFormat &input, Rectangle *crop,
			  Size *compose);
	void updateControls(const ControlInfoMap &ipaControls);

	CamssFrameInfo *prepareFrameInfo(Request *request);
	CamssFrameInfo *findFrameInfo(Request *request);
	CamssFrameInfo *findFrameInfo(FrameBuffer *buffer);
	void tryComplete(CamssFrameInfo *info, bool cancelled = false);
	void cancelPending();

	void imageBufferReady(FrameBuffer *buffer);
	void paramsBufferReady(FrameBuffer *buffer);
	void statsBufferReady(FrameBuffer *buffer);

	void paramsComputed(unsigned int frame, uint32_t bytesused);
	void metadataReady(unsigned int frame, const ControlList &metadata);
	void setSensorControls(unsigned int frame, const ControlList &sensorControls,
			       const ControlList &lensControls);

	/* The csid and ispif, and the VFE, the sensor goes through */
	unsigned int csidIndex_;
	unsigned int vfeIndex_;

	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2Subdevice> csiphy_;
	std::unique_ptr<V4L2Subdevice> csid_;
	std::unique_ptr<V4L2Subdevice> ispif_;
	std::unique_ptr<V4L2VideoDevice> params_;
	std::unique_ptr<V4L2VideoDevice> stats_;

	/* Encoder path always, viewfinder path when the kernel has it */
	CamssPath paths_[kNumPaths];

	/* csiphy -> csid -> ispif, disabled at probe */
	std::vector<MediaLink *> route_;

	std::unique_ptr<ipa::camss::IPAProxyCamss> ipa_;
	std::unique_ptr<DelayedControls> delayedCtrls_;

	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	/* CPU mappings of the statistics buffers, to read their frame number */
	std::map<const FrameBuffer *, MappedFrameBuffer> statsMaps_;
	std::queue<FrameBuffer *> availableParamsBuffers_;
	std::queue<FrameBuffer *> availableStatsBuffers_;
	std::vector<IPABuffer> ipaBuffers_;

	std::map<unsigned int, CamssFrameInfo> frameInfos_;

	std::vector<CamssSensorMode> sensorModes_;

	bool running_;
	bool videoStreaming_;

	/* CPP noise reduction: the device, the sensor's tables, the last gain */
	int cppFd_ = -1;
	CamssCppDenoise cppDenoise_;
	double cppGain_ = 1.0;
	int runCpp(CamssPath &path, FrameBuffer *in, FrameBuffer *out);
};

class CamssCameraConfiguration : public CameraConfiguration
{
public:
	CamssCameraConfiguration(CamssCameraData *data)
		: CameraConfiguration(), data_(data)
	{
	}

	Status validate() override;

	V4L2SubdeviceFormat sensorFormat_;
	const CamssSensorMode *sensorMode_ = nullptr;
	Transform combinedTransform_;

private:
	const CamssCameraData *data_;
};

class PipelineHandlerCamss : public PipelineHandler
{
public:
	PipelineHandlerCamss(CameraManager *manager);

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, std::span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

protected:
	bool acquireDevice(Camera *camera) override;
	void releaseDevice(Camera *camera) override;

private:
	CamssCameraData *cameraData(Camera *camera)
	{
		return static_cast<CamssCameraData *>(camera->_d());
	}

	int allocateBuffers(Camera *camera);
	void freeBuffers(Camera *camera);

	std::shared_ptr<MediaDevice> media_;

	/* The camera using each VFE, as cameras may share one */
	std::map<unsigned int, Camera *> vfeUsers_;
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

int CamssCameraData::init(MediaDevice *media, MediaEntity *sensor,
			  MediaEntity *csiphy)
{
	const std::string i = std::to_string(csidIndex_);
	const std::string vfe = "msm_vfe" + std::to_string(vfeIndex_);

	sensor_ = CameraSensorFactoryBase::create(sensor);
	if (!sensor_)
		return -ENODEV;

	csiphy_ = std::make_unique<V4L2Subdevice>(csiphy);
	csid_ = V4L2Subdevice::fromEntityName(media, "msm_csid" + i);
	ispif_ = V4L2Subdevice::fromEntityName(media, "msm_ispif" + i);
	params_ = V4L2VideoDevice::fromEntityName(media, vfe + "_isp_params");
	stats_ = V4L2VideoDevice::fromEntityName(media, vfe + "_isp_stats");

	CamssPath &enc = paths_[kPathEnc];
	enc.subdev = V4L2Subdevice::fromEntityName(media, vfe + "_pix");
	enc.video = V4L2VideoDevice::fromEntityName(media, vfe + "_video3");

	if (!csid_ || !ispif_ || !enc.subdev || !enc.video || !params_ || !stats_) {
		LOG(Camss, Error) << "Missing entities for " << vfe;
		return -ENODEV;
	}

	/* Video node numbers depend on the kernel: find the path by name */
	CamssPath &view = paths_[kPathView];
	if (media->getEntityByName(vfe + "_pix_view")) {
		view.subdev = V4L2Subdevice::fromEntityName(media, vfe + "_pix_view");
		view.video = V4L2VideoDevice::fromEntityName(media, vfe + "_video4");
		if (!view.subdev || !view.video) {
			LOG(Camss, Warning) << "Incomplete viewfinder path on " << vfe;
			view.subdev.reset();
			view.video.reset();
		}
	}

	for (V4L2Subdevice *sd : { csiphy_.get(), csid_.get(), ispif_.get() }) {
		int ret = sd->open();
		if (ret)
			return ret;
	}

	for (V4L2VideoDevice *vd : { params_.get(), stats_.get() }) {
		int ret = vd->open();
		if (ret)
			return ret;
	}

	auto findLink = [&](const MediaEntity *source, const MediaEntity *sink) {
		MediaLink *link = media->link(source->name(), kSourcePad,
					      sink->name(), kSinkPad);
		if (!link)
			LOG(Camss, Error) << "No link " << source->name()
					  << " -> " << sink->name();
		return link;
	};

	const std::pair<const MediaEntity *, const MediaEntity *> hops[] = {
		{ csiphy_->entity(), csid_->entity() },
		{ csid_->entity(), ispif_->entity() },
	};
	for (const auto &[source, sink] : hops) {
		MediaLink *link = findLink(source, sink);
		if (!link)
			return -ENODEV;
		route_.push_back(link);
	}

	for (CamssPath &path : paths_) {
		if (!path.video)
			continue;

		int ret = path.subdev->open();
		if (ret)
			return ret;

		ret = path.video->open();
		if (ret)
			return ret;

		path.link = findLink(ispif_->entity(), path.subdev->entity());
		if (!path.link)
			return -ENODEV;

		path.video->bufferReady.connect(this, &CamssCameraData::imageBufferReady);
	}

	properties_ = sensor_->properties();

	probeSensorModes();

	const CameraSensorProperties::SensorDelays &delays = sensor_->sensorDelays();
	std::unordered_map<uint32_t, DelayedControls::ControlParams> params = {
		{ V4L2_CID_ANALOGUE_GAIN, { delays.gainDelay, false } },
		{ V4L2_CID_EXPOSURE, { delays.exposureDelay, false } },
	};
	/* A new frame length bounds the exposure: write it first */
	if (sensor_->controls().count(V4L2_CID_VBLANK))
		params[V4L2_CID_VBLANK] = { delays.vblankDelay, true };
	if (sensor_->controls().count(V4L2_CID_HBLANK))
		params[V4L2_CID_HBLANK] = { delays.hblankDelay, false };

	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), params);

	params_->bufferReady.connect(this, &CamssCameraData::paramsBufferReady);
	stats_->bufferReady.connect(this, &CamssCameraData::statsBufferReady);
	/* Sensor controls are clocked by the PIX line frame starts */
	enc.subdev->frameStart.connect(delayedCtrls_.get(), &DelayedControls::applyControls);

	return 0;
}

int CamssCameraData::loadIPA()
{
	ipa_ = pipe()->createIPA<ipa::camss::IPAProxyCamss>(1, 1);
	if (!ipa_)
		return -ENOENT;

	ipa_->paramsComputed.connect(this, &CamssCameraData::paramsComputed);
	ipa_->metadataReady.connect(this, &CamssCameraData::metadataReady);
	ipa_->setSensorControls.connect(this, &CamssCameraData::setSensorControls);

	std::string tuningFile = ipa_->configurationFile(sensor_->model() + ".yaml",
							 "uncalibrated.yaml");

	IPACameraSensorInfo sensorInfo;
	int ret = sensor_->sensorInfo(&sensorInfo);
	if (ret)
		return ret;

	CameraLens *lens = sensor_->focusLens();
	ControlInfoMap lensControls = lens ? lens->controls() : ControlInfoMap{};

	ControlInfoMap ipaControls;
	ret = ipa_->init({ tuningFile, sensor_->model() }, sensorInfo,
			 sensor_->controls(), lensControls, &ipaControls);
	if (ret) {
		LOG(Camss, Error) << "Failed to initialise the camss IPA";
		return ret;
	}

	updateControls(ipaControls);

	/* CPP noise reduction, when the kernel has the CPP and the tuning has the tables */
	std::string dir = tuningFile.substr(0, tuningFile.rfind('/') + 1);
	if (!cppDenoise_.load(dir + sensor_->model() + "-cpp-wnr.bin")) {
		cppFd_ = ::open("/dev/qcom-cpp", O_RDWR | O_CLOEXEC);
		if (cppFd_ < 0)
			LOG(Camss, Info) << "No CPP: " << strerror(errno);
	}

	return 0;
}

/* The sensor's Bayer code the PIX line debayers, deepest first */
unsigned int CamssCameraData::bayerCode() const
{
	unsigned int best = 0;
	unsigned int bestDepth = 0;

	for (unsigned int code : sensor_->mbusCodes()) {
		const BayerFormat &bayer = BayerFormat::fromMbusCode(code);
		if (!bayer.isValid() || bayer.packing != BayerFormat::Packing::None)
			continue;
		if (bayer.bitDepth > 12)
			continue;
		if (bayer.bitDepth > bestDepth) {
			best = code;
			bestDepth = bayer.bitDepth;
		}
	}

	return best;
}

/*
 * The modes of the sensor, with the frame rate each one reaches. Formats of
 * the same size may differ by frame interval only (the ov13860 has a 30 and a
 * 60 fps 1920x1080 mode, the format selecting the first one), so each frame
 * interval the sensor lists beside the one its format selects is a mode too.
 * The sensor does not stream yet, so its format can be set freely here.
 */
void CamssCameraData::probeSensorModes()
{
	unsigned int code = bayerCode();
	if (!code)
		return;

	V4L2Subdevice *subdev = sensor_->device();
	const V4L2Subdevice::Stream stream = sensor_->imageStream();

	auto addMode = [&](const Size &size, std::optional<struct v4l2_fract> interval) {
		IPACameraSensorInfo info;
		if (sensor_->sensorInfo(&info) || !info.pixelRate)
			return;

		CamssSensorMode mode;
		mode.size = size;
		mode.interval = interval;
		mode.minFrameDuration = static_cast<uint64_t>(info.minLineLength) *
					info.minFrameLength * 1000000 / info.pixelRate;
		mode.analogCrop = info.analogCrop;
		sensorModes_.push_back(mode);
	};

	for (const Size &size : sensor_->sizes(code)) {
		V4L2SubdeviceFormat format{};
		format.code = code;
		format.size = size;
		if (sensor_->setFormat(&format) || format.size != size)
			continue;

		addMode(size, std::nullopt);

		struct v4l2_fract current = {};
		bool hasCurrent = !subdev->getFrameInterval(stream, &current);

		for (struct v4l2_fract interval : subdev->frameIntervals(stream, code, size)) {
			if (hasCurrent &&
			    static_cast<uint64_t>(interval.numerator) * current.denominator ==
			    static_cast<uint64_t>(current.numerator) * interval.denominator)
				continue;

			if (subdev->setFrameInterval(stream, &interval))
				continue;

			subdev->updateControlInfo();
			addMode(size, interval);

			/* Back to the mode the format selects */
			format.size = size;
			sensor_->setFormat(&format);
		}
	}
}

/*
 * The sensor mode for the size the streams need and the shortest frame
 * duration wanted. 4:3 (and narrower) outputs take the full array when it is
 * fast enough. Wider ones take a mode of about the same aspect ratio that
 * covers them, failing that, or when it is too slow, any mode that covers
 * them.
 *
 * Among the modes fast enough, the one that reads the largest area of the
 * array keeps the field of view (720p comes from the binned 1080p mode, not
 * the cropped 720p one), then the smallest, then the slowest, which runs the
 * sensor and the VFE at the lowest clock. When none is fast enough, the
 * fastest.
 */
const CamssSensorMode *CamssCameraData::sensorModeFor(const Size &output,
						      int64_t minFrameDuration) const
{
	if (sensorModes_.empty())
		return nullptr;

	auto covers = [&](const CamssSensorMode &mode) {
		return mode.size.width >= output.width && mode.size.height >= output.height;
	};
	auto fastEnough = [&](const CamssSensorMode &mode) {
		return mode.minFrameDuration * 100 <= minFrameDuration * 101;
	};

	const CamssSensorMode *full = &sensorModes_[0];
	for (const CamssSensorMode &mode : sensorModes_) {
		if (area(mode.size) > area(full->size) ||
		    (mode.size == full->size && mode.minFrameDuration < full->minFrameDuration))
			full = &mode;
	}

	const double outputRatio = static_cast<double>(output.width) / output.height;
	auto aspectMatches = [&](const CamssSensorMode &mode) {
		double ratio = static_cast<double>(mode.size.width) / mode.size.height;
		return std::abs(ratio / outputRatio - 1.0) <= 0.05;
	};

	/*
	 * The mode chosen by size alone: the full array for 4:3 and narrower
	 * outputs, else the smallest mode of about the same aspect ratio that
	 * covers them, else the full array, each at the frame interval its
	 * format selects. A session is only moved off it for a frame rate it
	 * can't reach.
	 */
	Size baseSize = full->size;
	if (outputRatio >= 1.5) {
		Size best;
		for (const CamssSensorMode &mode : sensorModes_) {
			if (covers(mode) && aspectMatches(mode) &&
			    (best.isNull() || area(mode.size) < area(best)))
				best = mode.size;
		}
		if (!best.isNull())
			baseSize = best;
	}

	for (const CamssSensorMode &mode : sensorModes_) {
		if (mode.size == baseSize && !mode.interval) {
			if (fastEnough(mode))
				return &mode;
			break;
		}
	}

	std::vector<const CamssSensorMode *> candidates;

	if (outputRatio < 1.5) {
		if (fastEnough(*full))
			return full;
	} else {
		for (const CamssSensorMode &mode : sensorModes_) {
			if (covers(mode) && aspectMatches(mode))
				candidates.push_back(&mode);
		}
	}

	/*
	 * No mode of that aspect ratio, or none fast enough: a taller one is
	 * cropped to the shape of the output.
	 */
	const bool none = candidates.empty();
	if (std::none_of(candidates.begin(), candidates.end(),
			 [&](const CamssSensorMode *m) { return fastEnough(*m); })) {
		for (const CamssSensorMode &mode : sensorModes_) {
			if (covers(mode) && (none || !aspectMatches(mode)))
				candidates.push_back(&mode);
		}
	}

	if (candidates.empty())
		return full;

	const bool anyFastEnough = std::any_of(candidates.begin(), candidates.end(),
					       [&](const CamssSensorMode *m) { return fastEnough(*m); });

	const CamssSensorMode *best = nullptr;
	for (const CamssSensorMode *mode : candidates) {
		if (anyFastEnough && !fastEnough(*mode))
			continue;

		if (!best) {
			best = mode;
			continue;
		}

		if (!anyFastEnough) {
			if (mode->minFrameDuration != best->minFrameDuration) {
				if (mode->minFrameDuration < best->minFrameDuration)
					best = mode;
				continue;
			}
		}

		const uint64_t modeCrop = area(mode->analogCrop.size());
		const uint64_t bestCrop = area(best->analogCrop.size());
		if (modeCrop != bestCrop) {
			if (modeCrop > bestCrop)
				best = mode;
			continue;
		}

		if (area(mode->size) != area(best->size)) {
			if (area(mode->size) < area(best->size))
				best = mode;
			continue;
		}

		if (mode->minFrameDuration > best->minFrameDuration)
			best = mode;
	}

	return best;
}

/* Set the frame interval of a mode, after the format, and see what it gives */
int CamssCameraData::applySensorMode(const CamssSensorMode &mode)
{
	if (!mode.interval)
		return 0;

	V4L2Subdevice *subdev = sensor_->device();
	struct v4l2_fract interval = *mode.interval;
	int ret = subdev->setFrameInterval(sensor_->imageStream(), &interval);
	if (ret)
		return ret;

	if (static_cast<uint64_t>(interval.numerator) * mode.interval->denominator !=
	    static_cast<uint64_t>(mode.interval->numerator) * interval.denominator) {
		LOG(Camss, Error) << "Sensor frame interval " << interval.numerator
				  << "/" << interval.denominator << " instead of "
				  << mode.interval->numerator << "/"
				  << mode.interval->denominator;
		return -EINVAL;
	}

	/* The mode changes the pixel rate, and the blanking and exposure ranges */
	subdev->updateControlInfo();

	return 0;
}

Size CamssCameraData::maxOutputSize() const
{
	Size size = sensor_->resolution();
	size.width -= linePadding();
	return size.alignedDownTo(kCamssWidthAlign, kCamssHeightAlign);
}

/*
 * Pixels at the end of every sensor line that are not part of the picture:
 * the VS6955 adds eight, whatever the mode.
 */
unsigned int CamssCameraData::linePadding() const
{
	return sensor_->model() == "vs6955" ? 8 : 0;
}

CamssPath *CamssCameraData::pathOf(const Stream *stream)
{
	for (CamssPath &path : paths_) {
		if (&path.stream == stream)
			return &path;
	}

	return nullptr;
}

/*
 * Enable this camera's csiphy -> csid -> ispif -> pix links, and ispif ->
 * pix_view for a second stream, and drop any other link into those sink
 * pads. The other camera runs on its own csid, ispif and VFE, so it is not
 * affected. An enabled pix_view link needs valid formats on that path even
 * for the PIX line to start, so it is disabled for a single stream.
 */
int CamssCameraData::enableRoute(bool view)
{
	MediaLink *viewLink = paths_[kPathView].link;
	if (!view && viewLink) {
		/* Whichever ispif, this camera's or another camera's */
		for (MediaLink *link : viewLink->sink()->links()) {
			if (!(link->flags() & MEDIA_LNK_FL_ENABLED) ||
			    (link->flags() & MEDIA_LNK_FL_IMMUTABLE))
				continue;

			int ret = link->setEnabled(false);
			if (ret) {
				LOG(Camss, Error) << "Failed to disable "
						  << link->source()->entity()->name()
						  << " -> " << link->sink()->entity()->name();
				return ret;
			}
		}
	}

	std::vector<MediaLink *> links = route_;
	links.push_back(paths_[kPathEnc].link);
	if (view)
		links.push_back(viewLink);

	for (MediaLink *link : links) {
		for (MediaLink *other : link->sink()->links()) {
			if (other == link || !(other->flags() & MEDIA_LNK_FL_ENABLED))
				continue;
			if (other->flags() & MEDIA_LNK_FL_IMMUTABLE)
				continue;

			int ret = other->setEnabled(false);
			if (ret)
				return ret;
		}

		if (link->flags() & MEDIA_LNK_FL_ENABLED)
			continue;

		int ret = link->setEnabled(true);
		if (ret) {
			LOG(Camss, Error)
				<< "Failed to enable " << link->source()->entity()->name()
				<< " -> " << link->sink()->entity()->name();
			return ret;
		}
	}

	return 0;
}

/*
 * Feed one output path with the sensor frame, scale it to the smallest size
 * of the sensor's aspect ratio that covers the output, then crop the output
 * from its centre. The scaler does not upscale and downscales at most 16
 * times.
 */
int CamssCameraData::configurePath(CamssPath &path, const StreamConfiguration &cfg,
				   const V4L2SubdeviceFormat &input, Rectangle *crop,
				   Size *compose)
{
	const std::string &name = path.subdev->entity()->name();
	const Size output = cfg.size;
	const Size sensorSize = input.size;
	/* The part of the frame that is picture, from the left */
	const Size picture{ sensorSize.width - linePadding(), sensorSize.height };
	int ret;

	V4L2SubdeviceFormat format = input;
	ret = path.subdev->setFormat(kSinkPad, &format);
	if (ret)
		return ret;

	if (format.code != input.code || format.size != sensorSize) {
		LOG(Camss, Error) << name << " sink does not take " << input
				  << ", gives " << format;
		return -EINVAL;
	}

	Size scaled;
	if (static_cast<uint64_t>(picture.width) * output.height >=
	    static_cast<uint64_t>(output.width) * picture.height) {
		scaled.height = output.height;
		scaled.width = divRoundUp(static_cast<uint64_t>(sensorSize.width) * output.height,
					  sensorSize.height);
	} else {
		scaled.width = divRoundUp(static_cast<uint64_t>(sensorSize.width) * output.width,
					  picture.width);
		scaled.height = divRoundUp(static_cast<uint64_t>(sensorSize.height) * output.width,
					   picture.width);
	}
	scaled.expandTo({ divRoundUp(sensorSize.width, kCamssScalerRatioMax),
			  divRoundUp(sensorSize.height, kCamssScalerRatioMax) });
	scaled = scaled.alignedUpTo(2, 2).boundedTo(sensorSize);
	scaled.width &= ~1U;

	auto pictureOf = [&](unsigned int width) -> unsigned int {
		return static_cast<uint64_t>(width) * picture.width / sensorSize.width;
	};
	while (pictureOf(scaled.width) < output.width && scaled.width < sensorSize.width)
		scaled.width += 2;

	Rectangle composeRect{ 0, 0, scaled };
	ret = path.subdev->setSelection(kSinkPad, V4L2_SEL_TGT_COMPOSE, &composeRect);
	if (ret)
		return ret;

	if (composeRect.size() != scaled) {
		LOG(Camss, Error) << name << " scaler gives " << composeRect
				  << " for " << scaled;
		return -EINVAL;
	}

	const unsigned int scaledPicture = pictureOf(scaled.width);
	if (scaledPicture < output.width || scaled.height < output.height) {
		LOG(Camss, Error) << name << " scaler output " << scaled
				  << " does not cover " << output;
		return -EINVAL;
	}

	Rectangle outputCrop{ static_cast<int>((scaledPicture - output.width) / 2),
			      static_cast<int>((scaled.height - output.height) / 2),
			      output };
	Rectangle cropRect = outputCrop;
	ret = path.subdev->setSelection(kSourcePad, V4L2_SEL_TGT_CROP, &cropRect);
	if (ret)
		return ret;

	if (cropRect.size() != output) {
		LOG(Camss, Error) << name << " crop gives " << cropRect
				  << " for " << outputCrop;
		return -EINVAL;
	}

	V4L2SubdeviceFormat sourceFormat;
	sourceFormat.code = kPixOutputCode;
	sourceFormat.size = output;
	ret = path.subdev->setFormat(kSourcePad, &sourceFormat);
	if (ret)
		return ret;

	if (sourceFormat.code != kPixOutputCode || sourceFormat.size != output) {
		LOG(Camss, Error) << name << " source gives " << sourceFormat;
		return -EINVAL;
	}

	const V4L2PixelFormat fourcc = path.video->toV4L2PixelFormat(cfg.pixelFormat);
	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = fourcc;
	videoFormat.size = output;
	videoFormat.planesCount = 1;
	videoFormat.planes[0].bpl = cfg.stride;
	videoFormat.planes[0].size = cfg.frameSize;
	ret = path.video->setFormat(&videoFormat);
	if (ret)
		return ret;

	if (videoFormat.size != output || videoFormat.fourcc != fourcc ||
	    videoFormat.planes[0].bpl != cfg.stride ||
	    videoFormat.planes[0].size != cfg.frameSize) {
		LOG(Camss, Error) << path.video->deviceNode() << " gives "
				  << videoFormat << ", stride "
				  << videoFormat.planes[0].bpl << ", size "
				  << videoFormat.planes[0].size << " for "
				  << cfg.toString() << ", stride " << cfg.stride
				  << ", size " << cfg.frameSize;
		return -EINVAL;
	}

	*crop = outputCrop;
	*compose = scaled;

	return 0;
}

void CamssCameraData::updateControls(const ControlInfoMap &ipaControls)
{
	ControlInfoMap::Map controls;

	for (const auto &[id, info] : ipaControls)
		controls.emplace(id, info);

	controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
}

CamssFrameInfo *CamssCameraData::prepareFrameInfo(Request *request)
{
	if (availableParamsBuffers_.empty() || availableStatsBuffers_.empty()) {
		LOG(Camss, Error) << "Params or stats buffer underrun";
		return nullptr;
	}

	CamssFrameInfo &info = frameInfos_[request->sequence()];
	info.request = request;
	info.paramsBuffer = availableParamsBuffers_.front();
	availableParamsBuffers_.pop();
	info.statsBuffer = availableStatsBuffers_.front();
	availableStatsBuffers_.pop();
	info.paramsDone = false;
	info.metadataDone = false;

	return &info;
}

CamssFrameInfo *CamssCameraData::findFrameInfo(Request *request)
{
	for (auto &[frame, info] : frameInfos_) {
		if (info.request == request)
			return &info;
	}

	return nullptr;
}

CamssFrameInfo *CamssCameraData::findFrameInfo(FrameBuffer *buffer)
{
	for (auto &[frame, info] : frameInfos_) {
		if (info.paramsBuffer == buffer || info.statsBuffer == buffer)
			return &info;
	}

	return nullptr;
}

void CamssCameraData::tryComplete(CamssFrameInfo *info, bool cancelled)
{
	if (!cancelled && (!info->paramsDone || !info->metadataDone))
		return;

	Request *request = info->request;
	if (request->hasPendingBuffers())
		return;

	availableParamsBuffers_.push(info->paramsBuffer);
	availableStatsBuffers_.push(info->statsBuffer);

	frameInfos_.erase(request->sequence());

	pipe()->completeRequest(request);
}

/* Requests whose image buffers never reached the video nodes */
void CamssCameraData::cancelPending()
{
	while (!frameInfos_.empty()) {
		auto it = frameInfos_.begin();
		Request *request = it->second.request;

		availableParamsBuffers_.push(it->second.paramsBuffer);
		availableStatsBuffers_.push(it->second.statsBuffer);
		frameInfos_.erase(it);

		pipe()->cancelRequest(request);
	}
}

int CamssCameraData::runCpp(CamssPath &path, FrameBuffer *in, FrameBuffer *out)
{
	const StreamConfiguration &cfg = path.stream.configuration();
	const camss::CppDenoiseWords &words = cppDenoise_.forGain(cppGain_);
	std::vector<uint32_t> msg = camss::cppFrameMessage(cfg.size.width, cfg.size.height,
							   cfg.stride, &words);
	if (msg.empty())
		return -EINVAL;

	struct qcom_cpp_frame frame = {};
	frame.in_fd = in->planes()[0].fd.get();
	frame.out_fd = out->planes()[0].fd.get();
	frame.in_offset = in->planes()[0].offset;
	frame.out_offset = out->planes()[0].offset;
	frame.msg = reinterpret_cast<uintptr_t>(msg.data());
	frame.words = msg.size();

	if (ioctl(cppFd_, QCOM_CPP_IOC_PROCESS, &frame) < 0)
		return -errno;

	return 0;
}

void CamssCameraData::imageBufferReady(FrameBuffer *buffer)
{
	/* An internal buffer: filter it into the request's buffer */
	for (CamssPath &path : paths_) {
		auto it = path.cppTargets.find(buffer);
		if (it == path.cppTargets.end())
			continue;

		FrameBuffer *out = it->second;
		path.cppTargets.erase(it);

		const FrameMetadata &md = buffer->metadata();
		FrameMetadata &outMd = out->_d()->metadata();
		outMd.status = md.status;
		outMd.sequence = md.sequence;
		outMd.timestamp = md.timestamp;

		if (md.status == FrameMetadata::FrameSuccess) {
			int ret = runCpp(path, buffer, out);
			if (ret) {
				LOG(Camss, Error) << "CPP failed: " << strerror(-ret);
				outMd.status = FrameMetadata::FrameError;
			}
		}

		unsigned int i = 0;
		for (FrameMetadata::Plane &plane : outMd.planes())
			plane.bytesused = out->planes()[i++].length;

		path.cppFree.push(buffer);

		/* A request waiting for an internal buffer gets this one */
		if (running_ && !path.cppPending.empty() && path.cppFree.size() == 1) {
			FrameBuffer *next = path.cppPending.front();
			FrameBuffer *internal = path.cppFree.front();
			path.cppPending.pop();
			path.cppFree.pop();
			path.cppTargets[internal] = next;
			if (path.video->queueBuffer(internal)) {
				LOG(Camss, Error) << "Failed to queue a CPP buffer";
				path.cppTargets.erase(internal);
				path.cppFree.push(internal);
				next->_d()->cancel();
				Request *nextRequest = next->request();
				CamssFrameInfo *nextInfo = findFrameInfo(nextRequest);
				if (pipe()->completeBuffer(nextRequest, next) && nextInfo)
					tryComplete(nextInfo, true);
			}
		}

		buffer = out;
		break;
	}

	Request *request = buffer->request();
	CamssFrameInfo *info = findFrameInfo(request);
	if (!info)
		return;

	bool cancelled = buffer->metadata().status == FrameMetadata::FrameCancelled;

	/*
	 * The VFE stamps buffers at write-master done, the end of the frame,
	 * whichever path wrote them.
	 */
	ControlList &metadata = request->_d()->metadata();
	if (!cancelled && !metadata.contains(controls::SensorTimestamp.id()))
		metadata.set(controls::SensorTimestamp, buffer->metadata().timestamp);

	/* The OV5648's first frame is overexposed whatever is programmed. */
	if (!cancelled && buffer->metadata().sequence == 0 &&
	    sensor_->model() == "ov5648")
		buffer->_d()->metadata().status = FrameMetadata::FrameStartup;

	if (pipe()->completeBuffer(request, buffer))
		tryComplete(info, cancelled);
}

void CamssCameraData::paramsBufferReady(FrameBuffer *buffer)
{
	CamssFrameInfo *info = findFrameInfo(buffer);
	if (!info)
		return;

	info->paramsDone = true;
	tryComplete(info);
}

void CamssCameraData::statsBufferReady(FrameBuffer *buffer)
{
	CamssFrameInfo *info = findFrameInfo(buffer);
	if (!info)
		return;

	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		info->metadataDone = true;
		tryComplete(info);
		return;
	}

	/*
	 * The statistics header carries the frame number in the numbering of
	 * the PIX line frame start events that clock the sensor controls
	 * (the V4L2 buffer sequence is rebased to the first buffer dequeued).
	 */
	uint32_t sequence = buffer->metadata().sequence;
	auto map = statsMaps_.find(buffer);
	if (map != statsMaps_.end() && !map->second.planes().empty() &&
	    map->second.planes()[0].size() >= sizeof(struct camss_vfe46_stats)) {
		const auto *hdr = reinterpret_cast<const struct camss_vfe46_stats *>(
			map->second.planes()[0].data());
		sequence = hdr->frame_sequence;
	}
	ControlList sensorControls = delayedCtrls_->get(sequence);

	ipa_->processStats(info->request->sequence(), buffer->cookie(),
			   sensorControls);
}

void CamssCameraData::paramsComputed(unsigned int frame, uint32_t bytesused)
{
	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	/* Late results from before stop() */
	if (!running_)
		return;

	CamssFrameInfo &info = it->second;
	Request *request = info.request;
	int ret;

	/* A buffer the driver refuses never completes: do not wait for it */
	if (bytesused > CAMSS_VFE46_PARAMS_MAX_SIZE) {
		LOG(Camss, Error) << "Parameters of frame " << frame
				  << " overflow the buffer";
		info.paramsDone = true;
	} else {
		info.paramsBuffer->_d()->metadata().planes()[0].bytesused = bytesused;
		ret = params_->queueBuffer(info.paramsBuffer);
		if (ret) {
			LOG(Camss, Error) << "Parameters of frame " << frame
					  << " rejected: " << strerror(-ret);
			info.paramsDone = true;
		}
	}

	ret = stats_->queueBuffer(info.statsBuffer);
	if (ret) {
		LOG(Camss, Error) << "Failed to queue the statistics of frame "
				  << frame;
		info.metadataDone = true;
	}

	/* A request holds a buffer for either stream or for both */
	bool failed = false;
	for (const auto &[stream, buffer] : request->buffers()) {
		CamssPath *path = pathOf(stream);
		FrameBuffer *target = buffer;
		if (path && path->enabled && path->cpp) {
			if (path->cppFree.empty()) {
				/* queued once the CPP frees an internal buffer */
				path->cppPending.push(buffer);
				continue;
			} else {
				target = path->cppFree.front();
				path->cppFree.pop();
				path->cppTargets[target] = buffer;
			}
		}
		ret = path && path->enabled && target ? path->video->queueBuffer(target) : -EINVAL;
		if (ret && target && target != buffer) {
			path->cppTargets.erase(target);
			path->cppFree.push(target);
		}
		if (ret) {
			LOG(Camss, Error) << "Failed to queue the image of frame "
					  << frame << " for stream " << stream;
			buffer->_d()->cancel();
			pipe()->completeBuffer(request, buffer);
			failed = true;
		}
	}

	/*
	 * The PIX line starts with the parameters queued so far as its
	 * initial state, so the image nodes are only started once the first
	 * request's parameters are in. The encoder node starts the PIX line
	 * and goes first, even without a buffer; the viewfinder path only
	 * runs beside it.
	 */
	if (!videoStreaming_) {
		videoStreaming_ = true;
		for (CamssPath &path : paths_) {
			if (!path.enabled)
				continue;

			ret = path.video->streamOn();
			if (ret) {
				LOG(Camss, Error) << "Failed to start "
						  << path.video->deviceNode();
				break;
			}
		}
	}

	if (failed)
		tryComplete(&info);
}

void CamssCameraData::metadataReady(unsigned int frame, const ControlList &metadata)
{
	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	CamssFrameInfo &info = it->second;
	info.request->_d()->metadata().merge(metadata);
	info.metadataDone = true;

	/* The CPP filters by the total gain of the newest frame */
	const auto again = metadata.get(controls::AnalogueGain);
	if (again) {
		const auto dgain = metadata.get(controls::DigitalGain);
		cppGain_ = *again * (dgain ? *dgain : 1.0);
	}

	tryComplete(&info);
}

void CamssCameraData::setSensorControls(unsigned int frame,
					const ControlList &sensorControls,
					const ControlList &lensControls)
{
	if (!delayedCtrls_->push(sensorControls))
		LOG(Camss, Error) << "Sensor controls of frame " << frame
				  << " dropped: only exposure, analogue gain,"
				  << " vblank and hblank are delayed";

	CameraLens *lens = sensor_->focusLens();
	if (!lens || !lensControls.contains(V4L2_CID_FOCUS_ABSOLUTE))
		return;

	const ControlValue &focus = lensControls.get(V4L2_CID_FOCUS_ABSOLUTE);
	lens->setFocusPosition(focus.get<int32_t>());
}

/* -----------------------------------------------------------------------------
 * Camera configuration
 */

CameraConfiguration::Status CamssCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Orientation requestedOrientation = orientation;
	combinedTransform_ = data_->sensor_->computeTransform(&orientation);
	if (orientation != requestedOrientation)
		status = Adjusted;

	/* Processed streams from the encoder and the viewfinder paths */
	const unsigned int maxStreams = data_->hasView() ? kNumPaths : 1;
	if (config_.size() > maxStreams) {
		config_.resize(maxStreams);
		status = Adjusted;
	}

	auto adjustSize = [&](StreamConfiguration &cfg, const Size &max) {
		Size size = cfg.size.expandedTo(kCamssMinSize)
				    .boundedTo(max)
				    .alignedDownTo(kCamssWidthAlign, kCamssHeightAlign);
		if (size != cfg.size) {
			LOG(Camss, Debug) << "Size adjusted to " << size;
			cfg.size = size;
			status = Adjusted;
		}
	};

	for (StreamConfiguration &cfg : config_) {
		if (cfg.pixelFormat != formats::NV12) {
			LOG(Camss, Debug) << "Format adjusted to " << formats::NV12;
			cfg.pixelFormat = formats::NV12;
			status = Adjusted;
		}

		adjustSize(cfg, data_->maxOutputSize());
	}

	/*
	 * The largest stream (the first of equal ones) takes the encoder path
	 * and picks the sensor mode, whatever the order of the streams.
	 */
	unsigned int enc = 0;
	for (unsigned int i = 1; i < config_.size(); i++) {
		if (area(config_[i].size) > area(config_[enc].size))
			enc = i;
	}

	unsigned int code = data_->bayerCode();
	if (!code) {
		LOG(Camss, Error) << "Sensor has no Bayer format";
		return Invalid;
	}

	/*
	 * The sensor mode must cover every stream, not only the largest: a
	 * 4:3 viewfinder beside 16:9 video needs the lines of the full array.
	 */
	Size needed;
	for (const StreamConfiguration &cfg : config_)
		needed.expandTo(cfg.size);

	/* 30 fps unless the application asks for faster */
	const int64_t minDuration = minFrameDuration.value_or(1000000 / 30);

	sensorMode_ = data_->sensorModeFor(needed, minDuration);

	/*
	 * A request holds its image buffer for about the same time whatever
	 * the frame rate, so a session faster than 30 fps needs more of them
	 * to keep one queued at every frame start: it takes the maximum.
	 */
	const unsigned int fps = (1000000 + minDuration / 2) / std::max<int64_t>(minDuration, 1);
	const unsigned int fps30 = std::max<unsigned int>(1, divRoundUp(fps, 30));
	const unsigned int bufferCount =
		std::min(fps30 > 1 ? kCamssMaxStreamBufferCount : kCamssStreamBufferCount, kCamssBufferCount);
	if (!sensorMode_)
		return Invalid;

	sensorFormat_.code = code;
	sensorFormat_.size = sensorMode_->size;

	for (unsigned int i = 0; i < config_.size(); i++) {
		StreamConfiguration &cfg = config_[i];
		const CamssPath &path = data_->paths_[i == enc ? kPathEnc : kPathView];

		/* Both paths scale down from the same sensor frame */
		adjustSize(cfg, sensorFormat_.size);

		/*
		 * Lines padded as gralloc pads them, so that the HAL can hand
		 * Android's buffers to the camera as they are.
		 */
		const unsigned int stride = utils::alignUp(cfg.size.width, kCamssStrideAlign);

		V4L2DeviceFormat format;
		format.fourcc = path.video->toV4L2PixelFormat(cfg.pixelFormat);
		format.size = cfg.size;
		format.planesCount = 1;
		format.planes[0].bpl = stride;
		format.planes[0].size = stride * cfg.size.height * 3 / 2;

		/*
		 * Video nodes place the chroma after the luma lines rounded up
		 * to 32 when the buffer covers those and the chroma lines
		 * rounded up to 16, the Venus encoder layout. Other paddings
		 * can't be written.
		 */
		const unsigned int paddedLines = utils::alignUp(cfg.size.height, 32);
		const unsigned int paddedSize =
			stride * (paddedLines + utils::alignUp((cfg.size.height + 1) / 2, 16));
		if (cfg.lumaLines && cfg.lumaLines != cfg.size.height) {
			if (cfg.lumaLines == paddedLines)
				format.planes[0].size = paddedSize;
			else
				cfg.lumaLines = 0;
		}

		int ret = path.video->tryFormat(&format);
		if (ret)
			return Invalid;

		if (format.size != cfg.size || format.planes[0].bpl < stride) {
			LOG(Camss, Error) << path.video->deviceNode() << " gives "
					  << format << " for " << cfg.size;
			return Invalid;
		}

		if (cfg.lumaLines && format.planes[0].size < paddedSize) {
			LOG(Camss, Debug) << path.video->deviceNode()
					  << " can't pad the luma plane";
			cfg.lumaLines = 0;
		}

		cfg.stride = format.planes[0].bpl;
		cfg.frameSize = format.planes[0].size;

		if (!cfg.bufferCount)
			cfg.bufferCount = bufferCount;

		cfg.setStream(const_cast<Stream *>(&path.stream));

		LOG(Camss, Debug) << "Output " << cfg.toString() << " stride "
				  << cfg.stride << " on "
				  << path.subdev->entity()->name()
				  << " from sensor " << sensorFormat_;
	}

	return status;
}

/* -----------------------------------------------------------------------------
 * Pipeline handler
 */

PipelineHandlerCamss::PipelineHandlerCamss(CameraManager *manager)
	: PipelineHandler(manager, kCamssBufferCount)
{
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerCamss::generateConfiguration(Camera *camera,
					    std::span<const StreamRole> roles)
{
	CamssCameraData *data = cameraData(camera);
	auto config = std::make_unique<CamssCameraConfiguration>(data);

	if (roles.empty())
		return config;

	const unsigned int maxStreams = data->hasView() ? kNumPaths : 1;
	if (roles.size() > maxStreams) {
		LOG(Camss, Error) << "Only " << maxStreams << " streams are supported";
		return nullptr;
	}

	Size maxSize = data->maxOutputSize();
	std::vector<Size> sizes;

	for (const StreamRole &role : roles) {
		switch (role) {
		case StreamRole::StillCapture:
			sizes.push_back(maxSize);
			break;

		case StreamRole::VideoRecording:
		case StreamRole::Viewfinder:
			sizes.push_back(Size{ 1920, 1080 }.boundedTo(maxSize));
			break;

		default:
			LOG(Camss, Error) << "Stream role " << role << " not supported";
			return nullptr;
		}
	}

	/*
	 * validate() gives the encoder path to the largest stream: keep a
	 * viewfinder beside another stream smaller than it, so that it lands
	 * on the viewfinder path.
	 */
	if (roles.size() == kNumPaths) {
		for (unsigned int i = 0; i < kNumPaths; i++) {
			const unsigned int other = 1 - i;
			if (roles[i] == StreamRole::Viewfinder &&
			    roles[other] != StreamRole::Viewfinder &&
			    area(sizes[i]) >= area(sizes[other]))
				sizes[i] = Size{ 1280, 720 }.boundedTo(sizes[other]);
		}
	}

	std::map<PixelFormat, std::vector<SizeRange>> streamFormats = {
		{ formats::NV12, { SizeRange(kCamssMinSize, maxSize,
					     kCamssWidthAlign, kCamssHeightAlign) } },
	};

	for (const Size &size : sizes) {
		StreamConfiguration cfg{ StreamFormats{ streamFormats } };
		cfg.pixelFormat = formats::NV12;
		cfg.size = size;
		cfg.bufferCount = kCamssStreamBufferCount;

		config->addConfiguration(cfg);
	}

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

int PipelineHandlerCamss::configure(Camera *camera, CameraConfiguration *c)
{
	CamssCameraData *data = cameraData(camera);
	CamssCameraConfiguration *config = static_cast<CamssCameraConfiguration *>(c);
	int ret;

	/* validate() put each stream on a path */
	const StreamConfiguration *pathConfigs[kNumPaths] = {};
	for (const StreamConfiguration &cfg : *config) {
		CamssPath *path = data->pathOf(cfg.stream());
		if (!path)
			return -EINVAL;
		pathConfigs[path - data->paths_] = &cfg;
	}

	if (!pathConfigs[kPathEnc]) {
		LOG(Camss, Error) << "No stream on the encoder path";
		return -EINVAL;
	}

	for (CamssPath &path : data->paths_)
		path.enabled = false;

	ret = data->enableRoute(pathConfigs[kPathView] != nullptr);
	if (ret)
		return ret;

	/* Bayer from the sensor, unchanged up to the PIX sink */
	V4L2SubdeviceFormat format = config->sensorFormat_;
	ret = data->sensor_->setFormat(&format, config->combinedTransform_);
	if (ret)
		return ret;

	/* The format selects the default interval of its size */
	if (config->sensorMode_) {
		ret = data->applySensorMode(*config->sensorMode_);
		if (ret)
			return ret;
	}

	const unsigned int bayer = format.code;
	const Size sensorSize = format.size;

	for (V4L2Subdevice *sd : { data->csiphy_.get(), data->csid_.get(),
				   data->ispif_.get() }) {
		ret = sd->setFormat(kSinkPad, &format);
		if (ret)
			return ret;

		ret = sd->getFormat(kSourcePad, &format);
		if (ret)
			return ret;

		if (format.code != bayer || format.size != sensorSize) {
			LOG(Camss, Error) << sd->entity()->name()
					  << " does not pass " << config->sensorFormat_
					  << " through, gives " << format;
			return -EINVAL;
		}
	}

	/*
	 * The viewfinder path scales what the PIX line takes in: both sinks
	 * get the same format, the encoder path first.
	 */
	Rectangle crop;
	Size compose;
	for (unsigned int i = 0; i < kNumPaths; i++) {
		if (!pathConfigs[i])
			continue;

		CamssPath &path = data->paths_[i];
		Rectangle pathCrop;
		Size pathCompose;
		ret = data->configurePath(path, *pathConfigs[i], format,
					  &pathCrop, &pathCompose);
		if (ret)
			return ret;

		path.enabled = true;

		LOG(Camss, Info) << camera->id() << ": "
				 << path.subdev->entity()->name()
				 << " scales to " << pathCompose << ", output "
				 << pathCrop << ", stride " << pathConfigs[i]->stride;

		if (i == kPathEnc) {
			crop = pathCrop;
			compose = pathCompose;
		}
	}

	V4L2DeviceFormat metaFormat;
	metaFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_PARAMS);
	ret = data->params_->setFormat(&metaFormat);
	if (ret)
		return ret;
	if (metaFormat.fourcc != V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_PARAMS) ||
	    metaFormat.planes[0].size < CAMSS_VFE46_PARAMS_MAX_SIZE) {
		LOG(Camss, Error) << "Unexpected parameters format " << metaFormat;
		return -EINVAL;
	}

	metaFormat = {};
	metaFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_STATS);
	ret = data->stats_->setFormat(&metaFormat);
	if (ret)
		return ret;
	if (metaFormat.fourcc != V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_STATS) ||
	    metaFormat.planes[0].size < kCamssStatsBufferSize) {
		LOG(Camss, Error) << "Unexpected statistics format " << metaFormat;
		return -EINVAL;
	}

	ipa::camss::IPAConfigInfo ipaConfig{};
	ret = data->sensor_->sensorInfo(&ipaConfig.sensorInfo);
	if (ret)
		return ret;

	ipaConfig.sensorControls = data->sensor_->controls();
	if (CameraLens *lens = data->sensor_->focusLens())
		ipaConfig.lensControls = lens->controls();
	ipaConfig.outputSize = pathConfigs[kPathEnc]->size;
	/* The encoder output's area in the sensor output frame */
	ipaConfig.inputCrop = crop.scaledBy(sensorSize, compose);

	ControlInfoMap ipaControls;
	ret = data->ipa_->configure(ipaConfig, &ipaControls);
	if (ret) {
		LOG(Camss, Error) << "Failed to configure the IPA";
		return ret;
	}

	data->updateControls(ipaControls);

	LOG(Camss, Info) << camera->id() << ": sensor " << format
			 << (config->sensorMode_ && config->sensorMode_->interval
				     ? " at its faster frame interval" : "")
			 << ", up to "
			 << (config->sensorMode_ ? 1e6 / config->sensorMode_->minFrameDuration : 0)
			 << " fps";

	return 0;
}

int PipelineHandlerCamss::exportFrameBuffers(Camera *camera, Stream *stream,
					     std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	CamssPath *path = cameraData(camera)->pathOf(stream);
	if (!path)
		return -EINVAL;

	unsigned int count = stream->configuration().bufferCount;

	return path->video->exportBuffers(count, buffers);
}

int PipelineHandlerCamss::allocateBuffers(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);
	unsigned int ipaBufferId = 1;
	int ret;

	auto addBuffers = [&](const std::vector<std::unique_ptr<FrameBuffer>> &buffers,
			      std::queue<FrameBuffer *> &available) {
		for (const std::unique_ptr<FrameBuffer> &buffer : buffers) {
			std::span<const FrameBuffer::Plane> planes = buffer->planes();

			buffer->setCookie(ipaBufferId++);
			data->ipaBuffers_.emplace_back(buffer->cookie(),
						       std::vector<FrameBuffer::Plane>{ planes.begin(),
											planes.end() });
			available.push(buffer.get());
		}
	};

	ret = data->params_->allocateBuffers(kCamssBufferCount, &data->paramsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->paramsBuffers_, data->availableParamsBuffers_);

	ret = data->stats_->allocateBuffers(kCamssBufferCount, &data->statsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->statsBuffers_, data->availableStatsBuffers_);
	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_)
		data->statsMaps_.emplace(buffer.get(),
					 MappedFrameBuffer(buffer.get(), MappedFrameBuffer::MapFlag::Read));

	data->ipa_->mapBuffers(data->ipaBuffers_);

	/* As many V4L2 slots as requests may be in flight */
	for (CamssPath &path : data->paths_) {
		if (!path.enabled)
			continue;

		const StreamConfiguration &cfg = path.stream.configuration();
		unsigned int count = std::max(cfg.bufferCount, kCamssBufferCount);

		/* NV12 streams, previews and stills alike, go through the CPP */
		path.cpp = data->cppFd_ >= 0 && !data->cppDenoise_.entries.empty() &&
			   cfg.pixelFormat == formats::NV12;
		if (path.cpp) {
			ret = path.video->allocateBuffers(std::min(count, kCamssCppBufferCount),
							  &path.cppBuffers);
			if (ret < 0) {
				LOG(Camss, Warning) << "No CPP buffers: " << ret;
				path.cpp = false;
			} else {
				for (const std::unique_ptr<FrameBuffer> &b : path.cppBuffers)
					path.cppFree.push(b.get());
				LOG(Camss, Info) << "CPP noise reduction on " << cfg.toString();
				continue;
			}
		}

		ret = path.video->importBuffers(count);
		if (ret < 0)
			return ret;
	}

	return 0;
}

void PipelineHandlerCamss::freeBuffers(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	if (!data->ipaBuffers_.empty()) {
		std::vector<unsigned int> ids;
		for (const IPABuffer &buffer : data->ipaBuffers_)
			ids.push_back(buffer.id);
		data->ipa_->unmapBuffers(ids);
	}
	data->ipaBuffers_.clear();

	data->availableParamsBuffers_ = {};
	data->availableStatsBuffers_ = {};
	data->paramsBuffers_.clear();
	data->statsMaps_.clear();
	data->statsBuffers_.clear();

	for (CamssPath &path : data->paths_) {
		if (path.enabled && path.video->releaseBuffers())
			LOG(Camss, Error) << "Failed to release the image buffers of "
					  << path.video->deviceNode();
		path.cppTargets.clear();
		path.cppPending = {};
		path.cppFree = {};
		path.cppBuffers.clear();
		path.cpp = false;
	}
	if (data->params_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release parameters buffers";
	if (data->stats_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release statistics buffers";
}

int PipelineHandlerCamss::start(Camera *camera, [[maybe_unused]] const ControlList *controls)
{
	CamssCameraData *data = cameraData(camera);
	int ret;

	ret = allocateBuffers(camera);
	if (ret) {
		freeBuffers(camera);
		return ret;
	}

	ret = data->ipa_->start();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the IPA";
		freeBuffers(camera);
		return ret;
	}

	/*
	 * The sensor starts streaming with the exposure auto exposure starts
	 * from, not with what the last session left in it.
	 */
	ControlList sensorControls;
	data->ipa_->startControls(0, &sensorControls);
	/* The frame length bounds the exposure: it goes first, on its own */
	int failed = 0;
	if (sensorControls.contains(V4L2_CID_VBLANK)) {
		ControlList frameLength(data->sensor_->controls());
		frameLength.set(V4L2_CID_VBLANK,
				sensorControls.get(V4L2_CID_VBLANK).get<int32_t>());
		failed = data->sensor_->setControls(&frameLength);
	}
	if (data->sensor_->setControls(&sensorControls) || failed)
		LOG(Camss, Warning) << "Failed to set the starting exposure";

	data->delayedCtrls_->reset();

	ret = data->paths_[kPathEnc].subdev->setFrameStartEnabled(true);
	if (ret)
		LOG(Camss, Warning) << "No frame start events: " << strerror(-ret);

	/*
	 * Parameters before the image nodes, statistics before them as well
	 * so their sequence counts from the first frame. The image nodes
	 * themselves start with the first request's parameters, in
	 * paramsComputed().
	 */
	ret = data->params_->streamOn();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the parameters node";
		data->ipa_->stop();
		freeBuffers(camera);
		return ret;
	}

	ret = data->stats_->streamOn();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the statistics node";
		data->params_->streamOff();
		data->ipa_->stop();
		freeBuffers(camera);
		return ret;
	}

	data->videoStreaming_ = false;
	data->running_ = true;

	return 0;
}

void PipelineHandlerCamss::stopDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	data->running_ = false;

	/*
	 * Images first, the viewfinder before the encoder node that runs the
	 * PIX line, statistics after them, then parameters.
	 */
	for (unsigned int i = kNumPaths; i-- > 0;) {
		CamssPath &path = data->paths_[i];
		if (path.enabled)
			path.video->streamOff();
	}
	data->paths_[kPathEnc].subdev->setFrameStartEnabled(false);
	data->videoStreaming_ = false;
	data->stats_->streamOff();
	data->params_->streamOff();

	data->ipa_->stop();

	data->cancelPending();

	freeBuffers(camera);
}

int PipelineHandlerCamss::queueRequestDevice(Camera *camera, Request *request)
{
	CamssCameraData *data = cameraData(camera);

	for (const auto &[stream, buffer] : request->buffers()) {
		CamssPath *path = data->pathOf(stream);
		if (!path || !path->enabled) {
			LOG(Camss, Error) << "Request has a buffer for an unconfigured stream";
			return -EINVAL;
		}
	}

	CamssFrameInfo *info = data->prepareFrameInfo(request);
	if (!info)
		return -ENOBUFS;

	data->ipa_->queueRequest(request->sequence(), request->controls());
	data->ipa_->computeParams(request->sequence(), info->paramsBuffer->cookie());

	return 0;
}

bool PipelineHandlerCamss::match(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("qcom-camss");
	dm.add("msm_vfe0_pix");
	dm.add("msm_vfe0_video3");
	dm.add("msm_vfe0_isp_params");
	dm.add("msm_vfe0_isp_stats");

	media_ = acquireMediaDevice(enumerator, dm);
	if (!media_)
		return false;

	/* Sensors and the csiphy each one is wired to, by csiphy index */
	std::vector<std::tuple<unsigned int, MediaEntity *, MediaEntity *>> sensors;
	const std::string csiphyPrefix = "msm_csiphy";

	for (MediaEntity *entity : media_->entities()) {
		if (entity->function() != MEDIA_ENT_F_CAM_SENSOR)
			continue;

		for (const MediaPad *pad : entity->pads()) {
			if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
				continue;

			for (MediaLink *link : pad->links()) {
				MediaEntity *csiphy = link->sink()->entity();
				const std::string &name = csiphy->name();
				if (name.compare(0, csiphyPrefix.size(), csiphyPrefix))
					continue;

				unsigned int index = std::strtoul(name.c_str() + csiphyPrefix.size(),
								  nullptr, 10);
				sensors.emplace_back(index, entity, csiphy);
			}
		}
	}

	std::sort(sensors.begin(), sensors.end(),
		  [](const auto &a, const auto &b) { return std::get<0>(a) < std::get<0>(b); });

	auto linked = [&](const std::string &source, const std::string &sink) {
		return media_->getEntityByName(source) && media_->getEntityByName(sink) &&
		       media_->link(source, kSourcePad, sink, kSinkPad);
	};

	/*
	 * Each sensor takes the csid and ispif of its csiphy's index when the
	 * graph links them, else those of its rank.
	 */
	std::set<unsigned int> usedCsids;
	unsigned int registered = 0;
	for (unsigned int i = 0; i < sensors.size(); i++) {
		auto [index, sensor, csiphy] = sensors[i];

		unsigned int vfe = vfeForCsiphy(index);
		/* A kernel without a VFE1 ISP runs every sensor on VFE0 */
		if (vfe && !media_->getEntityByName("msm_vfe" + std::to_string(vfe) + "_isp_params"))
			vfe = 0;
		const std::string vfeName = "msm_vfe" + std::to_string(vfe);
		if (!media_->getEntityByName(vfeName + "_isp_params")) {
			LOG(Camss, Warning) << "No " << vfeName << " ISP for " << sensor->name();
			continue;
		}

		std::optional<unsigned int> csid;
		for (unsigned int candidate : { index, i }) {
			const std::string csidName = "msm_csid" + std::to_string(candidate);
			const std::string ispifName = "msm_ispif" + std::to_string(candidate);
			if (!usedCsids.count(candidate) &&
			    linked(csiphy->name(), csidName) &&
			    linked(csidName, ispifName) &&
			    linked(ispifName, vfeName + "_pix")) {
				csid = candidate;
				break;
			}
		}

		if (!csid) {
			LOG(Camss, Warning) << "No csid and ispif route from "
					    << csiphy->name() << " to " << vfeName;
			continue;
		}

		usedCsids.insert(*csid);

		auto data = std::make_unique<CamssCameraData>(this, *csid, vfe);
		if (data->init(media_.get(), sensor, csiphy)) {
			LOG(Camss, Error) << "Failed to set up " << sensor->name();
			continue;
		}

		if (data->loadIPA()) {
			LOG(Camss, Error) << "Failed to load the IPA for " << sensor->name();
			continue;
		}

		LOG(Camss, Info) << sensor->name() << " on msm_csiphy" << index
				 << ", msm_csid" << *csid << ", msm_ispif" << *csid
				 << ", " << vfeName
				 << (data->hasView() ? " with the viewfinder path" : "");

		const std::string id = data->sensor_->id();
		std::set<Stream *> streams;
		for (CamssPath &path : data->paths_) {
			if (path.video)
				streams.insert(&path.stream);
		}
		std::shared_ptr<Camera> camera = Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered++;
	}

	return registered > 0;
}

/*
 * Cameras sharing a VFE can't run together: only one of them may be
 * acquired at a time.
 */
bool PipelineHandlerCamss::acquireDevice(Camera *camera)
{
	const unsigned int vfe = cameraData(camera)->vfeIndex_;
	auto it = vfeUsers_.find(vfe);
	if (it != vfeUsers_.end() && it->second != camera) {
		LOG(Camss, Info) << "msm_vfe" << vfe << " is in use by "
				 << it->second->id();
		return false;
	}

	vfeUsers_[vfe] = camera;

	return true;
}

void PipelineHandlerCamss::releaseDevice(Camera *camera)
{
	auto it = vfeUsers_.find(cameraData(camera)->vfeIndex_);
	if (it != vfeUsers_.end() && it->second == camera)
		vfeUsers_.erase(it);
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerCamss, "camss")

} /* namespace libcamera */
