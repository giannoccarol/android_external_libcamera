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
#include <sys/mman.h>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/qcom-camss-vfe46.h>
#include <linux/qcom-cpp.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#include <libyuv/scale.h>
#include <libyuv/scale_uv.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/property_ids.h>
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
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "cpp_message.h"
#include "cpp_tuning.h"
#include "flash_light.h"
#include "sensor_exposure.h"

namespace libcamera {

using namespace std::chrono_literals;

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
/* Raw frames are large (25 MB of the IMX230), and not in every request */
constexpr unsigned int kCamssRawBufferCount = 4;

constexpr Size kCamssMinSize = { 160, 120 };

/* The PIX write master writes lines in multiples of 16 pixels */
constexpr unsigned int kCamssWidthAlign = 16;
constexpr unsigned int kCamssHeightAlign = 2;

/* NV12 line stride, as Android's gralloc (minigbm msm) lays out NV12 */
constexpr unsigned int kCamssStrideAlign = 128;

/* Largest digital zoom */
constexpr unsigned int kCamssMaxZoom = 4;

/*
 * Frame starts the raw node keeps running for without buffers. Stopping it
 * takes two frames, which nothing should be waiting for.
 */
constexpr unsigned int kCamssRawIdleFrames = 10;

/*
 * Images and statistics whose ends are less than this apart, in nanoseconds,
 * are of the same frame: less than half of one at 120 fps.
 */
constexpr uint64_t kCamssSameFrame = 4000000;

/* Statistics kept for images that are late, before they are given up */
constexpr unsigned int kCamssStatsKept = 4;

/* Where the IPA expects a buffer of statistics, for a frame without any */
constexpr uint32_t kCamssNoStats = std::numeric_limits<uint32_t>::max();

/* Largest downscale of the PIX scaler, per direction */
constexpr unsigned int kCamssScalerRatioMax = 16;

constexpr unsigned int kCamssStatsBufferSize = 0x17e000;

/* camss entity pads */
/* How long to wait for a csiphy in use by its other sensor */
constexpr unsigned int kCamssRouteTries = 40;
constexpr std::chrono::milliseconds kCamssRouteWait{ 25 };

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

/* Output paths: two of the PIX line, then the raw frames of the sensor */
enum CamssPathId : unsigned int {
	kPathEnc = 0,
	kPathView = 1,
	kNumPixPaths = 2,
	kPathRaw = 2,
	kNumPaths = 3,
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
	 * Configuration in use. The encoder path runs the PIX line even for a
	 * session with only raw frames, which has no stream for it.
	 */
	StreamConfiguration config;

	/*
	 * Noise reduction and sharpening in the CPP: the VFE writes internal
	 * buffers, the CPP filters each into the request's buffer.
	 */
	bool cpp = false;
	std::vector<std::unique_ptr<FrameBuffer>> cppBuffers;
	std::queue<FrameBuffer *> cppFree;
	/* internal buffer -> the request buffer it is for */
	std::map<FrameBuffer *, FrameBuffer *> cppTargets;
	/* request buffers waiting for an internal buffer */
	std::queue<FrameBuffer *> cppPending;

	/* Images handed over since the start, those still to come included */
	uint32_t images = 0;

	/*
	 * Part of the sensor frame the output shows without a zoom, and the
	 * scaler and crop in use.
	 */
	double viewX = 0, viewY = 0, viewWidth = 0, viewHeight = 0;
	Size compose;
	Rectangle crop;

	/*
	 * The scaler of the VFE only makes images smaller. For a zoom beyond
	 * the pixels of the sensor the CPP filters into a buffer of ours, whose
	 * middle is then enlarged into the one of the request.
	 */
	SharedFD scratchFd;
	void *scratch = nullptr;
	size_t scratchSize = 0;

	/* The lines before the chroma, with those added for a video encoder */
	unsigned int lumaLines() const
	{
		return config.lumaLines ? config.lumaLines : config.size.height;
	}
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

/* What the CPP makes of an image */
struct CamssFilter {
	bool denoise = true;
	/* 1.0 as the tuning has it, 0.0 none */
	double sharpness = 1.0;
	/* A picture to keep, not one of a preview or of a video */
	bool still = false;
};

/* A sensor mode: a frame size, and a frame interval set after the format */
struct CamssSensorMode {
	Size size;
	std::optional<struct v4l2_fract> interval;
	/* Shortest frame duration, in microseconds */
	int64_t minFrameDuration;
	/* Area of the pixel array the mode reads out */
	Rectangle analogCrop;
};

/* The statistics of a frame, and the time of its end */
struct CamssFrameStats {
	FrameBuffer *buffer;
	uint32_t sequence;
	uint64_t timestamp;
	bool used;
};

struct CamssFrameInfo {
	Request *request;
	FrameBuffer *paramsBuffer;

	bool paramsDone;
	bool metadataDone;

	/* The end of the frame of its images, once they are in */
	uint64_t timestamp;
	/* Given the statistics of that frame */
	bool statsDone;

	/* Bytes of parameters, once computed */
	uint32_t paramsSize;
	/*
	 * The exposure the request asks for (manual), or the one automatic
	 * exposure had got to. An exact one has to be in force for the images,
	 * which are then in flight.
	 */
	ControlList sensorControls;
	bool manual;
	bool exact;
	bool exactInFlight;
	/* Its buffers are with the driver, or were */
	bool queued;
	/* The level of the light its images need */
	uint32_t light;

	/* The middle of each image to enlarge, for the zooms that take it */
	std::array<Rectangle, kNumPixPaths> enlarge;
	CamssFilter filter;
	/* Its picture, not filtered yet: that takes the gain it was taken with */
	FrameBuffer *unfiltered;
};

class CamssCameraData : public Camera::Private
{
public:
	CamssCameraData(PipelineHandler *pipe, unsigned int csid, unsigned int vfe)
		: Camera::Private(pipe), csidIndex_(csid), vfeIndex_(vfe),
		  running_(false), videoStreaming_(false)
	{
	}

	int init(MediaDevice *media, MediaLink *input);
	int loadIPA();

	unsigned int bayerCode() const;
	void probeSensorModes();
	const CamssSensorMode *sensorModeFor(const Size &output,
					     int64_t minFrameDuration) const;
	int applySensorMode(const CamssSensorMode &mode);
	Size maxOutputSize() const;
	unsigned int linePadding() const;

	bool hasView() const { return paths_[kPathView].video != nullptr; }
	bool hasRaw() const { return paths_[kPathRaw].video != nullptr; }
	CamssPath *pathOf(const Stream *stream);
	PixelFormat rawFormat() const;
	const CamssSensorMode *rawSensorMode() const;
	Size rawSize() const;

	void initRaw(MediaDevice *media);
	int disableLinks(MediaPad *pad, const MediaLink *keep = nullptr);
	int setRoute(bool view, bool raw);
	int enableRoute(bool view, bool raw);
	int configureRaw(const StreamConfiguration &cfg,
			 const V4L2SubdeviceFormat &input);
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
	void finishImage(FrameBuffer *buffer);
	void imagesDone(CamssFrameInfo &info);
	void paramsBufferReady(FrameBuffer *buffer);
	void statsBufferReady(FrameBuffer *buffer);
	void matchStats();
	void releaseStats(FrameBuffer *buffer);

	void frameStarted(uint32_t sequence);
	void queueWaiting();
	bool setExposure(CamssFrameInfo &info);
	void queueFrame(CamssFrameInfo &info);
	uint32_t completeParams(CamssFrameInfo &info);
	void setZoom(const Rectangle &crop);
	Rectangle zoomPath(CamssPath &path, const Rectangle &crop);

	void paramsComputed(unsigned int frame, uint32_t bytesused, bool manual,
			    uint32_t light, const ControlList &sensorControls);
	void metadataReady(unsigned int frame, const ControlList &metadata);
	void setSensorControls(unsigned int frame, const ControlList &sensorControls,
			       const ControlList &lensControls, uint32_t light);
	bool lightNext() const;
	unsigned int capturing() const;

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

	/* The raw frames leave the csid through an ispif of their own */
	std::unique_ptr<V4L2Subdevice> rawIspif_;
	MediaLink *rawIspifLink_ = nullptr;

	std::unique_ptr<ipa::camss::IPAProxyCamss> ipa_;

	IPACameraSensorInfo sensorInfo_;
	camss::SensorExposure exposure_;
	/* The frame the sensor is sending */
	uint32_t frame_ = 0;
	/* Requests with their parameters, waiting for their turn */
	std::deque<unsigned int> waiting_;
	/* Requests whose images need the exposure to stay as it is */
	unsigned int exactFrames_ = 0;
	/* The last request had an exposure of its own, and the last that did */
	bool manualExposure_ = false;
	std::optional<unsigned int> lastManual_;
	/* Where automatic exposure goes on from, after the exact ones */
	std::optional<ControlList> resume_;

	/* The light, and what the pictures and the measures before them need */
	camss::FlashLight light_;
	uint32_t pictureLight_ = 0;
	uint32_t meteringLight_ = 0;
	unsigned int litFrames_ = 0;

	/* The part of the picture asked for, and what it takes of the CPU */
	Rectangle zoom_;
	std::array<Rectangle, kNumPixPaths> enlarge_;
	CamssFilter filter_;

	bool rawStreaming_ = false;
	unsigned int rawQueued_ = 0;
	unsigned int rawIdle_ = 0;

	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	/* Where the CPU sees them: the image of the ones, the frame of the others */
	std::map<const FrameBuffer *, MappedFrameBuffer> paramsMaps_;
	std::map<const FrameBuffer *, MappedFrameBuffer> statsMaps_;
	std::queue<FrameBuffer *> availableParamsBuffers_;
	/* Statistics that wait for the images of their frame, in order */
	std::list<CamssFrameStats> newStats_;
	/* The IPA's, by request */
	std::map<unsigned int, FrameBuffer *> ipaStats_;
	/* The end of the newest frame that images have come from */
	uint64_t newestImage_ = 0;
	std::vector<IPABuffer> ipaBuffers_;

	std::map<unsigned int, CamssFrameInfo> frameInfos_;

	std::vector<CamssSensorMode> sensorModes_;

	bool running_;
	bool videoStreaming_;

	/*
	 * Noise reduction and sharpening in the CPP: the device, the tuning of
	 * the sensor or only its noise reduction tables, the last gain.
	 */
	int cppFd_ = -1;
	camss::CppTuning cppTuning_;
	CamssCppDenoise cppDenoise_;
	double cppGain_ = 1.0;
	double cppContrast_ = 1.0;
	bool hasCpp() const
	{
		return cppFd_ >= 0 && (!cppTuning_.empty() || !cppDenoise_.entries.empty());
	}
	int runCpp(CamssPath &path, FrameBuffer *in, const SharedFD &out,
		   uint32_t outOffset, const CamssFilter &filter);
	int filterImage(CamssPath &path, FrameBuffer *in, FrameBuffer *out,
			const Rectangle &enlarge, const CamssFilter &filter);
	int allocateScratch(CamssPath &path);
	void freeScratch(CamssPath &path);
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

	static bool isColour(const MediaEntity *sensor);

	int allocateBuffers(Camera *camera);
	void freeBuffers(Camera *camera);

	std::shared_ptr<MediaDevice> media_;

	/* The camera using each VFE, as cameras may share one */
	std::map<unsigned int, Camera *> vfeUsers_;
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

int CamssCameraData::init(MediaDevice *media, MediaLink *input)
{
	MediaEntity *sensor = input->source()->entity();
	MediaEntity *csiphy = input->sink()->entity();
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

	route_.push_back(input);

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

	initRaw(media);

	exposure_.init(sensor_->device(), sensor_->sensorDelays());

	/* The phones have one, beside the rear camera */
	if (properties_.get(properties::Location) == properties::LocationBack)
		light_.find();

	params_->bufferReady.connect(this, &CamssCameraData::paramsBufferReady);
	stats_->bufferReady.connect(this, &CamssCameraData::statsBufferReady);
	/* Sensor controls are clocked by the PIX line frame starts */
	enc.subdev->frameStart.connect(this, &CamssCameraData::frameStarted);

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

	int ret = sensor_->sensorInfo(&sensorInfo_);
	if (ret)
		return ret;

	CameraLens *lens = sensor_->focusLens();
	ControlInfoMap lensControls = lens ? lens->controls() : ControlInfoMap{};

	ControlInfoMap ipaControls;
	ret = ipa_->init({ tuningFile, sensor_->model() }, sensorInfo_,
			 sensor_->controls(), lensControls, &ipaControls);
	if (ret) {
		LOG(Camss, Error) << "Failed to initialise the camss IPA";
		return ret;
	}

	/* The CPP filters the images, when the kernel has it and there is a tuning */
	const std::string cppTuning = tuningFile.substr(0, tuningFile.rfind('/') + 1) +
				      sensor_->model() + "-cpp";
	if (!cppTuning_.load(cppTuning + ".yaml") || !cppDenoise_.load(cppTuning + "-wnr.bin")) {
		cppFd_ = ::open("/dev/qcom-cpp", O_RDWR | O_CLOEXEC);
		if (cppFd_ < 0)
			LOG(Camss, Info) << "No CPP: " << strerror(errno);
	}

	updateControls(ipaControls);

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

/* The packed format of the sensor's frames as they are in memory */
PixelFormat CamssCameraData::rawFormat() const
{
	BayerFormat bayer = BayerFormat::fromMbusCode(bayerCode());
	if (!bayer.isValid())
		return {};

	bayer.packing = BayerFormat::Packing::CSI2;

	return bayer.toPixelFormat();
}

/* Raw frames are of the whole picture, at the sensor's own resolution */
const CamssSensorMode *CamssCameraData::rawSensorMode() const
{
	const CamssSensorMode *best = nullptr;

	for (const CamssSensorMode &mode : sensorModes_) {
		if (!best || area(mode.size) > area(best->size) ||
		    (mode.size == best->size &&
		     mode.minFrameDuration < best->minFrameDuration))
			best = &mode;
	}

	return best;
}

Size CamssCameraData::rawSize() const
{
	const CamssSensorMode *mode = rawSensorMode();
	if (!mode)
		return {};

	return { mode->size.width - linePadding(), mode->size.height };
}

/*
 * Raw frames beside the processed ones: an RDI of the VFE takes what the csid
 * receives, through an ispif that no camera uses for its PIX line (they are
 * four, the cameras take the one of their csiphy). Older kernels only let a
 * csid feed one ispif: try both links to find out.
 */
void CamssCameraData::initRaw(MediaDevice *media)
{
	constexpr unsigned int kNumIspifs = 4;
	const std::string vfe = "msm_vfe" + std::to_string(vfeIndex_);
	const std::string ispif = "msm_ispif" + std::to_string(kNumIspifs - 1 - csidIndex_);
	const std::string csid = csid_->entity()->name();

	if (csidIndex_ >= kNumIspifs || !rawFormat().isValid() ||
	    !media->getEntityByName(ispif) || !media->getEntityByName(vfe + "_rdi0"))
		return;

	CamssPath raw;
	raw.subdev = V4L2Subdevice::fromEntityName(media, vfe + "_rdi0");
	raw.video = V4L2VideoDevice::fromEntityName(media, vfe + "_video0");
	rawIspif_ = V4L2Subdevice::fromEntityName(media, ispif);
	rawIspifLink_ = media->link(csid, kSourcePad, ispif, kSinkPad);
	raw.link = media->link(ispif, kSourcePad, vfe + "_rdi0", kSinkPad);

	if (!raw.subdev || !raw.video || !rawIspif_ || !rawIspifLink_ || !raw.link ||
	    raw.subdev->open() || raw.video->open() || rawIspif_->open())
		return;

	MediaLink *pix = route_.back();
	const bool pixEnabled = pix->flags() & MEDIA_LNK_FL_ENABLED;
	const bool both = (pixEnabled || !pix->setEnabled(true)) &&
			  !disableLinks(rawIspifLink_->sink(), rawIspifLink_) &&
			  ((rawIspifLink_->flags() & MEDIA_LNK_FL_ENABLED) ||
			   !rawIspifLink_->setEnabled(true));
	disableLinks(rawIspifLink_->sink());
	if (!pixEnabled)
		pix->setEnabled(false);
	if (!both) {
		LOG(Camss, Info) << csid << " feeds one ispif at a time: no raw frames";
		return;
	}

	raw.video->bufferReady.connect(this, &CamssCameraData::imageBufferReady);
	paths_[kPathRaw].subdev = std::move(raw.subdev);
	paths_[kPathRaw].video = std::move(raw.video);
	paths_[kPathRaw].link = raw.link;
}

/*
 * Disable the links of a pad, whichever camera they are of. The service of the
 * iris unlock changes the links too: what was read at the start may be old, and
 * the kernel does nothing for a link that is off already.
 */
int CamssCameraData::disableLinks(MediaPad *pad, const MediaLink *keep)
{
	for (MediaLink *link : pad->links()) {
		if (link == keep || (link->flags() & MEDIA_LNK_FL_IMMUTABLE))
			continue;

		int ret = link->setEnabled(false);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Enable this camera's sensor -> csiphy -> csid -> ispif -> pix links, ispif ->
 * pix_view for a second stream and csid -> ispif -> rdi for the raw frames,
 * and drop any other link into those sink pads. The other camera runs on its
 * own csid, ispif and VFE, so it is not affected. An enabled link needs valid
 * formats on its path even for the PIX line to start, so those of the unused
 * paths are disabled.
 */
int CamssCameraData::setRoute(bool view, bool raw)
{
	std::vector<MediaLink *> links = route_;
	links.push_back(paths_[kPathEnc].link);

	const std::pair<bool, MediaLink *> optional[] = {
		{ view, paths_[kPathView].link },
		{ raw, hasRaw() ? rawIspifLink_ : nullptr },
		{ raw, paths_[kPathRaw].link },
	};
	for (const auto &[wanted, link] : optional) {
		if (!link)
			continue;

		if (wanted) {
			links.push_back(link);
			continue;
		}

		int ret = disableLinks(link->sink());
		if (ret)
			return ret;
	}

	for (MediaLink *link : links) {
		int ret = disableLinks(link->sink(), link);
		/* A csiphy feeds one csid at a time */
		if (!ret && link->source()->entity() == csiphy_->entity())
			ret = disableLinks(link->source(), link);
		if (!ret && !(link->flags() & MEDIA_LNK_FL_IMMUTABLE))
			ret = link->setEnabled(true);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * The csiphy may have a second sensor: the infrared one of the iris unlock,
 * beside the front camera. The service that runs it stops when a camera opens,
 * and is done within a few frames.
 */
int CamssCameraData::enableRoute(bool view, bool raw)
{
	int ret = setRoute(view, raw);

	for (unsigned int i = 0; ret == -EBUSY && i < kCamssRouteTries; i++) {
		std::this_thread::sleep_for(kCamssRouteWait);
		ret = setRoute(view, raw);
	}

	if (ret)
		LOG(Camss, Error) << "Failed to set the links of "
				  << sensor_->id() << ": " << strerror(-ret);

	return ret;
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

	/*
	 * Even, as in zoomPath(): the chroma has half the columns and lines, and
	 * the driver refuses the zoom of every frame otherwise.
	 */
	Rectangle outputCrop{ static_cast<int>((scaledPicture - output.width) / 2) & ~1,
			      static_cast<int>((scaled.height - output.height) / 2) & ~1,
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

	const double ratioX = static_cast<double>(sensorSize.width) / scaled.width;
	const double ratioY = static_cast<double>(sensorSize.height) / scaled.height;
	path.viewX = outputCrop.x * ratioX;
	path.viewY = outputCrop.y * ratioY;
	path.viewWidth = output.width * ratioX;
	path.viewHeight = output.height * ratioY;
	path.compose = scaled;
	path.crop = outputCrop;

	return 0;
}

/*
 * Have an output show the part of the picture a zoom leaves of it: what its
 * proportions take of the crop, around the same point. Up to one pixel of the
 * sensor for each one of the output the scaler and the crop of the VFE do it,
 * with the parameters. Returns the area of the image to enlarge past that.
 */
Rectangle CamssCameraData::zoomPath(CamssPath &path, const Rectangle &crop)
{
	const Size &output = path.config.size;
	const Size &frame = sensorInfo_.outputSize;
	const Size area = sensorInfo_.activeArea.size();
	const double pictureWidth = frame.width - linePadding();

	auto widthIn = [&output](const Size &size) {
		return std::min<double>(size.width, static_cast<double>(size.height) *
							    output.width / output.height);
	};
	const double ratio = std::clamp(widthIn(crop.size()) / widthIn(area),
					1.0 / kCamssMaxZoom, 1.0);
	const double pixels = static_cast<double>(frame.width) / sensorInfo_.analogCrop.width;
	const double shiftX = (crop.x + crop.width / 2.0 - area.width / 2.0) * pixels;
	const double shiftY = (crop.y + crop.height / 2.0 - area.height / 2.0) * pixels;

	const double width = path.viewWidth * ratio;
	const double height = path.viewHeight * ratio;
	const double x = std::clamp(path.viewX + (path.viewWidth - width) / 2 + shiftX,
				    0.0, std::max(pictureWidth - width, 0.0));
	const double y = std::clamp(path.viewY + (path.viewHeight - height) / 2 + shiftY,
				    0.0, std::max(frame.height - height, 0.0));

	const double scale = std::min(output.width / width, 1.0);
	Size compose{ static_cast<unsigned int>(std::ceil(frame.width * scale)),
		      static_cast<unsigned int>(std::ceil(frame.height * scale)) };
	compose = compose.alignedUpTo(2, 2).boundedTo(frame).expandedTo(output);
	compose.width &= ~1U;

	/* The image around the middle of the view, within the frame */
	const double left = (x + width / 2) * compose.width / frame.width - output.width / 2.0;
	const double top = (y + height / 2) * compose.height / frame.height - output.height / 2.0;
	Rectangle window{
		static_cast<int>(std::clamp<double>(left, 0, compose.width - output.width)) & ~1,
		static_cast<int>(std::clamp<double>(top, 0, compose.height - output.height)) & ~1,
		output
	};

	path.compose = compose;
	path.crop = window;

	/* A pixel more or less is not worth it */
	if (width > output.width - 4)
		return {};

	const double dx = x * compose.width / frame.width - window.x;
	const double dy = y * compose.height / frame.height - window.y;
	Rectangle enlarge{
		static_cast<int>(std::lround(dx)) & ~1, static_cast<int>(std::lround(dy)) & ~1,
		static_cast<unsigned int>(std::lround(width)) & ~1U,
		static_cast<unsigned int>(std::lround(height)) & ~1U
	};
	return enlarge.boundedTo(Rectangle{ 0, 0, output });
}

void CamssCameraData::setZoom(const Rectangle &crop)
{
	if (crop == zoom_ || crop.isNull())
		return;

	for (unsigned int i = 0; i < kNumPixPaths; i++) {
		if (paths_[i].enabled)
			enlarge_[i] = zoomPath(paths_[i], crop);
	}
	zoom_ = crop;
}

/* Send the sensor frame to memory as it is */
int CamssCameraData::configureRaw(const StreamConfiguration &cfg,
				  const V4L2SubdeviceFormat &input)
{
	CamssPath &path = paths_[kPathRaw];

	for (V4L2Subdevice *sd : { rawIspif_.get(), path.subdev.get() }) {
		V4L2SubdeviceFormat format = input;
		int ret = sd->setFormat(kSinkPad, &format);
		if (ret)
			return ret;

		ret = sd->getFormat(kSourcePad, &format);
		if (ret)
			return ret;

		if (format.code != input.code || format.size != input.size) {
			LOG(Camss, Error) << sd->entity()->name()
					  << " does not pass " << input
					  << " through, gives " << format;
			return -EINVAL;
		}
	}

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = path.video->toV4L2PixelFormat(cfg.pixelFormat);
	videoFormat.size = input.size;
	videoFormat.planesCount = 1;
	int ret = path.video->setFormat(&videoFormat);
	if (ret)
		return ret;

	if (videoFormat.size != input.size ||
	    videoFormat.planes[0].bpl != cfg.stride ||
	    videoFormat.planes[0].size != cfg.frameSize) {
		LOG(Camss, Error) << path.video->deviceNode() << " gives "
				  << videoFormat << " for " << cfg.toString();
		return -EINVAL;
	}

	return 0;
}

void CamssCameraData::updateControls(const ControlInfoMap &ipaControls)
{
	ControlInfoMap::Map controls;

	for (const auto &[id, info] : ipaControls)
		controls.emplace(id, info);

	const Size area = sensorInfo_.activeArea.size();
	if (!area.isNull()) {
		const Rectangle whole{ 0, 0, area };
		controls[&controls::ScalerCrop] =
			ControlInfo(Rectangle{ 0, 0, area.width / kCamssMaxZoom,
					       area.height / kCamssMaxZoom },
				    whole, whole);
	}
	controls[&controls::draft::StillCapture] = ControlInfo(false, true, false);
	controls[&controls::draft::VideoCapture] = ControlInfo(false, true, false);
	if (!light_.exists()) {
		controls.erase(&controls::draft::AeFlashMode);
		controls.erase(&controls::draft::FlashMode);
	}
	controls[&controls::draft::NoiseReductionMode] = ControlInfo(
		{ { ControlValue(controls::draft::NoiseReductionModeOff),
		    ControlValue(controls::draft::NoiseReductionModeFast),
		    ControlValue(controls::draft::NoiseReductionModeHighQuality) } },
		ControlValue(controls::draft::NoiseReductionModeFast));
	if (cppFd_ >= 0 && !cppTuning_.empty())
		controls[&controls::Sharpness] = ControlInfo(0.0f, 2.0f, 1.0f);

	controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
}

CamssFrameInfo *CamssCameraData::prepareFrameInfo(Request *request)
{
	if (availableParamsBuffers_.empty()) {
		LOG(Camss, Error) << "Params buffer underrun";
		return nullptr;
	}

	CamssFrameInfo &info = frameInfos_[request->sequence()];
	info.request = request;
	info.paramsBuffer = availableParamsBuffers_.front();
	availableParamsBuffers_.pop();
	info.paramsDone = false;
	info.metadataDone = false;
	info.timestamp = 0;
	info.statsDone = false;
	info.paramsSize = 0;
	info.manual = false;
	info.exact = false;
	info.exactInFlight = false;
	info.queued = false;
	info.light = 0;
	info.enlarge = {};
	info.filter = {};
	info.unfiltered = nullptr;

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
		if (info.paramsBuffer == buffer)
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
		frameInfos_.erase(it);

		pipe()->cancelRequest(request);
	}
}

int CamssCameraData::runCpp(CamssPath &path, FrameBuffer *in, const SharedFD &out,
			    uint32_t outOffset, const CamssFilter &filter)
{
	const StreamConfiguration &cfg = path.config;

	LOG(Camss, Debug)
		<< "Filter " << cfg.size << (filter.still ? ", a picture" : "")
		<< ", gain " << cppGain_ << ", contrast " << cppContrast_;

	std::optional<camss::CppDenoiseWords> denoise;
	if (filter.denoise) {
		const double scale = static_cast<double>(path.compose.width) /
				     sensorInfo_.analogCrop.width;
		denoise = cppTuning_.empty() ? cppDenoise_.forGain(cppGain_)
					     : cppTuning_.denoise(cppGain_, scale, cppContrast_);
	}

	std::optional<camss::CppSharpenWords> sharpen;
	if (filter.sharpness > 0 && !cppTuning_.empty()) {
		const double scale = static_cast<double>(path.compose.width) /
				     sensorInfo_.outputSize.width;
		sharpen = cppTuning_.sharpen(cppGain_, filter.still, scale, filter.sharpness);
	}

	std::vector<uint32_t> msg = camss::cppFrameMessage(cfg.size.width, cfg.size.height,
							   cfg.stride, path.lumaLines(),
							   denoise ? &*denoise : nullptr,
							   sharpen ? &*sharpen : nullptr);
	if (msg.empty())
		return -EINVAL;

	struct qcom_cpp_frame frame = {};
	frame.in_fd = in->planes()[0].fd.get();
	frame.out_fd = out.get();
	frame.in_offset = in->planes()[0].offset;
	frame.out_offset = outOffset;
	frame.msg = reinterpret_cast<uintptr_t>(msg.data());
	frame.words = msg.size();

	if (ioctl(cppFd_, QCOM_CPP_IOC_PROCESS, &frame) < 0)
		return -errno;

	return 0;
}

int CamssCameraData::allocateScratch(CamssPath &path)
{
	DmaBufAllocator heap(DmaBufAllocator::DmaBufAllocatorFlag::SystemHeap);
	if (!heap.isValid())
		return -ENODEV;

	UniqueFD fd = heap.alloc("camss-zoom", path.config.frameSize);
	if (!fd.isValid())
		return -ENOMEM;

	void *map = mmap(nullptr, path.config.frameSize, PROT_READ, MAP_SHARED,
			 fd.get(), 0);
	if (map == MAP_FAILED)
		return -errno;

	path.scratchFd = SharedFD(std::move(fd));
	path.scratch = map;
	path.scratchSize = path.config.frameSize;

	return 0;
}

void CamssCameraData::freeScratch(CamssPath &path)
{
	if (path.scratch)
		munmap(path.scratch, path.scratchSize);
	path.scratch = nullptr;
	path.scratchFd = SharedFD();
}

/* Noise reduction and sharpening, and the part of the zoom that the VFE can't do */
int CamssCameraData::filterImage(CamssPath &path, FrameBuffer *in, FrameBuffer *out,
				 const Rectangle &enlarge, const CamssFilter &filter)
{
	const FrameBuffer::Plane &plane = out->planes()[0];

	if (enlarge.isNull() || (!path.scratch && allocateScratch(path)))
		return runCpp(path, in, plane.fd, plane.offset, filter);

	int ret = runCpp(path, in, path.scratchFd, 0, filter);
	if (ret)
		return ret;

	MappedFrameBuffer mapped(out, MappedFrameBuffer::MapFlag::Write);
	if (!mapped.isValid())
		return mapped.error();

	const Size &size = path.config.size;
	const unsigned int stride = path.config.stride;
	const uint8_t *in0 = static_cast<const uint8_t *>(path.scratch) +
			     enlarge.y * stride + enlarge.x;
	const uint8_t *in1 = static_cast<const uint8_t *>(path.scratch) +
			     (path.lumaLines() + enlarge.y / 2) * stride + enlarge.x;
	uint8_t *out0 = mapped.planes()[0].data();
	uint8_t *out1 = mapped.planes().size() > 1 ? mapped.planes()[1].data()
						   : out0 + path.lumaLines() * stride;

	DmaSyncer syncIn(path.scratchFd, DmaSyncer::SyncType::Read);
	DmaSyncer syncOut(plane.fd, DmaSyncer::SyncType::Write);

	ret = libyuv::NV12Scale(in0, stride, in1, stride, enlarge.width, enlarge.height,
				out0, stride, out1, stride, size.width, size.height,
				libyuv::kFilterBilinear);

	return ret ? -EINVAL : 0;
}

void CamssCameraData::imageBufferReady(FrameBuffer *buffer)
{
	/*
	 * The statistics of the frame can go to the IPA before the image is
	 * filtered: automatic exposure is waiting for them.
	 */
	if (running_ && buffer->metadata().status != FrameMetadata::FrameCancelled) {
		Request *request = buffer->request();
		for (CamssPath &path : paths_) {
			auto it = path.cppTargets.find(buffer);
			if (it != path.cppTargets.end())
				request = it->second->request();
		}

		CamssFrameInfo *info = findFrameInfo(request);
		const uint64_t timestamp = buffer->metadata().timestamp;
		if (info && !info->timestamp) {
			info->timestamp = timestamp;
			newestImage_ = std::max(newestImage_, timestamp);
			matchStats();
		}

		/*
		 * The preview does with the gain of the frame before, which is
		 * next to the same. A picture can have one of its own, with a
		 * light or an exposure by hand.
		 */
		if (info && info->filter.still && !info->metadataDone &&
		    paths_[kPathEnc].cppTargets.count(buffer)) {
			info->unfiltered = buffer;
			return;
		}
	}

	finishImage(buffer);
}

void CamssCameraData::finishImage(FrameBuffer *buffer)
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
			const CamssFrameInfo *outInfo = findFrameInfo(out->request());
			CamssFilter filter = outInfo ? outInfo->filter : CamssFilter{};
			/* The preview beside a picture stays as it was */
			filter.still = filter.still && &path == &paths_[kPathEnc];
			int ret = filterImage(path, buffer, out,
					      outInfo ? outInfo->enlarge[&path - paths_]
						      : Rectangle{},
					      filter);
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
				if (pipe()->completeBuffer(nextRequest, next) && nextInfo) {
					imagesDone(*nextInfo);
					tryComplete(nextInfo, true);
				}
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
	 * whichever path wrote them. A picture can be of an earlier frame than
	 * the preview beside it: with the time of the later one, the times of
	 * the preview go up from each request to the next.
	 */
	ControlList &metadata = request->_d()->metadata();
	const int64_t timestamp = buffer->metadata().timestamp;
	if (!cancelled &&
	    metadata.get(controls::SensorTimestamp).value_or(0) < timestamp)
		metadata.set(controls::SensorTimestamp, timestamp);

	/* The OV5648's first frame is overexposed whatever is programmed. */
	if (!cancelled && buffer->metadata().sequence == 0 &&
	    sensor_->model() == "ov5648")
		buffer->_d()->metadata().status = FrameMetadata::FrameStartup;

	if (paths_[kPathRaw].enabled &&
	    request->findBuffer(&paths_[kPathRaw].stream) == buffer && rawQueued_)
		rawQueued_--;

	if (!pipe()->completeBuffer(request, buffer))
		return;

	imagesDone(*info);
	tryComplete(info, cancelled);

	/* The next one may have been waiting to change the exposure */
	if (running_)
		queueWaiting();
}

/* The images of a request are in: its exposure is no longer needed */
void CamssCameraData::imagesDone(CamssFrameInfo &info)
{
	if (!info.exactInFlight)
		return;

	/* The frame that follows may have started, unseen */
	if (info.light && !--litFrames_ && !lightNext()) {
		pictureLight_ = 0;
		light_.set(meteringLight_, static_cast<int64_t>(frame_) + 1);
	}

	info.exactInFlight = false;
	if (--exactFrames_ || manualExposure_ || !resume_)
		return;

	exposure_.set(*resume_);
	resume_.reset();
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
	if (!running_ || buffer->metadata().status == FrameMetadata::FrameCancelled)
		return;

	auto map = statsMaps_.find(buffer);
	if (buffer->metadata().status != FrameMetadata::FrameSuccess ||
	    map == statsMaps_.end() || map->second.planes().empty() ||
	    map->second.planes()[0].size() < sizeof(struct camss_vfe46_stats)) {
		releaseStats(buffer);
		return;
	}

	/*
	 * The header has the number of the frame, as counted by the frame start
	 * events of the PIX line that the sensor controls are written at.
	 */
	const auto *hdr = reinterpret_cast<const struct camss_vfe46_stats *>(
		map->second.planes()[0].data());
	newStats_.push_back({ buffer, hdr->frame_sequence,
			      buffer->metadata().timestamp, false });
	matchStats();
}

/*
 * The statistics go to the request that has the images of the same frame. Not
 * every frame has any, and the two can come in either order, but both have the
 * time of the end of the frame. Two requests can share a frame, when they are
 * for different streams.
 */
void CamssCameraData::matchStats()
{
	for (auto it = newStats_.begin(); it != newStats_.end();) {
		CamssFrameStats &stats = *it;

		for (auto &[frame, info] : frameInfos_) {
			if (!info.timestamp || info.statsDone)
				continue;

			const uint64_t apart = info.timestamp > stats.timestamp
						     ? info.timestamp - stats.timestamp
						     : stats.timestamp - info.timestamp;
			if (apart < kCamssSameFrame) {
				info.statsDone = true;
				stats.used = true;
				ipaStats_[frame] = stats.buffer;
				ipa_->processStats(frame, stats.buffer->cookie(),
						   exposure_.get(stats.sequence),
						   light_.at(stats.sequence));
			} else if (info.timestamp < stats.timestamp) {
				/* They come in order: there are none for this one */
				LOG(Camss, Debug) << "No statistics for request " << frame;
				info.statsDone = true;
				const uint32_t before = std::max(stats.sequence, 1U) - 1;
				ipa_->processStats(frame, kCamssNoStats,
						   exposure_.get(before), light_.at(before));
			}
		}

		/*
		 * Another image of the frame may still come: the newest are
		 * kept, and the ones before if no image has been later.
		 */
		const bool keep = std::next(it) == newStats_.end() ||
				  (!stats.used && newestImage_ < stats.timestamp &&
				   newStats_.size() <= kCamssStatsKept);
		if (keep) {
			++it;
		} else {
			FrameBuffer *buffer = stats.buffer;
			it = newStats_.erase(it);
			releaseStats(buffer);
		}
	}
}

/* Give a buffer back to the driver, once nobody reads it any more */
void CamssCameraData::releaseStats(FrameBuffer *buffer)
{
	for (const CamssFrameStats &stats : newStats_) {
		if (stats.buffer == buffer)
			return;
	}
	for (const auto &[frame, used] : ipaStats_) {
		if (used == buffer)
			return;
	}

	if (running_ && stats_->queueBuffer(buffer))
		LOG(Camss, Error) << "Failed to queue a statistics buffer";
}

void CamssCameraData::paramsComputed(unsigned int frame, uint32_t bytesused,
				     bool manual, uint32_t light,
				     const ControlList &sensorControls)
{
	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	/* Late results from before stop() */
	if (!running_)
		return;

	CamssFrameInfo &info = it->second;
	info.paramsSize = bytesused;
	info.sensorControls = sensorControls;
	info.manual = manual;
	info.light = light_.exists() ? light : 0;
	/* A picture and the raw frames of a burst are worth a few frames */
	info.exact = manual &&
		     (info.light ||
		      info.request->controls().get(controls::draft::StillCapture).value_or(false) ||
		      (paths_[kPathRaw].enabled &&
		       info.request->findBuffer(&paths_[kPathRaw].stream)));

	waiting_.push_back(frame);
	queueWaiting();
}

void CamssCameraData::frameStarted(uint32_t sequence)
{
	if (!running_)
		return;

	frame_ = exposure_.frameStart(sequence, paths_[kPathEnc].subdev->frameStartTime());

	queueWaiting();

	/* Changed here, so that it is clear which rows of which frame see it */
	light_.set(pictureLight_ ? pictureLight_ : meteringLight_, frame_);

	if (!rawStreaming_ || rawQueued_ || exactFrames_ || !waiting_.empty()) {
		rawIdle_ = 0;
	} else if (++rawIdle_ > kCamssRawIdleFrames) {
		paths_[kPathRaw].video->streamOff();
		rawStreaming_ = false;
		rawIdle_ = 0;
	}
}

/* Hand the requests to the hardware, in order, as far as their exposure allows */
void CamssCameraData::queueWaiting()
{
	while (!waiting_.empty()) {
		auto it = frameInfos_.find(waiting_.front());
		if (it != frameInfos_.end() && !setExposure(it->second))
			break;

		waiting_.pop_front();
		if (it != frameInfos_.end())
			queueFrame(it->second);
	}

	/*
	 * The raw frames run beside the PIX line, and only while there are
	 * buffers for them: they are 750 MB each second.
	 */
	if (rawQueued_ && !rawStreaming_ && videoStreaming_) {
		CamssPath &path = paths_[kPathRaw];
		if (path.video->streamOn())
			LOG(Camss, Error) << "Failed to start " << path.video->deviceNode();
		rawStreaming_ = true;
	}
}

/* Whether the next request in line needs the light too */
bool CamssCameraData::lightNext() const
{
	if (waiting_.empty() || light_.stale())
		return false;

	const auto it = frameInfos_.find(waiting_.front());
	return it != frameInfos_.end() && it->second.light;
}

/* How many requests the driver has that no image has come for yet */
unsigned int CamssCameraData::capturing() const
{
	return std::count_if(frameInfos_.begin(), frameInfos_.end(),
			     [](const auto &it) {
				     return it.second.queued && !it.second.timestamp;
			     });
}

/*
 * Give the sensor the exposure of a request. Returns false for one that has to
 * wait: for the images of an earlier one, or for its own exposure to be in
 * force when the next frame starts.
 */
bool CamssCameraData::setExposure(CamssFrameInfo &info)
{
	/* The first frame gets it, if set before the sensor streams */
	if (!videoStreaming_) {
		if (info.manual) {
			exposure_.apply(info.sensorControls);
			manualExposure_ = true;
			lastManual_ = info.request->sequence();
		}
		if (info.light) {
			pictureLight_ = info.light;
			light_.set(info.light, -static_cast<int64_t>(camss::FlashLight::kDelay));
		}
		return true;
	}

	if (!info.manual) {
		if (!manualExposure_)
			return true;

		/* Automatic exposure goes on from where it was */
		manualExposure_ = false;
		if (exactFrames_)
			resume_ = info.sensorControls;
		else
			exposure_.set(info.sensorControls);
		return true;
	}

	const bool differs = exposure_.differs(info.sensorControls);
	if (exactFrames_ && differs)
		return false;

	/* The frames before a picture are for others: do not change those too */
	if (info.exact && (differs || info.light != pictureLight_) &&
	    capturing() > exposure_.delay())
		return false;

	exposure_.set(info.sensorControls);
	manualExposure_ = true;
	lastManual_ = info.request->sequence();
	resume_.reset();

	if (!info.exact)
		return true;

	const std::optional<uint32_t> settled = exposure_.settled();
	if (!settled)
		return false;
	if (!info.light)
		return *settled <= frame_ + 1;

	/* No longer than it takes: on just before the exposure is in force */
	if (*settled <= frame_ + camss::FlashLight::kDelay)
		pictureLight_ = info.light;

	return *settled <= frame_ + 1 && light_.at(frame_ + 1) == info.light;
}

/*
 * Add to the parameters of a request what is not up to the IPA: the part of the
 * frame each output takes, and the image they are for, which the driver waits
 * for. Returns the size they come to.
 */
uint32_t CamssCameraData::completeParams(CamssFrameInfo &info)
{
	std::vector<uint32_t> records;
	bool named = false;

	/* A record: the type, an offset these have no use for, the words of data */
	for (unsigned int i = 0; i < kNumPixPaths; i++) {
		CamssPath &path = paths_[i];
		if (!path.enabled)
			continue;

		const uint32_t output = i == kPathEnc ? CAMSS_VFE46_OUTPUT_ENC
						      : CAMSS_VFE46_OUTPUT_VIEW;
		records.insert(records.end(),
			       { CAMSS_VFE46_REC_ZOOM, 0, 5, output,
				 path.compose.width, path.compose.height,
				 static_cast<uint32_t>(path.crop.x),
				 static_cast<uint32_t>(path.crop.y) });

		if (!info.request->findBuffer(&path.stream))
			continue;

		path.images++;
		if (!named)
			records.insert(records.end(),
				       { CAMSS_VFE46_REC_IMAGE, 0, 2, output,
					 path.images });
		named = true;
	}

	const size_t bytes = records.size() * sizeof(uint32_t);
	const size_t size = info.paramsSize + bytes;
	const auto map = paramsMaps_.find(info.paramsBuffer);
	if (map == paramsMaps_.end() || map->second.planes().empty() ||
	    size > map->second.planes()[0].size() || size > CAMSS_VFE46_PARAMS_MAX_SIZE)
		return info.paramsSize;

	uint8_t *params = map->second.planes()[0].data();
	memcpy(params + info.paramsSize, records.data(), bytes);
	reinterpret_cast<struct camss_vfe46_params *>(params)->data_size += bytes;

	return size;
}

void CamssCameraData::queueFrame(CamssFrameInfo &info)
{
	Request *request = info.request;
	const unsigned int frame = request->sequence();
	int ret;

	info.queued = true;

	const auto &crop = request->controls().get(controls::ScalerCrop);
	if (crop)
		setZoom(*crop);
	if (!zoom_.isNull())
		request->_d()->metadata().set(controls::ScalerCrop, zoom_);
	info.enlarge = enlarge_;

	const auto &noise = request->controls().get(controls::draft::NoiseReductionMode);
	if (noise)
		filter_.denoise = *noise != controls::draft::NoiseReductionModeOff;
	const auto &sharpness = request->controls().get(controls::Sharpness);
	if (sharpness)
		filter_.sharpness = std::clamp(*sharpness, 0.0f, 2.0f);
	info.filter = filter_;
	info.filter.still =
		request->controls().get(controls::draft::StillCapture).value_or(false);

	const auto &flash = request->controls().get(controls::draft::FlashMode);
	if (flash)
		light_.setTorch(*flash == controls::draft::FlashModeTorch);

	if (info.exact) {
		info.exactInFlight = true;
		exactFrames_++;
		if (info.light)
			litFrames_++;
	}

	/* A buffer the driver refuses never completes: do not wait for it */
	const uint32_t bytesused = completeParams(info);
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
			if (path)
				path->images--;
			buffer->_d()->cancel();
			if (pipe()->completeBuffer(request, buffer))
				imagesDone(info);
			failed = true;
		} else if (path == &paths_[kPathRaw]) {
			rawQueued_++;
		}
	}

	/*
	 * The PIX line starts with the parameters queued so far as its
	 * initial state, so the image nodes are only started once the first
	 * request's parameters are in. The encoder node starts the PIX line
	 * and the sensor and goes first, even without a buffer; the others
	 * only run beside it.
	 */
	if (!videoStreaming_) {
		videoStreaming_ = true;
		for (unsigned int i = 0; i < kNumPixPaths; i++) {
			CamssPath &path = paths_[i];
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
	auto stats = ipaStats_.find(frame);
	if (stats != ipaStats_.end()) {
		FrameBuffer *buffer = stats->second;
		ipaStats_.erase(stats);
		releaseStats(buffer);
	}

	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	CamssFrameInfo &info = it->second;
	info.request->_d()->metadata().merge(metadata);
	info.metadataDone = true;

	/* The CPP filters by the total gain of the newest frame, and its curve */
	const auto again = metadata.get(controls::AnalogueGain);
	if (again) {
		const auto dgain = metadata.get(controls::DigitalGain);
		cppGain_ = *again * (dgain ? *dgain : 1.0);
	}
	cppContrast_ = metadata.get(controls::draft::ShadowContrast).value_or(1.0f);

	if (info.unfiltered)
		finishImage(std::exchange(info.unfiltered, nullptr));
	else
		tryComplete(&info);
}

void CamssCameraData::setSensorControls(unsigned int frame,
					const ControlList &sensorControls,
					const ControlList &lensControls,
					uint32_t light)
{
	if (running_)
		meteringLight_ = light;

	/*
	 * What automatic exposure makes of a frame. It has no say while the
	 * last request has an exposure of its own, nor with the frames from
	 * before that one.
	 */
	if (!sensorControls.empty() && !manualExposure_ &&
	    (!lastManual_ || frame > *lastManual_)) {
		if (exactFrames_)
			resume_ = sensorControls;
		else
			exposure_.set(sensorControls);
	}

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

	/*
	 * Processed streams from the encoder and the viewfinder paths, and the
	 * raw frames of the sensor beside them.
	 */
	const PixelFormat rawFormat = data_->hasRaw() ? data_->rawFormat() : PixelFormat();
	auto isRaw = [&](const StreamConfiguration &cfg) {
		return rawFormat.isValid() &&
		       BayerFormat::fromPixelFormat(cfg.pixelFormat).isValid();
	};

	const unsigned int maxStreams = data_->hasView() ? kNumPixPaths : 1;
	unsigned int pixStreams = 0;
	unsigned int rawStreams = 0;
	for (auto it = config_.begin(); it != config_.end();) {
		if (isRaw(*it) ? rawStreams++ < 1 : pixStreams++ < maxStreams) {
			++it;
			continue;
		}

		it = config_.erase(it);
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
		if (isRaw(cfg)) {
			if (cfg.pixelFormat != rawFormat || cfg.size != data_->rawSize()) {
				cfg.pixelFormat = rawFormat;
				cfg.size = data_->rawSize();
				status = Adjusted;
			}
			continue;
		}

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
	std::optional<unsigned int> enc;
	for (unsigned int i = 0; i < config_.size(); i++) {
		if (isRaw(config_[i]))
			continue;
		if (!enc || area(config_[i].size) > area(config_[*enc].size))
			enc = i;
	}

	unsigned int code = data_->bayerCode();
	if (!code) {
		LOG(Camss, Error) << "Sensor has no Bayer format";
		return Invalid;
	}

	/*
	 * The sensor mode must cover every stream, not only the largest: a
	 * 4:3 viewfinder beside 16:9 video needs the lines of the full array,
	 * and raw frames all of its pixels.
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

		if (isRaw(cfg)) {
			const CamssPath &raw = data_->paths_[kPathRaw];

			/* The end of the lines may not be part of the picture */
			V4L2DeviceFormat format;
			format.fourcc = raw.video->toV4L2PixelFormat(cfg.pixelFormat);
			format.size = sensorFormat_.size;
			format.planesCount = 1;
			if (raw.video->tryFormat(&format) ||
			    format.size != sensorFormat_.size ||
			    format.size.width < cfg.size.width ||
			    format.size.height != cfg.size.height)
				return Invalid;

			cfg.stride = format.planes[0].bpl;
			cfg.frameSize = format.planes[0].size;
			cfg.lumaLines = 0;
			if (!cfg.bufferCount)
				cfg.bufferCount = kCamssRawBufferCount;
			cfg.setStream(const_cast<Stream *>(&raw.stream));
			continue;
		}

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

	const unsigned int maxStreams = data->hasView() ? kNumPixPaths : 1;
	const unsigned int rawStreams = std::count(roles.begin(), roles.end(), StreamRole::Raw);
	if (rawStreams > (data->hasRaw() ? 1 : 0) || roles.size() - rawStreams > maxStreams) {
		LOG(Camss, Error) << "Only " << maxStreams << " streams"
				  << (data->hasRaw() ? " and a raw one" : "")
				  << " are supported";
		return nullptr;
	}

	Size maxSize = data->maxOutputSize();
	std::vector<Size> sizes;

	for (const StreamRole &role : roles) {
		switch (role) {
		case StreamRole::Raw:
			sizes.push_back(data->rawSize());
			break;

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
	for (unsigned int i = 0; i < roles.size(); i++) {
		for (unsigned int other = 0; other < roles.size(); other++) {
			if (roles[i] == StreamRole::Viewfinder &&
			    roles[other] != StreamRole::Viewfinder &&
			    roles[other] != StreamRole::Raw &&
			    area(sizes[i]) >= area(sizes[other]))
				sizes[i] = Size{ 1280, 720 }.boundedTo(sizes[other]);
		}
	}

	const std::map<PixelFormat, std::vector<SizeRange>> pixFormats = {
		{ formats::NV12, { SizeRange(kCamssMinSize, maxSize,
					     kCamssWidthAlign, kCamssHeightAlign) } },
	};
	const std::map<PixelFormat, std::vector<SizeRange>> rawFormats = {
		{ data->rawFormat(), { SizeRange(data->rawSize()) } },
	};

	for (unsigned int i = 0; i < roles.size(); i++) {
		const bool raw = roles[i] == StreamRole::Raw;
		StreamConfiguration cfg{ StreamFormats{ raw ? rawFormats : pixFormats } };
		cfg.pixelFormat = raw ? data->rawFormat() : formats::NV12;
		cfg.size = sizes[i];
		cfg.bufferCount = raw ? kCamssRawBufferCount : kCamssStreamBufferCount;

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

	/*
	 * The PIX line runs for the statistics of a session with only raw
	 * frames too, with no image to write.
	 */
	StreamConfiguration idle;
	if (!pathConfigs[kPathEnc]) {
		idle.pixelFormat = formats::NV12;
		idle.size = { 640, 480 };
		idle.stride = idle.size.width;
		idle.frameSize = idle.stride * idle.size.height * 3 / 2;
		idle.bufferCount = 1;
		pathConfigs[kPathEnc] = &idle;
	}

	for (CamssPath &path : data->paths_)
		path.enabled = false;

	ret = data->enableRoute(pathConfigs[kPathView] != nullptr,
				pathConfigs[kPathRaw] != nullptr);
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
	for (unsigned int i = 0; i < kNumPixPaths; i++) {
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
		path.config = *pathConfigs[i];

		LOG(Camss, Info) << camera->id() << ": "
				 << path.subdev->entity()->name()
				 << " scales to " << pathCompose << ", output "
				 << pathCrop << ", stride " << pathConfigs[i]->stride;

		if (i == kPathEnc) {
			crop = pathCrop;
			compose = pathCompose;
		}
	}

	if (pathConfigs[kPathRaw]) {
		ret = data->configureRaw(*pathConfigs[kPathRaw], format);
		if (ret)
			return ret;

		data->paths_[kPathRaw].enabled = true;
		data->paths_[kPathRaw].config = *pathConfigs[kPathRaw];

		LOG(Camss, Info) << camera->id() << ": raw frames "
				 << pathConfigs[kPathRaw]->toString() << ", stride "
				 << pathConfigs[kPathRaw]->stride;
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
	data->sensorInfo_ = ipaConfig.sensorInfo;
	data->zoom_ = {};
	data->enlarge_ = {};
	data->filter_ = {};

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

	auto addBuffers = [&](const std::vector<std::unique_ptr<FrameBuffer>> &buffers) {
		for (const std::unique_ptr<FrameBuffer> &buffer : buffers) {
			std::span<const FrameBuffer::Plane> planes = buffer->planes();

			buffer->setCookie(ipaBufferId++);
			data->ipaBuffers_.emplace_back(buffer->cookie(),
						       std::vector<FrameBuffer::Plane>{ planes.begin(),
											planes.end() });
		}
	};

	ret = data->params_->allocateBuffers(kCamssBufferCount, &data->paramsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->paramsBuffers_);
	for (const std::unique_ptr<FrameBuffer> &buffer : data->paramsBuffers_) {
		data->availableParamsBuffers_.push(buffer.get());
		data->paramsMaps_.emplace(buffer.get(),
					  MappedFrameBuffer(buffer.get(), MappedFrameBuffer::MapFlag::ReadWrite));
	}

	ret = data->stats_->allocateBuffers(kCamssBufferCount, &data->statsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->statsBuffers_);
	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_)
		data->statsMaps_.emplace(buffer.get(),
					 MappedFrameBuffer(buffer.get(), MappedFrameBuffer::MapFlag::Read));

	data->ipa_->mapBuffers(data->ipaBuffers_);

	/* As many V4L2 slots as requests may be in flight */
	for (CamssPath &path : data->paths_) {
		if (!path.enabled)
			continue;

		const StreamConfiguration &cfg = path.config;
		unsigned int count = std::max(cfg.bufferCount, kCamssBufferCount);

		/* NV12 streams, previews and stills alike, go through the CPP */
		path.cpp = data->hasCpp() && cfg.pixelFormat == formats::NV12;
		if (path.cpp) {
			ret = path.video->allocateBuffers(std::min(count, kCamssCppBufferCount),
							  &path.cppBuffers);
			if (ret < 0) {
				LOG(Camss, Warning) << "No CPP buffers: " << ret;
				path.cpp = false;
			} else {
				for (const std::unique_ptr<FrameBuffer> &b : path.cppBuffers)
					path.cppFree.push(b.get());
				LOG(Camss, Info) << "CPP filters on " << cfg.toString();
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
	data->newStats_.clear();
	data->ipaStats_.clear();
	data->paramsMaps_.clear();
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
		data->freeScratch(path);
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

	const IPACameraSensorInfo &info = data->sensorInfo_;
	data->exposure_.reset(info.minLineLength * 1.0s / info.pixelRate,
			      info.outputSize.height);
	data->frame_ = 0;
	data->waiting_.clear();
	data->exactFrames_ = 0;
	data->manualExposure_ = false;
	data->lastManual_.reset();
	data->resume_.reset();
	data->light_.reset();
	data->pictureLight_ = 0;
	data->meteringLight_ = 0;
	data->litFrames_ = 0;
	data->rawStreaming_ = false;
	data->rawQueued_ = 0;
	data->rawIdle_ = 0;
	for (CamssPath &path : data->paths_)
		path.images = 0;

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

	/* Every frame has its statistics, whatever request it is for */
	data->newestImage_ = 0;
	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_)
		data->releaseStats(buffer.get());

	return 0;
}

void PipelineHandlerCamss::stopDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	data->running_ = false;

	/*
	 * Images first, the raw frames and the viewfinder before the encoder
	 * node that runs the PIX line and the sensor, statistics after them,
	 * then parameters.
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
	data->light_.reset();

	data->ipa_->stop();

	data->waiting_.clear();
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

/*
 * A sensor without colours is not a camera to take pictures with: the phones
 * have one for the iris of the eye, that another service runs.
 */
bool PipelineHandlerCamss::isColour(const MediaEntity *sensor)
{
	V4L2Subdevice subdev(sensor);
	if (subdev.open())
		return false;

	for (const auto &[code, sizes] : subdev.formats(0)) {
		const BayerFormat &bayer = BayerFormat::fromMbusCode(code);
		if (!bayer.isValid() || bayer.order != BayerFormat::MONO)
			return true;
	}

	LOG(Camss, Info) << "Leaving out " << sensor->name() << ", it is monochrome";
	return false;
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

	/* The link of each sensor to its csiphy, by csiphy index */
	std::vector<std::pair<unsigned int, MediaLink *>> sensors;
	const std::string csiphyPrefix = "msm_csiphy";

	for (MediaEntity *entity : media_->entities()) {
		if (entity->function() != MEDIA_ENT_F_CAM_SENSOR || !isColour(entity))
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
				sensors.emplace_back(index, link);
			}
		}
	}

	std::sort(sensors.begin(), sensors.end(),
		  [](const auto &a, const auto &b) { return a.first < b.first; });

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
		auto [index, input] = sensors[i];
		const MediaEntity *sensor = input->source()->entity();
		const MediaEntity *csiphy = input->sink()->entity();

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
		if (data->init(media_.get(), input)) {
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
				 << (data->hasView() ? " with the viewfinder path" : "")
				 << (data->hasRaw() ? " and raw frames" : "");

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
