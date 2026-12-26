/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS VFE 4.6 and 4.4 hardware ISP image processing algorithms
 */

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string.h>
#include <vector>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/algorithm.h"
#include "libipa/agc.h"
#include "libipa/camera_sensor_helper.h"

#include "ipa_context.h"
#include "params.h"
#include "stats.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamss)

namespace ipa::camss {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPACamss : public IPACamssInterface, public Module
{
public:
	IPACamss();

	int init(const IPASettings &settings, const uint32_t vfeVersion,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 const ControlInfoMap &lensControls,
		 ControlInfoMap *ipaControls) override;
	int start() override;
	void startControls(const uint32_t frame, ControlList *sensorControls) override;
	void stop() override;
	int configure(const IPAConfigInfo &ipaConfig,
		      ControlInfoMap *ipaControls) override;
	void mapBuffers(const std::vector<IPABuffer> &buffers) override;
	void unmapBuffers(const std::vector<unsigned int> &ids) override;
	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame, const uint32_t bufferId) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls,
			  const uint32_t light) override;

protected:
	std::string logPrefix() const override;

private:
	void updateControls(ControlInfoMap *ipaControls);
	ControlList exposureControls(uint32_t exposure, double gain,
				     int32_t minFrameLines) const;
	int32_t minFrameLines(const IPAFrameContext &frameContext) const;
	void setControls(const uint32_t frame, const IPAFrameContext &frameContext);

	std::map<unsigned int, MappedFrameBuffer> buffers_;

	struct IPAContext context_;
};

IPACamss::IPACamss()
	: context_(kMaxFrameContexts)
{
}

std::string IPACamss::logPrefix() const
{
	return "camss";
}

int IPACamss::init(const IPASettings &settings,
		   const uint32_t vfeVersion,
		   const IPACameraSensorInfo &sensorInfo,
		   const ControlInfoMap &sensorControls,
		   const ControlInfoMap &lensControls,
		   ControlInfoMap *ipaControls)
{
	context_.hw = ispHw(vfeVersion);
	if (!context_.hw) {
		LOG(IPACamss, Error) << "Unknown VFE version " << utils::hex(vfeVersion);
		return -ENODEV;
	}

	context_.sensorInfo = sensorInfo;
	context_.sensorControls = sensorControls;
	context_.lensControls = lensControls;

	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPACamss, Error)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
		return -ENODEV;
	}

	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPACamss, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	if (!data->contains("algorithms")) {
		LOG(IPACamss, Error) << "Tuning file doesn't contain any algorithm";
		return -EINVAL;
	}

	const std::string &path = settings.configurationFile;
	size_t slash = path.rfind('/');
	context_.tuningDir = slash == std::string::npos ? "." : path.substr(0, slash);

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	updateControls(ipaControls);

	return 0;
}

int IPACamss::start()
{
	return 0;
}

/*
 * An exposure for the sensor, with a frame of at least minFrameLines that is
 * long enough for it: the sensor keeps a margin between the exposure and the
 * frame length.
 */
ControlList IPACamss::exposureControls(uint32_t exposure, double gain,
				       int32_t minFrameLines) const
{
	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(), exposure, gain);

	const auto vblank = context_.sensorControls.find(V4L2_CID_VBLANK);
	const auto limits = context_.sensorControls.find(V4L2_CID_EXPOSURE);
	if (vblank == context_.sensorControls.end() ||
	    limits == context_.sensorControls.end())
		return ctrls;

	const int32_t height = context_.sensorInfo.outputSize.height;
	const int32_t margin = height + vblank->second.def().get<int32_t>() -
			       limits->second.max().get<int32_t>();
	const int32_t lines = std::max(static_cast<int32_t>(exposure) + margin,
				       minFrameLines);
	ctrls.set(V4L2_CID_VBLANK,
		  std::clamp(lines - height, vblank->second.min().get<int32_t>(),
			     vblank->second.max().get<int32_t>()));

	return ctrls;
}

void IPACamss::startControls([[maybe_unused]] const uint32_t frame,
			     ControlList *sensorControls)
{
	const agc::ActiveState &agc = context_.activeState.agc;

	/*
	 * The mode's default frame length may be too short for the exposure,
	 * the 8 ms frames of a 120 fps mode, but never needs to be shorter.
	 */
	int32_t frameLines = 0;
	const auto vblank = context_.sensorControls.find(V4L2_CID_VBLANK);
	if (vblank != context_.sensorControls.end())
		frameLines = context_.sensorInfo.outputSize.height +
			     vblank->second.def().get<int32_t>();

	*sensorControls = exposureControls(agc.automatic.exposure,
					   agc.automatic.gain, frameLines);
}

void IPACamss::stop()
{
	context_.frameContexts.clear();
}

void IPACamss::updateControls(ControlInfoMap *ipaControls)
{
	ControlInfoMap::Map ctrlMap;

	ctrlMap.insert(context_.ctrlMap.begin(), context_.ctrlMap.end());
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);
}

int IPACamss::configure(const IPAConfigInfo &ipaConfig,
			ControlInfoMap *ipaControls)
{
	context_.sensorControls = ipaConfig.sensorControls;
	context_.lensControls = ipaConfig.lensControls;
	context_.sensorInfo = ipaConfig.sensorInfo;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	const IPACameraSensorInfo &info = ipaConfig.sensorInfo;

	context_.configuration.sensor.outputSize = info.outputSize;
	context_.configuration.sensor.analogCrop = info.analogCrop;
	context_.configuration.mode = std::to_string(info.outputSize.width) + "x" +
				      std::to_string(info.outputSize.height);
	context_.configuration.outputSize = ipaConfig.outputSize;
	context_.configuration.inputCrop = ipaConfig.inputCrop;
	context_.configuration.lens = !ipaConfig.lensControls.empty();

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		int ret = algo->configure(context_, info);
		if (ret)
			return ret;
	}

	updateControls(ipaControls);

	return 0;
}

void IPACamss::mapBuffers(const std::vector<IPABuffer> &buffers)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		buffers_.emplace(buffer.id,
				 MappedFrameBuffer(&fb, MappedFrameBuffer::MapFlag::ReadWrite));
	}
}

void IPACamss::unmapBuffers(const std::vector<unsigned int> &ids)
{
	for (unsigned int id : ids)
		buffers_.erase(id);
}

void IPACamss::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		algo->queueRequest(context_, frame, frameContext, controls);
	}
}

void IPACamss::computeParams(const uint32_t frame, const uint32_t bufferId)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	Vfe46Params params(buffers_.at(bufferId).planes()[0]);

	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, &params);

	/*
	 * The values are final here: those of a request that locks automatic
	 * exposure come from what it last got to.
	 */
	const agc::FrameContext &agc = frameContext.agc;
	const uint32_t light = frameContext.flash.level;
	const bool manual = (!agc.autoExposureEnabled && !agc.autoGainEnabled) || light;

	paramsComputed.emit(frame, params.bytesused(), manual, light,
			    exposureControls(agc.exposure, agc.gain,
					     minFrameLines(frameContext)));
}

void IPACamss::processStats(const uint32_t frame, const uint32_t bufferId,
			    const ControlList &sensorControls, const uint32_t light)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	/* A frame can go without statistics: the pipeline handler has no buffer then */
	const auto buffer = buffers_.find(bufferId);
	std::optional<Vfe46Stats> stats;
	if (buffer != buffers_.end())
		stats.emplace(buffer->second.planes()[0], *context_.hw);

	std::tie(frameContext.sensor.exposure, frameContext.sensor.gain) =
		agc::extractControls(sensorControls, context_.camHelper.get());
	frameContext.sensor.frameLines =
		sensorControls.contains(V4L2_CID_VBLANK)
			? context_.sensorInfo.outputSize.height +
				  sensorControls.get(V4L2_CID_VBLANK).get<int32_t>()
			: 0;
	frameContext.light = light;

	ControlList metadata(controls::controls);

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		algo->process(context_, frame, frameContext, stats ? &*stats : nullptr,
			      metadata);
	}

	setControls(frame, frameContext);

	metadataReady.emit(frame, metadata);
}

/* The frame length of the highest frame rate the request allows */
int32_t IPACamss::minFrameLines(const IPAFrameContext &frameContext) const
{
	return std::lround(frameContext.agc.minFrameDuration /
			   context_.configuration.agc.lineDuration);
}

void IPACamss::setControls(const uint32_t frame, const IPAFrameContext &frameContext)
{
	const IPAActiveState::Flash &flash = context_.activeState.flash;
	ControlList lensCtrls(context_.lensControls);
	if (context_.configuration.lens)
		lensCtrls.set(V4L2_CID_FOCUS_ABSOLUTE,
			      static_cast<int32_t>(context_.activeState.af.position));

	/* The sensor got the exposure of the request before the frame */
	if ((!frameContext.agc.autoExposureEnabled && !frameContext.agc.autoGainEnabled) ||
	    frameContext.flash.level) {
		setSensorControls.emit(frame, ControlList(context_.sensorControls), lensCtrls,
				       flash.metering);
		return;
	}

	/* The scene is being measured with the light on */
	if (flash.metering) {
		setSensorControls.emit(frame,
				       exposureControls(flash.exposure, flash.gain,
							minFrameLines(frameContext)),
				       lensCtrls, flash.metering);
		return;
	}

	/*
	 * The frame context's exposure and gain were taken when its request
	 * was queued, the whole request queue ago. In auto mode send the newest
	 * result: the statistics are matched with the values the sensor really
	 * had. Manual values stay with their frame.
	 */
	const agc::ActiveState &agc = context_.activeState.agc;
	const uint32_t exposure = frameContext.agc.autoExposureEnabled
				? agc.automatic.exposure : frameContext.agc.exposure;
	const double gain = frameContext.agc.autoGainEnabled
			  ? agc.automatic.gain : frameContext.agc.gain;

	/* A frame that automatic exposure had no part in has no length for it */
	if (frameContext.light) {
		setSensorControls.emit(frame,
				       exposureControls(exposure, gain,
							minFrameLines(frameContext)),
				       lensCtrls, 0);
		return;
	}

	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(), exposure, gain);
	if (frameContext.agc.vblank && context_.sensorControls.count(V4L2_CID_VBLANK))
		ctrls.set(V4L2_CID_VBLANK, static_cast<int32_t>(frameContext.agc.vblank));

	setSensorControls.emit(frame, ctrls, lensCtrls, 0);
}

} /* namespace ipa::camss */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"camss",
};

IPAInterface *ipaCreate()
{
	return new ipa::camss::IPACamss();
}

} /* extern "C" */

} /* namespace libcamera */
