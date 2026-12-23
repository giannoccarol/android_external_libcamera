/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus on the VFE 4.6 Bayer focus statistics
 *
 * The BF engine is programmed with a grid over the focus window. The focus
 * measure is the green sharpness (sum of the filter output over the pixels
 * above the fv_min threshold) of the grid, divided by the green level of the
 * frame so that exposure changes during a scan count less as focus changes.
 * A scan walks the lens from the far end of the search range towards macro
 * in coarse steps until the measure has clearly passed its peak, then
 * refines around the best coarse position.
 *
 * Continuous mode scans once, then watches the measure at the focused
 * position and scans again when it drops for a few statistics periods.
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <optional>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include <linux/v4l2-controls.h>

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssAf)

/*
 * BF region record, 80 bytes, regions in row-major order. Channels are
 * R, B, Gr, Gb throughout.
 */
struct BfRegion {
	/* Pixel sums over the pixels whose focus value is >= fv_min */
	uint32_t sum[4];
	/* Focus value sums over the same pixels, 64-bit (lo, hi) */
	uint32_t sharpness[4][2];
	struct {
		/* Focus sum independent of fv_min (likely per-line maxima) */
		uint32_t focus;
		/* [31:8] number of pixels with focus value >= fv_min */
		uint32_t count;
	} line[4];
};
static_assert(sizeof(BfRegion) == 80);

/* BF configuration registers */
static constexpr uint32_t kBfOffset = 0x9e8;	/* v[31:16], h[15:0] */
static constexpr uint32_t kBfNum = 0x9ec;	/* v_num - 1, h_num - 1 */
static constexpr uint32_t kBfSize = 0x9f0;	/* height - 1, width - 1 */

/* Grid programmed over the focus window */
static constexpr unsigned int kGridH = 4;
static constexpr unsigned int kGridV = 4;

/* Largest region the hardware was seen to handle (one 834x624 region) */
static constexpr unsigned int kMaxRegionW = 832;
static constexpr unsigned int kMaxRegionH = 624;
static constexpr unsigned int kMinRegionW = 64;
static constexpr unsigned int kMinRegionH = 48;

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	infinity_ = tuningData["infinity"].get<int32_t>().value_or(0);
	macro_ = tuningData["macro"].get<int32_t>().value_or(0);
	macroDioptres_ = tuningData["macroDioptres"].get<float>().value_or(10.0f);
	coarseStep_ = tuningData["coarseStep"].get<int32_t>().value_or(32);
	fineStep_ = tuningData["fineStep"].get<int32_t>().value_or(6);
	dropRatio_ = tuningData["dropRatio"].get<double>().value_or(0.8);
	rescanRatio_ = tuningData["rescanRatio"].get<double>().value_or(0.7);
	rescanFrames_ = tuningData["rescanFrames"].get<unsigned int>().value_or(3);
	minContrast_ = tuningData["minContrast"].get<double>().value_or(0.15);
	minSharpness_ = tuningData["minSharpness"].get<double>().value_or(20.0);

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues, controls::AfTriggerStart);
	context.ctrlMap[&controls::AfMetering] =
		ControlInfo(controls::AfMeteringValues, controls::AfMeteringAuto);
	context.ctrlMap[&controls::AfWindows] =
		ControlInfo(Rectangle{}, Rectangle(65535, 65535, 65535, 65535), Rectangle{});
	context.ctrlMap[&controls::AfPause] =
		ControlInfo(controls::AfPauseValues, controls::AfPauseResume);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(0.0f, macroDioptres_, 0.0f);

	return 0;
}

int Af::configure(IPAContext &context,
		  [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	auto it = context.lensControls.find(V4L2_CID_FOCUS_ABSOLUTE);
	enabled_ = it != context.lensControls.end() &&
		   it->second.max().get<int32_t>() > it->second.min().get<int32_t>();
	if (enabled_) {
		lensMin_ = it->second.min().get<int32_t>();
		lensMax_ = it->second.max().get<int32_t>();
	}
	analogCrop_ = context.configuration.sensor.analogCrop;
	/* The windows are given in the active area of the sensor */
	analogCrop_.x -= context.sensorInfo.activeArea.x;
	analogCrop_.y -= context.sensorInfo.activeArea.y;
	inputSize_ = context.configuration.sensor.outputSize;

	if (!enabled_) {
		LOG(CamssAf, Info) << "No lens, autofocus disabled";
		return 0;
	}

	if (macro_ <= infinity_) {
		infinity_ = lensMin_;
		macro_ = lensMax_;
	}

	/* Search a little past both calibration points, like the module vendor */
	int32_t span = macro_ - infinity_;
	searchMin_ = std::clamp(infinity_ - span / 4, lensMin_, lensMax_);
	searchMax_ = std::clamp(macro_ + span / 4, lensMin_, lensMax_);

	mode_ = controls::AfModeContinuous;
	state_ = controls::AfStateIdle;
	paused_ = false;
	phase_ = Phase::Idle;
	/* Base reprograms its own ROI at configure: always write the grid */
	bfRegion_ = Rectangle{};
	window_ = Rectangle{};
	setWindow(window_);
	moveTo(context, infinity_);
	restPos_ = pos_;
	startScan(context);

	return 0;
}

/*
 * Place the BF grid over a window given in sensor (analogue crop)
 * coordinates, or over the centre half of the frame for a null window.
 * Returns true when the grid changed.
 */
bool Af::setWindow(const Rectangle &window)
{
	int iw = inputSize_.width;
	int ih = inputSize_.height;
	if (!iw || !ih)
		return false;

	/* Window in VFE input pixels */
	int cx, cy, w, h;
	if (window.isNull() || analogCrop_.isNull()) {
		cx = iw / 2;
		cy = ih / 2;
		w = iw / 2;
		h = ih / 2;
	} else {
		int64_t aw = analogCrop_.width;
		int64_t ah = analogCrop_.height;
		Point c = window.center();
		cx = (c.x - analogCrop_.x) * iw / aw;
		cy = (c.y - analogCrop_.y) * ih / ah;
		w = window.width * iw / aw;
		h = window.height * ih / ah;
	}

	/* Even region sizes within what the hardware was seen to handle */
	int rw = std::clamp<int>(w / kGridH, kMinRegionW, kMaxRegionW) & ~1;
	int rh = std::clamp<int>(h / kGridV, kMinRegionH, kMaxRegionH) & ~1;
	/* The h offset must be at least 8 and the v offset at least 2 */
	rw = std::min<int>(rw, ((iw - 16) / kGridH) & ~1);
	rh = std::min<int>(rh, ((ih - 8) / kGridV) & ~1);
	w = rw * kGridH;
	h = rh * kGridV;
	int x = std::clamp(cx - w / 2, 8, iw - 8 - w) & ~1;
	int y = std::clamp(cy - h / 2, 4, ih - 4 - h) & ~1;

	Rectangle grid(x, y, rw, rh);
	if (grid == bfRegion_)
		return false;

	bfRegion_ = grid;
	bfPending_ = true;

	return true;
}

void Af::prepare([[maybe_unused]] IPAContext &context,
		 const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 Vfe46Params *params)
{
	/* The grid goes again on every start, over the block state's ROI */
	if (!enabled_ || (!bfPending_ && frame != 0))
		return;

	/* Runs after Base, so this overrides the ROI in the block state */
	params->write(kBfOffset, (bfRegion_.y << 16) | bfRegion_.x);
	params->write(kBfNum, ((kGridV - 1) << 16) | (kGridH - 1));
	params->write(kBfSize, ((bfRegion_.height - 1) << 16) | (bfRegion_.width - 1));
	bfPending_ = false;

	/* Statistics of the frames before the new grid applies don't count */
	settle_ = std::max(settle_, 3u);
}

int32_t Af::clampPos(int32_t pos) const
{
	return std::clamp(pos, lensMin_, lensMax_);
}

int32_t Af::dioptresToPos(float dioptres) const
{
	return clampPos(infinity_ + std::lround((macro_ - infinity_) * dioptres / macroDioptres_));
}

float Af::posToDioptres(int32_t pos) const
{
	if (macro_ == infinity_)
		return 0.0f;
	return std::max(0.0f, static_cast<float>(pos - infinity_) * macroDioptres_ /
				      static_cast<float>(macro_ - infinity_));
}

void Af::moveTo(IPAContext &context, int32_t pos)
{
	pos = clampPos(pos);
	if (pos != pos_ || !lensValid_) {
		pos_ = pos;
		context.activeState.af.position = pos;
		lensValid_ = true;
		/*
		 * Skip the statistics of the frames that may still see the
		 * move: the frame being exposed when the lens is set, and the
		 * one after while the actuator settles. A frame of 40 ms or
		 * more outlasts the settling (about 10 ms), so in low light,
		 * where the frames are long and a scan would take seconds,
		 * skipping the frame being exposed is enough.
		 */
		settle_ = frameDurationUs_ >= 40000.0 ? 1 : 2;
	}
}

void Af::startScan(IPAContext &context)
{
	phase_ = Phase::Coarse;
	state_ = controls::AfStateScanning;
	best_ = 0;
	worst_ = 0;
	bestPos_ = searchMin_;
	dropCount_ = 0;
	moveTo(context, searchMin_);
}

void Af::finishScan(IPAContext &context)
{
	phase_ = Phase::Idle;

	/*
	 * A flat curve, or a peak no higher than the filter's response to
	 * noise, means nothing in the window has detail to focus on. Noise
	 * alone can vary a lot over a scan, so the contrast of the curve
	 * doesn't tell on a dark or blank window. Keep the lens where it last
	 * rested instead of parking it at a random position.
	 */
	double pixels = static_cast<double>(bfRegion_.width) * bfRegion_.height *
			kGridH * kGridV;
	bool ok = best_ > 0 && best_ >= minSharpness_ * pixels &&
		  (best_ - worst_) / best_ >= minContrast_;
	if (ok)
		restPos_ = bestPos_;
	moveTo(context, restPos_);
	state_ = ok ? controls::AfStateFocused : controls::AfStateFailed;
	focused_ = best_;
}

double Af::measure(const IPAContext &context, const Vfe46Stats *stats) const
{
	std::span<const BfRegion> bf = stats->get<BfRegion>(CAMSS_VFE46_STATS_BF);
	/* The slot holds more records than the grid writes */
	if (bf.size() < kGridH * kGridV)
		return 0.0;

	double sharpness = 0;
	for (unsigned int z = 0; z < kGridH * kGridV; z++) {
		const BfRegion &r = bf[z];
		/* Gr and Gb */
		for (unsigned int c = 2; c < 4; c++)
			sharpness += static_cast<double>(r.sharpness[c][0] |
				     static_cast<uint64_t>(r.sharpness[c][1]) << 32);
	}

	/*
	 * The filter output scales with brightness. The BF pixel sums can't
	 * be used to divide it out, as they only cover the pixels above
	 * fv_min, so use the green level of the whole frame. Because of the
	 * threshold this is only a first order correction: halving the
	 * exposure still lowers the measure by about a quarter.
	 */
	double green = bgMeans(context, *stats, false).rgb.g();
	if (green <= 0.0)
		return 0.0;

	return sharpness / green;
}

void Af::queueRequest(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!enabled_)
		return;

	const auto &mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_) {
		mode_ = *mode;
		phase_ = Phase::Idle;
		state_ = controls::AfStateIdle;
		if (mode_ == controls::AfModeContinuous)
			startScan(context);
	}

	const auto &metering = controls.get(controls::AfMetering);
	const auto &windows = controls.get(controls::AfWindows);
	std::optional<Rectangle> window;
	if (metering && *metering == controls::AfMeteringAuto)
		window = Rectangle{};
	else if (windows && !windows->empty())
		window = (*windows)[0];
	if (window && *window != window_) {
		window_ = *window;
		/*
		 * A scan can't mix measures of two grids: restart a running
		 * one, and rescan in continuous mode.
		 */
		if (setWindow(window_) && mode_ != controls::AfModeManual &&
		    (mode_ == controls::AfModeContinuous || phase_ != Phase::Idle))
			startScan(context);
	}

	const auto &pause = controls.get(controls::AfPause);
	if (pause) {
		/* A scan in progress always completes; pausing stops rescans */
		paused_ = *pause != controls::AfPauseResume;
		dropCount_ = 0;
	}

	if (mode_ == controls::AfModeManual) {
		const auto &lens = controls.get(controls::LensPosition);
		if (lens) {
			moveTo(context, dioptresToPos(*lens));
			restPos_ = pos_;
		}
		return;
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (!trigger)
		return;

	if (mode_ != controls::AfModeAuto)
		return;

	if (*trigger == controls::AfTriggerStart) {
		startScan(context);
	} else if (*trigger == controls::AfTriggerCancel && phase_ != Phase::Idle) {
		phase_ = Phase::Idle;
		state_ = controls::AfStateIdle;
	}
}

void Af::process(IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const Vfe46Stats *stats,
		 ControlList &metadata)
{
	if (!enabled_)
		return;

	frameDurationUs_ = frameContext.agc.frameDuration.get<std::micro>();

	metadata.set(controls::AfState, state_);
	if (mode_ == controls::AfModeContinuous)
		metadata.set(controls::AfPauseState,
			     !paused_ ? controls::AfPauseStateRunning
			     : phase_ != Phase::Idle ? controls::AfPauseStatePausing
						     : controls::AfPauseStatePaused);
	metadata.set(controls::LensPosition, posToDioptres(pos_));

	if (!stats || !stats->valid(CAMSS_VFE46_STATS_BF))
		return;
	if (settle_) {
		settle_--;
		return;
	}

	double s = measure(context, stats);

	switch (phase_) {
	case Phase::Idle:
		if (mode_ != controls::AfModeContinuous || paused_ ||
		    state_ == controls::AfStateScanning)
			return;
		/* Watch for the scene going out of focus */
		if (focused_ > 0 && s < focused_ * rescanRatio_) {
			if (++dropCount_ >= rescanFrames_)
				startScan(context);
		} else {
			dropCount_ = 0;
			/* Follow slow changes so lighting drift doesn't trigger scans */
			focused_ = focused_ * 0.9 + s * 0.1;
		}
		return;

	case Phase::Coarse:
		if (s > best_) {
			best_ = s;
			bestPos_ = pos_;
		}
		if (worst_ == 0 || s < worst_)
			worst_ = s;

		/* Past the peak: the measure fell well below the best seen */
		if ((best_ > 0 && s < best_ * dropRatio_ && pos_ - bestPos_ >= 2 * coarseStep_) ||
		    pos_ >= searchMax_) {
			phase_ = Phase::Fine;
			fineEnd_ = std::min(bestPos_ + coarseStep_, searchMax_);
			int32_t start = std::max(bestPos_ - coarseStep_ + fineStep_, searchMin_);
			moveTo(context, start);
			return;
		}
		moveTo(context, pos_ + coarseStep_);
		return;

	case Phase::Fine:
		if (s > best_) {
			best_ = s;
			bestPos_ = pos_;
		}
		if (s < worst_)
			worst_ = s;
		if (pos_ + fineStep_ > fineEnd_) {
			finishScan(context);
			return;
		}
		moveTo(context, pos_ + fineStep_);
		return;
	}
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
