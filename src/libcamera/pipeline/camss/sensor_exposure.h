/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure, gain and frame length of the sensor, frame by frame
 */

#pragma once

#include <array>
#include <optional>
#include <stdint.h>
#include <vector>

#include <libcamera/base/utils.h>

#include <libcamera/controls.h>

#include "libcamera/internal/camera_sensor_properties.h"

namespace libcamera {

class V4L2Device;

namespace camss {

/*
 * The controls are written at the start of a frame, each as many frames ahead
 * as the sensor takes to apply it, so that they change together. The start of
 * a frame takes the newest values there are, instead of one set out of a queue
 * as DelayedControls does: a request with an exposure of its own then knows
 * when it is in force, whatever automatic exposure has sent before.
 */
class SensorExposure
{
public:
	void init(V4L2Device *device,
		  const CameraSensorProperties::SensorDelays &delays);

	/* The sensor is about to stream, as it is set */
	void reset(utils::Duration lineDuration, unsigned int height);
	/* Set the sensor before it streams */
	void apply(const ControlList &values);

	bool differs(const ControlList &values) const;
	void set(const ControlList &values);

	/* A frame started at a time of CLOCK_MONOTONIC; returns the one running */
	uint32_t frameStart(uint32_t sequence, uint64_t timestamp);

	/* What a frame was captured with */
	ControlList get(uint32_t sequence) const;
	/* The first frame captured with the newest values, once written */
	std::optional<uint32_t> settled() const;
	/* Frames from set() to that one: they are written as the next one starts */
	unsigned int delay() const { return maxDelay_ + 1; }

private:
	struct Control {
		uint32_t id;
		unsigned int delay;
	};
	using Values = std::vector<int32_t>;

	static constexpr unsigned int kHistory = 32;

	Values merge(const ControlList &values) const;
	void write(const Values &values);
	ControlList list(const Values &values) const;

	V4L2Device *device_ = nullptr;
	/* The frame length first: it bounds the exposure */
	std::vector<Control> controls_;
	unsigned int maxDelay_ = 1;

	utils::Duration lineDuration_{};
	unsigned int height_ = 0;

	/* As asked for last, as of the last frame start, and before the first */
	Values newest_;
	Values current_;
	Values initial_;
	/* As of each frame start: in force maxDelay_ frames later */
	std::array<Values, kHistory> history_;
	/* In the registers of the sensor */
	Values written_;

	uint32_t next_ = 0;
	uint32_t settled_ = 0;
};

} /* namespace camss */

} /* namespace libcamera */
