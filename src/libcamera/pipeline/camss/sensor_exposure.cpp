/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Exposure, gain and frame length of the sensor, frame by frame
 */

#include "sensor_exposure.h"

#include <algorithm>
#include <time.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/v4l2_device.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace camss {

namespace {

uint64_t now()
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

} /* namespace */

void SensorExposure::init(V4L2Device *device,
			  const CameraSensorProperties::SensorDelays &delays)
{
	device_ = device;
	controls_.clear();

	const Control all[] = {
		{ V4L2_CID_VBLANK, delays.vblankDelay },
		{ V4L2_CID_EXPOSURE, delays.exposureDelay },
		{ V4L2_CID_ANALOGUE_GAIN, delays.gainDelay },
	};
	maxDelay_ = 1;
	for (const Control &control : all) {
		if (!device_->controls().count(control.id))
			continue;
		controls_.push_back(control);
		maxDelay_ = std::max(maxDelay_, control.delay);
	}
}

void SensorExposure::reset(utils::Duration lineDuration, unsigned int height)
{
	std::vector<uint32_t> ids;
	for (const Control &control : controls_)
		ids.push_back(control.id);

	const ControlList values = device_->getControls(ids);
	initial_.clear();
	for (const Control &control : controls_)
		initial_.push_back(values.contains(control.id)
					   ? values.get(control.id).get<int32_t>()
					   : 0);

	newest_ = current_ = written_ = initial_;
	lineDuration_ = lineDuration;
	height_ = height;
	next_ = 0;
	settled_ = 0;
}

void SensorExposure::apply(const ControlList &values)
{
	newest_ = merge(values);
	write(newest_);
	current_ = initial_ = newest_;
}

SensorExposure::Values SensorExposure::merge(const ControlList &values) const
{
	Values merged = newest_;

	for (unsigned int i = 0; i < controls_.size(); i++) {
		if (values.contains(controls_[i].id))
			merged[i] = values.get(controls_[i].id).get<int32_t>();
	}

	return merged;
}

bool SensorExposure::differs(const ControlList &values) const
{
	return merge(values) != newest_;
}

void SensorExposure::set(const ControlList &values)
{
	newest_ = merge(values);
}

/* Write what differs from what the sensor has */
void SensorExposure::write(const Values &values)
{
	ControlList out(device_->controls());
	bool limits = false;

	for (unsigned int i = 0; i < controls_.size(); i++) {
		const uint32_t id = controls_[i].id;

		/* The sensor cuts the exposure to a new frame length: write both */
		if (values[i] == written_[i] && !(limits && id == V4L2_CID_EXPOSURE))
			continue;

		if (id == V4L2_CID_VBLANK) {
			ControlList first(device_->controls());
			first.set(id, values[i]);
			device_->setControls(&first);
			limits = true;
		} else {
			out.set(id, values[i]);
		}
	}

	if (!out.empty())
		device_->setControls(&out);

	written_ = values;
}

uint32_t SensorExposure::frameStart(uint32_t sequence, uint64_t timestamp)
{
	/* Already taken for started, when an earlier event came late */
	if (sequence < next_)
		return next_ - 1;

	/*
	 * An event can wait for the thread to be done with something longer
	 * than a frame. What is written now is for the frame that is running.
	 */
	const auto blank = std::find_if(controls_.begin(), controls_.end(),
					[](const Control &c) { return c.id == V4L2_CID_VBLANK; });
	if (blank != controls_.end() && timestamp) {
		const utils::Duration frame =
			(height_ + written_[blank - controls_.begin()]) * lineDuration_;
		const uint64_t late = now() - timestamp;
		if (frame && late > frame.get<std::nano>() && late < 1000000000ULL) {
			const unsigned int frames = late / frame.get<std::nano>();
			LOG(Camss, Debug) << "Frame " << sequence << " seen "
					  << frames << " frames late";
			sequence += frames;
		}
	}

	/* The frames whose start was not seen kept the values there were */
	const uint32_t first = sequence - next_ > kHistory ? sequence - kHistory : next_;
	for (uint32_t i = first; i < sequence; i++)
		history_[i % kHistory] = current_;

	if (newest_ != current_) {
		current_ = newest_;
		settled_ = sequence + maxDelay_;
	}
	history_[sequence % kHistory] = current_;
	next_ = sequence + 1;

	Values values = current_;
	for (unsigned int i = 0; i < controls_.size(); i++) {
		const unsigned int wait = maxDelay_ - controls_[i].delay;
		values[i] = sequence >= wait ? history_[(sequence - wait) % kHistory][i]
					     : initial_[i];
	}
	write(values);

	return sequence;
}

ControlList SensorExposure::get(uint32_t sequence) const
{
	if (sequence < maxDelay_)
		return list(initial_);

	/* A frame that has been captured has started long ago */
	const uint32_t index = std::min(sequence - maxDelay_, next_ ? next_ - 1 : 0);
	return list(next_ ? history_[index % kHistory] : initial_);
}

ControlList SensorExposure::list(const Values &values) const
{
	ControlList out(device_->controls());

	for (unsigned int i = 0; i < controls_.size(); i++)
		out.set(controls_[i].id, values[i]);

	return out;
}

std::optional<uint32_t> SensorExposure::settled() const
{
	if (newest_ != current_)
		return std::nullopt;

	return settled_;
}

} /* namespace camss */

} /* namespace libcamera */
