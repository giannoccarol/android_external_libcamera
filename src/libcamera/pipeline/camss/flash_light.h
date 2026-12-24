/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * The light beside a camera, frame by frame
 */

#pragma once

#include <deque>
#include <limits>
#include <stdint.h>
#include <string>

#include <libcamera/base/utils.h>

namespace libcamera {

namespace camss {

/* The light changed while the rows of the frame were exposed */
static constexpr uint32_t kLightMixed = std::numeric_limits<uint32_t>::max();

/*
 * An LED of the flash class. Its strobe is the light of a picture and of what
 * goes before it, which the driver ends by itself should this process die; its
 * brightness is a torch, which is part of the scene.
 */
class FlashLight
{
public:
	/*
	 * Frames until all of the light is there: the rows of the next frame
	 * may be exposed since before the change.
	 */
	static constexpr unsigned int kDelay = 2;

	/* Look for the LED. Returns whether there is one */
	bool find();
	bool exists() const { return !path_.empty(); }

	/* Turn everything off and forget the frames */
	void reset();

	/* The level of the strobe from a frame on, 0 to turn it off */
	void set(uint32_t level, int64_t frame);
	void setTorch(bool on);

	uint32_t level() const { return level_; }
	/* On for so long that the driver may end it before the next picture */
	bool stale() const;
	/* What a frame is captured with */
	uint32_t at(int64_t frame) const;

private:
	struct Change {
		int64_t frame;
		uint32_t level;
	};

	int write(const char *attribute, uint32_t value) const;
	uint32_t read(const char *attribute) const;

	std::string path_;
	uint32_t torchLevel_ = 0;

	uint32_t level_ = 0;
	bool torch_ = false;
	utils::time_point since_;
	std::deque<Change> changes_;
};

} /* namespace camss */

} /* namespace libcamera */
