/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Post Processor for raw Bayer frames
 */

#pragma once

#include "../post_processor.h"

#include <libcamera/geometry.h>

/*
 * Android takes raw frames of 16 bits per pixel, sensors send them packed:
 * four pixels of 10 bits in five bytes.
 */
class PostProcessorRaw : public PostProcessor
{
public:
	int configure(const libcamera::StreamConfiguration &incfg,
		      const libcamera::StreamConfiguration &outcfg) override;
	void process(Camera3RequestDescriptor::StreamBuffer *streamBuffer) override;

private:
	libcamera::Size size_;
	unsigned int stride_ = 0;
};
