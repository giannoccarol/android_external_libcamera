/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CPP firmware 1.8 frame messages
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

namespace libcamera {

namespace camss {

/* Words 331..393 of a frame message: the spatial denoise of Y, Cb and Cr */
using CppDenoiseWords = std::array<uint32_t, 63>;

/* Words 11..330 and 394..477 of a frame message: the sharpening of Y */
struct CppSharpenWords {
	/* Five tables of 256 bytes */
	std::array<uint32_t, 320> tables;
	std::array<uint32_t, 84> settings;
};

/*
 * Frame message for NV12 in and out at the same size and stride: no
 * scaling, rotation or temporal filtering; wavelet noise reduction when
 * denoise is given, sharpening after it when sharpen is. The stripe read and
 * write pointers hold offsets into the frame (luma at 0, chroma at
 * stride * lumaLines, which the buffers of a video encoder pad past the
 * height); the kernel adds the buffer addresses.
 */
std::vector<uint32_t> cppFrameMessage(unsigned int width, unsigned int height,
				      unsigned int stride, unsigned int lumaLines,
				      const CppDenoiseWords *denoise,
				      const CppSharpenWords *sharpen = nullptr);

} /* namespace camss */

} /* namespace libcamera */
