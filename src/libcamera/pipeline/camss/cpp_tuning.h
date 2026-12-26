/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Noise reduction and sharpening of the Qualcomm CPP, from a tuning file
 */

#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

#include "cpp_message.h"

namespace libcamera {

namespace camss {

class CppTuning
{
public:
	int load(const std::string &path);
	bool empty() const { return noise_.empty(); }

	CppDenoiseWords denoise(double gain, double scale, double contrast) const;
	CppSharpenWords sharpen(double gain, bool still, double scale,
				double amount = 1.0) const;

private:
	/* Four scales of the picture, the finest first */
	using Scales = std::array<double, 4>;
	/* Total gain and value, in order of gain */
	using Curve = std::vector<std::pair<double, double>>;

	/* The noise of the details of Y, Cb and Cr: standard deviations, of 255 */
	struct Noise {
		double gain;
		std::array<Scales, 3> sigma;
	};

	/* What to do of it */
	struct Filter {
		/* How much two pixels may differ and still be averaged */
		double reach;
		/* How much of a detail is taken for noise, at most */
		double threshold;
		/* The part to take away of it */
		double strength;
	};

	std::vector<Noise> noise_;
	/* For Y and for both colours */
	std::array<Filter, 2> filter_;
	Curve still_;
	Curve video_;
};

} /* namespace camss */

} /* namespace libcamera */
