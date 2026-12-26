/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone mapping: the curve a scene takes
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/*
 * A curve for each scene, on top of the gamma: it takes the black down, brings
 * the brightest parts to white, the mean to a level of its own, and what is
 * darker and brighter than it away from it. Slopes are bounded, and more so as
 * the gain goes up, for the noise not to show.
 *
 * Levels are the ones shown, from 0 to 255.
 */
class ToneMapping
{
public:
	/* A picture in small: the mean of a region, and how much it counts */
	struct Region {
		std::array<uint8_t, 3> rgb;
		uint8_t weight;
	};

	struct Curve {
		/* What the levels are multiplied by, and what they are then turned into */
		double gain = 1.0;
		std::array<double, 256> levels;

		double operator()(double level) const;
	};

	int init(const ValueNode &tuningData);
	bool enabled() const { return enabled_; }

	/* The level shown for some light, both 0.0 to 1.0, with these gains */
	double exponent(double analogue, double digital) const;
	static double encode(double light, double exponent);

	/* The curve for a picture taken with this gain in all */
	Curve map(const std::vector<Region> &regions, double gain) const;

	/* 8 in the middle of a picture down to 0 in its corners */
	static uint8_t weight(int x, int y, int width, int height);

private:
	using Histogram = std::array<uint32_t, 256>;
	using Table = std::vector<double>;

	struct Params;

	Params params(double gain) const;
	static int mapHistogram(Histogram histogram, const Params &p, bool toWhite,
				std::array<int, 256> *curve);

	bool enabled_ = false;
	Table gains_;
	Table shadows_;
	Table midtones_;
	Table highlights_;
	Table gainLimit_;
	Table blackClip_;
	Table freedom_;
	Table analogueGamma_;
	Table digitalGamma_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
