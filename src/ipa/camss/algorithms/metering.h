/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 metering: the exposure a scene takes
 */

#pragma once

#include <span>
#include <vector>

#include <libcamera/base/utils.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/*
 * A scene is exposed for its bright parts, which go up to a level of their own,
 * with the mean of the picture kept within limits: how far a lamp or a window
 * takes the rest down, and how far a flat scene goes up. In the dark the picture
 * is let go darker.
 *
 * Levels are linear, those of R, G and B together with the white balance
 * applied, and go from 0 to kFull.
 */
class Metering
{
public:
	static constexpr double kFull = 255.0;
	/* A histogram of the levels: four bins for each */
	static constexpr unsigned int kBins = 1024;

	struct Scene {
		/* The levels 99.3 %, 97 %, 90 % and 5 % of the picture are below of */
		double top = 0.0;
		double bright = 0.0;
		double upper = 0.0;
		double low = 0.0;
		/* The mean, and that of what is darker than it */
		double mean = 0.0;
		double darkMean = 0.0;
		/* What the part that is clipped adds to the brightest level */
		double clipped = 0.0;
	};

	int init(const ValueNode &tuningData);
	bool enabled() const { return enabled_; }

	/* The share of the metering a chosen part of the picture has */
	double windowWeight() const { return windowWeight_; }

	static Scene measure(std::span<const double> histogram);
	double illuminance(const Scene &scene, utils::Duration exposure) const;
	double target(const Scene &scene, utils::Duration exposure, double digital) const;

private:
	double darkness(utils::Duration exposure) const;

	bool enabled_ = false;
	double highlight_ = 0.0;
	double highlightWeight_ = 0.0;
	double minimum_ = 0.0;
	double darkArea_ = 0.0;
	double windowWeight_ = 0.0;
	double aperture_ = 0.0;
	double sensitivity_ = 0.0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
