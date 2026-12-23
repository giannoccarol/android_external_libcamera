/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 Bayer grid statistics helpers
 */

#pragma once

#include <libipa/colours.h>

#include "../ipa_context.h"
#include "../stats.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/* The BG and BHIST engines see 14-bit data after linearization */
static constexpr double kBgMaxValue = 16383.0;

struct BgMeans {
	RGB<double> rgb;	/* normalised to [0, 1] */
	unsigned int regions;
};

/*
 * Mean R, G, B of the Bayer grid over the regions that are neither dark nor
 * clipped, without any white balance applied. A window, in the coordinates of
 * the active area of the sensor, leaves out the regions around it.
 */
BgMeans bgMeans(const IPAContext &context, const Vfe46Stats &stats,
		bool skipExtremes, const Rectangle &window = {});

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
