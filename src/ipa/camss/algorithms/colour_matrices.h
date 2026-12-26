/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 colour matrices: which ones a white takes
 */

#pragma once

#include <array>
#include <vector>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/*
 * A module has a matrix for each of the lights it was measured under, some of
 * them of the same colour temperature: a filament or daylight, and the
 * fluorescent lamps and LEDs, which are greener. A white is between two points
 * of the curve of whites and between the limits of the greys on both sides of
 * it, each with the light that goes with it there and the weight it has.
 */
class ColourMatrices
{
public:
	using Values = Matrix<double, 3, 3>;

	int init(const ValueNode &tuningData);
	bool enabled() const { return !whites_.empty(); }

	/* The matrix for the R/G and B/G ratios of white in the statistics */
	Values matrix(double rg, double bg) const;
	/* The share of the colours to take away from a picture */
	double desaturation(bool video, double analogue, double digital, double lux) const;

	static Values desaturate(const Values &matrix, double amount);

private:
	struct Point {
		double x;
		double y;
	};

	struct Light {
		unsigned int group;
		Values matrix;
	};

	struct Side {
		Point limit;
		unsigned int light;
		double weight;
	};

	struct White {
		/* On the side of magenta, then on that of green */
		std::array<Side, 2> sides;
		/* Up to how far behind the strongest light another one counts */
		double width;
	};

	/* A white after the one with this index, by its share of their limits */
	struct Place {
		unsigned int first;
		/* On the side of magenta, then of green: the first, the second */
		std::array<std::array<double, 2>, 2> shares;
	};

	/* From where the colours fade, to where, and by how much then */
	struct Fade {
		double from = 0.0;
		double to = 0.0;
		double amount = 0.0;

		int read(const ValueNode &node);
	};

	struct Fades {
		Fade analogue;
		Fade digital;
		Fade lux;
	};

	static double area(const Point &a, const Point &b, const Point &c);
	Place place(Point white) const;
	std::vector<double> weights(const Place &place) const;

	std::vector<Light> lights_;
	std::vector<White> whites_;
	Fades still_;
	Fades video_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
