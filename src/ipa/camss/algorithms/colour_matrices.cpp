/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 colour matrices: which ones a white takes
 */

#include "colour_matrices.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <limits>
#include <map>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssColourMatrices)

/* The share of R, G and B in the luminance */
static constexpr std::array<double, 3> kLuminance = { 0.299, 0.587, 0.114 };

int ColourMatrices::Fade::read(const ValueNode &node)
{
	const auto values = node.get<std::vector<double>>();
	if (!values)
		return 0;

	if (values->size() != 3 || (*values)[1] <= (*values)[0] ||
	    (*values)[2] < 0.0 || (*values)[2] > 1.0)
		return -EINVAL;

	from = (*values)[0];
	to = (*values)[1];
	amount = (*values)[2];

	return 0;
}

/*
 * Tuning data:
 *
 * lights:
 *   - group: 0
 *     ccm: [ 2.0112, -0.7153, -0.2959, ... ]
 *   ...
 * whites:
 *   - ratios: [ 0.8359, 0.4492, 0.7539, 0.3203 ]
 *     lights: [ 0, 7, 5, 10 ]
 *     width: 0.2
 *   ...
 * desaturation:
 *   still: { analogue: [ 7, 8, 0 ], digital: [ 7, 8, 0 ], lux: [ 3, 25, 0.1 ] }
 *   video: ...
 *
 * The lights of a group stand in for each other. The whites go by growing
 * colour temperature, each with the R/G and B/G ratios of the limits of the
 * greys on the side of magenta and on that of green, and the index and the
 * weight of the light of either side.
 */
int ColourMatrices::init(const ValueNode &tuningData)
{
	for (const auto &node : tuningData["lights"].asList()) {
		const auto values = node["ccm"].get<std::vector<double>>();
		if (!values || values->size() != 9) {
			LOG(CamssColourMatrices, Error) << "Invalid matrix of a light";
			return -EINVAL;
		}

		Light light;
		light.group = node["group"].get<unsigned int>(0);
		for (unsigned int i = 0; i < 9; i++)
			light.matrix[i / 3][i % 3] = (*values)[i];
		lights_.push_back(light);
	}

	for (const auto &node : tuningData["whites"].asList()) {
		const auto ratios = node["ratios"].get<std::vector<double>>();
		const auto choice = node["lights"].get<std::vector<double>>();
		const double width = node["width"].get<double>(0.0);

		if (!ratios || ratios->size() != 4 || !choice || choice->size() != 4 ||
		    width <= 0.0) {
			LOG(CamssColourMatrices, Error) << "Invalid lights of a white";
			return -EINVAL;
		}

		White white = {};
		white.width = width;
		for (unsigned int i = 0; i < 2; i++) {
			const double light = (*choice)[2 * i];

			white.sides[i].limit = { (*ratios)[2 * i], (*ratios)[2 * i + 1] };
			white.sides[i].light = light;
			white.sides[i].weight = (*choice)[2 * i + 1];
			if (light < 0.0 || light >= lights_.size() ||
			    white.sides[i].weight <= 0.0) {
				LOG(CamssColourMatrices, Error) << "No light " << light;
				return -EINVAL;
			}
		}
		whites_.push_back(white);
	}

	if (whites_.size() == 1)
		return -EINVAL;

	for (const auto &[name, fades] : { std::pair{ "still", &still_ },
					   std::pair{ "video", &video_ } }) {
		const ValueNode &node = tuningData["desaturation"][name];

		if (fades->analogue.read(node["analogue"]) ||
		    fades->digital.read(node["digital"]) ||
		    fades->lux.read(node["lux"])) {
			LOG(CamssColourMatrices, Error) << "Invalid desaturation";
			return -EINVAL;
		}
	}

	return 0;
}

double ColourMatrices::area(const Point &a, const Point &b, const Point &c)
{
	return ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / 2;
}

/*
 * Between which whites a colour is. One outside of the limits is taken for the
 * nearest colour on them.
 */
ColourMatrices::Place ColourMatrices::place(Point white) const
{
	auto corners = [this](unsigned int i) {
		return std::array<Point, 4>{ whites_[i].sides[0].limit,
					     whites_[i + 1].sides[0].limit,
					     whites_[i + 1].sides[1].limit,
					     whites_[i].sides[1].limit };
	};
	const unsigned int last = whites_.size() - 2;
	unsigned int first;

	for (first = 0; first <= last; first++) {
		const std::array<Point, 4> quad = corners(first);
		unsigned int left = 0, right = 0;

		for (unsigned int k = 0; k < 4; k++) {
			const double side = area(quad[k], quad[(k + 1) % 4], white);
			left += side >= 0.0;
			right += side <= 0.0;
		}
		if (left == 4 || right == 4)
			break;
	}

	if (first > last) {
		const Point colour = white;
		double best = std::numeric_limits<double>::max();

		for (unsigned int side = 0; side < 2; side++) {
			for (unsigned int i = 0; i <= last; i++) {
				const Point &a = whites_[i].sides[side].limit;
				const Point &b = whites_[i + 1].sides[side].limit;
				const double dx = b.x - a.x, dy = b.y - a.y;
				const double length = dx * dx + dy * dy;
				const double t = length > 0.0
							 ? std::clamp(((colour.x - a.x) * dx +
								       (colour.y - a.y) * dy) /
									      length,
								      0.0, 1.0)
							 : 0.0;
				const Point on = { a.x + t * dx, a.y + t * dy };
				const double distance = std::hypot(colour.x - on.x,
								   colour.y - on.y);

				if (distance < best) {
					best = distance;
					first = i;
					white = on;
				}
			}
		}
	}

	/* The coordinates of Wachspress: a corner has no share on the sides away from it */
	const std::array<Point, 4> quad = corners(first);
	std::array<double, 4> sides, shares;
	double total = 0.0;

	for (unsigned int k = 0; k < 4; k++)
		sides[k] = std::abs(area(quad[k], quad[(k + 1) % 4], white));
	for (unsigned int k = 0; k < 4; k++) {
		shares[k] = std::abs(area(quad[(k + 3) % 4], quad[k], quad[(k + 1) % 4])) *
			    sides[(k + 1) % 4] * sides[(k + 2) % 4];
		total += shares[k];
	}

	if (total <= 0.0) {
		/* On a corner */
		auto distance = [&white](const Point &p) {
			return std::hypot(p.x - white.x, p.y - white.y);
		};
		const auto nearest = std::min_element(quad.begin(), quad.end(),
						      [&](const Point &a, const Point &b) {
							      return distance(a) < distance(b);
						      });
		shares.fill(0.0);
		shares[nearest - quad.begin()] = 1.0;
		total = 1.0;
	}

	for (double &share : shares)
		share /= total;

	return { first, { { { shares[0], shares[1] }, { shares[3], shares[2] } } } };
}

/*
 * How much of each light a white takes. The lights near the strongest one share
 * the matrix, by groups first and then within a group, and the others are left
 * out: the matrices of lights unlike each other are not mixed for a trace.
 */
std::vector<double> ColourMatrices::weights(const Place &place) const
{
	std::vector<double> weights(lights_.size(), 0.0);
	double total = 0.0;

	for (unsigned int side = 0; side < 2; side++) {
		for (unsigned int i = 0; i < 2; i++) {
			const Side &limit = whites_[place.first + i].sides[side];
			const double weight = limit.weight * place.shares[side][i];

			weights[limit.light] += weight;
			total += weight;
		}
	}

	std::map<unsigned int, double> groups, strongest;
	double top = 0.0;

	for (unsigned int i = 0; i < lights_.size(); i++) {
		const unsigned int group = lights_[i].group;

		weights[i] /= total;
		groups[group] += weights[i];
		strongest[group] = std::max(strongest[group], weights[i]);
		top = std::max(top, groups[group]);
	}

	/* The width is that of the nearest stretch of the curve */
	const unsigned int last = whites_.size() - 2;
	const double ahead = place.shares[0][0] + place.shares[1][0] -
			     place.shares[0][1] - place.shares[1][1];
	const unsigned int next = ahead >= 0.0 ? std::max(place.first, 1U) - 1
					       : std::min(place.first + 1, last);
	const double here = whites_[place.first].width;
	const double width = here + (whites_[next].width - here) * std::abs(ahead) / 2;

	auto share = [width](double behind) {
		return 1.0 - std::clamp(behind / width, 0.0, 1.0);
	};

	double sum = 0.0;
	for (auto &[group, weight] : groups) {
		weight = weight > 0.0 ? share(top - weight) : 0.0;
		sum += weight;
	}

	std::map<unsigned int, double> within;
	for (unsigned int i = 0; i < lights_.size(); i++) {
		const unsigned int group = lights_[i].group;

		if (weights[i] > 0.0) {
			weights[i] = share(strongest[group] - weights[i]);
			within[group] += weights[i];
		}
	}

	for (unsigned int i = 0; i < lights_.size(); i++) {
		const unsigned int group = lights_[i].group;

		if (weights[i] > 0.0)
			weights[i] *= groups[group] / sum / within[group];
	}

	return weights;
}

ColourMatrices::Values ColourMatrices::matrix(double rg, double bg) const
{
	const std::vector<double> shares = weights(place({ rg, bg }));
	Values result;

	for (unsigned int i = 0; i < lights_.size(); i++)
		if (shares[i] > 0.0)
			result = result + lights_[i].matrix * shares[i];

	return result;
}

double ColourMatrices::desaturation(bool video, double analogue, double digital,
				    double lux) const
{
	const Fades &fades = video ? video_ : still_;
	auto fade = [](const Fade &f, double value) {
		if (f.to <= f.from)
			return 0.0;
		return std::clamp((value - f.from) / (f.to - f.from), 0.0, 1.0);
	};

	double amount = std::max(fades.analogue.amount * fade(fades.analogue, analogue),
				 fades.digital.amount * fade(fades.digital, digital));
	if (lux >= 0.0)
		amount = std::max(amount,
				  fades.lux.amount * (1.0 - fade(fades.lux, lux)));

	return amount;
}

ColourMatrices::Values ColourMatrices::desaturate(const Values &matrix, double amount)
{
	Values result = matrix;

	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++)
			result[i][j] += (kLuminance[j] - matrix[i][j]) * amount;

	return result;
}

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
