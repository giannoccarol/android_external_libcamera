/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 metering: the exposure a scene takes
 */

#include "metering.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <errno.h>
#include <numbers>
#include <numeric>
#include <utility>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssMetering)

namespace {

double mix(double a, double b, double share)
{
	return a + (b - a) * share;
}

/* How far a value is on its way from one to another, 0.0 to 1.0 */
double ramp(double value, double from, double to)
{
	return std::clamp((value - from) / (to - from), 0.0, 1.0);
}

double level(double bin)
{
	return bin * Metering::kFull / (Metering::kBins - 1);
}

} /* namespace */

/*
 * Tuning data, with the levels out of 255:
 *
 * metering:
 *   highlight: 192          the level the bright parts go to
 *   highlightWeight: 225    of 256, how much of it the very brightest one counts
 *                           against the mean
 *   minimum: 37             the lowest mean
 *   darkArea: 11            in bright light, the least mean of the dark parts
 *   windowWeight: 0.6       share of the part of the picture the user chooses
 *   aperture: 1.9           of the lens
 *   sensitivity: 80         ISO of the sensor at the lowest gain
 */
int Metering::init(const ValueNode &tuningData)
{
	if (!tuningData)
		return 0;

	highlight_ = tuningData["highlight"].get<double>(0.0);
	highlightWeight_ = tuningData["highlightWeight"].get<double>(256.0) / 256.0;
	minimum_ = tuningData["minimum"].get<double>(0.0);
	darkArea_ = tuningData["darkArea"].get<double>(1.0);
	windowWeight_ = tuningData["windowWeight"].get<double>(0.0);
	aperture_ = tuningData["aperture"].get<double>(2.0);
	sensitivity_ = tuningData["sensitivity"].get<double>(100.0);

	if (highlight_ < 1.0 || highlight_ > kFull || highlightWeight_ < 0.0 ||
	    highlightWeight_ > 1.0 || minimum_ < 1.0 || minimum_ > kFull / 2 ||
	    darkArea_ < 1.0 || windowWeight_ < 0.0 || windowWeight_ > 1.0 ||
	    aperture_ <= 0.0 || sensitivity_ <= 0.0) {
		LOG(CamssMetering, Error) << "Invalid metering";
		return -EINVAL;
	}

	enabled_ = true;

	return 0;
}

Metering::Scene Metering::measure(std::span<const double> histogram)
{
	Scene scene;

	std::vector<double> cumulative(histogram.size());
	std::partial_sum(histogram.begin(), histogram.end(), cumulative.begin());
	if (cumulative.size() != kBins || cumulative.back() <= 0.0)
		return scene;

	const double total = cumulative.back();
	auto quantile = [&](double share) {
		const double count = share * total;
		const size_t bin = std::lower_bound(cumulative.begin(), cumulative.end(),
						    count) - cumulative.begin();
		if (!bin)
			return 0.0;

		const double before = cumulative[bin - 1];
		return level(bin - 1 + (count - before) / (cumulative[bin] - before));
	};

	scene.top = quantile(0.9932);
	scene.bright = quantile(0.9707);
	scene.upper = quantile(0.9);
	scene.low = quantile(0.05);

	double sum = 0.0;
	for (unsigned int i = 0; i < kBins; i++)
		sum += histogram[i] * level(i);
	scene.mean = sum / total;

	double dark = 0.0, count = 0.0;
	for (unsigned int i = 0; i < kBins && level(i) < scene.mean; i++) {
		dark += histogram[i] * level(i);
		count += histogram[i];
	}
	scene.darkMean = count > 0.0 ? dark / count : scene.mean;

	/* A picture that is clipped tells nothing of what is above: it counts for more */
	if (scene.top >= kFull - 1.0) {
		const unsigned int from = 0.983 * (kBins - 1);
		const double clipped = 1.0 - cumulative[from - 1] / total;

		scene.clipped = clipped * std::max(kFull - 1.0 - scene.low, 1.0) /
				std::max(1.0 - clipped, 1e-4);
		if (scene.clipped > 1536.0)
			scene.clipped = 768.0;
	}

	return scene;
}

/*
 * The light on the scene, in lux, for a mean taken with this total exposure:
 * a sensor saturates at 78 lux seconds divided by its sensitivity, the lens
 * gives it 0.65 / N² of the luminance of a scene, which reflects 18 % of it.
 */
double Metering::illuminance(const Scene &scene, utils::Duration exposure) const
{
	const double seconds = exposure.get<std::ratio<1>>();
	if (seconds <= 0.0)
		return 0.0;

	const double luminance = scene.mean / kFull * 78.0 / sensitivity_ *
				 aperture_ * aperture_ / (0.65 * seconds);

	return luminance * std::numbers::pi / 0.18;
}

/* How much of the levels to aim at is left in the dark, by the total exposure */
double Metering::darkness(utils::Duration exposure) const
{
	static constexpr std::array<std::pair<double, double>, 5> kSteps = { {
		{ 25000.0, 1.0 },
		{ 66667.0, 0.86 },
		{ 266667.0, 0.64 },
		{ 800000.0, 0.32 },
		{ 8000000.0, 0.10 },
	} };

	const double value = exposure.get<std::milli>() * std::min(sensitivity_, 125.0);
	if (value <= kSteps.front().first)
		return kSteps.front().second;

	for (unsigned int i = 1; i < kSteps.size(); i++) {
		if (value < kSteps[i].first)
			return mix(kSteps[i - 1].second, kSteps[i].second,
				   ramp(value, kSteps[i - 1].first, kSteps[i].first));
	}

	return kSteps.back().second;
}

/*
 * The mean this scene is to have. The exposure is the one it was measured with,
 * its time by the gain, which the picture has a digital gain after.
 */
double Metering::target(const Scene &scene, utils::Duration exposure, double digital) const
{
	if (scene.mean <= 0.0)
		return minimum_;

	const double lux = illuminance(scene, exposure);
	const double dark = darkness(exposure * digital);

	const double least = std::max(minimum_ * dark, minimum_ / 2);
	const double most = std::max(kFull / 2 * dark, least);

	/*
	 * How bright the bright parts are: less than the very brightest level
	 * when it stands out from a picture that is dark on the whole, unless
	 * even the darkest parts are lit.
	 */
	const double weight = mix(highlightWeight_, 1.0, ramp(scene.low, 13.0, 38.0));
	const double shoulder = mix(scene.upper, scene.bright, ramp(lux, 100.0, 400.0));
	const double apart = std::max((shoulder - scene.mean) *
				      (most - scene.mean) / most, 0.0);
	const double blend = mix(scene.mean, scene.top, weight);
	double brightness = scene.top;
	if (scene.top > 0.0)
		brightness = std::clamp((blend * apart + (scene.top - apart) * scene.top) /
						scene.top,
					1.0, std::max(scene.top, 1.0));

	/* Lamps in the dark count in full */
	const double lit = ramp(lux, 5.0, 50.0);
	brightness = std::max(mix(scene.top, brightness, lit), 1.0);
	brightness += mix(scene.clipped, scene.clipped * ramp(scene.mean, 35.0, 70.0), lit);

	/* Outdoors, keep the shadows of a picture that is bright enough */
	const double lift = std::max(darkArea_ / std::max(scene.darkMean, 0.1), 1.0);
	const double shadows = mix(1.0, mix(1.0, lift, ramp(scene.mean, darkArea_, 2 * darkArea_)),
				   ramp(lux, 250.0, 500.0));

	const double wanted = shadows * scene.mean * highlight_ * dark / brightness;
	const double result = std::max(std::clamp(wanted, least, most), 1.0);

	LOG(CamssMetering, Debug)
		<< "Levels " << scene.low << " " << scene.upper << " " << scene.bright
		<< " " << scene.top << ", mean " << scene.mean << " dark "
		<< scene.darkMean << ", clipped " << scene.clipped << ", " << lux
		<< " lux: mean of " << result << " from " << least << " to " << most;

	return result;
}

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
