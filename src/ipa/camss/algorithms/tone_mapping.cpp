/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 tone mapping: the curve a scene takes
 */

#include "tone_mapping.h"

#include <algorithm>
#include <cmath>
#include <errno.h>
#include <numeric>
#include <optional>
#include <utility>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssToneMapping)

namespace {

/* Between the points of a table of gain and value pairs, held at the ends */
double at(const std::vector<double> &table, double gain)
{
	size_t i = 0;
	while (i + 2 < table.size() && gain >= table[i + 2])
		i += 2;
	if (i + 2 >= table.size() || gain <= table[i])
		return table[i + 1];

	return std::lerp(table[i + 1], table[i + 3],
			 (gain - table[i]) / (table[i + 2] - table[i]));
}

/* A setting between three values, those at 0, 128 and 255 of a table */
struct Setting {
	double low, middle, high;

	double operator()(double value) const
	{
		return value < 128.0 ? std::lerp(low, middle, value / 128.0)
				     : std::lerp(middle, high, (value - 128.0) / 127.0);
	}
};

/* The first level more than this many pixels are up to, and the last from it on */
int firstAbove(const std::array<uint32_t, 256> &cumulative, uint32_t count)
{
	for (int i = 0; i < 255; i++) {
		if (cumulative[i] > count)
			return i;
	}

	return 255;
}

int lastBelow(const std::array<uint32_t, 256> &cumulative, uint32_t count)
{
	int i = 255;
	while (i > 0 && cumulative[i] >= count)
		i--;

	return i;
}

/* A moving mean between where a curve leaves black and where it gets to white */
template<typename T>
std::array<T, 256> smooth(const std::array<T, 256> &curve, int reach, int rounding)
{
	int from = 0, to = 255;
	for (int i = 0; i < 256; i++) {
		if (curve[i] == 0)
			from = i;
		if (curve[255 - i] == 255)
			to = 255 - i;
	}

	std::array<T, 256> out = curve;
	for (int i = from + 1; i < to; i++) {
		const int half = std::min({ i - from, to - i, reach }) - 1;
		const int count = 2 * half + 1;
		T sum = curve[i];
		for (int k = 1; k <= half; k++)
			sum += curve[i - k] + curve[i + k];
		out[i] = (sum + count * rounding / 4) / count;
	}

	return out;
}

} /* namespace */

struct ToneMapping::Params {
	int shadows, midtones, highlights;
	int gainLimit;

	int blackMost, blackHold, blackEnd;
	int blackClip, blackClip2, blackExtrapolate, blackApart, blackSlope;
	double least, greatest;
	double shadowBoost;

	int shadowShift, midUp, midDown, midUpFrom, midDownFull, midUpTo, midDownFrom;
	int highShift;
	int shadowSlope, shadowSlopeAdd, midSlope, midSlopeAdd, midSlopeAddLeast;
	int highSlope, highSlopeAdd;
};

/*
 * Tuning data, pairs of gain and value:
 *
 * mapping:
 *   shadows: [ 1.0, 45, 8.0, 25, 16.0, 0 ]   the mean of what is darker than the
 *                                            mean, in % of the level it gets
 *   midtones: [ 1.0, 145, 64.0, 100 ]        level of the mean, of 256
 *   highlights: [ 1.0, 35, 64.0, 70 ]        the mean of what is brighter, in % of
 *                                            the way from white to that level
 *   gainLimit: [ 1.0, 128, 32.0, 0 ]         the most to multiply by, 1 + n / 256
 *   blackClip: [ 1.0, 148, 8.0, 118 ]        how much black is taken away: 0 none,
 *                                            128 up to 20 levels, 255 up to 64
 *   freedom: [ 1.0, 128, 32.0, 0 ]           of the slopes, 0 for a straight line
 *   analogueGamma: [ 1.0, 42 ]               45 is the one of sRGB
 *   digitalGamma: [ 1.0, 42, 2.0, 45 ]       from a digital gain on
 */
int ToneMapping::init(const ValueNode &tuningData)
{
	if (!tuningData)
		return 0;

	for (const auto &[name, table] : {
		     std::pair{ "shadows", &shadows_ },
		     std::pair{ "midtones", &midtones_ },
		     std::pair{ "highlights", &highlights_ },
		     std::pair{ "gainLimit", &gainLimit_ },
		     std::pair{ "blackClip", &blackClip_ },
		     std::pair{ "freedom", &freedom_ },
		     std::pair{ "analogueGamma", &analogueGamma_ },
		     std::pair{ "digitalGamma", &digitalGamma_ },
	     }) {
		*table = tuningData[name].get<std::vector<double>>().value_or(Table{});

		bool valid = table->size() >= 2 && table->size() % 2 == 0;
		for (size_t i = 0; valid && i < table->size(); i += 2)
			valid = (!i || (*table)[i] > (*table)[i - 2]) &&
				(*table)[i + 1] >= 0.0 && (*table)[i + 1] <= 255.0;
		if (!valid) {
			LOG(CamssToneMapping, Error) << "Invalid " << name;
			return -EINVAL;
		}
	}

	enabled_ = true;

	return 0;
}

double ToneMapping::Curve::operator()(double level) const
{
	const double at = std::clamp(level * gain, 0.0, 255.0);
	const int i = std::min<int>(at, 254);

	return std::lerp(levels[i], levels[i + 1], at - i);
}

double ToneMapping::exponent(double analogue, double digital) const
{
	const double value = digital > 1.0 ? at(digitalGamma_, digital)
					   : at(analogueGamma_, analogue);

	return std::max(value, 20.0) / 45.0;
}

/* The curve of sRGB, and a power on top of it */
double ToneMapping::encode(double light, double exponent)
{
	light = std::clamp(light, 0.0, 1.0);
	const double shown = light <= 0.0031308
				     ? 12.92 * light
				     : 1.055 * std::pow(light, 1.0 / 2.4) - 0.055;

	return std::pow(shown, exponent);
}

uint8_t ToneMapping::weight(int x, int y, int width, int height)
{
	const double w = width - 1, h = height - 1;
	const double scale = 5184.0 / (25.0 * w * w + 42.25 * h * h);
	const double r = std::sqrt((169.0 * (h - y) * y + 100.0 * (w - x) * x) * scale);

	return std::clamp<int>(r - 50.0 + 0.5, 0, 8);
}

ToneMapping::Params ToneMapping::params(double gain) const
{
	auto level = [&](const Table &table) {
		return static_cast<int>(at(table, gain) + 0.5);
	};
	auto set = [](const Setting &setting, int value) {
		return static_cast<int>(std::max(setting(value) + 0.5, 0.0));
	};

	Params p;
	p.shadows = level(shadows_);
	p.midtones = level(midtones_);
	p.highlights = level(highlights_);
	p.gainLimit = 256 + level(gainLimit_);

	const int black = level(blackClip_);
	p.blackMost = set({ 0, 20, 64 }, black);
	p.blackHold = set({ 60, 90, 120 }, black);
	p.blackEnd = set({ 90, 130, 160 }, black);
	p.blackClip = set({ 2, 10, 20 }, black);
	p.blackClip2 = set({ 5, 10, 20 }, black);
	p.blackExtrapolate = set({ 32, 20, 0 }, black);
	p.blackApart = set({ 8, 5, 0 }, black);
	p.blackSlope = set({ 16, 8, 0 }, black);
	p.least = Setting{ 1.0, 0.5, 0.0 }(black);
	p.greatest = Setting{ 0.0, 0.0, 1.0 }(black);
	p.shadowBoost = std::max(Setting{ 1.0, 1.35, 3.0 }(black), 1.0);

	const int freedom = level(freedom_);
	p.shadowShift = set({ 64, 75, 128 }, freedom);
	p.midUp = set({ 45, 64, 128 }, freedom);
	p.midDown = set({ 20, 30, 128 }, freedom);
	p.midUpFrom = set({ 80, 128, 128 }, freedom);
	p.midDownFull = set({ 240, 230, 128 }, freedom);
	p.midUpTo = set({ 220, 230, 255 }, freedom);
	p.midDownFrom = set({ 180, 170, 0 }, freedom);
	p.highShift = set({ 64, 64, 128 }, freedom);
	p.shadowSlope = set({ 256, 190, 140 }, freedom);
	p.shadowSlopeAdd = set({ 0, 110, 340 }, freedom);
	p.midSlope = set({ 256, 185, 130 }, freedom);
	p.midSlopeAdd = set({ 0, 80, 295 }, freedom);
	p.midSlopeAddLeast = set({ 0, 30, 100 }, freedom);
	p.highSlope = set({ 256, 200, 120 }, freedom);
	p.highSlopeAdd = set({ 0, 65, 250 }, freedom);

	return p;
}

/*
 * The gain that gets the brightest of a picture to white, 256 for none, or the
 * curve of it, which takes white as it is. Integers, for the limits to be the
 * ones the tables were made with.
 */
int ToneMapping::mapHistogram(Histogram histogram, const Params &p, bool toWhite,
			      std::array<int, 256> *curve)
{
	/* What is clipped has nothing to say */
	histogram[0] = histogram[255] = 0;

	Histogram cumulative;
	std::partial_sum(histogram.begin(), histogram.end(), cumulative.begin());
	const uint64_t total = cumulative[255];
	if (!total)
		return 0;

	/* The mean, and those of what is darker and brighter than it */
	auto meanOf = [&](int from, int to, uint64_t count) {
		uint64_t sum = 0;
		for (int i = from; i < to; i++)
			sum += static_cast<uint64_t>(i) * histogram[i];
		return static_cast<int>(sum / count);
	};
	const int mean = std::clamp(meanOf(0, 256, total), 2, 253);
	const uint64_t below = cumulative[mean - 1], above = total - cumulative[mean];
	const int low = below ? meanOf(1, mean, below) : mean - 1;
	const int high = above ? meanOf(mean + 1, 256, above) : mean + 1;

	/*
	 * Black, in two ways: where next to nothing is below, moved by the slope
	 * the curve has there, and the line through where 1 % and 2 % are, which
	 * a few dark spots don't move. The first one is not far from the other.
	 */
	auto slope = [&](int from) {
		return toWhite ? static_cast<int>(encode((from + 1) / 255.0, 1.0) * 255.0 + 0.5) -
					 static_cast<int>(encode(from / 255.0, 1.0) * 255.0 + 0.5)
			       : 1;
	};
	const int b0 = std::min(p.blackClip ? firstAbove(cumulative, total * p.blackClip >> 16)
					    : firstAbove(cumulative, 0),
				254);
	const int b1 = firstAbove(cumulative, total * p.blackClip2 / 1000);
	const int b2 = std::max(b1, firstAbove(cumulative, 2 * total * p.blackClip2 / 1000));
	const int blackLine = std::max(0, b1 - (b2 - b1) * p.blackExtrapolate / 32);
	int black = std::max(0, b0 - slope(b0) * p.blackSlope / 8);
	if (blackLine - black > p.blackApart)
		black = std::max(0, blackLine - std::max(0, 2 * p.blackApart - blackLine + black));

	/* White, the same way from the other end */
	const int w0 = std::max(lastBelow(cumulative, total - (total * 2 >> 16)), 1);
	const int w1 = lastBelow(cumulative, total - total * 10 / 1000);
	const int w2 = std::min(w1, lastBelow(cumulative, total - 2 * total * 10 / 1000));
	const int whiteLine = std::min(255, w1 + (w1 - w2) * 56 / 32);
	int white = std::min(255, w0 + slope(w0 - 1) * 16 / 8);
	if (white - whiteLine > 25)
		white = std::min(255, whiteLine + std::max(0, 2 * 25 - white + whiteLine));

	if (black >= low)
		black = std::max(0, low - 1);
	if (white <= high)
		white = std::min(255, high + 1);
	black = std::clamp(black, 0, 250);
	white = std::max(std::clamp(white, 5, 255), black + 5);

	/* What of it is taken away: up to a limit, and nothing from a flat bright scene */
	const int measured = black;
	const int most = toWhite ? 0 : p.blackMost;
	if (black > most) {
		black = most;
		if (measured >= p.blackHold)
			black = std::max(0, most - (measured - p.blackHold) * most /
							   (p.blackEnd - p.blackHold));
	}
	if (!toWhite)
		white = 255;
	white = std::min(255, white + 4);
	white = std::max(white, std::clamp(0xff00 / p.gainLimit - black + measured, 0, 255));

	if (toWhite)
		return 0xff00 / white;

	/* Where the mean goes, and those of what is darker and brighter */
	const double span = white - black;
	const int linear = 255.0 / span * 256.0;
	const int target = ((256 - p.midtones) * black + p.midtones * white) / 256;
	const int from = std::clamp(static_cast<int>((mean - black) * 255 / span),
				    black + 2, white - 2);
	int middle = (target - black) * 255 / span;
	if (middle < from) {
		const int limit = from < p.midDownFrom ? 0
				: from > p.midDownFull ? p.midDown
				: (from - p.midDownFrom) * p.midDown /
					  std::max(p.midDownFull - p.midDownFrom, 1);
		middle = std::max(middle, from - limit);
	} else if (middle > from) {
		const int limit = from > p.midUpTo ? 0
				: from < p.midUpFrom ? p.midUp
				: p.midUp - (from - p.midUpFrom) * p.midUp /
						    std::max(p.midUpTo - p.midUpFrom, 1);
		middle = std::min(middle, from + limit);
	}
	middle = std::min(std::max(middle, black + 2), white - 2);

	int dark = p.shadows * middle / 100;
	int bright = 255 - (255 - middle) * p.highlights / 100;
	dark = std::max(std::min(dark, middle - 1), 1);
	bright = std::min(std::max(bright, middle + 1), 254);
	const int darkLinear = std::max(std::min(static_cast<int>((low - black) * 255 / span),
						 from - 1), 1);
	const int brightLinear = std::min(std::max(static_cast<int>((high - black) * 255 / span),
						   from + 1), 254);
	dark = std::clamp(dark, darkLinear - p.shadowShift, darkLinear + p.shadowShift);
	bright = std::clamp(bright, brightLinear - p.highShift, brightLinear + p.highShift);
	dark = std::max(std::min(dark, middle - 1), 1);
	bright = std::min(std::max(bright, middle + 1), 254);

	/* Three straight pieces, through these two, with bounded slopes */
	const int xDark = std::max(std::min(low, mean - 1), black + 1);
	const int xBright = std::min(std::max(high, mean + 1), white - 1);
	const double dDark = xDark - black, dMiddle = xBright - xDark, dBright = white - xBright;

	int steepest = linear + p.midSlopeAddLeast;
	for (double s : { dark / dDark, (255 - bright) / dBright }) {
		if (s * 256.0 > steepest)
			steepest = std::min(static_cast<int>(s * 256.0), linear + p.midSlopeAdd);
	}
	const double boost = std::min(std::max(xDark / (linear * dDark / 256.0), 1.0),
				      p.shadowBoost);
	const double darkLeast = p.shadowSlope / 256.0;
	const double darkMost = boost * (p.shadowSlopeAdd + linear) / 256.0;
	const double middleLeast = p.midSlope / 256.0;
	const double middleMost = steepest / 256.0 * (boost + 1.0) * 0.5;
	const double brightLeast = p.highSlope / 256.0;
	const double brightMost = (p.highSlopeAdd + linear) / 256.0;

	if (dark / dDark < darkLeast)
		dark = darkLeast * dDark;
	if (dark / dDark > darkMost)
		dark = darkMost * dDark;
	if ((255 - bright) / dBright < brightLeast)
		bright = 255.0 - brightLeast * dBright;
	if ((255 - bright) / dBright > brightMost)
		bright = 255.0 - brightMost * dBright;

	/* The middle too flat, or too steep: move the two a level at a time */
	double s = (bright - dark) / dMiddle;
	while (s < middleLeast) {
		if (dark > 1)
			dark--;
		if (dark / dDark < darkLeast)
			dark++;
		if (bright < 254)
			bright++;
		if ((255 - bright) / dBright < brightLeast)
			bright--;

		const double now = (bright - dark) / dMiddle;
		if (now == s)
			break;
		s = now;
	}
	const double darkPlain = (p.shadowSlopeAdd + linear) / 256.0;
	while (s > middleMost) {
		if (dark < bright - 1)
			dark++;
		if (dark / dDark > darkPlain)
			dark--;
		if (bright > dark - 1)
			bright--;
		if ((255 - bright) / dBright > brightMost)
			bright++;

		const double now = (bright - dark) / dMiddle;
		if (now == s)
			break;
		s = now;
	}
	s = (bright - dark) / dMiddle;

	curve->fill(0);
	for (int i = black + 1; i <= xDark; i++)
		(*curve)[i] = std::clamp((i - black) * dark / dDark, 0.0, 255.0);
	for (int i = xDark + 1; i < xBright; i++)
		(*curve)[i] = std::clamp((*curve)[xDark] + (i - xDark + 1) * s, 0.0, 255.0);
	for (int i = xBright; i < white; i++)
		(*curve)[i] = bright + (i - xBright) * (255 - bright) / (white - xBright);
	for (int i = white; i < 256; i++)
		(*curve)[i] = 255;

	LOG(CamssToneMapping, Debug)
		<< "Means " << low << " " << mean << " " << high << " to " << dark << " "
		<< middle << " " << bright << ", black " << black << " of " << measured;

	return 256;
}

ToneMapping::Curve ToneMapping::map(const std::vector<Region> &regions, double gain) const
{
	const Params p = params(gain);
	Curve result;
	std::iota(result.levels.begin(), result.levels.end(), 0.0);

	/* The gain, from the levels of the three colours */
	Histogram histogram = {};
	for (const Region &region : regions) {
		for (uint8_t level : region.rgb)
			histogram[level] += region.weight;
	}
	const int toWhite = mapHistogram(histogram, p, true, nullptr);
	if (!toWhite)
		return result;
	result.gain = toWhite / 256.0;

	/*
	 * The curve, from the luma after it. A dark colour goes by the least and
	 * the greatest of its three too: a blue one counts for more than its
	 * luma, and a green one for less.
	 */
	histogram.fill(0);
	for (const Region &region : regions) {
		std::array<int, 3> c;
		for (unsigned int i = 0; i < 3; i++)
			c[i] = region.rgb[i] * toWhite >> 8;

		int luma = std::min(static_cast<int>(c[0] * 0.299 + c[1] * 0.587 + c[2] * 0.114),
				    255);
		if (luma < p.blackHold) {
			const double way = std::clamp(static_cast<double>(luma - p.blackMost) /
							      (p.blackHold - p.blackMost),
						      0.0, 1.0);
			const double all = p.least + p.greatest;
			const double value = (std::min({ c[0], c[1], c[2] }) * p.least +
					      std::max({ c[0], c[1], c[2] }) * p.greatest) / all;
			const double f = static_cast<double>(luma) / p.blackHold;

			luma = std::clamp<int>(luma * f + std::lerp(luma, value, all * (1.0 - way)) *
								(1.0 - f) + 0.5,
					       0, 255);
		}
		histogram[luma] += region.weight;
	}

	std::array<int, 256> curve;
	if (!mapHistogram(histogram, p, false, &curve))
		return result;

	/* Round off the corners, twice */
	const std::array<int, 256> once = smooth(curve, 7, 1);
	std::array<double, 256> levels;
	std::copy(once.begin(), once.end(), levels.begin());
	result.levels = smooth(levels, 15, 0);

	return result;
}

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
