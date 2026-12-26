/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 Bayer grid statistics helpers
 */

#include "bg.h"

#include <algorithm>
#include <array>

#include "libipa/colours.h"

namespace libcamera {

namespace ipa::camss::algorithms {

namespace {

/* The columns and rows of the grid, which covers the frame, a window is in */
struct Range {
	int left, right, top, bottom;

	bool contains(int column, int row) const
	{
		return column >= left && column <= right && row >= top && row <= bottom;
	}

	unsigned int regions() const
	{
		return (right - left + 1) * (bottom - top + 1);
	}
};

Range bgRange(const IPAContext &context, const Rectangle &window)
{
	const int columns = context.configuration.bg.hNum;
	const int rows = context.configuration.bg.vNum;
	const Rectangle &area = context.sensorInfo.activeArea;
	const Rectangle &crop = context.configuration.sensor.analogCrop;

	if (window.isNull() || crop.isNull())
		return { 0, columns - 1, 0, rows - 1 };

	const int x = window.x + area.x - crop.x;
	const int y = window.y + area.y - crop.y;
	const int w = crop.width, h = crop.height;
	const int left = std::clamp(x * columns / w, 0, columns - 1);
	const int top = std::clamp(y * rows / h, 0, rows - 1);

	return {
		left,
		std::clamp((x + static_cast<int>(window.width) - 1) * columns / w,
			   left, columns - 1),
		top,
		std::clamp((y + static_cast<int>(window.height) - 1) * rows / h,
			   top, rows - 1),
	};
}

} /* namespace */

BgMeans bgMeans(const IPAContext &context, const Vfe46Stats &stats,
		bool skipExtremes, const Rectangle &window)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const int columns = context.configuration.bg.hNum;
	unsigned int num = columns * context.configuration.bg.vNum;
	double r = 0, g = 0, b = 0;
	unsigned int used = 0;

	num = std::min<size_t>(num, bg.size());

	const Range range = bgRange(context, window);

	for (unsigned int i = 0; i < num; i++) {
		const Vfe46BgRegion &reg = bg[i];

		if (!range.contains(i % columns, i / columns))
			continue;

		if (!reg.rCount || !reg.bCount || !reg.grCount || !reg.gbCount)
			continue;

		double rm = static_cast<double>(reg.rSum) / reg.rCount;
		double bm = static_cast<double>(reg.bSum) / reg.bCount;
		double gm = (static_cast<double>(reg.grSum) / reg.grCount +
			     static_cast<double>(reg.gbSum) / reg.gbCount) / 2;

		if (skipExtremes) {
			double hi = std::max({ rm, gm, bm });
			double lo = std::min({ rm, gm, bm });

			if (hi > 0.9 * kBgMaxValue || lo < 0.002 * kBgMaxValue)
				continue;
		}

		r += rm;
		g += gm;
		b += bm;
		used++;
	}

	if (!used)
		return { RGB<double>({ 0.0, 0.0, 0.0 }), 0 };

	double n = used * kBgMaxValue;
	return { RGB<double>({ r / n, g / n, b / n }), used };
}

std::vector<double> bgLuminance(const IPAContext &context, const Vfe46Stats &stats,
				const RGB<double> &gains)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const size_t num = std::min<size_t>(context.configuration.bg.hNum *
					    context.configuration.bg.vNum, bg.size());
	std::vector<double> luminance(num, 0.0);

	for (size_t i = 0; i < num; i++) {
		const Vfe46BgRegion &reg = bg[i];
		if (!reg.rCount || !reg.bCount || !reg.grCount || !reg.gbCount)
			continue;

		const RGB<double> mean({
			reg.rSum / (reg.rCount * kBgMaxValue),
			(reg.grSum / (reg.grCount * kBgMaxValue) +
			 reg.gbSum / (reg.gbCount * kBgMaxValue)) / 2,
			reg.bSum / (reg.bCount * kBgMaxValue),
		});
		luminance[i] = rec601LuminanceFromRGB((mean * gains).min(1.0));
	}

	return luminance;
}

std::vector<double> bgWeights(const IPAContext &context, const Rectangle &crop,
			      const Rectangle &window, double windowWeight)
{
	const int columns = context.configuration.bg.hNum;
	const Range all = bgRange(context, crop);
	const Range part = bgRange(context, window);
	std::vector<double> weights(columns * context.configuration.bg.vNum, 0.0);

	if (window.isNull())
		windowWeight = 0.0;

	for (unsigned int i = 0; i < weights.size(); i++) {
		const int column = i % columns, row = i / columns;

		if (all.contains(column, row))
			weights[i] += (1.0 - windowWeight) / all.regions();
		if (part.contains(column, row))
			weights[i] += windowWeight / part.regions();
	}

	return weights;
}

BgRegions bgRegions(const IPAContext &context, const Vfe46Stats &stats,
		    const RGB<double> &gains, const Rectangle &crop)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const int columns = context.configuration.bg.hNum;
	const Range range = bgRange(context, crop);
	BgRegions regions{ range.right - range.left + 1, range.bottom - range.top + 1, {} };

	if (bg.size() < static_cast<size_t>(columns) * context.configuration.bg.vNum)
		return regions;

	for (int row = range.top; row <= range.bottom; row++) {
		for (int column = range.left; column <= range.right; column++) {
			const Vfe46BgRegion &reg = bg[row * columns + column];
			auto mean = [](uint32_t sum, uint32_t count) {
				return count ? sum / (count * kBgMaxValue) : 0.0;
			};

			regions.means.push_back(
				RGB<double>({ mean(reg.rSum, reg.rCount),
					      (mean(reg.grSum, reg.grCount) +
					       mean(reg.gbSum, reg.gbCount)) / 2,
					      mean(reg.bSum, reg.bCount) }) * gains);
		}
	}

	return regions;
}

bool bgCovers(const IPAContext &context, const Rectangle &window)
{
	return bgRange(context, window).regions() ==
	       bgRange(context, {}).regions();
}

void bgLevels(const IPAContext &context, const Vfe46Stats &stats,
	      const RGB<double> &gains, const Rectangle &window, double weight,
	      std::span<double> histogram)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const int columns = context.configuration.bg.hNum;
	const size_t num = std::min<size_t>(columns * context.configuration.bg.vNum,
					    bg.size());
	const Range range = bgRange(context, window);
	const double share = weight / (range.regions() * 3);
	const int last = histogram.size() - 1;

	auto add = [&](double level) {
		histogram[std::clamp<int>(level * last + 0.5, 0, last)] += share;
	};

	for (size_t i = 0; i < num; i++) {
		const Vfe46BgRegion &reg = bg[i];

		if (!range.contains(i % columns, i / columns) ||
		    !reg.rCount || !reg.bCount || !reg.grCount || !reg.gbCount)
			continue;

		add(reg.rSum / (reg.rCount * kBgMaxValue) * gains.r());
		add((reg.grSum / (reg.grCount * kBgMaxValue) +
		     reg.gbSum / (reg.gbCount * kBgMaxValue)) / 2 * gains.g());
		add(reg.bSum / (reg.bCount * kBgMaxValue) * gains.b());
	}
}

bool bhistLevels(const Vfe46Stats &stats, const RGB<double> &gains, double weight,
		 std::span<double> histogram)
{
	std::span<const uint32_t> bh = stats.get<uint32_t>(CAMSS_VFE46_STATS_BHIST);
	if (bh.size() < kVfe46BhistBins * 4)
		return false;

	/* R, B, Gr and Gb: the two greens count as one */
	const std::array<double, 4> gain = { gains.r(), gains.b(), gains.g(), gains.g() };
	std::array<double, 4> total = {};
	for (unsigned int i = 0; i < kVfe46BhistBins; i++) {
		for (unsigned int c = 0; c < 4; c++)
			total[c] += bh[i * 4 + c];
	}
	if (std::any_of(total.begin(), total.end(), [](double t) { return !t; }))
		return false;

	const int last = histogram.size() - 1;
	for (unsigned int c = 0; c < 4; c++) {
		const double share = weight / (c < 2 ? 3 : 6) / total[c];
		const double scale = gain[c] * last / (kVfe46BhistBins - 1);

		for (unsigned int i = 0; i < kVfe46BhistBins; i++)
			histogram[std::min<int>(i * scale + 0.5, last)] +=
				bh[i * 4 + c] * share;
	}

	return true;
}

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
