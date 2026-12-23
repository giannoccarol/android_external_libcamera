/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 Bayer grid statistics helpers
 */

#include "bg.h"

#include <algorithm>

namespace libcamera {

namespace ipa::camss::algorithms {

BgMeans bgMeans(const IPAContext &context, const Vfe46Stats &stats,
		bool skipExtremes, const Rectangle &window)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	const int columns = context.configuration.bg.hNum;
	const int rows = context.configuration.bg.vNum;
	unsigned int num = columns * rows;
	double r = 0, g = 0, b = 0;
	unsigned int used = 0;

	num = std::min<size_t>(num, bg.size());

	/* The grid covers the frame, by rows: the first and last of the window */
	int left = 0, right = columns - 1, top = 0, bottom = rows - 1;
	const Rectangle &area = context.sensorInfo.activeArea;
	const Rectangle &crop = context.configuration.sensor.analogCrop;
	if (!window.isNull() && !crop.isNull()) {
		const int x = window.x + area.x - crop.x;
		const int y = window.y + area.y - crop.y;
		const int w = crop.width, h = crop.height;

		left = std::clamp(x * columns / w, 0, columns - 1);
		right = std::clamp((x + static_cast<int>(window.width) - 1) * columns / w,
				   left, columns - 1);
		top = std::clamp(y * rows / h, 0, rows - 1);
		bottom = std::clamp((y + static_cast<int>(window.height) - 1) * rows / h,
				    top, rows - 1);
	}

	for (unsigned int i = 0; i < num; i++) {
		const Vfe46BgRegion &reg = bg[i];
		const int column = i % columns, row = i / columns;

		if (column < left || column > right || row < top || row > bottom)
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

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
