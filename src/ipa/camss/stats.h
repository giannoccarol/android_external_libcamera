/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 and 4.4 ISP statistics buffer access
 */

#pragma once

#include <stdint.h>

#include <span>
#include <vector>

#include <linux/qcom-camss-vfe46.h>

#include "hw.h"

namespace libcamera {

namespace ipa::camss {

/* One region of the Bayer grid (BG) statistics, as written by the VFE 4.6 */
struct Vfe46BgRegion {
	uint32_t rSum;
	uint32_t bSum;
	uint32_t grSum;
	uint32_t gbSum;
	uint16_t rCount;
	uint16_t bCount;
	uint16_t grCount;
	uint16_t gbCount;
	uint32_t reserved[6];
};
static_assert(sizeof(Vfe46BgRegion) == 48);

/*
 * One region of the Bayer focus (BF) statistics, as written by the VFE 4.6.
 * Regions are in row-major order, channels R, B, Gr, Gb throughout.
 */
struct Vfe46BfRegion {
	/* Pixel sums over the pixels whose focus value is >= fv_min */
	uint32_t sum[4];
	/* Focus value sums over the same pixels, 64-bit (lo, hi) */
	uint32_t sharpness[4][2];
	struct {
		/* Focus sum independent of fv_min (likely per-line maxima) */
		uint32_t focus;
		/* [31:8] number of pixels with focus value >= fv_min */
		uint32_t count;
	} line[4];
};
static_assert(sizeof(Vfe46BfRegion) == 80);

/*
 * The statistics of a frame. The algorithms get them as the VFE 4.6 writes
 * them, 14-bit pixel values included, whatever the version.
 */
class Vfe46Stats
{
public:
	Vfe46Stats(std::span<const uint8_t> data, const IspHw &hw);

	bool valid(enum camss_vfe46_stats_type type) const;
	uint32_t sequence() const { return header_->frame_sequence; }

	std::span<const Vfe46BgRegion> bg() const
	{
		return bg_.empty() ? get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG) : bg_;
	}

	std::span<const Vfe46BfRegion> bf() const
	{
		return bf_.empty() ? get<Vfe46BfRegion>(CAMSS_VFE46_STATS_BF) : bf_;
	}

	/* Bayer histogram: R, B, Gr, Gb count of each bin, 4096 or 256 of them */
	std::span<const uint32_t> bhist() const
	{
		return get<uint32_t>(CAMSS_VFE46_STATS_BHIST);
	}

private:
	template<typename T>
	std::span<const T> get(enum camss_vfe46_stats_type type) const
	{
		if (!valid(type))
			return {};
		return { reinterpret_cast<const T *>(data_.data() + header_->offset[type]),
			 header_->size[type] / sizeof(T) };
	}

	void unpackVfe44();

	const struct camss_vfe46_stats *header_;
	std::span<const uint8_t> data_;
	/* Those of the VFE 4.4, unpacked */
	std::vector<Vfe46BgRegion> bg_;
	std::vector<Vfe46BfRegion> bf_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
