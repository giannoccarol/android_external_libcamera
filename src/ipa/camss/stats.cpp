/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 and 4.4 ISP statistics buffer access
 */

#include "stats.h"

namespace libcamera {

namespace ipa::camss {

namespace {

/* The regions as the VFE 4.4 writes them, channels in the same order */
struct Vfe44BgRegion {
	/* Of the 8 most significant bits of the pixels, in 23 bits */
	uint32_t sum[4];
	/* In 15 bits */
	uint16_t count[4];
};
static_assert(sizeof(Vfe44BgRegion) == 24);

struct Vfe44BfRegion {
	/* In 24 bits */
	uint32_t sum[4];
	uint32_t sharpness[4];
	uint16_t count[4];
	/* In 24 bits */
	uint32_t focus[4];
};
static_assert(sizeof(Vfe44BfRegion) == 56);

} /* namespace */

Vfe46Stats::Vfe46Stats(std::span<const uint8_t> data, const IspHw &hw)
	: header_(reinterpret_cast<const struct camss_vfe46_stats *>(data.data())),
	  data_(data)
{
	if (hw.version == kVfe44)
		unpackVfe44();
}

void Vfe46Stats::unpackVfe44()
{
	/* From 8 bits to the 14 of the VFE 4.6: 23 bits become 30 */
	auto sum = [](uint32_t v) {
		return static_cast<uint32_t>((v & 0x7fffff) * uint64_t{ 16383 } / 255);
	};

	const std::span<const Vfe44BgRegion> bg = get<Vfe44BgRegion>(CAMSS_VFE46_STATS_BG);
	bg_.reserve(bg.size());
	for (const Vfe44BgRegion &r : bg)
		bg_.push_back({
			.rSum = sum(r.sum[0]),
			.bSum = sum(r.sum[1]),
			.grSum = sum(r.sum[2]),
			.gbSum = sum(r.sum[3]),
			.rCount = static_cast<uint16_t>(r.count[0] & 0x7fff),
			.bCount = static_cast<uint16_t>(r.count[1] & 0x7fff),
			.grCount = static_cast<uint16_t>(r.count[2] & 0x7fff),
			.gbCount = static_cast<uint16_t>(r.count[3] & 0x7fff),
			.reserved = {},
		});

	const std::span<const Vfe44BfRegion> bf = get<Vfe44BfRegion>(CAMSS_VFE46_STATS_BF);
	bf_.reserve(bf.size());
	for (const Vfe44BfRegion &r : bf) {
		Vfe46BfRegion region{};
		for (unsigned int c = 0; c < 4; c++) {
			region.sum[c] = r.sum[c] & 0xffffff;
			region.sharpness[c][0] = r.sharpness[c];
			region.line[c].focus = r.focus[c] & 0xffffff;
			region.line[c].count = static_cast<uint32_t>(r.count[c]) << 8;
		}
		bf_.push_back(region);
	}
}

bool Vfe46Stats::valid(enum camss_vfe46_stats_type type) const
{
	if (data_.size() < sizeof(*header_) ||
	    header_->version != CAMSS_VFE46_STATS_VERSION)
		return false;
	if (!(header_->valid & (1U << type)))
		return false;
	return header_->offset[type] + header_->size[type] <= data_.size();
}

} /* namespace ipa::camss */

} /* namespace libcamera */
