/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 and 4.4 static block state
 */

#include "base.h"

#include <algorithm>
#include <cmath>
#include <string.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <linux/qcom-camss-vfe46.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssBase)

/*
 * Tuning data:
 *
 * modes:
 *   - size: [ 4224, 3120 ]
 *     bg: [ 64, 48 ]            # BG statistics regions programmed below
 *     records: ov13860-4224x3120.bin
 *
 * The records file, next to the tuning file, is a parameters buffer
 * (struct camss_vfe46_params): YAML would take too long to parse within
 * the IPA initialisation timeout.
 */
int Base::loadRecords(const std::string &path, Mode &mode)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		LOG(CamssBase, Error) << "Failed to open " << path;
		return file.error();
	}

	std::vector<uint8_t> data(file.size());
	if (file.read(data) != static_cast<ssize_t>(data.size()))
		return -EIO;

	struct camss_vfe46_params header;
	if (data.size() < sizeof(header))
		return -EINVAL;
	memcpy(&header, data.data(), sizeof(header));
	if (header.version != CAMSS_VFE46_PARAMS_VERSION ||
	    header.data_size > data.size() - sizeof(header))
		return -EINVAL;

	size_t pos = sizeof(header);
	size_t end = pos + header.data_size;
	while (pos + sizeof(camss_vfe46_record) <= end) {
		struct camss_vfe46_record rec;
		memcpy(&rec, data.data() + pos, sizeof(rec));
		pos += sizeof(rec);
		if (pos + rec.count * 4 > end)
			return -EINVAL;

		Record r{ rec.type, rec.off, std::vector<uint32_t>(rec.count) };
		memcpy(r.data.data(), data.data() + pos, rec.count * 4);
		pos += rec.count * 4;
		mode.records.push_back(std::move(r));
	}

	return 0;
}

int Base::init(IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &modes = tuningData["modes"];
	if (!modes.isList()) {
		LOG(CamssBase, Error) << "No sensor modes";
		return -EINVAL;
	}

	for (const ValueNode &m : modes.asList()) {
		Mode mode;

		std::vector<uint32_t> size =
			m["size"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		std::vector<uint32_t> bg =
			m["bg"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		if (size.size() != 2 || bg.size() != 2) {
			LOG(CamssBase, Error) << "Invalid mode size or BG grid";
			return -EINVAL;
		}
		mode.size = { size[0], size[1] };
		mode.bgHNum = bg[0];
		mode.bgVNum = bg[1];

		std::optional<std::string> file = m["records"].get<std::string>();
		if (!file) {
			LOG(CamssBase, Error) << "No records for mode " << mode.size;
			return -EINVAL;
		}
		int ret = loadRecords(context.tuningDir + "/" + *file, mode);
		if (ret) {
			LOG(CamssBase, Error)
				<< "Invalid records file " << *file << ": " << ret;
			return ret;
		}

		modes_.push_back(std::move(mode));
	}

	return 0;
}

int Base::configure(IPAContext &context, const IPACameraSensorInfo &configInfo)
{
	mode_ = nullptr;

	/* The exact sensor mode, else the closest one with the same aspect */
	for (const Mode &mode : modes_) {
		if (mode.size == configInfo.outputSize) {
			mode_ = &mode;
			break;
		}
	}

	if (!mode_) {
		const Size &out = configInfo.outputSize;
		uint64_t best = UINT64_MAX;

		for (const Mode &mode : modes_) {
			uint64_t aspectDiff =
				std::abs(static_cast<int64_t>(mode.size.width) * out.height -
					 static_cast<int64_t>(out.width) * mode.size.height);
			if (aspectDiff < best) {
				best = aspectDiff;
				mode_ = &mode;
			}
		}

		LOG(CamssBase, Warning)
			<< "No block state for sensor mode " << out
			<< ", using " << (mode_ ? mode_->size : Size{})
			<< " with its geometry rebuilt";
	}

	geometry_ = mode_ && mode_->size != configInfo.outputSize
		  ? configInfo.outputSize : Size{};

	if (!mode_)
		return -EINVAL;

	context.configuration.bg.hNum = mode_->bgHNum;
	context.configuration.bg.vNum = mode_->bgVNum;

	return 0;
}

void Base::prepare(IPAContext &context,
		   const uint32_t frame,
		   [[maybe_unused]] IPAFrameContext &frameContext,
		   Vfe46Params *params)
{
	/*
	 * The first frame of every start gets the whole block state: the
	 * driver turns the blocks off when streaming stops, and a camera can
	 * be started again without being configured, as the Android HAL does
	 * for a request that follows a flush.
	 */
	if (frame != 0 || !mode_)
		return;

	for (const Record &r : mode_->records) {
		switch (r.type) {
		case CAMSS_VFE46_REC_WRITE:
			params->write(r.offset, r.data);
			break;
		case CAMSS_VFE46_REC_MASK:
			if (r.data.size() == 2)
				params->mask(r.offset, r.data[0], r.data[1]);
			break;
		case CAMSS_VFE46_REC_DMI32:
			params->dmi32(r.offset & 0xff, r.data);
			break;
		case CAMSS_VFE46_REC_DMI64:
			params->dmi64(r.offset & 0xff, r.data);
			break;
		}
	}

	if (geometry_.isNull())
		return;

	if (context.hw->version == kVfe44)
		writeGeometryVfe44(geometry_, params);
	else
		writeGeometry(geometry_, params);
}

namespace {

uint32_t ceilDiv(uint32_t a, uint32_t b)
{
	return (a + b - 1) / b;
}

/* Python's round(): halves to even */
uint32_t roundEven(double v)
{
	return static_cast<uint32_t>(std::nearbyint(v));
}

/* Downscaler phase word: ratio at Q(14 + reso), the finest that fits 19 bits */
uint32_t scalerPhase(double ratio)
{
	for (int reso = 3; reso >= 0; reso--) {
		uint32_t mult = static_cast<uint32_t>(ratio * (1 << (14 + reso)));
		if (mult < (1u << 19))
			return mult | reso << 28;
	}
	return 0;
}

/* The same on the VFE 4.4: at Q(13 + reso), in 18 bits */
uint32_t scalerPhaseVfe44(double ratio)
{
	for (int reso = 3; reso >= 0; reso--) {
		uint32_t mult = static_cast<uint32_t>(ratio * (1 << (13 + reso)));
		if (mult < (1u << 18))
			return mult | reso << 20;
	}
	return 0;
}

uint32_t log2Ceil(uint32_t n)
{
	return n <= 1 ? 0 : 32 - __builtin_clz(n - 1);
}

/* The 13x17 node mesh of the lens shading over the Bayer plane, centred */
struct RolloffGrid {
	RolloffGrid(uint32_t w, uint32_t h)
	{
		uint32_t ow = 0, oh = 0;
		for (int i = 3; i >= 0; i--) {
			sw = ceilDiv(ceilDiv(ceilDiv(w, 16), 1u << i), 2);
			sh = ceilDiv(ceilDiv(ceilDiv(h, 12), 1u << i), 2);
			bw = sw << i;
			bh = sh << i;
			ow = 16 * bw - w / 2;
			oh = 12 * bh - h / 2;
			interp = i;
			if (i == 0 || (sw >= 9 && sh >= 9 && ow < bw && oh < bh))
				break;
		}
		offx = ow / 2;
		offy = oh / 2;
	}

	/* Cells, their parts for the interpolation, and the first one's offset */
	uint32_t bw, bh, sw, sh, offx, offy;
	uint32_t interp;
};

} /* namespace */

/*
 * Rebuild the blocks whose configuration follows the frame size, for a
 * sensor mode with no block state of its own: the records of another mode
 * size the rolloff grid, the LTM downscaler and the statistics regions for
 * that mode's frame, which the VFE reports as violations and processes into
 * garbage on any other frame size. The formulas reproduce the words of the
 * records of the modes that have their own state; the rolloff mesh itself is
 * kept and lands on the same grid nodes over the new frame.
 */
void Base::writeGeometry(const Size &size, Vfe46Params *params) const
{
	const uint32_t w = size.width;
	const uint32_t h = size.height;

	const RolloffGrid g(w, h);
	const uint32_t dx = (1u << 20) / g.sw, dy = (1u << 20) / g.sh;
	const uint32_t sgx = g.offx / g.sw, px = g.offx % g.sw;
	const uint32_t sgy = g.offy / g.sh, py = g.offy % g.sh;
	const uint32_t rolloff[] = {
		(g.bw - 1) | (g.bh - 1) << 16,
		(g.sh - 1) | dy << 12 | g.interp << 30,
		(g.sw - 1) | dx << 12,
		0, 0, 0,
		(py * dy) << 12,
		px | py << 12 | std::min(sgx, 7u) << 24 | std::min(sgy, 7u) << 28,
		0, 0,
	};
	params->write(0x5a4, rolloff);

	/* LTM: 320x240 downscaler and its 12x9 grid */
	const uint32_t x18 = roundEven(w / 12.0);
	const uint32_t x1c = roundEven(h / 9.0);
	const uint32_t ltmSx = (1u << 18) / x18, ltmSy = (1u << 18) / x1c;
	const uint32_t ltmScaler[] = {
		(w - 1) | 319 << 16, scalerPhase(w / 320.0), 0, 0, w - 1,
		(h - 1) | 239 << 16, scalerPhase(h / 240.0), 0, 0, h - 1,
	};
	const uint32_t ltmGrid[] = {
		ltmSx | ltmSx << 16, ltmSy | ltmSy << 16, x18, x1c | x1c << 16,
	};
	params->write(0x6e0, ltmScaler);
	params->write(0x710, ltmGrid);

	/* HDR_BE 32x24 */
	const uint32_t bew = (w / 32) & ~1u, beh = (h / 24) & ~1u;
	params->write(0x9bc, (((w - 32 * bew) / 2) & ~1u) | (((h - 24 * beh) / 2) & ~1u) << 16);
	params->write(0x9c0, 31 | 23 << 16);
	params->write(0x9c4, (bew - 1) | (beh - 1) << 16);

	/* BF 3x3 in the centre, and BF_SCALE at 1:1 over it (AF reprograms BF) */
	const uint32_t bfw = (w / 15) & ~1u, bfh = (h * 4 / 45) & ~1u;
	const uint32_t bfo = ((w / 2 - 3 * bfw / 2) & ~1u) | ((h / 2 - 3 * bfh / 2) & ~1u) << 16;
	const uint32_t one = scalerPhase(1.0);
	params->write(0x9e8, bfo);
	params->write(0x9ec, 2 | 2 << 16);
	params->write(0x9f0, (bfw - 1) | (bfh - 1) << 16);
	const uint32_t bfScale[] = {
		(w - 1) | (w - 1) << 16, one, 0, 0, w - 1,
		(h - 1) | (h - 1) << 16, one, 0, 0, h - 1,
		bfo, (bfw - 1) | (bfh - 1) << 16,
	};
	params->write(0xa18, bfScale);

	/* BG 64x48 */
	const uint32_t bgw = (w / 64) & ~1u, bgh = (h / 48) & ~1u;
	params->write(0xa68, 0);
	params->write(0xa6c, 63 | 47 << 16);
	params->write(0xa70, (bgw - 1) | (bgh - 1) << 16);

	/* BHIST over the frame in 2x2 quads, RS, CS and IHist */
	params->write(0xa84, 0);
	params->write(0xa88, (w / 2 - 1) | (h / 2 - 1) << 16);
	const uint32_t rsh = ceilDiv(h, 1024), rsw = w / 4;
	params->write(0xa8c, 0);
	params->write(0xa90, 3 | (h / rsh - 1) << 16);
	params->write(0xa94, (rsw - 1) | (rsh - 1) << 16);
	const uint32_t csw = ceilDiv(w, 1280);
	params->write(0xa98, 0);
	params->write(0xa9c, w / csw - 1);
	params->write(0xaa0, (csw - 1) | (h - 1) << 16);
	const uint32_t ihw = (w / 2) & ~15u, ihh = (h / 2) & ~15u;
	params->write(0xaa4, 0);
	params->write(0xaa8, (ihw - 1) | (ihh - 1) << 16);

	/* Statistics shift fields of STATS_CFG */
	const uint32_t rsShift = std::max<int>(0, static_cast<int>(log2Ceil(rsw)) - 4);
	const uint32_t csShift = std::max<int>(0, static_cast<int>(log2Ceil(h)) - 4);
	const uint32_t ihShift = std::max<int>(0, static_cast<int>(log2Ceil(ihw * ihh)) - 18);
	params->mask(0x9b8, 0xfu << 9 | 0xfu << 14 | 0xfu << 26,
		     rsShift << 9 | csShift << 14 | ihShift << 26);
}

/*
 * The same for the VFE 4.4. The blocks that are not in use there, the other
 * statistics, keep the size of the mode the records are of.
 */
void Base::writeGeometryVfe44(const Size &size, Vfe46Params *params) const
{
	const uint32_t w = size.width;
	const uint32_t h = size.height;

	const RolloffGrid g(w, h);
	const uint32_t dx = (1u << 20) / g.sw, dy = (1u << 13) / g.sh;
	const uint32_t px = g.offx % g.sw, py = g.offy % g.sh;
	const uint32_t rolloff[] = {
		(g.bw - 1) | (g.bh - 1) << 9,
		(dx & 0x1ffff) | (dy & 0x3ff) << 20 | g.interp << 30,
		(g.sw - 1) | (g.sh - 1) << 9,
		0, 0, 0,
		(g.offx / g.bw & 0x3f) | (g.offy / g.bh & 0x3f) << 6 | px << 12 | py << 21,
		(py * dy & 0x1fff) | (g.offx / g.sw & 7) << 16 | (g.offy / g.sh & 7) << 24,
	};
	params->write(0x404, rolloff);

	/* LTM: 320x240 downscaler and its 12x9 grid */
	const uint32_t cellw = ceilDiv(w, 12), cellh = ceilDiv(h, 9);
	const uint32_t dw = (1u << 15) / cellw, dh = (1u << 15) / cellh;
	const uint32_t ltm[] = {
		w | 320 << 16, scalerPhaseVfe44(w / 320.0), 0,
		h | 240 << 16, scalerPhaseVfe44(h / 240.0), 0,
		1u << 12, 0,
		dw | dw << 16, dh | dh << 16, cellw, cellh | cellh << 16,
	};
	const uint32_t ltmInput[] = { w, h };
	params->write(0x980, ltm);
	params->write(0xab0, ltmInput);

	/* BG 64x48 */
	const uint32_t bgw = std::min(w / 64, 512u) & ~1u, bgh = std::min(h / 48, 256u) & ~1u;
	const uint32_t bg[] = {
		0, (bgw - 1) | (bgh - 1) << 10 | 63u << 18 | 47u << 25,
	};
	params->write(0x898, bg);

	/* BF 3x3 in the centre (AF reprograms it) */
	const uint32_t bfw = std::min(w / 15, 512u) & ~1u, bfh = std::min(h * 4 / 45, 512u) & ~1u;
	const uint32_t bf[] = {
		((w / 2 - 3 * bfw / 2) & ~1u) | ((h / 2 - 3 * bfh / 2) & ~1u) << 16,
		(bfw - 1) | (bfh - 1) << 12 | 2u << 21 | 2u << 28,
	};
	params->write(0x8a4, bf);

	/* BHIST over the frame in 2x2 quads */
	const uint32_t bhist[] = { 0, (w / 2 - 1) | (h / 2 - 1) << 12 };
	params->write(0x8bc, bhist);
}

REGISTER_IPA_ALGORITHM(Base, "Base")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
