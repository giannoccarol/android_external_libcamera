/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 lens shading correction
 *
 * The infrared cut filter makes the red falloff towards the corners depend on
 * the light, by some 20 % between a light bulb and a fluorescent lamp. The
 * mesh follows the colour temperature found by the white balance, interpolated
 * between the calibrated illuminants.
 */

#include "lsc.h"

#include <algorithm>
#include <cmath>
#include <string.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssLsc)

/*
 * Rolloff block: the first word holds the size of the mesh, 12 by 16 cells,
 * and the bank of the tables the block reads. A bank is two RAMs of 221
 * words, Gr and R then Gb and B, 13 bits each at Q10, the green one high.
 */
static constexpr uint32_t kRolloffCfg = 0x5a0;
static constexpr uint32_t kRolloffGrid = 11u << 24 | 15u << 18;
static constexpr uint32_t kRolloffBankBit = 1u << 16;
static constexpr uint32_t kRolloffRamRed[] = { 0x1d, 0x21 };
static constexpr uint32_t kRolloffRamBlue[] = { 0x1e, 0x22 };

/* Frames between two tables that only follow the colour of the light */
static constexpr uint32_t kMinInterval = 8;

/*
 * Tuning data:
 *
 * tables: vs6955.lsc
 *
 * The file, next to the tuning file, is little endian: the number of sets,
 * then for each one the colour temperature (32 bits) and the 221 gains of R,
 * Gr, Gb and B at Q10 (16 bits), row by row from the top left. The mesh spans
 * the active area of the sensor.
 */
int Lsc::init(IPAContext &context, const ValueNode &tuningData)
{
	std::string name = tuningData["tables"].get<std::string>("");
	File file(context.tuningDir + "/" + name);
	if (name.empty() || !file.open(File::OpenModeFlag::ReadOnly)) {
		LOG(CamssLsc, Error) << "Failed to open the tables '" << name << "'";
		return -EINVAL;
	}

	std::vector<uint8_t> data(file.size());
	if (file.read(data) != static_cast<ssize_t>(data.size()))
		return -EIO;

	constexpr size_t setSize = sizeof(uint32_t) + 4 * kNodes * sizeof(uint16_t);
	uint32_t count = 0;
	if (data.size() >= sizeof(count))
		memcpy(&count, data.data(), sizeof(count));
	if (!count || count > 16 || data.size() != sizeof(count) + count * setSize) {
		LOG(CamssLsc, Error) << "Invalid tables '" << name << "'";
		return -EINVAL;
	}

	const uint8_t *p = data.data() + sizeof(count);
	for (unsigned int i = 0; i < count; i++) {
		uint32_t ct;
		memcpy(&ct, p, sizeof(ct));
		p += sizeof(ct);

		Set set{ ct, {} };
		for (auto &channel : set.mesh)
			for (float &gain : channel) {
				uint16_t v;
				memcpy(&v, p, sizeof(v));
				p += sizeof(v);
				gain = v / 1024.0f;
			}

		if (!ct || (!sets_.empty() && ct <= sets_.back().ct)) {
			LOG(CamssLsc, Error) << "Tables out of order";
			return -EINVAL;
		}
		sets_.push_back(std::move(set));
	}

	context.ctrlMap[&controls::LensShadingCorrectionEnable] =
		ControlInfo(false, true, true);

	return 0;
}

int Lsc::configure([[maybe_unused]] IPAContext &context,
		   const IPACameraSensorInfo &configInfo)
{
	const Rectangle &area = configInfo.activeArea;
	const Rectangle &crop = configInfo.analogCrop;

	modeSets_ = sets_;
	lastFrame_ = 0;
	enabled_ = true;
	changed_ = false;

	/* The part of the mesh that a cropped mode reads */
	if (area.isNull() || crop.isNull() ||
	    (crop.width == area.width && crop.height == area.height))
		return 0;

	for (unsigned int s = 0; s < sets_.size(); s++) {
		for (unsigned int j = 0; j < kRows; j++) {
			for (unsigned int i = 0; i < kColumns; i++) {
				float x = (crop.x - area.x + crop.width * i / (kColumns - 1.0f)) *
					  (kColumns - 1) / area.width;
				float y = (crop.y - area.y + crop.height * j / (kRows - 1.0f)) *
					  (kRows - 1) / area.height;
				x = std::clamp(x, 0.0f, kColumns - 1.0f);
				y = std::clamp(y, 0.0f, kRows - 1.0f);

				unsigned int x0 = std::min<unsigned int>(x, kColumns - 2);
				unsigned int y0 = std::min<unsigned int>(y, kRows - 2);
				float u = x - x0, v = y - y0;

				for (unsigned int c = 0; c < 4; c++) {
					const float *m = &sets_[s].mesh[c][y0 * kColumns + x0];

					modeSets_[s].mesh[c][j * kColumns + i] =
						(m[0] * (1 - u) + m[1] * u) * (1 - v) +
						(m[kColumns] * (1 - u) + m[kColumns + 1] * u) * v;
				}
			}
		}
	}

	return 0;
}

Lsc::Mesh Lsc::meshFor(unsigned int ct) const
{
	if (ct <= modeSets_.front().ct)
		return modeSets_.front().mesh;
	if (ct >= modeSets_.back().ct)
		return modeSets_.back().mesh;

	unsigned int i = 1;
	while (modeSets_[i].ct < ct)
		i++;

	/* Even steps of reciprocal temperature are even steps of colour */
	const Set &a = modeSets_[i - 1];
	const Set &b = modeSets_[i];
	const float t = (1.0f / a.ct - 1.0f / ct) / (1.0f / a.ct - 1.0f / b.ct);

	Mesh mesh;
	for (unsigned int c = 0; c < 4; c++)
		for (unsigned int n = 0; n < kNodes; n++)
			mesh[c][n] = a.mesh[c][n] * (1 - t) + b.mesh[c][n] * t;
	return mesh;
}

void Lsc::writeMesh(const Mesh &mesh, unsigned int bank, Vfe46Params *params) const
{
	auto q10 = [](float gain) {
		return static_cast<uint32_t>(std::clamp<long>(std::lround(gain * 1024), 0, 8191));
	};
	std::array<uint32_t, kNodes> red, blue;

	for (unsigned int n = 0; n < kNodes; n++) {
		red[n] = q10(mesh[1][n]) << 13 | q10(mesh[0][n]);
		blue[n] = q10(mesh[2][n]) << 13 | q10(mesh[3][n]);
	}

	params->dmi32(kRolloffRamRed[bank], red);
	params->dmi32(kRolloffRamBlue[bank], blue);
}

void Lsc::queueRequest([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	const auto &enable = controls.get(controls::LensShadingCorrectionEnable);
	if (!enable || *enable == enabled_)
		return;

	enabled_ = *enable;
	changed_ = true;
}

void Lsc::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, Vfe46Params *params)
{
	auto &state = context.activeState.lsc;
	const unsigned int ct = frameContext.awb.colourTemperature;

	if (!ct || modeSets_.empty())
		return;

	if (frame == 0 || !state.valid) {
		/* The block may not be running yet: fill the bank it starts with */
		state.bank = 0;
	} else {
		/* A step nobody sees: 10 mired move the corners by about 1 % */
		if (!changed_ && (std::abs(1e6 / ct - 1e6 / state.ct) < 10.0 ||
				  frame - lastFrame_ < kMinInterval))
			return;

		/* The other bank, then switch at the next frame */
		state.bank ^= 1;
	}

	Mesh mesh = meshFor(ct);
	if (!enabled_)
		for (auto &channel : mesh)
			std::fill(channel.begin(), channel.end(), 1.0f);
	writeMesh(mesh, state.bank, params);
	changed_ = false;

	map_.resize(4 * kNodes);
	for (unsigned int n = 0; n < kNodes; n++)
		for (unsigned int c = 0; c < 4; c++)
			map_[4 * n + c] = std::max(mesh[c][n], 1.0f);

	params->write(kRolloffCfg, kRolloffGrid | (state.bank ? kRolloffBankBit : 0));

	state.ct = ct;
	state.valid = true;
	lastFrame_ = frame;
}

void Lsc::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  [[maybe_unused]] const Vfe46Stats *stats,
		  ControlList &metadata)
{
	if (!map_.empty())
		metadata.set(controls::draft::LensShadingMap,
			     std::span<const float>(map_));
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
