/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 gain-dependent noise filtering
 */

#include "denoise.h"

#include <algorithm>
#include <string.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <linux/qcom-camss-vfe46.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssDenoise)

/*
 * Adaptive Bayer filter: configuration word at 0x524, bit 2 selects the
 * table bank the filter reads. Its four tables are DMI RAMs 0x15/0x17/0x19/
 * 0x1b for bank 0 and the next RAM up for bank 1. Region files hold the
 * bank 0 form.
 */
static constexpr uint32_t kAbfCfg = 0x524;
static constexpr uint32_t kAbfBankBit = 1u << 2;
static constexpr uint32_t kAbfRamFirst = 0x15;
static constexpr uint32_t kAbfRamLast = 0x1c;

/* Fraction of a region's lower gain the gain must drop below to leave it */
static constexpr double kHysteresis = 0.9;

/*
 * Tuning data:
 *
 * regions:
 *   - gain: [ 1.0, 4.0 ]       # sensor gain range the region covers
 *     records: ov5648-dn-0.bin
 */
int Denoise::loadRecords(const std::string &path, Region &region)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		LOG(CamssDenoise, Error) << "Failed to open " << path;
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
		region.records.push_back(std::move(r));
	}

	return 0;
}

int Denoise::init(IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &regions = tuningData["regions"];
	if (!regions.isList()) {
		LOG(CamssDenoise, Error) << "No regions";
		return -EINVAL;
	}

	for (const ValueNode &r : regions.asList()) {
		Region region;

		std::vector<double> gain =
			r["gain"].get<std::vector<double>>().value_or(std::vector<double>{});
		std::optional<std::string> file = r["records"].get<std::string>();
		if (gain.size() != 2 || gain[0] > gain[1] || !file) {
			LOG(CamssDenoise, Error) << "Invalid region";
			return -EINVAL;
		}
		region.gainStart = gain[0];
		region.gainEnd = gain[1];

		int ret = loadRecords(context.tuningDir + "/" + *file, region);
		if (ret) {
			LOG(CamssDenoise, Error)
				<< "Invalid records file " << *file << ": " << ret;
			return ret;
		}

		if (!regions_.empty() && region.gainStart < regions_.back().gainStart) {
			LOG(CamssDenoise, Error) << "Regions must rise in gain";
			return -EINVAL;
		}
		regions_.push_back(std::move(region));
	}

	if (regions_.empty())
		return -EINVAL;

	return 0;
}

int Denoise::configure([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	current_ = 0;
	bank_ = 0;
	enabled_ = true;
	return 0;
}

void Denoise::queueRequest([[maybe_unused]] IPAContext &context,
			   [[maybe_unused]] const uint32_t frame,
			   [[maybe_unused]] IPAFrameContext &frameContext,
			   const ControlList &controls)
{
	const auto &mode = controls.get(controls::draft::NoiseReductionMode);
	if (mode)
		enabled_ = *mode != controls::draft::NoiseReductionModeOff;
}

unsigned int Denoise::selectRegion(double gain) const
{
	unsigned int idx = current_;

	/* Up: the last region whose start the gain has reached */
	while (idx + 1 < regions_.size() && gain >= regions_[idx + 1].gainStart)
		idx++;

	/* Down: only once well below the start of the region in use */
	while (idx > 0 && gain < regions_[idx].gainStart * kHysteresis)
		idx--;

	return idx;
}

void Denoise::apply(const Region &region, unsigned int bank,
		    Vfe46Params *params) const
{
	for (const Record &r : region.records) {
		switch (r.type) {
		case CAMSS_VFE46_REC_WRITE: {
			std::vector<uint32_t> data = r.data;
			if (r.offset <= kAbfCfg && kAbfCfg < r.offset + 4 * data.size()) {
				uint32_t &cfg = data[(kAbfCfg - r.offset) / 4];
				cfg = (cfg & ~kAbfBankBit) | (bank ? kAbfBankBit : 0);
			}
			params->write(r.offset, data);
			break;
		}
		case CAMSS_VFE46_REC_MASK:
			if (r.data.size() == 2)
				params->mask(r.offset, r.data[0], r.data[1]);
			break;
		case CAMSS_VFE46_REC_DMI32:
		case CAMSS_VFE46_REC_DMI64: {
			uint32_t ram = r.offset & 0xff;
			if (ram >= kAbfRamFirst && ram <= kAbfRamLast)
				ram = (ram | 1u) + bank;
			if (r.type == CAMSS_VFE46_REC_DMI32)
				params->dmi32(ram, r.data);
			else
				params->dmi64(ram, r.data);
			break;
		}
		}
	}
}

void Denoise::prepare(IPAContext &context,
		      const uint32_t frame, IPAFrameContext &frameContext,
		      Vfe46Params *params)
{
	/*
	 * The gain the sensor is being given: the newest automatic result, as
	 * sent with the controls, or the manual value of this frame.
	 */
	double gain = frameContext.agc.autoGainEnabled
		    ? context.activeState.agc.automatic.gain
		    : frameContext.agc.gain;

	/* The digital gain raises the noise as much: Awb has set it by now */
	gain *= std::max(1.0, frameContext.digitalGain);

	unsigned int idx = enabled_ ? selectRegion(gain) : 0;

	/*
	 * The first frame of every start rewrites the state Base left in bank
	 * 0. Later changes go to the other bank and switch to it.
	 */
	if (frame == 0) {
		current_ = idx;
		bank_ = 0;
		apply(regions_[current_], bank_, params);
		return;
	}

	if (idx == current_)
		return;

	current_ = idx;
	bank_ ^= 1;
	apply(regions_[current_], bank_, params);
}

REGISTER_IPA_ALGORITHM(Denoise, "Denoise")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
