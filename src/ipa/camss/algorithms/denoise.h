/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 gain-dependent noise filtering
 */

#pragma once

#include <stdint.h>

#include <string>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/*
 * Selects the adaptive Bayer filter and chroma suppression state for the
 * sensor gain, from regions taken from the stock tuning, and programs it
 * when the region changes. The filter tables are double buffered: a new set
 * goes to the bank the hardware is not reading, then the bank is switched.
 */
class Denoise : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Vfe46Params *params) override;

private:
	struct Record {
		uint32_t type;
		uint32_t offset;
		std::vector<uint32_t> data;
	};

	struct Region {
		double gainStart;
		double gainEnd;
		std::vector<Record> records;
	};

	int loadRecords(const std::string &path, Region &region);
	unsigned int selectRegion(double gain) const;
	void apply(const IspHw &hw, const Region &region, unsigned int bank,
		   Vfe46Params *params) const;

	std::vector<Region> regions_;
	unsigned int current_ = 0;
	/* Applications can ask for as little filtering as there is */
	bool enabled_ = true;
	unsigned int bank_ = 0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
