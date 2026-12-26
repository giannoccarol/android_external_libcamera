/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 and 4.4 static block state
 */

#pragma once

#include <stdint.h>

#include <string>
#include <vector>

#include <libcamera/geometry.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

/*
 * Programs the processing blocks that do not follow the scene (demux,
 * pedestal, defect correction, demosaic interpolation, chroma processing,
 * statistics regions, ...) for the sensor mode in use, before streaming
 * starts. The scene-dependent blocks are owned by the other algorithms,
 * which run after this one and override what they own.
 */
class Base : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Vfe46Params *params) override;

private:
	struct Record {
		uint32_t type;
		uint32_t offset;
		std::vector<uint32_t> data;
	};

	struct Mode {
		Size size;
		unsigned int bgHNum;
		unsigned int bgVNum;
		std::vector<Record> records;
	};

	int loadRecords(const std::string &path, Mode &mode);
	void writeGeometry(const Size &size, Vfe46Params *params) const;
	void writeGeometryVfe44(const Size &size, Vfe46Params *params) const;

	std::vector<Mode> modes_;
	const Mode *mode_ = nullptr;
	/* Frame size the geometry blocks are rebuilt for, when mode_ is another size */
	Size geometry_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
