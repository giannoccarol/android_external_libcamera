/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 lens shading correction
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Lsc : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Vfe46Params *params) override;

private:
	static constexpr unsigned int kColumns = 17;
	static constexpr unsigned int kRows = 13;
	static constexpr unsigned int kNodes = kColumns * kRows;

	/* Gains at the mesh nodes, for R, Gr, Gb and B */
	using Mesh = std::array<std::array<float, kNodes>, 4>;

	struct Set {
		unsigned int ct;
		Mesh mesh;
	};

	Mesh meshFor(unsigned int ct) const;
	void writeMesh(const Mesh &mesh, unsigned int bank, Vfe46Params *params) const;

	/* As calibrated, over the whole picture, and over the current mode */
	std::vector<Set> sets_;
	std::vector<Set> modeSets_;
	uint32_t lastFrame_ = 0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
