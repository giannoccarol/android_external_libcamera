/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * What differs between the image processors of the VFE 4.6 and 4.4
 */

#pragma once

#include <stdint.h>

namespace libcamera {

namespace ipa::camss {

/* The versions, as the pipeline handler names them */
static constexpr uint32_t kVfe44 = 0x44;
static constexpr uint32_t kVfe46 = 0x46;

/*
 * The VFE 4.6 of the MSM8994 and the VFE 4.4 of the MSM8992 have the same
 * blocks, with the registers and the memories (DMI RAMs) at other places. The
 * words are the same as well, but for what has its size here and for the
 * geometry of the frame (Base::writeGeometry()).
 */
struct IspHw {
	uint32_t version;

	/* Lens shading: configuration, RAMs of each bank */
	uint32_t rolloff;
	uint32_t rolloffRamRed[2];
	uint32_t rolloffRamBlue[2];

	/* White balance: gains and reciprocals of the demosaic, gains */
	uint32_t demosaicWb;
	uint32_t wbGain;

	uint32_t ccm;

	/* Tone curve: banks, first of the RAMs, steps and bits of the table */
	uint32_t tone;
	uint32_t toneRam;
	unsigned int toneSteps;
	unsigned int toneBits;

	/*
	 * Adaptive Bayer filter: configuration, its bank bit, first of the
	 * RAMs. Each of the four tables has two in a row, one for each bank.
	 */
	uint32_t abf;
	uint32_t abfBank;
	uint32_t abfRam;

	/* Focus statistics: regions, regions on a side of the grid and their largest size */
	uint32_t bf;
	unsigned int bfGrid;
	unsigned int bfMaxWidth;
	unsigned int bfMaxHeight;
};

inline constexpr IspHw kIspHw[] = {
	{
		.version = kVfe46,
		.rolloff = 0x5a0,
		.rolloffRamRed = { 0x1d, 0x21 },
		.rolloffRamBlue = { 0x1e, 0x22 },
		.demosaicWb = 0x5e0,
		.wbGain = 0x63c,
		.ccm = 0x69c,
		.tone = 0x6d0,
		.toneRam = 0x2f,
		.toneSteps = 512,
		.toneBits = 14,
		.abf = 0x524,
		.abfBank = 1u << 2,
		.abfRam = 0x15,
		.bf = 0x9e8,
		/* The largest region the hardware was seen to handle is 834x624 */
		.bfGrid = 4,
		.bfMaxWidth = 832,
		.bfMaxHeight = 624,
	},
	{
		.version = kVfe44,
		.rolloff = 0x400,
		.rolloffRamRed = { 0x03, 0x16 },
		.rolloffRamBlue = { 0x04, 0x17 },
		.demosaicWb = 0x518,
		.wbGain = 0x58c,
		.ccm = 0x5d0,
		.tone = 0x638,
		.toneRam = 0x09,
		.toneSteps = 256,
		.toneBits = 12,
		.abf = 0xa34,
		.abfBank = 1u << 3,
		.abfRam = 0x32,
		.bf = 0x8a4,
		/* Nine bits for the sides of a region */
		.bfGrid = 8,
		.bfMaxWidth = 512,
		.bfMaxHeight = 512,
	},
};

inline const IspHw *ispHw(uint32_t version)
{
	for (const IspHw &hw : kIspHw) {
		if (hw.version == version)
			return &hw;
	}

	return nullptr;
}

} /* namespace ipa::camss */

} /* namespace libcamera */
