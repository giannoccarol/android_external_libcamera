/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CPP firmware 1.8 frame messages
 *
 * The geometry follows the stock firmware 1.8 message builder for the case
 * of NV12 in and out at 1:1, re-derived from its behaviour and the open
 * firmware 1.4 code: the frame is split into vertical stripes that fit the
 * 512 pixel line buffer, each fetched with the 22 pixel overlap the denoise
 * filter needs (and 4 more on luma for the sharpening crop, which the
 * firmware applies even with sharpening off), and cropped back on output.
 */

#include "cpp_message.h"

#include <algorithm>

namespace libcamera {

namespace camss {

namespace {

constexpr uint32_t kMsgStart = 0x3e646d63;
constexpr uint32_t kMsgTrailer = 0xabcdefaa;
constexpr uint32_t kMsgIdFrame = 6;
constexpr unsigned int kStripeBase = 493;
constexpr unsigned int kStripeSize = 48;
constexpr unsigned int kPlaneBase = 478;
constexpr unsigned int kDenoiseBase = 331;
constexpr unsigned int kDenoiseWords = 21;
constexpr unsigned int kSharpenTables = 11;
constexpr unsigned int kSharpenBase = 394;

constexpr uint32_t kPhaseOne = 1u << 21;
constexpr int kLineBuffer = 512;
constexpr int kRotBuffer = 0x4000;
constexpr int kRotBlockHeight = 2;

constexpr int kBfPad = 22;
constexpr int kAsfPadLuma = 4;

constexpr uint32_t kPlaneCbCr = 0;

int ceilDiv(int a, int b)
{
	return (a + b - 1) / b;
}

uint32_t pair(int lo, int hi)
{
	return (static_cast<uint32_t>(lo) & 0xffff) |
	       ((static_cast<uint32_t>(hi) & 0xffff) << 16);
}

struct Window {
	int first;
	int last;
};

struct Axis {
	int start;
	int end;
	Window pre;
	Window tmp;
	Window sd;
	Window shp;
	Window st;
	int scaleOut;
};

class Plane
{
public:
	Plane(bool luma, int width, int height, int stride, int lumaLines);

	unsigned int numStripes() const { return widthMcus_ * heightMcus_; }
	void stripe(int i, int j, uint32_t *m) const;
	void cfgWords(bool denoise, bool sharpen, uint32_t *w) const;

	int widthMcus_;
	int heightMcus_;

private:
	Axis axis(int i, int n, int X, int w) const;

	bool luma_;
	int bpp_;
	int srcW_, srcH_;
	int stride_;
	int maxDstStripeH_;
	int srcAddr_, dstAddr_, tmpAddr_;

	int bfPad_, asfPad_, statePad_;
	int post_, pre_;

	int dstBlockWidth_, dstBlockHeight_;
	std::vector<int> blockWidth_, blockHeight_;

	bool bfCrop_, asfCrop_, stateCrop_;
};

Plane::Plane(bool luma, int width, int height, int stride, int lumaLines)
	: luma_(luma), bpp_(luma ? 1 : 2), stride_(stride)
{
	/* A chroma pixel is one CbCr pair; the byte stride stays */
	srcW_ = luma ? width : width / 2;
	srcH_ = luma ? height : height / 2;

	const int scanline = (height + 1) & ~1;
	if (luma) {
		maxDstStripeH_ = scanline;
		srcAddr_ = dstAddr_ = tmpAddr_ = 0;
	} else {
		maxDstStripeH_ = ((scanline >> 1) + 1) & ~1;
		srcAddr_ = dstAddr_ = stride * lumaLines;
		tmpAddr_ = stride * height;
	}

	bfPad_ = kBfPad;
	asfPad_ = luma ? kAsfPadLuma : 0;
	statePad_ = bfPad_;
	post_ = asfPad_;
	pre_ = bfPad_;

	/* Stripe width budget: the line buffer less the fetch overlaps */
	const int avail = kLineBuffer - 2 * pre_;
	int bw = std::min(kLineBuffer - 2 * post_, avail - 2 * post_);
	bw = std::min(bw, kRotBuffer / kRotBlockHeight);
	int mcus = ceilDiv(srcW_, bw);
	if (luma && (mcus & 1))
		mcus++;
	dstBlockWidth_ = ceilDiv(srcW_, mcus);
	widthMcus_ = ceilDiv(srcW_, dstBlockWidth_);
	blockWidth_.assign(widthMcus_, dstBlockWidth_);
	blockWidth_.back() = srcW_ - dstBlockWidth_ * (widthMcus_ - 1);

	const int aligned = ceilDiv(srcH_, kRotBlockHeight) * kRotBlockHeight;
	dstBlockHeight_ = aligned > maxDstStripeH_
			? (maxDstStripeH_ / kRotBlockHeight) * kRotBlockHeight
			: aligned;
	heightMcus_ = ceilDiv(aligned, dstBlockHeight_);
	blockHeight_.assign(heightMcus_, dstBlockHeight_);
	blockHeight_.back() = aligned - dstBlockHeight_ * (heightMcus_ - 1);

	/* A single stripe needs no overlap: all crop paddings drop */
	const bool one = widthMcus_ == 1 && heightMcus_ == 1;
	if (one)
		bfPad_ = asfPad_ = statePad_ = 0;
	bfCrop_ = bfPad_ != 0 && !one;
	asfCrop_ = asfPad_ != 0 && !one;
	stateCrop_ = true;
}

Axis Plane::axis(int i, int n, int X, int w) const
{
	const bool last = i == n - 1;
	Axis a;

	a.start = i == 0 ? X : X - post_ - pre_;
	a.end = last ? X + w - 1 : X + w - 1 + pre_ + post_;

	int preFirst = 0, tmpFirst = 0, sdFirst = 0, shpFirst = 0, stFirst = 0;
	if (i != 0) {
		sdFirst = bfPad_;
		shpFirst = asfPad_;
		stFirst = statePad_;
	}

	const int span = a.end - a.start;
	a.pre = { preFirst, span };
	if (last) {
		a.tmp = { tmpFirst, span - preFirst };
		a.sd = { sdFirst, a.tmp.last - tmpFirst };
	} else {
		a.tmp = { tmpFirst, span - preFirst };
		a.sd = { sdFirst, a.tmp.last - tmpFirst - bfPad_ };
	}
	a.shp = { shpFirst, shpFirst + w - 1 };
	a.st = { stFirst, a.sd.last };
	a.scaleOut = w + (i != 0 ? post_ : 0) + (!last ? post_ : 0);

	return a;
}

void Plane::stripe(int i, int j, uint32_t *m) const
{
	const int X = dstBlockWidth_ * i;
	const int Y = dstBlockHeight_ * j;
	const int w = blockWidth_[i];
	const int h = blockHeight_[j];
	Axis ax = axis(i, widthMcus_, X, w);
	Axis ay = axis(j, heightMcus_, Y, h);

	int sx = ax.start, ex = ax.end, sy = ay.start, ey = ay.end;

	/* Temporal reference window: computed by the firmware even unused */
	const int t = ax.tmp.first + sx;
	int tdx0 = ax.st.first + t;
	int tdx1 = t + ax.st.last;
	if (tdx0 < 0) {
		ax.st.first = -t;
		tdx0 = 0;
	}
	const int ty = sy + ay.tmp.first;
	int tdy0 = ay.st.first + ty;
	int tdy1 = ty + ay.st.last;
	if (tdx1 >= srcW_) {
		ax.st.last = srcW_ + ax.st.last - 1 - tdx1;
		tdx1 = srcW_ - 1;
	}
	if (tdy0 < 0) {
		ay.st.first = -ty;
		tdy0 = 0;
	}
	if (tdy1 >= srcH_) {
		ay.st.last = srcH_ + ay.st.last - 1 - tdy1;
		tdy1 = srcH_ - 1;
	}

	/* Clip the fetch to the image; the rest is fetch engine padding */
	const int padL = sx < 0 ? -sx : 0;
	sx = std::max(sx, 0);
	const int padT = sy < 0 ? -sy : 0;
	sy = std::max(sy, 0);
	const int padR = ex >= srcW_ ? ex + 1 - srcW_ : 0;
	ex = std::min(ex, srcW_ - 1);
	const int padB = ey >= srcH_ ? ey + 1 - srcH_ : 0;
	ey = std::min(ey, srcH_ - 1);

	const int rd = srcAddr_ + stride_ * sy + sx * bpp_;
	const int wr = dstAddr_ + stride_ * Y + X * bpp_;
	const int trd = tmpAddr_ + stride_ * sy + sx * bpp_;
	const int twr = tmpAddr_ + stride_ * tdy0 + tdx0 * bpp_;

	const int feW = ex - sx + 1, feH = ey - sy + 1;
	const int feBw = feW + padL + padR, feBh = feH + padT + padB;

	const int rotBw = ax.shp.last - ax.shp.first + 1;
	const int rotBh = kRotBlockHeight;
	const int rotSize = rotBw * rotBh;
	const int blocks = ceilDiv(ay.shp.last - ay.shp.first + 1, rotBh);
	const int weW = rotBw * bpp_;
	const int weH = rotBh * blocks;
	const int tweW = (ax.st.last - ax.st.first) * bpp_ + bpp_;
	const int tweH = ay.st.last - ay.st.first + 1;

	std::fill(m, m + kStripeSize, 0);
	/* rotator */
	m[0] = rotSize - 1;
	m[1] = pair(rotBw - 1, rotBh - 1);
	m[2] = 1;
	m[4] = 1;
	m[7] = rotSize + 1;
	/* fetch engine */
	m[8] = rd;
	m[9] = pair(feW - 1, feH - 1);
	m[10] = stride_;
	m[11] = pair(feBw - 1, feBh - 1);
	m[12] = pair(padL, padR);
	m[13] = pair(padT, padB);
	/* temporal reference fetch, as the firmware expects it filled */
	m[14] = trd;
	m[15] = pair(feW - 1, feH - 1);
	m[16] = stride_;
	m[17] = pair(feW - 1, feH - 1);
	/* write engine */
	m[20] = m[21] = m[22] = m[23] = wr;
	m[24] = pair(weW, weH);
	m[25] = stride_;
	m[26] = pair(blocks - 1, 0);
	m[27] = weW;
	m[28] = rotBh;
	/* temporal reference write */
	m[30] = twr;
	m[31] = pair(tweW, tweH);
	m[32] = pair(blocks - 1, 0);
	m[33] = tweW;
	m[34] = rotBh;
	/* crop engines and scaler output */
	m[36] = pair(ax.pre.first, ax.pre.last);
	m[37] = pair(ay.pre.first, ay.pre.last);
	m[38] = pair(ax.tmp.first, ax.tmp.last);
	m[39] = pair(ay.tmp.first, ay.tmp.last);
	m[40] = pair(ax.sd.first, ax.sd.last);
	m[41] = pair(ay.sd.first, ay.sd.last);
	m[42] = pair(ax.scaleOut - 1, ay.scaleOut - 1);
	m[44] = pair(ax.st.first, ax.st.last);
	m[45] = pair(ay.st.first, ay.st.last);
	m[46] = pair(ax.shp.first, ax.shp.last);
	m[47] = pair(ay.shp.first, ay.shp.last);
}

void Plane::cfgWords(bool denoise, bool sharpen, uint32_t *w) const
{
	w[0] = 0x20 | (denoise ? 1 : 0) | (bfCrop_ ? 1u << 1 : 0) |
	       (sharpen && luma_ ? 1u << 3 : 0) | (asfCrop_ ? 1u << 4 : 0) |
	       (stateCrop_ ? 1u << 10 : 0);
	w[1] = 1u << 12 | 1u << 8 | 1u << 3 | 1u << 2;
	w[2] = kPhaseOne;
	w[3] = 0;
	w[4] = kPhaseOne;
}

} /* namespace */

std::vector<uint32_t> cppFrameMessage(unsigned int width, unsigned int height,
				      unsigned int stride, unsigned int lumaLines,
				      const CppDenoiseWords *denoise,
				      const CppSharpenWords *sharpen)
{
	if (!width || !height || (width | height) & 1 || stride < width ||
	    lumaLines < height)
		return {};

	Plane planes[2] = {
		Plane(true, width, height, stride, lumaLines),
		Plane(false, width, height, stride, lumaLines),
	};

	const unsigned int n = planes[0].numStripes() + planes[1].numStripes();
	std::vector<uint32_t> msg(kStripeBase + kStripeSize * n + 1, 0);

	msg[0] = kMsgStart;
	msg[1] = msg.size() - 3;
	msg[2] = kMsgIdFrame;
	/* NV12 both ways, no rotation, not batched */
	msg[5] = kPlaneCbCr << 24 | kPlaneCbCr << 16 | 1u << 1;
	msg[9] = planes[1].numStripes() << 10 | planes[0].numStripes();

	for (unsigned int p = 0; p < 3; p++) {
		uint32_t *d = &msg[kDenoiseBase + p * kDenoiseWords];
		if (denoise)
			std::copy_n(denoise->begin() + p * kDenoiseWords,
				    kDenoiseWords, d);
		else
			d[20] = 0xffu << 16;
	}

	/* Bit 31 is set with the sharpening off too */
	msg[kSharpenBase] = 0x80000000;
	if (sharpen) {
		std::copy(sharpen->tables.begin(), sharpen->tables.end(), &msg[kSharpenTables]);
		std::copy(sharpen->settings.begin(), sharpen->settings.end(), &msg[kSharpenBase]);
	}

	for (unsigned int p = 0; p < 2; p++)
		planes[p].cfgWords(denoise != nullptr, sharpen != nullptr,
				   &msg[kPlaneBase + 5 * p]);

	unsigned int k = kStripeBase;
	for (const Plane &plane : planes) {
		for (int j = 0; j < plane.heightMcus_; j++) {
			for (int i = 0; i < plane.widthMcus_; i++) {
				plane.stripe(i, j, &msg[k]);
				k += kStripeSize;
			}
		}
	}

	msg.back() = kMsgTrailer;
	return msg;
}

} /* namespace camss */

} /* namespace libcamera */
