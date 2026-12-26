/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Noise reduction and sharpening of the Qualcomm CPP, from a tuning file
 *
 * The noise reduction works on four scales of the picture. Each is averaged
 * with the pixels around, [1 2 1] / 4 both ways and twice as far apart from a
 * scale to the next, where a pixel counts for less the more it differs. What
 * that leaves out is a detail: all of it goes, or a part, up to a threshold.
 * The file gives the noise of the details at each gain and what to do in
 * proportion to it. The sharpening is a filter of 9x9 pixels, which here changes
 * only in strength: its kernels and tables are the ones of the camera drivers.
 */

#include "cpp_tuning.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <tuple>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include "libcamera/internal/value_node.h"
#include "libcamera/internal/yaml_parser.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(CamssCpp)

namespace camss {

namespace {

/* The coefficients of the edge detectors and of the high pass filters */
constexpr std::array<int16_t, 25> kSobelHorizontal = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 42, 104, 139, 0, 14, 83, 208, 277, 0, 0, 0, 0, 0,
};
constexpr std::array<int16_t, 25> kSobelDiagonal = {
	0, 0, -1, -2, -1, 0, 0, 0, 0, 0, -8, -30, -38, -15, 0, 0, 0, -79, -165, -125, -33, 0,
	-221, -280, 0,
};
constexpr std::array<int16_t, 25> kHighPassHorizontal = {
	0, -1, -3, -3, -4, -1, -5, -10, -13, -14, -3, -10, -19, -24, -27, 1, 5, 10, 13, 14, 6,
	23, 43, 56, 58,
};
constexpr std::array<int16_t, 25> kHighPassDiagonal = {
	0, -1, -3, -3, -4, -3, -3, -1, 0, -1, -2, -9, -14, -13, -10, -5, 13, 16, -11, -24, -19,
	58, 44, -8, 88,
};
/* The high pass for textures: of the full size, and of a reduced picture */
constexpr std::array<int16_t, 15> kHighPassSymmetric = {
	0, -1, -2, -2, -2, -12, -22, -28, -30, -40, -52, -56, -57, 55, 1424,
};
constexpr std::array<int16_t, 15> kHighPassSymmetricReduced = {
	0, -2, -3, -4, -4, -15, -20, -22, -23, -26, -29, -30, -4, 104, 632,
};
constexpr double kReducedScale = 0.7;
constexpr std::array<int16_t, 15> kLowPass = {
	0, 0, 0, 0, 0, 4, 8, 12, 16, 16, 24, 32, 36, 48, 64,
};
constexpr std::array<int16_t, 6> kActivityBandPass = { -2, -8, -12, 0, 16, 56 };
constexpr std::array<int16_t, 6> kActivityLowPass = { 1, 4, 6, 16, 24, 36 };

/*
 * What to take from the sharpening by luminance, of 255: in the shadows, where
 * the noise is, and in the highlights, where the edges get white borders.
 */
constexpr std::array<uint8_t, 256> kLumaWeight = {
	204, 204, 204, 204, 203, 202, 199, 196, 190, 183, 172, 160, 144, 126, 107, 88,
	68, 51, 35, 23, 14, 8, 4, 2, 1, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4,
	4, 4, 5, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11,
	12, 12, 13, 14, 14, 15, 16, 17, 18, 19, 19, 20, 21, 22, 23, 24,
	25, 27, 28, 29, 30, 31, 32, 34, 35, 36, 38, 39, 40, 42, 43, 45,
	46, 48, 49, 51, 52, 54, 55, 57, 59, 60, 62, 64, 65, 67, 69, 70,
	72, 74, 76, 77, 79, 81, 82, 84, 86, 88, 89, 91, 92, 94, 96, 97,
	99, 100, 102, 103, 105, 106, 107, 109, 110, 111, 112, 114, 115, 116, 117, 118,
	119, 120, 120, 121, 122, 122, 123, 124, 124, 124, 125, 125, 125, 125, 125, 126,
};

constexpr unsigned int kGainSteps = 64;

/*
 * A pixel which differs by d levels of 255 counts for exp(-(d w / 11050)^2 / 2),
 * where w is the word of the scale, and thresholds are in sixteenths of a level:
 * both as measured on the hardware, with single pixels on a plain picture.
 */
constexpr double kReachUnit = 11050;
constexpr double kThresholdUnit = 16;

template<typename T>
double curveAt(const T &points, double x)
{
	if (points.empty())
		return 0;
	if (x <= points.front().first)
		return points.front().second;
	for (size_t i = 1; i < points.size(); i++) {
		if (x > points[i].first)
			continue;
		const auto &[x0, y0] = points[i - 1];
		const auto &[x1, y1] = points[i];
		return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
	}
	return points.back().second;
}

/* The two entries around a gain, and the share of the second one */
template<typename T>
std::tuple<const T &, const T &, double> around(const std::vector<T> &entries, double gain)
{
	size_t i = 0;
	while (i + 1 < entries.size() && entries[i + 1].gain < gain)
		i++;
	const T &a = entries[i];
	const T &b = entries[std::min(i + 1, entries.size() - 1)];
	const double span = b.gain - a.gain;
	return { a, b, span > 0 ? std::clamp((gain - a.gain) / span, 0.0, 1.0) : 0.0 };
}

/*
 * The noise of a scale in a picture that was reduced before: what was in a
 * coarser scale of the whole one, or past the last, going on as it did there.
 */
double noiseAt(const std::array<double, 4> &sigma, double scale)
{
	const size_t i = std::min<size_t>(scale, sigma.size() - 2);

	return sigma[i] * std::pow(sigma[i + 1] / sigma[i], scale - i);
}

uint32_t fixed(double value, uint32_t max)
{
	return static_cast<uint32_t>(std::clamp(value + 0.5, 0.0, static_cast<double>(max)));
}

/* 64 steps into a table of 256 bytes, in words */
void table(uint32_t *words, const std::array<double, kGainSteps> &steps, double unit, bool inverse)
{
	for (unsigned int i = 0; i < 256; i++) {
		const double a = steps[i / 4];
		const double b = steps[std::min(i / 4 + 1, kGainSteps - 1)];
		uint32_t value = fixed((a + (b - a) * (i % 4) / 4) * unit, 255);
		if (inverse)
			value = 255 - value;
		words[i / 4] |= value << (8 * (i % 4));
	}
}

template<size_t N>
void kernel(uint32_t *words, const std::array<int16_t, N> &coefficients, uint32_t mask)
{
	for (size_t i = 0; i < N; i++)
		words[i / 2] |= (coefficients[i] & mask) << (16 * (i % 2));
}

} /* namespace */

int CppTuning::load(const std::string &path)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly))
		return -ENOENT;

	std::unique_ptr<ValueNode> root = YamlParser::parse(file);
	if (!root)
		return -EINVAL;

	auto scales = [](const ValueNode &node, Scales &out) {
		const auto values = node.get<std::vector<double>>();
		if (!values || values->size() != out.size())
			return false;
		std::copy(values->begin(), values->end(), out.begin());
		return true;
	};

	auto curve = [](const ValueNode &node, Curve &out) {
		const auto values = node.get<std::vector<double>>();
		if (!values || values->size() % 2 || values->empty())
			return false;
		for (size_t i = 0; i < values->size(); i += 2) {
			if (i && (*values)[i] <= out.back().first)
				return false;
			out.emplace_back((*values)[i], (*values)[i + 1]);
		}
		return true;
	};

	std::vector<Noise> noise;
	std::array<Filter, 2> filter;
	Curve still, video;
	bool ok = true;

	for (const auto &node : (*root)["noise"].asList()) {
		Noise &n = noise.emplace_back();
		n.gain = node["gain"].get<double>(0.0);
		ok = ok && n.gain > 0 && (noise.size() < 2 || n.gain > noise[noise.size() - 2].gain) &&
		     scales(node["y"], n.sigma[0]) && scales(node["cb"], n.sigma[1]) &&
		     scales(node["cr"], n.sigma[2]);
		for (const Scales &plane : n.sigma)
			ok = ok && *std::min_element(plane.begin(), plane.end()) > 0;
	}

	for (unsigned int i = 0; i < filter.size(); i++) {
		const ValueNode &node = (*root)[i ? "chroma" : "luma"];
		filter[i] = { node["reach"].get<double>(0.0), node["threshold"].get<double>(-1.0),
			      node["strength"].get<double>(-1.0) };
		ok = ok && filter[i].reach > 0 && filter[i].threshold >= 0 &&
		     filter[i].strength >= 0;
	}

	const ValueNode &sharpness = (*root)["sharpness"];
	ok = ok && !noise.empty() && curve(sharpness["still"], still) &&
	     curve(sharpness["video"], video);
	if (!ok) {
		LOG(CamssCpp, Error) << "Bad tuning file " << path;
		return -EINVAL;
	}

	noise_ = std::move(noise);
	filter_ = filter;
	still_ = std::move(still);
	video_ = std::move(video);

	return 0;
}

/*
 * The settings of the noise reduction for a picture of that total gain, of that
 * part of the width all the pixels of the sensor would give it, and with its
 * darks as many times steeper than with the curve the noise was measured with.
 */
CppDenoiseWords CppTuning::denoise(double gain, double scale, double contrast) const
{
	const auto &[n0, n1, nt] = around(noise_, gain);
	const double coarser = std::clamp(-std::log2(scale), 0.0, 4.0);
	CppDenoiseWords words = {};

	for (unsigned int p = 0; p < 3; p++) {
		const Filter &filter = filter_[p ? 1 : 0];
		uint32_t *w = &words[p * 21];
		uint32_t *weights = w + 11;
		uint32_t *thresholds = w + 15;

		for (unsigned int i = 0; i < 4; i++) {
			const double sigma = std::lerp(noiseAt(n0.sigma[p], i + coarser),
						       noiseAt(n1.sigma[p], i + coarser), nt) *
					     contrast;

			weights[i] = fixed(kReachUnit / (filter.reach * sigma), 0x3ffff);
			thresholds[i] = fixed(filter.threshold * sigma * kThresholdUnit, 0xfff) << 8 |
					fixed(filter.strength * 16, 16);
		}

		/*
		 * The fifth threshold stays 0: it is for what is left after the
		 * coarsest scale, from grey, and takes the colours of the scene.
		 * The temporal filter, which is off, starts from the finest one.
		 */
		w[0] = weights[0];
		w[1] = thresholds[0];
		w[20] = 0xffu << 16;
	}

	return words;
}

/*
 * The settings of the sharpening for a picture of that total gain. The scale is
 * the one the picture was reduced by before.
 */
CppSharpenWords CppTuning::sharpen(double gain, bool still, double scale, double amount) const
{
	CppSharpenWords words = {};
	std::array<double, kGainSteps> steps;

	/* The activity counts for less when there is noise in it */
	const double start = 0.75 + (0.25 - 0.75) * std::clamp((gain - 1) / 7, 0.0, 1.0);
	for (unsigned int i = 0; i < kGainSteps; i++)
		steps[i] = std::min(0.996, start + i * (0.996 - start) / (kGainSteps - 1));
	table(&words.tables[0], steps, 256, true);

	for (unsigned int i = 0; i < kLumaWeight.size(); i++)
		words.tables[64 + i / 4] |= static_cast<uint32_t>(kLumaWeight[i]) << (8 * (i % 4));

	/* The strength by activity: flat areas get less */
	const double strength = curveAt(still ? still_ : video_, gain) * amount;
	for (unsigned int i = 0; i < kGainSteps; i++)
		steps[i] = strength * (i < 9 ? std::sqrt(i / 9.0) : 1.0);
	table(&words.tables[128], steps, 32, false);

	/* No soft threshold: tables[192..255] stay 0 */
	steps.fill(0.996);
	table(&words.tables[256], steps, 256, false);

	uint32_t *w = words.settings.data();
	/* Everything optional off; bit 31 is always set */
	w[0] = 0x80000000;
	/* Weight across an edge 2.0, limit of the activity */
	w[1] = 255u << 16 | 32;
	/* Limit for the median, none */
	w[2] = 10000;
	/* Highest gain 7.97 */
	w[3] = 255;
	/* Unit of the activity 15.9 */
	w[4] = 255;
	/* Limits of what is added, -128 and 127 */
	w[5] = 127u << 9 | (-128 & 0x1ff);
	w[6] = 64u << 16 | 64;
	w[7] = 6u << 16 | 6;
	/* Signs of the mirrored coefficients, horizontal and diagonal */
	w[8] = 2u << 8 | 2u << 10 | 2u << 12;
	w[9] = 2u << 4 | 2u << 6 | 2u << 8;
	kernel(w + 10, kSobelHorizontal, 0xfff);
	kernel(w + 23, kSobelDiagonal, 0xfff);
	kernel(w + 36, kHighPassHorizontal, 0xfff);
	kernel(w + 49, kHighPassDiagonal, 0xfff);
	kernel(w + 62, kLowPass, 0xfff);
	kernel(w + 70, scale < kReducedScale ? kHighPassSymmetricReduced : kHighPassSymmetric, 0xfff);
	kernel(w + 78, kActivityBandPass, 0x3ff);
	kernel(w + 81, kActivityLowPass, 0xff);

	return words;
}

} /* namespace camss */

} /* namespace libcamera */
