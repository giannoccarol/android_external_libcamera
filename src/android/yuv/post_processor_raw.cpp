/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Post Processor for raw Bayer frames
 */

#include "post_processor_raw.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#include <libcamera/base/log.h>

#include <libcamera/formats.h>

#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"

using namespace libcamera;

LOG_DEFINE_CATEGORY(RAW)

namespace {

/* Four pixels in five bytes: the high bits of each, then all the low ones */
void unpackLine(const uint8_t *in, uint16_t *out, unsigned int width)
{
	unsigned int x = 0;

#if defined(__ARM_NEON) && defined(__aarch64__)
	const uint8x16_t high = { 0, 255, 1, 255, 2, 255, 3, 255,
				  5, 255, 6, 255, 7, 255, 8, 255 };
	const uint8x16_t low = { 4, 255, 4, 255, 4, 255, 4, 255,
				 9, 255, 9, 255, 9, 255, 9, 255 };
	const int16x8_t shift = { 0, -2, -4, -6, 0, -2, -4, -6 };
	const uint16x8_t mask = vdupq_n_u16(3);

	/* A load takes 16 bytes and uses 10: leave the end of the line out */
	for (; x + 16 <= width; x += 8) {
		const uint8x16_t packed = vld1q_u8(in + x / 4 * 5);
		const uint16x8_t h = vreinterpretq_u16_u8(vqtbl1q_u8(packed, high));
		const uint16x8_t l = vreinterpretq_u16_u8(vqtbl1q_u8(packed, low));

		vst1q_u16(out + x, vorrq_u16(vshlq_n_u16(h, 2),
					     vandq_u16(vshlq_u16(l, shift), mask)));
	}
#endif

	for (; x < width; x++) {
		const uint8_t *group = in + x / 4 * 5;
		out[x] = group[x % 4] << 2 | ((group[4] >> (2 * (x % 4))) & 3);
	}
}

} /* namespace */

int PostProcessorRaw::configure(const StreamConfiguration &inCfg,
				const StreamConfiguration &outCfg)
{
	const PixelFormatInfo &in = PixelFormatInfo::info(inCfg.pixelFormat);
	const PixelFormatInfo &out = PixelFormatInfo::info(outCfg.pixelFormat);

	if (in.colourEncoding != PixelFormatInfo::ColourEncodingRAW ||
	    in.bitsPerPixel != 10 || !in.packed || out.bitsPerPixel != 16 ||
	    inCfg.size != outCfg.size) {
		LOG(RAW, Error) << "Can't turn " << inCfg.toString()
				<< " into " << outCfg.toString();
		return -EINVAL;
	}

	size_ = inCfg.size;
	stride_ = inCfg.stride;

	return 0;
}

void PostProcessorRaw::process(Camera3RequestDescriptor::StreamBuffer *streamBuffer)
{
	const FrameBuffer &source = *streamBuffer->srcBuffer;
	CameraBuffer *destination = streamBuffer->dstBuffer.get();
	const MappedFrameBuffer mapped(&source, MappedFrameBuffer::MapFlag::Read);

	if (!mapped.isValid() || mapped.planes()[0].size() < stride_ * size_.height ||
	    destination->plane(0).size() <
		    destination->stride(0) * (size_.height - 1) + size_.width * 2) {
		LOG(RAW, Error) << "Buffers too small for " << size_;
		processComplete.emit(streamBuffer, PostProcessor::Status::Error);
		return;
	}

	{
		DmaSyncer sync(source.planes()[0].fd, DmaSyncer::SyncType::Read);
		const uint8_t *in = mapped.planes()[0].data();
		uint8_t *out = destination->plane(0).data();

		for (unsigned int y = 0; y < size_.height; y++) {
			unpackLine(in, reinterpret_cast<uint16_t *>(out), size_.width);
			in += stride_;
			out += destination->stride(0);
		}
	}

	processComplete.emit(streamBuffer, PostProcessor::Status::Success);
}
