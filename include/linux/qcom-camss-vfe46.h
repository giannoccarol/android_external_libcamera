/* SPDX-License-Identifier: ((GPL-2.0+ WITH Linux-syscall-note) OR MIT) */
/*
 * Qualcomm CAMSS VFE 4.6 (MSM8994) and VFE 4.4 (MSM8992) ISP parameters and
 * statistics
 *
 * The PIX line runs Bayer input through the image processing
 * blocks. Userspace programs those blocks through the parameters node with
 * records: register runs, masked register writes and DMI (block memory)
 * table uploads, confined to the ISP block windows. Records queued before
 * streaming starts form the initial state; records queued while streaming
 * are applied as they arrive, or in the frame before the image they name, and
 * latched at the next frame boundary.
 *
 * The two versions use the same records, with the register offsets, the DMI
 * banks and the statistics records of each: the format of the nodes,
 * V4L2_META_FMT_QCOM_VFE44_* or V4L2_META_FMT_QCOM_VFE46_*, tells which.
 */

#ifndef _UAPI_LINUX_QCOM_CAMSS_VFE46_H
#define _UAPI_LINUX_QCOM_CAMSS_VFE46_H

#include <linux/types.h>

#define CAMSS_VFE46_PARAMS_VERSION	1
#define CAMSS_VFE46_PARAMS_MAX_SIZE	(128 * 1024)

/* Record types */
#define CAMSS_VFE46_REC_WRITE		0	/* count words to registers from off */
#define CAMSS_VFE46_REC_MASK		1	/* count = 2: mask, value at off */
#define CAMSS_VFE46_REC_DMI32		3	/* count words to DMI bank off */
#define CAMSS_VFE46_REC_DMI64		4	/* count words (lo, hi pairs) to DMI bank off */
#define CAMSS_VFE46_REC_IMAGE		5	/* count = 2: output, number of the image */
#define CAMSS_VFE46_REC_ZOOM		6	/* count = 5: output, width, height, left, top */

/*
 * Outputs of the PIX line. CAMSS_VFE46_REC_IMAGE counts the images of each
 * from 1, in the order their buffers are queued. CAMSS_VFE46_REC_ZOOM scales
 * the frame to width by height for one of them and takes its image, whose
 * size stays the one of the format, from left and top on.
 */
#define CAMSS_VFE46_OUTPUT_ENC		0
#define CAMSS_VFE46_OUTPUT_VIEW		1
#define CAMSS_VFE46_OUTPUT_NUM		2

/**
 * struct camss_vfe46_record - one ISP programming record
 * @type: CAMSS_VFE46_REC_*
 * @off: register offset, or DMI bank select value (0x100 | bank) for DMI
 * @count: number of data words that follow
 * @data: the data words
 */
struct camss_vfe46_record {
	__u32 type;
	__u32 off;
	__u32 count;
	__u32 data[];
};

/**
 * struct camss_vfe46_params - parameters buffer
 * @version: CAMSS_VFE46_PARAMS_VERSION
 * @data_size: bytes of records in @data
 * @data: records, each 4-byte aligned, back to back
 */
struct camss_vfe46_params {
	__u32 version;
	__u32 data_size;
	__u8 data[];
};

/* Statistics types, in hardware order */
enum camss_vfe46_stats_type {
	CAMSS_VFE46_STATS_BF_SCALE,
	CAMSS_VFE46_STATS_HDR_BE,
	CAMSS_VFE46_STATS_BG,
	CAMSS_VFE46_STATS_BF,
	CAMSS_VFE46_STATS_HDR_BHIST,
	CAMSS_VFE46_STATS_RS,
	CAMSS_VFE46_STATS_CS,
	CAMSS_VFE46_STATS_IHIST,
	CAMSS_VFE46_STATS_BHIST,
	CAMSS_VFE46_STATS_NUM,
	/* VFE 4.4 has other engines in two places */
	CAMSS_VFE44_STATS_BE = CAMSS_VFE46_STATS_HDR_BE,
	CAMSS_VFE44_STATS_AWB = CAMSS_VFE46_STATS_HDR_BHIST,
};

#define CAMSS_VFE46_STATS_VERSION	1

/**
 * struct camss_vfe46_stats - statistics buffer header
 * @version: CAMSS_VFE46_STATS_VERSION
 * @frame_sequence: sequence number of the frame the statistics describe
 * @valid: bit mask of camss_vfe46_stats_type written for this frame
 * @offset: byte offset of each type's hardware output from the start of
 *	the buffer
 * @size: maximum bytes the hardware may write for each type
 *
 * The hardware output of each statistics type follows at @offset. The
 * header takes the first page; types not in @valid hold stale data.
 */
struct camss_vfe46_stats {
	__u32 version;
	__u32 frame_sequence;
	__u32 valid;
	__u32 reserved;
	__u32 offset[CAMSS_VFE46_STATS_NUM];
	__u32 size[CAMSS_VFE46_STATS_NUM];
};

#endif /* _UAPI_LINUX_QCOM_CAMSS_VFE46_H */
