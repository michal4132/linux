/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _EV330_ENCODER_HEVC_BITSTREAM_H
#define _EV330_ENCODER_HEVC_BITSTREAM_H

#include <linux/errno.h>
#include <linux/string.h>

#include "ev330-encoder-bitstream.h"

/* Values describe the programmed hardware mode, not arbitrary SPS options. */
struct ev330_hevc_headers {
	u32 width, height;
	/* Right/bottom conformance-window offsets in luma samples. */
	u32 crop_right, crop_bottom;
	u32 time_scale, num_units_in_tick;
	u8 level, qp;
	u8 primaries, transfer, matrix;
	bool full_range;
	/* The caller must restrict the bitstream to one picture. */
	bool still_picture;
};

static inline void ev330_hevc_ptl(struct ev330_bits *b, u8 level,
				  bool still_picture)
{
	/* Main or Main Still Picture, main tier. */
	ev330_put_bits(b, still_picture ? 3 : 1, 8);
	ev330_put_bits(b, still_picture ? BIT(28) : BIT(30), 32);
	ev330_put_bits(b, 9, 4); /* Progressive, frame-only */
	ev330_put_bits(b, 0, 32);
	ev330_put_bits(b, 0, 12);
	ev330_put_bits(b, level, 8);
}

static inline void ev330_hevc_ordering(struct ev330_bits *b,
				       bool still_picture)
{
	ev330_put_bits(b, 1, 1); /* sub_layer_ordering_info_present_flag */
	ev330_put_ue(b, still_picture ? 0 : 2); /* max_dec_pic_buffering_minus1 */
	ev330_put_ue(b, 0); /* max_num_reorder_pics */
	ev330_put_ue(b, 0); /* max_latency_increase_plus1 */
}

/* Add byte alignment, Annex B prefix, NAL header and emulation prevention. */
static inline int ev330_hevc_nal(struct ev330_bits *b, u8 type,
				 u8 *dst, size_t size)
{
	unsigned int i, bytes, zeros = 0, required = 6, pos = 6;

	ev330_put_bits(b, 1, 1);
	ev330_put_bits(b, 0, -b->pos & 7);
	if (b->overflow)
		return -ENOSPC;
	bytes = b->pos / 8;
	for (i = 0; i < bytes; i++) {
		if (zeros == 2 && b->data[i] <= 3) {
			required++;
			zeros = 0;
		}
		required++;
		zeros = b->data[i] ? 0 : zeros + 1;
	}
	if (size < required)
		return -ENOSPC;

	memset(dst, 0, 3);
	dst[3] = 1;
	dst[4] = type << 1;
	dst[5] = 1; /* nuh_temporal_id_plus1 */
	zeros = 0;
	for (i = 0; i < bytes; i++) {
		if (zeros == 2 && b->data[i] <= 3) {
			dst[pos++] = 3;
			zeros = 0;
		}
		dst[pos++] = b->data[i];
		zeros = b->data[i] ? 0 : zeros + 1;
	}
	return pos;
}

static inline int ev330_hevc_vps(const struct ev330_hevc_headers *h,
				 u8 *dst, size_t size)
{
	struct ev330_bits b = {};

	ev330_put_bits(&b, 0, 4); /* VPS id */
	ev330_put_bits(&b, 3, 2); /* Base layer internal and available */
	ev330_put_bits(&b, 0, 6); /* max_layers_minus1 */
	ev330_put_bits(&b, 0, 3); /* max_sub_layers_minus1 */
	ev330_put_bits(&b, 1, 1); /* temporal_id_nesting_flag */
	ev330_put_bits(&b, 0xffff, 16);
	ev330_hevc_ptl(&b, h->level, h->still_picture);
	ev330_hevc_ordering(&b, h->still_picture);
	ev330_put_bits(&b, 0, 6); /* max_layer_id */
	ev330_put_ue(&b, 0); /* num_layer_sets_minus1 */
	ev330_put_bits(&b, 0, 2); /* No VPS timing or extension */
	return ev330_hevc_nal(&b, 32, dst, size);
}

static inline int ev330_hevc_sps(const struct ev330_hevc_headers *h,
				 u8 *dst, size_t size)
{
	struct ev330_bits b = {};

	/* 4:2:0 conformance offsets are expressed in two-sample units. */
	if (h->crop_right >= h->width || h->crop_bottom >= h->height ||
	    (h->crop_right | h->crop_bottom) & 1)
		return -EINVAL;

	ev330_put_bits(&b, 0, 4); /* VPS id */
	ev330_put_bits(&b, 0, 3); /* max_sub_layers_minus1 */
	ev330_put_bits(&b, 1, 1); /* temporal_id_nesting_flag */
	ev330_hevc_ptl(&b, h->level, h->still_picture);
	ev330_put_ue(&b, 0); /* SPS id */
	ev330_put_ue(&b, 1); /* 4:2:0 */
	ev330_put_ue(&b, h->width);
	ev330_put_ue(&b, h->height);
	ev330_put_bits(&b, !!(h->crop_right || h->crop_bottom), 1);
	if (h->crop_right || h->crop_bottom) {
		ev330_put_ue(&b, 0); /* Left */
		ev330_put_ue(&b, h->crop_right / 2);
		ev330_put_ue(&b, 0); /* Top */
		ev330_put_ue(&b, h->crop_bottom / 2);
	}
	ev330_put_ue(&b, 0); /* Eight-bit luma */
	ev330_put_ue(&b, 0); /* Eight-bit chroma */
	ev330_put_ue(&b, 6); /* Ten-bit picture order count */
	ev330_hevc_ordering(&b, h->still_picture);
	ev330_put_ue(&b, 0); /* Minimum coding block size 8 */
	ev330_put_ue(&b, 2); /* Maximum coding block size 32 */
	ev330_put_ue(&b, 0); /* Minimum transform size 4 */
	ev330_put_ue(&b, 3); /* Maximum transform size 32 */
	ev330_put_ue(&b, 1); /* Inter transform hierarchy depth */
	ev330_put_ue(&b, 1); /* Intra transform hierarchy depth */
	ev330_put_bits(&b, 1, 1); /* Scaling lists enabled */
	ev330_put_bits(&b, 0, 4); /* Default lists; no AMP, SAO or PCM */
	ev330_put_ue(&b, 0); /* No SPS short-term reference sets */
	ev330_put_bits(&b, 0, 1); /* No long-term references */
	ev330_put_bits(&b, 7, 3); /* Temporal MVP, smoothing and VUI */
	ev330_put_bits(&b, 0, 2); /* No aspect ratio or overscan */
	ev330_put_bits(&b, 1, 1); /* Video signal type present */
	ev330_put_bits(&b, 1, 3); /* Video format */
	ev330_put_bits(&b, h->full_range, 1);
	ev330_put_bits(&b, 1, 1); /* Colour description present */
	ev330_put_bits(&b, h->primaries, 8);
	ev330_put_bits(&b, h->transfer, 8);
	ev330_put_bits(&b, h->matrix, 8);
	ev330_put_bits(&b, 1, 1); /* Chroma location present */
	ev330_put_ue(&b, 0); /* Top-field sample location */
	ev330_put_ue(&b, 0); /* Bottom-field sample location */
	ev330_put_bits(&b, 0, 4); /* No neutral chroma, fields or display window */
	ev330_put_bits(&b, 1, 1); /* Timing present */
	ev330_put_bits(&b, h->num_units_in_tick, 32);
	ev330_put_bits(&b, h->time_scale, 32);
	ev330_put_bits(&b, 0, 2); /* No proportional POC or HRD */
	ev330_put_bits(&b, 1, 1); /* Bitstream restriction present */
	ev330_put_bits(&b, 0, 1); /* No fixed tile structure */
	ev330_put_bits(&b, 3, 2); /* Motion across boundaries, restricted lists */
	ev330_put_ue(&b, 0); /* min_spatial_segmentation_idc */
	ev330_put_ue(&b, 0); /* max_bytes_per_pic_denom */
	ev330_put_ue(&b, 0); /* max_bits_per_min_cu_denom */
	ev330_put_ue(&b, 15); /* log2_max_mv_length_horizontal */
	ev330_put_ue(&b, 15); /* log2_max_mv_length_vertical */
	ev330_put_bits(&b, 0, 1); /* No SPS extension */
	return ev330_hevc_nal(&b, 33, dst, size);
}

static inline int ev330_hevc_pps(u8 *dst, size_t size)
{
	struct ev330_bits b = {};

	ev330_put_ue(&b, 0); /* PPS id */
	ev330_put_ue(&b, 0); /* SPS id */
	/* No dependent slices, output flag, extra bits, sign hiding or CABAC init. */
	ev330_put_bits(&b, 0, 7);
	ev330_put_ue(&b, 0); /* One default L0 reference */
	ev330_put_ue(&b, 0); /* One default L1 reference */
	ev330_put_ue(&b, 0); /* Initial QP 26 */
	ev330_put_bits(&b, 0, 2); /* No constrained intra or transform skip */
	ev330_put_bits(&b, 1, 1); /* CU QP delta enabled */
	ev330_put_ue(&b, 0); /* CU QP delta depth */
	ev330_put_ue(&b, 0); /* Cb QP offset */
	ev330_put_ue(&b, 0); /* Cr QP offset */
	/* No slice chroma, weighted prediction, bypass, tiles or entropy sync. */
	ev330_put_bits(&b, 0, 6);
	ev330_put_bits(&b, 3, 2); /* Loop across slices, deblocking control */
	ev330_put_bits(&b, 0, 2); /* No override; deblocking enabled */
	ev330_put_ue(&b, 2); /* beta_offset_div2 = -1 */
	ev330_put_ue(&b, 2); /* tc_offset_div2 = -1 */
	ev330_put_bits(&b, 0, 1); /* No custom scaling lists */
	ev330_put_bits(&b, 1, 1); /* Reference list modification present */
	ev330_put_ue(&b, 0); /* log2_parallel_merge_level_minus2 */
	ev330_put_bits(&b, 0, 2); /* No slice-header or PPS extension */
	return ev330_hevc_nal(&b, 34, dst, size);
}

static inline int ev330_hevc_idr(const struct ev330_hevc_headers *h,
				 u8 *dst, size_t size)
{
	struct ev330_bits b = {};
	int delta = h->qp - 26;

	ev330_put_bits(&b, 1, 1); /* First slice */
	ev330_put_bits(&b, 0, 1); /* no_output_of_prior_pics_flag */
	ev330_put_ue(&b, 0); /* PPS id */
	ev330_put_ue(&b, 2); /* I slice */
	ev330_put_ue(&b, delta <= 0 ? -2 * delta : 2 * delta - 1);
	ev330_put_bits(&b, 1, 1); /* Loop filter across slices */
	return ev330_hevc_nal(&b, 19, dst, size);
}

/* One preceding short-term reference, matching the hardware P-picture mode. */
static inline int ev330_hevc_p(const struct ev330_hevc_headers *h, u16 poc,
			       u8 *dst, size_t size)
{
	struct ev330_bits b = {};
	int delta = h->qp - 26;

	ev330_put_bits(&b, 1, 1); /* First slice */
	ev330_put_ue(&b, 0); /* PPS id */
	ev330_put_ue(&b, 1); /* P slice */
	ev330_put_bits(&b, poc & 1023, 10);
	ev330_put_bits(&b, 0, 1); /* Reference set is in this slice */
	ev330_put_ue(&b, 1); /* One negative picture */
	ev330_put_ue(&b, 0); /* No positive pictures */
	ev330_put_ue(&b, 1); /* Previous picture has POC minus two */
	ev330_put_bits(&b, 1, 1); /* Reference used by current picture */
	ev330_put_bits(&b, 1, 1); /* Temporal motion prediction */
	ev330_put_bits(&b, 0, 1); /* Use default reference count */
	ev330_put_ue(&b, 0); /* Five merge candidates */
	ev330_put_ue(&b, delta <= 0 ? -2 * delta : 2 * delta - 1);
	ev330_put_bits(&b, 1, 1); /* Loop filter across slices */
	return ev330_hevc_nal(&b, 1, dst, size);
}

#endif /* _EV330_ENCODER_HEVC_BITSTREAM_H */
