// SPDX-License-Identifier: GPL-2.0-only
/* Anyka EV330 memory-to-memory video encoder. */
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/gcd.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "ev330-encoder-tables.h"
#include "ev330-encoder-bitstream.h"
#include "ev330-encoder-hevc.h"
#include "ev330-encoder-hevc-bitstream.h"
#include "ev330-encoder-hevc-levels.h"
#include "ev330-encoder-rc.h"

#define EV_MIN_WIDTH	64
#define EV_MIN_HEIGHT	64
#define EV_MAX_WIDTH	2304
#define EV_MAX_HEIGHT	1296
#define EV_STREAM_OFFSET 2080
#define EV_RESET	0x8010
#define EV_IRQ_MASK	0x8014
#define EV_CORE_CLOCK	0x8020
#define EV_START	0x8084
#define EV_CONFIG	0x8200
#define EV_STATUS	0x8300
#define EV_BYTES	0x8304
#define EV_BUSY		(BIT(0) | BIT(2))
#define EV_OVERFLOW	(BIT(1) | BIT(3))

struct ev330_encoder {
	struct device *dev;
	void __iomem *base;
	struct clk *clock;
	struct reset_control *reset;
	int irq;
	bool irq_seen;
	/* Serializes ioctls, queue operations and context setup. */
	struct mutex lock;
	struct completion completion;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
};

struct ev330_picture {
	void *vaddr;
	dma_addr_t dma;
};

struct ev330_context {
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler controls;
	/* Keep the quantization controls together for v4l2_ctrl_cluster(). */
	struct v4l2_ctrl *qp;
	struct v4l2_ctrl *min_qp;
	struct v4l2_ctrl *max_qp;
	struct v4l2_ctrl *p_qp;
	struct v4l2_ctrl *hevc_qp;
	struct v4l2_ctrl *hevc_min_qp;
	struct v4l2_ctrl *hevc_max_qp;
	struct v4l2_ctrl *hevc_p_qp;
	struct v4l2_ctrl *hevc_i_min_qp;
	struct v4l2_ctrl *hevc_i_max_qp;
	struct v4l2_ctrl *hevc_p_min_qp;
	struct v4l2_ctrl *hevc_p_max_qp;
	struct v4l2_ctrl *hevc_level;
	struct v4l2_ctrl *h264_profile;
	struct v4l2_ctrl *hevc_profile;
	struct v4l2_ctrl *gop;
	struct v4l2_ctrl *level;
	struct v4l2_ctrl *bitrate;
	struct v4l2_ctrl *bitrate_mode;
	struct v4l2_ctrl *frame_rc;
	struct ev330_rate_control rate_control;
	atomic_t reset_rate_control;
	struct ev330_encoder *encoder;
	struct work_struct work;
	atomic_t abort;
	atomic_t force_keyframe;
	/* Serialize draining with completion without taking the queue mutex. */
	struct mutex state_lock;
	u32 source_sequence;
	u32 capture_sequence;
	struct v4l2_pix_format_mplane color;
	/* Encoded rectangle, distinct from the source allocation geometry. */
	struct v4l2_rect crop;
	struct v4l2_fract interval;
	u32 capture_size;
	/* The client left sizeimage to the driver, so it follows the geometry. */
	bool default_capture_size;
	u32 codec;
	void *scratch;
	dma_addr_t scratch_dma;
	struct ev330_picture pictures[2];
	/* Only the worker updates references; streamoff resets them after flush. */
	bool reference_valid;
	/* Cleared by CAPTURE reset, not by a drain followed by START. */
	bool still_picture_done;
	unsigned int reference_index;
	unsigned int gop_position;
	u32 prefetch_range, prefetch_size;
	u32 motion, picture_size;
	u32 ep1, ep2, wpp, scratch_size;
};

static struct ev330_context *ev330_context(void *priv)
{
	return container_of(priv, struct ev330_context, fh);
}

static u32 ev330_coded_width(const struct ev330_context *ctx)
{
	return ALIGN(ctx->crop.width, 32);
}

static u32 ev330_coded_height(const struct ev330_context *ctx)
{
	return ALIGN(ctx->crop.height, 8);
}

static bool ev330_still_picture(struct ev330_context *ctx)
{
	return ctx->codec == V4L2_PIX_FMT_HEVC &&
		v4l2_ctrl_g_ctrl(ctx->hevc_profile) ==
		V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE;
}

/*
 * The largest coded picture: every block at the size the codec allows, after
 * the prefix that holds the headers. H.264 A.3.1 limits a macroblock to 3200
 * bits; H.265 A.3.2 limits a CTU to 5/3 of its raw bits.
 */
static u32 ev330_max_stream_size(const struct ev330_context *ctx, u32 codec)
{
	bool hevc = codec == V4L2_PIX_FMT_HEVC;
	u32 block = hevc ? 32 : 16;
	u32 raw_bits = block * block * 3 / 2 * 8;
	u32 block_bits = hevc ? raw_bits * 5 / 3 : 3200;
	u32 blocks = DIV_ROUND_UP(ev330_coded_width(ctx), block) *
		     DIV_ROUND_UP(ev330_coded_height(ctx), block);

	return ALIGN(EV_STREAM_OFFSET + blocks * (block_bits / 8), 32);
}

/* Zero selects the largest coded picture, which queue setup requires. */
static int ev330_stream_size(const struct ev330_context *ctx, u32 codec,
			     u32 requested, u32 *size)
{
	if (!requested) {
		*size = ev330_max_stream_size(ctx, codec);
		return 0;
	}
	if (requested < SZ_4K || requested > SZ_16M)
		return -EINVAL;
	*size = requested;
	return 0;
}

static void ev330_update_default_stream_size(struct ev330_context *ctx)
{
	if (ctx->default_capture_size)
		ctx->capture_size = ev330_max_stream_size(ctx, ctx->codec);
}

static void ev330_free_scratch(struct ev330_context *ctx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->pictures); i++) {
		struct ev330_picture *picture = &ctx->pictures[i];

		if (!picture->vaddr)
			continue;
		dma_free_coherent(ctx->encoder->dev, ctx->picture_size,
				  picture->vaddr, picture->dma);
		picture->vaddr = NULL;
	}
	if (ctx->scratch) {
		dma_free_coherent(ctx->encoder->dev, ctx->scratch_size,
				  ctx->scratch, ctx->scratch_dma);
		ctx->scratch = NULL;
	}
}

static int ev330_alloc_picture(struct ev330_context *ctx, unsigned int index)
{
	struct ev330_picture *picture = &ctx->pictures[index];

	if (picture->vaddr)
		return 0;
	picture->vaddr = dma_alloc_coherent(ctx->encoder->dev, ctx->picture_size,
					    &picture->dma, GFP_KERNEL);
	return picture->vaddr ? 0 : -ENOMEM;
}

/* Single-core, 8-bit 4:2:0 prefetch within the smaller vendor SRAM budget. */
static int ev330_prefetch(unsigned int width, bool hevc, u32 *range, u32 *size)
{
	unsigned int pitch = ALIGN(width, 64);
	unsigned int block = hevc ? 32 : 16;
	unsigned int overhead = hevc ? 8192 : 5632;
	int horizontal, vertical;
	u32 units;

	for (vertical = 64; vertical >= 8; vertical -= block / 2) {
		horizontal = (163840 * 2 / 3 - (int)overhead -
			      2 * vertical * (int)pitch) / (2 * (int)block);
		horizontal &= ~(block - 1);
		if (horizontal < vertical || horizontal < 64)
			continue;
		horizontal = min(horizontal, 3968);
		units = (2 * block * horizontal + 2 * vertical * pitch + overhead) / 512;
		*range = BIT(31) | ((vertical / 8 - 1) << 12) | (horizontal / 64 - 1);
		/* Jobs use one core and are serialized, so the prefetch base is zero. */
		*size = (units - 1) << 16;
		return 0;
	}
	return -EINVAL;
}

static int ev330_alloc_scratch(struct ev330_context *ctx)
{
	u32 width = ev330_coded_width(ctx), height = ev330_coded_height(ctx);
	u32 rw = ALIGN(width, 64), rh = ALIGN(height, 64);
	bool hevc = ctx->codec == V4L2_PIX_FMT_HEVC;
	u32 block = hevc ? 32 : 16;
	u32 mb = DIV_ROUND_UP(width, block) * DIV_ROUND_UP(height, block);
	int ret;

	if (ctx->scratch)
		return !ev330_still_picture(ctx) && v4l2_ctrl_g_ctrl(ctx->gop) > 1 ?
			ev330_alloc_picture(ctx, 1) : 0;
	ret = ev330_prefetch(width, hevc, &ctx->prefetch_range, &ctx->prefetch_size);
	if (ret)
		return ret;
	/* Keep each reconstruction, compression map and motion output together. */
	ctx->motion = PAGE_ALIGN(rw * rh * 3 / 2 + DIV_ROUND_UP(rw, 4096) * rh * 12);
	ctx->picture_size = PAGE_ALIGN(ctx->motion + mb * (hevc ? 128 : 32) + 256);
	ctx->ep1 = 0;
	ctx->ep2 = PAGE_ALIGN(25600);
	ctx->wpp = PAGE_ALIGN(ctx->ep2 + ALIGN(mb * (hevc ? 8 : 1), 128) + 64);
	ctx->scratch_size = PAGE_ALIGN(ctx->wpp + ALIGN(height * 4, 128));
	ret = ev330_alloc_picture(ctx, 0);
	if (!ret && !ev330_still_picture(ctx) && v4l2_ctrl_g_ctrl(ctx->gop) > 1)
		ret = ev330_alloc_picture(ctx, 1);
	if (ret) {
		ev330_free_scratch(ctx);
		return ret;
	}
	ctx->scratch = dma_alloc_coherent(ctx->encoder->dev, ctx->scratch_size,
					  &ctx->scratch_dma, GFP_KERNEL);
	if (!ctx->scratch) {
		ev330_free_scratch(ctx);
		return -ENOMEM;
	}
	if (hevc) {
		memcpy(ctx->scratch + ctx->ep1, ev330_hevc_lambda,
		       sizeof(ev330_hevc_lambda));
		ret = ev330_hevc_scaling_init(ctx->scratch + ctx->ep1 + 256, 25600 - 256);
		if (ret) {
			ev330_free_scratch(ctx);
			return ret;
		}
	} else {
		memcpy(ctx->scratch + ctx->ep1, ev330_lambda, sizeof(ev330_lambda));
	}
	memcpy(ctx->scratch + ctx->ep2, ev330_qp, sizeof(ev330_qp));
	return 0;
}

static void ev330_write(struct ev330_encoder *e, u32 offset, u32 value)
{
	writel(value, e->base + offset);
}

static void ev330_core_reset(struct ev330_encoder *e)
{
	ev330_write(e, EV_IRQ_MASK, 0);
	ev330_write(e, EV_RESET, 3);
	ev330_write(e, EV_RESET, BIT(24));
	ev330_write(e, 0x822c, BIT(28));
	readl(e->base + EV_RESET);
}

static irqreturn_t ev330_encoder_irq(int irq, void *data)
{
	struct ev330_encoder *e = data;

	/* Keep the level line masked until process context resets the core. */
	disable_irq_nosync(irq);
	WRITE_ONCE(e->irq_seen, true);
	complete(&e->completion);
	return IRQ_HANDLED;
}

static void ev330_submit(struct ev330_context *ctx, dma_addr_t source,
			 dma_addr_t destination, unsigned int qp, bool idr,
			 unsigned int picture_index)
{
	struct ev330_encoder *e = ctx->encoder;
	u32 width = ev330_coded_width(ctx), height = ev330_coded_height(ctx);
	bool hevc = ctx->codec == V4L2_PIX_FMT_HEVC;
	u32 block = hevc ? 32 : 16;
	u32 mbw = DIV_ROUND_UP(width, block), mbh = DIV_ROUND_UP(height, block);
	u32 rec_luma = ALIGN(width, 64) * ALIGN(height, 64);
	u32 stream_size = round_down(ctx->capture_size, 32);
	u8 *auto_qp = ctx->scratch + ctx->ep2;
	u32 config[ARRAY_SIZE(ev330_intra_config)];
	u32 buffers[32] = {};
	dma_addr_t scratch = ctx->scratch_dma;
	dma_addr_t picture = ctx->pictures[picture_index].dma;
	dma_addr_t reference = ctx->pictures[ctx->reference_index].dma;
	unsigned int i;

	/* Keep automatic per-block adjustment at the requested constant QP. */
	auto_qp[18] = qp;
	auto_qp[19] = qp;
	memcpy(config, ev330_intra_config, sizeof(config));
	if (hevc)
		memcpy(config, ev330_hevc_intra_config, sizeof(ev330_hevc_intra_config));
	config[1] = 0x88000000 | ((height / 8 - 1) << 12) | (width / 8 - 1);
	config[6] = ((mbh - 1) << 12) | (mbw - 1);
	config[7] = BIT(31) | config[6];
	config[11] = BIT(28) | ((mbw - 1) << 12);
	config[29] = (mbw - 1) << 12;
	config[30] = mbw * mbh - 1;
	config[3] = (config[3] & ~GENMASK(21, 16)) | (qp << 16);
	config[28] = (config[28] & ~GENMASK(21, 16)) | (qp << 16);
	if (!idr) {
		/* P slice with one preceding reference. */
		config[3] = (config[3] & ~GENMASK(29, 28)) | BIT(28);
		config[28] = (config[28] & ~GENMASK(29, 28)) | BIT(28);
		config[6] |= BIT(10);
		config[8] = hevc ? 0x13000000 : 0x11000000;
		config[12] = ctx->gop_position * 2;
		if (hevc) {
			config[2] |= BIT(23);
			config[13] = config[12] - 2;
			config[15] = config[12] - 2;
			/* The IDR reference has no co-located reference picture. */
			config[16] = ctx->gop_position == 1 ? U32_MAX : config[12] - 4;
		}
		config[18] = ctx->prefetch_range;
		config[19] = ctx->prefetch_size;
		/* The complete slice header is supplied in software. */
		config[31] = 0;
		buffers[8] = reference;
		buffers[9] = reference + rec_luma;
		buffers[12] = reference + ctx->motion + 256;
	}
	buffers[0] = source + ctx->crop.top * ctx->color.plane_fmt[0].bytesperline +
		     ctx->crop.left;
	buffers[1] = source + ctx->color.plane_fmt[0].bytesperline * ctx->color.height +
		     ctx->crop.top / 2 * ctx->color.plane_fmt[0].bytesperline + ctx->crop.left;
	buffers[2] = ctx->color.plane_fmt[0].bytesperline;
	buffers[3] = scratch + ctx->ep2;
	buffers[4] = picture;
	buffers[5] = picture + rec_luma;
	buffers[6] = ALIGN(width, 64) * 4;
	buffers[7] = scratch + ctx->ep1;
	buffers[14] = picture + ctx->motion + 256;
	buffers[15] = scratch + ctx->wpp;
	buffers[23] = picture + rec_luma * 3 / 2;
	/* Unused reference slots retain map offsets without a DMA base. */
	buffers[24] = rec_luma * 3 / 2 + (idr ? 0 : reference);
	buffers[25] = rec_luma * 3 / 2;
	i = hevc ? 16 : 28;
	buffers[i] = destination;
	buffers[i + 1] = stream_size;
	buffers[i + 2] = EV_STREAM_OFFSET;
	buffers[i + 3] = stream_size - EV_STREAM_OFFSET;

	ev330_write(e, EV_IRQ_MASK, 0);
	ev330_write(e, EV_RESET, BIT(24));
	ev330_write(e, EV_RESET, 7);
	ev330_write(e, 0x8018, 0xffffff);
	ev330_write(e, EV_CORE_CLOCK, 1);
	ev330_write(e, 0x822c, BIT(28));
	ev330_write(e, EV_CORE_CLOCK, 0);
	ev330_write(e, 0x8034, 1);
	ev330_write(e, 0x8054, 0x70);
	ev330_core_reset(e);
	/* Initialization disables this internal clock; submission needs it on. */
	ev330_write(e, EV_CORE_CLOCK, 1);
	for (i = 0; i < (hevc ? ARRAY_SIZE(ev330_hevc_intra_config) : ARRAY_SIZE(config)); i++)
		ev330_write(e, EV_CONFIG + i * 4, i ? config[i] :
			    config[i] & ~GENMASK(31, 30));
	for (i = 0; i < ARRAY_SIZE(buffers); i++)
		ev330_write(e, EV_CONFIG + 0x80 + i * 4, buffers[i]);
	for (i = 0; i < 16; i++)
		ev330_write(e, 0x8380 + i * 4, 0);
	dma_wmb();
	ev330_write(e, EV_IRQ_MASK, hevc ? BIT(0) : BIT(2));
	ev330_write(e, EV_START, 1);
	if (!hevc)
		ev330_write(e, EV_START, 4);
}

static void ev330_capture_done(struct ev330_context *ctx,
			       struct vb2_v4l2_buffer *buf,
			       enum vb2_buffer_state result, bool last)
{
	const struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	buf->sequence = ctx->capture_sequence++;
	if (last) {
		buf->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
	}
	v4l2_m2m_buf_done(buf, result);
	if (last)
		v4l2_event_queue_fh(&ctx->fh, &event);
}

static void ev330_empty_last(struct ev330_context *ctx,
			     struct vb2_v4l2_buffer *buf)
{
	vb2_set_plane_payload(&buf->vb2_buf, 0, 0);
	buf->vb2_buf.planes[0].data_offset = 0;
	buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME);
	ev330_capture_done(ctx, buf, VB2_BUF_STATE_DONE, true);
}

static void ev330_drain_empty(struct ev330_context *ctx)
{
	struct vb2_v4l2_buffer *buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (buf)
		ev330_empty_last(ctx, buf);
	else
		ctx->fh.m2m_ctx->next_buf_last = true;
}

static unsigned int ev330_min_level(unsigned int width, unsigned int height,
				    const struct v4l2_fract *interval)
{
	static const u32 max_fs[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 1620,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 3600,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 5120,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 8192,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 8192,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 8704,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = 22080,
	};
	static const u32 max_mbps[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 40500,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 108000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 216000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 245760,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 245760,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 522240,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = 589824,
	};
	u32 w = DIV_ROUND_UP(width, 16), h = DIV_ROUND_UP(height, 16);
	unsigned int level;

	for (level = V4L2_MPEG_VIDEO_H264_LEVEL_3_0; level < ARRAY_SIZE(max_fs); level++)
		if (w * h <= max_fs[level] && w * w <= 8 * max_fs[level] &&
		    h * h <= 8 * max_fs[level] &&
		    (u64)w * h * interval->denominator <=
		    (u64)max_mbps[level] * interval->numerator)
			return level;
	return ARRAY_SIZE(max_fs);
}

static bool ev330_h264_level_valid(unsigned int level, u32 width, u32 height,
				   const struct v4l2_fract *interval, u32 bitrate)
{
	/* H.264 Table A-1 MaxBR for Main profile, in bits per second. */
	static const u32 max_bitrate[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 10000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 14000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 20000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 20000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 50000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 50000000,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = 135000000,
	};

	return level < ARRAY_SIZE(max_bitrate) &&
	       level >= ev330_min_level(width, height, interval) &&
	       bitrate <= max_bitrate[level];
}

static bool ev330_level_valid(u32 codec, unsigned int level, u32 width,
			      u32 height, const struct v4l2_fract *interval,
			      u32 bitrate)
{
	if (codec == V4L2_PIX_FMT_HEVC)
		return ev330_hevc_level_valid(level, width, height,
					      interval->numerator,
					      interval->denominator, bitrate);
	return ev330_h264_level_valid(level, width, height, interval, bitrate);
}

/* The caller provides 128 bytes, sufficient for the bounded SPS/PPS/IDR. */
static unsigned int ev330_parameter_sets(struct ev330_context *ctx, u8 *header)
{
	static const u8 levels[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 30,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 32,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 41,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 42,
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = 50,
	};
	struct ev330_bits b = {};
	unsigned int w = ctx->crop.width, h = ctx->crop.height;
	unsigned int zeros = 0, n = 5, i;

	ev330_put_bits(&b, 77, 8); /* Main profile */
	ev330_put_bits(&b, 0, 8); /* Constraint flags */
	ev330_put_bits(&b, levels[v4l2_ctrl_g_ctrl(ctx->level)], 8);
	ev330_put_ue(&b, 0); /* SPS id */
	ev330_put_ue(&b, 0); /* Four-bit frame_num */
	ev330_put_ue(&b, 0); /* POC type 0 */
	ev330_put_ue(&b, 6); /* Ten-bit POC */
	ev330_put_ue(&b, 1); /* One reference picture */
	ev330_put_bits(&b, 0, 1); /* No frame_num gaps */
	ev330_put_ue(&b, DIV_ROUND_UP(ev330_coded_width(ctx), 16) - 1);
	ev330_put_ue(&b, DIV_ROUND_UP(h, 16) - 1);
	ev330_put_bits(&b, 7, 3); /* Progressive, direct 8x8, cropping present */
	ev330_put_ue(&b, 0);
	ev330_put_ue(&b, (ALIGN(ev330_coded_width(ctx), 16) - w) / 2);
	ev330_put_ue(&b, 0);
	ev330_put_ue(&b, (ALIGN(h, 16) - h) / 2);
	ev330_put_bits(&b, 1, 1); /* VUI present */
	ev330_put_bits(&b, 0, 4); /* No aspect, overscan, video signal or chroma location */
	ev330_put_bits(&b, 1, 1); /* Timing present */
	ev330_put_bits(&b, ctx->interval.numerator, 32);
	ev330_put_bits(&b, ctx->interval.denominator * 2, 32);
	ev330_put_bits(&b, 1, 1); /* Fixed frame rate */
	ev330_put_bits(&b, 0, 4); /* No HRD, picture structure or bitstream restriction */
	ev330_put_bits(&b, 1, 1); /* rbsp_stop_one_bit */
	ev330_put_bits(&b, 0, -b.pos & 7);
	if (b.overflow)
		return 0;
	memcpy(header, "\0\0\0\1\x27", 5);
	for (i = 0; i < b.pos / 8; i++) {
		u8 byte = b.data[i];

		if (zeros == 2 && byte <= 3) {
			header[n++] = 3;
			zeros = 0;
		}
		header[n++] = byte;
		zeros = byte ? 0 : zeros + 1;
	}
	memcpy(header + n, ev330_pps, sizeof(ev330_pps));
	return n + sizeof(ev330_pps);
}

/* Return the Annex B slice header length, excluding the CABAC payload. */
static unsigned int ev330_slice_header(u8 *header, unsigned int qp, bool idr,
				       unsigned int frame_num, unsigned int poc)
{
	struct ev330_bits b = {};
	unsigned int zeros = 0, n = 5, i;
	int delta = (int)qp - 26;

	ev330_put_ue(&b, 0); /* first_mb_in_slice */
	ev330_put_ue(&b, idr ? 2 : 0); /* I or P slice */
	ev330_put_ue(&b, 0); /* PPS id */
	ev330_put_bits(&b, frame_num & 15, 4);
	if (idr)
		ev330_put_ue(&b, 0); /* idr_pic_id */
	ev330_put_bits(&b, poc & 1023, 10);
	if (idr) {
		ev330_put_bits(&b, 0, 2); /* IDR reference marking */
	} else {
		/* One default reference, unmodified list, sliding-window marking. */
		ev330_put_bits(&b, 0, 3);
		ev330_put_ue(&b, 0); /* cabac_init_idc */
	}
	ev330_put_ue(&b, delta <= 0 ? -2 * delta : 2 * delta - 1);
	ev330_put_ue(&b, 0); /* Deblocking enabled */
	ev330_put_ue(&b, 2); /* slice_alpha_c0_offset_div2 = -1 */
	ev330_put_ue(&b, 2); /* slice_beta_offset_div2 = -1 */
	while (b.pos & 7)
		ev330_put_bits(&b, 1, 1); /* cabac_alignment_one_bit */
	if (b.overflow)
		return 0;

	memcpy(header, "\0\0\0\1", 4);
	header[4] = idr ? 0x25 : 0x21;
	for (i = 0; i < b.pos / 8; i++) {
		u8 byte = b.data[i];

		if (zeros == 2 && byte <= 3) {
			header[n++] = 3;
			zeros = 0;
		}
		header[n++] = byte;
		zeros = byte ? 0 : zeros + 1;
	}
	return n;
}

static unsigned int ev330_hevc_headers(struct ev330_context *ctx, u8 *header,
				       unsigned int qp, bool idr)
{
	struct ev330_hevc_headers h = {
		.width = ev330_coded_width(ctx),
		.height = ev330_coded_height(ctx),
		.crop_right = ev330_coded_width(ctx) - ctx->crop.width,
		.crop_bottom = ev330_coded_height(ctx) - ctx->crop.height,
		.time_scale = ctx->interval.denominator,
		.num_units_in_tick = ctx->interval.numerator,
		.level = ev330_hevc_levels[v4l2_ctrl_g_ctrl(ctx->hevc_level)].idc,
		.qp = qp,
		.still_picture = ev330_still_picture(ctx),
		.primaries = 2,
		.transfer = 2,
		.matrix = 2,
		.full_range = ctx->color.quantization == V4L2_QUANTIZATION_FULL_RANGE,
	};
	int n, total = 0;

	if (!idr) {
		n = ev330_hevc_p(&h, ctx->gop_position * 2, header, 128);
		return n < 0 ? 0 : n;
	}
	switch (ctx->color.colorspace) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
	case V4L2_COLORSPACE_JPEG:
		h.primaries = 1;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_M:
		h.primaries = 4;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		h.primaries = 5;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		h.primaries = 6;
		break;
	case V4L2_COLORSPACE_SMPTE240M:
		h.primaries = 7;
		break;
	case V4L2_COLORSPACE_BT2020:
		h.primaries = 9;
		break;
	case V4L2_COLORSPACE_DCI_P3:
		h.primaries = 11;
		break;
	}
	switch (ctx->color.xfer_func) {
	case V4L2_XFER_FUNC_709:
		h.transfer = 1;
		break;
	case V4L2_XFER_FUNC_SMPTE240M:
		h.transfer = 7;
		break;
	case V4L2_XFER_FUNC_SRGB:
		h.transfer = 13;
		break;
	case V4L2_XFER_FUNC_NONE:
		h.transfer = 8;
		break;
	case V4L2_XFER_FUNC_SMPTE2084:
		h.transfer = 16;
		break;
	}
	switch (ctx->color.ycbcr_enc) {
	case V4L2_YCBCR_ENC_601:
		h.matrix = 6;
		break;
	case V4L2_YCBCR_ENC_709:
		h.matrix = 1;
		break;
	case V4L2_YCBCR_ENC_BT2020:
		h.matrix = 9;
		break;
	case V4L2_YCBCR_ENC_BT2020_CONST_LUM:
		h.matrix = 10;
		break;
	case V4L2_YCBCR_ENC_SMPTE240M:
		h.matrix = 7;
		break;
	}
	n = ev330_hevc_vps(&h, header, 128);
	if (n < 0)
		return 0;
	total += n;
	n = ev330_hevc_sps(&h, header + total, 128 - total);
	if (n < 0)
		return 0;
	total += n;
	n = ev330_hevc_pps(header + total, 128 - total);
	if (n < 0)
		return 0;
	total += n;
	n = ev330_hevc_idr(&h, header + total, 128 - total);
	return n < 0 ? 0 : total + n;
}

/* Return the Annex B prefix length, excluding the hardware CABAC payload. */
static unsigned int ev330_headers(struct ev330_context *ctx, u8 *header,
				  unsigned int qp, bool idr)
{
	unsigned int sets, slice;

	if (ctx->codec == V4L2_PIX_FMT_HEVC)
		return ev330_hevc_headers(ctx, header, qp, idr);
	if (!idr)
		return ev330_slice_header(header, qp, false, ctx->gop_position,
					  ctx->gop_position * 2);
	sets = ev330_parameter_sets(ctx, header);

	if (!sets)
		return 0;
	slice = ev330_slice_header(header + sets, qp, true, 0, 0);
	return slice ? sets + slice : 0;
}

static unsigned int ev330_frame_qp(struct ev330_context *ctx, bool idr,
				   bool *rate_control, bool *cbr)
{
	bool hevc = ctx->codec == V4L2_PIX_FMT_HEVC;
	struct v4l2_ctrl *i_qp = hevc ? ctx->hevc_qp : ctx->qp;
	struct v4l2_ctrl *p_qp = hevc ? ctx->hevc_p_qp : ctx->p_qp;
	struct v4l2_ctrl *minimum = hevc ? ctx->hevc_min_qp : ctx->min_qp;
	struct v4l2_ctrl *maximum = hevc ? ctx->hevc_max_qp : ctx->max_qp;
	unsigned int qp, low, high;

	/* Snapshot related controls together, including runtime changes. */
	v4l2_ctrl_lock(ctx->qp);
	*rate_control = ctx->frame_rc->cur.val;
	*cbr = *rate_control && ctx->bitrate_mode->cur.val ==
		V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
	if (atomic_xchg(&ctx->reset_rate_control, 0) ||
	    !ctx->reference_valid || !*rate_control)
		ev330_rc_init(&ctx->rate_control, ctx->bitrate->cur.val,
			      ctx->interval.numerator, ctx->interval.denominator,
			      ctx->gop->cur.val, i_qp->cur.val,
			      p_qp->cur.val);
	low = minimum->cur.val;
	high = maximum->cur.val;
	if (hevc) {
		low = max_t(unsigned int, low, idr ? ctx->hevc_i_min_qp->cur.val :
			    ctx->hevc_p_min_qp->cur.val);
		high = min_t(unsigned int, high, idr ? ctx->hevc_i_max_qp->cur.val :
			     ctx->hevc_p_max_qp->cur.val);
	}
	qp = idr ? i_qp->cur.val : p_qp->cur.val;
	if (*rate_control)
		qp = ev330_rc_qp(&ctx->rate_control, idr,
				 low, high);
	v4l2_ctrl_unlock(ctx->qp);
	return qp;
}

static void ev330_encode_work(struct work_struct *work)
{
	struct ev330_context *ctx = container_of(work, struct ev330_context, work);
	struct ev330_encoder *e = ctx->encoder;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	enum vb2_buffer_state result = VB2_BUF_STATE_ERROR;
	unsigned long completed;
	u32 status, count;
	u8 header[128];
	unsigned int qp, header_size, gop, picture_index = 0;
	bool last, idr = true, rate_control = false, cbr = false;
	bool still_picture = ev330_still_picture(ctx);
	int ret;

	/* Return extra still-picture input as ERROR without another bitstream. */
	if (atomic_read(&ctx->abort) || (still_picture && ctx->still_picture_done))
		goto finish;
	gop = v4l2_ctrl_g_ctrl(ctx->gop);
	idr = atomic_xchg(&ctx->force_keyframe, 0) || still_picture ||
		!ctx->reference_valid ||
		ctx->gop_position >= gop;
	if (idr)
		ctx->gop_position = 0;
	else
		picture_index = ctx->reference_index ^ 1;
	/* A runtime GOP change may introduce the second reconstruction buffer. */
	ret = ev330_alloc_picture(ctx, picture_index);
	if (ret)
		goto finish;
	qp = ev330_frame_qp(ctx, idr, &rate_control, &cbr);
	header_size = ev330_headers(ctx, header, qp, idr);
	if (!header_size)
		goto finish;
	ret = clk_prepare_enable(e->clock);
	if (ret)
		goto finish;
	reset_control_assert(e->reset);
	usleep_range(1000, 2000);
	ret = reset_control_deassert(e->reset);
	if (ret)
		goto gate;
	usleep_range(1000, 2000);
	/* Clear any previous interrupt before enabling the Linux IRQ line. */
	ev330_core_reset(e);
	WRITE_ONCE(e->irq_seen, false);
	enable_irq(e->irq);
	ev330_submit(ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		     vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0), qp, idr, picture_index);
	completed = wait_for_completion_timeout(&e->completion, msecs_to_jiffies(2000));
	status = readl(e->base + EV_STATUS);
	count = readl(e->base + EV_BYTES);
	/* Quiesce the bus master before returning either queue's ownership. */
	ev330_core_reset(e);
	disable_irq(e->irq);
	/* Balance the handler's extra disable, leaving the line masked. */
	if (READ_ONCE(e->irq_seen))
		enable_irq(e->irq);
	reset_control_assert(e->reset);
	usleep_range(1000, 2000);
	if (completed && !atomic_read(&ctx->abort) &&
	    !(status & (EV_BUSY | EV_OVERFLOW)) && count &&
	    count <= ctx->capture_size - EV_STREAM_OFFSET) {
		u8 *stream = vb2_plane_vaddr(&dst->vb2_buf, 0);
		u32 filler;

		dma_rmb();
		/* CAPTURE uses coherent MMAP buffers; DMA is already quiesced. */
		memcpy(stream + EV_STREAM_OFFSET - header_size, header, header_size);
		dst->vb2_buf.planes[0].data_offset = EV_STREAM_OFFSET - header_size;
		if (rate_control)
			ev330_rc_feedback(&ctx->rate_control, idr, qp, count + header_size);
		if (cbr) {
			bool hevc = ctx->codec == V4L2_PIX_FMT_HEVC;
			u32 prefix = hevc ? 6 : 5;

			filler = ev330_rc_filler(&ctx->rate_control, count + header_size,
						 ctx->capture_size - EV_STREAM_OFFSET - count,
						 prefix + 1);
			if (filler) {
				stream += EV_STREAM_OFFSET + count;
				memcpy(stream, hevc ? "\0\0\0\1\x4c\x01" :
				       "\0\0\0\1\x0c", prefix);
				memset(stream + prefix, 0xff, filler - prefix - 1);
				stream[filler - 1] = 0x80;
				count += filler;
			}
		}
		vb2_set_plane_payload(&dst->vb2_buf, 0, EV_STREAM_OFFSET + count);
		result = VB2_BUF_STATE_DONE;
	} else if (!atomic_read(&ctx->abort)) {
		dev_warn_ratelimited(e->dev, "encode failed: completion=%u status=%#x bytes=%u\n",
				     !!completed, status, count);
	}
gate:
	clk_disable_unprepare(e->clock);
finish:
	mutex_lock(&ctx->state_lock);
	last = !atomic_read(&ctx->abort) &&
		v4l2_m2m_is_last_draining_src_buf(m2m, src);
	src = v4l2_m2m_src_buf_remove(m2m);
	dst = v4l2_m2m_dst_buf_remove(m2m);
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME);
	if (result == VB2_BUF_STATE_DONE) {
		dst->flags |= idr ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
		ctx->reference_index = picture_index;
		ctx->reference_valid = true;
		ctx->gop_position++;
		if (still_picture)
			ctx->still_picture_done = true;
	} else {
		ctx->reference_valid = false;
		ctx->gop_position = 0;
	}
	src->sequence = ctx->source_sequence++;
	if (result != VB2_BUF_STATE_DONE) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->vb2_buf.planes[0].data_offset = 0;
	}
	v4l2_m2m_buf_done(src, result);
	ev330_capture_done(ctx, dst, result, last);
	mutex_unlock(&ctx->state_lock);
	v4l2_m2m_job_finish(e->m2m, m2m);
}

static void ev330_device_run(void *priv)
{
	struct ev330_context *ctx = priv;

	atomic_set(&ctx->abort, 0);
	reinit_completion(&ctx->encoder->completion);
	queue_work(system_highpri_wq, &ctx->work);
}

static void ev330_job_abort(void *priv)
{
	struct ev330_context *ctx = priv;

	atomic_set(&ctx->abort, 1);
	complete(&ctx->encoder->completion);
}

static const struct v4l2_m2m_ops ev330_m2m_ops = {
	.device_run = ev330_device_run,
	.job_abort = ev330_job_abort,
};

static int ev330_queue_setup(struct vb2_queue *q, unsigned int *count,
			     unsigned int *planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct ev330_context *ctx = vb2_get_drv_priv(q);
	unsigned int size = V4L2_TYPE_IS_OUTPUT(q->type) ?
		ctx->color.plane_fmt[0].sizeimage : ctx->capture_size;
	int ret;

	if (*planes && (*planes != 1 || sizes[0] < size))
		return -EINVAL;
	if (!V4L2_TYPE_IS_OUTPUT(q->type) &&
	    size < ev330_max_stream_size(ctx, ctx->codec))
		return -EINVAL;
	/* Reserve private storage before userspace fills CMA with its queues. */
	ret = ev330_alloc_scratch(ctx);
	if (ret)
		return ret;
	if (*planes)
		return 0;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int ev330_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);
	struct ev330_context *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	u32 size = output ? ctx->color.plane_fmt[0].sizeimage : ctx->capture_size;

	if (vb2_plane_size(vb, 0) < size || (output && vb->planes[0].data_offset) ||
	    !IS_ALIGNED(vb2_dma_contig_plane_dma_addr(vb, 0), 32))
		return -EINVAL;
	if (output) {
		u64 stride = ctx->color.plane_fmt[0].bytesperline;
		u64 y_end = (ctx->crop.top + ev330_coded_height(ctx) - 1) * stride +
			    ctx->crop.left + ev330_coded_width(ctx);
		u64 uv_end = ctx->color.height * stride +
			     (ctx->crop.top / 2 + ev330_coded_height(ctx) / 2 - 1) * stride +
			     ctx->crop.left + ev330_coded_width(ctx);

		if (y_end > size || uv_end > size)
			return -EINVAL;
		if (vb2_get_plane_payload(vb, 0) < size)
			return -EINVAL;
		if (buf->field != V4L2_FIELD_NONE && buf->field != V4L2_FIELD_ANY)
			return -EINVAL;
	} else {
		vb->planes[0].data_offset = 0;
		vb2_set_plane_payload(vb, 0, 0);
	}
	buf->field = V4L2_FIELD_NONE;
	return 0;
}

static void ev330_buf_queue(struct vb2_buffer *vb)
{
	struct ev330_context *ctx = vb2_get_drv_priv(vb->vb2_queue);

	mutex_lock(&ctx->state_lock);
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx))
		ev330_empty_last(ctx, to_vb2_v4l2_buffer(vb));
	else
		v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
	mutex_unlock(&ctx->state_lock);
}

static int ev330_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ev330_context *ctx = vb2_get_drv_priv(q);

	mutex_lock(&ctx->state_lock);
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->source_sequence = 0;
	else
		ctx->capture_sequence = 0;
	mutex_unlock(&ctx->state_lock);
	return 0;
}

static void ev330_stop_streaming(struct vb2_queue *q)
{
	struct ev330_context *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	/*
	 * The mem2mem core cancels the job first, but job_finish() wakes its
	 * waiters before it has finished accessing the mem2mem context.
	 * Wait for the worker before queue teardown can free that context.
	 */
	flush_work(&ctx->work);
	ctx->reference_valid = false;
	ctx->gop_position = 0;
	mutex_lock(&ctx->state_lock);
	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		if (ctx->fh.m2m_ctx->is_draining) {
			ctx->fh.m2m_ctx->last_src_buf = NULL;
			ev330_drain_empty(ctx);
		}
	} else {
		ctx->still_picture_done = false;
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	}
	mutex_unlock(&ctx->state_lock);
}

static const struct vb2_ops ev330_queue_ops = {
	.queue_setup = ev330_queue_setup,
	.buf_prepare = ev330_buf_prepare,
	.buf_queue = ev330_buf_queue,
	.start_streaming = ev330_start_streaming,
	.stop_streaming = ev330_stop_streaming,
};

static int ev330_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct ev330_context *ctx = priv;
	struct vb2_queue *q;
	unsigned int i;
	int ret;

	for (i = 0; i < 2; i++) {
		q = i ? dst : src;
		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
			V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		q->io_modes = VB2_MMAP | (i ? 0 : VB2_DMABUF);
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &ev330_queue_ops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->encoder->lock;
		q->dev = ctx->encoder->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int ev330_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "ev330-encoder", sizeof(cap->driver));
	strscpy(cap->card, "EV330 video encoder", sizeof(cap->card));
	return 0;
}

static int ev330_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index > (V4L2_TYPE_IS_OUTPUT(f->type) ? 0 : 1))
		return -EINVAL;
	f->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_NV12 :
		f->index ? V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	return 0;
}

static struct v4l2_ctrl *ev330_level_ctrl(struct ev330_context *ctx, u32 codec)
{
	return codec == V4L2_PIX_FMT_HEVC ? ctx->hevc_level : ctx->level;
}

/* Checks the active codec's level and rate-controlled bit rate. */
static bool ev330_configuration_valid(struct ev330_context *ctx, u32 width,
				      u32 height, const struct v4l2_fract *interval)
{
	bool valid;

	v4l2_ctrl_lock(ctx->qp);
	valid = ev330_level_valid(ctx->codec,
				  ev330_level_ctrl(ctx, ctx->codec)->cur.val,
				  width, height, interval,
				  ctx->frame_rc->cur.val ? ctx->bitrate->cur.val : 0);
	v4l2_ctrl_unlock(ctx->qp);
	return valid;
}

/* Linear NV12 uses the same 32-byte-aligned pitch for Y and UV. */
static void ev330_nv12_layout(u32 width, u32 height, u32 requested_stride,
			      u32 *stride, u32 *sizeimage)
{
	*stride = ALIGN(clamp_t(u32, requested_stride, width, EV_MAX_WIDTH), 32);
	*sizeimage = *stride * height * 3 / 2;
}

static int ev330_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct v4l2_pix_format_mplane color = *pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	u32 codec = pix->pixelformat == V4L2_PIX_FMT_HEVC ?
		V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	u32 capture_size = 0;
	int ret;

	if (!output) {
		ret = ev330_stream_size(ctx, codec, pix->plane_fmt[0].sizeimage,
					&capture_size);
		if (ret)
			return ret;
	}

	if (!output) {
		color = ctx->color;
		color.width = ev330_coded_width(ctx);
		color.height = ev330_coded_height(ctx);
	}
	if (!color.colorspace)
		color.colorspace = V4L2_COLORSPACE_SMPTE170M;
	if (!color.ycbcr_enc)
		color.ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(color.colorspace);
	if (!color.quantization)
		color.quantization =
			V4L2_MAP_QUANTIZATION_DEFAULT(false, color.colorspace,
						      color.ycbcr_enc);
	if (!color.xfer_func)
		color.xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(color.colorspace);
	memset(pix, 0, sizeof(*pix));
	pix->width = clamp_t(u32, color.width, EV_MIN_WIDTH, EV_MAX_WIDTH);
	pix->height = clamp_t(u32, color.height, EV_MIN_HEIGHT, EV_MAX_HEIGHT);
	pix->width = ALIGN(pix->width, 32);
	pix->height = ALIGN(pix->height, 8);
	pix->pixelformat = output ? V4L2_PIX_FMT_NV12 : codec;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = color.colorspace;
	pix->ycbcr_enc = color.ycbcr_enc;
	pix->quantization = color.quantization;
	pix->xfer_func = color.xfer_func;
	pix->num_planes = 1;
	if (output) {
		ev330_nv12_layout(pix->width, pix->height,
				  color.plane_fmt[0].bytesperline,
				  &pix->plane_fmt[0].bytesperline,
				  &pix->plane_fmt[0].sizeimage);
	} else {
		pix->plane_fmt[0].sizeimage = capture_size;
	}
	if (output &&
	    !ev330_configuration_valid(ctx, pix->width, pix->height, &ctx->interval))
		return -EINVAL;
	return 0;
}

static int ev330_get_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));

	f->fmt.pix_mp = ctx->color;
	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		f->fmt.pix_mp.pixelformat = ctx->codec;
		f->fmt.pix_mp.plane_fmt[0].sizeimage = ctx->capture_size;
	}
	return ev330_format(file, priv, f);
}

static void ev330_codec_controls(struct ev330_context *ctx)
{
	bool hevc = ctx->codec == V4L2_PIX_FMT_HEVC;

	v4l2_ctrl_lock(ctx->qp);
	v4l2_ctrl_activate(ctx->qp, !hevc);
	v4l2_ctrl_activate(ctx->min_qp, !hevc);
	v4l2_ctrl_activate(ctx->max_qp, !hevc);
	v4l2_ctrl_activate(ctx->p_qp, !hevc);
	v4l2_ctrl_activate(ctx->level, !hevc);
	v4l2_ctrl_activate(ctx->h264_profile, !hevc);
	v4l2_ctrl_activate(ctx->hevc_profile, hevc);
	v4l2_ctrl_activate(ctx->hevc_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_min_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_max_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_i_min_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_i_max_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_p_min_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_p_max_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_p_qp, hevc);
	v4l2_ctrl_activate(ctx->hevc_level, hevc);
	v4l2_ctrl_unlock(ctx->qp);
}

static int ev330_set_format(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct vb2_queue *q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	bool default_capture_size = !f->fmt.pix_mp.plane_fmt[0].sizeimage;
	int ret;

	if (vb2_is_busy(q) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) ||
	    (V4L2_TYPE_IS_CAPTURE(f->type) &&
	     f->fmt.pix_mp.pixelformat != ctx->codec &&
	     vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))))
		return -EBUSY;
	ret = ev330_format(file, priv, f);
	if (ret)
		return ret;
	ctx->still_picture_done = false;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ev330_free_scratch(ctx);
		ctx->color = f->fmt.pix_mp;
		ctx->crop = (struct v4l2_rect) {
			.width = ctx->color.width,
			.height = ctx->color.height,
		};
		ev330_update_default_stream_size(ctx);
	} else {
		if (ctx->codec != f->fmt.pix_mp.pixelformat) {
			ev330_free_scratch(ctx);
			ctx->codec = f->fmt.pix_mp.pixelformat;
			ctx->reference_valid = false;
			ev330_codec_controls(ctx);
		}
		ctx->capture_size = f->fmt.pix_mp.plane_fmt[0].sizeimage;
		ctx->default_capture_size = default_capture_size;
	}
	return 0;
}

static int ev330_crop_axis(s32 *origin, u32 *length, u32 bound,
			   u32 minimum, u32 alignment, u32 origin_alignment,
			   u32 coded_alignment, u32 flags)
{
	s64 requested_start = *origin;
	s64 requested_end = requested_start + *length;
	s64 start, size, available;

	start = clamp_t(s64, requested_start, 0, bound - minimum);
	if (flags & V4L2_SEL_FLAG_LE)
		start = ALIGN(start, origin_alignment);
	else
		start = round_down(start, origin_alignment);

	available = round_down(bound - start, coded_alignment);
	if (flags & V4L2_SEL_FLAG_LE) {
		size = min_t(s64, requested_end - start, available);
		size = round_down(max_t(s64, size, 0), alignment);
	} else if (flags & V4L2_SEL_FLAG_GE) {
		/* Moving the origin can make room for the coded right/bottom edge. */
		for (;;) {
			size = ALIGN(max_t(s64, requested_end - start, minimum), alignment);
			if (start + ALIGN(size, coded_alignment) <= bound || !start)
				break;
			start -= origin_alignment;
		}
	} else {
		size = clamp_t(s64, *length, minimum, available);
		size = round_down(size, alignment);
	}

	if (size < minimum || start + ALIGN(size, coded_alignment) > bound ||
	    ((flags & V4L2_SEL_FLAG_LE) &&
	     (start < requested_start || start + size > requested_end)) ||
	    ((flags & V4L2_SEL_FLAG_GE) &&
	     (start > requested_start || start + size < requested_end)))
		return -ERANGE;

	*origin = start;
	*length = size;
	return 0;
}

static int ev330_get_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect) {
			.width = ctx->color.width,
			.height = ctx->color.height,
		};
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int ev330_set_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct v4l2_rect crop = s->r;
	int ret;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP ||
	    s->flags & ~(V4L2_SEL_FLAG_LE | V4L2_SEL_FLAG_GE))
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	/* Both NV12 plane origins must retain 32-byte DMA alignment. */
	ret = ev330_crop_axis(&crop.left, &crop.width, ctx->color.width,
			      EV_MIN_WIDTH, 2, 32, 32, s->flags);
	if (ret)
		return ret;
	ret = ev330_crop_axis(&crop.top, &crop.height, ctx->color.height,
			      EV_MIN_HEIGHT, 2, 2, 8, s->flags);
	if (ret)
		return ret;
	if (!ev330_configuration_valid(ctx, ALIGN(crop.width, 32),
				       ALIGN(crop.height, 8), &ctx->interval))
		return -EINVAL;

	ev330_free_scratch(ctx);
	ctx->crop = crop;
	ctx->reference_valid = false;
	ctx->still_picture_done = false;
	ev330_update_default_stream_size(ctx);
	s->r = crop;
	return 0;
}

static int ev330_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_NV12 &&
			 f->pixel_format != V4L2_PIX_FMT_H264 &&
			 f->pixel_format != V4L2_PIX_FMT_HEVC))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = EV_MIN_WIDTH;
	f->stepwise.max_width = EV_MAX_WIDTH;
	/* Visible sizes; S_FMT still aligns the source buffer allocation. */
	f->stepwise.step_width = 2;
	f->stepwise.min_height = EV_MIN_HEIGHT;
	f->stepwise.max_height = EV_MAX_HEIGHT;
	f->stepwise.step_height = 2;
	return 0;
}

static int ev330_get_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;
	memset(&parm->parm, 0, sizeof(parm->parm));
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe = ctx->interval;
	return 0;
}

static int ev330_set_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct v4l2_fract interval = parm->parm.output.timeperframe;
	unsigned int divisor;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;
	/* Keep the SPS interval stable while queued frames can be processed. */
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	if (!interval.numerator || !interval.denominator) {
		interval.numerator = 1;
		interval.denominator = 25;
	}
	divisor = gcd(interval.numerator, interval.denominator);
	interval.numerator /= divisor;
	interval.denominator /= divisor;
	/* Progressive H.264 timing uses two clock ticks per frame. */
	if (interval.denominator > U32_MAX / 2 ||
	    !ev330_configuration_valid(ctx, ev330_coded_width(ctx),
				       ev330_coded_height(ctx), &interval))
		return -EINVAL;
	ctx->interval = interval;
	return ev330_get_parm(file, priv, parm);
}

static int ev330_streamon(struct file *file, void *priv,
			  enum v4l2_buf_type type)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	/* CAPTURE may be selected before the corresponding raw OUTPUT format. */
	if (!ev330_configuration_valid(ctx, ev330_coded_width(ctx),
				       ev330_coded_height(ctx), &ctx->interval))
		return -EINVAL;

	/* start_streaming may be deferred until a buffer arrives after STOP. */
	if (!vb2_is_streaming(v4l2_m2m_get_vq(m2m, type))) {
		mutex_lock(&ctx->state_lock);
		v4l2_m2m_clear_state(m2m);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
		mutex_unlock(&ctx->state_lock);
	}
	return v4l2_m2m_streamon(file, m2m, type);
}

static int ev330_encoder_cmd(struct file *file, void *priv,
			     struct v4l2_encoder_cmd *cmd)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return 0;
	mutex_lock(&ctx->state_lock);
	if (m2m->is_draining) {
		ret = -EBUSY;
	} else if (cmd->cmd == V4L2_ENC_CMD_STOP) {
		if (!v4l2_m2m_has_stopped(m2m)) {
			m2m->last_src_buf = v4l2_m2m_last_src_buf(m2m);
			m2m->is_draining = true;
			if (!m2m->last_src_buf)
				ev330_drain_empty(ctx);
		}
	} else {
		if (v4l2_m2m_has_stopped(m2m))
			atomic_set(&ctx->force_keyframe, 1);
		v4l2_m2m_clear_state(m2m);
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
	}
	mutex_unlock(&ctx->state_lock);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}

static int ev330_subscribe_event(struct v4l2_fh *fh,
				 const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops ev330_ioctl_ops = {
	.vidioc_querycap = ev330_querycap,
	.vidioc_enum_fmt_vid_cap = ev330_enum_fmt,
	.vidioc_enum_fmt_vid_out = ev330_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = ev330_get_format,
	.vidioc_g_fmt_vid_out_mplane = ev330_get_format,
	.vidioc_try_fmt_vid_cap_mplane = ev330_format,
	.vidioc_try_fmt_vid_out_mplane = ev330_format,
	.vidioc_s_fmt_vid_cap_mplane = ev330_set_format,
	.vidioc_s_fmt_vid_out_mplane = ev330_set_format,
	.vidioc_enum_framesizes = ev330_enum_framesizes,
	.vidioc_g_selection = ev330_get_selection,
	.vidioc_s_selection = ev330_set_selection,
	.vidioc_g_parm = ev330_get_parm,
	.vidioc_s_parm = ev330_set_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = ev330_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = ev330_encoder_cmd,
	.vidioc_subscribe_event = ev330_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static bool ev330_hevc_qp_valid(int min_qp, int max_qp, int i_min_qp, int i_max_qp,
				int p_min_qp, int p_max_qp, int i_qp, int p_qp)
{
	return i_qp >= max(min_qp, i_min_qp) && i_qp <= min(max_qp, i_max_qp) &&
	       p_qp >= max(min_qp, p_min_qp) && p_qp <= min(max_qp, p_max_qp);
}

/*
 * A level control is checked against its own codec, which lets a client set
 * it before selecting that codec. Rate controls are checked against the
 * active codec's level.
 */
static int ev330_try_level_ctrl(struct ev330_context *ctx, struct v4l2_ctrl *ctrl)
{
	u32 codec = ctx->codec;
	struct v4l2_ctrl *level;
	u32 bitrate;
	bool rc;

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_LEVEL)
		codec = V4L2_PIX_FMT_H264;
	else if (ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_LEVEL)
		codec = V4L2_PIX_FMT_HEVC;
	level = ev330_level_ctrl(ctx, codec);
	bitrate = ctrl == ctx->bitrate ? ctrl->val : ctx->bitrate->cur.val;
	rc = ctrl == ctx->frame_rc ? ctrl->val : ctx->frame_rc->cur.val;

	return ev330_level_valid(codec, ctrl == level ? ctrl->val : level->cur.val,
				 ev330_coded_width(ctx), ev330_coded_height(ctx),
				 &ctx->interval, rc ? bitrate : 0) ? 0 : -EINVAL;
}

static int ev330_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ev330_context *ctx = container_of(ctrl->handler,
					       struct ev330_context, controls);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_LEVEL ||
	    ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_LEVEL ||
	    ctrl->id == V4L2_CID_MPEG_VIDEO_BITRATE ||
	    ctrl->id == V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE)
		return ev330_try_level_ctrl(ctx, ctrl);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP)
		return ev330_hevc_qp_valid(ctx->hevc_min_qp->val, ctx->hevc_max_qp->val,
					   ctx->hevc_i_min_qp->val, ctx->hevc_i_max_qp->val,
					   ctx->hevc_p_min_qp->val, ctx->hevc_p_max_qp->val,
					   ctx->hevc_qp->val, ctx->hevc_p_qp->val) ? 0 : -EINVAL;
	if (ctrl->id != V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP)
		return 0;

	if (ctx->qp->val < ctx->min_qp->val || ctx->qp->val > ctx->max_qp->val ||
	    ctx->p_qp->val < ctx->min_qp->val || ctx->p_qp->val > ctx->max_qp->val)
		return -EINVAL;
	return 0;
}

static int ev330_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ev330_context *ctx = container_of(ctrl->handler,
					       struct ev330_context, controls);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_PROFILE) {
		struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

		if (m2m && (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
			    vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)) ||
			    v4l2_m2m_num_src_bufs_ready(m2m)))
			return -EBUSY;
		ctx->still_picture_done = false;
		atomic_set(&ctx->force_keyframe, 1);
	}

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME ||
	    ctrl->id == V4L2_CID_MPEG_VIDEO_H264_LEVEL ||
	    ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_LEVEL)
		atomic_set(&ctx->force_keyframe, 1);
	else
		atomic_set(&ctx->reset_rate_control, 1);
	return 0;
}

static const struct v4l2_ctrl_ops ev330_ctrl_ops = {
	.s_ctrl = ev330_set_ctrl,
	.try_ctrl = ev330_try_ctrl,
};

static const struct v4l2_ctrl_config ev330_level_control = {
	.ops = &ev330_ctrl_ops,
	.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
	.min = V4L2_MPEG_VIDEO_H264_LEVEL_3_0,
	.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_0,
	.def = V4L2_MPEG_VIDEO_H264_LEVEL_5_0,
};

static const struct v4l2_ctrl_config ev330_hevc_level_control = {
	.ops = &ev330_ctrl_ops,
	.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
	.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
	.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5,
	.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_5,
};

static int ev330_open(struct file *file)
{
	struct ev330_encoder *e = video_drvdata(file);
	struct ev330_context *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->encoder = e;
	ctx->codec = V4L2_PIX_FMT_H264;
	ctx->interval.numerator = 1;
	ctx->interval.denominator = 25;
	ctx->color.width = 640;
	ctx->color.height = 360;
	ctx->crop.width = ctx->color.width;
	ctx->crop.height = ctx->color.height;
	ctx->color.plane_fmt[0].bytesperline = 640;
	ctx->color.plane_fmt[0].sizeimage = 640 * 360 * 3 / 2;
	ctx->capture_size = ev330_max_stream_size(ctx, ctx->codec);
	ctx->default_capture_size = true;
	INIT_WORK(&ctx->work, ev330_encode_work);
	mutex_init(&ctx->state_lock);
	v4l2_fh_init(&ctx->fh, &e->video);
	file->private_data = &ctx->fh;
	v4l2_ctrl_handler_init(&ctx->controls, 20);
	v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
			  1, 1, 1, 1);
	ctx->h264_profile =
		v4l2_ctrl_new_std_menu(&ctx->controls, NULL,
				       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
				       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE),
				       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
	ctx->level = v4l2_ctrl_new_custom(&ctx->controls, &ev330_level_control, NULL);
	ctx->gop = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
				     V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 256, 1, 25);
	v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	ctx->qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
				    V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
				    0, 51, 1, 25);
	ctx->min_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
					0, 51, 1, 0);
	ctx->max_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
					0, 51, 1, 51);
	ctx->p_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
				      0, 51, 1, 25);
	ctx->hevc_profile =
		v4l2_ctrl_new_std_menu(&ctx->controls, &ev330_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
				       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE,
				       0, V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	ctx->hevc_level = v4l2_ctrl_new_custom(&ctx->controls,
					       &ev330_hevc_level_control, NULL);
	ctx->hevc_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					 V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP,
					 0, 51, 1, 25);
	ctx->hevc_min_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					     V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP,
					     0, 51, 1, 0);
	ctx->hevc_max_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					     V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
					     0, 51, 1, 51);
	ctx->hevc_p_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					   V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP,
					   0, 51, 1, 25);
	ctx->hevc_i_min_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_MIN_QP,
					       0, 51, 1, 0);
	ctx->hevc_i_max_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_MAX_QP,
					       0, 51, 1, 51);
	ctx->hevc_p_min_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_MIN_QP,
					       0, 51, 1, 0);
	ctx->hevc_p_max_qp = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					       V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_MAX_QP,
					       0, 51, 1, 51);
	ctx->bitrate = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					 V4L2_CID_MPEG_VIDEO_BITRATE,
					 10000, 50000000, 1, 2000000);
	ctx->frame_rc = v4l2_ctrl_new_std(&ctx->controls, &ev330_ctrl_ops,
					  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
					  0, 1, 1, 1);
	ctx->bitrate_mode =
		v4l2_ctrl_new_std_menu(&ctx->controls, &ev330_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	ctx->fh.ctrl_handler = &ctx->controls;
	ret = ctx->controls.error;
	if (ret)
		goto free_context;
	v4l2_ctrl_cluster(4, &ctx->qp);
	v4l2_ctrl_cluster(8, &ctx->hevc_qp);
	ev330_codec_controls(ctx);
	mutex_lock(&e->lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(e->m2m, ctx, ev330_queue_init);
	mutex_unlock(&e->lock);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_context;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
free_context:
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int ev330_release(struct file *file)
{
	struct ev330_context *ctx = ev330_context(file_to_v4l2_fh(file));

	mutex_lock(&ctx->encoder->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	flush_work(&ctx->work);
	ev330_free_scratch(ctx);
	mutex_unlock(&ctx->encoder->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->controls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations ev330_fops = {
	.owner = THIS_MODULE,
	.open = ev330_open,
	.release = ev330_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int ev330_encoder_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_encoder *e;
	int ret;

	e = devm_kzalloc(dev, sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;
	e->dev = dev;
	e->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(e->base))
		return PTR_ERR(e->base);
	e->clock = devm_clk_get(dev, NULL);
	if (IS_ERR(e->clock))
		return dev_err_probe(dev, PTR_ERR(e->clock), "clock\n");
	e->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(e->reset))
		return dev_err_probe(dev, PTR_ERR(e->reset), "reset\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	init_completion(&e->completion);
	mutex_init(&e->lock);
	e->irq = platform_get_irq(pdev, 0);
	if (e->irq < 0)
		return e->irq;
	ret = devm_request_irq(dev, e->irq, ev330_encoder_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), e);
	if (ret)
		return ret;
	ret = v4l2_device_register(dev, &e->v4l2);
	if (ret)
		return ret;
	e->m2m = v4l2_m2m_init(&ev330_m2m_ops);
	if (IS_ERR(e->m2m)) {
		ret = PTR_ERR(e->m2m);
		goto unregister;
	}
	strscpy(e->video.name, "ev330-encoder", sizeof(e->video.name));
	e->video.fops = &ev330_fops;
	e->video.ioctl_ops = &ev330_ioctl_ops;
	e->video.lock = &e->lock;
	e->video.v4l2_dev = &e->v4l2;
	e->video.release = video_device_release_empty;
	e->video.vfl_dir = VFL_DIR_M2M;
	e->video.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&e->video, e);
	ret = video_register_device(&e->video, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto release_m2m;
	platform_set_drvdata(pdev, e);
	return 0;
release_m2m:
	v4l2_m2m_release(e->m2m);
unregister:
	v4l2_device_unregister(&e->v4l2);
	return ret;
}

static const struct of_device_id ev330_encoder_match[] = {
	{ .compatible = "anyka,ak3918ev330-encoder" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_encoder_match);

static void ev330_encoder_shutdown(struct platform_device *pdev)
{
	struct ev330_encoder *e = platform_get_drvdata(pdev);

	/* Keep contexts alive while waiting for the last job to quiesce DMA. */
	mutex_lock(&e->lock);
	v4l2_m2m_suspend(e->m2m);
	mutex_unlock(&e->lock);
}

static struct platform_driver ev330_encoder_driver = {
	.probe = ev330_encoder_probe,
	.shutdown = ev330_encoder_shutdown,
	.driver = {
		.name = "ev330-encoder",
		.of_match_table = ev330_encoder_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(ev330_encoder_driver);
MODULE_DESCRIPTION("Anyka EV330 H.264 and HEVC encoder");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_VIDEO_ANYKA_EV330_ENCODER_KUNIT_TEST)
#include "ev330-encoder-kunit.c"
#endif
