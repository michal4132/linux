// SPDX-License-Identifier: GPL-2.0-only
/* AK3918EV330 MIPI0 receiver, ISP and dual-channel capture. */
#include <linux/anyka-ev330-isp.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/workqueue.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-vmalloc.h>
#include <media/videobuf2-dma-contig.h>

#include "ev330-isp-table.h"

#define EV_YUV_WIDTH	640
#define EV_YUV_HEIGHT	360
#define EV_MIN_WIDTH	64
#define EV_MIN_HEIGHT	64
#define EV_YUV_SIZE	(EV_YUV_WIDTH * EV_YUV_HEIGHT * 3 / 2)

#define EV_WIDTH	2304
#define EV_HEIGHT	1296
#define EV_PACKED_SIZE	(EV_WIDTH * EV_HEIGHT * 10 / 8)
#define EV_IMAGE_SIZE	(EV_WIDTH * EV_HEIGHT * 2)
/* RAW upload also writes a 320-byte trailer; never DMA into user buffers. */
#define EV_DMA_SIZE	SZ_4M
#define EV_TABLE_SIZE	SZ_32K
/* Shared 0x12c0-byte statistics destination before ISP workspace at 0x4000. */
#define EV_STATS_OFFSET	0x2000
#define EV_STATUS	0x10
#define EV_IRQ_ENABLE	0x14
#define EV_FRAME_DONE	BIT(0)
#define EV_TABLE_DONE	BIT(15)
#define EV_IRQ_MASK	(EV_FRAME_DONE | EV_TABLE_DONE)

struct ev330_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct ev330_csi;

struct ev330_channel {
	u16 addresses[2][3];
	u16 scale;
	u16 dimensions;
	u8 enable_bit;
	u8 status_bit;
	u8 index_shift;
	u8 nv12_bit;
};

static const struct ev330_channel ev330_channels[] = {
	{
		.addresses = { { 0xe04, 0xe08, 0xe0c }, { 0x7c, 0x88, 0x94 } },
		.scale = 0xd8c, .dimensions = 0xd90,
		.enable_bit = 31, .status_bit = 1, .index_shift = 22, .nv12_bit = 10,
	}, {
		.addresses = { { 0xe10, 0xe14, 0xe18 }, { 0xa0, 0xac, 0xb8 } },
		.scale = 0xd94, .dimensions = 0xd98,
		.enable_bit = 27, .status_bit = 2, .index_shift = 20, .nv12_bit = 11,
	},
};

struct ev330_capture {
	struct ev330_csi *csi;
	const struct ev330_channel *channel;
	unsigned int id;
	struct completion stopped;
	bool stopping;
	unsigned int drain_frames;
	struct video_device video;
	struct media_pad pad;
	struct vb2_queue queue;
	struct v4l2_pix_format format;
	struct list_head buffers;
	bool streaming;
	bool pipeline_started;
	bool yuv;
	bool nv12;
	struct ev330_buffer *active[2];
	struct ev330_buffer *pending[2];
	u32 sequence;
	u64 timestamp;
};

struct ev330_processing {
	struct v4l2_subdev sd;
	struct media_pad pads[2];
	struct ev330_csi *csi;
	bool scaler;
	unsigned int id;
	bool initialized;
};

struct ev330_csi {
	struct v4l2_ctrl_handler controls;
	u32 stats[EV330_FRAME_STATS_WORDS];
	bool stats_ready;
	bool controls_dirty;
	u32 enables, red_gain, blue_gain;
	int brightness, contrast, saturation;
	bool monochrome;
	struct ev330_capture capture[2];
	struct ev330_processing processing;
	struct ev330_processing resizer[2];
	struct media_pipeline pipe;
	struct v4l2_rect crop;
	unsigned int stream_count;
	u32 format_bits;
	bool yuv;
	bool failed;
	/* Subdevice state lock; also protects config_locked. */
	struct mutex format_lock;
	bool config_locked;
	struct device *dev;
	void __iomem *isp;
	void __iomem *phy;
	struct clk_bulk_data clocks[3];
	struct reset_control *mipi_reset;
	struct reset_control *isp_reset;
	int irq;
	struct media_device media;
	struct v4l2_device v4l2;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	unsigned int sensor_pad;
	struct mutex lock; /* Serializes ioctls and sensor binding. */
	spinlock_t buffers_lock; /* Protects the pending queue and stream state. */
	struct work_struct work;
	struct completion table_done;
	struct completion frame_done;
	bool powered;
	bool sensor_streaming;
	bool disconnected;
	bool yuv_ready;
	bool updating;
	u32 slot_mask;
	u8 *frame;
	u32 *table;
	size_t frame_size;
	dma_addr_t frame_dma;
	dma_addr_t table_dma;
};

static void ev330_bus_format(struct v4l2_mbus_framefmt *fmt, u32 code)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = EV_WIDTH,
		.height = EV_HEIGHT,
		.code = code,
		.field = V4L2_FIELD_NONE,
		.colorspace = code == MEDIA_BUS_FMT_SBGGR10_1X10 ?
			V4L2_COLORSPACE_RAW : V4L2_COLORSPACE_SMPTE170M,
		.quantization = code == MEDIA_BUS_FMT_SBGGR10_1X10 ?
			V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE,
		.xfer_func = code == MEDIA_BUS_FMT_SBGGR10_1X10 ?
			V4L2_XFER_FUNC_NONE : V4L2_XFER_FUNC_709,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
	};
}

static int ev330_subdev_init_state(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);
	u32 code = proc->scaler && proc->id ? MEDIA_BUS_FMT_YUV8_1X24 :
		MEDIA_BUS_FMT_SBGGR10_1X10;

	ev330_bus_format(v4l2_subdev_state_get_format(state, 0), code);
	ev330_bus_format(v4l2_subdev_state_get_format(state, 1), code);
	if (!proc->scaler)
		*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect) {
			.width = EV_WIDTH, .height = EV_HEIGHT,
		};
	if (proc->scaler && proc->id) {
		v4l2_subdev_state_get_format(state, 1)->width = EV_YUV_WIDTH;
		v4l2_subdev_state_get_format(state, 1)->height = EV_YUV_HEIGHT;
	}
	return 0;
}

static int ev330_subdev_set_fmt(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *fmt)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);
	u32 width = fmt->format.width, height = fmt->format.height;
	u32 code = fmt->format.code;

	if (fmt->pad > 1 || fmt->stream)
		return -EINVAL;
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && proc->csi->config_locked)
		return -EBUSY;
	if (proc->scaler && proc->id)
		code = MEDIA_BUS_FMT_YUV8_1X24;
	else if (!proc->scaler && !fmt->pad)
		code = MEDIA_BUS_FMT_SBGGR10_1X10;
	else if (proc->scaler && fmt->pad)
		code = v4l2_subdev_state_get_format(state, 0)->code;
	else if (code != MEDIA_BUS_FMT_YUV8_1X24)
		code = MEDIA_BUS_FMT_SBGGR10_1X10;

	ev330_bus_format(&fmt->format, code);
	if (proc->scaler && code == MEDIA_BUS_FMT_YUV8_1X24) {
		struct v4l2_mbus_framefmt *sink = v4l2_subdev_state_get_format(state, 0);
		u32 max_width = fmt->pad ? sink->width : EV_WIDTH;
		u32 max_height = fmt->pad ? sink->height : EV_HEIGHT;

		v4l_bound_align_image(&width, EV_MIN_WIDTH, max_width, 4,
				      &height, EV_MIN_HEIGHT, max_height, 1, 0);
		fmt->format.width = width;
		fmt->format.height = height;
	} else if (!proc->scaler) {
		struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

		if (!fmt->pad || code == MEDIA_BUS_FMT_SBGGR10_1X10)
			*crop = (struct v4l2_rect) {
				.width = EV_WIDTH, .height = EV_HEIGHT,
			};
		if (fmt->pad) {
			fmt->format.width = crop->width;
			fmt->format.height = crop->height;
		}
	}
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	if (!fmt->pad)
		*v4l2_subdev_state_get_format(state, 1) = fmt->format;
	return 0;
}

static int ev330_subdev_enum_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);

	if (code->pad > 1 || code->stream)
		return -EINVAL;
	if (proc->scaler && proc->id) {
		if (code->index)
			return -EINVAL;
		code->code = MEDIA_BUS_FMT_YUV8_1X24;
	} else if ((!proc->scaler && !code->pad) || (proc->scaler && code->pad)) {
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state, 0)->code;
	} else {
		if (code->index > 1)
			return -EINVAL;
		code->code = code->index ? MEDIA_BUS_FMT_YUV8_1X24 :
			MEDIA_BUS_FMT_SBGGR10_1X10;
	}
	return 0;
}

static int ev330_subdev_enum_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *size)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);
	struct v4l2_mbus_framefmt *sink;

	if (size->index || size->pad > 1 || size->stream)
		return -EINVAL;
	sink = v4l2_subdev_state_get_format(state, 0);
	if (size->code != MEDIA_BUS_FMT_SBGGR10_1X10 &&
	    size->code != MEDIA_BUS_FMT_YUV8_1X24)
		return -EINVAL;
	if ((proc->scaler && proc->id && size->code != MEDIA_BUS_FMT_YUV8_1X24) ||
	    (!proc->scaler && !size->pad && size->code != MEDIA_BUS_FMT_SBGGR10_1X10) ||
	    (proc->scaler && size->pad && size->code != sink->code))
		return -EINVAL;
	size->min_width = EV_WIDTH;
	size->max_width = EV_WIDTH;
	size->min_height = EV_HEIGHT;
	size->max_height = EV_HEIGHT;
	if (proc->scaler && size->code == MEDIA_BUS_FMT_YUV8_1X24) {
		size->min_width = EV_MIN_WIDTH;
		size->min_height = EV_MIN_HEIGHT;
		if (size->pad) {
			size->max_width = sink->width;
			size->max_height = sink->height;
		}
	} else if (!proc->scaler && size->pad) {
		struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

		if (size->code == MEDIA_BUS_FMT_YUV8_1X24) {
			size->min_width = crop->width;
			size->max_width = crop->width;
			size->min_height = crop->height;
			size->max_height = crop->height;
		}
	}
	return 0;
}

static int ev330_get_selection(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);

	if (proc->scaler || sel->pad || sel->stream)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = EV_WIDTH, .height = EV_HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static int ev330_set_selection(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	struct ev330_processing *proc = container_of(sd, struct ev330_processing, sd);
	struct v4l2_mbus_framefmt *source;
	struct v4l2_rect crop = sel->r;

	if (proc->scaler || sel->pad || sel->stream ||
	    (sel->flags & ~(V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE)) ||
	    sel->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (sel->which == V4L2_SUBDEV_FORMAT_ACTIVE && proc->csi->config_locked)
		return -EBUSY;
	source = v4l2_subdev_state_get_format(state, 1);
	if (source->code == MEDIA_BUS_FMT_SBGGR10_1X10) {
		/* RAW upload retains its full-frame layout and unpacking path. */
		crop = (struct v4l2_rect) { .width = EV_WIDTH, .height = EV_HEIGHT };
	} else {
		crop.width = clamp(crop.width, EV_MIN_WIDTH, EV_WIDTH);
		crop.height = clamp(crop.height, EV_MIN_HEIGHT, EV_HEIGHT);
		if (sel->flags & V4L2_SEL_FLAG_GE) {
			crop.width = ALIGN(crop.width, 16);
			crop.height = ALIGN(crop.height, 2);
		} else {
			if (!(sel->flags & V4L2_SEL_FLAG_LE))
				crop.width += 7;
			crop.width &= ~15;
			crop.height &= ~1;
		}
		/* Keep the sensor's Bayer phase at the cropped origin. */
		crop.left = clamp_t(s32, crop.left, 0, EV_WIDTH - crop.width) & ~1;
		crop.top = clamp_t(s32, crop.top, 0, EV_HEIGHT - crop.height) & ~1;
	}
	if (((sel->flags & V4L2_SEL_FLAG_GE) &&
	     (crop.width < sel->r.width || crop.height < sel->r.height)) ||
	    ((sel->flags & V4L2_SEL_FLAG_LE) &&
	     (crop.width > sel->r.width || crop.height > sel->r.height)))
		return -ERANGE;
	*v4l2_subdev_state_get_crop(state, 0) = crop;
	source->width = crop.width;
	source->height = crop.height;
	sel->r = crop;
	return 0;
}

static const struct v4l2_subdev_pad_ops ev330_subdev_pad_ops = {
	.enum_mbus_code = ev330_subdev_enum_code,
	.enum_frame_size = ev330_subdev_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ev330_subdev_set_fmt,
	.get_selection = ev330_get_selection,
	.set_selection = ev330_set_selection,
};

static const struct v4l2_subdev_ops ev330_subdev_ops = {
	.pad = &ev330_subdev_pad_ops,
};

static const struct v4l2_subdev_internal_ops ev330_subdev_internal_ops = {
	.init_state = ev330_subdev_init_state,
};

static const struct media_entity_operations ev330_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int ev330_capture_link_validate(struct media_link *link)
{
	struct video_device *video = media_entity_to_video_device(link->sink->entity);
	struct ev330_capture *cap = video_get_drvdata(video);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(link->source->entity);
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	fmt = v4l2_subdev_state_get_format(state, link->source->index);
	if (fmt->width != cap->format.width || fmt->height != cap->format.height ||
	    fmt->code != (cap->yuv ? MEDIA_BUS_FMT_YUV8_1X24 : MEDIA_BUS_FMT_SBGGR10_1X10))
		ret = -EPIPE;
	v4l2_subdev_unlock_state(state);
	return ret;
}

static const struct media_entity_operations ev330_capture_entity_ops = {
	.link_validate = ev330_capture_link_validate,
};

static void ev330_yuv_refill(struct ev330_csi *csi);

static int ev330_set_control(struct v4l2_ctrl *ctrl)
{
	struct ev330_csi *csi = container_of(ctrl->handler, struct ev330_csi, controls);
	unsigned long flags;

	spin_lock_irqsave(&csi->buffers_lock, flags);
	switch (ctrl->id) {
	case V4L2_CID_BRIGHTNESS:
		csi->brightness = ctrl->val;
		break;
	case V4L2_CID_CONTRAST:
		csi->contrast = ctrl->val;
		break;
	case V4L2_CID_SATURATION:
		csi->saturation = ctrl->val;
		break;
	case V4L2_CID_COLORFX:
		csi->monochrome = ctrl->val == V4L2_COLORFX_BW;
		break;
	case V4L2_CID_SHARPNESS:
		csi->enables = u32_replace_bits(csi->enables, ctrl->val, BIT(18));
		break;
	case V4L2_CID_HFLIP:
		csi->enables = u32_replace_bits(csi->enables, ctrl->val, BIT(25));
		break;
	case V4L2_CID_VFLIP:
		csi->enables = u32_replace_bits(csi->enables, ctrl->val, BIT(26));
		break;
	case V4L2_CID_RED_BALANCE:
		csi->red_gain = ctrl->val;
		break;
	case V4L2_CID_BLUE_BALANCE:
		csi->blue_gain = ctrl->val;
		break;
	}
	csi->controls_dirty = true;
	ev330_yuv_refill(csi);
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	return 0;
}

static int ev330_get_stats(struct v4l2_ctrl *ctrl)
{
	struct ev330_csi *csi = container_of(ctrl->handler, struct ev330_csi, controls);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&csi->buffers_lock, flags);
	if (csi->yuv_ready && csi->stats_ready)
		memcpy(ctrl->p_new.p_u32, csi->stats, sizeof(csi->stats));
	else
		ret = -EAGAIN;
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	return ret;
}

static const struct v4l2_ctrl_ops ev330_image_ops = {
	.s_ctrl = ev330_set_control,
	.g_volatile_ctrl = ev330_get_stats,
};

static const struct v4l2_ctrl_config ev330_stats_control = {
	.ops = &ev330_image_ops,
	.id = V4L2_CID_EV330_FRAME_STATS,
	.name = "EV330 Frame Statistics",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0, .max = U32_MAX, .step = 1,
	.dims = { EV330_FRAME_STATS_WORDS },
	.flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
};

static int ev330_init_controls(struct ev330_csi *csi)
{
	struct v4l2_ctrl_handler *hdl = &csi->controls;
	const struct v4l2_ctrl_ops *ops = &ev330_image_ops;

	v4l2_ctrl_handler_init(hdl, 10);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BRIGHTNESS, -64, 64, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_CONTRAST, 32, 96, 1, 64);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_SATURATION, 0, 128, 1, 64);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_SHARPNESS, 0, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_COLORFX, V4L2_COLORFX_BW,
			       0, V4L2_COLORFX_NONE);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_RED_BALANCE, 128, 1024, 1, 256);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BLUE_BALANCE, 128, 1024, 1, 256);
	v4l2_ctrl_new_custom(hdl, &ev330_stats_control, NULL);
	return hdl->error ?: v4l2_ctrl_handler_setup(hdl);
}

static int ev330_register_processing(struct ev330_csi *csi,
				     struct ev330_processing *proc, bool scaler)
{
	struct v4l2_subdev *sd = &proc->sd;
	int ret;

	proc->csi = csi;
	proc->scaler = scaler;
	v4l2_subdev_init(sd, &ev330_subdev_ops);
	sd->owner = THIS_MODULE;
	sd->dev = csi->dev;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->internal_ops = &ev330_subdev_internal_ops;
	sd->state_lock = &csi->format_lock;
	if (!scaler)
		sd->ctrl_handler = &csi->controls;
	sd->entity.function = scaler ? MEDIA_ENT_F_PROC_VIDEO_SCALER :
		MEDIA_ENT_F_PROC_VIDEO_ISP;
	sd->entity.ops = &ev330_subdev_entity_ops;
	strscpy(sd->name, !scaler ? "ev330-isp" : proc->id ?
		"ev330-resizer-sub" : "ev330-resizer-main", sizeof(sd->name));
	proc->pads[0].flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	proc->pads[1].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 2, proc->pads);
	if (ret)
		return ret;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret) {
		media_entity_cleanup(&sd->entity);
		return ret;
	}
	proc->initialized = true;
	return v4l2_device_register_subdev(&csi->v4l2, sd);
}

static void ev330_cleanup_processing(struct ev330_processing *proc)
{
	if (!proc->initialized)
		return;
	v4l2_subdev_cleanup(&proc->sd);
	media_entity_cleanup(&proc->sd.entity);
}

/* Called with buffers_lock held; one table transaction serves both outputs. */
static void ev330_yuv_refill(struct ev330_csi *csi)
{
	unsigned int id, slot;
	u32 schedule = 0;
	bool changed = false;

	if (csi->updating || !csi->yuv_ready || csi->failed)
		return;
	for (id = 0; id < ARRAY_SIZE(csi->capture); id++) {
		struct ev330_capture *cap = &csi->capture[id];
		unsigned int pixels = cap->format.width * cap->format.height;

		if (!cap->streaming || cap->stopping)
			continue;
		for (slot = 0; slot < 2; slot++) {
			const u16 *offset = cap->channel->addresses[slot];
			struct ev330_buffer *buf;
			dma_addr_t address;

			if (cap->active[slot] || cap->pending[slot] || list_empty(&cap->buffers))
				continue;
			buf = list_first_entry(&cap->buffers, struct ev330_buffer, list);
			list_del(&buf->list);
			cap->pending[slot] = buf;
			address = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
			csi->table[offset[0] / 4] = address;
			csi->table[offset[1] / 4] = address + pixels;
			csi->table[offset[2] / 4] = address + pixels * 5 / 4;
			changed = true;
		}
		/* With no slots enabled, a scheduled channel can still write slot 0. */
		if (cap->active[0] || cap->active[1] || cap->pending[0] || cap->pending[1])
			schedule |= 0xff << (id * 8);
	}
	if (csi->table[0xd9c / 4] != schedule) {
		csi->table[0xd9c / 4] = schedule;
		changed = true;
	}
	if (csi->controls_dirty) {
		u32 saturation = csi->monochrome ? 0 : csi->saturation;

		csi->table[0xc70 / 4] = 64 | ((u8)csi->brightness << 8) | (saturation << 16);
		csi->table[0x1dc / 4] = u32_replace_bits(csi->table[0x1dc / 4],
							 csi->contrast, GENMASK(7, 0));
		csi->table[0xdf8 / 4] = (256 << 16) | csi->red_gain;
		csi->table[0xdfc / 4] = csi->blue_gain;
		csi->table[0xe2c / 4] = GENMASK(30, 28) | csi->enables;
		csi->controls_dirty = false;
		changed = true;
	}
	if (changed) {
		csi->updating = true;
		dma_wmb();
		writel(0x16800001, csi->isp + 0x1c);
	}
}

static void ev330_snapshot_stats(struct ev330_csi *csi)
{
	const u32 *stats = csi->table + EV_STATS_OFFSET / 4;
	unsigned int awb = csi->crop.height % 24 ? 0x1020 : 0x1220;

	dma_rmb();
	csi->stats[0]++;
	memcpy(csi->stats + 1, stats, 256 * sizeof(u32));
	memcpy(csi->stats + 257, stats + awb / 4, 40 * sizeof(u32));
	csi->stats_ready = true;
}

static irqreturn_t ev330_irq(int irq, void *data)
{
	struct ev330_csi *csi = data;
	u32 status = readl(csi->isp + EV_STATUS);
	u32 pending = status & readl(csi->isp + EV_IRQ_ENABLE) & EV_IRQ_MASK;
	struct ev330_buffer *done[2] = {};
	unsigned long flags;
	unsigned int id, slot;
	u64 timestamp = ktime_get_ns();

	if (!pending)
		return IRQ_NONE;
	writel(pending | ((pending & EV_FRAME_DONE) ? status & GENMASK(7, 1) : 0),
	       csi->isp + EV_STATUS);
	if (!csi->yuv) {
		if (pending & EV_TABLE_DONE)
			complete(&csi->table_done);
		if (pending & EV_FRAME_DONE) {
			writel(0, csi->isp + EV_IRQ_ENABLE);
			csi->capture[0].timestamp = timestamp;
			complete(&csi->frame_done);
		}
		return IRQ_HANDLED;
	}

	spin_lock_irqsave(&csi->buffers_lock, flags);
	if (!csi->yuv_ready || csi->failed)
		goto unlock;
	if (pending & EV_FRAME_DONE)
		ev330_snapshot_stats(csi);
	for (id = 0; id < ARRAY_SIZE(csi->capture); id++) {
		struct ev330_capture *cap = &csi->capture[id];
		const struct ev330_channel *channel = cap->channel;

		if (cap->stopping && (pending & EV_FRAME_DONE) && cap->drain_frames &&
		    !--cap->drain_frames)
			complete(&cap->stopped);
		if (!cap->streaming || cap->stopping)
			continue;
		slot = (status >> channel->index_shift) & 3;
		if ((pending & EV_FRAME_DONE) && (status & BIT(channel->status_bit)) &&
		    slot < 2 && cap->active[slot]) {
			done[id] = cap->active[slot];
			cap->active[slot] = NULL;
			csi->slot_mask &= ~BIT(channel->enable_bit - slot);
			done[id]->vb.sequence = cap->sequence++;
			done[id]->vb.vb2_buf.timestamp = timestamp;
			done[id]->vb.field = V4L2_FIELD_NONE;
		}
		if ((pending & EV_TABLE_DONE) && csi->updating) {
			for (slot = 0; slot < 2; slot++) {
				if (!cap->pending[slot])
					continue;
				cap->active[slot] = cap->pending[slot];
				cap->pending[slot] = NULL;
				csi->slot_mask |= BIT(channel->enable_bit - slot);
			}
		}
	}
	if ((pending & EV_TABLE_DONE) && csi->updating) {
		csi->updating = false;
		complete(&csi->table_done);
	}
	writel(csi->slot_mask | EV_IRQ_MASK, csi->isp + EV_IRQ_ENABLE);
	readl(csi->isp + EV_IRQ_ENABLE);
	ev330_yuv_refill(csi);
unlock:
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	for (id = 0; id < ARRAY_SIZE(done); id++)
		if (done[id])
			vb2_buffer_done(&done[id]->vb.vb2_buf, VB2_BUF_STATE_DONE);
	return IRQ_HANDLED;
}

static u32 ev330_grid_factor(u32 size, u32 *shift)
{
	for (*shift = 0; *shift < 7; (*shift)++)
		if ((1U << (*shift + 9)) / size > 511)
			return (1U << (*shift + 8)) / size;
	return 32768 / size;
}

static void ev330_crop_table(struct ev330_csi *csi)
{
	const struct v4l2_rect *crop = &csi->crop;
	u32 *table = csi->table;
	u32 xshift, yshift, shift, x, y, area, factor, rows;

	table[0] = crop->left | (crop->top << 16);
	table[1] = crop->width | (crop->height << 16);
	/* Size-dependent WDR grid reciprocals; preserve processing controls. */
	x = ev330_grid_factor(crop->width / 16, &xshift);
	y = ev330_grid_factor(crop->height / 8, &yshift);
	area = (crop->width / 16) * (crop->height / 8);
	for (shift = 0; shift < 7; shift++)
		if ((area >> shift) <= 255)
			break;
	factor = min(511U, 65536 / (area >> shift));
	table[0xbd8 / 4] = (table[0xbd8 / 4] & 0xff) |
		(x << 8) | (xshift << 17) | (y << 20) | (yshift << 29);
	table[0xbdc / 4] = (table[0xbdc / 4] & ~GENMASK(11, 0)) |
		factor | (shift << 9);
	table[0xbe0 / 4] = (table[0xbe0 / 4] & ~GENMASK(31, 25)) | (2U << 28);
	/* Statistics grid: 24 rows when divisible, otherwise 16. */
	rows = crop->height / (crop->height % 24 ? 16 : 24);
	table[0xc0c / 4] = (table[0xc0c / 4] & ~BIT(31)) |
		(crop->height % 24 ? 0 : BIT(31));
	table[0xc10 / 4] = (table[0xc10 / 4] & ~GENMASK(31, 24)) | (rows << 24);
	table[0xc1c / 4] = (table[0xc1c / 4] & ~GENMASK(15, 0)) |
		((4096 / (crop->width / 32)) & 0xff) | (((4096 / rows) & 0xff) << 8);
}

static void ev330_table_init(struct ev330_csi *csi)
{
	u32 *table = csi->table;
	dma_addr_t dma = csi->table_dma;
	unsigned int i;

	memset(table, 0, EV_TABLE_SIZE);
	if (csi->yuv) {
		memcpy(table, ev330_isp_table, sizeof(ev330_isp_table));
		ev330_crop_table(csi);
		for (i = 0x7c; i <= 0xe4; i += 4)
			table[i / 4] = csi->frame_dma;
		for (i = 0xe04; i <= 0xe24; i += 4)
			table[i / 4] = csi->frame_dma;
		/* The metering engine runs independently of the capture slots. */
		for (i = 0xe8; i <= 0xf0; i += 4)
			table[i / 4] = dma + EV_STATS_OFFSET;
		for (i = 0xf4; i <= 0x104; i += 8) {
			table[i / 4] = csi->frame_dma & GENMASK(29, 0);
			table[(i + 4) / 4] = 0;
		}
		table[0x10c / 4] = (dma + 0x4000) & GENMASK(29, 0);
		table[0xe28 / 4] = dma + EV_STATS_OFFSET;
		table[0xe2c / 4] = 0;
		for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
			struct ev330_capture *cap = &csi->capture[i];
			const struct ev330_channel *channel = cap->channel;
			u32 width = cap->format.width, height = cap->format.height;
			u32 vertical = (65536 + (i ? height / 2 : 0)) / (height - 1);

			table[channel->scale / 4] = 65536 / (width - 1) | (vertical << 12);
			table[channel->dimensions / 4] = width | (height << 13);
		}
		table[0xd9c / 4] = 0xffff;
		return;
	}
	/* Crop, main-channel geometry, statistics and auxiliary table storage. */
	table[0x004 / 4] = EV_WIDTH | (EV_HEIGHT << 16);
	table[0x0e8 / 4] = dma + 0x1e90;
	table[0x0ec / 4] = dma + 0x1e90;
	table[0x0f0 / 4] = dma + 0x1e90;
	table[0x10c / 4] = (dma + 0x4000) & GENMASK(29, 0);
	table[0x1c8 / 4] = 0xff00;
	table[0x1dc / 4] = 0x40;
	table[0xbd8 / 4] = 0xecaee300;
	table[0xbdc / 4] = 0xf68;
	table[0xbe0 / 4] = 0x20000000;
	table[0xbec / 4] = 0x8080;
	table[0xc0c / 4] = 0x80000000;
	table[0xc10 / 4] = 0x36000000;
	table[0xc1c / 4] = 0x4b38;
	table[0xd8c / 4] = 0x3201c;
	table[0xd90 / 4] = 0xa20900;
	table[0xe04 / 4] = csi->frame_dma;
	table[0xe08 / 4] = csi->frame_dma;
	table[0xe0c / 4] = csi->frame_dma;
	table[0xe28 / 4] = dma + 0x1e90;
	table[0xe2c / 4] = 0x76000000;
	for (i = 0xe30 / 4; i < 0xe90 / 4; i++)
		table[i] = U32_MAX;
}

static void ev330_hw_stop(struct ev330_csi *csi)
{
	writel(0, csi->isp + EV_IRQ_ENABLE);
	writel(0, csi->isp);
	readl(csi->isp);
	synchronize_irq(csi->irq);
	reset_control_assert(csi->isp_reset);
	reset_control_assert(csi->mipi_reset);
	usleep_range(1000, 2000);
}

static void ev330_hw_init(struct ev330_csi *csi)
{
	reset_control_deassert(csi->mipi_reset);
	reset_control_deassert(csi->isp_reset);
	/* Two lanes at 420 Mbit/s, with the internal CSI clock at 100 MHz. */
	writeb(0x80, csi->phy + 0x0d);
	writeb(0x7d, csi->phy);
	writeb(0x1f, csi->phy + 0x20);
	writeb(0xf9, csi->phy + 0xe0);
	writeb(0xe1, csi->phy + 0xe1);
	writeb(0x86, csi->phy + 0x40);
	writeb(0x86, csi->phy + 0x60);
	writeb(0x86, csi->phy + 0x80);
	writeb(2, csi->phy + 0xb3);
	/* RAW10 single-frame upload and the validated input timing. */
	writel(csi->yuv ? 0x0a002011 | csi->format_bits :
	       0x0a000111, csi->isp);
	writel(EV_WIDTH | (EV_HEIGHT << 14), csi->isp + 4);
	writel(9700 << 16, csi->isp + 8);
	writel((readl(csi->isp + 0xc) & (GENMASK(30, 24) | GENMASK(1, 0))) |
	       (1000 << 8) | (10 << 2), csi->isp + 0xc);
	writel(csi->table_dma, csi->isp + 0x18);
	writel((csi->table_dma + 0xe90) & GENMASK(29, 0), csi->isp + 0x20);
	writel(0xffff, csi->isp + EV_STATUS);
	reinit_completion(&csi->table_done);
	reinit_completion(&csi->frame_done);
	writel(EV_TABLE_DONE, csi->isp + EV_IRQ_ENABLE);
}

static int ev330_wait(struct ev330_csi *csi, struct completion *completion)
{
	unsigned long done;

	done = wait_for_completion_timeout(completion, msecs_to_jiffies(2000));
	if (!READ_ONCE(csi->capture[0].streaming))
		return -ECANCELED;
	if (!done) {
		dev_err(csi->dev, "capture timeout, status %#x\n",
			readl(csi->isp + EV_STATUS));
		return -ETIMEDOUT;
	}
	return 0;
}

static int ev330_capture(struct ev330_csi *csi)
{
	int ret;

	/* Keep the receiver reset while the source is being programmed. */
	if (!csi->sensor_streaming) {
		ret = v4l2_subdev_enable_streams(csi->sensor, csi->sensor_pad,
						 BIT_ULL(0));
		if (ret)
			goto stop;
		csi->sensor_streaming = true;
	}
	if (!READ_ONCE(csi->capture[0].streaming)) {
		ret = -ECANCELED;
		goto stop;
	}
	/* Preserve the guard without clearing a fully overwritten image. */
	memset(csi->frame + EV_PACKED_SIZE, 0xa5, EV_DMA_SIZE - EV_PACKED_SIZE);
	/* BIDIRECTIONAL also publishes the CPU-written trailer/guard pattern. */
	dma_sync_single_for_device(csi->dev, csi->frame_dma, EV_DMA_SIZE,
				   DMA_BIDIRECTIONAL);
	ev330_table_init(csi);
	ev330_hw_init(csi);
	dma_wmb();
	writel(0x16800001, csi->isp + 0x1c);
	ret = ev330_wait(csi, &csi->table_done);
	if (ret)
		goto stop;
	writel(EV_FRAME_DONE, csi->isp + EV_STATUS);
	reinit_completion(&csi->frame_done);
	writel(EV_FRAME_DONE, csi->isp + EV_IRQ_ENABLE);
	writel(0x0a100111, csi->isp);
	ret = ev330_wait(csi, &csi->frame_done);
stop:
	/* Quiesce the DMA master before inspecting or returning any memory. */
	ev330_hw_stop(csi);
	dma_sync_single_for_cpu(csi->dev, csi->frame_dma, EV_DMA_SIZE,
				DMA_BIDIRECTIONAL);
	if (!ret && memchr_inv(csi->frame + EV_PACKED_SIZE + 320, 0xa5,
			       EV_DMA_SIZE - EV_PACKED_SIZE - 320)) {
		dev_err(csi->dev, "RAW upload exceeded its guarded payload\n");
		ret = -EOVERFLOW;
	}
	return ret;
}

static __le32 ev330_unpack_pair(u32 packed)
{
	return cpu_to_le32((packed & 0x3ff) | ((packed << 6) & 0x03ff0000));
}

static void ev330_unpack(struct ev330_csi *csi, struct ev330_buffer *buf)
{
	const __le32 *src = (const __le32 *)csi->frame;
	__le32 *dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
	unsigned int i;

	/*
	 * Sixteen pixels occupy five aligned words in the ISP's little-endian
	 * bit stream. Expand each 20-bit pair into two little-endian halfwords.
	 * Both allocations are page-aligned and the fixed width is a multiple
	 * of sixteen, so neither side requires unaligned accesses.
	 */
	for (i = 0; i < EV_WIDTH * EV_HEIGHT; i += 16, src += 5, dst += 8) {
		u32 a = le32_to_cpu(src[0]);
		u32 b = le32_to_cpu(src[1]);
		u32 c = le32_to_cpu(src[2]);
		u32 d = le32_to_cpu(src[3]);
		u32 e = le32_to_cpu(src[4]);

		dst[0] = ev330_unpack_pair(a);
		dst[1] = ev330_unpack_pair((a >> 20) | (b << 12));
		dst[2] = ev330_unpack_pair(b >> 8);
		dst[3] = ev330_unpack_pair((b >> 28) | (c << 4));
		dst[4] = ev330_unpack_pair((c >> 16) | (d << 16));
		dst[5] = ev330_unpack_pair(d >> 4);
		dst[6] = ev330_unpack_pair((d >> 24) | (e << 8));
		dst[7] = ev330_unpack_pair(e >> 12);
		if (!(i & 0xffff))
			cond_resched();
	}
}

static void ev330_sensor_stop(struct ev330_csi *csi)
{
	int ret;

	if (!csi->sensor_streaming)
		return;
	ret = v4l2_subdev_disable_streams(csi->sensor, csi->sensor_pad, BIT_ULL(0));
	if (ret)
		dev_err(csi->dev, "sensor stop failed: %d\n", ret);
	else
		csi->sensor_streaming = false;
}

static int ev330_yuv_start(struct ev330_csi *csi)
{
	unsigned long flags;
	int ret;

	ev330_table_init(csi);
	ev330_hw_init(csi);
	spin_lock_irqsave(&csi->buffers_lock, flags);
	csi->controls_dirty = true;
	csi->stats_ready = false;
	csi->yuv_ready = true;
	csi->slot_mask = 0;
	writel(csi->slot_mask | EV_IRQ_MASK, csi->isp + EV_IRQ_ENABLE);
	ev330_yuv_refill(csi);
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	if (!wait_for_completion_timeout(&csi->table_done, msecs_to_jiffies(2000)))
		return -ETIMEDOUT;
	writel(0x0a102011 | csi->format_bits, csi->isp);
	ret = v4l2_subdev_enable_streams(csi->sensor, csi->sensor_pad, BIT_ULL(0));
	if (!ret)
		csi->sensor_streaming = true;
	return ret;
}

static void ev330_work(struct work_struct *work)
{
	struct ev330_csi *csi = container_of(work, struct ev330_csi, work);
	struct ev330_buffer *buf;
	unsigned long flags;
	bool first;
	int ret;

	for (;;) {
		spin_lock_irqsave(&csi->buffers_lock, flags);
		if (!csi->capture[0].streaming || list_empty(&csi->capture[0].buffers)) {
			spin_unlock_irqrestore(&csi->buffers_lock, flags);
			return;
		}
		buf = list_first_entry(&csi->capture[0].buffers, struct ev330_buffer, list);
		list_del(&buf->list);
		spin_unlock_irqrestore(&csi->buffers_lock, flags);
		first = !csi->sensor_streaming;
		ret = ev330_capture(csi);
		/*
		 * The first completion after source stream-on can precede any
		 * RAW upload. Prime once before returning images to userspace.
		 */
		if (!ret && first)
			ret = ev330_capture(csi);
		if (!ret) {
			ev330_unpack(csi, buf);
			buf->vb.sequence = csi->capture[0].sequence++;
			buf->vb.vb2_buf.timestamp = csi->capture[0].timestamp;
			buf->vb.field = V4L2_FIELD_NONE;
		}
		vb2_buffer_done(&buf->vb.vb2_buf,
				ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		if (ret) {
			ev330_sensor_stop(csi);
			if (ret != -ECANCELED)
				vb2_queue_error(&csi->capture[0].queue);
			return;
		}
	}
}

static void ev330_return_buffers(struct ev330_capture *cap,
				 enum vb2_buffer_state state)
{
	struct ev330_csi *csi = cap->csi;
	struct ev330_buffer *buf, *tmp;
	unsigned int slot;
	unsigned long flags;

	spin_lock_irqsave(&csi->buffers_lock, flags);
	for (slot = 0; slot < 2; slot++) {
		if (cap->active[slot])
			vb2_buffer_done(&cap->active[slot]->vb.vb2_buf, state);
		if (cap->pending[slot])
			vb2_buffer_done(&cap->pending[slot]->vb.vb2_buf, state);
		cap->active[slot] = NULL;
		cap->pending[slot] = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &cap->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
}

static int ev330_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			     unsigned int *nplanes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct ev330_capture *cap = vb2_get_drv_priv(q);
	unsigned int size = cap->format.sizeimage;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int ev330_buffer_prepare(struct vb2_buffer *vb)
{
	struct ev330_capture *cap = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size = cap->format.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void ev330_buffer_queue(struct vb2_buffer *vb)
{
	struct ev330_capture *cap = vb2_get_drv_priv(vb->vb2_queue);
	struct ev330_csi *csi = cap->csi;
	struct ev330_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					       struct ev330_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&csi->buffers_lock, flags);
	list_add_tail(&buf->list, &cap->buffers);
	if (cap->streaming) {
		if (cap->yuv)
			ev330_yuv_refill(csi);
		else
			schedule_work(&csi->work);
	}
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
}

static void ev330_free_dma(struct ev330_csi *csi)
{
	if (csi->frame)
		dma_free_noncoherent(csi->dev, csi->frame_size, csi->frame,
				     csi->frame_dma, DMA_BIDIRECTIONAL);
	if (csi->table)
		dma_free_coherent(csi->dev, EV_TABLE_SIZE, csi->table, csi->table_dma);
	csi->frame = NULL;
	csi->table = NULL;
}

static void ev330_unlock_configuration(struct ev330_csi *csi)
{
	if (csi->stream_count)
		return;
	mutex_lock(&csi->format_lock);
	csi->config_locked = false;
	mutex_unlock(&csi->format_lock);
}

static int ev330_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ev330_capture *cap = vb2_get_drv_priv(q);
	struct ev330_csi *csi = cap->csi;
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = csi->sensor_pad,
	};
	struct v4l2_subdev_state *state;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (!csi->sensor || csi->disconnected) {
		ret = -ENODEV;
		goto return_buffers;
	}
	if (csi->stream_count && csi->failed) {
		ret = -EIO;
		goto return_buffers;
	}
	/* RAW upload uses a different acquisition mode from processed output. */
	if (csi->stream_count && (!cap->yuv || !csi->yuv)) {
		ret = -EBUSY;
		goto return_buffers;
	}
	if (cap->yuv && clk_get_rate(csi->clocks[1].clk) != 320000000) {
		ret = -EINVAL;
		goto return_buffers;
	}
	ret = v4l2_subdev_call_state_active(csi->sensor, pad, get_fmt, &fmt);
	if (ret)
		goto return_buffers;
	if (fmt.format.width != EV_WIDTH || fmt.format.height != EV_HEIGHT ||
	    fmt.format.code != MEDIA_BUS_FMT_SBGGR10_1X10) {
		ret = -EPIPE;
		goto return_buffers;
	}
	mutex_lock(&csi->format_lock);
	csi->config_locked = true;
	state = v4l2_subdev_get_locked_active_state(&csi->processing.sd);
	csi->crop = *v4l2_subdev_state_get_crop(state, 0);
	mutex_unlock(&csi->format_lock);
	ret = video_device_pipeline_start(&cap->video, &csi->pipe);
	if (ret)
		goto return_buffers;
	cap->pipeline_started = true;
	cap->sequence = 0;
	cap->stopping = false;
	if (csi->stream_count) {
		spin_lock_irqsave(&csi->buffers_lock, flags);
		cap->streaming = true;
		csi->stream_count++;
		ev330_yuv_refill(csi);
		spin_unlock_irqrestore(&csi->buffers_lock, flags);
		return 0;
	}
	csi->yuv = cap->yuv;
	csi->format_bits = 0;
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++)
		if (csi->capture[i].nv12)
			csi->format_bits |= BIT(csi->capture[i].channel->nv12_bit);
	csi->failed = false;
	csi->frame_size = cap->yuv ? PAGE_ALIGN(2 * EV_YUV_SIZE) : EV_DMA_SIZE;
	csi->frame = dma_alloc_noncoherent(csi->dev, csi->frame_size,
					   &csi->frame_dma, DMA_BIDIRECTIONAL, GFP_KERNEL);
	csi->table = dma_alloc_coherent(csi->dev, EV_TABLE_SIZE,
					&csi->table_dma, GFP_KERNEL);
	if (!csi->frame || !csi->table) {
		ret = -ENOMEM;
		goto free_dma;
	}
	dma_sync_single_for_cpu(csi->dev, csi->frame_dma, csi->frame_size,
				DMA_BIDIRECTIONAL);
	memset(csi->frame, 0, csi->frame_size);
	ret = clk_set_rate(csi->clocks[2].clk, 100000000);
	if (ret)
		goto free_dma;
	if (clk_get_rate(csi->clocks[2].clk) != 100000000) {
		ret = -EINVAL;
		goto free_dma;
	}
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(csi->clocks), csi->clocks);
	if (ret)
		goto free_dma;
	csi->powered = true;
	ev330_hw_stop(csi);
	csi->updating = false;
	csi->yuv_ready = false;
	csi->slot_mask = 0;
	WRITE_ONCE(cap->streaming, true);
	csi->stream_count = 1;
	if (!cap->yuv) {
		schedule_work(&csi->work);
		return 0;
	}
	ret = ev330_yuv_start(csi);
	if (!ret)
		return 0;
	spin_lock_irqsave(&csi->buffers_lock, flags);
	cap->streaming = false;
	csi->yuv_ready = false;
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	ev330_hw_stop(csi);
	ev330_sensor_stop(csi);
	clk_bulk_disable_unprepare(ARRAY_SIZE(csi->clocks), csi->clocks);
	csi->powered = false;
	csi->stream_count = 0;
free_dma:
	ev330_free_dma(csi);
	video_device_pipeline_stop(&cap->video);
	cap->pipeline_started = false;
return_buffers:
	ev330_unlock_configuration(csi);
	ev330_return_buffers(cap, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void ev330_stop_streaming(struct vb2_queue *q)
{
	struct ev330_capture *cap = vb2_get_drv_priv(q);
	struct ev330_csi *csi = cap->csi;
	unsigned long flags;
	unsigned int i;

	if (!cap->streaming)
		return;
	spin_lock_irqsave(&csi->buffers_lock, flags);
	WRITE_ONCE(cap->streaming, false);
	if (csi->stream_count > 1 && !csi->failed) {
		cap->stopping = true;
		/* The first IRQ may already be pending when the slots are gated. */
		cap->drain_frames = 2;
		reinit_completion(&cap->stopped);
		csi->slot_mask &= ~(BIT(cap->channel->enable_bit) |
				    BIT(cap->channel->enable_bit - 1));
		writel(csi->slot_mask | EV_IRQ_MASK, csi->isp + EV_IRQ_ENABLE);
		readl(csi->isp + EV_IRQ_ENABLE);
	}
	spin_unlock_irqrestore(&csi->buffers_lock, flags);
	if (cap->stopping) {
		/* Slots are gated; wait for the current frame's writes to finish. */
		if (!wait_for_completion_timeout(&cap->stopped, msecs_to_jiffies(1000))) {
			dev_err(csi->dev, "channel drain timed out; stopping both outputs\n");
			spin_lock_irqsave(&csi->buffers_lock, flags);
			csi->failed = true;
			csi->yuv_ready = false;
			spin_unlock_irqrestore(&csi->buffers_lock, flags);
			ev330_hw_stop(csi);
			ev330_sensor_stop(csi);
			for (i = 0; i < ARRAY_SIZE(csi->capture); i++)
				vb2_queue_error(&csi->capture[i].queue);
		}
		synchronize_irq(csi->irq);
		spin_lock_irqsave(&csi->buffers_lock, flags);
		cap->stopping = false;
		spin_unlock_irqrestore(&csi->buffers_lock, flags);
	}
	if (--csi->stream_count == 0) {
		complete_all(&csi->table_done);
		complete_all(&csi->frame_done);
		cancel_work_sync(&csi->work);
		spin_lock_irqsave(&csi->buffers_lock, flags);
		csi->yuv_ready = false;
		spin_unlock_irqrestore(&csi->buffers_lock, flags);
		if (csi->powered && csi->yuv && !csi->failed) {
			u32 status;

			writel(readl(csi->isp) & ~BIT(20), csi->isp);
			if (readl_poll_timeout(csi->isp + EV_STATUS, status,
					       !(status & BIT(14)), 100, 100000))
				dev_warn(csi->dev, "ISP drain timeout; resetting DMA\n");
		}
		ev330_sensor_stop(csi);
		if (csi->powered) {
			ev330_hw_stop(csi);
			clk_bulk_disable_unprepare(ARRAY_SIZE(csi->clocks), csi->clocks);
			csi->powered = false;
		}
		ev330_free_dma(csi);
	}
	ev330_return_buffers(cap, VB2_BUF_STATE_ERROR);
	if (cap->pipeline_started) {
		video_device_pipeline_stop(&cap->video);
		cap->pipeline_started = false;
	}
	ev330_unlock_configuration(csi);
}

static const struct vb2_ops ev330_queue_ops = {
	.queue_setup = ev330_queue_setup,
	.buf_prepare = ev330_buffer_prepare,
	.buf_queue = ev330_buffer_queue,
	.start_streaming = ev330_start_streaming,
	.stop_streaming = ev330_stop_streaming,
};

static int ev330_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, "ev330-csi", sizeof(cap->driver));
	strscpy(cap->card, "EV330 capture", sizeof(cap->card));
	return 0;
}

static int ev330_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct ev330_capture *cap = video_drvdata(file);
	static const u32 formats[] = {
		V4L2_PIX_FMT_SBGGR10, V4L2_PIX_FMT_YUV420, V4L2_PIX_FMT_NV12,
	};

	unsigned int index = f->index + !!cap->id;

	if (index >= ARRAY_SIZE(formats))
		return -EINVAL;
	f->pixelformat = formats[index];
	return 0;
}

static int ev330_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_capture *cap = file ? video_drvdata(file) : NULL;

	if (cap && cap->id && f->fmt.pix.pixelformat != V4L2_PIX_FMT_NV12)
		f->fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
	if (f->fmt.pix.pixelformat == V4L2_PIX_FMT_YUV420 ||
	    f->fmt.pix.pixelformat == V4L2_PIX_FMT_NV12) {
		u32 width = f->fmt.pix.width ?: EV_YUV_WIDTH;
		u32 height = f->fmt.pix.height ?: EV_YUV_HEIGHT;

		v4l_bound_align_image(&width, EV_MIN_WIDTH, EV_WIDTH, 4,
				      &height, EV_MIN_HEIGHT, EV_HEIGHT, 1, 0);
		f->fmt.pix = (struct v4l2_pix_format) {
			.width = width,
			.height = height,
			.pixelformat = f->fmt.pix.pixelformat,
			.field = V4L2_FIELD_NONE,
			.bytesperline = width,
			.sizeimage = width * height * 3 / 2,
			.colorspace = V4L2_COLORSPACE_SMPTE170M,
			.quantization = V4L2_QUANTIZATION_LIM_RANGE,
		};
		return 0;
	}
	f->fmt.pix = (struct v4l2_pix_format) {
		.width = EV_WIDTH,
		.height = EV_HEIGHT,
		.pixelformat = V4L2_PIX_FMT_SBGGR10,
		.field = V4L2_FIELD_NONE,
		.bytesperline = EV_WIDTH * 2,
		.sizeimage = EV_IMAGE_SIZE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.xfer_func = V4L2_XFER_FUNC_NONE,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
	return 0;
}

static int ev330_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_capture *cap = video_drvdata(file);

	f->fmt.pix = cap->format;
	return 0;
}

static int ev330_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ev330_capture *cap = video_drvdata(file);

	if (cap->csi->stream_count || vb2_is_busy(&cap->queue))
		return -EBUSY;
	ev330_try_fmt(file, priv, f);
	cap->format = f->fmt.pix;
	cap->nv12 = f->fmt.pix.pixelformat == V4L2_PIX_FMT_NV12;
	cap->yuv = cap->nv12 || f->fmt.pix.pixelformat == V4L2_PIX_FMT_YUV420;
	cap->queue.mem_ops = cap->yuv ? &vb2_dma_contig_memops : &vb2_vmalloc_memops;
	cap->queue.io_modes = VB2_MMAP | (cap->yuv ? VB2_DMABUF : 0);
	cap->queue.min_queued_buffers = cap->yuv ? 2 : 1;
	return 0;
}

static int ev330_enum_input(struct file *file, void *priv, struct v4l2_input *in)
{
	if (in->index)
		return -EINVAL;
	strscpy(in->name, "MIPI0", sizeof(in->name));
	in->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int ev330_get_input(struct file *file, void *priv, unsigned int *input)
{
	*input = 0;
	return 0;
}

static int ev330_set_input(struct file *file, void *priv, unsigned int input)
{
	return input ? -EINVAL : 0;
}

static int ev330_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *size)
{
	struct ev330_capture *cap = video_drvdata(file);

	if (cap->id && size->pixel_format == V4L2_PIX_FMT_SBGGR10)
		return -EINVAL;
	if (size->index || (size->pixel_format != V4L2_PIX_FMT_SBGGR10 &&
			    size->pixel_format != V4L2_PIX_FMT_YUV420 &&
			    size->pixel_format != V4L2_PIX_FMT_NV12))
		return -EINVAL;
	if (size->pixel_format == V4L2_PIX_FMT_SBGGR10) {
		size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
		size->discrete.width = EV_WIDTH;
		size->discrete.height = EV_HEIGHT;
	} else {
		size->type = V4L2_FRMSIZE_TYPE_STEPWISE;
		size->stepwise = (struct v4l2_frmsize_stepwise) {
			.min_width = EV_MIN_WIDTH,
			.max_width = EV_WIDTH,
			.step_width = 16,
			.min_height = EV_MIN_HEIGHT,
			.max_height = EV_HEIGHT,
			.step_height = 2,
		};
	}
	return 0;
}

static const struct v4l2_ioctl_ops ev330_ioctl_ops = {
	.vidioc_querycap = ev330_querycap,
	.vidioc_enum_fmt_vid_cap = ev330_enum_fmt,
	.vidioc_g_fmt_vid_cap = ev330_get_fmt,
	.vidioc_s_fmt_vid_cap = ev330_set_fmt,
	.vidioc_try_fmt_vid_cap = ev330_try_fmt,
	.vidioc_enum_framesizes = ev330_enum_framesizes,
	.vidioc_enum_input = ev330_enum_input,
	.vidioc_g_input = ev330_get_input,
	.vidioc_s_input = ev330_set_input,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations ev330_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int ev330_bound(struct v4l2_async_notifier *notifier,
		       struct v4l2_subdev *sd, struct v4l2_async_connection *asc)
{
	struct ev330_csi *csi = container_of(notifier, struct ev330_csi, notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode, MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;
	mutex_lock(&csi->lock);
	csi->sensor = sd;
	csi->sensor_pad = pad;
	mutex_unlock(&csi->lock);
	return media_create_pad_link(&sd->entity, pad, &csi->processing.sd.entity, 0,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

static void ev330_unbind(struct v4l2_async_notifier *notifier,
			 struct v4l2_subdev *sd, struct v4l2_async_connection *asc)
{
	struct ev330_csi *csi = container_of(notifier, struct ev330_csi, notifier);
	unsigned int i;

	mutex_lock(&csi->lock);
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
		vb2_queue_error(&csi->capture[i].queue);
		ev330_stop_streaming(&csi->capture[i].queue);
	}
	csi->sensor = NULL;
	csi->sensor_streaming = false;
	mutex_unlock(&csi->lock);
}

static int ev330_complete(struct v4l2_async_notifier *notifier)
{
	struct ev330_csi *csi = container_of(notifier, struct ev330_csi, notifier);

	return v4l2_device_register_subdev_nodes(&csi->v4l2);
}

static const struct v4l2_async_notifier_operations ev330_notify_ops = {
	.bound = ev330_bound,
	.unbind = ev330_unbind,
	.complete = ev330_complete,
};

static void ev330_release(struct v4l2_device *v4l2)
{
	struct ev330_csi *csi = container_of(v4l2, struct ev330_csi, v4l2);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
		ev330_cleanup_processing(&csi->resizer[i]);
		media_entity_cleanup(&csi->capture[i].video.entity);
	}
	ev330_cleanup_processing(&csi->processing);
	v4l2_ctrl_handler_free(&csi->controls);
	mutex_destroy(&csi->format_lock);

	media_device_cleanup(&csi->media);
	mutex_destroy(&csi->lock);
	put_device(csi->dev);
	kfree(csi);
}

static int ev330_init_capture(struct ev330_csi *csi, struct ev330_capture *cap)
{
	struct device *dev = csi->dev;
	struct vb2_queue *q;
	int ret;

	q = &cap->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | (cap->yuv ? VB2_DMABUF : 0);
	q->drv_priv = cap;
	q->buf_struct_size = sizeof(struct ev330_buffer);
	q->ops = &ev330_queue_ops;
	q->mem_ops = cap->yuv ? &vb2_dma_contig_memops : &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &csi->lock;
	q->dev = dev;
	q->min_queued_buffers = cap->yuv ? 2 : 1;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;
	strscpy(cap->video.name, cap->id ? "ev330-capture-sub" : "ev330-capture",
		sizeof(cap->video.name));
	cap->video.v4l2_dev = &csi->v4l2;
	cap->video.fops = &ev330_fops;
	cap->video.ioctl_ops = &ev330_ioctl_ops;
	cap->video.release = video_device_release_empty;
	cap->video.lock = &csi->lock;
	cap->video.queue = q;
	cap->video.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
		V4L2_CAP_IO_MC;
	video_set_drvdata(&cap->video, cap);
	cap->video.entity.ops = &ev330_capture_entity_ops;
	cap->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&cap->video.entity, 1, &cap->pad);
	if (ret)
		return ret;
	return 0;
}

static int ev330_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct v4l2_async_connection *asc;
	struct fwnode_handle *endpoint;
	struct ev330_csi *csi;
	unsigned int i, registered_videos = 0;
	struct v4l2_format format = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
	bool registered = false;
	int ret;

	csi = kzalloc_obj(*csi);
	if (!csi)
		return -ENOMEM;
	csi->dev = get_device(dev);
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
		struct ev330_capture *cap = &csi->capture[i];

		cap->csi = csi;
		cap->id = i;
		cap->channel = &ev330_channels[i];
		format.fmt.pix.pixelformat = i ? V4L2_PIX_FMT_YUV420 : V4L2_PIX_FMT_SBGGR10;
		format.fmt.pix.width = i ? EV_YUV_WIDTH : EV_WIDTH;
		format.fmt.pix.height = i ? EV_YUV_HEIGHT : EV_HEIGHT;
		ev330_try_fmt(NULL, NULL, &format);
		cap->format = format.fmt.pix;
		cap->yuv = !!i;
		INIT_LIST_HEAD(&cap->buffers);
		init_completion(&cap->stopped);
	}
	mutex_init(&csi->lock);
	mutex_init(&csi->format_lock);
	spin_lock_init(&csi->buffers_lock);

	INIT_WORK(&csi->work, ev330_work);
	init_completion(&csi->table_done);
	init_completion(&csi->frame_done);
	media_device_init(&csi->media);
	csi->media.dev = dev;
	strscpy(csi->media.model, "EV330 capture", sizeof(csi->media.model));
	csi->v4l2.mdev = &csi->media;
	csi->v4l2.release = ev330_release;
	csi->isp = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(csi->isp)) {
		ret = PTR_ERR(csi->isp);
		goto release;
	}
	csi->phy = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(csi->phy)) {
		ret = PTR_ERR(csi->phy);
		goto release;
	}
	csi->clocks[0].id = "mipi";
	csi->clocks[1].id = "isp";
	csi->clocks[2].id = "pclk";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(csi->clocks), csi->clocks);
	if (ret)
		goto release;
	csi->mipi_reset = devm_reset_control_get_exclusive(dev, "mipi");
	if (IS_ERR(csi->mipi_reset)) {
		ret = PTR_ERR(csi->mipi_reset);
		goto release;
	}
	csi->isp_reset = devm_reset_control_get_exclusive(dev, "isp");
	if (IS_ERR(csi->isp_reset)) {
		ret = PTR_ERR(csi->isp_reset);
		goto release;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto release;
	csi->irq = platform_get_irq(pdev, 0);
	if (csi->irq < 0) {
		ret = csi->irq;
		goto release;
	}
	/* Mask a possible bootloader interrupt before requesting the IRQ. */
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(csi->clocks), csi->clocks);
	if (ret)
		goto release;
	writel(0, csi->isp + EV_IRQ_ENABLE);
	reset_control_assert(csi->isp_reset);
	reset_control_assert(csi->mipi_reset);
	clk_bulk_disable_unprepare(ARRAY_SIZE(csi->clocks), csi->clocks);
	ret = request_irq(csi->irq, ev330_irq, 0, dev_name(dev), csi);
	if (ret)
		goto release;
	ret = v4l2_device_register(dev, &csi->v4l2);
	if (ret)
		goto free_irq;
	registered = true;
	ret = ev330_init_controls(csi);
	if (ret)
		goto unregister_v4l2;
	ret = ev330_register_processing(csi, &csi->processing, false);
	if (ret)
		goto unregister_v4l2;
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
		csi->resizer[i].id = i;
		ret = ev330_register_processing(csi, &csi->resizer[i], true);
		if (ret)
			goto unregister_v4l2;
		ret = ev330_init_capture(csi, &csi->capture[i]);
		if (ret)
			goto unregister_v4l2;
	}
	v4l2_async_nf_init(&csi->notifier, &csi->v4l2);
	csi->notifier.ops = &ev330_notify_ops;
	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint) {
		ret = -EINVAL;
		goto cleanup_notifier;
	}
	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	if (!ret && (ep.bus.mipi_csi2.num_data_lanes != 2 ||
		     ep.bus.mipi_csi2.data_lanes[0] != 1 ||
		     ep.bus.mipi_csi2.data_lanes[1] != 2 ||
		     ep.nr_of_link_frequencies != 1 ||
		     ep.link_frequencies[0] != 210000000))
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&ep);
	if (!ret) {
		asc = v4l2_async_nf_add_fwnode_remote(&csi->notifier, endpoint,
						      struct v4l2_async_connection);
		ret = PTR_ERR_OR_ZERO(asc);
	}
	fwnode_handle_put(endpoint);
	if (ret)
		goto cleanup_notifier;
	ret = media_device_register(&csi->media);
	if (ret)
		goto cleanup_notifier;
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++) {
		ret = video_register_device(&csi->capture[i].video, VFL_TYPE_VIDEO, -1);
		if (ret)
			goto unregister_video;
		registered_videos++;
		ret = media_create_pad_link(&csi->processing.sd.entity, 1,
					    &csi->resizer[i].sd.entity, 0,
					    i ? 0 : MEDIA_LNK_FL_ENABLED);
		if (ret)
			goto unregister_video;
		ret = media_create_pad_link(&csi->resizer[i].sd.entity, 1,
					    &csi->capture[i].video.entity, 0,
					    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
		if (ret)
			goto unregister_video;
	}
	ret = v4l2_async_nf_register(&csi->notifier);
	if (ret)
		goto unregister_video;
	platform_set_drvdata(pdev, csi);
	return 0;
unregister_video:
	while (registered_videos)
		vb2_video_unregister_device(&csi->capture[--registered_videos].video);
	media_device_unregister(&csi->media);
cleanup_notifier:
	v4l2_async_nf_cleanup(&csi->notifier);
unregister_v4l2:
	v4l2_device_unregister(&csi->v4l2);
free_irq:
	free_irq(csi->irq, csi);
release:
	if (registered)
		v4l2_device_put(&csi->v4l2);
	else
		ev330_release(&csi->v4l2);
	return dev_err_probe(dev, ret, "failed to register capture\n");
}

static void ev330_remove(struct platform_device *pdev)
{
	struct ev330_csi *csi = platform_get_drvdata(pdev);

	unsigned int i;

	mutex_lock(&csi->lock);
	csi->disconnected = true;
	mutex_unlock(&csi->lock);
	for (i = 0; i < ARRAY_SIZE(csi->capture); i++)
		vb2_video_unregister_device(&csi->capture[i].video);
	v4l2_async_nf_unregister(&csi->notifier);
	v4l2_async_nf_cleanup(&csi->notifier);
	media_device_unregister(&csi->media);
	v4l2_device_unregister(&csi->v4l2);
	free_irq(csi->irq, csi);
	v4l2_device_put(&csi->v4l2);
}

static const struct of_device_id ev330_match[] = {
	{ .compatible = "anyka,ak3918ev330-csi" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_match);

static struct platform_driver ev330_driver = {
	.probe = ev330_probe,
	.remove = ev330_remove,
	.driver = {
		.name = "ev330-csi",
		.of_match_table = ev330_match,
	},
};
module_platform_driver(ev330_driver);
MODULE_DESCRIPTION("Anyka EV330 MIPI0 RAW and YUV capture");
MODULE_LICENSE("GPL");
