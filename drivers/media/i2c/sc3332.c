// SPDX-License-Identifier: GPL-2.0-only
/* SmartSens SC3332, 24 MHz input, two-lane RAW10, 2304x1296 at 25 fps. */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define SC3332_WIDTH 2304
#define SC3332_HEIGHT 1296
#define SC3332_HTS 2500
#define SC3332_VTS 1344
#define SC3332_VTS_MAX 6720
#define SC3332_PIXEL_RATE 84000000
#define SC3332_XCLK 24000000
#define SC3332_EXPOSURE_MARGIN 6
#define SC3332_CODE MEDIA_BUS_FMT_SBGGR10_1X10

static const s64 sc3332_link_freq[] = { 210000000 };

struct sc3332_reg {
	u16 address;
	u8 value;
};

/* Board vendor mode; reset and stream enable are handled separately. */
static const struct sc3332_reg sc3332_2304x1296_regs[] = {
	{ 0x36e9, 0x80 },
	{ 0x37f9, 0x80 },
	{ 0x301f, 0x06 },
	{ 0x30b8, 0x44 },
	{ 0x320c, 0x09 },
	{ 0x320d, 0xc4 },
	{ 0x320e, 0x05 },
	{ 0x320f, 0x40 },
	{ 0x3253, 0x10 },
	{ 0x3301, 0x08 },
	{ 0x3302, 0xff },
	{ 0x3305, 0x00 },
	{ 0x3306, 0x90 },
	{ 0x3308, 0x18 },
	{ 0x330a, 0x01 },
	{ 0x330b, 0xc0 },
	{ 0x330d, 0x70 },
	{ 0x330e, 0x30 },
	{ 0x3314, 0x15 },
	{ 0x3333, 0x10 },
	{ 0x3334, 0x40 },
	{ 0x335e, 0x06 },
	{ 0x335f, 0x0a },
	{ 0x3364, 0x5e },
	{ 0x337d, 0x0e },
	{ 0x3390, 0x08 },
	{ 0x3391, 0x09 },
	{ 0x3392, 0x0f },
	{ 0x3393, 0x10 },
	{ 0x3394, 0x80 },
	{ 0x3395, 0xff },
	{ 0x33a2, 0x04 },
	{ 0x33ad, 0x2c },
	{ 0x33b3, 0x48 },
	{ 0x33f8, 0x00 },
	{ 0x33f9, 0xc0 },
	{ 0x33fa, 0x00 },
	{ 0x33fb, 0xf0 },
	{ 0x33fc, 0x0b },
	{ 0x33fd, 0x0f },
	{ 0x349f, 0x03 },
	{ 0x34a6, 0x0b },
	{ 0x34a7, 0x0f },
	{ 0x34a8, 0x40 },
	{ 0x34a9, 0x30 },
	{ 0x34aa, 0x01 },
	{ 0x34ab, 0xf0 },
	{ 0x34ac, 0x02 },
	{ 0x34ad, 0x10 },
	{ 0x34f8, 0x1f },
	{ 0x34f9, 0x30 },
	{ 0x3630, 0xf0 },
	{ 0x3631, 0x8c },
	{ 0x3632, 0x78 },
	{ 0x3633, 0x33 },
	{ 0x363a, 0xcc },
	{ 0x363c, 0x0f },
	{ 0x363f, 0xc0 },
	{ 0x3641, 0x00 },
	{ 0x3670, 0x5e },
	{ 0x3674, 0xf0 },
	{ 0x3675, 0xf0 },
	{ 0x3676, 0xd0 },
	{ 0x3677, 0x87 },
	{ 0x3678, 0x8a },
	{ 0x3679, 0x8d },
	{ 0x367c, 0x08 },
	{ 0x367d, 0x0f },
	{ 0x367e, 0x08 },
	{ 0x367f, 0x0f },
	{ 0x3690, 0x74 },
	{ 0x3691, 0x78 },
	{ 0x3692, 0x78 },
	{ 0x3696, 0x33 },
	{ 0x3697, 0x33 },
	{ 0x3698, 0x45 },
	{ 0x369c, 0x0b },
	{ 0x369d, 0x0f },
	{ 0x36a0, 0x09 },
	{ 0x36a1, 0x0f },
	{ 0x36b0, 0x88 },
	{ 0x36b1, 0x91 },
	{ 0x36b2, 0xa4 },
	{ 0x36b3, 0xcf },
	{ 0x36b4, 0x09 },
	{ 0x36b5, 0x0b },
	{ 0x36b6, 0x0f },
	{ 0x36ea, 0x0e },
	{ 0x36eb, 0x0c },
	{ 0x36ec, 0x1c },
	{ 0x36ed, 0x26 },
	{ 0x370f, 0x01 },
	{ 0x3722, 0x05 },
	{ 0x3724, 0x31 },
	{ 0x3771, 0x09 },
	{ 0x3772, 0x05 },
	{ 0x3773, 0x05 },
	{ 0x377a, 0x0b },
	{ 0x377b, 0x0f },
	{ 0x37fa, 0x0e },
	{ 0x37fb, 0x31 },
	{ 0x37fc, 0x11 },
	{ 0x37fd, 0x08 },
	{ 0x3904, 0x04 },
	{ 0x3905, 0x8c },
	{ 0x391d, 0x01 },
	{ 0x3922, 0x1f },
	{ 0x3925, 0x0f },
	{ 0x3926, 0x21 },
	{ 0x3933, 0x80 },
	{ 0x3934, 0x03 },
	{ 0x3937, 0x6f },
	{ 0x39dc, 0x02 },
	{ 0x3e00, 0x00 },
	{ 0x3e01, 0x53 },
	{ 0x3e02, 0x80 },
	{ 0x440e, 0x02 },
	{ 0x4509, 0x28 },
	{ 0x450d, 0x32 },
	{ 0x4819, 0x06 },
	{ 0x481b, 0x03 },
	{ 0x481d, 0x0c },
	{ 0x481f, 0x03 },
	{ 0x4821, 0x08 },
	{ 0x4823, 0x03 },
	{ 0x4825, 0x03 },
	{ 0x4827, 0x03 },
	{ 0x4829, 0x05 },
	{ 0x5780, 0x66 },
	{ 0x578d, 0x40 },
	{ 0x36e9, 0x54 },
	{ 0x37f9, 0x47 },
};

struct sc3332 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *exposure;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct i2c_client *client;
};

static struct sc3332 *to_sc3332(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc3332, sd);
}

static int sc3332_write(struct sc3332 *sensor, u16 reg, u8 value)
{
	u8 data[] = { reg >> 8, reg & 0xff, value };
	int ret = i2c_master_send(sensor->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : (ret < 0 ? ret : -EIO);
}

static int sc3332_read(struct sc3332 *sensor, u16 reg)
{
	u8 address[] = { reg >> 8, reg & 0xff };
	u8 value;
	int ret;

	/* SCCB accepts STOP between register address and data phases. */
	ret = i2c_master_send(sensor->client, address, sizeof(address));
	if (ret != sizeof(address))
		return ret < 0 ? ret : -EIO;
	ret = i2c_master_recv(sensor->client, &value, 1);
	return ret == 1 ? value : (ret < 0 ? ret : -EIO);
}

static int sc3332_power_on(struct device *dev)
{
	struct sc3332 *sensor = to_sc3332(dev_get_drvdata(dev));
	int ret;

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(50);
	gpiod_set_value_cansleep(sensor->reset, 1);
	msleep(50);
	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(100);
	return 0;
}

static int sc3332_power_off(struct device *dev)
{
	struct sc3332 *sensor = to_sc3332(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
	return 0;
}

static int sc3332_set_gain(struct sc3332 *sensor, unsigned int gain)
{
	static const u8 coarse[] = { 0x00, 0x08, 0x09, 0x0b, 0x0f, 0x1f };
	unsigned int stage = ilog2(gain / 256);
	unsigned int scaled = gain * 1000 / 256;
	unsigned int base = 1000 << stage;
	unsigned int fine = (128 + (scaled - base) * 127 / base) & 0xfc;
	int ret;

	/* Combined analogue/digital gain: vendor units are 256 for unity. */
	ret = sc3332_write(sensor, 0x3e09, coarse[stage]);
	if (ret)
		return ret;
	ret = sc3332_write(sensor, 0x3e06, 0);
	if (ret)
		return ret;
	return sc3332_write(sensor, 0x3e07, fine);
}

static int sc3332_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc3332 *sensor = container_of(ctrl->handler, struct sc3332, controls);
	struct device *dev = &sensor->client->dev;
	unsigned int value = ctrl->val;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = __v4l2_ctrl_modify_range(sensor->exposure, 1,
					       SC3332_HEIGHT + value - SC3332_EXPOSURE_MARGIN,
					       1, 1336);
		if (ret)
			return ret;
	}

	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret < 0 ? ret : 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = sc3332_write(sensor, 0x3e01, value >> 4);
		if (!ret)
			ret = sc3332_write(sensor, 0x3e02, value << 4);
		if (!ret)
			ret = sc3332_write(sensor, 0x3e00, (value >> 12) & 0x0f);
		break;
	case V4L2_CID_GAIN:
		ret = sc3332_set_gain(sensor, value);
		break;
	case V4L2_CID_VBLANK:
		value += SC3332_HEIGHT;
		ret = sc3332_write(sensor, 0x320e, value >> 8);
		if (!ret)
			ret = sc3332_write(sensor, 0x320f, value);
		break;
	default:
		ret = -EINVAL;
	}
	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops sc3332_ctrl_ops = {
	.s_ctrl = sc3332_set_ctrl,
};

static void sc3332_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = SC3332_WIDTH,
		.height = SC3332_HEIGHT,
		.code = SC3332_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
}

static int sc3332_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	sc3332_fill_format(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static int sc3332_set_format(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	if (fmt->pad || fmt->stream)
		return -EINVAL;
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;
	sc3332_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int sc3332_enum_code(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->stream || code->index)
		return -EINVAL;
	code->code = SC3332_CODE;
	return 0;
}

static int sc3332_enum_size(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_frame_size_enum *size)
{
	if (size->pad || size->stream || size->index || size->code != SC3332_CODE)
		return -EINVAL;
	size->min_width = SC3332_WIDTH;
	size->max_width = SC3332_WIDTH;
	size->min_height = SC3332_HEIGHT;
	size->max_height = SC3332_HEIGHT;
	return 0;
}

static int sc3332_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct sc3332 *sensor = to_sc3332(sd);
	struct device *dev = &sensor->client->dev;
	unsigned int i;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = sc3332_write(sensor, 0x0103, 1);
	if (ret)
		goto power_down;
	usleep_range(1000, 2000);
	for (i = 0; i < ARRAY_SIZE(sc3332_2304x1296_regs); i++) {
		ret = sc3332_write(sensor, sc3332_2304x1296_regs[i].address,
				   sc3332_2304x1296_regs[i].value);
		if (ret)
			goto power_down;
	}
	/* The vendor driver selects manual exposure after loading the table. */
	ret = sc3332_read(sensor, 0x3e03);
	if (ret < 0)
		goto power_down;
	ret = sc3332_write(sensor, 0x3e03, (ret & 0xf0) | 0x0b);
	if (ret)
		goto power_down;
	ret = __v4l2_ctrl_handler_setup(&sensor->controls);
	if (ret)
		goto power_down;
	ret = sc3332_write(sensor, 0x0100, 1);
	if (!ret)
		return 0;
power_down:
	/* Reset also stops output if a partial transaction left it enabled. */
	pm_runtime_put_sync_suspend(dev);
	return ret;
}

static int sc3332_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct sc3332 *sensor = to_sc3332(sd);
	int ret = sc3332_write(sensor, 0x0100, 0);

	/* Keep the runtime reference if V4L2 still considers the stream active. */
	if (ret)
		return ret;
	pm_runtime_mark_last_busy(&sensor->client->dev);
	pm_runtime_put_autosuspend(&sensor->client->dev);
	return 0;
}

static const struct v4l2_subdev_video_ops sc3332_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc3332_pad_ops = {
	.enum_mbus_code = sc3332_enum_code,
	.enum_frame_size = sc3332_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc3332_set_format,
	.enable_streams = sc3332_enable_streams,
	.disable_streams = sc3332_disable_streams,
};

static const struct v4l2_subdev_ops sc3332_ops = {
	.video = &sc3332_video_ops,
	.pad = &sc3332_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc3332_internal_ops = {
	.init_state = sc3332_init_state,
};

static const struct media_entity_operations sc3332_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int sc3332_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint endpoint = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fwnode;
	unsigned int i;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!fwnode)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &endpoint);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (endpoint.bus.mipi_csi2.clock_lane != 0 ||
	    endpoint.bus.mipi_csi2.lane_polarities[0] ||
	    endpoint.bus.mipi_csi2.lane_polarities[1] ||
	    endpoint.bus.mipi_csi2.lane_polarities[2] ||
	    endpoint.bus.mipi_csi2.num_data_lanes != 2 ||
	    endpoint.bus.mipi_csi2.data_lanes[0] != 1 ||
	    endpoint.bus.mipi_csi2.data_lanes[1] != 2)
		goto free_endpoint;
	for (i = 0; i < endpoint.nr_of_link_frequencies; i++) {
		if (endpoint.link_frequencies[i] == sc3332_link_freq[0]) {
			ret = 0;
			break;
		}
	}
free_endpoint:
	v4l2_fwnode_endpoint_free(&endpoint);
	return ret;
}

static int sc3332_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc3332 *sensor;
	struct v4l2_ctrl *ctrl;
	int ret, high, low;

	ret = sc3332_check_endpoint(dev);
	if (ret)
		return dev_err_probe(dev, ret, "unsupported CSI-2 endpoint\n");
	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->client = client;
	v4l2_i2c_subdev_init(&sensor->sd, client, &sc3332_ops);
	sensor->xclk = devm_v4l2_sensor_clk_get(dev, "xclk");
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "missing xclk\n");
	if (clk_get_rate(sensor->xclk) != SC3332_XCLK)
		return dev_err_probe(dev, -EINVAL, "xclk must be 24 MHz\n");
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "missing reset\n");
	ret = sc3332_power_on(dev);
	if (ret)
		return ret;
	high = sc3332_read(sensor, 0x3107);
	low = high < 0 ? high : sc3332_read(sensor, 0x3108);
	sc3332_power_off(dev);
	if (low < 0)
		return dev_err_probe(dev, low, "chip ID read failed\n");
	if ((high << 8 | low) != 0xcc44)
		return dev_err_probe(dev, -ENODEV, "unexpected chip ID %02x%02x\n", high, low);

	v4l2_ctrl_handler_init(&sensor->controls, 6);
	ctrl = v4l2_ctrl_new_int_menu(&sensor->controls, NULL, V4L2_CID_LINK_FREQ,
				      0, 0, sc3332_link_freq);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(&sensor->controls, NULL, V4L2_CID_PIXEL_RATE,
				 SC3332_PIXEL_RATE, SC3332_PIXEL_RATE, 1, SC3332_PIXEL_RATE);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(&sensor->controls, NULL, V4L2_CID_HBLANK,
				 SC3332_HTS - SC3332_WIDTH, SC3332_HTS - SC3332_WIDTH,
				 1, SC3332_HTS - SC3332_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->exposure = v4l2_ctrl_new_std(&sensor->controls, &sc3332_ctrl_ops,
					     V4L2_CID_EXPOSURE, 1,
					     SC3332_VTS - SC3332_EXPOSURE_MARGIN, 1, 1336);
	v4l2_ctrl_new_std(&sensor->controls, &sc3332_ctrl_ops, V4L2_CID_GAIN,
			  256, 8192, 1, 256);
	v4l2_ctrl_new_std(&sensor->controls, &sc3332_ctrl_ops, V4L2_CID_VBLANK,
			  SC3332_VTS - SC3332_HEIGHT, SC3332_VTS_MAX - SC3332_HEIGHT,
			  1, SC3332_VTS - SC3332_HEIGHT);
	ret = sensor->controls.error;
	if (ret)
		goto free_controls;
	sensor->sd.ctrl_handler = &sensor->controls;
	sensor->sd.state_lock = sensor->controls.lock;
	sensor->sd.internal_ops = &sc3332_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->sd.entity.ops = &sc3332_entity_ops;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto free_controls;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto clean_entity;
	pm_runtime_set_suspended(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto disable_pm;
	dev_info(dev, "SC3332 ID 0xcc44, 2304x1296 RAW10 sensor registered\n");
	return 0;

disable_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&sensor->sd);
clean_entity:
	media_entity_cleanup(&sensor->sd.entity);
free_controls:
	v4l2_ctrl_handler_free(&sensor->controls);
	return ret;
}

static void sc3332_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc3332 *sensor = to_sc3332(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc3332_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->controls);
}

static const struct dev_pm_ops sc3332_pm_ops = {
	RUNTIME_PM_OPS(sc3332_power_off, sc3332_power_on, NULL)
};

static const struct of_device_id sc3332_match[] = {
	{ .compatible = "smartsens,sc3332" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc3332_match);

static struct i2c_driver sc3332_driver = {
	.probe = sc3332_probe,
	.remove = sc3332_remove,
	.driver = {
		.name = "sc3332",
		.of_match_table = sc3332_match,
		.pm = pm_ptr(&sc3332_pm_ops),
	},
};
module_i2c_driver(sc3332_driver);
MODULE_DESCRIPTION("SmartSens SC3332 camera sensor");
MODULE_LICENSE("GPL");
