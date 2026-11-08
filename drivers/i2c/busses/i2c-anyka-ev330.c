// SPDX-License-Identifier: GPL-2.0-only
/*
 * Anyka EV330 I2C controller.
 * Register layout cross-checked against the board's stock ak_i2c.ko and
 * OpenIPC's GPL-2 i2c-ak39-v2.c (f7a95f6244280094c54cc5e22ded87e0959b31ca).
 * Each message ends with STOP; repeated START is not implemented.
 */
#include <linux/clk.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define EV_CTRL		0x00
#define EV_ADDR		0x08
#define EV_DATA		0x10
#define EV_NACK		BIT(27)
#define EV_READ		(BIT(26) | BIT(24) | BIT(23) | BIT(22))
#define EV_WRITE	BIT(23)
#define EV_DONE		BIT(13)
#define EV_INIT		(BIT(24) | BIT(14) | GENMASK(16, 15))
#define EV_DIV_MAX	8192
#define EV_FIFO_SIZE	16

struct ev330_i2c {
	void __iomem *base;
	struct reset_control *reset;
	struct i2c_adapter adapter;
	u32 control;
};

static int ev330_i2c_xfer(struct i2c_adapter *adapter,
			  struct i2c_msg *msgs, int num)
{
	struct ev330_i2c *i2c = i2c_get_adapdata(adapter);
	struct i2c_msg *msg = msgs;
	u32 control, word;
	unsigned int i, j;
	int ret;

	/* Refuse protocol variants before putting anything on the bus. */
	if (num != 1 || (msg->flags & ~(I2C_M_RD | I2C_M_DMA_SAFE | I2C_M_STOP)))
		return -EOPNOTSUPP;

	if (!(msg->flags & I2C_M_RD)) {
		for (i = 0; i < msg->len; i += 4) {
			word = 0;
			for (j = 0; j < 4 && i + j < msg->len; j++)
				word |= (u32)msg->buf[i + j] << (8 * j);
			writel(word, i2c->base + EV_DATA + i);
		}
	}
	writel((msg->addr << 1) | !!(msg->flags & I2C_M_RD) | 0x300,
	       i2c->base + EV_ADDR);
	control = i2c->control | (msg->len << 17);
	control |= msg->flags & I2C_M_RD ? EV_READ : EV_WRITE;
	writel(control, i2c->base + EV_CTRL);
	ret = readl_poll_timeout(i2c->base + EV_CTRL, control,
				 control & EV_DONE, 10, 100000);
	if (ret) {
		/* Stop the controller before allowing another caller to use it. */
		reset_control_reset(i2c->reset);
		writel(i2c->control, i2c->base + EV_CTRL);
		return ret;
	}
	if (control & EV_NACK)
		return -ENXIO;

	if (msg->flags & I2C_M_RD) {
		for (i = 0; i < msg->len; i += 4) {
			word = readl(i2c->base + EV_DATA + i);
			for (j = 0; j < 4 && i + j < msg->len; j++)
				msg->buf[i + j] = word >> (8 * j);
		}
	}
	return 1;
}

static u32 ev330_i2c_functionality(struct i2c_adapter *adapter)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_BYTE;
}

static const struct i2c_algorithm ev330_i2c_algorithm = {
	.xfer = ev330_i2c_xfer,
	.functionality = ev330_i2c_functionality,
};

static const struct i2c_adapter_quirks ev330_i2c_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN | I2C_AQ_NO_REP_START,
	.max_num_msgs = 1,
	.max_write_len = EV_FIFO_SIZE,
	.max_read_len = EV_FIFO_SIZE,
};

static int ev330_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_i2c *i2c;
	struct clk *clk;
	unsigned long rate, div;
	u32 frequency = I2C_MAX_STANDARD_MODE_FREQ;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;
	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to enable clock\n");
	i2c->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(i2c->reset))
		return dev_err_probe(dev, PTR_ERR(i2c->reset), "failed to get reset\n");
	device_property_read_u32(dev, "clock-frequency", &frequency);
	if (!frequency || frequency > I2C_MAX_FAST_MODE_FREQ)
		return -EINVAL;
	rate = clk_get_rate(clk);
	div = DIV_ROUND_UP(rate, 2 * frequency);
	if (!div || div > EV_DIV_MAX)
		return -EINVAL;
	/* Use the stock board's maximum SDA hold setting (three steps). */
	i2c->control = EV_INIT | (div - 1);
	ret = reset_control_reset(i2c->reset);
	if (ret)
		return ret;
	writel(i2c->control, i2c->base + EV_CTRL);
	i2c->adapter.owner = THIS_MODULE;
	i2c->adapter.algo = &ev330_i2c_algorithm;
	i2c->adapter.quirks = &ev330_i2c_quirks;
	i2c->adapter.dev.parent = dev;
	i2c->adapter.dev.of_node = dev->of_node;
	strscpy(i2c->adapter.name, "Anyka EV330 I2C");
	i2c_set_adapdata(&i2c->adapter, i2c);
	return devm_i2c_add_adapter(dev, &i2c->adapter);
}

static const struct of_device_id ev330_i2c_match[] = {
	{ .compatible = "anyka,ak3918ev330-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_i2c_match);

static struct platform_driver ev330_i2c_driver = {
	.probe = ev330_i2c_probe,
	.driver = {
		.name = "i2c-anyka-ev330",
		.of_match_table = ev330_i2c_match,
	},
};
module_platform_driver(ev330_i2c_driver);

MODULE_DESCRIPTION("Anyka EV330 I2C controller");
MODULE_LICENSE("GPL");
