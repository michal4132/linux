// SPDX-License-Identifier: GPL-2.0-only
/* EV330 ASIC clocks, peripheral gates and resets. */
#include <dt-bindings/clock/anyka,ak3918ev330.h>
#include <dt-bindings/reset/anyka,ak3918ev330.h>

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>

/* Resource starts at SYSCTRL + 0x08; IRQ registers start after its end. */
#define EV_PLL		0x00
#define EV_PERI_PLL	0x0c
#define EV_CSI_CLK	0x10
#define EV_CSI_DIV	GENMASK(15, 10)
#define EV_CSI_ENABLE	BIT(18)
#define EV_CSI_VALID	BIT(19)
#define EV_GATE		0x14
#define EV_RESET	0x18
#define EV_SD0_BIT	1
#define EV_UART0_BIT	7
#define EV_L2_BIT	9
#define EV_USB_BIT	15
#define EV_I2C0_BIT	10

static const unsigned int ev330_reset_bits[] = {
	[EV330_RESET_SD0] = EV_SD0_BIT,
	[EV330_RESET_USB] = EV_USB_BIT,
	[EV330_RESET_I2C0] = EV_I2C0_BIT,
	[EV330_RESET_MIPI0] = 16,
	[EV330_RESET_ISP] = 19,
	[EV330_RESET_ENCODER] = 20,
	[EV330_RESET_AES] = 14,
};

static const struct ev330_gate_desc {
	const char *name;
	unsigned int id;
	unsigned int bit;
	bool parent_vclk;
} ev330_gate_descs[] = {
	{ "ev330-sd0", EV330_CLK_SD0, EV_SD0_BIT, false },
	{ "ev330-uart0", EV330_CLK_UART0, EV_UART0_BIT, false },
	{ "ev330-l2", EV330_CLK_L2, EV_L2_BIT, false },
	{ "ev330-usb", EV330_CLK_USB, EV_USB_BIT, false },
	{ "ev330-i2c0", EV330_CLK_I2C0, EV_I2C0_BIT, false },
	{ "ev330-mipi", EV330_CLK_MIPI0, 16, false },
	{ "ev330-isp", EV330_CLK_ISP, 19, true },
	{ "ev330-encoder", EV330_CLK_ENCODER, 20, true },
	{ "ev330-aes", EV330_CLK_AES, 14, false },
};

struct ev330_clocks;

struct ev330_gate {
	struct clk_hw hw;
	struct ev330_clocks *controller;
	unsigned int bit;
};

struct ev330_clocks {
	void __iomem *base;
	void __iomem *cpu_pll;
	bool rate_locked;
	struct clk_hw core;
	struct clk_hw vclk;
	struct clk_hw gclk;
	/* Serializes read-modify-write of the shared clock and reset registers. */
	spinlock_t lock;
	struct reset_controller_dev reset;
	struct ev330_gate gates[ARRAY_SIZE(ev330_gate_descs)];
	struct clk_hw sensor;
	struct clk_hw pixel;
	struct clk_hw_onecell_data *data;
};

static struct ev330_gate *to_ev330_gate(struct clk_hw *hw)
{
	return container_of(hw, struct ev330_gate, hw);
}

static unsigned long ev330_core_rate(struct clk_hw *hw, unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, core);
	u32 val = readl(c->base + EV_PLL);
	unsigned int m = val & 0xff, n = (val >> 8) & 0xf;
	unsigned int od = (val >> 12) & 3;

	return n ? div_u64((u64)parent * m, n << od) : 0;
}

static int ev330_core_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	if (req->rate == ev330_core_rate(hw, req->best_parent_rate))
		return 0;
	/* The board's validated video operating point. */
	return req->rate == 640000000 && req->best_parent_rate == 12000000 ?
		0 : -EINVAL;
}

static int ev330_core_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, core);
	unsigned long flags;
	u32 val, cpu;
	int ret;

	/* UART and SD divisors must not change underneath active consumers. */
	if (c->rate_locked)
		return -EBUSY;
	if (!c->cpu_pll)
		return -EOPNOTSUPP;
	if (rate != 640000000 || parent != 12000000)
		return -EINVAL;
	spin_lock_irqsave(&c->lock, flags);
	val = readl(c->base + EV_PLL);
	cpu = readl(c->cpu_pll);
	if ((val & BIT(23)) || (cpu & BIT(28))) {
		ret = -EBUSY;
		goto unlock;
	}
	/* Preserve the VCLK/GCLK dividers and unrelated system controls. */
	val &= ~GENMASK(13, 0);
	writel(val | BIT(23) | (3 << 8) | 160, c->base + EV_PLL);
	writel(cpu | BIT(28), c->cpu_pll);
	ret = readl_poll_timeout_atomic(c->base + EV_PLL, val,
					!(val & BIT(23)), 1, 10000);
unlock:
	spin_unlock_irqrestore(&c->lock, flags);
	return ret;
}

static const struct clk_ops ev330_core_ops = {
	.recalc_rate = ev330_core_rate,
	.determine_rate = ev330_core_determine_rate,
	.set_rate = ev330_core_set_rate,
};

static unsigned long ev330_vclk_rate(struct clk_hw *hw, unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, vclk);
	u32 val = readl(c->base + EV_PLL);

	return parent >> max(1U, (val >> 17) & 7);
}

static unsigned long ev330_gclk_rate(struct clk_hw *hw, unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, gclk);

	return parent >> !!(readl(c->base + EV_PLL) & BIT(24));
}

static const struct clk_ops ev330_vclk_ops = {
	.recalc_rate = ev330_vclk_rate,
};

static const struct clk_ops ev330_gclk_ops = {
	.recalc_rate = ev330_gclk_rate,
};

static void ev330_update(struct ev330_clocks *c, unsigned int reg,
			 unsigned int bit, bool set)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&c->lock, flags);
	val = readl(c->base + reg);
	val = set ? val | BIT(bit) : val & ~BIT(bit);
	writel(val, c->base + reg);
	readl(c->base + reg);
	spin_unlock_irqrestore(&c->lock, flags);
}

static int ev330_clock_enable(struct clk_hw *hw)
{
	struct ev330_gate *gate = to_ev330_gate(hw);

	ev330_update(gate->controller, EV_GATE, gate->bit, false);
	return 0;
}

static void ev330_clock_disable(struct clk_hw *hw)
{
	struct ev330_gate *gate = to_ev330_gate(hw);

	ev330_update(gate->controller, EV_GATE, gate->bit, true);
}

static int ev330_clock_enabled(struct clk_hw *hw)
{
	struct ev330_gate *gate = to_ev330_gate(hw);

	return !(readl(gate->controller->base + EV_GATE) & BIT(gate->bit));
}

static const struct clk_ops ev330_clock_ops = {
	.enable = ev330_clock_enable,
	.disable = ev330_clock_disable,
	.is_enabled = ev330_clock_enabled,
};

/* CSI0 SCLK is derived from the peripheral PLL, not the ASIC clock. */
static unsigned long ev330_peri_rate(struct ev330_clocks *c,
				     unsigned long parent)
{
	u32 val = readl(c->base + EV_PERI_PLL);
	unsigned int n = (val >> 8) & 0xf;

	if (!n)
		return 0;
	return div_u64((u64)parent * (val & 0xff), n << ((val >> 12) & 3));
}

static unsigned long ev330_sensor_rate(struct clk_hw *hw, unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);
	u32 val = readl(c->base + EV_CSI_CLK);

	return ev330_peri_rate(c, parent) / (((val & EV_CSI_DIV) >> 10) + 1);
}

static int ev330_sensor_determine_rate(struct clk_hw *hw,
				       struct clk_rate_request *req)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);
	unsigned long pll = ev330_peri_rate(c, req->best_parent_rate);
	unsigned int div;

	if (!req->rate || !pll)
		return -EINVAL;
	div = clamp_val(DIV_ROUND_CLOSEST(pll, req->rate), 1, 64);
	req->rate = pll / div;
	return 0;
}

static int ev330_sensor_set_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);
	unsigned long pll = ev330_peri_rate(c, parent), flags;
	unsigned int div;
	u32 val;

	if (!rate || !pll)
		return -EINVAL;
	div = DIV_ROUND_CLOSEST(pll, rate);
	if (!div || div > 64)
		return -EINVAL;
	spin_lock_irqsave(&c->lock, flags);
	val = readl(c->base + EV_CSI_CLK);
	val &= ~(EV_CSI_DIV | EV_CSI_ENABLE | EV_CSI_VALID);
	writel(val | ((div - 1) << 10), c->base + EV_CSI_CLK);
	readl(c->base + EV_CSI_CLK);
	spin_unlock_irqrestore(&c->lock, flags);
	return 0;
}

static int ev330_sensor_enable(struct clk_hw *hw)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);

	ev330_update(c, EV_CSI_CLK, 19, true);
	ev330_update(c, EV_CSI_CLK, 18, true);
	return 0;
}

static void ev330_sensor_disable(struct clk_hw *hw)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);

	ev330_update(c, EV_CSI_CLK, 18, false);
}

static int ev330_sensor_enabled(struct clk_hw *hw)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, sensor);

	return !!(readl(c->base + EV_CSI_CLK) & EV_CSI_ENABLE);
}

static const struct clk_ops ev330_sensor_ops = {
	.enable = ev330_sensor_enable,
	.disable = ev330_sensor_disable,
	.is_enabled = ev330_sensor_enabled,
	.recalc_rate = ev330_sensor_rate,
	.determine_rate = ev330_sensor_determine_rate,
	.set_rate = ev330_sensor_set_rate,
};

/* Internal CSI clock and its fixed MIPI0 input route. */
static unsigned long ev330_pixel_rate(struct clk_hw *hw, unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, pixel);
	u32 val = readl(c->base + EV_CSI_CLK);

	return ev330_peri_rate(c, parent) / (((val >> 20) & 0x3f) + 1);
}

static int ev330_pixel_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, pixel);
	unsigned long pll = ev330_peri_rate(c, req->best_parent_rate);
	unsigned int div;

	if (!req->rate || !pll)
		return -EINVAL;
	div = clamp_val(DIV_ROUND_CLOSEST(pll, req->rate), 1, 64);
	req->rate = pll / div;
	return 0;
}

static int ev330_pixel_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, pixel);
	unsigned long pll = ev330_peri_rate(c, parent), flags;
	unsigned int div;
	u32 val;
	int ret;

	if (!rate || !pll)
		return -EINVAL;
	div = DIV_ROUND_CLOSEST(pll, rate);
	if (!div || div > 64)
		return -EINVAL;
	spin_lock_irqsave(&c->lock, flags);
	ret = readl_poll_timeout_atomic(c->base + EV_CSI_CLK, val,
					!(val & BIT(29)), 1, 1000);
	if (!ret) {
		val &= ~(GENMASK(25, 20) | BIT(28));
		writel(val | ((div - 1) << 20) | BIT(29), c->base + EV_CSI_CLK);
		ret = readl_poll_timeout_atomic(c->base + EV_CSI_CLK, val,
						!(val & BIT(29)), 1, 1000);
	}
	spin_unlock_irqrestore(&c->lock, flags);
	return ret;
}

static int ev330_pixel_enable(struct clk_hw *hw)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, pixel);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&c->lock, flags);
	val = readl(c->base + EV_PERI_PLL);
	val &= ~(BIT(31) | GENMASK(27, 24));
	writel(val | BIT(24) | BIT(26), c->base + EV_PERI_PLL);
	val = readl(c->base + EV_CSI_CLK);
	writel(val | BIT(28), c->base + EV_CSI_CLK);
	readl(c->base + EV_CSI_CLK);
	spin_unlock_irqrestore(&c->lock, flags);
	return 0;
}

static void ev330_pixel_disable(struct clk_hw *hw)
{
	struct ev330_clocks *c = container_of(hw, struct ev330_clocks, pixel);

	ev330_update(c, EV_CSI_CLK, 28, false);
}

static const struct clk_ops ev330_pixel_ops = {
	.enable = ev330_pixel_enable,
	.disable = ev330_pixel_disable,
	.recalc_rate = ev330_pixel_rate,
	.determine_rate = ev330_pixel_determine_rate,
	.set_rate = ev330_pixel_set_rate,
};

static int ev330_reset_assert(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	struct ev330_clocks *c = container_of(rcdev, struct ev330_clocks, reset);

	ev330_update(c, EV_RESET, ev330_reset_bits[id], true);
	return 0;
}

static int ev330_reset_deassert(struct reset_controller_dev *rcdev,
				unsigned long id)
{
	struct ev330_clocks *c = container_of(rcdev, struct ev330_clocks, reset);

	ev330_update(c, EV_RESET, ev330_reset_bits[id], false);
	return 0;
}

static int ev330_reset_status(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	struct ev330_clocks *c = container_of(rcdev, struct ev330_clocks, reset);

	return !!(readl(c->base + EV_RESET) & BIT(ev330_reset_bits[id]));
}

static int ev330_reset_pulse(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	ev330_reset_assert(rcdev, id);
	if (ev330_reset_bits[id] == EV_USB_BIT)
		usleep_range(1000, 2000);
	else
		udelay(10);
	return ev330_reset_deassert(rcdev, id);
}

static const struct reset_control_ops ev330_reset_ops = {
	.assert = ev330_reset_assert,
	.deassert = ev330_reset_deassert,
	.status = ev330_reset_status,
	.reset = ev330_reset_pulse,
};

static int ev330_clocks_probe(struct platform_device *pdev)
{
	const struct clk_parent_data parent = { .index = 0 };
	struct device *dev = &pdev->dev;
	struct ev330_clocks *c;
	struct resource *resource;
	unsigned int i;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(c->base))
		return PTR_ERR(c->base);
	spin_lock_init(&c->lock);
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (resource) {
		c->cpu_pll = devm_ioremap_resource(dev, resource);
		if (IS_ERR(c->cpu_pll))
			return PTR_ERR(c->cpu_pll);
	}
	c->data = devm_kzalloc(dev, struct_size(c->data, hws,
						ARRAY_SIZE(ev330_gate_descs) + 3),
			       GFP_KERNEL);
	if (!c->data)
		return -ENOMEM;
	c->data->num = ARRAY_SIZE(ev330_gate_descs) + 3;
	{
		struct clk_init_data init = {
			.name = "ev330-core-pll",
			.ops = &ev330_core_ops,
			.parent_data = &parent,
			.num_parents = 1,
		};

		c->core.init = &init;
		ret = devm_clk_hw_register(dev, &c->core);
		if (ret)
			return ret;
		c->data->hws[EV330_CLK_CORE_PLL] = &c->core;
	}
	{
		const struct clk_hw *core = &c->core;
		struct clk_init_data init = {
			.name = "ev330-vclk",
			.ops = &ev330_vclk_ops,
			.parent_hws = &core,
			.num_parents = 1,
		};

		c->vclk.init = &init;
		ret = devm_clk_hw_register(dev, &c->vclk);
		if (ret)
			return ret;
	}
	{
		const struct clk_hw *vclk = &c->vclk;
		struct clk_init_data init = {
			.name = "ev330-gclk",
			.ops = &ev330_gclk_ops,
			.parent_hws = &vclk,
			.num_parents = 1,
		};

		c->gclk.init = &init;
		ret = devm_clk_hw_register(dev, &c->gclk);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(ev330_gate_descs); i++) {
		const struct ev330_gate_desc *desc = &ev330_gate_descs[i];
		const struct clk_hw *source = desc->parent_vclk ?
			&c->vclk : &c->gclk;
		struct clk_init_data init = {
			.name = desc->name,
			.ops = &ev330_clock_ops,
			.parent_hws = &source,
			.num_parents = 1,
			/* Legacy UART DTs also require L2 without a clock handle. */
			.flags = desc->id == EV330_CLK_L2 ? CLK_IS_CRITICAL : 0,
		};

		c->gates[i].controller = c;
		c->gates[i].bit = desc->bit;
		c->gates[i].hw.init = &init;
		ret = devm_clk_hw_register(dev, &c->gates[i].hw);
		if (ret)
			return ret;
		c->data->hws[desc->id] = &c->gates[i].hw;
	}
	{
		struct clk_init_data init = {
			.name = "ev330-csi0-sclk",
			.ops = &ev330_sensor_ops,
			.parent_data = &parent,
			.num_parents = 1,
			.flags = CLK_SET_RATE_GATE,
		};

		c->sensor.init = &init;
		ret = devm_clk_hw_register(dev, &c->sensor);
		if (ret)
			return ret;
		c->data->hws[EV330_CLK_CSI0_SCLK] = &c->sensor;
	}
	{
		struct clk_init_data init = {
			.name = "ev330-csi0-pclk",
			.ops = &ev330_pixel_ops,
			.parent_data = &parent,
			.num_parents = 1,
			.flags = CLK_SET_RATE_GATE,
		};

		c->pixel.init = &init;
		ret = devm_clk_hw_register(dev, &c->pixel);
		if (ret)
			return ret;
		c->data->hws[EV330_CLK_CSI0_PCLK] = &c->pixel;
	}
	c->reset.owner = THIS_MODULE;
	c->reset.ops = &ev330_reset_ops;
	c->reset.of_node = dev->of_node;
	c->reset.nr_resets = ARRAY_SIZE(ev330_reset_bits);
	ret = devm_reset_controller_register(dev, &c->reset);
	if (ret)
		return ret;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, c->data);
	/* assigned-clock-rates is applied before any consumer can probe. */
	c->rate_locked = true;
	return ret;
}

static const struct of_device_id ev330_clocks_match[] = {
	{ .compatible = "anyka,ak3918ev330-clocks" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_clocks_match);

static struct platform_driver ev330_clocks_driver = {
	.probe = ev330_clocks_probe,
	.driver = {
		.name = "anyka-ev330-clocks",
		.of_match_table = ev330_clocks_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ev330_clocks_driver);
MODULE_DESCRIPTION("Anyka EV330 ASIC clock gates and resets");
MODULE_LICENSE("GPL");
