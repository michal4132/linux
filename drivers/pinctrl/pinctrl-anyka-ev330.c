// SPDX-License-Identifier: GPL-2.0-only
/* EV330 peripheral pin groups, board GPIOs and pad pull resistors. */
#include <linux/bitmap.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>

#define EV330_GPIOS		86
#define EV330_GPIO_DIR		0x00
#define EV330_GPIO_OUT		0x0c
#define EV330_GPIO_IN		0x18
#define EV330_FIELDS_MAX	3

/* Resource indices. Older device trees describe the first 3 to 5 only. */
enum ev330_reg {
	EV330_GPIO,
	EV330_CON3,
	EV330_ANALOG,
	EV330_CON1,
	EV330_CON0,
	EV330_PULL0,
	EV330_PULL1,
	EV330_PULL3,
	EV330_REG_COUNT,
};

struct ev330_field {
	u8 reg;
	u32 mask;
	u32 value;
};

/*
 * A pad's pull resistor pulls in one fixed direction and is disabled by
 * setting its bit. Pads usable as GPIO carry the mux fields that select the
 * GPIO function.
 */
struct ev330_pad {
	struct pinctrl_pin_desc pin;
	bool gpio;
	bool input_only;
	bool has_pull;
	bool pull_up;
	u8 pull_reg;
	u8 pull_bit;
	struct ev330_field mux[EV330_FIELDS_MAX];
};

#define FIELD(r, m, v) { .reg = EV330_##r, .mask = (m), .value = (v) }
#define PULL(r, bit, up) \
	.has_pull = true, .pull_reg = EV330_##r, .pull_bit = (bit), .pull_up = (up)
#define PAD(p, ...) { .pin = PINCTRL_PIN(p, "gpio" #p), __VA_ARGS__ }
#define GPIO_PAD(p, ...) PAD(p, .gpio = true, __VA_ARGS__)

static const struct ev330_pad ev330_pads[] = {
	GPIO_PAD(5, PULL(PULL0, 5, true), .mux = { FIELD(CON0, GENMASK(7, 6), 0),
		 FIELD(CON1, BIT(31), 0), FIELD(ANALOG, BIT(29), 0) }),
	/* ISP PWM on pads 6/7 uses mux value 3. GPIO selects value 1. */
	GPIO_PAD(6, PULL(PULL1, 4, false), .mux = { FIELD(CON1, GENMASK(8, 7), BIT(7)) }),
	GPIO_PAD(7, PULL(PULL1, 5, false), .mux = { FIELD(CON1, GENMASK(10, 9), BIT(9)) }),
	GPIO_PAD(8, PULL(PULL1, 6, false), .mux = { FIELD(CON1, GENMASK(12, 11), BIT(11)) }),
	GPIO_PAD(9, PULL(PULL1, 7, false), .mux = { FIELD(CON1, GENMASK(14, 13), BIT(13)) }),
	PAD(27, PULL(PULL0, 6, true)),
	PAD(28, PULL(PULL0, 7, true)),
	PAD(31, PULL(PULL3, 4, true)),
	PAD(32, PULL(PULL3, 5, true)),
	PAD(33, PULL(PULL3, 6, true)),
	GPIO_PAD(34, PULL(PULL3, 7, true), .mux = { FIELD(CON3, GENMASK(11, 10), 0) }),
	GPIO_PAD(41, PULL(PULL3, 14, true), .mux = { FIELD(CON3, BIT(20), 0) }),
	GPIO_PAD(42, PULL(PULL3, 15, true), .mux = { FIELD(CON3, BIT(21), 0) }),
	GPIO_PAD(49, PULL(PULL0, 27, false)),
	PAD(64, PULL(PULL1, 0, false)),
	GPIO_PAD(66, PULL(PULL1, 2, false), .mux = { FIELD(CON1, GENMASK(4, 3), BIT(3)) }),
	GPIO_PAD(67, PULL(PULL1, 3, false), .mux = { FIELD(CON1, GENMASK(6, 5), BIT(5)) }),
	GPIO_PAD(69, PULL(PULL1, 9, false), .mux = { FIELD(CON1, GENMASK(18, 17), BIT(17)) }),
	PAD(70), PAD(71), PAD(72), PAD(73), PAD(74), PAD(75),
	GPIO_PAD(79, PULL(PULL3, 20, true), .mux = { FIELD(CON3, BIT(9), 0) }),
	GPIO_PAD(80, PULL(PULL0, 24, true), .mux = { FIELD(CON0, BIT(22), 0),
		 FIELD(CON1, GENMASK(30, 29), 0) }),
	GPIO_PAD(81, PULL(PULL0, 25, true), .mux = { FIELD(CON0, BIT(23), 0),
		 FIELD(CON1, GENMASK(30, 29), 0) }),
	GPIO_PAD(82, PULL(PULL0, 26, true)),
	GPIO_PAD(84, .input_only = true, .mux = { FIELD(ANALOG, GENMASK(28, 27), BIT(27)) }),
};

static const unsigned int ev330_sd_pins[] = { 31, 32, 33 };
static const unsigned int ev330_i2c_pins[] = { 27, 28 };
static const unsigned int ev330_csi_pins[] = { 64 };
static const unsigned int ev330_mipi_pins[] = { 70, 71, 72, 73, 74, 75 };

static const struct ev330_group {
	const char *name;
	const char *function;
	const unsigned int *pins;
	unsigned int count;
	struct ev330_field mux;
} ev330_groups[] = {
	{ "sd0-1bit", "sd0", ev330_sd_pins, ARRAY_SIZE(ev330_sd_pins),
	  FIELD(CON3, GENMASK(8, 6), GENMASK(8, 6)) },
	{ "i2c0", "i2c0", ev330_i2c_pins, ARRAY_SIZE(ev330_i2c_pins),
	  FIELD(CON0, BIT(8) | BIT(9), BIT(8) | BIT(9)) },
	{ "csi0-sclk", "csi0-sclk", ev330_csi_pins, ARRAY_SIZE(ev330_csi_pins),
	  FIELD(CON1, GENMASK(1, 0), 0) },
	{ "mipi0-2lane", "mipi0-2lane", ev330_mipi_pins, ARRAY_SIZE(ev330_mipi_pins),
	  FIELD(CON1, GENMASK(27, 19), GENMASK(24, 19)) },
};

struct ev330_pins {
	void __iomem *regs[EV330_REG_COUNT];
	/* Serializes read-modify-write of the mux, pull and GPIO registers. */
	spinlock_t lock;
	struct pinctrl_desc desc;
	struct pinctrl_dev *pctldev;
	struct gpio_chip chip;
};

static void ev330_update(struct ev330_pins *p, void __iomem *reg, u32 mask, u32 value)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&p->lock, flags);
	val = readl(reg);
	writel((val & ~mask) | value, reg);
	readl(reg);
	spin_unlock_irqrestore(&p->lock, flags);
}

static void ev330_apply(struct ev330_pins *p, const struct ev330_field *field)
{
	ev330_update(p, p->regs[field->reg], field->mask, field->value);
}

static const struct ev330_pad *ev330_find_pad(unsigned int pin)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(ev330_pads); i++)
		if (ev330_pads[i].pin.number == pin)
			return &ev330_pads[i];
	return NULL;
}

static int ev330_group_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(ev330_groups);
}

static const char *ev330_group_name(struct pinctrl_dev *pctldev, unsigned int selector)
{
	return ev330_groups[selector].name;
}

static int ev330_group_pins(struct pinctrl_dev *pctldev, unsigned int selector,
			    const unsigned int **pins, unsigned int *num_pins)
{
	*pins = ev330_groups[selector].pins;
	*num_pins = ev330_groups[selector].count;
	return 0;
}

static const struct pinctrl_ops ev330_pinctrl_ops = {
	.get_groups_count = ev330_group_count,
	.get_group_name = ev330_group_name,
	.get_group_pins = ev330_group_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_all,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static const char *ev330_function_name(struct pinctrl_dev *pctldev, unsigned int selector)
{
	return ev330_groups[selector].function;
}

static int ev330_function_groups(struct pinctrl_dev *pctldev, unsigned int selector,
				 const char * const **groups, unsigned int *num_groups)
{
	*groups = &ev330_groups[selector].name;
	*num_groups = 1;
	return 0;
}

static int ev330_set_mux(struct pinctrl_dev *pctldev, unsigned int function,
			 unsigned int group)
{
	struct ev330_pins *p = pinctrl_dev_get_drvdata(pctldev);

	if (function != group || !p->regs[ev330_groups[group].mux.reg])
		return -EINVAL;
	ev330_apply(p, &ev330_groups[group].mux);
	return 0;
}

static int ev330_gpio_request(struct pinctrl_dev *pctldev,
			      struct pinctrl_gpio_range *range, unsigned int pin)
{
	struct ev330_pins *p = pinctrl_dev_get_drvdata(pctldev);
	const struct ev330_pad *pad = ev330_find_pad(pin);

	if (!pad || !pad->gpio)
		return -EINVAL;
	for (unsigned int i = 0; i < EV330_FIELDS_MAX && pad->mux[i].mask; i++)
		ev330_apply(p, &pad->mux[i]);
	return 0;
}

static const struct pinmux_ops ev330_pinmux_ops = {
	.get_functions_count = ev330_group_count,
	.get_function_name = ev330_function_name,
	.get_function_groups = ev330_function_groups,
	.set_mux = ev330_set_mux,
	.gpio_request_enable = ev330_gpio_request,
	.strict = true,
};

static int ev330_pin_config_get(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *config)
{
	struct ev330_pins *p = pinctrl_dev_get_drvdata(pctldev);
	enum pin_config_param param = pinconf_to_config_param(*config);
	const struct ev330_pad *pad = ev330_find_pad(pin);
	bool enabled;

	if (!pad || !pad->has_pull || !p->regs[pad->pull_reg])
		return -ENOTSUPP;
	enabled = !(readl(p->regs[pad->pull_reg]) & BIT(pad->pull_bit));
	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		if (enabled)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		if (!pad->pull_up)
			return -ENOTSUPP;
		if (!enabled)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		if (pad->pull_up)
			return -ENOTSUPP;
		if (!enabled)
			return -EINVAL;
		break;
	default:
		return -ENOTSUPP;
	}
	*config = pinconf_to_config_packed(param, 1);
	return 0;
}

static int ev330_pin_config_set(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *configs, unsigned int num_configs)
{
	struct ev330_pins *p = pinctrl_dev_get_drvdata(pctldev);
	const struct ev330_pad *pad = ev330_find_pad(pin);

	if (!pad || !pad->has_pull || !p->regs[pad->pull_reg])
		return -ENOTSUPP;
	for (unsigned int i = 0; i < num_configs; i++) {
		bool disable;

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			disable = true;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			if (!pad->pull_up || pinconf_to_config_argument(configs[i]) != 1)
				return -EINVAL;
			disable = false;
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			if (pad->pull_up || pinconf_to_config_argument(configs[i]) != 1)
				return -EINVAL;
			disable = false;
			break;
		default:
			return -ENOTSUPP;
		}
		ev330_update(p, p->regs[pad->pull_reg], BIT(pad->pull_bit),
			     disable ? BIT(pad->pull_bit) : 0);
	}
	return 0;
}

static int ev330_pin_config_group_set(struct pinctrl_dev *pctldev, unsigned int selector,
				      unsigned long *configs, unsigned int num_configs)
{
	const struct ev330_group *group = &ev330_groups[selector];

	for (unsigned int i = 0; i < group->count; i++) {
		int ret = ev330_pin_config_set(pctldev, group->pins[i], configs, num_configs);

		if (ret)
			return ret;
	}
	return 0;
}

static const struct pinconf_ops ev330_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = ev330_pin_config_get,
	.pin_config_set = ev330_pin_config_set,
	.pin_config_group_set = ev330_pin_config_group_set,
};

static int ev330_gpio_valid(struct gpio_chip *gc, unsigned long *valid,
			    unsigned int ngpios)
{
	struct ev330_pins *p = gpiochip_get_data(gc);
	DECLARE_BITMAP(supported, EV330_GPIOS) = {};

	if (p->regs[EV330_PULL3]) {
		for (unsigned int i = 0; i < ARRAY_SIZE(ev330_pads); i++)
			if (ev330_pads[i].gpio)
				__set_bit(ev330_pads[i].pin.number, supported);
	} else {
		/* These are the GPIO ranges described by the original binding. */
		__set_bit(49, supported);
		__set_bit(84, supported);
		if (p->regs[EV330_CON1])
			__set_bit(69, supported);
	}
	bitmap_and(valid, valid, supported, ngpios);
	return 0;
}

static void __iomem *ev330_bank(struct ev330_pins *p, unsigned int reg, unsigned int offset)
{
	return p->regs[EV330_GPIO] + reg + (offset / 32) * 4;
}

static int ev330_gpio_input(struct gpio_chip *gc, unsigned int offset)
{
	struct ev330_pins *p = gpiochip_get_data(gc);

	ev330_update(p, ev330_bank(p, EV330_GPIO_DIR, offset), BIT(offset % 32), 0);
	return 0;
}

static int ev330_gpio_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct ev330_pins *p = gpiochip_get_data(gc);

	if (readl(ev330_bank(p, EV330_GPIO_DIR, offset)) & BIT(offset % 32))
		return GPIO_LINE_DIRECTION_OUT;
	return GPIO_LINE_DIRECTION_IN;
}

static int ev330_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct ev330_pins *p = gpiochip_get_data(gc);

	return !!(readl(ev330_bank(p, EV330_GPIO_IN, offset)) & BIT(offset % 32));
}

static int ev330_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct ev330_pins *p = gpiochip_get_data(gc);
	u32 bit = BIT(offset % 32);

	ev330_update(p, ev330_bank(p, EV330_GPIO_OUT, offset), bit, value ? bit : 0);
	return 0;
}

static int ev330_gpio_output(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct ev330_pins *p = gpiochip_get_data(gc);
	const struct ev330_pad *pad = ev330_find_pad(offset);

	if (!pad || pad->input_only)
		return -EINVAL;
	ev330_gpio_set(gc, offset, value);
	ev330_update(p, ev330_bank(p, EV330_GPIO_DIR, offset), BIT(offset % 32), BIT(offset % 32));
	return 0;
}

static int ev330_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pinctrl_pin_desc *pins;
	struct ev330_pins *p;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	pins = devm_kcalloc(dev, ARRAY_SIZE(ev330_pads), sizeof(*pins), GFP_KERNEL);
	if (!p || !pins)
		return -ENOMEM;
	for (unsigned int i = 0; i < EV330_REG_COUNT; i++) {
		if (i > EV330_ANALOG &&
		    !platform_get_resource(pdev, IORESOURCE_MEM, i))
			break;
		p->regs[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(p->regs[i]))
			return PTR_ERR(p->regs[i]);
	}
	spin_lock_init(&p->lock);

	for (unsigned int i = 0; i < ARRAY_SIZE(ev330_pads); i++)
		pins[i] = ev330_pads[i].pin;
	p->desc = (struct pinctrl_desc) {
		.name = "anyka-ev330-pinctrl",
		.pins = pins,
		.npins = ARRAY_SIZE(ev330_pads),
		.pctlops = &ev330_pinctrl_ops,
		.pmxops = &ev330_pinmux_ops,
		.confops = &ev330_pinconf_ops,
		.owner = THIS_MODULE,
	};
	ret = devm_pinctrl_register_and_init(dev, &p->desc, p, &p->pctldev);
	if (ret)
		return ret;
	ret = pinctrl_enable(p->pctldev);
	if (ret)
		return ret;

	p->chip.label = dev_name(dev);
	p->chip.parent = dev;
	p->chip.owner = THIS_MODULE;
	p->chip.base = -1;
	p->chip.ngpio = EV330_GPIOS;
	p->chip.init_valid_mask = ev330_gpio_valid;
	p->chip.request = gpiochip_generic_request;
	p->chip.free = gpiochip_generic_free;
	p->chip.set_config = gpiochip_generic_config;
	p->chip.get_config = gpiochip_generic_get_config;
	p->chip.direction_input = ev330_gpio_input;
	p->chip.get_direction = ev330_gpio_direction;
	p->chip.get = ev330_gpio_get;
	p->chip.set = ev330_gpio_set;
	p->chip.direction_output = ev330_gpio_output;
	return devm_gpiochip_add_data(dev, &p->chip, p);
}

static const struct of_device_id ev330_pinctrl_match[] = {
	{ .compatible = "anyka,ak3918ev330-pinctrl" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_pinctrl_match);

static struct platform_driver ev330_pinctrl_driver = {
	.probe = ev330_pinctrl_probe,
	.driver = {
		.name = "anyka-ev330-pinctrl",
		.of_match_table = ev330_pinctrl_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ev330_pinctrl_driver);
MODULE_DESCRIPTION("Anyka EV330 pin control and GPIO");
MODULE_LICENSE("GPL");
