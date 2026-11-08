// SPDX-License-Identifier: GPL-2.0-only
/* Anyka AK3918EV330 host-only MUSB integration. */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/soc/anyka/ev330-l2.h>

#include "musb_core.h"

#include "anyka-ev330-dma.h"

#define EV330_PHY_MODE_MASK	GENMASK(13, 6)
#define EV330_PHY_HOST_MODE	0x17c0
#define EV330_PHY_STATE_MASK	GENMASK(2, 0)
#define EV330_PHY_RESET		BIT(0)
#define EV330_PHY_RUN		(BIT(1) | BIT(2))
#define EV330_USB_SIGNAL_MASK	GENMASK(31, 30)

struct ev330_usb {
	struct platform_device *musb;
	struct reset_control *reset;
	void __iomem *phy;
	void __iomem *signals;
	u32 saved_phy;
	u32 saved_signals;
};

static void ev330_usb_update(void __iomem *reg, u32 mask, u32 value)
{
	writel((readl(reg) & ~mask) | (value & mask), reg);
	readl(reg);
}

static irqreturn_t ev330_musb_interrupt(int irq, void *data)
{
	struct musb *musb = data;
	unsigned long flags;
	irqreturn_t ret = IRQ_NONE;

	spin_lock_irqsave(&musb->lock, flags);
	/* Interrupt status is cleared by reading, as in the vendor HCD. */
	musb->int_usb = musb_readb(musb->mregs, MUSB_INTRUSB);
	/* Disabled sources, especially SOF, still latch in INTRUSB. */
	musb->int_usb &= musb_readb(musb->mregs, MUSB_INTRUSBE);
	musb->int_tx = musb_readw(musb->mregs, MUSB_INTRTX);
	musb->int_rx = musb_readw(musb->mregs, MUSB_INTRRX);
	if (musb->int_usb || musb->int_tx || musb->int_rx)
		ret = musb_interrupt(musb);
	spin_unlock_irqrestore(&musb->lock, flags);

	return ret;
}

static void ev330_musb_set_vbus(struct musb *musb, int on)
{
	u8 devctl = musb_readb(musb->mregs, MUSB_DEVCTL);

	/* The board supplies VBUS; SESSION controls the host connection. */
	if (on) {
		devctl |= MUSB_DEVCTL_SESSION;
		musb->is_active = 1;
		musb_set_state(musb, OTG_STATE_A_WAIT_VRISE);
		MUSB_HST_MODE(musb);
	} else {
		devctl &= ~MUSB_DEVCTL_SESSION;
		musb->is_active = 0;
		musb_set_state(musb, OTG_STATE_A_IDLE);
	}
	musb_writeb(musb->mregs, MUSB_DEVCTL, devctl);
}

static int ev330_musb_init(struct musb *musb)
{
	musb->isr = ev330_musb_interrupt;
	return 0;
}

static const struct musb_platform_ops ev330_musb_ops = {
	.quirks = MUSB_INDEXED_EP | MUSB_DMA_SHARED_CHANNEL,
	.dma_init = ev330_dma_create,
	.dma_exit = ev330_dma_destroy,
	.init = ev330_musb_init,
	.set_vbus = ev330_musb_set_vbus,
};

static const struct musb_hdrc_config ev330_musb_config = {
	.num_eps = 5,
};

static void ev330_usb_restore(void *data)
{
	struct ev330_usb *usb = data;

	reset_control_assert(usb->reset);
	ev330_usb_update(usb->phy, EV330_PHY_MODE_MASK | EV330_PHY_STATE_MASK,
			 usb->saved_phy);
	ev330_usb_update(usb->signals, EV330_USB_SIGNAL_MASK, usb->saved_signals);
}

static int ev330_usb_probe(struct platform_device *pdev)
{
	const struct musb_hdrc_platform_data pdata = {
		.mode = MUSB_HOST,
		.config = &ev330_musb_config,
		.platform_ops = &ev330_musb_ops,
	};
	struct device *dev = &pdev->dev;
	struct platform_device_info info = {
		.name = "musb-hdrc",
		.id = PLATFORM_DEVID_AUTO,
		.parent = dev,
		.data = &pdata,
		.size_data = sizeof(pdata),
		.dma_mask = DMA_BIT_MASK(32),
	};
	struct resource resources[3];
	struct resource *res;
	struct ev330_usb *usb;
	struct clk *clk;
	int irq, ret;

	usb = devm_kzalloc(dev, sizeof(*usb), GFP_KERNEL);
	if (!usb)
		return -ENOMEM;
	usb->phy = devm_platform_ioremap_resource_byname(pdev, "phy-control");
	if (IS_ERR(usb->phy))
		return PTR_ERR(usb->phy);
	usb->signals = devm_platform_ioremap_resource_byname(pdev, "usb-signals");
	if (IS_ERR(usb->signals))
		return PTR_ERR(usb->signals);
	usb->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(usb->reset))
		return dev_err_probe(dev, PTR_ERR(usb->reset), "Cannot get reset\n");
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "Cannot enable clock\n");
	irq = platform_get_irq_byname(pdev, "mc");
	if (irq < 0)
		return irq;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	resources[0] = *res;
	resources[1] = (struct resource)DEFINE_RES_IRQ_NAMED(irq, "mc");
	info.res = resources;
	info.num_res = 2;
	irq = platform_get_irq_byname_optional(pdev, "dma");
	if (irq == -EPROBE_DEFER)
		return irq;
	if (irq >= 0) {
		resources[2] = (struct resource)DEFINE_RES_IRQ_NAMED(irq, "dma");
		info.num_res++;
	}

	/* Resolve the supplier before registering the MUSB child. */
	if (IS_ENABLED(CONFIG_USB_ANYKA_EV330_DMA) &&
	    of_find_property(dev->of_node, "anyka,l2", NULL)) {
		struct ev330_l2 *l2 = ev330_l2_get(dev);

		if (IS_ERR(l2))
			return dev_err_probe(dev, PTR_ERR(l2), "Cannot get L2 provider\n");
	}

	usb->saved_phy = readl(usb->phy);
	usb->saved_signals = readl(usb->signals);
	ret = devm_add_action_or_reset(dev, ev330_usb_restore, usb);
	if (ret)
		return ret;
	ret = reset_control_reset(usb->reset);
	if (ret)
		return ret;

	/* Preserve unrelated I2S and system-control fields. */
	ev330_usb_update(usb->phy, EV330_PHY_MODE_MASK, EV330_PHY_HOST_MODE);
	ev330_usb_update(usb->phy, EV330_PHY_STATE_MASK, EV330_PHY_RESET);
	usleep_range(1000, 2000);
	ev330_usb_update(usb->phy, EV330_PHY_STATE_MASK, EV330_PHY_RUN);
	ev330_usb_update(usb->signals, EV330_USB_SIGNAL_MASK, EV330_USB_SIGNAL_MASK);

	usb->musb = platform_device_register_full(&info);
	if (IS_ERR(usb->musb))
		return PTR_ERR(usb->musb);
	platform_set_drvdata(pdev, usb);
	return 0;
}

static void ev330_usb_remove(struct platform_device *pdev)
{
	struct ev330_usb *usb = platform_get_drvdata(pdev);

	platform_device_unregister(usb->musb);
}

static const struct of_device_id ev330_usb_match[] = {
	{ .compatible = "anyka,ak3918ev330-musb" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_usb_match);

static struct platform_driver ev330_usb_driver = {
	.probe = ev330_usb_probe,
	.remove = ev330_usb_remove,
	.driver = {
		.name = "anyka-ev330-musb",
		.of_match_table = ev330_usb_match,
	},
};
module_platform_driver(ev330_usb_driver);

MODULE_DESCRIPTION("Anyka EV330 MUSB host integration");
MODULE_LICENSE("GPL");
