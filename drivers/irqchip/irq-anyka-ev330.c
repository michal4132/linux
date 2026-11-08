// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Anyka EV330 interrupt controller.
 * Register sequences derived from Anyka's ak_irq.c and entry-macro.S.
 * Copyright (C) 2018 Anyka(Guangzhou) Microelectronics Technology Co., Ltd.
 * Original authors: Feilong Dong and Guohong Ye.
 */
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/spinlock.h>
#include <asm/exception.h>

#define EV330_IRQ_ENABLE	0x24
#define EV330_FIQ_ENABLE	0x28
#define EV330_SYS_ENABLE	0x2c
#define EV330_SYS_STATUS	0x30
#define EV330_IRQ_STATUS	0x4c

struct ev330_irq_bank {
	void __iomem *base;
	struct irq_domain *domain;
	u32 enable;
	u32 status;
	u32 valid;
	raw_spinlock_t lock;
};

static struct ev330_irq_bank ev330_primary;
static struct ev330_irq_bank ev330_system;

static void ev330_irq_update(struct irq_data *d, bool enable)
{
	struct ev330_irq_bank *bank = irq_data_get_irq_chip_data(d);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&bank->lock, flags);
	val = readl(bank->base + bank->enable);
	if (enable)
		val |= BIT(d->hwirq);
	else
		val &= ~BIT(d->hwirq);
	writel(val, bank->base + bank->enable);
	raw_spin_unlock_irqrestore(&bank->lock, flags);
}

static void ev330_irq_mask(struct irq_data *d)
{
	ev330_irq_update(d, false);
}

static void ev330_irq_unmask(struct irq_data *d)
{
	ev330_irq_update(d, true);
}

static int ev330_irq_set_type(struct irq_data *d, unsigned int type)
{
	return type == IRQ_TYPE_LEVEL_HIGH ? 0 : -EINVAL;
}

static struct irq_chip ev330_irq_chip = {
	.name = "ev330",
	.irq_mask = ev330_irq_mask,
	/* Peripheral drivers clear their own level interrupt sources. */
	.irq_mask_ack = ev330_irq_mask,
	.irq_unmask = ev330_irq_unmask,
	.irq_set_type = ev330_irq_set_type,
};

static int ev330_irq_map(struct irq_domain *domain, unsigned int virq,
			 irq_hw_number_t hwirq)
{
	struct ev330_irq_bank *bank = domain->host_data;

	if (hwirq >= 32 || !(bank->valid & BIT(hwirq)))
		return -EINVAL;
	irq_set_chip_data(virq, bank);
	irq_set_chip_and_handler(virq, &ev330_irq_chip, handle_level_irq);
	irq_set_noprobe(virq);
	return 0;
}

static const struct irq_domain_ops ev330_irq_ops = {
	.map = ev330_irq_map,
	.xlate = irq_domain_xlate_twocell,
};

static void ev330_dispatch(struct ev330_irq_bank *bank)
{
	u32 pending = readl(bank->base + bank->status) &
		      readl(bank->base + bank->enable) & bank->valid;

	while (pending) {
		unsigned int bit = __ffs(pending);

		generic_handle_domain_irq(bank->domain, bit);
		pending &= ~BIT(bit);
	}
}

static void __exception_irq_entry ev330_handle_irq(struct pt_regs *regs)
{
	ev330_dispatch(&ev330_primary);
}

static void ev330_system_irq(struct irq_desc *desc)
{
	struct irq_chip *chip = irq_desc_get_chip(desc);

	chained_irq_enter(chip, desc);
	ev330_dispatch(&ev330_system);
	chained_irq_exit(chip, desc);
}

static int __init ev330_intc_init(struct device_node *node,
				  struct device_node *parent)
{
	struct ev330_irq_bank *bank = &ev330_primary;

	if (parent)
		return -EINVAL;
	bank->base = of_iomap(node, 0);
	if (!bank->base)
		return -ENOMEM;
	bank->enable = EV330_IRQ_ENABLE;
	bank->status = EV330_IRQ_STATUS;
	bank->valid = GENMASK(23, 1);
	raw_spin_lock_init(&bank->lock);
	writel(0, bank->base + EV330_IRQ_ENABLE);
	writel(0, bank->base + EV330_FIQ_ENABLE);
	writel(0, bank->base + EV330_SYS_ENABLE);
	bank->domain = irq_domain_create_linear(of_fwnode_handle(node), 32,
						&ev330_irq_ops, bank);
	if (!bank->domain) {
		iounmap(bank->base);
		return -ENOMEM;
	}
	set_handle_irq(ev330_handle_irq);
	return 0;
}

IRQCHIP_DECLARE(ev330_intc, "anyka,ak3918ev330-intc", ev330_intc_init);

static int __init ev330_system_init(struct device_node *node,
				    struct device_node *parent)
{
	struct ev330_irq_bank *bank = &ev330_system;
	unsigned int irq;

	if (!parent || !ev330_primary.domain)
		return -EINVAL;
	irq = irq_of_parse_and_map(node, 0);
	if (!irq)
		return -EINVAL;
	bank->base = ev330_primary.base;
	bank->enable = EV330_SYS_ENABLE;
	bank->status = EV330_SYS_STATUS;
	bank->valid = GENMASK(15, 0);
	raw_spin_lock_init(&bank->lock);
	bank->domain = irq_domain_create_linear(of_fwnode_handle(node), 16,
						&ev330_irq_ops, bank);
	if (!bank->domain) {
		irq_dispose_mapping(irq);
		return -ENOMEM;
	}
	irq_set_chained_handler(irq, ev330_system_irq);
	pr_info("EV330: primary and system IRQ domains ready\n");
	return 0;
}

IRQCHIP_DECLARE(ev330_system_intc, "anyka,ak3918ev330-system-intc",
		ev330_system_init);
