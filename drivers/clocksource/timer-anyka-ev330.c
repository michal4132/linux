// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Anyka EV330 timer 5 (clockevent) and timer 6 (clocksource).
 * Register sequences derived from Anyka's ak_timer.c/ak_timer_common.h.
 * Copyright (C) 2018 Anyka(Guangzhou) Microelectronics Technology Co., Ltd.
 * Original authors: Feilong Dong and Guohong Ye.
 */
#include <linux/clk.h>
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/interrupt.h>
#include <linux/irqflags.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/sched_clock.h>

#define EV330_COUNT	0x0
#define EV330_CONTROL	0x4
#define EV330_CLEAR	BIT(30)
#define EV330_FEED	BIT(29)
#define EV330_ENABLE	BIT(28)
#define EV330_PENDING	BIT(27)
#define EV330_READ_COUNT BIT(26)
#define EV330_ONESHOT	BIT(24)

static void __iomem *ev330_event_base;
static void __iomem *ev330_source_base;
static unsigned long ev330_timer_rate;

static int ev330_timer_shutdown(struct clock_event_device *evt)
{
	writel(EV330_CLEAR, ev330_event_base + EV330_CONTROL);
	return 0;
}

static int ev330_timer_next(unsigned long ticks, struct clock_event_device *evt)
{
	ev330_timer_shutdown(evt);
	writel(ticks, ev330_event_base + EV330_COUNT);
	writel(EV330_ENABLE | EV330_FEED | EV330_ONESHOT,
	       ev330_event_base + EV330_CONTROL);
	return 0;
}

static int ev330_timer_periodic(struct clock_event_device *evt)
{
	ev330_timer_shutdown(evt);
	writel(DIV_ROUND_CLOSEST(ev330_timer_rate, HZ) - 1,
	       ev330_event_base + EV330_COUNT);
	writel(EV330_ENABLE | EV330_FEED, ev330_event_base + EV330_CONTROL);
	return 0;
}

static struct clock_event_device ev330_event = {
	.name = "ev330-timer5",
	.rating = 200,
	.features = CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT,
	.set_state_shutdown = ev330_timer_shutdown,
	.set_state_oneshot = ev330_timer_shutdown,
	.set_state_periodic = ev330_timer_periodic,
	.tick_resume = ev330_timer_shutdown,
	.set_next_event = ev330_timer_next,
};

static irqreturn_t ev330_timer_interrupt(int irq, void *data)
{
	struct clock_event_device *evt = data;
	u32 ctrl = readl(ev330_event_base + EV330_CONTROL);

	if (!(ctrl & EV330_PENDING))
		return IRQ_NONE;
	/* Clear before the callback, which may program the next event. */
	writel((ctrl & ~EV330_FEED) | EV330_CLEAR,
	       ev330_event_base + EV330_CONTROL);
	evt->event_handler(evt);
	return IRQ_HANDLED;
}

static u64 notrace ev330_sched_read(void)
{
	unsigned long flags;
	u32 ctrl, count;

	/* The count register otherwise returns the reload value. UP-only SoC. */
	raw_local_irq_save(flags);
	ctrl = readl(ev330_source_base + EV330_CONTROL);
	writel(ctrl | EV330_READ_COUNT, ev330_source_base + EV330_CONTROL);
	count = readl(ev330_source_base + EV330_COUNT);
	writel(ctrl & ~EV330_READ_COUNT, ev330_source_base + EV330_CONTROL);
	raw_local_irq_restore(flags);
	return ~count;
}

static u64 ev330_clocksource_read(struct clocksource *cs)
{
	return ev330_sched_read();
}

static struct clocksource ev330_source = {
	.name = "ev330-timer6",
	.rating = 200,
	.read = ev330_clocksource_read,
	.mask = CLOCKSOURCE_MASK(32),
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
};

static int __init ev330_timer_init(struct device_node *node)
{
	struct clk *clk;
	int irq, ret;

	ev330_event_base = of_iomap(node, 0);
	ev330_source_base = of_iomap(node, 1);
	if (!ev330_event_base || !ev330_source_base) {
		ret = -ENOMEM;
		goto unmap;
	}
	irq = irq_of_parse_and_map(node, 0);
	if (!irq) {
		ret = -EINVAL;
		goto unmap;
	}
	clk = of_clk_get(node, 0);
	if (IS_ERR(clk)) {
		ret = PTR_ERR(clk);
		goto dispose_irq;
	}
	ret = clk_prepare_enable(clk);
	if (ret)
		goto put_clk;
	ev330_timer_rate = clk_get_rate(clk);
	if (ev330_timer_rate != 12000000) {
		ret = -EINVAL;
		goto disable_clk;
	}
	ev330_timer_shutdown(&ev330_event);
	writel(EV330_CLEAR, ev330_source_base + EV330_CONTROL);
	writel(U32_MAX, ev330_source_base + EV330_COUNT);
	writel(EV330_ENABLE | EV330_FEED,
	       ev330_source_base + EV330_CONTROL);

	ret = request_irq(irq, ev330_timer_interrupt, IRQF_TIMER,
			  "ev330-timer5", &ev330_event);
	if (ret)
		goto stop_source;
	ret = clocksource_register_hz(&ev330_source, ev330_timer_rate);
	if (ret)
		goto free_irq;

	ev330_event.cpumask = cpumask_of(0);
	ev330_event.irq = irq;
	sched_clock_register(ev330_sched_read, 32, ev330_timer_rate);
	/* Leave 100 us for event programming and interrupt delivery. */
	clockevents_config_and_register(&ev330_event, ev330_timer_rate,
					DIV_ROUND_UP(ev330_timer_rate, 10000), U32_MAX);
	pr_info("EV330: 12 MHz timer6 clocksource, timer5 event IRQ %d\n", irq);
	return 0;

free_irq:
	free_irq(irq, &ev330_event);
stop_source:
	writel(EV330_CLEAR, ev330_source_base + EV330_CONTROL);
disable_clk:
	clk_disable_unprepare(clk);
put_clk:
	clk_put(clk);
dispose_irq:
	irq_dispose_mapping(irq);
unmap:
	iounmap(ev330_source_base);
	iounmap(ev330_event_base);
	return ret;
}

TIMER_OF_DECLARE(ev330_timer, "anyka,ak3918ev330-timer", ev330_timer_init);
