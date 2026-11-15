// SPDX-License-Identifier: GPL-2.0-only
/*
 * Anyka AK3918EV330 watchdog
 *
 * Both registers only accept writes carrying their key in bits 31:24.
 */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/watchdog.h>

#define EV330_WDT_CONFIG		0x0
#define EV330_WDT_CONFIG_KEY		0x55000000
#define EV330_WDT_CONFIG_COUNT		GENMASK(23, 0)

#define EV330_WDT_CONTROL		0x4
#define EV330_WDT_CONTROL_KEY		0xaa000000
#define EV330_WDT_CONTROL_ENABLE	BIT(0)
#define EV330_WDT_CONTROL_FEED		BIT(1)

#define EV330_WDT_CLOCK_DIVIDER		256
#define EV330_WDT_DEFAULT_TIMEOUT	120U
#define EV330_WDT_RESTART_TIMEOUT	1

struct ev330_wdt {
	void __iomem *base;
	unsigned long tick_rate;
	struct watchdog_device wdd;
};

static void ev330_wdt_write_control(struct ev330_wdt *wdt, u32 bits)
{
	writel(EV330_WDT_CONTROL_KEY | bits, wdt->base + EV330_WDT_CONTROL);
}

static int ev330_wdt_ping(struct watchdog_device *wdd)
{
	struct ev330_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned int hw_timeout = min(wdd->timeout, wdd->max_hw_heartbeat_ms / MSEC_PER_SEC);

	writel(EV330_WDT_CONFIG_KEY | (hw_timeout * wdt->tick_rate),
	       wdt->base + EV330_WDT_CONFIG);
	ev330_wdt_write_control(wdt, EV330_WDT_CONTROL_ENABLE);
	ev330_wdt_write_control(wdt, EV330_WDT_CONTROL_ENABLE | EV330_WDT_CONTROL_FEED);
	readl(wdt->base + EV330_WDT_CONTROL);

	return 0;
}

static int ev330_wdt_stop(struct watchdog_device *wdd)
{
	struct ev330_wdt *wdt = watchdog_get_drvdata(wdd);

	ev330_wdt_write_control(wdt, 0);
	readl(wdt->base + EV330_WDT_CONTROL);

	return 0;
}

static int ev330_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;

	return ev330_wdt_ping(wdd);
}

static int ev330_wdt_restart(struct watchdog_device *wdd, unsigned long action,
			     void *data)
{
	ev330_wdt_set_timeout(wdd, EV330_WDT_RESTART_TIMEOUT);
	mdelay(EV330_WDT_RESTART_TIMEOUT * MSEC_PER_SEC + 500);

	return 0;
}

static const struct watchdog_info ev330_wdt_info = {
	.identity = "Anyka AK3918EV330 watchdog",
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops ev330_wdt_ops = {
	.owner = THIS_MODULE,
	.start = ev330_wdt_ping,
	.stop = ev330_wdt_stop,
	.ping = ev330_wdt_ping,
	.set_timeout = ev330_wdt_set_timeout,
	.restart = ev330_wdt_restart,
};

static int ev330_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_wdt *wdt;
	unsigned int max_timeout;
	struct clk *clk;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "Cannot enable clock\n");

	wdt->tick_rate = clk_get_rate(clk) / EV330_WDT_CLOCK_DIVIDER;
	max_timeout = wdt->tick_rate ? EV330_WDT_CONFIG_COUNT / wdt->tick_rate : 0;
	if (max_timeout < EV330_WDT_RESTART_TIMEOUT)
		return dev_err_probe(dev, -EINVAL, "Unsupported clock rate %lu\n",
				     clk_get_rate(clk));

	wdt->wdd.info = &ev330_wdt_info;
	wdt->wdd.ops = &ev330_wdt_ops;
	wdt->wdd.parent = dev;
	wdt->wdd.min_timeout = 1;
	wdt->wdd.max_hw_heartbeat_ms = max_timeout * MSEC_PER_SEC;
	wdt->wdd.timeout = min(EV330_WDT_DEFAULT_TIMEOUT, max_timeout);
	watchdog_init_timeout(&wdt->wdd, 0, dev);
	watchdog_set_drvdata(&wdt->wdd, wdt);
	watchdog_set_nowayout(&wdt->wdd, WATCHDOG_NOWAYOUT);
	watchdog_set_restart_priority(&wdt->wdd, 128);

	if (readl(wdt->base + EV330_WDT_CONTROL) & EV330_WDT_CONTROL_ENABLE)
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);

	return devm_watchdog_register_device(dev, &wdt->wdd);
}

static const struct of_device_id ev330_wdt_of_match[] = {
	{ .compatible = "anyka,ak3918ev330-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_wdt_of_match);

static struct platform_driver ev330_wdt_driver = {
	.probe = ev330_wdt_probe,
	.driver = {
		.name = "anyka-ev330-wdt",
		.of_match_table = ev330_wdt_of_match,
	},
};
module_platform_driver(ev330_wdt_driver);

MODULE_DESCRIPTION("Anyka AK3918EV330 watchdog driver");
MODULE_LICENSE("GPL");
