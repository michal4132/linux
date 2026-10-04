// SPDX-License-Identifier: GPL-2.0-only
/* RK3026 peripheral clocks. CPU and DDR clocks remain firmware-managed. */

#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <dt-bindings/clock/rockchip,rk3026-cru.h>
#include "clk.h"

PNAME(pll_p) = { "xin24m" };
PNAME(mux_pll_p) = { "gpll", "cpll" };
PNAME(mux_spi_p) = { "cpll", "gpll" };
PNAME(mux_timer_p) = { "xin24m", "pclk_peri" };

/*
 * RK3026 uses the fractional PLL registers and one-bit mode mux handled by
 * pll_rk3328. No rate tables: retain the PLL parameters set by firmware.
 * GPLL also feeds consumers outside this partial peripheral clock tree.
 */
static struct rockchip_pll_clock rk3026_pll_clks[] __initdata = {
	PLL(pll_rk3328, PLL_CPLL, "cpll", pll_p, 0,
	    RK2928_PLL_CON(8), RK2928_MODE_CON, 8, 10, 0, NULL),
	PLL(pll_rk3328, PLL_GPLL, "gpll", pll_p, CLK_IS_CRITICAL,
	    RK2928_PLL_CON(12), RK2928_MODE_CON, 12, 10, 0, NULL),
};

#define MFLAGS CLK_MUX_HIWORD_MASK
#define DFLAGS CLK_DIVIDER_HIWORD_MASK
#define GFLAGS (CLK_GATE_HIWORD_MASK | CLK_GATE_SET_TO_DISABLE)

static struct rockchip_clk_branch rk3026_clk_branches[] __initdata = {
	/* Keep shared buses running for consumers not yet represented here. */
	COMPOSITE(ACLK_PERI, "aclk_peri", mux_pll_p, CLK_IS_CRITICAL,
		  RK2928_CLKSEL_CON(10), 15, 1, MFLAGS, 0, 5, DFLAGS,
		  RK2928_CLKGATE_CON(2), 1, GFLAGS),
	COMPOSITE_NOMUX(HCLK_PERI, "hclk_peri", "aclk_peri", CLK_IS_CRITICAL,
			RK2928_CLKSEL_CON(10), 8, 2, DFLAGS | CLK_DIVIDER_POWER_OF_TWO,
			RK2928_CLKGATE_CON(2), 2, GFLAGS),
	COMPOSITE_NOMUX(PCLK_PERI, "pclk_peri", "aclk_peri", CLK_IS_CRITICAL,
			RK2928_CLKSEL_CON(10), 12, 2, DFLAGS | CLK_DIVIDER_POWER_OF_TWO,
			RK2928_CLKGATE_CON(2), 3, GFLAGS),
	GATE(0, "aclk_peri_axi", "aclk_peri", CLK_IS_CRITICAL,
	     RK2928_CLKGATE_CON(4), 3, GFLAGS),
	GATE(0, "hclk_peri_matrix", "hclk_peri", CLK_IS_CRITICAL,
	     RK2928_CLKGATE_CON(4), 0, GFLAGS),
	GATE(0, "pclk_peri_matrix", "pclk_peri", CLK_IS_CRITICAL,
	     RK2928_CLKGATE_CON(4), 1, GFLAGS),
	GATE(0, "hclk_peri_ahb_arbi", "hclk_peri", CLK_IS_CRITICAL,
	     RK2928_CLKGATE_CON(9), 14, GFLAGS),

	GATE(HCLK_NANDC, "hclk_nandc", "hclk_peri", 0,
	     RK2928_CLKGATE_CON(5), 9, GFLAGS),
	/* Both USB controllers also need the shared USB peripheral gate. */
	GATE(0, "hclk_usb_peri", "hclk_peri", 0,
	     RK2928_CLKGATE_CON(9), 13, GFLAGS),
	GATE(HCLK_OTG0, "hclk_otg0", "hclk_usb_peri", 0,
	     RK2928_CLKGATE_CON(5), 13, GFLAGS),
	FACTOR(0, "xin12m", "xin24m", 0, 1, 2),
	GATE(SCLK_OTGPHY0, "sclk_otgphy0", "xin12m", 0,
	     RK2928_CLKGATE_CON(1), 5, GFLAGS),
	GATE(SCLK_OTGPHY1, "sclk_otgphy1", "xin12m", 0,
	     RK2928_CLKGATE_CON(1), 6, GFLAGS),

	COMPOSITE_NODIV(SCLK_TIMER0, "sclk_timer0", mux_timer_p, 0,
			RK2928_CLKSEL_CON(2), 4, 1, MFLAGS,
			RK2928_CLKGATE_CON(1), 0, GFLAGS),
	COMPOSITE_NODIV(SCLK_TIMER1, "sclk_timer1", mux_timer_p, 0,
			RK2928_CLKSEL_CON(2), 5, 1, MFLAGS,
			RK2928_CLKGATE_CON(1), 1, GFLAGS),
	GATE(PCLK_TIMER0, "pclk_timer0", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(7), 7, GFLAGS),
	GATE(PCLK_TIMER1, "pclk_timer1", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(7), 8, GFLAGS),
	GATE(PCLK_WDT, "pclk_wdt", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(7), 15, GFLAGS),

	COMPOSITE(SCLK_SPI0, "sclk_spi0", mux_spi_p, 0,
		  RK2928_CLKSEL_CON(25), 8, 1, MFLAGS, 0, 7, DFLAGS,
		  RK2928_CLKGATE_CON(2), 9, GFLAGS),
	GATE(PCLK_SPI0, "pclk_spi0", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(7), 12, GFLAGS),
	GATE(PCLK_GPIO0, "pclk_gpio0", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(8), 9, GFLAGS),
	GATE(PCLK_GPIO1, "pclk_gpio1", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(8), 10, GFLAGS),
	GATE(PCLK_GPIO2, "pclk_gpio2", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(8), 11, GFLAGS),
	GATE(PCLK_GPIO3, "pclk_gpio3", "pclk_peri", 0,
	     RK2928_CLKGATE_CON(8), 12, GFLAGS),
};

static void __init rk3026_clk_init(struct device_node *np)
{
	struct rockchip_clk_provider *ctx;
	void __iomem *reg_base;
	unsigned long nr_clks;

	reg_base = of_iomap(np, 0);
	if (!reg_base) {
		pr_err("%s: could not map CRU\n", __func__);
		return;
	}

	nr_clks = rockchip_clk_find_max_clk_id(rk3026_clk_branches,
					       ARRAY_SIZE(rk3026_clk_branches)) + 1;
	ctx = rockchip_clk_init(np, reg_base, nr_clks);
	if (IS_ERR(ctx)) {
		pr_err("%s: could not initialize clocks\n", __func__);
		iounmap(reg_base);
		return;
	}

	rockchip_clk_register_plls(ctx, rk3026_pll_clks,
				   ARRAY_SIZE(rk3026_pll_clks), 0);
	rockchip_clk_register_branches(ctx, rk3026_clk_branches,
				       ARRAY_SIZE(rk3026_clk_branches));
	rockchip_register_softrst(np, 9, reg_base + RK2928_SOFTRST_CON(0),
				  ROCKCHIP_SOFTRST_HIWORD_MASK);
	rockchip_clk_of_add_provider(np, ctx);
}

CLK_OF_DECLARE(rk3026_cru, "rockchip,rk3026-cru", rk3026_clk_init);
