// SPDX-License-Identifier: GPL-2.0-only
/* SD0 and USB L2 DMA; UART status shares this controller. */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/anyka/ev330-l2.h>

#define L2_ADDR		0x04 /* Common buffer 1; buffer 0 is reserved. */
#define L2_COUNT	0x44
#define L2_REQUEST	0x80
#define L2_COMMON	0x88
#define L2_UART		0x8c
#define L2_ASSIGN	0x90
#define L2_IRQ_ENABLE	0x9c
#define L2_REQ		BIT(25)
#define L2_IRQ		BIT(10)
#define L2_ENABLE	(BIT(1) | BIT(17))
#define L2_CLEAR	BIT(25)
#define L2_DIRECTION	BIT(9)
#define L2_SIZE		EV330_L2_MAX_TRANSFER

struct ev330_l2 {
	struct device *dev;
	void __iomem *base;
	void *bounce;
	dma_addr_t dma;
	/* Protects the shared L2 registers and the transfer ownership state. */
	spinlock_t lock;
	struct completion done;
	void *usb_bounce;
	dma_addr_t usb_dma;
	u32 usb_assign_reg;
	u32 usb_assign_shift;
	bool usb_owned;
	bool usb_write;
	bool usb_poisoned;
	bool active;
	bool poisoned;
	bool write;
	int irq;
};

struct ev330_l2 *ev330_l2_get(struct device *dev)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct ev330_l2 *l2;

	np = of_parse_phandle(dev->of_node, "anyka,l2", 0);
	if (!np)
		return ERR_PTR(-ENOENT);
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	l2 = platform_get_drvdata(pdev);
	if (l2 && !device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		l2 = ERR_PTR(-ENOMEM);
	put_device(&pdev->dev);
	return l2 ? l2 : ERR_PTR(-EPROBE_DEFER);
}
EXPORT_SYMBOL_GPL(ev330_l2_get);

void ev330_l2_uart_clear(struct ev330_l2 *l2, bool rx)
{
	unsigned long flags;

	spin_lock_irqsave(&l2->lock, flags);
	writel(readl(l2->base + L2_UART) | BIT(rx ? 17 : 16),
	       l2->base + L2_UART);
	spin_unlock_irqrestore(&l2->lock, flags);
}
EXPORT_SYMBOL_GPL(ev330_l2_uart_clear);

static irqreturn_t ev330_l2_irq(int irq, void *arg)
{
	struct ev330_l2 *l2 = arg;
	unsigned long flags;
	bool done = false;

	spin_lock_irqsave(&l2->lock, flags);
	if (l2->active && !(readl(l2->base + L2_REQUEST) & L2_REQ)) {
		writel(readl(l2->base + L2_IRQ_ENABLE) & ~L2_IRQ,
		       l2->base + L2_IRQ_ENABLE);
		l2->active = false;
		done = true;
	}
	spin_unlock_irqrestore(&l2->lock, flags);
	if (done)
		complete(&l2->done);
	return done ? IRQ_HANDLED : IRQ_NONE;
}

/* The count register encodes (high + 1) groups of low 64-byte bursts. */
static int ev330_l2_count(unsigned int length, u32 *count)
{
	unsigned int bursts = length / 64, low;

	if (!length || length > L2_SIZE || (length & 63))
		return -EINVAL;
	if (bursts <= 128) {
		*count = bursts;
		return 0;
	}
	/* The vendor requires whole sectors for the nested-loop form. */
	if (bursts & 7)
		return -EINVAL;
	for (low = 128; low; low -= 8) {
		if (!(bursts % low)) {
			*count = ((bursts / low - 1) << 16) | low;
			return 0;
		}
	}
	return -EINVAL;
}

/*
 * USB uses buffer 2, leaving SD0's buffer 1 and UART buffers untouched.
 * No L2 interrupt is needed: the USB backend checks completion asynchronously
 * after its endpoint DMA interrupt, just as the vendor waits for L2 there.
 * An owned bounce buffer makes cancellation safe even if L2 fails to drain.
 */
int ev330_l2_usb_alloc(struct ev330_l2 *l2, unsigned int ep)
{
	unsigned long flags;
	u32 reg, shift, val;

	if (ep < 1 || ep > 4)
		return -EINVAL;
	spin_lock_irqsave(&l2->lock, flags);
	if (!l2->usb_bounce || l2->usb_owned || l2->usb_poisoned ||
	    (readl(l2->base + L2_REQUEST) & BIT(26))) {
		spin_unlock_irqrestore(&l2->lock, flags);
		return -EBUSY;
	}
	l2->usb_owned = true;
	/* EP1..3 are devices 0..2; EP4 is device 15 in ASSIGN2. */
	reg = ep == 4 ? 0x94 : L2_ASSIGN;
	shift = ep == 4 ? 15 : (ep - 1) * 3;
	l2->usb_assign_reg = reg;
	l2->usb_assign_shift = shift;
	val = readl(l2->base + reg);
	writel((val & ~(7 << shift)) | (2 << shift), l2->base + reg);
	spin_unlock_irqrestore(&l2->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_usb_alloc);

void *ev330_l2_usb_buffer(struct ev330_l2 *l2)
{
	return l2->usb_bounce;
}
EXPORT_SYMBOL_GPL(ev330_l2_usb_buffer);

int ev330_l2_usb_start(struct ev330_l2 *l2, unsigned int length, bool write)
{
	unsigned long flags;
	u32 count;

	if (!l2->usb_owned || l2->usb_poisoned ||
	    ev330_l2_count(length, &count))
		return -EINVAL;
	spin_lock_irqsave(&l2->lock, flags);
	if (readl(l2->base + L2_REQUEST) & BIT(26)) {
		spin_unlock_irqrestore(&l2->lock, flags);
		return -EBUSY;
	}
	writel(readl(l2->base + L2_IRQ_ENABLE) & ~BIT(11),
	       l2->base + L2_IRQ_ENABLE);
	l2->usb_write = write;
	writel((readl(l2->base + L2_COMMON) & ~BIT(10)) |
	       BIT(2) | BIT(18) | (write ? BIT(10) : 0) | BIT(26),
	       l2->base + L2_COMMON);
	writel(lower_32_bits(l2->usb_dma), l2->base + 0x08);
	writel(count, l2->base + 0x48);
	dma_wmb();
	writel(readl(l2->base + L2_REQUEST) | BIT(26) | BIT(0),
	       l2->base + L2_REQUEST);
	spin_unlock_irqrestore(&l2->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_usb_start);

bool ev330_l2_usb_done(struct ev330_l2 *l2)
{
	return !(readl(l2->base + L2_REQUEST) & BIT(26));
}
EXPORT_SYMBOL_GPL(ev330_l2_usb_done);

/* Stop USB DMA before calling; callable under the MUSB spinlock. */
void ev330_l2_usb_release(struct ev330_l2 *l2)
{
	unsigned long flags;
	unsigned int i;

	if (!l2->usb_owned)
		return;
	/* Drain TX or supply RX credits; all accesses stay in the bounce buffer. */
	for (i = 0; i < 1000 && !ev330_l2_usb_done(l2); i++) {
		spin_lock_irqsave(&l2->lock, flags);
		if (l2->usb_write) {
			writel(readl(l2->base + L2_COMMON) | BIT(26),
			       l2->base + L2_COMMON);
		} else {
			u32 val = readl(l2->base + L2_UART) & ~GENMASK(7, 0);

			/* Buffer 2, status-write enable, eight valid blocks. */
			writel(val | 2 | BIT(3) | (8 << 4), l2->base + L2_UART);
			writel(val, l2->base + L2_UART);
		}
		spin_unlock_irqrestore(&l2->lock, flags);
		udelay(1);
	}
	spin_lock_irqsave(&l2->lock, flags);
	if (!ev330_l2_usb_done(l2)) {
		l2->usb_poisoned = true;
		dev_err(l2->dev, "USB L2 DMA stuck; quarantining bounce buffer\n");
	} else {
		writel(0, l2->base + 0x48);
		writel((readl(l2->base + L2_COMMON) & ~(BIT(2) | BIT(18))) |
		       BIT(26), l2->base + L2_COMMON);
	}
	/* Buffer 0 is the reserved, unassigned peripheral mapping. */
	writel(readl(l2->base + l2->usb_assign_reg) &
	       ~(7 << l2->usb_assign_shift), l2->base + l2->usb_assign_reg);
	l2->usb_owned = false;
	spin_unlock_irqrestore(&l2->lock, flags);
}
EXPORT_SYMBOL_GPL(ev330_l2_usb_release);

/* The SD host serializes prepare/start/finish/abort for this buffer. */
int ev330_l2_prepare_write(struct ev330_l2 *l2, struct scatterlist *sg,
			   unsigned int nents, unsigned int length)
{
	if (!length || length > L2_SIZE)
		return -EINVAL;
	if (l2->poisoned || READ_ONCE(l2->active) ||
	    (readl(l2->base + L2_REQUEST) & L2_REQ))
		return -EBUSY;
	if (sg_copy_to_buffer(sg, nents, l2->bounce, length) != length)
		return -EIO;
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_prepare_write);

int ev330_l2_start(struct ev330_l2 *l2, unsigned int length, bool write)
{
	unsigned long flags;
	u32 val, count;
	int ret;

	ret = ev330_l2_count(length, &count);
	if (ret)
		return ret;
	spin_lock_irqsave(&l2->lock, flags);
	if (l2->poisoned || l2->active ||
	    (readl(l2->base + L2_REQUEST) & L2_REQ)) {
		spin_unlock_irqrestore(&l2->lock, flags);
		return -EBUSY;
	}
	reinit_completion(&l2->done);
	l2->write = write;
	val = readl(l2->base + L2_COMMON);
	writel((val & ~L2_DIRECTION) | (write ? L2_DIRECTION : 0) |
	       L2_ENABLE | L2_CLEAR,
	       l2->base + L2_COMMON);
	/* SD0 is peripheral assignment 4, bits 14:12. */
	val = readl(l2->base + L2_ASSIGN);
	writel((val & ~GENMASK(14, 12)) | BIT(12), l2->base + L2_ASSIGN);
	writel(lower_32_bits(l2->dma), l2->base + L2_ADDR);
	writel(count, l2->base + L2_COUNT);
	l2->active = true;
	dma_wmb();
	writel(readl(l2->base + L2_REQUEST) | L2_REQ | BIT(0),
	       l2->base + L2_REQUEST);
	writel(readl(l2->base + L2_IRQ_ENABLE) | L2_IRQ,
	       l2->base + L2_IRQ_ENABLE);
	spin_unlock_irqrestore(&l2->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_start);

/* Stop the MMC data path before draining either DMA direction. */
int ev330_l2_abort(struct ev330_l2 *l2)
{
	unsigned long flags, end = jiffies + msecs_to_jiffies(20);
	u32 val;

	spin_lock_irqsave(&l2->lock, flags);
	writel(readl(l2->base + L2_IRQ_ENABLE) & ~L2_IRQ,
	       l2->base + L2_IRQ_ENABLE);
	l2->active = false;
	spin_unlock_irqrestore(&l2->lock, flags);
	synchronize_irq(l2->irq);
	/* Supply read credits or discard write data, as in the vendor driver.
	 * All DMA accesses remain inside the owned bounce buffer.
	 */
	while (readl(l2->base + L2_REQUEST) & L2_REQ) {
		if (time_after(jiffies, end)) {
			l2->poisoned = true;
			dev_err(l2->dev, "DMA stuck; quarantining bounce buffer\n");
			return -ETIMEDOUT;
		}
		spin_lock_irqsave(&l2->lock, flags);
		if (l2->write) {
			writel(readl(l2->base + L2_COMMON) | L2_CLEAR,
			       l2->base + L2_COMMON);
		} else {
			val = readl(l2->base + L2_UART) & ~GENMASK(7, 0);
			writel(val | 1 | BIT(3) | (8 << 4), l2->base + L2_UART);
			writel(val, l2->base + L2_UART);
		}
		spin_unlock_irqrestore(&l2->lock, flags);
		udelay(1);
	}
	writel(0, l2->base + L2_COUNT);
	spin_lock_irqsave(&l2->lock, flags);
	writel(readl(l2->base + L2_COMMON) | L2_CLEAR, l2->base + L2_COMMON);
	spin_unlock_irqrestore(&l2->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_abort);

int ev330_l2_finish(struct ev330_l2 *l2, struct scatterlist *sg,
		    unsigned int nents, unsigned int length)
{
	if (!length || length > L2_SIZE)
		return -EINVAL;
	if (!wait_for_completion_timeout(&l2->done, msecs_to_jiffies(2000)))
		return -ETIMEDOUT;
	if (l2->write)
		return 0;
	dma_rmb();
	if (sg_copy_from_buffer(sg, nents, l2->bounce, length) != length)
		return -EIO;
	return 0;
}
EXPORT_SYMBOL_GPL(ev330_l2_finish);

static void ev330_l2_cleanup(void *arg)
{
	struct ev330_l2 *l2 = arg;

	ev330_l2_usb_release(l2);
	if (l2->usb_bounce && !l2->usb_poisoned)
		dma_free_coherent(l2->dev, L2_SIZE, l2->usb_bounce, l2->usb_dma);
	if (ev330_l2_abort(l2))
		return; /* Deliberately retain memory still reachable by hardware. */
	dma_free_coherent(l2->dev, L2_SIZE, l2->bounce, l2->dma);
}

static int ev330_l2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_l2 *l2;
	struct clk *clk;
	int ret;

	l2 = devm_kzalloc(dev, sizeof(*l2), GFP_KERNEL);
	if (!l2)
		return -ENOMEM;
	l2->dev = dev;
	l2->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(l2->base))
		return PTR_ERR(l2->base);
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	spin_lock_init(&l2->lock);
	init_completion(&l2->done);
	/* Never take over an active bootloader DMA transfer. */
	if (readl(l2->base + L2_REQUEST) & (GENMASK(31, 16) | BIT(9)))
		return dev_err_probe(dev, -EBUSY, "inherited active L2 DMA\n");
	l2->irq = platform_get_irq(pdev, 0);
	if (l2->irq < 0)
		return l2->irq;
	writel(readl(l2->base + L2_IRQ_ENABLE) & ~L2_IRQ,
	       l2->base + L2_IRQ_ENABLE);
	ret = devm_request_irq(dev, l2->irq, ev330_l2_irq, 0, dev_name(dev), l2);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	l2->bounce = dma_alloc_coherent(dev, L2_SIZE, &l2->dma, GFP_KERNEL);
	if (!l2->bounce)
		return -ENOMEM;
	/* Optional: allocation failure leaves USB on PIO. */
	l2->usb_bounce = dma_alloc_coherent(dev, L2_SIZE, &l2->usb_dma, GFP_KERNEL);
	ret = devm_add_action_or_reset(dev, ev330_l2_cleanup, l2);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, l2);
	dev_info(dev, "SD0 read/write DMA, common buffer 1, bounce %pad\n", &l2->dma);
	return 0;
}

static const struct of_device_id ev330_l2_match[] = {
	{ .compatible = "anyka,ak3918ev330-l2" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_l2_match);
static struct platform_driver ev330_l2_driver = {
	.probe = ev330_l2_probe,
	.driver = {
		.name = "anyka-ev330-l2",
		.of_match_table = ev330_l2_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ev330_l2_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Anyka EV330 SD0/USB L2 DMA and shared UART status");
