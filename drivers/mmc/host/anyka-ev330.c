// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Anyka EV330 SD host, using CPU FIFO or optional shared L2 DMA.
 * Register layout and PIO sequences follow OpenIPC U-Boot ak_mmc.c.
 * Card power and pull settings are inherited from U-Boot.
 */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/soc/anyka/ev330-l2.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mmc/host.h>
#include <linux/mmc/slot-gpio.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/reset.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define EV_CLK		0x04
#define EV_ARG		0x08
#define EV_CMD		0x0c
#define EV_RESP		0x14
#define EV_TIMER	0x24
#define EV_LENGTH	0x28
#define EV_DATA		0x2c
#define EV_DMA		0x30
#define EV_STATUS	0x34
#define EV_MASK		0x38
#define EV_FIFO		0x40
#define EV_L2		0x3c
#define EV_CMD_CRC	BIT(0)
#define EV_DATA_CRC	BIT(1)
#define EV_CMD_TIMEOUT	BIT(2)
#define EV_DATA_TIMEOUT	BIT(3)
#define EV_RESPONSE_END	BIT(4)
#define EV_CMD_SENT	BIT(5)
#define EV_DATA_END	BIT(6)
#define EV_FIFO_FULL	BIT(12)

struct ev330_mmc {
	struct mmc_host *mmc;
	void __iomem *base;
	unsigned long rate;
	struct work_struct work;
	struct mmc_request *mrq;
	struct ev330_l2 *l2;
	struct completion cmd_done;
	struct completion data_done;
	/* Protects events, which the interrupt handler accumulates. */
	spinlock_t irq_lock;
	u32 events;
	int irq;
	u8 buffer[4096];
};

static void ev330_mmc_stop(struct ev330_mmc *host)
{
	writel(0, host->base + EV_DATA);
	writel(0, host->base + EV_CMD);
	writel(0, host->base + EV_DMA);
	if (host->l2)
		writel(0, host->base + EV_L2);
}

static irqreturn_t ev330_mmc_irq(int irq, void *arg)
{
	struct ev330_mmc *host = arg;
	u32 status = readl(host->base + EV_STATUS);
	u32 mask = readl(host->base + EV_MASK);
	unsigned long flags;

	spin_lock_irqsave(&host->irq_lock, flags);
	host->events |= status;
	spin_unlock_irqrestore(&host->irq_lock, flags);
	if ((status & mask) & (EV_RESPONSE_END | EV_CMD_SENT | EV_CMD_CRC | EV_CMD_TIMEOUT))
		complete(&host->cmd_done);
	if ((status & mask) & (EV_DATA_END | EV_DATA_CRC | EV_DATA_TIMEOUT))
		complete(&host->data_done);
	return IRQ_HANDLED;
}

static void ev330_mmc_irq_prepare(struct ev330_mmc *host)
{
	unsigned long flags;

	writel(0, host->base + EV_MASK);
	synchronize_irq(host->irq);
	readl(host->base + EV_STATUS);
	spin_lock_irqsave(&host->irq_lock, flags);
	host->events = 0;
	reinit_completion(&host->cmd_done);
	reinit_completion(&host->data_done);
	spin_unlock_irqrestore(&host->irq_lock, flags);
}

static u32 ev330_mmc_events(struct ev330_mmc *host)
{
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&host->irq_lock, flags);
	status = host->events;
	spin_unlock_irqrestore(&host->irq_lock, flags);
	return status;
}

static int ev330_mmc_command(struct ev330_mmc *host, struct mmc_command *cmd,
			     bool data, bool use_irq, u32 *seen)
{
	u32 control = BIT(0) | (cmd->opcode << 1);
	u32 status, done;
	int ret, i;
	unsigned long flags;

	if (cmd->flags & MMC_RSP_PRESENT)
		control |= BIT(7);
	if (cmd->flags & MMC_RSP_136)
		control |= BIT(8);
	if (!(cmd->flags & MMC_RSP_CRC))
		control |= BIT(10);
	if (data)
		control |= BIT(11);
	done = cmd->flags & MMC_RSP_PRESENT ? EV_RESPONSE_END : EV_CMD_SENT;
	if (use_irq) {
		spin_lock_irqsave(&host->irq_lock, flags);
		host->events &= ~(EV_RESPONSE_END | EV_CMD_SENT | EV_CMD_CRC | EV_CMD_TIMEOUT);
		reinit_completion(&host->cmd_done);
		spin_unlock_irqrestore(&host->irq_lock, flags);
		writel(done | EV_CMD_CRC | EV_CMD_TIMEOUT |
		       (data ? EV_DATA_END | EV_DATA_CRC | EV_DATA_TIMEOUT : 0),
		       host->base + EV_MASK);
	} else if (host->l2) {
		writel(0, host->base + EV_MASK);
		synchronize_irq(host->irq);
	}
	writel(cmd->arg, host->base + EV_ARG);
	writel(control, host->base + EV_CMD);
	if (use_irq) {
		ret = wait_for_completion_timeout(&host->cmd_done,
						  msecs_to_jiffies(1000)) ? 0 : -ETIMEDOUT;
		status = ev330_mmc_events(host);
		*seen |= status;
	} else {
		/* Status events are read-to-clear; retain data events seen here. */
		ret = readl_poll_timeout(host->base + EV_STATUS, status,
					 (*seen |= status,
					  status & (done | EV_CMD_CRC | EV_CMD_TIMEOUT)),
					 0, 1000000);
	}
	if (ret || (status & EV_CMD_TIMEOUT))
		return -ETIMEDOUT;
	if ((status & EV_CMD_CRC) && (cmd->flags & MMC_RSP_CRC))
		return -EILSEQ;
	if (cmd->flags & MMC_RSP_PRESENT)
		for (i = 0; i < (cmd->flags & MMC_RSP_136 ? 4 : 1); i++)
			cmd->resp[i] = readl(host->base + EV_RESP + 4 * i);
	return 0;
}

static int ev330_mmc_read(struct ev330_mmc *host, unsigned int length, u32 seen,
			  unsigned long timeout)
{
	unsigned long end = jiffies + timeout;
	unsigned int offset = 0, i;
	u32 status, word;

	for (;;) {
		status = readl(host->base + EV_STATUS);
		seen |= status;
		if (seen & EV_DATA_TIMEOUT)
			return -ETIMEDOUT;
		if (seen & EV_DATA_CRC)
			return -EILSEQ;
		if (offset < length && (status & EV_FIFO_FULL)) {
			word = readl(host->base + EV_FIFO);
			for (i = 0; i < 4 && offset < length; i++, offset++)
				host->buffer[offset] = word >> (8 * i);
		}
		if (offset == length && (seen & EV_DATA_END))
			return 0;
		if (time_after(jiffies, end))
			return -ETIMEDOUT;
		cpu_relax();
	}
}

static void ev330_mmc_work(struct work_struct *work)
{
	struct ev330_mmc *host = container_of(work, struct ev330_mmc, work);
	struct mmc_request *mrq = host->mrq;
	struct mmc_data *data = mrq->data;
	unsigned int length = data ? data->blksz * data->blocks : 0;
	u32 seen = 0;
	bool dma = host->l2 && data && length >= 64 && !(length & 63);
	bool write = data && (data->flags & MMC_DATA_WRITE);
	unsigned long timeout = msecs_to_jiffies(write ? 10000 : 2000);

	/* PIO remains read-only; sector writes require the L2 DMA provider. */
	if (data && ((write && (!dma || data->blksz != 512)) ||
		     data->blocks > host->mmc->max_blk_count ||
		     !length || length > host->mmc->max_req_size ||
		     (!dma && length > sizeof(host->buffer)))) {
		mrq->cmd->error = -EOPNOTSUPP;
		goto done;
	}
	ev330_mmc_stop(host);
	if (host->l2)
		ev330_mmc_irq_prepare(host);
	readl(host->base + EV_STATUS);
	if (mrq->sbc) {
		mrq->sbc->error = ev330_mmc_command(host, mrq->sbc, false,
						    host->l2, &seen);
		if (mrq->sbc->error)
			goto done;
	}
	if (dma) {
		if (write)
			data->error = ev330_l2_prepare_write(host->l2, data->sg,
							     data->sg_len, length);
		else
			data->error = ev330_l2_start(host->l2, length, false);
		if (data->error)
			goto done;
		/* Vendor L2 DMA bridge setup, shared by reads and writes. */
		writel(0x01010001, host->base + EV_L2);
	}
	if (data) {
		u64 cycles = DIV_ROUND_UP_ULL((u64)data->timeout_ns *
					     host->mmc->actual_clock, NSEC_PER_SEC);

		/* Include wire time for the whole one-bit transfer. */
		cycles += data->timeout_clks + (u64)length * 8;
		if (host->mmc->actual_clock) {
			u64 ms = DIV_ROUND_UP_ULL(cycles * MSEC_PER_SEC,
						host->mmc->actual_clock) + 1000;

			/* Allow the hardware timeout plus scheduling margin. */
			timeout = max(timeout, msecs_to_jiffies(min_t(u64, ms, UINT_MAX)));
		}
		writel(clamp_t(u64, cycles, 1, U32_MAX), host->base + EV_TIMER);
		writel(length, host->base + EV_LENGTH);
		writel(BIT(0) | (write ? 0 : BIT(1)) | (data->blksz << 16) |
		       (dma && data->blocks > 1 ? BIT(6) : 0),
		       host->base + EV_DATA);
	}
	mrq->cmd->error = ev330_mmc_command(host, mrq->cmd, data,
					    host->l2 && (!data || dma), &seen);
	if (!mrq->cmd->error && data) {
		/* The vendor starts MEM2BUF only after the write response. */
		if (write) {
			data->error = ev330_l2_start(host->l2, length, true);
			if (data->error)
				goto stop;
		}
		if (dma) {
			if (!wait_for_completion_timeout(&host->data_done, timeout))
				data->error = -ETIMEDOUT;
			seen |= ev330_mmc_events(host);
			if (seen & EV_DATA_TIMEOUT)
				data->error = -ETIMEDOUT;
			else if (seen & EV_DATA_CRC)
				data->error = -EILSEQ;
			if (!data->error)
				data->error = ev330_l2_finish(host->l2, data->sg,
							      data->sg_len, length);
		} else {
			data->error = ev330_mmc_read(host, length, seen, timeout);
		}
		if (!data->error) {
			if (!dma && sg_copy_from_buffer(data->sg, data->sg_len,
							host->buffer, length) != length)
				data->error = -EIO;
			else
				data->bytes_xfered = length;
		}
	}
 stop:
	if (mrq->stop)
		mrq->stop->error = ev330_mmc_command(host, mrq->stop, false,
						     host->l2, &seen);
	ev330_mmc_stop(host);
	if (mrq->cmd->error || (data && data->error))
		dev_dbg(mmc_dev(host->mmc), "CMD%u cmd=%d data=%d status=%08x\n",
			mrq->cmd->opcode, mrq->cmd->error, data ? data->error : 0, seen);
 done:
	if (host->l2) {
		writel(0, host->base + EV_MASK);
		ev330_mmc_stop(host);
		if (dma && ev330_l2_abort(host->l2)) {
			data->error = -EIO;
			data->bytes_xfered = 0;
		}
	}
	host->mrq = NULL;
	mmc_request_done(host->mmc, mrq);
}

static void ev330_mmc_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct ev330_mmc *host = mmc_priv(mmc);

	host->mrq = mrq;
	schedule_work(&host->work);
}

static void ev330_mmc_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct ev330_mmc *host = mmc_priv(mmc);
	unsigned int div, lo, hi;

	if (!ios->clock) {
		writel(0, host->base + EV_CLK);
		mmc->actual_clock = 0;
		return;
	}
	/* Legacy and SD High Speed both use SDR with the same clock edges.
	 * The MMC core switches the card timing before raising its clock.
	 */
	div = clamp_t(unsigned int, DIV_ROUND_UP(host->rate, ios->clock), 2, 512);
	lo = (div - 2) / 2;
	hi = div - 2 - lo;
	writel(lo | (hi << 8) | BIT(16) | BIT(17) | BIT(19) | BIT(20),
	       host->base + EV_CLK);
	mmc->actual_clock = host->rate / div;
	dev_dbg(mmc_dev(mmc), "clock request %u Hz, actual %u Hz\n",
		ios->clock, mmc->actual_clock);
}

static int ev330_mmc_get_cd(struct mmc_host *mmc)
{
	int cd = mmc_gpio_get_cd(mmc);

	return cd == -ENOSYS ? 1 : cd;
}

static int ev330_mmc_get_ro(struct mmc_host *mmc)
{
	struct ev330_mmc *host = mmc_priv(mmc);

	return !host->l2;
}

static const struct mmc_host_ops ev330_mmc_ops = {
	.request = ev330_mmc_request,
	.set_ios = ev330_mmc_set_ios,
	.get_ro = ev330_mmc_get_ro,
	.get_cd = ev330_mmc_get_cd,
};

static int ev330_mmc_probe(struct platform_device *pdev)
{
	struct mmc_host *mmc;
	struct ev330_mmc *host;
	struct clk *clk;
	struct reset_control *reset;
	int ret;

	mmc = devm_mmc_alloc_host(&pdev->dev, sizeof(*host));
	if (!mmc)
		return -ENOMEM;
	host = mmc_priv(mmc);
	host->mmc = mmc;
	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return PTR_ERR(host->base);
	clk = devm_clk_get_enabled(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	host->rate = clk_get_rate(clk);
	if (!host->rate)
		return -EINVAL;
	reset = devm_reset_control_get_optional_exclusive(&pdev->dev, NULL);
	if (IS_ERR(reset))
		return PTR_ERR(reset);
	ret = reset_control_reset(reset);
	if (ret)
		return ret;
	if (device_property_present(&pdev->dev, "anyka,l2")) {
		host->l2 = ev330_l2_get(&pdev->dev);
		if (IS_ERR(host->l2))
			return PTR_ERR(host->l2);
		host->irq = platform_get_irq(pdev, 0);
		if (host->irq < 0)
			return host->irq;
		spin_lock_init(&host->irq_lock);
		init_completion(&host->cmd_done);
		init_completion(&host->data_done);
		writel(0, host->base + EV_MASK);
		ret = devm_request_irq(&pdev->dev, host->irq, ev330_mmc_irq, 0,
				       dev_name(&pdev->dev), host);
		if (ret)
			return ret;
	}
	INIT_WORK(&host->work, ev330_mmc_work);
	mmc->ops = &ev330_mmc_ops;
	mmc->f_min = DIV_ROUND_UP(host->rate, 512);
	mmc->f_max = 50000000;
	device_property_read_u32(&pdev->dev, "max-frequency", &mmc->f_max);
	if (mmc->f_max < mmc->f_min || mmc->f_max > 50000000)
		return -EINVAL;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	ret = mmc_gpiod_request_cd(mmc, "cd", 0, false, 200000);
	if (ret && ret != -ENOENT)
		return dev_err_probe(&pdev->dev, ret, "cannot request card detect\n");
	mmc->caps = MMC_CAP_NEEDS_POLL | MMC_CAP_SD_HIGHSPEED;
	mmc->f_max = min_t(unsigned long, mmc->f_max, host->rate / 2);
	mmc->caps2 = MMC_CAP2_NO_SDIO | MMC_CAP2_NO_MMC;
	mmc->max_blk_size = 512;
	mmc->max_req_size = host->l2 ? EV330_L2_MAX_TRANSFER : sizeof(host->buffer);
	mmc->max_blk_count = mmc->max_req_size / mmc->max_blk_size;
	mmc->max_seg_size = mmc->max_req_size;
	mmc->max_segs = host->l2 ? EV330_L2_MAX_TRANSFER / PAGE_SIZE : 1;
	writel(0, host->base + EV_MASK);
	ev330_mmc_stop(host);
	platform_set_drvdata(pdev, mmc);
	ret = mmc_add_host(mmc);
	if (ret)
		return ret;
	dev_info(&pdev->dev, "%s, 1-bit, input %lu Hz, limit %u Hz\n",
		 host->l2 ? "read/write L2 DMA/IRQ" : "read-only PIO", host->rate, mmc->f_max);
	return 0;
}

static void ev330_mmc_remove(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct ev330_mmc *host = mmc_priv(mmc);

	mmc_remove_host(mmc);
	cancel_work_sync(&host->work);
	ev330_mmc_stop(host);
}

static const struct of_device_id ev330_mmc_match[] = {
	{ .compatible = "anyka,ak3918ev330-mmc" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_mmc_match);

static struct platform_driver ev330_mmc_driver = {
	.probe = ev330_mmc_probe,
	.remove = ev330_mmc_remove,
	.driver = {
		.name = "anyka-ev330-mmc",
		.of_match_table = ev330_mmc_match,
	},
};
module_platform_driver(ev330_mmc_driver);
MODULE_DESCRIPTION("Anyka EV330 SD host with PIO reads and L2 DMA reads/writes");
MODULE_LICENSE("GPL");
