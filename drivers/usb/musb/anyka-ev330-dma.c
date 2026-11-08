// SPDX-License-Identifier: GPL-2.0-only
/* EV330 RAM <-> L2 <-> USB DMA. Short packets use PIO. */
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/soc/anyka/ev330-l2.h>
#include <linux/timer.h>

#include "musb_core.h"
#include "musb_host.h"
#include "anyka-ev330-dma.h"

#define EV330_DMA_CONTROL	0x204
#define EV330_DMA_ADDRESS	0x208
#define EV330_DMA_COUNT		0x20c
#define EV330_DMA_BUSERROR	BIT(8)

struct ev330_dma {
	struct dma_controller controller;
	struct dma_channel channel;
	struct ev330_l2 *l2;
	struct timer_list timer;
	unsigned long deadline;
	u32 length;
	u32 offset;
	struct urb *urb;
	bool transmit;
	u8 ep;
	bool usb_done;
	int irq;
};

static void ev330_dma_stop(struct ev330_dma *dma)
{
	struct musb *musb = dma->controller.musb;
	void __iomem *epio = musb->endpoints[dma->ep].regs;
	u16 csr;

	musb_ep_select(musb->mregs, dma->ep);
	if (dma->transmit) {
		csr = musb_readw(epio, MUSB_TXCSR);
		csr &= ~(MUSB_TXCSR_AUTOSET | MUSB_TXCSR_DMAENAB);
		musb_writew(epio, MUSB_TXCSR, csr | MUSB_TXCSR_H_WZC_BITS);
		csr &= ~MUSB_TXCSR_DMAMODE;
		musb_writew(epio, MUSB_TXCSR, csr | MUSB_TXCSR_H_WZC_BITS);
	} else {
		csr = musb_readw(epio, MUSB_RXCSR);
		csr &= ~(MUSB_RXCSR_DMAENAB | MUSB_RXCSR_DMAMODE |
			 MUSB_RXCSR_AUTOCLEAR | MUSB_RXCSR_H_AUTOREQ);
		musb_writew(epio, MUSB_RXCSR, csr | MUSB_RXCSR_H_WZC_BITS);
	}
	musb_writel(musb->mregs, EV330_DMA_CONTROL, 0);
	musb_writel(musb->mregs, EV330_DMA_COUNT, 0);
	/* Drain the read-to-clear channel interrupt before reusing channel 0. */
	musb_readb(musb->mregs, MUSB_HSDMA_INTR);
}

static int ev330_dma_abort(struct dma_channel *channel)
{
	struct ev330_dma *dma = channel->private_data;

	timer_delete(&dma->timer);
	ev330_dma_stop(dma);
	ev330_l2_usb_release(dma->l2);
	dma->urb = NULL;
	channel->actual_len = 0;
	channel->status = MUSB_DMA_STATUS_FREE;
	return 0;
}

static void ev330_dma_release(struct dma_channel *channel)
{
	ev330_dma_abort(channel);
	channel->status = MUSB_DMA_STATUS_UNKNOWN;
}

static struct dma_channel *ev330_dma_alloc(struct dma_controller *controller,
					   struct musb_hw_ep *ep, u8 transmit)
{
	struct ev330_dma *dma = container_of(controller, struct ev330_dma, controller);

	if (!ep->epnum || ep->epnum > 4 ||
	    dma->channel.status != MUSB_DMA_STATUS_UNKNOWN)
		return NULL;
	dma->ep = ep->epnum;
	dma->transmit = transmit;
	dma->channel.desired_mode = transmit;
	dma->channel.status = MUSB_DMA_STATUS_FREE;
	dma->channel.actual_len = 0;
	return &dma->channel;
}

static int ev330_dma_program(struct dma_channel *channel, u16 maxpacket,
			     u8 mode, dma_addr_t address, u32 length)
{
	struct ev330_dma *dma = channel->private_data;
	struct musb *musb = dma->controller.musb;
	struct musb_hw_ep *ep = &musb->endpoints[dma->ep];
	struct musb_qh *qh = dma->transmit ? ep->out_qh : ep->in_qh;
	struct urb *urb = next_urb(qh);
	u32 offset;

	if (!urb || !usb_pipebulk(urb->pipe) || maxpacket != 512 ||
	    urb->dev->speed != USB_SPEED_HIGH || !urb->transfer_buffer ||
	    urb->num_sgs || urb->sg || urb->sgt || length < 512 || length > channel->max_len ||
	    length % 512)
		return false;
	if (!dma->transmit && (mode || length != 512 ||
			       musb_readw(ep->regs, MUSB_RXCOUNT) != 512))
		return false;
	offset = dma->transmit ? qh->offset : urb->actual_length;
	if (offset > urb->transfer_buffer_length ||
	    length > urb->transfer_buffer_length - offset ||
	    ev330_l2_usb_alloc(dma->l2, dma->ep))
		return false;
	/* Linear bulk URBs stay CPU-owned; only the bounce buffer uses DMA. */
	if (dma->transmit)
		memcpy(ev330_l2_usb_buffer(dma->l2), urb->transfer_buffer + offset, length);
	if (ev330_l2_usb_start(dma->l2, length, dma->transmit)) {
		ev330_l2_usb_release(dma->l2);
		return false;
	}
	dma->length = length;
	dma->urb = urb;
	dma->offset = offset;
	dma->usb_done = false;
	channel->actual_len = 0;
	channel->status = MUSB_DMA_STATUS_BUSY;
	musb_writel(musb->mregs, EV330_DMA_ADDRESS, (dma->ep + 0x6f) << 24);
	musb_writel(musb->mregs, EV330_DMA_COUNT, length);
	/* Channel 0: INCR16, IRQ, enable; TX mode 1 or RX mode 0. */
	musb_writel(musb->mregs, EV330_DMA_CONTROL,
		    (dma->transmit ? 0x60f : 0x609) | (dma->ep << 4));
	if (!dma->transmit) {
		dma->deadline = jiffies + msecs_to_jiffies(100);
		mod_timer(&dma->timer, dma->deadline);
	}
	musb_dbg(musb, "%s DMA ep%u length %u", dma->transmit ? "TX" : "RX",
		 dma->ep, length);
	return true;
}

static void ev330_dma_complete(struct ev330_dma *dma)
{
	struct musb *musb = dma->controller.musb;

	if (!ev330_l2_usb_done(dma->l2)) {
		mod_timer(&dma->timer, jiffies + 1);
		return;
	}
	timer_delete(&dma->timer);
	if (!dma->transmit) {
		dma_rmb();
		memcpy(dma->urb->transfer_buffer + dma->offset,
		       ev330_l2_usb_buffer(dma->l2), dma->length);
	}
	dma->urb = NULL;
	ev330_l2_usb_release(dma->l2);
	dma->channel.actual_len = dma->length;
	dma->channel.status = MUSB_DMA_STATUS_FREE;
	musb_dma_completion(musb, dma->ep, dma->transmit);
}

static void ev330_dma_error(struct ev330_dma *dma)
{
	struct musb *musb = dma->controller.musb;

	ev330_dma_abort(&dma->channel);
	dma->channel.status = MUSB_DMA_STATUS_BUS_ABORT;
	musb_dma_completion(musb, dma->ep, dma->transmit);
}

static void ev330_dma_timer(struct timer_list *timer)
{
	struct ev330_dma *dma = timer_container_of(dma, timer, timer);
	struct musb *musb = dma->controller.musb;
	unsigned long flags;

	spin_lock_irqsave(&musb->lock, flags);
	if (dma->channel.status == MUSB_DMA_STATUS_BUSY &&
	    (!dma->transmit || dma->usb_done)) {
		if (time_after_eq(jiffies, dma->deadline))
			ev330_dma_error(dma);
		else if (dma->usb_done)
			ev330_dma_complete(dma);
	}
	spin_unlock_irqrestore(&musb->lock, flags);
}

static irqreturn_t ev330_dma_irq(int irq, void *data)
{
	struct ev330_dma *dma = data;
	struct musb *musb = dma->controller.musb;
	unsigned long flags;
	u32 control;
	u8 status;

	spin_lock_irqsave(&musb->lock, flags);
	status = musb_readb(musb->mregs, MUSB_HSDMA_INTR);
	if ((status & BIT(0)) && dma->channel.status == MUSB_DMA_STATUS_BUSY) {
		control = musb_readl(musb->mregs, EV330_DMA_CONTROL);
		musb_writel(musb->mregs, EV330_DMA_CONTROL, 0);
		if ((control & EV330_DMA_BUSERROR) ||
		    musb_readl(musb->mregs, EV330_DMA_COUNT)) {
			ev330_dma_error(dma);
		} else {
			dma->usb_done = true;
			dma->deadline = jiffies + msecs_to_jiffies(100);
			ev330_dma_complete(dma);
		}
	}
	spin_unlock_irqrestore(&musb->lock, flags);
	return status ? IRQ_HANDLED : IRQ_NONE;
}

struct dma_controller *ev330_dma_create(struct musb *musb, void __iomem *base)
{
	struct platform_device *pdev = to_platform_device(musb->controller);
	struct ev330_dma *dma;
	struct ev330_l2 *l2;
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, "dma");
	if (irq < 0)
		return NULL;
	l2 = ev330_l2_get(musb->controller->parent);
	if (IS_ERR(l2))
		return PTR_ERR(l2) == -ENOENT ? NULL : ERR_CAST(l2);
	dma = kzalloc_obj(*dma);
	if (!dma)
		return ERR_PTR(-ENOMEM);
	dma->controller.musb = musb;
	dma->controller.channel_alloc = ev330_dma_alloc;
	dma->controller.channel_release = ev330_dma_release;
	dma->controller.channel_program = ev330_dma_program;
	dma->controller.channel_abort = ev330_dma_abort;
	dma->channel.private_data = dma;
	dma->channel.max_len = EV330_L2_MAX_TRANSFER;
	dma->channel.desired_mode = true;
	dma->l2 = l2;
	dma->irq = irq;
	timer_setup(&dma->timer, ev330_dma_timer, 0);
	musb_writel(base, EV330_DMA_CONTROL, 0);
	musb_readb(base, MUSB_HSDMA_INTR);
	ret = request_irq(irq, ev330_dma_irq, 0, dev_name(musb->controller), dma);
	if (ret) {
		kfree(dma);
		return ERR_PTR(ret);
	}
	return &dma->controller;
}

void ev330_dma_destroy(struct dma_controller *controller)
{
	struct ev330_dma *dma = container_of(controller, struct ev330_dma, controller);
	struct musb *musb = controller->musb;
	unsigned long flags;

	spin_lock_irqsave(&musb->lock, flags);
	if (dma->channel.status != MUSB_DMA_STATUS_UNKNOWN)
		ev330_dma_release(&dma->channel);
	spin_unlock_irqrestore(&musb->lock, flags);
	free_irq(dma->irq, dma);
	timer_shutdown_sync(&dma->timer);
	kfree(dma);
}
