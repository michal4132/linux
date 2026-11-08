/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MUSB_ANYKA_EV330_DMA_H
#define __MUSB_ANYKA_EV330_DMA_H

#ifdef CONFIG_USB_ANYKA_EV330_DMA
struct dma_controller *ev330_dma_create(struct musb *musb, void __iomem *base);
void ev330_dma_destroy(struct dma_controller *controller);
#else
static inline struct dma_controller *ev330_dma_create(struct musb *musb, void __iomem *base)
{
	return NULL;
}

static inline void ev330_dma_destroy(struct dma_controller *controller) { }
#endif

#endif
