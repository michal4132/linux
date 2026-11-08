/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_ANYKA_EV330_L2_H
#define _SOC_ANYKA_EV330_L2_H
#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/types.h>
#include <linux/sizes.h>

#define EV330_L2_MAX_TRANSFER SZ_64K

struct scatterlist;
struct device;
struct ev330_l2;

#if IS_ENABLED(CONFIG_ANYKA_EV330_L2)
struct ev330_l2 *ev330_l2_get(struct device *dev);
void ev330_l2_uart_clear(struct ev330_l2 *l2, bool rx);
int ev330_l2_prepare_write(struct ev330_l2 *l2, struct scatterlist *sg,
			   unsigned int nents, unsigned int length);
int ev330_l2_start(struct ev330_l2 *l2, unsigned int length, bool write);
int ev330_l2_finish(struct ev330_l2 *l2, struct scatterlist *sg,
		    unsigned int nents, unsigned int length);
int ev330_l2_abort(struct ev330_l2 *l2);
/* Serialized by the USB controller lock; USB owns common buffer 2. */
int ev330_l2_usb_alloc(struct ev330_l2 *l2, unsigned int ep);
void *ev330_l2_usb_buffer(struct ev330_l2 *l2);
int ev330_l2_usb_start(struct ev330_l2 *l2, unsigned int length, bool write);
bool ev330_l2_usb_done(struct ev330_l2 *l2);
void ev330_l2_usb_release(struct ev330_l2 *l2);
#else
static inline struct ev330_l2 *ev330_l2_get(struct device *dev)
{
	return ERR_PTR(-ENODEV);
}

static inline void ev330_l2_uart_clear(struct ev330_l2 *l2, bool rx) { }
static inline int ev330_l2_prepare_write(struct ev330_l2 *l2,
					 struct scatterlist *sg,
					 unsigned int nents, unsigned int length)
{
	return -ENODEV;
}

static inline int ev330_l2_start(struct ev330_l2 *l2, unsigned int length, bool write)
{
	return -ENODEV;
}

static inline int ev330_l2_finish(struct ev330_l2 *l2, struct scatterlist *sg,
				  unsigned int nents, unsigned int len)
{
	return -ENODEV;
}

static inline int ev330_l2_abort(struct ev330_l2 *l2) { return 0; }
static inline int ev330_l2_usb_alloc(struct ev330_l2 *l2, unsigned int ep)
{
	return -ENODEV;
}

static inline void *ev330_l2_usb_buffer(struct ev330_l2 *l2) { return NULL; }
static inline int ev330_l2_usb_start(struct ev330_l2 *l2, unsigned int length,
				     bool write)
{
	return -ENODEV;
}

static inline bool ev330_l2_usb_done(struct ev330_l2 *l2) { return true; }
static inline void ev330_l2_usb_release(struct ev330_l2 *l2) { }
#endif
#endif
