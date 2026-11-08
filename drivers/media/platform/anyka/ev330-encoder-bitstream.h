/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _EV330_ENCODER_BITSTREAM_H
#define _EV330_ENCODER_BITSTREAM_H

#include <linux/bitops.h>
#include <linux/types.h>

struct ev330_bits {
	u8 data[64];
	unsigned int pos;
	bool overflow;
};

static inline void ev330_put_bits(struct ev330_bits *b, u32 value, unsigned int count)
{
	if (count > 32 || b->pos + count > sizeof(b->data) * 8) {
		b->overflow = true;
		return;
	}
	while (count--) {
		b->data[b->pos / 8] |= ((value >> count) & 1) << (7 - b->pos % 8);
		b->pos++;
	}
}

static inline void ev330_put_ue(struct ev330_bits *b, unsigned int value)
{
	unsigned int width = fls(value + 1);

	ev330_put_bits(b, 0, width - 1);
	ev330_put_bits(b, value + 1, width);
}

#endif /* _EV330_ENCODER_BITSTREAM_H */
