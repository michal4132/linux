/* SPDX-License-Identifier: MIT */
/*
 * Copyright (C) 2015-2026 Allegro DVT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef _EV330_ENCODER_HEVC_H
#define _EV330_ENCODER_HEVC_H

#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define EV330_HEVC_SCALING_SIZE 25088

/*
 * Default HEVC quantization lists. Hardware layout follows Allegro DVT's
 * HEVC_EncHwScalingList.c; coefficients are stored in column-major order.
 */
static const u8 ev330_hevc_scaling[2][64] = {
	{
		16, 16, 16, 16, 17, 18, 21, 24,
		16, 16, 16, 16, 17, 19, 22, 25,
		16, 16, 17, 18, 20, 22, 25, 29,
		16, 16, 18, 21, 24, 27, 31, 36,
		17, 17, 20, 24, 30, 35, 41, 47,
		18, 19, 22, 27, 35, 44, 54, 65,
		21, 22, 25, 31, 41, 54, 70, 88,
		24, 25, 29, 36, 47, 65, 88, 115,
	},
	{
		16, 16, 16, 16, 17, 18, 20, 24,
		16, 16, 16, 17, 18, 20, 24, 25,
		16, 16, 17, 18, 20, 24, 25, 28,
		16, 17, 18, 20, 24, 25, 28, 33,
		17, 18, 20, 24, 25, 28, 33, 41,
		18, 20, 24, 25, 28, 33, 41, 54,
		20, 24, 25, 28, 33, 41, 54, 71,
		24, 25, 28, 33, 41, 54, 71, 91,
	},
};

static inline int ev330_hevc_scaling_init(void *buffer, size_t size)
{
	static const u32 scales[] = {
		419430, 372827, 328965, 294337, 262144, 233016,
	};
	static const unsigned int components[] = { 1, 3, 3, 3 };
	u8 *p = buffer;
	unsigned int block, mode, component, q, i;

	if (size < EV330_HEVC_SCALING_SIZE)
		return -ENOSPC;

	/* Inverse 32x32, 16x16 and 8x8 lists, followed by flat 4x4 lists. */
	for (block = 0; block < 3; block++)
		for (mode = 0; mode < 2; mode++)
			for (component = 0; component < components[block]; component++)
				for (i = 0; i < 64; i++)
					*p++ = ev330_hevc_scaling[mode][(i % 8) * 8 + i / 8];
	memset(p, 16, 96);
	p += 96;

	/* Packed inverse DC coefficients and hardware padding. */
	memset(p, 0, 64);
	put_unaligned_le32(0x101010, p);
	put_unaligned_le32(0x101010, p + 4);
	put_unaligned_le32(0x1010, p + 32);
	p += 64;

	/* Forward lists: transform size, QP remainder, prediction, component. */
	for (block = 0; block < 4; block++) {
		for (q = 0; q < 6; q++) {
			for (mode = 0; mode < 2; mode++) {
				for (component = 0; component < components[block]; component++) {
					for (i = 0; i < (block == 3 ? 16 : 64); i++) {
						unsigned int index = (i % 8) * 8 + i / 8;
						u8 value = block == 3 ? 16 :
							ev330_hevc_scaling[mode][index];

						put_unaligned_le32(scales[q] / value, p);
						p += 4;
					}
				}
			}
		}
		if (block < 2) {
			for (q = 0; q < 6; q++) {
				for (i = 0; i < 2 * components[block]; i++) {
					put_unaligned_le32(scales[q] / 16, p);
					p += 4;
				}
			}
			memset(p, 0, 16);
			p += 16;
		}
	}

	return 0;
}

#endif /* _EV330_ENCODER_HEVC_H */
