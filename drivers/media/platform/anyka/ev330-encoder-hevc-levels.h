/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef EV330_ENCODER_HEVC_LEVELS_H
#define EV330_ENCODER_HEVC_LEVELS_H

#include <linux/array_size.h>
#include <linux/types.h>

/* H.265 Annex A, Main profile, Main tier, levels 1 through 5. */
static const struct ev330_hevc_level {
	u32 picture;
	u32 samples;
	u32 bitrate;
	u8 idc;
} ev330_hevc_levels[] = {
	{   36864,    552960,   128000,  30 },
	{  122880,   3686400,  1500000,  60 },
	{  245760,   7372800,  3000000,  63 },
	{  552960,  16588800,  6000000,  90 },
	{  983040,  33177600, 10000000,  93 },
	{ 2228224,  66846720, 12000000, 120 },
	{ 2228224, 133693440, 20000000, 123 },
	{ 8912896, 267386880, 25000000, 150 },
};

static inline bool ev330_hevc_level_valid(unsigned int level, u32 width,
					  u32 height, u32 numerator, u32 denominator,
					  u32 bitrate)
{
	const struct ev330_hevc_level *limit;
	u64 picture = (u64)width * height;

	if (level >= ARRAY_SIZE(ev330_hevc_levels) || !width || !height ||
	    !numerator || !denominator)
		return false;
	limit = &ev330_hevc_levels[level];
	/* Check picture size first, keeping the sample-rate product bounded. */
	if (picture > limit->picture || (u64)width * width > 8ULL * limit->picture ||
	    (u64)height * height > 8ULL * limit->picture)
		return false;
	return picture * denominator <= (u64)limit->samples * numerator &&
		bitrate <= limit->bitrate;
}

#endif
