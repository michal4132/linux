// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the EV330 encoder. ev330-encoder.c includes this file so
 * that the tests can reach its static helpers.
 */
#include <kunit/test.h>
#include <linux/array_size.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "ev330-encoder-hevc-bitstream.h"
#include "ev330-encoder-hevc-levels.h"
#include "ev330-encoder-rc.h"

static void ev330_hevc_level_limits_test(struct kunit *test)
{
	static const u32 rates[] = {
		128000, 1500000, 3000000, 6000000,
		10000000, 12000000, 20000000, 25000000,
	};
	static const u8 idc[] = { 30, 60, 63, 90, 93, 120, 123, 150 };
	unsigned int i;

	KUNIT_ASSERT_EQ(test, ARRAY_SIZE(ev330_hevc_levels), ARRAY_SIZE(idc));
	for (i = 0; i < ARRAY_SIZE(idc); i++) {
		KUNIT_EXPECT_EQ(test, ev330_hevc_levels[i].idc, idc[i]);
		KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(i, 64, 64, 1, 25, rates[i]));
		KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(i, 64, 64, 1, 25, rates[i] + 1));
		KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(i, U32_MAX, U32_MAX, 1, 1, 0));
	}
}

static void ev330_hevc_level_boundaries_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(0, 192, 192, 1, 15, 128000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 192, 192, 1, 16, 128000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 256, 192, 1, 1, 0));
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(0, 512, 64, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 544, 64, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 64, 544, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(1, 640, 360, 1, 25, 0));
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(2, 640, 360, 1, 32, 3000000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(2, 640, 360, 1, 33, 3000000));
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(4, 1280, 720, 1, 36, 10000000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(4, 1280, 720, 1, 37, 10000000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(6, 2304, 1296, 1, 25, 20000000));
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(7, 2304, 1296, 1, 89, 25000000));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(7, 2304, 1296, 1, 90, 25000000));
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(2, 640, 360, 1001, 30000, 3000000));
}

static void ev330_hevc_level_invalid_input_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, ev330_hevc_level_valid(7, 2304, 1296, U32_MAX, U32_MAX, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(7, 2304, 1296, 1, U32_MAX, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(8, 64, 64, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 0, 64, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 64, 0, 1, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 64, 64, 0, 1, 0));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_level_valid(0, 64, 64, 1, 0, 0));
}

static struct kunit_case ev330_hevc_level_cases[] = {
	KUNIT_CASE(ev330_hevc_level_limits_test),
	KUNIT_CASE(ev330_hevc_level_boundaries_test),
	KUNIT_CASE(ev330_hevc_level_invalid_input_test),
	{}
};

static struct kunit_suite ev330_hevc_level_suite = {
	.name = "ev330_encoder_hevc_level",
	.test_cases = ev330_hevc_level_cases,
};

#define EV330_SPS_BYTES 256
#define EV330_SPS_FILL 0xa5

struct ev330_rbsp_reader {
	u8 data[EV330_SPS_BYTES];
	unsigned int bits;
	unsigned int pos;
};

static void ev330_rbsp_init(struct kunit *test, struct ev330_rbsp_reader *r,
			    const u8 *nal, unsigned int length)
{
	static const u8 sps_prefix[] = { 0, 0, 0, 1, 0x42, 0x01 };
	unsigned int i, zeros = 0, bytes = 0;

	KUNIT_ASSERT_GE(test, length, sizeof(sps_prefix));
	KUNIT_ASSERT_MEMEQ(test, nal, sps_prefix, sizeof(sps_prefix));
	for (i = sizeof(sps_prefix); i < length; i++) {
		if (zeros == 2 && nal[i] == 3) {
			zeros = 0;
			continue;
		}
		r->data[bytes++] = nal[i];
		zeros = nal[i] ? 0 : zeros + 1;
	}
	r->bits = bytes * 8;
	/* Fixed SPS prefix and a single-layer profile_tier_level. */
	r->pos = 8 + 96;
}

static unsigned int ev330_rbsp_bit(struct kunit *test, struct ev330_rbsp_reader *r)
{
	unsigned int bit;

	KUNIT_ASSERT_LT(test, r->pos, r->bits);
	bit = r->data[r->pos / 8] >> (7 - r->pos % 8) & 1;
	r->pos++;
	return bit;
}

static u32 ev330_rbsp_ue(struct kunit *test, struct ev330_rbsp_reader *r)
{
	unsigned int leading = 0;
	u64 value = 1;

	while (!ev330_rbsp_bit(test, r))
		leading++;
	KUNIT_ASSERT_LE(test, leading, 32);
	while (leading--)
		value = value << 1 | ev330_rbsp_bit(test, r);
	return value - 1;
}

static void ev330_hevc_sps_check(struct kunit *test, u32 width, u32 height,
				 u32 right, u32 bottom)
{
	struct ev330_hevc_headers h = {
		.width = width, .height = height,
		.crop_right = right, .crop_bottom = bottom,
		.level = 150, .time_scale = 25, .num_units_in_tick = 1,
		.primaries = 5, .transfer = 5, .matrix = 5,
	};
	u8 *dst = kunit_kmalloc(test, EV330_SPS_BYTES, GFP_KERNEL);
	u8 *reference = kunit_kmalloc(test, EV330_SPS_BYTES, GFP_KERNEL);
	u8 *untouched = kunit_kmalloc(test, EV330_SPS_BYTES, GFP_KERNEL);
	struct ev330_rbsp_reader *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	bool valid = right < width && bottom < height && !((right | bottom) & 1);
	u32 offsets[4];
	int size, n, i;

	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, reference);
	KUNIT_ASSERT_NOT_NULL(test, untouched);
	KUNIT_ASSERT_NOT_NULL(test, r);
	memset(untouched, EV330_SPS_FILL, EV330_SPS_BYTES);

	memset(dst, EV330_SPS_FILL, EV330_SPS_BYTES);
	n = ev330_hevc_sps(&h, dst, EV330_SPS_BYTES);
	if (!valid) {
		KUNIT_EXPECT_EQ(test, n, -EINVAL);
		KUNIT_EXPECT_MEMEQ(test, dst, untouched, EV330_SPS_BYTES);
		return;
	}
	KUNIT_ASSERT_GT(test, n, 0);
	KUNIT_ASSERT_LT(test, n, EV330_SPS_BYTES);
	memcpy(reference, dst, n);

	for (size = 0; size < n; size++) {
		memset(dst, EV330_SPS_FILL, EV330_SPS_BYTES);
		KUNIT_EXPECT_EQ(test, ev330_hevc_sps(&h, dst, size), -ENOSPC);
		KUNIT_EXPECT_MEMEQ(test, dst, untouched, EV330_SPS_BYTES);
	}
	memset(dst, EV330_SPS_FILL, EV330_SPS_BYTES);
	KUNIT_ASSERT_EQ(test, ev330_hevc_sps(&h, dst, n), n);
	KUNIT_EXPECT_MEMEQ(test, dst, reference, n);
	KUNIT_EXPECT_MEMEQ(test, dst + n, untouched, EV330_SPS_BYTES - n);

	ev330_rbsp_init(test, r, dst, n);
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), 0); /* SPS id */
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), 1); /* 4:2:0 */
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), width);
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), height);
	if (ev330_rbsp_bit(test, r)) {
		for (i = 0; i < ARRAY_SIZE(offsets); i++)
			offsets[i] = ev330_rbsp_ue(test, r);
	} else {
		memset(offsets, 0, sizeof(offsets));
	}
	KUNIT_EXPECT_EQ(test, offsets[0], 0);
	KUNIT_EXPECT_EQ(test, offsets[1], right / 2);
	KUNIT_EXPECT_EQ(test, offsets[2], 0);
	KUNIT_EXPECT_EQ(test, offsets[3], bottom / 2);
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), 0); /* Eight-bit luma */
	KUNIT_EXPECT_EQ(test, ev330_rbsp_ue(test, r), 0); /* Eight-bit chroma */
}

static void ev330_hevc_sps_conformance_test(struct kunit *test)
{
	static const u32 sizes[][2] = {
		{ 64, 64 }, { 640, 360 }, { 1920, 1080 }, { 2304, 1296 },
	};
	unsigned int s, i, j;

	for (s = 0; s < ARRAY_SIZE(sizes); s++) {
		u32 width = sizes[s][0], height = sizes[s][1];
		const u32 rights[] = {
			0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30,
			1, width - 2, width, U32_MAX,
		};
		const u32 bottoms[] = {
			0, 2, 4, 6, 1, height - 2, height, U32_MAX,
		};

		for (i = 0; i < ARRAY_SIZE(rights); i++)
			for (j = 0; j < ARRAY_SIZE(bottoms); j++)
				ev330_hevc_sps_check(test, width, height,
						     rights[i], bottoms[j]);
	}
}

static struct kunit_case ev330_hevc_sps_cases[] = {
	KUNIT_CASE(ev330_hevc_sps_conformance_test),
	{}
};

static struct kunit_suite ev330_hevc_sps_suite = {
	.name = "ev330_encoder_hevc_sps",
	.test_cases = ev330_hevc_sps_cases,
};

/* 2^(n / 6) in Q16, for the synthetic encoder model. */
static u64 ev330_model_scale(int n)
{
	static const u32 sixth[] = { 65536, 73562, 82570, 92682, 104032, 116772 };
	int whole = n >= 0 ? n / 6 : -((5 - n) / 6);
	u64 scale = sixth[n - whole * 6];

	return whole >= 0 ? scale << whole : scale >> -whole;
}

/* Bytes produced at @qp by a picture producing @complexity bits at QP 25. */
static u32 ev330_model_bytes(u64 complexity, unsigned int qp)
{
	return DIV_ROUND_UP_ULL(complexity * ev330_model_scale(25 - (int)qp), 8 << 16);
}

static void ev330_rc_convergence_test(struct kunit *test)
{
	static const u32 gops[] = { 1, 25, 256 };
	unsigned int rate, g, frame;

	for (rate = 250000; rate <= 4000000; rate *= 2) {
		for (g = 0; g < ARRAY_SIZE(gops); g++) {
			struct ev330_rate_control rc;
			u64 recent = 0, minimum = 0, actual, achievable;
			u32 gop = gops[g];

			ev330_rc_init(&rc, rate, 1001, 30000, gop, 25, 25);
			for (frame = 0; frame < 1800; frame++) {
				bool idr = frame % gop == 0;
				unsigned int qp = ev330_rc_qp(&rc, idr, 0, 51);
				u64 complexity = idr ? 160000 : 40000;
				u32 bytes;

				KUNIT_ASSERT_LE(test, qp, 51);
				/* Scene change at frame 400. */
				if (frame >= 400)
					complexity *= 3;
				bytes = ev330_model_bytes(complexity, qp);
				ev330_rc_feedback(&rc, idr, qp, bytes);
				KUNIT_ASSERT_LE(test, abs(rc.debt), (s64)rate * 2);
				if (frame >= 1288) {
					recent += (u64)bytes * 8;
					minimum += (u64)ev330_model_bytes(complexity, 51) * 8;
				}
			}
			actual = div_u64(recent * 30000, 512 * 1001);
			achievable = div_u64(minimum * 30000, 512 * 1001);
			if (achievable > rate) {
				KUNIT_EXPECT_LE(test, actual * 100, achievable * 101);
				KUNIT_EXPECT_EQ(test, rc.last_qp[1], 51);
			} else {
				KUNIT_EXPECT_GT_MSG(test, actual * 100, (u64)rate * 85,
						    "rate %u gop %u", rate, gop);
				KUNIT_EXPECT_LT_MSG(test, actual * 100, (u64)rate * 115,
						    "rate %u gop %u", rate, gop);
			}
		}
	}
}

static void ev330_rc_burst_test(struct kunit *test)
{
	static const unsigned int ceilings[] = { 25, 51 };
	static const unsigned int bursts[] = { 1, 25, 100 };
	unsigned int c, b, frame;

	for (c = 0; c < ARRAY_SIZE(ceilings); c++) {
		for (b = 0; b < ARRAY_SIZE(bursts); b++) {
			struct ev330_rate_control rc;

			ev330_rc_init(&rc, 1000000, 1, 25, 25, 25, 25);
			for (frame = 0; frame < 1000; frame++) {
				bool idr = frame % 25 == 0;
				unsigned int qp = ev330_rc_qp(&rc, idr, 0, ceilings[c]);
				u64 complexity = idr ? 160000 : 40000;

				if (frame >= 300 && frame < 300 + bursts[b])
					complexity *= 16;
				KUNIT_ASSERT_LE(test, qp, ceilings[c]);
				ev330_rc_feedback(&rc, idr, qp,
						  ev330_model_bytes(complexity, qp));
				KUNIT_ASSERT_LE(test, abs(rc.debt), 2000000);
			}
		}
	}
}

static void ev330_rc_extreme_test(struct kunit *test)
{
	struct ev330_rate_control rc;
	unsigned int n;

	ev330_rc_init(&rc, 50000000, U32_MAX, 1, 256, 51, 51);
	KUNIT_EXPECT_EQ(test, rc.budget, U32_MAX);
	for (n = 0; n < 1000; n++) {
		unsigned int qp = ev330_rc_qp(&rc, n % 2, 17, 17);

		KUNIT_ASSERT_EQ(test, qp, 17);
		ev330_rc_feedback(&rc, n % 2, qp, U32_MAX);
	}
}

static void ev330_rc_filler_accounting_test(struct kunit *test)
{
	struct ev330_rate_control rc;
	unsigned int frame;
	u64 total = 0;

	/* A small picture needs padding, but must retain its own QP feedback. */
	ev330_rc_init(&rc, 1000003, 1, 25, 25, 25, 25);
	for (frame = 0; frame < 1000; frame++) {
		bool idr = frame % 25 == 0;
		u32 bytes = idr ? 12000 : 100;
		u64 complexity;
		s64 debt;
		u32 filler;

		ev330_rc_feedback(&rc, idr, 25, bytes);
		complexity = rc.complexity[idr];
		debt = rc.debt;
		filler = ev330_rc_filler(&rc, bytes, 20000, 6);
		KUNIT_EXPECT_TRUE(test, !filler || (filler >= 6 && filler <= 20000));
		KUNIT_EXPECT_EQ(test, rc.complexity[idr], complexity);
		KUNIT_EXPECT_EQ(test, rc.debt, debt);
		total += bytes + filler;
		KUNIT_ASSERT_EQ(test, (s64)total * 8 - (s64)(frame + 1) * rc.budget,
				rc.stream_debt);
	}
	KUNIT_EXPECT_EQ(test, total, 5000000);
}

static void ev330_rc_filler_capacity_test(struct kunit *test)
{
	struct ev330_rate_control rc;
	unsigned int n;

	/* Never emit a partial NAL, and repay a capacity-limited deficit later. */
	ev330_rc_init(&rc, 1000000, 1, 25, 25, 25, 25);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 4995, 1000, 6), 0);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 4999, 1000, 6), 6);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, 0);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 5, 6), 0);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 6, 6), 6);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 20000, 6), 14694);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, 0);
	for (n = 0; n < 1000; n++) {
		KUNIT_ASSERT_EQ(test, ev330_rc_filler(&rc, U32_MAX, U32_MAX, 6), 0);
		KUNIT_ASSERT_LE(test, rc.stream_debt, 2000000);
	}

	ev330_rc_init(&rc, 50000000, U32_MAX, 1, 256, 51, 51);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 0, U32_MAX, 6), U32_MAX / 8);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, -7);

	/* HEVC needs two NAL header bytes, hence seven bytes minimum. */
	ev330_rc_init(&rc, 1000000, 1, 25, 25, 25, 25);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 4994, 1000, 7), 0);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, -48);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 4999, 1000, 7), 7);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, 0);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 6, 7), 0);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 7, 7), 7);
	KUNIT_EXPECT_EQ(test, ev330_rc_filler(&rc, 100, 20000, 7), 14693);
	KUNIT_EXPECT_EQ(test, rc.stream_debt, 0);
}

static struct kunit_case ev330_rc_cases[] = {
	KUNIT_CASE(ev330_rc_convergence_test),
	KUNIT_CASE(ev330_rc_burst_test),
	KUNIT_CASE(ev330_rc_extreme_test),
	KUNIT_CASE(ev330_rc_filler_accounting_test),
	KUNIT_CASE(ev330_rc_filler_capacity_test),
	{}
};

static struct kunit_suite ev330_rc_suite = {
	.name = "ev330_encoder_rate_control",
	.test_cases = ev330_rc_cases,
};

/* Exhaustive feasibility oracle for a single crop axis. */
static bool ev330_crop_fits(s64 x, s64 n, s64 origin, s64 length, u32 flags)
{
	return (!(flags & V4L2_SEL_FLAG_LE) ||
		(x >= origin && x + n <= origin + length)) &&
	       (!(flags & V4L2_SEL_FLAG_GE) ||
		(x <= origin && x + n >= origin + length));
}

static bool ev330_crop_feasible(u32 bound, u32 origin_alignment, u32 coded,
				s32 origin, u32 length, u32 flags)
{
	u32 x, n;

	for (x = 0; x + EV_MIN_WIDTH <= bound; x += origin_alignment)
		for (n = EV_MIN_WIDTH; x + n <= bound; n += 2)
			if (x + ALIGN(n, coded) <= bound &&
			    ev330_crop_fits(x, n, origin, length, flags))
				return true;
	return false;
}

static void ev330_crop_axis_check(struct kunit *test, u32 bound, bool vertical,
				  s32 origin, u32 length, u32 flags)
{
	u32 origin_alignment = vertical ? 2 : 32, coded = vertical ? 8 : 32;
	bool feasible = ev330_crop_feasible(bound, origin_alignment, coded,
					    origin, length, flags);
	u64 sw = vertical ? 640 : bound, sh = vertical ? bound : 360;
	u64 pitch = sw == EV_MAX_WIDTH ? sw : sw + 32;
	u64 left, top, width, height, y, uv;
	s32 x = origin;
	u32 n = length;
	int ret;

	ret = ev330_crop_axis(&x, &n, bound, EV_MIN_WIDTH, 2, origin_alignment,
			      coded, flags);
	KUNIT_ASSERT_EQ_MSG(test, !ret, feasible,
			    "bound %u vertical %d origin %d length %u flags %u",
			    bound, vertical, origin, length, flags);
	if (ret) {
		KUNIT_EXPECT_EQ(test, ret, -ERANGE);
		KUNIT_EXPECT_EQ(test, x, origin);
		KUNIT_EXPECT_EQ(test, n, length);
		return;
	}
	KUNIT_EXPECT_GE(test, x, 0);
	KUNIT_EXPECT_GE(test, n, EV_MIN_WIDTH);
	KUNIT_EXPECT_LE(test, (u64)x + n, bound);
	KUNIT_EXPECT_EQ(test, x % origin_alignment, 0);
	KUNIT_EXPECT_EQ(test, n % 2, 0);
	KUNIT_EXPECT_TRUE(test, ev330_crop_fits(x, n, origin, length, flags));

	/* Both NV12 plane origins keep 32-byte DMA alignment. */
	left = vertical ? 0 : x;
	top = vertical ? x : 0;
	width = vertical ? 640 : ALIGN(n, 32);
	height = vertical ? ALIGN(n, 8) : 360;
	y = top * pitch + left;
	uv = sh * pitch + top / 2 * pitch + left;
	KUNIT_EXPECT_EQ(test, y % 32, 0);
	KUNIT_EXPECT_EQ(test, uv % 32, 0);
	KUNIT_EXPECT_LE(test, y + (height - 1) * pitch + width, pitch * sh);
	KUNIT_EXPECT_LE(test, uv + (height / 2 - 1) * pitch + width,
			pitch * sh * 3 / 2);
}

static void ev330_crop_axis_test(struct kunit *test)
{
	static const u32 bounds[] = { 64, 128, 360, 640, 1296, 2304 };
	static const s32 origins[] = {
		S32_MIN, -65, -1, 0, 1, 2, 31, 32, 63, 64, S32_MAX,
	};
	static const u32 lengths[] = { 0, 1, 63, 64, 65, 127, 128, 129, U32_MAX };
	unsigned int b, o, l, vertical;
	u32 flags;

	for (b = 0; b < ARRAY_SIZE(bounds); b++) {
		for (o = 0; o < ARRAY_SIZE(origins); o++) {
			for (l = 0; l < ARRAY_SIZE(lengths); l++) {
				for (flags = 0; flags < 4; flags++) {
					for (vertical = 0; vertical < 2; vertical++)
						ev330_crop_axis_check(test, bounds[b], vertical,
								      origins[o], lengths[l],
								      flags);
				}
			}
		}
	}
}

static void ev330_visible_size_check(struct kunit *test, u32 w, u32 h)
{
	u32 flags = V4L2_SEL_FLAG_LE | V4L2_SEL_FLAG_GE;
	u32 pitch = ALIGN(w, 32), rows = ALIGN(h, 8);
	u32 cw = w, ch = h;
	s32 x = 0, y = 0;

	KUNIT_ASSERT_EQ(test, ev330_crop_axis(&x, &cw, pitch, EV_MIN_WIDTH,
					      2, 32, 32, flags), 0);
	KUNIT_ASSERT_EQ(test, ev330_crop_axis(&y, &ch, rows, EV_MIN_HEIGHT,
					      2, 2, 8, flags), 0);
	KUNIT_ASSERT_TRUE_MSG(test, !x && !y && cw == w && ch == h,
			      "visible %ux%u", w, h);
	KUNIT_ASSERT_LE(test, pitch, EV_MAX_WIDTH);
	KUNIT_ASSERT_LE(test, rows, EV_MAX_HEIGHT);
}

static void ev330_visible_sizes_test(struct kunit *test)
{
	static const u32 formats[] = {
		V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC,
	};
	struct v4l2_frmsizeenum invalid = { .pixel_format = V4L2_PIX_FMT_YUYV };
	unsigned int i;
	u32 w, h;

	for (i = 0; i < ARRAY_SIZE(formats); i++) {
		struct v4l2_frmsizeenum f = { .pixel_format = formats[i] };

		KUNIT_ASSERT_EQ(test, ev330_enum_framesizes(NULL, NULL, &f), 0);
		KUNIT_ASSERT_EQ(test, f.type, V4L2_FRMSIZE_TYPE_STEPWISE);
		KUNIT_ASSERT_EQ(test, f.stepwise.step_width, 2);
		KUNIT_ASSERT_EQ(test, f.stepwise.step_height, 2);
		for (w = f.stepwise.min_width; w <= f.stepwise.max_width;
		     w += f.stepwise.step_width) {
			for (h = f.stepwise.min_height; h <= f.stepwise.max_height;
			     h += f.stepwise.step_height)
				ev330_visible_size_check(test, w, h);
		}
		f.index = 1;
		KUNIT_EXPECT_EQ(test, ev330_enum_framesizes(NULL, NULL, &f), -EINVAL);
	}
	KUNIT_EXPECT_EQ(test, ev330_enum_framesizes(NULL, NULL, &invalid), -EINVAL);
}

static bool ev330_nv12_layout_valid(u32 width, u32 height, u32 request)
{
	u32 stride, sizeimage, again_stride, again_sizeimage;
	u64 uv, last_uv_row_end;

	ev330_nv12_layout(width, height, request, &stride, &sizeimage);
	uv = (u64)stride * height;
	last_uv_row_end = uv + (u64)stride * (height / 2 - 1) + width;
	if (stride < width || stride > EV_MAX_WIDTH || stride % 32 ||
	    last_uv_row_end > sizeimage || sizeimage != uv + uv / 2)
		return false;
	if (request <= width ? stride != width :
	    request <= EV_MAX_WIDTH ? stride < request || stride - request >= 32 :
	    stride != EV_MAX_WIDTH)
		return false;
	ev330_nv12_layout(width, height, stride, &again_stride, &again_sizeimage);
	return again_stride == stride && again_sizeimage == sizeimage;
}

static void ev330_nv12_layout_test(struct kunit *test)
{
	static const u32 extreme[] = {
		0x7fffffff, 0xffffffe0, 0xfffffff0, U32_MAX,
	};
	u32 w, h, k;

	for (w = EV_MIN_WIDTH; w <= EV_MAX_WIDTH; w += 32) {
		for (h = EV_MIN_HEIGHT; h <= EV_MAX_HEIGHT; h += 8) {
			for (k = 0; k < 4096; k++)
				if (!ev330_nv12_layout_valid(w, h, k))
					KUNIT_FAIL_AND_ABORT(test, "%ux%u stride %u",
							     w, h, k);
			for (k = 0; k < ARRAY_SIZE(extreme); k++)
				if (!ev330_nv12_layout_valid(w, h, extreme[k]))
					KUNIT_FAIL_AND_ABORT(test, "%ux%u stride %u",
							     w, h, extreme[k]);
		}
	}
}

static bool ev330_qp_in(int qp, int low, int high)
{
	return qp >= low && qp <= high;
}

/* Narrow the I (@which == 0) or P range and probe QPs around both ranges. */
static bool ev330_hevc_qp_range_valid(int which, int lo, int hi, int flo, int fhi)
{
	int frame_min[2] = { 0, 0 }, frame_max[2] = { 51, 51 };
	int narrowed[] = { flo - 1, flo, fhi, fhi + 1, lo - 1, lo, hi, hi + 1 };
	int other[] = { lo - 1, lo, hi, hi + 1 };
	unsigned int n, o;

	frame_min[which] = flo;
	frame_max[which] = fhi;
	for (n = 0; n < ARRAY_SIZE(narrowed); n++) {
		for (o = 0; o < ARRAY_SIZE(other); o++) {
			int qp[2];
			bool expected;

			qp[which] = narrowed[n];
			qp[!which] = other[o];
			expected = ev330_qp_in(qp[0], max(lo, frame_min[0]),
					       min(hi, frame_max[0])) &&
				   ev330_qp_in(qp[1], max(lo, frame_min[1]),
					       min(hi, frame_max[1]));
			if (ev330_hevc_qp_valid(lo, hi, frame_min[0], frame_max[0],
						frame_min[1], frame_max[1],
						qp[0], qp[1]) != expected)
				return false;
		}
	}
	return true;
}

static void ev330_hevc_qp_frame_ranges_check(struct kunit *test, int which,
					     int lo, int hi)
{
	int flo, fhi;

	for (flo = 0; flo <= 51; flo++) {
		for (fhi = 0; fhi <= 51; fhi++)
			if (!ev330_hevc_qp_range_valid(which, lo, hi, flo, fhi))
				KUNIT_FAIL_AND_ABORT(test, "%d %d %d %d %d",
						     which, lo, hi, flo, fhi);
	}
}

static void ev330_hevc_qp_ranges_test(struct kunit *test)
{
	int which, lo, hi;

	for (which = 0; which < 2; which++) {
		for (lo = 0; lo <= 51; lo++) {
			for (hi = 0; hi <= 51; hi++)
				ev330_hevc_qp_frame_ranges_check(test, which, lo, hi);
		}
	}
}

/* Out-of-range QPs are rejected rather than adjusted. */
static void ev330_hevc_qp_rejection_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, ev330_hevc_qp_valid(0, 51, 30, 40, 10, 20, 30, 20));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_qp_valid(0, 51, 30, 40, 10, 20, 25, 20));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_qp_valid(0, 51, 30, 40, 10, 20, 30, 25));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_qp_valid(35, 51, 30, 34, 0, 51, 35, 35));
	KUNIT_EXPECT_FALSE(test, ev330_hevc_qp_valid(0, 51, 0, 51, 40, 30, 25, 35));
}

static void ev330_stream_size_test(struct kunit *test)
{
	struct ev330_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	static const u32 kept[] = { SZ_4K, SZ_4K + 1, SZ_64K + 3, SZ_16M - 1, SZ_16M };
	static const u32 rejected[] = { 1, SZ_4K - 1, SZ_16M + 1, U32_MAX };
	static const struct {
		u32 codec, width, height, size;
	} pictures[] = {
		{ V4L2_PIX_FMT_H264, 640, 360, 2080 + 40 * 23 * 400 },
		{ V4L2_PIX_FMT_H264, 1920, 1080, 2080 + 120 * 68 * 400 },
		{ V4L2_PIX_FMT_HEVC, 640, 360, 2080 + 20 * 12 * 2560 },
		{ V4L2_PIX_FMT_HEVC, 1920, 1080, 2080 + 60 * 34 * 2560 },
		{ V4L2_PIX_FMT_HEVC, 2304, 1296, 2080 + 72 * 41 * 2560 },
	};
	unsigned int i;
	u32 size;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	for (i = 0; i < ARRAY_SIZE(pictures); i++) {
		ctx->crop = (struct v4l2_rect) {
			.width = pictures[i].width, .height = pictures[i].height,
		};
		KUNIT_EXPECT_EQ(test, ev330_stream_size(ctx, pictures[i].codec, 0, &size), 0);
		KUNIT_EXPECT_EQ(test, size, pictures[i].size);
	}
	for (i = 0; i < ARRAY_SIZE(kept); i++) {
		KUNIT_EXPECT_EQ(test, ev330_stream_size(ctx, V4L2_PIX_FMT_H264, kept[i], &size), 0);
		KUNIT_EXPECT_EQ(test, size, kept[i]);
	}
	for (i = 0; i < ARRAY_SIZE(rejected); i++) {
		size = 12345;
		KUNIT_EXPECT_EQ(test, ev330_stream_size(ctx, V4L2_PIX_FMT_H264, rejected[i], &size),
				-EINVAL);
		KUNIT_EXPECT_EQ(test, size, 12345);
	}
}

static void ev330_capture_queue_size_test(struct kunit *test)
{
	struct ev330_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue queue = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	unsigned int count = 2, planes = 0, sizes[VIDEO_MAX_PLANES] = {};

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	queue.drv_priv = ctx;
	ctx->codec = V4L2_PIX_FMT_HEVC;
	ctx->crop = (struct v4l2_rect) { .width = 1920, .height = 1080 };
	ctx->capture_size = ev330_max_stream_size(ctx, ctx->codec) - 32;
	KUNIT_EXPECT_EQ(test, ev330_queue_setup(&queue, &count, &planes, sizes, NULL),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, planes, 0);
}

struct ev330_test_buffer {
	struct vb2_queue queue;
	struct vb2_v4l2_buffer buf;
	dma_addr_t dma;
};

static void *ev330_test_cookie(struct vb2_buffer *vb, void *mem_priv)
{
	return mem_priv;
}

static const struct vb2_mem_ops ev330_test_mem_ops = {
	.cookie = ev330_test_cookie,
};

static void ev330_test_buffer_init(struct ev330_test_buffer *t,
				   struct ev330_context *ctx, u32 size)
{
	memset(t, 0, sizeof(*t));
	t->queue.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	t->queue.mem_ops = &ev330_test_mem_ops;
	t->queue.drv_priv = ctx;
	t->dma = 0x82000000;
	t->buf.vb2_buf.vb2_queue = &t->queue;
	t->buf.vb2_buf.num_planes = 1;
	t->buf.vb2_buf.planes[0].mem_priv = &t->dma;
	t->buf.vb2_buf.planes[0].length = size;
	t->buf.vb2_buf.planes[0].bytesused = size;
	t->buf.field = V4L2_FIELD_ANY;
}

static void ev330_crop_buffer_check(struct kunit *test, struct ev330_test_buffer *t,
				    struct ev330_context *ctx, u32 w, u32 h, u32 pitch,
				    u32 left, u32 top)
{
	struct vb2_buffer *vb = &t->buf.vb2_buf;
	struct vb2_plane *plane = &vb->planes[0];
	u32 cw = (w - left) / 32 * 32, ch = (h - top) / 8 * 8;
	u32 size = pitch * h * 3 / 2;
	u64 uv, end;

	memset(ctx, 0, sizeof(*ctx));
	ctx->color.width = w;
	ctx->color.height = h;
	ctx->color.plane_fmt[0].bytesperline = pitch;
	ctx->color.plane_fmt[0].sizeimage = size;
	ctx->crop = (struct v4l2_rect) {
		.left = left, .top = top,
		.width = cw > 64 ? cw - 2 : cw,
		.height = ch > 64 ? ch - 2 : ch,
	};
	ctx->capture_size = 4096;
	cw = ev330_coded_width(ctx);
	ch = ev330_coded_height(ctx);

	ev330_test_buffer_init(t, ctx, size);
	KUNIT_ASSERT_EQ(test, ev330_buf_prepare(vb), 0);
	KUNIT_EXPECT_EQ(test, t->buf.field, V4L2_FIELD_NONE);

	plane->length--;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	plane->length++;
	plane->bytesused--;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	plane->bytesused++;
	plane->data_offset = 32;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	plane->data_offset = 0;
	t->dma++;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	t->dma--;
	t->buf.field = V4L2_FIELD_INTERLACED;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	t->buf.field = V4L2_FIELD_NONE;

	/* A short declared format fails even if the allocation is larger. */
	uv = (u64)pitch * ctx->color.height + (u64)(ctx->crop.top / 2) * pitch +
	     ctx->crop.left;
	end = uv + (u64)(ch / 2 - 1) * pitch + cw;
	ctx->color.plane_fmt[0].sizeimage = end - 1;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), -EINVAL);
	ctx->color.plane_fmt[0].sizeimage = size;

	t->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	plane->data_offset = 32;
	KUNIT_EXPECT_EQ(test, ev330_buf_prepare(vb), 0);
	KUNIT_EXPECT_EQ(test, plane->bytesused, 0);
	KUNIT_EXPECT_EQ(test, plane->data_offset, 0);
}

static void ev330_crop_buffers_test(struct kunit *test)
{
	static const u32 shapes[][2] = { { 704, 400 }, { 1984, 1120 }, { 2304, 1296 } };
	struct ev330_test_buffer *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct ev330_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	unsigned int i, pad, left, top;

	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	for (i = 0; i < ARRAY_SIZE(shapes); i++) {
		for (pad = 0; pad <= 32; pad += 32) {
			u32 w = shapes[i][0], h = shapes[i][1], pitch = w + pad;

			if (pitch > EV_MAX_WIDTH)
				continue;
			for (left = 0; left + 64 <= w; left += 32) {
				for (top = 0; top + 64 <= h; top += 2)
					ev330_crop_buffer_check(test, t, ctx, w, h,
								pitch, left, top);
			}
		}
	}
}

static void ev330_test_free_controls(void *handler)
{
	v4l2_ctrl_handler_free(handler);
}

/* Integer stand-ins with the driver's control IDs, without control ops. */
static void ev330_test_controls(struct kunit *test, struct ev330_context *ctx)
{
	const struct {
		struct v4l2_ctrl **ctrl;
		u32 id;
	} controls[] = {
		{ &ctx->qp, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP },
		{ &ctx->min_qp, V4L2_CID_MPEG_VIDEO_H264_MIN_QP },
		{ &ctx->max_qp, V4L2_CID_MPEG_VIDEO_H264_MAX_QP },
		{ &ctx->p_qp, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP },
		{ &ctx->level, V4L2_CID_MPEG_VIDEO_H264_LEVEL },
		{ &ctx->hevc_qp, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP },
		{ &ctx->hevc_min_qp, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP },
		{ &ctx->hevc_max_qp, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP },
		{ &ctx->hevc_p_qp, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP },
		{ &ctx->hevc_i_min_qp, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_MIN_QP },
		{ &ctx->hevc_i_max_qp, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_MAX_QP },
		{ &ctx->hevc_p_min_qp, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_MIN_QP },
		{ &ctx->hevc_p_max_qp, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_MAX_QP },
		{ &ctx->hevc_level, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL },
		{ &ctx->frame_rc, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE },
		{ &ctx->bitrate_mode, V4L2_CID_MPEG_VIDEO_BITRATE_MODE },
		{ &ctx->bitrate, V4L2_CID_MPEG_VIDEO_BITRATE },
		{ &ctx->gop, V4L2_CID_MPEG_VIDEO_GOP_SIZE },
	};
	struct v4l2_ctrl_config config = {
		.type = V4L2_CTRL_TYPE_INTEGER,
		.name = "ev330 test",
		.max = S32_MAX,
		.step = 1,
	};
	unsigned int i;

	KUNIT_ASSERT_EQ(test, v4l2_ctrl_handler_init(&ctx->controls,
						     ARRAY_SIZE(controls)), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, ev330_test_free_controls,
							&ctx->controls), 0);
	for (i = 0; i < ARRAY_SIZE(controls); i++) {
		config.id = controls[i].id;
		*controls[i].ctrl = v4l2_ctrl_new_custom(&ctx->controls, &config, NULL);
		KUNIT_ASSERT_NOT_NULL(test, *controls[i].ctrl);
	}
}

static void ev330_h264_level_limits_test(struct kunit *test)
{
	const struct v4l2_fract fps25 = { 1, 25 }, fps30 = { 1, 30 };
	const struct v4l2_fract fps31 = { 1, 31 };

	KUNIT_EXPECT_TRUE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_3_0,
						       640, 360, &fps25, 10000000));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_3_0,
							640, 360, &fps25, 10000001));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_3_0,
							1920, 1080, &fps25, 0));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_3_2,
							1920, 1080, &fps25, 0));
	KUNIT_EXPECT_TRUE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
						       1920, 1080, &fps30, 20000000));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_4_0,
							1920, 1080, &fps30, 20000001));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_4_1,
							1920, 1080, &fps31, 0));
	KUNIT_EXPECT_TRUE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_4_2,
						       1920, 1080, &fps31, 50000000));
	KUNIT_EXPECT_TRUE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_5_0,
						       2304, 1296, &fps25, 135000000));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_5_0,
							2304, 1296, &fps25, 135000001));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_2_2,
							64, 64, &fps25, 0));
	KUNIT_EXPECT_FALSE(test, ev330_h264_level_valid(V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
							64, 64, &fps25, 0));
}

static struct ev330_context *ev330_test_level_context(struct kunit *test)
{
	struct ev330_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ev330_test_controls(test, ctx);
	ctx->codec = V4L2_PIX_FMT_H264;
	ctx->interval = (struct v4l2_fract) { 1, 25 };
	ctx->crop = (struct v4l2_rect) { .width = 640, .height = 360 };
	ctx->level->cur.val = V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
	ctx->hevc_level->cur.val = V4L2_MPEG_VIDEO_HEVC_LEVEL_5;
	ctx->frame_rc->cur.val = 1;
	ctx->bitrate->cur.val = 2000000;
	return ctx;
}

static bool ev330_test_configuration_valid(struct ev330_context *ctx)
{
	return ev330_configuration_valid(ctx, ev330_coded_width(ctx),
					 ev330_coded_height(ctx), &ctx->interval);
}

/* An H.264 level set for a small picture must not survive a codec round trip. */
static void ev330_h264_codec_switch_test(struct kunit *test)
{
	struct ev330_context *ctx = ev330_test_level_context(test);

	KUNIT_EXPECT_TRUE(test, ev330_test_configuration_valid(ctx));
	ctx->codec = V4L2_PIX_FMT_HEVC;
	ctx->crop = (struct v4l2_rect) { .width = 1920, .height = 1080 };
	KUNIT_EXPECT_TRUE(test, ev330_test_configuration_valid(ctx));
	ctx->codec = V4L2_PIX_FMT_H264;
	KUNIT_EXPECT_FALSE(test, ev330_test_configuration_valid(ctx));
	ctx->level->cur.val = V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
	KUNIT_EXPECT_TRUE(test, ev330_test_configuration_valid(ctx));
	ctx->bitrate->cur.val = 20000001;
	KUNIT_EXPECT_FALSE(test, ev330_test_configuration_valid(ctx));
	ctx->frame_rc->cur.val = 0;
	KUNIT_EXPECT_TRUE(test, ev330_test_configuration_valid(ctx));
}

static void ev330_h264_rate_controls_test(struct kunit *test)
{
	struct ev330_context *ctx = ev330_test_level_context(test);

	ctx->bitrate->val = 10000000;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->bitrate), 0);
	ctx->bitrate->val = 10000001;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->bitrate), -EINVAL);

	ctx->frame_rc->cur.val = 0;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->bitrate), 0);
	ctx->bitrate->cur.val = 10000001;
	ctx->frame_rc->val = 1;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->frame_rc), -EINVAL);

	ctx->frame_rc->cur.val = 1;
	ctx->level->val = V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->level), -EINVAL);
	ctx->level->val = V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->level), 0);

	ctx->crop = (struct v4l2_rect) { .width = 1920, .height = 1080 };
	KUNIT_EXPECT_EQ(test, ev330_try_ctrl(ctx->level), -EINVAL);
}

/* Main and sub stream profiles at 25 and 30 fps with up to 4 Mbit/s. */
static void ev330_stream_profiles_test(struct kunit *test)
{
	static const struct {
		u32 codec, level, width, height;
	} profiles[] = {
		{ V4L2_PIX_FMT_H264, V4L2_MPEG_VIDEO_H264_LEVEL_3_1, 640, 360 },
		{ V4L2_PIX_FMT_H264, V4L2_MPEG_VIDEO_H264_LEVEL_4_0, 1920, 1080 },
		{ V4L2_PIX_FMT_HEVC, V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1, 640, 360 },
		{ V4L2_PIX_FMT_HEVC, V4L2_MPEG_VIDEO_HEVC_LEVEL_4, 1920, 1080 },
	};
	const struct v4l2_fract rates[] = { { 1, 25 }, { 1, 30 } };
	unsigned int i, r;

	for (i = 0; i < ARRAY_SIZE(profiles); i++)
		for (r = 0; r < ARRAY_SIZE(rates); r++)
			KUNIT_EXPECT_TRUE_MSG(test,
					      ev330_level_valid(profiles[i].codec,
								profiles[i].level,
								profiles[i].width,
								profiles[i].height,
								&rates[r], 4000000),
					      "profile %u rate %u", i, r);
}

static void ev330_frame_qp_mode_check(struct kunit *test, struct ev330_context *ctx,
				      bool hevc, int mode)
{
	unsigned int frame;

	ctx->codec = hevc ? V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	ctx->reference_valid = false;
	atomic_set(&ctx->reset_rate_control, 0);
	ctx->interval = (struct v4l2_fract) { 1, 25 };
	ctx->bitrate->cur.val = 2000000;
	ctx->gop->cur.val = 25;
	ctx->frame_rc->cur.val = mode != 0;
	ctx->bitrate_mode->cur.val = mode == 2 ? V4L2_MPEG_VIDEO_BITRATE_MODE_CBR :
				     V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;
	ctx->min_qp->cur.val = 5;
	ctx->max_qp->cur.val = 45;
	ctx->qp->cur.val = 18;
	ctx->p_qp->cur.val = 28;

	for (frame = 0; frame < 2000; frame++) {
		bool phase = frame >= 1000, idr = frame % 25 == 0;
		bool active = false, cbr = false;
		unsigned int qp, low = 5, high = 45, fixed;

		ctx->hevc_min_qp->cur.val = phase ? 10 : 21;
		ctx->hevc_max_qp->cur.val = phase ? 41 : 50;
		ctx->hevc_i_min_qp->cur.val = phase ? 35 : 20;
		ctx->hevc_i_max_qp->cur.val = phase ? 37 : 22;
		ctx->hevc_p_min_qp->cur.val = phase ? 40 : 30;
		ctx->hevc_p_max_qp->cur.val = phase ? 42 : 32;
		ctx->hevc_qp->cur.val = phase ? 35 : 22;
		ctx->hevc_p_qp->cur.val = phase ? 40 : 30;
		if (frame == 1000)
			atomic_set(&ctx->reset_rate_control, 1);

		qp = ev330_frame_qp(ctx, idr, &active, &cbr);
		if (hevc) {
			low = phase ? (idr ? 35 : 40) : (idr ? 21 : 30);
			high = phase ? (idr ? 37 : 41) : (idr ? 22 : 32);
		}
		KUNIT_ASSERT_GE_MSG(test, qp, low, "hevc %d mode %d frame %u", hevc, mode, frame);
		KUNIT_ASSERT_LE_MSG(test, qp, high, "hevc %d mode %d frame %u", hevc, mode, frame);
		KUNIT_ASSERT_FALSE(test, mutex_is_locked(ctx->controls.lock));
		KUNIT_ASSERT_EQ(test, atomic_read(&ctx->reset_rate_control), 0);
		KUNIT_ASSERT_EQ(test, active, mode != 0);
		KUNIT_ASSERT_EQ(test, cbr, mode == 2);
		if (!mode) {
			fixed = hevc ? (idr ? ctx->hevc_qp->cur.val : ctx->hevc_p_qp->cur.val) :
				       (idr ? 18 : 28);
			KUNIT_ASSERT_EQ(test, qp, fixed);
		}
		/* Alternate strong undershoot and overshoot, then lose references. */
		ev330_rc_feedback(&ctx->rate_control, idr, qp,
				  (frame / 50) % 2 ? 2000000 : 100);
		ctx->reference_valid = frame % 137 != 0;
	}
}

static void ev330_frame_qp_test(struct kunit *test)
{
	struct ev330_context *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int hevc, mode;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ev330_test_controls(test, ctx);
	for (hevc = 0; hevc < 2; hevc++)
		for (mode = 0; mode < 3; mode++)
			ev330_frame_qp_mode_check(test, ctx, hevc, mode);
}

static struct kunit_case ev330_driver_cases[] = {
	KUNIT_CASE(ev330_crop_axis_test),
	KUNIT_CASE(ev330_visible_sizes_test),
	KUNIT_CASE(ev330_nv12_layout_test),
	KUNIT_CASE(ev330_hevc_qp_ranges_test),
	KUNIT_CASE(ev330_hevc_qp_rejection_test),
	KUNIT_CASE(ev330_stream_size_test),
	KUNIT_CASE(ev330_capture_queue_size_test),
	KUNIT_CASE(ev330_crop_buffers_test),
	KUNIT_CASE(ev330_frame_qp_test),
	KUNIT_CASE(ev330_h264_level_limits_test),
	KUNIT_CASE(ev330_h264_codec_switch_test),
	KUNIT_CASE(ev330_h264_rate_controls_test),
	KUNIT_CASE(ev330_stream_profiles_test),
	{}
};

static struct kunit_suite ev330_driver_suite = {
	.name = "ev330_encoder_driver",
	.test_cases = ev330_driver_cases,
};

kunit_test_suites(&ev330_hevc_level_suite, &ev330_hevc_sps_suite, &ev330_rc_suite,
		  &ev330_driver_suite);
