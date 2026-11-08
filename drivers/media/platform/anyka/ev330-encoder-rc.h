/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef EV330_ENCODER_RC_H
#define EV330_ENCODER_RC_H

#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>

/* Frame-size feedback, independent of the vendor's block-statistics ABI. */
struct ev330_rate_control {
	u64 complexity[2];
	s64 debt;
	s64 stream_debt;
	u32 budget;
	u32 bitrate;
	u32 gop;
	unsigned int last_qp[2];
};

static u32 ev330_qstep(unsigned int qp)
{
	static const u8 scale[] = { 64, 72, 81, 91, 102, 114 };

	return scale[qp % 6] << (qp / 6);
}

static void ev330_rc_init(struct ev330_rate_control *rc, u32 bitrate,
			  u32 numerator, u32 denominator, u32 gop,
			  unsigned int i_qp, unsigned int p_qp)
{
	*rc = (struct ev330_rate_control) {
		.budget = clamp_t(u64, div_u64((u64)bitrate * numerator,
					      denominator), 1, U32_MAX),
		.bitrate = bitrate,
		.gop = gop,
		.last_qp = { p_qp, i_qp },
	};
}

static unsigned int ev330_rc_qp(struct ev330_rate_control *rc, bool idr,
				unsigned int minimum, unsigned int maximum)
{
	u64 target, estimate = rc->complexity[idr];
	s64 corrected = (s64)rc->budget - div_s64(rc->debt, 16);
	unsigned int qp, previous = rc->last_qp[idr];

	/* Amortize an I picture's larger budget over the rest of its GOP. */
	target = clamp_t(s64, corrected, max_t(u32, rc->budget / 4, 1),
			 (u64)rc->budget * 4);
	if (rc->gop > 1) {
		target = div_u64(target * rc->gop, rc->gop + 3);
		if (idr)
			target *= 4;
	}
	target = max_t(u64, target, 1);
	if (!estimate)
		return clamp(previous, minimum, maximum);

	for (qp = minimum; qp < maximum; qp++)
		if (estimate <= target * ev330_qstep(qp))
			break;
	/* Bound quality changes without overriding the client's QP limits. */
	qp = clamp(qp, previous > 3 ? previous - 3 : 0, previous + 3);
	return clamp(qp, minimum, maximum);
}

static void ev330_rc_feedback(struct ev330_rate_control *rc, bool idr,
			      unsigned int qp, u32 bytes)
{
	u64 bits = (u64)bytes * 8;
	u64 sample = bits * ev330_qstep(qp);
	u64 *estimate = &rc->complexity[idr];
	s64 limit = (s64)rc->bitrate * 2;

	/* Retain history, while allowing changes in picture complexity. */
	*estimate = *estimate ? div_u64(*estimate * 3 + sample, 4) : sample;
	rc->last_qp[idr] = qp;
	rc->debt = clamp_t(s64, rc->debt + (s64)bits - rc->budget,
			   -limit, limit);
}

/* Account for filler separately: padding must not affect picture complexity. */
static u32 ev330_rc_filler(struct ev330_rate_control *rc, u32 bytes, u32 available,
			   u32 minimum)
{
	s64 limit = (s64)rc->bitrate * 2;
	s64 debt = rc->stream_debt + (s64)bytes * 8 - rc->budget;
	u32 filler = 0;

	/* Include the codec-specific NAL header and RBSP trailing bits. */
	if (debt <= -(s64)minimum * 8 && available >= minimum) {
		filler = min_t(u64, div_u64(-debt, 8), available);
		debt += (s64)filler * 8;
	}
	rc->stream_debt = clamp_t(s64, debt, -limit, limit);
	return filler;
}

#endif
