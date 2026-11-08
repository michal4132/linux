/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_EV330_ISP_H
#define _UAPI_LINUX_EV330_ISP_H

#include <linux/v4l2-controls.h>

/*
 * Read-only U32 array from the last completed processed frame:
 * frame sequence, 256 raw histogram counts, then ten white-point windows
 * containing the red, green and blue sums followed by the pixel count.
 */
#define V4L2_CID_EV330_FRAME_STATS	V4L2_CID_USER_EV330_BASE
#define EV330_FRAME_STATS_WORDS		(1 + 256 + 10 * 4)

#endif
