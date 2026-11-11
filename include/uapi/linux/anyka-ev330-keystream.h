/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_ANYKA_EV330_KEYSTREAM_H
#define _UAPI_LINUX_ANYKA_EV330_KEYSTREAM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define ANYKA_EV330_KS_KEY_SIZE		16
#define ANYKA_EV330_KS_BLOCK_SIZE	16
#define ANYKA_EV330_KS_MAX_PACKETS	32
#define ANYKA_EV330_KS_MAX_PACKET_LEN	2048
#define ANYKA_EV330_KS_MAX_BATCH_LEN	32768

#define ANYKA_EV330_KS_STRIDE(len) \
	(((len) + ANYKA_EV330_KS_BLOCK_SIZE - 1) & ~(ANYKA_EV330_KS_BLOCK_SIZE - 1))

/**
 * struct anyka_ev330_ks_key - AES-128 key bound to an open file
 * @size: sizeof(struct anyka_ev330_ks_key)
 * @flags: must be zero
 * @key: AES-128 key
 */
struct anyka_ev330_ks_key {
	__u32 size;
	__u32 flags;
	__u8 key[ANYKA_EV330_KS_KEY_SIZE];
};

/**
 * struct anyka_ev330_ks_batch - AES-CTR keystream for a batch of packets
 * @size: sizeof(struct anyka_ev330_ks_batch)
 * @flags: must be zero
 * @count: number of packets, 1..ANYKA_EV330_KS_MAX_PACKETS
 * @reserved: must be zero
 * @ivs_ptr: @count initial 128-bit big-endian counter blocks
 * @lens_ptr: @count __u32 keystream lengths, 1..ANYKA_EV330_KS_MAX_PACKET_LEN
 * @out_ptr: output; packet i starts at the sum of
 *	     ANYKA_EV330_KS_STRIDE(lens[j]) for j < i
 */
struct anyka_ev330_ks_batch {
	__u32 size;
	__u32 flags;
	__u32 count;
	__u32 reserved;
	__aligned_u64 ivs_ptr;
	__aligned_u64 lens_ptr;
	__aligned_u64 out_ptr;
};

#define ANYKA_EV330_KS_IOC_MAGIC	0xA7
#define ANYKA_EV330_KS_SET_KEY \
	_IOW(ANYKA_EV330_KS_IOC_MAGIC, 0x00, struct anyka_ev330_ks_key)
#define ANYKA_EV330_KS_KEYSTREAM \
	_IOW(ANYKA_EV330_KS_IOC_MAGIC, 0x01, struct anyka_ev330_ks_batch)

#endif /* _UAPI_LINUX_ANYKA_EV330_KEYSTREAM_H */
