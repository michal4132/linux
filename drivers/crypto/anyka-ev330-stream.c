// SPDX-License-Identifier: GPL-2.0-only
/*
 * Batched AES-CTR keystream device for the Anyka EV330 AES engine.
 * Requests go through the skcipher provider; no MMIO or DMA addresses
 * are exposed to userspace.
 */
#include <crypto/skcipher.h>
#include <linux/anyka-ev330-keystream.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#define KS_CMD_ID(cmd) ((cmd) & ~(_IOC_SIZEMASK << _IOC_SIZESHIFT))

static DEFINE_MUTEX(ks_lock);
static u8 *counter_buf, *stream_buf;

struct ks_file {
	struct crypto_skcipher *tfm;
	struct skcipher_request *req;
	struct crypto_wait wait;
	bool keyed;
};

static int ks_open(struct inode *inode, struct file *file)
{
	struct ks_file *f;
	int err;

	f = kzalloc_obj(*f);
	if (!f)
		return -ENOMEM;
	f->tfm = crypto_alloc_skcipher("ecb-aes-ev330", 0, 0);
	if (IS_ERR(f->tfm)) {
		err = PTR_ERR(f->tfm);
		goto free_file;
	}
	f->req = skcipher_request_alloc(f->tfm, GFP_KERNEL);
	if (!f->req) {
		err = -ENOMEM;
		goto free_tfm;
	}
	crypto_init_wait(&f->wait);
	skcipher_request_set_callback(f->req, CRYPTO_TFM_REQ_MAY_BACKLOG,
				      crypto_req_done, &f->wait);
	file->private_data = f;
	return 0;
free_tfm:
	crypto_free_skcipher(f->tfm);
free_file:
	kfree(f);
	return err;
}

static int ks_release(struct inode *inode, struct file *file)
{
	struct ks_file *f = file->private_data;

	skcipher_request_free(f->req);
	crypto_free_skcipher(f->tfm);
	kfree_sensitive(f);
	return 0;
}

static int ks_copy_arg(void *dst, size_t size, void __user *uarg)
{
	u32 usize;

	if (get_user(usize, (u32 __user *)uarg))
		return -EFAULT;
	if (usize < size || usize > PAGE_SIZE)
		return -EINVAL;
	return copy_struct_from_user(dst, size, uarg, usize);
}

static int ks_user_ptr(u64 addr, void __user **ptr)
{
	*ptr = u64_to_user_ptr(addr);
	return (uintptr_t)*ptr == addr ? 0 : -EFAULT;
}

static long ks_set_key(struct ks_file *f, void __user *uarg)
{
	struct anyka_ev330_ks_key k;
	int err;

	err = ks_copy_arg(&k, sizeof(k), uarg);
	if (err)
		goto wipe;
	if (k.flags) {
		err = -EINVAL;
		goto wipe;
	}
	err = mutex_lock_interruptible(&ks_lock);
	if (err)
		goto wipe;
	if (f->keyed) {
		err = -EBUSY;
	} else {
		err = crypto_skcipher_setkey(f->tfm, k.key, sizeof(k.key));
		f->keyed = !err;
	}
	mutex_unlock(&ks_lock);
wipe:
	memzero_explicit(&k, sizeof(k));
	return err;
}

static void ks_fill_counters(u8 *dst, const u8 *iv, u32 bytes)
{
	u32 c0 = get_unaligned_be32(iv);
	u32 c1 = get_unaligned_be32(iv + 4);
	u32 c2 = get_unaligned_be32(iv + 8);
	u32 c3 = get_unaligned_be32(iv + 12);
	__be32 *words = (__be32 *)dst;
	u32 offset;

	for (offset = 0; offset < bytes; offset += ANYKA_EV330_KS_BLOCK_SIZE) {
		*words++ = cpu_to_be32(c0);
		*words++ = cpu_to_be32(c1);
		*words++ = cpu_to_be32(c2);
		*words++ = cpu_to_be32(c3);
		if (!++c3 && !++c2 && !++c1)
			++c0;
	}
}

static long ks_keystream(struct ks_file *f, void __user *uarg)
{
	u8 ivs[ANYKA_EV330_KS_MAX_PACKETS][ANYKA_EV330_KS_BLOCK_SIZE];
	u32 lens[ANYKA_EV330_KS_MAX_PACKETS];
	struct anyka_ev330_ks_batch b;
	void __user *uivs, *ulens, *uout;
	struct scatterlist in, out;
	u32 total = 0, offset = 0, dma_len, i;
	int err;

	err = ks_copy_arg(&b, sizeof(b), uarg);
	if (err)
		return err;
	if (b.flags || b.reserved || !b.count ||
	    b.count > ANYKA_EV330_KS_MAX_PACKETS)
		return -EINVAL;
	if (ks_user_ptr(b.ivs_ptr, &uivs) || ks_user_ptr(b.lens_ptr, &ulens) ||
	    ks_user_ptr(b.out_ptr, &uout))
		return -EFAULT;
	if (copy_from_user(lens, ulens, b.count * sizeof(lens[0])))
		return -EFAULT;
	for (i = 0; i < b.count; i++) {
		if (!lens[i] || lens[i] > ANYKA_EV330_KS_MAX_PACKET_LEN)
			return -EINVAL;
		total += ANYKA_EV330_KS_STRIDE(lens[i]);
	}
	if (total > ANYKA_EV330_KS_MAX_BATCH_LEN)
		return -EINVAL;
	if (copy_from_user(ivs, uivs, b.count * sizeof(ivs[0]))) {
		err = -EFAULT;
		goto wipe_ivs;
	}

	err = mutex_lock_interruptible(&ks_lock);
	if (err)
		goto wipe_ivs;
	if (!f->keyed) {
		err = -ENOKEY;
		goto unlock;
	}
	for (i = 0; i < b.count; i++) {
		u32 stride = ANYKA_EV330_KS_STRIDE(lens[i]);

		ks_fill_counters(counter_buf + offset, ivs[i], stride);
		offset += stride;
	}
	dma_len = ALIGN(total, dma_get_cache_alignment());
	memset(counter_buf + total, 0, dma_len - total);
	sg_init_one(&in, counter_buf, dma_len);
	sg_init_one(&out, stream_buf, dma_len);
	skcipher_request_set_crypt(f->req, &in, &out, dma_len, NULL);
	err = crypto_wait_req(crypto_skcipher_encrypt(f->req), &f->wait);
	if (!err && copy_to_user(uout, stream_buf, total))
		err = -EFAULT;
	memzero_explicit(counter_buf, dma_len);
	memzero_explicit(stream_buf, dma_len);
unlock:
	mutex_unlock(&ks_lock);
wipe_ivs:
	memzero_explicit(ivs, sizeof(ivs));
	return err;
}

static long ks_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ks_file *f = file->private_data;
	void __user *uarg = (void __user *)arg;

	switch (KS_CMD_ID(cmd)) {
	case KS_CMD_ID(ANYKA_EV330_KS_SET_KEY):
		return ks_set_key(f, uarg);
	case KS_CMD_ID(ANYKA_EV330_KS_KEYSTREAM):
		return ks_keystream(f, uarg);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations ks_fops = {
	.owner = THIS_MODULE,
	.open = ks_open,
	.release = ks_release,
	.unlocked_ioctl = ks_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice ks_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "anyka-ev330-keystream",
	.fops = &ks_fops,
	.mode = 0660,
};

static int __init ks_init(void)
{
	size_t size = ALIGN(ANYKA_EV330_KS_MAX_BATCH_LEN,
			    dma_get_cache_alignment());
	int err = -ENOMEM;

	counter_buf = kmalloc(size, GFP_KERNEL);
	stream_buf = kmalloc(size, GFP_KERNEL);
	if (!counter_buf || !stream_buf)
		goto free_buffers;
	err = misc_register(&ks_misc);
	if (!err)
		return 0;
free_buffers:
	kfree(stream_buf);
	kfree(counter_buf);
	return err;
}

static void __exit ks_exit(void)
{
	misc_deregister(&ks_misc);
	kfree(stream_buf);
	kfree(counter_buf);
}
module_init(ks_init);
module_exit(ks_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Anyka EV330 batched AES keystream device");
