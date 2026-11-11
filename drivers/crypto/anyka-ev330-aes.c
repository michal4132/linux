// SPDX-License-Identifier: GPL-2.0-only
/*
 * Anyka AK3918EV330 AES ECB provider: AES-128 encryption on the DMA engine,
 * decryption and AES-192/256 in software
 */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <crypto/aes.h>
#include <crypto/algapi.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>

#define EV330_AES_CTRL			0x00
#define EV330_AES_CTRL_START		BIT(0)
#define EV330_AES_CTRL_ECB128_ENC_DMA	0x00556c18
#define EV330_AES_STATUS		0x04
#define EV330_AES_STATUS_DONE		BIT(0)
#define EV330_AES_STATUS_ERROR		BIT(1)
#define EV330_AES_TIMEOUT		0x08
#define EV330_AES_TIMEOUT_MAX		0x00ffffff
#define EV330_AES_KEY(n)		(0x2c + 4 * (n))
#define EV330_AES_DMA_SRC		0x5c
#define EV330_AES_DMA_LEN		0x60
#define EV330_AES_DMA_DST		0x64

#define EV330_AES_MAX_DMA_LEN		SZ_64K
#define EV330_AES_DMA_ALIGN		4
#define EV330_AES_KEY_WORDS		(AES_KEYSIZE_128 / sizeof(u32))
#define EV330_AES_QUEUE_LEN		16
#define EV330_AES_TIMEOUT_MS		250

struct ev330_aes_ctx {
	struct aes_key key;
	u32 hw_key[EV330_AES_KEY_WORDS];
};

struct ev330_aes {
	struct device *dev;
	void __iomem *regs;
	struct reset_control *reset;
	struct timer_list timer;
	struct work_struct done_work;

	/* Protects queue, req, hw_done and hw_error. */
	spinlock_t lock;
	struct crypto_queue queue;
	struct skcipher_request *req;
	bool hw_done;
	int hw_error;

	bool bounce;
	dma_addr_t src_dma;
	dma_addr_t dst_dma;
	unsigned int direct_len;
	unsigned int offset;
	unsigned int chunk;
	u8 *bounce_src;
	u8 *bounce_dst;
	dma_addr_t bounce_src_dma;
	dma_addr_t bounce_dst_dma;

	struct skcipher_alg alg;
};

static struct ev330_aes *ev330_aes_from_tfm(struct crypto_skcipher *tfm)
{
	return container_of(crypto_skcipher_alg(tfm), struct ev330_aes, alg);
}

static void ev330_aes_program(struct ev330_aes *aes,
			      struct skcipher_request *req,
			      dma_addr_t src, dma_addr_t dst, unsigned int len)
{
	const struct ev330_aes_ctx *ctx =
		crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&aes->lock, flags);
	aes->hw_done = false;
	mod_timer(&aes->timer, jiffies + msecs_to_jiffies(EV330_AES_TIMEOUT_MS));
	for (i = 0; i < EV330_AES_KEY_WORDS; i++)
		writel(ctx->hw_key[i], aes->regs + EV330_AES_KEY(i));
	writel(EV330_AES_TIMEOUT_MAX, aes->regs + EV330_AES_TIMEOUT);
	writel(src, aes->regs + EV330_AES_DMA_SRC);
	writel(len, aes->regs + EV330_AES_DMA_LEN);
	writel(dst, aes->regs + EV330_AES_DMA_DST);
	writel(EV330_AES_CTRL_ECB128_ENC_DMA, aes->regs + EV330_AES_CTRL);
	writel(EV330_AES_CTRL_ECB128_ENC_DMA | EV330_AES_CTRL_START,
	       aes->regs + EV330_AES_CTRL);
	spin_unlock_irqrestore(&aes->lock, flags);
}

static void ev330_aes_run_chunk(struct ev330_aes *aes,
				struct skcipher_request *req)
{
	aes->chunk = min(req->cryptlen - aes->offset, EV330_AES_MAX_DMA_LEN);
	memcpy_from_sglist(aes->bounce_src, req->src, aes->offset, aes->chunk);
	dma_sync_single_for_device(aes->dev, aes->bounce_src_dma, aes->chunk,
				   DMA_TO_DEVICE);
	dma_sync_single_for_device(aes->dev, aes->bounce_dst_dma, aes->chunk,
				   DMA_FROM_DEVICE);
	ev330_aes_program(aes, req, aes->bounce_src_dma, aes->bounce_dst_dma,
			  aes->chunk);
}

static bool ev330_aes_can_map_direct(const struct skcipher_request *req)
{
	struct scatterlist *src = req->src, *dst = req->dst;
	unsigned int len = req->cryptlen;
	phys_addr_t in, out;

	if (len > EV330_AES_MAX_DMA_LEN ||
	    !sg_is_last(src) || !sg_is_last(dst) ||
	    src->length < len || dst->length < len)
		return false;

	in = sg_phys(src);
	out = sg_phys(dst);
	if (!IS_ALIGNED(in, EV330_AES_DMA_ALIGN) ||
	    !IS_ALIGNED(out | len, dma_get_cache_alignment()))
		return false;

	return in + len <= out || out + len <= in;
}

static bool ev330_aes_map_direct(struct ev330_aes *aes,
				 struct skcipher_request *req)
{
	unsigned int len = req->cryptlen;

	if (!ev330_aes_can_map_direct(req))
		return false;

	aes->src_dma = dma_map_page(aes->dev, sg_page(req->src),
				    req->src->offset, len, DMA_TO_DEVICE);
	if (dma_mapping_error(aes->dev, aes->src_dma))
		return false;

	aes->dst_dma = dma_map_page(aes->dev, sg_page(req->dst),
				    req->dst->offset, len, DMA_FROM_DEVICE);
	if (dma_mapping_error(aes->dev, aes->dst_dma)) {
		dma_unmap_page(aes->dev, aes->src_dma, len, DMA_TO_DEVICE);
		return false;
	}
	aes->direct_len = len;
	return true;
}

static void ev330_aes_unmap_direct(struct ev330_aes *aes)
{
	dma_unmap_page(aes->dev, aes->dst_dma, aes->direct_len,
		       DMA_FROM_DEVICE);
	dma_unmap_page(aes->dev, aes->src_dma, aes->direct_len, DMA_TO_DEVICE);
}

static void ev330_aes_start(struct ev330_aes *aes, struct skcipher_request *req)
{
	aes->offset = 0;
	aes->bounce = !ev330_aes_map_direct(aes, req);
	if (aes->bounce)
		ev330_aes_run_chunk(aes, req);
	else
		ev330_aes_program(aes, req, aes->src_dma, aes->dst_dma,
				  aes->direct_len);
}

static void ev330_aes_hw_finish(struct ev330_aes *aes, int err)
{
	lockdep_assert_held(&aes->lock);

	aes->hw_done = true;
	aes->hw_error = err;
	if (err)
		reset_control_reset(aes->reset);
	timer_delete(&aes->timer);
	queue_work(system_bh_wq, &aes->done_work);
}

static irqreturn_t ev330_aes_irq(int irq, void *data)
{
	struct ev330_aes *aes = data;
	u32 status = readl(aes->regs + EV330_AES_STATUS);
	unsigned long flags;

	if (!(status & (EV330_AES_STATUS_DONE | EV330_AES_STATUS_ERROR)))
		return IRQ_NONE;

	spin_lock_irqsave(&aes->lock, flags);
	if (aes->req && !aes->hw_done)
		ev330_aes_hw_finish(aes, status & EV330_AES_STATUS_ERROR ?
					 -EIO : 0);
	spin_unlock_irqrestore(&aes->lock, flags);

	return IRQ_HANDLED;
}

static void ev330_aes_timeout(struct timer_list *timer)
{
	struct ev330_aes *aes = timer_container_of(aes, timer, timer);
	unsigned long flags;

	spin_lock_irqsave(&aes->lock, flags);
	if (aes->req && !aes->hw_done) {
		dev_err(aes->dev, "timeout, ctrl %08x status %08x\n",
			readl(aes->regs + EV330_AES_CTRL),
			readl(aes->regs + EV330_AES_STATUS));
		ev330_aes_hw_finish(aes, -ETIMEDOUT);
	}
	spin_unlock_irqrestore(&aes->lock, flags);
}

static void ev330_aes_done_work(struct work_struct *work)
{
	struct ev330_aes *aes = container_of(work, struct ev330_aes, done_work);
	struct crypto_async_request *backlog, *next;
	struct skcipher_request *req;
	unsigned long flags;
	int err;

	timer_delete_sync(&aes->timer);

	spin_lock_irqsave(&aes->lock, flags);
	req = aes->req;
	err = aes->hw_error;
	spin_unlock_irqrestore(&aes->lock, flags);
	if (WARN_ON_ONCE(!req))
		return;

	if (aes->bounce) {
		dma_sync_single_for_cpu(aes->dev, aes->bounce_dst_dma,
					aes->chunk, DMA_FROM_DEVICE);
		if (!err)
			memcpy_to_sglist(req->dst, aes->offset,
					 aes->bounce_dst, aes->chunk);
		aes->offset += aes->chunk;
		if (!err && aes->offset < req->cryptlen) {
			ev330_aes_run_chunk(aes, req);
			return;
		}
	} else {
		ev330_aes_unmap_direct(aes);
	}

	spin_lock_irqsave(&aes->lock, flags);
	backlog = crypto_get_backlog(&aes->queue);
	next = crypto_dequeue_request(&aes->queue);
	aes->req = next ? skcipher_request_cast(next) : NULL;
	spin_unlock_irqrestore(&aes->lock, flags);

	if (next)
		ev330_aes_start(aes, skcipher_request_cast(next));
	if (backlog)
		crypto_request_complete(backlog, -EINPROGRESS);
	crypto_request_complete(&req->base, err);
}

static int ev330_aes_enqueue(struct ev330_aes *aes,
			     struct skcipher_request *req)
{
	struct skcipher_request *start = NULL;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&aes->lock, flags);
	ret = crypto_enqueue_request(&aes->queue, &req->base);
	if (!aes->req) {
		start = skcipher_request_cast(crypto_dequeue_request(&aes->queue));
		aes->req = start;
	}
	spin_unlock_irqrestore(&aes->lock, flags);

	if (start)
		ev330_aes_start(aes, start);

	return ret;
}

static int ev330_aes_crypt_sw(struct skcipher_request *req, bool encrypt)
{
	const struct ev330_aes_ctx *ctx =
		crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	struct skcipher_walk walk;
	unsigned int nbytes;
	int err;

	err = skcipher_walk_virt(&walk, req, false);
	while ((nbytes = walk.nbytes)) {
		const u8 *src = walk.src.virt.addr;
		u8 *dst = walk.dst.virt.addr;

		for (; nbytes >= AES_BLOCK_SIZE; nbytes -= AES_BLOCK_SIZE) {
			if (encrypt)
				aes_encrypt(&ctx->key, dst, src);
			else
				aes_decrypt(&ctx->key, dst, src);
			src += AES_BLOCK_SIZE;
			dst += AES_BLOCK_SIZE;
		}
		err = skcipher_walk_done(&walk, nbytes);
	}
	return err;
}

static int ev330_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct ev330_aes_ctx *ctx = crypto_skcipher_ctx(tfm);
	unsigned int i;
	int err;

	err = aes_preparekey(&ctx->key, key, keylen);
	if (err)
		return err;

	if (keylen == AES_KEYSIZE_128)
		for (i = 0; i < EV330_AES_KEY_WORDS; i++)
			ctx->hw_key[i] = get_unaligned_le32(key + 4 * i);

	return 0;
}

static int ev330_aes_encrypt(struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	const struct ev330_aes_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (req->cryptlen % AES_BLOCK_SIZE)
		return -EINVAL;
	if (!req->cryptlen)
		return 0;
	if (ctx->key.len != AES_KEYSIZE_128)
		return ev330_aes_crypt_sw(req, true);

	return ev330_aes_enqueue(ev330_aes_from_tfm(tfm), req);
}

static int ev330_aes_decrypt(struct skcipher_request *req)
{
	if (req->cryptlen % AES_BLOCK_SIZE)
		return -EINVAL;

	return ev330_aes_crypt_sw(req, false);
}

static const struct skcipher_alg ev330_aes_alg_template = {
	.base.cra_name = "ecb(aes)",
	.base.cra_driver_name = "ecb-aes-ev330",
	.base.cra_priority = 100,
	.base.cra_flags = CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
	.base.cra_blocksize = AES_BLOCK_SIZE,
	.base.cra_ctxsize = sizeof(struct ev330_aes_ctx),
	.base.cra_module = THIS_MODULE,
	.min_keysize = AES_MIN_KEY_SIZE,
	.max_keysize = AES_MAX_KEY_SIZE,
	.setkey = ev330_aes_setkey,
	.encrypt = ev330_aes_encrypt,
	.decrypt = ev330_aes_decrypt,
};

static void ev330_aes_free_bounce(void *data)
{
	struct ev330_aes *aes = data;

	dma_unmap_single(aes->dev, aes->bounce_dst_dma, EV330_AES_MAX_DMA_LEN,
			 DMA_FROM_DEVICE);
	dma_unmap_single(aes->dev, aes->bounce_src_dma, EV330_AES_MAX_DMA_LEN,
			 DMA_TO_DEVICE);
	kfree_sensitive(aes->bounce_dst);
	kfree_sensitive(aes->bounce_src);
}

static int ev330_aes_alloc_bounce(struct ev330_aes *aes)
{
	aes->bounce_src = kmalloc(EV330_AES_MAX_DMA_LEN, GFP_KERNEL);
	aes->bounce_dst = kmalloc(EV330_AES_MAX_DMA_LEN, GFP_KERNEL);
	if (!aes->bounce_src || !aes->bounce_dst)
		goto free;

	aes->bounce_src_dma = dma_map_single(aes->dev, aes->bounce_src,
					     EV330_AES_MAX_DMA_LEN,
					     DMA_TO_DEVICE);
	if (dma_mapping_error(aes->dev, aes->bounce_src_dma))
		goto free;

	aes->bounce_dst_dma = dma_map_single(aes->dev, aes->bounce_dst,
					     EV330_AES_MAX_DMA_LEN,
					     DMA_FROM_DEVICE);
	if (dma_mapping_error(aes->dev, aes->bounce_dst_dma))
		goto unmap_src;

	return devm_add_action_or_reset(aes->dev, ev330_aes_free_bounce, aes);

unmap_src:
	dma_unmap_single(aes->dev, aes->bounce_src_dma, EV330_AES_MAX_DMA_LEN,
			 DMA_TO_DEVICE);
free:
	kfree(aes->bounce_dst);
	kfree(aes->bounce_src);
	return -ENOMEM;
}

static int ev330_aes_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ev330_aes *aes;
	struct clk *clk;
	int irq, err;

	aes = devm_kzalloc(dev, sizeof(*aes), GFP_KERNEL);
	if (!aes)
		return -ENOMEM;
	aes->dev = dev;
	aes->hw_done = true;
	spin_lock_init(&aes->lock);
	crypto_init_queue(&aes->queue, EV330_AES_QUEUE_LEN);
	timer_setup(&aes->timer, ev330_aes_timeout, 0);
	INIT_WORK(&aes->done_work, ev330_aes_done_work);

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;

	aes->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(aes->regs))
		return PTR_ERR(aes->regs);

	aes->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(aes->reset))
		return dev_err_probe(dev, PTR_ERR(aes->reset),
				     "failed to get reset\n");

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable clock\n");

	err = reset_control_reset(aes->reset);
	if (err)
		return err;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	err = ev330_aes_alloc_bounce(aes);
	if (err)
		return err;

	err = devm_request_irq(dev, irq, ev330_aes_irq, 0, dev_name(dev), aes);
	if (err)
		return err;

	aes->alg = ev330_aes_alg_template;
	err = crypto_register_skcipher(&aes->alg);
	if (err)
		return dev_err_probe(dev, err, "failed to register %s\n",
				     aes->alg.base.cra_driver_name);

	platform_set_drvdata(pdev, aes);
	return 0;
}

static void ev330_aes_remove(struct platform_device *pdev)
{
	struct ev330_aes *aes = platform_get_drvdata(pdev);

	crypto_unregister_skcipher(&aes->alg);
	timer_shutdown_sync(&aes->timer);
	cancel_work_sync(&aes->done_work);
	reset_control_reset(aes->reset);
}

static const struct of_device_id ev330_aes_match[] = {
	{ .compatible = "anyka,ak3918ev330-aes" },
	{ }
};
MODULE_DEVICE_TABLE(of, ev330_aes_match);

static struct platform_driver ev330_aes_driver = {
	.probe = ev330_aes_probe,
	.remove = ev330_aes_remove,
	.driver = {
		.name = "anyka-ev330-aes",
		.of_match_table = ev330_aes_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ev330_aes_driver);

MODULE_ALIAS_CRYPTO("ecb-aes-ev330");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Anyka AK3918EV330 AES DMA engine driver");
