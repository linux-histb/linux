// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Multicipher symmetric cipher (AES / SM4 / 3DES) algorithms.
 */
#include <crypto/aes.h>
#include <crypto/des.h>
#include <crypto/engine.h>
#include <crypto/internal/des.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <crypto/sm4.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "gk6323-multicipher-internal.h"

struct mc_key {
	u8 bytes[AES_MAX_KEY_SIZE];
	u32 len;
};

struct mc_skcipher_alg {
	struct skcipher_engine_alg eng;
	struct mc_dev *mc;
	enum mc_alg alg;
	enum mc_mode mode;
};

static int mc_sym_submit(struct mc_dev *mc, dma_addr_t to, dma_addr_t from,
			 u32 len, const u8 *iv, unsigned int ivsize)
{
	u32 in = readl(mc->base + MC_SYM_IN);
	u32 out = readl(mc->base + MC_SYM_OUT);
	struct mc_input *src = &mc->dma->in[FIELD_GET(MC_WPTR, in)];
	struct mc_output *dst = &mc->dma->out[FIELD_GET(MC_WPTR, out)];
	int ret;

	if (!mc_ring_ready(in) || !mc_ring_ready(out))
		return -EBUSY;
	src->flags = cpu_to_le32(MC_FIRST | MC_LAST);
	src->addr = cpu_to_le32(from);
	src->len = cpu_to_le32(len);
	if (iv && ivsize)
		memcpy(src->iv, iv, ivsize);
	dst->flags = cpu_to_le32(MC_LAST);
	dst->addr = cpu_to_le32(to);
	dst->len = cpu_to_le32(len);

	reinit_completion(&mc->sym_done);
	/* Publish both descriptors and arm the output before starting input. */
	dma_wmb();
	writel(mc_next(out), mc->base + MC_SYM_OUT);
	writel(mc_next(in), mc->base + MC_SYM_IN);
	ret = mc_wait(mc, &mc->sym_done);
	memzero_explicit(src, sizeof(*src));
	return ret;
}

int mc_sym_run(struct mc_dev *mc, u32 len, const u8 *iv, unsigned int ivsize)
{
	return mc_sym_submit(mc, mc->addr + offsetof(struct mc_dma, dst),
			     mc->addr + offsetof(struct mc_dma, src),
			     len, iv, ivsize);
}

#ifdef CONFIG_DMA_ENGINE
int mc_sym_copy(struct mc_dev *mc, dma_addr_t dst, dma_addr_t src, u32 len)
{
	int ret;

	/* The crypto engine serializes its own readers. A copy owns both rings. */
	guard(rwsem_write)(&mc->op_rwsem);
	ret = mc_prepare_request(mc);
	if (ret)
		return ret;

	writel(FIELD_PREP(MC_ALG, MC_ALG_DMA), mc->base + MC_SYM_CTRL);
	return mc_sym_submit(mc, dst, src, len, NULL, 0);
}
#endif

void mc_load_key(struct mc_dev *mc, const u8 *key)
{
	unsigned int i;

	writel(0, mc->base + MC_KEY_BANK);
	for (i = 0; i < AES_MAX_KEY_SIZE / sizeof(u32); i++)
		writel(key ? get_unaligned_le32(key + 4 * i) : 0, mc->base + MC_KEY(i));
}

static int mc_setkey_aes(struct crypto_skcipher *tfm, const u8 *key,
			 unsigned int len)
{
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);

	if (aes_check_keylen(len))
		return -EINVAL;
	memset(ctx, 0, sizeof(*ctx));
	memcpy(ctx->bytes, key, len);
	ctx->len = len;
	return 0;
}

static int mc_setkey_sm4(struct crypto_skcipher *tfm, const u8 *key,
			 unsigned int len)
{
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);

	if (len != SM4_KEY_SIZE)
		return -EINVAL;
	memset(ctx, 0, sizeof(*ctx));
	memcpy(ctx->bytes, key, len);
	ctx->len = len;
	return 0;
}

static int mc_setkey_des(struct crypto_skcipher *tfm, const u8 *key,
			 unsigned int len)
{
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);
	int ret;

	if (IS_ENABLED(CONFIG_CRYPTO_USER_API_ENABLE_OBSOLETE) && len == DES_KEY_SIZE)
		ret = verify_skcipher_des_key(tfm, key);
	else
		ret = verify_skcipher_des3_key(tfm, key);
	if (ret)
		return ret;
	memset(ctx, 0, sizeof(*ctx));
	memcpy(ctx->bytes, key, len);
	ctx->len = len;
	return 0;
}

static int mc_skcipher_init(struct crypto_skcipher *tfm)
{
	crypto_skcipher_set_reqsize(tfm, sizeof(u32));
	return 0;
}

static const struct mc_skcipher_alg *mc_skcipher_alg_of(struct skcipher_request *req)
{
	struct skcipher_alg *alg = crypto_skcipher_alg(crypto_skcipher_reqtfm(req));
	struct skcipher_engine_alg *eng =
		container_of(alg, struct skcipher_engine_alg, base);

	return container_of(eng, struct mc_skcipher_alg, eng);
}

static int mc_crypt(struct skcipher_request *req, bool decrypt)
{
	const struct mc_skcipher_alg *desc = mc_skcipher_alg_of(req);
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);
	struct mc_dev *mc = desc->mc;
	u32 *ctrl = skcipher_request_ctx(req);
	u32 klen = 0;
	unsigned long flags;
	int ret = -ENODEV;

	if (!req->cryptlen)
		return 0;
	if (!IS_ALIGNED(req->cryptlen, crypto_skcipher_blocksize(tfm)))
		return -EINVAL;

	if (desc->alg == MC_ALG_AES)
		klen = (ctx->len - AES_MIN_KEY_SIZE) / 8;

	*ctrl = FIELD_PREP(MC_ALG, desc->alg) |
		FIELD_PREP(MC_MODE, desc->mode) |
		FIELD_PREP(MC_KEY_SIZE, klen);
	if (decrypt && desc->mode != MC_CTR && desc->mode != MC_OFB)
		*ctrl |= MC_DECRYPT;

	spin_lock_irqsave(&mc_lock, flags);
	if (mc_can_submit(mc))
		ret = crypto_transfer_skcipher_request_to_engine(mc->engine, req);
	spin_unlock_irqrestore(&mc_lock, flags);
	return ret;
}

static int mc_skcipher_encrypt(struct skcipher_request *req)
{
	return mc_crypt(req, false);
}

static int mc_skcipher_decrypt(struct skcipher_request *req)
{
	return mc_crypt(req, true);
}

static int mc_skcipher_do(struct crypto_engine *engine, struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);
	u32 ctrl = *(u32 *)skcipher_request_ctx(req);
	u32 mode = FIELD_GET(MC_MODE, ctrl);
	unsigned int bs = crypto_skcipher_chunksize(tfm);
	unsigned int ivsize = crypto_skcipher_ivsize(tfm);
	struct mc_dev *mc = mc_skcipher_alg_of(req)->mc;
	unsigned int off = 0;
	struct mc_dma *dma;
	int ret;

	guard(rwsem_read)(&mc->op_rwsem);
	ret = mc_prepare_request(mc);
	if (ret)
		goto done;

	dma = mc->dma;
	mc_load_key(mc, ctx->bytes);
	writel(ctrl, mc->base + MC_SYM_CTRL);

	while (off < req->cryptlen) {
		unsigned int len = min_t(unsigned int, req->cryptlen - off, sizeof(dma->src));
		unsigned int size = ALIGN(len, bs);
		const u8 *last;

		if (mc_hw_stopping(mc)) {
			ret = -ESHUTDOWN;
			break;
		}

		memcpy_from_sglist(dma->src, req->src, off, len);
		memset(dma->src + len, 0, size - len);
		ret = mc_sym_run(mc, size, mode == MC_ECB ? NULL : req->iv, ivsize);
		if (ret)
			break;
		if (mode == MC_CBC || mode == MC_CFB) {
			unsigned int full = round_down(len, bs);

			if (full >= bs) {
				last = ctrl & MC_DECRYPT ? dma->src : dma->dst;
				memcpy(req->iv, last + full - bs, bs);
			}
		} else if (mode == MC_OFB) {
			unsigned int full = round_down(len, bs);

			if (full >= bs) {
				for (unsigned int i = 0; i < bs; i++)
					req->iv[i] = dma->src[full - bs + i] ^
						     dma->dst[full - bs + i];
			}
		} else if (mode == MC_CTR) {
			for (unsigned int i = 0; i < size; i += bs)
				crypto_inc(req->iv, bs);
		}
		memcpy_to_sglist(req->dst, off, dma->dst, len);
		off += len;
	}
	if (mc_hw_mmio_live(mc))
		mc_load_key(mc, NULL);
	memzero_explicit(dma->src, sizeof(dma->src));
	memzero_explicit(dma->dst, sizeof(dma->dst));
done:
	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int mc_skcipher_one(struct crypto_engine *engine, void *areq)
{
	return mc_skcipher_do(engine, skcipher_request_cast(areq));
}

static void mc_skcipher_destroy(struct crypto_alg *alg)
{
	struct mc_skcipher_alg *desc = container_of(alg, struct mc_skcipher_alg,
						    eng.base.base);

	mc_alg_put(&desc->mc);
}

#define MC_SKCIPHER_DEF(_name, _drv, _bs, _mink, _maxk, _iv, _chunk, _setkey, _alg, _mode) \
{ \
	.eng = { \
		.base = { \
			.base = { \
				.cra_name = _name, \
				.cra_driver_name = _drv, \
				.cra_priority = MC_PRIORITY, \
				.cra_flags = CRYPTO_ALG_ASYNC, \
				.cra_blocksize = _bs, \
				.cra_ctxsize = sizeof(struct mc_key), \
				.cra_module = THIS_MODULE, \
				.cra_destroy = mc_skcipher_destroy, \
			}, \
			.min_keysize = _mink, \
			.max_keysize = _maxk, \
			.ivsize = _iv, \
			.chunksize = _chunk, \
			.init = mc_skcipher_init, \
			.setkey = _setkey, \
			.encrypt = mc_skcipher_encrypt, \
			.decrypt = mc_skcipher_decrypt, \
		}, \
		.op.do_one_request = mc_skcipher_one, \
	}, \
	.alg = _alg, \
	.mode = _mode, \
}

static const struct mc_skcipher_alg mc_ciphers[] = {
	MC_SKCIPHER_DEF("ecb(aes)", "ecb-aes-gk6323", AES_BLOCK_SIZE,
			AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, 0, 0,
			mc_setkey_aes, MC_ALG_AES, MC_ECB),
	MC_SKCIPHER_DEF("cbc(aes)", "cbc-aes-gk6323", AES_BLOCK_SIZE,
			AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE, 0,
			mc_setkey_aes, MC_ALG_AES, MC_CBC),
	MC_SKCIPHER_DEF("ctr(aes)", "ctr-aes-gk6323", 1,
			AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE,
			AES_BLOCK_SIZE, mc_setkey_aes, MC_ALG_AES, MC_CTR),
	MC_SKCIPHER_DEF("cfb(aes)", "cfb-aes-gk6323", 1,
			AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE,
			AES_BLOCK_SIZE, mc_setkey_aes, MC_ALG_AES, MC_CFB),
	MC_SKCIPHER_DEF("ofb(aes)", "ofb-aes-gk6323", 1,
			AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE,
			AES_BLOCK_SIZE, mc_setkey_aes, MC_ALG_AES, MC_OFB),
	MC_SKCIPHER_DEF("ecb(sm4)", "ecb-sm4-gk6323", SM4_BLOCK_SIZE,
			SM4_KEY_SIZE, SM4_KEY_SIZE, 0, 0,
			mc_setkey_sm4, MC_ALG_SM4, MC_ECB),
	MC_SKCIPHER_DEF("cbc(sm4)", "cbc-sm4-gk6323", SM4_BLOCK_SIZE,
			SM4_KEY_SIZE, SM4_KEY_SIZE, SM4_BLOCK_SIZE, 0,
			mc_setkey_sm4, MC_ALG_SM4, MC_CBC),
	MC_SKCIPHER_DEF("ctr(sm4)", "ctr-sm4-gk6323", 1,
			SM4_KEY_SIZE, SM4_KEY_SIZE, SM4_BLOCK_SIZE,
			SM4_BLOCK_SIZE, mc_setkey_sm4, MC_ALG_SM4, MC_CTR),
	MC_SKCIPHER_DEF("ecb(des3_ede)", "ecb-des3_ede-gk6323", DES3_EDE_BLOCK_SIZE,
			DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, 0, 0,
			mc_setkey_des, MC_ALG_TDES, MC_ECB),
	MC_SKCIPHER_DEF("cbc(des3_ede)", "cbc-des3_ede-gk6323", DES3_EDE_BLOCK_SIZE,
			DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE, 0,
			mc_setkey_des, MC_ALG_TDES, MC_CBC),
	MC_SKCIPHER_DEF("cfb(des3_ede)", "cfb-des3_ede-gk6323", 1,
			DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE,
			DES3_EDE_BLOCK_SIZE, mc_setkey_des, MC_ALG_TDES, MC_CFB),
	MC_SKCIPHER_DEF("ofb(des3_ede)", "ofb-des3_ede-gk6323", 1,
			DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE,
			DES3_EDE_BLOCK_SIZE, mc_setkey_des, MC_ALG_TDES, MC_OFB),
#ifdef CONFIG_CRYPTO_USER_API_ENABLE_OBSOLETE
	MC_SKCIPHER_DEF("ecb(des)", "ecb-des-gk6323", DES_BLOCK_SIZE,
			DES_KEY_SIZE, DES_KEY_SIZE, 0, 0,
			mc_setkey_des, MC_ALG_DES, MC_ECB),
	MC_SKCIPHER_DEF("cbc(des)", "cbc-des-gk6323", DES_BLOCK_SIZE,
			DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, 0,
			mc_setkey_des, MC_ALG_DES, MC_CBC),
	MC_SKCIPHER_DEF("cfb(des)", "cfb-des-gk6323", 1,
			DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, DES_BLOCK_SIZE,
			mc_setkey_des, MC_ALG_DES, MC_CFB),
	MC_SKCIPHER_DEF("ofb(des)", "ofb-des-gk6323", 1,
			DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, DES_BLOCK_SIZE,
			mc_setkey_des, MC_ALG_DES, MC_OFB),
#endif
};

static void mc_unregister_ciphers(struct mc_dev *mc, unsigned int count)
{
	while (count--)
		crypto_engine_unregister_skcipher(&mc->ciphers[count].eng);
}

int mc_register_ciphers(struct mc_dev *mc)
{
	unsigned int i;
	int ret;

	mc->ciphers = kmemdup(mc_ciphers, sizeof(mc_ciphers), GFP_KERNEL);
	if (!mc->ciphers)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mc_ciphers); i++) {
		struct mc_skcipher_alg *desc = &mc->ciphers[i];

		desc->mc = mc_alg_get(mc);
		ret = crypto_engine_register_skcipher(&desc->eng);
		if (ret) {
			mc_alg_put(&desc->mc);
			mc_unregister_ciphers(mc, i);
			return ret;
		}
	}
	return 0;
}

void mc_unregister_all_ciphers(struct mc_dev *mc)
{
	mc_unregister_ciphers(mc, ARRAY_SIZE(mc_ciphers));
}
