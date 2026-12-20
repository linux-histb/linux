// SPDX-License-Identifier: GPL-2.0-only
/* Goke GK6323V100C non-secure Multicipher DMA engine. */

#include <crypto/aes.h>
#include <crypto/engine.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/unaligned.h>

/* Reserve channel 1 of each engine. Channel zero has no descriptor ring. */
#define MC_KEY(n)		(0x120 + (n) * 4)
#define MC_KEY_BANK		0x290
#define MC_SEC_CFG		0x304
#define MC_SEC_CH0_ONLY		0x00010001
#define MC_VERSION		0x308
#define MC_VERSION_V2		0x20170928
#define MC_ERROR		0x320
#define MC_HASH_DATA		0x348
#define MC_HASH_INDEX		0x34c
#define MC_SYM_CLAIM		0x390
#define MC_SYM_BUSY		0x394
#define MC_HASH_OWNER		0x3a0
#define MC_HASH_OWNER_MASK	GENMASK(3, 2)
#define MC_HASH_OWNER_NS	BIT(2)
#define MC_SEC_ID_A		0x3a4
#define MC_SEC_ID_B		0x3a8
#define MC_SEC_ID_CH0_ONLY	0x00000001
#define MC_SYM_IRQ		0x404
#define MC_SYM_ENABLE		0x408
#define MC_SYM_CLEAR		0x40c
#define MC_SYM_DONE		BIT(9)
#define MC_READ_BYPASS		0x410
#define MC_WRITE_BYPASS		0x414
#define MC_SYM_CTRL		0x480
#define MC_SYM_IN		0x484
#define MC_SYM_IN_ADDR		0x488
#define MC_SYM_OUT		0x4b0
#define MC_SYM_OUT_ADDR		0x4b4
#define MC_SYM_IN_HIGH		0x4e0
#define MC_SYM_OUT_HIGH		0x4f0
#define MC_KEY_SLOT		0x4f8
#define MC_HASH_IRQ		0x804
#define MC_HASH_ENABLE		0x808
#define MC_HASH_CLEAR		0x80c
#define MC_HASH_DONE		BIT(19)
#define MC_HASH_BYPASS		0x810
#define MC_HASH_CTRL		0x880
#define MC_HASH_IN		0x884
#define MC_HASH_ADDR		0x888
#define MC_HASH_HIGH		0x8a0

#define MC_IRQ_NS		BIT(31)
#define MC_PHYSICAL		(BIT(16) | BIT(0))
#define MC_RING_SIZE		127
#define MC_DEPTH		GENMASK(30, 24)
#define MC_WPTR			GENMASK(22, 16)
#define MC_RPTR			GENMASK(14, 8)
#define MC_THRESHOLD		GENMASK(6, 0)
#define MC_FIRST		BIT(8)
#define MC_LAST			BIT(9)
#define MC_MODE			GENMASK(3, 1)
#define MC_AES			BIT(5)
#define MC_DECRYPT		BIT(7)
#define MC_KEY_SIZE		GENMASK(11, 10)
#define MC_SHA256		BIT(2)
#define MC_TIMEOUT_MS		250
#define MC_PRIORITY		200

enum mc_mode {
	MC_ECB = 0,
	MC_CBC = 1,
	MC_CTR = 4,
};

struct mc_input {
	__le32 flags;
	__le32 high;
	__le32 addr;
	__le32 len;
	u8 iv[AES_BLOCK_SIZE];
};

struct mc_output {
	__le32 flags;
	__le32 addr;
	__le32 len;
	__le32 reserved;
	__le32 high;
	__le32 unused[3];
};

struct mc_hash_input {
	__le32 flags;
	__le32 addr;
	__le32 len;
	__le32 high;
};

/* Keep every ring page aligned, with the last slot unused. */
struct mc_dma {
	struct mc_input in[128];
	struct mc_output out[128];
	struct mc_hash_input hash[256];
	u8 src[SZ_4K];
	u8 dst[SZ_4K];
};

struct mc_dev {
	void __iomem *base;
	struct reset_control *reset;
	struct crypto_engine *engine;
	struct mc_dma *dma;
	dma_addr_t addr;
	struct completion sym_done;
	struct completion hash_done;
	int irq;
	bool failed;
	bool stopping;
};

struct mc_key {
	u8 bytes[AES_MAX_KEY_SIZE];
	u32 len;
};

struct mc_hash_state {
	u64 count;
	u32 words[16];
	u8 tail[SHA256_BLOCK_SIZE];
};

struct mc_hash_req {
	struct mc_hash_state state;
	bool final;
};

/* The SoC has a single engine. Serialize submission against driver removal. */
static DEFINE_SPINLOCK(mc_lock);
static struct mc_dev *mc_device;

static void mc_clear(struct mc_dev *mc, u32 reg, u32 bits)
{
	writel(readl(mc->base + reg) & ~bits, mc->base + reg);
}

static irqreturn_t mc_irq(int irq, void *data)
{
	struct mc_dev *mc = data;
	irqreturn_t ret = IRQ_NONE;

	if (readl(mc->base + MC_SYM_IRQ) & MC_SYM_DONE) {
		writel(MC_SYM_DONE, mc->base + MC_SYM_CLEAR);
		complete(&mc->sym_done);
		ret = IRQ_HANDLED;
	}
	if (readl(mc->base + MC_HASH_IRQ) & MC_HASH_DONE) {
		writel(MC_HASH_DONE, mc->base + MC_HASH_CLEAR);
		complete(&mc->hash_done);
		ret = IRQ_HANDLED;
	}
	return ret;
}

static void mc_fail(struct mc_dev *mc)
{
	/* Mask interrupts and drain any running handler before asserting reset. */
	mc->failed = true;
	writel(0, mc->base + MC_SYM_ENABLE);
	writel(0, mc->base + MC_HASH_ENABLE);
	synchronize_irq(mc->irq);
	reset_control_assert(mc->reset);
}

static int mc_wait(struct mc_dev *mc, struct completion *done)
{
	if (!wait_for_completion_timeout(done, msecs_to_jiffies(MC_TIMEOUT_MS))) {
		mc_fail(mc);
		return -ETIMEDOUT;
	}
	dma_rmb();
	if (readl(mc->base + MC_ERROR)) {
		mc_fail(mc);
		return -EIO;
	}
	return 0;
}

static bool mc_ring_ready(u32 ring)
{
	return FIELD_GET(MC_WPTR, ring) < MC_RING_SIZE &&
	       FIELD_GET(MC_RPTR, ring) == FIELD_GET(MC_WPTR, ring);
}

static u32 mc_next(u32 ring)
{
	u32 next = (FIELD_GET(MC_WPTR, ring) + 1) % MC_RING_SIZE;

	return FIELD_PREP(MC_DEPTH, MC_RING_SIZE) | FIELD_PREP(MC_WPTR, next) |
	       FIELD_PREP(MC_THRESHOLD, 1);
}

static int mc_sym_run(struct mc_dev *mc, u32 len, const u8 *iv)
{
	u32 in = readl(mc->base + MC_SYM_IN);
	u32 out = readl(mc->base + MC_SYM_OUT);
	struct mc_input *src = &mc->dma->in[FIELD_GET(MC_WPTR, in)];
	struct mc_output *dst = &mc->dma->out[FIELD_GET(MC_WPTR, out)];
	int ret;

	if (!mc_ring_ready(in) || !mc_ring_ready(out))
		return -EBUSY;
	src->flags = cpu_to_le32(MC_FIRST | MC_LAST);
	src->addr = cpu_to_le32(mc->addr + offsetof(struct mc_dma, src));
	src->len = cpu_to_le32(len);
	if (iv)
		memcpy(src->iv, iv, AES_BLOCK_SIZE);
	dst->flags = cpu_to_le32(MC_LAST);
	dst->addr = cpu_to_le32(mc->addr + offsetof(struct mc_dma, dst));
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

static void mc_load_key(struct mc_dev *mc, const u8 *key)
{
	unsigned int i;

	writel(0, mc->base + MC_KEY_BANK);
	for (i = 0; i < AES_MAX_KEY_SIZE / sizeof(u32); i++)
		writel(key ? get_unaligned_le32(key + 4 * i) : 0, mc->base + MC_KEY(i));
}

static int mc_setkey(struct crypto_skcipher *tfm, const u8 *key, unsigned int len)
{
	struct mc_key *ctx = crypto_skcipher_ctx(tfm);

	if (aes_check_keylen(len))
		return -EINVAL;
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

static int mc_crypt(struct skcipher_request *req, u32 mode, bool decrypt)
{
	struct mc_key *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	u32 *ctrl = skcipher_request_ctx(req);
	unsigned long flags;
	int ret = -ENODEV;

	if (!req->cryptlen)
		return 0;
	if (mode != MC_CTR && !IS_ALIGNED(req->cryptlen, AES_BLOCK_SIZE))
		return -EINVAL;

	*ctrl = MC_AES | FIELD_PREP(MC_MODE, mode) |
		FIELD_PREP(MC_KEY_SIZE, (ctx->len - AES_MIN_KEY_SIZE) / 8);
	if (decrypt)
		*ctrl |= MC_DECRYPT;

	spin_lock_irqsave(&mc_lock, flags);
	if (mc_device && !mc_device->stopping)
		ret = crypto_transfer_skcipher_request_to_engine(mc_device->engine, req);
	spin_unlock_irqrestore(&mc_lock, flags);
	return ret;
}

static int mc_ecb_encrypt(struct skcipher_request *req)
{
	return mc_crypt(req, MC_ECB, false);
}

static int mc_ecb_decrypt(struct skcipher_request *req)
{
	return mc_crypt(req, MC_ECB, true);
}

static int mc_cbc_encrypt(struct skcipher_request *req)
{
	return mc_crypt(req, MC_CBC, false);
}

static int mc_cbc_decrypt(struct skcipher_request *req)
{
	return mc_crypt(req, MC_CBC, true);
}

static int mc_ctr_crypt(struct skcipher_request *req)
{
	return mc_crypt(req, MC_CTR, false);
}

static int mc_skcipher_do(struct crypto_engine *engine, struct skcipher_request *req)
{
	struct mc_key *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	u32 ctrl = *(u32 *)skcipher_request_ctx(req);
	u32 mode = FIELD_GET(MC_MODE, ctrl);
	struct mc_dev *mc = mc_device;
	struct mc_dma *dma = mc->dma;
	unsigned int off = 0;
	int ret = -EIO;

	if (mc->failed || READ_ONCE(mc->stopping))
		goto done;

	mc_load_key(mc, ctx->bytes);
	writel(ctrl, mc->base + MC_SYM_CTRL);

	while (off < req->cryptlen) {
		unsigned int len = min_t(unsigned int, req->cryptlen - off, sizeof(dma->src));
		unsigned int size = ALIGN(len, AES_BLOCK_SIZE);
		const u8 *last;

		memcpy_from_sglist(dma->src, req->src, off, len);
		memset(dma->src + len, 0, size - len);
		ret = mc_sym_run(mc, size, mode == MC_ECB ? NULL : req->iv);
		if (ret)
			break;
		if (mode == MC_CBC) {
			last = ctrl & MC_DECRYPT ? dma->src : dma->dst;
			memcpy(req->iv, last + len - AES_BLOCK_SIZE, AES_BLOCK_SIZE);
		} else if (mode == MC_CTR) {
			for (unsigned int i = 0; i < size; i += AES_BLOCK_SIZE)
				crypto_inc(req->iv, AES_BLOCK_SIZE);
		}
		memcpy_to_sglist(req->dst, off, dma->dst, len);
		off += len;
	}
	if (!mc->failed)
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

static int mc_hash_run(struct mc_dev *mc, struct mc_hash_state *s, u32 len, bool sha256)
{
	u32 ring = readl(mc->base + MC_HASH_IN);
	struct mc_hash_input *desc = &mc->dma->hash[FIELD_GET(MC_WPTR, ring)];
	unsigned int i;
	int ret;

	if (!mc_ring_ready(ring))
		return -EBUSY;
	writel(sha256 ? MC_SHA256 : 0, mc->base + MC_HASH_CTRL);
	for (i = 0; i < ARRAY_SIZE(s->words); i++) {
		writel(i, mc->base + MC_HASH_INDEX);
		writel(s->words[i], mc->base + MC_HASH_DATA);
	}

	desc->flags = cpu_to_le32(MC_FIRST | MC_LAST);
	desc->addr = cpu_to_le32(mc->addr + offsetof(struct mc_dma, src));
	desc->len = cpu_to_le32(len);
	reinit_completion(&mc->hash_done);
	dma_wmb();
	writel(mc_next(ring), mc->base + MC_HASH_IN);
	ret = mc_wait(mc, &mc->hash_done);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(s->words); i++) {
		writel(i, mc->base + MC_HASH_INDEX);
		s->words[i] = readl(mc->base + MC_HASH_DATA);
		writel(0, mc->base + MC_HASH_DATA);
	}
	return 0;
}

static void mc_hash_start(struct mc_hash_state *s, bool sha256)
{
	static const u32 initial1[] = {
		SHA1_H0, SHA1_H1, SHA1_H2, SHA1_H3, SHA1_H4,
	};
	static const u32 initial256[] = {
		SHA256_H0, SHA256_H1, SHA256_H2, SHA256_H3,
		SHA256_H4, SHA256_H5, SHA256_H6, SHA256_H7,
	};
	unsigned int i;

	memset(s, 0, sizeof(*s));
	/* The indexed register takes the digest byte stream in bus order. */
	if (sha256) {
		for (i = 0; i < ARRAY_SIZE(initial256); i++)
			s->words[i] = swab32(initial256[i]);
	} else {
		for (i = 0; i < ARRAY_SIZE(initial1); i++)
			s->words[i] = swab32(initial1[i]);
	}
}

static int mc_hash_init(struct ahash_request *req)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);

	mc_hash_start(&rctx->state, crypto_ahash_digestsize(crypto_ahash_reqtfm(req)) ==
		      SHA256_DIGEST_SIZE);
	return 0;
}

static int mc_hash_export(struct ahash_request *req, void *out)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);

	memcpy(out, &rctx->state, sizeof(rctx->state));
	return 0;
}

static int mc_hash_import(struct ahash_request *req, const void *in)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);

	memcpy(&rctx->state, in, sizeof(rctx->state));
	return 0;
}

static int mc_hash_enqueue(struct ahash_request *req, bool final)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);
	unsigned long flags;
	int ret = -ENODEV;

	if (rctx->state.count > (U64_MAX >> 3) - req->nbytes)
		return -EOVERFLOW;
	rctx->final = final;
	spin_lock_irqsave(&mc_lock, flags);
	if (mc_device && !mc_device->stopping)
		ret = crypto_transfer_hash_request_to_engine(mc_device->engine, req);
	spin_unlock_irqrestore(&mc_lock, flags);
	return ret;
}

static int mc_hash_update(struct ahash_request *req)
{
	return mc_hash_enqueue(req, false);
}

static int mc_hash_finup(struct ahash_request *req)
{
	return mc_hash_enqueue(req, true);
}

static int mc_hash_digest(struct ahash_request *req)
{
	mc_hash_init(req);
	return mc_hash_finup(req);
}

static unsigned int mc_pad(u8 *buf, unsigned int used, u64 count)
{
	unsigned int size = ALIGN(used + 1 + sizeof(u64), SHA256_BLOCK_SIZE);

	buf[used++] = 0x80;
	memset(buf + used, 0, size - used);
	put_unaligned_be64(count << 3, buf + size - sizeof(u64));
	return size;
}

static int mc_hash_do(struct crypto_engine *engine, struct ahash_request *req)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);
	struct mc_hash_state *s = &rctx->state;
	unsigned int digest = crypto_ahash_digestsize(crypto_ahash_reqtfm(req));
	bool sha256 = digest == SHA256_DIGEST_SIZE;
	struct mc_dev *mc = mc_device;
	u8 *buf = mc->dma->src;
	unsigned int used = s->count % SHA256_BLOCK_SIZE;
	unsigned int off = 0;
	int ret = -EIO;

	if (mc->failed || READ_ONCE(mc->stopping))
		goto done;

	memcpy(buf, s->tail, used);
	s->count += req->nbytes;
	ret = 0;
	while (off < req->nbytes) {
		unsigned int len = min_t(unsigned int, req->nbytes - off, SZ_4K - used);
		unsigned int blocks;

		if (ahash_request_isvirt(req))
			memcpy(buf + used, req->svirt + off, len);
		else
			memcpy_from_sglist(buf + used, req->src, off, len);
		off += len;
		used += len;
		blocks = round_down(used, SHA256_BLOCK_SIZE);
		if (!blocks)
			break;

		ret = mc_hash_run(mc, s, blocks, sha256);
		if (ret)
			goto wipe;
		used -= blocks;
		memmove(buf, buf + blocks, used);
	}

	if (rctx->final) {
		ret = mc_hash_run(mc, s, mc_pad(buf, used, s->count), sha256);
		if (!ret)
			memcpy(req->result, s->words, digest);
		memzero_explicit(s, sizeof(*s));
	} else {
		memset(s->tail, 0, sizeof(s->tail));
		memcpy(s->tail, buf, used);
	}
wipe:
	memzero_explicit(buf, SZ_4K);
done:
	local_bh_disable();
	crypto_finalize_hash_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int mc_hash_one(struct crypto_engine *engine, void *areq)
{
	return mc_hash_do(engine, ahash_request_cast(areq));
}

static struct skcipher_engine_alg mc_ciphers[] = {
	{
		.base = {
			.base = {
				.cra_name = "ecb(aes)",
				.cra_driver_name = "ecb-aes-gk6323",
				.cra_priority = MC_PRIORITY,
				.cra_flags = CRYPTO_ALG_ASYNC,
				.cra_blocksize = AES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mc_key),
				.cra_module = THIS_MODULE,
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.init = mc_skcipher_init,
			.setkey = mc_setkey,
			.encrypt = mc_ecb_encrypt,
			.decrypt = mc_ecb_decrypt,
		},
		.op.do_one_request = mc_skcipher_one,
	},
	{
		.base = {
			.base = {
				.cra_name = "cbc(aes)",
				.cra_driver_name = "cbc-aes-gk6323",
				.cra_priority = MC_PRIORITY,
				.cra_flags = CRYPTO_ALG_ASYNC,
				.cra_blocksize = AES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mc_key),
				.cra_module = THIS_MODULE,
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
			.init = mc_skcipher_init,
			.setkey = mc_setkey,
			.encrypt = mc_cbc_encrypt,
			.decrypt = mc_cbc_decrypt,
		},
		.op.do_one_request = mc_skcipher_one,
	},
	{
		.base = {
			.base = {
				.cra_name = "ctr(aes)",
				.cra_driver_name = "ctr-aes-gk6323",
				.cra_priority = MC_PRIORITY,
				.cra_flags = CRYPTO_ALG_ASYNC,
				.cra_blocksize = 1,
				.cra_ctxsize = sizeof(struct mc_key),
				.cra_module = THIS_MODULE,
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
			.chunksize = AES_BLOCK_SIZE,
			.init = mc_skcipher_init,
			.setkey = mc_setkey,
			.encrypt = mc_ctr_crypt,
			.decrypt = mc_ctr_crypt,
		},
		.op.do_one_request = mc_skcipher_one,
	},
};

static struct ahash_engine_alg mc_hashes[] = {
	{
		.base = {
			.halg = {
				.base = {
					.cra_name = "sha1",
					.cra_driver_name = "sha1-gk6323",
					.cra_priority = MC_PRIORITY,
					.cra_flags = CRYPTO_ALG_ASYNC |
						     CRYPTO_ALG_REQ_VIRT |
						     CRYPTO_ALG_NO_FALLBACK,
					.cra_blocksize = SHA1_BLOCK_SIZE,
					.cra_reqsize = sizeof(struct mc_hash_req),
					.cra_module = THIS_MODULE,
				},
				.digestsize = SHA1_DIGEST_SIZE,
				.statesize = sizeof(struct mc_hash_state),
			},
			.init = mc_hash_init,
			.update = mc_hash_update,
			.finup = mc_hash_finup,
			.digest = mc_hash_digest,
			.export = mc_hash_export,
			.import = mc_hash_import,
		},
		.op.do_one_request = mc_hash_one,
	},
	{
		.base = {
			.halg = {
				.base = {
					.cra_name = "sha256",
					.cra_driver_name = "sha256-gk6323",
					.cra_priority = MC_PRIORITY,
					.cra_flags = CRYPTO_ALG_ASYNC |
						     CRYPTO_ALG_REQ_VIRT |
						     CRYPTO_ALG_NO_FALLBACK,
					.cra_blocksize = SHA256_BLOCK_SIZE,
					.cra_reqsize = sizeof(struct mc_hash_req),
					.cra_module = THIS_MODULE,
				},
				.digestsize = SHA256_DIGEST_SIZE,
				.statesize = sizeof(struct mc_hash_state),
			},
			.init = mc_hash_init,
			.update = mc_hash_update,
			.finup = mc_hash_finup,
			.digest = mc_hash_digest,
			.export = mc_hash_export,
			.import = mc_hash_import,
		},
		.op.do_one_request = mc_hash_one,
	},
};

/* Check DMA addressing and register byte order before exposing any algorithms. */
static int mc_selftest(struct mc_dev *mc)
{
	static const u8 aes_zero[AES_BLOCK_SIZE] = {
		0x66, 0xe9, 0x4b, 0xd4, 0xef, 0x8a, 0x2c, 0x3b,
		0x88, 0x4c, 0xfa, 0x59, 0xca, 0x34, 0x2b, 0x2e,
	};
	static const u8 sha256_abc[SHA256_DIGEST_SIZE] = {
		0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
		0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
		0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
		0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
	};
	static const u8 sha1_abc[SHA1_DIGEST_SIZE] = {
		0xa9, 0x99, 0x3e, 0x36, 0x47, 0x06, 0x81, 0x6a,
		0xba, 0x3e, 0x25, 0x71, 0x78, 0x50, 0xc2, 0x6c,
		0x9c, 0xd0, 0xd8, 0x9d,
	};
	static const u8 input[AES_BLOCK_SIZE] = {
		0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
		0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
	};
	static const u8 key192[AES_MAX_KEY_SIZE] = {
		0x8e, 0x73, 0xb0, 0xf7, 0xda, 0x0e, 0x64, 0x52,
		0xc8, 0x10, 0xf3, 0x2b, 0x80, 0x90, 0x79, 0xe5,
		0x62, 0xf8, 0xea, 0xd2, 0x52, 0x2c, 0x6b, 0x7b,
	};
	static const u8 key256[AES_MAX_KEY_SIZE] = {
		0x60, 0x3d, 0xeb, 0x10, 0x15, 0xca, 0x71, 0xbe,
		0x2b, 0x73, 0xae, 0xf0, 0x85, 0x7d, 0x77, 0x81,
		0x1f, 0x35, 0x2c, 0x07, 0x3b, 0x61, 0x08, 0xd7,
		0x2d, 0x98, 0x10, 0xa3, 0x09, 0x14, 0xdf, 0xf4,
	};
	static const u8 iv[AES_BLOCK_SIZE] = {
		0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
	};
	static const u8 counter[AES_BLOCK_SIZE] = {
		0xf0, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7,
		0xf8, 0xf9, 0xfa, 0xfb, 0xfc, 0xfd, 0xfe, 0xff,
	};
	static const u8 cbc192[AES_BLOCK_SIZE] = {
		0x4f, 0x02, 0x1d, 0xb2, 0x43, 0xbc, 0x63, 0x3d,
		0x71, 0x78, 0x18, 0x3a, 0x9f, 0xa0, 0x71, 0xe8,
	};
	static const u8 ctr256[AES_BLOCK_SIZE] = {
		0x60, 0x1e, 0xc3, 0x13, 0x77, 0x57, 0x89, 0xa5,
		0xb7, 0xa7, 0xf5, 0x04, 0xbb, 0xf3, 0xd2, 0x28,
	};
	struct mc_hash_state s;
	struct mc_dma *dma = mc->dma;
	unsigned int len;
	int ret;

	mc_load_key(mc, NULL);
	writel(MC_AES, mc->base + MC_SYM_CTRL);
	ret = mc_sym_run(mc, AES_BLOCK_SIZE, NULL);
	if (ret || memcmp(dma->dst, aes_zero, sizeof(aes_zero)))
		return ret ?: -EIO;

	/* NIST SP 800-38A F.2.4 and F.5.5, first block. */
	mc_load_key(mc, key192);
	writel(MC_AES | MC_DECRYPT | FIELD_PREP(MC_MODE, MC_CBC) |
	       FIELD_PREP(MC_KEY_SIZE, 1), mc->base + MC_SYM_CTRL);
	memcpy(dma->src, cbc192, sizeof(cbc192));
	ret = mc_sym_run(mc, AES_BLOCK_SIZE, iv);
	if (ret || memcmp(dma->dst, input, sizeof(input)))
		return ret ?: -EIO;

	mc_load_key(mc, key256);
	writel(MC_AES | FIELD_PREP(MC_MODE, MC_CTR) |
	       FIELD_PREP(MC_KEY_SIZE, 2), mc->base + MC_SYM_CTRL);
	memcpy(dma->src, input, sizeof(input));
	ret = mc_sym_run(mc, AES_BLOCK_SIZE, counter);
	if (ret || memcmp(dma->dst, ctr256, sizeof(ctr256)))
		return ret ?: -EIO;
	mc_load_key(mc, NULL);

	memcpy(dma->src, "abc", 3);
	len = mc_pad(dma->src, 3, 3);
	mc_hash_start(&s, true);
	ret = mc_hash_run(mc, &s, len, true);
	if (ret || memcmp(s.words, sha256_abc, sizeof(sha256_abc)))
		return ret ?: -EIO;

	mc_hash_start(&s, false);
	ret = mc_hash_run(mc, &s, len, false);
	if (ret || memcmp(s.words, sha1_abc, sizeof(sha1_abc)))
		return ret ?: -EIO;
	return 0;
}

static void mc_shutdown(void *arg)
{
	struct mc_dev *mc = arg;

	if (!mc->failed) {
		writel(0, mc->base + MC_SYM_ENABLE);
		writel(0, mc->base + MC_HASH_ENABLE);
		reset_control_assert(mc->reset);
	}
	memzero_explicit(mc->dma, sizeof(*mc->dma));
}

static int mc_hw_init(struct platform_device *pdev, struct mc_dev *mc)
{
	struct device *dev = &pdev->dev;
	void __iomem *base = mc->base;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	mc->irq = irq;
	ret = reset_control_deassert(mc->reset);
	if (ret)
		return ret;
	if (readl(base + MC_VERSION) != MC_VERSION_V2)
		return dev_err_probe(dev, -ENODEV, "unexpected Multicipher version\n");

	/* The reset line covers both engines. Never reset a busy block. */
	if (readl(base + MC_SYM_BUSY) || readl(base + MC_SYM_CLAIM) ||
	    readl(base + MC_HASH_OWNER))
		return dev_err_probe(dev, -EBUSY, "channels in use by firmware\n");

	ret = reset_control_assert(mc->reset);
	if (ret)
		return ret;
	udelay(2);
	ret = reset_control_deassert(mc->reset);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mc_shutdown, mc);
	if (ret)
		return ret;

	/* Assign channels 1..7 to normal world after pulsing the shared reset. */
	writel(MC_SEC_CH0_ONLY, base + MC_SEC_CFG);
	writel(MC_SEC_ID_CH0_ONLY, base + MC_SEC_ID_A);
	writel(MC_SEC_ID_CH0_ONLY, base + MC_SEC_ID_B);
	writel(BIT(1), base + MC_SYM_CLAIM);
	writel(MC_HASH_OWNER_NS, base + MC_HASH_OWNER);
	if (!(readl(base + MC_SYM_CLAIM) & BIT(1)) ||
	    (readl(base + MC_SYM_BUSY) & BIT(1)))
		return -EBUSY;

	/* Keep SMMU translation disabled on channel 1 for physical DMA. */
	mc_clear(mc, MC_READ_BYPASS, MC_PHYSICAL);
	mc_clear(mc, MC_WRITE_BYPASS, MC_PHYSICAL);
	mc_clear(mc, MC_HASH_BYPASS, MC_PHYSICAL);
	if ((readl(base + MC_READ_BYPASS) & MC_PHYSICAL) ||
	    (readl(base + MC_WRITE_BYPASS) & MC_PHYSICAL) ||
	    (readl(base + MC_HASH_BYPASS) & MC_PHYSICAL))
		return -EACCES;

	writel(FIELD_PREP(MC_DEPTH, MC_RING_SIZE), base + MC_SYM_IN);
	writel(FIELD_PREP(MC_DEPTH, MC_RING_SIZE), base + MC_SYM_OUT);
	writel(FIELD_PREP(MC_DEPTH, MC_RING_SIZE), base + MC_HASH_IN);
	writel(0, base + MC_SYM_IN_HIGH);
	writel(0, base + MC_SYM_OUT_HIGH);
	writel(0, base + MC_HASH_HIGH);
	writel(mc->addr + offsetof(struct mc_dma, in), base + MC_SYM_IN_ADDR);
	writel(mc->addr + offsetof(struct mc_dma, out), base + MC_SYM_OUT_ADDR);
	writel(mc->addr + offsetof(struct mc_dma, hash), base + MC_HASH_ADDR);
	writel(1, base + MC_KEY_SLOT);

	init_completion(&mc->sym_done);
	init_completion(&mc->hash_done);
	writel(MC_SYM_DONE, base + MC_SYM_CLEAR);
	writel(MC_HASH_DONE, base + MC_HASH_CLEAR);
	ret = devm_request_irq(dev, irq, mc_irq, 0, dev_name(dev), mc);
	if (ret)
		return ret;
	writel(MC_IRQ_NS | MC_SYM_DONE, base + MC_SYM_ENABLE);
	writel(MC_IRQ_NS | MC_HASH_DONE, base + MC_HASH_ENABLE);

	ret = mc_selftest(mc);
	if (ret)
		return dev_err_probe(dev, ret, "Multicipher DMA self-test failed\n");
	return 0;
}

static void mc_stop(struct mc_dev *mc)
{
	unsigned long flags;

	spin_lock_irqsave(&mc_lock, flags);
	WRITE_ONCE(mc->stopping, true);
	spin_unlock_irqrestore(&mc_lock, flags);
	crypto_engine_exit(mc->engine);
	spin_lock_irqsave(&mc_lock, flags);
	mc_device = NULL;
	spin_unlock_irqrestore(&mc_lock, flags);
}

static int mc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mc_dev *mc;
	struct clk *clk;
	int ret;

	mc = devm_kzalloc(dev, sizeof(*mc), GFP_KERNEL);
	if (!mc)
		return -ENOMEM;
	mc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mc->base))
		return PTR_ERR(mc->base);
	mc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(mc->reset))
		return dev_err_probe(dev, PTR_ERR(mc->reset), "cannot get reset\n");
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mc->dma = dmam_alloc_coherent(dev, sizeof(*mc->dma), &mc->addr, GFP_KERNEL);
	if (!mc->dma)
		return -ENOMEM;

	ret = mc_hw_init(pdev, mc);
	if (ret)
		return ret;
	mc->engine = crypto_engine_alloc_init(dev, false);
	if (!mc->engine)
		return -ENOMEM;
	ret = crypto_engine_start(mc->engine);
	if (ret)
		goto exit_engine;

	spin_lock_irq(&mc_lock);
	if (mc_device)
		ret = -EBUSY;
	else
		mc_device = mc;
	spin_unlock_irq(&mc_lock);
	if (ret)
		goto exit_engine;

	platform_set_drvdata(pdev, mc);
	ret = crypto_engine_register_skciphers(mc_ciphers, ARRAY_SIZE(mc_ciphers));
	if (ret)
		goto stop;
	ret = crypto_engine_register_ahashes(mc_hashes, ARRAY_SIZE(mc_hashes));
	if (ret)
		goto unregister;
	return 0;

unregister:
	crypto_engine_unregister_skciphers(mc_ciphers, ARRAY_SIZE(mc_ciphers));
stop:
	mc_stop(mc);
	return ret;

exit_engine:
	crypto_engine_exit(mc->engine);
	return ret;
}

static void mc_remove(struct platform_device *pdev)
{
	crypto_engine_unregister_ahashes(mc_hashes, ARRAY_SIZE(mc_hashes));
	crypto_engine_unregister_skciphers(mc_ciphers, ARRAY_SIZE(mc_ciphers));
	mc_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id mc_of_match[] = {
	{ .compatible = "goke,gk6323v100c-multicipher" },
	{ }
};
MODULE_DEVICE_TABLE(of, mc_of_match);

static struct platform_driver mc_driver = {
	.probe = mc_probe,
	.remove = mc_remove,
	.driver = {
		.name = "gk6323-multicipher",
		.of_match_table = mc_of_match,
	},
};
module_platform_driver(mc_driver);

MODULE_DESCRIPTION("Goke GK6323V100C Multicipher DMA accelerator");
MODULE_LICENSE("GPL");
