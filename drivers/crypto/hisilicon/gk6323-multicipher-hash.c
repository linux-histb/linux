// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Multicipher hash (SHA-1 / SHA-2 / SM3) algorithms.
 */
#include <crypto/engine.h>
#include <crypto/internal/hash.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <crypto/sm3.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "gk6323-multicipher-internal.h"

struct mc_hash_req {
	struct mc_hash_state state;
	bool final;
};

struct mc_hash_alg {
	struct ahash_engine_alg eng;
	struct mc_dev *mc;
	enum mc_hash_id id;
};

int mc_hash_run(struct mc_dev *mc, struct mc_hash_state *s, u32 len,
		enum mc_hash_id id)
{
	u32 ring = readl(mc->base + MC_HASH_IN);
	struct mc_hash_input *desc = &mc->dma->hash[FIELD_GET(MC_WPTR, ring)];
	unsigned int i;
	int ret;

	if (!mc_ring_ready(ring))
		return -EBUSY;
	writel(FIELD_PREP(MC_HASH_ALG, id), mc->base + MC_HASH_CTRL);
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

void mc_hash_start(struct mc_hash_state *s, enum mc_hash_id id)
{
	static const u32 iv_sha1[] = {
		SHA1_H0, SHA1_H1, SHA1_H2, SHA1_H3, SHA1_H4,
	};
	static const u32 iv_sha224[] = {
		SHA224_H0, SHA224_H1, SHA224_H2, SHA224_H3,
		SHA224_H4, SHA224_H5, SHA224_H6, SHA224_H7,
	};
	static const u32 iv_sha256[] = {
		SHA256_H0, SHA256_H1, SHA256_H2, SHA256_H3,
		SHA256_H4, SHA256_H5, SHA256_H6, SHA256_H7,
	};
	static const u32 iv_sm3[] = {
		SM3_IVA, SM3_IVB, SM3_IVC, SM3_IVD,
		SM3_IVE, SM3_IVF, SM3_IVG, SM3_IVH,
	};
	static const u64 iv_sha384[] = {
		SHA384_H0, SHA384_H1, SHA384_H2, SHA384_H3,
		SHA384_H4, SHA384_H5, SHA384_H6, SHA384_H7,
	};
	static const u64 iv_sha512[] = {
		SHA512_H0, SHA512_H1, SHA512_H2, SHA512_H3,
		SHA512_H4, SHA512_H5, SHA512_H6, SHA512_H7,
	};
	unsigned int i;

	memset(s, 0, sizeof(*s));
	/* The indexed register takes the digest byte stream in bus order. */
	switch (id) {
	case MC_HASH_SHA1:
		for (i = 0; i < ARRAY_SIZE(iv_sha1); i++)
			s->words[i] = swab32(iv_sha1[i]);
		break;
	case MC_HASH_SHA224:
		for (i = 0; i < ARRAY_SIZE(iv_sha224); i++)
			s->words[i] = swab32(iv_sha224[i]);
		break;
	case MC_HASH_SHA256:
		for (i = 0; i < ARRAY_SIZE(iv_sha256); i++)
			s->words[i] = swab32(iv_sha256[i]);
		break;
	case MC_HASH_SM3:
		for (i = 0; i < ARRAY_SIZE(iv_sm3); i++)
			s->words[i] = swab32(iv_sm3[i]);
		break;
	case MC_HASH_SHA384:
		for (i = 0; i < ARRAY_SIZE(iv_sha384); i++)
			put_unaligned_be64(iv_sha384[i], (u8 *)&s->words[2 * i]);
		break;
	case MC_HASH_SHA512:
		for (i = 0; i < ARRAY_SIZE(iv_sha512); i++)
			put_unaligned_be64(iv_sha512[i], (u8 *)&s->words[2 * i]);
		break;
	}
}

static const struct mc_hash_alg *mc_hash_alg_of(struct ahash_request *req)
{
	struct ahash_alg *alg = crypto_ahash_alg(crypto_ahash_reqtfm(req));
	struct ahash_engine_alg *eng =
		container_of(alg, struct ahash_engine_alg, base);

	return container_of(eng, struct mc_hash_alg, eng);
}

static int mc_hash_init(struct ahash_request *req)
{
	struct mc_hash_req *rctx = ahash_request_ctx(req);

	mc_hash_start(&rctx->state, mc_hash_alg_of(req)->id);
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
	struct mc_dev *mc = mc_hash_alg_of(req)->mc;
	unsigned long flags;
	int ret = -ENODEV;

	if (rctx->state.count > (U64_MAX >> 3) - req->nbytes)
		return -EOVERFLOW;
	rctx->final = final;
	spin_lock_irqsave(&mc_lock, flags);
	if (mc_can_submit(mc))
		ret = crypto_transfer_hash_request_to_engine(mc->engine, req);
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

unsigned int mc_pad(u8 *buf, unsigned int used, u64 count,
		    unsigned int block_size)
{
	unsigned int len_bytes = block_size == SHA512_BLOCK_SIZE ? 16 : 8;
	unsigned int size = ALIGN(used + 1 + len_bytes, block_size);

	buf[used++] = 0x80;
	memset(buf + used, 0, size - used);
	if (len_bytes == 16)
		put_unaligned_be64(count >> 61, buf + size - 16);
	put_unaligned_be64(count << 3, buf + size - sizeof(u64));
	return size;
}

static int mc_hash_do(struct crypto_engine *engine, struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct mc_hash_req *rctx = ahash_request_ctx(req);
	struct mc_hash_state *s = &rctx->state;
	const struct mc_hash_alg *desc = mc_hash_alg_of(req);
	unsigned int bs = crypto_tfm_alg_blocksize(crypto_ahash_tfm(tfm));
	unsigned int digest = crypto_ahash_digestsize(tfm);
	struct mc_dev *mc = desc->mc;
	enum mc_hash_id id = desc->id;
	unsigned int used = s->count % bs;
	unsigned int off = 0;
	u8 *buf;
	int ret;

	guard(rwsem_read)(&mc->op_rwsem);
	ret = mc_prepare_request(mc);
	if (ret)
		goto done;

	buf = mc->dma->src;
	memcpy(buf, s->tail, used);
	s->count += req->nbytes;
	while (off < req->nbytes) {
		unsigned int len = min_t(unsigned int, req->nbytes - off, SZ_4K - used);
		unsigned int blocks;

		if (mc_hw_stopping(mc)) {
			ret = -ESHUTDOWN;
			goto wipe;
		}

		if (ahash_request_isvirt(req))
			memcpy(buf + used, req->svirt + off, len);
		else
			memcpy_from_sglist(buf + used, req->src, off, len);
		off += len;
		used += len;
		blocks = round_down(used, bs);
		if (!blocks)
			break;

		ret = mc_hash_run(mc, s, blocks, id);
		if (ret)
			goto wipe;
		used -= blocks;
		memmove(buf, buf + blocks, used);
	}

	if (mc_hw_stopping(mc)) {
		ret = -ESHUTDOWN;
		goto wipe;
	}

	if (rctx->final) {
		ret = mc_hash_run(mc, s, mc_pad(buf, used, s->count, bs), id);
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

static void mc_hash_destroy(struct crypto_alg *alg)
{
	struct mc_hash_alg *desc = container_of(alg, struct mc_hash_alg, eng.base.halg.base);

	mc_alg_put(&desc->mc);
}

#define MC_HASH_DEF(_name, _drv, _bs, _dig, _id) \
{ \
	.eng = { \
		.base = { \
			.halg = { \
				.base = { \
					.cra_name = _name, \
					.cra_driver_name = _drv, \
					.cra_priority = MC_PRIORITY, \
					.cra_flags = CRYPTO_ALG_ASYNC | \
						     CRYPTO_ALG_REQ_VIRT | \
						     CRYPTO_ALG_NO_FALLBACK, \
					.cra_blocksize = _bs, \
					.cra_reqsize = sizeof(struct mc_hash_req), \
					.cra_module = THIS_MODULE, \
					.cra_destroy = mc_hash_destroy, \
				}, \
				.digestsize = _dig, \
				.statesize = sizeof(struct mc_hash_state), \
			}, \
			.init = mc_hash_init, \
			.update = mc_hash_update, \
			.finup = mc_hash_finup, \
			.digest = mc_hash_digest, \
			.export = mc_hash_export, \
			.import = mc_hash_import, \
		}, \
		.op.do_one_request = mc_hash_one, \
	}, \
	.id = _id, \
}

static const struct mc_hash_alg mc_hashes[] = {
	MC_HASH_DEF("sha1", "sha1-gk6323", SHA1_BLOCK_SIZE,
		    SHA1_DIGEST_SIZE, MC_HASH_SHA1),
	MC_HASH_DEF("sha224", "sha224-gk6323", SHA224_BLOCK_SIZE,
		    SHA224_DIGEST_SIZE, MC_HASH_SHA224),
	MC_HASH_DEF("sha256", "sha256-gk6323", SHA256_BLOCK_SIZE,
		    SHA256_DIGEST_SIZE, MC_HASH_SHA256),
	MC_HASH_DEF("sha384", "sha384-gk6323", SHA384_BLOCK_SIZE,
		    SHA384_DIGEST_SIZE, MC_HASH_SHA384),
	MC_HASH_DEF("sha512", "sha512-gk6323", SHA512_BLOCK_SIZE,
		    SHA512_DIGEST_SIZE, MC_HASH_SHA512),
	MC_HASH_DEF("sm3", "sm3-gk6323", SM3_BLOCK_SIZE,
		    SM3_DIGEST_SIZE, MC_HASH_SM3),
};

static void mc_unregister_hashes(struct mc_dev *mc, unsigned int count)
{
	while (count--)
		crypto_engine_unregister_ahash(&mc->hashes[count].eng);
}

int mc_register_hashes(struct mc_dev *mc)
{
	unsigned int i;
	int ret;

	mc->hashes = kmemdup(mc_hashes, sizeof(mc_hashes), GFP_KERNEL);
	if (!mc->hashes)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mc_hashes); i++) {
		struct mc_hash_alg *desc = &mc->hashes[i];

		desc->mc = mc_alg_get(mc);
		ret = crypto_engine_register_ahash(&desc->eng);
		if (ret) {
			mc_alg_put(&desc->mc);
			mc_unregister_hashes(mc, i);
			return ret;
		}
	}
	return 0;
}

void mc_unregister_all_hashes(struct mc_dev *mc)
{
	mc_unregister_hashes(mc, ARRAY_SIZE(mc_hashes));
}
