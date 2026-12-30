// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C non-secure Multicipher DMA engine core, selftest, and PM.
 */
#include <crypto/aes.h>
#include <crypto/des.h>
#include <crypto/engine.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <crypto/sm3.h>
#include <crypto/sm4.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include "gk6323-multicipher-internal.h"

/* The SoC has a single engine. Serialize submission against driver removal. */
DEFINE_SPINLOCK(mc_lock);
static struct mc_dev *mc_device;

bool mc_can_submit(struct mc_dev *mc)
{
	lockdep_assert_held(&mc_lock);

	return mc && mc == mc_device && !mc_hw_stopping(mc);
}

/* Each registered algorithm pins its binding until the last transform dies. */
static void mc_put(void *data)
{
	struct mc_dev *mc = data;

	if (refcount_dec_and_test(&mc->refs)) {
		kfree(mc->hashes);
		kfree(mc->ciphers);
		kfree(mc);
	}
}

void mc_alg_put(struct mc_dev **owner)
{
	struct mc_dev *mc = *owner;

	/* Registration can fail either before or after cra_destroy runs. */
	if (mc) {
		*owner = NULL;
		mc_put(mc);
	}
}

static int mc_clk_enable(struct mc_dev *mc)
{
	int ret;

	if (mc->clk_enabled)
		return 0;
	ret = clk_prepare_enable(mc->clk);
	if (!ret)
		mc->clk_enabled = true;
	return ret;
}

static void mc_clk_disable(struct mc_dev *mc)
{
	if (!mc->clk_enabled)
		return;
	clk_disable_unprepare(mc->clk);
	mc->clk_enabled = false;
}

static void mc_clk_disable_action(void *arg)
{
	mc_clk_disable(arg);
}

static void mc_clear(struct mc_dev *mc, u32 reg, u32 bits)
{
	writel(readl(mc->base + reg) & ~bits, mc->base + reg);
}

static irqreturn_t mc_irq(int irq, void *data)
{
	struct mc_dev *mc = data;
	irqreturn_t ret = IRQ_NONE;

	if (!mc_hw_mmio_live(mc))
		return IRQ_NONE;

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

static int mc_hw_program(struct mc_dev *mc)
{
	void __iomem *base = mc->base;
	int ret;

	ret = reset_control_assert(mc->reset);
	if (ret)
		return ret;
	udelay(2);
	ret = reset_control_deassert(mc->reset);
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

	writel(MC_SYM_DONE, base + MC_SYM_CLEAR);
	writel(MC_HASH_DONE, base + MC_HASH_CLEAR);
	writel(MC_IRQ_NS | MC_SYM_DONE, base + MC_SYM_ENABLE);
	writel(MC_IRQ_NS | MC_HASH_DONE, base + MC_HASH_ENABLE);
	return 0;
}

static void mc_recover(struct mc_dev *mc)
{
	unsigned long flags;
	bool stopping;
	int ret;

	/*
	 * Mask interrupts and drain any running handler before asserting the
	 * shared reset. Skip MMIO writes when already held in reset.
	 */
	if (mc_hw_mmio_live(mc)) {
		writel(0, mc->base + MC_SYM_ENABLE);
		writel(0, mc->base + MC_HASH_ENABLE);
		if (mc->irq > 0)
			synchronize_irq(mc->irq);
	}
	spin_lock_irqsave(&mc_lock, flags);
	stopping = mc_hw_stopping(mc);
	if (stopping)
		WRITE_ONCE(mc->hw_state, MC_HW_STOPPED);
	spin_unlock_irqrestore(&mc_lock, flags);
	if (stopping) {
		reset_control_assert(mc->reset);
		return;
	}

	ret = mc_clk_enable(mc);
	if (!ret)
		ret = mc_hw_program(mc);
	if (ret) {
		reset_control_assert(mc->reset);
		mc_clk_disable(mc);
		if (mc->dev)
			dev_err(mc->dev, "Multicipher recovery failed: %d\n", ret);
	}

	spin_lock_irqsave(&mc_lock, flags);
	stopping = mc_hw_stopping(mc);
	if (stopping)
		WRITE_ONCE(mc->hw_state, MC_HW_STOPPED);
	else
		WRITE_ONCE(mc->hw_state, ret ? MC_HW_FAULTED : MC_HW_READY);
	spin_unlock_irqrestore(&mc_lock, flags);

	if (stopping && !ret) {
		writel(0, mc->base + MC_SYM_ENABLE);
		writel(0, mc->base + MC_HASH_ENABLE);
		if (mc->irq > 0)
			synchronize_irq(mc->irq);
		reset_control_assert(mc->reset);
		mc_clk_disable(mc);
	}
}

int mc_prepare_request(struct mc_dev *mc)
{
	lockdep_assert_held(&mc->op_rwsem);

	if (mc_hw_faulted(mc))
		mc_recover(mc);
	if (mc_hw_stopping(mc))
		return -ESHUTDOWN;
	return mc_hw_faulted(mc) ? -EIO : 0;
}

int mc_wait(struct mc_dev *mc, struct completion *done)
{
	if (!wait_for_completion_timeout(done, msecs_to_jiffies(MC_TIMEOUT_MS))) {
		mc_recover(mc);
		return -ETIMEDOUT;
	}
	dma_rmb();
	if (readl(mc->base + MC_ERROR)) {
		mc_recover(mc);
		return -EIO;
	}
	return 0;
}

struct mc_sym_vec {
	const u8 *key;
	const u8 *iv;
	const u8 *in;
	const u8 *out;
	u32 ctrl;
	u32 len;
	unsigned int ivsize;
};

static int mc_selftest_symc(struct mc_dev *mc)
{
	static const u8 zero_in[AES_BLOCK_SIZE] = {};
	static const u8 aes_zero[AES_BLOCK_SIZE] = {
		0x66, 0xe9, 0x4b, 0xd4, 0xef, 0x8a, 0x2c, 0x3b,
		0x88, 0x4c, 0xfa, 0x59, 0xca, 0x34, 0x2b, 0x2e,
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
	static const u8 sm4_key[AES_MAX_KEY_SIZE] = {
		0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
		0xfe, 0xdc, 0xba, 0x98, 0x76, 0x54, 0x32, 0x10,
	};
	static const u8 sm4_ct[SM4_BLOCK_SIZE] = {
		0x68, 0x1e, 0xdf, 0x34, 0xd2, 0x06, 0x96, 0x5e,
		0x86, 0xb3, 0xe9, 0x4f, 0x53, 0x6e, 0x42, 0x46,
	};
	static const u8 key128[AES_MAX_KEY_SIZE] = {
		0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6,
		0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c,
	};
	static const u8 pt2[2 * AES_BLOCK_SIZE] = {
		0x6b, 0xc1, 0xbe, 0xe2, 0x2e, 0x40, 0x9f, 0x96,
		0xe9, 0x3d, 0x7e, 0x11, 0x73, 0x93, 0x17, 0x2a,
		0xae, 0x2d, 0x8a, 0x57, 0x1e, 0x03, 0xac, 0x9c,
		0x9e, 0xb7, 0x6f, 0xac, 0x45, 0xaf, 0x8e, 0x51,
	};
	static const u8 cfb128[2 * AES_BLOCK_SIZE] = {
		0x3b, 0x3f, 0xd9, 0x2e, 0xb7, 0x2d, 0xad, 0x20,
		0x33, 0x34, 0x49, 0xf8, 0xe8, 0x3c, 0xfb, 0x4a,
		0xc8, 0xa6, 0x45, 0x37, 0xa0, 0xb3, 0xa9, 0x3f,
		0xcd, 0xe3, 0xcd, 0xad, 0x9f, 0x1c, 0xe5, 0x8b,
	};
	static const u8 ofb128[2 * AES_BLOCK_SIZE] = {
		0x3b, 0x3f, 0xd9, 0x2e, 0xb7, 0x2d, 0xad, 0x20,
		0x33, 0x34, 0x49, 0xf8, 0xe8, 0x3c, 0xfb, 0x4a,
		0x77, 0x89, 0x50, 0x8d, 0x16, 0x91, 0x8f, 0x03,
		0xf5, 0x3c, 0x52, 0xda, 0xc5, 0x4e, 0xd8, 0x25,
	};
	static const u8 tdes_iv[DES3_EDE_BLOCK_SIZE] = {
		0x12, 0x34, 0x56, 0x78, 0x90, 0xab, 0xcd, 0xef,
	};
	static const u8 tdes_pt2[2 * DES3_EDE_BLOCK_SIZE] = {
		0x4e, 0x6f, 0x77, 0x20, 0x69, 0x73, 0x20, 0x74,
		0x68, 0x65, 0x20, 0x74, 0x69, 0x6d, 0x65, 0x20,
	};
	static const u8 tdes_cfb[2 * DES3_EDE_BLOCK_SIZE] = {
		0xee, 0x7e, 0xc7, 0x5c, 0x1a, 0x10, 0x13, 0x01,
		0xc4, 0xab, 0x2f, 0x10, 0x46, 0x2e, 0x5d, 0xd4,
	};
	static const u8 tdes_ofb[2 * DES3_EDE_BLOCK_SIZE] = {
		0xee, 0x7e, 0xc7, 0x5c, 0x1a, 0x10, 0x13, 0x01,
		0x9a, 0x8a, 0x61, 0x00, 0x02, 0x66, 0x8e, 0x07,
	};
	static const u8 tdes_key[AES_MAX_KEY_SIZE] = {
		0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
		0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef, 0x01,
		0x45, 0x67, 0x89, 0xab, 0xcd, 0xef, 0x01, 0x23,
	};
	static const u8 tdes_pt[DES3_EDE_BLOCK_SIZE] = {
		0x4e, 0x6f, 0x77, 0x20, 0x69, 0x73, 0x20, 0x74,
	};
	static const u8 tdes_ct[DES3_EDE_BLOCK_SIZE] = {
		0x31, 0x4f, 0x83, 0x27, 0xfa, 0x7a, 0x09, 0xa8,
	};
	static const struct mc_sym_vec vecs[] = {
		/* AES-128 ECB zero vector */
		{ NULL, NULL, zero_in, aes_zero,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_AES), AES_BLOCK_SIZE, 0 },
		/* NIST SP 800-38A F.2.4 AES-192 CBC decrypt */
		{ key192, iv, cbc192, input,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_AES) | MC_DECRYPT |
		  FIELD_PREP_CONST(MC_MODE, MC_CBC) | FIELD_PREP_CONST(MC_KEY_SIZE, 1),
		  AES_BLOCK_SIZE, AES_BLOCK_SIZE },
		/* NIST SP 800-38A F.5.5 AES-256 CTR */
		{ key256, counter, input, ctr256,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_AES) | FIELD_PREP_CONST(MC_MODE, MC_CTR) |
		  FIELD_PREP_CONST(MC_KEY_SIZE, 2), AES_BLOCK_SIZE, AES_BLOCK_SIZE },
		/* GM/T 0002-2012 SM4-128 ECB */
		{ sm4_key, NULL, sm4_key, sm4_ct,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_SM4), SM4_BLOCK_SIZE, 0 },
		/* NIST SP 800-38A F.3.13 AES-128 CFB128 and F.4.1 OFB (2 blocks) */
		{ key128, iv, pt2, cfb128,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_AES) | FIELD_PREP_CONST(MC_MODE, MC_CFB),
		  sizeof(pt2), AES_BLOCK_SIZE },
		{ key128, iv, pt2, ofb128,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_AES) | FIELD_PREP_CONST(MC_MODE, MC_OFB),
		  sizeof(pt2), AES_BLOCK_SIZE },
		/* 3-key 3DES-EDE ECB, CFB-64 and OFB-64 */
		{ tdes_key, NULL, tdes_pt, tdes_ct,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_TDES), DES3_EDE_BLOCK_SIZE, 0 },
		{ tdes_key, tdes_iv, tdes_pt2, tdes_cfb,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_TDES) | FIELD_PREP_CONST(MC_MODE, MC_CFB),
		  sizeof(tdes_pt2), DES3_EDE_BLOCK_SIZE },
		{ tdes_key, tdes_iv, tdes_pt2, tdes_ofb,
		  FIELD_PREP_CONST(MC_ALG, MC_ALG_TDES) | FIELD_PREP_CONST(MC_MODE, MC_OFB),
		  sizeof(tdes_pt2), DES3_EDE_BLOCK_SIZE },
	};
	struct mc_dma *dma = mc->dma;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(vecs); i++) {
		mc_load_key(mc, vecs[i].key);
		writel(vecs[i].ctrl, mc->base + MC_SYM_CTRL);
		memcpy(dma->src, vecs[i].in, vecs[i].len);
		ret = mc_sym_run(mc, vecs[i].len, vecs[i].iv, vecs[i].ivsize);
		if (ret || memcmp(dma->dst, vecs[i].out, vecs[i].len))
			return ret ?: -EIO;
	}
	mc_load_key(mc, NULL);
	return 0;
}

static int mc_selftest_hash(struct mc_dev *mc)
{
	static const struct {
		enum mc_hash_id id;
		unsigned int block_size;
		unsigned int digest_size;
		u8 digest[SHA512_DIGEST_SIZE];
	} hash_vecs[] = {
		{
			MC_HASH_SHA1, SHA1_BLOCK_SIZE, SHA1_DIGEST_SIZE,
			{
				0xa9, 0x99, 0x3e, 0x36, 0x47, 0x06, 0x81, 0x6a,
				0xba, 0x3e, 0x25, 0x71, 0x78, 0x50, 0xc2, 0x6c,
				0x9c, 0xd0, 0xd8, 0x9d,
			},
		},
		{
			MC_HASH_SHA224, SHA224_BLOCK_SIZE, SHA224_DIGEST_SIZE,
			{
				0x23, 0x09, 0x7d, 0x22, 0x34, 0x05, 0xd8, 0x22,
				0x86, 0x42, 0xa4, 0x77, 0xbd, 0xa2, 0x55, 0xb3,
				0x2a, 0xad, 0xbc, 0xe4, 0xbd, 0xa0, 0xb3, 0xf7,
				0xe3, 0x6c, 0x9d, 0xa7,
			},
		},
		{
			MC_HASH_SHA256, SHA256_BLOCK_SIZE, SHA256_DIGEST_SIZE,
			{
				0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
				0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
				0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
				0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
			},
		},
		{
			MC_HASH_SHA384, SHA384_BLOCK_SIZE, SHA384_DIGEST_SIZE,
			{
				0xcb, 0x00, 0x75, 0x3f, 0x45, 0xa3, 0x5e, 0x8b,
				0xb5, 0xa0, 0x3d, 0x69, 0x9a, 0xc6, 0x50, 0x07,
				0x27, 0x2c, 0x32, 0xab, 0x0e, 0xde, 0xd1, 0x63,
				0x1a, 0x8b, 0x60, 0x5a, 0x43, 0xff, 0x5b, 0xed,
				0x80, 0x86, 0x07, 0x2b, 0xa1, 0xe7, 0xcc, 0x23,
				0x58, 0xba, 0xec, 0xa1, 0x34, 0xc8, 0x25, 0xa7,
			},
		},
		{
			MC_HASH_SHA512, SHA512_BLOCK_SIZE, SHA512_DIGEST_SIZE,
			{
				0xdd, 0xaf, 0x35, 0xa1, 0x93, 0x61, 0x7a, 0xba,
				0xcc, 0x41, 0x73, 0x49, 0xae, 0x20, 0x41, 0x31,
				0x12, 0xe6, 0xfa, 0x4e, 0x89, 0xa9, 0x7e, 0xa2,
				0x0a, 0x9e, 0xee, 0xe6, 0x4b, 0x55, 0xd3, 0x9a,
				0x21, 0x92, 0x99, 0x2a, 0x27, 0x4f, 0xc1, 0xa8,
				0x36, 0xba, 0x3c, 0x23, 0xa3, 0xfe, 0xeb, 0xbd,
				0x45, 0x4d, 0x44, 0x23, 0x64, 0x3c, 0xe8, 0x0e,
				0x2a, 0x9a, 0xc9, 0x4f, 0xa5, 0x4c, 0xa4, 0x9f,
			},
		},
		{
			MC_HASH_SM3, SM3_BLOCK_SIZE, SM3_DIGEST_SIZE,
			{
				0x66, 0xc7, 0xf0, 0xf4, 0x62, 0xee, 0xed, 0xd9,
				0xd1, 0xf2, 0xd4, 0x6b, 0xdc, 0x10, 0xe4, 0xe2,
				0x41, 0x67, 0xc4, 0x87, 0x5c, 0xf2, 0xf7, 0xa2,
				0x29, 0x7d, 0xa0, 0x2b, 0x8f, 0x4b, 0xa8, 0xe0,
			},
		},
	};
	struct mc_hash_state s;
	struct mc_dma *dma = mc->dma;
	unsigned int i, len;
	int ret;

	for (i = 0; i < ARRAY_SIZE(hash_vecs); i++) {
		memcpy(dma->src, "abc", 3);
		len = mc_pad(dma->src, 3, 3, hash_vecs[i].block_size);
		mc_hash_start(&s, hash_vecs[i].id);
		ret = mc_hash_run(mc, &s, len, hash_vecs[i].id);
		if (ret || memcmp(s.words, hash_vecs[i].digest,
				  hash_vecs[i].digest_size))
			return ret ?: -EIO;
	}
	return 0;
}

/* Check DMA addressing and register byte order before exposing any algorithms. */
static int mc_selftest(struct mc_dev *mc)
{
	int ret;

	ret = mc_selftest_symc(mc);
	if (!ret)
		ret = mc_selftest_hash(mc);
	memzero_explicit(mc->dma->src, sizeof(mc->dma->src));
	memzero_explicit(mc->dma->dst, sizeof(mc->dma->dst));
	return ret;
}

static void mc_shutdown(void *arg)
{
	struct mc_dev *mc = arg;

	if (mc_hw_mmio_live(mc)) {
		writel(0, mc->base + MC_SYM_ENABLE);
		writel(0, mc->base + MC_HASH_ENABLE);
		if (mc->irq > 0)
			synchronize_irq(mc->irq);
	}
	WRITE_ONCE(mc->hw_state, MC_HW_STOPPED);
	reset_control_assert(mc->reset);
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

	init_completion(&mc->sym_done);
	init_completion(&mc->hash_done);
	ret = devm_request_irq(dev, irq, mc_irq, 0, dev_name(dev), mc);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mc_shutdown, mc);
	if (ret)
		return ret;

	ret = mc_hw_program(mc);
	if (ret)
		return ret;

	ret = mc_selftest(mc);
	if (ret)
		return dev_err_probe(dev, ret, "Multicipher DMA self-test failed\n");
	return 0;
}

static void mc_mark_stopping(struct mc_dev *mc)
{
	enum mc_hw_state state;

	guard(spinlock_irqsave)(&mc_lock);
	state = READ_ONCE(mc->hw_state);
	if (state == MC_HW_FAULTED)
		WRITE_ONCE(mc->hw_state, MC_HW_STOPPED);
	else if (state == MC_HW_READY)
		WRITE_ONCE(mc->hw_state, MC_HW_STOPPING);
}

static void mc_stop(struct mc_dev *mc)
{
	unsigned long flags;

	mc_mark_stopping(mc);

	/*
	 * crypto_engine_exit() skips worker destruction on a stop timeout.
	 * With submission closed, let the pump drain without either lock
	 * until exit can safely join it before devres releases the engine.
	 */
	while (crypto_engine_stop(mc->engine))
		cond_resched();
	crypto_engine_exit(mc->engine);

	down_write(&mc->op_rwsem);
	spin_lock_irqsave(&mc_lock, flags);
	if (mc_device == mc)
		mc_device = NULL;
	spin_unlock_irqrestore(&mc_lock, flags);
	up_write(&mc->op_rwsem);
}

static int mc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mc_dev *mc;
	int ret;

	mc = kzalloc(sizeof(*mc), GFP_KERNEL);
	if (!mc)
		return -ENOMEM;
	refcount_set(&mc->refs, 1);
	ret = devm_add_action_or_reset(dev, mc_put, mc);
	if (ret)
		return ret;
	init_rwsem(&mc->op_rwsem);
	mc->dev = dev;
	mc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mc->base))
		return PTR_ERR(mc->base);
	mc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(mc->reset))
		return dev_err_probe(dev, PTR_ERR(mc->reset), "cannot get reset\n");
	mc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(mc->clk))
		return dev_err_probe(dev, PTR_ERR(mc->clk), "cannot get clock\n");
	ret = mc_clk_enable(mc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable clock\n");
	ret = devm_add_action_or_reset(dev, mc_clk_disable_action, mc);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mc->dma = dmam_alloc_coherent(dev, sizeof(*mc->dma), &mc->addr, GFP_KERNEL);
	if (!mc->dma)
		return -ENOMEM;
	if ((u64)mc->addr + sizeof(*mc->dma) > SZ_2G)
		return -ERANGE;

	ret = mc_hw_init(pdev, mc);
	if (ret)
		return ret;
	mc->engine = crypto_engine_alloc_init(dev, false);
	if (!mc->engine)
		return -ENOMEM;
	ret = crypto_engine_start(mc->engine);
	if (ret)
		goto stop_engine;

	spin_lock_irq(&mc_lock);
	if (mc_device)
		ret = -EBUSY;
	else
		mc_device = mc;
	spin_unlock_irq(&mc_lock);
	if (ret)
		goto stop_engine;

	platform_set_drvdata(pdev, mc);
	ret = mc_register_ciphers(mc);
	if (ret)
		goto stop_engine;
	ret = mc_register_hashes(mc);
	if (ret)
		goto unreg_ciphers;
	ret = mc_dma_register(mc);
	if (!ret)
		return 0;

	mc_unregister_all_hashes(mc);
unreg_ciphers:
	mc_unregister_all_ciphers(mc);
stop_engine:
	mc_stop(mc);
	return ret;
}

static void mc_remove(struct platform_device *pdev)
{
	struct mc_dev *mc = platform_get_drvdata(pdev);

	mc_dma_unregister(mc);
	mc_unregister_all_hashes(mc);
	mc_unregister_all_ciphers(mc);
	mc_stop(mc);
}

static void mc_platform_shutdown(struct platform_device *pdev)
{
	struct mc_dev *mc = platform_get_drvdata(pdev);

	if (!mc)
		return;
	mc_dma_quiesce(mc);
	mc_mark_stopping(mc);
	/*
	 * Shutdown retains the worker and devres. Even on timeout the writer
	 * waits out active DMA and later requests see STOPPED before any I/O.
	 */
	if (crypto_engine_stop(mc->engine))
		dev_dbg(mc->dev, "Waiting for active request during shutdown\n");

	down_write(&mc->op_rwsem);
	mc_shutdown(mc);
	mc_clk_disable(mc);
	up_write(&mc->op_rwsem);
}

static int mc_suspend(struct device *dev)
{
	struct mc_dev *mc = dev_get_drvdata(dev);
	int ret;

	mc_dma_quiesce(mc);
	ret = crypto_engine_stop(mc->engine);
	if (ret) {
		mc_dma_resume(mc);
		return ret;
	}
	if (mc_hw_mmio_live(mc)) {
		writel(0, mc->base + MC_SYM_ENABLE);
		writel(0, mc->base + MC_HASH_ENABLE);
		synchronize_irq(mc->irq);
	}
	WRITE_ONCE(mc->hw_state, MC_HW_FAULTED);
	reset_control_assert(mc->reset);
	mc_clk_disable(mc);
	return 0;
}

static int mc_resume(struct device *dev)
{
	struct mc_dev *mc = dev_get_drvdata(dev);
	int ret, start;

	ret = mc_clk_enable(mc);
	if (!ret) {
		ret = mc_hw_program(mc);
		if (ret) {
			reset_control_assert(mc->reset);
			mc_clk_disable(mc);
		}
	}
	WRITE_ONCE(mc->hw_state, ret ? MC_HW_FAULTED : MC_HW_READY);
	start = crypto_engine_start(mc->engine);
	mc_dma_resume(mc);
	return ret ?: start;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mc_pm_ops, mc_suspend, mc_resume);

static const struct of_device_id mc_of_match[] = {
	{ .compatible = "goke,gk6323v100c-multicipher" },
	{ }
};
MODULE_DEVICE_TABLE(of, mc_of_match);

static struct platform_driver mc_driver = {
	.probe = mc_probe,
	.remove = mc_remove,
	.shutdown = mc_platform_shutdown,
	.driver = {
		.name = "gk6323-multicipher",
		.of_match_table = mc_of_match,
		.pm = pm_sleep_ptr(&mc_pm_ops),
	},
};
module_platform_driver(mc_driver);

MODULE_DESCRIPTION("Goke GK6323V100C Multicipher DMA accelerator");
MODULE_LICENSE("GPL");
