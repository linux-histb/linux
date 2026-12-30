/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C non-secure Multicipher internal registers, state machine,
 * and cross-unit interfaces.
 */
#ifndef _GK6323_MULTICIPHER_INTERNAL_H
#define _GK6323_MULTICIPHER_INTERNAL_H

#include <crypto/aes.h>
#include <crypto/engine.h>
#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/refcount.h>
#include <linux/reset.h>
#include <linux/rwsem.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>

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
#define MC_ALG			GENMASK(6, 4)
#define MC_DECRYPT		BIT(7)
#define MC_KEY_SIZE		GENMASK(11, 10)
#define MC_HASH_ALG		GENMASK(3, 1)
#define MC_TIMEOUT_MS		250
#define MC_PRIORITY		200

enum mc_alg {
	MC_ALG_DES = 0,
	MC_ALG_TDES = 1,
	MC_ALG_AES = 2,
	MC_ALG_SM4 = 3,
	MC_ALG_DMA = 5,
};

enum mc_mode {
	MC_ECB = 0,
	MC_CBC = 1,
	MC_CFB = 2,
	MC_OFB = 3,
	MC_CTR = 4,
};

enum mc_hash_id {
	MC_HASH_SHA1 = 0,
	MC_HASH_SHA224 = 1,
	MC_HASH_SHA256 = 2,
	MC_HASH_SHA384 = 3,
	MC_HASH_SHA512 = 4,
	MC_HASH_SM3 = 5,
};

/*
 * Explicit engine lifecycle state:
 *   READY    -> initialized and accepting requests; MMIO/IRQs enabled
 *   FAULTED  -> held in reset after error; recoverable on next request
 *   STOPPING -> rejecting new work while draining; MMIO/IRQs still enabled
 *   STOPPED  -> rejecting new work and held in reset (MMIO disabled)
 */
enum mc_hw_state {
	MC_HW_READY = 0,
	MC_HW_FAULTED,
	MC_HW_STOPPING,
	MC_HW_STOPPED,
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

struct mc_copy;

struct mc_dev {
	refcount_t refs;
	struct mc_skcipher_alg *ciphers;
	struct mc_hash_alg *hashes;
	/* Workers may take mc_lock inside op_rwsem, never the reverse. */
	struct rw_semaphore op_rwsem;
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *reset;
	struct crypto_engine *engine;
	struct mc_dma *dma;
	struct mc_copy *copy;
	dma_addr_t addr;
	struct completion sym_done;
	struct completion hash_done;
	int irq;
	bool clk_enabled;
	enum mc_hw_state hw_state;
};

struct mc_hash_state {
	u64 count;
	u32 words[16];
	u8 tail[SHA512_BLOCK_SIZE];
};

extern spinlock_t mc_lock;

bool mc_can_submit(struct mc_dev *mc);
void mc_alg_put(struct mc_dev **owner);

static inline struct mc_dev *mc_alg_get(struct mc_dev *mc)
{
	refcount_inc(&mc->refs);
	return mc;
}

static inline bool mc_hw_mmio_live(const struct mc_dev *mc)
{
	enum mc_hw_state state = READ_ONCE(mc->hw_state);

	return state == MC_HW_READY || state == MC_HW_STOPPING;
}

static inline bool mc_hw_stopping(const struct mc_dev *mc)
{
	return READ_ONCE(mc->hw_state) >= MC_HW_STOPPING;
}

static inline bool mc_hw_faulted(const struct mc_dev *mc)
{
	return READ_ONCE(mc->hw_state) == MC_HW_FAULTED;
}

static inline bool mc_ring_ready(u32 ring)
{
	return FIELD_GET(MC_WPTR, ring) < MC_RING_SIZE &&
	       FIELD_GET(MC_RPTR, ring) == FIELD_GET(MC_WPTR, ring);
}

static inline u32 mc_next(u32 ring)
{
	u32 next = (FIELD_GET(MC_WPTR, ring) + 1) % MC_RING_SIZE;

	return FIELD_PREP(MC_DEPTH, MC_RING_SIZE) | FIELD_PREP(MC_WPTR, next) |
	       FIELD_PREP(MC_THRESHOLD, 1);
}

/* Core engine recovery and completion wait (gk6323-multicipher-core.c). */
int mc_prepare_request(struct mc_dev *mc);
int mc_wait(struct mc_dev *mc, struct completion *done);

/* Symmetric cipher operations (gk6323-multicipher-symc.c). */
int mc_sym_run(struct mc_dev *mc, u32 len, const u8 *iv, unsigned int ivsize);
void mc_load_key(struct mc_dev *mc, const u8 *key);
int mc_register_ciphers(struct mc_dev *mc);
void mc_unregister_all_ciphers(struct mc_dev *mc);

#ifdef CONFIG_DMA_ENGINE
int mc_sym_copy(struct mc_dev *mc, dma_addr_t dst, dma_addr_t src, u32 len);
int mc_dma_register(struct mc_dev *mc);
void mc_dma_unregister(struct mc_dev *mc);
void mc_dma_quiesce(struct mc_dev *mc);
void mc_dma_resume(struct mc_dev *mc);
#else
static inline int mc_dma_register(struct mc_dev *mc) { return 0; }
static inline void mc_dma_unregister(struct mc_dev *mc) {}
static inline void mc_dma_quiesce(struct mc_dev *mc) {}
static inline void mc_dma_resume(struct mc_dev *mc) {}
#endif

/* Hash operations (gk6323-multicipher-hash.c). */
int mc_hash_run(struct mc_dev *mc, struct mc_hash_state *s, u32 len,
		enum mc_hash_id id);
void mc_hash_start(struct mc_hash_state *s, enum mc_hash_id id);
unsigned int mc_pad(u8 *buf, unsigned int used, u64 count,
		    unsigned int block_size);
int mc_register_hashes(struct mc_dev *mc);
void mc_unregister_all_hashes(struct mc_dev *mc);

#endif /* _GK6323_MULTICIPHER_INTERNAL_H */
