/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon Hi3798CV200/Hi3798MV310/GK6323V100C AIAO internal definitions.
 */

#ifndef __HI3798CV200_AIAO_INTERNAL_H__
#define __HI3798CV200_AIAO_INTERNAL_H__

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/rcupdate.h>
#include <linux/reset.h>
#include <linux/rwsem.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <sound/pcm.h>

#define AIAO_INT_ENA			0x0000
#define AIAO_INT_STATUS			0x0004
#define AIAO_INT_RAW			0x0008
#define AIAO_SPDIF_TX_MUX		0x0020
#define AIAO_SWITCH_RX_BCLK		0x0028
#define  AIAO_RX0_BCLK_SOURCE_MASK	GENMASK(3, 0)
#define AIAO_SWITCH_TX_BCLK		0x002c
#define  AIAO_TX0_BCLK_SOURCE_MASK	GENMASK(3, 0)
#define  AIAO_TX0_BCLK_SOURCE_TX0	8
#define AIAO_STATUS			0x0030
#define AIAO_OUTSTANDING		0x0034
#define  AIAO_OUTSTANDING_MASK		GENMASK(2, 0)

/* Per-bank register windows. */
#define AIAO_RX0_BASE			0x1000
#define AIAO_I2S_RX0_CRG		0x0100
#define AIAO_TX_BASE			0x2000
#define AIAO_SPDIF_TX_BASE		0x3000
#define AIAO_TX_BANK_STRIDE		0x0100
#define AIAO_SPDIFER_BASE		0x4000
#define AIAO_SPDIFER_STRIDE		0x1000
#define AIAO_I2S_TX_CRG_BASE		0x0140
#define AIAO_SPDIF_CRG_BASE		0x0180

/* RX0 and the I2S and S/PDIF transmitters share the PCM ring layout. */
#define AIAO_TX_IF_ATTR			0x0000
#define  AIAO_TX_PRECISION_MASK		GENMASK(3, 2)
#define  AIAO_TX_CHANNELS_MASK		GENMASK(5, 4)
#define  AIAO_TX_SOURCE_MASK		GENMASK(23, 20)
#define  AIAO_TX_SD0_MASK		GENMASK(25, 24)
#define  AIAO_TX_SD1_MASK		GENMASK(27, 26)
#define  AIAO_TX_SD2_MASK		GENMASK(29, 28)
#define  AIAO_TX_SD3_MASK		GENMASK(31, 30)
#define AIAO_TX_DSP_CTRL		0x0004
#define  AIAO_TX_MUTE_FADE		BIT(1)
#define  AIAO_TX_VOLUME_MASK		GENMASK(14, 8)
#define  AIAO_TX_FADE_IN_MASK		GENMASK(19, 16)
#define  AIAO_TX_FADE_OUT_MASK		GENMASK(23, 20)
#define  AIAO_TX_BYPASS			BIT(27)
#define  AIAO_TX_ENABLE			BIT(28)
#define  AIAO_TX_DISABLE_DONE		BIT(29)

#define AIAO_TX_BUF_ADDR		0x0080
#define AIAO_TX_BUF_SIZE		0x0084
#define AIAO_TX_BUF_WPTR		0x0088
#define AIAO_TX_BUF_RPTR		0x008c
#define AIAO_TX_BUF_ALEMPTY		0x0090
#define AIAO_TX_TRANS_SIZE		0x0094
#define AIAO_TX_INT_ENA			0x00a0
#define AIAO_TX_INT_RAW			0x00a4
#define AIAO_TX_INT_STATUS		0x00a8
#define AIAO_TX_INT_CLR			0x00ac
#define  AIAO_TX_INT_PERIOD		BIT(0)
#define  AIAO_INT_RING_LIMIT		BIT(1)
#define  AIAO_TX_INT_ALL		GENMASK(7, 0)

/* Clock configuration, 8 bytes per bank in the 0x140/0x180 windows. */
#define AIAO_CRG_CFG0			0x0000
#define AIAO_CRG_CFG1			0x0004
#define  AIAO_CRG_MCLK_DIV_MASK		GENMASK(26, 0)
#define  AIAO_CRG_BCLK_DIV_MASK		GENMASK(3, 0)
#define  AIAO_CRG_FSCLK_DIV_MASK	GENMASK(6, 4)
#define  AIAO_CRG_CLK_EN		BIT(8)
#define  AIAO_CRG_RX_EXT_CLOCKS		(BIT(10) | BIT(11))
#define  AIAO_CRG_BCLK_DIV_128FS	2	/* index into {1,3,2,4,...} */
#define  AIAO_CRG_FS_DIV_128FS		4	/* index into {16,32,48,64,128,256} */
#define  AIAO_CRG_BCLK_DIV_64FS		3
#define  AIAO_CRG_FS_DIV_64FS		3

/* S/PDIF encoder ("SPDIFER") register bank. */
#define AIAO_SPDIF_CTRL			0x0000
#define  AIAO_SPDIF_EN			BIT(0)
#define AIAO_SPDIF_CONFIG		0x0004
#define  AIAO_SPDIF_MODE_PCM		0
#define  AIAO_SPDIF_MODE_COMPRESSED	1
#define AIAO_SPDIF_CS1			0x0020
#define AIAO_SPDIF_CS2			0x0024
#define AIAO_SPDIF_CS3			0x0028
#define AIAO_SPDIF_CS4			0x002c
#define AIAO_SPDIF_CS5			0x0030

#define AIAO_EPLL_RATE			933888000ULL
#define AIAO_MCLK_RATIO			256ULL
#define AIAO_BUFFER_ALIGN		128
#define AIAO_DMA_GAP			32
#define AIAO_BUFFER_PTR_MASK		GENMASK(23, 0)
#define AIAO_BUFFER_BYTES_MAX		(256 * 1024)
#define AIAO_VOLUME_MIN			40
#define AIAO_VOLUME_UNITY		121
#define AIAO_IRQ_ACK_RETRIES		4

/* Only hw_params-owned configuration is replayed after controller reset. */
struct aiao_config {
	u32 crg0;
	u32 crg1;
	u32 if_attr;
	u32 dsp_ctrl;
	u32 dma_addr;
	u32 buffer_bytes;
	u32 period_bytes;
	unsigned int channel;
	unsigned int spdif_pad;
	unsigned int rate;
	unsigned int sample_bits;
	u8 cs[5];
	bool spdif;
	bool hdmi_bypass;
	bool valid;
	unsigned int frame_bytes;
};

enum aiao_port {
	AIAO_ANALOG,
	AIAO_HDMI,
	AIAO_SPDIF,
	AIAO_RX0,
	AIAO_PORTS,
};

struct aiao_stream {
	/* Immutable after probe. */
	unsigned int channel;
	u32 top_irq;
	enum aiao_port port;

	/* hw_rwsem protects ownership. Only running streams get IRQs. */
	struct snd_pcm_substream *owner;
	struct snd_pcm_substream __rcu *substream;
	struct work_struct unpause_work;
	struct aiao_config config;
	u32 last_pos;
	u32 drain_pad;
	int stop_error;
	bool prepared;

	/* Both rings outlive the PCM runtime if the bank fails to stop. */
	struct snd_dma_buffer pcm;
	struct snd_dma_buffer packed;
	snd_pcm_uframes_t packed_appl;
};

enum aiao_hw_state {
	AIAO_HW_OFF = 0,
	AIAO_HW_READY,
	AIAO_HW_STOPPING,
};

struct hi3798cv200_aiao {
	struct device *dev;
	void __iomem *base;
	struct clk *bus_clk;
	struct clk *mclk;
	unsigned long mclk_rate;
	struct reset_control *reset;
	/* Serializes PCM HW ops (read) against ownership changes and PM (write). */
	struct rw_semaphore hw_rwsem;
	/* One clock/reset lifetime for the controller; written under reg_lock. */
	enum aiao_hw_state hw_state;
	bool gk6323;
	bool hdmi_multichannel;
	int irq;
	unsigned int spdif_pad;
	u32 rx_clock;
	/* Protects hw_state transitions, mixer defaults and shared registers. */
	spinlock_t reg_lock;
	struct aiao_stream streams[AIAO_PORTS];
	u8 iec958[4];
	u8 volume;
};

static inline u32 aiao_encoder_base(unsigned int channel)
{
	return AIAO_SPDIFER_BASE + AIAO_SPDIFER_STRIDE * channel;
}

static inline u32 aiao_bank_reg(const struct aiao_stream *stream, u32 reg)
{
	u32 base = stream->port == AIAO_SPDIF ? AIAO_SPDIF_TX_BASE : AIAO_TX_BASE;

	if (stream->port == AIAO_RX0)
		return AIAO_RX0_BASE + reg;
	return base + AIAO_TX_BANK_STRIDE * stream->channel + reg;
}

static inline u32 aiao_clock_reg(const struct aiao_stream *stream, u32 reg)
{
	u32 base = stream->port == AIAO_SPDIF ? AIAO_SPDIF_CRG_BASE : AIAO_I2S_TX_CRG_BASE;

	if (stream->port == AIAO_RX0)
		return AIAO_I2S_RX0_CRG + reg;
	return base + 8 * stream->channel + reg;
}

static inline u32 aiao_position_reg(const struct aiao_stream *stream)
{
	return aiao_bank_reg(stream, stream->port == AIAO_RX0 ?
			     AIAO_TX_BUF_WPTR : AIAO_TX_BUF_RPTR);
}

static inline u32 aiao_read(struct hi3798cv200_aiao *aiao, u32 reg)
{
	return readl(aiao->base + reg);
}

static inline void aiao_write(struct hi3798cv200_aiao *aiao, u32 reg, u32 val)
{
	writel(val, aiao->base + reg);
}

void aiao_update_locked(struct hi3798cv200_aiao *aiao, u32 reg,
			u32 mask, u32 val);
void aiao_update_bits(struct hi3798cv200_aiao *aiao, u32 reg,
		      u32 mask, u32 val);
u32 aiao_mclk_div(struct hi3798cv200_aiao *aiao, unsigned int rate);
u32 aiao_cs3_value(const u8 cs[5]);
void aiao_build_cs(struct hi3798cv200_aiao *aiao,
		   struct snd_pcm_substream *substream,
		   const struct aiao_config *config, u8 cs[5]);
u32 aiao_dsp_ctrl_value(const struct aiao_config *config);
void aiao_program_cs(struct hi3798cv200_aiao *aiao,
		     const struct aiao_config *config, const u8 cs[5]);
void aiao_restore_config(struct hi3798cv200_aiao *aiao,
			 struct aiao_stream *stream);
void aiao_start_locked(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
		       struct snd_pcm_substream *substream, u32 irq_mask);
int aiao_stop_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream);
int aiao_pause_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream);
int aiao_stop_all(struct hi3798cv200_aiao *aiao);
irqreturn_t hi3798cv200_aiao_irq(int irq, void *data);
int aiao_power_on(struct hi3798cv200_aiao *aiao);

#endif /* __HI3798CV200_AIAO_INTERNAL_H__ */
