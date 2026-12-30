// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200/Hi3798MV310/GK6323V100C AIAO hardware programming,
 * IEC 60958 channel-status encoding, power sequencing, and IRQ handling.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>

#include <sound/asoundef.h>
#include <sound/hdmi-codec.h>
#include <sound/soc.h>

#include "hi3798cv200-aiao-internal.h"

void aiao_update_locked(struct hi3798cv200_aiao *aiao, u32 reg,
			u32 mask, u32 val)
{
	u32 tmp;

	lockdep_assert_held(&aiao->reg_lock);
	tmp = aiao_read(aiao, reg);
	aiao_write(aiao, reg, (tmp & ~mask) | (val & mask));
}

void aiao_update_bits(struct hi3798cv200_aiao *aiao, u32 reg,
		      u32 mask, u32 val)
{
	guard(spinlock_irqsave)(&aiao->reg_lock);
	aiao_update_locked(aiao, reg, mask, val);
}

u32 aiao_mclk_div(struct hi3798cv200_aiao *aiao, unsigned int rate)
{
	u64 numerator = (u64)rate * AIAO_MCLK_RATIO * BIT_ULL(27);

	return DIV_ROUND_CLOSEST_ULL(numerator, aiao->mclk_rate);
}

/* IEC 60958-3 / IEC 60958-4 channel-status bytes, as ALSA defines them. */
static u32 aiao_fs_code(unsigned int rate)
{
	switch (rate) {
	case 32000:
		return IEC958_AES3_CON_FS_32000;
	case 44100:
		return IEC958_AES3_CON_FS_44100;
	case 48000:
		return IEC958_AES3_CON_FS_48000;
	case 88200:
		return IEC958_AES3_CON_FS_88200;
	case 96000:
		return IEC958_AES3_CON_FS_96000;
	case 176400:
		return IEC958_AES3_CON_FS_176400;
	case 192000:
		return IEC958_AES3_CON_FS_192000;
	default:
		return IEC958_AES3_CON_FS_NOTID;
	}
}

static u32 aiao_orig_fs_code(unsigned int rate)
{
	switch (rate) {
	case 32000:
		return IEC958_AES4_CON_ORIGFS_32000;
	case 44100:
		return IEC958_AES4_CON_ORIGFS_44100;
	case 48000:
		return IEC958_AES4_CON_ORIGFS_48000;
	case 88200:
		return IEC958_AES4_CON_ORIGFS_88200;
	case 96000:
		return IEC958_AES4_CON_ORIGFS_96000;
	case 176400:
		return IEC958_AES4_CON_ORIGFS_176400;
	case 192000:
		return IEC958_AES4_CON_ORIGFS_192000;
	default:
		return IEC958_AES4_CON_ORIGFS_NOTID;
	}
}

static u32 aiao_wordlen_code(unsigned int sample_bits)
{
	/*
	 * AES4 bit 0 is "max word length 24"; bits 3:1 select the word
	 * length class. 16-bit -> 0x02 (20/16), 24-bit -> 0x0b (24/20 + max).
	 */
	if (sample_bits <= 16)
		return IEC958_AES4_CON_WORDLEN_20_16;

	return IEC958_AES4_CON_WORDLEN_24_20 | IEC958_AES4_CON_MAX_WORDLEN_24;
}

/*
 * L/R channel-status bytes live in one register, four bits each.  The
 * encoder sends the same AES2 byte on both subframes; only the channel
 * number differs.  An unspecified channel number becomes the stereo pair
 * 1/2, matching the vendor's 0x2010 default.
 */
u32 aiao_cs3_value(const u8 cs[5])
{
	unsigned int source = cs[2] & IEC958_AES2_CON_SOURCE;
	unsigned int channel = (cs[2] & IEC958_AES2_CON_CHANNEL) >> 4;
	unsigned int left = channel ? channel : 1;
	unsigned int right = channel ? (channel < 15 ? channel + 1 : 15) : 2;

	return source | (left << 4) | (source << 8) | (right << 12);
}

/*
 * Build AES0..AES4 from the ALSA control (AES0..AES3) and the stream
 * parameters.  The driver owns the sampling-frequency and word-length
 * fields because they must match the clock it programmed. Only supported
 * consumer fields are writable; AES0 bit 1 selects IEC 61937 non-audio.
 */
void aiao_build_cs(struct hi3798cv200_aiao *aiao,
		   struct snd_pcm_substream *substream,
		   const struct aiao_config *config, u8 cs[5])
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
	unsigned int orig_rate = config->rate;
	struct snd_aes_iec958 iec;

	/* HDMI owns the IEC958 control on the internal S/PDIF link. */
	if (IS_REACHABLE(CONFIG_SND_SOC_HDMI_CODEC) &&
	    !hdmi_codec_get_iec958(codec, &iec)) {
		memcpy(cs, iec.status, sizeof(aiao->iec958));
		/*
		 * The HDMI bridge validates two-channel IEC 61937 before us.
		 * Only E-AC-3 uses these 4x carriers. Eight-channel HBR goes
		 * over I2S and has its own channel status in the bridge.
		 */
		if ((cs[0] & IEC958_AES0_NONAUDIO) &&
		    (config->rate == 176400 || config->rate == 192000))
			orig_rate /= 4;
	} else {
		guard(spinlock_irqsave)(&aiao->reg_lock);
		memcpy(cs, aiao->iec958, sizeof(aiao->iec958));
	}
	cs[3] = (cs[3] & ~IEC958_AES3_CON_FS) | aiao_fs_code(config->rate);
	cs[4] = aiao_wordlen_code(config->sample_bits) | aiao_orig_fs_code(orig_rate);
}

u32 aiao_dsp_ctrl_value(const struct aiao_config *config)
{
	/*
	 * A compressed burst must reach the encoder untouched, and the HDMI
	 * transmitter must see IEC 61937 preambles bit-exact.  Both therefore
	 * bypass the volume/fade block.  LPCM keeps the vendor's fade-in/out
	 * and 0 dB setting.
	 */
	if ((config->spdif && (config->cs[0] & IEC958_AES0_NONAUDIO)) ||
	    config->hdmi_bypass)
		return AIAO_TX_BYPASS;

	return AIAO_TX_MUTE_FADE |
	       FIELD_PREP(AIAO_TX_VOLUME_MASK, AIAO_VOLUME_UNITY) |
	       FIELD_PREP(AIAO_TX_FADE_IN_MASK, 4) |
	       FIELD_PREP(AIAO_TX_FADE_OUT_MASK, 3);
}

/*
 * Write the five channel-status bytes and the PCM/compressed mode select.
 * Caller holds reg_lock or owns the controller exclusively.
 */
void aiao_program_cs(struct hi3798cv200_aiao *aiao,
		     const struct aiao_config *config, const u8 cs[5])
{
	u32 enc = aiao_encoder_base(config->channel);

	aiao_write(aiao, enc + AIAO_SPDIF_CS1, (cs[0] << 8) | cs[0]);
	aiao_write(aiao, enc + AIAO_SPDIF_CS2, (cs[1] << 8) | cs[1]);
	aiao_write(aiao, enc + AIAO_SPDIF_CS3, aiao_cs3_value(cs));
	aiao_write(aiao, enc + AIAO_SPDIF_CS4, (cs[3] << 8) | cs[3]);
	aiao_write(aiao, enc + AIAO_SPDIF_CS5, (cs[4] << 8) | cs[4]);
	aiao_write(aiao, enc + AIAO_SPDIF_CONFIG,
		   (cs[0] & IEC958_AES0_NONAUDIO) ?
		   AIAO_SPDIF_MODE_COMPRESSED : AIAO_SPDIF_MODE_PCM);
}

void aiao_restore_config(struct hi3798cv200_aiao *aiao,
			 struct aiao_stream *stream)
{
	const struct aiao_config *config = &stream->config;

	if (!config->valid)
		return;

	/* Replay only the owner of hw_params, never another DAI's TX bank. */
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_INT_ENA), 0);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_INT_CLR), AIAO_TX_INT_ALL);
	aiao_write(aiao, aiao_clock_reg(stream, AIAO_CRG_CFG1), 0);
	aiao_write(aiao, aiao_clock_reg(stream, AIAO_CRG_CFG0), config->crg0);
	aiao_write(aiao, aiao_clock_reg(stream, AIAO_CRG_CFG1), config->crg1);
	aiao_write(aiao, aiao_clock_reg(stream, AIAO_CRG_CFG1),
		   config->crg1 | AIAO_CRG_CLK_EN);

	if (config->spdif) {
		u32 pad = config->spdif_pad;

		/* Select only our pad; START enables it, STOP leaves it idle. */
		aiao_update_bits(aiao, AIAO_SPDIF_TX_MUX,
				 GENMASK(8 * pad + 3, 8 * pad),
				 config->channel << (8 * pad));
	} else if (stream->port == AIAO_RX0) {
		aiao_update_bits(aiao, AIAO_SWITCH_RX_BCLK, AIAO_RX0_BCLK_SOURCE_MASK, 0);
	} else {
		u32 bclk_mask = GENMASK(config->channel * 4 + 3,
					config->channel * 4);
		u32 bclk_value = (8 + config->channel) << (config->channel * 4);

		aiao_update_bits(aiao, AIAO_SWITCH_TX_BCLK, bclk_mask,
				 bclk_value);
	}

	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_IF_ATTR), config->if_attr);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_DSP_CTRL),
		   config->dsp_ctrl);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_ADDR),
		   config->dma_addr);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_SIZE),
		   config->buffer_bytes);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_ALEMPTY),
		   config->period_bytes);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_TRANS_SIZE),
		   config->period_bytes);
	/* No queued samples survive the required ALSA prepare/refill operation. */
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_WPTR), 0);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_RPTR), 0);

	if (config->spdif) {
		aiao_program_cs(aiao, config, config->cs);
		aiao_write(aiao, aiao_encoder_base(config->channel) +
			   AIAO_SPDIF_CTRL, 0);
	}
}

void aiao_start_locked(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
		       struct snd_pcm_substream *substream, u32 irq_mask)
{
	u32 tx_dsp = aiao_bank_reg(stream, AIAO_TX_DSP_CTRL);

	lockdep_assert_held(&aiao->reg_lock);
	if (stream == &aiao->streams[0])
		aiao_update_locked(aiao, tx_dsp, AIAO_TX_VOLUME_MASK,
				   FIELD_PREP(AIAO_TX_VOLUME_MASK, aiao->volume));
	rcu_assign_pointer(stream->substream, substream);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_INT_CLR), AIAO_TX_INT_ALL);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_INT_ENA), irq_mask);
	aiao_update_locked(aiao, AIAO_INT_ENA, stream->top_irq, stream->top_irq);
	dma_wmb();
	aiao_update_locked(aiao, tx_dsp, AIAO_TX_ENABLE, AIAO_TX_ENABLE);
	if (stream->port == AIAO_SPDIF) {
		u32 enc = aiao_encoder_base(stream->channel);
		u32 pad_enable = BIT(8 * aiao->spdif_pad + 3);

		/* Restore channel numbers before releasing the biphase encoder. */
		aiao_write(aiao, enc + AIAO_SPDIF_CS3, aiao_cs3_value(stream->config.cs));
		aiao_update_locked(aiao, AIAO_SPDIF_TX_MUX, pad_enable, pad_enable);
		aiao_write(aiao, enc + AIAO_SPDIF_CTRL, AIAO_SPDIF_EN);
	}
}

static int aiao_disable_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
			       bool pause)
{
	u32 val, trans_size, irq_mask, top_mask;
	bool active;
	int ret = 0;
	const u32 tx_dsp = aiao_bank_reg(stream, AIAO_TX_DSP_CTRL);
	const u32 position = aiao_position_reg(stream);
	const u32 tx_trans = aiao_bank_reg(stream, AIAO_TX_TRANS_SIZE);
	const u32 tx_int_ena = aiao_bank_reg(stream, AIAO_TX_INT_ENA);
	const u32 tx_int_clr = aiao_bank_reg(stream, AIAO_TX_INT_CLR);
	const u32 top_irq = stream->top_irq;
	const unsigned int settle_us = 500;

	if (READ_ONCE(aiao->hw_state) == AIAO_HW_OFF)
		return 0;

	/* A failed PAUSE must leave the running stream and its IRQs intact. */
	scoped_guard(spinlock_irqsave, &aiao->reg_lock) {
		active = rcu_access_pointer(stream->substream);
		irq_mask = aiao_read(aiao, tx_int_ena);
		top_mask = aiao_read(aiao, AIAO_INT_ENA) & top_irq;
		aiao_write(aiao, tx_int_ena, 0);
		aiao_update_locked(aiao, AIAO_INT_ENA, top_irq, 0);
	}
	trans_size = aiao_read(aiao, tx_trans);
	val = aiao_read(aiao, tx_dsp);
	if (active || (val & AIAO_TX_ENABLE) || stream->stop_error) {
		if (val & AIAO_TX_ENABLE) {
			aiao_update_bits(aiao, tx_dsp, AIAO_TX_ENABLE, 0);
			stream->last_pos = aiao_read(aiao, position) &
				AIAO_BUFFER_PTR_MASK;
		}
		aiao_write(aiao, tx_trans, 1);
		aiao_write(aiao, position, 0);
		/* The PCM trigger holds the stream spinlock while DMA settles. */
		udelay(settle_us);
		ret = readl_poll_timeout_atomic(aiao->base + tx_dsp, val,
						val & AIAO_TX_DISABLE_DONE, 10, 1000);
		if (ret)
			dev_warn_ratelimited(aiao->dev,
					     "AIAO port %u stop timed out\n",
					     stream->port);
		if (!ret || pause)
			aiao_write(aiao, position, stream->last_pos);
		aiao_write(aiao, tx_trans, trans_size);
	}

	scoped_guard(spinlock_irqsave, &aiao->reg_lock) {
		/* Linked PAUSE only undoes members preceding the failing one. */
		if (ret && pause && active) {
			aiao_update_locked(aiao, tx_dsp, AIAO_TX_ENABLE, AIAO_TX_ENABLE);
			aiao_write(aiao, tx_int_ena, irq_mask);
			aiao_update_locked(aiao, AIAO_INT_ENA, top_irq, top_mask);
			return ret;
		}
		rcu_assign_pointer(stream->substream, NULL);
	}
	aiao_write(aiao, tx_int_clr, AIAO_TX_INT_ALL);
	if (stream->port == AIAO_SPDIF) {
		u32 enc = aiao_encoder_base(stream->channel);

		/*
		 * Vendor stop sequence: restore channel numbers, then gate the
		 * biphase encoder so the pad goes idle instead of emitting the
		 * tail of the ring.
		 */
		aiao_write(aiao, enc + AIAO_SPDIF_CS3, 0x2010);
		aiao_write(aiao, enc + AIAO_SPDIF_CTRL, 0);
		aiao_update_bits(aiao, AIAO_SPDIF_TX_MUX,
				 BIT(8 * aiao->spdif_pad + 3), 0);
	}
	stream->drain_pad = 0;
	stream->stop_error = ret;
	if (ret)
		WRITE_ONCE(stream->prepared, false);
	return ret;
}

int aiao_stop_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream)
{
	return aiao_disable_stream(aiao, stream, false);
}

int aiao_pause_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream)
{
	return aiao_disable_stream(aiao, stream, true);
}

int aiao_stop_all(struct hi3798cv200_aiao *aiao)
{
	unsigned int i;
	int err = 0;

	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++) {
		struct aiao_stream *stream = &aiao->streams[i];
		int ret;

		if (!stream->config.valid && !stream->stop_error)
			continue;
		WRITE_ONCE(stream->prepared, false);
		ret = aiao_stop_stream(aiao, stream);
		if (ret && !err)
			err = ret;
	}
	return err;
}

static bool aiao_ack_irq(struct hi3798cv200_aiao *aiao,
			 struct aiao_stream *stream, u32 *seen)
{
	u32 top_raw = 0, top_status = 0, status = 0;
	u32 raw = *seen;
	unsigned int attempt;
	u32 tx_int_clr = aiao_bank_reg(stream, AIAO_TX_INT_CLR);
	u32 tx_int_raw = aiao_bank_reg(stream, AIAO_TX_INT_RAW);
	u32 tx_int_status = aiao_bank_reg(stream, AIAO_TX_INT_STATUS);
	u32 tx_int_ena = aiao_bank_reg(stream, AIAO_TX_INT_ENA);
	u32 top_irq = stream->top_irq;

	/*
	 * Bit 1 is level-triggered: empty on TX, full on RX. Mask it
	 * before W1C. Playback will rearm it on refill. Capture reports
	 * overrun and rearms on the next START.
	 */
	for (attempt = 0; attempt < AIAO_IRQ_ACK_RETRIES; attempt++) {
		u32 pending = raw | status;

		*seen |= pending;
		if (pending & AIAO_INT_RING_LIMIT)
			aiao_update_locked(aiao, tx_int_ena, AIAO_INT_RING_LIMIT, 0);
		if (pending)
			aiao_write(aiao, tx_int_clr, pending);
		raw = aiao_read(aiao, tx_int_raw);
		status = aiao_read(aiao, tx_int_status);
		top_raw = aiao_read(aiao, AIAO_INT_RAW);
		top_status = aiao_read(aiao, AIAO_INT_STATUS);
		if (!(status & AIAO_TX_INT_ALL) && !(top_status & top_irq))
			return true;
	}

	aiao_write(aiao, tx_int_ena, 0);
	aiao_update_locked(aiao, AIAO_INT_ENA, top_irq, 0);
	dev_err_ratelimited(aiao->dev,
			    "AIAO TX%u IRQ stayed active after %u acks; masked top=%08x/%08x tx=%08x/%08x\n",
			    stream->channel, AIAO_IRQ_ACK_RETRIES,
			    top_raw, top_status, raw, status);
	return false;
}

/* EMPTY advances hw_ptr outside ALSA's period path. Both PCM formats use zero silence. */
static void aiao_silence_played(struct snd_pcm_runtime *runtime, snd_pcm_uframes_t hw_ptr)
{
	size_t start = frames_to_bytes(runtime, runtime->status->hw_ptr % runtime->buffer_size);
	size_t end = frames_to_bytes(runtime, hw_ptr % runtime->buffer_size);

	if (end < start) {
		memset(runtime->dma_area + start, 0, runtime->dma_bytes - start);
		start = 0;
	}
	memset(runtime->dma_area + start, 0, end - start);
	runtime->silence_start = hw_ptr;
	runtime->silence_filled = runtime->buffer_size;
}

static void aiao_handle_empty(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	snd_pcm_uframes_t pos, hw_ptr, avail;

	/*
	 * EMPTY can mark a short tail. A period notification would let ALSA
	 * infer a full wrap after PAUSE. Recheck RPTR under the PCM lock so
	 * pointer() can publish a refill or the bytes held back by the DMA gap.
	 */
	pos = substream->ops->pointer(substream);
	if (pos == SNDRV_PCM_POS_XRUN)
		goto xrun;
	hw_ptr = runtime->hw_ptr_base + pos;
	if (hw_ptr == runtime->status->hw_ptr)
		return;

	/* The gap bounds progress to less than one ring. Leave the period cursor intact. */
	if (hw_ptr < runtime->status->hw_ptr) {
		hw_ptr += runtime->buffer_size;
		if (hw_ptr >= runtime->boundary) {
			hw_ptr -= runtime->boundary;
			runtime->hw_ptr_wrap += runtime->boundary;
		}
	}
	if (runtime->silence_size >= runtime->boundary)
		aiao_silence_played(runtime, hw_ptr);
	runtime->hw_ptr_base = hw_ptr - pos;
	runtime->status->hw_ptr = hw_ptr;
	runtime->hw_ptr_jiffies = jiffies;
	avail = snd_pcm_playback_avail(runtime);
	runtime->avail_max = max(runtime->avail_max, avail);
	if (runtime->state == SNDRV_PCM_STATE_DRAINING) {
		if (avail >= runtime->buffer_size) {
			substream->ops->trigger(substream, SNDRV_PCM_TRIGGER_DRAIN);
			return;
		}
	} else if (avail >= runtime->stop_threshold) {
		goto xrun;
	}

	/* ALSA also reports data for free-running streams with a fixed appl_ptr. */
	if (snd_pcm_playback_data(substream) &&
	    substream->ops->pointer(substream) == SNDRV_PCM_POS_XRUN)
		goto xrun;
	if (runtime->twake) {
		if (avail >= runtime->twake)
			wake_up(&runtime->tsleep);
	} else if (avail >= runtime->control->avail_min) {
		wake_up(&runtime->sleep);
	}
	return;

xrun:
	/* snd_pcm_stop_xrun() would take the stream lock a second time. */
	snd_pcm_stop(substream, SNDRV_PCM_STATE_XRUN);
}

static bool aiao_handle_irq(struct hi3798cv200_aiao *aiao,
			    struct aiao_stream *stream)
{
	struct snd_pcm_substream *substream;
	bool acked;
	u32 raw;

	guard(rcu)();
	scoped_guard(spinlock_irqsave, &aiao->reg_lock) {
		if (aiao->hw_state == AIAO_HW_OFF)
			return false;
		substream = rcu_dereference(stream->substream);
		if (!substream || !(aiao_read(aiao, AIAO_INT_STATUS) & stream->top_irq))
			return false;
		raw = aiao_read(aiao, aiao_bank_reg(stream, AIAO_TX_INT_RAW));
		acked = aiao_ack_irq(aiao, stream, &raw);
	}

	/*
	 * Never call into ALSA while holding reg_lock. Let ALSA serialize
	 * against concurrent START/PAUSE_RELEASE/STOP under pcm_stream_lock
	 * instead of peeking at runtime->state unlocked here.
	 */
	if (!acked || (stream->port == AIAO_RX0 && (raw & AIAO_INT_RING_LIMIT))) {
		snd_pcm_stop_xrun(substream);
		return true;
	}

	guard(pcm_stream_lock_irqsave)(substream);
	if (!snd_pcm_running(substream) || rcu_access_pointer(stream->substream) != substream)
		return true;

	/* A padded final period falls short of ALSA's interrupt cursor. */
	if (stream->drain_pad && (raw & AIAO_INT_RING_LIMIT)) {
		u32 rptr = aiao_read(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_RPTR));
		u32 wptr = aiao_read(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_WPTR));

		if (!((rptr ^ wptr) & AIAO_BUFFER_PTR_MASK))
			raw &= ~AIAO_TX_INT_PERIOD;
	}
	if (raw & AIAO_TX_INT_PERIOD)
		snd_pcm_period_elapsed_under_stream_lock(substream);
	if ((raw & AIAO_INT_RING_LIMIT) && snd_pcm_running(substream))
		aiao_handle_empty(substream);
	return true;
}

irqreturn_t hi3798cv200_aiao_irq(int irq, void *data)
{
	struct hi3798cv200_aiao *aiao = data;
	irqreturn_t handled = IRQ_NONE;
	unsigned int i;

	if (READ_ONCE(aiao->hw_state) == AIAO_HW_OFF)
		return IRQ_NONE;

	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++)
		if (aiao_handle_irq(aiao, &aiao->streams[i]))
			handled = IRQ_HANDLED;
	return handled;
}

int aiao_power_on(struct hi3798cv200_aiao *aiao)
{
	unsigned int i;
	u32 val;
	int ret, reset_ret;

	if (READ_ONCE(aiao->hw_state) == AIAO_HW_READY)
		return 0;

	/* CRG restores its parent selectors before device resume_early. */
	ret = clk_set_rate(aiao->bus_clk, 50000000);
	if (ret)
		return ret;
	ret = clk_set_rate(aiao->mclk, aiao->mclk_rate);
	if (ret)
		return ret;
	if (clk_get_rate(aiao->mclk) != aiao->mclk_rate)
		return -ERANGE;

	ret = reset_control_assert(aiao->reset);
	if (ret)
		return ret;
	ret = clk_prepare_enable(aiao->mclk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(aiao->bus_clk);
	if (ret) {
		clk_disable_unprepare(aiao->mclk);
		return ret;
	}

	udelay(1);
	ret = reset_control_deassert(aiao->reset);
	if (ret)
		goto assert_reset;
	ret = readl_poll_timeout(aiao->base + AIAO_STATUS, val, val & BIT(0),
				 1, 1000);
	if (ret) {
		dev_err(aiao->dev, "controller did not leave reset\n");
		goto assert_reset;
	}

	aiao_update_bits(aiao, AIAO_OUTSTANDING, AIAO_OUTSTANDING_MASK, 2);
	aiao_write(aiao, AIAO_INT_ENA, 0);
	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++) {
		aiao_restore_config(aiao, &aiao->streams[i]);
		aiao->streams[i].stop_error = 0;
	}
	scoped_guard(spinlock_irqsave, &aiao->reg_lock)
		WRITE_ONCE(aiao->hw_state, AIAO_HW_READY);
	return 0;

assert_reset:
	reset_ret = reset_control_assert(aiao->reset);
	if (reset_ret)
		dev_err(aiao->dev, "failed to reassert reset: %d\n", reset_ret);
	clk_disable_unprepare(aiao->bus_clk);
	clk_disable_unprepare(aiao->mclk);
	return ret;
}
