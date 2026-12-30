// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200/Hi3798MV310/GK6323 AIAO PCM driver.
 *
 * The controller consumes complete bursts from a circular DMA buffer.
 * Only a draining stream can extend the last burst with silence.
 *
 * Three transmit DAIs are exposed:
 *   DAI 0 - board-selected I2S bank (the internal Tianlai DAC on Q10 Pro);
 *   DAI 1 - internal HDMI I2S bank (TX3 on CV200, TX2 on MV310);
 *   DAI 2 - S/PDIF transmitter.  A SPDIF-TX DMA bank feeds the matching
 *           SPDIF encoder ("SPDIFER"), which drives the optical/coaxial
 *           pad selected by AIAO_SPDIF_TX_MUX.  The encoder's channel
 *           status comes from the ALSA IEC958 control, so IEC 61937
 *           (AC-3/DTS) bursts pass through bit-exact: the TX DSP is
 *           bypassed and the encoder is switched to compressed mode.
 *
 * GK6323 also has an independent I2S capture bank on DAI 3.
 * Each DAI owns a DMA ring. Routes sharing a bank or an interrupt bit
 * exclude one another. IEC958 defaults apply at prepare.
 */

#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>

#include <sound/asoundef.h>
#include <sound/pcm.h>
#include <sound/pcm_iec958.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/timer.h>
#include <sound/tlv.h>

#include "hi3798cv200-aiao-internal.h"

#define AIAO_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 | \
		    SNDRV_PCM_RATE_12000 | SNDRV_PCM_RATE_16000 | \
		    SNDRV_PCM_RATE_22050 | SNDRV_PCM_RATE_24000 | \
		    SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
		    SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 | \
		    SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 | \
		    SNDRV_PCM_RATE_192000)

/*
 * Consumer S/PDIF covers 32 kHz .. 192 kHz; the IEC 60958 status codes for
 * all seven rates are representable in the encoder.
 */
#define AIAO_SPDIF_RATES (SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			  SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 | \
			  SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 | \
			  SNDRV_PCM_RATE_192000)

static struct aiao_stream *aiao_stream_for(struct hi3798cv200_aiao *aiao,
					   struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	return &aiao->streams[snd_soc_rtd_to_cpu(rtd, 0)->id];
}

static bool aiao_stream_prepared(const struct aiao_stream *stream)
{
	/* Pairs with smp_store_release() in hi3798cv200_aiao_prepare(). */
	return smp_load_acquire(&stream->prepared);
}

static void aiao_trigger_codecs(struct snd_pcm_substream *substream, int cmd)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai;
	int i, ret;

	/* Match ASoC's mute order around its private per-DAI trigger helper. */
	for_each_rtd_codec_dais(rtd, i, dai) {
		const struct snd_soc_dai_ops *ops = dai->driver->ops;

		if (!dai->driver->playback.channels_min || !ops)
			continue;
		if (cmd == SNDRV_PCM_TRIGGER_STOP && ops->mute_unmute_on_trigger)
			snd_soc_dai_digital_mute(dai, 1, substream->stream);
		if (ops->trigger) {
			ret = ops->trigger(substream, cmd, dai);
			if (ret < 0) {
				dev_err_ratelimited(dai->dev, "trigger %d failed: %d\n", cmd, ret);
				continue;
			}
		}
		if (cmd == SNDRV_PCM_TRIGGER_PAUSE_RELEASE && ops->mute_unmute_on_trigger)
			snd_soc_dai_digital_mute(dai, 0, substream->stream);
	}
}

/* Retire only this PCM, even when other members of a linked group are draining. */
static void aiao_retire_queue(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	bool running = snd_pcm_running(substream);

	if (running) {
		runtime->stop_operating = true;
		if (!runtime->trigger_tstamp_latched)
			snd_pcm_gettime(runtime, &runtime->trigger_tstamp);
		runtime->trigger_master = NULL;
	}
	__snd_pcm_set_state(runtime, SNDRV_PCM_STATE_SETUP);
#ifdef CONFIG_SND_PCM_TIMER
	if (running && substream->timer)
		snd_timer_notify(substream->timer, SNDRV_TIMER_EVENT_MSTOP,
				 &runtime->trigger_tstamp);
#endif
	wake_up(&runtime->sleep);
	wake_up(&runtime->tsleep);
}

static void aiao_unprepare_stream(struct aiao_stream *stream)
{
	struct snd_pcm_substream *substream = stream->owner;

	scoped_guard(pcm_stream_lock_irqsave, substream) {
		WRITE_ONCE(stream->prepared, false);
		stream->drain_pad = 0;
		/*
		 * DRAIN can start after hw_free accepted PREPARED. Balance the
		 * codec START before detaching the ring and disabling TX.
		 */
		if (stream->port != AIAO_RX0 && rcu_access_pointer(stream->substream) == substream)
			aiao_trigger_codecs(substream, SNDRV_PCM_TRIGGER_STOP);
		if (substream->runtime->state == SNDRV_PCM_STATE_PREPARED ||
		    snd_pcm_running(substream))
			aiao_retire_queue(substream);
	}
	synchronize_rcu();
}

static void aiao_free_buffer(struct snd_dma_buffer *buffer)
{
	if (buffer->area) {
		snd_dma_free_pages(buffer);
		buffer->area = NULL;
	}
}

static int aiao_release_stream(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream)
{
	int ret;

	/*
	 * ASoC discards hw_free errors and the PCM runtime can disappear.
	 * Detach it, but keep both allocations until DISABLE_DONE or reset.
	 */
	if (stream->owner) {
		aiao_unprepare_stream(stream);
		snd_pcm_set_runtime_buffer(stream->owner, NULL);
	}
	stream->config.valid = false;
	if (aiao->hw_state == AIAO_HW_READY) {
		ret = aiao_stop_stream(aiao, stream);
		if (ret)
			return ret;
		aiao_write(aiao, aiao_clock_reg(stream, AIAO_CRG_CFG1), 0);
		aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_ADDR), 0);
		aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_SIZE), 0);
		if (stream->port == AIAO_SPDIF)
			aiao_write(aiao, aiao_encoder_base(stream->channel) +
				   AIAO_SPDIF_CTRL, 0);
	} else if (stream->stop_error) {
		return stream->stop_error;
	}
	aiao_free_buffer(&stream->packed);
	aiao_free_buffer(&stream->pcm);
	return 0;
}

static int aiao_claim_stream(struct hi3798cv200_aiao *aiao,
			     struct aiao_stream *stream,
			     struct snd_pcm_substream *substream)
{
	struct aiao_stream *other;
	unsigned int i;
	int ret;

	guard(rwsem_write)(&aiao->hw_rwsem);
	if (aiao->hw_state != AIAO_HW_READY)
		return -ESTRPIPE;
	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++) {
		other = &aiao->streams[i];
		if (other->top_irq != stream->top_irq &&
		    aiao_bank_reg(other, 0) != aiao_bank_reg(stream, 0))
			continue;
		if (other->owner)
			return -EBUSY;
		/* An alias must not bypass a previous owner's failed disable. */
		if (other->stop_error || other->pcm.area) {
			ret = aiao_release_stream(aiao, other);
			if (ret)
				return ret;
		}
	}
	stream->owner = substream;
	return 0;
}

static const struct snd_pcm_hardware hi3798cv200_aiao_pcm_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_NO_REWINDS |
		SNDRV_PCM_INFO_DRAIN_TRIGGER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
	.rates = AIAO_RATES,
	.rate_min = 8000,
	.rate_max = 192000,
	.channels_min = 2,
	.channels_max = 8,
	.period_bytes_min = AIAO_BUFFER_ALIGN,
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 128,
	.buffer_bytes_max = AIAO_BUFFER_BYTES_MAX,
};

/*
 * Deep standby loses the FIFO as well as the DMA registers.  Do not advertise
 * INFO_RESUME: ALSA leaves the stream SUSPENDED, snd_pcm_resume() returns
 * -ENOSYS, and userspace must prepare/refill it.  prepare resets both hardware
 * byte positions to zero before ALSA resets hw_ptr/appl_ptr to that origin.
 * PAUSE retains the live ring; system resume never replays its old pointers.
 */

static int hi3798cv200_aiao_open(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &hi3798cv200_aiao_pcm_hardware);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		runtime->hw.info &= ~SNDRV_PCM_INFO_DRAIN_TRIGGER;
		runtime->hw.channels_min = 1;
	}

	/*
	 * The 24-bit DMA path consumes the most significant bits of a word,
	 * not ALSA S24_LE's low three bytes. Let userspace convert to S32.
	 */
	ret = snd_pcm_hw_constraint_msbits(runtime, 0, 32, 24);
	if (ret < 0)
		return ret;

	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					 AIAO_BUFFER_ALIGN);
	if (ret < 0)
		return ret;

	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
					 AIAO_BUFFER_ALIGN);
	if (ret < 0)
		return ret;

	ret = snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;
	return aiao_claim_stream(aiao, aiao_stream_for(aiao, substream), substream);
}

static int hi3798cv200_aiao_close(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);

	synchronize_irq(aiao->irq);
	guard(rwsem_write)(&aiao->hw_rwsem);
	if (stream->owner == substream) {
		cancel_work_sync(&stream->unpause_work);
		stream->owner = NULL;
	}
	return 0;
}

static int hi3798cv200_aiao_sync_stop(struct snd_soc_component *component,
				      struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);

	/* Drain callbacks that observed the substream before STOP cleared it. */
	synchronize_irq(aiao->irq);
	return 0;
}

/*
 * AIAO TX supports mono, stereo, and 8-slot encodings. CEA slots 0..5 are FL FR
 * LFE FC RL RR; the unused final pair must be silent, not a repeat of the next
 * frame. This is the only unavoidable data copy; stereo/eight-channel mmap
 * stays directly backed by the hardware DMA ring.
 */
static void aiao_expand_6ch(void *dst, const void *src, size_t frames,
			    unsigned int sample_bytes)
{
	u8 *out = dst;
	const u8 *in = src;

	while (frames--) {
		memcpy(out, in, 6 * sample_bytes);
		memset(out + 6 * sample_bytes, 0, 2 * sample_bytes);
		out += 8 * sample_bytes;
		in += 6 * sample_bytes;
	}
}

static void aiao_pack_frames(struct aiao_stream *stream, struct snd_pcm_runtime *runtime,
			     snd_pcm_uframes_t offset, snd_pcm_uframes_t frames)
{
	snd_pcm_uframes_t count = min(frames, runtime->buffer_size - offset);

	aiao_expand_6ch(stream->packed.area + offset * stream->config.frame_bytes,
			stream->pcm.area + frames_to_bytes(runtime, offset),
			count, runtime->sample_bits / 8);
	if (frames > count)
		aiao_expand_6ch(stream->packed.area, stream->pcm.area,
				frames - count, runtime->sample_bits / 8);
}

static int hi3798cv200_aiao_hw_params(struct snd_soc_component *component,
				      struct snd_pcm_substream *substream,
				      struct snd_pcm_hw_params *params)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct aiao_config *config = &stream->config;
	u32 precision, if_attr, crg1;
	size_t buffer_bytes = params_buffer_bytes(params);
	size_t period_bytes = params_period_bytes(params);
	unsigned int channels = params_channels(params);
	unsigned int sample_bytes = snd_pcm_format_physical_width(params_format(params)) / 8;
	unsigned int hw_channels = channels == 6 ? 8 : channels;
	struct snd_dma_buffer *ring = &stream->pcm;
	bool spdif = stream->port == AIAO_SPDIF;
	bool capture = stream->port == AIAO_RX0;
	int ret;

	guard(rwsem_read)(&aiao->hw_rwsem);
	ret = aiao_release_stream(aiao, stream);
	if (ret)
		return ret;
	if (aiao->hw_state != AIAO_HW_READY)
		return -ESTRPIPE;
	if (capture) {
		if (channels != 1 && channels != 2 && channels != 8)
			return -EINVAL;
	} else if (channels != 2 &&
		   (stream->port != AIAO_HDMI || !aiao->hdmi_multichannel ||
		    (channels != 6 && channels != 8))) {
		return -EINVAL;
	}

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		precision = 1;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		precision = 2;
		break;
	default:
		return -EINVAL;
	}

	/* Managed PCM allocation could replace an active ring before this op. */
	ret = snd_dma_alloc_dir_pages(SNDRV_DMA_TYPE_DEV, aiao->dev,
				      capture ? DMA_FROM_DEVICE : DMA_TO_DEVICE,
				      buffer_bytes, &stream->pcm);
	if (ret)
		return ret;
	if (channels == 6) {
		buffer_bytes = params_buffer_size(params) * 8 * sample_bytes;
		period_bytes = params_period_size(params) * 8 * sample_bytes;
		ring = &stream->packed;
		ret = snd_dma_alloc_dir_pages(SNDRV_DMA_TYPE_DEV, aiao->dev,
					      DMA_TO_DEVICE, buffer_bytes, ring);
		if (ret)
			goto free_buffers;
	}
	if (!IS_ALIGNED(ring->addr, AIAO_BUFFER_ALIGN) || upper_32_bits(ring->addr)) {
		ret = -EINVAL;
		goto free_buffers;
	}
	snd_pcm_set_runtime_buffer(substream, &stream->pcm);
	runtime->dma_bytes = params_buffer_bytes(params);

	if (spdif) {
		/*
		 * The SPDIF-TX bank only has the channel-count and precision
		 * fields; there is no SD source mux.
		 */
		if_attr = FIELD_PREP(AIAO_TX_PRECISION_MASK, precision) |
			  FIELD_PREP(AIAO_TX_CHANNELS_MASK, 1);
		/* 256 fs MCLK, BCLK = 128 fs (biphase cell rate), frame = 128 BCLK. */
		crg1 = FIELD_PREP(AIAO_CRG_BCLK_DIV_MASK,
				  AIAO_CRG_BCLK_DIV_128FS) |
		       FIELD_PREP(AIAO_CRG_FSCLK_DIV_MASK, AIAO_CRG_FS_DIV_128FS);
	} else {
		u32 count = hw_channels == 8 ? 3 : hw_channels - 1;

		if_attr = FIELD_PREP(AIAO_TX_PRECISION_MASK, precision) |
			  FIELD_PREP(AIAO_TX_CHANNELS_MASK, count) |
			  FIELD_PREP(AIAO_TX_SOURCE_MASK, stream->channel) |
			  FIELD_PREP(AIAO_TX_SD0_MASK, 0) |
			  FIELD_PREP(AIAO_TX_SD1_MASK, 1) |
			  FIELD_PREP(AIAO_TX_SD2_MASK, 2) |
			  FIELD_PREP(AIAO_TX_SD3_MASK, 3);
		crg1 = FIELD_PREP(AIAO_CRG_BCLK_DIV_MASK,
				  AIAO_CRG_BCLK_DIV_64FS) |
		       FIELD_PREP(AIAO_CRG_FSCLK_DIV_MASK, AIAO_CRG_FS_DIV_64FS);
		if (capture)
			crg1 |= aiao->rx_clock;
	}

	memset(config, 0, sizeof(*config));
	config->crg0 = FIELD_PREP(AIAO_CRG_MCLK_DIV_MASK,
				  aiao_mclk_div(aiao, params_rate(params)));
	config->crg1 = crg1;
	config->if_attr = if_attr;
	config->dma_addr = lower_32_bits(ring->addr);
	config->buffer_bytes = buffer_bytes;
	config->period_bytes = period_bytes;
	config->channel = stream->channel;
	config->spdif_pad = aiao->spdif_pad;
	config->rate = params_rate(params);
	config->sample_bits = precision == 1 ? 16 : 24;
	config->spdif = spdif;
	config->frame_bytes = hw_channels * sample_bytes;
	config->hdmi_bypass = stream->port == AIAO_HDMI &&
			      (stream->channel == 3 ||
			       (aiao->hdmi_multichannel && channels > 2));
	if (spdif)
		aiao_build_cs(aiao, substream, config, config->cs);
	config->dsp_ctrl = capture ? AIAO_TX_BYPASS : aiao_dsp_ctrl_value(config);
	config->valid = true;

	stream->last_pos = 0;
	aiao_restore_config(aiao, stream);

	dev_dbg(aiao->dev, "AIAO port %u%s: %u Hz, %u significant bits%s\n",
		stream->port, spdif ? " (S/PDIF)" : "",
		params_rate(params), precision == 1 ? 16 : 24,
		config->cs[0] & IEC958_AES0_NONAUDIO ? ", non-audio" : "");
	return 0;

free_buffers:
	aiao_free_buffer(&stream->packed);
	aiao_free_buffer(&stream->pcm);
	return ret;
}

static int hi3798cv200_aiao_hw_free(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);

	guard(rwsem_read)(&aiao->hw_rwsem);
	return aiao_release_stream(aiao, stream);
}

static void aiao_reset_ring(struct hi3798cv200_aiao *aiao,
			    struct aiao_stream *stream, u32 frame)
{
	u32 pos = frame * stream->config.frame_bytes;

	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_WPTR), pos);
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_RPTR), pos);
	stream->last_pos = pos;
	stream->packed_appl = frame;
	stream->drain_pad = 0;
}

static bool aiao_free_running(const struct snd_pcm_runtime *runtime)
{
	return runtime->stop_threshold >= runtime->boundary &&
	       runtime->state != SNDRV_PCM_STATE_DRAINING;
}

static u32 aiao_read_position(struct hi3798cv200_aiao *aiao, const struct aiao_stream *stream)
{
	return aiao_read(aiao, aiao_position_reg(stream)) & AIAO_BUFFER_PTR_MASK;
}

/* The DMA gap bounds progress since ALSA's last hw_ptr update to less than one ring. */
static snd_pcm_sframes_t aiao_dma_advanced(const struct snd_pcm_runtime *runtime,
					   const struct aiao_stream *stream, u32 rptr)
{
	snd_pcm_uframes_t hw_pos = READ_ONCE(runtime->status->hw_ptr) % runtime->buffer_size;
	snd_pcm_uframes_t pos = rptr / stream->config.frame_bytes;

	return (pos + runtime->buffer_size - hw_pos) % runtime->buffer_size;
}

static void aiao_set_wptr(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
			  u32 rptr, u32 pending)
{
	u32 reg = aiao_bank_reg(stream, AIAO_TX_BUF_WPTR);
	u32 size = stream->config.buffer_bytes;
	u32 pos = (rptr + pending) % size;
	u32 old = aiao_read(aiao, reg) & AIAO_BUFFER_PTR_MASK;

	if (pos == old)
		return;

	/* Serialize the new window and stale EMPTY latch with IRQ acknowledgment. */
	guard(spinlock_irqsave)(&aiao->reg_lock);
	dma_wmb();
	aiao_write(aiao, reg, pos);
	if (pending < AIAO_DMA_GAP || pending <= (old + size - rptr) % size)
		return;
	if (aiao->hw_state == AIAO_HW_READY && rcu_access_pointer(stream->substream) &&
	    (aiao_read(aiao, AIAO_INT_ENA) & stream->top_irq) &&
	    (aiao_read(aiao, aiao_bank_reg(stream, AIAO_TX_DSP_CTRL)) & AIAO_TX_ENABLE)) {
		aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_INT_CLR), AIAO_INT_RING_LIMIT);
		aiao_update_locked(aiao, aiao_bank_reg(stream, AIAO_TX_INT_ENA),
				   AIAO_INT_RING_LIMIT, AIAO_INT_RING_LIMIT);
	}
}

static int aiao_publish_window(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
			       struct snd_pcm_runtime *runtime, u32 rptr)
{
	snd_pcm_sframes_t buffer_frames = runtime->buffer_size;
	size_t buffer_bytes = stream->config.buffer_bytes;
	unsigned int stride = stream->config.frame_bytes;
	bool free_running = aiao_free_running(runtime);
	snd_pcm_sframes_t hw_avail, advanced;
	size_t bytes, pending;

	if (!buffer_bytes || stream->drain_pad)
		return 0;
	if (rptr >= buffer_bytes)
		return -EIO;

	/* DMA must not lap ALSA's cached hw_ptr between pointer updates. */
	bytes = buffer_bytes - AIAO_DMA_GAP;

	/*
	 * PREPARED drain starts TX without a subsequent DRAIN trigger.
	 * Once running, dmix must play through sub-burst appl_ptr tails.
	 */
	hw_avail = snd_pcm_playback_hw_avail(runtime);
	advanced = aiao_dma_advanced(runtime, stream, rptr);
	if (!free_running || (runtime->state == SNDRV_PCM_STATE_PREPARED && hw_avail > 0)) {
		/* Only ACK has copied newly committed six-channel frames. */
		if (stream->packed.area &&
		    READ_ONCE(runtime->control->appl_ptr) != stream->packed_appl)
			return 0;
		if (hw_avail < 0 || hw_avail > buffer_frames)
			return -EPIPE;
		bytes = min(bytes, (size_t)hw_avail * stride);
	}

	/* RESET can move the burst origin. Round relative to the live RPTR. */
	if ((size_t)advanced * stride > bytes)
		return -EPIPE;
	pending = bytes - advanced * stride;
	if (runtime->state == SNDRV_PCM_STATE_DRAINING && pending % AIAO_DMA_GAP) {
		u8 *ring = stream->packed.area ?: stream->pcm.area;
		size_t end = (rptr + pending) % buffer_bytes;
		size_t pad = AIAO_DMA_GAP - pending % AIAO_DMA_GAP;
		size_t first = min(pad, buffer_bytes - end);

		/* The gap limit is burst aligned, so rounding up still fits. */
		memset(ring + end, 0, first);
		memset(ring, 0, pad - first);
		stream->drain_pad = pad;
		pending += pad;
	} else {
		pending = round_down(pending, AIAO_DMA_GAP);
	}

	/* dmix can change any unplayed frame without an ACK. */
	if (free_running && stream->packed.area)
		aiao_pack_frames(stream, runtime, rptr / stride, pending / stride);
	aiao_set_wptr(aiao, stream, rptr, pending);
	return 0;
}

static int aiao_start(struct hi3798cv200_aiao *aiao, struct aiao_stream *stream,
		      struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	if (stream->port != AIAO_RX0 && aiao_free_running(runtime)) {
		/* ALSA initializes unused samples only after START or RESET. */
		if (runtime->silence_size >= runtime->boundary &&
		    runtime->state != SNDRV_PCM_STATE_PAUSED &&
		    READ_ONCE(runtime->control->appl_ptr) == runtime->status->hw_ptr)
			memset(stream->pcm.area, 0, runtime->dma_bytes);
		ret = aiao_publish_window(aiao, stream, runtime, stream->last_pos);
		if (ret < 0)
			return ret;
	}

	/* Keep packing outside reg_lock, then serialize TX enable with suspend. */
	guard(spinlock_irqsave)(&aiao->reg_lock);
	if (aiao->hw_state != AIAO_HW_READY)
		return -ESTRPIPE;
	aiao_start_locked(aiao, stream, substream, AIAO_TX_INT_PERIOD | AIAO_INT_RING_LIMIT);
	return 0;
}

static int hi3798cv200_aiao_ioctl(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream,
				  unsigned int cmd, void *arg)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	u32 frame = 0;
	int ret;

	if (cmd != SNDRV_PCM_IOCTL1_RESET)
		return snd_pcm_lib_ioctl(substream, cmd, arg);

	guard(rwsem_read)(&aiao->hw_rwsem);
	guard(pcm_stream_lock_irqsave)(substream);
	if (runtime->state == SNDRV_PCM_STATE_DRAINING)
		return -EBUSY;
	if (runtime->state == SNDRV_PCM_STATE_RUNNING) {
		if (aiao->hw_state != AIAO_HW_READY || !aiao_stream_prepared(stream) ||
		    rcu_access_pointer(stream->substream) != substream)
			return -ESTRPIPE;

		/* Freeze the DMA side before moving both cursors to its position. */
		ret = aiao_pause_stream(aiao, stream);
		if (ret)
			return ret;
		frame = (stream->last_pos / stream->config.frame_bytes) % runtime->buffer_size;
	}

	if (aiao->hw_state == AIAO_HW_READY && aiao_stream_prepared(stream))
		aiao_reset_ring(aiao, stream, frame);

	/* A pending period IRQ can run before ALSA reacquires the stream lock. */
	runtime->status->hw_ptr = frame;
	runtime->control->appl_ptr = frame;
	runtime->hw_ptr_base = 0;
	runtime->hw_ptr_wrap = 0;
	runtime->hw_ptr_interrupt = frame - frame % runtime->period_size;
	runtime->hw_ptr_jiffies = jiffies;
	if (runtime->state == SNDRV_PCM_STATE_RUNNING)
		return aiao_start(aiao, stream, substream);
	return 0;
}

static int hi3798cv200_aiao_prepare(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	int ret;

	guard(rwsem_read)(&aiao->hw_rwsem);
	if (aiao->hw_state != AIAO_HW_READY)
		return -ESTRPIPE;
	aiao_unprepare_stream(stream);
	ret = aiao_stop_stream(aiao, stream);
	if (ret)
		return ret;
	if (!stream->config.valid)
		return -EINVAL;
	if (stream->config.spdif) {
		/* Apply defaults only at prepare, never mid-burst or while paused. */
		aiao_build_cs(aiao, substream, &stream->config, stream->config.cs);
		stream->config.dsp_ctrl = aiao_dsp_ctrl_value(&stream->config);
		aiao_program_cs(aiao, &stream->config, stream->config.cs);
	}
	aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_DSP_CTRL), stream->config.dsp_ctrl);
	aiao_reset_ring(aiao, stream, 0);
	/* Pairs with smp_load_acquire() in trigger/pointer/ack. */
	smp_store_release(&stream->prepared, true);
	return 0;
}

/* The stream lock excludes aiao_unprepare_stream() and ring replacement. */
static bool aiao_ring_matches(const struct aiao_stream *stream,
			      struct snd_pcm_substream *substream)
{
	const struct snd_pcm_runtime *runtime = substream->runtime;
	const struct aiao_config *config = &stream->config;
	const struct snd_dma_buffer *ring = &stream->pcm;

	if (runtime->dma_buffer_p != ring || !runtime->dma_area ||
	    runtime->dma_area != ring->area || runtime->dma_addr != ring->addr ||
	    runtime->dma_bytes != snd_pcm_lib_buffer_bytes(substream) ||
	    runtime->dma_bytes > ring->bytes)
		return false;

	if (runtime->channels == 6)
		ring = &stream->packed;
	return config->valid && ring->area && config->dma_addr == ring->addr &&
	       config->buffer_bytes <= ring->bytes &&
	       config->buffer_bytes == runtime->buffer_size * config->frame_bytes;
}

static void aiao_unpause_work(struct work_struct *work)
{
	struct aiao_stream *stream = container_of(work, struct aiao_stream, unpause_work);
	struct snd_pcm_substream *substream = stream->owner;

	/* close drains this work before releasing the owner. */
	guard(pcm_stream_lock_irqsave)(substream);
	if (snd_pcm_running(substream) && rcu_access_pointer(stream->substream) == substream)
		aiao_trigger_codecs(substream, SNDRV_PCM_TRIGGER_PAUSE_RELEASE);
}

static void aiao_undo_linked_pause(struct aiao_stream *stream,
				   struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_component *component;
	enum snd_soc_trigger_order order = SND_SOC_TRIGGER_ORDER_DEFAULT;
	int i;

	/*
	 * STOP normally calls DAIs first. With LDC order the DAI pause is
	 * still pending, so wait for the PCM lock after the trigger chain.
	 */
	for_each_rtd_components(rtd, i, component)
		if (component->driver->trigger_stop)
			order = component->driver->trigger_stop;
	if (rtd->dai_link->trigger_stop)
		order = rtd->dai_link->trigger_stop;

	if (order == SND_SOC_TRIGGER_ORDER_LDC)
		schedule_work(&stream->unpause_work);
	else
		aiao_trigger_codecs(substream, SNDRV_PCM_TRIGGER_PAUSE_RELEASE);
}

static int hi3798cv200_aiao_trigger(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream,
				    int cmd)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE: {
		guard(rcu)();

		if (READ_ONCE(aiao->hw_state) != AIAO_HW_READY ||
		    !aiao_stream_prepared(stream) || stream->stop_error ||
		    !aiao_ring_matches(stream, substream))
			return -ESTRPIPE;
		if (cmd == SNDRV_PCM_TRIGGER_PAUSE_RELEASE) {
			/* ALSA backdates this before trigger. The ring was frozen. */
			substream->runtime->hw_ptr_jiffies = jiffies;
			/* PAUSE failure already restored the running transmitter. */
			if (rcu_access_pointer(stream->substream) == substream)
				return 0;
		}

		return aiao_start(aiao, stream, substream);
	}

	case SNDRV_PCM_TRIGGER_RESUME:
		/* FIFO contents were lost; only prepare/refill can restart safely. */
		return -EOPNOTSUPP;

	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		scoped_guard(rcu) {
			if (cmd == SNDRV_PCM_TRIGGER_SUSPEND)
				WRITE_ONCE(stream->prepared, false);
			if (READ_ONCE(aiao->hw_state) != AIAO_HW_READY ||
			    !rcu_access_pointer(stream->substream))
				return 0;
			if (cmd != SNDRV_PCM_TRIGGER_PAUSE_PUSH)
				return aiao_stop_stream(aiao, stream);
			ret = aiao_pause_stream(aiao, stream);
		}
		/* ALSA only invokes undo on the failing stream if it is unlinked. */
		if (ret && snd_pcm_stream_linked(substream) &&
		    substream->runtime->state == SNDRV_PCM_STATE_RUNNING)
			aiao_undo_linked_pause(stream, substream);
		return ret;

	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t
hi3798cv200_aiao_pointer(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	u32 pos;

	guard(rcu)();
	if (READ_ONCE(aiao->hw_state) != AIAO_HW_READY ||
	    !aiao_stream_prepared(stream)) {
		unsigned int stride = READ_ONCE(stream->config.frame_bytes);

		return stride ? READ_ONCE(stream->last_pos) / stride : 0;
	}
	pos = aiao_read_position(aiao, stream);

	if (stream->port != AIAO_RX0 &&
	    aiao_publish_window(aiao, stream, substream->runtime, pos))
		return SNDRV_PCM_POS_XRUN;
	/* Both PERIOD and EMPTY must report only the application frames. */
	if (stream->drain_pad) {
		u32 wptr = aiao_read(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_WPTR));
		u32 size = stream->config.buffer_bytes;

		if (pos == (wptr & AIAO_BUFFER_PTR_MASK))
			pos = (pos + size - stream->drain_pad) % size;
	}
	stream->last_pos = pos;
	return pos / stream->config.frame_bytes;
}

/* SYNC_PTR must not publish new frames between RESET and ALSA's post_reset. */
DEFINE_CLASS(aiao_buffer_access, struct snd_pcm_runtime *, {
	if (_T)
		atomic_dec(&_T->buffer_accessing);
},
	     atomic_inc_unless_negative(&runtime->buffer_accessing) ? runtime : NULL,
	     struct snd_pcm_runtime *runtime)

static int hi3798cv200_aiao_ack(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct aiao_stream *stream = aiao_stream_for(aiao, substream);
	u32 rptr;
	snd_pcm_uframes_t appl, frames;

	CLASS(aiao_buffer_access, runtime)(substream->runtime);
	if (!runtime)
		return -EBUSY;
	if (runtime->state == SNDRV_PCM_STATE_DRAINING)
		return -EBADFD;
	guard(rcu)();
	if (READ_ONCE(aiao->hw_state) != AIAO_HW_READY ||
	    !aiao_stream_prepared(stream))
		return -ESTRPIPE;
	if (stream->port == AIAO_RX0) {
		u32 consumed = (READ_ONCE(runtime->control->appl_ptr) % runtime->buffer_size) *
			       stream->config.frame_bytes;

		/* Finish reading the DMA buffer before returning it to the producer. */
		dma_mb();
		aiao_write(aiao, aiao_bank_reg(stream, AIAO_TX_BUF_RPTR),
			   round_down(consumed, AIAO_DMA_GAP));
		return 0;
	}
	/* An explicit commit includes the tail held back by the DMA gap. */
	if (stream->packed.area) {
		if (!aiao_ring_matches(stream, substream))
			return -ESTRPIPE;
		appl = READ_ONCE(runtime->control->appl_ptr);
		frames = appl >= stream->packed_appl ? appl - stream->packed_appl :
			appl + runtime->boundary - stream->packed_appl;
		if (frames > runtime->buffer_size)
			return -EPIPE;
		aiao_pack_frames(stream, runtime, stream->packed_appl % runtime->buffer_size,
				 frames);
		stream->packed_appl = appl;
	}
	rptr = aiao_read_position(aiao, stream);

	return aiao_publish_window(aiao, stream, runtime, rptr);
}

/*
 * IEC958 control.  It belongs to the S/PDIF PCM device so that alsa-lib's
 * iec958 plugin and applications using AES0..AES3 find it on the same
 * device number they opened.
 */
static int hi3798cv200_aiao_iec958_info(struct snd_kcontrol *kcontrol,
					struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_IEC958;
	uinfo->count = 1;
	return 0;
}

static int hi3798cv200_aiao_iec958_get(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct hi3798cv200_aiao *aiao = snd_kcontrol_chip(kcontrol);
	unsigned long flags;

	memset(&ucontrol->value.iec958, 0, sizeof(ucontrol->value.iec958));
	spin_lock_irqsave(&aiao->reg_lock, flags);
	memcpy(ucontrol->value.iec958.status, aiao->iec958,
	       sizeof(aiao->iec958));
	spin_unlock_irqrestore(&aiao->reg_lock, flags);
	return 0;
}

/*
 * Consumer mode only. Rate/word length are derived from hw_params, and
 * AES3 bits 6/7 are reserved by this encoder.
 */
static const u8 aiao_iec958_mask[] = {
	IEC958_AES0_NONAUDIO | IEC958_AES0_CON_NOT_COPYRIGHT |
		IEC958_AES0_CON_EMPHASIS | IEC958_AES0_CON_MODE,
	IEC958_AES1_CON_CATEGORY | IEC958_AES1_CON_ORIGINAL,
	IEC958_AES2_CON_SOURCE | IEC958_AES2_CON_CHANNEL,
	IEC958_AES3_CON_CLOCK,
};

static int hi3798cv200_aiao_iec958_put(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	struct hi3798cv200_aiao *aiao = snd_kcontrol_chip(kcontrol);
	unsigned long flags;
	u8 status[ARRAY_SIZE(aiao_iec958_mask)];
	unsigned int i;
	bool changed;

	if (ucontrol->value.iec958.status[0] & IEC958_AES0_PROFESSIONAL)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(status); i++)
		status[i] = ucontrol->value.iec958.status[i] & aiao_iec958_mask[i];

	spin_lock_irqsave(&aiao->reg_lock, flags);
	changed = memcmp(aiao->iec958, status, sizeof(status));
	if (changed)
		memcpy(aiao->iec958, status, sizeof(status));
	spin_unlock_irqrestore(&aiao->reg_lock, flags);

	return changed;
}

static int hi3798cv200_aiao_iec958_mask_get(struct snd_kcontrol *kcontrol,
					    struct snd_ctl_elem_value *ucontrol)
{
	memset(&ucontrol->value.iec958, 0, sizeof(ucontrol->value.iec958));
	memcpy(ucontrol->value.iec958.status, aiao_iec958_mask,
	       sizeof(aiao_iec958_mask));
	return 0;
}

static const struct snd_kcontrol_new hi3798cv200_aiao_iec958_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.name = SNDRV_CTL_NAME_IEC958("", PLAYBACK, DEFAULT),
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE,
		.info = hi3798cv200_aiao_iec958_info,
		.get = hi3798cv200_aiao_iec958_get,
		.put = hi3798cv200_aiao_iec958_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.name = SNDRV_CTL_NAME_IEC958("", PLAYBACK, MASK),
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = hi3798cv200_aiao_iec958_info,
		.get = hi3798cv200_aiao_iec958_mask_get,
	},
};

/* TX DSP codes 40..121 are -81..0 dB. Do not boost above unity. */
static const DECLARE_TLV_DB_SCALE(aiao_volume_tlv, -8100, 100, 0);

static int aiao_volume_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *value)
{
	struct hi3798cv200_aiao *aiao = snd_kcontrol_chip(kcontrol);

	guard(spinlock_irqsave)(&aiao->reg_lock);
	value->value.integer.value[0] = aiao->volume - AIAO_VOLUME_MIN;
	return 0;
}

static int aiao_volume_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *value)
{
	struct hi3798cv200_aiao *aiao = snd_kcontrol_chip(kcontrol);
	struct aiao_stream *stream = &aiao->streams[0];
	long volume = value->value.integer.value[0];

	if (volume < 0 || volume > AIAO_VOLUME_UNITY - AIAO_VOLUME_MIN)
		return -EINVAL;
	volume += AIAO_VOLUME_MIN;

	guard(spinlock_irqsave)(&aiao->reg_lock);
	if (aiao->volume == volume)
		return 0;
	aiao->volume = volume;
	if (aiao->hw_state == AIAO_HW_READY && rcu_access_pointer(stream->substream))
		aiao_update_locked(aiao, aiao_bank_reg(stream, AIAO_TX_DSP_CTRL),
				   AIAO_TX_VOLUME_MASK,
				   FIELD_PREP(AIAO_TX_VOLUME_MASK, volume));
	return 1;
}

static const struct snd_kcontrol_new aiao_volume =
	SOC_SINGLE_EXT_TLV("DAC Playback Volume", SND_SOC_NOPM, 0,
			   AIAO_VOLUME_UNITY - AIAO_VOLUME_MIN, 0,
			   aiao_volume_get, aiao_volume_put, aiao_volume_tlv);

static bool aiao_has_dac(struct snd_soc_pcm_runtime *rtd)
{
	return snd_soc_rtd_to_cpu(rtd, 0)->id == 0 &&
	       !strcmp(snd_soc_rtd_to_codec(rtd, 0)->name, "hi3798cv200-tianlai-hifi");
}

static void hi3798cv200_aiao_pcm_destruct(struct snd_soc_component *component,
					  struct snd_pcm *pcm)
{
	struct snd_soc_pcm_runtime *rtd = pcm->private_data;
	struct snd_ctl_elem_id id = {
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.device = pcm->device,
	};
	unsigned int i;

	if (aiao_has_dac(rtd)) {
		id.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
		id.device = 0;
		strscpy(id.name, aiao_volume.name, sizeof(id.name));
		snd_ctl_remove_id(pcm->card, &id);
		return;
	}

	if (snd_soc_rtd_to_cpu(rtd, 0)->id != 2 ||
	    !strcmp(snd_soc_rtd_to_codec(rtd, 0)->name, "spdif-hifi"))
		return;
	for (i = 0; i < ARRAY_SIZE(hi3798cv200_aiao_iec958_controls); i++) {
		strscpy(id.name, hi3798cv200_aiao_iec958_controls[i].name,
			sizeof(id.name));
		snd_ctl_remove_id(pcm->card, &id);
	}
}

static int aiao_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct hi3798cv200_aiao *aiao;
	struct aiao_stream *stream;
	snd_pcm_sframes_t queued;
	u32 rptr;

	if (cmd != SNDRV_PCM_TRIGGER_DRAIN)
		return rtd->ops.trigger(substream, cmd);

	aiao = snd_soc_dai_get_drvdata(snd_soc_rtd_to_cpu(rtd, 0));
	stream = aiao_stream_for(aiao, substream);
	guard(rcu)();
	if (READ_ONCE(aiao->hw_state) != AIAO_HW_READY || !aiao_stream_prepared(stream))
		return -ESTRPIPE;

	queued = snd_pcm_playback_hw_avail(runtime);
	rptr = aiao_read_position(aiao, stream);
	if (rptr >= stream->config.buffer_bytes)
		return -EIO;

	/*
	 * Free-running DMA can pass a late commit before the next period IRQ.
	 * Otherwise publish the tail even if EMPTY has already been masked.
	 */
	if (queued > 0 && (stream->drain_pad || runtime->stop_threshold < runtime->boundary ||
			   queued > aiao_dma_advanced(runtime, stream, rptr)))
		return aiao_publish_window(aiao, stream, runtime, rptr);

	/* No further pointer advance will wake ALSA after an empty RESET. */
	rtd->ops.trigger(substream, SNDRV_PCM_TRIGGER_STOP);
	aiao_retire_queue(substream);
	return 0;
}

static int hi3798cv200_aiao_pcm_construct(struct snd_soc_component *component,
					  struct snd_soc_pcm_runtime *rtd)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(component->dev);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_card *card = rtd->card->snd_card;
	struct snd_kcontrol *kcontrol;
	typeof(rtd->ops) *ops;
	int ret, i;

	if (cpu_dai->id == AIAO_RX0)
		return 0;

	/* soc_pcm_trigger() does not forward DRAIN to component drivers. */
	ops = devm_kmemdup(rtd->dev, &rtd->ops, sizeof(*ops), GFP_KERNEL);
	if (!ops)
		return -ENOMEM;
	ops->trigger = aiao_pcm_trigger;
	snd_pcm_set_ops(rtd->pcm, SNDRV_PCM_STREAM_PLAYBACK, ops);

	if (aiao_has_dac(rtd)) {
		kcontrol = snd_ctl_new1(&aiao_volume, aiao);
		if (!kcontrol)
			return -ENOMEM;
		return snd_ctl_add(card, kcontrol);
	}

	if (cpu_dai->id != 2 ||
	    !strcmp(snd_soc_rtd_to_codec(rtd, 0)->name, "spdif-hifi"))
		return 0;

	for (i = 0; i < ARRAY_SIZE(hi3798cv200_aiao_iec958_controls); i++) {
		kcontrol = snd_ctl_new1(&hi3798cv200_aiao_iec958_controls[i],
					aiao);
		if (!kcontrol) {
			ret = -ENOMEM;
			goto err_controls;
		}
		kcontrol->id.device = rtd->pcm->device;
		ret = snd_ctl_add(card, kcontrol);
		if (ret)
			goto err_controls;
	}
	dev_dbg(component->dev, "IEC958 controls on PCM device %u\n",
		rtd->pcm->device);
	return 0;

err_controls:
	hi3798cv200_aiao_pcm_destruct(component, rtd->pcm);
	return ret;
}

static const struct snd_soc_component_driver hi3798cv200_aiao_component = {
	.name = "hi3798cv200-aiao",
	.open = hi3798cv200_aiao_open,
	.close = hi3798cv200_aiao_close,
	.ioctl = hi3798cv200_aiao_ioctl,
	.sync_stop = hi3798cv200_aiao_sync_stop,
	.hw_params = hi3798cv200_aiao_hw_params,
	.hw_free = hi3798cv200_aiao_hw_free,
	.prepare = hi3798cv200_aiao_prepare,
	.trigger = hi3798cv200_aiao_trigger,
	.pointer = hi3798cv200_aiao_pointer,
	.pcm_destruct = hi3798cv200_aiao_pcm_destruct,
	.ack = hi3798cv200_aiao_ack,
	.pcm_construct = hi3798cv200_aiao_pcm_construct,
};

static int hi3798cv200_aiao_set_fmt(struct snd_soc_dai *dai,
				    unsigned int fmt)
{
	struct hi3798cv200_aiao *aiao = snd_soc_dai_get_drvdata(dai);
	unsigned int clock = fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK;

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	if (clock != SND_SOC_DAIFMT_BP_FP &&
	    (dai->id != AIAO_RX0 || clock != SND_SOC_DAIFMT_BC_FC))
		return -EINVAL;
	if (dai->id == AIAO_RX0)
		aiao->rx_clock = clock == SND_SOC_DAIFMT_BC_FC ? AIAO_CRG_RX_EXT_CLOCKS : 0;

	return 0;
}

static const unsigned int aiao_rx_channels[] = { 1, 2, 8 };
static const struct snd_pcm_hw_constraint_list aiao_rx_channel_list = {
	.count = ARRAY_SIZE(aiao_rx_channels),
	.list = aiao_rx_channels,
};

static const unsigned int aiao_hdmi_channels[] = { 2, 6, 8 };
static const struct snd_pcm_hw_constraint_list aiao_hdmi_channel_list = {
	.count = ARRAY_SIZE(aiao_hdmi_channels),
	.list = aiao_hdmi_channels,
};

static int hi3798cv200_aiao_dai_startup(struct snd_pcm_substream *substream,
					struct snd_soc_dai *dai)
{
	struct hi3798cv200_aiao *aiao = snd_soc_dai_get_drvdata(dai);

	if (dai->id == AIAO_RX0)
		return snd_pcm_hw_constraint_list(substream->runtime, 0,
						  SNDRV_PCM_HW_PARAM_CHANNELS,
						  &aiao_rx_channel_list);
	if (dai->id == AIAO_HDMI && aiao->gk6323)
		return -ENODEV;
	if (dai->id == AIAO_HDMI && aiao->hdmi_multichannel)
		return snd_pcm_hw_constraint_list(substream->runtime, 0,
						  SNDRV_PCM_HW_PARAM_CHANNELS,
						  &aiao_hdmi_channel_list);
	return 0;
}

static const struct snd_soc_dai_ops hi3798cv200_aiao_dai_ops = {
	.startup = hi3798cv200_aiao_dai_startup,
	.set_fmt = hi3798cv200_aiao_set_fmt,
};

static const struct snd_soc_dai_ops hi3798cv200_aiao_spdif_dai_ops = {
	.startup = hi3798cv200_aiao_dai_startup,
};

static struct snd_soc_dai_driver hi3798cv200_aiao_dais[] = {
	{
		.id = 0,
		.name = "hi3798-aiao-analog",
		.playback = {
			.stream_name = "Analog Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = AIAO_RATES,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &hi3798cv200_aiao_dai_ops,
	}, {
		.id = 1,
		.name = "hi3798-aiao-hdmi",
		.playback = {
			.stream_name = "HDMI Playback",
			.channels_min = 2,
			.channels_max = 8,
			.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
				 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 |
				 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 |
				 SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &hi3798cv200_aiao_dai_ops,
	}, {
		.id = 2,
		.name = "hi3798-aiao-spdif",
		.playback = {
			.stream_name = "S/PDIF Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = AIAO_SPDIF_RATES,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &hi3798cv200_aiao_spdif_dai_ops,
	}, {
		.id = AIAO_RX0,
		.name = "gk6323-aiao-rx0",
		.capture = {
			.stream_name = "I2S0 Capture",
			.channels_min = 1,
			.channels_max = 8,
			.rates = AIAO_RATES,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &hi3798cv200_aiao_dai_ops,
	},
};

static int hi3798cv200_aiao_suspend_late(struct device *dev)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	guard(rwsem_write)(&aiao->hw_rwsem);
	if (aiao->hw_state == AIAO_HW_OFF)
		return 0;
	/*
	 * A SETUP peer can veto linked PCM suspend. Only this device PM
	 * callback can veto power loss, so check every bank before stopping
	 * any and exclude START in the same critical section.
	 */
	scoped_guard(spinlock_irqsave, &aiao->reg_lock) {
		for (i = 0; i < ARRAY_SIZE(aiao->streams); i++)
			if (rcu_access_pointer(aiao->streams[i].substream))
				return -EBUSY;
		WRITE_ONCE(aiao->hw_state, AIAO_HW_STOPPING);
	}
	synchronize_rcu();

	/* All cards have completed their normal ASoC/PCM suspend callbacks. */
	ret = aiao_stop_all(aiao);
	if (ret) {
		scoped_guard(spinlock_irqsave, &aiao->reg_lock)
			WRITE_ONCE(aiao->hw_state, AIAO_HW_READY);
		return ret;
	}

	/* Never wait for period_elapsed while holding reg_lock/ALSA's lock. */
	scoped_guard(spinlock_irqsave, &aiao->reg_lock)
		WRITE_ONCE(aiao->hw_state, AIAO_HW_OFF);
	synchronize_irq(aiao->irq);
	synchronize_rcu();
	ret = reset_control_assert(aiao->reset);
	if (ret) {
		scoped_guard(spinlock_irqsave, &aiao->reg_lock)
			WRITE_ONCE(aiao->hw_state, AIAO_HW_READY);
		return ret;
	}
	clk_disable_unprepare(aiao->bus_clk);
	clk_disable_unprepare(aiao->mclk);
	return 0;
}

static int hi3798cv200_aiao_resume_early(struct device *dev)
{
	struct hi3798cv200_aiao *aiao = dev_get_drvdata(dev);
	int ret;

	guard(rwsem_write)(&aiao->hw_rwsem);
	/* Restore before the card's deferred component resume, never start DMA. */
	ret = aiao_power_on(aiao);
	if (ret)
		dev_err(dev, "failed to restore AIAO: %d\n", ret);
	return ret;
}

static const struct dev_pm_ops hi3798cv200_aiao_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(hi3798cv200_aiao_suspend_late,
				 hi3798cv200_aiao_resume_early)
};

static void hi3798cv200_aiao_disable(void *data)
{
	struct hi3798cv200_aiao *aiao = data;
	unsigned int i;
	int ret;

	guard(rwsem_write)(&aiao->hw_rwsem);
	if (aiao->hw_state != AIAO_HW_OFF) {
		/*
		 * Block new starts/MMIO and drain in-flight atomic PCM callbacks before
		 * stopping banks, then fence IRQs prior to reset/clock teardown.
		 */
		scoped_guard(spinlock_irqsave, &aiao->reg_lock)
			WRITE_ONCE(aiao->hw_state, AIAO_HW_STOPPING);
		synchronize_rcu();
		aiao_stop_all(aiao);
		scoped_guard(spinlock_irqsave, &aiao->reg_lock)
			WRITE_ONCE(aiao->hw_state, AIAO_HW_OFF);
		synchronize_irq(aiao->irq);
		synchronize_rcu();
		ret = reset_control_assert(aiao->reset);
		if (ret) {
			dev_err(aiao->dev, "failed to assert reset on removal: %d\n", ret);
		} else {
			for (i = 0; i < ARRAY_SIZE(aiao->streams); i++)
				aiao->streams[i].stop_error = 0;
		}
		clk_disable_unprepare(aiao->bus_clk);
		clk_disable_unprepare(aiao->mclk);
	}
	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++) {
		struct aiao_stream *stream = &aiao->streams[i];

		/* Shutdown may race a live mapping. Its owner will call hw_free. */
		if (!stream->owner && !stream->stop_error)
			aiao_release_stream(aiao, stream);
	}
}

static int hi3798cv200_aiao_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hi3798cv200_aiao *aiao;
	struct aiao_stream *analog, *hdmi, *spdif;
	bool gk6323, mv310_like;
	unsigned int i;
	int ret;

	aiao = devm_kzalloc(dev, sizeof(*aiao), GFP_KERNEL);
	if (!aiao)
		return -ENOMEM;
	aiao->dev = dev;
	gk6323 = of_device_is_compatible(dev->of_node,
					 "goke,gk6323v100c-aiao");
	mv310_like = of_device_is_compatible(dev->of_node,
					     "hisilicon,hi3798mv310-aiao") ||
		     gk6323;
	init_rwsem(&aiao->hw_rwsem);
	spin_lock_init(&aiao->reg_lock);
	for (i = 0; i < ARRAY_SIZE(aiao->streams); i++) {
		aiao->streams[i].port = i;
		INIT_WORK(&aiao->streams[i].unpause_work, aiao_unpause_work);
	}
	aiao->streams[AIAO_RX0].top_irq = BIT(0);
	analog = &aiao->streams[0];
	hdmi = &aiao->streams[1];
	spdif = &aiao->streams[2];
	aiao->volume = AIAO_VOLUME_UNITY;
	ret = device_property_read_u32(dev, "hisilicon,tx-channel",
				       &analog->channel);
	if (ret && ret != -EINVAL)
		return dev_err_probe(dev, ret, "failed to read TX channel\n");
	if (analog->channel > (gk6323 ? 1 : 3))
		return dev_err_probe(dev, -EINVAL, "invalid analog TX channel\n");
	analog->top_irq = BIT(16 + analog->channel);

	aiao->gk6323 = gk6323;
	hdmi->channel = mv310_like ? 2 : 3;
	hdmi->top_irq = gk6323 ? 0 : BIT(16 + hdmi->channel);
	aiao->hdmi_multichannel = !mv310_like;

	spdif->channel = 1;
	ret = device_property_read_u32(dev, "hisilicon,spdif-tx-channel",
				       &spdif->channel);
	if (ret && ret != -EINVAL)
		return dev_err_probe(dev, ret, "failed to read S/PDIF TX channel\n");
	if (spdif->channel > 2)
		return dev_err_probe(dev, -EINVAL, "invalid S/PDIF TX channel\n");
	spdif->top_irq = BIT((gk6323 ? 18 : 24) + spdif->channel);

	aiao->spdif_pad = spdif->channel;
	ret = device_property_read_u32(dev, "hisilicon,spdif-tx-pad", &aiao->spdif_pad);
	if (ret && ret != -EINVAL)
		return dev_err_probe(dev, ret, "failed to read S/PDIF pad\n");
	if (aiao->spdif_pad > 3)
		return dev_err_probe(dev, -EINVAL, "invalid S/PDIF pad\n");

	aiao->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(aiao->base))
		return PTR_ERR(aiao->base);

	aiao->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(aiao->bus_clk))
		return dev_err_probe(dev, PTR_ERR(aiao->bus_clk),
				     "failed to get bus clock\n");

	aiao->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(aiao->mclk))
		return dev_err_probe(dev, PTR_ERR(aiao->mclk),
				     "failed to get master clock\n");

	aiao->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(aiao->reset))
		return dev_err_probe(dev, PTR_ERR(aiao->reset),
				     "failed to get reset\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	aiao->mclk_rate = mv310_like ? 860160000 : AIAO_EPLL_RATE;
	aiao->irq = platform_get_irq(pdev, 0);
	if (aiao->irq < 0)
		return aiao->irq;

	/* Defaults are cached only; prepare snapshots them for the stream. */
	snd_pcm_create_iec958_consumer_default(aiao->iec958,
					       sizeof(aiao->iec958));
	aiao->iec958[3] &= aiao_iec958_mask[3];

	ret = aiao_power_on(aiao);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on AIAO\n");

	platform_set_drvdata(pdev, aiao);
	ret = devm_add_action_or_reset(dev, hi3798cv200_aiao_disable, aiao);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, aiao->irq, hi3798cv200_aiao_irq,
			       IRQF_SHARED,
			       dev_name(dev), aiao);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	return devm_snd_soc_register_component(dev,
					       &hi3798cv200_aiao_component,
					       hi3798cv200_aiao_dais,
					       gk6323 ? AIAO_PORTS : AIAO_RX0);
}

static const struct of_device_id hi3798cv200_aiao_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-aiao" },
	{ .compatible = "hisilicon,hi3798mv310-aiao" },
	{ .compatible = "goke,gk6323v100c-aiao" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi3798cv200_aiao_of_match);

static void hi3798cv200_aiao_shutdown(struct platform_device *pdev)
{
	hi3798cv200_aiao_disable(platform_get_drvdata(pdev));
}

static struct platform_driver hi3798cv200_aiao_driver = {
	.probe = hi3798cv200_aiao_probe,
	.shutdown = hi3798cv200_aiao_shutdown,
	.driver = {
		.name = "hi3798cv200-aiao",
		.of_match_table = hi3798cv200_aiao_of_match,
		.pm = pm_sleep_ptr(&hi3798cv200_aiao_pm_ops),
	},
};
module_platform_driver(hi3798cv200_aiao_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798CV200/Hi3798MV310 AIAO playback driver");
MODULE_LICENSE("GPL");
