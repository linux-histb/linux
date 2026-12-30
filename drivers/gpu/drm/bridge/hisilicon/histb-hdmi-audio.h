/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_HDMI_AUDIO_TYPES_H__
#define __HISTB_HDMI_AUDIO_TYPES_H__

#include <linux/sched.h>

#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_eld.h>
#include <sound/hdmi-codec.h>

enum histb_audio_sink_state {
	HISTB_AUDIO_SILENT,
	HISTB_AUDIO_REFRESHING,
	HISTB_AUDIO_CAPABLE,
};

/* CV200 accepts four I2S lanes; MV310 deliberately remains stereo.
 * The lock is shared with the bridge's modeset and power lifecycle.
 */
struct histb_hdmi_audio {
	struct mutex *lock;
	struct platform_device *codec;
	void *data;
	int (*program)(void *data, const struct hdmi_codec_params *params);
	void (*stop)(void *data);
	int (*restore)(void *data);
	void (*trigger)(void *data, int cmd);
	struct hdmi_codec_params params;
	u8 eld[MAX_ELD_BYTES];
	u32 eld_seq;
	u64 probe_epoch;
	bool probe_valid;
	enum histb_audio_sink_state sink;
	bool extended;
	bool spdif;
	bool active;
	bool configured;
	bool muted;
	bool removing;
};

/* Unchanged fbdev probes in a BAD hotplug callback must not renew retries. */
static inline bool histb_audio_record_probe(struct histb_hdmi_audio *audio,
					    struct drm_connector *connector)
{
	audio->probe_epoch = connector->epoch_counter;
	audio->probe_valid = true;
	if (!current->mm)
		return false;
	audio->eld_seq++;
	return true;
}

static inline void histb_audio_disable(struct histb_hdmi_audio *audio)
{
	audio->active = false;
	audio->stop(audio->data);
}

static inline void histb_audio_invalidate(struct histb_hdmi_audio *audio)
{
	lockdep_assert_held(audio->lock);
	audio->eld_seq++;
	audio->probe_valid = false;
	audio->sink = HISTB_AUDIO_SILENT;
	memset(audio->eld, 0, sizeof(audio->eld));
	if (audio->active)
		histb_audio_disable(audio);
}
#endif /* __HISTB_HDMI_AUDIO_TYPES_H__ */

#if !defined(__HISTB_HDMI_AUDIO_H__) && !defined(HISTB_HDMI_AUDIO_TYPES_ONLY)
#define __HISTB_HDMI_AUDIO_H__

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_sysfs.h>
#include <drm/drm_vblank.h>

#include "histb-hdmi-hdr.h"

#define HISTB_HDMI14_MAX_TMDS_RATE	340000000ULL

/* Nonblocking commit tails run after DRM drops connection_mutex. */
struct histb_hdmi_bridge_state {
	struct drm_bridge_state base;
	struct drm_display_info sink;
	u8 eld[MAX_ELD_BYTES];
	u32 eld_seq;
	bool explicit_recovery;
	bool cp_demoted;
};

static struct histb_hdmi_bridge_state *histb_hdmi_state(struct drm_bridge_state *state)
{
	return container_of(state, struct histb_hdmi_bridge_state, base);
}

static const struct histb_hdmi_bridge_state *
histb_hdmi_new_state(struct drm_atomic_state *state, struct drm_bridge *bridge)
{
	return histb_hdmi_state(drm_atomic_get_new_bridge_state(state, bridge));
}

static struct drm_bridge_state *histb_hdmi_reset(struct drm_bridge *bridge)
{
	struct histb_hdmi_bridge_state *state;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_bridge_reset(bridge, &state->base);
	return &state->base;
}

static struct drm_bridge_state *histb_hdmi_duplicate_state(struct drm_bridge *bridge)
{
	struct histb_hdmi_bridge_state *state;

	/* The sink snapshot and pending notification belong to one commit. */
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;
	__drm_atomic_helper_bridge_duplicate_state(bridge, &state->base);
	return &state->base;
}

static void histb_hdmi_snapshot_sink(struct drm_bridge_state *bridge_state,
				     const struct drm_connector_state *old,
				     const struct drm_connector_state *new,
				     struct histb_hdmi_audio *audio)
{
	struct histb_hdmi_bridge_state *state = histb_hdmi_state(bridge_state);
	struct drm_connector *connector = new->connector;
	const struct drm_display_info *info = &connector->display_info;

	/* Copy only values, never the connector's EDID-owned arrays. */
	drm_modeset_lock_assert_held(&connector->dev->mode_config.connection_mutex);
	state->explicit_recovery = current->mm && old &&
				   old->link_status == DRM_LINK_STATUS_BAD &&
				   new->link_status == DRM_LINK_STATUS_GOOD;
	state->sink.is_hdmi = info->is_hdmi;
	state->sink.has_hdmi_infoframe = info->has_hdmi_infoframe;
	state->sink.has_audio = info->has_audio;
	state->sink.hdmi.scdc = info->hdmi.scdc;
	state->eld_seq = audio->eld_seq;
	guard(mutex)(&connector->eld_mutex);
	memcpy(state->eld, connector->eld, sizeof(state->eld));
}

/* The state swap already published DESIRED, so the HDCP worker sees no change. */
static void histb_hdmi_notify_cp_demoted(struct drm_bridge *bridge, struct drm_atomic_state *state)
{
	struct drm_bridge_state *new = drm_atomic_get_new_bridge_state(state, bridge);
	struct drm_connector *connector;
	int idx;

	/* A failed live flip may have no bridge state, or repeat a modeset disable. */
	if (!new || !histb_hdmi_state(new)->cp_demoted)
		return;
	histb_hdmi_state(new)->cp_demoted = false;
	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (connector && drm_dev_enter(connector->dev, &idx)) {
		struct drm_mode_config *config = &connector->dev->mode_config;

		drm_sysfs_connector_property_event(connector, config->content_protection_property);
		drm_dev_exit(idx);
	}
}

/* The disable half of a modeset must not replenish the retry budget. */
static bool histb_hdmi_disabling(struct drm_bridge *bridge, struct drm_atomic_state *state)
{
	struct drm_crtc *crtc = drm_atomic_get_new_crtc_for_encoder(state, bridge->encoder);

	if (!crtc)
		return !!drm_atomic_get_old_connector_for_encoder(state, bridge->encoder);
	return !drm_atomic_get_new_crtc_state(state, crtc)->active;
}

/* A successful atomic commit can still leave scanout off after a latch fault. */
static int histb_hdmi_reset_crtc(struct drm_crtc *crtc, struct drm_modeset_acquire_ctx *ctx)
{
	int ret;

	ret = drm_atomic_helper_reset_crtc(crtc, ctx);
	if (ret)
		return ret;
	ret = drm_crtc_vblank_get(crtc);
	if (!ret)
		drm_crtc_vblank_put(crtc);
	return ret;
}

/* 4:2:2 carries two 12-bit slots per pixel at every component depth. */
static u8 histb_hdmi_pack_mode(enum hdmi_colorspace format, unsigned int bpc)
{
	return format == HDMI_COLORSPACE_YUV422 ? 0 : (bpc - 8) / 2;
}

/* Recheck the negotiated transport and HDR packets against the replacement sink. */
static bool histb_hdmi_sink_supports_state(const struct drm_connector *connector,
					   bool is_hdmi, bool has_vsif,
					   bool bt2020_rgb, bool bt2020_ycc)
{
	const struct drm_connector_hdmi_state *hdmi = &connector->state->hdmi;
	const struct drm_display_mode *mode = &connector->state->crtc->state->mode;
	const struct drm_display_info *info = &connector->display_info;
	unsigned int bpc = hdmi->output_bpc;
	u8 dc = bpc == 10 ? DRM_EDID_HDMI_DC_30 : DRM_EDID_HDMI_DC_36;

	drm_modeset_lock_assert_held(&connector->dev->mode_config.connection_mutex);
	if (histb_hdmi_check_metadata(connector->state) ||
	    !histb_hdmi_hdr_format_valid(connector->state, bt2020_rgb, bt2020_ycc))
		return false;
	if (is_hdmi != info->is_hdmi || has_vsif != info->has_hdmi_infoframe ||
	    (info->max_tmds_clock && hdmi->tmds_char_rate > info->max_tmds_clock * 1000ULL))
		return false;
	if (hdmi->tmds_char_rate > HISTB_HDMI14_MAX_TMDS_RATE &&
	    (!info->hdmi.scdc.supported || !info->hdmi.scdc.scrambling.supported))
		return false;
	if (!is_hdmi)
		return hdmi->output_format == HDMI_COLORSPACE_RGB && bpc == 8;
	if (hdmi->output_format != HDMI_COLORSPACE_YUV420 && drm_mode_is_420_only(info, mode))
		return false;

	/* Match DRM's per-format deep color masks, including the RGB8 fallback. */
	switch (hdmi->output_format) {
	case HDMI_COLORSPACE_RGB:
		return bpc == 8 || (info->edid_hdmi_rgb444_dc_modes & dc);
	case HDMI_COLORSPACE_YUV444:
		return (info->color_formats & DRM_COLOR_FORMAT_YCBCR444) &&
		       (bpc == 8 || (info->edid_hdmi_ycbcr444_dc_modes & dc));
	case HDMI_COLORSPACE_YUV422:
		return info->color_formats & DRM_COLOR_FORMAT_YCBCR422;
	case HDMI_COLORSPACE_YUV420:
		dc = bpc == 10 ? DRM_EDID_YCBCR420_DC_30 : DRM_EDID_YCBCR420_DC_36;
		return (info->color_formats & DRM_COLOR_FORMAT_YCBCR420) &&
		       drm_mode_is_420(info, mode) &&
		       (bpc == 8 || (info->hdmi.y420_dc_modes & dc));
	default:
		return false;
	}
}

/* A synchronous fbdev reprobe must not re-enter hpd_enable under hpd_mutex. */
static bool histb_hdmi_wait_for_poll(struct drm_bridge *bridge, struct delayed_work *work)
{
	struct drm_device *dev = bridge->dev;

	if (!dev || !READ_ONCE(dev->mode_config.poll_enabled))
		return true;
	if (READ_ONCE(dev->mode_config.poll_running))
		return false;
	schedule_delayed_work(work, msecs_to_jiffies(20));
	return true;
}

/*
 * Both transmitters clear all slots on disable and program audio separately.
 * The generic update helper rechecks live display_info even for checked packets.
 */
static int histb_hdmi_write_packets(struct drm_bridge *bridge,
				    const struct drm_connector_state *conn_state)
{
	const struct drm_connector_hdmi_state *hdmi = &conn_state->hdmi;
	const struct drm_connector_hdmi_infoframe *frames[] = {
		&hdmi->infoframes.avi, &hdmi->infoframes.hdr_drm,
		&hdmi->infoframes.spd, &hdmi->infoframes.hdmi,
	};
	unsigned int i;

	guard(mutex)(&conn_state->connector->hdmi.infoframes.lock);
	for (i = 0; i < ARRAY_SIZE(frames); i++) {
		u8 buf[HDMI_INFOFRAME_SIZE(MAX)];
		union hdmi_infoframe frame;
		int len, ret;

		if (!frames[i]->set)
			continue;
		frame = frames[i]->data;
		len = hdmi_infoframe_pack(&frame, buf, sizeof(buf));
		if (len < 0)
			return len;
		ret = bridge->funcs->hdmi_write_infoframe(bridge, frame.any.type, buf, len);
		if (ret)
			return ret;
	}
	return 0;
}

static u32 histb_audio_n(unsigned int rate)
{
	switch (rate) {
	case 32000: return 4096;
	case 44100: return 6272;
	case 48000: return 6144;
	case 88200: return 12544;
	case 96000: return 12288;
	case 176400: return 25088;
	case 192000: return 24576;
	default: return 0;
	}
}

static u8 histb_audio_fs(unsigned int rate)
{
	switch (rate) {
	case 32000: return 3;
	case 44100: return 0;
	case 48000: return 2;
	case 88200: return 8;
	case 96000: return 10;
	case 176400: return 12;
	case 192000: return 14;
	default: return 1;
	}
}

static bool histb_audio_hbr(const struct hdmi_codec_params *params)
{
	return (params->iec.status[0] & IEC958_AES0_NONAUDIO) &&
		(params->coding_type == HDMI_AUDIO_CODING_TYPE_DTS_HD ||
		 params->coding_type == HDMI_AUDIO_CODING_TYPE_MLP);
}

/* Pure carrier validation: ALSA supplies already packed IEC61937 bursts,
 * not compressed elementary frames. HBR is four 16-bit pairs at 176.4/192
 * kHz; its 705.6/768 kHz stereo equivalent must not be treated as LPCM.
 */
static bool histb_audio_carrier_valid(const struct hdmi_codec_params *p,
				    bool extended, bool spdif)
{
	bool raw = p->iec.status[0] & IEC958_AES0_NONAUDIO;

	if (!histb_audio_n(p->sample_rate) ||
	    (p->iec.status[0] & IEC958_AES0_PROFESSIONAL))
		return false;
	if (!raw)
		return (p->channels == 2 ||
			(extended && (p->channels == 6 || p->channels == 8))) &&
			(p->sample_width == 16 || p->sample_width == 24) &&
			(!(extended || spdif) || p->coding_type == HDMI_AUDIO_CODING_TYPE_PCM);
	if (!(extended || spdif) || p->sample_width != 16 ||
	    !histb_audio_n(p->content_rate) ||
	    p->content_channels < 1 || p->content_channels > 8)
		return false;
	if (histb_audio_hbr(p))
		return extended && p->channels == 8 &&
			((p->sample_rate == 192000 &&
			  (p->content_rate == 48000 || p->content_rate == 96000 ||
			   p->content_rate == 192000)) ||
			 (p->sample_rate == 176400 &&
			  (p->content_rate == 44100 || p->content_rate == 88200 ||
			   p->content_rate == 176400)));
	if (p->channels != 2)
		return false;
	switch (p->coding_type) {
	case HDMI_AUDIO_CODING_TYPE_AC3:
		return p->content_rate <= 48000 && p->content_channels <= 6 &&
			p->sample_rate == p->content_rate;
	case HDMI_AUDIO_CODING_TYPE_DTS:
		return p->content_rate <= 96000 && p->content_channels <= 6 &&
			p->sample_rate == p->content_rate;
	case HDMI_AUDIO_CODING_TYPE_EAC3:
		return p->content_rate <= 48000 &&
			p->sample_rate == 4 * p->content_rate;
	default:
		return false;
	}
}

static bool histb_audio_sink_supports(struct histb_hdmi_audio *audio,
				     const struct hdmi_codec_params *params)
{
	static const unsigned int rates[] = {
		32000, 44100, 48000, 88200, 96000, 176400, 192000,
	};
	struct cea_sad sad;
	unsigned int i, rate_bit = 0;
	bool raw = params->iec.status[0] & IEC958_AES0_NONAUDIO;
	unsigned int rate = raw ? params->content_rate : params->sample_rate;
	unsigned int channels = raw ? params->content_channels : params->channels;
	unsigned int coding = raw ? params->coding_type : HDMI_AUDIO_CODING_TYPE_PCM;

	if (!histb_audio_carrier_valid(params, audio->extended, audio->spdif))
		return false;
	/* DMA uses complete 5.1/7.1 layouts. A replacement sink can advertise
	 * the same LPCM SAD with a different speaker allocation.
	 */
	if (!raw && channels > 2) {
		u8 required = DRM_ELD_SPEAKER_FLR | DRM_ELD_SPEAKER_LFE |
			      DRM_ELD_SPEAKER_FC | DRM_ELD_SPEAKER_RLR;

		if (channels == 8)
			required |= DRM_ELD_SPEAKER_RLRC;
		if (params->cea.channel_allocation != (channels == 8 ? 0x13 : 0x0b) ||
		    (drm_eld_get_spk_alloc(audio->eld) & required) != required)
			return false;
	}
	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rate == rates[i])
			rate_bit = BIT(i);
	for (i = 0; i < drm_eld_sad_count(audio->eld); i++) {
		if (drm_eld_sad_get(audio->eld, i, &sad))
			continue;
		if (sad.format == coding && sad.channels + 1 >= channels &&
		    (sad.freq & rate_bit) &&
		    (raw || (sad.byte2 &
			(params->sample_width == 16 ? BIT(0) : BIT(2)))))
			return true;
	}
	return false;
}

/* Caller holds the bridge/audio lock. A disabled display never emits audio. */
static int histb_audio_apply(struct histb_hdmi_audio *audio)
{
	audio->stop(audio->data);
	if (!audio->active || !audio->configured || audio->muted || audio->removing)
		return 0;
	if (!histb_audio_sink_supports(audio, &audio->params))
		return -EINVAL;
	return audio->program(audio->data, &audio->params);
}

static int histb_audio_hw_params(struct device *dev, void *data,
				struct hdmi_codec_daifmt *fmt,
				struct hdmi_codec_params *params)
{
	struct histb_hdmi_audio *audio = data;
	int ret;

	if (audio->spdif) {
		if (fmt->fmt != HDMI_SPDIF ||
		    (fmt->bit_fmt != SNDRV_PCM_FORMAT_S16_LE &&
		     fmt->bit_fmt != SNDRV_PCM_FORMAT_S32_LE) ||
		    (params->sample_width != 16 && params->sample_width != 32) ||
		    params->channels != 2)
			return -EINVAL;
	} else if (fmt->fmt != HDMI_I2S || fmt->bit_clk_inv || fmt->frame_clk_inv ||
		   fmt->bit_clk_provider || fmt->frame_clk_provider ||
		   (fmt->bit_fmt != SNDRV_PCM_FORMAT_S16_LE &&
		    fmt->bit_fmt != SNDRV_PCM_FORMAT_S32_LE) ||
		   (params->sample_width != 16 && params->sample_width != 32) ||
		   (!audio->extended && params->channels != 2)) {
		return -EINVAL;
	}
	guard(mutex)(audio->lock);
	if (audio->removing || !audio->active || audio->sink != HISTB_AUDIO_CAPABLE)
		return -ENODEV;
	/* AIAO S32_LE carries 24 significant MSBs (the CPU DAI constrains
	 * msbits to 24). Do not advertise nonexistent 32-bit HDMI LPCM.
	 */
	params->sample_width = params->sample_width == 32 ? 24 : 16;
	if (!histb_audio_sink_supports(audio, params))
		return -EINVAL;
	/* si_drv_tx_regs.h I2S_CHST3: HBR's two-channel equivalent is
	 * 768 kHz (0x09) or 705.6 kHz (FS extension 2, code 0x0d).
	 */
	params->iec.status[3] = (params->iec.status[3] & 0x30) |
		(histb_audio_hbr(params) ?
		 (params->sample_rate == 192000 ? 0x09 : 0x8d) :
		 histb_audio_fs(params->sample_rate));
	params->iec.status[4] =
		((~histb_audio_fs(params->iec.status[0] & IEC958_AES0_NONAUDIO ?
				 params->content_rate : params->sample_rate) & 0xf) << 4) |
		(params->sample_width == 16 ? 2 : 11);
	audio->params = *params;
	audio->configured = true;
	ret = histb_audio_apply(audio);
	if (ret)
		audio->configured = false;
	return ret;
}

static void histb_audio_shutdown(struct device *dev, void *data)
{
	struct histb_hdmi_audio *audio = data;

	guard(mutex)(audio->lock);
	audio->configured = false;
	audio->muted = true;
	if (!audio->removing)
		audio->stop(audio->data);
}

static int histb_audio_mute(struct device *dev, void *data, bool mute, int direction)
{
	struct histb_hdmi_audio *audio = data;

	guard(mutex)(audio->lock);
	if (audio->removing)
		return -ENODEV;
	audio->muted = mute;
	return histb_audio_apply(audio);
}

static int histb_audio_get_eld(struct device *dev, void *data, u8 *buf, size_t len)
{
	struct histb_hdmi_audio *audio = data;
	int ret;

	guard(mutex)(audio->lock);
	if (audio->removing || audio->sink == HISTB_AUDIO_REFRESHING)
		return -ENODEV;
	/* HPD can drop without a modeset. Revalidate the existing live link
	 * before exposing its ELD to a newly opened PCM stream.
	 */
	if (audio->restore) {
		ret = audio->restore(audio->data);
		if (ret)
			return ret;
	}
	if (audio->removing || !audio->active)
		return -ENODEV;
	memcpy(buf, audio->eld, min(len, sizeof(audio->eld)));
	return 0;
}

static int histb_audio_trigger(struct device *dev, void *data, int cmd)
{
	struct histb_hdmi_audio *audio = data;

	if (audio->trigger)
		audio->trigger(audio->data, cmd);
	return 0;
}

static const struct hdmi_codec_ops histb_audio_ops = {
	.hw_params = histb_audio_hw_params,
	.audio_shutdown = histb_audio_shutdown,
	.mute_stream = histb_audio_mute,
	.trigger = histb_audio_trigger,
	.get_eld = histb_audio_get_eld,
};

static int histb_audio_register(struct device *dev, struct histb_hdmi_audio *audio)
{
	struct hdmi_codec_pdata pdata = {
		.ops = &histb_audio_ops,
		.i2s = !audio->spdif,
		.no_i2s_capture = 1,
		.spdif = audio->spdif,
		.spdif_playback_formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		.no_spdif_capture = 1,
		.no_capture_mute = 1,
		.max_i2s_channels = audio->extended ? 8 : 2,
		.iec61937 = audio->extended || audio->spdif,
		.data = audio,
	};

	audio->muted = true;
	audio->codec = platform_device_register_data(dev, HDMI_CODEC_DRV_NAME,
						    PLATFORM_DEVID_AUTO,
						    &pdata, sizeof(pdata));
	return PTR_ERR_OR_ZERO(audio->codec);
}

/* Called before powering off MMIO and before unregistering the child codec. */
static void histb_audio_unregister(struct histb_hdmi_audio *audio)
{
	mutex_lock(audio->lock);
	audio->removing = true;
	audio->stop(audio->data);
	audio->active = false;
	mutex_unlock(audio->lock);
	platform_device_unregister(audio->codec);
}

static void histb_audio_set_sink(struct histb_hdmi_audio *audio, bool capable, const u8 *eld)
{
	audio->sink = capable ? HISTB_AUDIO_CAPABLE : HISTB_AUDIO_SILENT;
	if (!capable) {
		memset(audio->eld, 0, sizeof(audio->eld));
		return;
	}
	memcpy(audio->eld, eld, sizeof(audio->eld));
	/* CTA Basic Audio implies stereo 16-bit 32/44.1/48 kHz even if the
	 * display supplies no Audio Data Block. Preserve that mandated SAD.
	 */
	if (!drm_eld_sad_count(audio->eld)) {
		unsigned int offset = DRM_ELD_CEA_SAD(drm_eld_mnl(audio->eld), 0);

		audio->eld[offset] = (HDMI_AUDIO_CODING_TYPE_PCM << 3) | 1;
		audio->eld[offset + 1] = 7;
		audio->eld[offset + 2] = 1;
		audio->eld[DRM_ELD_SAD_COUNT_CONN_TYPE] |= 1 << DRM_ELD_SAD_COUNT_SHIFT;
		audio->eld[DRM_ELD_BASELINE_ELD_LEN] =
			DIV_ROUND_UP(drm_eld_calc_baseline_block_size(audio->eld), 4);
	}
}

static int histb_audio_enable(struct histb_hdmi_audio *audio)
{
	lockdep_assert_held(audio->lock);
	if (audio->removing)
		return -ENODEV;
	audio->active = audio->sink == HISTB_AUDIO_CAPABLE;
	return histb_audio_apply(audio);
}

static bool histb_hdmi_sink_changed(const struct histb_hdmi_audio *audio,
				    const struct histb_hdmi_bridge_state *state)
{
	lockdep_assert_held(audio->lock);
	return audio->sink == HISTB_AUDIO_REFRESHING || state->eld_seq != audio->eld_seq;
}

static int histb_audio_enable_checked(struct histb_hdmi_audio *audio,
				      const struct histb_hdmi_bridge_state *state)
{
	histb_audio_set_sink(audio, state->sink.is_hdmi && state->sink.has_audio, state->eld);
	return histb_audio_enable(audio);
}

static void histb_audio_begin_refresh(struct histb_hdmi_audio *audio)
{
	lockdep_assert_held(audio->lock);
	audio->eld_seq++;
	audio->sink = HISTB_AUDIO_REFRESHING;
	histb_audio_disable(audio);
}

/* Publish capability and ELD together, after DRM has rebuilt both. */
static bool histb_audio_cache_sink(struct histb_hdmi_audio *audio,
				   struct drm_connector *connector, bool valid)
{
	const struct drm_display_info *info = &connector->display_info;
	u8 old_eld[MAX_ELD_BYTES];
	bool changed;

	drm_modeset_lock_assert_held(&connector->dev->mode_config.connection_mutex);
	lockdep_assert_held(audio->lock);
	memcpy(old_eld, audio->eld, sizeof(old_eld));
	scoped_guard(mutex, &connector->eld_mutex)
		histb_audio_set_sink(audio, valid && info->is_hdmi && info->has_audio,
				     connector->eld);

	/* Revalidate PCM on a new ELD, leaving identical probes inaudible. */
	changed = memcmp(old_eld, audio->eld, sizeof(old_eld)) != 0;
	if (changed) {
		audio->eld_seq++;
		if (audio->active)
			histb_audio_disable(audio);
	}
	return changed;
}

/* DRM publishes the new ELD and advances the EDID epoch after edid_read. */
static bool histb_audio_cache_probe(struct histb_hdmi_audio *audio,
				    struct drm_connector *connector)
{
	bool changed;

	if (!audio->probe_valid)
		return false;
	changed = histb_audio_cache_sink(audio, connector, true);
	if (audio->probe_epoch != connector->epoch_counter) {
		audio->probe_epoch = connector->epoch_counter;
		if (!changed)
			audio->eld_seq++;
		changed = true;
	}
	return changed;
}

/* Match the probe lock order. Never enter DRM from under the bridge lock. */
static bool histb_hdmi_refresh_sink(struct drm_bridge *bridge, struct drm_connector *connector,
				    struct histb_hdmi_audio *audio, bool connected,
				    const bool *suspending)
{
	struct drm_mode_config *config = &connector->dev->mode_config;
	const struct drm_edid *edid = NULL;
	bool valid, scdc;

	guard(mutex)(&config->mutex);
	drm_modeset_lock(&config->connection_mutex, NULL);
	if (connected)
		edid = drm_bridge_edid_read(bridge, connector);
	valid = false;
	if (!suspending || !READ_ONCE(*suspending))
		valid = !drm_edid_connector_update(connector, edid) && edid;
	mutex_lock(audio->lock);
	histb_audio_cache_sink(audio, connector, valid);
	mutex_unlock(audio->lock);
	scdc = valid && connector->display_info.hdmi.scdc.supported;
	drm_modeset_unlock(&config->connection_mutex);
	drm_edid_free(edid);
	return scdc;
}
#endif
