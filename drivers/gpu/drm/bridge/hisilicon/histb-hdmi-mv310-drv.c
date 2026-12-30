// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798MV310 hisiv100 HDMI controller and external HDMI PHY.
 *
 * Unlike CV200, this controller uses native 32-bit registers and an external PHY.
 * GK6323 adds deep colour, YCbCr and static HDR metadata on the same IP.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/cec.h>
#include <drm/bridge/histb-hdmi.h>
#include <drm/display/drm_hdcp.h>
#include <drm/display/drm_hdcp_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/display/drm_scdc.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "histb-hdmi-audio.h"
#include "histb-hdmi-hdcp.h"
#include "histb-hdmi-hdr.h"
#include "histb-hdmi-mv310.h"

static const char * const mv310_clock_names[] = {
	"ssc", "ssc-bypass", "osc", "os", "as", "tmds", "pixel",
};
static_assert(ARRAY_SIZE(mv310_clock_names) == MV310_NUM_CLOCKS);

static const char * const mv310_reset_names[] = {
	"bus", "core", "ssc", "phy", "tmds",
};
static_assert(ARRAY_SIZE(mv310_reset_names) == MV310_NUM_RESETS);

u32 mv310_audio_n(unsigned int rate)
{
	return histb_audio_n(rate);
}

int mv310_audio_enable_codec(struct mv310_hdmi *hdmi)
{
	return histb_audio_enable(&hdmi->audio);
}

void mv310_audio_disable_codec(struct mv310_hdmi *hdmi)
{
	histb_audio_disable(&hdmi->audio);
}

static void mv310_packets_off(struct mv310_hdmi *hdmi)
{
	u32 reg;

	/* Disable all firmware packet slots, including audio and generic HDR. */
	for (reg = MV310_AVI_CFG; reg <= MV310_VENDOR_CFG; reg += 4)
		writel(0, hdmi->core + reg);
	writel(0, hdmi->core + MV310_AVMIXER);
	writel(0, hdmi->core + MV310_AUDIO_CTRL);
}

static void mv310_hw_init(struct mv310_hdmi *hdmi)
{
	writel(0, hdmi->core + MV310_AON_MASK);
	writel(0, hdmi->core + MV310_PWD_INTR_MASK);
	writel(0x3ff3, hdmi->core + MV310_AON_INTR);
	/* Physical HPD only: disable override, inversion and software HPD. */
	writel(0x7cf1, hdmi->core + MV310_HPD_CFG);
	writel(0x00090063, hdmi->core + MV310_HPD_FILTER);
	/* PWD DDC master, automatic bus mode, reset-default 100 kHz divider. */
	writel(0x4a0, hdmi->core + MV310_DDC_CTRL);
	writel(0, hdmi->core + MV310_SCDC_CTRL);
	if (hdmi->gk6323) {
		u32 hdcp_rst = GK6323_RST_MCU | GK6323_RST_HDCP2X;

		writel(BIT(0) | hdcp_rst, hdmi->core + MV310_PWD_RESET);
		udelay(5);
		writel(hdcp_rst, hdmi->core + MV310_PWD_RESET);
		writel(0, hdmi->core + MV310_TPG_PAT);
		mv310_update(hdmi->core, MV310_TPG_CTRL, GENMASK(16, 0), BIT(0));
	} else {
		writel(BIT(0), hdmi->core + MV310_PWD_RESET);
		udelay(5);
		writel(0, hdmi->core + MV310_PWD_RESET);
	}
	mv310_packets_off(hdmi);
	mv310_phy_off(hdmi);
}

/* The GK6323 TMDS clock enables its pixel parent as part of modeset. */
static unsigned int mv310_link_clock(struct mv310_hdmi *hdmi)
{
	return hdmi->gk6323 ? MV310_TMDS : MV310_PIXEL;
}

static int mv310_power_on(struct mv310_hdmi *hdmi)
{
	int ret, cleanup_ret;

	if (hdmi->perictrl) {
		/* Select I2S on SoCs that expose the HDMI audio mux. */
		ret = regmap_update_bits(hdmi->perictrl, MV310_PERI_AUDIO_MUX,
					 MV310_PERI_AUDIO_MASK, BIT(1));
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_MUX,
				 hdmi->mux_mask, 0);
	if (ret)
		goto restore_sysctrl;
	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_CTRL,
				 MV310_SYS_GATES | MV310_SYS_RESETS,
				 MV310_SYS_GATES | MV310_SYS_RESETS);
	if (ret)
		goto restore_sysctrl;
	ret = clk_bulk_prepare_enable(mv310_link_clock(hdmi), hdmi->clocks);
	if (ret)
		goto restore_sysctrl;
	ret = reset_control_bulk_assert(ARRAY_SIZE(hdmi->resets), hdmi->resets);
	if (ret)
		goto disable_clocks;
	usleep_range(1000, 2000);
	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_CTRL,
				 MV310_SYS_RESETS, 0);
	if (ret)
		goto disable_clocks;
	ret = reset_control_bulk_deassert(ARRAY_SIZE(hdmi->resets), hdmi->resets);
	if (ret)
		goto assert_resets;
	usleep_range(1000, 2000);
	if (hdmi->has_io_trim) {
		ret = regmap_update_bits(hdmi->sysctrl, GK6323_SYS_HDMI_TRIM,
					 GK6323_SYS_HDMI_TRIM_MASK,
					 hdmi->io_trim);
		if (ret)
			goto assert_resets;
	}
	mv310_hw_init(hdmi);
	WRITE_ONCE(hdmi->powered, true);
	return 0;

assert_resets:
	cleanup_ret = reset_control_bulk_assert(ARRAY_SIZE(hdmi->resets), hdmi->resets);
	if (cleanup_ret)
		dev_warn(hdmi->dev, "HDMI reset unwind failed: %d\n", cleanup_ret);
disable_clocks:
	clk_bulk_disable_unprepare(mv310_link_clock(hdmi), hdmi->clocks);
restore_sysctrl:
	cleanup_ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_CTRL,
					 MV310_SYS_GATES | MV310_SYS_RESETS,
					 hdmi->saved_sysctrl);
	if (cleanup_ret)
		dev_warn(hdmi->dev, "HDMI sysctrl unwind failed: %d\n", cleanup_ret);
	cleanup_ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_MUX,
					 hdmi->mux_mask, hdmi->saved_mux);
	if (cleanup_ret)
		dev_warn(hdmi->dev, "HDMI pinmux unwind failed: %d\n", cleanup_ret);
	if (hdmi->perictrl) {
		cleanup_ret = regmap_update_bits(hdmi->perictrl, MV310_PERI_AUDIO_MUX,
						 MV310_PERI_AUDIO_MASK, hdmi->saved_audio_mux);
		if (cleanup_ret)
			dev_warn(hdmi->dev, "HDMI audio mux unwind failed: %d\n", cleanup_ret);
	}
	return ret;
}

static void mv310_power_off(struct mv310_hdmi *hdmi)
{
	int ret;

	if (!hdmi->powered)
		return;
	writel(0, hdmi->core + MV310_AON_MASK);
	WRITE_ONCE(hdmi->powered, false);
	hdmi->mode_gen++;
	hdmi->mode_is_hdmi = false;
	hdmi->scdc_active = false;
	hdmi->hdcp.fw_loaded = false;
	mv310_phy_off(hdmi);
	mv310_packets_off(hdmi);
	if (hdmi->pixel_enabled) {
		clk_disable_unprepare(hdmi->clocks[mv310_link_clock(hdmi)].clk);
		hdmi->pixel_enabled = false;
	}
	ret = reset_control_bulk_assert(ARRAY_SIZE(hdmi->resets), hdmi->resets);
	if (ret)
		dev_warn(hdmi->dev, "HDMI reset assertion failed: %d\n", ret);
	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_CTRL,
				 MV310_SYS_GATES | MV310_SYS_RESETS,
				 MV310_SYS_RESETS);
	if (ret)
		dev_warn(hdmi->dev, "HDMI sysctrl reset failed: %d\n", ret);
	clk_bulk_disable_unprepare(mv310_link_clock(hdmi), hdmi->clocks);
}

static void mv310_clear_sink(struct mv310_hdmi *hdmi)
{
	hdmi->hpd_reinit = false;
	mv310_forget_probe(hdmi);
	histb_audio_invalidate(&hdmi->audio);
	WRITE_ONCE(hdmi->sink_bt2020_rgb, false);
	WRITE_ONCE(hdmi->sink_bt2020_ycc, false);
	WRITE_ONCE(hdmi->sink_scdc, false);
}

enum drm_connector_status mv310_detect(struct drm_bridge *bridge,
				       struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	enum drm_connector_status status;

	mutex_lock(&hdmi->lock);
	if (connector && !hdmi->connector)
		hdmi->connector = connector;
	status = !hdmi->powered ? connector_status_unknown :
		 mv310_connected(hdmi) ? connector_status_connected :
		 connector_status_disconnected;
	if (status == connector_status_disconnected)
		mv310_clear_sink(hdmi);
	mutex_unlock(&hdmi->lock);

	if (connector) {
		mutex_lock(&hdmi->cec_pa_lock);
		if (hdmi->cec) {
			struct cec_connector_info info;

			cec_fill_conn_info_from_drm(&info, connector);
			cec_s_conn_info(hdmi->cec, &info);
			if (status == connector_status_disconnected)
				cec_phys_addr_invalidate(hdmi->cec);
		}
		mutex_unlock(&hdmi->cec_pa_lock);
	}
	return status;
}

/* Direct detection publishes the ELD before this callback, even with poll=0. */
static void mv310_hpd_notify(struct drm_bridge *bridge, enum drm_connector_status status)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	struct drm_connector *connector;
	bool pending;

	if (status != connector_status_connected || current_work() == &hdmi->hpd_work.work)
		return;

	guard(mutex)(&hdmi->lock);
	connector = hdmi->connector;
	if (!connector || hdmi->suspending || hdmi->removing)
		return;

	pending = hdmi->audio.sink == HISTB_AUDIO_REFRESHING;
	if (histb_audio_cache_probe(&hdmi->audio, connector)) {
		hdmi->enable_retried = false;
		if (connector->state && connector->state->crtc)
			mv310_queue_recheck(hdmi, true, 0);
	} else if (pending) {
		hdmi->audio.sink = HISTB_AUDIO_REFRESHING;
	}
}

/* Probe publishes display_info and ELD before the worker takes the modeset locks. */
static void mv310_recover_link(struct mv310_hdmi *hdmi, struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc *crtc;
	bool validated = false, notify = false;
	int idx, ret;

	if (!drm_dev_enter(dev, &idx))
		return;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);
	mutex_lock(&hdmi->lock);
	if (hdmi->connector != connector || !hdmi->powered || hdmi->suspending ||
	    hdmi->removing || hdmi->hpd_irq_seen || !mv310_connected(hdmi))
		goto unlock;

	crtc = connector->state ? connector->state->crtc : NULL;
	if (!crtc || !crtc->state)
		goto unlock;

	if (crtc->state->commit && !completion_done(&crtc->state->commit->hw_done)) {
		const struct drm_display_info *info = &connector->display_info;
		bool pending = hdmi->audio.sink == HISTB_AUDIO_REFRESHING;
		bool changed;

		/* Forced probes may skip hpd_notify. Compare only with live transport. */
		changed = histb_audio_cache_probe(&hdmi->audio, connector) ||
			  pending || hdmi->hpd_reinit || info->is_hdmi != hdmi->mode_is_hdmi ||
			  info->has_hdmi_infoframe != hdmi->mode_has_hdmi_infoframe;
		mv310_queue_recheck(hdmi, changed, msecs_to_jiffies(20));
		goto defer;
	}
	histb_audio_cache_sink(&hdmi->audio, connector, true);
	if (!crtc->state->active)
		goto unlock;

	if (connector->state->link_status == DRM_LINK_STATUS_BAD ||
	    hdmi->link_state == MV310_LINK_OFF ||
	    (mv310_link_ready(hdmi) &&
	     !histb_hdmi_sink_supports_state(connector, hdmi->mode_is_hdmi,
					     hdmi->mode_has_hdmi_infoframe,
					     READ_ONCE(hdmi->sink_bt2020_rgb),
					     READ_ONCE(hdmi->sink_bt2020_ycc)))) {
		if (hdmi->enable_retried && connector->state->link_status == DRM_LINK_STATUS_BAD)
			goto bad;
		hdmi->enable_retried = true;
		hdmi->hpd_reinit = true;
		mutex_unlock(&hdmi->lock);
		ret = histb_hdmi_reset_crtc(crtc, &ctx);
		mutex_lock(&hdmi->lock);
		if (ret == -EDEADLK)
			goto unlock;
		if (ret || !mv310_link_ready(hdmi))
			goto bad;
		connector->state->link_status = DRM_LINK_STATUS_GOOD;
	}
	validated = mv310_link_ready(hdmi) && !hdmi->hpd_irq_seen;
	goto unlock;

bad:
	hdmi->enable_retried = true;
	if (hdmi->link_state != MV310_LINK_OFF || hdmi->pixel_enabled) {
		mv310_phy_off(hdmi);
		mv310_packets_off(hdmi);
		hdmi->scdc_active = false;
		gk6323_hdcp_stop_locked(hdmi);
	}
	notify = connector->state->link_status != DRM_LINK_STATUS_BAD;
	connector->state->link_status = DRM_LINK_STATUS_BAD;
unlock:
	hdmi->hpd_reinit = false;
	if (validated) {
		if (hdmi->hdcp.requested)
			mv310_hdcp_queue_locked(hdmi, 0);
		if (!hdmi->audio.active && hdmi->mode_is_hdmi)
			mv310_audio_restore(hdmi);
	}
defer:
	mutex_unlock(&hdmi->lock);
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	if (notify && !READ_ONCE(hdmi->suspending) && !READ_ONCE(hdmi->removing))
		drm_kms_helper_connector_hotplug_event(connector);
	drm_dev_exit(idx);
}

static void mv310_hpd_refresh_connector(struct mv310_hdmi *hdmi,
					struct drm_connector *connector, bool connected,
					u32 hpd_gen)
{
	bool scdc;
	int idx;

	if (!drm_dev_enter(connector->dev, &idx))
		return;

	scdc = histb_hdmi_refresh_sink(&hdmi->bridge, connector, &hdmi->audio,
				       connected, &hdmi->suspending);
	WRITE_ONCE(hdmi->sink_scdc, scdc);

	if (connected && !READ_ONCE(hdmi->suspending)) {
		/* A failed recheck must reach the same recovery path as a cold link. */
		mutex_lock(&hdmi->lock);
		if (hdmi->mode_gen == hpd_gen && hdmi->powered && !hdmi->suspending &&
		    !hdmi->removing && mv310_link_ready(hdmi) && hdmi->scdc_active) {
			mv310_scdc_verify_locked(hdmi, NULL);
			if (hdmi->mode_gen == hpd_gen && hdmi->powered &&
			    hdmi->link_state == MV310_LINK_OFF)
				mv310_packets_off(hdmi);
		}
		mutex_unlock(&hdmi->lock);
	}
	drm_dev_exit(idx);
}

static bool mv310_scdc_matches(struct mv310_hdmi *hdmi)
{
	const u8 mask = SCDC_SCRAMBLING_ENABLE | SCDC_TMDS_BIT_CLOCK_RATIO_BY_40;
	u8 cfg;

	return !mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG, 0, &cfg, 1, false) &&
	       (cfg & mask) == mask;
}

static void mv310_hpd_work(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct mv310_hdmi, hpd_work);
	struct drm_connector *connector;
	enum drm_connector_status status;
	bool connected, recheck;
	u32 hpd_gen;

	mutex_lock(&hdmi->lock);
	/* Link retries and successful EDID reprobes also run with polling off. */
	if (!hdmi->powered || hdmi->suspending || hdmi->removing ||
	    (hdmi->hpd_enabled && histb_hdmi_wait_for_poll(&hdmi->bridge, &hdmi->hpd_work))) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	if (hdmi->irq < 0 && hdmi->hpd_enabled &&
	    (readl(hdmi->core + MV310_AON_INTR) & MV310_HPD)) {
		/* Acknowledge only HPD. The same W1C register carries CEC. */
		writel(MV310_HPD, hdmi->core + MV310_AON_INTR);
		hdmi->hpd_irq_seen = true;
		hdmi->hpd_seq++;
	}
	recheck = hdmi->recheck_pending;
	hdmi->recheck_pending = false;
	connected = mv310_connected(hdmi);
	status = connected ? connector_status_connected : connector_status_disconnected;
	connector = hdmi->connector;
	if (!hdmi->hpd_irq_seen && (!hdmi->hpd_enabled || status == hdmi->last_status)) {
		if (!connected || !connector || !recheck) {
			if (!connected && (hdmi->audio.probe_valid || hdmi->hpd_reinit))
				mv310_clear_sink(hdmi);
			mutex_unlock(&hdmi->lock);
			goto reschedule;
		}
		/* Lost scrambling on a reprobe is a sink change even without an HPD IRQ. */
		if (!mv310_link_ready(hdmi) || !hdmi->scdc_active || mv310_scdc_matches(hdmi)) {
			drm_connector_get(connector);
			mutex_unlock(&hdmi->lock);
			goto restore;
		}
	}

	/* A connected pulse can replace the sink without a sampled low. */
	if (!hdmi->hpd_irq_seen)
		hdmi->hpd_seq++;
	hdmi->hpd_irq_seen = false;
	hdmi->enable_retried = false;
	hdmi->hpd_reinit = connected && connector;
	hpd_gen = hdmi->mode_gen;
	histb_audio_begin_refresh(&hdmi->audio);
	gk6323_hdcp_stop_locked(hdmi);
	if (!connected)
		mv310_clear_sink(hdmi);
	if (connector)
		drm_connector_get(connector);
	mutex_unlock(&hdmi->lock);

	if (connector)
		mv310_hpd_refresh_connector(hdmi, connector, connected, hpd_gen);
	if (!connected) {
		guard(mutex)(&hdmi->cec_pa_lock);
		if (hdmi->cec && !READ_ONCE(hdmi->suspending))
			cec_phys_addr_invalidate(hdmi->cec);
	}

	if (READ_ONCE(hdmi->hpd_enabled) && !READ_ONCE(hdmi->suspending) &&
	    !READ_ONCE(hdmi->removing) &&
	    !histb_hdmi_wait_for_poll(&hdmi->bridge, &hdmi->hpd_work)) {
		mutex_lock(&hdmi->lock);
		hdmi->last_status = status;
		mutex_unlock(&hdmi->lock);
		drm_bridge_hpd_notify(&hdmi->bridge, status);
	}
restore:
	if (connected && connector)
		mv310_recover_link(hdmi, connector);
	if (connector)
		drm_connector_put(connector);
reschedule:
	/* Also sample the level: masked edge retention is not guaranteed. */
	if (hdmi->irq < 0 && READ_ONCE(hdmi->hpd_enabled) &&
	    READ_ONCE(hdmi->powered) && !READ_ONCE(hdmi->suspending))
		schedule_delayed_work(&hdmi->hpd_work, msecs_to_jiffies(40));
}

irqreturn_t mv310_irq(int irq, void *data)
{
	struct mv310_hdmi *hdmi = data;
	struct cec_msg msgs[MV310_CEC_FIFO_DEPTH] = {};
	unsigned int count = 0, i;
	u8 result = 0;
	u32 pending;

	mutex_lock(&hdmi->lock);
	if (!hdmi->powered)
		goto none;
	pending = readl(hdmi->core + MV310_AON_INTR) &
		  readl(hdmi->core + MV310_AON_MASK);
	if (!pending)
		goto none;

	/* Either line can signal the shared status register. */
	writel(pending, hdmi->core + MV310_AON_INTR);
	if ((pending & MV310_HPD) && hdmi->hpd_enabled && !hdmi->suspending) {
		hdmi->hpd_irq_seen = true;
		hdmi->hpd_seq++;
		schedule_delayed_work(&hdmi->hpd_work, 0);
	}
	if ((pending & MV310_CEC_INTR_TX) && hdmi->transmitting)
		result = mv310_cec_tx_result(hdmi, pending);
	if ((pending & MV310_CEC_INTR_RX) && hdmi->cec_enabled)
		count = mv310_cec_receive(hdmi, msgs);
	mutex_unlock(&hdmi->lock);

	/* Core callbacks take adap->lock, which nests outside our lock. */
	if (result)
		cec_transmit_attempt_done(hdmi->cec, result);
	for (i = 0; i < count; i++)
		cec_received_msg(hdmi->cec, &msgs[i]);
	return IRQ_HANDLED;

none:
	mutex_unlock(&hdmi->lock);
	return IRQ_NONE;
}

static void mv310_hpd_enable(struct drm_bridge *bridge)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mutex_lock(&hdmi->lock);
	if (hdmi->removing) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	WRITE_ONCE(hdmi->hpd_enabled, true);
	if (hdmi->powered) {
		writel(MV310_HPD, hdmi->core + MV310_AON_INTR);
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD,
			     hdmi->irq >= 0 ? MV310_HPD : 0);
		schedule_delayed_work(&hdmi->hpd_work, msecs_to_jiffies(20));
	}
	mutex_unlock(&hdmi->lock);
}

void mv310_hpd_disable(struct drm_bridge *bridge)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->hpd_enabled, false);
	/* A queued link retry is independent of the polling subscription. */
	if (hdmi->suspending || hdmi->removing || !hdmi->recheck_pending) {
		hdmi->hpd_irq_seen = false;
		/* DRM holds hpd_mutex, so notification must drain outside this callback. */
		cancel_delayed_work(&hdmi->hpd_work);
	}
	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD, 0);
	mutex_unlock(&hdmi->lock);
	if (hdmi->irq >= 0 && !READ_ONCE(hdmi->removing))
		synchronize_irq(hdmi->irq);
}

static enum drm_mode_status mv310_mode_valid(struct drm_bridge *bridge,
					   const struct drm_display_info *info,
					   const struct drm_display_mode *mode)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	unsigned long rate = mode->clock * 1000UL;
	long rounded;

	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->flags & (DRM_MODE_FLAG_DBLSCAN | DRM_MODE_FLAG_DBLCLK) ||
	    mode->vscan > 1)
		return MODE_BAD;
	if (mode->clock < 25000)
		return MODE_CLOCK_LOW;
	if (rate > MV310_MAX_TMDS)
		return MODE_CLOCK_HIGH;
	if (hdmi->gk6323 && drm_mode_is_420_only(info, mode) &&
	    (mode->clock <= 50000 || (mode->clock > 340000 && mode->clock <= 400000)))
		return MODE_CLOCK_RANGE;
	if (rate > 340000000 &&
	    !(hdmi->gk6323 && rate > 400000000 && drm_mode_is_420(info, mode)) &&
	    (!info->is_hdmi || !info->hdmi.scdc.supported ||
	     !info->hdmi.scdc.scrambling.supported))
		return MODE_CLOCK_HIGH;
	rounded = clk_round_rate(hdmi->clocks[MV310_PIXEL].clk, rate);
	if (rounded < 0 || abs_diff((unsigned long)rounded, rate) > rate / 1000)
		return MODE_CLOCK_RANGE;
	return MODE_OK;
}

static enum drm_mode_status mv310_tmds_valid(const struct drm_bridge *bridge,
					   const struct drm_display_mode *mode,
					   unsigned long long rate)
{
	unsigned long long pixel = mode->clock * 1000ULL;

	if (rate < 25000000 || rate > MV310_MAX_TMDS)
		return MODE_CLOCK_RANGE;
	if (!container_of_const(bridge, struct mv310_hdmi, bridge)->gk6323)
		return rate == pixel ? MODE_OK : MODE_CLOCK_RANGE;
	if (mode->clock > 340000 && rate > pixel)
		return MODE_CLOCK_RANGE;
	if (rate < pixel &&
	    (mode->clock <= 50000 || (mode->clock > 340000 && mode->clock <= 400000)))
		return MODE_CLOCK_RANGE;
	return MODE_OK;
}

static void mv310_connector_release(void *data)
{
	struct mv310_hdmi *hdmi = data;

	mv310_hpd_disable(&hdmi->bridge);
	mutex_lock(&hdmi->lock);
	hdmi->connector = NULL;
	mv310_clear_sink(hdmi);
	hdmi->hdcp.requested = false;
	hdmi->hdcp.connector = NULL;
	gk6323_hdcp_stop_locked(hdmi);
	mutex_unlock(&hdmi->lock);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	cancel_delayed_work_sync(&hdmi->hdcp.work);
}

int histb_mv310_connector_init(struct drm_bridge *bridge,
			       struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi;
	bool gk6323;
	int ret;

	gk6323 = of_device_is_compatible(bridge->of_node, "goke,gk6323v100c-hdmi");
	if (!gk6323 &&
	    !of_device_is_compatible(bridge->of_node, "hisilicon,hi3798mv310-hdmi"))
		return 0;

	hdmi = to_mv310(bridge);
	mutex_lock(&hdmi->lock);
	hdmi->connector = connector;
	mutex_unlock(&hdmi->lock);
	/* Open DRM files can outlive the consumer's driver binding. */
	ret = devm_add_action_or_reset(connector->dev->dev, mv310_connector_release, hdmi);
	if (ret)
		return ret;

	if (!gk6323)
		return 0;

	ret = drm_mode_create_hdmi_colorspace_property(connector,
				BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
				BIT(DRM_MODE_COLORIMETRY_BT2020_YCC));
	if (ret)
		return ret;
	ret = drm_connector_attach_colorspace_property(connector);
	if (ret)
		return ret;

	if (!hdmi->hdcp.available)
		return 0;

	ret = drm_connector_attach_content_protection_property(connector, true);
	if (ret)
		return ret;

	mutex_lock(&hdmi->lock);
	hdmi->hdcp.connector = connector;
	mutex_unlock(&hdmi->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(histb_mv310_connector_init);

static int mv310_atomic_check(struct drm_bridge *bridge,
			      struct drm_bridge_state *bridge_state,
			      struct drm_crtc_state *crtc_state,
			      struct drm_connector_state *conn_state)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	struct drm_connector *connector = conn_state->connector;
	const struct drm_display_info *info = &connector->display_info;
	struct drm_atomic_state *state = bridge_state->base.state;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_connector_state *old;
	struct hdmi_avi_infoframe *avi;
	bool rgb;
	int ret;

	old = drm_atomic_get_old_connector_state(state, connector);
	if (drm_hdmi_connector_is_powering_down(crtc_state, old, conn_state)) {
		histb_hdmi_check_modeset_state(crtc_state, old, conn_state, true,
					       &histb_hdmi_state(bridge_state)->cp_demoted);
		return 0;
	}

	if (mv310_mode_valid(bridge, info, mode) != MODE_OK)
		return -EINVAL;
	ret = histb_hdmi_check_metadata(conn_state);
	if (ret)
		return ret;
	ret = drm_atomic_helper_connector_hdmi_check(connector, state);
	if (ret)
		return ret;

	rgb = conn_state->hdmi.output_format == HDMI_COLORSPACE_RGB;
	if (!hdmi->gk6323 &&
	    (!rgb || conn_state->hdmi.output_bpc != 8 || conn_state->hdr_output_metadata))
		return -EINVAL;
	/* The direct HPLL feed above 340 MHz has no deep-colour divider for
	 * full-rate samples. 4:2:0 halves the sample rate, needs pixel > 50 MHz
	 * for CRG TMDS_DIV <= 8 and excludes (340, 400] MHz where HPLL/2 drops
	 * PHY_REF below 40 MHz and disagrees with the PHY sample post-divider.
	 */
	if (mode->clock > 340000 && conn_state->hdmi.tmds_char_rate > mode->clock * 1000ULL)
		return -EINVAL;
	if (conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV420 &&
	    (mode->clock <= 50000 || (mode->clock > 340000 && mode->clock <= 400000)))
		return -EINVAL;
	if (conn_state->hdmi.tmds_char_rate > 340000000 &&
	    (!info->hdmi.scdc.supported || !info->hdmi.scdc.scrambling.supported))
		return -EINVAL;
	if (!histb_hdmi_hdr_format_valid(conn_state, READ_ONCE(hdmi->sink_bt2020_rgb),
					 READ_ONCE(hdmi->sink_bt2020_ycc)))
		return -EINVAL;

	/* The packet RAM is written in atomic_enable, including metadata-only commits. */
	histb_hdmi_check_modeset_state(crtc_state, old, conn_state, true,
				       &histb_hdmi_state(bridge_state)->cp_demoted);

	avi = &conn_state->hdmi.infoframes.avi.data.avi;
	avi->colorspace = conn_state->hdmi.output_format;
	if (rgb) {
		if (conn_state->hdmi.broadcast_rgb == DRM_HDMI_BROADCAST_RGB_LIMITED)
			return -EINVAL;
		conn_state->hdmi.is_limited_range = false;
		avi->quantization_range = HDMI_QUANTIZATION_RANGE_FULL;
	} else {
		conn_state->hdmi.is_limited_range = true;
		avi->quantization_range = HDMI_QUANTIZATION_RANGE_DEFAULT;
		avi->ycc_quantization_range = HDMI_YCC_QUANTIZATION_RANGE_LIMITED;
		avi->colorimetry = mode->vdisplay <= 576 ? HDMI_COLORIMETRY_ITU_601 :
				   HDMI_COLORIMETRY_ITU_709;
	}
	if (conn_state->hdr_output_metadata) {
		avi->colorimetry = HDMI_COLORIMETRY_EXTENDED;
		avi->extended_colorimetry = HDMI_EXTENDED_COLORIMETRY_BT2020;
	}
	histb_hdmi_snapshot_sink(bridge_state, old, conn_state, &hdmi->audio);
	return 0;
}

static void mv310_pre_enable(struct drm_bridge *bridge,
			     struct drm_atomic_state *state)
{
	const struct histb_hdmi_bridge_state *checked = histb_hdmi_new_state(state, bridge);
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	struct drm_connector *connector;
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	unsigned long rate, sample;
	u32 pack;
	int ret;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (!connector)
		return;
	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (!conn_state || !conn_state->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (!crtc_state)
		return;
	rate = crtc_state->adjusted_mode.clock * 1000UL;
	mutex_lock(&hdmi->lock);
	if (checked->explicit_recovery)
		hdmi->enable_retried = false;
	hdmi->mode_gen++;
	if (!hdmi->powered) {
		ret = -EHOSTDOWN;
		goto error;
	}
	mv310_phy_off(hdmi);
	ret = clk_set_rate(hdmi->clocks[MV310_PIXEL].clk, rate);
	if (ret)
		goto error;
	if (abs_diff(clk_get_rate(hdmi->clocks[MV310_PIXEL].clk), rate) > rate / 1000) {
		ret = -ERANGE;
		goto error;
	}
	if (hdmi->gk6323) {
		ret = clk_set_rate(hdmi->clocks[MV310_TMDS].clk,
				   conn_state->hdmi.tmds_char_rate);
		if (ret)
			goto error;
	}
	ret = clk_prepare_enable(hdmi->clocks[mv310_link_clock(hdmi)].clk);
	if (ret)
		goto error;
	hdmi->pixel_enabled = true;
	sample = rate;
	if (conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV420)
		sample /= 2;
	rate = conn_state->hdmi.tmds_char_rate;
	pack = histb_hdmi_pack_mode(conn_state->hdmi.output_format, conn_state->hdmi.output_bpc);
	ret = mv310_phy_configure(hdmi, sample, rate, pack);
	if (ret)
		goto error;
	mv310_video_path(hdmi, conn_state, &crtc_state->adjusted_mode, pack);
	mv310_update(hdmi->core, MV310_TIMING_GEN, BIT(0), 0);
	writel(0, hdmi->core + MV310_VIDEO_BLANK);
	hdmi->mode_is_hdmi = checked->sink.is_hdmi;
	hdmi->mode_has_hdmi_infoframe = checked->sink.has_hdmi_infoframe;
	writel(hdmi->mode_is_hdmi ? BIT(0) | BIT(2) | (pack ? BIT(1) : 0) : 0,
	       hdmi->core + MV310_AVMIXER);
	if (hdmi->mode_is_hdmi) {
		writel(0, hdmi->core + MV310_CP_CFG);
		writel(MV310_AVMUTE_SET, hdmi->core + MV310_AVMUTE);
		writel(MV310_CP_EN, hdmi->core + MV310_CP_CFG);
	} else {
		writel(0, hdmi->core + MV310_AVMUTE);
		writel(0, hdmi->core + MV310_CP_CFG);
	}
	/* Reset data path only; preserve GK6323 HDCP 2.2 MCU reset bits. */
	mv310_update(hdmi->core, MV310_PWD_RESET, MV310_PWD_DATA_RESETS,
		     MV310_PWD_DATA_RESETS);
	udelay(5);
	mv310_update(hdmi->core, MV310_PWD_RESET, MV310_PWD_DATA_RESETS, 0);
	/* Program TX scrambler after tx_hdmi_srst_req (stock hdmi_mode_strategy). */
	writel(rate > 340000000 ? BIT(0) | BIT(1) : 0,
	       hdmi->core + MV310_ENCODER);
	/* Enable clock detection after reset; otherwise the packer stays blank. */
	writel(BIT(2) | BIT(4) | pack, hdmi->core + MV310_PACK_FIFO);
	usleep_range(1000, 2000);
	ret = mv310_scdc_configure(hdmi, &checked->sink, rate);
	if (ret)
		goto error;
	hdmi->tmds_khz = rate / 1000;
	hdmi->link_state = MV310_LINK_PRE_ENABLED;
	mutex_unlock(&hdmi->lock);
	return;
error:
	if (hdmi->powered)
		mv310_phy_off(hdmi);
	if (hdmi->pixel_enabled) {
		clk_disable_unprepare(hdmi->clocks[mv310_link_clock(hdmi)].clk);
		hdmi->pixel_enabled = false;
	}
	dev_err(hdmi->dev, "HDMI modeset preparation failed: %d\n", ret);
	mutex_unlock(&hdmi->lock);
}

static void mv310_enable(struct drm_bridge *bridge,
			 struct drm_atomic_state *state)
{
	const struct histb_hdmi_bridge_state *checked = histb_hdmi_new_state(state, bridge);
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	const struct drm_connector_state *conn_state;
	struct drm_connector *connector;
	u32 status, gen, start_hpd_seq;
	int ret;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (!connector)
		return;
	conn_state = drm_atomic_get_new_connector_state(state, connector);
	mutex_lock(&hdmi->lock);
	hdmi->connector = connector;
	gen = hdmi->mode_gen;
	start_hpd_seq = hdmi->hpd_seq;
	if (!mv310_link_pre_enabled(hdmi))
		goto failed;
	if (!mv310_connected(hdmi))
		goto failed;
	if (hdmi->mode_is_hdmi) {
		ret = histb_hdmi_write_packets(bridge, conn_state);
		if (ret) {
			dev_err(hdmi->dev, "HDMI infoframes failed: %d\n", ret);
			goto failed;
		}
	}
	/* CRTC timing is running now; require the pixel/TMDS ratio to settle. */
	ret = readl_poll_timeout(hdmi->core + MV310_PACK_FIFO_ST, status,
				 status & BIT(0), 1000, 20000);
	if (ret) {
		dev_err(hdmi->dev, "TMDS clock did not stabilize: %d\n", ret);
		goto failed;
	}
	/* GK6323 keeps clock-lane de-emphasis enabled and applies rterm at OE-on. */
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD | MV310_PHY_RTERM_PD,
		     hdmi->phy_rterm_pd |
		     (hdmi->gk6323 ? MV310_PHY_DE_PD & ~BIT(5) :
		      readl(hdmi->phy + MV310_PHY_PRE) & GENMASK(17, 0) ? BIT(5) :
		      MV310_PHY_DE_PD));
	if (hdmi->gk6323 || hdmi->scdc_active) {
		ktime_t oe_on = ktime_get();
		unsigned int tries;

		for (tries = 0; tries < 4; tries++) {
			u32 hpd_seq = hdmi->hpd_seq;

			if (hdmi->scdc_active) {
				mv310_scdc_verify_locked(hdmi, &oe_on);
				if (hdmi->mode_gen != gen || !hdmi->powered ||
				    hdmi->suspending || hdmi->removing)
					goto out;
				if (!mv310_link_pre_enabled(hdmi) || !mv310_connected(hdmi))
					goto failed;
			}
			if (hdmi->gk6323 && hdmi->mode_is_hdmi) {
				/*
				 * Match stock drv_hdmi_avmute_set (0x5cf9cc /
				 * 0x5cfab4): allow >= 500 ms after the final
				 * PHY OE enable (or intervening HPD pulse)
				 * before issuing GCP Clear_AVMUTE so HDMI
				 * sinks lock cleanly. Drop hdmi->lock during
				 * the wait so the shared AON HPD/CEC threaded
				 * IRQ is never starved.
				 */
				s64 elapsed_ms = ktime_ms_delta(ktime_get(), oe_on);

				if (elapsed_ms < 500) {
					mutex_unlock(&hdmi->lock);
					msleep(500 - (unsigned int)max_t(s64, elapsed_ms, 0));
					mutex_lock(&hdmi->lock);
					if (hdmi->mode_gen != gen || !hdmi->powered ||
					    hdmi->suspending || hdmi->removing ||
					    !mv310_link_pre_enabled(hdmi))
						goto out;
					if (!mv310_connected(hdmi))
						goto failed;
				}
			}
			if (hdmi->hpd_seq == hpd_seq)
				break;
			oe_on = ktime_get();
		}
		if (tries == 4)
			goto failed;
	}
	if (hdmi->mode_is_hdmi) {
		/* Issue GCP Clear AVMUTE matching Set_AVMUTE from pre_enable. */
		writel(0, hdmi->core + MV310_CP_CFG);
		writel(MV310_AVMUTE_CLR, hdmi->core + MV310_AVMUTE);
		writel(MV310_CP_EN, hdmi->core + MV310_CP_CFG);
	}
	hdmi->link_state = MV310_LINK_READY;
	hdmi->enable_retried = false;
	if (hdmi->hdcp.available && hdmi->hdcp.connector) {
		hdmi->hdcp.requested = conn_state->content_protection !=
			DRM_MODE_CONTENT_PROTECTION_UNDESIRED;
		gk6323_hdcp_audio_mute_update_locked(hdmi);
	}
	if (start_hpd_seq != hdmi->hpd_seq || histb_hdmi_sink_changed(&hdmi->audio, checked)) {
		/* A probe during PRE_ENABLED could not revalidate the active transport. */
		mv310_queue_recheck(hdmi, true, 0);
	} else if (!hdmi->hpd_reinit && !hdmi->hpd_irq_seen) {
		/* Resume already probed this sink before replaying the mode. */
		if (hdmi->last_status == connector_status_unknown &&
		    connector->status == connector_status_connected)
			hdmi->last_status = connector_status_connected;
		ret = histb_audio_enable_checked(&hdmi->audio, checked);
		if (ret && ret != -ENODEV)
			dev_err(hdmi->dev, "HDMI PCM restore failed: %d\n", ret);
	}
	if (!hdmi->hpd_reinit && !hdmi->hpd_irq_seen &&
	    hdmi->audio.sink != HISTB_AUDIO_REFRESHING)
		mv310_hdcp_queue_locked(hdmi, 0);
	goto out;

failed:
	if (!hdmi->powered || hdmi->suspending || hdmi->removing)
		goto out;
	hdmi->scdc_active = false;
	if (hdmi->link_state != MV310_LINK_OFF)
		mv310_phy_off(hdmi);
	mv310_packets_off(hdmi);
	/* Retry once outside the atomic tail. HPD recovery reports a second failure. */
	if (!hdmi->enable_retried && !hdmi->hpd_reinit && mv310_connected(hdmi)) {
		hdmi->enable_retried = true;
		mv310_queue_recheck(hdmi, true, 0);
	}
out:
	mutex_unlock(&hdmi->lock);
}

static void mv310_disable(struct drm_bridge *bridge,
			  struct drm_atomic_state *state)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	u32 gen;

	histb_hdmi_notify_cp_demoted(bridge, state);
	mutex_lock(&hdmi->lock);
	if (histb_hdmi_disabling(bridge, state)) {
		hdmi->enable_retried = false;
		mv310_forget_probe(hdmi);
	}
	if (hdmi->link_state == MV310_LINK_OFF && !hdmi->pixel_enabled)
		goto out;

	histb_audio_disable(&hdmi->audio);
	gen = ++hdmi->mode_gen;
	if (hdmi->powered) {
		bool need_avmute = mv310_link_ready(hdmi) &&
				   (readl(hdmi->core + MV310_AVMIXER) & BIT(0));

		hdmi->link_state = MV310_LINK_OFF;
		hdmi->mode_is_hdmi = false;
		if (need_avmute) {
			/* Signal GCP Set AVMUTE and observe vendor 120 ms mute_delay. */
			writel(0, hdmi->core + MV310_CP_CFG);
			writel(MV310_AVMUTE_SET, hdmi->core + MV310_AVMUTE);
			writel(MV310_CP_EN, hdmi->core + MV310_CP_CFG);
		}
		hdmi->hdcp.requested = false;
		gk6323_hdcp_stop_locked(hdmi);
		mv310_hdcp_queue_locked(hdmi, 0);
		if (need_avmute) {
			mutex_unlock(&hdmi->lock);
			usleep_range(120000, 130000);
			mutex_lock(&hdmi->lock);
			if (hdmi->mode_gen != gen || !hdmi->powered)
				goto out;
		}
		if (hdmi->scdc_active) {
			u8 zero = 0;

			mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG, 0,
					   &zero, 1, true);
			writel(0, hdmi->core + MV310_ENCODER);
			hdmi->scdc_active = false;
		}
		mv310_phy_off(hdmi);
		mv310_packets_off(hdmi);
	}
out:
	mutex_unlock(&hdmi->lock);
	cancel_work_sync(&hdmi->audio_unmute_work);
}

static void mv310_post_disable(struct drm_bridge *bridge,
			       struct drm_atomic_state *state)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mutex_lock(&hdmi->lock);
	if (hdmi->pixel_enabled) {
		clk_disable_unprepare(hdmi->clocks[mv310_link_clock(hdmi)].clk);
		hdmi->pixel_enabled = false;
	}
	mutex_unlock(&hdmi->lock);
}

static void mv310_detach(struct drm_bridge *bridge)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mv310_hpd_disable(bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	mutex_lock(&hdmi->lock);
	hdmi->connector = NULL;
	mv310_clear_sink(hdmi);
	mutex_unlock(&hdmi->lock);
	mutex_lock(&hdmi->cec_pa_lock);
	if (hdmi->cec) {
		cec_phys_addr_invalidate(hdmi->cec);
		cec_s_conn_info(hdmi->cec, NULL);
	}
	mutex_unlock(&hdmi->cec_pa_lock);
}

static const struct drm_bridge_funcs mv310_bridge_funcs = {
	.detach = mv310_detach,
	.atomic_reset = histb_hdmi_reset,
	.atomic_duplicate_state = histb_hdmi_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_check = mv310_atomic_check,
	.atomic_pre_enable = mv310_pre_enable,
	.atomic_enable = mv310_enable,
	.atomic_disable = mv310_disable,
	.atomic_post_disable = mv310_post_disable,
	.detect = mv310_detect,
	.hpd_notify = mv310_hpd_notify,
	.hpd_enable = mv310_hpd_enable,
	.hpd_disable = mv310_hpd_disable,
	.edid_read = mv310_edid_read,
	.mode_valid = mv310_mode_valid,
	.hdmi_tmds_char_rate_valid = mv310_tmds_valid,
	.hdmi_clear_infoframe = mv310_clear_infoframe,
	.hdmi_write_infoframe = mv310_write_infoframe,
};

static void mv310_release(void *data)
{
	struct mv310_hdmi *hdmi = data;
	int ret;

	mv310_hpd_disable(&hdmi->bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	cancel_work_sync(&hdmi->audio_unmute_work);
	mutex_lock(&hdmi->lock);
	mv310_power_off(hdmi);
	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_CTRL,
				 MV310_SYS_GATES | MV310_SYS_RESETS,
				 hdmi->saved_sysctrl);
	if (ret)
		dev_warn(hdmi->dev, "HDMI sysctrl restore failed: %d\n", ret);
	ret = regmap_update_bits(hdmi->sysctrl, MV310_SYS_MUX,
				 hdmi->mux_mask, hdmi->saved_mux);
	if (ret)
		dev_warn(hdmi->dev, "HDMI pinmux restore failed: %d\n", ret);
	if (hdmi->perictrl) {
		ret = regmap_update_bits(hdmi->perictrl, MV310_PERI_AUDIO_MUX,
					 MV310_PERI_AUDIO_MASK, hdmi->saved_audio_mux);
		if (ret)
			dev_warn(hdmi->dev, "HDMI audio mux restore failed: %d\n", ret);
	}
	mutex_unlock(&hdmi->lock);
}

static void mv310_quiesce(struct mv310_hdmi *hdmi, bool for_suspend)
{
	struct drm_connector *connector;
	struct drm_device *drm;
	bool abort, wait_cfg = false;

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->suspending, true);
	hdmi->hpd_irq_seen = false;
	hdmi->hpd_reinit = false;
	mv310_forget_probe(hdmi);
	histb_audio_disable(&hdmi->audio);
	hdmi->hdcp.requested = false;
	hdmi->hdcp.fw_loaded = false;
	gk6323_hdcp_stop_locked(hdmi);
	connector = hdmi->hdcp.connector;
	drm = hdmi->bridge.dev;
	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD, 0);
	mutex_unlock(&hdmi->lock);

	if (hdmi->irq >= 0)
		synchronize_irq(hdmi->irq);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	cancel_delayed_work_sync(&hdmi->hdcp.work);
	cancel_work_sync(&hdmi->audio_unmute_work);
	if (for_suspend && connector && drm) {
		if (!drm_modeset_lock(&drm->mode_config.connection_mutex,
				      NULL)) {
			if (connector->state &&
			    connector->state->content_protection ==
			    DRM_MODE_CONTENT_PROTECTION_ENABLED)
				drm_hdcp_update_content_protection(
					connector,
					DRM_MODE_CONTENT_PROTECTION_DESIRED);
			drm_modeset_unlock(&drm->mode_config.connection_mutex);
		}
	}
	mutex_lock(&hdmi->cec_pa_lock);
	if (hdmi->cec) {
		struct cec_adapter *adap = hdmi->cec;

		if (for_suspend)
			mv310_cec_prepare_suspend(hdmi);
		/* Reclaim logical addresses from the new bus after resume. */
		cec_phys_addr_invalidate(adap);
		mutex_lock(&adap->lock);
		wait_cfg = adap->is_configuring;
		mutex_unlock(&adap->lock);
	}
	mutex_unlock(&hdmi->cec_pa_lock);
	mutex_lock(&hdmi->lock);
	abort = hdmi->transmitting;
	hdmi->transmitting = false;
	mv310_power_off(hdmi);
	mutex_unlock(&hdmi->lock);
	if (hdmi->irq >= 0)
		synchronize_irq(hdmi->irq);
	if (hdmi->cec) {
		synchronize_irq(hdmi->cec_irq);
		cancel_delayed_work_sync(&hdmi->cec_timeout);
	}
	if (abort)
		cec_transmit_attempt_done(hdmi->cec, CEC_TX_STATUS_ERROR);
	if (wait_cfg)
		wait_for_completion(&hdmi->cec->config_completion);
	mv310_cec_reconcile_wake(hdmi);
	hdmi->last_status = connector_status_unknown;
}

static int mv310_suspend(struct device *dev)
{
	struct mv310_hdmi *hdmi = dev_get_drvdata(dev);

	mv310_quiesce(hdmi, true);
	return 0;
}

static int mv310_resume(struct device *dev)
{
	struct mv310_hdmi *hdmi = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->suspending, false);
	hdmi->enable_retried = false;
	/* The VDP consumer will reprobe DDC before replaying the saved state. */
	mv310_clear_sink(hdmi);
	ret = mv310_power_on(hdmi);
	if (!ret && hdmi->cec)
		mv310_cec_configure(hdmi);
	if (!ret && hdmi->hpd_enabled) {
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD,
			     hdmi->irq >= 0 ? MV310_HPD : 0);
		schedule_delayed_work(&hdmi->hpd_work, 0);
	}
	mutex_unlock(&hdmi->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mv310_pm_ops, mv310_suspend, mv310_resume);

static int mv310_map_hdcp_resources(struct platform_device *pdev,
				    struct mv310_hdmi *hdmi)
{
	if (!hdmi->gk6323 ||
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "pram") ||
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "dram") ||
	    !platform_get_resource_byname(pdev, IORESOURCE_MEM, "mcu-cpu"))
		return 0;

	hdmi->hdcp.pram = devm_platform_ioremap_resource_byname(pdev, "pram");
	if (IS_ERR(hdmi->hdcp.pram))
		return PTR_ERR(hdmi->hdcp.pram);
	hdmi->hdcp.dram = devm_platform_ioremap_resource_byname(pdev, "dram");
	if (IS_ERR(hdmi->hdcp.dram))
		return PTR_ERR(hdmi->hdcp.dram);
	hdmi->hdcp.mcu = devm_platform_ioremap_resource_byname(pdev, "mcu-cpu");
	if (IS_ERR(hdmi->hdcp.mcu))
		return PTR_ERR(hdmi->hdcp.mcu);
	hdmi->hdcp.available = true;
	return 0;
}

static int mv310_read_io_trim(struct mv310_hdmi *hdmi)
{
	struct device *dev = hdmi->dev;
	struct nvmem_cell *cell;
	size_t len;
	void *buf;

	if (!hdmi->gk6323)
		return 0;

	cell = devm_nvmem_cell_get(dev, "io-trim");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT || PTR_ERR(cell) == -EOPNOTSUPP)
			return 0;
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get HDMI IO trim\n");
	}
	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(dev, PTR_ERR(buf),
				     "failed to read HDMI IO trim\n");
	if (len == sizeof(u32)) {
		u32 raw = get_unaligned_le32(buf);

		hdmi->io_trim = (raw >> 8) & GK6323_SYS_HDMI_TRIM_MASK;
		hdmi->has_io_trim = true;
	}
	kfree(buf);
	return 0;
}

static void mv310_probe_hdcp_fw(struct mv310_hdmi *hdmi)
{
	const struct firmware *fw = NULL;
	u8 ver[4];

	if (!hdmi->hdcp.available)
		return;
	if (firmware_request_nowarn(&fw, GK6323_HDCP22_FW, hdmi->dev))
		return;
	mutex_lock(&hdmi->lock);
	if (!gk6323_hdcp_load_mcu_fw(hdmi, fw, ver))
		dev_info(hdmi->dev, "HDCP 2.2 MCU v%u.%u.%u.%u verified\n",
			 ver[0], ver[1], ver[2], ver[3]);
	gk6323_hdcp_stop_locked(hdmi);
	mutex_unlock(&hdmi->lock);
	release_firmware(fw);
}

static int mv310_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mv310_hdmi *hdmi;
	unsigned int i;
	int ret;

	hdmi = devm_drm_bridge_alloc(dev, struct mv310_hdmi, bridge,
				     &mv310_bridge_funcs);
	if (IS_ERR(hdmi))
		return PTR_ERR(hdmi);
	hdmi->dev = dev;
	hdmi->gk6323 = of_device_is_compatible(dev->of_node, "goke,gk6323v100c-hdmi");
	hdmi->mux_mask = hdmi->gk6323 ? GK6323_SYS_MUX_MASK : MV310_SYS_MUX_MASK;
	mutex_init(&hdmi->lock);
	mutex_init(&hdmi->cec_pa_lock);
	init_waitqueue_head(&hdmi->scdc_wait);
	hdmi->audio.lock = &hdmi->lock;
	hdmi->audio.data = hdmi;
	hdmi->audio.spdif = hdmi->gk6323;
	hdmi->audio.program = mv310_audio_program;
	hdmi->audio.stop = mv310_audio_stop;
	hdmi->audio.restore = mv310_audio_restore;
	hdmi->audio.trigger = mv310_audio_trigger;
	INIT_WORK(&hdmi->audio_unmute_work, mv310_audio_unmute_work);
	INIT_DELAYED_WORK(&hdmi->hpd_work, mv310_hpd_work);
	INIT_DELAYED_WORK(&hdmi->hdcp.work, mv310_hdcp_work);
	hdmi->last_status = -1;
	hdmi->irq = platform_get_irq_byname_optional(pdev, "aon");
	if (hdmi->irq < 0 && hdmi->irq != -ENXIO)
		return dev_err_probe(dev, hdmi->irq, "failed to get AON IRQ\n");
	hdmi->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(hdmi->core))
		return PTR_ERR(hdmi->core);
	hdmi->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(hdmi->phy))
		return PTR_ERR(hdmi->phy);
	ret = mv310_map_hdcp_resources(pdev, hdmi);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(hdmi->clocks); i++)
		hdmi->clocks[i].id = mv310_clock_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(hdmi->clocks), hdmi->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get HDMI clocks\n");
	for (i = 0; i < ARRAY_SIZE(hdmi->resets); i++)
		hdmi->resets[i].id = mv310_reset_names[i];
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(hdmi->resets),
						   hdmi->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get HDMI resets\n");
	hdmi->sysctrl = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "hisilicon,sysctrl");
	if (IS_ERR(hdmi->sysctrl))
		return dev_err_probe(dev, PTR_ERR(hdmi->sysctrl), "missing HDMI sysctrl\n");
	if (!hdmi->gk6323) {
		hdmi->perictrl = syscon_regmap_lookup_by_phandle(dev->of_node,
							       "hisilicon,perictrl");
		if (IS_ERR(hdmi->perictrl))
			return dev_err_probe(dev, PTR_ERR(hdmi->perictrl), "missing peripheral syscon\n");
		ret = regmap_read(hdmi->perictrl, MV310_PERI_AUDIO_MUX, &hdmi->saved_audio_mux);
		if (ret)
			return ret;
	}
	ret = regmap_read(hdmi->sysctrl, MV310_SYS_MUX, &hdmi->saved_mux);
	if (ret)
		return ret;
	ret = regmap_read(hdmi->sysctrl, MV310_SYS_CTRL, &hdmi->saved_sysctrl);
	if (ret)
		return ret;
	ret = mv310_read_io_trim(hdmi);
	if (ret)
		return ret;
	ret = mv310_power_on(hdmi);
	if (ret)
		return dev_err_probe(dev, ret, "HDMI power sequence failed\n");
	ret = devm_add_action_or_reset(dev, mv310_release, hdmi);
	if (ret)
		return ret;
	if (hdmi->irq >= 0) {
		ret = devm_request_threaded_irq(dev, hdmi->irq, NULL, mv310_irq,
						IRQF_SHARED | IRQF_ONESHOT,
						dev_name(dev), hdmi);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request HDMI AON IRQ\n");
	}
	ret = mv310_cec_register(pdev, hdmi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register HDMI CEC\n");

	hdmi->bridge.of_node = dev->of_node;
	hdmi->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	hdmi->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			   DRM_BRIDGE_OP_HPD | DRM_BRIDGE_OP_HDMI;
	hdmi->bridge.vendor = hdmi->gk6323 ? "GOKE" : "HISI";
	hdmi->bridge.product = hdmi->gk6323 ? "GK6323V100C HDMI" : "Hi3798MV310 HDMI";
	hdmi->bridge.supported_formats = BIT(HDMI_COLORSPACE_RGB);
	hdmi->bridge.max_bpc = 8;
	if (hdmi->gk6323) {
		hdmi->bridge.supported_formats |= BIT(HDMI_COLORSPACE_YUV444) |
						  BIT(HDMI_COLORSPACE_YUV422) |
						  BIT(HDMI_COLORSPACE_YUV420);
		hdmi->bridge.ycbcr_420_allowed = true;
		hdmi->bridge.color_format_property = true;
		hdmi->bridge.max_bpc = 12;
	}
	platform_set_drvdata(pdev, hdmi);
	ret = devm_drm_bridge_add(dev, &hdmi->bridge);
	if (ret)
		return ret;
	ret = histb_audio_register(dev, &hdmi->audio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register HDMI codec\n");
	mv310_probe_hdcp_fw(hdmi);
	dev_info(dev, "registered hisiv100 HDMI bridge (%s HPD), sink %s\n",
		 hdmi->irq >= 0 ? "AON IRQ" : "polled",
		 mv310_connected(hdmi) ? "connected" : "disconnected");
	return 0;
}

static void mv310_remove(struct platform_device *pdev)
{
	struct mv310_hdmi *hdmi = platform_get_drvdata(pdev);

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->removing, true);
	histb_audio_disable(&hdmi->audio);
	hdmi->hdcp.requested = false;
	gk6323_hdcp_stop_locked(hdmi);
	mutex_unlock(&hdmi->lock);
	mv310_hpd_disable(&hdmi->bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	histb_audio_unregister(&hdmi->audio);
	cancel_work_sync(&hdmi->audio_unmute_work);
	cancel_delayed_work_sync(&hdmi->hdcp.work);
}

static void mv310_shutdown(struct platform_device *pdev)
{
	struct mv310_hdmi *hdmi = platform_get_drvdata(pdev);

	if (!hdmi)
		return;
	mv310_quiesce(hdmi, false);
}

static const struct of_device_id mv310_of_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-hdmi" },
	{ .compatible = "goke,gk6323v100c-hdmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_of_match);

static struct platform_driver mv310_driver = {
	.probe = mv310_probe,
	.remove = mv310_remove,
	.shutdown = mv310_shutdown,
	.driver = {
		.name = "histb-hdmi-mv310",
		.of_match_table = mv310_of_match,
		.pm = pm_sleep_ptr(&mv310_pm_ops),
	},
};
module_platform_driver(mv310_driver);

MODULE_FIRMWARE(GK6323_HDCP22_FW);
MODULE_DESCRIPTION("Hi3798MV310 and GK6323V100C hisiv100 HDMI bridge and PHY");
MODULE_LICENSE("GPL");
