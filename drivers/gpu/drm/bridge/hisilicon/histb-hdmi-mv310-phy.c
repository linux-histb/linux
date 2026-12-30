// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798MV310 / GK6323V100C hisiv100 HDMI PHY, DDC/EDID, SCDC, InfoFrames,
 * video path, and HDMI audio programming.
 */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/hdmi.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/cec.h>
#include <drm/display/drm_scdc.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>

#include "histb-hdmi-hdr.h"
#include "histb-hdmi-mv310.h"

void mv310_audio_stop(void *data)
{
	struct mv310_hdmi *hdmi = data;

	if (!hdmi->audio.configured)
		WRITE_ONCE(hdmi->audio_streaming, false);
	cancel_work(&hdmi->audio_unmute_work);
	if (!hdmi->powered)
		return;
	writel(BIT(1), hdmi->core + MV310_AUDIO_CTRL);
	writel(0, hdmi->core + MV310_AUDIO_CFG);
}

void mv310_phy_off(struct mv310_hdmi *hdmi)
{
	/*
	 * Match stock hal_hdmi_phy_oe_set(0): power down rterm (gc_pd_rterm=0xff)
	 * together with output drivers, de-emphasis, and supply whenever OE is off.
	 */
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD |
		     MV310_PHY_RTERM_PD | MV310_PHY_SUPPLY_PD,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD |
		     MV310_PHY_RTERM_PD | MV310_PHY_SUPPLY_PD);
	if (hdmi->audio.active)
		mv310_audio_disable_codec(hdmi);
	hdmi->link_state = MV310_LINK_OFF;
}

int mv310_audio_restore(void *data)
{
	struct mv310_hdmi *hdmi = data;

	if (hdmi->audio.sink == HISTB_AUDIO_REFRESHING)
		return -ENODEV;
	if (hdmi->removing || hdmi->audio.removing || hdmi->hpd_reinit || hdmi->hpd_irq_seen ||
	    hdmi->scdc_verifying || !hdmi->powered || !hdmi->mode_is_hdmi ||
	    !mv310_link_ready(hdmi) ||
	    !mv310_connected(hdmi)) {
		mv310_audio_disable_codec(hdmi);
		return -ENODEV;
	}
	if (!hdmi->audio.active && hdmi->connector)
		return mv310_audio_enable_codec(hdmi);
	return 0;
}

static int mv310_ddc_error(struct mv310_hdmi *hdmi)
{
	u32 status = readl(hdmi->core + MV310_DDC_STATE) |
		     readl(hdmi->core + MV310_DDC_AON_STATE);

	if (!mv310_connected(hdmi))
		return -ENODEV;
	if (status & BIT(0))
		return -ENXIO;
	if (status & BIT(1))
		return -EIO;
	return 0;
}

int mv310_ddc_wait_idle(struct mv310_hdmi *hdmi)
{
	u32 status;

	return readl_poll_timeout(hdmi->core + MV310_DDC_STATE, status,
				  !(status & MV310_DDC_BUSY), 100, 20000);
}

static void mv310_ddc_drive(struct mv310_hdmi *hdmi, u32 release)
{
	mv310_update(hdmi->core, MV310_DDC_MANUAL,
		     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN, release);
	udelay(5);
}

/* Clock out up to 30 SCL pulses and issue STOP only after the sink releases SDA. */
static int mv310_ddc_recover(struct mv310_hdmi *hdmi)
{
	u32 idle = MV310_DDC_SCL_ST | MV310_DDC_SDA_ST;
	u32 release = MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN;
	unsigned int i;
	u32 lines;
	int ret;

	ret = mv310_ddc_wait_idle(hdmi);
	if (ret)
		return ret;
	lines = readl(hdmi->core + MV310_DDC_MANUAL);
	if (!(lines & MV310_DDC_SCL_ST))
		return -ETIMEDOUT;
	if (lines & MV310_DDC_SDA_ST)
		return 0;

	mv310_update(hdmi->core, MV310_DDC_CTRL, MV310_DDC_MAN_EN,
		     MV310_DDC_MAN_EN);
	for (i = 0; i < 30; i++) {
		mv310_ddc_drive(hdmi, MV310_DDC_SDA_OEN);
		mv310_ddc_drive(hdmi, release);
		lines = readl(hdmi->core + MV310_DDC_MANUAL);
		if (!(lines & MV310_DDC_SCL_ST))
			break;
		if (lines & MV310_DDC_SDA_ST) {
			mv310_ddc_drive(hdmi, MV310_DDC_SDA_OEN);
			/* Pull SDA low while SCL is low to avoid generating START. */
			mv310_ddc_drive(hdmi, 0);
			mv310_ddc_drive(hdmi, MV310_DDC_SCL_OEN);
			break;
		}
	}
	mv310_ddc_drive(hdmi, release);
	mv310_update(hdmi->core, MV310_DDC_CTRL, MV310_DDC_MAN_EN, 0);

	return (readl(hdmi->core + MV310_DDC_MANUAL) & idle) == idle ? 0 : -ETIMEDOUT;
}

/* Called under lock; EDID reads and SCDC byte transfers share arbitration. */
int mv310_ddc_transfer(struct mv310_hdmi *hdmi, u8 slave, u8 offset,
			      u8 segment, u8 *buffer, size_t length, bool write)
{
	u32 status;
	size_t i;
	int ret, release_ret;

	if (!hdmi->powered || !mv310_connected(hdmi))
		return -ENODEV;
	if (!length || length > 128 || (write && length != 1))
		return -EINVAL;
	writel(1, hdmi->core + MV310_DDC_REQUEST);
	ret = readl_poll_timeout(hdmi->core + MV310_DDC_ACK, status,
				 status & BIT(0), 100, MV310_DDC_TIMEOUT_US);
	if (ret)
		goto release;
	ret = readl_poll_timeout(hdmi->core + MV310_DDC_MANUAL, status,
				 (status & 3) == 3, 100, 10000);
	if (ret)
		ret = mv310_ddc_recover(hdmi);
	if (ret)
		goto abort;
	ret = readl_poll_timeout(hdmi->core + MV310_DDC_STATE, status,
				 !(status & MV310_DDC_BUSY), 100,
				 MV310_DDC_TIMEOUT_US);
	if (ret)
		goto abort;
	writel(9, hdmi->core + MV310_DDC_CMD);
	writel(slave << 1 | offset << 8 | segment << 16,
	       hdmi->core + MV310_DDC_SLAVE);
	writel(length << 8, hdmi->core + MV310_DDC_COUNT);
	usleep_range(1000, 2000);
	writel(write ? 7 : segment ? 4 : 2, hdmi->core + MV310_DDC_CMD);
	if (write) {
		writel(*buffer, hdmi->core + MV310_DDC_WDATA);
		usleep_range(1000, 2000);
	}
	for (i = 0; !write && i < length; i++) {
		ret = readl_poll_timeout(hdmi->core + MV310_DDC_COUNT, status,
					(status & 0x1f) || mv310_ddc_error(hdmi),
					10, 20000);
		if (!ret)
			ret = mv310_ddc_error(hdmi);
		if (ret)
			goto abort;
		buffer[i] = readl(hdmi->core + MV310_DDC_RDATA);
		/* BSP requires >=5 us after reading each FIFO byte. */
		udelay(5);
	}
	ret = readl_poll_timeout(hdmi->core + MV310_DDC_STATE, status,
				 !(status & MV310_DDC_BUSY) || mv310_ddc_error(hdmi),
				 10, MV310_DDC_TIMEOUT_US);
	if (!ret)
		ret = mv310_ddc_error(hdmi);
abort:
	if (ret) {
		writel(0xf, hdmi->core + MV310_DDC_CMD);
		mv310_ddc_recover(hdmi);
	}
release:
	writel(0, hdmi->core + MV310_DDC_REQUEST);
	release_ret = readl_poll_timeout(hdmi->core + MV310_DDC_ACK, status,
					!(status & BIT(0)), 100,
					MV310_DDC_TIMEOUT_US);
	if (!ret)
		ret = release_ret;
	if (ret)
		dev_dbg(hdmi->dev, "DDC %02x:%02x failed: %d\n", slave, offset, ret);
	return ret;
}

static int mv310_read_edid_block(void *data, u8 *buffer,
			       unsigned int block, size_t length)
{
	if (block > 511)
		return -EINVAL;
	return mv310_ddc_transfer(data, 0x50, (block & 1) * 128,
				  block / 2, buffer, length, false);
}

int mv310_scdc_configure(struct mv310_hdmi *hdmi,
			       const struct drm_display_info *info,
			       unsigned long rate)
{
	bool high_rate = rate > 340000000;
	bool was_active = hdmi->scdc_active;
	unsigned int max_tries = (high_rate || was_active) ? 3 : 1;
	u8 version, config, readback, zero = 0;
	unsigned int tries;
	int ret = 0;

	hdmi->scdc_active = false;
	WRITE_ONCE(hdmi->sink_scdc, info->hdmi.scdc.supported);
	if (!info->hdmi.scdc.supported)
		return high_rate ? -EINVAL : 0;
	config = high_rate ?
		 SCDC_SCRAMBLING_ENABLE | SCDC_TMDS_BIT_CLOCK_RATIO_BY_40 : 0;
	for (tries = 0; tries < max_tries; tries++) {
		if (tries)
			usleep_range(20000, 22000);
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_SINK_VERSION, 0,
					 &version, 1, false);
		if (ret == -ENODEV)
			break;
		/*
		 * Match stock hal_hdmi_scdc_attr_set: log unexpected sink
		 * versions (including 0) or read failures but still attempt
		 * writing SCDC_SOURCE_VERSION and SCDC_TMDS_CONFIG.
		 */
		if (ret || version != 1)
			dev_dbg(hdmi->dev,
				"SCDC sink version read: ret=%d ver=%u\n",
				ret, ret ? 0 : version);
		version = 1;
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_SOURCE_VERSION, 0,
					 &version, 1, true);
		if (ret == -ENODEV)
			break;
		if (ret)
			continue;
		if (hdmi->gk6323) {
			/* Match stock hal_hdmi_scdc_attr_set: clear RR/test config. */
			mv310_ddc_transfer(hdmi, 0x54, SCDC_CONFIG_0, 0, &zero,
					   1, true);
			mv310_ddc_transfer(hdmi, 0x54, 0xc0, 0, &zero, 1, true);
			usleep_range(20000, 22000);
		}
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG, 0,
					 &config, 1, true);
		if (ret == -ENODEV)
			break;
		if (ret)
			continue;
		/* Stock GK6323 waits 20 ms before enabling PHY OE; MV310 waits >=1 ms. */
		if (hdmi->gk6323)
			usleep_range(20000, 22000);
		else
			usleep_range(1000, 2000);
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG, 0,
					 &readback, 1, false);
		if (ret == -ENODEV)
			break;
		if (ret)
			continue;
		if ((readback & (SCDC_SCRAMBLING_ENABLE |
				 SCDC_TMDS_BIT_CLOCK_RATIO_BY_40)) == config)
			break;
		if (tries == max_tries - 1 && high_rate) {
			/*
			 * Some HDMI 2.0 sinks do not latch SCDC_TMDS_CONFIG until
			 * PHY OE drives the scrambled clock; defer verification to
			 * mv310_enable()'s post-OE 200 ms retry loop.
			 */
			dev_dbg(hdmi->dev,
				"pre-OE SCDC_TMDS_CONFIG %#x != %#x; deferring verify\n",
				readback, config);
			ret = 0;
			break;
		}
		ret = -EIO;
	}
	if (ret) {
		if (!high_rate) {
			/*
			 * Match stock hdmi_mode_strategy: SCDC clear at <=340 MHz
			 * is best-effort and must not abort HDMI 1.4 modesets.
			 */
			dev_dbg(hdmi->dev,
				"SCDC clear for %lu Hz failed (%d); continuing HDMI 1.4 mode\n",
				rate, ret);
			return 0;
		}
		return ret;
	}
	hdmi->scdc_active = high_rate;
	return 0;
}

const struct drm_edid *mv310_edid_read(struct drm_bridge *bridge,
					   struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	const struct drm_edid *edid = NULL;
	bool bt2020_rgb = false, bt2020_ycc = false;

	mutex_lock(&hdmi->lock);
	/* Preserve cached sink capabilities while S3 has stopped DDC. */
	if (hdmi->suspending) {
		mutex_unlock(&hdmi->lock);
		return NULL;
	}
	if (hdmi->powered && !hdmi->removing && mv310_connected(hdmi)) {
		edid = drm_edid_read_custom(connector, mv310_read_edid_block, hdmi);
		if (drm_edid_valid(edid) && mv310_connected(hdmi)) {
			size_t len = histb_hdmi_edid_bt2020(edid, &bt2020_rgb, &bt2020_ycc);
			u32 crc = crc32(~0U, drm_edid_raw(edid), len);
			bool changed = hdmi->audio.probe_valid && crc != hdmi->edid_crc;

			/* DRM compares the full EDID and publishes the ELD after this callback. */
			hdmi->edid_crc = crc;
			if (histb_audio_record_probe(&hdmi->audio, connector) &&
			    !hdmi->hpd_reinit && connector->state && connector->state->crtc) {
				hdmi->enable_retried = false;
				mv310_queue_recheck(hdmi, changed, 0);
			}
		} else {
			drm_edid_free(edid);
			edid = NULL;
		}
	}
	if (!edid) {
		mv310_forget_probe(hdmi);
		histb_audio_invalidate(&hdmi->audio);
		WRITE_ONCE(hdmi->sink_scdc, false);
	}
	WRITE_ONCE(hdmi->sink_bt2020_rgb, bt2020_rgb);
	WRITE_ONCE(hdmi->sink_bt2020_ycc, bt2020_ycc);
	mutex_unlock(&hdmi->lock);

	mutex_lock(&hdmi->cec_pa_lock);
	if (hdmi->cec && !READ_ONCE(hdmi->suspending) && !READ_ONCE(hdmi->removing)) {
		if (edid)
			cec_s_phys_addr_from_edid(hdmi->cec, drm_edid_raw(edid));
		/* A short HPD pulse can replace the sink without a sampled low. */
		if (!edid || READ_ONCE(hdmi->removing) ||
		    (!READ_ONCE(hdmi->suspending) &&
		     mv310_detect(bridge, NULL) != connector_status_connected)) {
			cec_phys_addr_invalidate(hdmi->cec);
			WRITE_ONCE(hdmi->sink_bt2020_rgb, false);
			WRITE_ONCE(hdmi->sink_bt2020_ycc, false);
			drm_edid_free(edid);
			edid = NULL;
		}
	}
	mutex_unlock(&hdmi->cec_pa_lock);
	return edid;
}

static int mv310_packet_registers(enum hdmi_infoframe_type type,
				  u32 *header, u32 *config)
{
	switch (type) {
	case HDMI_INFOFRAME_TYPE_AUDIO:
		*header = MV310_AUDIO_HEADER;
		*config = MV310_AUDIO_CFG;
		return 0;
	case HDMI_INFOFRAME_TYPE_AVI:
		*header = MV310_AVI_HEADER;
		*config = MV310_AVI_CFG;
		return 0;
	case HDMI_INFOFRAME_TYPE_DRM:
		*header = GK6323_DRM_HEADER;
		*config = GK6323_DRM_CFG;
		return 0;
	case HDMI_INFOFRAME_TYPE_SPD:
		*header = MV310_SPD_HEADER;
		*config = MV310_SPD_CFG;
		return 0;
	case HDMI_INFOFRAME_TYPE_VENDOR:
		*header = MV310_VENDOR_HEADER;
		*config = MV310_VENDOR_CFG;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

int mv310_clear_infoframe(struct drm_bridge *bridge,
				 enum hdmi_infoframe_type type)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	u32 header, config;
	int ret = mv310_packet_registers(type, &header, &config);

	if (ret)
		return ret;
	writel(0, hdmi->core + config);
	return 0;
}

int mv310_write_infoframe(struct drm_bridge *bridge,
				 enum hdmi_infoframe_type type,
				 const u8 *buffer, size_t length)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	u32 header, config, word;
	unsigned int sub, byte, index;
	int ret = mv310_packet_registers(type, &header, &config);

	if (ret)
		return ret;
	if (length < 4 || length > 31)
		return -EINVAL;
	writel(0, hdmi->core + config);
	writel(buffer[0] | buffer[1] << 8 | buffer[2] << 16,
	       hdmi->core + header);
	/* Four seven-byte subpackets, stored as alternating 4/3 byte words. */
	for (sub = 0; sub < 8; sub++) {
		word = 0;
		for (byte = 0; byte < (sub & 1 ? 3 : 4); byte++) {
			index = 3 + (sub / 2) * 7 + (sub & 1 ? 4 : 0) + byte;
			if (index < length)
				word |= (u32)buffer[index] << (byte * 8);
		}
		writel(word, hdmi->core + header + 4 + sub * 4);
	}
	writel(3, hdmi->core + config);
	return 0;
}

/*
 * GK6323 ACR exceptions for the seven AIAO S/PDIF carrier rates.
 * Fractional video clocks in the factory table are truncated to kHz.
 * Match its 20 kHz window. CTS stays in hardware tracking mode.
 */
static u32 gk6323_audio_n(unsigned int rate, u32 tmds_khz)
{
	static const u32 rates[] = { 32000, 44100, 48000, 88200, 96000, 176400, 192000 };
	static const struct {
		u32 khz;
		u32 n[ARRAY_SIZE(rates)];
	} clocks[] = {
		{  25174, {  4576,  7007,  6864, 14014, 13728, 28028, 27456 } },
		{  31468, {  4576,  7007,  6864, 14014, 13728, 28028, 27456 } },
		{  37762, {  9152,  7007,  9152, 14014, 18304, 28028, 36608 } },
		{  74175, { 11648, 17836, 11648, 35672, 23296, 71344, 46592 } },
		{  92719, { 11648, 17836, 11648, 35672, 23296, 71344, 46592 } },
		{ 111263, { 11648,  8918, 11648, 17836, 23296, 35672, 46592 } },
		{ 148351, { 11648,  8918,  5824, 17836, 11648, 35672, 23296 } },
		{ 185439, { 11648,  8918,  5824, 17836, 11648, 35672, 23296 } },
		{ 222527, {  5824,  8918,  5824, 17836, 11648, 35672, 23296 } },
		{ 296703, {  5824,  4459,  5824,  8918, 11648, 17836, 23296 } },
		{ 297000, {  3072,  4704,  6144,  9408, 10240, 18816, 20480 } },
		/* 32 kHz uses N=5824 so CTS=527344 stays within 20-bit hardware CTS (0xfffff). */
		{ 370879, {  5824,  4459,  5824,  8918, 11648, 17836, 23296 } },
		{ 371250, {  3072,  4704,  5120,  9408, 10240, 18816, 20480 } },
		{ 445054, {  5824,  4459,  5824,  8918, 11648, 17836, 23296 } },
		{ 445500, {  3072,  4704,  6144,  9408, 12288, 18816, 24576 } },
		{ 593406, {  5824,  8918,  5824, 17836, 11648, 35672, 23296 } },
		/* HDMI 2.0 Table 7-2 specifies 37632 at 176.4 kHz (vendor typo: 27632). */
		{ 594000, {  3072,  9408,  6144, 18816, 12288, 37632, 24576 } },
	};
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(clocks); i++) {
		if (abs_diff(clocks[i].khz, tmds_khz) > 20)
			continue;
		for (j = 0; j < ARRAY_SIZE(rates); j++)
			if (rates[j] == rate)
				return clocks[i].n[j];
	}
	return mv310_audio_n(rate);
}

static void mv310_audio_lock_and_unmute_locked(struct mv310_hdmi *hdmi)
{
	u32 cts_sw, prev_cts = 0, cts;
	unsigned int i;

	if (!hdmi->gk6323 || !hdmi->powered || !mv310_link_ready(hdmi) ||
	    hdmi->scdc_verifying || !hdmi->audio.active ||
	    !hdmi->audio.configured || hdmi->audio.muted ||
	    !READ_ONCE(hdmi->audio_streaming))
		return;

	/*
	 * Switch ACR from initial SW CTS to HW CTS tracking now that AIAO
	 * S/PDIF TX is actively clocking the HDMI audio input, then poll
	 * GK6323_AUDIO_CTS_HW (0x1050[19:0]) for up to 20 x 1 ms until
	 * abs(CTS_HW - CTS_SW) <= 30 (matching stock
	 * hal_hdmi_ctrl_audio_mute_set @ 0x5b1e60..0x5b1e90) before clearing
	 * aud_mute_en. Fall back to consecutive-sample delta only if CTS_SW=0.
	 */
	cts_sw = readl(hdmi->core + GK6323_AUDIO_CTS_SW) &
		 GK6323_AUDIO_CTS_MASK;
	writel(BIT(0) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
	for (i = 0; i < 20; i++) {
		if (!READ_ONCE(hdmi->audio_streaming))
			return;
		usleep_range(1000, 1200);
		cts = readl(hdmi->core + GK6323_AUDIO_CTS_HW) &
		      GK6323_AUDIO_CTS_MASK;
		if (cts && ((cts_sw && abs_diff(cts, cts_sw) <= 30) ||
			    (!cts_sw && prev_cts && abs_diff(cts, prev_cts) <= 30)))
			break;
		prev_cts = cts;
	}
	if (!READ_ONCE(hdmi->audio_streaming))
		return;
	if (i == 20)
		dev_dbg(hdmi->dev, "HDMI audio CTS did not settle (hw=%u sw=%u); unmuting\n",
			cts, cts_sw);
	gk6323_hdcp_audio_mute_update_locked(hdmi);
	writel(0xe4000 | BIT(8) | BIT(0), hdmi->core + MV310_AUDIO_CTRL);
}

void mv310_audio_unmute_work(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(work, struct mv310_hdmi,
					       audio_unmute_work);

	mutex_lock(&hdmi->lock);
	/* A rejected ELD restore keeps the ALSA parameters but clears stream enable. */
	if (!hdmi->gk6323 || !hdmi->powered || !mv310_link_ready(hdmi) ||
	    hdmi->scdc_verifying || !hdmi->audio.active ||
	    !hdmi->audio.configured || hdmi->audio.muted ||
	    !(readl(hdmi->core + MV310_AUDIO_CTRL) & BIT(0))) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	if (!READ_ONCE(hdmi->audio_streaming)) {
		/* Stream stopped or paused: re-assert aud_mute_en + SW CTS. */
		writel(BIT(0) | BIT(1) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
		writel(0xe4000 | BIT(8) | BIT(1) | BIT(0),
		       hdmi->core + MV310_AUDIO_CTRL);
		mutex_unlock(&hdmi->lock);
		return;
	}
	mv310_audio_lock_and_unmute_locked(hdmi);
	mutex_unlock(&hdmi->lock);
}

void mv310_audio_trigger(void *data, int cmd)
{
	struct mv310_hdmi *hdmi = data;

	if (!hdmi->gk6323)
		return;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		WRITE_ONCE(hdmi->audio_streaming, true);
		if (!READ_ONCE(hdmi->removing))
			schedule_work(&hdmi->audio_unmute_work);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		WRITE_ONCE(hdmi->audio_streaming, false);
		if (!READ_ONCE(hdmi->removing))
			schedule_work(&hdmi->audio_unmute_work);
		break;
	default:
		break;
	}
}

int mv310_audio_program(void *data, const struct hdmi_codec_params *params)
{
	struct mv310_hdmi *hdmi = data;
	const u8 *status = params->iec.status;
	u8 buffer[HDMI_INFOFRAME_SIZE(AUDIO)];
	int ret;

	ret = hdmi_audio_infoframe_pack_only(&params->cea, buffer, sizeof(buffer));
	if (ret < 0)
		return ret;
	ret = mv310_write_infoframe(&hdmi->bridge, HDMI_INFOFRAME_TYPE_AUDIO,
				    buffer, ret);
	if (ret)
		return ret;
	/* hisiv100 hdmi_hal_ctrl.c:2980-3031, hdmi_reg_audio_path.h.
	 * GK6323 feeds the HDMI audio input from internal AIAO S/PDIF pad 0;
	 * MV310 uses I2S stereo layout 0, SD0. Hold SW CTS + aud_mute_en until
	 * AIAO S/PDIF TRIGGER_START clocks the input, then lock HW CTS.
	 */
	if (hdmi->gk6323) {
		u32 n = gk6323_audio_n(params->sample_rate, hdmi->tmds_khz);
		u32 cts_sw = 0;

		if (hdmi->tmds_khz && params->sample_rate)
			cts_sw = min_t(u64,
				       DIV_ROUND_CLOSEST_ULL((u64)hdmi->tmds_khz * 1000ULL * n,
							     128ULL * params->sample_rate),
				       GK6323_AUDIO_CTS_MASK);
		writel(0xf00, hdmi->core + MV310_AUDIO_FIFO);
		writel(n, hdmi->core + MV310_AUDIO_N);
		writel(cts_sw, hdmi->core + GK6323_AUDIO_CTS_SW);
		writel(BIT(0) | BIT(1) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     BIT(6) | BIT(7) | BIT(8),
			     BIT(6) | BIT(7) | BIT(8));
		udelay(5);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     BIT(6) | BIT(7) | BIT(8), 0);
		writel(0xe4000 | BIT(8) | BIT(1) | BIT(0),
		       hdmi->core + MV310_AUDIO_CTRL);
		if (READ_ONCE(hdmi->audio_streaming))
			mv310_audio_lock_and_unmute_locked(hdmi);
		return 0;
	}
	writel((status[4] & 0xf) << 8, hdmi->core + MV310_AUDIO_I2S);
	writel(status[0] | status[1] << 8 | status[2] << 16 | status[3] << 24,
	       hdmi->core + MV310_AUDIO_CHST0);
	writel(status[4], hdmi->core + MV310_AUDIO_CHST1);
	writel(0xf00, hdmi->core + MV310_AUDIO_FIFO);
	writel(mv310_audio_n(params->sample_rate), hdmi->core + MV310_AUDIO_N);
	writel(BIT(0) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
	mv310_update(hdmi->core, MV310_PWD_RESET, BIT(7) | BIT(8), BIT(7) | BIT(8));
	udelay(5);
	mv310_update(hdmi->core, MV310_PWD_RESET, BIT(7) | BIT(8), 0);
	writel(0xe4000 | BIT(4) | BIT(0), hdmi->core + MV310_AUDIO_CTRL);
	return 0;
}

int mv310_phy_configure(struct mv310_hdmi *hdmi, unsigned long sample,
			       unsigned long rate, u32 pack)
{
	u32 divider, main_clk, main_data, de, cap, term_clk, term, status, cap_enable;

	divider = sample <= 50000000 ? 3 : sample <= 100000000 ? 2 :
		  sample <= 200000000 ? 1 : 0;
	if (hdmi->gk6323) {
		/* Stock GK6323 analogue table, not the MV310 drive strengths. */
		main_clk = rate <= 340000000 ? 0x18 : 0x17;
		main_data = rate <= 340000000 ? 0x1f : 0x34;
		de = 0;
		cap = 0;
		cap_enable = 0;
		term_clk = rate <= 340000000 ? 0x60 : 0x20;
		term = rate <= 165000000 ? 0x20 : rate <= 340000000 ? 0x30 : 0x70;
	} else {
		/* MV310 enhanced analogue table, hdmi_hal_phy.c:176-184. */
		main_clk = 0x1a;
		main_data = rate <= 100000000 ? 0x2c : rate <= 340000000 ? 0x2d : 0x39;
		de = rate <= 100000000 ? 0 : rate <= 165000000 ? 3 : 2;
		cap = rate <= 100000000 || rate > 340000000 ? 1 :
		      rate <= 165000000 ? 0 : 2;
		cap_enable = rate > 165000000 && rate <= 340000000 ? 4 : 0;
		term_clk = 0x60;
		term = rate <= 165000000 ? 0x20 : rate <= 340000000 ? 0x10 : 0x80;
	}
	/*
	 * Stock g_phy_hw_spec_tab_gk6323v100c / hal_hdmi_phy_oe_set keeps
	 * gc_pd_rterm=0xff while PHY OE is off, then applies 0x01 (<=340 MHz)
	 * or 0x55 (>340 MHz, enabling load termination on D0/D1/D2) at OE-on.
	 */
	hdmi->phy_rterm_pd = FIELD_PREP(MV310_PHY_RTERM_PD,
					hdmi->gk6323 && rate > 340000000 ? 0x55U : 0x01U);
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_SUPPLY_PD | GENMASK(22, 21) | MV310_PHY_RTERM_PD | BIT(4),
		     divider << 21 | MV310_PHY_RTERM_PD | BIT(4));
	mv310_update(hdmi->phy, MV310_PHY_PLL,
		     GENMASK(17, 14) | GENMASK(11, 5) | BIT(19),
		     3 << 14 | 0x20 << 5);
	mv310_update(hdmi->phy, MV310_PHY_INSSC,
		     BIT(31) | BIT(30) | GENMASK(28, 27), BIT(31) | BIT(30));
	writel(1, hdmi->phy + MV310_PHY_RESET);
	udelay(5);
	writel(0, hdmi->phy + MV310_PHY_RESET);
	/* BSP requires >=500 us after clock configuration and PHY soft reset. */
	usleep_range(1000, 2000);
	mv310_update(hdmi->phy, MV310_PHY_CLK_HIGH, GENMASK(18, 9),
		     rate > 340000000 ? 0 : 0x1f << 9);
	writel(rate > 340000000 ? 0xfffff : 0x01f07c1f,
	       hdmi->phy + MV310_PHY_CLK_LOW);
	writel(0, hdmi->phy + MV310_PHY_FBSTEP);
	if (pack == 2) {
		/* 36-bit colour requires the feedback divider and a load pulse. */
		mv310_update(hdmi->phy, MV310_PHY_FBSSC, GENMASK(27, 0),
			     BIT(27) | 0x5a0000);
		mv310_update(hdmi->phy, MV310_PHY_FBSSC, BIT(24), BIT(24));
		mv310_update(hdmi->phy, MV310_PHY_FBSSC, BIT(24), 0);
		mv310_update(hdmi->phy, MV310_PHY_PLL_TEST, GENMASK(19, 0), 0x30000);
		mv310_update(hdmi->phy, MV310_PHY_PLL, BIT(19), BIT(19));
	} else {
		mv310_update(hdmi->phy, MV310_PHY_FBSSC, GENMASK(27, 0), 0x01640000);
		mv310_update(hdmi->phy, MV310_PHY_PLL_TEST, GENMASK(19, 0), 0);
	}
	mv310_update(hdmi->phy, MV310_PHY_MAIN, GENMASK(29, 0),
		     main_clk | main_data << 6 | main_data << 12 | main_data << 18);
	mv310_update(hdmi->phy, MV310_PHY_PRE, GENMASK(17, 0),
		     de | de << 6 | de << 12);
	mv310_update(hdmi->phy, MV310_PHY_CAP, GENMASK(17, 6),
		     cap << 6 | (cap | cap_enable) << 9 |
		     (cap | cap_enable) << 12 | (cap | cap_enable) << 15);
	writel(term_clk | term << 8 | term << 16 | term << 24,
	       hdmi->phy + MV310_PHY_TERM);
	if (hdmi->gk6323)
		mv310_update(hdmi->phy, MV310_PHY_TEST, GENMASK(15, 0) | GK6323_PHY_RX_SENSE,
			     0x50 | GK6323_PHY_RX_SENSE);
	else
		mv310_update(hdmi->phy, MV310_PHY_TEST, GENMASK(15, 0), 0x51);
	/* SSC bypass uses the HDMI clock comparator, not analogue TXPLL lock. */
	return readl_poll_timeout(hdmi->phy + MV310_PHY_STATUS, status,
				  status & BIT(20), 100, 100000);
}

void mv310_video_path(struct mv310_hdmi *hdmi, struct drm_connector_state *state,
			     const struct drm_display_mode *mode, u32 pack)
{
	enum hdmi_colorspace fmt = state->hdmi.output_format;
	bool y422 = fmt == HDMI_COLORSPACE_YUV422;
	bool y420 = fmt == HDMI_COLORSPACE_YUV420;
	u32 csc = 0x880, downsample = BIT(3);

	if (fmt != HDMI_COLORSPACE_RGB) {
		/* Input and output each have a four-bit description. Bit 3
		 * selects RGB, bit 2 full range and bits 1:0 the matrix.
		 */
		u32 matrix = state->hdr_output_metadata ? 2 : mode->vdisplay <= 576;

		csc = BIT(0) | BIT(3) | ((0xc0 | matrix << 4 | matrix) << 4);
		if (y422 || y420)
			downsample |= BIT(1) | BIT(0);
		if (y420)
			downsample = BIT(2) | BIT(1) | BIT(0);
	}

	/*
	 * Stock hal_hdmi_ctrl_videopath_set (0x5b0ca8): output VMUX uses
	 * (3,4,3) = 0xe3 for YCbCr 4:2:2 and identity (0,1,2) = 0x88 for
	 * RGB, YCbCr 4:4:4 and YCbCr 4:2:0 (paired with VDP 0xc600 BIT(6)=0).
	 */
	writel(y422 ? 0xe3 : 0x88, hdmi->core + MV310_VIDEO_DMUX);
	writel(pack || y422 ? 7 : 4, hdmi->core + MV310_DITHER);
	writel(csc, hdmi->core + MV310_CSC);
	writel(downsample, hdmi->core + MV310_DOWNSAMPLE);
	writel(y420 ? BIT(10) | BIT(0) : 0, hdmi->core + MV310_DATA_ALIGN);
}

/* Leave the shared AON HPD/CEC IRQ free to run during each settle interval. */
static int mv310_scdc_settle(struct mv310_hdmi *hdmi, u32 gen)
{
	mutex_unlock(&hdmi->lock);
	usleep_range(20000, 22000);
	mutex_lock(&hdmi->lock);
	if (hdmi->mode_gen != gen || !hdmi->powered || hdmi->suspending ||
	    hdmi->removing || !hdmi->scdc_active)
		return -ECANCELED;
	return mv310_connected(hdmi) ? 0 : -ENODEV;
}

static int mv310_scdc_verify(struct mv310_hdmi *hdmi, ktime_t *oe_on)
{
	const u8 want = SCDC_SCRAMBLING_ENABLE | SCDC_TMDS_BIT_CLOCK_RATIO_BY_40;
	u8 cfg, status = 0, wr_cfg = want;
	u32 gen = hdmi->mode_gen;
	unsigned int tries;
	int ret;

	/* A replacement sink must advertise SCDC before we try to restore it. */
	if (!oe_on && !READ_ONCE(hdmi->sink_scdc))
		return -EOPNOTSUPP;

	/* Some sinks latch both TMDS_CONFIG bits only after OE drives the clock. */
	for (tries = 0; ; tries++) {
		ret = mv310_scdc_settle(hdmi, gen);
		if (ret)
			return ret;
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_SCRAMBLER_STATUS,
					 0, &status, 1, false);
		if (ret == -ENODEV)
			return ret;
		cfg = 0;
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG,
					 0, &cfg, 1, false);
		if (!ret && (cfg & want) == want)
			return 0;
		if (ret == -ENODEV || tries == 10) {
			dev_err(hdmi->dev, "SCDC TMDS_CONFIG failed (cfg=%#x status=%#x)\n",
				cfg, status);
			return ret ?: -EIO;
		}

		mv310_update(hdmi->phy, MV310_PHY_POWER,
			     MV310_PHY_OUTPUT_PD | MV310_PHY_RTERM_PD,
			     MV310_PHY_OUTPUT_PD | MV310_PHY_RTERM_PD);
		writel(BIT(0) | BIT(1), hdmi->core + MV310_ENCODER);
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG,
					 0, &wr_cfg, 1, true);
		if (ret == -ENODEV)
			return ret;
		ret = mv310_scdc_settle(hdmi, gen);
		if (ret)
			return ret;
		mv310_update(hdmi->phy, MV310_PHY_POWER,
			     MV310_PHY_OUTPUT_PD | MV310_PHY_RTERM_PD,
			     hdmi->phy_rterm_pd);
		if (oe_on)
			*oe_on = ktime_get();
	}
}

void mv310_scdc_verify_locked(struct mv310_hdmi *hdmi, ktime_t *oe_on)
{
	u32 gen = hdmi->mode_gen;
	int ret;

	/* Do not interleave OE retries from HPD and atomic enable. */
	while (hdmi->scdc_verifying) {
		mutex_unlock(&hdmi->lock);
		wait_event(hdmi->scdc_wait, !READ_ONCE(hdmi->scdc_verifying));
		mutex_lock(&hdmi->lock);
		if (hdmi->mode_gen != gen || !hdmi->powered ||
		    hdmi->suspending || hdmi->removing || !hdmi->scdc_active)
			return;
	}
	WRITE_ONCE(hdmi->scdc_verifying, true);
	ret = mv310_scdc_verify(hdmi, oe_on);
	WRITE_ONCE(hdmi->scdc_verifying, false);
	wake_up_all(&hdmi->scdc_wait);

	/* Only the owner of this mode may take the link back to OFF. */
	if (hdmi->mode_gen != gen || !hdmi->powered || hdmi->suspending || hdmi->removing)
		return;
	if (ret) {
		hdmi->scdc_active = false;
		mv310_phy_off(hdmi);
		return;
	}
	if (mv310_link_ready(hdmi) && !hdmi->audio.removing &&
	    hdmi->audio.active && hdmi->audio.configured &&
	    !hdmi->audio.muted && READ_ONCE(hdmi->audio_streaming))
		schedule_work(&hdmi->audio_unmute_work);
}
