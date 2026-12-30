// SPDX-License-Identifier: GPL-2.0-only
/*
 * GK6323V100C HDMI HDCP 2.2 internal 8051 MCU firmware loader and state machine.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/jiffies.h>
#include <linux/unaligned.h>

#include <drm/display/drm_hdcp_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_modeset_lock.h>

#include "histb-hdmi-hdcp.h"
#include "histb-hdmi-mv310.h"

static void gk6323_hdcp_clear_intr(struct mv310_hdmi *hdmi)
{
	/* MCU_INTR0..3 are write-1-to-clear (stock hdcp22_intr_info_clear). */
	writel(0xff, hdmi->hdcp.mcu + GK6323_MCU_INTR0);
	writel(0xff, hdmi->hdcp.mcu + GK6323_MCU_INTR1);
	writel(0xff, hdmi->hdcp.mcu + GK6323_MCU_INTR2);
	writel(0xff, hdmi->hdcp.mcu + GK6323_MCU_INTR3);
}

static void gk6323_hdcp_clear_intr0_bit(struct mv310_hdmi *hdmi, u32 bit)
{
	writel(bit, hdmi->hdcp.mcu + GK6323_MCU_INTR0);
}

void gk6323_hdcp_audio_mute_update_locked(struct mv310_hdmi *hdmi)
{
	bool mute;

	if (!hdmi->gk6323 || !hdmi->powered)
		return;
	mute = hdmi->hdcp.requested && hdmi->hdcp.state != MV310_HDCP_ENCRYPTED;
	mv310_update(hdmi->core, GK6323_HDCP_AMUTE_CTRL,
		     GK6323_HDCP_AMUTE_MASK,
		     mute ? GK6323_HDCP_AMUTE_MASK : 0);
}

void gk6323_hdcp_stop_locked(struct mv310_hdmi *hdmi)
{
	if (!hdmi->hdcp.available)
		return;
	if (hdmi->powered) {
		if (!(readl(hdmi->core + MV310_PWD_RESET) & GK6323_RST_HDCP2X)) {
			writel(GK6323_MCU_AUTH_STOP,
			       hdmi->hdcp.mcu + GK6323_MCU_AUTH_CTRL);
			mv310_ddc_wait_idle(hdmi);
			gk6323_hdcp_clear_intr(hdmi);
		}
		mv310_update(hdmi->core, GK6323_HDCP2X_ENC_EN, BIT(0), 0);
		mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), 0);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     GK6323_RST_MCU | GK6323_RST_HDCP2X,
			     GK6323_RST_MCU | GK6323_RST_HDCP2X);
	}
	hdmi->hdcp.session++;
	release_firmware(hdmi->hdcp.srm);
	hdmi->hdcp.srm = NULL;
	hdmi->hdcp.state = MV310_HDCP_IDLE;
	hdmi->hdcp.rxid_ok = false;
	hdmi->hdcp.rpt_ok = false;
	gk6323_hdcp_audio_mute_update_locked(hdmi);
}

static int gk6323_hdcp_check_srm(struct mv310_hdmi *hdmi, const u8 *ids,
				 unsigned int count)
{
	const struct firmware *srm = hdmi->hdcp.srm;

	if (!srm)
		return 0;
	return histb_hdcp_check_revocation(srm->data, srm->size, ids, count);
}

int gk6323_hdcp_load_mcu_fw(struct mv310_hdmi *hdmi, const struct firmware *fw,
			    u8 ver[4])
{
	unsigned int i, retry, ms;

	if (fw && fw->size != GK6323_HDCP22_FW_SIZE) {
		dev_err(hdmi->dev, "HDCP 2.2 firmware size %zu != %u\n",
			fw->size, GK6323_HDCP22_FW_SIZE);
		return -EINVAL;
	}

	/* Release HDCP2X bus reset before touching PRAM/MCU regs; keep 8051 held. */
	mv310_update(hdmi->core, MV310_PWD_RESET,
		     GK6323_RST_MCU | GK6323_RST_HDCP2X, GK6323_RST_MCU);
	udelay(10);
	if (!hdmi->hdcp.fw_loaded) {
		if (!fw)
			return -ENOENT;
		writel(GK6323_MCU_AUTH_STOP, hdmi->hdcp.mcu + GK6323_MCU_AUTH_CTRL);
		mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), 0);
		for (i = 0; i < GK6323_HDCP22_FW_WORDS; i++) {
			u32 val = get_unaligned_le32(fw->data + i * sizeof(u32));

			for (retry = 0; retry < 5; retry++) {
				writel(val, hdmi->hdcp.pram + i * sizeof(u32));
				if (readl(hdmi->hdcp.pram + i * sizeof(u32)) == val)
					break;
			}
			if (retry == 5) {
				hdmi->hdcp.fw_loaded = false;
				return -EIO;
			}
		}
		hdmi->hdcp.fw_loaded = true;
	}

	writel(0, hdmi->hdcp.mcu + GK6323_MCU_HW_VER(0));
	writel(1, hdmi->hdcp.mcu + GK6323_MCU_HW_VER(1));
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_HW_VER(2));
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_HW_VER(3));
	for (i = 0; i < 4; i++)
		writel(0, hdmi->hdcp.mcu + GK6323_MCU_SW_VER(i));
	writel(GK6323_MCU_AUTH_STOP, hdmi->hdcp.mcu + GK6323_MCU_AUTH_CTRL);
	gk6323_hdcp_clear_intr(hdmi);
	mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), BIT(0));
	mv310_update(hdmi->core, MV310_PWD_RESET,
		     GK6323_RST_MCU | GK6323_RST_HDCP2X, 0);

	for (ms = 0; ms < GK6323_HDCP_BOOT_MS; ms++) {
		u32 any = 0;

		for (i = 0; i < 4; i++) {
			ver[i] = readl(hdmi->hdcp.mcu + GK6323_MCU_SW_VER(i)) & 0xff;
			any |= ver[i];
		}
		if (any)
			return 0;
		usleep_range(1000, 1500);
	}
	return -ETIMEDOUT;
}

static int gk6323_hdcp_start_locked(struct mv310_hdmi *hdmi,
				    const struct firmware *fw, u8 content_type)
{
	u8 ver[4];
	int ret;

	gk6323_hdcp_stop_locked(hdmi);
	ret = gk6323_hdcp_load_mcu_fw(hdmi, fw, ver);
	if (ret) {
		gk6323_hdcp_stop_locked(hdmi);
		return ret;
	}

	writel(1, hdmi->hdcp.mcu + GK6323_MCU_RPT_K0);
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_RPT_K1);
	/* Each AKE_Init starts a new repeater stream sequence at zero. */
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_RPT_M0);
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_RPT_M1);
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_RPT_M2);
	writel(0, hdmi->hdcp.mcu + GK6323_MCU_RPT_STRM_ID);
	writel(content_type, hdmi->hdcp.mcu + GK6323_MCU_RPT_TYPE);
	hdmi->hdcp.type = content_type;

	gk6323_hdcp_clear_intr(hdmi);
	writel(GK6323_MCU_AUTH_START, hdmi->hdcp.mcu + GK6323_MCU_AUTH_CTRL);
	hdmi->hdcp.state = MV310_HDCP_RUNNING;
	hdmi->hdcp.deadline = jiffies + msecs_to_jiffies(GK6323_HDCP_TIMEOUT_MS);
	dev_dbg(hdmi->dev, "HDCP 2.2 MCU v%u.%u.%u.%u started (type %u)\n",
		ver[0], ver[1], ver[2], ver[3], content_type);
	return 0;
}

static int gk6323_hdcp_check_sink(struct mv310_hdmi *hdmi)
{
	unsigned int i;

	for (i = 0; i < HDCP_2_2_RECEIVER_ID_LEN; i++)
		hdmi->hdcp.sink_rxid[i] =
			readl(hdmi->hdcp.dram + GK6323_DRAM_SINK_RXID + i * 4) & 0xff;
	return gk6323_hdcp_check_srm(hdmi, hdmi->hdcp.sink_rxid, 1);
}

static int gk6323_hdcp_check_repeater(struct mv310_hdmi *hdmi)
{
	u32 flags = readl(hdmi->hdcp.mcu + GK6323_MCU_RPT_FLAGS);
	u32 topo = readl(hdmi->hdcp.mcu + GK6323_MCU_RPT_TOPO);
	unsigned int dev_cnt = FIELD_GET(GK6323_RPT_DEV_CNT, topo);
	unsigned int dep_cnt = FIELD_GET(GK6323_RPT_DEP_CNT, topo);
	unsigned int i, b;

	if ((flags & (GK6323_RPT_CAS_EXC | GK6323_RPT_DEV_EXC)) ||
	    dev_cnt > HDCP_2_2_MAX_DEVICE_COUNT ||
	    dep_cnt > GK6323_HDCP22_MAX_DEPTH)
		return -EPERM;
	if (hdmi->hdcp.type == DRM_MODE_HDCP_CONTENT_TYPE1 &&
	    (flags & (GK6323_RPT_HDCP1X_DEV | GK6323_RPT_HDCP20_RPT)))
		return -EACCES;
	for (i = 0; i < dev_cnt; i++)
		for (b = 0; b < HDCP_2_2_RECEIVER_ID_LEN; b++)
			hdmi->hdcp.rpt_ids[i * HDCP_2_2_RECEIVER_ID_LEN + b] =
				readl(hdmi->hdcp.dram + GK6323_DRAM_RPT_ID_LIST +
				      i * 20 + b * 4) & 0xff;
	return dev_cnt ? gk6323_hdcp_check_srm(hdmi, hdmi->hdcp.rpt_ids, dev_cnt) : 0;
}

static int gk6323_hdcp_poll_locked(struct mv310_hdmi *hdmi)
{
	u32 intr0;
	int ret;

	intr0 = readl(hdmi->hdcp.mcu + GK6323_MCU_INTR0);
	if (intr0 & GK6323_MCU_INTR_FAIL) {
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_FAIL);
		return -EIO;
	}
	if (intr0 & GK6323_MCU_INTR_RXID) {
		ret = gk6323_hdcp_check_sink(hdmi);
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_RXID);
		if (ret)
			return ret;
		hdmi->hdcp.rxid_ok = true;
	}
	if (intr0 & GK6323_MCU_INTR_RPT) {
		ret = gk6323_hdcp_check_repeater(hdmi);
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_RPT);
		if (ret)
			return ret;
		hdmi->hdcp.rpt_ok = true;
	}
	if (intr0 & GK6323_MCU_INTR_DONE) {
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_DONE);
		if (!hdmi->hdcp.rxid_ok) {
			ret = gk6323_hdcp_check_sink(hdmi);
			if (ret)
				return ret;
			hdmi->hdcp.rxid_ok = true;
		}
		if ((readl(hdmi->hdcp.mcu + GK6323_MCU_CERT_RPT) & BIT(0)) &&
		    !hdmi->hdcp.rpt_ok) {
			ret = gk6323_hdcp_check_repeater(hdmi);
			if (ret)
				return ret;
			hdmi->hdcp.rpt_ok = true;
		}
		mv310_update(hdmi->core, GK6323_HDCP2X_ENC_EN, BIT(0), BIT(0));
		if (hdmi->hdcp.state < MV310_HDCP_AUTH_WAIT_ENC)
			hdmi->hdcp.state = MV310_HDCP_AUTH_WAIT_ENC;
	}
	if (hdmi->hdcp.state >= MV310_HDCP_AUTH_WAIT_ENC) {
		if (readl(hdmi->core + GK6323_HDCP2X_ENC_STATE) & BIT(0)) {
			hdmi->hdcp.state = MV310_HDCP_ENCRYPTED;
			gk6323_hdcp_audio_mute_update_locked(hdmi);
			return 1;
		}
		if (hdmi->hdcp.state == MV310_HDCP_ENCRYPTED)
			return -EPIPE;
	}
	if (time_after(jiffies, hdmi->hdcp.deadline))
		return -ETIMEDOUT;
	return 0;
}

void mv310_hdcp_queue_locked(struct mv310_hdmi *hdmi, unsigned long delay)
{
	if (hdmi->hdcp.available && hdmi->hdcp.connector && !hdmi->removing)
		mod_delayed_work(system_wq, &hdmi->hdcp.work, delay);
}

void mv310_hdcp_work(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(to_delayed_work(work),
					       struct mv310_hdmi, hdcp.work);
	const struct firmware *fw = NULL, *srm = NULL;
	struct drm_connector *connector;
	struct drm_device *drm;
	unsigned long delay = msecs_to_jiffies(50);
	bool need_fw, start, retry = false;
	u32 session;
	int ret = 0;

	mutex_lock(&hdmi->lock);
	if (!hdmi->hdcp.connector || hdmi->removing) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	drm = hdmi->bridge.dev;
	session = hdmi->hdcp.session;
	start = hdmi->hdcp.requested && hdmi->hdcp.state == MV310_HDCP_IDLE;
	need_fw = start && !hdmi->hdcp.fw_loaded;
	mutex_unlock(&hdmi->lock);
	if (!drm)
		return;

	/* Keep one validated snapshot for this authentication attempt. */
	if (start) {
		ret = firmware_request_nowarn(&srm, GK6323_HDCP22_SRM_FW, hdmi->dev);
		if (!ret)
			ret = histb_hdcp_validate_srm(srm->data, srm->size);
		else if (ret == -ENOENT)
			ret = 0;
	}
	if (!ret && need_fw)
		ret = request_firmware(&fw, GK6323_HDCP22_FW, hdmi->dev);

	if (!ww_mutex_trylock(&drm->mode_config.connection_mutex.mutex, NULL)) {
		mutex_lock(&hdmi->lock);
		mv310_hdcp_queue_locked(hdmi, delay);
		mutex_unlock(&hdmi->lock);
		goto release;
	}

	mutex_lock(&hdmi->lock);
	connector = hdmi->hdcp.connector;
	if (!connector || !connector->state || hdmi->removing)
		goto unlock;
	if (!hdmi->hdcp.requested || !hdmi->powered || !mv310_link_ready(hdmi) ||
	    hdmi->hpd_reinit || hdmi->scdc_verifying || !mv310_connected(hdmi)) {
		gk6323_hdcp_stop_locked(hdmi);
		if (connector->state->content_protection ==
		    DRM_MODE_CONTENT_PROTECTION_ENABLED)
			drm_hdcp_update_content_protection(connector,
					DRM_MODE_CONTENT_PROTECTION_DESIRED);
		retry = hdmi->hdcp.requested && hdmi->powered && mv310_link_ready(hdmi);
		delay = (hdmi->hpd_reinit || hdmi->scdc_verifying) ?
			msecs_to_jiffies(50) : msecs_to_jiffies(500);
		goto unlock;
	}

	retry = true;
	if (histb_hdmi_commit_pending(connector->state) || session != hdmi->hdcp.session)
		goto unlock;
	if (hdmi->hdcp.type != connector->state->hdcp_content_type &&
	    hdmi->hdcp.state != MV310_HDCP_IDLE) {
		gk6323_hdcp_stop_locked(hdmi);
		goto unlock;
	}
	if (hdmi->hdcp.state == MV310_HDCP_IDLE) {
		if (!start)
			goto unlock;
		if (ret)
			goto failed;
		if (connector->state->content_protection ==
		    DRM_MODE_CONTENT_PROTECTION_ENABLED)
			drm_hdcp_update_content_protection(connector,
					DRM_MODE_CONTENT_PROTECTION_DESIRED);
		ret = gk6323_hdcp_start_locked(hdmi, fw,
					       connector->state->hdcp_content_type);
		if (ret)
			goto failed;
		hdmi->hdcp.srm = srm;
		srm = NULL;
	}
	ret = gk6323_hdcp_poll_locked(hdmi);
	if (ret < 0)
		goto failed;
	if (ret == 1 && connector->state->content_protection ==
	    DRM_MODE_CONTENT_PROTECTION_DESIRED)
		drm_hdcp_update_content_protection(connector,
				DRM_MODE_CONTENT_PROTECTION_ENABLED);
	else if (!ret && connector->state->content_protection ==
		 DRM_MODE_CONTENT_PROTECTION_ENABLED)
		drm_hdcp_update_content_protection(connector,
				DRM_MODE_CONTENT_PROTECTION_DESIRED);
	goto unlock;

failed:
	gk6323_hdcp_stop_locked(hdmi);
	if (connector->state->content_protection ==
	    DRM_MODE_CONTENT_PROTECTION_ENABLED)
		drm_hdcp_update_content_protection(connector,
				DRM_MODE_CONTENT_PROTECTION_DESIRED);
	dev_warn_ratelimited(hdmi->dev, "HDCP 2.2 authentication failed: %d\n", ret);
	delay = msecs_to_jiffies(2000);
unlock:
	if (retry)
		mv310_hdcp_queue_locked(hdmi, delay);
	mutex_unlock(&hdmi->lock);
	drm_modeset_unlock(&drm->mode_config.connection_mutex);
release:
	release_firmware(srm);
	release_firmware(fw);
}
