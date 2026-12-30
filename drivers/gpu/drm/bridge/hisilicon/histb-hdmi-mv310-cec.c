// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798MV310 / GK6323V100C hisiv100 HDMI CEC engine and standby wake sync.
 */
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/soc/hisilicon/gk6323-pmoc.h>
#include <linux/unaligned.h>

#include "histb-hdmi-mv310.h"

/* The AON interrupt mask is shared with HPD. Keep all updates under lock. */
static void mv310_cec_flush(struct mv310_hdmi *hdmi)
{
	mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_FLUSH_TX,
		     MV310_CEC_FLUSH_TX);
	usleep_range(10, 20);
	mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_FLUSH_TX, 0);
}

void mv310_cec_configure(struct mv310_hdmi *hdmi)
{
	u32 ctrl = MV310_CEC_RX_CLEAR;

	mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_ALL, 0);
	mv310_cec_flush(hdmi);
	if (!hdmi->cec_enabled)
		ctrl |= MV310_CEC_NACK_HDR | MV310_CEC_PASSTHRU;

	/* Keep the hardware calibration and broadcast ACK polarity defaults. */
	mv310_update(hdmi->core, MV310_CEC_CTRL,
		     MV310_CEC_RX_CLEAR | MV310_CEC_PASSTHRU | MV310_CEC_SEND |
		     MV310_CEC_NACK_HDR | MV310_CEC_SNOOP | MV310_CEC_RETRIES |
		     MV310_CEC_RETRY_LIMIT, ctrl);
	mv310_update(hdmi->core, MV310_CEC_CAPTURE, GENMASK(15, 0), hdmi->capture);
	writel(MV310_CEC_INTR_ALL, hdmi->core + MV310_AON_INTR);
	if (hdmi->cec_enabled)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_RX,
			     MV310_CEC_INTR_RX);
}

static int mv310_cec_enable(struct cec_adapter *adap, bool enable)
{
	struct mv310_hdmi *hdmi = cec_get_drvdata(adap);

	guard(mutex)(&hdmi->lock);
	if (enable && hdmi->removing)
		return -ENODEV;
	hdmi->cec_enabled = enable;
	hdmi->capture = 0;
	hdmi->transmitting = false;
	cancel_delayed_work(&hdmi->cec_timeout);
	if (!enable && !hdmi->suspending && hdmi->cec_wake_configured) {
		hdmi->wake_capture = 0;
		hdmi->cec_wake_configured = false;
		hdmi->cec_wake_synced = true;
		if (hdmi->gk6323)
			gk6323_pmoc_set_cec_addr_mask(0);
	}
	if (hdmi->powered)
		mv310_cec_configure(hdmi);
	return 0;
}

static int mv310_cec_log_addr(struct cec_adapter *adap, u8 addr)
{
	struct mv310_hdmi *hdmi = cec_get_drvdata(adap);

	guard(mutex)(&hdmi->lock);
	if (hdmi->removing) {
		hdmi->capture = 0;
		hdmi->wake_capture = 0;
		if (hdmi->cec_wake_configured) {
			hdmi->cec_wake_configured = false;
			hdmi->cec_wake_synced = true;
			if (hdmi->gk6323)
				gk6323_pmoc_set_cec_addr_mask(0);
		}
		return addr == CEC_LOG_ADDR_INVALID ? 0 : -ENODEV;
	}
	if (addr == CEC_LOG_ADDR_INVALID) {
		bool hpd_preserve = hdmi->cec_enabled &&
				    (hdmi->suspending ||
				     adap->phys_addr == CEC_PHYS_ADDR_INVALID) &&
				    adap->log_addrs.num_log_addrs > 0 &&
				    adap->log_addrs.log_addr_type[0] !=
				    CEC_LOG_ADDR_TYPE_UNREGISTERED &&
				    adap->log_addrs.log_addr[0] !=
				    CEC_LOG_ADDR_UNREGISTERED;
		bool unreg_invalidation =
			!hdmi->cec_wake_configured && hdmi->cec_wake_synced &&
			(hdmi->suspending ||
			 (adap->phys_addr == CEC_PHYS_ADDR_INVALID &&
			  (adap->is_configured || adap->is_configuring)));

		hdmi->capture = 0;
		/*
		 * Preserve the last negotiated standby LA mask across HPD drops,
		 * suspend/shutdown quiescing, and mid-poll async unconfigure
		 * unwinds (TVs often drop HPD in standby while keeping CEC AON
		 * active). Also preserve any explicit sysfs cec_wake=1 override
		 * across HPD-drop/suspend/shutdown invalidations once zero-mask
		 * suppression has already been synced. Otherwise suppress
		 * default LA 4 fallback if userspace explicitly cleared a
		 * claimed LA, selected/fell back to UNREGISTERED, or failed to
		 * claim any LA while connected, while leaving board
		 * goke,cec-wake-default untouched when userspace never
		 * requested any logical address.
		 */
		if (!hpd_preserve && !unreg_invalidation) {
			hdmi->wake_capture = 0;
			if (hdmi->cec_wake_configured ||
			    adap->log_addrs.num_log_addrs > 0) {
				hdmi->cec_wake_configured = false;
				hdmi->cec_wake_synced = true;
				if (hdmi->gk6323)
					gk6323_pmoc_set_cec_addr_mask(0);
			}
		}
	} else if (addr < CEC_LOG_ADDR_UNREGISTERED) {
		hdmi->capture |= BIT(addr);
		hdmi->wake_capture = hdmi->capture;
		hdmi->cec_wake_configured = true;
		hdmi->cec_wake_synced = true;
		if (hdmi->gk6323)
			gk6323_pmoc_set_cec_addr_mask(hdmi->wake_capture);
	}

	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_CEC_CAPTURE, GENMASK(15, 0),
			     hdmi->capture);
	return 0;
}

/* Snapshot the current route before quiesce invalidates the adapter. */
void mv310_cec_prepare_suspend(struct mv310_hdmi *hdmi)
{
	struct cec_adapter *adap = hdmi->cec;
	u16 addr = 0;

	if (!hdmi->gk6323)
		return;

	guard(mutex)(&adap->lock);
	if (adap->is_configured && adap->phys_addr != CEC_PHYS_ADDR_INVALID &&
	    adap->log_addrs.log_addr_type[0] == CEC_LOG_ADDR_TYPE_PLAYBACK)
		addr = adap->phys_addr;
	gk6323_pmoc_set_cec_phys_addr(addr);
}

void mv310_cec_reconcile_wake(struct mv310_hdmi *hdmi)
{
	struct cec_adapter *adap = hdmi->cec;

	if (!adap || !hdmi->gk6323)
		return;

	mutex_lock(&adap->lock);
	mutex_lock(&hdmi->lock);
	if (adap->log_addrs.num_log_addrs &&
	    adap->log_addrs.log_addr_type[0] ==
	    CEC_LOG_ADDR_TYPE_UNREGISTERED) {
		if (hdmi->cec_wake_configured || !hdmi->cec_wake_synced) {
			hdmi->wake_capture = 0;
			hdmi->cec_wake_configured = false;
			hdmi->cec_wake_synced = true;
			gk6323_pmoc_set_cec_addr_mask(0);
		}
	} else if (hdmi->cec_wake_configured &&
		   !adap->log_addrs.num_log_addrs) {
		hdmi->wake_capture = 0;
		hdmi->cec_wake_configured = false;
		hdmi->cec_wake_synced = true;
		gk6323_pmoc_set_cec_addr_mask(0);
	} else if (adap->is_configured) {
		u16 mask = adap->log_addrs.log_addr_mask & 0x7fffU;

		if (!hdmi->cec_wake_synced ||
		    hdmi->wake_capture != mask ||
		    hdmi->cec_wake_configured != (mask != 0)) {
			hdmi->wake_capture = mask;
			hdmi->cec_wake_configured = mask != 0;
			hdmi->cec_wake_synced = true;
			gk6323_pmoc_set_cec_addr_mask(mask);
		}
	}
	mutex_unlock(&hdmi->lock);
	mutex_unlock(&adap->lock);
}

static int mv310_cec_transmit(struct cec_adapter *adap, u8 attempts,
			      u32 signal_free_time, struct cec_msg *msg)
{
	struct mv310_hdmi *hdmi = cec_get_drvdata(adap);
	unsigned int delay = CEC_FREE_TIME_TO_USEC(signal_free_time);
	u8 payload[CEC_MAX_MSG_SIZE] = {};
	unsigned int i;

	if (!msg->len || msg->len > CEC_MAX_MSG_SIZE)
		return -EINVAL;

	/* One hardware attempt per call. The core schedules any retries. */
	usleep_range(delay, delay + 500);
	guard(mutex)(&hdmi->lock);
	if (!hdmi->powered || !hdmi->cec_enabled || hdmi->removing ||
	    hdmi->suspending)
		return -EHOSTDOWN;
	if (hdmi->transmitting)
		return -EBUSY;

	writel(MV310_CEC_INTR_TX, hdmi->core + MV310_AON_INTR);
	mv310_update(hdmi->core, MV310_CEC_INITIATOR, GENMASK(3, 0),
		     cec_msg_initiator(msg));
	mv310_update(hdmi->core, MV310_CEC_DEST, GENMASK(4, 0),
		     cec_msg_destination(msg));
	mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_TX,
		     MV310_CEC_INTR_TX);
	if (msg->len == 1) {
		mv310_update(hdmi->core, MV310_CEC_DEST, MV310_CEC_POLL,
			     MV310_CEC_POLL);
		usleep_range(100, 150);
		mv310_update(hdmi->core, MV310_CEC_DEST, MV310_CEC_POLL, 0);
	} else {
		/* The opcode starts the first LE word, the count excludes it. */
		memcpy(payload, msg->msg + 1, msg->len - 1);
		for (i = 0; i < msg->len - 1; i += 4)
			writel(get_unaligned_le32(payload + i),
			       hdmi->core + MV310_CEC_TX_DATA + i);
		mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_TX_COUNT,
			     FIELD_PREP(MV310_CEC_TX_COUNT, msg->len - 2));
		mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_SEND,
			     MV310_CEC_SEND);
		usleep_range(10, 20);
		mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_SEND, 0);
	}
	hdmi->transmitting = true;
	hdmi->deadline = jiffies + HZ;
	mod_delayed_work(system_wq, &hdmi->cec_timeout, HZ);
	return 0;
}

static void mv310_cec_free(struct cec_adapter *adap)
{
	struct mv310_hdmi *hdmi = cec_get_drvdata(adap);

	drm_bridge_put(&hdmi->bridge);
}

static const struct cec_adap_ops mv310_cec_ops = {
	.adap_enable = mv310_cec_enable,
	.adap_free = mv310_cec_free,
	.adap_log_addr = mv310_cec_log_addr,
	.adap_transmit = mv310_cec_transmit,
};

u8 mv310_cec_tx_result(struct mv310_hdmi *hdmi, u32 pending)
{
	hdmi->transmitting = false;
	cancel_delayed_work(&hdmi->cec_timeout);
	mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_TX, 0);
	if (pending & MV310_CEC_INTR_DONE)
		return CEC_TX_STATUS_OK;

	mv310_cec_flush(hdmi);
	return pending & MV310_CEC_INTR_NACK ? CEC_TX_STATUS_NACK : CEC_TX_STATUS_ERROR;
}

/* Recover a lost interrupt without polling when the bus is idle. */
static void mv310_cec_timeout(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(to_delayed_work(work),
					       struct mv310_hdmi, cec_timeout);
	u32 pending;
	u8 result;

	mutex_lock(&hdmi->lock);
	if (!hdmi->transmitting || time_before(jiffies, hdmi->deadline)) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	pending = readl(hdmi->core + MV310_AON_INTR) & MV310_CEC_INTR_TX;
	writel(pending, hdmi->core + MV310_AON_INTR);
	result = mv310_cec_tx_result(hdmi, pending);
	mutex_unlock(&hdmi->lock);
	cec_transmit_attempt_done(hdmi->cec, result);
}

unsigned int mv310_cec_receive(struct mv310_hdmi *hdmi, struct cec_msg *msgs)
{
	unsigned int count = 0, n, i;
	u8 payload[CEC_MAX_MSG_SIZE];
	u32 status, len;

	for (n = 0; n < MV310_CEC_FIFO_DEPTH; n++) {
		struct cec_msg *msg = &msgs[count];

		status = readl(hdmi->core + MV310_CEC_RX_STATUS);
		if (n && !(status & MV310_CEC_RX_PENDING))
			return count;
		if (n)
			writel(MV310_CEC_INTR_RX, hdmi->core + MV310_AON_INTR);

		len = FIELD_GET(MV310_CEC_RX_COUNT, status) + 2;
		if (!(status & MV310_CEC_RX_ERROR) && len <= CEC_MAX_MSG_SIZE) {
			msg->len = len;
			msg->msg[0] = FIELD_GET(MV310_CEC_RX_HEADER, status);
			for (i = 0; i < len - 1; i += 4)
				put_unaligned_le32(readl(hdmi->core + MV310_CEC_RX_DATA + i),
						   payload + i);
			memcpy(msg->msg + 1, payload, len - 1);
			count++;
		}
		mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_RX_POP, MV310_CEC_RX_POP);
	}

	if (readl(hdmi->core + MV310_CEC_RX_STATUS) & MV310_CEC_RX_PENDING)
		mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_RX_CLEAR, MV310_CEC_RX_CLEAR);
	return count;
}

static void mv310_cec_release(void *data)
{
	struct mv310_hdmi *hdmi = data;
	struct cec_adapter *adap;
	bool abort, wait_cfg = false;

	mv310_hpd_disable(&hdmi->bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->removing, true);
	hdmi->cec_enabled = false;
	hdmi->capture = 0;
	hdmi->wake_capture = 0;
	abort = hdmi->transmitting;
	hdmi->transmitting = false;
	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_ALL, 0);
	if (hdmi->cec_wake_configured) {
		hdmi->cec_wake_configured = false;
		hdmi->cec_wake_synced = true;
		if (hdmi->gk6323)
			gk6323_pmoc_set_cec_addr_mask(0);
	}
	mutex_unlock(&hdmi->lock);

	synchronize_irq(hdmi->cec_irq);
	if (hdmi->irq >= 0)
		synchronize_irq(hdmi->irq);
	cancel_delayed_work_sync(&hdmi->cec_timeout);

	mutex_lock(&hdmi->cec_pa_lock);
	adap = hdmi->cec;
	hdmi->cec = NULL;
	if (adap) {
		cec_phys_addr_invalidate(adap);
		mutex_lock(&adap->lock);
		wait_cfg = adap->is_configuring;
		mutex_unlock(&adap->lock);
	}
	mutex_unlock(&hdmi->cec_pa_lock);

	if (abort && adap)
		cec_transmit_attempt_done(adap, CEC_TX_STATUS_ERROR);
	if (wait_cfg && adap)
		wait_for_completion(&adap->config_completion);
	cec_unregister_adapter(adap);
}

int mv310_cec_register(struct platform_device *pdev, struct mv310_hdmi *hdmi)
{
	struct device *dev = hdmi->dev;
	struct cec_adapter *adap;
	int ret;

	hdmi->cec_irq = platform_get_irq_byname_optional(pdev, "cec");
	if (hdmi->cec_irq == -ENXIO)
		return 0;
	if (hdmi->cec_irq < 0)
		return hdmi->cec_irq;

	INIT_DELAYED_WORK(&hdmi->cec_timeout, mv310_cec_timeout);
	ret = devm_request_threaded_irq(dev, hdmi->cec_irq, NULL, mv310_irq,
					IRQF_ONESHOT, "histb-hdmi-cec", hdmi);
	if (ret)
		return ret;

	/* CEC_CAP_DEFAULTS includes RC. Standby wakeup does not need HPD. */
	adap = cec_allocate_adapter(&mv310_cec_ops, hdmi, dev_name(dev),
				    CEC_CAP_DEFAULTS | CEC_CAP_CONNECTOR_INFO,
				    CEC_MAX_LOG_ADDRS);
	if (IS_ERR(adap))
		return PTR_ERR(adap);
	drm_bridge_get(&hdmi->bridge);

	mutex_lock(&hdmi->lock);
	hdmi->cec = adap;
	mv310_cec_configure(hdmi);
	mutex_unlock(&hdmi->lock);
	ret = cec_register_adapter(adap, dev);
	if (ret) {
		mutex_lock(&hdmi->lock);
		hdmi->cec = NULL;
		mutex_unlock(&hdmi->lock);
		cec_delete_adapter(adap);
		return ret;
	}

	return devm_add_action_or_reset(dev, mv310_cec_release, hdmi);
}
