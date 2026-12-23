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
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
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
#include <linux/workqueue.h>

#include <media/cec.h>
#include "histb-hdmi-audio.h"
#include <linux/firmware.h>
#include <drm/bridge/histb-hdmi.h>
#include <drm/display/drm_hdcp.h>
#include <drm/display/drm_hdcp_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_lock.h>
#include "histb-hdmi-hdcp.h"
#include "histb-hdmi-hdr.h"

#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/display/drm_scdc.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>

#define MV310_PWD_RESET		0x0010
#define MV310_PWD_DATA_RESETS	(BIT(3) | GENMASK(8, 6))
#define MV310_SCDC_CTRL		0x0014
#define MV310_DDC_RDATA		0x0038
#define MV310_DDC_WDATA		0x003c
#define MV310_DDC_COUNT		0x0040
#define MV310_DDC_SLAVE		0x0044
#define MV310_DDC_STATE		0x0048
#define MV310_DDC_CMD		0x004c
#define MV310_DDC_REQUEST	0x0068
#define MV310_DDC_ACK		0x006c
#define MV310_PWD_INTR_MASK	0x0108
#define MV310_TIMING_GEN		0x0800
#define MV310_VIDEO_BLANK	0x0830
#define MV310_TPG_CTRL		0x0840
#define MV310_TPG_PAT		0x0850
#define MV310_DITHER		0x08ec
#define MV310_CSC		0x0934
#define MV310_DOWNSAMPLE		0x0980
#define MV310_DATA_ALIGN		0x098c
#define MV310_VIDEO_DMUX		0x09a8
#define MV310_AUDIO_CTRL		0x1000
#define GK6323_HDCP_AMUTE_CTRL	0x200c
#define GK6323_HDCP_AMUTE_MASK	(GENMASK(5, 4) | GENMASK(2, 1))
#define MV310_AUDIO_I2S		0x1004
#define MV310_AUDIO_CHST0	0x100c
#define MV310_AUDIO_CHST1	0x1010
#define MV310_AUDIO_FIFO		0x1018
#define MV310_AUDIO_ACR		0x1040
#define MV310_AUDIO_N		0x1048
#define GK6323_AUDIO_CTS_HW	0x1050
#define GK6323_AUDIO_CTS_MASK	GENMASK(19, 0)
#define MV310_AUDIO_HEADER	0x183c
#define MV310_PACK_FIFO		0x1800
#define MV310_PACK_FIFO_ST	0x1804
#define MV310_AVI_HEADER		0x1818
#define MV310_SPD_HEADER		0x1860
#define GK6323_DRM_HEADER	0x18a8
#define MV310_VENDOR_HEADER	0x1980
#define MV310_AVI_CFG		0x19a4
#define MV310_SPD_CFG		0x19a8
#define MV310_AUDIO_CFG		0x19ac
#define GK6323_DRM_CFG		0x19b4
#define MV310_CP_CFG		0x19b8
#define MV310_VENDOR_CFG		0x19d0
#define MV310_AVMIXER		0x1a08
#define MV310_AVMUTE		0x1a0c
#define MV310_AVMUTE_SET	BIT(0)
#define MV310_AVMUTE_CLR	BIT(1)
#define MV310_CP_EN		(BIT(0) | BIT(1))

/* GK6323 HDCP 2.2 internal 8051 MCU registers and shared memory map. */
#define GK6323_HDCP22_FW	"goke/gk6323-hdcp22-mcu-8051.bin"
#define GK6323_HDCP22_SRM_FW	"display_hdcp_srm.bin"
#define GK6323_HDCP22_FW_SIZE	17668U
#define GK6323_HDCP22_FW_WORDS	(GK6323_HDCP22_FW_SIZE / sizeof(u32))
#define GK6323_RST_HDCP2X	BIT(9)
#define GK6323_RST_MCU		BIT(10)
#define GK6323_HDCP_FUN_SEL	0x2014
#define GK6323_HDCP2X_ENC_EN	0x20a0
#define GK6323_HDCP2X_ENC_STATE	0x20b4
#define GK6323_DRAM_RPT_ID_LIST	0x2a04
#define GK6323_DRAM_SINK_RXID	0x2c80
#define GK6323_MCU_HW_VER(n)	(0x000 + (n) * 4)
#define GK6323_MCU_SW_VER(n)	(0x010 + (n) * 4)
#define GK6323_MCU_AUTH_CTRL	0x054
#define GK6323_MCU_AUTH_START	BIT(0)
#define GK6323_MCU_AUTH_STOP	BIT(1)
#define GK6323_MCU_INTR0	0x0a4
#define GK6323_MCU_INTR1	0x0a8
#define GK6323_MCU_INTR2	0x0ac
#define GK6323_MCU_INTR3	0x0b0
#define GK6323_MCU_INTR_RXID	BIT(0)
#define GK6323_MCU_INTR_RPT	BIT(1)
#define GK6323_MCU_INTR_FAIL	BIT(3)
#define GK6323_MCU_INTR_DONE	BIT(4)
#define GK6323_MCU_CERT_RPT	0x114
#define GK6323_MCU_RPT_FLAGS	0x11c
#define GK6323_RPT_HDCP1X_DEV	BIT(0)
#define GK6323_RPT_HDCP20_RPT	BIT(1)
#define GK6323_RPT_CAS_EXC	BIT(2)
#define GK6323_RPT_DEV_EXC	BIT(3)
#define GK6323_MCU_RPT_TOPO	0x120
#define GK6323_RPT_DEV_CNT	GENMASK(4, 0)
#define GK6323_RPT_DEP_CNT	GENMASK(7, 5)
#define GK6323_MCU_RPT_K0	0x130
#define GK6323_MCU_RPT_K1	0x134
#define GK6323_MCU_RPT_M0	0x138
#define GK6323_MCU_RPT_M1	0x13c
#define GK6323_MCU_RPT_M2	0x140
#define GK6323_MCU_RPT_STRM_ID	0x144
#define GK6323_MCU_RPT_TYPE	0x148
#define GK6323_HDCP22_MAX_DEPTH	4U
#define GK6323_HDCP_BOOT_MS	50U
#define GK6323_HDCP_TIMEOUT_MS	5000U
#define MV310_ENCODER		0x1a60
#define MV310_HPD_CFG		0x4020
#define MV310_HPD_FILTER		0x4024
#define MV310_AON_STATE		0x4028
#define MV310_AON_MASK		0x4030
#define MV310_AON_INTR		0x4034
#define MV310_DDC_CTRL		0x4040
#define MV310_DDC_MAN_EN	BIT(1)
#define MV310_DDC_AON_STATE	0x4054
#define MV310_DDC_MANUAL		0x405c
#define MV310_DDC_SCL_ST	BIT(0)
#define MV310_DDC_SDA_ST	BIT(1)
#define MV310_DDC_SCL_OEN	BIT(2)
#define MV310_DDC_SDA_OEN	BIT(3)

#define MV310_CEC_INTR_NACK	BIT(6)
#define MV310_CEC_INTR_DONE	BIT(11)
#define MV310_CEC_INTR_RX	BIT(12)
#define MV310_CEC_INTR_TX	(MV310_CEC_INTR_DONE | MV310_CEC_INTR_NACK)
#define MV310_CEC_INTR_ALL	GENMASK(13, 4)

#define MV310_CEC_CTRL		0x4808
#define MV310_CEC_SNOOP		BIT(8)
#define MV310_CEC_NACK_HDR	BIT(9)
#define MV310_CEC_RETRIES	GENMASK(13, 11)
#define MV310_CEC_FLUSH_TX	BIT(14)
#define MV310_CEC_PASSTHRU	BIT(18)
#define MV310_CEC_SEND		BIT(19)
#define MV310_CEC_TX_COUNT	GENMASK(25, 22)
#define MV310_CEC_RETRY_LIMIT	GENMASK(28, 26)
#define MV310_CEC_RX_POP	BIT(29)
#define MV310_CEC_RX_CLEAR	BIT(30)

#define MV310_CEC_RX_STATUS	0x480c
#define MV310_CEC_RX_COUNT	GENMASK(3, 0)
#define MV310_CEC_RX_PENDING	GENMASK(5, 4)
#define MV310_CEC_RX_ERROR	BIT(7)
#define MV310_CEC_RX_HEADER	GENMASK(15, 8)
#define MV310_CEC_INITIATOR	0x481c
#define MV310_CEC_DEST		0x4820
#define MV310_CEC_POLL		BIT(4)
#define MV310_CEC_CAPTURE	0x4824
#define MV310_CEC_TX_DATA	0x4828
#define MV310_CEC_RX_DATA	0x4838
#define MV310_CEC_FIFO_DEPTH	3

#define MV310_DDC_ERRORS		GENMASK(1, 0)
#define MV310_DDC_BUSY		BIT(2)
#define MV310_HPD		BIT(0)
#define MV310_DDC_TIMEOUT_US	100000
#define MV310_MAX_TMDS		594000000ULL

#define MV310_PHY_INSSC		0x00
#define MV310_PHY_RESET		0x10
#define MV310_PHY_CLK_HIGH	0x50
#define MV310_PHY_CLK_LOW	0x54
#define MV310_PHY_STATUS		0x98
#define MV310_PHY_POWER		0x64
#define MV310_PHY_MAIN		0x68
#define MV310_PHY_PRE		0x6c
#define MV310_PHY_CAP		0x74
#define MV310_PHY_TERM		0x78
#define MV310_PHY_TEST		0x80
#define MV310_PHY_PLL		0x8c
#define MV310_PHY_PLL_TEST	0x90
#define MV310_PHY_FBSSC		0xb0
#define MV310_PHY_FBSTEP		0xb8
#define MV310_PHY_OUTPUT_PD	GENMASK(3, 0)
#define MV310_PHY_DE_PD		GENMASK(8, 5)
#define MV310_PHY_SUPPLY_PD	(GENMASK(10, 9) | BIT(19) | BIT(20))
#define GK6323_PHY_RX_SENSE	BIT(31)

#define MV310_SYS_MUX		0x44
#define MV310_SYS_MUX_MASK	GENMASK(24, 21)
#define GK6323_SYS_MUX_MASK	GENMASK(23, 20)
#define MV310_SYS_CTRL		0x48
#define MV310_SYS_GATES		(BIT(19) | BIT(21) | BIT(22))
#define MV310_SYS_RESETS		(BIT(20) | BIT(23) | BIT(24))
#define GK6323_SYS_HDMI_TRIM	0x5c
#define GK6323_SYS_HDMI_TRIM_MASK GENMASK(11, 8)
#define MV310_TMDS		5
#define MV310_PIXEL		6
#define MV310_PERI_AUDIO_MUX	0x8b0
#define MV310_PERI_AUDIO_MASK	GENMASK(4, 0)

static const char * const mv310_clock_names[] = {
	"ssc", "ssc-bypass", "osc", "os", "as", "tmds", "pixel",
};
static const char * const mv310_reset_names[] = {
	"bus", "core", "ssc", "phy", "tmds",
};

struct mv310_hdmi {
	struct device *dev;
	void __iomem *core;
	void __iomem *phy;
	struct regmap *sysctrl;
	struct regmap *perictrl;
	struct clk_bulk_data clocks[ARRAY_SIZE(mv310_clock_names)];
	struct reset_control_bulk_data resets[ARRAY_SIZE(mv310_reset_names)];
	struct drm_bridge bridge;
	/* Serializes DDC with suspend/remove and transmitter reinitialization. */
	struct mutex lock;
	struct histb_hdmi_audio audio;
	struct delayed_work hpd_work;
	struct delayed_work cec_timeout;
	struct cec_adapter *cec;
	unsigned long deadline;
	u16 capture;
	int cec_irq;
	bool cec_enabled;
	bool transmitting;
	bool removing;
	u32 mux_mask;
	u32 saved_mux;
	u32 saved_sysctrl;
	u32 saved_audio_mux;
	u32 io_trim;
	u32 tmds_khz;
	int irq;
	int last_status;
	bool gk6323;
	bool has_io_trim;
	bool scdc_active;
	bool powered;
	bool pixel_enabled;
	bool mode_ready;
	bool hpd_enabled;
	void __iomem *pram;
	void __iomem *dram;
	void __iomem *mcu;
	struct drm_connector *hdcp_connector;
	struct delayed_work hdcp_work;
	unsigned long hdcp_deadline;
	u32 hdcp_seq_m;
	u8 hdcp_type;
	u8 hdcp_sink_rxid[HDCP_2_2_RECEIVER_ID_LEN];
	u8 hdcp_rpt_ids[HDCP_2_2_RECEIVER_IDS_MAX_LEN];
	u8 *hdcp_srm;
	size_t hdcp_srm_len;
	bool hdcp_srm_checked;
	bool hdcp_fw_loaded;
	bool hdcp_available;
	bool hdcp_requested;
	bool hdcp_running;
	bool hdcp_rxid_ok;
	bool hdcp_rpt_ok;
	bool hdcp_auth;
	bool hdcp_enc;
};

static struct mv310_hdmi *to_mv310(struct drm_bridge *bridge)
{
	return container_of(bridge, struct mv310_hdmi, bridge);
}

static void mv310_update(void __iomem *base, u32 reg, u32 mask, u32 value)
{
	writel((readl(base + reg) & ~mask) | (value & mask), base + reg);
}

/* The AON interrupt mask is shared with HPD. Keep all updates under lock. */
static void mv310_cec_flush(struct mv310_hdmi *hdmi)
{
	mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_FLUSH_TX,
		     MV310_CEC_FLUSH_TX);
	usleep_range(10, 20);
	mv310_update(hdmi->core, MV310_CEC_CTRL, MV310_CEC_FLUSH_TX, 0);
}

static void mv310_cec_configure(struct mv310_hdmi *hdmi)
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
	if (hdmi->powered)
		mv310_cec_configure(hdmi);
	return 0;
}

static int mv310_cec_log_addr(struct cec_adapter *adap, u8 addr)
{
	struct mv310_hdmi *hdmi = cec_get_drvdata(adap);

	guard(mutex)(&hdmi->lock);
	if (addr == CEC_LOG_ADDR_INVALID)
		hdmi->capture = 0;
	else if (addr < CEC_LOG_ADDR_UNREGISTERED)
		hdmi->capture |= BIT(addr);

	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_CEC_CAPTURE, GENMASK(15, 0),
			     hdmi->capture);
	return 0;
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
	if (!hdmi->powered || !hdmi->cec_enabled || hdmi->removing)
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

static const struct cec_adap_ops mv310_cec_ops = {
	.adap_enable = mv310_cec_enable,
	.adap_log_addr = mv310_cec_log_addr,
	.adap_transmit = mv310_cec_transmit,
};

static u8 mv310_cec_tx_result(struct mv310_hdmi *hdmi, u32 pending)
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

static unsigned int mv310_cec_receive(struct mv310_hdmi *hdmi, struct cec_msg *msgs)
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

static bool mv310_connected(struct mv310_hdmi *hdmi)
{
	return readl(hdmi->core + MV310_AON_STATE) & MV310_HPD;
}

static void mv310_audio_stop(void *data)
{
	struct mv310_hdmi *hdmi = data;

	if (!hdmi->powered)
		return;
	writel(BIT(1), hdmi->core + MV310_AUDIO_CTRL);
	writel(0, hdmi->core + MV310_AUDIO_CFG);
}

static void mv310_phy_off(struct mv310_hdmi *hdmi)
{
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD | MV310_PHY_SUPPLY_PD,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD | MV310_PHY_SUPPLY_PD);
	histb_audio_disable(&hdmi->audio);
	hdmi->mode_ready = false;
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
	hdmi->hdcp_fw_loaded = false;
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

static enum drm_connector_status mv310_detect(struct drm_bridge *bridge,
					      struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	enum drm_connector_status status;

	mutex_lock(&hdmi->lock);
	status = !hdmi->powered ? connector_status_unknown :
		 mv310_connected(hdmi) ? connector_status_connected :
		 connector_status_disconnected;
	mutex_unlock(&hdmi->lock);

	if (hdmi->cec && connector) {
		struct cec_connector_info info;

		cec_fill_conn_info_from_drm(&info, connector);
		cec_s_conn_info(hdmi->cec, &info);
	}
	return status;
}

static void mv310_hpd_work(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct mv310_hdmi, hpd_work);
	enum drm_connector_status status;

	if (!READ_ONCE(hdmi->hpd_enabled) || !READ_ONCE(hdmi->powered))
		return;
	status = mv310_detect(&hdmi->bridge, NULL);
	if (status != connector_status_connected) {
		mutex_lock(&hdmi->lock);
		histb_audio_disable(&hdmi->audio);
		mutex_unlock(&hdmi->lock);
		if (status == connector_status_disconnected && hdmi->cec)
			cec_phys_addr_invalidate(hdmi->cec);
	}
	if (status != hdmi->last_status) {
		hdmi->last_status = status;
		drm_bridge_hpd_notify(&hdmi->bridge, status);
	}
	if (hdmi->irq < 0 && READ_ONCE(hdmi->hpd_enabled) &&
	    READ_ONCE(hdmi->powered))
		schedule_delayed_work(&hdmi->hpd_work, msecs_to_jiffies(100));
}

static irqreturn_t mv310_irq(int irq, void *data)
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
	if ((pending & MV310_HPD) && hdmi->hpd_enabled)
		schedule_delayed_work(&hdmi->hpd_work, 0);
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
	WRITE_ONCE(hdmi->hpd_enabled, true);
	hdmi->last_status = -1;
	if (hdmi->powered) {
		writel(MV310_HPD, hdmi->core + MV310_AON_INTR);
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD,
			     hdmi->irq >= 0 ? MV310_HPD : 0);
		schedule_delayed_work(&hdmi->hpd_work, 0);
	}
	mutex_unlock(&hdmi->lock);
}

static void mv310_hpd_disable(struct drm_bridge *bridge)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mutex_lock(&hdmi->lock);
	WRITE_ONCE(hdmi->hpd_enabled, false);
	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_HPD, 0);
	mutex_unlock(&hdmi->lock);
	if (hdmi->irq >= 0)
		synchronize_irq(hdmi->irq);
	/* DRM holds bridge->hpd_mutex here; a notifier may be waiting on it. */
	cancel_delayed_work(&hdmi->hpd_work);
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

/* Clock out up to 30 SCL pulses + STOP if a sink holds DDC SDA low. */
static int mv310_ddc_recover(struct mv310_hdmi *hdmi)
{
	u32 idle = MV310_DDC_SCL_ST | MV310_DDC_SDA_ST;
	unsigned int i;

	if ((readl(hdmi->core + MV310_DDC_MANUAL) & idle) == idle)
		return 0;

	mv310_update(hdmi->core, MV310_DDC_CTRL, MV310_DDC_MAN_EN,
		     MV310_DDC_MAN_EN);
	for (i = 0; i < 30; i++) {
		if (readl(hdmi->core + MV310_DDC_MANUAL) & MV310_DDC_SDA_ST)
			break;
		mv310_update(hdmi->core, MV310_DDC_MANUAL,
			     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN,
			     MV310_DDC_SDA_OEN);
		udelay(5);
		mv310_update(hdmi->core, MV310_DDC_MANUAL,
			     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN,
			     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN);
		udelay(5);
	}
	/* Issue an I2C STOP condition (SDA low->high while SCL is high). */
	mv310_update(hdmi->core, MV310_DDC_MANUAL,
		     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN, 0);
	udelay(5);
	mv310_update(hdmi->core, MV310_DDC_MANUAL,
		     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN, MV310_DDC_SCL_OEN);
	udelay(5);
	mv310_update(hdmi->core, MV310_DDC_MANUAL,
		     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN,
		     MV310_DDC_SCL_OEN | MV310_DDC_SDA_OEN);
	udelay(5);
	mv310_update(hdmi->core, MV310_DDC_CTRL, MV310_DDC_MAN_EN, 0);

	return (readl(hdmi->core + MV310_DDC_MANUAL) & idle) == idle ? 0 : -ETIMEDOUT;
}

/* Called under lock; EDID reads and SCDC byte transfers share arbitration. */
static int mv310_ddc_transfer(struct mv310_hdmi *hdmi, u8 slave, u8 offset,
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
		if ((readl(hdmi->core + MV310_DDC_MANUAL) & 3) != 3)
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

static int mv310_scdc_configure(struct mv310_hdmi *hdmi,
			       const struct drm_display_info *info,
			       unsigned long rate)
{
	u8 version, config, readback, zero = 0;
	unsigned int tries;
	int ret;

	hdmi->scdc_active = false;
	if (!info->hdmi.scdc.supported)
		return rate > 340000000 ? -EINVAL : 0;
	config = rate > 340000000 ?
		 SCDC_SCRAMBLING_ENABLE | SCDC_TMDS_BIT_CLOCK_RATIO_BY_40 : 0;
	for (tries = 0; tries < 3; tries++) {
		if (tries)
			usleep_range(20000, 22000);
		ret = mv310_ddc_transfer(hdmi, 0x54, SCDC_SINK_VERSION, 0,
					 &version, 1, false);
		if (ret == -ENODEV)
			break;
		if (ret)
			continue;
		if (!version) {
			ret = -EIO;
			continue;
		}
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
		if (tries == 2 && hdmi->gk6323 && rate > 340000000) {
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
	if (ret)
		return ret;
	hdmi->scdc_active = rate > 340000000;
	return 0;
}

static const struct drm_edid *mv310_edid_read(struct drm_bridge *bridge,
					   struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	const struct drm_edid *edid = NULL;

	mutex_lock(&hdmi->lock);
	if (hdmi->powered && mv310_connected(hdmi))
		edid = drm_edid_read_custom(connector, mv310_read_edid_block, hdmi);
	mutex_unlock(&hdmi->lock);

	if (hdmi->cec && edid) {
		cec_s_phys_addr_from_edid(hdmi->cec, drm_edid_raw(edid));
		/* A concurrent hot unplug may have raced the EDID read. */
		if (mv310_detect(bridge, NULL) == connector_status_disconnected)
			cec_phys_addr_invalidate(hdmi->cec);
	}
	return edid;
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

static void gk6323_hdcp_clear_intr(struct mv310_hdmi *hdmi)
{
	/* MCU_INTR0..3 are write-1-to-clear (stock hdcp22_intr_info_clear). */
	writel(0xff, hdmi->mcu + GK6323_MCU_INTR0);
	writel(0xff, hdmi->mcu + GK6323_MCU_INTR1);
	writel(0xff, hdmi->mcu + GK6323_MCU_INTR2);
	writel(0xff, hdmi->mcu + GK6323_MCU_INTR3);
}

static void gk6323_hdcp_clear_intr0_bit(struct mv310_hdmi *hdmi, u32 bit)
{
	writel(bit, hdmi->mcu + GK6323_MCU_INTR0);
}

static void gk6323_hdcp_audio_mute_update_locked(struct mv310_hdmi *hdmi)
{
	bool mute;

	if (!hdmi->gk6323 || !hdmi->powered)
		return;
	mute = hdmi->hdcp_requested && !hdmi->hdcp_enc;
	mv310_update(hdmi->core, GK6323_HDCP_AMUTE_CTRL,
		     GK6323_HDCP_AMUTE_MASK,
		     mute ? GK6323_HDCP_AMUTE_MASK : 0);
}

static void gk6323_hdcp_stop_locked(struct mv310_hdmi *hdmi)
{
	if (!hdmi->hdcp_available)
		return;
	if (hdmi->powered) {
		if (!(readl(hdmi->core + MV310_PWD_RESET) & GK6323_RST_HDCP2X)) {
			writel(GK6323_MCU_AUTH_STOP,
			       hdmi->mcu + GK6323_MCU_AUTH_CTRL);
			gk6323_hdcp_clear_intr(hdmi);
		}
		mv310_update(hdmi->core, GK6323_HDCP2X_ENC_EN, BIT(0), 0);
		mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), 0);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     GK6323_RST_MCU | GK6323_RST_HDCP2X,
			     GK6323_RST_MCU | GK6323_RST_HDCP2X);
	}
	hdmi->hdcp_running = false;
	hdmi->hdcp_rxid_ok = false;
	hdmi->hdcp_rpt_ok = false;
	hdmi->hdcp_auth = false;
	hdmi->hdcp_enc = false;
	gk6323_hdcp_audio_mute_update_locked(hdmi);
}

static void gk6323_hdcp_cache_srm_unlocked(struct mv310_hdmi *hdmi)
{
	const struct firmware *srm = NULL;
	u8 *copy = NULL;
	size_t len = 0;

	if (!firmware_request_nowarn(&srm, GK6323_HDCP22_SRM_FW, hdmi->dev)) {
		copy = devm_kmemdup(hdmi->dev, srm->data, srm->size, GFP_KERNEL);
		if (copy)
			len = srm->size;
		release_firmware(srm);
	}

	mutex_lock(&hdmi->lock);
	if (!hdmi->hdcp_srm_checked) {
		hdmi->hdcp_srm = copy;
		hdmi->hdcp_srm_len = len;
		hdmi->hdcp_srm_checked = true;
		copy = NULL;
	}
	mutex_unlock(&hdmi->lock);
	if (copy)
		devm_kfree(hdmi->dev, copy);
}

static int gk6323_hdcp_check_srm(struct mv310_hdmi *hdmi, const u8 *ids,
				 unsigned int count)
{
	if (!hdmi->hdcp_srm || !hdmi->hdcp_srm_len)
		return 0;
	return histb_hdcp_check_revocation(hdmi->hdcp_srm, hdmi->hdcp_srm_len,
					   ids, count);
}

static int gk6323_hdcp_load_mcu_fw(struct mv310_hdmi *hdmi,
				   const struct firmware *fw, u8 ver[4])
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
	if (!hdmi->hdcp_fw_loaded) {
		if (!fw)
			return -ENOENT;
		writel(GK6323_MCU_AUTH_STOP, hdmi->mcu + GK6323_MCU_AUTH_CTRL);
		mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), 0);
		for (i = 0; i < GK6323_HDCP22_FW_WORDS; i++) {
			u32 val = get_unaligned_le32(fw->data + i * sizeof(u32));

			for (retry = 0; retry < 5; retry++) {
				writel(val, hdmi->pram + i * sizeof(u32));
				if (readl(hdmi->pram + i * sizeof(u32)) == val)
					break;
			}
			if (retry == 5) {
				hdmi->hdcp_fw_loaded = false;
				return -EIO;
			}
		}
		hdmi->hdcp_fw_loaded = true;
	}

	writel(0, hdmi->mcu + GK6323_MCU_HW_VER(0));
	writel(1, hdmi->mcu + GK6323_MCU_HW_VER(1));
	writel(0, hdmi->mcu + GK6323_MCU_HW_VER(2));
	writel(0, hdmi->mcu + GK6323_MCU_HW_VER(3));
	for (i = 0; i < 4; i++)
		writel(0, hdmi->mcu + GK6323_MCU_SW_VER(i));
	writel(GK6323_MCU_AUTH_STOP, hdmi->mcu + GK6323_MCU_AUTH_CTRL);
	gk6323_hdcp_clear_intr(hdmi);
	mv310_update(hdmi->core, GK6323_HDCP_FUN_SEL, BIT(0), BIT(0));
	mv310_update(hdmi->core, MV310_PWD_RESET,
		     GK6323_RST_MCU | GK6323_RST_HDCP2X, 0);

	for (ms = 0; ms < GK6323_HDCP_BOOT_MS; ms++) {
		u32 any = 0;

		for (i = 0; i < 4; i++) {
			ver[i] = readl(hdmi->mcu + GK6323_MCU_SW_VER(i)) & 0xff;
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

	writel(1, hdmi->mcu + GK6323_MCU_RPT_K0);
	writel(0, hdmi->mcu + GK6323_MCU_RPT_K1);
	writel(hdmi->hdcp_seq_m & 0xff, hdmi->mcu + GK6323_MCU_RPT_M0);
	writel((hdmi->hdcp_seq_m >> 8) & 0xff, hdmi->mcu + GK6323_MCU_RPT_M1);
	writel((hdmi->hdcp_seq_m >> 16) & 0xff, hdmi->mcu + GK6323_MCU_RPT_M2);
	writel(0, hdmi->mcu + GK6323_MCU_RPT_STRM_ID);
	writel(content_type, hdmi->mcu + GK6323_MCU_RPT_TYPE);
	hdmi->hdcp_seq_m = (hdmi->hdcp_seq_m + 1) & 0xffffff;
	hdmi->hdcp_type = content_type;

	gk6323_hdcp_clear_intr(hdmi);
	writel(GK6323_MCU_AUTH_START, hdmi->mcu + GK6323_MCU_AUTH_CTRL);
	hdmi->hdcp_running = true;
	hdmi->hdcp_deadline = jiffies + msecs_to_jiffies(GK6323_HDCP_TIMEOUT_MS);
	dev_dbg(hdmi->dev, "HDCP 2.2 MCU v%u.%u.%u.%u started (type %u)\n",
		ver[0], ver[1], ver[2], ver[3], content_type);
	return 0;
}

static int gk6323_hdcp_check_sink(struct mv310_hdmi *hdmi)
{
	unsigned int i;

	for (i = 0; i < HDCP_2_2_RECEIVER_ID_LEN; i++)
		hdmi->hdcp_sink_rxid[i] =
			readl(hdmi->dram + GK6323_DRAM_SINK_RXID + i * 4) & 0xff;
	return gk6323_hdcp_check_srm(hdmi, hdmi->hdcp_sink_rxid, 1);
}

static int gk6323_hdcp_check_repeater(struct mv310_hdmi *hdmi)
{
	u32 flags = readl(hdmi->mcu + GK6323_MCU_RPT_FLAGS);
	u32 topo = readl(hdmi->mcu + GK6323_MCU_RPT_TOPO);
	unsigned int dev_cnt = FIELD_GET(GK6323_RPT_DEV_CNT, topo);
	unsigned int dep_cnt = FIELD_GET(GK6323_RPT_DEP_CNT, topo);
	unsigned int i, b;

	if ((flags & (GK6323_RPT_CAS_EXC | GK6323_RPT_DEV_EXC)) ||
	    dev_cnt > HDCP_2_2_MAX_DEVICE_COUNT ||
	    dep_cnt > GK6323_HDCP22_MAX_DEPTH)
		return -EPERM;
	if (hdmi->hdcp_type == DRM_MODE_HDCP_CONTENT_TYPE1 &&
	    (flags & (GK6323_RPT_HDCP1X_DEV | GK6323_RPT_HDCP20_RPT)))
		return -EACCES;
	for (i = 0; i < dev_cnt; i++)
		for (b = 0; b < HDCP_2_2_RECEIVER_ID_LEN; b++)
			hdmi->hdcp_rpt_ids[i * HDCP_2_2_RECEIVER_ID_LEN + b] =
				readl(hdmi->dram + GK6323_DRAM_RPT_ID_LIST +
				      i * 20 + b * 4) & 0xff;
	return dev_cnt ? gk6323_hdcp_check_srm(hdmi, hdmi->hdcp_rpt_ids, dev_cnt) : 0;
}

static int gk6323_hdcp_poll_locked(struct mv310_hdmi *hdmi)
{
	u32 intr0;
	int ret;

	intr0 = readl(hdmi->mcu + GK6323_MCU_INTR0);
	if (intr0 & GK6323_MCU_INTR_FAIL) {
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_FAIL);
		return -EIO;
	}
	if ((intr0 & GK6323_MCU_INTR_RXID) && !hdmi->hdcp_rxid_ok) {
		ret = gk6323_hdcp_check_sink(hdmi);
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_RXID);
		if (ret)
			return ret;
		hdmi->hdcp_rxid_ok = true;
	}
	if ((intr0 & GK6323_MCU_INTR_RPT) && !hdmi->hdcp_rpt_ok) {
		ret = gk6323_hdcp_check_repeater(hdmi);
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_RPT);
		if (ret)
			return ret;
		hdmi->hdcp_rpt_ok = true;
	}
	if (intr0 & GK6323_MCU_INTR_DONE) {
		gk6323_hdcp_clear_intr0_bit(hdmi, GK6323_MCU_INTR_DONE);
		if (!hdmi->hdcp_rxid_ok) {
			ret = gk6323_hdcp_check_sink(hdmi);
			if (ret)
				return ret;
			hdmi->hdcp_rxid_ok = true;
		}
		if ((readl(hdmi->mcu + GK6323_MCU_CERT_RPT) & BIT(0)) &&
		    !hdmi->hdcp_rpt_ok) {
			ret = gk6323_hdcp_check_repeater(hdmi);
			if (ret)
				return ret;
			hdmi->hdcp_rpt_ok = true;
		}
		mv310_update(hdmi->core, GK6323_HDCP2X_ENC_EN, BIT(0), BIT(0));
		hdmi->hdcp_auth = true;
	}
	if (hdmi->hdcp_auth) {
		if (readl(hdmi->core + GK6323_HDCP2X_ENC_STATE) & BIT(0)) {
			hdmi->hdcp_enc = true;
			gk6323_hdcp_audio_mute_update_locked(hdmi);
			return 1;
		}
		if (hdmi->hdcp_enc)
			return -EPIPE;
	}
	if (time_after(jiffies, hdmi->hdcp_deadline))
		return -ETIMEDOUT;
	return 0;
}

static void mv310_hdcp_queue_locked(struct mv310_hdmi *hdmi, unsigned long delay)
{
	if (hdmi->hdcp_available && hdmi->hdcp_connector && !hdmi->removing)
		mod_delayed_work(system_wq, &hdmi->hdcp_work, delay);
}

static void mv310_hdcp_work(struct work_struct *work)
{
	struct mv310_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct mv310_hdmi, hdcp_work);
	const struct firmware *fw = NULL;
	struct drm_connector *connector;
	struct drm_device *drm;
	unsigned long delay = msecs_to_jiffies(50);
	bool need_fw, need_srm, retry = false;
	int ret;

	mutex_lock(&hdmi->lock);
	if (!hdmi->hdcp_connector || hdmi->removing) {
		mutex_unlock(&hdmi->lock);
		return;
	}
	drm = hdmi->bridge.dev;
	need_fw = hdmi->hdcp_requested && !hdmi->hdcp_fw_loaded;
	need_srm = hdmi->hdcp_requested && !hdmi->hdcp_srm_checked;
	mutex_unlock(&hdmi->lock);
	if (!drm)
		return;

	/* Perform all firmware filesystem I/O outside DRM modeset locks. */
	if (need_srm)
		gk6323_hdcp_cache_srm_unlocked(hdmi);
	if (need_fw) {
		ret = request_firmware(&fw, GK6323_HDCP22_FW, hdmi->dev);
		if (ret) {
			mutex_lock(&hdmi->lock);
			mv310_hdcp_queue_locked(hdmi, msecs_to_jiffies(1000));
			mutex_unlock(&hdmi->lock);
			return;
		}
	}

	if (!ww_mutex_trylock(&drm->mode_config.connection_mutex.mutex, NULL)) {
		release_firmware(fw);
		mutex_lock(&hdmi->lock);
		mv310_hdcp_queue_locked(hdmi, delay);
		mutex_unlock(&hdmi->lock);
		return;
	}

	mutex_lock(&hdmi->lock);
	connector = hdmi->hdcp_connector;
	if (!connector || !connector->state || hdmi->removing)
		goto unlock;
	if (!hdmi->hdcp_requested || !hdmi->powered || !hdmi->mode_ready ||
	    !mv310_connected(hdmi)) {
		gk6323_hdcp_stop_locked(hdmi);
		if (connector->state->content_protection ==
		    DRM_MODE_CONTENT_PROTECTION_ENABLED)
			drm_hdcp_update_content_protection(connector,
					DRM_MODE_CONTENT_PROTECTION_DESIRED);
		retry = hdmi->hdcp_requested && hdmi->powered && hdmi->mode_ready;
		delay = msecs_to_jiffies(500);
		goto unlock;
	}

	retry = true;
	if (!hdmi->hdcp_running) {
		ret = gk6323_hdcp_start_locked(hdmi, fw,
					       connector->state->hdcp_content_type);
		if (ret)
			goto failed;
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
	release_firmware(fw);
}

static void mv310_connector_release(struct drm_device *drm, void *data)
{
	struct mv310_hdmi *hdmi = data;

	mutex_lock(&hdmi->lock);
	hdmi->hdcp_requested = false;
	hdmi->hdcp_connector = NULL;
	gk6323_hdcp_stop_locked(hdmi);
	mutex_unlock(&hdmi->lock);
	cancel_delayed_work_sync(&hdmi->hdcp_work);
}

int histb_mv310_connector_init(struct drm_bridge *bridge,
			       struct drm_connector *connector)
{
	struct mv310_hdmi *hdmi;
	int ret;

	if (!of_device_is_compatible(bridge->of_node, "goke,gk6323v100c-hdmi"))
		return 0;

	ret = drm_mode_create_hdmi_colorspace_property(connector,
				BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
				BIT(DRM_MODE_COLORIMETRY_BT2020_YCC));
	if (ret)
		return ret;
	ret = drm_connector_attach_colorspace_property(connector);
	if (ret)
		return ret;

	hdmi = to_mv310(bridge);
	if (!hdmi->hdcp_available)
		return 0;

	ret = drm_connector_attach_content_protection_property(connector, true);
	if (ret)
		return ret;

	mutex_lock(&hdmi->lock);
	hdmi->hdcp_connector = connector;
	mutex_unlock(&hdmi->lock);
	return drmm_add_action_or_reset(connector->dev,
					mv310_connector_release, hdmi);
}
EXPORT_SYMBOL_GPL(histb_mv310_connector_init);

static int mv310_atomic_check(struct drm_bridge *bridge,
			      struct drm_bridge_state *bridge_state,
			      struct drm_crtc_state *crtc_state,
			      struct drm_connector_state *conn_state)
{
	struct drm_connector *connector = conn_state->connector;
	const struct drm_display_info *info = &connector->display_info;
	struct drm_atomic_state *state = bridge_state->base.state;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_connector_state *old;
	struct hdmi_avi_infoframe *avi;
	bool rgb, hdr_rgb;
	int ret;

	if (mv310_mode_valid(bridge, info, mode) != MODE_OK)
		return -EINVAL;
	ret = histb_hdmi_check_metadata(conn_state);
	if (ret)
		return ret;
	ret = drm_atomic_helper_connector_hdmi_check(connector, state);
	if (ret)
		return ret;

	rgb = conn_state->hdmi.output_format == HDMI_COLORSPACE_RGB;
	hdr_rgb = conn_state->colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB;
	if (!to_mv310(bridge)->gk6323 &&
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
	if (conn_state->hdr_output_metadata &&
	    (conn_state->hdmi.output_bpc < 10 ||
	     rgb != hdr_rgb ||
	     !histb_hdmi_sink_bt2020(connector, rgb)))
		return -EINVAL;

	/* The packet RAM is written in atomic_enable, including metadata-only commits. */
	old = drm_atomic_get_old_connector_state(state, connector);
	if (old && (!drm_connector_atomic_hdr_metadata_equal(old, conn_state) ||
		    old->colorspace != conn_state->colorspace ||
		    old->content_protection != conn_state->content_protection ||
		    old->hdcp_content_type != conn_state->hdcp_content_type))
		crtc_state->mode_changed = true;

	avi = &conn_state->hdmi.infoframes.avi.data.avi;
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
	return 0;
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

static int mv310_clear_infoframe(struct drm_bridge *bridge,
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

static int mv310_write_infoframe(struct drm_bridge *bridge,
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
		{  74175, { 11648, 17836, 11648, 35672, 23296, 71344, 46592 } },
		{ 148351, { 11648,  8918,  5824, 17836, 11648, 35672, 23296 } },
		{ 296703, {  5824,  4459,  5824,  8918, 11648, 17836, 23296 } },
		{ 297000, {  3072,  4704,  6144,  9408, 10240, 18816, 20480 } },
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
	return histb_audio_n(rate);
}

static int mv310_audio_program(void *data, const struct hdmi_codec_params *params)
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
	 * MV310 uses I2S stereo layout 0, SD0. Automatic CTS tracks AIAO.
	 */
	if (hdmi->gk6323) {
		u32 prev_cts = 0, cts;
		unsigned int i;

		writel(0xf00, hdmi->core + MV310_AUDIO_FIFO);
		writel(gk6323_audio_n(params->sample_rate, hdmi->tmds_khz),
		       hdmi->core + MV310_AUDIO_N);
		writel(BIT(0) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     BIT(6) | BIT(7) | BIT(8),
			     BIT(6) | BIT(7) | BIT(8));
		udelay(5);
		mv310_update(hdmi->core, MV310_PWD_RESET,
			     BIT(6) | BIT(7) | BIT(8), 0);
		/*
		 * Match stock hal_hdmi_ctrl_audio_mute_set: hold aud_mute_en
		 * while HW ACR CTS (0x1050[19:0]) stabilizes (up to 20 x 1 ms),
		 * then apply HDCP audio mute policy before unmuting.
		 */
		writel(0xe4000 | BIT(8) | BIT(1) | BIT(0),
		       hdmi->core + MV310_AUDIO_CTRL);
		for (i = 0; i < 20; i++) {
			usleep_range(1000, 1200);
			cts = readl(hdmi->core + GK6323_AUDIO_CTS_HW) &
			      GK6323_AUDIO_CTS_MASK;
			if (cts && prev_cts && abs_diff(cts, prev_cts) <= 30)
				break;
			prev_cts = cts;
		}
		gk6323_hdcp_audio_mute_update_locked(hdmi);
		writel(0xe4000 | BIT(8) | BIT(0),
		       hdmi->core + MV310_AUDIO_CTRL);
		return 0;
	}
	writel((status[4] & 0xf) << 8, hdmi->core + MV310_AUDIO_I2S);
	writel(status[0] | status[1] << 8 | status[2] << 16 | status[3] << 24,
	       hdmi->core + MV310_AUDIO_CHST0);
	writel(status[4], hdmi->core + MV310_AUDIO_CHST1);
	writel(0xf00, hdmi->core + MV310_AUDIO_FIFO);
	writel(histb_audio_n(params->sample_rate), hdmi->core + MV310_AUDIO_N);
	writel(BIT(0) | BIT(2), hdmi->core + MV310_AUDIO_ACR);
	mv310_update(hdmi->core, MV310_PWD_RESET, BIT(7) | BIT(8), BIT(7) | BIT(8));
	udelay(5);
	mv310_update(hdmi->core, MV310_PWD_RESET, BIT(7) | BIT(8), 0);
	writel(0xe4000 | BIT(4) | BIT(0), hdmi->core + MV310_AUDIO_CTRL);
	return 0;
}

static int mv310_phy_configure(struct mv310_hdmi *hdmi, unsigned long sample,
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
	 * Stock g_phy_hw_spec_tab_gk6323v100c enables load termination on
	 * D0/D1/D2 above 340 MHz (rterm_mode 2,2,2,2 -> gc_pd_rterm 0x55).
	 */
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_SUPPLY_PD | GENMASK(22, 21) | GENMASK(18, 11) | BIT(4),
		     divider << 21 |
		     ((hdmi->gk6323 && rate > 340000000 ? 0x55U : 0x01U) << 11) |
		     BIT(4));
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

static void mv310_video_path(struct mv310_hdmi *hdmi, struct drm_connector_state *state,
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

	/* 4:2:2 uses its own component multiplexer at the pixel rate. */
	writel(y422 ? 0xe3 : 0x11, hdmi->core + MV310_VIDEO_DMUX);
	writel(pack || y422 ? 7 : 4, hdmi->core + MV310_DITHER);
	writel(csc, hdmi->core + MV310_CSC);
	writel(downsample, hdmi->core + MV310_DOWNSAMPLE);
	writel(y420 ? BIT(10) | BIT(0) : 0, hdmi->core + MV310_DATA_ALIGN);
}

static void mv310_pre_enable(struct drm_bridge *bridge,
			     struct drm_atomic_state *state)
{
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
	pack = conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV422 ?
	       0 : (conn_state->hdmi.output_bpc - 8) / 2;
	ret = mv310_phy_configure(hdmi, sample, rate, pack);
	if (ret)
		goto error;
	mv310_video_path(hdmi, conn_state, &crtc_state->adjusted_mode, pack);
	mv310_update(hdmi->core, MV310_TIMING_GEN, BIT(0), 0);
	writel(0, hdmi->core + MV310_VIDEO_BLANK);
	writel(connector->display_info.is_hdmi ? BIT(0) | BIT(2) | (pack ? BIT(1) : 0) : 0,
	       hdmi->core + MV310_AVMIXER);
	writel(0, hdmi->core + MV310_AVMUTE);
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
	ret = mv310_scdc_configure(hdmi, &connector->display_info, rate);
	if (ret)
		goto error;
	hdmi->tmds_khz = rate / 1000;
	hdmi->mode_ready = true;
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
	struct mv310_hdmi *hdmi = to_mv310(bridge);
	struct drm_connector *connector;
	u32 status;
	int ret;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (!connector)
		return;
	mutex_lock(&hdmi->lock);
	if (!hdmi->mode_ready || !mv310_connected(hdmi))
		goto out;
	if (connector->display_info.is_hdmi) {
		ret = drm_atomic_helper_connector_hdmi_update_infoframes(connector, state);
		if (ret) {
			dev_err(hdmi->dev, "HDMI infoframes failed: %d\n", ret);
			mv310_phy_off(hdmi);
			goto out;
		}
	}
	/* CRTC timing is running now; require the pixel/TMDS ratio to settle. */
	ret = readl_poll_timeout(hdmi->core + MV310_PACK_FIFO_ST, status,
				 status & BIT(0), 1000, 20000);
	if (ret) {
		dev_err(hdmi->dev, "TMDS clock did not stabilize: %d\n", ret);
		mv310_phy_off(hdmi);
		goto out;
	}
	/* GK6323 keeps the clock-lane de-emphasis power enabled. */
	mv310_update(hdmi->phy, MV310_PHY_POWER,
		     MV310_PHY_OUTPUT_PD | MV310_PHY_DE_PD,
		     hdmi->gk6323 ? MV310_PHY_DE_PD & ~BIT(5) :
		     readl(hdmi->phy + MV310_PHY_PRE) & GENMASK(17, 0) ? BIT(5) :
		     MV310_PHY_DE_PD);
	if (hdmi->gk6323 && hdmi->scdc_active) {
		const u8 want = SCDC_SCRAMBLING_ENABLE |
				SCDC_TMDS_BIT_CLOCK_RATIO_BY_40;
		u8 tmds_cfg = 0, scdc_status = 0, wr_cfg = want;
		unsigned int tries;

		/*
		 * Match stock hal_hdmi_scdc_attr_set (200 ms budget, 20 ms step):
		 * verify SCDC_TMDS_CONFIG stays latched after OE-on; retry with
		 * OE off -> enc_scr_on + SCDC[0x20] -> 20 ms -> OE on if dropped.
		 */
		for (tries = 0; tries < 10; tries++) {
			usleep_range(20000, 22000);
			tmds_cfg = 0;
			mv310_ddc_transfer(hdmi, 0x54, SCDC_SCRAMBLER_STATUS,
					   0, &scdc_status, 1, false);
			if (!mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG,
						0, &tmds_cfg, 1, false) &&
			    (tmds_cfg & want) == want)
				break;
			mv310_update(hdmi->phy, MV310_PHY_POWER,
				     MV310_PHY_OUTPUT_PD, MV310_PHY_OUTPUT_PD);
			writel(BIT(0) | BIT(1), hdmi->core + MV310_ENCODER);
			mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG,
					   0, &wr_cfg, 1, true);
			usleep_range(20000, 22000);
			mv310_update(hdmi->phy, MV310_PHY_POWER,
				     MV310_PHY_OUTPUT_PD, 0);
		}
		if ((tmds_cfg & want) != want)
			dev_warn(hdmi->dev,
				 "HDMI 2.0 SCDC TMDS_CONFIG did not latch (cfg=%#x status=%#x)\n",
				 tmds_cfg, scdc_status);
		else
			dev_dbg(hdmi->dev,
				"HDMI 2.0 SCDC active (cfg=%#x status=%#x)\n",
				tmds_cfg, scdc_status);
	}
	if (connector->display_info.is_hdmi) {
		/* Issue GCP Clear AVMUTE after TMDS stabilizes. */
		writel(MV310_AVMUTE_CLR, hdmi->core + MV310_AVMUTE);
		writel(MV310_CP_EN, hdmi->core + MV310_CP_CFG);
	}
	if (hdmi->hdcp_available && hdmi->hdcp_connector) {
		hdmi->hdcp_requested = connector->state->content_protection !=
			DRM_MODE_CONTENT_PROTECTION_UNDESIRED;
		gk6323_hdcp_audio_mute_update_locked(hdmi);
	}
	ret = histb_audio_enable(&hdmi->audio, connector);
	if (ret)
		dev_err(hdmi->dev, "HDMI PCM restore failed: %d\n", ret);
	if (hdmi->hdcp_available && hdmi->hdcp_connector)
		mv310_hdcp_queue_locked(hdmi, 0);
out:
	mutex_unlock(&hdmi->lock);
}

static void mv310_disable(struct drm_bridge *bridge,
			  struct drm_atomic_state *state)
{
	struct mv310_hdmi *hdmi = to_mv310(bridge);

	mutex_lock(&hdmi->lock);
	hdmi->hdcp_requested = false;
	gk6323_hdcp_stop_locked(hdmi);
	if (hdmi->powered) {
		if (hdmi->mode_ready && (readl(hdmi->core + MV310_AVMIXER) & BIT(0))) {
			/* Signal GCP Set AVMUTE before dropping TMDS output. */
			writel(MV310_AVMUTE_SET, hdmi->core + MV310_AVMUTE);
			writel(MV310_CP_EN, hdmi->core + MV310_CP_CFG);
			usleep_range(50000, 60000);
		}
		if (hdmi->gk6323 && hdmi->scdc_active) {
			u8 zero = 0;

			mv310_ddc_transfer(hdmi, 0x54, SCDC_TMDS_CONFIG, 0,
					   &zero, 1, true);
			writel(0, hdmi->core + MV310_ENCODER);
			hdmi->scdc_active = false;
		}
		mv310_phy_off(hdmi);
		mv310_packets_off(hdmi);
	}
	mutex_unlock(&hdmi->lock);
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

	if (hdmi->cec) {
		cec_phys_addr_invalidate(hdmi->cec);
		cec_s_conn_info(hdmi->cec, NULL);
	}
}

static const struct drm_bridge_funcs mv310_bridge_funcs = {
	.detach = mv310_detach,
	.atomic_reset = drm_atomic_helper_bridge_reset,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_check = mv310_atomic_check,
	.atomic_pre_enable = mv310_pre_enable,
	.atomic_enable = mv310_enable,
	.atomic_disable = mv310_disable,
	.atomic_post_disable = mv310_post_disable,
	.detect = mv310_detect,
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

static int mv310_suspend(struct device *dev)
{
	struct mv310_hdmi *hdmi = dev_get_drvdata(dev);
	bool abort;

	struct drm_connector *connector;
	struct drm_device *drm;

	mutex_lock(&hdmi->lock);
	hdmi->hdcp_requested = false;
	hdmi->hdcp_fw_loaded = false;
	gk6323_hdcp_stop_locked(hdmi);
	connector = hdmi->hdcp_connector;
	drm = hdmi->bridge.dev;
	mutex_unlock(&hdmi->lock);
	cancel_delayed_work_sync(&hdmi->hdcp_work);
	if (connector && drm) {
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
	cancel_delayed_work_sync(&hdmi->hpd_work);
	return 0;
}

static int mv310_resume(struct device *dev)
{
	struct mv310_hdmi *hdmi = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&hdmi->lock);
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

static void mv310_cec_release(void *data)
{
	struct mv310_hdmi *hdmi = data;
	struct cec_adapter *adap;

	mv310_hpd_disable(&hdmi->bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);

	mutex_lock(&hdmi->lock);
	hdmi->removing = true;
	hdmi->cec_enabled = false;
	hdmi->transmitting = false;
	if (hdmi->powered)
		mv310_update(hdmi->core, MV310_AON_MASK, MV310_CEC_INTR_ALL, 0);
	mutex_unlock(&hdmi->lock);

	synchronize_irq(hdmi->cec_irq);
	if (hdmi->irq >= 0)
		synchronize_irq(hdmi->irq);
	cancel_delayed_work_sync(&hdmi->cec_timeout);

	adap = hdmi->cec;
	hdmi->cec = NULL;
	cec_unregister_adapter(adap);
}

static int mv310_cec_register(struct platform_device *pdev, struct mv310_hdmi *hdmi)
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
	hdmi->audio.lock = &hdmi->lock;
	hdmi->audio.data = hdmi;
	hdmi->audio.spdif = hdmi->gk6323;
	hdmi->audio.program = mv310_audio_program;
	hdmi->audio.stop = mv310_audio_stop;
	INIT_DELAYED_WORK(&hdmi->hpd_work, mv310_hpd_work);
	INIT_DELAYED_WORK(&hdmi->hdcp_work, mv310_hdcp_work);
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
	if (hdmi->gk6323 &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "pram") &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "dram") &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "mcu-cpu")) {
		hdmi->pram = devm_platform_ioremap_resource_byname(pdev, "pram");
		if (IS_ERR(hdmi->pram))
			return PTR_ERR(hdmi->pram);
		hdmi->dram = devm_platform_ioremap_resource_byname(pdev, "dram");
		if (IS_ERR(hdmi->dram))
			return PTR_ERR(hdmi->dram);
		hdmi->mcu = devm_platform_ioremap_resource_byname(pdev, "mcu-cpu");
		if (IS_ERR(hdmi->mcu))
			return PTR_ERR(hdmi->mcu);
		hdmi->hdcp_available = true;
	}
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
	if (hdmi->gk6323) {
		struct nvmem_cell *cell;
		size_t len;
		void *buf;

		cell = devm_nvmem_cell_get(dev, "io-trim");
		if (IS_ERR(cell)) {
			if (PTR_ERR(cell) != -ENOENT &&
			    PTR_ERR(cell) != -EOPNOTSUPP)
				return dev_err_probe(dev, PTR_ERR(cell),
						     "failed to get HDMI IO trim\n");
		} else {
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
		}
	}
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
	if (hdmi->hdcp_available) {
		const struct firmware *fw = NULL;
		u8 ver[4];

		if (!firmware_request_nowarn(&fw, GK6323_HDCP22_FW, dev)) {
			mutex_lock(&hdmi->lock);
			if (!gk6323_hdcp_load_mcu_fw(hdmi, fw, ver))
				dev_info(dev, "HDCP 2.2 MCU v%u.%u.%u.%u verified\n",
					 ver[0], ver[1], ver[2], ver[3]);
			gk6323_hdcp_stop_locked(hdmi);
			mutex_unlock(&hdmi->lock);
			release_firmware(fw);
		}
	}
	dev_info(dev, "registered hisiv100 HDMI bridge (%s HPD), sink %s\n",
		 hdmi->irq >= 0 ? "AON IRQ" : "polled",
		 mv310_connected(hdmi) ? "connected" : "disconnected");
	return 0;
}

static void mv310_remove(struct platform_device *pdev)
{
	struct mv310_hdmi *hdmi = platform_get_drvdata(pdev);

	histb_audio_unregister(&hdmi->audio);
	mv310_hpd_disable(&hdmi->bridge);
	cancel_delayed_work_sync(&hdmi->hpd_work);
	mutex_lock(&hdmi->lock);
	hdmi->removing = true;
	hdmi->hdcp_requested = false;
	gk6323_hdcp_stop_locked(hdmi);
	mutex_unlock(&hdmi->lock);
	cancel_delayed_work_sync(&hdmi->hdcp_work);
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
	.driver = {
		.name = "histb-hdmi-mv310",
		.of_match_table = mv310_of_match,
		.pm = pm_sleep_ptr(&mv310_pm_ops),
	},
};
module_platform_driver(mv310_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798MV310 hisiv100 HDMI bridge and PHY");
MODULE_LICENSE("GPL");
