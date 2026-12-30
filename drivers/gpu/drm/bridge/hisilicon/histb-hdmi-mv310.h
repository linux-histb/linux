/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hi3798MV310 / GK6323V100C hisiv100 HDMI bridge internal definitions.
 */
#ifndef _HISTB_HDMI_MV310_H
#define _HISTB_HDMI_MV310_H

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/irqreturn.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/hdmi.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/display/drm_hdcp.h>
#include <drm/drm_bridge.h>
#include <media/cec.h>

#define HISTB_HDMI_AUDIO_TYPES_ONLY
#include "histb-hdmi-audio.h"
#undef HISTB_HDMI_AUDIO_TYPES_ONLY

struct cec_adapter;
struct cec_msg;
struct drm_connector;
struct drm_connector_state;
struct drm_display_info;
struct drm_display_mode;
struct drm_edid;
struct firmware;
struct platform_device;
struct regmap;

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
#define MV310_TIMING_GEN	0x0800
#define MV310_VIDEO_BLANK	0x0830
#define MV310_TPG_CTRL		0x0840
#define MV310_TPG_PAT		0x0850
#define MV310_DITHER		0x08ec
#define MV310_CSC		0x0934
#define MV310_DOWNSAMPLE	0x0980
#define MV310_DATA_ALIGN	0x098c
#define MV310_VIDEO_DMUX	0x09a8
#define MV310_AUDIO_CTRL	0x1000
#define GK6323_HDCP_AMUTE_CTRL	0x200c
#define GK6323_HDCP_AMUTE_MASK	(GENMASK(5, 4) | GENMASK(2, 1))
#define MV310_AUDIO_I2S		0x1004
#define MV310_AUDIO_CHST0	0x100c
#define MV310_AUDIO_CHST1	0x1010
#define MV310_AUDIO_FIFO	0x1018
#define MV310_AUDIO_ACR		0x1040
#define MV310_AUDIO_N		0x1048
#define GK6323_AUDIO_CTS_SW	0x104c
#define GK6323_AUDIO_CTS_HW	0x1050
#define GK6323_AUDIO_CTS_MASK	GENMASK(19, 0)
#define MV310_AUDIO_HEADER	0x183c
#define MV310_PACK_FIFO		0x1800
#define MV310_PACK_FIFO_ST	0x1804
#define MV310_AVI_HEADER	0x1818
#define MV310_SPD_HEADER	0x1860
#define GK6323_DRM_HEADER	0x18a8
#define MV310_VENDOR_HEADER	0x1980
#define MV310_AVI_CFG		0x19a4
#define MV310_SPD_CFG		0x19a8
#define MV310_AUDIO_CFG		0x19ac
#define GK6323_DRM_CFG		0x19b4
#define MV310_CP_CFG		0x19b8
#define MV310_VENDOR_CFG	0x19d0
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
#define MV310_HPD_FILTER	0x4024
#define MV310_AON_STATE		0x4028
#define MV310_AON_MASK		0x4030
#define MV310_AON_INTR		0x4034
#define MV310_DDC_CTRL		0x4040
#define MV310_DDC_MAN_EN	BIT(1)
#define MV310_DDC_AON_STATE	0x4054
#define MV310_DDC_MANUAL	0x405c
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

#define MV310_DDC_ERRORS	GENMASK(1, 0)
#define MV310_DDC_BUSY		BIT(2)
#define MV310_HPD		BIT(0)
#define MV310_DDC_TIMEOUT_US	100000
#define MV310_MAX_TMDS		594000000ULL

#define MV310_PHY_INSSC		0x00
#define MV310_PHY_RESET		0x10
#define MV310_PHY_CLK_HIGH	0x50
#define MV310_PHY_CLK_LOW	0x54
#define MV310_PHY_STATUS	0x98
#define MV310_PHY_POWER		0x64
#define MV310_PHY_MAIN		0x68
#define MV310_PHY_PRE		0x6c
#define MV310_PHY_CAP		0x74
#define MV310_PHY_TERM		0x78
#define MV310_PHY_TEST		0x80
#define MV310_PHY_PLL		0x8c
#define MV310_PHY_PLL_TEST	0x90
#define MV310_PHY_FBSSC		0xb0
#define MV310_PHY_FBSTEP	0xb8
#define MV310_PHY_OUTPUT_PD	GENMASK(3, 0)
#define MV310_PHY_DE_PD		GENMASK(8, 5)
#define MV310_PHY_RTERM_PD	GENMASK(18, 11)
#define MV310_PHY_SUPPLY_PD	(GENMASK(10, 9) | BIT(19) | BIT(20))
#define GK6323_PHY_RX_SENSE	BIT(31)

#define MV310_SYS_MUX		0x44
#define MV310_SYS_MUX_MASK	GENMASK(24, 21)
/* Matches stock drv_hdmi_prod_io_cfg_set (0x5c56bc): bic #0x01e00000. */
#define GK6323_SYS_MUX_MASK	GENMASK(24, 21)
#define MV310_SYS_CTRL		0x48
#define MV310_SYS_GATES		(BIT(19) | BIT(21) | BIT(22))
#define MV310_SYS_RESETS	(BIT(20) | BIT(23) | BIT(24))
#define GK6323_SYS_HDMI_TRIM	0x5c
#define GK6323_SYS_HDMI_TRIM_MASK GENMASK(11, 8)
#define MV310_TMDS		5
#define MV310_PIXEL		6
#define MV310_NUM_CLOCKS	7
#define MV310_NUM_RESETS	5
#define MV310_PERI_AUDIO_MUX	0x8b0
#define MV310_PERI_AUDIO_MASK	GENMASK(4, 0)

/* Output modeset lifecycle: OFF -> PRE_ENABLED -> READY. */
enum mv310_link_state {
	MV310_LINK_OFF = 0,
	MV310_LINK_PRE_ENABLED,
	MV310_LINK_READY,
};

/* GK6323 HDCP 2.2 MCU state machine: IDLE -> RUNNING -> AUTH_WAIT_ENC -> ENCRYPTED. */
enum mv310_hdcp_state {
	MV310_HDCP_IDLE = 0,
	MV310_HDCP_RUNNING,
	MV310_HDCP_AUTH_WAIT_ENC,
	MV310_HDCP_ENCRYPTED,
};

struct mv310_hdcp {
	void __iomem *pram;
	void __iomem *dram;
	void __iomem *mcu;
	struct drm_connector *connector;
	struct delayed_work work;
	unsigned long deadline;
	enum mv310_hdcp_state state;
	u32 session;
	u8 type;
	u8 sink_rxid[HDCP_2_2_RECEIVER_ID_LEN];
	u8 rpt_ids[HDCP_2_2_RECEIVER_IDS_MAX_LEN];
	const struct firmware *srm;
	bool fw_loaded;
	bool available;
	bool requested;
	bool rxid_ok;
	bool rpt_ok;
};

struct mv310_hdmi {
	struct device *dev;
	void __iomem *core;
	void __iomem *phy;
	struct regmap *sysctrl;
	struct regmap *perictrl;
	struct clk_bulk_data clocks[MV310_NUM_CLOCKS];
	struct reset_control_bulk_data resets[MV310_NUM_RESETS];
	struct drm_bridge bridge;
	/* Serializes DDC with suspend/remove and transmitter reinitialization. */
	struct mutex lock;
	/* Serializes CEC physical-address publication with suspend/shutdown/remove. */
	struct mutex cec_pa_lock;
	struct histb_hdmi_audio audio;
	struct work_struct audio_unmute_work;
	struct delayed_work hpd_work;
	struct delayed_work cec_timeout;
	wait_queue_head_t scdc_wait;
	struct cec_adapter *cec;
	unsigned long deadline;
	u16 capture;
	u16 wake_capture;
	u32 phy_rterm_pd;
	int cec_irq;
	bool cec_enabled;
	bool cec_wake_configured;
	bool cec_wake_synced;
	bool suspending;
	bool transmitting;
	bool removing;
	bool audio_streaming;
	u32 mux_mask;
	u32 saved_mux;
	u32 saved_sysctrl;
	u32 saved_audio_mux;
	u32 io_trim;
	u32 tmds_khz;
	u32 mode_gen;
	u32 hpd_seq;
	u32 edid_crc;
	int irq;
	int last_status;
	bool gk6323;
	bool has_io_trim;
	bool scdc_active;
	bool scdc_verifying;
	bool sink_scdc;
	enum mv310_link_state link_state;
	bool powered;
	bool pixel_enabled;
	bool mode_is_hdmi;
	bool mode_has_hdmi_infoframe;
	bool enable_retried;
	bool hpd_enabled;
	bool hpd_irq_seen;
	bool hpd_reinit;
	bool recheck_pending;
	bool sink_bt2020_rgb;
	bool sink_bt2020_ycc;
	struct drm_connector *connector;
	struct mv310_hdcp hdcp;
};

static inline struct mv310_hdmi *to_mv310(struct drm_bridge *bridge)
{
	return container_of(bridge, struct mv310_hdmi, bridge);
}

static inline void mv310_update(void __iomem *base, u32 reg, u32 mask, u32 value)
{
	writel((readl(base + reg) & ~mask) | (value & mask), base + reg);
}

static inline bool mv310_connected(struct mv310_hdmi *hdmi)
{
	return readl(hdmi->core + MV310_AON_STATE) & MV310_HPD;
}

static inline bool mv310_link_ready(const struct mv310_hdmi *hdmi)
{
	return hdmi->link_state == MV310_LINK_READY;
}

static inline bool mv310_link_pre_enabled(const struct mv310_hdmi *hdmi)
{
	return hdmi->link_state >= MV310_LINK_PRE_ENABLED;
}

static inline void mv310_forget_probe(struct mv310_hdmi *hdmi)
{
	lockdep_assert_held(&hdmi->lock);
	hdmi->edid_crc = 0;
	hdmi->audio.probe_valid = false;
	hdmi->recheck_pending = false;
}

/* An identical probe still needs an SCDC check, but PCM can keep running. */
static inline void mv310_queue_recheck(struct mv310_hdmi *hdmi, bool changed, unsigned long delay)
{
	lockdep_assert_held(&hdmi->lock);
	if (changed || !mv310_link_ready(hdmi)) {
		hdmi->audio.sink = HISTB_AUDIO_REFRESHING;
		if (hdmi->audio.active)
			histb_audio_disable(&hdmi->audio);
	}
	hdmi->recheck_pending = true;
	mod_delayed_work(system_wq, &hdmi->hpd_work, delay);
}

/* Core bridge / IRQ helpers shared with PHY, CEC and HDCP sub-modules. */
u32 mv310_audio_n(unsigned int rate);
int mv310_audio_enable_codec(struct mv310_hdmi *hdmi);
void mv310_audio_disable_codec(struct mv310_hdmi *hdmi);
irqreturn_t mv310_irq(int irq, void *data);
void mv310_hpd_disable(struct drm_bridge *bridge);
enum drm_connector_status mv310_detect(struct drm_bridge *bridge,
				       struct drm_connector *connector);

/* PHY, DDC/EDID, SCDC, InfoFrames, video path & audio (histb-hdmi-mv310-phy.c). */
void mv310_audio_stop(void *data);
int mv310_audio_restore(void *data);
void mv310_audio_unmute_work(struct work_struct *work);
void mv310_audio_trigger(void *data, int cmd);
int mv310_audio_program(void *data, const struct hdmi_codec_params *params);
void mv310_phy_off(struct mv310_hdmi *hdmi);
int mv310_phy_configure(struct mv310_hdmi *hdmi, unsigned long sample,
			unsigned long rate, u32 pack);
void mv310_video_path(struct mv310_hdmi *hdmi, struct drm_connector_state *state,
		      const struct drm_display_mode *mode, u32 pack);
int mv310_ddc_wait_idle(struct mv310_hdmi *hdmi);
int mv310_ddc_transfer(struct mv310_hdmi *hdmi, u8 slave, u8 offset,
		       u8 segment, u8 *buffer, size_t length, bool write);
const struct drm_edid *mv310_edid_read(struct drm_bridge *bridge,
				       struct drm_connector *connector);
int mv310_scdc_configure(struct mv310_hdmi *hdmi,
			 const struct drm_display_info *info,
			 unsigned long rate);
void mv310_scdc_verify_locked(struct mv310_hdmi *hdmi, ktime_t *oe_on);
int mv310_clear_infoframe(struct drm_bridge *bridge,
			  enum hdmi_infoframe_type type);
int mv310_write_infoframe(struct drm_bridge *bridge,
			  enum hdmi_infoframe_type type,
			  const u8 *buffer, size_t length);

/* CEC sub-module (histb-hdmi-mv310-cec.c). */
void mv310_cec_configure(struct mv310_hdmi *hdmi);
void mv310_cec_prepare_suspend(struct mv310_hdmi *hdmi);
void mv310_cec_reconcile_wake(struct mv310_hdmi *hdmi);
u8 mv310_cec_tx_result(struct mv310_hdmi *hdmi, u32 pending);
unsigned int mv310_cec_receive(struct mv310_hdmi *hdmi, struct cec_msg *msgs);
int mv310_cec_register(struct platform_device *pdev, struct mv310_hdmi *hdmi);

/* GK6323 HDCP 2.2 MCU sub-module (histb-hdmi-mv310-hdcp.c). */
void gk6323_hdcp_audio_mute_update_locked(struct mv310_hdmi *hdmi);
void gk6323_hdcp_stop_locked(struct mv310_hdmi *hdmi);
int gk6323_hdcp_load_mcu_fw(struct mv310_hdmi *hdmi, const struct firmware *fw,
			    u8 ver[4]);
void mv310_hdcp_queue_locked(struct mv310_hdmi *hdmi, unsigned long delay);
void mv310_hdcp_work(struct work_struct *work);

#endif /* _HISTB_HDMI_MV310_H */
