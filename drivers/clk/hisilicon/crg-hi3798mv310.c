// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Hi3798MV310 and GK6323V100C peripheral clock and reset generator.
 *
 * CPU APLL uses the common HiSTB protocol up to 1.6 GHz.
 * Shared CPU/GPU/Core voltage and the eMMC clock-mode bit are not modified.
 */

#include <dt-bindings/clock/goke-gk6323v100c.h>
#include <dt-bindings/clock/hi3798mv310-clock.h>
#include <linux/bitfield.h>
#include <linux/hi3798cv200-thermal.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/clk-provider.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/syscore_ops.h>
#include <linux/slab.h>

#include "clk.h"
#include "clk-histb-cpu.h"
#include "reset.h"

#define MV310_MMC_SEL_MASK	GENMASK(10, 8)
#define GK6323_SD_SEL_MASK	GENMASK(9, 8)
#define MV310_EMMC_CLK_MODE	BIT(19)
#define MV310_ETH_GATE_MASK	GENMASK(2, 0)
#define MV310_ETH_GATE_VALUE	(BIT(0) | BIT(1))
#define MV310_GPU_GATE_MASK	(BIT(0) | BIT(8) | BIT(9))

struct mv310_mmc_mux {
	struct clk_hw hw;
	void __iomem *reg;
	const unsigned long *rates;
	const unsigned long *mode1_rates;
	u32 sel_mask;
};

#define to_mv310_mmc_mux(_hw) container_of(_hw, struct mv310_mmc_mux, hw)

/* Zero entries are reserved encodings, not zero-frequency clock parents. */
static const unsigned long mv310_emmc_rates[] = {
	100000000, 50000000, 25000000, 200000000, 0, 0, 150000000, 0,
};
static const unsigned long mv310_emmc_mode1_rates[] = {
	50000000, 25000000, 12500000, 100000000, 150000000, 168750000,
	75000000, 0,
};
static const unsigned long mv310_sd0_rates[] = {
	100000000, 50000000, 150000000, 25000000, 0, 0, 0, 0,
};
static const unsigned long mv310_sdio_rates[] = {
	100000000, 50000000, 150000000, 200000000, 0, 0, 0, 0,
};

static const unsigned long gk6323_sd0_mode1_rates[] = {
	50000000, 25000000, 75000000, 12500000,
};
static const unsigned long gk6323_sdio_mode1_rates[] = {
	50000000, 25000000, 75000000, 100000000,
};

static const unsigned long *mv310_mmc_rates(struct mv310_mmc_mux *mux,
					 u32 reg)
{
	if (mux->mode1_rates && (reg & MV310_EMMC_CLK_MODE))
		return mux->mode1_rates;

	return mux->rates;
}

static unsigned long mv310_mmc_recalc_rate(struct clk_hw *hw,
					 unsigned long parent_rate)
{
	struct mv310_mmc_mux *mux = to_mv310_mmc_mux(hw);
	u32 reg = readl(mux->reg);

	return mv310_mmc_rates(mux, reg)[(reg & mux->sel_mask) >> 8];
}

static long mv310_mmc_round_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long *parent_rate)
{
	struct mv310_mmc_mux *mux = to_mv310_mmc_mux(hw);
	const unsigned long *rates = mv310_mmc_rates(mux, readl(mux->reg));
	unsigned long best = 0, minimum = ULONG_MAX;
	int i;

	for (i = 0; i <= (mux->sel_mask >> 8); i++) {
		if (!rates[i])
			continue;
		if (rates[i] < minimum)
			minimum = rates[i];
		if (rates[i] <= rate && rates[i] > best)
			best = rates[i];
	}

	/* The DW MMC controller divides this source for identification clocks. */
	return best ? best : minimum;
}

static int mv310_mmc_set_rate(struct clk_hw *hw, unsigned long rate,
			      unsigned long parent_rate)
{
	struct mv310_mmc_mux *mux = to_mv310_mmc_mux(hw);
	const unsigned long *rates;
	unsigned long flags;
	u32 reg;
	int i, ret = -EINVAL;

	spin_lock_irqsave(&hisi_clk_lock, flags);
	reg = readl(mux->reg);
	rates = mv310_mmc_rates(mux, reg);
	for (i = 0; i <= (mux->sel_mask >> 8); i++) {
		if (!rates[i] || rates[i] != rate)
			continue;
		/* Preserve bit19: the same selector has different rates by mode. */
		reg = (reg & ~mux->sel_mask) | (i << 8);
		writel(reg, mux->reg);
		ret = 0;
		break;
	}
	spin_unlock_irqrestore(&hisi_clk_lock, flags);

	return ret;
}

static const struct clk_ops mv310_mmc_mux_ops = {
	.recalc_rate = mv310_mmc_recalc_rate,
	.round_rate = mv310_mmc_round_rate,
	.set_rate = mv310_mmc_set_rate,
};

static struct clk_hw *mv310_register_mmc_mux(struct device *dev,
					    void __iomem *base,
					    const char *name, unsigned int offset,
					    const unsigned long *rates,
					    const unsigned long *mode1_rates,
					    u32 sel_mask)
{
	struct clk_init_data init = {
		.name = name,
		.ops = &mv310_mmc_mux_ops,
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct mv310_mmc_mux *mux;
	int ret;

	mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
	if (!mux)
		return ERR_PTR(-ENOMEM);

	mux->reg = base + offset;
	mux->rates = rates;
	mux->mode1_rates = mode1_rates;
	mux->sel_mask = sel_mask;
	mux->hw.init = &init;

	ret = devm_clk_hw_register(dev, &mux->hw);
	return ret ? ERR_PTR(ret) : &mux->hw;
}

/* The GK6323 and MV310 VOU and HDMI gate registers have the same layout. */
#define HISTB_VO_BUS_GATE(id, name) \
	{ id ## _VO_BUS, name "_vo_bus", NULL, 0, 0xd8, 0, 0 }
#define HISTB_VO_HD_GATE(id, name) \
	{ id ## _VO_HD, name "_vo_hd", name "_pixel", CLK_SET_RATE_PARENT, 0xd8, 4, 0 }
#define HISTB_VDP_CFG_GATE(id, name) \
	{ id ## _VDP_CFG, name "_vdp_cfg", NULL, 0, 0xd8, 30, 0 }
#define HISTB_VDP_CORE_GATE(id, name) \
	{ id ## _VDP_CORE, name "_vdp_core", NULL, 0, 0x34c, 14, 0 }
#define HISTB_HDMI_SSC_GATE(id, name) \
	{ id ## _HDMI_SSC, name "_hdmi_ssc", NULL, 0, 0x10c, 0, 0 }
#define HISTB_HDMI_BYPASS_GATE(id, name) \
	{ id ## _HDMI_BYPASS, name "_hdmi_bypass", NULL, 0, 0x10c, 1, 0 }
#define HISTB_HDMI_OSC_GATE(id, name) \
	{ id ## _HDMI_OSC, name "_hdmi_osc", NULL, 0, 0x10c, 2, 0 }
#define HISTB_HDMI_OS_GATE(id, name) \
	{ id ## _HDMI_OS, name "_hdmi_os", NULL, 0, 0x10c, 4, 0 }
#define HISTB_HDMI_AS_GATE(id, name) \
	{ id ## _HDMI_AS, name "_hdmi_as", NULL, 0, 0x10c, 5, 0 }

/* Both V500 products use CRG35 and CRG203 for the encoder and SMMU. */
#define HISTB_VENC_CORE_GATE(id, name) \
	{ id ## _VENC_CORE, name "_venc_core", "v500_clk_mux", \
	  CLK_SET_RATE_PARENT, 0x8c, 0, 0 }
#define HISTB_VENC_AXI_GATE(id, name) \
	{ id ## _VENC_AXI, name "_venc_axi", NULL, 0, 0x8c, 1, 0 }
#define HISTB_VENC_SMMU_GATE(id, name) \
	{ id ## _VENC_SMMU, name "_venc_smmu", NULL, 0, 0x32c, 0, 0 }

static const struct hisi_gate_clock gk6323_gate_clks[] = {
	/* Older DTs only describe CIU and rely on the firmware BIU gate. */
	{ GK6323_CLK_EMMC_BIU, "gk6323_emmc_biu", NULL, CLK_IGNORE_UNUSED, 0xa0, 0, 0 },
	{ GK6323_CLK_EMMC_CIU, "gk6323_emmc_ciu", "gk6323_emmc_mux",
	  CLK_SET_RATE_PARENT | CLK_GET_RATE_NOCACHE, 0xa0, 1, 0 },
	/* Preserve the firmware I2C gates until a bus has a Linux owner. */
	{ GK6323_CLK_I2C0, "gk6323_i2c0", "gk6323_peri_100m", CLK_IGNORE_UNUSED, 0x6c, 4, 0 },
	{ GK6323_CLK_I2C1, "gk6323_i2c1", "gk6323_peri_100m", CLK_IGNORE_UNUSED, 0x6c, 8, 0 },
	{ GK6323_CLK_I2C2, "gk6323_i2c2", "gk6323_peri_100m", CLK_IGNORE_UNUSED, 0x6c, 12, 0 },
	{ GK6323_CLK_FMC, "gk6323_fmc", "gk6323_fmc_mux",
	  CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 0x380, 0, 0 },
	{ GK6323_CLK_SSP, "gk6323_ssp", "gk6323_peri_100m", 0, 0x70, 0, 0 },
	{ GK6323_CLK_ADAC, "gk6323_adac", NULL, 0, 0x114, 0, 0 },
	{ GK6323_CLK_AIAO, "gk6323_aiao", "gk6323_aiao_mux",
	  CLK_SET_RATE_PARENT, 0x118, 0, 0 },
	HISTB_VO_BUS_GATE(GK6323_CLK, "gk6323"),
	HISTB_VO_HD_GATE(GK6323_CLK, "gk6323"),
	HISTB_VDP_CFG_GATE(GK6323_CLK, "gk6323"),
	HISTB_VDP_CORE_GATE(GK6323_CLK, "gk6323"),
	HISTB_HDMI_SSC_GATE(GK6323_CLK, "gk6323"),
	HISTB_HDMI_BYPASS_GATE(GK6323_CLK, "gk6323"),
	HISTB_HDMI_OSC_GATE(GK6323_CLK, "gk6323"),
	HISTB_HDMI_OS_GATE(GK6323_CLK, "gk6323"),
	HISTB_HDMI_AS_GATE(GK6323_CLK, "gk6323"),
	{ GK6323_CLK_SDATE, "gk6323_sdate", NULL, 0, 0xd8, 3, 0 },
	{ GK6323_CLK_VDAC_REF, "gk6323_vdac_ref", NULL, 0, 0x11c, 0, 0 },
	{ GK6323_CLK_VDAC, "gk6323_vdac", NULL, 0, 0xd8, 6, 0 },
	HISTB_VENC_CORE_GATE(GK6323_CLK, "gk6323"),
	HISTB_VENC_AXI_GATE(GK6323_CLK, "gk6323"),
	HISTB_VENC_SMMU_GATE(GK6323_CLK, "gk6323"),
	{ GK6323_CLK_TDE_CORE, "gk6323_tde_core", NULL, 0, 0x94, 0, 0 },
	{ GK6323_CLK_TDE_SMMU, "gk6323_tde_smmu", NULL, 0, 0x330, 0, 0 },
	{ GK6323_CLK_JPGD_CORE, "gk6323_jpgd_core", NULL, 0, 0x7c, 0, 0 },
	{ GK6323_CLK_JPGD_SMMU, "gk6323_jpgd_smmu", NULL, 0, 0x334, 0, 0 },
	/* GK6323 factory VPSS clock: CRG f0 bit 0. */
	{ GK6323_CLK_VPSS_CORE, "gk6323_vpss_core", NULL, 0, 0xf0, 0, 0 },
	/* Stock GK6323 PNG HAL uses CRG33 and CRG210. */
	{ GK6323_CLK_PNG_CORE, "gk6323_png_core", NULL, 0, 0x84, 0, 0 },
	{ GK6323_CLK_PNG_SMMU, "gk6323_png_smmu", NULL, 0, 0x348, 0, 0 },
	/* The gate is shared with secure firmware. */
	{ GK6323_CLK_MULTICIPHER, "gk6323_multicipher", NULL, CLK_IGNORE_UNUSED,
	  0x3c0, 0, 0 },
	{ GK6323_CLK_DMX_BUS, "gk6323_dmx_bus", NULL, 0, 0xfc, 0, 0 },
	{ GK6323_CLK_DMX_CORE, "gk6323_dmx_core", NULL, 0, 0xfc, 1, 0 },
	{ GK6323_CLK_DMX_REF, "gk6323_dmx_ref", NULL, 0, 0xfc, 2, 0 },
	{ GK6323_CLK_SDIO_BIU, "gk6323_sdio_biu", NULL, 0, 0x28c, 0, 0 },
	{ GK6323_CLK_SDIO_CIU, "gk6323_sdio_ciu", "gk6323_sdio_mux",
	  CLK_SET_RATE_PARENT | CLK_GET_RATE_NOCACHE, 0x28c, 1, 0 },
	{ GK6323_CLK_SD0_BIU, "gk6323_sd0_biu", NULL, 0, 0x9c, 0, 0 },
	{ GK6323_CLK_SD0_CIU, "gk6323_sd0_ciu", "gk6323_sd0_mux",
	  CLK_SET_RATE_PARENT | CLK_GET_RATE_NOCACHE, 0x9c, 1, 0 },
};

/*
 * MMC gate bits0/1 are independently controlled; source-rate tables above
 * apply to CIU, not BIU. The BSP does not specify BIU/USB/FEPHY parent rates,
 * so those gates deliberately have no invented fixed-rate parent.
 */
static const struct hisi_gate_clock mv310_gate_clks[] = {
	{ HI3798MV310_ADAC_CLK, "mv310_adac", NULL, 0, 0x114, 0, 0 },
	{ HI3798MV310_AIAO_CLK, "mv310_aiao", "mv310_aiao_mux",
	  CLK_SET_RATE_PARENT, 0x118, 0, 0 },
	{ HI3798MV310_MMC0_BIU, "mv310_mmc0_biu", NULL, 0, 0xa0, 0, 0 },
	{ HI3798MV310_MMC0_CIU, "mv310_mmc0_ciu", "mv310_mmc0_mux",
	  CLK_SET_RATE_PARENT | CLK_GET_RATE_NOCACHE, 0xa0, 1, 0 },
	{ HI3798MV310_SD0_BIU, "mv310_sd0_biu", NULL, 0, 0x9c, 0, 0 },
	{ HI3798MV310_SD0_CIU, "mv310_sd0_ciu", "mv310_sd0_mux",
	  CLK_SET_RATE_PARENT, 0x9c, 1, 0 },
	{ HI3798MV310_SDIO_BIU, "mv310_sdio_biu", NULL, 0, 0x28c, 0, 0 },
	{ HI3798MV310_SDIO_CIU, "mv310_sdio_ciu", "mv310_sdio_mux",
	  CLK_SET_RATE_PARENT, 0x28c, 1, 0 },
	{ HI3798MV310_USB2_REF, "mv310_usb2_ref", NULL, 0, 0xbc, 0, 0 },
	{ HI3798MV310_USB2_BUS, "mv310_usb2_bus", NULL, 0, 0xb8, 0, 0 },
	{ HI3798MV310_USB2_OHCI48, "mv310_usb2_ohci48", NULL, 0, 0xb8, 1, 0 },
	{ HI3798MV310_USB2_OHCI12, "mv310_usb2_ohci12", NULL, 0, 0xb8, 2, 0 },
	{ HI3798MV310_USB2_OTG_UTMI, "mv310_usb2_otg_utmi", NULL, 0, 0xb8, 3, 0 },
	{ HI3798MV310_USB2_HOST_PHY, "mv310_usb2_host_phy", NULL, 0, 0xb8, 4, 0 },
	{ HI3798MV310_USB2_UTMI0, "mv310_usb2_utmi0", NULL, 0, 0xb8, 5, 0 },
	{ HI3798MV310_USB2_UTMI1, "mv310_usb2_utmi1", NULL, 0, 0xb8, 6, 0 },
	/* FEPHY: BSP hieth/phy.c and mach-hi3798mv310/include/mach/platform.h. */
	{ HI3798MV310_ETH_PHY, "mv310_eth_phy", NULL, 0, 0x388, 0, 0 },
	/* Third PHY/UTMI: Hi3798MV310 USB init at 0xc57b80. */
	{ HI3798MV310_USB2_REF2, "mv310_usb2_ref2", NULL, 0, 0xbc, 2, 0 },
	{ HI3798MV310_USB2_UTMI2, "mv310_usb2_utmi2", NULL, 0, 0xb8, 7, 0 },
	/* MV310 CRG54/67/68/211; reserved CV200 video gates do not exist here. */
	HISTB_VO_BUS_GATE(HI3798MV310, "mv310"),
	HISTB_VO_HD_GATE(HI3798MV310, "mv310"),
	HISTB_VDP_CFG_GATE(HI3798MV310, "mv310"),
	HISTB_VDP_CORE_GATE(HI3798MV310, "mv310"),
	HISTB_HDMI_SSC_GATE(HI3798MV310, "mv310"),
	HISTB_HDMI_BYPASS_GATE(HI3798MV310, "mv310"),
	HISTB_HDMI_OSC_GATE(HI3798MV310, "mv310"),
	HISTB_HDMI_OS_GATE(HI3798MV310, "mv310"),
	HISTB_HDMI_AS_GATE(HI3798MV310, "mv310"),
	{ HI3798MV310_HDMI_TMDS, "mv310_hdmi_tmds", NULL, 0, 0x110, 0, 0 },
	/* MV310 CRG31/35/203/205; no standalone JPGE gate on this SoC. */
	{ HI3798MV310_JPGD_CORE, "mv310_jpgd_core", NULL, 0, 0x7c, 0, 0 },
	{ HI3798MV310_JPGD_SMMU, "mv310_jpgd_smmu", NULL, 0, 0x334, 0, 0 },
	HISTB_VENC_CORE_GATE(HI3798MV310, "mv310"),
	HISTB_VENC_AXI_GATE(HI3798MV310, "mv310"),
	HISTB_VENC_SMMU_GATE(HI3798MV310, "mv310"),
	/* MV310 PNG decoder: CRG33 and CRG210. */
	{ HI3798MV310_PNG_CORE, "mv310_png_core", NULL, 0, 0x84, 0, 0 },
	{ HI3798MV310_PNG_SMMU, "mv310_png_smmu", NULL, 0, 0x348, 0, 0 },
	{ HI3798MV310_VPSS_CORE, "mv310_vpss_core", NULL, 0, 0xf0, 0, 0 },
};

/* Normal SDR tap angles. DDR/HS400 half-cycle phase interpretation is not used. */
static u32 mv310_phase_degrees[] = { 0, 45, 90, 135, 180, 225, 270, 315 };
static u32 mv310_phase_values[] = { 0, 1, 2, 3, 4, 5, 6, 7 };

static const struct hisi_phase_clock gk6323_mmc_phases[] = {
	{ GK6323_CLK_EMMC_SAMPLE, "gk6323_emmc_sample", "gk6323_emmc_ciu",
	  0, 0xa0, 12, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
	{ GK6323_CLK_EMMC_DRIVE, "gk6323_emmc_drive", "gk6323_emmc_ciu",
	  0, 0xa0, 16, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
	{ GK6323_CLK_SD0_SAMPLE, "gk6323_sd0_sample", "gk6323_sd0_ciu",
	  0, 0x9c, 12, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
	{ GK6323_CLK_SD0_DRIVE, "gk6323_sd0_drive", "gk6323_sd0_ciu",
	  0, 0x9c, 16, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
	{ GK6323_CLK_SDIO_SAMPLE, "gk6323_sdio_sample", "gk6323_sdio_ciu",
	  0, 0x28c, 12, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
	{ GK6323_CLK_SDIO_DRIVE, "gk6323_sdio_drive", "gk6323_sdio_ciu",
	  0, 0x28c, 16, 3, mv310_phase_degrees, mv310_phase_values,
	  ARRAY_SIZE(mv310_phase_values) },
};

/* CRG63 bits 3..6 gate the four inputs. Bits 15..18 select the sample edge. */
static u32 gk6323_tsi_degrees[] = { 0, 180 };
static u32 gk6323_tsi_values[] = { 0, 1 };

static const struct hisi_phase_clock gk6323_tsi_phases[] = {
	{ GK6323_CLK_TSI0, "gk6323_tsi0", "gk6323_tsi0_gate", 0, 0xfc, 15, 1,
	  gk6323_tsi_degrees, gk6323_tsi_values, ARRAY_SIZE(gk6323_tsi_values) },
	{ GK6323_CLK_TSI1, "gk6323_tsi1", "gk6323_tsi1_gate", 0, 0xfc, 16, 1,
	  gk6323_tsi_degrees, gk6323_tsi_values, ARRAY_SIZE(gk6323_tsi_values) },
	{ GK6323_CLK_TSI2, "gk6323_tsi2", "gk6323_tsi2_gate", 0, 0xfc, 17, 1,
	  gk6323_tsi_degrees, gk6323_tsi_values, ARRAY_SIZE(gk6323_tsi_values) },
	{ GK6323_CLK_TSI3, "gk6323_tsi3", "gk6323_tsi3_gate", 0, 0xfc, 18, 1,
	  gk6323_tsi_degrees, gk6323_tsi_values, ARRAY_SIZE(gk6323_tsi_values) },
};

static int gk6323_register_tsi(struct device *dev, struct hisi_clock_data *data)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gk6323_tsi_phases); i++) {
		const char *name = gk6323_tsi_phases[i].parent_names;
		struct clk_hw *gate;

		gate = devm_clk_hw_register_gate(dev, name, NULL, 0, data->base + 0xfc,
						 3 + i, 0, &hisi_clk_lock);
		if (IS_ERR(gate))
			return PTR_ERR(gate);
	}

	return hisi_clk_register_phase(dev, gk6323_tsi_phases, ARRAY_SIZE(gk6323_tsi_phases),
				       data);
}

static const struct hisi_phase_clock mv310_phase_clks[] = {
	{ HI3798MV310_MMC0_SAMPLE, "mv310_mmc0_sample", "mv310_mmc0_ciu",
	  CLK_SET_RATE_PARENT, 0xa0, 12, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
	{ HI3798MV310_MMC0_DRIVE, "mv310_mmc0_drive", "mv310_mmc0_ciu",
	  CLK_SET_RATE_PARENT, 0xa0, 16, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
	{ HI3798MV310_SD0_SAMPLE, "mv310_sd0_sample", "mv310_sd0_ciu",
	  CLK_SET_RATE_PARENT, 0x9c, 12, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
	{ HI3798MV310_SD0_DRIVE, "mv310_sd0_drive", "mv310_sd0_ciu",
	  CLK_SET_RATE_PARENT, 0x9c, 16, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
	{ HI3798MV310_SDIO_SAMPLE, "mv310_sdio_sample", "mv310_sdio_ciu",
	  CLK_SET_RATE_PARENT, 0x28c, 12, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
	{ HI3798MV310_SDIO_DRIVE, "mv310_sdio_drive", "mv310_sdio_ciu",
	  CLK_SET_RATE_PARENT, 0x28c, 16, 3, mv310_phase_degrees,
	  mv310_phase_values, ARRAY_SIZE(mv310_phase_values) },
};

struct mv310_eth_gate {
	struct clk_hw hw;
	void __iomem *reg;
};

#define to_mv310_eth_gate(_hw) container_of(_hw, struct mv310_eth_gate, hw)

static void mv310_eth_gate_update(struct clk_hw *hw, bool enable)
{
	struct mv310_eth_gate *gate = to_mv310_eth_gate(hw);
	unsigned long flags;
	u32 reg;

	spin_lock_irqsave(&hisi_clk_lock, flags);
	reg = readl(gate->reg) & ~MV310_ETH_GATE_MASK;
	if (enable)
		reg |= MV310_ETH_GATE_VALUE;
	writel(reg, gate->reg);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
}

static int mv310_eth_gate_enable(struct clk_hw *hw)
{
	mv310_eth_gate_update(hw, true);
	return 0;
}

static void mv310_eth_gate_disable(struct clk_hw *hw)
{
	mv310_eth_gate_update(hw, false);
}

static int mv310_eth_gate_is_enabled(struct clk_hw *hw)
{
	struct mv310_eth_gate *gate = to_mv310_eth_gate(hw);

	return (readl(gate->reg) & MV310_ETH_GATE_MASK) == MV310_ETH_GATE_VALUE;
}

static const struct clk_ops mv310_eth_gate_ops = {
	.enable = mv310_eth_gate_enable,
	.disable = mv310_eth_gate_disable,
	.is_enabled = mv310_eth_gate_is_enabled,
};

/* The OPP core sequences the shared supply around these mux transitions. */
struct mv310_gpu_clk {
	struct clk_hw hw;
	void __iomem *base;
	bool rate_fault;
	bool gk6323;
};

/* CRG selector order; selector 2 is reserved on MV310. */
static const unsigned long mv310_gpu_rates[] = {
	540000000, 400000000, 0, 600000000,
	300000000, 675000000, 500000000, 200000000,
};

static const unsigned long gk6323_gpu_rates[] = {
	540000000, 400000000, 860000000, 0,
	300000000, 675000000, 480000000, 200000000,
};

static const unsigned long *histb_gpu_rates(const struct mv310_gpu_clk *gpu)
{
	return gpu->gk6323 ? gk6323_gpu_rates : mv310_gpu_rates;
}

static bool histb_gpu_selectable(unsigned long rate)
{
	/* The GK6323 board's factory runtime policy stops at 675 MHz. */
	return rate && rate <= 675000000;
}

static int mv310_gpu_enable(struct clk_hw *hw)
{
	struct mv310_gpu_clk *gpu = container_of(hw, struct mv310_gpu_clk, hw);
	unsigned long flags;
	u32 value;

	spin_lock_irqsave(&hisi_clk_lock, flags);
	if (READ_ONCE(gpu->rate_fault)) {
		spin_unlock_irqrestore(&hisi_clk_lock, flags);
		return -EIO;
	}
	value = readl(gpu->base + 0xd4) | MV310_GPU_GATE_MASK;
	writel(value, gpu->base + 0xd4);
	readl(gpu->base + 0xd4);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	return 0;
}

static void mv310_gpu_disable(struct clk_hw *hw)
{
	struct mv310_gpu_clk *gpu = container_of(hw, struct mv310_gpu_clk, hw);
	unsigned long flags;
	u32 value;

	spin_lock_irqsave(&hisi_clk_lock, flags);
	value = readl(gpu->base + 0xd4) & ~MV310_GPU_GATE_MASK;
	writel(value, gpu->base + 0xd4);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
}

static unsigned long mv310_gpu_recalc_rate(struct clk_hw *hw,
					 unsigned long parent_rate)
{
	struct mv310_gpu_clk *gpu = container_of(hw, struct mv310_gpu_clk, hw);

	return histb_gpu_rates(gpu)[readl(gpu->base + 0x124) & 7];
}

static long mv310_gpu_round_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long *parent_rate)
{
	struct mv310_gpu_clk *gpu = container_of(hw, struct mv310_gpu_clk, hw);
	const unsigned long *rates = histb_gpu_rates(gpu);
	unsigned long best = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(mv310_gpu_rates); i++)
		if (histb_gpu_selectable(rates[i]) && rates[i] <= rate && rates[i] > best)
			best = rates[i];
	return best ?: 200000000;
}

/* Called under hisi_clk_lock or with only the boot CPU running in syscore. */
static int mv310_gpu_rate_fault(struct mv310_gpu_clk *gpu, u32 gates)
{
	WRITE_ONCE(gpu->rate_fault, true);
	writel(gates & ~MV310_GPU_GATE_MASK, gpu->base + 0xd4);
	readl(gpu->base + 0xd4);
	return -EIO;
}

static int mv310_gpu_latch_mux(struct mv310_gpu_clk *gpu, u32 value, u32 gates)
{
	if (READ_ONCE(gpu->rate_fault))
		return mv310_gpu_rate_fault(gpu, gates);

	/* CRG+0x124 latches on a rising BIT(10) edge with all gates active. */
	writel(gates | MV310_GPU_GATE_MASK, gpu->base + 0xd4);
	readl(gpu->base + 0xd4);
	value = (value | BIT(9)) & ~BIT(10);
	writel(value, gpu->base + 0x124);
	writel(value | BIT(10), gpu->base + 0x124);
	/* CCF ignores set_rate errors. Stop before OPP can lower voltage. */
	if ((readl(gpu->base + 0x124) & 7) != (value & 7))
		return mv310_gpu_rate_fault(gpu, gates);

	writel(gates, gpu->base + 0xd4);
	return 0;
}

static int mv310_gpu_set_rate(struct clk_hw *hw, unsigned long rate,
			      unsigned long parent_rate)
{
	struct mv310_gpu_clk *gpu = container_of(hw, struct mv310_gpu_clk, hw);
	const unsigned long *rates = histb_gpu_rates(gpu);
	unsigned long flags;
	u32 value;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(mv310_gpu_rates); i++)
		if (histb_gpu_selectable(rates[i]) && rate == rates[i])
			break;
	if (i == ARRAY_SIZE(mv310_gpu_rates))
		return -EINVAL;
	spin_lock_irqsave(&hisi_clk_lock, flags);
	value = (readl(gpu->base + 0x124) & ~7U) | i;
	ret = mv310_gpu_latch_mux(gpu, value, readl(gpu->base + 0xd4));
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	if (ret)
		pr_err_ratelimited("hi3798mv310-crg: GPU selector %d did not latch; clock gated\n", i);
	return ret;
}

static const struct clk_ops mv310_gpu_ops = {
	.enable = mv310_gpu_enable,
	.disable = mv310_gpu_disable,
	.recalc_rate = mv310_gpu_recalc_rate,
	.round_rate = mv310_gpu_round_rate,
	.set_rate = mv310_gpu_set_rate,
};


/* Hi3798MV310 display clock: HPLL / CRG211 top divider / VO divider / 2. */
#define MV310_HPLL_FRAC		GENMASK(23, 0)
#define MV310_HPLL_POST1		GENMASK(26, 24)
#define MV310_HPLL_POST2		GENMASK(30, 28)
#define MV310_HPLL_FB		GENMASK(11, 0)
#define MV310_HPLL_REF		GENMASK(17, 12)
#define MV310_HPLL_DSMPD		BIT(25)
#define MV310_HPLL_POWER		GENMASK(24, 20)
#define MV310_HPLL_BYPASS		BIT(26)
#define MV310_HPLL_LOCK		BIT(4)
#define MV310_PIXEL_GATE		BIT(16)
#define MV310_VO_DIV		GENMASK(19, 18)
#define MV310_VO_ROUTE		(MV310_VO_DIV | BIT(16) | BIT(27) | BIT(28))
#define MV310_VDP_DIV		GENMASK(28, 24)
#define MV310_VDP_ROUTE		(MV310_VDP_DIV | BIT(20) | BIT(22) | BIT(29))
#define MV310_SSC_ROUTE		(GENMASK(13, 10) | BIT(19))
#define MV310_TMDS_DIV		GENMASK(8, 6)

struct mv310_pixel_clk {
	struct clk_hw hw;
	bool has_sdate;
	/* hisi_clk_lock protects the requested gate state across HPLL polls. */
	bool enabled;
	bool rate_changing;
	void __iomem *base;
	struct mutex lock;
};

struct mv310_pixel_plan {
	u32 ctrl0, ctrl1, vo, vdp, ssc, tmds;
	unsigned long rate;
};

#define to_mv310_pixel(_hw) container_of(_hw, struct mv310_pixel_clk, hw)

static bool mv310_pixel_plan(struct clk_hw *hw, unsigned long rate, unsigned long parent,
			     struct mv310_pixel_plan *plan)
{
	u64 best_delta = U64_MAX;
	u32 top, vo, product, ref, best_frac = U32_MAX;

	if (parent == 24000000 && rate == 13500000 && to_mv310_pixel(hw)->has_sdate) {
		/* PAL and NTSC share the 27 MHz path with a final divide by two. */
		*plan = (struct mv310_pixel_plan) {
			.ctrl0 = 0x12000000,
			.ctrl1 = 0x1048,
			.vo = BIT(16) | BIT(28),
			.vdp = BIT(20) | FIELD_PREP(MV310_VDP_DIV, 7),
			.ssc = FIELD_PREP(GENMASK(13, 10), 9),
			.tmds = FIELD_PREP(MV310_TMDS_DIV, 7),
			.rate = rate,
		};
		return true;
	}
	if (parent != 24000000 || rate < 25000000 || rate > 594000000)
		return false;
	/* HPLL/2 feeds PHY SSC: pixel * 16/8/4/2 below 50/100/200/340 MHz. */
	top = rate <= 50000000 ? 8 : rate <= 100000000 ? 4 :
	      rate <= 340000000 ? 2 : 1;
	vo = rate > 200000000 ? 1 : 2;
	plan->vo = BIT(16) | FIELD_PREP(MV310_VO_DIV, vo == 1 ? 3 : 0);
	plan->vdp = BIT(20) | FIELD_PREP(MV310_VDP_DIV, top - 1);
	plan->ssc = FIELD_PREP(GENMASK(13, 10), rate > 340000000 ? 4 : 9);
	plan->tmds = FIELD_PREP(MV310_TMDS_DIV, rate <= 50000000 ? 7 :
			       rate <= 100000000 ? 3 : rate <= 200000000 ? 1 : 0);
	for (product = 1; product <= 2; product++) {
		u64 vco = (u64)rate * top * vo * 2 * product;

		if (vco <= 800000000 || vco >= 2400000000ULL)
			continue;
		for (ref = 1; ref <= 63; ref++) {
			u64 scaled, actual, denominator, delta;
			u32 fb, frac;

			scaled = DIV_ROUND_CLOSEST_ULL((vco * ref) << 24, parent);
			fb = scaled >> 24;
			frac = scaled & MV310_HPLL_FRAC;
			if (fb <= 16 || fb >= 2400)
				continue;
			denominator = (u64)ref * product * top * vo * 2 << 24;
			actual = DIV64_U64_ROUND_CLOSEST((u64)parent * scaled,
							denominator);
			delta = actual > rate ? actual - rate : rate - actual;
			if (delta > best_delta ||
			    (delta == best_delta && (frac || !best_frac)))
				continue;
			best_delta = delta;
			best_frac = frac;
			plan->rate = actual;
			plan->ctrl0 = frac | FIELD_PREP(MV310_HPLL_POST1, product) |
				       FIELD_PREP(MV310_HPLL_POST2, 1);
			plan->ctrl1 = FIELD_PREP(MV310_HPLL_FB, fb) |
				       FIELD_PREP(MV310_HPLL_REF, ref) |
				       (frac ? 0 : MV310_HPLL_DSMPD);
			if (!delta && !frac)
				return true;
		}
	}
	return best_delta != U64_MAX;
}

static unsigned long mv310_pixel_recalc(struct clk_hw *hw, unsigned long parent)
{
	struct mv310_pixel_clk *pixel = to_mv310_pixel(hw);
	u32 ctrl0 = readl(pixel->base + 0x28);
	u32 ctrl1 = readl(pixel->base + 0x2c);
	u32 vo = readl(pixel->base + 0xd8);
	u32 vdp = readl(pixel->base + 0x34c);
	u32 post1 = FIELD_GET(MV310_HPLL_POST1, ctrl0);
	u32 post2 = FIELD_GET(MV310_HPLL_POST2, ctrl0);
	u32 ref = FIELD_GET(MV310_HPLL_REF, ctrl1);
	u32 divisor;
	u64 scaled, denominator;

	if (!post1 || !post2 || !ref ||
	    !(readl(pixel->base + 0x150) & MV310_HPLL_LOCK) ||
	    (ctrl1 & (MV310_HPLL_POWER | MV310_HPLL_BYPASS)) ||
	    !(vo & BIT(16)) || ((vo & BIT(28)) && !pixel->has_sdate) || (vdp & BIT(29)))
		return 0;
	divisor = FIELD_GET(MV310_VO_DIV, vo);
	divisor = divisor == 0 ? 2 : divisor == 1 ? 4 : 1;
	if (vo & BIT(28))
		divisor *= 2;
	scaled = (u64)FIELD_GET(MV310_HPLL_FB, ctrl1) << 24;
	if (!(ctrl1 & MV310_HPLL_DSMPD))
		scaled |= FIELD_GET(MV310_HPLL_FRAC, ctrl0);
	denominator = (u64)ref * post1 * post2 * divisor * 2 *
		      (FIELD_GET(MV310_VDP_DIV, vdp) + 1) << 24;
	return DIV64_U64_ROUND_CLOSEST((u64)parent * scaled, denominator);
}

static long mv310_pixel_round(struct clk_hw *hw, unsigned long rate,
			      unsigned long *parent)
{
	struct mv310_pixel_plan plan;

	return mv310_pixel_plan(hw, rate, *parent, &plan) ? plan.rate : -EINVAL;
}

static void mv310_pixel_update(struct mv310_pixel_clk *pixel, u32 offset,
			       u32 mask, u32 value)
{
	writel((readl(pixel->base + offset) & ~mask) | (value & mask),
	       pixel->base + offset);
}

static void mv310_pixel_gate(struct mv310_pixel_clk *pixel, bool enable)
{
	mv310_pixel_update(pixel, 0x10c, MV310_PIXEL_GATE, enable ? MV310_PIXEL_GATE : 0);
}

static int mv310_pixel_wait_lock(struct mv310_pixel_clk *pixel)
{
	u32 status;

	return readl_poll_timeout(pixel->base + 0x150, status,
				  status & MV310_HPLL_LOCK, 1, 1000);
}

static int mv310_pixel_set(struct clk_hw *hw, unsigned long rate,
			    unsigned long parent)
{
	struct mv310_pixel_clk *pixel = to_mv310_pixel(hw);
	struct mv310_pixel_plan plan;
	const u32 mask0 = MV310_HPLL_FRAC | MV310_HPLL_POST1 | MV310_HPLL_POST2;
	const u32 mask1 = MV310_HPLL_FB | MV310_HPLL_REF | MV310_HPLL_DSMPD |
			  MV310_HPLL_POWER | MV310_HPLL_BYPASS;
	/* GK6323 manages CRG 0x34c BIT(29) exclusively via VDP's "div" reset. */
	const u32 vdp_route = pixel->has_sdate ? (MV310_VDP_ROUTE & ~BIT(29)) :
						 MV310_VDP_ROUTE;
	u32 old0, old1, oldvo, oldvdp, oldssc, oldtmds;
	bool old_locked, lock_ok;
	unsigned long flags;
	int ret;

	if (!mv310_pixel_plan(hw, rate, parent, &plan))
		return -EINVAL;
	mutex_lock(&pixel->lock);
	spin_lock_irqsave(&hisi_clk_lock, flags);
	old0 = readl(pixel->base + 0x28);
	old1 = readl(pixel->base + 0x2c);
	oldvo = readl(pixel->base + 0xd8);
	oldvdp = readl(pixel->base + 0x34c);
	oldssc = readl(pixel->base + 0x10c);
	oldtmds = readl(pixel->base + 0x110);
	old_locked = !!(readl(pixel->base + 0x150) & MV310_HPLL_LOCK);
	if (old_locked &&
	    (old0 & mask0) == (plan.ctrl0 & mask0) &&
	    (old1 & mask1) == (plan.ctrl1 & mask1) &&
	    (oldvo & MV310_VO_ROUTE) == (plan.vo & MV310_VO_ROUTE) &&
	    (oldvdp & vdp_route) == (plan.vdp & vdp_route)) {
		if ((oldssc & MV310_SSC_ROUTE) != (plan.ssc & MV310_SSC_ROUTE))
			mv310_pixel_update(pixel, 0x10c, MV310_SSC_ROUTE, plan.ssc);
		if ((oldtmds & MV310_TMDS_DIV) != (plan.tmds & MV310_TMDS_DIV))
			mv310_pixel_update(pixel, 0x110, MV310_TMDS_DIV, plan.tmds);
		spin_unlock_irqrestore(&hisi_clk_lock, flags);
		mutex_unlock(&pixel->lock);
		return 0;
	}
	pixel->rate_changing = true;
	mv310_pixel_gate(pixel, false);
	mv310_pixel_update(pixel, 0x28, mask0, plan.ctrl0);
	mv310_pixel_update(pixel, 0x2c, mask1, plan.ctrl1);
	mv310_pixel_update(pixel, 0xd8, MV310_VO_ROUTE, plan.vo);
	mv310_pixel_update(pixel, 0x34c, vdp_route, plan.vdp);
	mv310_pixel_update(pixel, 0x10c, MV310_SSC_ROUTE, plan.ssc);
	mv310_pixel_update(pixel, 0x110, MV310_TMDS_DIV, plan.tmds);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	ret = mv310_pixel_wait_lock(pixel);
	lock_ok = !ret;
	if (ret) {
		spin_lock_irqsave(&hisi_clk_lock, flags);
		mv310_pixel_update(pixel, 0x28, mask0, old0);
		mv310_pixel_update(pixel, 0x2c, mask1, old1);
		mv310_pixel_update(pixel, 0xd8, MV310_VO_ROUTE, oldvo);
		mv310_pixel_update(pixel, 0x34c, vdp_route, oldvdp);
		mv310_pixel_update(pixel, 0x10c, MV310_SSC_ROUTE, oldssc);
		mv310_pixel_update(pixel, 0x110, MV310_TMDS_DIV, oldtmds);
		spin_unlock_irqrestore(&hisi_clk_lock, flags);
		lock_ok = old_locked && !mv310_pixel_wait_lock(pixel);
	}
	spin_lock_irqsave(&hisi_clk_lock, flags);
	pixel->rate_changing = false;
	mv310_pixel_gate(pixel, pixel->enabled && lock_ok);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	mutex_unlock(&pixel->lock);
	return ret;
}

static int mv310_pixel_enable(struct clk_hw *hw)
{
	struct mv310_pixel_clk *pixel = to_mv310_pixel(hw);

	guard(spinlock_irqsave)(&hisi_clk_lock);
	pixel->enabled = true;
	if (!pixel->rate_changing)
		mv310_pixel_gate(pixel, true);
	return 0;
}

static void mv310_pixel_disable(struct clk_hw *hw)
{
	struct mv310_pixel_clk *pixel = to_mv310_pixel(hw);

	guard(spinlock_irqsave)(&hisi_clk_lock);
	pixel->enabled = false;
	mv310_pixel_gate(pixel, false);
}

static int mv310_pixel_is_enabled(struct clk_hw *hw)
{
	guard(spinlock_irqsave)(&hisi_clk_lock);
	return to_mv310_pixel(hw)->enabled;
}

static const struct clk_ops mv310_pixel_ops = {
	.enable = mv310_pixel_enable,
	.disable = mv310_pixel_disable,
	.is_enabled = mv310_pixel_is_enabled,
	.recalc_rate = mv310_pixel_recalc,
	.round_rate = mv310_pixel_round,
	.set_rate = mv310_pixel_set,
};

static int mv310_register_pixel(struct device *dev, struct hisi_clock_data *data,
				unsigned int id, const char *name)
{
	const struct clk_parent_data parent = { .fw_name = "osc" };
	struct clk_init_data init = {
		.name = name,
		.ops = &mv310_pixel_ops,
		.flags = CLK_GET_RATE_NOCACHE,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct mv310_pixel_clk *pixel;
	struct clk *clk;
	unsigned long flags;

	pixel = devm_kzalloc(dev, sizeof(*pixel), GFP_KERNEL);
	if (!pixel)
		return -ENOMEM;
	pixel->base = data->base;
	pixel->has_sdate = of_device_is_compatible(dev->of_node, "goke,gk6323v100c-crg");
	pixel->hw.init = &init;
	mutex_init(&pixel->lock);
	spin_lock_irqsave(&hisi_clk_lock, flags);
	pixel->enabled = !!(readl(pixel->base + 0x10c) & MV310_PIXEL_GATE);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	clk = devm_clk_register(dev, &pixel->hw);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	data->clk_data.clks[id] = clk;
	/* Divider reset precedes the VOU consumer's gates and runtime reset. */
	spin_lock_irqsave(&hisi_clk_lock, flags);
	mv310_pixel_update(pixel, 0x34c, BIT(29), 0);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	return 0;
}

/*
 * The GK6323 HDMI character clock follows the video PLL. Its first
 * divider selects the colour depth. The second keeps the PHY in range
 * and doubles for 4:2:0. The 12 bpc mode uses a 90/100 feedback ratio.
 */
#define GK6323_SSC_DIV		GENMASK(13, 10)

struct gk6323_tmds {
	struct clk_hw hw;
	struct clk_gate gate;
	void __iomem *base;
};

static u32 gk6323_tmds_mul(unsigned long pixel)
{
	return pixel <= 50000000 ? 16 : pixel <= 100000000 ? 8 :
	       pixel <= 200000000 ? 4 : pixel <= 340000000 ? 2 : 1;
}

static unsigned long gk6323_tmds_rate(unsigned long pixel, u32 ssc, u32 div)
{
	u32 mul = gk6323_tmds_mul(pixel);

	return DIV_ROUND_CLOSEST_ULL((u64)pixel * mul * (ssc == 6 ? 9 : 10),
				     2 * ssc * div);
}

static unsigned long gk6323_tmds_recalc(struct clk_hw *hw, unsigned long pixel)
{
	struct gk6323_tmds *tmds = container_of(hw, struct gk6323_tmds, hw);
	u32 ssc = FIELD_GET(GK6323_SSC_DIV, readl(tmds->base + 0x10c)) + 1;
	u32 div = FIELD_GET(MV310_TMDS_DIV, readl(tmds->base + 0x110)) + 1;

	return gk6323_tmds_rate(pixel, ssc, div);
}

static long gk6323_tmds_plan(unsigned long rate, unsigned long pixel,
			     u32 *ssc, u32 *div)
{
	u32 mul = gk6323_tmds_mul(pixel);
	unsigned long sample, actual;
	unsigned int depth, shift;

	for (shift = 0; shift <= 1; shift++) {
		sample = pixel >> shift;
		if (sample < 25000000)
			continue;
		if (shift && pixel > 340000000 && pixel <= 400000000)
			continue;
		*div = shift ? mul : max(mul >> 1, 1U);
		if (*div > FIELD_MAX(MV310_TMDS_DIV) + 1)
			continue;
		for (depth = 8; depth <= 12; depth += 2) {
			if (sample > 340000000 && depth != 8)
				continue;
			*ssc = sample > 340000000 ? 5 : 18 - depth;
			actual = gk6323_tmds_rate(pixel, *ssc, *div);
			if (abs_diff(actual, rate) <= rate / 1000)
				return actual;
		}
	}
	return -EINVAL;
}

static long gk6323_tmds_round(struct clk_hw *hw, unsigned long rate,
			      unsigned long *pixel)
{
	u32 ssc, div;

	return gk6323_tmds_plan(rate, *pixel, &ssc, &div);
}

static int gk6323_tmds_set(struct clk_hw *hw, unsigned long rate, unsigned long pixel)
{
	struct gk6323_tmds *tmds = container_of(hw, struct gk6323_tmds, hw);
	u32 ssc, div, reg;

	if (gk6323_tmds_plan(rate, pixel, &ssc, &div) < 0)
		return -EINVAL;

	guard(spinlock_irqsave)(&hisi_clk_lock);
	reg = readl(tmds->base + 0x10c);
	reg = (reg & ~GK6323_SSC_DIV) | FIELD_PREP(GK6323_SSC_DIV, ssc - 1);
	writel(reg, tmds->base + 0x10c);
	reg = readl(tmds->base + 0x110);
	reg = (reg & ~MV310_TMDS_DIV) | FIELD_PREP(MV310_TMDS_DIV, div - 1);
	writel(reg, tmds->base + 0x110);
	return 0;
}

static const struct clk_ops gk6323_tmds_ops = {
	.recalc_rate = gk6323_tmds_recalc,
	.round_rate = gk6323_tmds_round,
	.set_rate = gk6323_tmds_set,
};

static int gk6323_register_tmds(struct device *dev, struct hisi_clock_data *data)
{
	const struct clk_parent_data parent = { .index = -1, .name = "gk6323_pixel" };
	struct gk6323_tmds *tmds;
	struct clk_hw *hw;

	tmds = devm_kzalloc(dev, sizeof(*tmds), GFP_KERNEL);
	if (!tmds)
		return -ENOMEM;
	tmds->base = data->base;
	tmds->gate.reg = data->base + 0x110;
	tmds->gate.lock = &hisi_clk_lock;
	hw = devm_clk_hw_register_composite_pdata(dev, "gk6323_hdmi_tmds", &parent, 1,
						  NULL, NULL, &tmds->hw, &gk6323_tmds_ops,
						  &tmds->gate.hw, &clk_gate_ops,
						  CLK_GET_RATE_NOCACHE);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	data->clk_data.clks[GK6323_CLK_HDMI_TMDS] = hw->clk;
	return 0;
}

static int histb_register_venc_mux(struct device *dev, void __iomem *base)
{
	struct clk_parent_data parents[2] = {
		{ },
		{ .fw_name = "osc" },
	};
	struct clk_hw *fixed, *mux;

	/* Product CRG35: selector 0 is 240 MHz; selector 1 is 24 MHz. */
	fixed = devm_clk_hw_register_fixed_rate(dev, "v500_clk_240m", NULL,
					      0, 240000000);
	if (IS_ERR(fixed))
		return PTR_ERR(fixed);
	parents[0].hw = fixed;
	mux = devm_clk_hw_register_mux_parent_data_table(dev, "v500_clk_mux",
		parents, ARRAY_SIZE(parents), CLK_GET_RATE_NOCACHE,
		base + 0x8c, 8, 1, 0, NULL, &hisi_clk_lock);
	return PTR_ERR_OR_ZERO(mux);
}

static int histb_register_audio(struct device *dev, struct hisi_clock_data *data,
				const char * const parents[2],
				const char *mux_name, const char *mclk_name,
				unsigned int mclk_id)
{
	struct clk_hw *hw;
	unsigned long flags;
	u32 reg;

	/* Bypass the skip divider, then select the 50/100 MHz source.
	 */
	hw = devm_clk_hw_register_fixed_rate(dev, parents[0], NULL, 0, 100000000);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hw = devm_clk_hw_register_fixed_rate(dev, parents[1], NULL, 0, 50000000);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hw = devm_clk_hw_register_mux(dev, mux_name, parents, 2,
				      CLK_SET_RATE_PARENT, data->base + 0x118,
				      22, 1, 0, &hisi_clk_lock);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	/* 860.160 MHz is the source encoded by the BSP's AIAO_PLL_860MHZ
	 * coefficients: e.g. 256*48k*2^27/860160000 = 0x1d41d4 (truncated).
	 * EPLL is established by firmware; never retune the shared PLL here.
	 */
	hw = devm_clk_hw_register_fixed_rate(dev, mclk_name, NULL,
					     0, 860160000);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	data->clk_data.clks[mclk_id] = hw->clk;
	spin_lock_irqsave(&hisi_clk_lock, flags);
	reg = readl(data->base + 0x118);
	reg &= ~(BIT(21) | BIT(17) | GENMASK(16, 12));
	writel(reg, data->base + 0x118);
	writel(reg | BIT(17), data->base + 0x118);
	spin_unlock_irqrestore(&hisi_clk_lock, flags);
	return 0;
}

static int mv310_register_audio(struct device *dev, struct hisi_clock_data *data)
{
	static const char * const parents[] = {
		"mv310_aiao_100m", "mv310_aiao_50m"
	};

	return histb_register_audio(dev, data, parents, "mv310_aiao_mux",
				    "mv310_aiao_mclk", HI3798MV310_AIAO_MCLK);
}

static int gk6323_register_audio(struct device *dev, struct hisi_clock_data *data)
{
	static const char * const parents[] = {
		"gk6323_aiao_100m", "gk6323_aiao_50m"
	};

	return histb_register_audio(dev, data, parents, "gk6323_aiao_mux",
				    "gk6323_aiao_mclk", GK6323_CLK_AIAO_MCLK);
}

static void mv310_unregister_gates(void *data)
{
	hisi_clk_unregister_gate(mv310_gate_clks, ARRAY_SIZE(mv310_gate_clks), data);
}

static void mv310_unregister_resets(void *data)
{
	hisi_reset_exit(data);
}

static void mv310_del_provider(void *data)
{
	of_clk_del_provider(data);
}

static void mv310_unregister_cpu(void *clk)
{
	clk_unregister(clk);
}

static void gk6323_unregister_gates(void *data)
{
	hisi_clk_unregister_gate(gk6323_gate_clks, ARRAY_SIZE(gk6323_gate_clks), data);
}

static int gk6323_register_fmc(struct device *dev, void __iomem *base)
{
	static const struct {
		const char *name;
		unsigned long rate;
	} sources[] = {
		{ "gk6323_fmc_200m", 200000000 },
		{ "gk6323_fmc_100m", 100000000 },
		{ "gk6323_fmc_75m", 75000000 },
		{ "gk6323_fmc_150m", 150000000 },
		{ "gk6323_fmc_12m", 12000000 },
	};
	const struct clk_hw *parents[ARRAY_SIZE(sources)];
	struct clk_hw *hw;
	int i;

	for (i = 0; i < ARRAY_SIZE(sources); i++) {
		hw = devm_clk_hw_register_fixed_rate(dev, sources[i].name, NULL, 0,
						     sources[i].rate);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		parents[i] = hw;
	}

	/* Switch sources only while the flash controller is gated. */
	hw = devm_clk_hw_register_mux_parent_hws(dev, "gk6323_fmc_mux", parents,
						 ARRAY_SIZE(parents), CLK_SET_RATE_GATE,
						 base + 0x380, 5, 3, 0, &hisi_clk_lock);
	return PTR_ERR_OR_ZERO(hw);
}

static const u16 gk6323_crg_pm_regs[] = {
	0x6c, 0x70, 0x78, 0x7c, 0x84, 0x8c, 0x94, 0x9c,
	0xa0, 0xb8, 0xbc, 0xcc, 0xd0, 0xd4, 0xd8, 0xf0,
	0xfc, 0x100, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x178,
	0x28c, 0x32c, 0x330, 0x334, 0x348, 0x34c, 0x380,
	0x388, 0x39c, 0x3a4, 0x3ac, 0x3c0,
};

struct gk6323_crg_pm {
	void __iomem *base;
	struct clk *cpu_clk;
	struct mv310_gpu_clk *gpu;
	struct syscore syscore;
	u32 saved[ARRAY_SIZE(gk6323_crg_pm_regs)];
	u32 hpll0;
	u32 hpll1;
	u32 gpu_clk;
	bool hpll_locked;
	bool valid;
};

static int gk6323_crg_syscore_suspend(void *data)
{
	struct gk6323_crg_pm *pm = data;
	unsigned int i;

	hisi_histb_cpu_clk_suspend(pm->cpu_clk);
	pm->hpll0 = readl(pm->base + 0x28);
	pm->hpll1 = readl(pm->base + 0x2c);
	pm->hpll_locked = !!(readl(pm->base + 0x150) & MV310_HPLL_LOCK);
	pm->gpu_clk = readl(pm->base + 0x124);
	for (i = 0; i < ARRAY_SIZE(gk6323_crg_pm_regs); i++)
		pm->saved[i] = readl(pm->base + gk6323_crg_pm_regs[i]);
	pm->valid = true;
	return 0;
}

static void gk6323_crg_syscore_resume(void *data)
{
	struct gk6323_crg_pm *pm = data;
	unsigned int i;
	u32 status;

	if (!pm->valid)
		return;
	pm->valid = false;
	/*
	 * syscore_resume() runs FIFO, and CRG probes before the PWM1 shared
	 * regulator. Raise and settle VDD_CPU/GPU/CORE (+10 ms) BEFORE
	 * restoring high-frequency GPU/core clocks after S3 wakeup.
	 */
	if (gk6323_regulator_syscore_early_resume() || READ_ONCE(pm->gpu->rate_fault))
		mv310_gpu_rate_fault(pm->gpu, readl(pm->base + 0xd4));

	if (readl(pm->base + 0x28) != pm->hpll0 ||
	    readl(pm->base + 0x2c) != pm->hpll1) {
		/* Gate pixel output while reprogramming HPLL. */
		writel(readl(pm->base + 0x10c) & ~MV310_PIXEL_GATE,
		       pm->base + 0x10c);
		writel(pm->hpll0, pm->base + 0x28);
		writel(pm->hpll1, pm->base + 0x2c);
	}
	if (pm->hpll_locked &&
	    readl_poll_timeout_atomic(pm->base + 0x150, status,
				      status & MV310_HPLL_LOCK, 1, 1000))
		pr_warn("gk6323-crg: HPLL lock timed out on resume\n");
	for (i = 0; i < ARRAY_SIZE(gk6323_crg_pm_regs); i++) {
		u16 reg = gk6323_crg_pm_regs[i];
		u32 val = pm->saved[i];

		if (reg == 0xd4 && READ_ONCE(pm->gpu->rate_fault)) {
			/* Restore the other CRG53 bits without opening any GPU gate. */
			val &= ~MV310_GPU_GATE_MASK;
		} else if (reg == 0xd4 &&
			   (readl(pm->base + 0x124) & 7) != (pm->gpu_clk & 7)) {
			if (mv310_gpu_latch_mux(pm->gpu, pm->gpu_clk, val))
				pr_err("gk6323-crg: GPU selector fault on resume, clock gated\n");
			continue;
		}
		/* AIAO skip-divider latches on a 0 -> 1 edge of BIT(17). */
		if (reg == 0x118 && (val & BIT(17)))
			writel(val & ~BIT(17), pm->base + reg);
		writel(val, pm->base + reg);
	}
}

static const struct syscore_ops gk6323_crg_syscore_ops = {
	.suspend = gk6323_crg_syscore_suspend,
	.resume = gk6323_crg_syscore_resume,
};

static void gk6323_crg_unregister_syscore(void *data)
{
	unregister_syscore(data);
}

static int gk6323_crg_resume_noirq(struct device *dev)
{
	struct gk6323_crg_pm *pm = dev_get_drvdata(dev);

	/* Consume the syscore snapshot once, subject to the PWM1 rate notifier. */
	if (pm)
		hisi_histb_cpu_clk_resume(pm->cpu_clk);
	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(gk6323_crg_pm_ops, NULL,
			       gk6323_crg_resume_noirq);

static int gk6323_crg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hisi_clock_data *data;
	struct mv310_gpu_clk *gpu;
	struct clk_init_data gpu_init = {
		.name = "gk6323_gpu",
		.ops = &mv310_gpu_ops,
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct clk *clk;
	struct clk_hw *hw;
	int ret;

	data = hisi_clk_alloc(pdev, GK6323_NR_CLKS);
	if (!data)
		return -ENOMEM;
	clk = hisi_histb_cpu_clk_register(dev, data->base, "gk6323_cpu", 1200000000UL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	data->clk_data.clks[GK6323_CLK_CPU] = clk;
	ret = devm_add_action_or_reset(dev, mv310_unregister_cpu, clk);
	if (ret)
		return ret;

	/* The stock GK6323 clock driver decodes the same two CRG40 banks. */
	hw = mv310_register_mmc_mux(dev, data->base, "gk6323_emmc_mux", 0xa0,
				    mv310_emmc_rates, mv310_emmc_mode1_rates,
				    MV310_MMC_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	ret = hisi_clk_register_phase(dev, gk6323_mmc_phases,
				      ARRAY_SIZE(gk6323_mmc_phases), data);
	if (ret)
		return ret;

	hw = mv310_register_mmc_mux(dev, data->base, "gk6323_sd0_mux", 0x9c,
				    mv310_sd0_rates, gk6323_sd0_mode1_rates,
				    GK6323_SD_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hw = mv310_register_mmc_mux(dev, data->base, "gk6323_sdio_mux", 0x28c,
				    mv310_sdio_rates, gk6323_sdio_mode1_rates,
				    GK6323_SD_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	gpu->base = data->base;
	gpu->gk6323 = true;
	gpu->hw.init = &gpu_init;
	ret = devm_clk_hw_register(dev, &gpu->hw);
	if (ret)
		return ret;
	data->clk_data.clks[GK6323_CLK_GPU] = gpu->hw.clk;

	ret = mv310_register_pixel(dev, data, GK6323_CLK_HDMI_PIXEL, "gk6323_pixel");
	if (ret)
		return ret;
	ret = gk6323_register_tmds(dev, data);
	if (ret)
		return ret;
	ret = histb_register_venc_mux(dev, data->base);
	if (ret)
		return ret;
	ret = gk6323_register_tsi(dev, data);
	if (ret)
		return ret;
	ret = gk6323_register_fmc(dev, data->base);
	if (ret)
		return ret;
	ret = gk6323_register_audio(dev, data);
	if (ret)
		return ret;
	hw = devm_clk_hw_register_fixed_rate(dev, "gk6323_peri_100m", NULL, 0, 100000000);
	if (IS_ERR(hw))
		return PTR_ERR(hw);

	ret = hisi_clk_register_gate(gk6323_gate_clks, ARRAY_SIZE(gk6323_gate_clks), data);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, gk6323_unregister_gates, data);
	if (ret)
		return ret;
	{
		const struct clk_parent_data wdt_parent = { .fw_name = "osc" };

		hw = devm_clk_hw_register_gate_parent_data(dev, "gk6323_wdt0",
							   &wdt_parent,
							   CLK_IGNORE_UNUSED,
							   data->base + 0x178, 0, 0,
							   &hisi_clk_lock);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		data->clk_data.clks[GK6323_CLK_WDT0] = hw->clk;
	}
	ret = of_clk_add_provider(dev->of_node, of_clk_src_onecell_get, &data->clk_data);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mv310_del_provider, dev->of_node);
	if (ret)
		return ret;

	{
		struct gk6323_crg_pm *pm;

		pm = devm_kzalloc(dev, sizeof(*pm), GFP_KERNEL);
		if (!pm)
			return -ENOMEM;
		pm->base = data->base;
		pm->gpu = gpu;
		pm->cpu_clk = data->clk_data.clks[GK6323_CLK_CPU];
		platform_set_drvdata(pdev, pm);
		pm->syscore.ops = &gk6323_crg_syscore_ops;
		pm->syscore.data = pm;
		register_syscore(&pm->syscore);
		return devm_add_action_or_reset(dev,
						gk6323_crg_unregister_syscore,
						&pm->syscore);
	}
}

static int hi3798mv310_crg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hisi_reset_controller *rstc;
	struct hisi_clock_data *data;
	struct mv310_eth_gate *eth;
	struct mv310_gpu_clk *gpu;
	struct clk_init_data gpu_init = {
		.name = "mv310_gpu",
		.ops = &mv310_gpu_ops,
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct clk_init_data eth_init = {
		.name = "mv310_eth_mac",
		.ops = &mv310_eth_gate_ops,
	};
	struct clk *clk;
	struct clk_hw *hw;
	int ret;

	rstc = hisi_reset_init(pdev);
	if (!rstc)
		return dev_err_probe(dev, -ENODEV, "cannot register CRG resets\n");
	ret = devm_add_action_or_reset(dev, mv310_unregister_resets, rstc);
	if (ret)
		return ret;
	if (of_device_is_compatible(dev->of_node, "goke,gk6323v100c-crg"))
		return gk6323_crg_probe(pdev);

	data = hisi_clk_alloc(pdev, HI3798MV310_NR_CLKS);
	if (!data)
		return -ENOMEM;

	clk = hisi_histb_cpu_clk_register(dev, data->base, "mv310_cpu", 1600000000UL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot register CPU APLL\n");
	data->clk_data.clks[HI3798MV310_CPU_CLK] = clk;
	ret = devm_add_action_or_reset(dev, mv310_unregister_cpu, clk);
	if (ret)
		return ret;

	hw = mv310_register_mmc_mux(dev, data->base, "mv310_mmc0_mux", 0xa0,
				    mv310_emmc_rates, mv310_emmc_mode1_rates,
				    MV310_MMC_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hw = mv310_register_mmc_mux(dev, data->base, "mv310_sd0_mux", 0x9c,
				    mv310_sd0_rates, NULL, MV310_MMC_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	hw = mv310_register_mmc_mux(dev, data->base, "mv310_sdio_mux", 0x28c,
				    mv310_sdio_rates, NULL, MV310_MMC_SEL_MASK);
	if (IS_ERR(hw))
		return PTR_ERR(hw);

	ret = mv310_register_pixel(dev, data, HI3798MV310_HDMI_PIXEL, "mv310_pixel");
	if (ret)
		return ret;
	ret = histb_register_venc_mux(dev, data->base);
	if (ret)
		return ret;
	ret = mv310_register_audio(dev, data);
	if (ret)
		return ret;

	ret = hisi_clk_register_gate(mv310_gate_clks,
				     ARRAY_SIZE(mv310_gate_clks), data);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mv310_unregister_gates, data);
	if (ret)
		return ret;

	eth = devm_kzalloc(dev, sizeof(*eth), GFP_KERNEL);
	if (!eth)
		return -ENOMEM;
	eth->reg = data->base + 0xd0;
	eth->hw.init = &eth_init;
	clk = devm_clk_register(dev, &eth->hw);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	data->clk_data.clks[HI3798MV310_ETH_MAC] = clk;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	gpu->base = data->base;
	gpu->hw.init = &gpu_init;
	clk = devm_clk_register(dev, &gpu->hw);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	data->clk_data.clks[HI3798MV310_GPU_CLK] = clk;

	ret = hisi_clk_register_phase(dev, mv310_phase_clks,
				      ARRAY_SIZE(mv310_phase_clks), data);
	if (ret)
		return ret;

	ret = of_clk_add_provider(dev->of_node, of_clk_src_onecell_get,
				  &data->clk_data);
	if (ret)
		return ret;

	/* Devres unwinds provider, phases, gates, muxes and resets in that order. */
	return devm_add_action_or_reset(dev, mv310_del_provider, dev->of_node);
}

static const struct of_device_id hi3798mv310_crg_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-crg" },
	{ .compatible = "goke,gk6323v100c-crg" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi3798mv310_crg_match);

static struct platform_driver hi3798mv310_crg_driver = {
	.probe = hi3798mv310_crg_probe,
	.driver = {
		.name = "hi3798mv310-crg",
		.of_match_table = hi3798mv310_crg_match,
		.pm = pm_sleep_ptr(&gk6323_crg_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(hi3798mv310_crg_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798MV310 peripheral clock and reset driver");
MODULE_LICENSE("GPL");
