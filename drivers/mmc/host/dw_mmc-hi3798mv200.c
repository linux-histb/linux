// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modified from dw_mmc-hi3798cv200.c
 *
 * Copyright (c) 2024 Yang Xiwen <forbidden405@outlook.com>
 * Copyright (c) 2018 HiSilicon Technologies Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include "dw_mmc.h"
#include "dw_mmc-pltfm.h"

#define SDMMC_TUNING_CTRL	0x118
#define SDMMC_TUNING_FIND_EDGE	BIT(5)

#define ALL_INT_CLR		0x1ffff

#define SDMMC_GPIO_DTO_FIX_ENABLE	BIT(23)

/* DLL ctrl/status reg */
#define SAP_DLL_CTRL_DLLMODE	BIT(16)
#define SAP_DLL_LOCKED		BIT(8)

struct dw_mci_hi3798mv200_ops {
	void (*set_ios)(struct dw_mci *host, struct mmc_ios *ios);
};

struct dw_mci_hi3798mv200_variant {
	const struct dw_mci_hi3798mv200_ops *ops;
	bool inherited_ciu;
};

struct dw_mci_hi3798mv200_priv {
	struct clk *sample_clk;
	struct pinctrl *pinctrl;
	struct clk *drive_clk;
	struct regmap *crg_reg;
	u32 sap_dll_offset;
	struct mmc_clk_phase_map phase_map;
	const struct dw_mci_hi3798mv200_variant *variant;
};

static void dw_mci_hi3798mv200_set_ios_common(struct dw_mci *host,
						struct mmc_ios *ios)
{
	struct dw_mci_hi3798mv200_priv *priv = host->priv;
	struct mmc_clk_phase phase = priv->phase_map.phase[ios->timing];
	u32 val;

	val = mci_readl(host, ENABLE_SHIFT);
	if (ios->timing == MMC_TIMING_MMC_DDR52
	    || ios->timing == MMC_TIMING_UHS_DDR50)
		val |= SDMMC_ENABLE_PHASE;
	else
		val &= ~SDMMC_ENABLE_PHASE;
	mci_writel(host, ENABLE_SHIFT, val);

	val = mci_readl(host, DDR_REG);
	if (ios->timing == MMC_TIMING_MMC_HS400)
		val |= SDMMC_DDR_HS400;
	else
		val &= ~SDMMC_DDR_HS400;
	mci_writel(host, DDR_REG, val);

	/* GK6323 keeps the firmware's clock mux and sample/drive taps. */
	if (priv->variant->inherited_ciu)
		return;

	if (clk_set_rate(host->ciu_clk, ios->clock))
		dev_warn(host->dev, "Failed to set rate to %u\n", ios->clock);
	else
		/*
		 * CLK_MUX_ROUND_NEAREST is enabled for this clock
		 * The actual clock rate is not what we set, but a rounded value
		 * so we should get the rate once again
		 */
		host->bus_hz = clk_get_rate(host->ciu_clk);

	if (phase.valid) {
		clk_set_phase(priv->drive_clk, phase.out_deg);
		clk_set_phase(priv->sample_clk, phase.in_deg);
	} else {
		dev_warn(host->dev,
			 "The phase entry for timing mode %d is missing in device tree.\n",
			 ios->timing);
	}
}

static void dw_mci_hi3798mv310_set_ios(struct dw_mci *host, struct mmc_ios *ios)
{
	u32 val;

	dw_mci_hi3798mv200_set_ios_common(host, ios);

	/* MV310 needs the data-timeout logic fix on every timing transition. */
	val = mci_readl(host, GPIO);
	val |= SDMMC_GPIO_DTO_FIX_ENABLE;
	mci_writel(host, GPIO, val);
}

static void dw_mci_hi3798mv200_set_ios(struct dw_mci *host,
					struct mmc_ios *ios)
{
	struct dw_mci_hi3798mv200_priv *priv = host->priv;

	priv->variant->ops->set_ios(host, ios);
}

static inline int dw_mci_hi3798mv200_enable_tuning(struct dw_mci_slot *slot)
{
	struct dw_mci_hi3798mv200_priv *priv = slot->host->priv;

	return regmap_clear_bits(priv->crg_reg, priv->sap_dll_offset, SAP_DLL_CTRL_DLLMODE);
}

static inline int dw_mci_hi3798mv200_disable_tuning(struct dw_mci_slot *slot)
{
	struct dw_mci_hi3798mv200_priv *priv = slot->host->priv;

	return regmap_set_bits(priv->crg_reg, priv->sap_dll_offset, SAP_DLL_CTRL_DLLMODE);
}

static int dw_mci_hi3798mv200_execute_tuning_mix_mode(struct dw_mci_slot *slot,
					     u32 opcode)
{
	static const int degrees[] = { 0, 45, 90, 135, 180, 225, 270, 315 };
	struct dw_mci *host = slot->host;
	struct dw_mci_hi3798mv200_priv *priv = host->priv;
	int raise_point = -1, fall_point = -1, mid;
	int err, prev_err = -1;
	int found = 0;
	int regval;
	int i;
	int ret;

	if (priv->variant->inherited_ciu)
		return -EOPNOTSUPP;

	ret = dw_mci_hi3798mv200_enable_tuning(slot);
	if (ret < 0)
		return ret;

	for (i = 0; i < ARRAY_SIZE(degrees); i++) {
		ret = clk_set_phase(priv->sample_clk, degrees[i]);
		if (ret)
			goto disable_tuning;
		mci_writel(host, RINTSTS, ALL_INT_CLR);

		/*
		 * HiSilicon implemented a tuning mechanism.
		 * It needs special interaction with the DLL.
		 *
		 * Treat edge(flip) found as an error too.
		 */
		err = mmc_send_tuning(slot->mmc, opcode, NULL);
		regval = mci_readl(host, TUNING_CTRL);
		if (err || (regval & SDMMC_TUNING_FIND_EDGE))
			err = 1;
		else
			found = 1;

		if (i > 0) {
			if (err && !prev_err)
				fall_point = i - 1;
			if (!err && prev_err)
				raise_point = i;
		}

		if (raise_point != -1 && fall_point != -1)
			goto tuning_out;

		prev_err = err;
	}
	if (found)
		goto tuning_out;
	ret = -EINVAL;
	goto disable_tuning;

disable_tuning:
	if (dw_mci_hi3798mv200_disable_tuning(slot))
		dev_err(host->dev, "failed to disable tuning DLL\n");
	mci_writel(host, RINTSTS, ALL_INT_CLR);
	return ret;

tuning_out:
	ret = dw_mci_hi3798mv200_disable_tuning(slot);
	if (ret < 0)
		return ret;

	if (found) {
		if (raise_point == -1)
			raise_point = 0;
		if (fall_point == -1)
			fall_point = ARRAY_SIZE(degrees) - 1;
		if (fall_point < raise_point) {
			if ((raise_point + fall_point) >
			    (ARRAY_SIZE(degrees) - 1))
				mid = fall_point / 2;
			else
				mid = (raise_point + ARRAY_SIZE(degrees) - 1) / 2;
		} else {
			mid = (raise_point + fall_point) / 2;
		}

		/*
		 * We don't care what timing we are tuning for,
		 * simply use the same phase for all timing needs tuning.
		 */
		priv->phase_map.phase[MMC_TIMING_MMC_HS200].in_deg = degrees[mid];
		priv->phase_map.phase[MMC_TIMING_MMC_HS400].in_deg = degrees[mid];
		priv->phase_map.phase[MMC_TIMING_UHS_SDR104].in_deg = degrees[mid];
		ret = clk_set_phase(priv->sample_clk, degrees[mid]);
		if (ret)
			dev_err(host->dev, "failed to select tuned sample phase: %d\n", ret);
		dev_dbg(host->dev, "Tuning clk_sample[%d, %d], set[%d]\n",
			raise_point, fall_point, degrees[mid]);
	} else {
		dev_err(host->dev, "No valid clk_sample shift!\n");
		ret = -EINVAL;
	}

	mci_writel(host, RINTSTS, ALL_INT_CLR);

	return ret;
}

static int dw_mci_hi3798mv200_init(struct dw_mci *host)
{
	struct dw_mci_hi3798mv200_priv *priv;
	struct device_node *np = host->dev->of_node;
	const struct dw_mci_hi3798mv200_variant *variant;

	priv = devm_kzalloc(host->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	variant = device_get_match_data(host->dev);
	priv->variant = variant;
	if (variant->inherited_ciu) {
		host->priv = priv;
		return 0;
	}

	mmc_of_parse_clk_phase(host->dev, &priv->phase_map);

	priv->sample_clk = devm_clk_get(host->dev, "ciu-sample");
	if (IS_ERR(priv->sample_clk))
		return dev_err_probe(host->dev, PTR_ERR(priv->sample_clk),
				     "failed to get ciu-sample clock\n");

	priv->drive_clk = devm_clk_get(host->dev, "ciu-drive");
	if (IS_ERR(priv->drive_clk))
		return dev_err_probe(host->dev, PTR_ERR(priv->drive_clk),
				     "failed to get ciu-drive clock\n");

	priv->crg_reg = syscon_regmap_lookup_by_phandle_args(np, "hisilicon,sap-dll-reg",
							     1, &priv->sap_dll_offset);
	if (IS_ERR(priv->crg_reg))
		return dev_err_probe(host->dev, PTR_ERR(priv->crg_reg),
				     "failed to get CRG reg\n");

	host->priv = priv;
	return 0;
}

static const struct dw_mci_hi3798mv200_ops hi3798mv200_ops = {
	.set_ios = dw_mci_hi3798mv200_set_ios_common,
};

static const struct dw_mci_hi3798mv200_ops hi3798mv310_ops = {
	.set_ios = dw_mci_hi3798mv310_set_ios,
};

static const struct dw_mci_hi3798mv200_variant hi3798mv200_variant = {
	.ops = &hi3798mv200_ops,
};

static const struct dw_mci_hi3798mv200_variant hi3798mv310_variant = {
	.ops = &hi3798mv310_ops,
};

static const struct dw_mci_hi3798mv200_variant gk6323_variant = {
	.ops = &hi3798mv310_ops,
	.inherited_ciu = true,
};

static const struct dw_mci_hi3798mv200_variant gk6323_sd_variant = {
	.ops = &hi3798mv310_ops,
};

static const struct dw_mci_drv_data hi3798mv200_data = {
	.common_caps = MMC_CAP_CMD23,
	.init = dw_mci_hi3798mv200_init,
	.set_ios = dw_mci_hi3798mv200_set_ios,
	.execute_tuning = dw_mci_hi3798mv200_execute_tuning_mix_mode,
};

static const struct of_device_id dw_mci_hi3798mv200_match[] = {
	{ .compatible = "goke,gk6323v100c-dw-mshc", .data = &gk6323_variant },
	{ .compatible = "goke,gk6323v100c-sd-mshc", .data = &gk6323_sd_variant },
	{ .compatible = "hisilicon,hi3798mv200-dw-mshc", .data = &hi3798mv200_variant },
	{ .compatible = "hisilicon,hi3798mv310-dw-mshc", .data = &hi3798mv310_variant },
	{},
};

#define GK6323_CRG40		0xa0
#define GK6323_DLL_DDR		GENMASK(3, 2)
#define GK6323_DLL_ELEMENT	GENMASK(15, 8)
#define GK6323_DLL_TAPS		GENMASK(7, 0)
#define GK6323_PAD_MODE		GENMASK(1, 0)
#define GK6323_PAD_CONFIG	GENMASK(8, 4)
#define GK6323_PAD_CLK		0x30

#define GK6323_PAD_WORDS	16

static const u8 gk6323_pads[] = {
	0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, GK6323_PAD_CLK, 0x38,
};

struct gk6323_emmc {
	struct clk *sample;
	struct clk *drive;
	struct regmap *crg;
	void __iomem *pads;
	u32 saved_pads[GK6323_PAD_WORDS];
	u32 dll;
	u32 boot_phase;
	u32 boot_element;
	bool hs400;
	bool pads_saved;
	bool cmd8_ddr_fallback;
};

static void gk6323_use_high_speed(struct mmc_host *mmc,
				  struct gk6323_emmc *priv, const char *reason)
{
	dev_warn(mmc_dev(mmc), "%s, falling back to 50 MHz high-speed SDR\n", reason);
	mmc->caps2 &= ~(MMC_CAP2_HS400_ES | MMC_CAP2_HS400 | MMC_CAP2_HS200);
	mmc->caps &= ~MMC_CAP_DDR;
	mmc->caps |= MMC_CAP_MMC_HIGHSPEED;
	mmc->f_max = min(mmc->f_max, 50000000U);
	if (priv) {
		priv->hs400 = false;
		priv->boot_element = 0;
	}
}

static int gk6323_emmc_init(struct dw_mci *host)
{
	struct device *dev = host->dev;
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *np = dev->of_node;
	struct gk6323_emmc *priv;
	struct regmap *sys;
	struct resource *res;
	u32 crg, dll, taps, offset, voltage, element;
	int i;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->pads = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(priv->pads))
		return PTR_ERR(priv->pads);
	if (resource_size(res) < 0x40)
		return -EINVAL;
	priv->sample = devm_clk_get(dev, "ciu-sample");
	if (IS_ERR(priv->sample))
		return dev_err_probe(dev, PTR_ERR(priv->sample), "no sample clock\n");
	priv->drive = devm_clk_get(dev, "ciu-drive");
	if (IS_ERR(priv->drive))
		return dev_err_probe(dev, PTR_ERR(priv->drive), "no drive clock\n");
	priv->crg = syscon_regmap_lookup_by_phandle_args(np, "hisilicon,sap-dll-reg",
							 1, &priv->dll);
	if (IS_ERR(priv->crg))
		return PTR_ERR(priv->crg);
	sys = syscon_regmap_lookup_by_phandle_args(np, "hisilicon,io-voltage-reg",
						   1, &offset);
	if (IS_ERR(sys))
		return PTR_ERR(sys);

	host->priv = priv;
	priv->hs400 = device_property_read_bool(dev, "mmc-hs400-1_8v");
	if (!priv->hs400 && !device_property_read_bool(dev, "mmc-hs200-1_8v"))
		return 0;

	/* Leave boot_element zero until the complete handoff is valid.
	 * The slot and its DT capabilities are not available until power-on.
	 */
	for (i = 0; i < ARRAY_SIZE(gk6323_pads); i++) {
		u32 val = readl(priv->pads + gk6323_pads[i]);

		if (FIELD_GET(GK6323_PAD_MODE, val) != 2)
			return 0;
	}

	if (regmap_read(sys, offset, &voltage) || !(voltage & BIT(0)) ||
	    regmap_read(priv->crg, GK6323_CRG40, &crg) ||
	    regmap_read(priv->crg, priv->dll, &dll) ||
	    regmap_read(priv->crg, priv->dll + 4, &taps))
		return 0;

	element = FIELD_GET(GK6323_DLL_ELEMENT, dll);
	if (!(taps & SAP_DLL_LOCKED))
		return 0;
	taps = FIELD_GET(GK6323_DLL_TAPS, taps) / 8;
	if ((crg & (BIT(19) | GENMASK(18, 16) | GENMASK(10, 8))) != BIT(17) ||
	    !(dll & SAP_DLL_CTRL_DLLMODE) || !element || element >= taps)
		return 0;

	priv->boot_phase = FIELD_GET(GENMASK(14, 12), crg) * 45;
	priv->boot_element = element;
	return 0;
}

static void gk6323_set_pads(struct gk6323_emmc *priv, unsigned int timing)
{
	int i;

	/* Keep the mux, pulls and all unrelated pads as set by firmware. */
	for (i = 0; i < ARRAY_SIZE(gk6323_pads); i++) {
		u8 off = gk6323_pads[i];
		u32 val = readl(priv->pads + off);
		u32 config = 0x1d0;

		if (timing == MMC_TIMING_MMC_HS400)
			config = 0xa0;
		else if (timing == MMC_TIMING_MMC_HS200)
			config = off == GK6323_PAD_CLK ? 0x30 : 0x1b0;
		writel((val & ~GK6323_PAD_CONFIG) | config, priv->pads + off);
	}
}

static int gk6323_set_clock(struct dw_mci *host, struct mmc_ios *ios)
{
	struct gk6323_emmc *priv = host->priv;
	struct mmc_host *mmc = host->slot->mmc;
	unsigned int timing = ios->timing;
	unsigned int sample = 315, drive = 135;
	u32 mask = GK6323_DLL_DDR, value = 0;
	unsigned long rate;
	bool fallback_hs = false;
	int ret;

	if (!priv->boot_element) {
		if (mmc->caps2 & (MMC_CAP2_HS200 | MMC_CAP2_HS400))
			gk6323_use_high_speed(mmc, priv, "invalid eMMC boot calibration");
		if (timing == MMC_TIMING_MMC_HS200) {
			timing = MMC_TIMING_MMC_HS;
			fallback_hs = true;
		} else if (timing == MMC_TIMING_MMC_HS400) {
			return -EIO;
		}
	}

	/* Tune at the final data rate and pad strength, as in prepare_hs400. */
	if (timing == MMC_TIMING_MMC_HS200 && priv->hs400)
		timing = MMC_TIMING_MMC_HS400;

retry_timing:
	mask = GK6323_DLL_DDR | GK6323_DLL_ELEMENT | SAP_DLL_CTRL_DLLMODE;
	value = 0;
	sample = 315;
	drive = 135;

	switch (timing) {
	case MMC_TIMING_LEGACY:
		rate = 25000000;
		break;
	case MMC_TIMING_MMC_HS:
		rate = 50000000;
		break;
	case MMC_TIMING_MMC_DDR52:
		/* The core returns through DDR52 when retuning HS400. */
		rate = 50000000;
		drive = 90;
		sample = priv->boot_phase;
		value = FIELD_PREP(GK6323_DLL_DDR, 1);
		break;
	case MMC_TIMING_MMC_HS200:
	case MMC_TIMING_MMC_HS400:
		rate = timing == MMC_TIMING_MMC_HS400 ? 100000000 : 200000000;
		drive = 90;
		sample = priv->boot_phase;
		value = SAP_DLL_CTRL_DLLMODE |
			FIELD_PREP(GK6323_DLL_ELEMENT, priv->boot_element);
		break;
	default:
		return -EINVAL;
	}

	gk6323_set_pads(priv, timing);
	ret = regmap_update_bits(priv->crg, priv->dll, mask, value);
	if (ret)
		return ret;
	ret = clk_set_rate(host->ciu_clk, rate);
	if (ret)
		return ret;
	host->bus_hz = clk_get_rate(host->ciu_clk);
	if (host->bus_hz != rate)
		return -ERANGE;
	if (timing == MMC_TIMING_MMC_HS200 || timing == MMC_TIMING_MMC_HS400) {
		u32 dll_status = 0;

		ret = regmap_read_poll_timeout(priv->crg, priv->dll + 4, dll_status,
					       (dll_status & SAP_DLL_LOCKED) &&
					       FIELD_GET(GK6323_DLL_TAPS, dll_status),
					       10, 5000);
		if (ret) {
			if (ios->timing == MMC_TIMING_MMC_HS400) {
				dev_err(host->dev, "eMMC SAP DLL failed to lock in HS400\n");
				return ret;
			}
			gk6323_use_high_speed(mmc, priv, "eMMC SAP DLL failed to lock");
			timing = MMC_TIMING_MMC_HS;
			fallback_hs = true;
			goto retry_timing;
		}
	}
	ret = clk_set_phase(priv->drive, drive);
	if (ret)
		return ret;
	ret = clk_set_phase(priv->sample, sample);
	if (ret)
		return ret;

	priv->cmd8_ddr_fallback = false;
	value = mci_readl(host, ENABLE_SHIFT) & ~SDMMC_ENABLE_PHASE;
	if (!fallback_hs && ios->timing == MMC_TIMING_MMC_DDR52)
		value |= SDMMC_ENABLE_PHASE;
	mci_writel(host, ENABLE_SHIFT, value);
	value = mci_readl(host, DDR_REG) & ~SDMMC_DDR_HS400;
	if (!fallback_hs && ios->timing == MMC_TIMING_MMC_HS400)
		value |= SDMMC_DDR_HS400;
	mci_writel(host, DDR_REG, value);
	mci_writel(host, CDTHRCTL, SDMMC_SET_THLD(512, SDMMC_CARD_RD_THR_EN |
						  SDMMC_CARD_WR_THR_EN));
	mci_writel(host, GPIO, mci_readl(host, GPIO) | SDMMC_GPIO_DTO_FIX_ENABLE);
	return 0;
}

static int gk6323_switch_voltage(struct mmc_host *mmc, struct mmc_ios *ios)
{
	/* SYSCTRL reports the board voltage. There is no SD LDO on MMC0. */
	return ios->signal_voltage == MMC_SIGNAL_VOLTAGE_180 ? 0 : -EINVAL;
}

static int gk6323_execute_tuning(struct dw_mci_slot *slot, u32 opcode)
{
	struct gk6323_emmc *priv = slot->host->priv;
	int i, ret;

	if (!priv)
		return -EIO;
	if (!priv->boot_element) {
		if (slot->mmc->caps2 & (MMC_CAP2_HS200 | MMC_CAP2_HS400))
			gk6323_use_high_speed(slot->mmc, priv,
					      "invalid eMMC boot calibration");
		return -EAGAIN;
	}

	/* Never accept an inherited tap without checking the tuning pattern. */
	for (i = 0; i < 3; i++) {
		ret = mmc_send_tuning(slot->mmc, opcode, NULL);
		if (ret) {
			gk6323_use_high_speed(slot->mmc, priv, "CMD21 validation failed");
			return -EAGAIN;
		}
	}

	return 0;
}

/*
 * Non-ES eMMC 5.0 HS400 cards (such as Biwin BWCMM0511G08G) do not toggle Data
 * Strobe (DS) during CMD8 (SEND_EXT_CSD) data-out even though DAT[7:0] remains
 * DDR-clocked. Switch DW-MMC temporarily from external DS capture (DDR_REG[31])
 * to internal SAP_DLL DDR capture under host->lock while the card clock is
 * auto-gated idle, and restore HS400 DS capture upon request completion.
 */
static void gk6323_prepare_command(struct dw_mci *host, struct mmc_command *cmd)
{
	struct gk6323_emmc *priv = host->priv;
	struct dw_mci_slot *slot = host->slot;
	struct mmc_host *mmc = slot ? slot->mmc : NULL;
	u32 val;

	if (!priv || !mmc || !cmd || !cmd->data ||
	    cmd->opcode != MMC_SEND_EXT_CSD ||
	    mmc->ios.timing != MMC_TIMING_MMC_HS400 ||
	    mmc->ios.enhanced_strobe ||
	    !(mci_readl(host, DDR_REG) & SDMMC_DDR_HS400))
		return;

	regmap_update_bits(priv->crg, priv->dll, GK6323_DLL_DDR,
			   FIELD_PREP(GK6323_DLL_DDR, 1));
	val = mci_readl(host, DDR_REG) & ~SDMMC_DDR_HS400;
	mci_writel(host, DDR_REG, val);
	val = mci_readl(host, UHS_REG) | (SDMMC_UHS_DDR << slot->id);
	mci_writel(host, UHS_REG, val);
	val = mci_readl(host, ENABLE_SHIFT) | SDMMC_ENABLE_PHASE;
	mci_writel(host, ENABLE_SHIFT, val);
	priv->cmd8_ddr_fallback = true;
}

static void gk6323_complete_request(struct dw_mci *host,
				    struct mmc_request *mrq)
{
	struct gk6323_emmc *priv = host->priv;
	struct dw_mci_slot *slot = host->slot;
	struct mmc_host *mmc = slot ? slot->mmc : NULL;
	u32 val;

	if (!priv || !priv->cmd8_ddr_fallback)
		return;

	priv->cmd8_ddr_fallback = false;
	val = mci_readl(host, ENABLE_SHIFT) & ~SDMMC_ENABLE_PHASE;
	mci_writel(host, ENABLE_SHIFT, val);
	if (slot) {
		val = mci_readl(host, UHS_REG) & ~(SDMMC_UHS_DDR << slot->id);
		mci_writel(host, UHS_REG, val);
	}
	regmap_update_bits(priv->crg, priv->dll, GK6323_DLL_DDR, 0);
	if (mmc && mmc->ios.timing == MMC_TIMING_MMC_HS400) {
		val = mci_readl(host, DDR_REG) | SDMMC_DDR_HS400;
		mci_writel(host, DDR_REG, val);
	}
}

static void gk6323_emmc_hw_reset(struct dw_mci *host)
{
	u32 mask = SDMMC_RST_HWACTIVE << (host->slot ? host->slot->id : 0);
	u32 reset = mci_readl(host, RST_N);

	/* Match factory gkmciv300_hw_reset (0xa07e1670): ~20 us low, 300-1000 us settle. */
	mci_writel(host, RST_N, reset & ~mask);
	udelay(20);
	mci_writel(host, RST_N, reset | mask);
	usleep_range(300, 1000);
}

static const struct dw_mci_drv_data gk6323_emmc_data = {
	.common_caps = MMC_CAP_CMD23 | MMC_CAP_HW_RESET,
	.init = gk6323_emmc_init,
	.set_clock = gk6323_set_clock,
	.switch_voltage = gk6323_switch_voltage,
	.execute_tuning = gk6323_execute_tuning,
	.hw_reset = gk6323_emmc_hw_reset,
	.prepare_command = gk6323_prepare_command,
	.complete_request = gk6323_complete_request,
	.fixed_threshold = true,
	.hs400_no_ddr = true,
};

static int gk6323_sd_init(struct dw_mci *host)
{
	struct dw_mci_hi3798mv200_priv *priv;
	int ret;

	ret = dw_mci_hi3798mv200_init(host);
	if (ret)
		return ret;

	priv = host->priv;
	if (device_property_present(host->dev, "pinctrl-names")) {
		priv->pinctrl = devm_pinctrl_get(host->dev);
		if (IS_ERR(priv->pinctrl))
			return dev_err_probe(host->dev, PTR_ERR(priv->pinctrl),
					     "cannot acquire SD pads\n");
	}

	return 0;
}

static int gk6323_sd_select_pads(struct dw_mci_hi3798mv200_priv *priv, unsigned int timing)
{
	static const char * const names[] = {
		[MMC_TIMING_UHS_SDR12] = "sdr12",
		[MMC_TIMING_UHS_SDR25] = "sdr25",
		[MMC_TIMING_UHS_SDR50] = "sdr50",
		[MMC_TIMING_UHS_SDR104] = "sdr104",
		[MMC_TIMING_UHS_DDR50] = "ddr50",
	};
	const char *name = PINCTRL_STATE_DEFAULT;
	struct pinctrl_state *state;

	if (!priv->pinctrl)
		return 0;
	if (timing < ARRAY_SIZE(names) && names[timing])
		name = names[timing];
	state = pinctrl_lookup_state(priv->pinctrl, name);
	if (IS_ERR(state))
		return PTR_ERR(state);

	return pinctrl_select_state(priv->pinctrl, state);
}

/* Called with the card clock stopped, before DW MMC computes CLKDIV. */
static int gk6323_sd_set_clock(struct dw_mci *host, struct mmc_ios *ios)
{
	struct dw_mci_hi3798mv200_priv *priv = host->priv;
	struct mmc_clk_phase phase = priv->phase_map.phase[ios->timing];
	bool ddr = ios->timing == MMC_TIMING_UHS_DDR50;
	long rate;
	u32 val;
	int ret;

	/*
	 * Even the fastest minimum source (50 MHz) fits the 8-bit
	 * divide-by-2N field at 100 kHz. A boot-time 200 MHz source
	 * would need a divider of 1000.
	 */
	rate = clk_round_rate(host->ciu_clk, ios->clock);
	if (rate < 0)
		return rate;
	if (!rate || rate > (u64)ios->clock * 2 * U8_MAX)
		return -ERANGE;

	ret = clk_set_rate(host->ciu_clk, rate);
	if (ret)
		return ret;
	host->bus_hz = clk_get_rate(host->ciu_clk);

	ret = gk6323_sd_select_pads(priv, ios->timing);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->crg_reg, priv->sap_dll_offset, GK6323_DLL_DDR,
				 ddr ? FIELD_PREP(GK6323_DLL_DDR, 1) : 0);
	if (ret)
		return ret;
	if (phase.valid) {
		ret = clk_set_phase(priv->drive_clk, phase.out_deg);
		if (ret)
			return ret;
		ret = clk_set_phase(priv->sample_clk, phase.in_deg);
		if (ret)
			return ret;
	}

	val = mci_readl(host, ENABLE_SHIFT) & ~SDMMC_ENABLE_PHASE;
	mci_writel(host, ENABLE_SHIFT, ddr ? val | SDMMC_ENABLE_PHASE : val);
	mci_writel(host, GPIO, mci_readl(host, GPIO) | SDMMC_GPIO_DTO_FIX_ENABLE);
	return 0;
}

static const struct dw_mci_drv_data gk6323_sd_data = {
	.common_caps = MMC_CAP_CMD23,
	.init = gk6323_sd_init,
	.set_clock = gk6323_sd_set_clock,
	.execute_tuning = dw_mci_hi3798mv200_execute_tuning_mix_mode,
};

static int gk6323_emmc_suspend(struct device *dev)
{
	struct dw_mci *host = dev_get_drvdata(dev);
	unsigned int i;

	if (host->drv_data != &gk6323_emmc_data &&
	    host->drv_data != &gk6323_sd_data)
		return 0;

	/* The core allows missing clocks at probe, but resume needs both. */
	if (IS_ERR(host->biu_clk) || IS_ERR(host->ciu_clk))
		return -ENODEV;

	if (host->drv_data == &gk6323_emmc_data && host->priv) {
		struct gk6323_emmc *priv = host->priv;

		/* Save the full 0x00..0x3c IOShare eMMC window (incl. RST/DS). */
		for (i = 0; i < GK6323_PAD_WORDS; i++)
			priv->saved_pads[i] = readl(priv->pads + i * 4);
		priv->pads_saved = true;
	}

	return dw_mci_runtime_suspend(dev);
}

static int gk6323_emmc_resume(struct device *dev)
{
	struct dw_mci *host = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	if (host->drv_data != &gk6323_emmc_data &&
	    host->drv_data != &gk6323_sd_data)
		return 0;

	if (host->drv_data == &gk6323_emmc_data && host->priv) {
		struct gk6323_emmc *priv = host->priv;

		if (priv->pads_saved) {
			for (i = 0; i < GK6323_PAD_WORDS; i++)
				writel(priv->saved_pads[i], priv->pads + i * 4);
			priv->pads_saved = false;
		}
	}

	ret = dw_mci_runtime_resume(dev);
	if (!ret && host->drv_data == &gk6323_sd_data)
		mci_writel(host, GPIO,
			   mci_readl(host, GPIO) | SDMMC_GPIO_DTO_FIX_ENABLE);
	if (!ret && host->drv_data == &gk6323_emmc_data) {
		u32 rst = mci_readl(host, RST_N);

		mci_writel(host, CDTHRCTL,
			   SDMMC_SET_THLD(512, SDMMC_CARD_RD_THR_EN |
					       SDMMC_CARD_WR_THR_EN));
		mci_writel(host, GPIO,
			   mci_readl(host, GPIO) | SDMMC_GPIO_DTO_FIX_ENABLE);
		if (!(rst & BIT(0))) {
			mci_writel(host, RST_N, rst | BIT(0));
			usleep_range(200, 300);
		}
	}
	if (!ret && host->slot && host->slot->mmc)
		mmc_retune_needed(host->slot->mmc);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gk6323_emmc_pm_ops, gk6323_emmc_suspend, gk6323_emmc_resume);

static int dw_mci_hi3798mv200_probe(struct platform_device *pdev)
{
	if (device_get_match_data(&pdev->dev) == &gk6323_sd_variant)
		return dw_mci_pltfm_register(pdev, &gk6323_sd_data);

	/* Old one-resource DTs retain the inherited CIU. */
	if (device_get_match_data(&pdev->dev) == &gk6323_variant &&
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return dw_mci_pltfm_register(pdev, &gk6323_emmc_data);

	return dw_mci_pltfm_register(pdev, &hi3798mv200_data);
}

static void dw_mci_hi3798mv200_remove(struct platform_device *pdev)
{
	dw_mci_pltfm_remove(pdev);
}

static void gk6323_emmc_shutdown(struct platform_device *pdev)
{
	struct dw_mci *host = platform_get_drvdata(pdev);
	struct dw_mci_slot *slot;
	struct mmc_host *mmc;
	struct mmc_card *card;
	u32 mask, reset;

	if (!host || host->drv_data != &gk6323_emmc_data || !host->slot ||
	    (system_state != SYSTEM_RESTART &&
	     system_state != SYSTEM_POWER_OFF &&
	     system_state != SYSTEM_HALT))
		return;

	slot = host->slot;
	mmc = slot->mmc;
	card = mmc->card;
	if (!card || card->type != MMC_TYPE_MMC ||
	    card->ext_csd.rst_n_function != 1 ||
	    mmc->ios.power_mode != MMC_POWER_OFF || mmc->ios.clock ||
	    mmc->ongoing_mrq || host->mrq || slot->mrq)
		return;

	mask = SDMMC_RST_HWACTIVE << slot->id;
	if ((mci_readl(host, PWREN) & mask) ||
	    (mci_readl(host, CLKENA) & mask) ||
	    (mci_readl(host, STATUS) & (SDMMC_STATUS_BUSY | SDMMC_STATUS_DMA_REQ)) ||
	    (mci_readl(host, CMD) & SDMMC_CMD_START))
		return;

	/*
	 * Hold hardware RST_N asserted across warm WDT0 reset so an eMMC card
	 * left in EXT_CSD_POWER_OFF_LONG wakes cleanly for BootROM CMD0/CMD1.
	 */
	reset = mci_readl(host, RST_N);
	if (reset & mask) {
		mci_writel(host, RST_N, reset & ~mask);
		udelay(10);
	}
}

MODULE_DEVICE_TABLE(of, dw_mci_hi3798mv200_match);
static struct platform_driver dw_mci_hi3798mv200_driver = {
	.probe = dw_mci_hi3798mv200_probe,
	.remove = dw_mci_hi3798mv200_remove,
	.shutdown = gk6323_emmc_shutdown,
	.driver = {
		.name = "dwmmc_hi3798mv200",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&gk6323_emmc_pm_ops),
		.of_match_table = dw_mci_hi3798mv200_match,
	},
};
module_platform_driver(dw_mci_hi3798mv200_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798MV200/MV310 Specific DW-MSHC Driver Extension");
MODULE_LICENSE("GPL");
