// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon FESTA internal Fast Ethernet PHY driver.
 *
 * Matches PHY revisions by MDIO PHY ID and applies internal patch tables.
 */
#include <linux/delay.h>
#include <linux/ethtool.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/phy.h>
#include <linux/sched.h>

#define FESTA_V330_ID		0x20669853
#define FESTA_S28V112_ID		0x20669900
#define FESTA_EXP_DATA		0x1d
#define FESTA_EXP_ADDR		0x1e
#define FESTA_ED_TIME		0x3160

/* FESTA S28V112 Wake-on-LAN expanded registers (page 0x1f00). */
#define FESTA_WOL_CTRL		0x1f00
#define  FESTA_WOL_MAGIC_EN	BIT(1)
#define  FESTA_WOL_FILTER_EN	BIT(2)
#define  FESTA_WOL_IRQ_EN	BIT(3)
#define  FESTA_WOL_MAGIC_CLR	BIT(4)
#define  FESTA_WOL_FILTER_CLR	BIT(6)
#define FESTA_WOL_UCAST_CTRL	0x1f01
#define  FESTA_WOL_UCAST_EN	BIT(1)
#define FESTA_WOL_FLT_MASK(i)	(0x1f04 + (i) * 4)
#define FESTA_WOL_FLT_CTRL(i)	(0x1f14 + (i))
#define  FESTA_WOL_FLT_EN	BIT(0)
#define  FESTA_WOL_FLT_TYPE	BIT(4)
#define FESTA_WOL_FLT_OFF(i)	(0x1f18 + (i))
#define FESTA_WOL_FLT_CRC(i)	(0x1f1c + (i) * 2)
#define FESTA_WOL_MAC_TOP	0x1f29

#define FESTA_WOL_SUPPORTED	(WAKE_UCAST | WAKE_BCAST | WAKE_ARP | WAKE_MAGIC)

struct festa_wol_filter {
	u8 type;
	u8 offset;
	u8 mask[4];
	u16 crc;
};

static const struct festa_wol_filter festa_bcast_filter = {
	.type = 0,
	.offset = 0x00,
	.mask = { 0x3f, 0x00, 0x00, 0x00 },
	.crc = 0x8029,
};

static const struct festa_wol_filter festa_arp_filter = {
	.type = 0,
	.offset = 0x0c,
	.mask = { 0x03, 0x00, 0x00, 0x00 },
	.crc = 0x614e,
};

static const u16 festa_v330_patch[] = {
#include "hisilicon-festa-v330.h"
};

static const u16 festa_s28v112_patch[] = {
#include "hisilicon-festa-s28v112.h"
};

static_assert(ARRAY_SIZE(festa_v330_patch) % 2 == 0);
static_assert(ARRAY_SIZE(festa_s28v112_patch) % 2 == 0);

static int festa_exp_read(struct phy_device *phydev, u16 reg)
{
	int ret;

	ret = __phy_write(phydev, FESTA_EXP_ADDR, reg);
	if (ret)
		return ret;
	return __phy_read(phydev, FESTA_EXP_DATA);
}

static int festa_exp_write(struct phy_device *phydev, u16 reg, u16 value)
{
	int ret;

	ret = __phy_write(phydev, FESTA_EXP_ADDR, reg);
	if (ret)
		return ret;
	return __phy_write(phydev, FESTA_EXP_DATA, value);
}

static int festa_load_patch(struct phy_device *phydev, const u16 *patch,
			    unsigned int count)
{
	int bmcr, ret, restore;
	unsigned int i;

	phy_lock_mdio_bus(phydev);
	bmcr = __phy_read(phydev, MII_BMCR);
	if (bmcr < 0) {
		ret = bmcr;
		goto unlock;
	}
	ret = __phy_write(phydev, MII_BMCR, bmcr | BMCR_PDOWN);
	if (ret)
		goto unlock;
	for (i = 0; i < count; i += 2) {
		ret = festa_exp_write(phydev, patch[i], patch[i + 1]);
		if (ret)
			break;
		cond_resched();
	}
	/* Leave power-down even on an upload error, without hiding that error. */
	restore = __phy_write(phydev, MII_BMCR, bmcr & ~(BMCR_PDOWN | BMCR_ISOLATE));
	if (!ret)
		ret = restore;
unlock:
	phy_unlock_mdio_bus(phydev);
	return ret;
}

static int festa_v330_config_init(struct phy_device *phydev)
{
	return festa_load_patch(phydev, festa_v330_patch,
				ARRAY_SIZE(festa_v330_patch));
}

static int festa_s28v112_config_init(struct phy_device *phydev)
{
	int ret;

	ret = festa_load_patch(phydev, festa_s28v112_patch,
			       ARRAY_SIZE(festa_s28v112_patch));
	if (ret)
		return ret;
	/* BSP phy.h:27-31 and phy.c:304: default ED timeout is 8 minutes. */
	phy_lock_mdio_bus(phydev);
	ret = festa_exp_write(phydev, FESTA_ED_TIME, (8 * 60 * 4 / 10) - 1);
	phy_unlock_mdio_bus(phydev);
	return ret;
}

static int festa_s28v112_write_mac(struct phy_device *phydev, const u8 *mac)
{
	int i, ret;

	for (i = 0; i < ETH_ALEN; i++) {
		ret = festa_exp_write(phydev, FESTA_WOL_MAC_TOP - i, mac[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int festa_s28v112_set_filter(struct phy_device *phydev, unsigned int idx,
				    const struct festa_wol_filter *flt)
{
	int i, val, ret;

	ret = festa_exp_write(phydev, FESTA_WOL_FLT_OFF(idx), flt->offset);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(flt->mask); i++) {
		ret = festa_exp_write(phydev, FESTA_WOL_FLT_MASK(idx) + i,
				      flt->mask[i]);
		if (ret)
			return ret;
	}
	ret = festa_exp_write(phydev, FESTA_WOL_FLT_CRC(idx), flt->crc & 0xff);
	if (ret)
		return ret;
	ret = festa_exp_write(phydev, FESTA_WOL_FLT_CRC(idx) + 1, flt->crc >> 8);
	if (ret)
		return ret;
	val = festa_exp_read(phydev, FESTA_WOL_FLT_CTRL(idx));
	if (val < 0)
		return val;
	val &= ~FESTA_WOL_FLT_TYPE;
	if (flt->type)
		val |= FESTA_WOL_FLT_TYPE;
	val |= FESTA_WOL_FLT_EN;
	return festa_exp_write(phydev, FESTA_WOL_FLT_CTRL(idx), val);
}

static void festa_s28v112_get_wol(struct phy_device *phydev,
				  struct ethtool_wolinfo *wol)
{
	int val;

	wol->supported = FESTA_WOL_SUPPORTED;
	wol->wolopts = 0;

	phy_lock_mdio_bus(phydev);
	val = festa_exp_read(phydev, FESTA_WOL_UCAST_CTRL);
	if (val > 0 && (val & FESTA_WOL_UCAST_EN))
		wol->wolopts |= WAKE_UCAST;
	val = festa_exp_read(phydev, FESTA_WOL_CTRL);
	if (val > 0 && (val & FESTA_WOL_MAGIC_EN))
		wol->wolopts |= WAKE_MAGIC;
	val = festa_exp_read(phydev, FESTA_WOL_FLT_CTRL(0));
	if (val > 0 && (val & FESTA_WOL_FLT_EN))
		wol->wolopts |= WAKE_BCAST;
	val = festa_exp_read(phydev, FESTA_WOL_FLT_CTRL(1));
	if (val > 0 && (val & FESTA_WOL_FLT_EN))
		wol->wolopts |= WAKE_ARP;
	phy_unlock_mdio_bus(phydev);
}

static int festa_s28v112_set_wol(struct phy_device *phydev,
				 struct ethtool_wolinfo *wol)
{
	struct net_device *ndev = phydev->attached_dev;
	int ctrl, val, ret = 0;

	if (!ndev)
		return -ENODEV;
	if (wol->wolopts & ~FESTA_WOL_SUPPORTED)
		return -EOPNOTSUPP;

	phy_lock_mdio_bus(phydev);
	ctrl = festa_exp_read(phydev, FESTA_WOL_CTRL);
	if (ctrl < 0) {
		ret = ctrl;
		goto unlock;
	}

	if (wol->wolopts & WAKE_MAGIC) {
		ret = festa_s28v112_write_mac(phydev, ndev->dev_addr);
		if (ret)
			goto unlock;
		ctrl |= FESTA_WOL_MAGIC_EN | FESTA_WOL_IRQ_EN | FESTA_WOL_MAGIC_CLR;
	} else {
		ctrl &= ~FESTA_WOL_MAGIC_EN;
	}

	if (wol->wolopts & WAKE_UCAST) {
		ret = festa_s28v112_write_mac(phydev, ndev->dev_addr);
		if (ret)
			goto unlock;
		val = festa_exp_read(phydev, FESTA_WOL_UCAST_CTRL);
		if (val < 0) {
			ret = val;
			goto unlock;
		}
		ret = festa_exp_write(phydev, FESTA_WOL_UCAST_CTRL,
				      val | FESTA_WOL_UCAST_EN);
		if (ret)
			goto unlock;
		ctrl |= FESTA_WOL_FILTER_EN | FESTA_WOL_IRQ_EN | FESTA_WOL_FILTER_CLR;
	} else {
		val = festa_exp_read(phydev, FESTA_WOL_UCAST_CTRL);
		if (val < 0) {
			ret = val;
			goto unlock;
		}
		ret = festa_exp_write(phydev, FESTA_WOL_UCAST_CTRL,
				      val & ~FESTA_WOL_UCAST_EN);
		if (ret)
			goto unlock;
	}

	if (wol->wolopts & WAKE_BCAST) {
		ret = festa_s28v112_set_filter(phydev, 0, &festa_bcast_filter);
		if (ret)
			goto unlock;
		ctrl |= FESTA_WOL_FILTER_EN | FESTA_WOL_IRQ_EN | FESTA_WOL_FILTER_CLR;
	} else {
		val = festa_exp_read(phydev, FESTA_WOL_FLT_CTRL(0));
		if (val < 0) {
			ret = val;
			goto unlock;
		}
		ret = festa_exp_write(phydev, FESTA_WOL_FLT_CTRL(0),
				      val & ~FESTA_WOL_FLT_EN);
		if (ret)
			goto unlock;
	}

	if (wol->wolopts & WAKE_ARP) {
		ret = festa_s28v112_set_filter(phydev, 1, &festa_arp_filter);
		if (ret)
			goto unlock;
		ctrl |= FESTA_WOL_FILTER_EN | FESTA_WOL_IRQ_EN | FESTA_WOL_FILTER_CLR;
	} else {
		val = festa_exp_read(phydev, FESTA_WOL_FLT_CTRL(1));
		if (val < 0) {
			ret = val;
			goto unlock;
		}
		ret = festa_exp_write(phydev, FESTA_WOL_FLT_CTRL(1),
				      val & ~FESTA_WOL_FLT_EN);
		if (ret)
			goto unlock;
	}

	if (!(wol->wolopts & (WAKE_UCAST | WAKE_BCAST | WAKE_ARP)))
		ctrl &= ~FESTA_WOL_FILTER_EN;
	if (!wol->wolopts) {
		ctrl &= ~FESTA_WOL_IRQ_EN;
		ctrl |= FESTA_WOL_MAGIC_CLR | FESTA_WOL_FILTER_CLR;
	}

	ret = festa_exp_write(phydev, FESTA_WOL_CTRL, ctrl);
unlock:
	phy_unlock_mdio_bus(phydev);
	return ret;
}

static int festa_s28v112_suspend(struct phy_device *phydev)
{
	int ctrl;

	phy_lock_mdio_bus(phydev);
	ctrl = festa_exp_read(phydev, FESTA_WOL_CTRL);
	phy_unlock_mdio_bus(phydev);
	if (ctrl > 0 && (ctrl & FESTA_WOL_IRQ_EN))
		return 0;

	return genphy_suspend(phydev);
}

static int festa_s28v112_resume(struct phy_device *phydev)
{
	return genphy_resume(phydev);
}

static int festa_s28v112_read_status(struct phy_device *phydev)
{
	int bmcr;

	bmcr = phy_read(phydev, MII_BMCR);
	if (bmcr < 0)
		return bmcr;
	if (bmcr & BMCR_ISOLATE) {
		int ret;

		phydev_warn(phydev, "FESTA PHY isolated (BMCR=%#x), recovering\n",
			    bmcr);
		ret = phy_write(phydev, MII_BMCR,
				bmcr & ~(BMCR_ISOLATE | BMCR_PDOWN));
		if (ret < 0)
			return ret;
		usleep_range(1000, 2000);
		bmcr = phy_read(phydev, MII_BMCR);
		if (bmcr < 0)
			return bmcr;
		if (bmcr & BMCR_ISOLATE) {
			ret = festa_s28v112_config_init(phydev);
			if (ret < 0)
				return ret;
		}
		if (phydev->autoneg == AUTONEG_ENABLE) {
			ret = genphy_restart_aneg(phydev);
			if (ret < 0)
				return ret;
		}
	}
	return genphy_read_status(phydev);
}

static struct phy_driver festa_drivers[] = {
	{
		PHY_ID_MATCH_MODEL(FESTA_V330_ID),
		.name = "HiSilicon FESTA v330",
		.flags = PHY_IS_INTERNAL,
		.config_init = festa_v330_config_init,
		.suspend = genphy_suspend,
		.resume = genphy_resume,
		.read_mmd = genphy_read_mmd_unsupported,
		.write_mmd = genphy_write_mmd_unsupported,
	}, {
		PHY_ID_MATCH_MODEL(FESTA_S28V112_ID),
		.name = "HiSilicon FESTA S28V112",
		.flags = PHY_IS_INTERNAL,
		.config_init = festa_s28v112_config_init,
		.read_status = festa_s28v112_read_status,
		.get_wol = festa_s28v112_get_wol,
		.set_wol = festa_s28v112_set_wol,
		.suspend = festa_s28v112_suspend,
		.resume = festa_s28v112_resume,
		.read_mmd = genphy_read_mmd_unsupported,
		.write_mmd = genphy_write_mmd_unsupported,
	},
};
module_phy_driver(festa_drivers);

static const struct mdio_device_id __maybe_unused festa_ids[] = {
	{ PHY_ID_MATCH_MODEL(FESTA_V330_ID) },
	{ PHY_ID_MATCH_MODEL(FESTA_S28V112_ID) },
	{ }
};
MODULE_DEVICE_TABLE(mdio, festa_ids);

MODULE_DESCRIPTION("HiSilicon FESTA internal Ethernet PHY driver");
MODULE_LICENSE("GPL");
