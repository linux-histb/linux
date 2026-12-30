// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * HiSilicon Hi3798MV310 and Goke GK6323V100C USB 2.0 PHY driver.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/soc/hisilicon/gk6323-pmoc.h>
#include <linux/soc/hisilicon/gk6323-usb2-role.h>
#include <linux/suspend.h>
#include <linux/reset.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#include "gk6323-usb2-role-sm.h"

#define MV310_USB2_PORTS		3
#define MV310_USB2_PORT_STRIDE	0x400
#define MV310_USB2_PHY_CLK	0x18
#define MV310_PERI_USB_CTRL	0x12c
#define GK6323_PERI_USB_WAKEUP		0xb4
#define GK6323_USB_WAKEUP_MASK		GENMASK(2, 0)
#define MV310_USB_WORD_IF	BIT(0)
#define MV310_USB_INCR16	BIT(9)

/* Both reference clocks precede the eight controller clocks. */
enum mv310_usb2_clock {
	MV310_CLK_REF,
	MV310_CLK_REF2,
	MV310_CLK_BUS,
	MV310_CLK_OHCI48,
	MV310_CLK_OHCI12,
	MV310_CLK_OTG_UTMI,
	MV310_CLK_HOST_PHY,
	MV310_CLK_UTMI0,
	MV310_CLK_UTMI1,
	MV310_CLK_UTMI2,
	MV310_NUM_CLOCKS,
};

enum mv310_usb2_reset {
	MV310_RST_BUS,
	MV310_RST_UTMI0,
	MV310_RST_UTMI1,
	MV310_RST_UTMI2,
	MV310_RST_HOST_PHY,
	MV310_RST_OTG_PHY,
	MV310_RST_PORT0,
	MV310_RST_PORT1,
	MV310_RST_PORT2,
	MV310_RST_POR,
	MV310_RST_POR2,
	MV310_RST_TEST,
	MV310_RST_TEST2,
	MV310_NUM_RESETS,
};

#define MV310_CTRL_CLOCKS	(MV310_NUM_CLOCKS - MV310_CLK_BUS)
#define MV310_CTRL_RESETS	(MV310_RST_OTG_PHY + 1)
#define MV310_PHY_RESETS		(MV310_RST_TEST - MV310_RST_PORT0)
#define MV310_REF_CLOCKS		MV310_CLK_BUS

struct mv310_usb2_phy;

struct mv310_usb2_port {
	struct mv310_usb2_phy *priv;
	struct phy *phy;
	bool initialized;
	bool powered;
};

struct mv310_usb2_phy {
	struct device *dev;
	void __iomem *base;
	void __iomem *base2;
	struct regmap *peripheral;
	struct clk_bulk_data clocks[MV310_NUM_CLOCKS];
	struct reset_control_bulk_data resets[MV310_NUM_RESETS];
	struct mutex lock;
	unsigned int initialized_ports;
	unsigned int powered_ports;
	struct mv310_usb2_port ports[MV310_USB2_PORTS];
};

static void mv310_usb2_configure(struct mv310_usb2_phy *priv)
{
	static const struct {
		u8 offset;
		u8 pair_value;
		u8 port2_value;
	} settings[] = {
		{ 0x08, 0x5c, 0x5c },
		{ 0x00, 0x1c, 0x1c },
		{ 0x14, 0x84, 0x84 },
		{ 0x10, 0xd7, 0xd7 },
		{ 0x7c, 0x68, 0xe8 },
	};
	int i;

	/* The two-port block has only one clock-register write, at port 0. */
	writel(0x5, priv->base + MV310_USB2_PHY_CLK);
	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		writel(settings[i].pair_value, priv->base + settings[i].offset);
		writel(settings[i].pair_value, priv->base + MV310_USB2_PORT_STRIDE +
		       settings[i].offset);
		udelay(20);
	}

	writel(0x5, priv->base2 + MV310_USB2_PHY_CLK);
	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		writel(settings[i].port2_value, priv->base2 + settings[i].offset);
		udelay(20);
	}
}

static int mv310_usb2_start(struct mv310_usb2_phy *priv)
{
	int ret, cleanup_ret;

	ret = reset_control_bulk_assert(MV310_CTRL_RESETS, priv->resets);
	if (ret)
		return ret;
	udelay(200);

	ret = reset_control_bulk_assert(MV310_PHY_RESETS,
				       &priv->resets[MV310_RST_PORT0]);
	if (ret)
		return ret;
	udelay(200);

	/* MV310 ASIC interface setup; this register is not part of the CRG. */
	ret = regmap_update_bits(priv->peripheral, MV310_PERI_USB_CTRL,
				 MV310_USB_WORD_IF | MV310_USB_INCR16, 0);
	if (ret)
		return ret;
	udelay(100);

	ret = clk_bulk_enable(MV310_REF_CLOCKS, priv->clocks);
	if (ret)
		return ret;
	udelay(300);

	ret = reset_control_bulk_deassert(2, &priv->resets[MV310_RST_POR]);
	if (ret)
		goto err_reset;
	udelay(500);

	ret = reset_control_bulk_deassert(2, &priv->resets[MV310_RST_TEST]);
	if (ret)
		goto err_reset;
	udelay(200);

	mv310_usb2_configure(priv);

	ret = reset_control_bulk_deassert(MV310_USB2_PORTS,
					 &priv->resets[MV310_RST_PORT0]);
	if (ret)
		goto err_reset;
	usleep_range(2000, 2100);

	ret = clk_bulk_enable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
	if (ret)
		goto err_reset;
	udelay(200);

	ret = reset_control_bulk_deassert(MV310_CTRL_RESETS, priv->resets);
	if (ret)
		goto err_disable_clocks;
	udelay(200);

	return 0;

err_disable_clocks:
	clk_bulk_disable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
err_reset:
	/* No consumer is active yet; leave controller, ports and POR in reset. */
	cleanup_ret = reset_control_bulk_assert(MV310_RST_TEST, priv->resets);
	if (cleanup_ret)
		dev_err(priv->dev, "failed to reset USB2 after power-on error: %d\n",
			cleanup_ret);
	udelay(100);
	clk_bulk_disable(MV310_REF_CLOCKS, priv->clocks);
	return ret;
}

static int mv310_usb2_stop(struct mv310_usb2_phy *priv)
{
	int ret, cleanup_ret;

	/* The vendor shutdown leaves the OTG PHY system reset unchanged. */
	ret = reset_control_bulk_assert(MV310_RST_OTG_PHY, priv->resets);
	if (ret)
		return ret;
	udelay(200);

	ret = reset_control_bulk_assert(MV310_PHY_RESETS,
				       &priv->resets[MV310_RST_PORT0]);
	if (ret)
		goto err_release_controller;
	udelay(100);

	/* Gate release is the generic-PHY lifecycle, not U-Boot's stop policy. */
	clk_bulk_disable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
	clk_bulk_disable(MV310_REF_CLOCKS, priv->clocks);
	return 0;

err_release_controller:
	cleanup_ret = reset_control_bulk_deassert(MV310_RST_OTG_PHY, priv->resets);
	if (cleanup_ret)
		dev_err(priv->dev, "failed to restore USB2 controller: %d\n",
			cleanup_ret);
	udelay(200);
	return ret;
}

static int mv310_usb2_init(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (!priv->initialized_ports) {
		ret = clk_bulk_prepare(MV310_NUM_CLOCKS, priv->clocks);
		if (ret)
			goto out;
	}
	priv->initialized_ports++;
	port->initialized = true;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_exit(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (port->powered) {
		ret = -EBUSY;
		goto out;
	}
	port->initialized = false;
	if (!--priv->initialized_ports)
		clk_bulk_unprepare(MV310_NUM_CLOCKS, priv->clocks);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_power_on(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (!port->initialized) {
		ret = -EINVAL;
		goto out;
	}
	if (!priv->powered_ports) {
		ret = mv310_usb2_start(priv);
		if (ret)
			goto out;
	}
	priv->powered_ports++;
	port->powered = true;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_power_off(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (priv->powered_ports == 1) {
		ret = mv310_usb2_stop(priv);
		if (ret)
			goto out;
	}
	priv->powered_ports--;
	port->powered = false;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct phy_ops mv310_usb2_ops = {
	.init = mv310_usb2_init,
	.exit = mv310_usb2_exit,
	.power_on = mv310_usb2_power_on,
	.power_off = mv310_usb2_power_off,
	.owner = THIS_MODULE,
};

static struct phy *mv310_usb2_xlate(struct device *dev,
				   const struct of_phandle_args *args)
{
	struct mv310_usb2_phy *priv = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= MV310_USB2_PORTS)
		return ERR_PTR(-EINVAL);

	return priv->ports[args->args[0]].phy;
}

static int mv310_usb2_probe(struct platform_device *pdev)
{
	static const char * const clock_names[] = {
		"ref", "ref2", "bus", "ohci48", "ohci12", "otg-utmi",
		"host-phy", "utmi0", "utmi1", "utmi2",
	};
	static const char * const reset_names[] = {
		"bus", "utmi0", "utmi1", "utmi2", "host-phy", "otg-phy",
		"port0", "port1", "port2", "por", "por2", "phy-test", "phy-test2",
	};
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct mv310_usb2_phy *priv;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->base = devm_platform_ioremap_resource_byname(pdev, "phy01");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->base2 = devm_platform_ioremap_resource_byname(pdev, "phy2");
	if (IS_ERR(priv->base2))
		return PTR_ERR(priv->base2);

	priv->peripheral = syscon_regmap_lookup_by_phandle(dev->of_node,
						"hisilicon,peripheral-syscon");
	if (IS_ERR(priv->peripheral))
		return dev_err_probe(dev, PTR_ERR(priv->peripheral),
				     "failed to get peripheral syscon\n");

	for (i = 0; i < MV310_NUM_CLOCKS; i++)
		priv->clocks[i].id = clock_names[i];
	ret = devm_clk_bulk_get(dev, MV310_NUM_CLOCKS, priv->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	for (i = 0; i < MV310_NUM_RESETS; i++)
		priv->resets[i].id = reset_names[i];
	ret = devm_reset_control_bulk_get_exclusive(dev, MV310_NUM_RESETS,
						  priv->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get resets\n");

	mutex_init(&priv->lock);
	platform_set_drvdata(pdev, priv);

	for (i = 0; i < MV310_USB2_PORTS; i++) {
		struct mv310_usb2_port *port = &priv->ports[i];

		port->priv = priv;
		port->phy = devm_phy_create(dev, dev->of_node, &mv310_usb2_ops);
		if (IS_ERR(port->phy))
			return dev_err_probe(dev, PTR_ERR(port->phy),
					     "failed to create PHY %d\n", i);
		phy_set_drvdata(port->phy, port);
	}

	provider = devm_of_phy_provider_register(dev, mv310_usb2_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

/* GK6323 has the same CRG offsets but different analog register windows. */
#define GK6323_USB2_DEVICE	BIT(28)
#define GK6323_USB2_CTRL	0xb8
#define GK6323_USB2_PHY		0xbc
#define GK6323_USB2_GATES	GENMASK(7, 0)
#define GK6323_USB2_HOST_GATES	(BIT(0) | GENMASK(6, 3))
#define GK6323_USB2_CTRL_RESET	GENMASK(17, 12)
#define GK6323_USB2_PORT_RESET	GENMASK(10, 8)
#define GK6323_USB2_POR		(BIT(4) | BIT(6))
#define GK6323_USB2_REF		(BIT(0) | BIT(2))
#define GK6323_USB2_TEST_RESET	(BIT(15) | BIT(16))

#define GK6323_OHCI_BASE		0xf9880000
#define GK6323_EHCI_BASE		0xf9890000

struct gk6323_usb2_phy {
	struct mutex lock;
	spinlock_t role_lock;	/* USB activity is also reported in IRQ context. */
	struct delayed_work auto_role_work;
	struct regmap *crg;
	struct regmap *peripheral;
	void __iomem *ports[3];
	struct device *dev;
	u32 wakeup_mask;
	unsigned long wake_ports;
	enum gk6323_usb2_power_state pwr_state;
	enum gk6323_usb2_role_mode role_mode;
	enum gk6323_usb2_role_sample role_sample;
	unsigned long role_activity;
	bool has_role_switch;
	bool saved_device_role;
	bool role_disconnect;
};

static void gk6323_usb2_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void gk6323_usb2_configure(struct gk6323_usb2_phy *priv)
{
	int i;

	/* GK6323V100C USB2 PHY initialization sequence. */
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		gk6323_usb2_update(priv->ports[i] + 0x14, 0, GENMASK(1, 0));
		udelay(40);
	}
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		void __iomem *base = priv->ports[i];

		gk6323_usb2_update(base, GENMASK(3, 0), 0xb);
		gk6323_usb2_update(base + 0x08, GENMASK(18, 16), 6 << 16);
		gk6323_usb2_update(base, GENMASK(11, 8), 4 << 8);
		gk6323_usb2_update(base + 0x10, GENMASK(6, 4), 5 << 4);
		gk6323_usb2_update(base, 0, BIT(5));
		gk6323_usb2_update(base + 0x08, 0, BIT(20));
		gk6323_usb2_update(base + 0x08, 0, BIT(21));
	}
}

static int gk6323_usb2_hw_off(struct gk6323_usb2_phy *priv)
{
	int ret;

	/* The vendor disable sequence leaves the companion clock bits intact. */
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_HOST_GATES);
	if (ret)
		return ret;
	usleep_range(400, 500);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY,
			      GK6323_USB2_POR | GK6323_USB2_PORT_RESET);
	if (ret)
		return ret;
	usleep_range(200, 300);
	return 0;
}

static int gk6323_usb2_hw_on(struct gk6323_usb2_phy *priv, struct device *dev)
{
	int ret;

	/* Match the GK6323 sequence, including TEST before POR release. */
	ret = regmap_set_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_CTRL_RESET);
	if (ret)
		return ret;
	usleep_range(400, 500);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY,
			      GK6323_USB2_POR | GK6323_USB2_PORT_RESET);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	ret = regmap_clear_bits(priv->peripheral, MV310_PERI_USB_CTRL,
				MV310_USB_WORD_IF | MV310_USB_INCR16);
	if (ret)
		goto stop;
	usleep_range(200, 300);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_REF);
	if (ret)
		goto stop;
	usleep_range(600, 700);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_TEST_RESET);
	if (ret)
		goto stop;
	usleep_range(200, 300);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_POR);
	if (ret)
		goto stop;
	usleep_range(1000, 1200);
	gk6323_usb2_configure(priv);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_PORT_RESET);
	if (ret)
		goto stop;
	usleep_range(4000, 4200);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_GATES);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_CTRL_RESET);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	return 0;

stop:
	if (gk6323_usb2_hw_off(priv))
		dev_err(dev, "could not stop USB2 after power-on failure\n");
	return ret;
}

static int gk6323_usb2_power_off(struct phy *phy)
{
	struct gk6323_usb2_phy *priv = phy_get_drvdata(phy);
	int ret = 0;

	mutex_lock(&priv->lock);
	/*
	 * Defer CRG USB2_BUS clock gating and PHY reset during system suspend
	 * until gk6323_usb2_suspend_late() runs after ehci/ohci_platform_suspend()
	 * finish all controller MMIO accesses.
	 */
	if (pm_suspend_target_state != PM_SUSPEND_ON) {
		priv->pwr_state = gk6323_usb2_hw_is_on(priv->pwr_state) ?
			GK6323_USB2_PWR_SUSPEND_DEFERRED : GK6323_USB2_PWR_OFF;
		mutex_unlock(&priv->lock);
		return 0;
	}
	if (gk6323_usb2_hw_is_on(priv->pwr_state))
		priv->pwr_state = GK6323_USB2_PWR_ON;
	else
		priv->pwr_state = GK6323_USB2_PWR_OFF;
	ret = gk6323_usb2_hw_off(priv);
	if (!ret) {
		unsigned long flags;

		priv->pwr_state = GK6323_USB2_PWR_OFF;
		priv->role_sample = GK6323_SAMPLE_NONE;
		spin_lock_irqsave(&priv->role_lock, flags);
		priv->role_activity = 0;
		priv->role_disconnect = false;
		spin_unlock_irqrestore(&priv->role_lock, flags);
	}
	mutex_unlock(&priv->lock);
	return ret;
}

static int gk6323_usb2_power_on(struct phy *phy)
{
	struct gk6323_usb2_phy *priv = phy_get_drvdata(phy);
	int ret = 0;

	mutex_lock(&priv->lock);
	if (priv->pwr_state == GK6323_USB2_PWR_RESUMED_EARLY ||
	    priv->pwr_state == GK6323_USB2_PWR_SUSPEND_DEFERRED) {
		priv->pwr_state = GK6323_USB2_PWR_ON;
	} else {
		if (priv->pwr_state == GK6323_USB2_PWR_SUSPENDED_OFF)
			priv->pwr_state = GK6323_USB2_PWR_OFF;
		ret = gk6323_usb2_hw_on(priv, &phy->dev);
		if (!ret)
			priv->pwr_state = GK6323_USB2_PWR_ON;
	}
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct phy_ops gk6323_usb2_ops = {
	.power_on = gk6323_usb2_power_on,
	.power_off = gk6323_usb2_power_off,
	.owner = THIS_MODULE,
};

static void gk6323_usb2_queue_role(struct gk6323_usb2_phy *priv, unsigned int delay)
{
	lockdep_assert_held(&priv->role_lock);
	if (priv->role_mode == GK6323_ROLE_AUTO_ACTIVE)
		mod_delayed_work(system_freezable_wq, &priv->auto_role_work,
				 priv->role_disconnect ? 0 : msecs_to_jiffies(delay));
}

static void gk6323_usb2_activity(struct phy *phy, unsigned int bit, bool active)
{
	struct gk6323_usb2_phy *priv;
	unsigned long flags;

	if (!phy || phy->ops != &gk6323_usb2_ops)
		return;

	priv = phy_get_drvdata(phy);
	spin_lock_irqsave(&priv->role_lock, flags);
	__assign_bit(bit, &priv->role_activity, active);
	spin_unlock_irqrestore(&priv->role_lock, flags);
}

void gk6323_usb2_host_activity(struct phy *phy, resource_size_t controller, bool connected)
{
	if (controller == GK6323_OHCI_BASE)
		gk6323_usb2_activity(phy, GK6323_ACTIVITY_OHCI, connected);
	else if (controller == GK6323_EHCI_BASE)
		gk6323_usb2_activity(phy, GK6323_ACTIVITY_EHCI, connected);
}
EXPORT_SYMBOL_GPL(gk6323_usb2_host_activity);

void gk6323_usb2_wake_port(struct phy *phy, unsigned int port)
{
	struct gk6323_usb2_phy *priv;

	if (!phy || phy->ops != &gk6323_usb2_ops || port >= MV310_USB2_PORTS)
		return;

	/* EHCI and OHCI children can suspend in parallel. */
	priv = phy_get_drvdata(phy);
	set_bit(port, &priv->wake_ports);
}
EXPORT_SYMBOL_GPL(gk6323_usb2_wake_port);

void gk6323_usb2_gadget_activity(struct phy *phy, bool active)
{
	gk6323_usb2_activity(phy, GK6323_ACTIVITY_GADGET, active);
}
EXPORT_SYMBOL_GPL(gk6323_usb2_gadget_activity);

void gk6323_usb2_gadget_disconnect(struct phy *phy, bool configured)
{
	struct gk6323_usb2_phy *priv;
	unsigned long flags;
	bool had_activity;

	if (!phy || phy->ops != &gk6323_usb2_ops)
		return;

	priv = phy_get_drvdata(phy);
	spin_lock_irqsave(&priv->role_lock, flags);
	had_activity = test_and_clear_bit(GK6323_ACTIVITY_GADGET,
					  &priv->role_activity);
	if ((configured || had_activity) &&
	    priv->role_mode == GK6323_ROLE_AUTO_ACTIVE) {
		priv->role_disconnect = true;
		gk6323_usb2_queue_role(priv, 0);
	}
	spin_unlock_irqrestore(&priv->role_lock, flags);
}
EXPORT_SYMBOL_GPL(gk6323_usb2_gadget_disconnect);

static int gk6323_usb2_write_role(struct gk6323_usb2_phy *priv, bool device)
{
	return regmap_update_bits(priv->peripheral, MV310_PERI_USB_CTRL,
				  GK6323_USB2_DEVICE, device ? GK6323_USB2_DEVICE : 0);
}

static void gk6323_usb2_auto_role_work(struct work_struct *work)
{
	struct gk6323_usb2_phy *priv =
		container_of(to_delayed_work(work), struct gk6323_usb2_phy, auto_role_work);
	unsigned int val, delay = GK6323_AUTO_START_MS;
	unsigned long flags, activity;
	enum gk6323_usb2_role_sample next_sample;
	bool disconnect, device, next_device;
	int ret;

	mutex_lock(&priv->lock);
	spin_lock_irqsave(&priv->role_lock, flags);
	if (priv->role_mode != GK6323_ROLE_AUTO_ACTIVE) {
		spin_unlock_irqrestore(&priv->role_lock, flags);
		goto unlock;
	}
	disconnect = priv->role_disconnect;
	priv->role_disconnect = false;
	activity = priv->role_activity;
	spin_unlock_irqrestore(&priv->role_lock, flags);

	if (!gk6323_usb2_hw_is_on(priv->pwr_state)) {
		priv->role_sample = GK6323_SAMPLE_NONE;
		goto repeat;
	}
	ret = regmap_read(priv->peripheral, MV310_PERI_USB_CTRL, &val);
	if (ret)
		goto failed;

	device = !!(val & GK6323_USB2_DEVICE);
	next_sample = gk6323_usb2_role_decide(priv->role_sample, device, activity,
					      disconnect, &next_device, &delay);
	if (next_device != device) {
		ret = gk6323_usb2_write_role(priv, next_device);
		if (ret)
			goto failed;
	}

	priv->role_sample = next_sample;
	goto repeat;

failed:
	priv->role_sample = GK6323_SAMPLE_NONE;
	delay = GK6323_AUTO_START_MS;
	dev_warn_ratelimited(priv->dev, "USB automatic role update failed: %d\n", ret);
repeat:
	spin_lock_irqsave(&priv->role_lock, flags);
	gk6323_usb2_queue_role(priv, delay);
	spin_unlock_irqrestore(&priv->role_lock, flags);
unlock:
	mutex_unlock(&priv->lock);
}

static ssize_t automatic_role_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gk6323_usb2_phy *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&priv->role_lock, flags);
	enabled = gk6323_usb2_role_is_auto(priv->role_mode);
	spin_unlock_irqrestore(&priv->role_lock, flags);
	return sysfs_emit(buf, "%u\n", enabled);
}

static ssize_t automatic_role_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct gk6323_usb2_phy *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool enabled;
	int ret;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;

	mutex_lock(&priv->lock);
	spin_lock_irqsave(&priv->role_lock, flags);
	if (gk6323_usb2_role_is_auto(priv->role_mode) != enabled) {
		priv->role_mode = gk6323_usb2_role_mode_set_auto(priv->role_mode,
								 enabled);
		priv->role_disconnect = false;
		priv->role_sample = GK6323_SAMPLE_NONE;
		gk6323_usb2_queue_role(priv, GK6323_AUTO_START_MS);
	}
	spin_unlock_irqrestore(&priv->role_lock, flags);
	mutex_unlock(&priv->lock);
	return count;
}
static DEVICE_ATTR_RW(automatic_role);

static ssize_t role_activity_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gk6323_usb2_phy *priv = dev_get_drvdata(dev);
	unsigned long flags, activity;

	spin_lock_irqsave(&priv->role_lock, flags);
	activity = priv->role_activity;
	spin_unlock_irqrestore(&priv->role_lock, flags);
	return sysfs_emit(buf, "ohci=%u ehci=%u gadget=%u\n",
			  !!(activity & BIT(GK6323_ACTIVITY_OHCI)),
			  !!(activity & BIT(GK6323_ACTIVITY_EHCI)),
			  !!(activity & BIT(GK6323_ACTIVITY_GADGET)));
}
static DEVICE_ATTR_RO(role_activity);

static struct attribute *gk6323_usb2_role_attrs[] = {
	&dev_attr_automatic_role.attr,
	&dev_attr_role_activity.attr,
	NULL,
};

static const struct attribute_group gk6323_usb2_role_group = {
	.attrs = gk6323_usb2_role_attrs,
};

static void gk6323_usb2_pause_role(void *data)
{
	struct gk6323_usb2_phy *priv = data;
	unsigned long flags;

	spin_lock_irqsave(&priv->role_lock, flags);
	priv->role_mode = gk6323_usb2_role_mode_pause(priv->role_mode);
	priv->role_disconnect = false;
	spin_unlock_irqrestore(&priv->role_lock, flags);
	cancel_delayed_work_sync(&priv->auto_role_work);
}

/*
 * The gadget and both host controllers share CRG gates and resets. Only
 * the data pair on root port zero changes owner. VBUS is board controlled.
 */
static int gk6323_usb2_set_role(struct usb_role_switch *sw, enum usb_role role)
{
	struct gk6323_usb2_phy *priv = usb_role_switch_get_drvdata(sw);
	unsigned long flags;
	bool is_auto;
	int ret;

	/* There is no disconnected position. Default back to the host. */
	mutex_lock(&priv->lock);
	spin_lock_irqsave(&priv->role_lock, flags);
	is_auto = gk6323_usb2_role_is_auto(priv->role_mode);
	spin_unlock_irqrestore(&priv->role_lock, flags);
	ret = is_auto ? -EBUSY :
	      gk6323_usb2_write_role(priv, role == USB_ROLE_DEVICE);
	mutex_unlock(&priv->lock);
	return ret;
}

static enum usb_role gk6323_usb2_get_role(struct usb_role_switch *sw)
{
	struct gk6323_usb2_phy *priv = usb_role_switch_get_drvdata(sw);
	unsigned int val;

	if (regmap_read(priv->peripheral, MV310_PERI_USB_CTRL, &val))
		return USB_ROLE_NONE;

	return val & GK6323_USB2_DEVICE ? USB_ROLE_DEVICE : USB_ROLE_HOST;
}

static void gk6323_usb2_unregister_role(void *data)
{
	struct usb_role_switch *sw = data;
	struct gk6323_usb2_phy *priv = usb_role_switch_get_drvdata(sw);

	usb_role_switch_unregister(sw);
	regmap_clear_bits(priv->peripheral, MV310_PERI_USB_CTRL, GK6323_USB2_DEVICE);
}

static int gk6323_usb2_register_role(struct device *dev, struct gk6323_usb2_phy *priv)
{
	struct usb_role_switch_desc desc = {
		.fwnode = dev_fwnode(dev),
		.set = gk6323_usb2_set_role,
		.get = gk6323_usb2_get_role,
		.allow_userspace_control = true,
		.driver_data = priv,
	};
	struct usb_role_switch *sw;
	int ret;

	ret = regmap_clear_bits(priv->peripheral, MV310_PERI_USB_CTRL, GK6323_USB2_DEVICE);
	if (ret || !IS_REACHABLE(CONFIG_USB_ROLE_SWITCH))
		return ret;

	sw = usb_role_switch_register(dev, &desc);
	if (IS_ERR(sw))
		return dev_err_probe(dev, PTR_ERR(sw), "cannot register USB2 role switch\n");

	return devm_add_action_or_reset(dev, gk6323_usb2_unregister_role, sw);
}

static int gk6323_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_usb2_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	mutex_init(&priv->lock);
	spin_lock_init(&priv->role_lock);
	INIT_DELAYED_WORK(&priv->auto_role_work, gk6323_usb2_auto_role_work);
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		priv->ports[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(priv->ports[i]))
			return PTR_ERR(priv->ports[i]);
	}
	priv->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,crg-syscon");
	if (IS_ERR(priv->crg))
		return dev_err_probe(dev, PTR_ERR(priv->crg), "failed to get CRG syscon\n");
	priv->peripheral = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,peri-syscon");
	if (IS_ERR(priv->peripheral))
		return dev_err_probe(dev, PTR_ERR(priv->peripheral),
				     "failed to get peripheral syscon\n");

	if (device_property_read_bool(dev, "usb-role-switch")) {
		ret = gk6323_usb2_register_role(dev, priv);
		if (ret)
			return ret;
		priv->has_role_switch = true;
	}

	priv->dev = dev;
	priv->wakeup_mask = GK6323_USB_WAKEUP_MASK;
	if (!device_property_read_u32(dev, "goke,usb-wakeup-mask", &priv->wakeup_mask))
		priv->wakeup_mask &= GK6323_USB_WAKEUP_MASK;
	device_set_wakeup_capable(dev, true);

	/* All three controllers share one PHY core power reference count. */
	phy = devm_phy_create(dev, NULL, &gk6323_usb2_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create USB2 PHY\n");
	phy_set_drvdata(phy, priv);
	platform_set_drvdata(pdev, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	ret = PTR_ERR_OR_ZERO(provider);
	if (ret || !priv->has_role_switch || !IS_REACHABLE(CONFIG_USB_ROLE_SWITCH))
		return ret;
	ret = devm_add_action_or_reset(dev, gk6323_usb2_pause_role, priv);
	if (ret)
		return ret;
	return devm_device_add_group(dev, &gk6323_usb2_role_group);
}

/* Start a fresh collection before USB suspend, including after an abort. */
static int gk6323_usb2_prepare(struct device *dev)
{
	struct gk6323_usb2_phy *priv;

	if (of_device_is_compatible(dev->of_node, "goke,gk6323v100c-usb2-phy")) {
		priv = dev_get_drvdata(dev);
		priv->wake_ports = 0;
	}
	return 0;
}

static int gk6323_usb2_suspend_late(struct device *dev)
{
	struct gk6323_usb2_phy *priv;
	unsigned int val, wake;

	if (!of_device_is_compatible(dev->of_node, "goke,gk6323v100c-usb2-phy"))
		return 0;
	priv = dev_get_drvdata(dev);
	if (!priv)
		return 0;
	gk6323_usb2_pause_role(priv);
	mutex_lock(&priv->lock);
	if (priv->pwr_state == GK6323_USB2_PWR_RESUMED_EARLY)
		priv->pwr_state = GK6323_USB2_PWR_ON;
	if (priv->has_role_switch &&
	    !regmap_read(priv->peripheral, MV310_PERI_USB_CTRL, &val))
		priv->saved_device_role = !!(val & GK6323_USB2_DEVICE);
	/* An empty port asserts the shared wake signal as soon as it is armed. */
	wake = gk6323_usb2_wake_mask(priv->wakeup_mask, priv->wake_ports,
				     priv->saved_device_role);
	if (gk6323_usb2_hw_is_on(priv->pwr_state) && wake && device_may_wakeup(dev)) {
		regmap_update_bits(priv->peripheral,
				   GK6323_PERI_USB_WAKEUP,
				   GK6323_USB_WAKEUP_MASK,
				   wake);
		gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_USB, true);
	} else {
		regmap_clear_bits(priv->peripheral, GK6323_PERI_USB_WAKEUP,
				  GK6323_USB_WAKEUP_MASK);
		gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_USB, false);
		if (gk6323_usb2_hw_is_on(priv->pwr_state) &&
		    !gk6323_usb2_hw_off(priv)) {
			priv->pwr_state = GK6323_USB2_PWR_SUSPENDED_OFF;
			priv->role_sample = GK6323_SAMPLE_NONE;
		}
	}
	mutex_unlock(&priv->lock);
	return 0;
}

/*
 * Restore GK6323 USB2 PHY clocks and analog state before OHCI/EHCI/DWC2
 * resume() touches controller MMIO after SoC core power-off.
 */
static int gk6323_usb2_resume_early(struct device *dev)
{
	struct gk6323_usb2_phy *priv;
	unsigned long flags;
	bool need_power;
	int ret = 0;

	if (!of_device_is_compatible(dev->of_node, "goke,gk6323v100c-usb2-phy"))
		return 0;
	priv = dev_get_drvdata(dev);
	if (!priv)
		return 0;
	mutex_lock(&priv->lock);
	gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_USB, false);
	regmap_clear_bits(priv->peripheral, GK6323_PERI_USB_WAKEUP,
			  GK6323_USB_WAKEUP_MASK);
	need_power = priv->pwr_state != GK6323_USB2_PWR_OFF;
	if (need_power) {
		priv->pwr_state = GK6323_USB2_PWR_OFF;
		ret = gk6323_usb2_hw_on(priv, dev);
		if (!ret)
			priv->pwr_state = GK6323_USB2_PWR_RESUMED_EARLY;
	}
	if (!ret && priv->has_role_switch) {
		ret = gk6323_usb2_write_role(priv, priv->saved_device_role);
		if (ret && priv->pwr_state == GK6323_USB2_PWR_RESUMED_EARLY) {
			priv->pwr_state = GK6323_USB2_PWR_OFF;
			gk6323_usb2_hw_off(priv);
		}
	}
	priv->role_sample = GK6323_SAMPLE_NONE;
	spin_lock_irqsave(&priv->role_lock, flags);
	priv->role_activity = 0;
	priv->role_disconnect = false;
	priv->role_mode = gk6323_usb2_role_mode_resume(priv->role_mode);
	gk6323_usb2_queue_role(priv, GK6323_AUTO_START_MS);
	spin_unlock_irqrestore(&priv->role_lock, flags);
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct dev_pm_ops gk6323_usb2_pm_ops = {
	.prepare = gk6323_usb2_prepare,
	LATE_SYSTEM_SLEEP_PM_OPS(gk6323_usb2_suspend_late,
				 gk6323_usb2_resume_early)
};

static int histb_usb2_probe(struct platform_device *pdev)
{
	if (of_device_is_compatible(pdev->dev.of_node, "goke,gk6323v100c-usb2-phy"))
		return gk6323_usb2_probe(pdev);
	return mv310_usb2_probe(pdev);
}

static const struct of_device_id mv310_usb2_of_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-usb2-phy" },
	{ .compatible = "goke,gk6323v100c-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_usb2_of_match);

static struct platform_driver mv310_usb2_driver = {
	.probe = histb_usb2_probe,
	.driver = {
		.name = "hi3798mv310-usb2-phy",
		.of_match_table = mv310_usb2_of_match,
		.pm = pm_sleep_ptr(&gk6323_usb2_pm_ops),
	},
};
module_platform_driver(mv310_usb2_driver);

MODULE_DESCRIPTION("Hi3798MV310 and GK6323V100C USB2 PHY driver");
MODULE_LICENSE("GPL");
