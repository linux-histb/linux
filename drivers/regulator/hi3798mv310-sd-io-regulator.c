// SPDX-License-Identifier: GPL-2.0-only
/* HiSilicon Hi3798MV310 and Goke GK6323V100C SD0 I/O supply. */
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

static const struct regulator_ops mv310_sd_io_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc mv310_sd_io_desc = {
	.name = "sd0-io-3v3",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &mv310_sd_io_ops,
	.n_voltages = 1,
	.fixed_uV = 3300000,
	.enable_reg = 0x11c,
	.enable_mask = GENMASK(6, 4),
	.enable_val = BIT(6) | BIT(5),
	.disable_val = 0,
};

#define GK6323_SD_LDO		0x11c
#define GK6323_SD_LDO_MASK	GENMASK(6, 4)
#define GK6323_SD_LDO_1V8	BIT(5)
#define GK6323_SD_LDO_3V3	(BIT(6) | BIT(5))

static const unsigned int gk6323_sd_voltages[] = { 1800000, 3300000 };

static int gk6323_sd_io_write(struct regulator_dev *rdev, unsigned int sel)
{
	return regmap_update_bits(rdev_get_regmap(rdev), GK6323_SD_LDO, GK6323_SD_LDO_MASK,
				  sel ? GK6323_SD_LDO_3V3 : GK6323_SD_LDO_1V8);
}

static int gk6323_sd_io_get_sel(struct regulator_dev *rdev)
{
	unsigned int *sel = rdev_get_drvdata(rdev);

	return *sel;
}

static int gk6323_sd_io_enable(struct regulator_dev *rdev)
{
	return gk6323_sd_io_write(rdev, gk6323_sd_io_get_sel(rdev));
}

static int gk6323_sd_io_disable(struct regulator_dev *rdev)
{
	return regmap_clear_bits(rdev_get_regmap(rdev), GK6323_SD_LDO, GK6323_SD_LDO_MASK);
}

static int gk6323_sd_io_set_sel(struct regulator_dev *rdev, unsigned int sel)
{
	unsigned int *saved = rdev_get_drvdata(rdev);
	int ret;

	/* The off encoding has no selector. Defer the write until enable. */
	ret = regulator_is_enabled_regmap(rdev);
	if (ret > 0)
		ret = gk6323_sd_io_write(rdev, sel);
	if (!ret)
		*saved = sel;

	return ret;
}

static const struct regulator_ops gk6323_sd_io_ops = {
	.enable = gk6323_sd_io_enable,
	.disable = gk6323_sd_io_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_table,
	.get_voltage_sel = gk6323_sd_io_get_sel,
	.set_voltage_sel = gk6323_sd_io_set_sel,
};

static const struct regulator_desc gk6323_sd_io_desc = {
	.name = "sd0-io",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &gk6323_sd_io_ops,
	.n_voltages = ARRAY_SIZE(gk6323_sd_voltages),
	.volt_table = gk6323_sd_voltages,
	.enable_reg = GK6323_SD_LDO,
	.enable_mask = BIT(5),
	.enable_time = 8000,
};

static int mv310_sd_io_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { .dev = dev, .of_node = dev->of_node };
	const struct regulator_desc *desc = device_get_match_data(dev);
	struct regulator_dev *rdev;

	config.regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "hisilicon,peripheral-syscon");
	if (IS_ERR(config.regmap))
		return dev_err_probe(dev, PTR_ERR(config.regmap),
				     "failed to get peripheral syscon\n");

	if (desc == &gk6323_sd_io_desc) {
		unsigned int *sel, val;
		int ret;

		sel = devm_kmalloc(dev, sizeof(*sel), GFP_KERNEL);
		if (!sel)
			return -ENOMEM;
		ret = regmap_read(config.regmap, GK6323_SD_LDO, &val);
		if (ret)
			return ret;
		/* Preserve a live 1.8 V supply and start a cold card at 3.3 V. */
		*sel = (val & GK6323_SD_LDO_MASK) != GK6323_SD_LDO_1V8;
		config.driver_data = sel;
	}

	config.init_data = of_get_regulator_init_data(dev, dev->of_node, desc);
	rdev = devm_regulator_register(dev, desc, &config);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id mv310_sd_io_match[] = {
	{ .compatible = "goke,gk6323v100c-sd-io-regulator", .data = &gk6323_sd_io_desc },
	{ .compatible = "hisilicon,hi3798mv310-sd-io-regulator", .data = &mv310_sd_io_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_sd_io_match);

static struct platform_driver mv310_sd_io_driver = {
	.probe = mv310_sd_io_probe,
	.driver = {
		.name = "hi3798mv310-sd-io-regulator",
		.of_match_table = mv310_sd_io_match,
	},
};
module_platform_driver(mv310_sd_io_driver);

MODULE_DESCRIPTION("Hi3798MV310 and GK6323V100C SD0 I/O supply");
MODULE_LICENSE("GPL");
