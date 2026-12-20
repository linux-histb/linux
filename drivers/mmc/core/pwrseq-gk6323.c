// SPDX-License-Identifier: GPL-2.0-only
/* GK6323V100C SDIO1 card-present signal and wireless module reset. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/syscon.h>
#include <linux/mmc/host.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "pwrseq.h"

#define GK6323_PERI_CTRL	0x08
#define GK6323_SDIO_PRESENT	BIT(0)

struct gk6323_pwrseq {
	struct mmc_pwrseq seq;
	struct regmap *peri;
	struct gpio_desc *reset;
	bool ready;
};

static int gk6323_sdio_reset(struct gk6323_pwrseq *p)
{
	int ret;

	ret = regmap_clear_bits(p->peri, GK6323_PERI_CTRL, GK6323_SDIO_PRESENT);
	if (ret)
		return ret;

	return gpiod_set_value_cansleep(p->reset, 1);
}

static void gk6323_sdio_power_off(struct mmc_host *host)
{
	struct gk6323_pwrseq *p = container_of(host->pwrseq, struct gk6323_pwrseq, seq);

	p->ready = !gk6323_sdio_reset(p);
	if (!p->ready)
		dev_err(p->seq.dev, "failed to reset SDIO module\n");
}

static void gk6323_sdio_power_on(struct mmc_host *host)
{
	struct gk6323_pwrseq *p = container_of(host->pwrseq, struct gk6323_pwrseq, seq);
	int ret;

	if (!p->ready)
		return;

	msleep(300);
	ret = gpiod_set_value_cansleep(p->reset, 0);
	if (!ret) {
		msleep(100);
		ret = regmap_set_bits(p->peri, GK6323_PERI_CTRL, GK6323_SDIO_PRESENT);
	}
	if (ret) {
		dev_err(p->seq.dev, "failed to power on SDIO module: %d\n", ret);
		gk6323_sdio_power_off(host);
	}
}

static const struct mmc_pwrseq_ops gk6323_sdio_ops = {
	.pre_power_on = gk6323_sdio_power_off,
	.post_power_on = gk6323_sdio_power_on,
	.power_off = gk6323_sdio_power_off,
};

static int gk6323_pwrseq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_pwrseq *p;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->peri = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,peri-syscon");
	if (IS_ERR(p->peri))
		return dev_err_probe(dev, PTR_ERR(p->peri), "cannot get peripheral syscon\n");

	p->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(p->reset))
		return dev_err_probe(dev, PTR_ERR(p->reset), "cannot get reset GPIO\n");

	p->seq.dev = dev;
	p->seq.ops = &gk6323_sdio_ops;
	p->seq.owner = THIS_MODULE;
	platform_set_drvdata(pdev, p);

	return mmc_pwrseq_register(&p->seq);
}

static void gk6323_pwrseq_remove(struct platform_device *pdev)
{
	struct gk6323_pwrseq *p = platform_get_drvdata(pdev);

	mmc_pwrseq_unregister(&p->seq);
	gk6323_sdio_reset(p);
}

static const struct of_device_id gk6323_pwrseq_match[] = {
	{ .compatible = "goke,gk6323v100c-sdio-pwrseq" },
	{ }
};
MODULE_DEVICE_TABLE(of, gk6323_pwrseq_match);

static struct platform_driver gk6323_pwrseq_driver = {
	.probe = gk6323_pwrseq_probe,
	.remove = gk6323_pwrseq_remove,
	.driver = {
		.name = "gk6323-sdio-pwrseq",
		.of_match_table = gk6323_pwrseq_match,
	},
};
module_platform_driver(gk6323_pwrseq_driver);

MODULE_DESCRIPTION("GK6323V100C SDIO1 wireless power sequence");
MODULE_LICENSE("GPL");
