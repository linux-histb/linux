// SPDX-License-Identifier: GPL-2.0-only
/* MV310 OTPv200 read transactions. Programming is deliberately not exposed. */
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>

#define GK6323_FEPHY_SELECTOR	0x178
#define GK6323_FEPHY_CODE	GENMASK(30, 16)

struct mv310_otp {
	void __iomem *base;
	void __iomem *fephy;
	struct mutex lock;
	bool gk6323;
};

static int mv310_otp_read(void *context, unsigned int offset, void *buf,
			  size_t bytes)
{
	struct mv310_otp *otp = context;
	u32 channel, control, address, mode, status, word;
	bool temp_cell = offset == 0x258 && bytes == sizeof(word);
	bool cpu_cell = offset >= 0x44c && offset <= 0x44f && bytes == sizeof(u8);
	bool trim_cell = otp->gk6323 && offset == 0x4fc && bytes == sizeof(word);
	int ret;

	/* The PHY selector is a shadow register outside the command port. */
	if (otp->fephy && offset == GK6323_FEPHY_SELECTOR && bytes == sizeof(word)) {
		word = readl(otp->fephy) & GK6323_FEPHY_CODE;
		put_unaligned_le32(word, buf);
		return 0;
	}

	/* Restrict indirect transactions to the existing calibration cells. */
	if (!temp_cell && !cpu_cell && !trim_cell)
		return -EINVAL;
	mutex_lock(&otp->lock);
	ret = readl_poll_timeout(otp->base + 0xc, status,
				status & BIT(0), 10, 100000);
	if (ret)
		goto unlock;
	if (status & BIT(4)) {
		ret = -EACCES;
		goto unlock;
	}
	channel = readl(otp->base);
	control = readl(otp->base + 4);
	address = readl(otp->base + 0x18);
	mode = readl(otp->base + 0x20);
	if (control & BIT(2)) {
		ret = -EBUSY;
		goto unlock;
	}
	writel((channel & ~3U) | 2, otp->base);
	writel((control & ~0x37U) | 0x22, otp->base + 4);
	writel(mode | 0x34f, otp->base + 0x20);
	/* Mode 0x22 reads aligned 32-bit OTP words; select byte lanes below. */
	writel(offset & ~3U, otp->base + 0x18);
	readl(otp->base + 0x18);
	usleep_range(1000, 1100);
	ret = readl_poll_timeout(otp->base + 0xc, status,
				status & BIT(0), 10, 100000);
	word = readl(otp->base + 0x10);
	writel(0, otp->base + 4);
	writel(address, otp->base + 0x18);
	writel(mode, otp->base + 0x20);
	writel(channel, otp->base);
	writel(control, otp->base + 4);
	readl(otp->base + 4);
	/* An access error can also be reported by the completed transaction. */
	if (!ret && (status & BIT(4)))
		ret = -EACCES;
	if (!ret) {
		if (temp_cell || trim_cell)
			put_unaligned_le32(word, buf);
		else
			*(u8 *)buf = (word >> ((offset & 3U) * 8)) & 0xff;
	}
unlock:
	mutex_unlock(&otp->lock);
	return ret;
}

static int mv310_otp_probe(struct platform_device *pdev)
{
	struct nvmem_config config = {
		.dev = &pdev->dev,
		.name = "hi3798mv310-calibration",
		.read_only = true,
		.add_legacy_fixed_of_cells = true,
		.root_only = true,
		.stride = 1,
		.word_size = 1,
		.size = 0x450,
		.reg_read = mv310_otp_read,
	};
	struct mv310_otp *otp;
	struct resource *res;

	otp = devm_kzalloc(&pdev->dev, sizeof(*otp), GFP_KERNEL);
	if (!otp)
		return -ENOMEM;
	otp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(otp->base))
		return PTR_ERR(otp->base);
	otp->gk6323 = of_device_is_compatible(pdev->dev.of_node,
					      "goke,gk6323v100c-otp");
	if (otp->gk6323)
		config.size = 0x500;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res && otp->gk6323) {
		if (resource_size(res) != sizeof(u32))
			return -EINVAL;
		otp->fephy = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(otp->fephy))
			return PTR_ERR(otp->fephy);
	}
	mutex_init(&otp->lock);
	config.priv = otp;
	return PTR_ERR_OR_ZERO(devm_nvmem_register(&pdev->dev, &config));
}

static const struct of_device_id mv310_otp_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-otp" },
	{ .compatible = "goke,gk6323v100c-otp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_otp_match);

static struct platform_driver mv310_otp_driver = {
	.probe = mv310_otp_probe,
	.driver = {
		.name = "hi3798mv310-otp",
		.of_match_table = mv310_otp_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mv310_otp_driver);
MODULE_DESCRIPTION("Hi3798MV310 and GK6323V100C read-only calibration OTP");
MODULE_LICENSE("GPL");
