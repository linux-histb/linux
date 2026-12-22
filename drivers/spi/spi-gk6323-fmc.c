// SPDX-License-Identifier: GPL-2.0-only
/* Goke GK6323V100C FMC100 serial flash command engine. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spi/spi-mem.h>

#define FMC_CFG			0x00
#define FMC_NORMAL		BIT(0)
#define FMC_FLASH_TYPE		GENMASK(2, 1)
#define FMC_SPI_NAND		BIT(1)
#define FMC_ECC			GENMASK(7, 5)
#define FMC_ADDR_4B		BIT(10)
#define FMC_GLOBAL		0x04
#define FMC_RANDOMIZER		BIT(2)
#define FMC_TIMING		0x08
#define FMC_INT_EN		0x1c
#define FMC_INT_CLR		0x20
#define FMC_INTERRUPTS		GENMASK(8, 0)
#define FMC_CMD			0x24
#define FMC_ADDRH		0x28
#define FMC_ADDRL		0x2c
#define FMC_OP_CFG		0x30
#define FMC_CS			BIT(11)
#define FMC_ADDR_BYTES		GENMASK(6, 4)
#define FMC_DUMMY_BYTES		GENMASK(3, 0)
#define FMC_DATA_NUM		0x38
#define FMC_DATA_MASK		GENMASK(13, 0)
#define FMC_OP			0x3c
#define FMC_OP_NAND		BIT(10)
#define FMC_OP_DUMMY		BIT(8)
#define FMC_OP_CMD		BIT(7)
#define FMC_OP_ADDR		BIT(6)
#define FMC_OP_WRITE		BIT(5)
#define FMC_OP_READ		BIT(2)
#define FMC_OP_START		BIT(0)
#define FMC_LP_CTRL		0x48
#define FMC_LP_AUTO_GATE	GENMASK(3, 0)
#define FMC_ECC_OFFSET		0x70

struct gk6323_fmc {
	void __iomem *base;
	void __iomem *buffer;
	struct clk *clk;
	unsigned int size;
	bool faulted;
};

static bool gk6323_fmc_supports_op(struct spi_mem *mem, const struct spi_mem_op *op)
{
	if (op->addr.nbytes > 4 || op->dummy.nbytes > FIELD_MAX(FMC_DUMMY_BYTES))
		return false;

	return spi_mem_default_supports_op(mem, op);
}

static int gk6323_fmc_adjust_op_size(struct spi_mem *mem, struct spi_mem_op *op)
{
	struct gk6323_fmc *fmc = spi_controller_get_devdata(mem->spi->controller);

	op->data.nbytes = min(op->data.nbytes, fmc->size);
	return 0;
}

static int gk6323_fmc_exec_op(struct spi_mem *mem, const struct spi_mem_op *op)
{
	struct spi_device *spi = mem->spi;
	struct gk6323_fmc *fmc = spi_controller_get_devdata(spi->controller);
	void __iomem *base = fmc->base;
	u32 start = FMC_OP_START | FMC_OP_CMD;
	u32 cfg, global, mode, val;
	int ret;

	if (fmc->faulted)
		return -EIO;
	if (op->data.nbytes > fmc->size)
		return -EMSGSIZE;

	ret = clk_set_rate(fmc->clk, op->max_freq);
	if (ret)
		return ret;
	if (clk_get_rate(fmc->clk) > op->max_freq)
		return -ERANGE;

	ret = clk_prepare_enable(fmc->clk);
	if (ret)
		return ret;

	cfg = readl(base + FMC_CFG);
	global = readl(base + FMC_GLOBAL);
	mode = (cfg & ~(FMC_FLASH_TYPE | FMC_ECC | FMC_ADDR_4B)) | FMC_NORMAL;
	if (of_device_is_compatible(spi->dev.of_node, "spi-nand")) {
		mode |= FMC_SPI_NAND;
		start |= FMC_OP_NAND;
	} else if (op->addr.nbytes == 4) {
		mode |= FMC_ADDR_4B;
	}

	/* Raw register transfers leave ECC to the flash chip. */
	writel(mode, base + FMC_CFG);
	writel(global & ~FMC_RANDOMIZER, base + FMC_GLOBAL);
	writel(0, base + FMC_ECC_OFFSET);
	writel(op->cmd.opcode, base + FMC_CMD);
	writel(0, base + FMC_ADDRH);
	writel(lower_32_bits(op->addr.val), base + FMC_ADDRL);
	writel(FIELD_PREP(FMC_CS, spi_get_chipselect(spi, 0)) |
	       FIELD_PREP(FMC_ADDR_BYTES, op->addr.nbytes) |
	       FIELD_PREP(FMC_DUMMY_BYTES, op->dummy.nbytes), base + FMC_OP_CFG);
	writel(op->data.nbytes, base + FMC_DATA_NUM);

	if (op->addr.nbytes)
		start |= FMC_OP_ADDR;
	if (op->dummy.nbytes)
		start |= FMC_OP_DUMMY;
	if (op->data.dir == SPI_MEM_DATA_OUT) {
		memcpy_toio(fmc->buffer, op->data.buf.out, op->data.nbytes);
		start |= FMC_OP_WRITE;
	} else if (op->data.dir == SPI_MEM_DATA_IN) {
		start |= FMC_OP_READ;
	}

	writel(start, base + FMC_OP);
	ret = readl_poll_timeout(base + FMC_OP, val, !(val & FMC_OP_START), 5, 1000000);
	if (ret) {
		/* Never issue another command over a stuck program or erase. */
		fmc->faulted = true;
	} else {
		if (op->data.dir == SPI_MEM_DATA_IN)
			memcpy_fromio(op->data.buf.in, fmc->buffer, op->data.nbytes);
		writel(global, base + FMC_GLOBAL);
		writel(cfg, base + FMC_CFG);
	}
	clk_disable_unprepare(fmc->clk);
	return ret;
}

static const struct spi_controller_mem_ops gk6323_fmc_ops = {
	.supports_op = gk6323_fmc_supports_op,
	.adjust_op_size = gk6323_fmc_adjust_op_size,
	.exec_op = gk6323_fmc_exec_op,
};

static const struct spi_controller_mem_caps gk6323_fmc_caps = {
	.per_op_freq = true,
};

static int gk6323_fmc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct gk6323_fmc *fmc;
	struct resource *res;
	int ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*fmc));
	if (!ctlr)
		return -ENOMEM;
	fmc = spi_controller_get_devdata(ctlr);
	fmc->base = devm_platform_ioremap_resource_byname(pdev, "control");
	if (IS_ERR(fmc->base))
		return PTR_ERR(fmc->base);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "memory");
	fmc->buffer = devm_ioremap_resource(dev, res);
	if (IS_ERR(fmc->buffer))
		return PTR_ERR(fmc->buffer);
	fmc->size = min_t(resource_size_t, resource_size(res), FIELD_MAX(FMC_DATA_MASK));

	fmc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(fmc->clk))
		return dev_err_probe(dev, PTR_ERR(fmc->clk), "cannot get FMC clock\n");
	platform_set_drvdata(pdev, fmc);
	ret = clk_prepare_enable(fmc->clk);
	if (ret)
		return ret;
	/* Register operations are polled. Interrupts belong to the DMA path. */
	writel(0, fmc->base + FMC_INT_EN);
	writel(FMC_INTERRUPTS, fmc->base + FMC_INT_CLR);
	writel(0x6f, fmc->base + FMC_TIMING);
	writel(FMC_LP_AUTO_GATE, fmc->base + FMC_LP_CTRL);
	clk_disable_unprepare(fmc->clk);

	ctlr->dev.of_node = dev->of_node;
	ctlr->num_chipselect = 2;
	ctlr->min_speed_hz = 12000000;
	ctlr->max_speed_hz = 200000000;
	ctlr->mem_ops = &gk6323_fmc_ops;
	ctlr->mem_caps = &gk6323_fmc_caps;

	return devm_spi_register_controller(dev, ctlr);
}

static int gk6323_fmc_resume(struct device *dev)
{
	struct gk6323_fmc *fmc = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(fmc->clk);
	if (ret)
		return ret;
	writel(0, fmc->base + FMC_INT_EN);
	writel(FMC_INTERRUPTS, fmc->base + FMC_INT_CLR);
	writel(0x6f, fmc->base + FMC_TIMING);
	writel(FMC_LP_AUTO_GATE, fmc->base + FMC_LP_CTRL);
	clk_disable_unprepare(fmc->clk);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gk6323_fmc_pm_ops, NULL, gk6323_fmc_resume);

static const struct of_device_id gk6323_fmc_match[] = {
	{ .compatible = "goke,gk6323v100c-fmc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gk6323_fmc_match);

static struct platform_driver gk6323_fmc_driver = {
	.probe = gk6323_fmc_probe,
	.driver = {
		.name = "gk6323-fmc",
		.of_match_table = gk6323_fmc_match,
		.pm = pm_sleep_ptr(&gk6323_fmc_pm_ops),
	},
};
module_platform_driver(gk6323_fmc_driver);

MODULE_DESCRIPTION("GK6323V100C FMC100 serial flash controller");
MODULE_LICENSE("GPL");
