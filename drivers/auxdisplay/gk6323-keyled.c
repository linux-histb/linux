// SPDX-License-Identifier: GPL-2.0-only
/* Goke GK6323V100C always-on front panel in CT1642 mode. */
#include <linux/bitrev.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/soc/hisilicon/gk6323-pmoc.h>
#include <linux/timer.h>

#include "line-display.h"

#define KEYLED_CTRL		0x00
#define KEYLED_IRQS		GENMASK(1, 0)
#define KEYLED_SCAN		BIT(3)
#define KEYLED_DISPLAY		BIT(8)
#define KEYLED_ENABLE		BIT(9)
#define KEYLED_MODE		0x04
#define KEYLED_STATUS		0x08
#define KEYLED_KEYS		0x0c
#define KEYLED_CLK_TIMING	0x10
#define KEYLED_FRAME_TIMING	0x14
#define KEYLED_KEY_TIMING	0x1c
#define KEYLED_DIGIT(n)		(0x20 + (n) * 4)
#define KEYLED_PRESCALE		0x34
#define KEYLED_DIGITS		4

struct gk6323_keyled {
	void __iomem *base;
	struct linedisp display;
	struct input_dev *input;
	int irq;
	u32 codes[8];
	bool suspended;
	/* Serialize display blanking, suspend state, and interrupt masking in CTRL. */
	spinlock_t lock;
};

static int gk6323_keyled_map(struct linedisp *display)
{
	return LINEDISP_MAP_SEG7;
}

static void gk6323_keyled_update(struct linedisp *display)
{
	struct gk6323_keyled *panel = container_of(display, struct gk6323_keyled, display);
	unsigned long flags;
	u32 ctrl;
	int i;

	spin_lock_irqsave(&panel->lock, flags);
	if (panel->suspended) {
		spin_unlock_irqrestore(&panel->lock, flags);
		return;
	}
	ctrl = readl(panel->base + KEYLED_CTRL);
	writel(ctrl & ~KEYLED_DISPLAY, panel->base + KEYLED_CTRL);
	for (i = 0; i < KEYLED_DIGITS; i++) {
		int seg = map_to_seg7(&display->map->map.seg7, display->buf[i]);

		/* Segment A is bit 7. The decimal point is bit 0. */
		writel(seg < 0 ? 0 : bitrev8(seg), panel->base + KEYLED_DIGIT(i));
	}
	writel(ctrl, panel->base + KEYLED_CTRL);
	spin_unlock_irqrestore(&panel->lock, flags);
}

static const struct linedisp_ops gk6323_keyled_ops = {
	.get_map_type = gk6323_keyled_map,
	.update = gk6323_keyled_update,
};

static irqreturn_t gk6323_keyled_irq(int irq, void *data)
{
	struct gk6323_keyled *panel = data;
	u32 ctrl, status, keys;
	int i;

	spin_lock(&panel->lock);
	ctrl = readl(panel->base + KEYLED_CTRL);
	writel(ctrl & ~KEYLED_IRQS, panel->base + KEYLED_CTRL);
	status = readl(panel->base + KEYLED_STATUS) & KEYLED_IRQS;
	writel(status, panel->base + KEYLED_STATUS);
	keys = readl(panel->base + KEYLED_KEYS);
	writel(ctrl, panel->base + KEYLED_CTRL);
	spin_unlock(&panel->lock);

	if (!status)
		return IRQ_NONE;

	for (i = 0; i < ARRAY_SIZE(panel->codes); i++)
		if (panel->codes[i])
			input_report_key(panel->input, panel->codes[i], !!(keys & BIT(i)));
	input_sync(panel->input);

	return IRQ_HANDLED;
}

static int gk6323_keyled_input(struct platform_device *pdev, struct gk6323_keyled *panel)
{
	struct device *dev = &pdev->dev;
	int count, i, irq, ret;

	if (!device_property_present(dev, "linux,keycodes"))
		return 0;

	count = device_property_count_u32(dev, "linux,keycodes");
	if (count <= 0 || count > ARRAY_SIZE(panel->codes))
		return -EINVAL;

	ret = device_property_read_u32_array(dev, "linux,keycodes", panel->codes, count);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	panel->irq = irq;
	panel->input = devm_input_allocate_device(dev);
	if (!panel->input)
		return -ENOMEM;
	panel->input->name = "GK6323 front panel";
	panel->input->id.bustype = BUS_HOST;
	for (i = 0; i < count; i++) {
		if (panel->codes[i] > KEY_MAX)
			return -EINVAL;
		if (panel->codes[i])
			input_set_capability(panel->input, EV_KEY, panel->codes[i]);
	}

	ret = input_register_device(panel->input);
	if (ret)
		return ret;

	return devm_request_irq(dev, irq, gk6323_keyled_irq, 0, dev_name(dev), panel);
}

static void gk6323_keyled_stop(struct gk6323_keyled *panel)
{
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&panel->lock, flags);
	ctrl = readl(panel->base + KEYLED_CTRL);
	ctrl &= ~(KEYLED_DISPLAY | KEYLED_SCAN | KEYLED_IRQS);
	writel(ctrl, panel->base + KEYLED_CTRL);
	spin_unlock_irqrestore(&panel->lock, flags);

	usleep_range(1000, 1500);

	spin_lock_irqsave(&panel->lock, flags);
	ctrl = readl(panel->base + KEYLED_CTRL) & ~KEYLED_ENABLE;
	writel(ctrl, panel->base + KEYLED_CTRL);
	spin_unlock_irqrestore(&panel->lock, flags);
}

static void gk6323_keyled_init_hw(struct gk6323_keyled *panel)
{
	gk6323_keyled_stop(panel);
	/* Divide 24 MHz by six and then by two for the 2 MHz shift clock. */
	writel(5, panel->base + KEYLED_PRESCALE);
	writel(1, panel->base + KEYLED_CLK_TIMING);
	writel(2, panel->base + KEYLED_FRAME_TIMING);
	writel(0, panel->base + KEYLED_KEY_TIMING);
	writel(0x34, panel->base + KEYLED_MODE);
	writel(KEYLED_IRQS, panel->base + KEYLED_STATUS);
}

static void gk6323_keyled_start(struct gk6323_keyled *panel)
{
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&panel->lock, flags);
	ctrl = readl(panel->base + KEYLED_CTRL) | KEYLED_ENABLE | KEYLED_DISPLAY;
	if (panel->input)
		ctrl |= KEYLED_SCAN | KEYLED_IRQS;
	writel(ctrl, panel->base + KEYLED_CTRL);
	spin_unlock_irqrestore(&panel->lock, flags);
}

static int gk6323_keyled_suspend(struct device *dev)
{
	struct gk6323_keyled *panel = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&panel->lock, flags);
	panel->suspended = true;
	spin_unlock_irqrestore(&panel->lock, flags);

	timer_delete_sync(&panel->display.timer);
	if (panel->input)
		disable_irq(panel->irq);

	if (device_may_wakeup(dev) && panel->input) {
		writel(KEYLED_IRQS, panel->base + KEYLED_STATUS);
		gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_KEYLED, true);
		return 0;
	}
	gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_KEYLED, false);
	gk6323_keyled_stop(panel);
	writel(KEYLED_IRQS, panel->base + KEYLED_STATUS);
	return 0;
}

static int gk6323_keyled_resume(struct device *dev)
{
	struct gk6323_keyled *panel = dev_get_drvdata(dev);
	unsigned long flags;

	gk6323_pmoc_set_wake_source(GK6323_PMOC_WAKE_KEYLED, false);
	gk6323_keyled_init_hw(panel);

	spin_lock_irqsave(&panel->lock, flags);
	panel->suspended = false;
	spin_unlock_irqrestore(&panel->lock, flags);

	gk6323_keyled_update(&panel->display);
	gk6323_keyled_start(panel);
	if (panel->input)
		enable_irq(panel->irq);
	if (panel->display.message_len > panel->display.num_chars &&
	    panel->display.scroll_rate)
		mod_timer(&panel->display.timer,
			  jiffies + panel->display.scroll_rate);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gk6323_keyled_pm_ops, gk6323_keyled_suspend,
				gk6323_keyled_resume);

static int gk6323_keyled_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_keyled *panel;
	struct clk *clk;
	int ret;

	panel = devm_kzalloc(dev, sizeof(*panel), GFP_KERNEL);
	if (!panel)
		return -ENOMEM;
	spin_lock_init(&panel->lock);
	panel->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(panel->base))
		return PTR_ERR(panel->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot get reference clock\n");
	if (clk_get_rate(clk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "expected a 24 MHz reference\n");

	gk6323_keyled_init_hw(panel);

	ret = gk6323_keyled_input(pdev, panel);
	if (ret)
		return ret;

	ret = linedisp_register(&panel->display, dev, KEYLED_DIGITS, &gk6323_keyled_ops);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, panel);
	if (panel->input)
		device_set_wakeup_capable(dev, true);

	gk6323_keyled_start(panel);
	return 0;
}

static void gk6323_keyled_remove(struct platform_device *pdev)
{
	struct gk6323_keyled *panel = platform_get_drvdata(pdev);

	linedisp_unregister(&panel->display);
	if (panel->input)
		devm_free_irq(&pdev->dev, panel->irq, panel);
	gk6323_keyled_stop(panel);
}

static const struct of_device_id gk6323_keyled_match[] = {
	{ .compatible = "goke,gk6323v100c-keyled" },
	{ }
};
MODULE_DEVICE_TABLE(of, gk6323_keyled_match);

static struct platform_driver gk6323_keyled_driver = {
	.probe = gk6323_keyled_probe,
	.remove = gk6323_keyled_remove,
	.driver = {
		.name = "gk6323-keyled",
		.of_match_table = gk6323_keyled_match,
		.pm = pm_sleep_ptr(&gk6323_keyled_pm_ops),
	},
};
module_platform_driver(gk6323_keyled_driver);

MODULE_IMPORT_NS("LINEDISP");
MODULE_DESCRIPTION("Goke GK6323V100C CT1642 front panel");
MODULE_LICENSE("GPL");
