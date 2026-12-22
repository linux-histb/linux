// SPDX-License-Identifier: GPL-2.0-only
/*
 * Virtual RTC wakealarm and PMOC 8051 wakeup-mailbox driver for Goke
 * GK6323V100C SoCs.
 *
 * The GK6323V100C has no battery-backed hardware RTC; standby wakeups are
 * timed by the Always-On SP804 Timer0 driven by the 8051 PMOC MCU using
 * shared SRAM mailboxes at 0xf8407000..0xf8407fff.
 */

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/rtc.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>

#define PMOC_WAKE_SEC		0x040
#define PMOC_WAKE_FLAGS		0x04c
#define PMOC_WAKE_FLAG_CEC	BIT(0)
#define PMOC_WAKE_KEY_LO	0xff0
#define PMOC_WAKE_KEY_HI	0xff4
#define PMOC_WAKE_REASON	0xff8
#define PMOC_STANDBY_SEC	0xffc

#define PMOC_WAKE_REASON_NONE	0
#define PMOC_WAKE_REASON_IR	1
#define PMOC_WAKE_REASON_TIMER	2
#define PMOC_WAKE_REASON_CEC	3

struct gk6323_pmoc_rtc {
	void __iomem *base;
	struct rtc_device *rtc;
	spinlock_t lock;	/* Protects virtual clock, alarm and mailbox state */
	time64_t offset;
	time64_t alarm_time;
	bool alarm_enabled;
	bool cec_wake;
	u32 wakeup_reason;
	u32 wakeup_key;
	u32 standby_seconds;
};

static const char *gk6323_pmoc_reason_name(u32 reason)
{
	switch (reason) {
	case PMOC_WAKE_REASON_IR:
		return "ir";
	case PMOC_WAKE_REASON_TIMER:
		return "timer";
	case PMOC_WAKE_REASON_CEC:
		return "cec";
	default:
		return "none";
	}
}

static time64_t gk6323_pmoc_rtc_now_locked(struct gk6323_pmoc_rtc *priv)
{
	time64_t now = ktime_get_real_seconds() + priv->offset;

	return max_t(time64_t, now, 0);
}

static int gk6323_pmoc_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	time64_t now;

	spin_lock_irqsave(&priv->lock, flags);
	now = gk6323_pmoc_rtc_now_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	rtc_time64_to_tm(now, tm);
	return 0;
}

static int gk6323_pmoc_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	time64_t target = rtc_tm_to_time64(tm);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	priv->offset = target - ktime_get_real_seconds();
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static int gk6323_pmoc_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	rtc_time64_to_tm(priv->alarm_time, &alrm->time);
	alrm->enabled = priv->alarm_enabled;
	alrm->pending = 0;
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static int gk6323_pmoc_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	time64_t target = rtc_tm_to_time64(&alrm->time);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	priv->alarm_time = target;
	priv->alarm_enabled = alrm->enabled;
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static int gk6323_pmoc_rtc_alarm_irq_enable(struct device *dev,
					    unsigned int enabled)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	priv->alarm_enabled = !!enabled;
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static const struct rtc_class_ops gk6323_pmoc_rtc_ops = {
	.read_time		= gk6323_pmoc_rtc_read_time,
	.set_time		= gk6323_pmoc_rtc_set_time,
	.read_alarm		= gk6323_pmoc_rtc_read_alarm,
	.set_alarm		= gk6323_pmoc_rtc_set_alarm,
	.alarm_irq_enable	= gk6323_pmoc_rtc_alarm_irq_enable,
};

static ssize_t wakeup_reason_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reason;

	spin_lock_irqsave(&priv->lock, flags);
	reason = priv->wakeup_reason;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "%s\n", gk6323_pmoc_reason_name(reason));
}
static DEVICE_ATTR_RO(wakeup_reason);

static ssize_t wakeup_key_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 key;

	spin_lock_irqsave(&priv->lock, flags);
	key = priv->wakeup_key;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "0x%08x\n", key);
}
static DEVICE_ATTR_RO(wakeup_key);

static ssize_t standby_seconds_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 sec;

	spin_lock_irqsave(&priv->lock, flags);
	sec = priv->standby_seconds;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "%u\n", sec);
}
static DEVICE_ATTR_RO(standby_seconds);

static ssize_t cec_wake_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&priv->lock, flags);
	enabled = priv->cec_wake;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "%u\n", enabled ? 1 : 0);
}

static ssize_t cec_wake_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);
	priv->cec_wake = val;
	writel(val ? PMOC_WAKE_FLAG_CEC : 0, priv->base + PMOC_WAKE_FLAGS);
	spin_unlock_irqrestore(&priv->lock, flags);

	return count;
}
static DEVICE_ATTR_RW(cec_wake);

static struct attribute *gk6323_pmoc_rtc_attrs[] = {
	&dev_attr_wakeup_reason.attr,
	&dev_attr_wakeup_key.attr,
	&dev_attr_standby_seconds.attr,
	&dev_attr_cec_wake.attr,
	NULL
};
ATTRIBUTE_GROUPS(gk6323_pmoc_rtc);

static int gk6323_pmoc_rtc_suspend(struct device *dev)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 wake_sec = 0;
	u32 wake_flags;
	time64_t now;

	spin_lock_irqsave(&priv->lock, flags);
	now = gk6323_pmoc_rtc_now_locked(priv);
	if (device_may_wakeup(dev) && priv->alarm_enabled) {
		s64 delta = priv->alarm_time - now;

		if (delta <= 0) {
			priv->alarm_enabled = false;
			spin_unlock_irqrestore(&priv->lock, flags);
			pm_wakeup_event(dev, 0);
			rtc_update_irq(priv->rtc, 1, RTC_AF | RTC_IRQF);
			return -EBUSY;
		}
		wake_sec = clamp_t(s64, delta, 1, U32_MAX);
	}
	wake_flags = priv->cec_wake ? PMOC_WAKE_FLAG_CEC : 0;
	writel(wake_sec, priv->base + PMOC_WAKE_SEC);
	writel(wake_flags, priv->base + PMOC_WAKE_FLAGS);
	spin_unlock_irqrestore(&priv->lock, flags);

	if (wake_sec)
		dev_dbg(dev, "armed 8051 Timer0 wakealarm for %u s\n", wake_sec);

	return 0;
}

static int gk6323_pmoc_rtc_resume(struct device *dev)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reason, key_lo, standby_sec;
	bool timer_wake;

	spin_lock_irqsave(&priv->lock, flags);
	writel(0, priv->base + PMOC_WAKE_SEC);
	reason = readl(priv->base + PMOC_WAKE_REASON);
	key_lo = readl(priv->base + PMOC_WAKE_KEY_LO);
	standby_sec = readl(priv->base + PMOC_STANDBY_SEC);

	if (reason > PMOC_WAKE_REASON_CEC)
		reason = PMOC_WAKE_REASON_NONE;
	priv->wakeup_reason = reason;
	priv->wakeup_key = key_lo;
	priv->standby_seconds = standby_sec;
	timer_wake = (reason == PMOC_WAKE_REASON_TIMER);
	if (timer_wake)
		priv->alarm_enabled = false;
	spin_unlock_irqrestore(&priv->lock, flags);

	dev_info(dev, "resumed: reason=%s key=0x%08x standby=%us\n",
		 gk6323_pmoc_reason_name(reason), key_lo, standby_sec);

	if (timer_wake)
		rtc_update_irq(priv->rtc, 1, RTC_AF | RTC_IRQF);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gk6323_pmoc_rtc_pm_ops,
				gk6323_pmoc_rtc_suspend,
				gk6323_pmoc_rtc_resume);

static int gk6323_pmoc_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_pmoc_rtc *priv;
	u32 reason, key_hi;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	spin_lock_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	reason = readl(priv->base + PMOC_WAKE_REASON);
	key_hi = readl(priv->base + PMOC_WAKE_KEY_HI);
	if (reason >= PMOC_WAKE_REASON_IR && reason <= PMOC_WAKE_REASON_CEC &&
	    key_hi == 0) {
		priv->wakeup_reason = reason;
		priv->wakeup_key = readl(priv->base + PMOC_WAKE_KEY_LO);
		priv->standby_seconds = readl(priv->base + PMOC_STANDBY_SEC);
	}

	priv->cec_wake = of_property_read_bool(dev->of_node,
					       "goke,cec-wake-default");
	writel(0, priv->base + PMOC_WAKE_SEC);
	writel(priv->cec_wake ? PMOC_WAKE_FLAG_CEC : 0,
	       priv->base + PMOC_WAKE_FLAGS);

	platform_set_drvdata(pdev, priv);
	device_init_wakeup(dev, true);

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &gk6323_pmoc_rtc_ops;
	priv->rtc->range_min = 0;
	priv->rtc->range_max = RTC_TIMESTAMP_END_9999;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, priv->rtc->features);

	return devm_rtc_register_device(priv->rtc);
}

static const struct of_device_id gk6323_pmoc_rtc_of_match[] = {
	{ .compatible = "goke,gk6323v100c-pmoc-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gk6323_pmoc_rtc_of_match);

static struct platform_driver gk6323_pmoc_rtc_driver = {
	.probe = gk6323_pmoc_rtc_probe,
	.driver = {
		.name = "gk6323-pmoc-rtc",
		.of_match_table = gk6323_pmoc_rtc_of_match,
		.dev_groups = gk6323_pmoc_rtc_groups,
		.pm = pm_sleep_ptr(&gk6323_pmoc_rtc_pm_ops),
	},
};
module_platform_driver(gk6323_pmoc_rtc_driver);

MODULE_DESCRIPTION("Goke GK6323V100C PMOC 8051 virtual RTC and wakealarm driver");
MODULE_LICENSE("GPL");
