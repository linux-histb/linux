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
#include <linux/cleanup.h>
#include <linux/cpuidle.h>
#include <linux/device.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/rtc.h>
#include <linux/soc/hisilicon/gk6323-pmoc.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>

#define PMOC_WAKE_SEC		0x040
#define PMOC_WAKE_FLAGS		0x04c
#define PMOC_GPIO_WAKE		0x050
#define PMOC_CEC_WAKE_MASK	0x054
#define PMOC_CEC_PHYS_ADDR	0x058
#define PMOC_IR_ABI		0x05c
#define PMOC_IR_ABI_V1		0x49520001
#define PMOC_IR_PROFILE		0x060
#define PMOC_IR_KEY_LO		0x064
#define PMOC_IR_KEY_HI		0x068
#define PMOC_WAKE_KEY_LO	0xff0
#define PMOC_WAKE_KEY_HI	0xff4
#define PMOC_WAKE_REASON	0xff8
#define PMOC_STANDBY_SEC	0xffc

#define PMOC_WAKE_REASON_NONE	0
#define PMOC_WAKE_REASON_IR	1
#define PMOC_WAKE_REASON_TIMER	2
#define PMOC_WAKE_REASON_CEC	3
#define PMOC_WAKE_REASON_ETH	4
#define PMOC_WAKE_REASON_USB	5
#define PMOC_WAKE_REASON_GPIO	6
#define PMOC_WAKE_REASON_KEYLED	7
#define PMOC_WAKE_REASON_MAX	PMOC_WAKE_REASON_KEYLED

enum gk6323_pmoc_alarm_owner {
	PMOC_ALARM_LINUX,
	PMOC_ALARM_MCU,
	PMOC_ALARM_STOPPED,
};

struct gk6323_pmoc_rtc {
	void __iomem *base;
	struct rtc_device *rtc;
	spinlock_t lock;	/* Protects virtual clock, alarm and mailbox state */
	time64_t offset;
	time64_t alarm_time;
	struct hrtimer alarm_timer;
	struct syscore syscore;
	enum gk6323_pmoc_alarm_owner alarm_owner;
	bool alarm_enabled;
	u32 static_flags;
	u32 dynamic_flags;
	u8 gpio_mask;
	u8 gpio_pol;
	u8 gpio_lvl;
	u16 cec_addr_mask;
	bool cec_configured;
	u32 wakeup_reason;
	u64 wakeup_key;
	u64 ir_key;
	u8 ir_profile;
	u32 standby_seconds;
};

static DEFINE_SPINLOCK(gk6323_pmoc_global_lock);
static struct gk6323_pmoc_rtc *gk6323_pmoc_active;
static u16 gk6323_pmoc_cached_cec_mask;
static bool gk6323_pmoc_cached_cec_configured;

static void gk6323_pmoc_clear_wake_result_locked(struct gk6323_pmoc_rtc *priv)
{
	writel(0, priv->base + PMOC_WAKE_KEY_LO);
	writel(0, priv->base + PMOC_WAKE_KEY_HI);
	writel(0, priv->base + PMOC_WAKE_REASON);
	writel(0, priv->base + PMOC_STANDBY_SEC);
}

static void gk6323_pmoc_write_flags_locked(struct gk6323_pmoc_rtc *priv)
{
	u32 flags = priv->static_flags | priv->dynamic_flags;
	u16 cec_mask = priv->cec_addr_mask & 0x7fffU;
	u32 gpio_cfg = 0;

	if (priv->gpio_mask) {
		flags |= GK6323_PMOC_WAKE_GPIO;
		gpio_cfg = priv->gpio_mask |
			   ((u32)priv->gpio_pol << 8) |
			   ((u32)priv->gpio_lvl << 16);
	} else {
		flags &= ~GK6323_PMOC_WAKE_GPIO;
	}
	/*
	 * When the HDMI CEC adapter is explicitly disabled or unregistered
	 * (cec_configured && !cec_mask), suppress GK6323_PMOC_WAKE_CEC so
	 * 8051 standby never falls back to hijacking LA 4 (0x0010) on the wire.
	 */
	if (priv->cec_configured && !cec_mask)
		flags &= ~GK6323_PMOC_WAKE_CEC;

	writel(gpio_cfg, priv->base + PMOC_GPIO_WAKE);
	writel(cec_mask, priv->base + PMOC_CEC_WAKE_MASK);
	writel(flags, priv->base + PMOC_WAKE_FLAGS);
}

int gk6323_pmoc_set_wake_source(u32 flag, bool enable)
{
	struct gk6323_pmoc_rtc *priv;
	unsigned long gflags, flags;

	flag &= GK6323_PMOC_WAKE_ETH | GK6323_PMOC_WAKE_USB |
		GK6323_PMOC_WAKE_KEYLED;
	if (!flag)
		return -EINVAL;

	spin_lock_irqsave(&gk6323_pmoc_global_lock, gflags);
	priv = gk6323_pmoc_active;
	if (!priv) {
		spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);
		return -ENODEV;
	}

	spin_lock_irqsave(&priv->lock, flags);
	if (enable)
		priv->dynamic_flags |= flag;
	else
		priv->dynamic_flags &= ~flag;
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);

	return 0;
}
EXPORT_SYMBOL_GPL(gk6323_pmoc_set_wake_source);

int gk6323_pmoc_set_cec_addr_mask(u16 mask)
{
	struct gk6323_pmoc_rtc *priv;
	unsigned long gflags, flags;

	mask &= 0x7fffU;
	spin_lock_irqsave(&gk6323_pmoc_global_lock, gflags);
	gk6323_pmoc_cached_cec_mask = mask;
	gk6323_pmoc_cached_cec_configured = true;
	priv = gk6323_pmoc_active;
	if (priv) {
		spin_lock_irqsave(&priv->lock, flags);
		priv->cec_addr_mask = mask;
		priv->cec_configured = true;
		gk6323_pmoc_write_flags_locked(priv);
		spin_unlock_irqrestore(&priv->lock, flags);
	}
	spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);

	return 0;
}
EXPORT_SYMBOL_GPL(gk6323_pmoc_set_cec_addr_mask);

/* A single suspend snapshot. BL31 clears the path on resume and power-off. */
void gk6323_pmoc_set_cec_phys_addr(u16 addr)
{
	struct gk6323_pmoc_rtc *priv;

	guard(spinlock_irqsave)(&gk6323_pmoc_global_lock);
	priv = gk6323_pmoc_active;
	if (priv)
		writel(addr, priv->base + PMOC_CEC_PHYS_ADDR);
}
EXPORT_SYMBOL_GPL(gk6323_pmoc_set_cec_phys_addr);

static const char *gk6323_pmoc_reason_name(u32 reason)
{
	switch (reason) {
	case PMOC_WAKE_REASON_IR:
		return "ir";
	case PMOC_WAKE_REASON_TIMER:
		return "timer";
	case PMOC_WAKE_REASON_CEC:
		return "cec";
	case PMOC_WAKE_REASON_ETH:
		return "eth_wol";
	case PMOC_WAKE_REASON_USB:
		return "usb";
	case PMOC_WAKE_REASON_GPIO:
		return "gpio5";
	case PMOC_WAKE_REASON_KEYLED:
		return "keyled";
	default:
		return "none";
	}
}

static time64_t gk6323_pmoc_real_seconds(void)
{
	struct timespec64 now;

	/* The coarse seconds counter may still lag an absolute timer expiry. */
	ktime_get_real_ts64(&now);
	return now.tv_sec;
}

static time64_t gk6323_pmoc_rtc_now_locked(struct gk6323_pmoc_rtc *priv)
{
	return max_t(time64_t, gk6323_pmoc_real_seconds() + priv->offset, 0);
}

static int gk6323_pmoc_set_countdown_locked(struct gk6323_pmoc_rtc *priv)
{
	u32 wake_sec = 0;

	if (priv->alarm_enabled && device_may_wakeup(priv->rtc->dev.parent)) {
		/* The last check runs in syscore, possibly with timekeeping frozen. */
		time64_t now = div_u64(ktime_get_real_fast_ns(), NSEC_PER_SEC);
		time64_t delta = priv->alarm_time - max_t(time64_t, now + priv->offset, 0);

		if (delta <= 0) {
			writel(0, priv->base + PMOC_WAKE_SEC);
			return -EBUSY;
		}
		wake_sec = min_t(time64_t, delta, U32_MAX);
	}
	writel(wake_sec, priv->base + PMOC_WAKE_SEC);
	return 0;
}

static void gk6323_pmoc_program_alarm_locked(struct gk6323_pmoc_rtc *priv)
{
	time64_t deadline = priv->alarm_time - priv->offset;

	switch (priv->alarm_owner) {
	case PMOC_ALARM_LINUX:
		if (priv->alarm_enabled)
			hrtimer_start(&priv->alarm_timer,
				      ktime_set(max_t(time64_t, deadline, 0), 0),
				      HRTIMER_MODE_ABS);
		else
			hrtimer_try_to_cancel(&priv->alarm_timer);
		break;
	case PMOC_ALARM_MCU:
		if (gk6323_pmoc_set_countdown_locked(priv))
			pm_wakeup_hard_event(priv->rtc->dev.parent);
		break;
	case PMOC_ALARM_STOPPED:
		break;
	}
}

static bool gk6323_pmoc_take_due_alarm_locked(struct gk6323_pmoc_rtc *priv)
{
	if (!priv->alarm_enabled || priv->alarm_time > gk6323_pmoc_rtc_now_locked(priv))
		return false;

	priv->alarm_enabled = false;
	return true;
}

static enum hrtimer_restart gk6323_pmoc_alarm_expired(struct hrtimer *timer)
{
	struct gk6323_pmoc_rtc *priv = container_of(timer, struct gk6323_pmoc_rtc,
						    alarm_timer);
	struct device *dev = priv->rtc->dev.parent;
	unsigned long flags;
	bool expired = false;

	spin_lock_irqsave(&priv->lock, flags);
	if (priv->alarm_owner == PMOC_ALARM_LINUX && priv->alarm_enabled) {
		expired = gk6323_pmoc_take_due_alarm_locked(priv);
		/* Recheck a concurrent alarm replacement or backwards clock step. */
		if (!expired)
			gk6323_pmoc_program_alarm_locked(priv);
	}
	spin_unlock_irqrestore(&priv->lock, flags);

	if (expired) {
		if (pm_suspend_in_progress() && device_may_wakeup(dev))
			pm_wakeup_hard_event(dev);
		rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);
	}

	return HRTIMER_NORESTART;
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
	priv->offset = target - gk6323_pmoc_real_seconds();
	gk6323_pmoc_program_alarm_locked(priv);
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
	gk6323_pmoc_program_alarm_locked(priv);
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
	gk6323_pmoc_program_alarm_locked(priv);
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
	u64 key;

	spin_lock_irqsave(&priv->lock, flags);
	key = priv->wakeup_key;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "0x%08llx\n", key);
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

static ssize_t gk6323_pmoc_flag_show(struct device *dev, u32 flag, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&priv->lock, flags);
	enabled = !!(priv->static_flags & flag);
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "%u\n", enabled ? 1 : 0);
}

static ssize_t gk6323_pmoc_flag_store(struct device *dev, u32 flag,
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
	if (val)
		priv->static_flags |= flag;
	else
		priv->static_flags &= ~flag;
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	return count;
}

static ssize_t cec_wake_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&priv->lock, flags);
	enabled = (priv->static_flags & GK6323_PMOC_WAKE_CEC) &&
		  !(priv->cec_configured && !priv->cec_addr_mask);
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "%u\n", enabled ? 1 : 0);
}

static ssize_t cec_wake_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long gflags, flags;
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;

	spin_lock_irqsave(&gk6323_pmoc_global_lock, gflags);
	spin_lock_irqsave(&priv->lock, flags);
	if (val) {
		priv->static_flags |= GK6323_PMOC_WAKE_CEC;
		if (priv->cec_configured && !priv->cec_addr_mask) {
			priv->cec_configured = false;
			gk6323_pmoc_cached_cec_configured = false;
		}
	} else {
		priv->static_flags &= ~GK6323_PMOC_WAKE_CEC;
	}
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);

	return count;
}
static DEVICE_ATTR_RW(cec_wake);

static ssize_t keyled_wake_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	return gk6323_pmoc_flag_show(dev, GK6323_PMOC_WAKE_KEYLED, buf);
}

static ssize_t keyled_wake_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	return gk6323_pmoc_flag_store(dev, GK6323_PMOC_WAKE_KEYLED, buf, count);
}
static DEVICE_ATTR_RW(keyled_wake);

static ssize_t gpio_wake_mask_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;

	spin_lock_irqsave(&priv->lock, flags);
	val = priv->gpio_mask;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "0x%02x\n", val);
}

static ssize_t gpio_wake_mask_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);
	priv->gpio_mask = val;
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	return count;
}
static DEVICE_ATTR_RW(gpio_wake_mask);

static ssize_t gpio_wake_polarity_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;

	spin_lock_irqsave(&priv->lock, flags);
	val = priv->gpio_pol;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "0x%02x\n", val);
}

static ssize_t gpio_wake_polarity_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);
	priv->gpio_pol = val;
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	return count;
}
static DEVICE_ATTR_RW(gpio_wake_polarity);

static ssize_t gpio_wake_level_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;

	spin_lock_irqsave(&priv->lock, flags);
	val = priv->gpio_lvl;
	spin_unlock_irqrestore(&priv->lock, flags);

	return sysfs_emit(buf, "0x%02x\n", val);
}

static ssize_t gpio_wake_level_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u8 val;
	int ret;

	ret = kstrtou8(buf, 0, &val);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);
	priv->gpio_lvl = val;
	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	return count;
}
static DEVICE_ATTR_RW(gpio_wake_level);

/* The mailbox uses full wire words, including the upper bits of long frames. */
enum gk6323_ir_protocol {
	GK6323_IR_RC5 = 9,
	GK6323_IR_RC6 = 10,
};

static const struct {
	const char *name;
	u8 bits;
} gk6323_ir_profiles[] = {
	{ "default", 0 },
	{ "nec", 32 }, { "tc9012", 32 }, { "nec-2-header", 32 }, { "sony-12", 32 },
	{ "raw-12", 12 }, { "raw-nec", 32 }, { "raw-48", 48 }, { "raw-40", 40 },
	[GK6323_IR_RC5] = { "rc-5", 14 },
	[GK6323_IR_RC6] = { "rc-6-6a", 37 },
};

static int gk6323_pmoc_ir_parse(const char *buf, u64 *key)
{
	const char *space;
	unsigned int i;

	if (sysfs_streq(buf, "default")) {
		*key = 0;
		return 0;
	}

	space = strchr(buf, ' ');
	if (!space || kstrtou64(space + 1, 0, key))
		return -EINVAL;
	for (i = 1; i < ARRAY_SIZE(gk6323_ir_profiles); i++) {
		const char *name = gk6323_ir_profiles[i].name;

		if (strlen(name) != space - buf || strncmp(buf, name, space - buf))
			continue;
		if (*key >> gk6323_ir_profiles[i].bits)
			return -ERANGE;
		/* Start bits and the mode-6A header are part of the wire word. */
		if (i == GK6323_IR_RC5 && !(*key & BIT(13)))
			return -EINVAL;
		if (i == GK6323_IR_RC6 && (*key >> 32) != 0x1c)
			return -EINVAL;
		return i;
	}
	return -EINVAL;
}

static ssize_t ir_wake_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	u8 profile;
	u64 key;

	scoped_guard(spinlock_irqsave, &priv->lock) {
		profile = priv->ir_profile;
		key = priv->ir_key;
	}
	if (!profile)
		return sysfs_emit(buf, "default\n");
	return sysfs_emit(buf, "%s 0x%08llx\n", gk6323_ir_profiles[profile].name, key);
}

static ssize_t ir_wake_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	u64 key;
	int profile;

	profile = gk6323_pmoc_ir_parse(buf, &key);
	if (profile < 0)
		return profile;

	guard(spinlock_irqsave)(&priv->lock);
	priv->ir_profile = profile;
	priv->ir_key = key;
	return count;
}
static DEVICE_ATTR_RW(ir_wake);

static struct attribute *gk6323_pmoc_ir_attrs[] = {
	&dev_attr_ir_wake.attr,
	NULL
};

static const struct attribute_group gk6323_pmoc_ir_group = {
	.attrs = gk6323_pmoc_ir_attrs,
};

static void gk6323_pmoc_arm_ir(struct gk6323_pmoc_rtc *priv)
{
	lockdep_assert_held(&priv->lock);
	if (readl(priv->base + PMOC_IR_ABI) != PMOC_IR_ABI_V1)
		return;
	writel(lower_32_bits(priv->ir_key), priv->base + PMOC_IR_KEY_LO);
	writel(upper_32_bits(priv->ir_key), priv->base + PMOC_IR_KEY_HI);
	writel(priv->ir_profile, priv->base + PMOC_IR_PROFILE);
}

static struct attribute *gk6323_pmoc_rtc_attrs[] = {
	&dev_attr_wakeup_reason.attr,
	&dev_attr_wakeup_key.attr,
	&dev_attr_standby_seconds.attr,
	&dev_attr_cec_wake.attr,
	&dev_attr_keyled_wake.attr,
	&dev_attr_gpio_wake_mask.attr,
	&dev_attr_gpio_wake_polarity.attr,
	&dev_attr_gpio_wake_level.attr,
	NULL
};
ATTRIBUTE_GROUPS(gk6323_pmoc_rtc);

static bool gk6323_pmoc_s2idle_stops_timer(void)
{
	struct cpuidle_driver *drv = cpuidle_get_driver();
	int i;

	/* Default WFI keeps the architected timer IRQ. enter_s2idle freezes it. */
	if (!drv)
		return false;

	for (i = 1; i < drv->state_count; i++)
		if (drv->states[i].enter_s2idle)
			return true;

	return false;
}

static int gk6323_pmoc_rtc_suspend_noirq(struct device *dev)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	bool deep = pm_suspend_target_state == PM_SUSPEND_MEM;
	unsigned long flags;
	bool expired;

	spin_lock_irqsave(&priv->lock, flags);
	/* Only deep suspend starts the 8051. In s2idle Linux keeps the alarm. */
	if (deep) {
		expired = gk6323_pmoc_set_countdown_locked(priv) == -EBUSY;
		if (expired) {
			priv->alarm_enabled = false;
		} else {
			gk6323_pmoc_arm_ir(priv);
			priv->alarm_owner = PMOC_ALARM_MCU;
		}
	} else {
		expired = device_may_wakeup(dev) && gk6323_pmoc_take_due_alarm_locked(priv);
	}

	if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE && priv->alarm_enabled &&
	    device_may_wakeup(dev) && gk6323_pmoc_s2idle_stops_timer()) {
		spin_unlock_irqrestore(&priv->lock, flags);
		return -EBUSY;
	}

	gk6323_pmoc_write_flags_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	if (expired) {
		pm_wakeup_hard_event(dev);
		rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);
		return -EBUSY;
	}
	if (deep)
		hrtimer_cancel(&priv->alarm_timer);

	return 0;
}

static int gk6323_pmoc_syscore_suspend(void *data)
{
	struct gk6323_pmoc_rtc *priv = data;

	/*
	 * CPU offlining can consume the remaining seconds. Abort if due and
	 * let normal resume deliver the alarm after timekeeping is running.
	 */
	guard(spinlock)(&priv->lock);
	if (priv->alarm_owner == PMOC_ALARM_MCU)
		return gk6323_pmoc_set_countdown_locked(priv);

	return 0;
}

static const struct syscore_ops gk6323_pmoc_syscore_ops = {
	.suspend = gk6323_pmoc_syscore_suspend,
};

static void gk6323_pmoc_unregister_syscore(void *data)
{
	unregister_syscore(data);
}

static int gk6323_pmoc_rtc_resume(struct device *dev)
{
	struct gk6323_pmoc_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;
	u32 reason, standby_sec;
	u64 key;
	bool expired;

	spin_lock_irqsave(&priv->lock, flags);
	priv->dynamic_flags = 0;
	gk6323_pmoc_write_flags_locked(priv);
	reason = readl(priv->base + PMOC_WAKE_REASON);
	key = readl(priv->base + PMOC_WAKE_KEY_LO);
	if (reason == PMOC_WAKE_REASON_IR)
		key |= (u64)readl(priv->base + PMOC_WAKE_KEY_HI) << 32;
	standby_sec = readl(priv->base + PMOC_STANDBY_SEC);
	gk6323_pmoc_clear_wake_result_locked(priv);

	if (reason > PMOC_WAKE_REASON_MAX)
		reason = PMOC_WAKE_REASON_NONE;
	priv->wakeup_reason = reason;
	priv->wakeup_key = key;
	priv->standby_seconds = standby_sec;
	spin_unlock_irqrestore(&priv->lock, flags);

	/*
	 * SYS_CNT (0xf8008000) resets across S3 core power-off; inject the
	 * 8051 Always-On Timer0 elapsed standby duration into Linux wall/boot
	 * clocks and our virtual RTC base.
	 */
	if (standby_sec) {
		struct timespec64 sleep_ts = {
			.tv_sec = standby_sec,
			.tv_nsec = 0,
		};

		timekeeping_inject_sleeptime64(&sleep_ts);
	}

	/* An aborted suspend has no MCU wake reason or elapsed-time report. */
	spin_lock_irqsave(&priv->lock, flags);
	writel(0, priv->base + PMOC_WAKE_SEC);
	priv->alarm_owner = PMOC_ALARM_LINUX;
	expired = gk6323_pmoc_take_due_alarm_locked(priv);
	gk6323_pmoc_program_alarm_locked(priv);
	spin_unlock_irqrestore(&priv->lock, flags);

	dev_info(dev, "resumed: reason=%s key=0x%08llx standby=%us\n",
		 gk6323_pmoc_reason_name(reason), key, standby_sec);

	if (expired)
		rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);

	return 0;
}

static const struct dev_pm_ops gk6323_pmoc_rtc_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(gk6323_pmoc_rtc_suspend_noirq, NULL)
	SYSTEM_SLEEP_PM_OPS(NULL, gk6323_pmoc_rtc_resume)
};

static void gk6323_pmoc_clear_active(void *data)
{
	unsigned long gflags;

	spin_lock_irqsave(&gk6323_pmoc_global_lock, gflags);
	if (gk6323_pmoc_active == data)
		gk6323_pmoc_active = NULL;
	spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);
}

static void gk6323_pmoc_rtc_stop(struct platform_device *pdev)
{
	struct gk6323_pmoc_rtc *priv = platform_get_drvdata(pdev);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	priv->alarm_owner = PMOC_ALARM_STOPPED;
	priv->alarm_enabled = false;
	writel(0, priv->base + PMOC_WAKE_SEC);
	spin_unlock_irqrestore(&priv->lock, flags);
	hrtimer_cancel(&priv->alarm_timer);
}

static void gk6323_pmoc_rtc_shutdown(struct platform_device *pdev)
{
	struct gk6323_pmoc_rtc *priv = platform_get_drvdata(pdev);

	gk6323_pmoc_rtc_stop(pdev);
	guard(spinlock_irqsave)(&priv->lock);
	gk6323_pmoc_arm_ir(priv);
}

static int gk6323_pmoc_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_pmoc_rtc *priv;
	unsigned long gflags;
	u32 reason, key_hi, val;
	bool ir_v1;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	spin_lock_init(&priv->lock);
	hrtimer_setup(&priv->alarm_timer, gk6323_pmoc_alarm_expired,
		      CLOCK_REALTIME, HRTIMER_MODE_ABS);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	ir_v1 = readl(priv->base + PMOC_IR_ABI) == PMOC_IR_ABI_V1;
	reason = readl(priv->base + PMOC_WAKE_REASON);
	key_hi = readl(priv->base + PMOC_WAKE_KEY_HI);
	if (reason >= PMOC_WAKE_REASON_IR && reason <= PMOC_WAKE_REASON_MAX &&
	    (!key_hi || (ir_v1 && reason == PMOC_WAKE_REASON_IR && key_hi <= U16_MAX))) {
		priv->wakeup_reason = reason;
		priv->wakeup_key = (u64)key_hi << 32 | readl(priv->base + PMOC_WAKE_KEY_LO);
		priv->standby_seconds = readl(priv->base + PMOC_STANDBY_SEC);
	}
	gk6323_pmoc_clear_wake_result_locked(priv);

	if (of_property_read_bool(dev->of_node, "goke,cec-wake-default"))
		priv->static_flags |= GK6323_PMOC_WAKE_CEC;
	if (of_property_read_bool(dev->of_node, "goke,keyled-wake-default"))
		priv->static_flags |= GK6323_PMOC_WAKE_KEYLED;
	if (!of_property_read_u32(dev->of_node, "goke,gpio-wake-mask", &val))
		priv->gpio_mask = val & 0xff;
	if (!of_property_read_u32(dev->of_node, "goke,gpio-wake-polarity", &val))
		priv->gpio_pol = val & 0xff;
	if (!of_property_read_u32(dev->of_node, "goke,gpio-wake-level", &val))
		priv->gpio_lvl = val & 0xff;

	writel(0, priv->base + PMOC_WAKE_SEC);

	platform_set_drvdata(pdev, priv);
	if (ir_v1) {
		ret = devm_device_add_group(dev, &gk6323_pmoc_ir_group);
		if (ret)
			return ret;
	}
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	spin_lock_irqsave(&gk6323_pmoc_global_lock, gflags);
	writel(0, priv->base + PMOC_CEC_PHYS_ADDR);
	priv->cec_addr_mask = gk6323_pmoc_cached_cec_mask;
	priv->cec_configured = gk6323_pmoc_cached_cec_configured;
	gk6323_pmoc_write_flags_locked(priv);
	gk6323_pmoc_active = priv;
	spin_unlock_irqrestore(&gk6323_pmoc_global_lock, gflags);

	ret = devm_add_action_or_reset(dev, gk6323_pmoc_clear_active, priv);
	if (ret)
		return ret;

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &gk6323_pmoc_rtc_ops;
	priv->rtc->range_min = 0;
	priv->rtc->range_max = RTC_TIMESTAMP_END_9999;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, priv->rtc->features);

	priv->syscore.ops = &gk6323_pmoc_syscore_ops;
	priv->syscore.data = priv;
	register_syscore(&priv->syscore);
	ret = devm_add_action_or_reset(dev, gk6323_pmoc_unregister_syscore, &priv->syscore);
	if (ret)
		return ret;

	ret = devm_rtc_register_device(priv->rtc);
	if (ret)
		gk6323_pmoc_rtc_stop(pdev);

	return ret;
}

static const struct of_device_id gk6323_pmoc_rtc_of_match[] = {
	{ .compatible = "goke,gk6323v100c-pmoc-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gk6323_pmoc_rtc_of_match);

static struct platform_driver gk6323_pmoc_rtc_driver = {
	.probe = gk6323_pmoc_rtc_probe,
	.remove = gk6323_pmoc_rtc_stop,
	.shutdown = gk6323_pmoc_rtc_shutdown,
	.driver = {
		.name = "gk6323-pmoc-rtc",
		.of_match_table = gk6323_pmoc_rtc_of_match,
		.dev_groups = gk6323_pmoc_rtc_groups,
		.pm = pm_sleep_ptr(&gk6323_pmoc_rtc_pm_ops),
		/* alarmtimer pins the first wake RTC and its module for the entire boot. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(gk6323_pmoc_rtc_driver);

MODULE_DESCRIPTION("Goke GK6323V100C PMOC 8051 virtual RTC and wakealarm driver");
MODULE_LICENSE("GPL");
