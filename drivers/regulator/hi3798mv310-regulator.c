// SPDX-License-Identifier: GPL-2.0-only
/* MV310 shared CPU/GPU/Core PWM arbitration with calibrated CPU voltage. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/device/bus.h>
#include <linux/energy_model.h>
#include <linux/hi3798cv200-thermal.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/syscore_ops.h>
#include <linux/workqueue.h>

#define MV310_MIN_UV 700000
#define GK6323_MIN_UV 720000
#define MV310_MAX_UV 1250000
#define GK6323_MAX_UV 1185000
#define GK6323_PWM_TOP_UV 1270000
#define GK6323_PWM_PERIOD 0xdd
#define MV310_STEP_UV 5000
#define MV310_PWM_CLASS 2
#define MV310_CPU 0
#define MV310_GPU 1

#define MV310_SC_GENM6 0x98
#define MV310_SC_GENM17 0xc4
#define MV310_SC_GENM18 0xc8
#define GK6323_SC_GENM13 0xb4
#define GK6323_SC_GENM13_LOW_TEMP 0x33333333U
#define GK6323_SC_GENY2 0xf08
#define MV310_SC_GENY3 0xf0c
#define GK6323_SC_GENY7 0xf1c
#define GK6323_DMC_DDR_TYPE 0x50
#define GK6323_GPU_LOW_BAND_HZ 540000000UL
/*
 * On GK6323V100C STBs, VDD_CPU, VDD_GPU, and VDD_CORE share PWM1 (0xf8a2301c).
 * Vendor 802 disables hardware AVS (cpu_avs_enable(1) early-returns and PMC
 * AVS clamp registers 0x36c..0x378 are never programmed) and uses the
 * userspace cpufreq governor, pinning the CPU vote at boot_uv as an implicit
 * VDD_CORE floor. With schedutil scaling both CPU and GPU dynamically, retain
 * open-loop headroom and keep the shared rail at or above boot_uv.
 */
#define GK6323_OPEN_LOOP_MARGIN_LOW_MV 60
#define GK6323_OPEN_LOOP_MARGIN_HIGH_MV 30

struct mv310_supply {
	struct device *dev;
	struct device *gpu_dev;
	struct notifier_block cpufreq_nb;
	struct notifier_block bus_nb;
	struct work_struct opp_work;
	void __iomem *pwm;
	struct regmap *sysctrl;
	struct mutex lock;
	struct mutex opp_lock;
	struct clk *cpu_clk;
	struct clk *gpu_clk;
	int vote[2];
	bool faulted;
	bool gk6323;
	bool gpu_calibrated;
	int min_uv;
	int max_uv;
	int core_floor_uv;
	int gpu_floor_uv;
	u32 gpu_low_base_mv;
	u32 gpu_high_base_mv;
	u32 ddr_type;
	bool calibration_valid;
	u32 corner_hpm;
	u32 k_800m;
	u32 b_800m;
	u32 max_800m;
	u32 k_1200m;
	u32 b_1200m;
	u32 max_1200m;
	u8 otp_add_800m;
	u8 otp_add_1200m;
	struct syscore syscore;
	u32 saved_pwm;
	bool pwm_saved;
};

static DEFINE_MUTEX(gk6323_supply_lock);
static struct mv310_supply *gk6323_active_supply;

static int mv310_load_calibration(struct device *dev,
				  struct mv310_supply *s)
{
	struct regmap *sysctrl;
	u32 genm6, genm17, genm18, geny3;
	u8 otp_800m, otp_1200m;
	int ret;

	sysctrl = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "hisilicon,sysctrl");
	if (IS_ERR(sysctrl))
		return PTR_ERR(sysctrl);
	s->sysctrl = sysctrl;

	ret = regmap_read(sysctrl, MV310_SC_GENM6, &genm6);
	if (ret)
		return ret;
	ret = regmap_read(sysctrl, MV310_SC_GENM17, &genm17);
	if (ret)
		return ret;
	ret = regmap_read(sysctrl, MV310_SC_GENM18, &genm18);
	if (ret)
		return ret;
	ret = regmap_read(sysctrl, MV310_SC_GENY3, &geny3);
	if (ret)
		return ret;

	ret = nvmem_cell_read_u8(dev, "cpu-800m", &otp_800m);
	if (ret)
		return ret;
	ret = nvmem_cell_read_u8(dev, "cpu-1200m", &otp_1200m);
	if (ret)
		return ret;

	s->corner_hpm = FIELD_GET(GENMASK(9, 0), genm6);
	s->k_800m = geny3 >> 16;
	s->b_800m = geny3 & 0xffff;
	s->max_800m = genm17 >> 16;
	s->k_1200m = genm18 >> 16;
	s->b_1200m = genm18 & 0xffff;
	s->max_1200m = genm6 >> 16;
	s->otp_add_800m = (otp_800m & BIT(7)) ? (otp_800m & 0xf) * 10 : 0;
	s->otp_add_1200m = (otp_1200m & BIT(7)) ? (otp_1200m & 0xf) * 10 : 0;

	if (!s->corner_hpm || s->b_800m < s->min_uv / 1000 ||
	    s->max_800m < s->min_uv / 1000 ||
	    s->b_1200m < s->min_uv / 1000 ||
	    s->max_1200m < s->min_uv / 1000)
		return -EINVAL;

	s->calibration_valid = true;
	dev_info(dev, "CPU voltage calibration loaded (HPM=%u, OTP=%u/%u mV)\n",
		 s->corner_hpm, s->otp_add_800m, s->otp_add_1200m);
	return 0;
}

static bool gk6323_is_low_temp(const struct mv310_supply *s)
{
	u32 marker = 0;

	if (!s->sysctrl || regmap_read(s->sysctrl, GK6323_SC_GENM13, &marker))
		return false;
	return marker == GK6323_SC_GENM13_LOW_TEMP;
}

static int gk6323_gpu_opp_uv(const struct mv310_supply *s, unsigned long rate)
{
	u32 mv;
	int uv;

	mv = rate <= GK6323_GPU_LOW_BAND_HZ ? s->gpu_low_base_mv :
					      s->gpu_high_base_mv;
	mv += GK6323_OPEN_LOOP_MARGIN_LOW_MV;
	if (gk6323_is_low_temp(s))
		mv += 50;
	uv = clamp_t(int, mv * 1000, s->min_uv, s->max_uv);
	if (s->core_floor_uv)
		uv = max(uv, s->core_floor_uv);
	return uv;
}

static int gk6323_gpu_floor_uv(const struct mv310_supply *s)
{
	unsigned long rate;

	if (!s->gk6323)
		return s->gpu_floor_uv;
	rate = s->gpu_clk ? clk_get_rate(s->gpu_clk) : GK6323_GPU_LOW_BAND_HZ + 1;
	return gk6323_gpu_opp_uv(s, rate);
}

static int gk6323_load_gpu_floor(struct device *dev, struct mv310_supply *s)
{
	struct regmap *dmc0;
	u32 geny2, genm17, drop, low, high, ddr_reg = 0;
	u8 trim, core_trim, gpu_add, core_add = 0;
	int ret;

	ret = regmap_read(s->sysctrl, GK6323_SC_GENY2, &geny2);
	if (ret)
		return ret;
	ret = regmap_read(s->sysctrl, MV310_SC_GENM17, &genm17);
	if (ret)
		return ret;
	ret = nvmem_cell_read_u8(dev, "gpu", &trim);
	if (ret)
		return ret;

	if (!nvmem_cell_read_u8(dev, "core", &core_trim) && (core_trim & BIT(7)))
		core_add = (core_trim & 0xf) * 10;
	/* Match vendor mpu_init_volt telemetry in SC_GENY7 (0xf8000f1c). */
	regmap_write(s->sysctrl, GK6323_SC_GENY7,
		     (s->corner_hpm << 16) | core_add);

	dmc0 = syscon_regmap_lookup_by_phandle_optional(dev->of_node, "goke,dmc0");
	if (IS_ERR(dmc0))
		return PTR_ERR(dmc0);
	if (dmc0 && !regmap_read(dmc0, GK6323_DMC_DDR_TYPE, &ddr_reg))
		s->ddr_type = ddr_reg & 0xf;

	/* The low GPU band uses the <=800 MHz CPU HPM curve. The high
	 * GPU band takes its own slope/intercept and the low GENM17 half.
	 */
	drop = (geny2 >> 16) * s->corner_hpm / 1000;
	if (drop > (geny2 & 0xffff))
		return -EINVAL;
	high = min((geny2 & 0xffff) - drop, genm17 & 0xffff);
	drop = s->k_800m * s->corner_hpm / 1000;
	if (drop > s->b_800m)
		return -EINVAL;
	low = min(s->b_800m - drop, s->max_800m);
	if (min(low, high) < s->min_uv / 1000)
		return -EINVAL;
	gpu_add = (trim & BIT(7)) ? (trim & 0xf) * 10 : 0;
	s->gpu_low_base_mv = low + gpu_add;
	s->gpu_high_base_mv = high + gpu_add;
	s->gpu_floor_uv = gk6323_gpu_opp_uv(s, GK6323_GPU_LOW_BAND_HZ + 1);
	/* Match stock/802: accept up to 1270 mV; PWM output clamps to s->max_uv. */
	return max(s->gpu_low_base_mv, s->gpu_high_base_mv) * 1000 <= GK6323_PWM_TOP_UV ?
		0 : -ERANGE;
}

static int mv310_cpu_band_uv(const struct mv310_supply *s, unsigned long rate)
{
	u32 k, b, max, otp_add, low_temp_add, margin_mv = 0;
	bool low_temp;
	u64 drop;
	int uv;

	if (rate > 1600000000)
		return -EINVAL;
	if (!s->calibration_valid)
		return s->max_uv;
	if (s->gk6323) {
		low_temp = gk6323_is_low_temp(s);
		if (rate == 400000000 || rate == 600000000 || rate == 800000000) {
			k = s->k_800m;
			b = s->b_800m;
			max = s->max_800m;
			otp_add = s->otp_add_800m;
			low_temp_add = (low_temp ? 50 : 0) +
				       (s->ddr_type == 3 ? 30 : 0);
			margin_mv = GK6323_OPEN_LOOP_MARGIN_LOW_MV;
		} else if (rate == 1200000000) {
			k = s->k_1200m;
			b = s->b_1200m;
			max = s->max_1200m;
			otp_add = s->otp_add_1200m;
			/* LPDDR4 (ddr_type 7/8) uses 0 mV low-temp delta at 1.2 GHz. */
			low_temp_add = (low_temp && s->ddr_type != 7 &&
					s->ddr_type != 8) ? 30 : 0;
			margin_mv = GK6323_OPEN_LOOP_MARGIN_HIGH_MV;
		} else if (rate == 1400000000 || rate == 1600000000) {
			k = 2590;
			b = 1870;
			max = s->max_uv / 1000;
			otp_add = 0;
			low_temp_add = 0;
			margin_mv = GK6323_OPEN_LOOP_MARGIN_HIGH_MV;
		} else {
			return -EINVAL;
		}
	} else {
		/* No characterized 1.6 GHz curve on MV310: retain ceiling. */
		if (rate == 1600000000)
			return s->max_uv;
		if (rate == 400000000 || rate == 600000000 || rate == 800000000) {
			k = s->k_800m;
			b = s->b_800m;
			max = s->max_800m;
			otp_add = s->otp_add_800m;
			low_temp_add = 50;
		} else if (rate == 1200000000) {
			k = s->k_1200m;
			b = s->b_1200m;
			max = s->max_1200m;
			otp_add = s->otp_add_1200m;
			low_temp_add = 30;
		} else {
			return -EINVAL;
		}
	}

	drop = div_u64((u64)k * s->corner_hpm, 1000);
	if (drop > b)
		return s->max_uv;
	b = min(b - (u32)drop, max);
	b += otp_add + low_temp_add + margin_mv;
	uv = clamp_t(int, b * 1000, s->min_uv, s->max_uv);
	if (s->core_floor_uv)
		uv = max(uv, s->core_floor_uv);
	return uv;
}

static int mv310_cpu_opp_uv(const struct mv310_supply *s, unsigned long rate)
{
	int uv, floor;

	uv = mv310_cpu_band_uv(s, rate);
	if (uv < 0 || !s->gk6323 || !s->calibration_valid)
		return uv;
	if (rate >= 1200000000) {
		floor = mv310_cpu_band_uv(s, 800000000);
		if (floor > uv)
			uv = floor;
	}
	if (rate >= 1400000000) {
		floor = mv310_cpu_band_uv(s, 1200000000);
		if (floor > uv)
			uv = floor;
	}
	return uv;
}

static int mv310_pwm_to_uv(const struct mv310_supply *s, u32 value)
{
	u32 period = value & 0xffff, duty = value >> 16;
	u64 delta;

	if (s->gk6323) {
		if (period != GK6323_PWM_PERIOD || !duty || duty > period)
			return -ERANGE;
		return GK6323_PWM_TOP_UV - (duty - 1) * (MV310_STEP_UV / 2);
	}

	/* Boot firmware may use a different period; voltage follows its ratio. */
	if (period < 2 || !duty || duty > period)
		return -ERANGE;
	delta = (u64)(duty - 1) * (MV310_MAX_UV - MV310_MIN_UV) /
		(period - 1);
	if (delta > MV310_MAX_UV - MV310_MIN_UV)
		return -ERANGE;
	return MV310_MAX_UV - delta;
}

static int mv310_write_uv(struct mv310_supply *s, int uv)
{
	u32 cur, period, duty, value;
	int cur_uv;

	if (uv < s->min_uv || uv > s->max_uv)
		return -ERANGE;
	if (s->gk6323) {
		period = GK6323_PWM_PERIOD;
		duty = (GK6323_PWM_TOP_UV - uv) / MV310_STEP_UV * 2 + 1;
	} else {
		period = ((MV310_MAX_UV - MV310_MIN_UV) * MV310_PWM_CLASS /
			  MV310_STEP_UV) + 1;
		duty = ((MV310_MAX_UV - uv) * MV310_PWM_CLASS /
			 MV310_STEP_UV) + 1;
	}
	value = period | duty << 16;
	cur = readl(s->pwm);
	if (cur == value)
		return 0;
	if (s->gk6323) {
		cur_uv = mv310_pwm_to_uv(s, cur);
		/* Match stock device_scale 1 ms delay before stepping voltage down. */
		if (cur_uv > 0 && uv < cur_uv)
			usleep_range(1000, 1500);
	}
	writel(value, s->pwm);
	if (readl(s->pwm) != value)
		return -EIO;
	/* Match the BSP's 10 ms DCDC settle window before APLL ramps up. */
	usleep_range(10000, 11000);
	return 0;
}

/* These two regulator objects represent votes, not independent power rails. */
static int mv310_get_voltage(struct regulator_dev *rdev)
{
	struct mv310_supply *s = rdev_get_drvdata(rdev);

	return READ_ONCE(s->vote[rdev_get_id(rdev)]);
}

static int mv310_write_vote(struct mv310_supply *s, int id, int uv)
{
	int old, cpu, target, ret;

	mutex_lock(&s->lock);
	if (s->faulted) {
		ret = -EIO;
		goto unlock;
	}
	cpu = mv310_cpu_opp_uv(s, clk_get_rate(s->cpu_clk));
	if (cpu < 0)
		cpu = s->max_uv;
	old = s->vote[id];
	s->vote[id] = uv;
	target = max(max(s->vote[0], s->vote[1]),
		     max(cpu, gk6323_gpu_floor_uv(s)));
	if (s->core_floor_uv)
		target = max(target, s->core_floor_uv);
	ret = mv310_write_uv(s, target);
	if (ret) {
		s->faulted = true;
		s->vote[id] = old;
		/* Best effort: put the shared rail at its ceiling after write failure. */
		mv310_write_uv(s, s->max_uv);
	}
unlock:
	mutex_unlock(&s->lock);
	return ret;
}

static int mv310_set_voltage(struct regulator_dev *rdev, int min_uv,
			     int max_uv, unsigned int *selector)
{
	struct mv310_supply *s = rdev_get_drvdata(rdev);
	int uv;

	uv = DIV_ROUND_UP(max(min_uv, s->min_uv), MV310_STEP_UV) * MV310_STEP_UV;
	if (uv > min(max_uv, s->max_uv))
		return -EINVAL;

	return mv310_write_vote(s, rdev_get_id(rdev), uv);
}

static int mv310_apply_cpu_vote(struct mv310_supply *s)
{
	int uv = mv310_cpu_opp_uv(s, clk_get_rate(s->cpu_clk));

	if (uv < 0)
		uv = s->max_uv;

	return mv310_write_vote(s, MV310_CPU, uv);
}

static const struct regulator_ops mv310_supply_ops = {
	.get_voltage = mv310_get_voltage,
	.set_voltage = mv310_set_voltage,
};

static const struct regulator_desc mv310_supplies[] = {
	{
		.name = "mv310-cpu-vote",
		.of_match = "cpu",
		.regulators_node = "regulators",
		.id = MV310_CPU,
		.ops = &mv310_supply_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.continuous_voltage_range = true,
	}, {
		.name = "mv310-gpu-vote",
		.of_match = "gpu",
		.regulators_node = "regulators",
		.id = MV310_GPU,
		.ops = &mv310_supply_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.continuous_voltage_range = true,
	},
};

/* cpufreq-dt owns the OPP table and creates it before this notification. */
static int mv310_set_opps_voltage(struct device *dev,
				  const struct mv310_supply *s)
{
	struct dev_pm_opp *opp;
	unsigned long rate = 0;
	int ret, uv;

	ret = dev_pm_opp_get_opp_count(dev);
	if (ret <= 0)
		return ret ? ret : -ENODEV;

	for (;;) {
		opp = dev_pm_opp_find_freq_ceil(dev, &rate);
		if (IS_ERR(opp))
			return PTR_ERR(opp) == -ERANGE ? 0 : PTR_ERR(opp);
		dev_pm_opp_put(opp);
		uv = mv310_cpu_opp_uv(s, rate);
		if (uv < 0)
			return uv;
		ret = dev_pm_opp_adjust_voltage(dev, rate, uv, uv, s->max_uv);
		if (ret)
			return ret;
		rate++;
	}
}

static int mv310_cpufreq_policy_notify(struct notifier_block *nb,
				       unsigned long event, void *data)
{
	struct mv310_supply *s = container_of(nb, struct mv310_supply,
						      cpufreq_nb);
	struct cpufreq_policy *policy = data;
	struct device *cpu;
	int ret;

	if (event != CPUFREQ_CREATE_POLICY || !policy || policy->cpu != 0)
		return NOTIFY_DONE;

	cpu = get_cpu_device(policy->cpu);
	if (!cpu) {
		dev_err(s->dev, "CPU0 device is unavailable for OPP calibration\n");
		return NOTIFY_DONE;
	}

	mutex_lock(&s->opp_lock);
	ret = mv310_set_opps_voltage(cpu, s);
	if (ret) {
		mutex_unlock(&s->opp_lock);
		dev_err(s->dev, "failed to calibrate CPU OPP voltages: %d\n", ret);
		return NOTIFY_DONE;
	}

	ret = mv310_apply_cpu_vote(s);
	mutex_unlock(&s->opp_lock);
	if (ret) {
		dev_err(s->dev, "failed to apply calibrated CPU voltage: %d\n", ret);
		return NOTIFY_DONE;
	}

	dev_info(s->dev, "CPU OPP voltages calibrated before policy startup\n");
	return NOTIFY_OK;
}

static int gk6323_set_gpu_opps_voltage(struct device *dev,
				       const struct mv310_supply *s)
{
	struct dev_pm_opp *opp;
	unsigned long rate = 0;
	int ret, uv;

	ret = dev_pm_opp_get_opp_count(dev);
	if (ret <= 0)
		return ret ? ret : -ENODEV;

	for (;;) {
		opp = dev_pm_opp_find_freq_ceil(dev, &rate);
		if (IS_ERR(opp))
			return PTR_ERR(opp) == -ERANGE ? 0 : PTR_ERR(opp);
		dev_pm_opp_put(opp);
		uv = gk6323_gpu_opp_uv(s, rate);
		ret = dev_pm_opp_adjust_voltage(dev, rate, uv, uv, s->max_uv);
		if (ret)
			return ret;
		rate++;
	}
}

static int gk6323_apply_gpu_vote(struct mv310_supply *s)
{
	return mv310_write_vote(s, MV310_GPU, gk6323_gpu_floor_uv(s));
}

static void gk6323_opp_work_fn(struct work_struct *work)
{
	struct mv310_supply *s = container_of(work, struct mv310_supply, opp_work);
	struct device *cpu, *gpu;
	bool log_gpu;

	mutex_lock(&gk6323_supply_lock);
	gpu = s->gpu_dev ? get_device(s->gpu_dev) : NULL;
	log_gpu = gpu && !s->gpu_calibrated;
	mutex_unlock(&gk6323_supply_lock);

	mutex_lock(&s->opp_lock);
	cpu = get_cpu_device(0);
	if (cpu && !mv310_set_opps_voltage(cpu, s) && em_pd_get(cpu))
		em_dev_update_chip_binning(cpu);
	if (gpu && !gk6323_set_gpu_opps_voltage(gpu, s)) {
		if (em_pd_get(gpu))
			em_dev_update_chip_binning(gpu);
		if (log_gpu) {
			mutex_lock(&gk6323_supply_lock);
			if (s->gpu_dev == gpu && !s->gpu_calibrated) {
				s->gpu_calibrated = true;
				dev_info(s->dev,
					 "GPU OPP voltages calibrated (HPM=%u)\n",
					 s->corner_hpm);
			}
			mutex_unlock(&gk6323_supply_lock);
		}
	}
	mv310_apply_cpu_vote(s);
	if (gpu)
		gk6323_apply_gpu_vote(s);
	mutex_unlock(&s->opp_lock);
	if (gpu)
		put_device(gpu);
}

static int gk6323_bus_notify(struct notifier_block *nb,
			     unsigned long action, void *data)
{
	struct mv310_supply *s = container_of(nb, struct mv310_supply, bus_nb);
	struct device *dev = data, *old = NULL;

	if (!of_device_is_compatible(dev->of_node, "goke,gk6323v100c-mali"))
		return NOTIFY_DONE;

	if (action == BUS_NOTIFY_BOUND_DRIVER) {
		mutex_lock(&gk6323_supply_lock);
		if (s->gpu_dev != dev) {
			old = s->gpu_dev;
			s->gpu_dev = get_device(dev);
			s->gpu_calibrated = false;
		}
		schedule_work(&s->opp_work);
		mutex_unlock(&gk6323_supply_lock);
		put_device(old);
	} else if (action == BUS_NOTIFY_UNBIND_DRIVER) {
		mutex_lock(&gk6323_supply_lock);
		if (s->gpu_dev == dev) {
			old = s->gpu_dev;
			s->gpu_dev = NULL;
			s->gpu_calibrated = false;
		}
		mutex_unlock(&gk6323_supply_lock);
		if (old) {
			flush_work(&s->opp_work);
			put_device(old);
		}
	}
	return NOTIFY_DONE;
}

void gk6323_regulator_notify_low_temp(void)
{
	mutex_lock(&gk6323_supply_lock);
	if (gk6323_active_supply)
		schedule_work(&gk6323_active_supply->opp_work);
	mutex_unlock(&gk6323_supply_lock);
}
EXPORT_SYMBOL_GPL(gk6323_regulator_notify_low_temp);

static void mv310_unregister_cpufreq_notifier(void *data)
{
	cpufreq_unregister_notifier(data, CPUFREQ_POLICY_NOTIFIER);
}

static void gk6323_cancel_opp_work(void *data)
{
	struct mv310_supply *s = data;
	struct device *old;

	cancel_work_sync(&s->opp_work);
	mutex_lock(&gk6323_supply_lock);
	old = s->gpu_dev;
	s->gpu_dev = NULL;
	s->gpu_calibrated = false;
	mutex_unlock(&gk6323_supply_lock);
	put_device(old);
}

static void gk6323_unregister_bus_notifier(void *data)
{
	bus_unregister_notifier(&platform_bus_type, data);
}

static void gk6323_clear_active_supply(void *data)
{
	mutex_lock(&gk6323_supply_lock);
	if (gk6323_active_supply == data)
		gk6323_active_supply = NULL;
	mutex_unlock(&gk6323_supply_lock);
}

static int gk6323_supply_syscore_suspend(void *data)
{
	struct mv310_supply *s = data;

	s->saved_pwm = readl(s->pwm);
	s->pwm_saved = true;
	return 0;
}

static void gk6323_supply_syscore_resume(void *data)
{
	struct mv310_supply *s = data;
	int cur_uv, saved_uv;

	if (!s->pwm_saved)
		return;
	s->pwm_saved = false;
	cur_uv = mv310_pwm_to_uv(s, readl(s->pwm));
	saved_uv = mv310_pwm_to_uv(s, s->saved_pwm);
	/*
	 * Never drop VDD_CPU below BootROM's boot voltage before cpufreq
	 * re-synchronizes APLL; only raise if the saved OPP was higher.
	 */
	if (saved_uv > 0 && (cur_uv < 0 || saved_uv > cur_uv)) {
		writel(s->saved_pwm, s->pwm);
		/* Match the vendor 10 ms DCDC settle time after S3 ramp-up. */
		mdelay(10);
	}
}

static const struct syscore_ops gk6323_supply_syscore_ops = {
	.suspend = gk6323_supply_syscore_suspend,
	.resume = gk6323_supply_syscore_resume,
};

static void gk6323_supply_unregister_syscore(void *data)
{
	unregister_syscore(data);
}

static int mv310_supply_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = {
		.dev = dev,
		.of_node = dev->of_node,
	};
	struct device *cpu;
	struct mv310_supply *s;
	struct regulator_dev *rdev;
	u32 pwm;
	int boot_uv, ret, i;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->gk6323 = of_device_is_compatible(dev->of_node, "goke,gk6323v100c-pwm-regulator");
	s->min_uv = s->gk6323 ? GK6323_MIN_UV : MV310_MIN_UV;
	s->max_uv = s->gk6323 ? GK6323_MAX_UV : MV310_MAX_UV;
	mutex_init(&s->lock);
	mutex_init(&s->opp_lock);
	s->pwm = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->pwm))
		return PTR_ERR(s->pwm);
	s->cpu_clk = devm_clk_get(dev, "cpu");
	if (IS_ERR(s->cpu_clk))
		return dev_err_probe(dev, PTR_ERR(s->cpu_clk), "CPU clock\n");
	if (s->gk6323) {
		s->gpu_clk = devm_clk_get_optional(dev, "gpu");
		if (IS_ERR(s->gpu_clk))
			return dev_err_probe(dev, PTR_ERR(s->gpu_clk), "GPU clock\n");
	}
	pwm = readl(s->pwm);
	boot_uv = mv310_pwm_to_uv(s, pwm);
	if (boot_uv < s->min_uv || boot_uv > s->max_uv)
		return -ERANGE;
	s->core_floor_uv = s->gk6323 ? boot_uv : 0;
	cpu = get_cpu_device(0);
	if (!cpu)
		return -EPROBE_DEFER;
	ret = mv310_load_calibration(dev, s);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (s->gk6323) {
		if (ret)
			return dev_err_probe(dev, ret, "CPU calibration unavailable\n");
		ret = gk6323_load_gpu_floor(dev, s);
		if (ret)
			return dev_err_probe(dev, ret, "GPU calibration unavailable\n");
	}
	if (ret)
		dev_warn(dev, "CPU calibration unavailable (%d); using %d mV\n",
			 ret, MV310_MAX_UV / 1000);

	/* Keep the firmware voltage until both consumers have supplied a vote. */
	s->vote[MV310_CPU] = s->gk6323 ? boot_uv : MV310_MAX_UV;
	s->vote[MV310_GPU] = s->gk6323 ? max(boot_uv, gk6323_gpu_floor_uv(s)) :
					 s->vote[MV310_CPU];
	ret = s->gk6323 ? mv310_apply_cpu_vote(s) : mv310_write_uv(s, MV310_MAX_UV);
	if (ret)
		return ret;

	s->cpufreq_nb.notifier_call = mv310_cpufreq_policy_notify;
	ret = cpufreq_register_notifier(&s->cpufreq_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return dev_err_probe(dev, ret, "CPUFreq policy notifier\n");
	ret = devm_add_action_or_reset(dev, mv310_unregister_cpufreq_notifier,
				       &s->cpufreq_nb);
	if (ret)
		return ret;

	if (s->gk6323) {
		INIT_WORK(&s->opp_work, gk6323_opp_work_fn);
		/*
		 * Register cancel_work_sync before notifiers so LIFO teardown
		 * stops new producers before draining opp_work.
		 */
		ret = devm_add_action_or_reset(dev, gk6323_cancel_opp_work, s);
		if (ret)
			return ret;

		/* Register before publishing regulators so deferred Lima probe cannot race. */
		s->bus_nb.notifier_call = gk6323_bus_notify;
		ret = bus_register_notifier(&platform_bus_type, &s->bus_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev,
					       gk6323_unregister_bus_notifier,
					       &s->bus_nb);
		if (ret)
			return ret;

		mutex_lock(&gk6323_supply_lock);
		gk6323_active_supply = s;
		mutex_unlock(&gk6323_supply_lock);
		ret = devm_add_action_or_reset(dev, gk6323_clear_active_supply, s);
		if (ret)
			return ret;
	}

	config.driver_data = s;
	for (i = 0; i < ARRAY_SIZE(mv310_supplies); i++) {
		rdev = devm_regulator_register(dev, &mv310_supplies[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "supply %d\n", i);
	}
	if (s->gk6323) {
		s->syscore.ops = &gk6323_supply_syscore_ops;
		s->syscore.data = s;
		register_syscore(&s->syscore);
		ret = devm_add_action_or_reset(dev,
					       gk6323_supply_unregister_syscore,
					       &s->syscore);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct of_device_id mv310_supply_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-pwm-regulator" },
	{ .compatible = "goke,gk6323v100c-pwm-regulator" },
	{ }
};

static struct platform_driver mv310_supply_driver = {
	.probe = mv310_supply_probe,
	.driver = {
		.name = "hi3798mv310-shared-supply",
		.of_match_table = mv310_supply_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mv310_supply_driver);
MODULE_DESCRIPTION("Hi3798MV310 shared CPU/GPU supply with calibrated CPU voltage");
MODULE_LICENSE("GPL");
