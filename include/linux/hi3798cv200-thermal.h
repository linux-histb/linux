/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_HI3798CV200_THERMAL_H
#define _LINUX_HI3798CV200_THERMAL_H

struct device;

/* Serialized against provider removal; returns millidegrees Celsius. */
int hi3798cv200_avs_get_temp(int *temperature);

#if IS_ENABLED(CONFIG_REGULATOR_HI3798MV310)
void gk6323_regulator_notify_low_temp(void);
int gk6323_regulator_syscore_early_resume(void);
int gk6323_regulator_calibrate_gpu_opps(struct device *dev);
#else
static inline void gk6323_regulator_notify_low_temp(void)
{
}

static inline int gk6323_regulator_syscore_early_resume(void)
{
	return 0;
}

static inline int gk6323_regulator_calibrate_gpu_opps(struct device *dev)
{
	return 0;
}
#endif

#endif
