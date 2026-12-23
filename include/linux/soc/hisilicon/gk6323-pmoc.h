/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_HISILICON_GK6323_PMOC_H
#define __LINUX_SOC_HISILICON_GK6323_PMOC_H

#include <linux/bits.h>
#include <linux/types.h>

#define GK6323_PMOC_WAKE_CEC		BIT(0)
#define GK6323_PMOC_WAKE_ETH		BIT(1)
#define GK6323_PMOC_WAKE_USB		BIT(2)
#define GK6323_PMOC_WAKE_GPIO		BIT(3)
#define GK6323_PMOC_WAKE_KEYLED		BIT(4)

#if IS_REACHABLE(CONFIG_RTC_DRV_GK6323_PMOC)
int gk6323_pmoc_set_wake_source(u32 flag, bool enable);
#else
static inline int gk6323_pmoc_set_wake_source(u32 flag, bool enable)
{
	return 0;
}
#endif

#endif /* __LINUX_SOC_HISILICON_GK6323_PMOC_H */
