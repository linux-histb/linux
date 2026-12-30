/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef __SOC_HISILICON_GK6323_USB2_ROLE_H
#define __SOC_HISILICON_GK6323_USB2_ROLE_H

#include <linux/ioport.h>
#include <linux/kconfig.h>

struct phy;

#if IS_REACHABLE(CONFIG_PHY_HI3798MV310_USB2)
void gk6323_usb2_host_activity(struct phy *phy, resource_size_t controller, bool connected);
void gk6323_usb2_wake_port(struct phy *phy, unsigned int port);
void gk6323_usb2_gadget_activity(struct phy *phy, bool active);
void gk6323_usb2_gadget_disconnect(struct phy *phy, bool configured);
#else
static inline void gk6323_usb2_host_activity(struct phy *phy,
					    resource_size_t controller, bool connected)
{
}

static inline void gk6323_usb2_wake_port(struct phy *phy, unsigned int port)
{
}

static inline void gk6323_usb2_gadget_activity(struct phy *phy, bool active)
{
}

static inline void gk6323_usb2_gadget_disconnect(struct phy *phy, bool configured)
{
}
#endif
#endif
