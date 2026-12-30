/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Pure power and automatic host/device role state machines for the
 * Goke GK6323V100C USB 2.0 PHY.
 */
#ifndef _GK6323_USB2_ROLE_SM_H
#define _GK6323_USB2_ROLE_SM_H

#define GK6323_AUTO_START_MS	3000
#define GK6323_HOST_DWELL_MS	1500
#define GK6323_DEVICE_DWELL_MS	1000

enum gk6323_usb2_activity {
	GK6323_ACTIVITY_OHCI,
	GK6323_ACTIVITY_EHCI,
	GK6323_ACTIVITY_GADGET,
};

/*
 * Explicit PHY power lifecycle serialized by priv->lock:
 *   OFF              -> PHY/controller clocks off and held in reset
 *   ON               -> powered normally during runtime
 *   SUSPEND_DEFERRED -> system-suspend power_off deferred HW-off to suspend_late
 *   SUSPENDED_OFF    -> suspend_late powered HW off for S3
 *   RESUMED_EARLY    -> resume_early powered HW back on ahead of controller resume
 */
enum gk6323_usb2_power_state {
	GK6323_USB2_PWR_OFF = 0,
	GK6323_USB2_PWR_ON,
	GK6323_USB2_PWR_SUSPEND_DEFERRED,
	GK6323_USB2_PWR_SUSPENDED_OFF,
	GK6323_USB2_PWR_RESUMED_EARLY,
};

/*
 * Explicit role-arbitration control state serialized by priv->role_lock:
 *   MANUAL        -> manual usb-role-switch control, not paused
 *   MANUAL_PAUSED -> manual mode while suspended/tearing down
 *   AUTO_ACTIVE   -> automatic host/device probing active
 *   AUTO_PAUSED   -> automatic mode paused across suspend/teardown
 */
enum gk6323_usb2_role_mode {
	GK6323_ROLE_MANUAL = 0,
	GK6323_ROLE_MANUAL_PAUSED,
	GK6323_ROLE_AUTO_ACTIVE,
	GK6323_ROLE_AUTO_PAUSED,
};

/* Last observed role during automatic dwell sampling (serialized by priv->lock). */
enum gk6323_usb2_role_sample {
	GK6323_SAMPLE_NONE = 0,
	GK6323_SAMPLE_HOST,
	GK6323_SAMPLE_DEVICE,
};

static inline bool gk6323_usb2_hw_is_on(enum gk6323_usb2_power_state state)
{
	return state == GK6323_USB2_PWR_ON ||
	       state == GK6323_USB2_PWR_SUSPEND_DEFERRED ||
	       state == GK6323_USB2_PWR_RESUMED_EARLY;
}

static inline unsigned int gk6323_usb2_wake_mask(unsigned int allowed,
						 unsigned long ports, bool device)
{
	/* DWC2 takes only the first host port when the data mux switches. */
	if (device)
		ports &= ~BIT(0);
	return allowed & ports;
}

static inline bool gk6323_usb2_role_is_auto(enum gk6323_usb2_role_mode mode)
{
	return mode == GK6323_ROLE_AUTO_ACTIVE ||
	       mode == GK6323_ROLE_AUTO_PAUSED;
}

static inline bool gk6323_usb2_role_is_paused(enum gk6323_usb2_role_mode mode)
{
	return mode == GK6323_ROLE_MANUAL_PAUSED ||
	       mode == GK6323_ROLE_AUTO_PAUSED;
}

static inline enum gk6323_usb2_role_mode
gk6323_usb2_role_mode_set_auto(enum gk6323_usb2_role_mode mode, bool enable)
{
	bool paused = gk6323_usb2_role_is_paused(mode);

	if (enable)
		return paused ? GK6323_ROLE_AUTO_PAUSED : GK6323_ROLE_AUTO_ACTIVE;
	return paused ? GK6323_ROLE_MANUAL_PAUSED : GK6323_ROLE_MANUAL;
}

static inline enum gk6323_usb2_role_mode
gk6323_usb2_role_mode_pause(enum gk6323_usb2_role_mode mode)
{
	return gk6323_usb2_role_is_auto(mode) ?
	       GK6323_ROLE_AUTO_PAUSED : GK6323_ROLE_MANUAL_PAUSED;
}

static inline enum gk6323_usb2_role_mode
gk6323_usb2_role_mode_resume(enum gk6323_usb2_role_mode mode)
{
	return gk6323_usb2_role_is_auto(mode) ?
	       GK6323_ROLE_AUTO_ACTIVE : GK6323_ROLE_MANUAL;
}

static inline enum gk6323_usb2_role_sample
gk6323_usb2_role_decide(enum gk6323_usb2_role_sample sample,
			bool current_device, unsigned long activity,
			bool disconnect, bool *next_device,
			unsigned int *delay_ms)
{
	unsigned long selected = current_device ?
		BIT(GK6323_ACTIVITY_GADGET) :
		(BIT(GK6323_ACTIVITY_OHCI) | BIT(GK6323_ACTIVITY_EHCI));
	enum gk6323_usb2_role_sample expected = current_device ?
		GK6323_SAMPLE_DEVICE : GK6323_SAMPLE_HOST;
	bool next = current_device;

	if (disconnect)
		next = false;
	else if (sample == expected && !(activity & selected))
		next = !current_device;

	*next_device = next;
	*delay_ms = next ? GK6323_DEVICE_DWELL_MS : GK6323_HOST_DWELL_MS;
	return next ? GK6323_SAMPLE_DEVICE : GK6323_SAMPLE_HOST;
}

#endif /* _GK6323_USB2_ROLE_SM_H */
