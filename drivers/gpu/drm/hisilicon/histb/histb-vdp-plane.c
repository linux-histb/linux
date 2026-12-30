// SPDX-License-Identifier: GPL-2.0-only
/* GK6323 atomic plane state for the graphics fetchers and V0 HDR input. */
#include <drm/drm_atomic_helper.h>
#include <drm/drm_property.h>

#include "histb-vdp-internal.h"

static void gk6323_destroy_state(struct drm_plane *plane, struct drm_plane_state *state)
{
	struct histb_gk6323_plane_state *ps = to_histb_gk6323_state(state);

	drm_property_blob_put(ps->key);
	__drm_gem_destroy_shadow_plane_state(&ps->base);
	kfree(ps);
}

static void gk6323_reset(struct drm_plane *plane)
{
	struct histb_gk6323_plane_state *ps;

	ps = kzalloc(sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return;
	if (plane->state)
		gk6323_destroy_state(plane, plane->state);
	ps->alpha1555 = GK6323_ALPHA1555_DEFAULT;
	__drm_gem_reset_shadow_plane(plane, &ps->base);
}

static struct drm_plane_state *gk6323_duplicate_state(struct drm_plane *plane)
{
	struct histb_gk6323_plane_state *old, *ps;

	if (WARN_ON(!plane->state))
		return NULL;
	old = to_histb_gk6323_state(plane->state);
	ps = kzalloc(sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return NULL;
	ps->hdr_transfer = old->hdr_transfer;
	ps->alpha1555 = old->alpha1555;
	if (old->key)
		ps->key = drm_property_blob_get(old->key);
	__drm_gem_duplicate_shadow_plane_state(plane, &ps->base);
	return &ps->base.base;
}

static int gk6323_set_property(struct drm_plane *plane, struct drm_plane_state *state,
			       struct drm_property *prop, u64 value)
{
	struct histb_gk6323_plane_state *ps = to_histb_gk6323_state(state);
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);
	bool changed = false;

	if (prop == vdp->gk_hdr_transfer_prop && value <= HISTB_VDP_HDR_HLG) {
		ps->hdr_transfer = value;
		return 0;
	}
	if (prop == vdp->gk_alpha1555_prop) {
		ps->alpha1555 = value;
		return 0;
	}
	if (prop == vdp->gk_key_prop)
		return drm_property_replace_blob_from_id(plane->dev, &ps->key, value,
							 sizeof(struct drm_histb_colorkey),
							 -1, &changed);
	return -EINVAL;
}

static int gk6323_get_property(struct drm_plane *plane, const struct drm_plane_state *state,
			       struct drm_property *prop, u64 *value)
{
	const struct histb_gk6323_plane_state *ps = to_histb_gk6323_state_const(state);
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);

	if (prop == vdp->gk_hdr_transfer_prop)
		*value = ps->hdr_transfer;
	else if (prop == vdp->gk_alpha1555_prop)
		*value = ps->alpha1555;
	else if (prop == vdp->gk_key_prop)
		*value = ps->key ? ps->key->base.id : 0;
	else
		return -EINVAL;
	return 0;
}

const struct drm_plane_funcs histb_gk6323_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.format_mod_supported = histb_vdp_format_mod_supported,
	.reset = gk6323_reset,
	.atomic_duplicate_state = gk6323_duplicate_state,
	.atomic_destroy_state = gk6323_destroy_state,
	.atomic_set_property = gk6323_set_property,
	.atomic_get_property = gk6323_get_property,
};

bool histb_gk6323_gfx_valid(const struct drm_plane_state *ps)
{
	const struct histb_gk6323_plane_state *state = to_histb_gk6323_state_const(ps);
	const struct drm_histb_colorkey *key;
	unsigned int shift;

	if (!state->key)
		return true;

	key = state->key->data;
	if (key->flags & ~DRM_HISTB_COLORKEY_OUTSIDE ||
	    (key->max_rgb | key->min_rgb | key->mask_rgb) & GENMASK(31, 24))
		return false;
	for (shift = 0; shift < 24; shift += 8)
		if ((u8)(key->min_rgb >> shift) > (u8)(key->max_rgb >> shift))
			return false;
	return true;
}

bool histb_gk6323_gfx_modifier(u32 format, u64 modifier)
{
	if (modifier == DRM_FORMAT_MOD_HISTB_GK6323_CLUT_ALPHA)
		return format == DRM_FORMAT_C4 || format == DRM_FORMAT_C8;
	if (format == DRM_FORMAT_C1 || format == DRM_FORMAT_C2 || format == DRM_FORMAT_C4)
		return modifier == DRM_FORMAT_MOD_HISTB_GK6323_CLUT_LSB;
	return modifier == DRM_FORMAT_MOD_LINEAR;
}

const struct drm_format_info *histb_gk6323_format_info(u32 format, u64 modifier)
{
	static const struct drm_format_info ac44 = {
		.format = DRM_FORMAT_C4, .num_planes = 1, .cpp = { 1 },
		.hsub = 1, .vsub = 1, .has_alpha = true, .is_color_indexed = true,
	};
	static const struct drm_format_info ac88 = {
		.format = DRM_FORMAT_C8, .num_planes = 1, .cpp = { 2 },
		.hsub = 1, .vsub = 1, .has_alpha = true, .is_color_indexed = true,
	};

	if (modifier != DRM_FORMAT_MOD_HISTB_GK6323_CLUT_ALPHA)
		return NULL;
	if (format == DRM_FORMAT_C4)
		return &ac44;
	if (format == DRM_FORMAT_C8)
		return &ac88;
	return NULL;
}
