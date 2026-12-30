// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the HiSilicon Hi3798CV200, Hi3798MV310, and Goke GK6323V100C
 * Video Display Processor (VDP).
 */

#include <linux/align.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-fence.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/memremap.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include <dt-bindings/display/sdtv-standards.h>

#include <drm/bridge/histb-hdmi.h>
#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_client_event.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_of.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_property.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>
#include <drm/histb_drm.h>

#include <media/gk-tde-scanout.h>

#include "histb-vdp-ar-gb.h"
#include "histb-vdp-hdr.h"
#include "histb-vdp-internal.h"
#include "histb-vdp-pq-wbc.h"
#include "histb-vdp-zme.h"

#define HISTB_VDP_MAX_UPSCALE	4

static bool diag_g0_ar_gb;
module_param(diag_g0_ar_gb, bool, 0444);
MODULE_PARM_DESC(diag_g0_ar_gb, "Test GK6323 G0 AR+GB scanout from an opaque primary");

static const struct histb_vdp_soc_data histb_cv200_data = {
	.g0_ctrl = HISTB_VDP_G0_CTRL,
	.g0_upd = HISTB_VDP_G0_UPD,
	.gp0_upd = HISTB_VDP_GP0_UPD,
	.dhd0_ctrl = HISTB_VDP_DHD0_CTRL,
	.dhd0_underflow_irq = HISTB_VDP_DHD0_UNDERFLOW,
	.master_error_irqs = HISTB_VDP_MASTER_ERRORS,
	.max_width = HISTB_VDP_MAX_WIDTH,
	.max_height = HISTB_VDP_MAX_HEIGHT,
	.num_planes = HISTB_VDP_PLANE_COUNT,
};

static const struct histb_vdp_soc_data histb_mv310_data = {
	.g0_ctrl = MV310_G0_CTRL,
	.g0_upd = MV310_G0_UPD,
	.gp0_upd = MV310_GP0_UPD,
	.dhd0_ctrl = MV310_DHD0_CTRL,
	.dhd0_underflow_irq = HISTB_VDP_DHD0_UNDERFLOW,
	.master_error_irqs = HISTB_VDP_MASTER_ERRORS,
	/* BSP 98mv310/vdp_mac_define.c declares GFX0 capacity as 4096x2160. */
	.max_width = HISTB_VDP_MAX_WIDTH,
	.max_height = HISTB_VDP_MAX_HEIGHT,
	.num_planes = 1,
	.mv310 = true,
};

static const struct histb_vdp_soc_data histb_gk6323_data = {
	.g0_ctrl = MV310_G0_CTRL,
	.g0_upd = MV310_G0_UPD,
	.gp0_upd = MV310_GP0_UPD,
	.dhd0_ctrl = MV310_DHD0_CTRL,
	.dhd0_underflow_irq = HISTB_VDP_DHD0_UNDERFLOW,
	.master_error_irqs = 0,
	.max_width = HISTB_VDP_MAX_WIDTH,
	.max_height = HISTB_VDP_MAX_HEIGHT,
	/* Factory GFBG HAL: G1 control at 0x5800, FDR at 0x8c00. */
	.g1_layer_offset = 0x800,
	.g1_fdr_offset = 0x200,
	.num_planes = 2,
	.mv310 = true,
};

static const u32 histb_vdp_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static const u32 histb_gk6323_gfx_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ARGB1555,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_BGR565,
	DRM_FORMAT_ABGR1555,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_C1,
	DRM_FORMAT_C2,
	DRM_FORMAT_C4,
	DRM_FORMAT_C8,
};

static const u64 histb_gk6323_gfx_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_HISTB_GK6323_CLUT_LSB,
	DRM_FORMAT_MOD_HISTB_GK6323_CLUT_ALPHA,
	DRM_FORMAT_MOD_INVALID,
};

static const struct drm_prop_enum_list histb_gk6323_hdr_transfer_enum[] = {
	{ HISTB_VDP_HDR_NONE, "sdr" },
	{ HISTB_VDP_HDR_PQ, "hdr10" },
	{ HISTB_VDP_HDR_HLG, "hlg" },
};

static const u32 histb_vdp_v0_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
};

static const u32 histb_gk6323_v0_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV61,
	DRM_FORMAT_NV15,
	DRM_FORMAT_P010,
	DRM_FORMAT_YUV420_10BIT,
};

static const u64 histb_gk6323_v0_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_HISTB_GK6323_10BIT,
	DRM_FORMAT_MOD_INVALID,
};

static const u32 histb_gk6323_v1_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV61,
};

static const u32 histb_vdp_hdr_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_NV15,
	DRM_FORMAT_P010,
	DRM_FORMAT_YUV420_10BIT,
};

static const u64 histb_vdp_v0_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_HISTB_VDH_10BIT,
	DRM_FORMAT_MOD_INVALID,
};

static void histb_vdp_destroy_crtc_state(struct drm_simple_display_pipe *pipe,
					 struct drm_crtc_state *state)
{
	drm_property_blob_put(to_histb_vdp_crtc_state(state)->clut);
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_histb_vdp_crtc_state(state));
}

static void histb_vdp_reset_crtc(struct drm_simple_display_pipe *pipe)
{
	struct histb_vdp_crtc_state *state;

	/* Resume installs the current state as old_state for atomic replay. */
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return;
	if (pipe->crtc.state)
		histb_vdp_destroy_crtc_state(pipe, pipe->crtc.state);
	__drm_atomic_helper_crtc_reset(&pipe->crtc, &state->base);
	histb_vdp_pq_cfg_default(&state->pq);
	state->mixer.graphics = 1;
	state->mixer.output = 2;
	state->mixer.graphics_alpha = 0xff;
}

static struct drm_crtc_state *
histb_vdp_duplicate_crtc_state(struct drm_simple_display_pipe *pipe)
{
	struct histb_vdp_crtc_state *old, *state;

	if (WARN_ON(!pipe->crtc.state))
		return NULL;
	old = to_histb_vdp_crtc_state(pipe->crtc.state);
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(&pipe->crtc, &state->base);
	state->mixer = old->mixer;
	if (old->clut)
		state->clut = drm_property_blob_get(old->clut);
	state->pq = old->pq;
	state->hdr = old->hdr;
	state->hdr_eotf = old->hdr_eotf;
	state->gk_vhdr_mode = old->gk_vhdr_mode;
	state->gk_gfx_sdr_to_hdr = old->gk_gfx_sdr_to_hdr;
	state->g0_ar_gb_enabled = old->g0_ar_gb_enabled;
	return &state->base;
}

static int histb_vdp_pipe_check(struct drm_simple_display_pipe *pipe,
				struct drm_plane_state *plane_state,
				struct drm_crtc_state *crtc_state)
{
	struct histb_vdp *vdp = to_histb_vdp(pipe->crtc.dev);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_framebuffer *fb = plane_state->fb;
	bool can_scale = !vdp->soc->mv310 || vdp->soc->g1_layer_offset;
	int min_scale = DRM_PLANE_NO_SCALING;
	u64 address, end;
	u32 width, height;
	int ret;

	if (can_scale)
		min_scale /= HISTB_VDP_MAX_UPSCALE;
	ret = drm_atomic_helper_check_plane_state(plane_state, crtc_state, min_scale,
						  can_scale ? 4 << 16 : DRM_PLANE_NO_SCALING,
						  false, true);
	if (ret || !plane_state->visible)
		return ret;
	if (histb_vdp_pipe_mode_valid(pipe, mode) != MODE_OK)
		return -EINVAL;
	width = drm_rect_width(&plane_state->src) >> 16;
	height = drm_rect_height(&plane_state->src) >> 16;
	if (vdp->soc->g1_layer_offset) {
		/*
		 * Stock GFXCAPABILITY_Init (0x51743c / template 0x97c9e0) caps
		 * G0..G5 surfaces to 32..1920 x 32..1080; live GK6323 silicon
		 * underflows and drops the bottom half on native 3840x2160 G0
		 * at 4K60 (594 MHz). 4K modes scale G0 <= 1920x1080 via GP0 ZME.
		 */
		if (width < 32 || height < 32 || fb->width > 1920 || fb->height > 1080)
			return -EINVAL;
		if ((width != mode->hdisplay || height != mode->vdisplay) &&
		    (mode->flags & DRM_MODE_FLAG_INTERLACE))
			return -EINVAL;
	} else if (width != mode->hdisplay || height != mode->vdisplay) {
		/*
		 * Deliberately limit CV200 scaling to HD canvases and
		 * HD/UHD output (drv_hifb_config.h:353-354).
		 */
		if (vdp->soc->mv310 || width < 1280 || height < 720 ||
		    width > 1920 || height > 1080 || mode->hdisplay < 1280 ||
		    mode->vdisplay < 720 || mode->hdisplay > 3840 ||
		    mode->vdisplay > 2160)
			return -EINVAL;
	}

	if (!IS_ALIGNED(fb->pitches[0], HISTB_VDP_G0_STRIDE_UNIT) ||
	    fb->pitches[0] / HISTB_VDP_G0_STRIDE_UNIT >
		FIELD_MAX(HISTB_VDP_G0_STRIDE_MASK))
		return -EINVAL;

	if ((plane_state->src.x1 | plane_state->src.y1 |
	     drm_rect_width(&plane_state->src) | drm_rect_height(&plane_state->src)) &
	    0xffff)
		return -EINVAL;
	if (vdp->soc->g1_layer_offset) {
		struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, 0);
		u64 span;

		if (!obj)
			return -EINVAL;
		span = (u64)(fb->height - 1) * fb->pitches[0] +
		       drm_format_info_min_pitch(fb->format, 0, fb->width);
		if (fb->offsets[0] + span > obj->base.size ||
		    check_add_overflow((u64)obj->dma_addr, (u64)fb->offsets[0],
				       &address) ||
		    !address || !IS_ALIGNED(address, 16) ||
		    address >= GK6323_PHYS_DMA_LIMIT ||
		    span > GK6323_PHYS_DMA_LIMIT - address)
			return -EINVAL;
		if (obj->base.import_attach &&
		    !to_histb_vdp_shadow_object(&obj->base) &&
		    !histb_gk6323_direct_import(obj, fb->offsets[0] + span))
			return -EINVAL;
		return 0;
	}
	address = histb_vdp_plane_address(plane_state, 0);
	end = address + (u64)(height - 1) * fb->pitches[0] +
		drm_format_info_min_pitch(fb->format, 0, width) - 1;
	if (!IS_ALIGNED(address, 16) || end > U32_MAX)
		return -EINVAL;

	return 0;
}

static int histb_vdp_primary_atomic_check(struct drm_plane *plane,
					  struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, &vdp->pipe.crtc);

	if (!ps->crtc)
		return ps->fb ? -EINVAL : 0;
	return histb_vdp_pipe_check(&vdp->pipe, ps, cs);
}

static int histb_vdp_check_gp0(struct histb_vdp_mixer *mixer,
			       const struct drm_display_mode *mode,
			       const struct drm_plane_state *primary)
{
	u32 width, height, hratio, vratio;

	mixer->gp0_output = HISTB_VDP_SIZE(mode->hdisplay, mode->vdisplay);
	mixer->gp0_input = mixer->gp0_output;
	mixer->gp0_hsp = BIT(20) | HISTB_VDP_GP0_ZME_VH;
	mixer->gp0_vsr = BIT(12);
	if (!primary)
		return 0;
	width = drm_rect_width(&primary->src) >> 16;
	height = drm_rect_height(&primary->src) >> 16;
	if (width == mode->hdisplay && height == mode->vdisplay)
		return 0;
	/* GP0 scales the composition of G0/G1/G3, not one member. The full
	 * atomic snapshot includes unchanged graphics; VP0 video is independent.
	 */
	if (mixer->graphics_count != 1)
		return -EINVAL;
	hratio = div_u64((u64)width << 20, mode->hdisplay);
	vratio = div_u64((u64)height << 12, mode->vdisplay);
	if (!hratio || hratio > FIELD_MAX(HISTB_VDP_GP0_ZME_H_RATIO) ||
	    !vratio || vratio > FIELD_MAX(HISTB_VDP_GP0_ZME_V_RATIO))
		return -EINVAL;
	mixer->gp0_input = HISTB_VDP_SIZE(width, height);
	mixer->gp0_hsp = hratio | HISTB_VDP_GP0_ZME_VH |
		HISTB_VDP_GP0_ZME_H_FIR | HISTB_VDP_GP0_ZME_H_ENABLE;
	mixer->gp0_vsp = HISTB_VDP_GP0_ZME_V_FIR | HISTB_VDP_GP0_ZME_V_ENABLE;
	/* Match the live PQ median policy, including alpha, in each direction. */
	if (width < mode->hdisplay)
		mixer->gp0_hsp |= HISTB_VDP_GP0_ZME_MID;
	if (height < mode->vdisplay)
		mixer->gp0_vsp |= HISTB_VDP_GP0_ZME_MID;
	mixer->gp0_vsr = vratio;
	mixer->gp0_scaled = true;
	return 0;
}

static int histb_gk6323_check_gp0(struct histb_vdp_crtc_state *cs,
				  const struct drm_display_mode *mode,
				  const struct drm_plane_state *g0,
				  const struct drm_plane_state *g1)
{
	struct histb_vdp_mixer *mixer = &cs->mixer;
	bool g0_vis = histb_vdp_plane_visible(g0);
	bool g1_vis = histb_vdp_plane_visible(g1);
	bool g0_premulti = g0_vis &&
			   (g0->fb->format->has_alpha || g0->fb->format->is_color_indexed) &&
			   g0->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI;
	u32 sw, sh, hratio, vratio;

	if ((g0_vis && !histb_gk6323_gfx_valid(g0)) ||
	    (g1_vis && !histb_gk6323_gfx_valid(g1)))
		return -EINVAL;

	/* Even an empty full-width GP0 starves DHD0 at 4K60. */
	mixer->graphics_count = g0_vis + g1_vis;
	if (!mixer->graphics_count)
		return 0;

	/* The shared lookup path loses G1 pixels if both layers fetch indices. */
	if (g0_vis && g0->fb->format->is_color_indexed)
		mixer->clut_update = GK6323_GFX_CLUT_UPDATE(0);
	if (g1_vis && g1->fb->format->is_color_indexed) {
		if (mixer->clut_update)
			return -EINVAL;
		mixer->clut_update = GK6323_GFX_CLUT_UPDATE(1);
	}
	if (mixer->clut_update && !cs->clut)
		return -EINVAL;

	mixer->gp0_swap_rb = histb_gk6323_swap_rb((g0_vis ? g0 : g1)->fb->format->format);
	if (g0_vis && g1_vis &&
	    mixer->gp0_swap_rb != histb_gk6323_swap_rb(g1->fb->format->format))
		return -EINVAL;

	mixer->output = 2;
	/* Stock DRV_GFBG_HAL_GFX_SetPreMultEnable: depremult on G1 or premulti G0. */
	mixer->gp0_depremult = g1_vis || g0_premulti;
	mixer->gp0_output = MV310_SIZE(mode->hdisplay, mode->vdisplay);
	mixer->gp0_input = mixer->gp0_output;

	/* G1 needs an unscaled canvas. GP0 bypass underflows at 4K50/60. */
	if (!g0_vis)
		return mode->clock > 297000 ? -EINVAL : 0;
	sw = drm_rect_width(&g0->src) >> 16;
	sh = drm_rect_height(&g0->src) >> 16;
	if (sw < 32 || sh < 32 || sw > 1920 || sh > 1080)
		return -EINVAL;
	if (sw == mode->hdisplay && sh == mode->vdisplay)
		return 0;
	if (g1_vis || (mode->flags & DRM_MODE_FLAG_INTERLACE))
		return -EINVAL;

	hratio = div_u64((u64)sw << 20, mode->hdisplay);
	vratio = div_u64((u64)sh << 12, mode->vdisplay);
	if (!hratio || hratio > FIELD_MAX(HISTB_VDP_GP0_ZME_H_RATIO) ||
	    !vratio || vratio > FIELD_MAX(HISTB_VDP_GP0_ZME_V_RATIO))
		return -EINVAL;

	/*
	 * Stock GFXCAPABILITY_Init caps G0 source to <= 1920x1080, keeping GP0
	 * ZME inside the 2K line buffer (hfir_order = 1, tab_v = 0).
	 */
	mixer->gp0_input = MV310_SIZE(sw, sh);
	mixer->gp0_hsp = hratio | HISTB_VDP_GP0_ZME_H_ENABLE |
			 HISTB_VDP_GP0_ZME_H_FIR | HISTB_VDP_GP0_ZME_VH |
			 (hratio < BIT(20) ? HISTB_VDP_GP0_ZME_MID : 0);
	mixer->gp0_vsp = HISTB_VDP_GP0_ZME_V_ENABLE | HISTB_VDP_GP0_ZME_V_FIR |
			 (vratio < BIT(12) ? HISTB_VDP_GP0_ZME_MID : 0);
	mixer->gp0_vsr = vratio;
	mixer->gp0_coef_slot = histb_vdp_gk6323_gp0_zme_slot(hratio);
	mixer->gp0_scaled = true;
	return 0;
}

/* A contiguous linear primary needs only the DMA mapping and input fence. */
static int histb_vdp_primary_begin_access(struct drm_simple_display_pipe *pipe,
					  struct drm_plane_state *state)
{
	struct drm_crtc_state *cs;

	if (!state->fb)
		return 0;
	cs = drm_atomic_get_new_crtc_state(state->state, &pipe->crtc);
	if (!cs || !cs->active)
		return 0;
	if (!to_histb_vdp_crtc_state(cs)->mixer.g0_ar_gb &&
	    !to_histb_vdp_shadow_object(drm_gem_fb_get_obj(state->fb, 0)))
		return 0;

	return drm_gem_simple_kms_begin_shadow_fb_access(pipe, state);
}

static void histb_vdp_primary_end_access(struct drm_simple_display_pipe *pipe,
					 struct drm_plane_state *state)
{
	if (iosys_map_is_set(&to_drm_shadow_plane_state(state)->map[0]))
		drm_gem_simple_kms_end_shadow_fb_access(pipe, state);
}

static const struct drm_simple_display_pipe_funcs histb_vdp_pipe_funcs = {
	.mode_valid = histb_vdp_pipe_mode_valid,
	.disable = histb_vdp_pipe_disable,
	.update = histb_vdp_pipe_update,
	.check = histb_vdp_pipe_check,
	.enable_vblank = histb_vdp_enable_vblank,
	.disable_vblank = histb_vdp_disable_vblank,
	.reset_crtc = histb_vdp_reset_crtc,
	.duplicate_crtc_state = histb_vdp_duplicate_crtc_state,
	.destroy_crtc_state = histb_vdp_destroy_crtc_state,
	.begin_fb_access = histb_vdp_primary_begin_access,
	.end_fb_access = histb_vdp_primary_end_access,
	.reset_plane = drm_gem_simple_kms_reset_shadow_plane,
	.duplicate_plane_state = drm_gem_simple_kms_duplicate_shadow_plane_state,
	.destroy_plane_state = drm_gem_simple_kms_destroy_shadow_plane_state,
};

static int histb_vdp_crtc_set_property(struct drm_crtc *crtc,
				       struct drm_crtc_state *state,
				       struct drm_property *property, u64 value)
{
	struct histb_vdp *vdp = to_histb_vdp(crtc->dev);
	struct histb_vdp_crtc_state *cs = to_histb_vdp_crtc_state(state);

	if (property == vdp->gk_clut_prop) {
		bool changed = false;

		return drm_property_replace_blob_from_id(crtc->dev, &cs->clut, value,
							 GK6323_GFX_CLUT_SIZE, -1, &changed);
	}
	if (vdp->g0_ar_gb_prop && property == vdp->g0_ar_gb_prop) {
		cs->g0_ar_gb_enabled = value;
		cs->g0_ar_gb_requested = true;
		return 0;
	}
	if (property == vdp->pq_props[0]) {
		cs->pq.brightness = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[1]) {
		cs->pq.contrast = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[2]) {
		cs->pq.saturation = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[3]) {
		cs->pq.hue = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[4]) {
		cs->pq.sharpness = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[5]) {
		cs->pq.acc_level = min_t(u64, value, 100);
		return 0;
	}
	if (property == vdp->pq_props[6]) {
		cs->pq.lcacm_enable = value ? 1 : 0;
		return 0;
	}
	return -EINVAL;
}

static int histb_vdp_crtc_get_property(struct drm_crtc *crtc,
				       const struct drm_crtc_state *state,
				       struct drm_property *property, u64 *value)
{
	struct histb_vdp *vdp = to_histb_vdp(crtc->dev);
	const struct histb_vdp_crtc_state *cs =
		container_of_const(state, struct histb_vdp_crtc_state, base);

	if (property == vdp->gk_clut_prop) {
		*value = cs->clut ? cs->clut->base.id : 0;
		return 0;
	}
	if (vdp->g0_ar_gb_prop && property == vdp->g0_ar_gb_prop) {
		*value = cs->g0_ar_gb_enabled;
		return 0;
	}
	if (property == vdp->pq_props[0]) {
		*value = cs->pq.brightness;
		return 0;
	}
	if (property == vdp->pq_props[1]) {
		*value = cs->pq.contrast;
		return 0;
	}
	if (property == vdp->pq_props[2]) {
		*value = cs->pq.saturation;
		return 0;
	}
	if (property == vdp->pq_props[3]) {
		*value = cs->pq.hue;
		return 0;
	}
	if (property == vdp->pq_props[4]) {
		*value = cs->pq.sharpness;
		return 0;
	}
	if (property == vdp->pq_props[5]) {
		*value = cs->pq.acc_level;
		return 0;
	}
	if (property == vdp->pq_props[6]) {
		*value = cs->pq.lcacm_enable;
		return 0;
	}
	return -EINVAL;
}

static bool histb_vdp_ar_gb_eligible(struct histb_vdp *vdp,
				     const struct drm_crtc_state *cs,
				     const struct drm_plane_state *ps,
				     const struct drm_display_mode *mode)
{
	struct histb_g0_ar_gb_layout layout;
	const struct drm_framebuffer *fb;

	if (!diag_g0_ar_gb || !IS_ENABLED(CONFIG_VIDEO_GK6323_TDE) ||
	    vdp->soc != &histb_gk6323_data || !cs->active || !ps || !ps->fb ||
	    ps->plane != &vdp->pipe.plane || ps->crtc != &vdp->pipe.crtc ||
	    cs->plane_mask != drm_plane_mask(&vdp->pipe.plane) ||
	    (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN)))
		return false;

	fb = ps->fb;
	return fb->format->format == DRM_FORMAT_XRGB8888 &&
	       fb->modifier == DRM_FORMAT_MOD_LINEAR && ps->rotation == DRM_MODE_ROTATE_0 &&
	       !(fb->flags & DRM_MODE_FB_INTERLACED) && ps->alpha == 0xffff &&
	       histb_g0_ar_gb_layout(fb->width, fb->height, &layout) &&
	       fb->width == mode->hdisplay && fb->height == mode->vdisplay &&
	       !ps->src_x && !ps->src_y && ps->src_w == fb->width << 16 &&
	       ps->src_h == fb->height << 16 && !ps->crtc_x && !ps->crtc_y &&
	       ps->crtc_w == fb->width && ps->crtc_h == fb->height;
}

/*
 * Attaching/detaching the one-shot WBC_DHD0 writeback connector on an
 * already-active CRTC needs no DHD0 modeset; suppressing connectors_changed
 * avoids flicker/underflow and lets plane + PQ flushes run normally.
 */
static void histb_vdp_check_wb_only_connector(struct histb_vdp *vdp,
					      struct drm_atomic_state *state,
					      struct drm_crtc_state *cs,
					      const struct histb_vdp_crtc_state *old)
{
	struct drm_connector *conn;
	struct drm_connector_state *ocs, *ncs;
	u32 wb_bit;
	int i;

	if (!histb_vdp_wb_ready(vdp) || !cs->connectors_changed ||
	    cs->mode_changed || cs->active_changed ||
	    !old->base.active || !cs->active)
		return;

	wb_bit = drm_connector_mask(&vdp->wb_conn.base);
	if ((cs->connector_mask ^ old->base.connector_mask) != wb_bit)
		return;

	for_each_oldnew_connector_in_state(state, conn, ocs, ncs, i) {
		if (conn == &vdp->wb_conn.base)
			continue;
		if (ocs->crtc != ncs->crtc ||
		    ocs->best_encoder != ncs->best_encoder ||
		    ocs->link_status != ncs->link_status ||
		    ocs->max_requested_bpc != ncs->max_requested_bpc ||
		    ocs->color_format != ncs->color_format ||
		    ocs->hdmi.broadcast_rgb != ncs->hdmi.broadcast_rgb)
			return;
	}
	cs->connectors_changed = false;
}

/* The CRTC check already requires equal red, green and blue entries. */
static bool histb_vdp_gamma_is_linear(const struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut;
	unsigned int i, count;

	if (!blob)
		return true;

	count = drm_color_lut_size(blob);
	if (count < 2)
		return false;
	lut = blob->data;
	for (i = 0; i < count; i++) {
		u32 expected = DIV_ROUND_CLOSEST_ULL((u64)i * U16_MAX, count - 1);

		if (abs_diff((u32)lut[i].red, expected) > 1)
			return false;
	}
	return true;
}

static bool histb_vdp_translucent(const struct drm_plane_state *ps)
{
	return ps->alpha < DRM_BLEND_ALPHA_OPAQUE || ps->fb->format->has_alpha ||
	       ps->fb->format->is_color_indexed || to_histb_gk6323_state_const(ps)->key;
}

static int histb_gk6323_atomic_check(struct histb_vdp *vdp,
				     struct drm_atomic_state *state,
				     struct drm_crtc_state *cs,
				     struct histb_vdp_crtc_state *new)
{
	struct drm_plane_state *g0_ps, *g1_ps, *v0_ps, *v1_ps;
	enum histb_vdp_hdr_eotf v0_transfer = HISTB_VDP_HDR_NONE;
	bool g0_vis, g1_vis, v0_vis, v1_vis;
	int ret;

	if (!vdp->soc->g1_layer_offset)
		return new->hdr ? -EINVAL : 0;

	g0_ps = drm_atomic_get_new_plane_state(state, histb_vdp_plane(vdp, 0));
	g1_ps = drm_atomic_get_new_plane_state(state, histb_vdp_plane(vdp, 1));
	v0_ps = vdp->num_planes > GK6323_V0_PLANE ?
		drm_atomic_get_new_plane_state(state,
					       histb_vdp_plane(vdp, GK6323_V0_PLANE)) :
		NULL;
	v1_ps = vdp->num_planes > GK6323_V0_PLANE + 1 ?
		drm_atomic_get_new_plane_state(state,
					       histb_vdp_plane(vdp, GK6323_V0_PLANE + 1)) :
		NULL;
	g0_vis = histb_vdp_plane_visible(g0_ps);
	g1_vis = histb_vdp_plane_visible(g1_ps);
	v0_vis = histb_vdp_plane_visible(v0_ps);
	v1_vis = histb_vdp_plane_visible(v1_ps);

	/* VHDR and GHDR apply gamma before CBM blends the two paths. */
	if ((v0_vis || v1_vis) &&
	    ((g0_vis && histb_vdp_translucent(g0_ps)) ||
	     (g1_vis && histb_vdp_translucent(g1_ps))) &&
	    !histb_vdp_gamma_is_linear(cs->gamma_lut))
		return -EINVAL;

	ret = histb_gk6323_check_gp0(new, &cs->adjusted_mode,
				     g0_ps, g1_ps);
	if (ret)
		return ret;

	/* CBM slots run bottom to top, with VP0 below any visible GP0. */
	if (v0_vis || v1_vis)
		new->mixer.output = (new->mixer.output << 4) | 1;

	if (v0_vis)
		v0_transfer = to_histb_gk6323_state(v0_ps)->hdr_transfer;

	if (!new->hdr) {
		if (v0_transfer == HISTB_VDP_HDR_PQ)
			new->gk_vhdr_mode = HISTB_VDP_VHDR_HDR10_TO_SDR;
		else if (v0_transfer == HISTB_VDP_HDR_HLG)
			new->gk_vhdr_mode = HISTB_VDP_VHDR_HLG_TO_SDR;
		if (new->gk_vhdr_mode != HISTB_VDP_VHDR_OFF &&
		    (cs->degamma_lut || cs->ctm || cs->gamma_lut))
			return -EINVAL;
		return 0;
	}

	/* Only GHDR converts SDR to HDR. Neither video layer can do so. */
	if (v1_vis || (v0_vis && v0_transfer == HISTB_VDP_HDR_NONE))
		return -EINVAL;
	if (v0_vis) {
		if (v0_transfer == HISTB_VDP_HDR_HLG &&
		    new->hdr_eotf == HISTB_VDP_HDR_PQ)
			new->gk_vhdr_mode = HISTB_VDP_VHDR_HLG_TO_PQ;
		else if (v0_transfer == HISTB_VDP_HDR_PQ &&
			 new->hdr_eotf == HISTB_VDP_HDR_HLG)
			new->gk_vhdr_mode = HISTB_VDP_VHDR_PQ_TO_HLG;
		if (new->gk_vhdr_mode != HISTB_VDP_VHDR_OFF &&
		    (cs->degamma_lut || cs->ctm || cs->gamma_lut))
			return -EINVAL;
		/*
		 * V0 carries HDR10/HLG video directly; any visible
		 * graphics plane is SDR OSD converted by GHDR.
		 */
		if (g0_vis || g1_vis) {
			if (new->hdr_eotf == HISTB_VDP_HDR_NONE ||
			    cs->degamma_lut || cs->ctm || cs->gamma_lut)
				return -EINVAL;
			new->gk_gfx_sdr_to_hdr = true;
		}
		return 0;
	}
	if (!g0_vis && !g1_vis)
		return 0;
	/*
	 * Preserve direct pass-through for a lone opaque XRGB8888 G0
	 * surface carrying pre-encoded PQ/HLG; convert other SDR
	 * graphics configurations via GHDR.
	 */
	if (g0_vis && !g1_vis && !histb_vdp_translucent(g0_ps) &&
	    g0_ps->fb->format->format == DRM_FORMAT_XRGB8888)
		return 0;
	if (new->hdr_eotf == HISTB_VDP_HDR_NONE ||
	    cs->degamma_lut || cs->ctm || cs->gamma_lut)
		return -EINVAL;
	new->gk_gfx_sdr_to_hdr = true;
	return 0;
}

static int histb_cv200_atomic_check(struct histb_vdp *vdp,
				    struct drm_atomic_state *state,
				    struct drm_crtc_state *cs,
				    struct histb_vdp_crtc_state *new)
{
	struct drm_plane_state *planes[HISTB_VDP_PLANE_COUNT] = {};
	struct drm_plane_state *ps;
	unsigned int id, rank, g = 0, v = 0, changes = 0;
	int group = -1, first = -1, ret;
	u8 alpha = 0xff;

	for (id = 0; id < HISTB_VDP_PLANE_COUNT; id++) {
		ps = drm_atomic_get_new_plane_state(state, histb_vdp_plane(vdp, id));
		if (histb_vdp_plane_visible(ps))
			planes[id] = ps;
	}
	/* Only group-contiguous order is representable by GP0/VP0 -> DHD0. */
	for (rank = 0; rank < HISTB_VDP_PLANE_COUNT; rank++) {
		for (id = 0; id < HISTB_VDP_PLANE_COUNT; id++) {
			int next = id < HISTB_VDP_GFX_COUNT ? 0 : 1;

			ps = planes[id];
			if (!ps || ps->normalized_zpos != rank)
				continue;
			if (group != next) {
				if (group >= 0 && ++changes > 1)
					return -EINVAL;
				group = next;
				if (first < 0)
					first = next;
			}
			if (!next) {
				new->mixer.graphics |= (histb_vdp_gfx_ids[id] + 1) << (4 * g++);
				alpha = ps->alpha >> 8;
			} else {
				new->mixer.video |= (id - HISTB_VDP_GFX_COUNT + 1) << (4 * v++);
				if (ps->color_encoding == DRM_COLOR_YCBCR_BT2020 && !new->hdr)
					return -EINVAL;
			}
		}
	}
	new->mixer.graphics_count = g;
	ret = histb_vdp_check_gp0(&new->mixer, &cs->adjusted_mode, planes[0]);
	if (ret)
		return ret;
	if (g == 1)
		new->mixer.graphics_alpha = alpha;
	if (g > 1) {
		for (id = 0; id < HISTB_VDP_GFX_COUNT; id++) {
			ps = planes[id];
			if (ps && ps->fb->format->has_alpha &&
			    ps->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI &&
			    ps->alpha != 0xffff)
				return -EINVAL;
		}
	}
	new->mixer.output = g && v ? (first ? 1 | (2 << 4) : 2 | (1 << 4)) :
			    g ? 2 : v ? 1 : 0;
	if (new->hdr) {
		ps = planes[HISTB_VDP_GFX_COUNT];
		if (g || v != 1 || !ps || !histb_vdp_ten_bit(ps->fb) ||
		    ps->color_encoding != DRM_COLOR_YCBCR_BT2020 ||
		    ps->color_range != DRM_COLOR_YCBCR_LIMITED_RANGE ||
		    ps->alpha != 0xffff)
			return -EINVAL;
	}
	return 0;
}

static bool histb_vdp_crtc_affected(struct drm_atomic_state *state, struct drm_crtc *crtc)
{
	struct drm_connector_state *old_conn, *new_conn;
	struct drm_plane_state *old_ps, *new_ps;
	struct drm_connector *connector;
	struct drm_plane *plane;
	int i;

	if (drm_atomic_get_new_crtc_state(state, crtc))
		return true;
	for_each_oldnew_plane_in_state(state, plane, old_ps, new_ps, i)
		if (old_ps->crtc == crtc || new_ps->crtc == crtc)
			return true;
	for_each_oldnew_connector_in_state(state, connector, old_conn, new_conn, i)
		if (old_conn->crtc == crtc || new_conn->crtc == crtc)
			return true;
	return false;
}

/* Classify the submitter before a nonblocking commit moves to a worker. */
static bool histb_vdp_explicit_recovery(struct drm_atomic_state *state, struct drm_crtc *crtc)
{
	struct drm_connector_state *prev, *next;
	struct drm_connector *connector;
	int i;

	for_each_oldnew_connector_in_state(state, connector, prev, next, i) {
		if (next->crtc != crtc || prev->link_status != DRM_LINK_STATUS_BAD ||
		    next->link_status != DRM_LINK_STATUS_GOOD)
			continue;

		if (current->mm)
			return true;
		/* Legacy fbdev set_config forces GOOD even on our own BAD hotplug. */
		if (prev->crtc == crtc)
			next->link_status = DRM_LINK_STATUS_BAD;
	}
	return false;
}

static bool histb_vdp_hdmi_unplugged(struct histb_vdp *vdp,
				     const struct drm_crtc_state *cs)
{
	struct drm_connector *connector = vdp->connector;

	return cs->connector_mask == drm_connector_mask(connector) &&
	       connector->force == DRM_FORCE_UNSPECIFIED &&
	       connector->status == connector_status_disconnected;
}

static int histb_vdp_atomic_check(struct drm_device *drm,
				  struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct drm_crtc *crtc = &vdp->pipe.crtc;
	struct drm_crtc_state *cs;
	struct drm_connector_state *connector;
	struct histb_vdp_crtc_state *new;
	const struct histb_vdp_crtc_state *old;
	struct drm_plane *plane;
	struct drm_plane_state *ps, *primary;
	u32 updates = 0;
	bool g0_ar_gb, g0_fault;
	int i, ret;

	if (!histb_vdp_crtc_affected(state, crtc))
		return drm_atomic_helper_check(drm, state);

	/* Capture caller-requested updates before adding the shared processing group. */
	for_each_new_plane_in_state(state, plane, ps, i)
		updates |= BIT(histb_vdp_plane_id(vdp, plane));
	cs = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(cs))
		return PTR_ERR(cs);
	new = to_histb_vdp_crtc_state(cs);
	old = to_histb_vdp_crtc_state(drm_atomic_get_old_crtc_state(state, crtc));
	new->plane_updates = updates;
	new->explicit_recovery = histb_vdp_explicit_recovery(state, crtc);
	connector = drm_atomic_get_new_connector_state(state, vdp->connector);
	if (connector) {
		/* fbcon can request the old mode again before the hotplug reprobe. */
		if (cs->active && !old->base.active && histb_vdp_hdmi_unplugged(vdp, cs))
			return -ENODEV;

		new->hdr = connector->crtc && connector->hdr_output_metadata;
		new->hdr_eotf = new->hdr ?
			histb_vdp_parse_hdr_eotf(connector->hdr_output_metadata) :
			HISTB_VDP_HDR_NONE;
	}
	if (new->hdr != old->hdr || new->hdr_eotf != old->hdr_eotf)
		cs->mode_changed = true;
	if (cs->active && READ_ONCE(vdp->scanout_fault))
		cs->mode_changed = true;
	/* Shared scalers and mixer order depend on every attached plane. */
	ret = drm_atomic_add_affected_planes(state, crtc);
	if (ret)
		return ret;
	primary = drm_atomic_get_new_plane_state(state, &vdp->pipe.plane);
	/* PM and non-diagnostic commits restore linear scanout cleanly. */
	if (!cs->active || state->duplicated)
		new->g0_ar_gb_enabled = false;
	if (!new->g0_ar_gb_requested && old->mixer.g0_ar_gb &&
	    (!cs->event || !cs->event->base.fence))
		new->g0_ar_gb_enabled = false;
	g0_ar_gb = new->g0_ar_gb_enabled;
	if (g0_ar_gb && (new->hdr || !histb_vdp_ar_gb_eligible(vdp, cs, primary, &cs->mode)))
		return -EINVAL;
	g0_fault = READ_ONCE(vdp->g0_ar_gb.fault);
	/* Keep compressed backing out of the ordinary flip/retire pipeline. */
	if ((cs->active && g0_fault) || g0_ar_gb != old->mixer.g0_ar_gb ||
	    (g0_ar_gb && ((updates & BIT(0)) || new->g0_ar_gb_requested)))
		cs->mode_changed = true;
	ret = drm_atomic_helper_check(drm, state);
	if (ret)
		return ret;
	if (vdp->soc->g1_layer_offset) {
		struct drm_plane *g1 = histb_vdp_plane(vdp, 1);

		if (drm_color_lut_check(cs->gamma_lut, DRM_COLOR_LUT_EQUAL_CHANNELS) ||
		    drm_color_lut_check(cs->degamma_lut, DRM_COLOR_LUT_EQUAL_CHANNELS))
			return -EINVAL;

		/* Only VHDR has a programmable degamma table. GHDR is fixed sRGB. */
		if (cs->degamma_lut &&
		    (histb_vdp_plane_visible(primary) ||
		     histb_vdp_plane_visible(drm_atomic_get_new_plane_state(state, g1))))
			return -EINVAL;
	}
	histb_vdp_check_wb_only_connector(vdp, state, cs, old);
	if (g0_ar_gb && (!primary->visible ||
	    !histb_vdp_ar_gb_eligible(vdp, cs, primary, &cs->adjusted_mode)))
		return -EINVAL;
	/* Report diagnostic modeset failures through the output fence. */
	if ((g0_ar_gb || (new->g0_ar_gb_requested && (old->mixer.g0_ar_gb || g0_fault))) &&
	    drm_atomic_crtc_needs_modeset(cs) && cs->event && cs->event->base.file_priv)
		return -EINVAL;
	new->mixer = (struct histb_vdp_mixer) { .graphics_alpha = 0xff };
	new->mixer.g0_ar_gb = g0_ar_gb;
	new->gk_vhdr_mode = HISTB_VDP_VHDR_OFF;
	new->gk_gfx_sdr_to_hdr = false;
	if (!cs->enable)
		return 0;
	if (cs->adjusted_mode.flags & DRM_MODE_FLAG_INTERLACE) {
		struct drm_plane_state *g0_ps;

		if (!vdp->cvbs || new->hdr ||
		    cs->connector_mask != drm_connector_mask(&vdp->cvbs->connector) ||
		    cs->plane_mask != drm_plane_mask(&vdp->pipe.plane))
			return -EINVAL;
		g0_ps = drm_atomic_get_new_plane_state(state, histb_vdp_plane(vdp, 0));
		return histb_gk6323_check_gp0(new, &cs->adjusted_mode,
					      g0_ps, NULL);
	}
	if (vdp->soc->mv310)
		return histb_gk6323_atomic_check(vdp, state, cs, new);
	return histb_cv200_atomic_check(vdp, state, cs, new);
}

static void histb_vdp_p010_fb_destroy(struct drm_framebuffer *fb)
{
	struct histb_vdp_p010_fb *packed = container_of(fb, struct histb_vdp_p010_fb, base);

	dma_free_wc(fb->dev->dev, 2 * packed->size, packed->packed, packed->dma);
	drm_gem_fb_destroy(fb);
}

static const struct drm_framebuffer_funcs histb_vdp_p010_fb_funcs = {
	.destroy = histb_vdp_p010_fb_destroy,
	.create_handle = drm_gem_fb_create_handle,
};

static struct drm_framebuffer *
histb_vdp_fb_create(struct drm_device *drm, struct drm_file *file,
		    const struct drm_format_info *info,
		    const struct drm_mode_fb_cmd2 *mode_cmd)
{
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct histb_vdp_p010_fb *packed;
	struct drm_framebuffer *fb;
	struct histb_vdp_tile_layout tile;
	u64 size;
	int ret;

	if (mode_cmd->pixel_format == DRM_FORMAT_YUV420_10BIT) {
		if (!(mode_cmd->flags & DRM_MODE_FB_MODIFIERS) ||
		    !histb_vdp_tile_modifier(vdp, mode_cmd->modifier[0]))
			return ERR_PTR(-EINVAL);
		fb = drm_gem_fb_create(drm, file, info, mode_cmd);
		if (IS_ERR(fb))
			return fb;
		ret = histb_vdp_tile_layout(fb, &tile);
		if (ret) {
			drm_framebuffer_put(fb);
			return ERR_PTR(ret);
		}
		return fb;
	}
	if (info->is_color_indexed) {
		if (!vdp->soc->g1_layer_offset ||
		    !histb_gk6323_gfx_modifier(info->format, mode_cmd->modifier[0]))
			return ERR_PTR(-EINVAL);
	} else if (mode_cmd->modifier[0] != DRM_FORMAT_MOD_LINEAR) {
		return ERR_PTR(-EINVAL);
	}
	if (!IS_ALIGNED(mode_cmd->pitches[0], HISTB_VDP_G0_STRIDE_UNIT) ||
	    mode_cmd->pitches[0] / HISTB_VDP_G0_STRIDE_UNIT > U16_MAX ||
	    !IS_ALIGNED(mode_cmd->offsets[0], HISTB_VDP_G0_STRIDE_UNIT))
		return ERR_PTR(-EINVAL);
	if (mode_cmd->pixel_format != DRM_FORMAT_P010)
		return drm_gem_fb_create(drm, file, info, mode_cmd);
	if ((vdp->soc->mv310 && !vdp->soc->g1_layer_offset) ||
	    (mode_cmd->width | mode_cmd->height) & 1 ||
	    mode_cmd->modifier[0] != DRM_FORMAT_MOD_LINEAR ||
	    mode_cmd->modifier[1] != DRM_FORMAT_MOD_LINEAR)
		return ERR_PTR(-EINVAL);
	packed = kzalloc(sizeof(*packed), GFP_KERNEL);
	if (!packed)
		return ERR_PTR(-ENOMEM);
	packed->pitch = ALIGN(DIV_ROUND_UP(mode_cmd->width, 4) * 5, 16);
	size = (u64)packed->pitch * mode_cmd->height / 2 * 3;
	if (packed->pitch > U16_MAX || size > SIZE_MAX / 2) {
		ret = -EINVAL;
		goto free_fb;
	}
	packed->size = size;
	/* Both banks must be ready before DRM publishes the framebuffer ID. */
	packed->packed = dma_alloc_wc(drm->dev, 2 * packed->size, &packed->dma, GFP_KERNEL);
	if (!packed->packed) {
		ret = -ENOMEM;
		goto free_fb;
	}
	if (!histb_vdp_dma_address_valid(vdp, packed->dma, 2 * packed->size)) {
		ret = -ERANGE;
		goto free_banks;
	}
	memset(packed->packed, 0, 2 * packed->size);
	ret = drm_gem_fb_init_with_funcs(drm, &packed->base, file, info, mode_cmd,
					 &histb_vdp_p010_fb_funcs);
	if (ret)
		goto free_banks;

	return &packed->base;

free_banks:
	dma_free_wc(drm->dev, 2 * packed->size, packed->packed, packed->dma);
free_fb:
	kfree(packed);
	return ERR_PTR(ret);
}

static void histb_vdp_commit_done(struct histb_vdp *vdp)
{
	if (atomic_dec_and_test(&vdp->pending_commits))
		wake_up(&vdp->commit_wq);
}

static int histb_vdp_atomic_commit(struct drm_device *drm,
				   struct drm_atomic_state *state, bool nonblock)
{
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, &vdp->pipe.crtc);
	int idx, ret;

	if (cs && cs->active && drm_atomic_crtc_needs_modeset(cs)) {
		const struct histb_vdp_crtc_state *new = to_histb_vdp_crtc_state(cs);
		const struct histb_vdp_crtc_state *old = to_histb_vdp_crtc_state(
			drm_atomic_get_old_crtc_state(state, &vdp->pipe.crtc));
		bool diagnostic = new->mixer.g0_ar_gb ||
				  (new->g0_ar_gb_requested && old->mixer.g0_ar_gb);

		if (diagnostic && (!cs->event || !cs->event->base.fence))
			return -EINVAL;
	}
	if (READ_ONCE(vdp->shutting_down) || !drm_dev_enter(drm, &idx))
		return -ENODEV;

	atomic_inc(&vdp->pending_commits);
	ret = drm_atomic_helper_commit(drm, state, nonblock);
	/* An async plane update completes inline without calling commit_tail. */
	if (ret || state->async_update)
		histb_vdp_commit_done(vdp);
	drm_dev_exit(idx);
	return ret;
}

static const struct drm_mode_config_funcs histb_vdp_mode_config_funcs = {
	.get_format_info = histb_gk6323_format_info,
	.fb_create = histb_vdp_fb_create,
	.atomic_check = histb_vdp_atomic_check,
	.atomic_commit = histb_vdp_atomic_commit,
};

/* Call only with live resources (atomic tail or the power-locked snapshot). */
static bool histb_vdp_ar_gb_latched(struct histb_vdp *vdp, u64 underflows, u64 master_errors)
{
	u32 address;
	int ret;

	if (!vdp->g0_ar_gb.held)
		return false;
	ret = readl_poll_timeout(vdp->base + GK6323_GFX_ACTIVE_AR_PAYLOAD, address,
				 address == vdp->g0_ar_gb.ar_payload,
				 1000, vdp->close_delay_us);
	/* Observe a full frame after the active payload has appeared. */
	return !ret && histb_vdp_wait_latch(vdp, 2) &&
	       !(readl(vdp->base + GK6323_GFX_DCMP_STATUS) & GK6323_GFX_DCMP_ERROR) &&
	       !(readl(vdp->base + GK6323_MST_BUS_ERR_STA) & GENMASK(5, 0)) &&
	       atomic64_read(&vdp->underflows) == underflows &&
	       atomic64_read(&vdp->master_errors) == master_errors;
}

static void histb_vdp_commit_live_update(struct histb_vdp *vdp,
					 struct drm_atomic_state *state,
					 struct drm_crtc_state *new_state)
{
	struct drm_crtc *crtc = &vdp->pipe.crtc;
	struct histb_vdp_crtc_state *cs = to_histb_vdp_crtc_state(new_state);
	struct histb_vdp_crtc_state *old = to_histb_vdp_crtc_state(
		drm_atomic_get_old_crtc_state(state, crtc));
	bool hdr_updated = false, pq_updated = false;
	u8 video_vis = 0;

	/*
	 * Stage VHDR/GHDR, SHARP/ACC/LCACM, and video CSC before
	 * histb_vdp_flush_inputs() fires any shadow UPD/REGUP pulse so
	 * live plane flips, 4K ZME transitions, HDR toggles, and PQ
	 * edits latch together on a single VSYNC boundary.
	 */
	if (vdp->soc->g1_layer_offset && vdp->gk_hdr_coef) {
		bool color_mgmt = new_state->degamma_lut ||
				  new_state->ctm ||
				  new_state->gamma_lut;
		bool video_changed = vdp->gk_video_staged != 0;
		bool pq_to_sdr = cs->gk_vhdr_mode == HISTB_VDP_VHDR_HDR10_TO_SDR;

		video_vis = histb_gk6323_video_next_visible(vdp);
		if (new_state->color_mgmt_changed ||
		    (pq_to_sdr && cs->pq.acc_level != old->pq.acc_level) ||
		    cs->mixer.gp0_swap_rb != old->mixer.gp0_swap_rb ||
		    cs->gk_gfx_sdr_to_hdr != old->gk_gfx_sdr_to_hdr ||
		    cs->gk_vhdr_mode != old->gk_vhdr_mode ||
		    cs->hdr_eotf != old->hdr_eotf ||
		    (color_mgmt && vdp->gk_vhdr_mask != video_vis) ||
		    (cs->gk_vhdr_mode != HISTB_VDP_VHDR_OFF &&
		     vdp->gk_vhdr_mask != (video_vis & BIT(0)))) {
			size_t hdr_off;

			vdp->gk_hdr_bank ^= 1;
			hdr_off = vdp->gk_hdr_bank *
				  HISTB_VDP_GK6323_HDR_COEF_SIZE;
			vdp->gk_vhdr_mask = histb_vdp_gk6323_color_setup(
				vdp->base,
				(u8 *)vdp->gk_hdr_coef + hdr_off,
				vdp->gk_hdr_coef_dma + hdr_off,
				new_state, video_vis,
				vdp->cvbs && vdp->cvbs->enabled,
				cs->hdr_eotf, cs->gk_vhdr_mode,
				cs->gk_gfx_sdr_to_hdr, cs->mixer.gp0_swap_rb, false);
			hdr_updated = true;
		} else if (pq_to_sdr && cs->pq.acc_level && (vdp->gk_video_staged & BIT(0))) {
			struct histb_vdp_acc_hist hist;

			/* Read the preceding frame before latching the staged V0 buffer. */
			histb_vdp_pq_read_acc_hist(&histb_vdp_mmio, vdp, &hist);
			hdr_updated = histb_vdp_gk6323_hdr_feedback(vdp->base, vdp->gk_hdr_coef,
								    vdp->gk_hdr_coef_dma,
								    &vdp->gk_hdr_bank, hist.bins);
		}
		if (memcmp(&cs->pq, &old->pq, sizeof(cs->pq)) ||
		    cs->hdr_eotf != old->hdr_eotf ||
		    video_changed) {
			unsigned int vid;

			histb_vdp_gk6323_pq_sync(vdp, cs, video_vis);
			for (vid = 0; vid < GK6323_VIDEO_COUNT; vid++) {
				struct drm_plane *vp;

				if (!(video_vis & BIT(vid)))
					continue;
				vp = histb_vdp_plane(vdp, GK6323_V0_PLANE + vid);
				if (vp && vp->state)
					histb_gk6323_video_csc(vdp, vid,
							       vp->state->color_encoding,
							       vp->state->color_range);
			}
			pq_updated = true;
		}
	}

	/* SHARP disable needs a V0 latch even after the last video plane leaves. */
	histb_vdp_flush_inputs(vdp, cs, old,
			       pq_updated ? video_vis | BIT(0) : 0, hdr_updated);
}

static void histb_vdp_settle_g0_ar_gb(struct histb_vdp *vdp,
				      struct drm_crtc_state *new_state,
				      bool g0_expected,
				      u64 underflows, u64 master_errors)
{
	bool ready = !new_state->active || vdp->powered;

	if (ready && g0_expected)
		ready = histb_vdp_ar_gb_latched(vdp, underflows, master_errors);
	else if (ready)
		ready = !vdp->g0_ar_gb.held;
	WRITE_ONCE(vdp->g0_ar_gb.fault, !ready);
	if (!ready)
		drm_err(&vdp->drm, "G0 AR+GB transition incomplete; stopping scanout\n");
}

static void histb_vdp_fault_work(struct work_struct *work)
{
	struct histb_vdp *vdp = container_of(to_delayed_work(work), struct histb_vdp, fault_work);
	struct drm_connector *connector;
	struct drm_crtc *crtc = &vdp->pipe.crtc;
	struct drm_device *drm = &vdp->drm;
	struct drm_modeset_acquire_ctx ctx;
	bool notify = false;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return;

	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	if (!crtc->state)
		goto out;
	/* A newer commit may already be replacing the failed scanout. */
	if (crtc->state->commit && !completion_done(&crtc->state->commit->hw_done)) {
		mod_delayed_work(system_wq, &vdp->fault_work, msecs_to_jiffies(20));
		goto out;
	}
	if (!crtc->state->active || !READ_ONCE(vdp->scanout_fault))
		goto out;

	if (vdp->cvbs && vdp->cvbs->connector.state && vdp->cvbs->connector.state->crtc == crtc)
		connector = &vdp->cvbs->connector;
	else if (vdp->connector && vdp->connector->state && vdp->connector->state->crtc == crtc)
		connector = vdp->connector;
	else
		connector = NULL;

	/* The HDMI worker may already have retried the same clock failure. */
	if (!connector || connector->state->link_status != DRM_LINK_STATUS_BAD) {
		WRITE_ONCE(vdp->fault_retried, true);
		ret = drm_atomic_helper_reset_crtc(crtc, &ctx);
		if (connector && ret != -EDEADLK && (ret || READ_ONCE(vdp->scanout_fault))) {
			notify = true;
			connector->state->link_status = DRM_LINK_STATUS_BAD;
		}
	}
out:
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	if (notify)
		drm_kms_helper_connector_hotplug_event(connector);
	drm_dev_exit(idx);
}

static void histb_vdp_finish_flip(struct drm_crtc_state *cs, int error)
{
	struct drm_crtc *crtc = cs->crtc;
	struct drm_pending_vblank_event *event;

	guard(spinlock_irqsave)(&crtc->dev->event_lock);
	event = cs->event;
	if (!event)
		return;
	cs->event = NULL;
	if (error && event->base.fence)
		dma_fence_set_error(event->base.fence, error);
	drm_crtc_send_vblank_event(crtc, event);
}

static void histb_vdp_stop_faulted_scanout(struct histb_vdp *vdp, struct drm_atomic_state *state,
					   const struct drm_crtc_state *cs)
{
	struct drm_bridge *bridge = NULL;

	/* Live flips need not carry a connector state. Use this commit's route. */
	if (vdp->connector && (cs->connector_mask & drm_connector_mask(vdp->connector)))
		bridge = drm_bridge_chain_get_first_bridge(&vdp->pipe.encoder);

	/* DHD0 disable must settle before post_disable gates the pixel clock. */
	drm_atomic_bridge_chain_disable(bridge, state);
	histb_vdp_pipe_disable(&vdp->pipe);
	drm_atomic_bridge_chain_post_disable(bridge, state);
	drm_bridge_put(bridge);
	histb_vdp_resources_disable(vdp);
}

static void histb_vdp_commit_hw(struct histb_vdp *vdp, struct drm_atomic_state *state,
				struct drm_crtc_state *new_state)
{
	struct drm_device *drm = state->dev;
	struct drm_crtc *crtc = &vdp->pipe.crtc;
	bool g0_transition = false, g0_expected = false;
	u64 underflows = 0, master_errors = 0;
	bool commit_fault;

	/* A disable reports only faults encountered while stopping this pipe. */
	if (!new_state->active)
		WRITE_ONCE(vdp->scanout_fault, false);

	if (drm_atomic_crtc_needs_modeset(new_state)) {
		const struct histb_vdp_crtc_state *old;
		const struct histb_vdp_crtc_state *new = to_histb_vdp_crtc_state(new_state);

		if (new->explicit_recovery)
			WRITE_ONCE(vdp->fault_retried, false);

		old = to_histb_vdp_crtc_state(drm_atomic_get_old_crtc_state(state, crtc));
		g0_expected = new->mixer.g0_ar_gb;
		g0_transition = g0_expected || old->mixer.g0_ar_gb ||
				READ_ONCE(vdp->g0_ar_gb.fault);
	}
	drm_atomic_helper_commit_modeset_disables(drm, state);
	if (g0_expected) {
		underflows = atomic64_read(&vdp->underflows);
		master_errors = atomic64_read(&vdp->master_errors);
	}
	/* Clocks and vblank must be ready before either plane is programmed. */
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	if (new_state->active && vdp->powered && !READ_ONCE(vdp->scanout_fault)) {
		if (!drm_atomic_crtc_needs_modeset(new_state))
			histb_vdp_commit_live_update(vdp, state, new_state);

		/* Keep the event and all old buffers until the same post-UPD edge. */
		if (!histb_vdp_wait_latch(vdp, 1)) {
			drm_err(drm, "DHD0 latch timed out; stopping scanout\n");
			WRITE_ONCE(vdp->scanout_fault, true);
		} else if (vdp->gk_video_pending) {
			histb_gk6323_video_retire(vdp);
		}
	}
	if (g0_transition)
		histb_vdp_settle_g0_ar_gb(vdp, new_state, g0_expected,
					  underflows, master_errors);

	/* Stop DMA before releasing a failed flip. A later WBC fault is independent. */
	commit_fault = READ_ONCE(vdp->scanout_fault) ||
		       (new_state->active && READ_ONCE(vdp->g0_ar_gb.fault));
	if (commit_fault && new_state->active)
		histb_vdp_stop_faulted_scanout(vdp, state, new_state);
	histb_vdp_finish_flip(new_state, commit_fault ? -EIO : 0);
	histb_vdp_commit_wbc_job(vdp, state, new_state);

	if (!new_state->active || !READ_ONCE(vdp->scanout_fault)) {
		WRITE_ONCE(vdp->fault_retried, false);
		return;
	}
	if (!commit_fault)
		histb_vdp_stop_faulted_scanout(vdp, state, new_state);
	if (current_work() != &vdp->fault_work.work && !READ_ONCE(vdp->fault_retried))
		schedule_delayed_work(&vdp->fault_work, 0);
}

static void histb_vdp_atomic_commit_tail(struct drm_atomic_state *state)
{
	struct drm_device *drm = state->dev;
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, &vdp->pipe.crtc);

	if (cs)
		histb_vdp_commit_hw(vdp, state, cs);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_cleanup_planes(drm, state);
	histb_vdp_commit_done(vdp);
}

static const struct drm_mode_config_helper_funcs histb_vdp_mode_config_helpers = {
	.atomic_commit_tail = histb_vdp_atomic_commit_tail,
};

DEFINE_DRM_GEM_DMA_FOPS(histb_vdp_fops);

static int histb_vdp_dumb_create(struct drm_file *file,
				 struct drm_device *drm,
				 struct drm_mode_create_dumb *args)
{
	u32 alignment = HISTB_VDP_G0_STRIDE_UNIT;
	u64 pitch;

	/* Allow 8-bit dumb buffers to hold either writeback plane. */
	if (args->bpp == 8 && to_histb_vdp(drm)->soc == &histb_gk6323_data)
		alignment = GK6323_VDP_WBC_BURST;
	pitch = ALIGN(DIV_ROUND_UP_ULL((u64)args->width * args->bpp, 8), alignment);

	if (pitch > U32_MAX)
		return -EINVAL;

	args->pitch = pitch;
	args->size = pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

#ifdef CONFIG_DRM_FBDEV_EMULATION
static int histb_vdp_fbdev_probe(struct drm_fb_helper *fb_helper,
				 struct drm_fb_helper_surface_size *sizes)
{
	struct histb_vdp *vdp = to_histb_vdp(fb_helper->dev);

	/*
	 * Stock GFXCAPABILITY_Init caps GK6323 G0 to <= 1920x1080; keep fbdev
	 * within G0 limits so QHD/4K consoles scale cleanly via GP0 ZME
	 * instead of failing atomic_check or pruning >1080p connector modes.
	 */
	if (vdp->soc->g1_layer_offset) {
		u32 min_width = DIV_ROUND_UP(vdp->soc->max_width, HISTB_VDP_MAX_UPSCALE);
		u32 min_height = DIV_ROUND_UP(vdp->soc->max_height, HISTB_VDP_MAX_UPSCALE);

		fb_helper->max_upscale = HISTB_VDP_MAX_UPSCALE;
		sizes->fb_width = min_t(u32, sizes->fb_width, 1920);
		sizes->fb_height = min_t(u32, sizes->fb_height, 1080);

		/* A PAL-first console must still admit UHD when HDMI appears. */
		sizes->surface_width = clamp_t(u32, sizes->surface_width, min_width, 1920);
		sizes->surface_height = clamp_t(u32, sizes->surface_height, min_height, 1080);
	}
	return drm_fbdev_dma_driver_fbdev_probe(fb_helper, sizes);
}
#endif

static const struct drm_driver histb_vdp_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &histb_vdp_fops,
	.dumb_create = histb_vdp_dumb_create,
	.gem_prime_import_sg_table = histb_vdp_prime_import_sg_table,
#ifdef CONFIG_DRM_FBDEV_EMULATION
	.fbdev_probe = histb_vdp_fbdev_probe,
#endif
	.name = "histb-vdp",
	.desc = "HiSilicon HiSTB video display processor",
};

void histb_gk6323_check_master_error(struct histb_vdp *vdp)
{
	unsigned long flags;
	u32 mst_err;

	if (!vdp->soc->g1_layer_offset)
		return;

	spin_lock_irqsave(&vdp->irq_lock, flags);
	if (!vdp->powered) {
		spin_unlock_irqrestore(&vdp->irq_lock, flags);
		return;
	}
	mst_err = readl(vdp->base + GK6323_MST_BUS_ERR_STA) & GENMASK(5, 0);
	if (mst_err) {
		writel(BIT(0), vdp->base + GK6323_MST_BUS_ERR_CLR);
		writel(0, vdp->base + GK6323_MST_BUS_ERR_CLR);
	}
	spin_unlock_irqrestore(&vdp->irq_lock, flags);

	if (mst_err) {
		atomic64_inc(&vdp->master_errors);
		drm_err_ratelimited(&vdp->drm,
				    "VDP AXI master bus error: %02x\n",
				    mst_err);
	}
}

static irqreturn_t histb_vdp_irq(int irq, void *data)
{
	struct histb_vdp *vdp = data;
	bool latched = false;
	u32 status;

	scoped_guard(spinlock_irqsave, &vdp->irq_lock) {
		status = readl(vdp->base + HISTB_VDP_VOINTSTA) &
			 readl(vdp->base + HISTB_VDP_VOINTMSK);
		if (!status)
			return IRQ_NONE;

		writel(status, vdp->base + HISTB_VDP_VOMSKINTSTA);
		if ((status & HISTB_VDP_DHD0_VBLANK) && vdp->cvbs)
			gk6323_vbi_vblank(vdp);
		if ((status & HISTB_VDP_DHD0_VBLANK) && vdp->latch_vblanks) {
			vdp->latch_vblanks--;
			latched = !vdp->latch_vblanks;
		}
	}
	if (status & vdp->soc->dhd0_underflow_irq) {
		atomic64_inc(&vdp->underflows);
		dev_warn_ratelimited(vdp->drm.dev, "DHD0 underflow\n");
	}
	if (status & (vdp->soc->dhd0_underflow_irq | HISTB_VDP_DHD0_VBLANK |
		      GK6323_VDP_WBC_DHD0_INT))
		histb_gk6323_check_master_error(vdp);
	if (status & vdp->soc->master_error_irqs) {
		atomic64_inc(&vdp->master_errors);
		drm_err_ratelimited(&vdp->drm, "VDP master error IRQ: %08x\n", status);
	}
	/* DRM may call disable_vblank, which takes irq_lock. */
	if (status & HISTB_VDP_DHD0_VBLANK) {
		if (drm_crtc_handle_vblank(&vdp->pipe.crtc) && latched)
			complete(&vdp->latch_done);
	}
	if (histb_vdp_wb_ready(vdp) && (status & GK6323_VDP_WBC_DHD0_INT)) {
		unsigned long flags;
		bool done = false;

		spin_lock_irqsave(&vdp->irq_lock, flags);
		if (histb_vdp_wb_active(vdp)) {
			histb_vdp_wbc_disable(&histb_vdp_mmio, vdp);
			writel(readl(vdp->base + HISTB_VDP_VOINTMSK) &
			       ~GK6323_VDP_WBC_DHD0_INT,
			       vdp->base + HISTB_VDP_VOINTMSK);
			vdp->wb_state = HISTB_VDP_WBC_IDLE;
			atomic64_inc(&vdp->wbc_frames);
			done = true;
		}
		spin_unlock_irqrestore(&vdp->irq_lock, flags);
		if (done) {
			drm_writeback_signal_completion(&vdp->wb_conn, 0);
			complete(&vdp->wb_done);
		}
	}

	return IRQ_HANDLED;
}

static int histb_vdp_plane_properties(struct histb_vdp *vdp,
				      struct drm_plane *plane, unsigned int id)
{
	u32 zpos = vdp->soc->mv310 ? (id == 0 ? 1 : 0) :
		   id < HISTB_VDP_GFX_COUNT ? id + 2 : id - 3;
	u32 max_zpos = vdp->soc->mv310 ? 1 : HISTB_VDP_PLANE_COUNT - 1;
	int ret;

	if (vdp->soc->g1_layer_offset && id >= GK6323_V0_PLANE) {
		ret = drm_plane_create_zpos_immutable_property(plane, id - GK6323_V0_PLANE);
		if (ret)
			return ret;
		if (id == GK6323_V0_PLANE) {
			vdp->gk_hdr_transfer_prop = drm_property_create_enum(
				&vdp->drm, 0, "HDR_TRANSFER",
				histb_gk6323_hdr_transfer_enum,
				ARRAY_SIZE(histb_gk6323_hdr_transfer_enum));
			if (!vdp->gk_hdr_transfer_prop)
				return -ENOMEM;
			drm_object_attach_property(&plane->base,
						   vdp->gk_hdr_transfer_prop,
						   HISTB_VDP_HDR_NONE);
		} else {
			ret = drm_plane_create_alpha_property(plane);
			if (ret)
				return ret;
		}
		return drm_plane_create_color_properties(plane,
				BIT(DRM_COLOR_YCBCR_BT601) |
				BIT(DRM_COLOR_YCBCR_BT709) |
				BIT(DRM_COLOR_YCBCR_BT2020),
				BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
				BIT(DRM_COLOR_YCBCR_FULL_RANGE),
				DRM_COLOR_YCBCR_BT709,
				DRM_COLOR_YCBCR_LIMITED_RANGE);
	}
	ret = drm_plane_create_alpha_property(plane);
	if (ret)
		return ret;
	if (vdp->soc->g1_layer_offset) {
		ret = drm_plane_create_rotation_property(plane, DRM_MODE_ROTATE_0,
							 DRM_MODE_ROTATE_0 | DRM_MODE_REFLECT_Y);
		if (ret)
			return ret;
		drm_object_attach_property(&plane->base, vdp->gk_key_prop, 0);
		drm_object_attach_property(&plane->base, vdp->gk_alpha1555_prop,
					   GK6323_ALPHA1555_DEFAULT);
		ret = drm_plane_create_zpos_immutable_property(plane,
				id + (vdp->num_planes > GK6323_V0_PLANE ? GK6323_VIDEO_COUNT : 0));
		if (ret)
			return ret;
		return drm_plane_create_blend_mode_property(plane,
				BIT(DRM_MODE_BLEND_PREMULTI) |
				BIT(DRM_MODE_BLEND_COVERAGE));
	}
	ret = drm_plane_create_zpos_property(plane, zpos, 0, max_zpos);
	if (ret)
		return ret;
	if (vdp->soc->mv310) {
		if (id == HISTB_VDP_GFX_COUNT)
			return drm_plane_create_color_properties(plane,
				BIT(DRM_COLOR_YCBCR_BT601) | BIT(DRM_COLOR_YCBCR_BT709),
				BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
				DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_LIMITED_RANGE);
		return 0;
	}
	if (id < HISTB_VDP_GFX_COUNT)
		return drm_plane_create_blend_mode_property(plane,
			BIT(DRM_MODE_BLEND_PIXEL_NONE) | BIT(DRM_MODE_BLEND_PREMULTI) |
			BIT(DRM_MODE_BLEND_COVERAGE));
	return drm_plane_create_color_properties(plane,
		BIT(DRM_COLOR_YCBCR_BT601) | BIT(DRM_COLOR_YCBCR_BT709) |
		(id == 3 ? BIT(DRM_COLOR_YCBCR_BT2020) : 0),
		BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) | BIT(DRM_COLOR_YCBCR_FULL_RANGE),
		DRM_COLOR_YCBCR_BT709, DRM_COLOR_YCBCR_LIMITED_RANGE);
}

static void *histb_vdp_alloc_dma_buf(struct histb_vdp *vdp, struct device *dev,
				     size_t size, size_t align, dma_addr_t *dma,
				     const char *name)
{
	void *cpu;

	cpu = dmam_alloc_coherent(dev, size, dma, GFP_KERNEL);
	if (!cpu)
		return ERR_PTR(-ENOMEM);
	if ((align && !IS_ALIGNED(*dma, align)) ||
	    !histb_vdp_dma_address_valid(vdp, *dma, size))
		return ERR_PTR(dev_err_probe(dev, -EINVAL,
					     "invalid %s DMA range\n", name));
	return cpu;
}

static int histb_vdp_alloc_coef_buffers(struct histb_vdp *vdp,
					struct device *dev)
{
	unsigned int i;
	void *buf;

	vdp->num_planes = vdp->soc->num_planes;
	/* V0's split FDR is deliberately used in physical-bypass mode only. */
	if (vdp->soc->g1_layer_offset && !get_dma_ops(dev) &&
	    !device_iommu_mapped(dev)) {
		size_t size = 2 * HISTB_VDP_CV200_ZME_SIZE;

		/* Allocate ping-pong DMA buffers for V0 ZME1 (zme[0]) and ZME2 (zme[1]). */
		for (i = 0; i < HISTB_VDP_VIDEO_COUNT; i++) {
			buf = histb_vdp_alloc_dma_buf(vdp, dev, size, 0,
						      &vdp->zme[i].dma,
						      "V0 coefficient");
			if (IS_ERR(buf))
				return PTR_ERR(buf);
			vdp->zme[i].cpu = buf;
		}
		vdp->num_planes += GK6323_VIDEO_COUNT;
	}
	if (vdp->soc->g1_layer_offset) {
		buf = histb_vdp_alloc_dma_buf(vdp, dev,
					      2 * HISTB_VDP_GK6323_HDR_COEF_SIZE,
					      0, &vdp->gk_hdr_coef_dma, "HDR LUT");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		vdp->gk_hdr_coef = buf;

		buf = histb_vdp_alloc_dma_buf(vdp, dev, 2 * GK6323_GFX_CLUT_SIZE,
					      64, &vdp->gk_clut_dma, "graphics palette");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		vdp->gk_clut = buf;

		buf = histb_vdp_alloc_dma_buf(vdp, dev,
					      HISTB_VDP_GK6323_GP0_COEF_SIZE,
					      64, &vdp->gp0_coefficients_dma,
					      "GP0 coefficient");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		vdp->gp0_coefficients = buf;
		histb_vdp_gk6323_build_gp0_zme(vdp->gp0_coefficients);

		buf = histb_vdp_alloc_dma_buf(vdp, dev,
					      2 * GK6323_VDP_SHARP_DMA_SIZE,
					      0, &vdp->gk_sharp_coef_dma, "SHARP");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		vdp->gk_sharp_coef = buf;

		buf = histb_vdp_alloc_dma_buf(vdp, dev,
					      GK6323_VDP_WBC_COEF_SIZE,
					      0, &vdp->gk_wbc_coef_dma,
					      "WBC coefficient");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		histb_vdp_wbc_build_coefs(buf);
	}
	if (!vdp->soc->mv310) {
		for (i = 0; i < HISTB_VDP_VIDEO_COUNT; i++) {
			struct histb_vdp_zme *zme = &vdp->zme[i];
			size_t size = (i ? 1 : 2) * HISTB_VDP_CV200_ZME_SIZE;

			zme->cpu = dmam_alloc_coherent(dev, size, &zme->dma, GFP_KERNEL);
			if (!zme->cpu)
				return -ENOMEM;
			if (i)
				histb_vdp_cv200_build_zme(zme->cpu, 2, 2, 2, 2);
		}
		buf = histb_vdp_alloc_dma_buf(vdp, dev,
					      HISTB_VDP_CV200_GP0_COEF_SIZE,
					      64, &vdp->gp0_coefficients_dma,
					      "GP0 coefficient");
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		vdp->gp0_coefficients = buf;
		histb_vdp_cv200_build_gp0_bilinear(vdp->gp0_coefficients);
	}
	return 0;
}

static int histb_vdp_init_crtc_props(struct histb_vdp *vdp, struct device *dev)
{
	struct drm_device *drm = &vdp->drm;

	if (vdp->soc == &histb_gk6323_data) {
		static const struct {
			const char *name;
			u64 max;
			u64 def;
		} pq_defs[7] = {
			{ "brightness", 100, 50 },
			{ "contrast", 100, 50 },
			{ "saturation", 100, 50 },
			{ "hue", 100, 50 },
			{ "sharpness", 100, 0 },
			{ "acc_level", 100, 0 },
			{ "lcacm_enable", 1, 0 },
		};
		struct drm_crtc *crtc = &vdp->pipe.crtc;
		u32 flags = DRM_MODE_PROP_ATOMIC | DRM_MODE_PROP_BLOB;
		unsigned int p;

		vdp->gk_clut_prop = drm_property_create(drm, flags, "GK6323_CLUT", 0);
		vdp->gk_key_prop = drm_property_create(drm, flags, "GK6323_COLORKEY", 0);
		vdp->gk_alpha1555_prop = drm_property_create_range(drm, DRM_MODE_PROP_ATOMIC,
								   "GK6323_ALPHA1555", 0, U16_MAX);
		if (!vdp->gk_clut_prop || !vdp->gk_key_prop || !vdp->gk_alpha1555_prop)
			return -ENOMEM;
		drm_object_attach_property(&crtc->base, vdp->gk_clut_prop, 0);

		vdp->crtc_funcs = *crtc->funcs;
		vdp->crtc_funcs.atomic_set_property = histb_vdp_crtc_set_property;
		vdp->crtc_funcs.atomic_get_property = histb_vdp_crtc_get_property;
		crtc->funcs = &vdp->crtc_funcs;
		for (p = 0; p < ARRAY_SIZE(pq_defs); p++) {
			vdp->pq_props[p] = drm_property_create_range(drm,
				DRM_MODE_PROP_ATOMIC, pq_defs[p].name,
				0, pq_defs[p].max);
			if (!vdp->pq_props[p])
				return -ENOMEM;
			drm_object_attach_property(&crtc->base, vdp->pq_props[p],
						   pq_defs[p].def);
		}
		if (diag_g0_ar_gb && IS_ENABLED(CONFIG_VIDEO_GK6323_TDE) &&
		    !get_dma_ops(dev) && !device_iommu_mapped(dev)) {
			vdp->g0_ar_gb_prop = drm_property_create_bool(drm,
				DRM_MODE_PROP_ATOMIC, "GK6323_G0_AR_GB_DIAG");
			if (!vdp->g0_ar_gb_prop)
				return -ENOMEM;
			drm_object_attach_property(&crtc->base, vdp->g0_ar_gb_prop, 0);
		}
	}
	if (vdp->soc->g1_layer_offset)
		drm_crtc_enable_color_mgmt(&vdp->pipe.crtc,
					   HISTB_VDP_GK6323_LUT_SIZE, true,
					   HISTB_VDP_GK6323_LUT_SIZE);
	return 0;
}

static int histb_vdp_init_planes(struct histb_vdp *vdp)
{
	struct drm_device *drm = &vdp->drm;
	unsigned int i;
	int ret;

	ret = histb_vdp_plane_properties(vdp, &vdp->pipe.plane, 0);
	if (ret)
		return ret;
	if (vdp->num_planes > 1) {
		static const char * const names[] = { "g1", "g3", "v0", "v1" };

		for (i = 1; i < vdp->num_planes; i++) {
			struct histb_vdp_overlay *overlay = &vdp->overlays[i - 1];
			const u32 *formats = i < HISTB_VDP_GFX_COUNT ? histb_vdp_formats :
				i == 3 ? histb_vdp_hdr_formats : histb_vdp_v0_formats;
			unsigned int count = i < HISTB_VDP_GFX_COUNT ?
				ARRAY_SIZE(histb_vdp_formats) :
				i == 3 ? ARRAY_SIZE(histb_vdp_hdr_formats) :
				ARRAY_SIZE(histb_vdp_v0_formats);
			const char *name = names[i - 1];
			const u64 *modifiers = NULL;

			if (vdp->soc->g1_layer_offset && i >= GK6323_V0_PLANE) {
				bool is_v0 = i == GK6323_V0_PLANE;

				formats = is_v0 ? histb_gk6323_v0_formats :
					  histb_gk6323_v1_formats;
				count = is_v0 ? ARRAY_SIZE(histb_gk6323_v0_formats) :
					ARRAY_SIZE(histb_gk6323_v1_formats);
				name = is_v0 ? "v0" : "v1";
				if (is_v0)
					modifiers = histb_gk6323_v0_modifiers;
			} else if (vdp->soc->g1_layer_offset) {
				formats = histb_gk6323_gfx_formats;
				count = ARRAY_SIZE(histb_gk6323_gfx_formats);
				modifiers = histb_gk6323_gfx_modifiers;
			} else if (!vdp->soc->mv310 && i == HISTB_VDP_GFX_COUNT) {
				modifiers = histb_vdp_v0_modifiers;
			}

			overlay->id = i;
			ret = drm_universal_plane_init(drm, &overlay->plane, 1,
					       vdp->soc->g1_layer_offset ?
					       &histb_gk6323_plane_funcs :
					       &histb_vdp_overlay_funcs, formats, count,
					       modifiers,
					       DRM_PLANE_TYPE_OVERLAY, "%s", name);
			if (ret)
				return ret;
			drm_plane_helper_add(&overlay->plane, &histb_vdp_overlay_helper_funcs);
			ret = histb_vdp_plane_properties(vdp, &overlay->plane, i);
			if (ret)
				return ret;
		}
	} else if (vdp->soc->mv310 && !vdp->soc->g1_layer_offset) {
		struct histb_vdp_overlay *overlay = &vdp->overlays[HISTB_VDP_GFX_COUNT - 1];

		overlay->id = HISTB_VDP_GFX_COUNT;
		ret = drm_universal_plane_init(drm, &overlay->plane, 1,
					       &histb_vdp_overlay_funcs,
					       histb_vdp_v0_formats,
					       ARRAY_SIZE(histb_vdp_v0_formats),
					       NULL, DRM_PLANE_TYPE_OVERLAY, "v0");
		if (ret)
			return ret;
		drm_plane_helper_add(&overlay->plane, &histb_vdp_overlay_helper_funcs);
		ret = histb_vdp_plane_properties(vdp, &overlay->plane, HISTB_VDP_GFX_COUNT);
		if (ret)
			return ret;
	}
	return 0;
}

static int histb_vdp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct drm_bridge *bridge;
	struct platform_device *bridge_pdev;
	struct histb_vdp *vdp;
	struct drm_device *drm;
	struct drm_plane *plane;
	int ret;

	vdp = devm_drm_dev_alloc(dev, &histb_vdp_driver,
				 struct histb_vdp, drm);
	if (IS_ERR(vdp))
		return PTR_ERR(vdp);

	vdp->soc = of_device_get_match_data(dev);
	drm = &vdp->drm;
	spin_lock_init(&vdp->irq_lock);
	mutex_init(&vdp->power_lock);
	atomic_set(&vdp->pending_commits, 0);
	init_waitqueue_head(&vdp->commit_wq);
	INIT_DELAYED_WORK(&vdp->fault_work, histb_vdp_fault_work);
	init_completion(&vdp->latch_done);
	init_completion(&vdp->wb_done);
	atomic64_set(&vdp->underflows, 0);
	atomic64_set(&vdp->master_errors, 0);

	vdp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vdp->base))
		return PTR_ERR(vdp->base);

	bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(dev, PTR_ERR(bridge),
				     "failed to find output bridge\n");

	/* Atomic replay needs the transmitter's AUX/reset domain restored first.
	 * OF graph discovery alone is insufficient with fw_devlink=off.
	 */
	bridge_pdev = of_find_device_by_node(bridge->of_node);
	if (!bridge_pdev)
		return -EPROBE_DEFER;
	if (!device_link_add(dev, &bridge_pdev->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&bridge_pdev->dev);
		return -ENOMEM;
	}
	put_device(&bridge_pdev->dev);

	vdp->clks[0].id = "bus";
	vdp->clks[1].id = "hd";
	vdp->clks[2].id = "config";
	vdp->clks[3].id = "core";
	vdp->clks[4].id = "video";
	vdp->clks[5].id = "graphics";
	vdp->clks[6].id = "bp";
	vdp->clks[7].id = "graphics1";
	vdp->clks[8].id = "graphics3";
	vdp->clks[9].id = "video1";
	vdp->num_clks = vdp->soc->mv310 ? 4 : ARRAY_SIZE(vdp->clks);
	ret = devm_clk_bulk_get(dev, vdp->num_clks, vdp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get VDP clocks\n");

	vdp->reset = devm_reset_control_get_exclusive(dev, "vdp");
	if (IS_ERR(vdp->reset))
		return dev_err_probe(dev, PTR_ERR(vdp->reset),
				     "failed to get VDP reset\n");
	vdp->div_reset = devm_reset_control_get_optional_exclusive(dev, "div");
	if (IS_ERR(vdp->div_reset))
		return dev_err_probe(dev, PTR_ERR(vdp->div_reset),
				     "failed to get VDP divider reset\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	ret = histb_vdp_alloc_coef_buffers(vdp, dev);
	if (ret)
		return ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	/* GK V1 accepts unscaled rectangles smaller than a display mode. */
	drm->mode_config.min_width = vdp->soc->g1_layer_offset ? 1 : HISTB_VDP_MIN_WIDTH;
	drm->mode_config.min_height = vdp->soc->g1_layer_offset ? 1 : HISTB_VDP_MIN_HEIGHT;
	drm->mode_config.max_width = vdp->soc->max_width;
	drm->mode_config.max_height = vdp->soc->max_height;
	drm->mode_config.normalize_zpos = true;
	drm->mode_config.preferred_depth = 32;
	drm->mode_config.funcs = &histb_vdp_mode_config_funcs;
	drm->mode_config.helper_private = &histb_vdp_mode_config_helpers;

	if (vdp->soc->g1_layer_offset)
		ret = drm_simple_display_pipe_init_with_plane(drm, &vdp->pipe,
							      &histb_vdp_pipe_funcs,
							      &histb_gk6323_plane_funcs,
							      histb_gk6323_gfx_formats,
							      ARRAY_SIZE(histb_gk6323_gfx_formats),
							      histb_gk6323_gfx_modifiers, NULL);
	else
		ret = drm_simple_display_pipe_init(drm, &vdp->pipe, &histb_vdp_pipe_funcs,
						   histb_vdp_formats,
						   ARRAY_SIZE(histb_vdp_formats), NULL, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create display pipe\n");
	/*
	 * The simple-pipe enable hook has no atomic-state argument after swap,
	 * and its default CRTC check forbids overlay-only commits without G0.
	 */
	vdp->crtc_helper_funcs = *vdp->pipe.crtc.helper_private;
	vdp->crtc_helper_funcs.atomic_check = NULL;
	vdp->crtc_helper_funcs.atomic_enable = histb_vdp_crtc_atomic_enable;
	vdp->crtc_helper_funcs.atomic_disable = histb_vdp_crtc_atomic_disable;
	drm_crtc_helper_add(&vdp->pipe.crtc, &vdp->crtc_helper_funcs);
	ret = histb_vdp_init_crtc_props(vdp, dev);
	if (ret)
		return ret;
	drm_encoder_helper_add(&vdp->pipe.encoder,
			       &histb_vdp_encoder_helper_funcs);
	if (!vdp->soc->mv310 || vdp->soc->g1_layer_offset) {
		/* The simple helper enforces unity before calling pipe .check. */
		vdp->primary_helper_funcs = *vdp->pipe.plane.helper_private;
		vdp->primary_helper_funcs.atomic_check = histb_vdp_primary_atomic_check;
		drm_plane_helper_add(&vdp->pipe.plane, &vdp->primary_helper_funcs);
	}

	ret = histb_vdp_init_planes(vdp);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize vblank\n");

	ret = drm_bridge_attach(&vdp->pipe.encoder, bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach bridge\n");

	vdp->connector = drm_bridge_connector_init(drm, &vdp->pipe.encoder);
	if (IS_ERR(vdp->connector))
		return dev_err_probe(dev, PTR_ERR(vdp->connector),
				     "failed to create connector\n");
#if IS_REACHABLE(CONFIG_DRM_HISI_HISTB_HDMI)
	if (vdp->soc->mv310) {
		ret = histb_mv310_connector_init(bridge, vdp->connector);
		if (ret)
			return ret;
	} else {
		ret = histb_hdmi_connector_init(bridge, vdp->connector);
		if (ret)
			return ret;
	}
#endif

	ret = drm_connector_attach_encoder(vdp->connector, &vdp->pipe.encoder);
	if (ret)
		return ret;

	if (vdp->soc->g1_layer_offset) {
		ret = gk6323_cvbs_init(vdp, dev);
		if (ret)
			return dev_err_probe(dev, ret, "cannot initialize composite output\n");
		ret = gk6323_wbc_init(vdp);
		if (ret)
			return dev_err_probe(dev, ret, "cannot initialize display writeback\n");
	}

	vdp->irq = platform_get_irq(pdev, 0);
	if (vdp->irq < 0)
		return vdp->irq;

	ret = devm_request_irq(dev, vdp->irq, histb_vdp_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), vdp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request VDP IRQ\n");

	drm_mode_config_reset(drm);
	if (!vdp->pipe.crtc.state || !vdp->connector->state ||
	    (vdp->cvbs && !vdp->cvbs->connector.state) ||
	    (histb_vdp_wb_ready(vdp) && !vdp->wb_conn.base.state))
		return -ENOMEM;
	drm_for_each_plane(plane, drm)
		if (!plane->state)
			return -ENOMEM;

	drmm_kms_helper_poll_init(drm);
	platform_set_drvdata(pdev, drm);
	ret = gk6323_vbi_init(vdp);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register sliced VBI output\n");
	drm_debugfs_add_files(drm, histb_vdp_debugfs_files,
			      ARRAY_SIZE(histb_vdp_debugfs_files));

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);

	return 0;
}

static void histb_vdp_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct drm_modeset_acquire_ctx ctx;
	int ret;

	/* Open files can defer managed cleanup beyond bridge removal. */
	disable_delayed_work_sync(&vdp->fault_work);
	drm_kms_helper_poll_fini(drm);
	/* Removing the fbdev framebuffer can still require a blocking atomic commit. */
	drm_client_dev_unregister(drm);

	/*
	 * Exclude both new modesets and atomic_remove_fb() until all planes
	 * are detached and the commit gate is closed. Queued tails need no
	 * modeset locks and must finish before we stop DMA or gate clocks.
	 */
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	wait_event(vdp->commit_wq, !atomic_read(&vdp->pending_commits));
	ret = drm_atomic_helper_disable_all(drm, &ctx);
	if (ret != -EDEADLK)
		WRITE_ONCE(vdp->shutting_down, true);
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	if (ret)
		drm_err(drm, "Failed to disable scanout during shutdown: %d\n", ret);

	drm_dev_unplug(drm);
	histb_vdp_pipe_disable(&vdp->pipe);
	histb_vdp_resources_disable(vdp);
}

static void histb_vdp_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct histb_vdp *vdp = to_histb_vdp(drm);

	histb_vdp_shutdown(pdev);
	guard(mutex)(&vdp->power_lock);
	if (vdp->g0_ar_gb.cpu) {
		dma_free_coherent(drm->dev, vdp->g0_ar_gb.size,
				  vdp->g0_ar_gb.cpu, vdp->g0_ar_gb.dma);
		vdp->g0_ar_gb.cpu = NULL;
	}
}

static int histb_vdp_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct histb_vdp *vdp = to_histb_vdp(drm);
	int ret;

	disable_delayed_work_sync(&vdp->fault_work);
	ret = drm_mode_config_helper_suspend(drm);
	if (!ret)
		histb_vdp_resources_disable(vdp);
	else if (enable_delayed_work(&vdp->fault_work) && READ_ONCE(vdp->scanout_fault))
		schedule_delayed_work(&vdp->fault_work, 0);

	return ret;
}

static int histb_vdp_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct drm_atomic_state *saved = drm->mode_config.suspend_state;
	struct drm_connector *connector = vdp->connector;
	const struct drm_crtc_state *cs;
	bool unplugged;
	int ret;

	/*
	 * The bridge supplier has resumed DDC, but HPD stays masked until
	 * after replay. Probe now so both bridges validate the saved mode
	 * and restore audio against the current sink's EDID and ELD.
	 */
	mutex_lock(&drm->mode_config.mutex);
	connector->status = drm_helper_probe_detect(connector, NULL, true);
	cs = drm_atomic_get_new_crtc_state(saved, &vdp->pipe.crtc);
	unplugged = histb_vdp_hdmi_unplugged(vdp, cs);
	mutex_unlock(&drm->mode_config.mutex);

	/* A disconnected HDMI-only pipe has no sink to validate its old mode. */
	if (unplugged)
		drm_atomic_state_clear(saved);

	WRITE_ONCE(vdp->fault_retried, false);
	enable_delayed_work(&vdp->fault_work);
	ret = drm_mode_config_helper_resume(drm);
	if (!ret && unplugged)
		drm_kms_helper_connector_hotplug_event(connector);
	if (ret) {
		drm_connector_set_link_status_property(connector, DRM_LINK_STATUS_BAD);
		drm_kms_helper_hotplug_event(drm);
		/* The saved mode can be invalid for the sink present after S3. */
		if (ret == -EINVAL)
			return 0;
	}
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(histb_vdp_pm_ops,
				histb_vdp_suspend, histb_vdp_resume);

static const struct of_device_id histb_vdp_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-vdp", .data = &histb_cv200_data },
	{ .compatible = "hisilicon,hi3798mv310-vdp", .data = &histb_mv310_data },
	{ .compatible = "goke,gk6323v100c-vdp", .data = &histb_gk6323_data },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_vdp_of_match);

static struct platform_driver histb_vdp_platform_driver = {
	.probe = histb_vdp_probe,
	.remove = histb_vdp_remove,
	.shutdown = histb_vdp_shutdown,
	.driver = {
		.name = "histb-vdp",
		.pm = pm_sleep_ptr(&histb_vdp_pm_ops),
		.of_match_table = histb_vdp_of_match,
	},
};
module_platform_driver(histb_vdp_platform_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798CV200/MV310 VDP DRM driver");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
