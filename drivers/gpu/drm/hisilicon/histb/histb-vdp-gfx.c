// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB VDP graphics planes, PRIME shadow/AR+GB scanout,
 * GP0 scaling/latching, and per-frame plane dispatch.
 */
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>

#include <media/gk-tde-scanout.h>

#include "histb-vdp-ar-gb.h"
#include "histb-vdp-internal.h"
#include "histb-vdp-zme.h"

const u8 histb_vdp_gfx_ids[3] = { 0, 1, 3 };

u64 histb_vdp_plane_address(const struct drm_plane_state *state,
				 unsigned int index)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, index);
	u32 hsub = index ? fb->format->hsub : 1;
	u32 vsub = index ? fb->format->vsub : 1;
	u32 block = drm_format_info_block_width(fb->format, index);
	u32 bytes = fb->format->char_per_block[index];

	return (u64)obj->dma_addr + fb->offsets[index] +
		(u64)((state->src.y1 >> 16) / vsub) * fb->pitches[index] +
		((state->src.x1 >> 16) / hsub / block) * bytes;
}

static void histb_vdp_shadow_object_free(struct drm_gem_object *obj)
{
	struct histb_vdp_shadow_object *shadow =
		to_histb_vdp_shadow_object(obj);

	if (shadow->dma.vaddr)
		dma_free_wc(obj->dev->dev, obj->size, shadow->dma.vaddr,
			     shadow->dma.dma_addr);

	if (obj->import_attach)
		drm_prime_gem_destroy(obj, shadow->import_sgt);

	drm_gem_object_release(obj);
	kfree(shadow);
}

/* drm_gem_vmap() holds obj->resv, which is the imported dma-buf reservation. */
static int histb_vdp_import_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	return dma_buf_vmap(obj->import_attach->dmabuf, map);
}

static void histb_vdp_import_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	dma_buf_vunmap(obj->import_attach->dmabuf, map);
}

static const struct drm_gem_object_funcs histb_vdp_import_object_funcs = {
	.free = drm_gem_dma_object_free,
	.print_info = drm_gem_dma_object_print_info,
	.get_sg_table = drm_gem_dma_object_get_sg_table,
	.vmap = histb_vdp_import_vmap,
	.vunmap = histb_vdp_import_vunmap,
	.mmap = drm_gem_dma_object_mmap,
	.vm_ops = &drm_gem_dma_vm_ops,
};

const struct drm_gem_object_funcs histb_vdp_shadow_object_funcs = {
	.free = histb_vdp_shadow_object_free,
	.print_info = drm_gem_dma_object_print_info,
	.get_sg_table = drm_gem_dma_object_get_sg_table,
	.vmap = histb_vdp_import_vmap,
	.vunmap = histb_vdp_import_vunmap,
	.mmap = drm_gem_dma_object_mmap,
	.vm_ops = &drm_gem_dma_vm_ops,
};

struct drm_gem_object *
histb_vdp_prime_import_sg_table(struct drm_device *dev,
				struct dma_buf_attachment *attach,
				struct sg_table *sgt)
{
	struct histb_vdp_shadow_object *shadow;
	struct drm_gem_object *obj;
	size_t size = attach->dmabuf->size;
	int ret;

	/* Both GEM constructors require an exact, page-aligned object size. */
	if (!size || !PAGE_ALIGNED(size))
		return ERR_PTR(-EINVAL);

	/* Keep the complete iosys_map, including is_iomem, until vunmap. */
	if (drm_prime_get_contiguous_size(sgt) >= size) {
		obj = drm_gem_dma_prime_import_sg_table(dev, attach, sgt);
		if (!IS_ERR(obj))
			obj->funcs = &histb_vdp_import_object_funcs;
		return obj;
	}

	shadow = kzalloc(sizeof(*shadow), GFP_KERNEL);
	if (!shadow)
		return ERR_PTR(-ENOMEM);

	obj = &shadow->dma.base;
	obj->funcs = &histb_vdp_shadow_object_funcs;
	drm_gem_private_object_init(dev, obj, size);
	shadow->import_sgt = sgt;
	shadow->source_size = size;
	shadow->dma.map_noncoherent = false;

	ret = drm_gem_create_mmap_offset(obj);
	if (ret)
		goto err_release;

	shadow->dma.vaddr = dma_alloc_wc(dev->dev, size,
					&shadow->dma.dma_addr,
					GFP_KERNEL | __GFP_NOWARN);
	if (!shadow->dma.vaddr) {
		ret = -ENOMEM;
		goto err_release;
	}

	if (!histb_vdp_dma_address_valid(to_histb_vdp(dev),
					 shadow->dma.dma_addr, size)) {
		ret = -EINVAL;
		dma_free_wc(dev->dev, size, shadow->dma.vaddr,
				shadow->dma.dma_addr);
		shadow->dma.vaddr = NULL;
		goto err_release;
	}

	return obj;

err_release:
	drm_gem_object_release(obj);
	kfree(shadow);
	return ERR_PTR(ret);
}

static u64 histb_vdp_plane_span(const struct drm_framebuffer *fb, unsigned int i)
{
	u32 height = drm_format_info_plane_height(fb->format, fb->height, i);
	u32 width = drm_format_info_plane_width(fb->format, fb->width, i);

	return (u64)(height - 1) * fb->pitches[i] +
	       drm_format_info_min_pitch(fb->format, i, width);
}

/* CPU packing reads the entire plane, including pixels outside the crop. */
int histb_vdp_check_source(struct drm_framebuffer *fb)
{
	unsigned int i;

	for (i = 0; i < fb->format->num_planes; i++) {
		struct drm_gem_object *obj = drm_gem_fb_get_obj(fb, i);
		struct histb_vdp_shadow_object *shadow;
		size_t size;

		if (!obj)
			return -EINVAL;
		shadow = to_histb_vdp_shadow_object(obj);
		size = shadow ? shadow->source_size : obj->size;
		if (obj->import_attach)
			size = min(size, obj->import_attach->dmabuf->size);
		if (fb->offsets[i] > size ||
		    histb_vdp_plane_span(fb, i) > size - fb->offsets[i])
			return -EINVAL;
	}
	return 0;
}

static bool histb_vdp_has_shadow(struct drm_framebuffer *fb)
{
	unsigned int i;

	for (i = 0; i < fb->format->num_planes; i++)
		if (to_histb_vdp_shadow_object(drm_gem_fb_get_obj(fb, i)))
			return true;
	return false;
}

int histb_vdp_copy_shadow(struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_shadow_plane_state *shadow_state;
	unsigned int i;
	int ret;

	if (!fb)
		return 0;
	if (histb_vdp_tiled(fb) || histb_vdp_check_source(fb))
		return -EINVAL;

	if (!histb_vdp_has_shadow(fb))
		return 0;

	shadow_state = to_drm_shadow_plane_state(state);
	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	for (i = 0; i < fb->format->num_planes; i++) {
		struct histb_vdp_shadow_object *shadow =
			to_histb_vdp_shadow_object(drm_gem_fb_get_obj(fb, i));

		if (!shadow)
			continue;
		iosys_map_memcpy_from((u8 *)shadow->dma.vaddr + fb->offsets[i],
				      &shadow_state->data[i], 0, histb_vdp_plane_span(fb, i));
	}
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	dma_wmb();
	return 0;
}

static int histb_vdp_prepare_ar_gb(struct histb_vdp *vdp,
				    struct drm_plane_state *state,
				    struct histb_g0_ar_gb_surface *surface)
{
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	struct drm_gem_object *obj = drm_gem_fb_get_obj(fb, 0);
	struct histb_g0_ar_gb_layout layout;
	struct gk_tde_scanout_job job;
	typeof(&gk_tde_compress_scanout) compress;
	size_t src_size, bank_size, offset;
	int ret;

	if (!obj || shadow->data[0].is_iomem ||
	    iosys_map_is_null(&shadow->data[0]) ||
	    !histb_g0_ar_gb_layout(fb->width, fb->height, &layout))
		return -EINVAL;
	src_size = obj->size;
	if (obj->import_attach)
		src_size = min(src_size, obj->import_attach->dmabuf->size);
	if (fb->offsets[0] >= src_size)
		return -EINVAL;

	guard(mutex)(&vdp->power_lock);
	if (vdp->power_state != HISTB_VDP_ON || vdp->g0_ar_gb.held)
		return -EBUSY;
	if (!vdp->g0_ar_gb.cpu) {
		struct histb_g0_ar_gb_layout maximum;

		if (!histb_g0_ar_gb_layout(1920, 1080, &maximum))
			return -EINVAL;
		vdp->g0_ar_gb.size = 2 * (size_t)maximum.total_bytes;
		vdp->g0_ar_gb.cpu = dma_alloc_coherent(vdp->drm.dev, vdp->g0_ar_gb.size,
							    &vdp->g0_ar_gb.dma, GFP_KERNEL);
		if (!vdp->g0_ar_gb.cpu)
			return -ENOMEM;
		if (!histb_g0_ar_gb_resolve(1920, 1080,
					    (u64)vdp->g0_ar_gb.dma + maximum.total_bytes,
					    maximum.total_bytes, surface)) {
			dma_free_coherent(vdp->drm.dev, vdp->g0_ar_gb.size,
					  vdp->g0_ar_gb.cpu, vdp->g0_ar_gb.dma);
			vdp->g0_ar_gb.cpu = NULL;
			return -ERANGE;
		}
	}
	bank_size = vdp->g0_ar_gb.size / 2;
	offset = vdp->g0_ar_gb.bank * bank_size;
	if (!histb_g0_ar_gb_resolve(fb->width, fb->height,
				    (u64)vdp->g0_ar_gb.dma + offset, bank_size, surface))
		return -ERANGE;

	compress = symbol_get(gk_tde_compress_scanout);
	if (!compress)
		return -ENODEV;
	job = (struct gk_tde_scanout_job) {
		.src = shadow->data[0].vaddr,
		.src_size = src_size - fb->offsets[0],
		.dst = vdp->g0_ar_gb.cpu + offset,
		.dst_size = layout.total_bytes,
		.width = fb->width,
		.height = fb->height,
		.pitch = fb->pitches[0],
	};
	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (!ret) {
		ret = compress(vdp->drm.dev, &job);
		drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	}
	symbol_put(gk_tde_compress_scanout);
	if (ret)
		return ret;

	/* Keep the private surface immutable until the next confirmed reset. */
	vdp->g0_ar_gb.ar_payload = surface->ar_payload;
	vdp->g0_ar_gb.bank ^= 1;
	vdp->g0_ar_gb.held = true;
	return 0;
}

static u32 histb_vdp_gfx_format(u32 format, u64 modifier)
{
	if (modifier == DRM_FORMAT_MOD_HISTB_GK6323_CLUT_ALPHA)
		return format == DRM_FORMAT_C4 ? GK6323_GFX_ACLUT44 : GK6323_GFX_ACLUT88;

	switch (format) {
	case DRM_FORMAT_C1:
		return GK6323_GFX_CLUT1;
	case DRM_FORMAT_C2:
		return GK6323_GFX_CLUT2;
	case DRM_FORMAT_C4:
		return GK6323_GFX_CLUT4;
	case DRM_FORMAT_C8:
		return GK6323_GFX_CLUT8;
	case DRM_FORMAT_ABGR1555:
	case DRM_FORMAT_ARGB1555:
		return GK6323_GFX_ARGB1555;
	case DRM_FORMAT_BGR888:
	case DRM_FORMAT_RGB888:
		return GK6323_GFX_RGB888;
	case DRM_FORMAT_ABGR8888:
		return GK6323_GFX_ABGR8888;
	case DRM_FORMAT_BGR565:
	case DRM_FORMAT_RGB565:
		return HISTB_VDP_GFX_RGB565;
	case DRM_FORMAT_XRGB8888:
		return HISTB_VDP_GFX_XRGB8888;
	case DRM_FORMAT_ARGB8888:
	default:
		return HISTB_VDP_GFX_ARGB8888;
	}
}

bool
histb_vdp_plane_config_unchanged(const struct drm_plane_state *old_state,
				 const struct drm_plane_state *new_state)
{
	const struct drm_framebuffer *old_fb;
	const struct drm_framebuffer *new_fb;

	if (!old_state || !old_state->fb || !new_state->fb)
		return false;

	old_fb = old_state->fb;
	new_fb = new_state->fb;

	return old_fb->format->format == new_fb->format->format &&
	       old_fb->modifier == new_fb->modifier &&
	       old_fb->pitches[0] == new_fb->pitches[0] &&
	       old_fb->width == new_fb->width &&
	       old_fb->height == new_fb->height &&
	       old_state->src_x == new_state->src_x &&
	       old_state->src_y == new_state->src_y &&
	       old_state->src_w == new_state->src_w &&
	       old_state->src_h == new_state->src_h &&
	       old_state->crtc_x == new_state->crtc_x &&
	       old_state->crtc_y == new_state->crtc_y &&
	       old_state->crtc_w == new_state->crtc_w &&
	       old_state->crtc_h == new_state->crtc_h &&
	       old_state->rotation == new_state->rotation &&
	       old_state->alpha == new_state->alpha &&
	       old_state->pixel_blend_mode == new_state->pixel_blend_mode &&
	       drm_rect_equals(&old_state->src, &new_state->src) &&
	       drm_rect_equals(&old_state->dst, &new_state->dst);
}

/* GP0 consumes the layer updates as a group. Flush once after the last trigger. */
void histb_vdp_latch_gfx(struct histb_vdp *vdp)
{
	unsigned int i;

	if (vdp->soc->mv310) {
		writel(1, vdp->base + vdp->soc->g0_upd);
		if (vdp->soc->g1_layer_offset)
			writel(1, vdp->base + vdp->soc->g0_upd + vdp->soc->g1_layer_offset);
	} else {
		for (i = 0; i < HISTB_VDP_GFX_COUNT; i++)
			writel(1, vdp->base + HISTB_VDP_G0_UPD +
			       histb_vdp_gfx_ids[i] * HISTB_VDP_GFX_OFFSET);
	}
	writel(1, vdp->base + vdp->soc->gp0_upd);
}

static struct drm_rect histb_vdp_gfx_dst(const struct drm_plane_state *state,
					 const struct histb_vdp_mixer *mixer)
{
	/* Scaling happens after composition, with G0 alone on the input canvas. */
	if (mixer->gp0_scaled)
		return DRM_RECT_INIT(0, 0, drm_rect_width(&state->src) >> 16,
				     drm_rect_height(&state->src) >> 16);

	return state->dst;
}

static bool histb_gk6323_gfx_unchanged(const struct drm_plane_state *old,
				       const struct drm_plane_state *new)
{
	const struct histb_gk6323_plane_state *a = to_histb_gk6323_state_const(old);
	const struct histb_gk6323_plane_state *b = to_histb_gk6323_state_const(new);

	return a->key == b->key && a->alpha1555 == b->alpha1555;
}

static u32 histb_gk6323_key_rgb(u32 rgb, bool swap_rb)
{
	return swap_rb ? swab32(rgb) >> 8 : rgb;
}

static u32 histb_gk6323_gfx_key(struct histb_vdp *vdp,
				const struct drm_plane_state *ps, u32 fdr)
{
	const struct histb_gk6323_plane_state *state = to_histb_gk6323_state_const(ps);
	void __iomem *base = vdp->base + fdr;
	u32 ctrl = 0;

	if (state->key) {
		const struct drm_histb_colorkey *key = state->key->data;
		bool swap_rb = histb_gk6323_swap_rb(ps->fb->format->format);

		writel(histb_gk6323_key_rgb(key->max_rgb, swap_rb), base + GK6323_GFX_KEY_MAX);
		writel(histb_gk6323_key_rgb(key->min_rgb, swap_rb), base + GK6323_GFX_KEY_MIN);
		writel(histb_gk6323_key_rgb(key->mask_rgb, swap_rb), base + GK6323_GFX_KEY_MASK);
		ctrl = GK6323_GFX_KEY_ENABLE;
		if (key->flags & DRM_HISTB_COLORKEY_OUTSIDE)
			ctrl |= GK6323_GFX_KEY_OUTSIDE;
	}
	return ctrl;
}

static void histb_vdp_program_split_gfx(struct histb_vdp *vdp, unsigned int id,
					struct drm_plane_state *state,
					const struct drm_plane_state *old_state,
					const struct histb_vdp_mixer *mixer,
					dma_addr_t address,
					const struct histb_g0_ar_gb_surface *compressed)
{
	struct drm_framebuffer *fb = state->fb;
	bool gk = vdp->soc->g1_layer_offset;
	bool alpha = fb->format->has_alpha || fb->format->is_color_indexed;
	bool premulti = gk && alpha &&
			state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI;
	u32 layer = id ? vdp->soc->g1_layer_offset : 0;
	u32 fdr = id ? vdp->soc->g1_fdr_offset : 0;
	u32 alpha1555 = 0xffff;
	u32 out_ctrl;
	u32 sx = gk ? state->src.x1 >> 16 : 0;
	u32 sy = gk ? state->src.y1 >> 16 : 0;
	u32 width = drm_rect_width(&state->src) >> 16;
	u32 height = drm_rect_height(&state->src) >> 16;
	struct drm_rect dst = histb_vdp_gfx_dst(state, mixer);
	u32 first = MV310_POS(dst.x1, dst.y1);
	u32 last = MV310_POS(dst.x2 - 1, dst.y2 - 1);

	/* HIFB v2 uses the FDR address pair, with a 32-bit physical DMA API. */
	if (!compressed) {
		writel(0, vdp->base + MV310_GFX_ADDR_H + fdr);
		writel(lower_32_bits(address), vdp->base + MV310_GFX_ADDR_L + fdr);
	}
	if (!compressed && old_state && old_state->visible &&
	    histb_vdp_plane_config_unchanged(old_state, state) &&
	    (!gk || histb_gk6323_gfx_unchanged(old_state, state)))
		return;

	/* Stage common 2D geometry and blending before the fetch mode. */
	if (!id)
		writel(0, vdp->base + MV310_GFX_DTV_MODE);
	writel(1 | (state->rotation & DRM_MODE_REFLECT_Y ? GK6323_GFX_FLIP : 0),
	       vdp->base + MV310_GFX_READ_CTRL + fdr);
	/* BSP: 16-beat requests, one burst, online AXI master. */
	writel(0, vdp->base + MV310_GFX_MAC_CTRL + fdr);
	writel(GENMASK(3, 0), vdp->base + MV310_GFX_SMMU_BYPASS + fdr);
	out_ctrl = FIELD_PREP(MV310_GFX_BITEXT, 3) | MV310_GFX_ALPHA_FULL;
	if (alpha)
		out_ctrl |= MV310_GFX_PIXEL_ALPHA;
	if (premulti)
		out_ctrl |= GK6323_GFX_PREMULTI;
	if (gk) {
		out_ctrl |= histb_gk6323_gfx_key(vdp, state, fdr);
		if (fb->format->format == DRM_FORMAT_ARGB1555 ||
		    fb->format->format == DRM_FORMAT_ABGR1555)
			alpha1555 = to_histb_gk6323_state(state)->alpha1555;
	}
	writel(out_ctrl, vdp->base + MV310_GFX_OUT_CTRL + fdr);
	writel(alpha1555, vdp->base + MV310_GFX_1555_ALPHA + fdr);
	writel(histb_vdp_gfx_format(fb->format->format, fb->modifier),
	       vdp->base + MV310_GFX_SRC_INFO + fdr);
	writel(MV310_SIZE(gk ? fb->width : width, gk ? fb->height : height),
	       vdp->base + MV310_GFX_SRC_RESO + fdr);
	writel(MV310_POS(sx, sy), vdp->base + MV310_GFX_SRC_CROP + fdr);
	writel(MV310_SIZE(width, height), vdp->base + MV310_GFX_IRESO + fdr);
	writel(0, vdp->base + MV310_GFX_NADDR_H + fdr);
	writel(0, vdp->base + MV310_GFX_NADDR_L + fdr);
	if (compressed) {
		histb_g0_ar_gb_program(vdp->base, compressed);
	} else if (gk && !id && vdp->g0_ar_gb.cpu) {
		histb_g0_ar_gb_restore_linear(vdp->base, lower_32_bits(address), fb->pitches[0]);
	} else {
		writel(fb->pitches[0] / HISTB_VDP_G0_STRIDE_UNIT,
		       vdp->base + MV310_GFX_STRIDE + fdr);
		if (gk) {
			u32 reg = GK6323_GFX_HEAD_STRIDE + fdr;

			/* Factory GFBG sets head_stride to 1 on G0 and G1. */
			writel((readl(vdp->base + reg) & ~GENMASK(15, 0)) | 1,
			       vdp->base + reg);
		}
	}
	writel(first, vdp->base + MV310_G0_DFPOS + layer);
	writel(last, vdp->base + MV310_G0_DLPOS + layer);
	writel(first, vdp->base + MV310_G0_VFPOS + layer);
	writel(last, vdp->base + MV310_G0_VLPOS + layer);
	writel(0xff, vdp->base + MV310_G0_ALPHA + layer);
	writel((state->alpha >> 8) |
	       (vdp->cvbs && vdp->cvbs->enabled ? 0 : MV310_G0_UPDATE_PROGRESSIVE) |
	       HISTB_VDP_G0_NONSECURE | HISTB_VDP_G0_ENABLE,
	       vdp->base + MV310_G0_CTRL + layer);
}

void histb_vdp_gfx_disable(struct histb_vdp *vdp, unsigned int id)
{
	u32 reg;

	if (vdp->soc->mv310)
		reg = vdp->soc->g0_ctrl + (id ? vdp->soc->g1_layer_offset : 0);
	else
		reg = HISTB_VDP_G0_CTRL + histb_vdp_gfx_ids[id] * HISTB_VDP_GFX_OFFSET;

	writel(readl(vdp->base + reg) & ~HISTB_VDP_G0_ENABLE, vdp->base + reg);
}

static int histb_vdp_program_gfx(struct histb_vdp *vdp, unsigned int id,
				struct drm_plane_state *state,
				const struct drm_plane_state *old_state,
				const struct histb_vdp_mixer *mixer, bool copy)
{
	struct drm_framebuffer *fb = state->fb;
	dma_addr_t address;
	u32 off;
	struct drm_rect dst;
	u32 width, height, first, last, ctrl;
	u8 alpha = mixer->graphics_count > 1 ? state->alpha >> 8 : 0xff;
	int ret;

	if (!histb_vdp_plane_visible(state)) {
		histb_vdp_gfx_disable(vdp, id);
		return 0;
	}
	if (!id && mixer->g0_ar_gb) {
		struct histb_g0_ar_gb_surface surface;

		ret = histb_vdp_prepare_ar_gb(vdp, state, &surface);
		if (ret) {
			histb_vdp_gfx_disable(vdp, id);
			return ret;
		}
		histb_vdp_program_split_gfx(vdp, id, state, old_state, mixer, 0, &surface);
		return 0;
	}
	if (copy && !(id && vdp->soc->g1_layer_offset)) {
		ret = histb_vdp_copy_shadow(state);
		if (ret) {
			histb_vdp_gfx_disable(vdp, id);
			return ret;
		}
	}
	address = vdp->soc->g1_layer_offset ?
		  drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0] :
		  histb_vdp_plane_address(state, 0);
	if (vdp->soc->mv310) {
		histb_vdp_program_split_gfx(vdp, id, state, old_state, mixer,
					    address, NULL);
		return 0;
	}
	off = histb_vdp_gfx_ids[id] * HISTB_VDP_GFX_OFFSET;
	width = drm_rect_width(&state->src) >> 16;
	height = drm_rect_height(&state->src) >> 16;
	dst = histb_vdp_gfx_dst(state, mixer);
	first = HISTB_VDP_POS(dst.x1, dst.y1);
	last = HISTB_VDP_POS(dst.x2 - 1, dst.y2 - 1);
	writel(lower_32_bits(address), vdp->base + HISTB_VDP_G0_ADDR + off);
	/* Only a lone G input may use GP0 to scale premultiplied RGB and alpha. */
	writel(alpha | BIT(8) |
	       (fb->format->has_alpha && state->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE ?
		HISTB_VDP_G0_PIXEL_ALPHA : 0) |
	       (state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI ? BIT(13) : 0),
	       vdp->base + HISTB_VDP_G0_CBMPARA + off);
	if (old_state && old_state->visible &&
	    histb_vdp_plane_config_unchanged(old_state, state))
		return 0;

	writel(readl(vdp->base + HISTB_VDP_VOMASTERSEL) &
	       ~BIT(14 + histb_vdp_gfx_ids[id]), vdp->base + HISTB_VDP_VOMASTERSEL);
	writel(0, vdp->base + HISTB_VDP_G0_NADDR + off);
	writel(HISTB_VDP_G0_SMMU_BYPASS_2D | HISTB_VDP_G0_SMMU_BYPASS_3D_READ,
	       vdp->base + HISTB_VDP_G0_SMMU_BYPASS0 + off);
	writel(0, vdp->base + HISTB_VDP_G0_DCMP_ADDR + off);
	writel(0, vdp->base + HISTB_VDP_G0_DCMP_NADDR + off);
	writel(0, vdp->base + HISTB_VDP_G0_DCMP_OFFSET + off);
	writel(fb->pitches[0] / HISTB_VDP_G0_STRIDE_UNIT,
	       vdp->base + HISTB_VDP_G0_STRIDE + off);
	writel(HISTB_VDP_SIZE(width, height), vdp->base + HISTB_VDP_G0_IRESO + off);
	writel(0, vdp->base + HISTB_VDP_G0_SFPOS + off);
	writel(first, vdp->base + HISTB_VDP_G0_DFPOS + off);
	writel(last, vdp->base + HISTB_VDP_G0_DLPOS + off);
	writel(first, vdp->base + HISTB_VDP_G0_VFPOS + off);
	writel(last, vdp->base + HISTB_VDP_G0_VLPOS + off);
	writel(0, vdp->base + HISTB_VDP_G0_CSC_IDC + off);
	/* BSP assigns request grouping only to G0; HIFB preserves each bank's
	 * burst length, FIFO policy and the secondary request grouping.
	 */
	ctrl = readl(vdp->base + HISTB_VDP_G0_CTRL + off) & HISTB_VDP_G0_FETCH_POLICY;
	if (!id)
		ctrl = (ctrl & ~HISTB_VDP_G0_REQ_CTRL) |
			FIELD_PREP(HISTB_VDP_G0_REQ_CTRL, 3);
	ctrl |= FIELD_PREP(HISTB_VDP_G0_IFMT, histb_vdp_gfx_format(fb->format->format, 0)) |
		FIELD_PREP(HISTB_VDP_G0_BITEXT, 3) |
		HISTB_VDP_G0_READ_PROGRESSIVE | HISTB_VDP_G0_UPDATE_PROGRESSIVE |
		HISTB_VDP_G0_NONSECURE | HISTB_VDP_G0_ENABLE;
	writel(ctrl, vdp->base + HISTB_VDP_G0_CTRL + off);
	writel(0xff, vdp->base + HISTB_VDP_G0_ALPHA + off);
	return 0;
}

void histb_vdp_plane_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, &vdp->pipe.crtc);
	struct histb_vdp_crtc_state *cs = to_histb_vdp_crtc_state(crtc_state);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	unsigned int id = histb_vdp_plane_id(vdp, plane);
	bool copy = cs->plane_updates & BIT(id);
	int ret;

	/* A modeset already programmed every input before enabling scanout. */
	if (!vdp->powered || READ_ONCE(vdp->scanout_fault) ||
	    drm_atomic_crtc_needs_modeset(crtc_state))
		return;
	/* Compressed replacements always run through a reset-backed modeset. */
	if (!id && cs->mixer.g0_ar_gb)
		return;
	if (vdp->soc->g1_layer_offset && id >= GK6323_V0_PLANE)
		ret = histb_gk6323_program_video(vdp, id - GK6323_V0_PLANE,
						 &crtc_state->adjusted_mode, ps, old, copy);
	else if (id < HISTB_VDP_GFX_COUNT)
		ret = histb_vdp_program_gfx(vdp, id, ps, old, &cs->mixer, copy);
	else
		ret = histb_vdp_program_video(vdp, id - HISTB_VDP_GFX_COUNT,
					      ps, old, cs->hdr, copy);
	if (ret) {
		WRITE_ONCE(vdp->scanout_fault, true);
		drm_err(&vdp->drm, "failed to program %s: %pe\n",
			plane->name, ERR_PTR(ret));
	}
}

void histb_vdp_pipe_update(struct drm_simple_display_pipe *pipe,
				  struct drm_plane_state *old_state)
{
	/* Unlike the installed new state, the retired state owns this commit. */
	histb_vdp_plane_atomic_update(&pipe->plane, old_state->state);
}

static int histb_gk6323_check_g1(struct histb_vdp *vdp,
				 struct drm_plane_state *ps,
				 struct drm_crtc_state *cs)
{
	const struct drm_display_mode *mode = &cs->adjusted_mode;
	struct drm_framebuffer *fb = ps->fb;
	struct drm_gem_dma_object *obj;
	u64 addr, size, span;
	u32 sw, sh, row_bytes, pitch;
	int ret;

	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, true, true);
	if (ret || !ps->visible)
		return ret;
	/*
	 * Stock GFXCAPABILITY_Init caps G1 surfaces to 32..1920 x 32..1080
	 * progressive, but G1 can be cropped and placed on QHD/4K canvases.
	 */
	if (mode->hdisplay > vdp->soc->max_width ||
	    mode->vdisplay > vdp->soc->max_height || mode->clock > 594000 ||
	    (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_3D_MASK)) ||
	    (fb->flags & DRM_MODE_FB_INTERLACED) ||
	    fb->width < 32 || fb->height < 32 ||
	    fb->width > 1920 || fb->height > 1080)
		return -EINVAL;
	if ((ps->src.x1 | ps->src.y1 | drm_rect_width(&ps->src) |
	     drm_rect_height(&ps->src)) & 0xffff)
		return -EINVAL;
	sw = drm_rect_width(&ps->src) >> 16;
	sh = drm_rect_height(&ps->src) >> 16;
	if (sw < 32 || sh < 32 || sw > 1920 || sh > 1080)
		return -EINVAL;

	obj = drm_fb_dma_get_gem_obj(fb, 0);
	/* Do not depend on a fallible CPU shadow copy after atomic state swap. */
	if (!obj || to_histb_vdp_shadow_object(&obj->base))
		return -EINVAL;
	pitch = fb->pitches[0];
	row_bytes = ALIGN(drm_format_info_min_pitch(fb->format, 0, fb->width),
			  HISTB_VDP_G0_STRIDE_UNIT);
	if (!IS_ALIGNED(pitch, HISTB_VDP_G0_STRIDE_UNIT) || pitch < row_bytes ||
	    pitch / HISTB_VDP_G0_STRIDE_UNIT > FIELD_MAX(HISTB_VDP_G0_STRIDE_MASK))
		return -EINVAL;

	/* Require storage for the complete pitch, including the last row. */
	span = (u64)fb->height * pitch;
	size = obj->base.size;
	if (obj->base.import_attach)
		size = min_t(u64, size, obj->base.import_attach->dmabuf->size);
	if (fb->offsets[0] + span > size ||
	    check_add_overflow((u64)obj->dma_addr, (u64)fb->offsets[0], &addr) ||
	    !addr || !IS_ALIGNED(addr, HISTB_VDP_G0_STRIDE_UNIT) ||
	    addr >= GK6323_PHYS_DMA_LIMIT ||
	    span > GK6323_PHYS_DMA_LIMIT - addr)
		return -EINVAL;
	if (obj->base.import_attach &&
	    !histb_gk6323_direct_import(obj, fb->offsets[0] + span))
		return -EINVAL;

	return 0;
}

bool histb_gk6323_direct_import(struct drm_gem_dma_object *obj, size_t end)
{
	struct dma_buf_attachment *attach = obj->base.import_attach;
	struct sg_table *sgt = obj->sgt;
	struct scatterlist *sg;
	dma_addr_t addr = obj->dma_addr;
	unsigned int i;

	if (to_histb_vdp_shadow_object(&obj->base) || !sgt ||
	    sgt->nents != sgt->orig_nents || end > attach->dmabuf->size)
		return false;

	/* A contiguous DMA address alone may still name a SWIOTLB bounce
	 * buffer. Each part of the fetch must map its original backing RAM.
	 */
	for_each_sgtable_dma_sg(sgt, sg, i) {
		unsigned int len = sg_dma_len(sg);
		phys_addr_t phys;

		if (!len || len != sg->length || sg_dma_is_bus_address(sg) ||
		    is_zone_device_page(sg_page(sg)) || sg_dma_address(sg) != addr)
			return false;
		phys = sg_phys(sg);
		if (addr != phys_to_dma(attach->dev, phys) ||
		    addr + len - 1 != phys_to_dma(attach->dev, phys + len - 1))
			return false;
		if (end <= len)
			return true;
		end -= len;
		addr += len;
	}
	return false;
}

int histb_vdp_overlay_check(struct drm_plane *plane,
				   struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);
	unsigned int id = histb_vdp_plane_id(vdp, plane);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs;
	struct drm_framebuffer *fb = ps->fb;
	const struct drm_format_info *format;
	u32 width, height, align;
	unsigned int i, count;
	int ret;

	if (!ps->crtc)
		return fb ? -EINVAL : 0;
	if (fb && fb->format->format == DRM_FORMAT_P010 && histb_vdp_check_source(fb))
		return -EINVAL;
	cs = drm_atomic_get_crtc_state(state, ps->crtc);
	if (IS_ERR(cs))
		return PTR_ERR(cs);
	if (vdp->soc->g1_layer_offset && id >= GK6323_V0_PLANE)
		return histb_gk6323_check_video(vdp, ps, cs, id - GK6323_V0_PLANE);
	if (vdp->soc->g1_layer_offset)
		return histb_gk6323_check_g1(vdp, ps, cs);
	ret = drm_atomic_helper_check_plane_state(ps, cs,
		(!vdp->soc->mv310 && id == 3) ? 1 << 13 : DRM_PLANE_NO_SCALING,
		(!vdp->soc->mv310 && id == 3) ? 8 << 16 : DRM_PLANE_NO_SCALING, true, true);
	if (ret || !ps->visible)
		return ret;
	align = id < HISTB_VDP_GFX_COUNT ? 0xffff : (2 << 16) - 1;
	if ((ps->src.x1 | ps->src.y1 | drm_rect_width(&ps->src) |
	     drm_rect_height(&ps->src)) & align)
		return -EINVAL;
	width = drm_rect_width(&ps->src) >> 16;
	height = drm_rect_height(&ps->src) >> 16;
	if (histb_vdp_tiled(fb)) {
		struct histb_vdp_tile_layout tile;

		if (vdp->soc->mv310 || id != HISTB_VDP_GFX_COUNT ||
		    cs->adjusted_mode.flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_3D_MASK))
			return -EINVAL;
		ret = histb_vdp_tile_source_check(ps);
		return ret ? ret : histb_vdp_tile_layout(fb, &tile);
	}
	if (id < HISTB_VDP_GFX_COUNT && (width > 1920 || height > 1080))
		return -EINVAL;
	if (id >= HISTB_VDP_GFX_COUNT && histb_vdp_ten_bit(fb) &&
	    ((ps->src.x1 >> 16) & 3))
		return -EINVAL;
	format = fb->format->format == DRM_FORMAT_P010 ?
		drm_format_info(DRM_FORMAT_NV15) : fb->format;
	count = format->num_planes;
	for (i = 0; i < count; i++) {
		u32 pitch = id < HISTB_VDP_GFX_COUNT ? fb->pitches[i] :
			histb_vdp_video_pitch(fb, i);
		u32 rows = drm_format_info_plane_height(format, height, i);
		u64 address = id < HISTB_VDP_GFX_COUNT ?
			histb_vdp_plane_address(ps, i) : histb_vdp_video_address(ps, i);
		u64 end = address + (u64)(rows - 1) * pitch +
			drm_format_info_min_pitch(format, i,
				drm_format_info_plane_width(format, width, i)) - 1;

		if (!IS_ALIGNED(pitch, 16) || !IS_ALIGNED(address, 16) || end > U32_MAX ||
		    (id < HISTB_VDP_GFX_COUNT ? pitch / 16 : pitch) > U16_MAX)
			return -EINVAL;
	}
	return 0;
}

static int histb_vdp_begin_fb_access(struct drm_plane *plane,
				     struct drm_plane_state *state)
{
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(state);
	int ret;

	if (!state->fb || histb_vdp_tiled(state->fb))
		return 0;
	if (state->fb->format->format != DRM_FORMAT_P010 && !histb_vdp_has_shadow(state->fb))
		return 0;

	ret = drm_gem_begin_shadow_fb_access(plane, state);
	if (ret)
		return ret;
	/* NV15 packing dereferences RAM directly. Reject I/O before state swap. */
	if (state->fb->format->format == DRM_FORMAT_P010 &&
	    (shadow->data[0].is_iomem || shadow->data[1].is_iomem)) {
		drm_gem_end_shadow_fb_access(plane, state);
		return -EOPNOTSUPP;
	}
	return 0;
}

bool histb_vdp_format_mod_supported(struct drm_plane *plane,
					 u32 format, u64 modifier)
{
	struct histb_vdp *vdp = to_histb_vdp(plane->dev);

	if (vdp->soc->g1_layer_offset && histb_vdp_plane_id(vdp, plane) < GK6323_V0_PLANE)
		return histb_gk6323_gfx_modifier(format, modifier);
	if (format == DRM_FORMAT_YUV420_10BIT) {
		unsigned int v0 = vdp->soc->g1_layer_offset ? GK6323_V0_PLANE : HISTB_VDP_GFX_COUNT;

		return histb_vdp_plane_id(vdp, plane) == v0 &&
		       histb_vdp_tile_modifier(vdp, modifier);
	}
	return modifier == DRM_FORMAT_MOD_LINEAR;
}

const struct drm_plane_helper_funcs histb_vdp_overlay_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.begin_fb_access = histb_vdp_begin_fb_access,
	.end_fb_access = drm_gem_end_shadow_fb_access,
	.atomic_check = histb_vdp_overlay_check,
	.atomic_update = histb_vdp_plane_atomic_update,
};

const struct drm_plane_funcs histb_vdp_overlay_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.format_mod_supported = histb_vdp_format_mod_supported,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

int histb_vdp_commit_inputs(struct histb_vdp *vdp,
				   struct drm_atomic_state *state,
				   struct histb_vdp_crtc_state *cs)
{
	bool mv310_v0 = vdp->soc->mv310 && !vdp->soc->g1_layer_offset;
	unsigned int limit = mv310_v0 ? HISTB_VDP_GFX_COUNT + 1 : vdp->num_planes;
	unsigned int id;

	for (id = 0; id < limit; id++) {
		struct drm_plane *plane;
		struct drm_plane_state *ps;
		int ret;

		if (mv310_v0 && id != 0 && id != HISTB_VDP_GFX_COUNT)
			continue;
		plane = histb_vdp_plane(vdp, id);
		ps = drm_atomic_get_new_plane_state(state, plane);

		if (!ps)
			continue;
		if (vdp->soc->g1_layer_offset && id >= GK6323_V0_PLANE)
			ret = histb_gk6323_program_video(vdp, id - GK6323_V0_PLANE,
							 &cs->base.adjusted_mode, ps, NULL, true);
		else if (id < HISTB_VDP_GFX_COUNT)
			ret = histb_vdp_program_gfx(vdp, id, ps, NULL, &cs->mixer, true);
		else
			ret = histb_vdp_program_video(vdp, id - HISTB_VDP_GFX_COUNT,
					      ps, NULL, cs->hdr, true);
		if (ret) {
			drm_err(&vdp->drm, "failed to program %s: %pe\n", plane->name, ERR_PTR(ret));
			return ret;
		}
	}
	return 0;
}

static void histb_vdp_program_gp0(struct histb_vdp *vdp,
				 const struct histb_vdp_mixer *mixer,
				 const struct histb_vdp_mixer *old)
{
	if (old && mixer->gp0_input == old->gp0_input &&
	    mixer->gp0_output == old->gp0_output &&
	    mixer->gp0_hsp == old->gp0_hsp && mixer->gp0_vsp == old->gp0_vsp &&
	    mixer->gp0_vsr == old->gp0_vsr)
		return;

	/* GP0 graphics ZME path: canvas is in G-layer coordinates, not output-mode coordinates.
	 * A NULL old state forces every write after modeset/reset/resume.
	 */
	writel(mixer->gp0_input, vdp->base + HISTB_VDP_GP0_IRESO);
	writel(mixer->gp0_output, vdp->base + HISTB_VDP_GP0_ORESO);
	writel(0, vdp->base + HISTB_VDP_GP0_DFPOS);
	writel(mixer->gp0_output, vdp->base + HISTB_VDP_GP0_DLPOS);
	writel(0, vdp->base + HISTB_VDP_GP0_VFPOS);
	writel(mixer->gp0_output, vdp->base + HISTB_VDP_GP0_VLPOS);
	writel(lower_32_bits(vdp->gp0_coefficients_dma),
	       vdp->base + HISTB_VDP_GP0_HCOEFAD);
	writel(lower_32_bits(vdp->gp0_coefficients_dma +
			    HISTB_VDP_CV200_GP0_VCOEF_OFFSET),
	       vdp->base + HISTB_VDP_GP0_VCOEFAD);
	writel(0, vdp->base + HISTB_VDP_GP0_ZME_HLOFFSET);
	writel(0, vdp->base + HISTB_VDP_GP0_ZME_HCOFFSET);
	writel(0, vdp->base + HISTB_VDP_GP0_ZME_VOFFSET);
	/* Our bilinear image has no vendor detail-enhancement coefficients. */
	writel(readl(vdp->base + HISTB_VDP_GP0_ZME_LTICTRL) & ~BIT(31),
	       vdp->base + HISTB_VDP_GP0_ZME_LTICTRL);
	writel(readl(vdp->base + HISTB_VDP_GP0_ZME_CTICTRL) & ~BIT(31),
	       vdp->base + HISTB_VDP_GP0_ZME_CTICTRL);
	writel(mixer->gp0_hsp, vdp->base + HISTB_VDP_GP0_ZME_HSP);
	writel(mixer->gp0_vsp, vdp->base + HISTB_VDP_GP0_ZME_VSP);
	writel(mixer->gp0_vsr, vdp->base + HISTB_VDP_GP0_ZME_VSR);
	writel(BIT(0) | BIT(1), vdp->base + HISTB_VDP_GP0_PARAUP);
}

static void histb_gk6323_program_gp0(struct histb_vdp *vdp,
				     const struct histb_vdp_mixer *mixer,
				     const struct histb_vdp_mixer *old)
{
	u32 ctrl;

	if (old && mixer->graphics_count == old->graphics_count &&
	    mixer->gp0_input == old->gp0_input &&
	    mixer->gp0_output == old->gp0_output &&
	    mixer->gp0_hsp == old->gp0_hsp &&
	    mixer->gp0_vsp == old->gp0_vsp &&
	    mixer->gp0_vsr == old->gp0_vsr &&
	    mixer->gp0_coef_slot == old->gp0_coef_slot &&
	    mixer->gp0_depremult == old->gp0_depremult &&
	    mixer->gp0_scaled == old->gp0_scaled)
		return;

	/* Stock DRV_GFBG_HAL_GFX_SetPreMultEnable: GP0_CTRL[27] depremult. */
	ctrl = readl(vdp->base + MV310_GP0_CTRL);
	if (!mixer->graphics_count) {
		writel(ctrl & ~MV310_GP0_ENABLE, vdp->base + MV310_GP0_CTRL);
		return;
	}
	if (mixer->gp0_depremult)
		ctrl |= GK6323_GP0_DEPREMULT;
	else
		ctrl &= ~GK6323_GP0_DEPREMULT;
	writel(ctrl | MV310_GP0_ENABLE, vdp->base + MV310_GP0_CTRL);

	if (vdp->cvbs && vdp->cvbs->enabled)
		return;

	/* Stock pq_mng_set_gfx_zme: bypass cleanly when src == dst. */
	writel(mixer->gp0_input, vdp->base + MV310_GP0_IRESO);
	writel(vdp->display_width - 1, vdp->base + MV310_GP0_ZME_HINFO);
	writel((vdp->display_height - 1) | BIT(18),
	       vdp->base + MV310_GP0_ZME_VINFO);
	writel(0, vdp->base + GK6323_GP0_ZME_HLOFFSET);
	writel(0, vdp->base + GK6323_GP0_ZME_HCOFFSET);
	writel(0, vdp->base + GK6323_GP0_ZME_VOFFSET);
	writel(mixer->gp0_hsp, vdp->base + MV310_GP0_ZME_HSP);
	writel(mixer->gp0_vsp, vdp->base + MV310_GP0_ZME_VSP);
	writel(mixer->gp0_vsr, vdp->base + GK6323_GP0_ZME_VSR);
	if (mixer->gp0_scaled && vdp->gp0_coefficients) {
		dma_wmb();
		writel(lower_32_bits(vdp->gp0_coefficients_dma +
				     mixer->gp0_coef_slot *
				     HISTB_VDP_GK6323_GP0_SLOT_SIZE),
		       vdp->base + GK6323_GP0_ZME_COEFAD);
		writel(GK6323_GP0_ZME_PARAUP, vdp->base + GK6323_VID_PARAUP);
	}
}

static void histb_cv200_stage_mixer(struct histb_vdp *vdp,
				    const struct histb_vdp_mixer *mixer,
				    const struct histb_vdp_mixer *old_mixer)
{
	unsigned int i;
	u32 csc = 0;

	histb_vdp_program_gp0(vdp, mixer, old_mixer);
	if (!old_mixer || mixer->graphics != old_mixer->graphics)
		writel(mixer->graphics, vdp->base + HISTB_VDP_MIXG0_MIX);
	if (!old_mixer || mixer->graphics_alpha != old_mixer->graphics_alpha)
		writel(mixer->graphics_alpha, vdp->base + HISTB_VDP_GP0_GALPHA);
	if (!old_mixer || mixer->video != old_mixer->video)
		writel(mixer->video, vdp->base + HISTB_VDP_MIXV0_MIX);
	if (!old_mixer || mixer->output != old_mixer->output)
		writel(mixer->output, vdp->base + HISTB_VDP_CBM_MIX1);
	/* Modesets pass no old mixer, restoring VP0 after timing changes/reset. */
	if (mixer->video && (!old_mixer || mixer->video != old_mixer->video)) {
		writel(HISTB_VDP_SIZE(vdp->display_width, vdp->display_height),
		       vdp->base + HISTB_VDP_VP0_IRESO);
		writel(0, vdp->base + HISTB_VDP_VP0_CTRL);
		writel(0, vdp->base + HISTB_VDP_VP0_DFPOS);
		writel(HISTB_VDP_POS(vdp->display_width - 1, vdp->display_height - 1),
		       vdp->base + HISTB_VDP_VP0_DLPOS);
		writel(0, vdp->base + HISTB_VDP_VP0_VFPOS);
		writel(HISTB_VDP_POS(vdp->display_width - 1, vdp->display_height - 1),
		       vdp->base + HISTB_VDP_VP0_VLPOS);
		writel(0xff, vdp->base + HISTB_VDP_VP0_GALPHA);
		writel(0xff, vdp->base + HISTB_VDP_VP0_ALPHA);
	}
	for (i = 0; i < HISTB_VDP_VIDEO_COUNT; i++)
		if (vdp->video_enabled[i])
			csc |= BIT(i + 1);
	writel(csc ? csc | BIT(0) : 0, vdp->base + HISTB_VDP_VDM_YUV2RGB_CTRL);
}

static void histb_gk6323_clut(struct histb_vdp *vdp, const struct histb_vdp_crtc_state *cs,
			      const struct histb_vdp_crtc_state *old)
{
	u32 update = cs->mixer.clut_update;
	u32 offset;

	if (!update || (old && old->clut == cs->clut && old->mixer.clut_update == update))
		return;

	/* Both upload channels feed a shared palette. Publish one bank per commit. */
	vdp->gk_clut_bank ^= 1;
	offset = vdp->gk_clut_bank * GK6323_GFX_CLUT_SIZE;
	memcpy(vdp->gk_clut + offset, cs->clut->data, GK6323_GFX_CLUT_SIZE);
	dma_wmb();
	writel(lower_32_bits(vdp->gk_clut_dma + offset), vdp->base + GK6323_GFX_CLUT_ADDR(0));
	writel(lower_32_bits(vdp->gk_clut_dma + offset), vdp->base + GK6323_GFX_CLUT_ADDR(1));
	writel(update, vdp->base + GK6323_VDP_PARA_UP_VHD);
}

void histb_vdp_flush_inputs(struct histb_vdp *vdp,
			    const struct histb_vdp_crtc_state *cs,
			    const struct histb_vdp_crtc_state *old,
			    u8 pq_layers, bool hdr_updated)
{
	const struct histb_vdp_mixer *mixer = &cs->mixer;
	const struct histb_vdp_mixer *old_mixer = old ? &old->mixer : NULL;
	u8 layers = BIT(0);
	unsigned int i;
	u32 dhd;

	if (!vdp->soc->mv310) {
		histb_cv200_stage_mixer(vdp, mixer, old_mixer);
	} else if (vdp->soc->g1_layer_offset) {
		histb_gk6323_program_gp0(vdp, mixer, old_mixer);
		histb_gk6323_clut(vdp, cs, old);
		histb_gk6323_flush_video(vdp);
		if (!old_mixer || mixer->output != old_mixer->output)
			writel(mixer->output, vdp->base + MV310_CBM_MIX1);
		layers = vdp->gk_video_pending | pq_layers;
	}

	/* Keep the final shadow requests adjacent, including the CBM latch. */
	dma_wmb();
	guard(spinlock_irqsave)(&vdp->irq_lock);
	dhd = readl(vdp->base + vdp->soc->dhd0_ctrl);
	if (vdp->soc->mv310) {
		if (layers || hdr_updated)
			histb_mv310_latch_video(vdp, layers);
	} else {
		for (i = 0; i < HISTB_VDP_VIDEO_COUNT; i++)
			writel(1, vdp->base + HISTB_VDP_V0_UPD + i * HISTB_VDP_VIDEO_OFFSET);
		writel(1, vdp->base + HISTB_VDP_VP0_UPD);
		writel(HISTB_VDP_HDR_REGUP, vdp->base + HISTB_VDP_HDR_UPD);
	}
	histb_vdp_latch_gfx(vdp);
	if (vdp->powered)
		writel(dhd | HISTB_VDP_DHD0_REGUP, vdp->base + vdp->soc->dhd0_ctrl);
	readl(vdp->base + vdp->soc->dhd0_ctrl);
}

