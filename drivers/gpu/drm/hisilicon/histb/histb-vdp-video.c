// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB VDP video planes, tile/P010 unpacking, ZME/IFIR scaling,
 * video CSC, and GK6323 V0/V1 framebuffer pin/retire lifecycle.
 */
#include <linux/dma-buf.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>

#include <media/gk-tde-scanout.h>
#include <media/gk-vdh.h>

#include "histb-vdp-internal.h"
#include "histb-vdp-zme.h"

/*
 * VDH stores the high eight and low two bits in separate tile regions.
 * The framebuffer dimensions are the CODED dimensions (see histb_drm.h).
 * A decoder tail guard is allowed, so object size cannot supply coded height.
 */
int histb_vdp_tile_layout(struct drm_framebuffer *fb,
				 struct histb_vdp_tile_layout *layout)
{
	bool gk6323 = fb->modifier == DRM_FORMAT_MOD_HISTB_GK6323_10BIT;
	struct drm_gem_dma_object *obj;
	u64 luma, offsets[4], sizes[4], address, total, object_size;
	unsigned int i;

	if (!histb_vdp_tiled(fb) || !(fb->flags & DRM_MODE_FB_MODIFIERS) ||
	    fb->flags & DRM_MODE_FB_INTERLACED || fb->format->num_planes != 1 ||
	    fb->width < 2 || fb->width > HISTB_VDP_MAX_WIDTH ||
	    fb->height < 2 || fb->height > HISTB_VDP_MAX_HEIGHT ||
	    (fb->width | fb->height) & 1 || fb->offsets[0] ||
	    fb->pitches[0] != (gk6323 ? gk_vdec_vdh_pitch(fb->width) : ALIGN(fb->width, 256)))
		return -EINVAL;
	obj = drm_fb_dma_get_gem_obj(fb, 0);
	/* A fragmented import's linear shadow is never a native tile surface. */
	if (!obj || to_histb_vdp_shadow_object(&obj->base))
		return -EINVAL;
	object_size = obj->base.size;
	if (obj->base.import_attach)
		object_size = min_t(u64, object_size,
			obj->base.import_attach->dmabuf->size);
	luma = (u64)fb->pitches[0] * ALIGN(fb->height, 64);
	offsets[0] = 0;
	offsets[1] = luma;
	offsets[2] = luma * 3 / 2;
	offsets[3] = luma * 7 / 4;
	sizes[0] = luma;
	sizes[1] = luma / 2;
	sizes[2] = luma / 4;
	sizes[3] = luma / 8;
	total = luma * 15 / 8;
	if (total > object_size)
		return -EINVAL;
	if (gk6323 && (!obj->dma_addr || obj->dma_addr >= GK6323_PHYS_DMA_LIMIT ||
		       total > GK6323_PHYS_DMA_LIMIT - obj->dma_addr ||
		       (obj->base.import_attach && !histb_gk6323_direct_import(obj, total))))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (offsets[i] > object_size ||
		    sizes[i] > object_size - offsets[i] ||
		    check_add_overflow((u64)obj->dma_addr, offsets[i], &address) ||
		    !IS_ALIGNED(address, 64) || address > U32_MAX ||
		    sizes[i] - 1 > U32_MAX - address)
			return -EINVAL;
		layout->address[i] = address;
	}
	layout->pitch = fb->pitches[0];
	layout->low_pitch = fb->pitches[0] / 4;
	return 0;
}

/* CV200 routes V0 SDR YCbCr conversion through VDM, not the legacy CSC. */
static void histb_vdp_program_video_csc(struct histb_vdp *vdp, unsigned int id,
					const struct drm_plane_state *state)
{
	static const s16 matrix[2][2][9] = {
		[DRM_COLOR_YCBCR_BT601] = {
			[DRM_COLOR_YCBCR_LIMITED_RANGE] = {
				1192, 0, 1634, 1192, -400, -833, 1192, 2066, 0,
			},
			[DRM_COLOR_YCBCR_FULL_RANGE] = {
				1024, 0, 1436, 1024, -352, -731, 1024, 1815, 0,
			},
		},
		[DRM_COLOR_YCBCR_BT709] = {
			[DRM_COLOR_YCBCR_LIMITED_RANGE] = {
				1192, 0, 1836, 1192, -218, -547, 1192, 2166, 0,
			},
			[DRM_COLOR_YCBCR_FULL_RANGE] = {
				1024, 0, 1613, 1024, -191, -479, 1024, 1901, 0,
			},
		},
	};
	const s16 *coef = matrix[state->color_encoding][state->color_range];
	s32 y_dc = state->color_range == DRM_COLOR_YCBCR_LIMITED_RANGE ? -1024 : 0;
	unsigned int i;
	u32 coef_reg = id ? 0x3528 : HISTB_VDP_VDM_YUV2RGB_COEF00;
	u32 dc_reg = id ? 0x3568 : HISTB_VDP_VDM_YUV2RGB_IN_DC00;
	u32 out_reg = id ? 0x3574 : HISTB_VDP_VDM_YUV2RGB_OUT_DC00;

	/* PQ Q10 coefficients become Q13; DC channels are Y, Cb, Cr. */
	for (i = 0; i < 9; i++)
		writel((coef[i] * 8) & 0xffff,
		       vdp->base + coef_reg + i * 4);
	writel(13, vdp->base + HISTB_VDP_VDM_YUV2RGB_SCALE2P);
	writel(y_dc & 0x3fff, vdp->base + dc_reg);
	writel((-8192) & 0x3fff, vdp->base + dc_reg + 4);
	writel((-8192) & 0x3fff, vdp->base + dc_reg + 8);
	for (i = 0; i < 3; i++)
		writel(0, vdp->base + out_reg + i * 4);
	writel(0, vdp->base + HISTB_VDP_V0_CSC_IDC + id * HISTB_VDP_VIDEO_OFFSET);
	/* The SDR provider selects 14-bit YCbCr with transfer functions bypassed. */
	writel(BIT(0) | BIT(4) | BIT(6), vdp->base + HISTB_VDP_VDM_CTRL);
}

static void histb_vdp_v0_chain_init(struct histb_vdp *vdp)
{
	unsigned int i;

	for (i = 0; i < 9; i++) {
		writel(i % 4 == 0 ? 1 : 0,
		       vdp->base + HISTB_VDP_VDM_RGB2LMS_COEF + i * 4);
		writel(i % 4 == 0 ? 0x4000 : 0,
		       vdp->base + HISTB_VDP_CVM1_LMS2IPT_COEF + i * 4);
	}
	writel(0, vdp->base + HISTB_VDP_VDM_RGB2LMS_SCALE2P);
	writel(1, vdp->base + HISTB_VDP_VDM_RGB2LMS_CTRL);
	writel(readl(vdp->base + HISTB_VDP_CVM_CTRL) & ~BIT(1),
	       vdp->base + HISTB_VDP_CVM_CTRL);
	writel(15 | BIT(5), vdp->base + HISTB_VDP_CVM1_LMS2IPT_SCALE2P);
	writel(0, vdp->base + HISTB_VDP_CVM1_LMS2IPT_MIN);
	writel(0x7fff, vdp->base + HISTB_VDP_CVM1_LMS2IPT_MAX);
	for (i = 0; i < 3; i++)
		writel(0, vdp->base + HISTB_VDP_CVM1_LMS2IPT_OUT_DC + i * 4);
	writel(1, vdp->base + HISTB_VDP_CVM1_LMS2IPT_CTRL);
}

static void histb_vdp_program_zme(struct histb_vdp *vdp, unsigned int id,
				  u32 sw, u32 sh, u32 dw, u32 dh)
{
	struct histb_vdp_zme *zme = &vdp->zme[id];
	u32 off = id * HISTB_VDP_VIDEO_OFFSET;
	dma_addr_t address = zme->dma;
	u32 hsp, vsp, vratio;

	if (zme->valid && (id || (zme->src_width == sw && zme->src_height == sh &&
				 zme->dst_width == dw && zme->dst_height == dh)))
		return;
	if (!id) {
		zme->bank ^= 1;
		address += zme->bank * HISTB_VDP_CV200_ZME_SIZE;
		histb_vdp_cv200_build_zme(zme->cpu + zme->bank * HISTB_VDP_CV200_ZME_SIZE,
					sw, sh, dw, dh);
		hsp = div_u64((u64)(sw / 2) << 20, dw) * 2 |
			BIT(24) | BIT(25) | BIT(26) | BIT(30) | BIT(31);
		vsp = FIELD_PREP(GENMASK(20, 19), 1) |
			BIT(23) | BIT(24) | BIT(30) | BIT(31);
		vratio = div_u64((u64)sh << 12, dh);
	} else {
		/* CV200 V1 is unity scanout with vertical chroma reconstruction only. */
		hsp = BIT(20) | BIT(24);
		vsp = FIELD_PREP(GENMASK(20, 19), 1) | BIT(23) | BIT(24) | BIT(30);
		vratio = BIT(12);
	}
	dma_wmb();
	writel(lower_32_bits(address), vdp->base + HISTB_VDP_V0_HLCOEFAD + off);
	writel(lower_32_bits(address + 256), vdp->base + HISTB_VDP_V0_HCCOEFAD + off);
	writel(lower_32_bits(address + 512), vdp->base + HISTB_VDP_V0_VLCOEFAD + off);
	writel(lower_32_bits(address + 768), vdp->base + HISTB_VDP_V0_VCCOEFAD + off);
	writel(0xf, vdp->base + HISTB_VDP_V0_PARAUP + off);
	writel(hsp, vdp->base + HISTB_VDP_V0_HSP + off);
	writel(vsp, vdp->base + HISTB_VDP_V0_VSP + off);
	writel(vratio, vdp->base + HISTB_VDP_V0_VSR + off);
	writel(0, vdp->base + HISTB_VDP_V0_HLOFFSET + off);
	writel(0, vdp->base + HISTB_VDP_V0_HCOFFSET + off);
	writel(id ? 0 : (u16)-512, vdp->base + HISTB_VDP_V0_VOFFSET + off);
	writel(id ? 0 : (u16)-512, vdp->base + HISTB_VDP_V0_VBOFFSET + off);
	zme->src_width = sw;
	zme->src_height = sh;
	zme->dst_width = dw;
	zme->dst_height = dh;
	zme->valid = true;
}

void histb_vdp_video_disable(struct histb_vdp *vdp, unsigned int id)
{
	u32 off = id * HISTB_VDP_VIDEO_OFFSET;

	vdp->video_enabled[id] = false;
	writel(readl(vdp->base + HISTB_VDP_V0_CTRL + off) &
	       ~(HISTB_VDP_V0_SURFACE_EN | HISTB_VDP_V0_SURFACE_C_EN),
	       vdp->base + HISTB_VDP_V0_CTRL + off);
	writel(0, vdp->base + HISTB_VDP_V0_16REGIONENL + off);
	if (id)
		writel(0, vdp->base + HISTB_VDP_V0_P0CTRL + off);
}

struct histb_vdp_p010_band {
	struct work_struct work;
	struct drm_framebuffer *fb;
	const u8 *src[2];
	u8 *dst;
	u32 first, rows;
};

static void histb_vdp_pack_band(struct work_struct *work)
{
	struct histb_vdp_p010_band *band = container_of(work, struct histb_vdp_p010_band, work);
	struct drm_framebuffer *fb = band->fb;
	struct histb_vdp_p010_fb *packed = container_of(fb, struct histb_vdp_p010_fb, base);
	u32 pitch = packed->pitch;
	u32 y = band->first;

	/* Split on chroma rows so each worker owns complete pairs of luma rows. */
	histb_vdp_cv200_p010_to_nv15(band->dst + 2 * y * pitch, pitch,
				     band->src[0] + 2 * y * fb->pitches[0],
				     fb->pitches[0], fb->width, 2 * band->rows);
	histb_vdp_cv200_p010_to_nv15(band->dst + (fb->height + y) * pitch, pitch,
				     band->src[1] + y * fb->pitches[1],
				     fb->pitches[1], fb->width, band->rows);
	dma_wmb();
}

static void histb_vdp_pack_p010(void *context, const u8 *data)
{
	struct drm_plane_state *state = context;
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	struct histb_vdp_p010_fb *packed = container_of(fb, struct histb_vdp_p010_fb, base);
	struct histb_vdp_p010_band bands[4];
	const u8 *luma = data ? data : shadow->data[0].vaddr;
	const u8 *chroma = data ? data + fb->height * fb->pitches[0] : shadow->data[1].vaddr;
	u8 *dst = packed->packed + (packed->bank ^ 1) * packed->size;
	u32 i, count, first = 0;

	/* About one worker per MiB of luma. Keep small frames on the caller. */
	count = min_t(u32, num_online_cpus(), ARRAY_SIZE(bands));
	count = min_t(u32, count, DIV_ROUND_UP(fb->width * fb->height, SZ_512K));
	for (i = 0; i < count; i++) {
		struct histb_vdp_p010_band *band = &bands[i];
		u32 end = (i + 1) * (fb->height / 2) / count;

		band->fb = fb;
		band->src[0] = luma;
		band->src[1] = chroma;
		band->dst = dst;
		band->first = first;
		band->rows = end - first;
		first = end;
		if (i) {
			INIT_WORK_ONSTACK(&band->work, histb_vdp_pack_band);
			queue_work(system_dfl_wq, &band->work);
		}
	}
	histb_vdp_pack_band(&bands[0].work);

	/* All source mappings and the inactive bank belong to this commit. */
	for (i = 1; i < count; i++) {
		flush_work(&bands[i].work);
		destroy_work_on_stack(&bands[i].work);
	}
}

static bool histb_vdp_stage_p010(struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_gem_object *gem = drm_gem_fb_get_obj(fb, 0);
	typeof(gk_tde_readback) *readback;
	struct dma_buf *buf;
	int ret = -ENODEV;

	/* Only large local WC surfaces benefit from a cacheable copy. */
	if (!IS_ENABLED(CONFIG_VIDEO_GK6323_TDE) ||
	    !to_histb_vdp(fb->dev)->soc->g1_layer_offset || fb->width * fb->height <= 1920 * 1080)
		return false;
	if (drm_gem_is_imported(gem) ||
	    gem != drm_gem_fb_get_obj(fb, 1) || fb->pitches[0] != fb->pitches[1] ||
	    fb->offsets[1] != fb->offsets[0] + fb->height * fb->pitches[0])
		return false;

	readback = symbol_get(gk_tde_readback);
	if (!readback)
		return false;
	buf = drm_gem_prime_export(gem, O_RDONLY);
	if (!IS_ERR(buf)) {
		ret = readback(fb->dev->dev, buf, fb->offsets[0], fb->pitches[0],
			       fb->height * 3 / 2, histb_vdp_pack_p010, state);
		dma_buf_put(buf);
	}
	symbol_put(gk_tde_readback);
	return !ret;
}

static int histb_vdp_copy_p010(struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	struct histb_vdp_p010_fb *packed = container_of(fb, struct histb_vdp_p010_fb, base);
	int ret;

	ret = histb_vdp_check_source(fb);
	if (ret)
		return ret;
	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	if (!histb_vdp_stage_p010(state))
		histb_vdp_pack_p010(state, NULL);
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	dma_wmb();
	packed->bank ^= 1;
	return 0;
}

u32 histb_vdp_video_pitch(struct drm_framebuffer *fb, unsigned int index)
{
	if (fb->format->format == DRM_FORMAT_P010)
		return container_of(fb, struct histb_vdp_p010_fb, base)->pitch;
	return fb->pitches[index];
}

u64 histb_vdp_video_address(struct drm_plane_state *state, unsigned int index)
{
	struct drm_framebuffer *fb = state->fb;
	struct histb_vdp_p010_fb *packed;

	if (fb->format->format != DRM_FORMAT_P010)
		return histb_vdp_plane_address(state, index);
	packed = container_of(fb, struct histb_vdp_p010_fb, base);
	return (u64)packed->dma + packed->bank * packed->size +
		(index ? (u64)packed->pitch * fb->height : 0) +
		(u64)((state->src.y1 >> 16) / (index ? 2 : 1)) * packed->pitch +
		(state->src.x1 >> 16) / 4 * 5;
}

/*
 * CV200 10-bit tiled decoder frame layout:
 * NV21_TILE and high-eight y_stride/16, low-two stride_2bit/32. CV200
 * VDH programs those strides as S*16 and S*8 respectively: S and S/4 here.
 * vo/vdp_v4_0/hal/common/drv_win_hal.c maps NV21_TILE to SP_TILE_64.
 * Its drv_xdr_adapter.c JudgeCmpAndUvorderByPixFormat sets uv_order=0 for
 * NV21_TILE (raw Cr,Cb), matching the VDH CPU detiler's explicit UV swap.
 * 98cv200/inc/vdp_define.h fixes SP_TILE_64=7 and VDP_DATA_WTH_10=1.
 * 98cv200/vdp_hal_intf.c forwards stAddress/stAddress_lb without repacking;
 * vdp_drv_vid.c SetVidCrop/SetVidAddr keeps all four bases intact, selects
 * tile crop in pixels, and uses NADDR/NCADDR for the low-two regions.
 * vdp_hal_vid.c SetSrcCropReso sets chroma y to luma y/2; SetTileStride
 * writes byte strides directly. Selected common hi3798cv200/hi_reg_vdp.h
 * defines 16-bit halves at e08/e48/e4c (not the MV310 register layout).
 */
int histb_vdp_tile_source_check(const struct drm_plane_state *state)
{
	const struct drm_rect *src = &state->src;
	u32 width = drm_rect_width(src), height = drm_rect_height(src);

	/* Only the 64-pixel aligned hardware crop, no secondary horizontal crop. */
	if (state->rotation != DRM_MODE_ROTATE_0 ||
	    src->x1 < 0 || src->y1 < 0 || !width || !height ||
	    src->x2 > ((u64)state->fb->width << 16) ||
	    src->y2 > ((u64)state->fb->height << 16) ||
	    (src->x1 & ((64 << 16) - 1)) ||
	    ((src->y1 | width | height) & ((2 << 16) - 1)))
		return -EINVAL;
	return 0;
}

void histb_mv310_video_disable(struct histb_vdp *vdp)
{
	writel(0, vdp->base + GK6323_V0_CTRL);
	writel(0, vdp->base + GK6323_VP0_CTRL);
	writel(2, vdp->base + MV310_CBM_MIX1);
	vdp->video_enabled[0] = false;
}

static void histb_mv310_program_video_csc(struct histb_vdp *vdp,
					  const struct drm_plane_state *state)
{
	/* 12-bit fractional (scale=4096) limited-range YCbCr -> full-range RGB */
	static const s16 bt709_lim[9] = {
		4768, 0, 7343,
		4768, -873, -2183,
		4768, 8651, 0,
	};
	static const s16 bt601_lim[9] = {
		4768, 0, 6537,
		4768, -1605, -3330,
		4768, 8262, 0,
	};
	static const s16 dc_lim[6] = { -64, -512, -512, 0, 0, 0 };
	const s16 *coef = (state->color_encoding == DRM_COLOR_YCBCR_BT601) ?
			  bt601_lim : bt709_lim;
	unsigned int i;

	writel((readl(vdp->base + GK6323_V0_CSC_SCALE) & ~7U) | 4U,
	       vdp->base + GK6323_V0_CSC_SCALE);
	writel(0, vdp->base + GK6323_V0_CSC_CLIP_MIN);
	writel(0x3ff, vdp->base + GK6323_V0_CSC_CLIP_MAX);
	writel(readl(vdp->base + MV310_HIHDR_DITHER) & ~BIT(5),
	       vdp->base + MV310_HIHDR_DITHER);
	for (i = 0; i < 9; i++)
		writel(coef[i] & 0x7fff, vdp->base + GK6323_V0_CSC_COEF + i * 4);
	for (i = 0; i < 6; i++)
		writel(dc_lim[i] & 0x7ff, vdp->base + GK6323_V0_CSC_DC + i * 4);
	writel(readl(vdp->base + GK6323_V0_CSC_CTRL) | BIT(0) | BIT(4),
	       vdp->base + GK6323_V0_CSC_CTRL);
}

static int histb_mv310_program_video(struct histb_vdp *vdp,
				     struct drm_plane_state *state,
				     const struct drm_plane_state *old_state,
				     bool copy)
{
	struct drm_framebuffer *fb = state->fb;
	u32 sw, sh, dw, dh, x, y, mw, mh, pitch, cpitch;
	bool was_enabled = vdp->video_enabled[0];
	int ret;

	if (!histb_vdp_plane_visible(state)) {
		histb_mv310_video_disable(vdp);
		return 0;
	}
	if (copy) {
		ret = histb_vdp_copy_shadow(state);
		if (ret) {
			histb_mv310_video_disable(vdp);
			return ret;
		}
	}
	sw = drm_rect_width(&state->src) >> 16;
	sh = drm_rect_height(&state->src) >> 16;
	dw = drm_rect_width(&state->dst);
	dh = drm_rect_height(&state->dst);
	x = state->dst.x1;
	y = state->dst.y1;
	mw = vdp->display_width ?: dw;
	mh = vdp->display_height ?: dh;
	pitch = histb_vdp_video_pitch(fb, 0);
	cpitch = histb_vdp_video_pitch(fb, 1);

	writel(0, vdp->base + GK6323_FDR_V0_Y_ADDR_H);
	writel(lower_32_bits(histb_vdp_video_address(state, 0)),
	       vdp->base + GK6323_FDR_V0_Y_ADDR_L);
	writel(0, vdp->base + GK6323_FDR_V0_C_ADDR_H);
	writel(lower_32_bits(histb_vdp_video_address(state, 1)),
	       vdp->base + GK6323_FDR_V0_C_ADDR_L);
	vdp->video_enabled[0] = true;

	if (was_enabled && histb_vdp_plane_config_unchanged(old_state, state) &&
	    old_state->fb->pitches[1] == fb->pitches[1] &&
	    old_state->color_encoding == state->color_encoding &&
	    old_state->normalized_zpos == state->normalized_zpos)
		return 0;

	writel(0, vdp->base + GK6323_FDR_V0_READ);
	writel(0, vdp->base + GK6323_FDR_V0_MAC);
	writel(fb->format->format != DRM_FORMAT_NV21 ? BIT(4) : 0,
	       vdp->base + GK6323_FDR_V0_CHROMA);
	writel(0xf, vdp->base + GK6323_FDR_V0_BYPASS);
	writel(3, vdp->base + GK6323_FDR_V0_SRC_INFO);
	writel(MV310_SIZE(sw, sh), vdp->base + GK6323_FDR_V0_SRC_RESO);
	writel(0, vdp->base + GK6323_FDR_V0_SRC_CROP);
	writel(MV310_SIZE(sw, sh), vdp->base + GK6323_FDR_V0_IRESO);
	writel(pitch | (cpitch << 16), vdp->base + GK6323_FDR_V0_STRIDE);

	writel(0, vdp->base + GK6323_V0_ZME_HSP);
	writel(0, vdp->base + GK6323_V0_ZME_VSP);
	writel(0, vdp->base + GK6323_V0_MUTE);
	writel(MV310_SIZE(dw, dh), vdp->base + GK6323_V0_ZME_ORESO);
	writel(MV310_POS(x, y), vdp->base + GK6323_V0_DFPOS);
	writel(MV310_POS(x + dw - 1, y + dh - 1), vdp->base + GK6323_V0_DLPOS);
	writel(MV310_POS(x, y), vdp->base + GK6323_V0_VFPOS);
	writel(MV310_POS(x + dw - 1, y + dh - 1), vdp->base + GK6323_V0_VLPOS);
	writel(BIT(31) | (state->alpha >> 8), vdp->base + GK6323_V0_CTRL);

	histb_mv310_program_video_csc(vdp, state);

	writel(MV310_SIZE(mw, mh), vdp->base + GK6323_VP0_IRESO);
	writel(0, vdp->base + GK6323_VP0_DFPOS);
	writel(MV310_SIZE(mw, mh), vdp->base + GK6323_VP0_DLPOS);
	writel(0, vdp->base + GK6323_VP0_VFPOS);
	writel(MV310_SIZE(mw, mh), vdp->base + GK6323_VP0_VLPOS);
	writel(0xff, vdp->base + GK6323_VP0_BK_ALPHA);
	writel(1, vdp->base + GK6323_MIXV0_MIX);
	writel(BIT(31) | 0xff, vdp->base + GK6323_VP0_CTRL);
	writel(state->normalized_zpos ? 0x12 : 0x21, vdp->base + MV310_CBM_MIX1);

	return 0;
}

int histb_vdp_program_video(struct histb_vdp *vdp, unsigned int id,
				  struct drm_plane_state *state,
				  const struct drm_plane_state *old_state,
				  bool hdr, bool copy)
{
	struct drm_framebuffer *fb = state->fb;
	struct histb_vdp_tile_layout tile;
	u32 sw, sh, dw, dh, x, y, off = id * HISTB_VDP_VIDEO_OFFSET;
	u32 pitch, cpitch, ctrl, i;
	bool was_enabled = vdp->video_enabled[id];
	bool tiled = fb && histb_vdp_tiled(fb);
	int ret;

	if (vdp->soc->mv310 && !vdp->soc->g1_layer_offset)
		return histb_mv310_program_video(vdp, state, old_state, copy);

	if (!histb_vdp_plane_visible(state)) {
		histb_vdp_video_disable(vdp, id);
		return 0;
	}
	if (tiled) {
		if (id || vdp->soc->mv310 ||
		    state->crtc->state->adjusted_mode.flags &
		    (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_3D_MASK))
			return -EINVAL;
		ret = histb_vdp_tile_source_check(state);
		if (ret)
			return ret;
		ret = histb_vdp_tile_layout(fb, &tile);
		if (ret)
			return ret;
	}
	if (copy && !tiled) {
		ret = fb->format->format == DRM_FORMAT_P010 ?
			histb_vdp_copy_p010(state) : histb_vdp_copy_shadow(state);
		if (ret) {
			histb_vdp_video_disable(vdp, id);
			return ret;
		}
	}
	sw = drm_rect_width(&state->src) >> 16;
	sh = drm_rect_height(&state->src) >> 16;
	dw = drm_rect_width(&state->dst);
	dh = drm_rect_height(&state->dst);
	x = state->dst.x1;
	y = state->dst.y1;
	pitch = tiled ? tile.pitch : histb_vdp_video_pitch(fb, 0);
	cpitch = tiled ? tile.pitch : histb_vdp_video_pitch(fb, 1);
	vdp->video_enabled[id] = true;
	writel(tiled ? tile.address[0] : lower_32_bits(histb_vdp_video_address(state, 0)),
	       vdp->base + HISTB_VDP_V0_P0LADDR + off);
	writel(tiled ? tile.address[1] : lower_32_bits(histb_vdp_video_address(state, 1)),
	       vdp->base + HISTB_VDP_V0_P0CADDR + off);
	if (!id) {
		writel(tiled ? tile.address[2] : 0, vdp->base + HISTB_VDP_V0_NADDR);
		writel(tiled ? tile.address[3] : 0, vdp->base + HISTB_VDP_V0_NCADDR);
	}
	if (was_enabled && histb_vdp_plane_config_unchanged(old_state, state) &&
	    old_state->fb->pitches[1] == fb->pitches[1] &&
	    old_state->color_encoding == state->color_encoding &&
	    old_state->color_range == state->color_range)
		return 0;

	histb_vdp_v0_chain_init(vdp);
	writel(BIT(31), vdp->base + HISTB_VDP_V0_PRERD + off);
	writel(1, vdp->base + HISTB_VDP_V0_16REGIONENL + off);
	writel(0, vdp->base + HISTB_VDP_V0_MULTI_MODE + off);
	writel(0xf, vdp->base + HISTB_VDP_V0_SMMU_BYPASS0 + off);
	writel(0, vdp->base + HISTB_VDP_V0_SMMU_BYPASS1 + off);
	writel(0, vdp->base + HISTB_VDP_V0_SMMU_BYPASS2 + off);
	writel(0, vdp->base + HISTB_VDP_V0_SMMU_BYPASS3 + off);
	writel(pitch | cpitch << 16, vdp->base + HISTB_VDP_V0_P0STRIDE + off);
	if (!id) {
		u32 sx = tiled ? state->src.x1 >> 16 : 0;
		u32 sy = tiled ? state->src.y1 >> 16 : 0;

		writel(tiled ? tile.low_pitch | tile.low_pitch << 16 : 0,
		       vdp->base + HISTB_VDP_V0_TILE_STRIDE);
		writel(sx | sy << 16, vdp->base + HISTB_VDP_V0_TILE_LOFFSET);
		writel(sx | (sy / 2) << 16, vdp->base + HISTB_VDP_V0_TILE_COFFSET);
		writel(0, vdp->base + HISTB_VDP_V0_LADDROFFSET);
		writel(0, vdp->base + HISTB_VDP_V0_CADDROFFSET);
	}
	writel(HISTB_VDP_SIZE(sw, sh), vdp->base + HISTB_VDP_V0_IRESO + off);
	writel(HISTB_VDP_SIZE(dw, dh), vdp->base + HISTB_VDP_V0_ORESO + off);
	writel((sw - 1) << 12, vdp->base + HISTB_VDP_V0_CPOS + off);
	histb_vdp_program_zme(vdp, id, sw, sh, dw, dh);
	writel(HISTB_VDP_POS(x, y), vdp->base + HISTB_VDP_V0_DFPOS + off);
	writel(HISTB_VDP_POS(x + dw - 1, y + dh - 1),
	       vdp->base + HISTB_VDP_V0_DLPOS + off);
	writel(HISTB_VDP_POS(x, y), vdp->base + HISTB_VDP_V0_VFPOS + off);
	writel(HISTB_VDP_POS(x + dw - 1, y + dh - 1),
	       vdp->base + HISTB_VDP_V0_VLPOS + off);
	writel(0x04080200, vdp->base + HISTB_VDP_V0_BK + off);
	writel(0x04080200, vdp->base + HISTB_VDP_V0_MUTE_BK + off);
	writel(state->alpha >> 8, vdp->base + HISTB_VDP_V0_CBMPARA + off);
	/* Transparent letterbox must not hide a lower sibling video layer. */
	writel(0, vdp->base + HISTB_VDP_V0_ALPHA + off);
	if (id) {
		for (i = 1; i < 16; i++)
			writel(0, vdp->base + HISTB_VDP_V0_P0CTRL + off + i * 0x20);
		writel(sw - 1, vdp->base + HISTB_VDP_V0_P0RESO + off);
		writel(HISTB_VDP_POS(x, y), vdp->base + HISTB_VDP_V0_P0VFPOS + off);
		writel(HISTB_VDP_POS(x + sw - 1, y + sh - 1),
		       vdp->base + HISTB_VDP_V0_P0VLPOS + off);
		writel(1, vdp->base + HISTB_VDP_V0_P0CTRL + off);
	}
	if (hdr)
		histb_vdp_cv200_hdr_bt2020_csc(vdp->base);
	else
		histb_vdp_program_video_csc(vdp, id, state);
	ctrl = FIELD_PREP(HISTB_VDP_V0_IFMT, tiled ? HISTB_VDP_V0_IFMT_SP_TILE_64 :
			  HISTB_VDP_V0_IFMT_SP_420) |
		FIELD_PREP(HISTB_VDP_V0_REQ_CTRL, 3) | HISTB_VDP_V0_NONSECURE |
		(!tiled && fb->format->format != DRM_FORMAT_NV21 ? HISTB_VDP_V0_UV_ORDER : 0) |
		FIELD_PREP(HISTB_VDP_V0_CHM_RMODE, HISTB_VDP_V0_RMODE_PROGRESSIVE) |
		FIELD_PREP(HISTB_VDP_V0_LM_RMODE, HISTB_VDP_V0_RMODE_PROGRESSIVE) |
		FIELD_PREP(HISTB_VDP_V0_IFIR_MODE, 3) |
		FIELD_PREP(HISTB_VDP_V0_DATA_WIDTH, histb_vdp_ten_bit(fb) ? 1 : 0) |
		HISTB_VDP_V0_SURFACE_EN;
	writel(ctrl, vdp->base + HISTB_VDP_V0_CTRL + off);
	return 0;
}

static void histb_gk6323_v0_ifir_init(struct histb_vdp *vdp)
{
	static const s16 ifir[] = {-7, 12, -17, 25, -38, 58, -105, 328};
	void __iomem *base = vdp->base;
	unsigned int i;

	writel(0, base + GK6323_V0_LINK_CTRL);
	writel(0, base + GK6323_V0_HPZME);
	writel(0, base + GK6323_V0_HPZME_COEF);
	writel(0, base + GK6323_V0_ZME2_HSP);
	writel(0, base + GK6323_V0_ZME2_VSP);
	writel(0, base + GK6323_V0_ZME2_VSR);
	writel(3 << 1, base + GK6323_V0_IFIR_CTRL);
	for (i = 0; i < ARRAY_SIZE(ifir); i += 2)
		writel((ifir[i] & 0x3ff) | ((ifir[i + 1] & 0x3ff) << 16),
		       base + GK6323_V0_IFIR_COEF + i * 2);
}

int histb_gk6323_v0_zme_plan(const struct drm_display_mode *mode,
			     u32 sw, u32 sh, u32 dw, u32 dh,
			     struct histb_gk6323_zme_plan *plan)
{
	u64 hratio, vratio;

	plan->vskip = histb_vdp_gk6323_vskip(sw, sh, dh, mode->clock, mode->htotal);
	sh >>= plan->vskip;
	plan->hpzme = false;
	plan->z1_in_w = sw;
	plan->z1_out_w = dw;
	plan->z1_out_h = dh;

	/* Keep the intermediate image within the SHARP line buffer on UHD. */
	if (mode->hdisplay >= 3840 && mode->vdisplay >= 2160 &&
	    dw >= 2 * sw && dh >= 2 * sh) {
		plan->z1_out_w = dw / 2;
		plan->z1_out_h = dh / 2;
		if (mode->hdisplay == 4096 && mode->vdisplay == 2160 &&
		    sw <= 1920 && sh <= 1080 && dw > 1920 && dh > 1080) {
			plan->z1_out_w = 1920;
			plan->z1_out_h = 1080;
		}
	}

	if (sw > 4 * dw) {
		if ((sw & 3) == 0 && sw >= 8) {
			plan->hpzme = true;
			plan->z1_in_w = sw >> 1;
		}
		if (plan->z1_in_w > 4 * dw) {
			plan->z1_out_w = ALIGN(DIV_ROUND_UP(plan->z1_in_w, 4), 2);
			if (plan->z1_out_w < 2)
				plan->z1_out_w = 2;
			if (plan->z1_out_w > 4 * dw ||
			    plan->z1_out_w > plan->z1_in_w)
				return -EINVAL;
		}
	}

	if (sh > 4 * dh) {
		plan->z1_out_h = ALIGN(DIV_ROUND_UP(sh, 4), 2);
		if (plan->z1_out_h < 2)
			plan->z1_out_h = 2;
		if (plan->z1_out_h > 4 * dh || plan->z1_out_h > sh)
			return -EINVAL;
	}

	/* The two-stage UHD path can enlarge more than 4x in total. */
	if (plan->z1_out_w > 4 * plan->z1_in_w || plan->z1_out_h > 4 * sh)
		return -EINVAL;

	hratio = div_u64((u64)(plan->z1_in_w / 2) << 20, plan->z1_out_w) * 2;
	vratio = div_u64((u64)sh << 12, plan->z1_out_h);
	if (!hratio || hratio > GENMASK(23, 0) ||
	    !vratio || vratio > GENMASK(15, 0))
		return -EINVAL;

	plan->zme2_h = plan->z1_out_w != dw;
	plan->zme2_v = plan->z1_out_h != dh;
	if (plan->zme2_h || plan->zme2_v) {
		hratio = div_u64((u64)(plan->z1_out_w / 2) << 20, dw) * 2;
		vratio = div_u64((u64)plan->z1_out_h << 12, dh);
		if (!hratio || hratio > GENMASK(23, 0) ||
		    !vratio || vratio > GENMASK(15, 0))
			return -EINVAL;
	}
	return 0;
}

static void histb_gk6323_zme_shoot(void __iomem *luma, bool enable)
{
	void __iomem *chroma = luma + sizeof(u32);
	u32 enable_bit = enable ? GK6323_ZME_SHOOT_EN : 0;
	u32 val;

	/* Stock AlgID 15 initializes luma tuning and leaves chroma tuning intact. */
	val = (readl(luma) & ~GENMASK(17, 0)) | GK6323_ZME_SHOOT_LUMA_TUNING;
	writel(val | enable_bit, luma);
	val = readl(chroma) & ~GK6323_ZME_SHOOT_EN;
	writel(val | GK6323_ZME_SHOOT_CHROMA | enable_bit, chroma);
}

static void histb_gk6323_v0_zme(struct histb_vdp *vdp,
				const struct drm_display_mode *mode,
				u32 sw, u32 sh, u32 dw, u32 dh, bool is_420)
{
	struct histb_vdp_zme *zme1 = &vdp->zme[0];
	struct histb_vdp_zme *zme2 = &vdp->zme[1];
	struct histb_gk6323_zme_plan plan;
	void __iomem *base = vdp->base;
	u32 hratio, vratio, hsp, vsp, voffset, dma;

	if (histb_gk6323_v0_zme_plan(mode, sw, sh, dw, dh, &plan))
		return;

	/* FDR crops in original coordinates before selecting every 2^n-th row. */
	writel(FIELD_PREP(GK6323_FDR_LUMA_DRAW, plan.vskip) |
	       FIELD_PREP(GK6323_FDR_CHROMA_DRAW, plan.vskip) | BIT(4) | BIT(0),
	       base + GK6323_FDR_V0_READ);
	sh >>= plan.vskip;

	if (!zme1->valid || zme1->src_width != sw || zme1->src_height != sh ||
	    zme1->dst_width != plan.z1_out_w ||
	    zme1->dst_height != plan.z1_out_h ||
	    zme1->is_420 != is_420 || zme1->hpzme != plan.hpzme) {
		/* Stock xdp_drv_get_vid_hzme: 2x horizontal pre-decimation. */
		writel(plan.hpzme ? BIT(31) : 0, base + GK6323_V0_HPZME);
		writel(plan.hpzme ? (6U | (52U << 10) | (6U << 20)) : 0,
		       base + GK6323_V0_HPZME_COEF);

		zme1->bank ^= 1;
		histb_vdp_gk6323_build_zme((u8 *)zme1->cpu +
					   zme1->bank * HISTB_VDP_CV200_ZME_SIZE,
					   plan.z1_in_w, sh,
					   plan.z1_out_w, plan.z1_out_h, is_420);
		dma = lower_32_bits(zme1->dma +
				    zme1->bank * HISTB_VDP_CV200_ZME_SIZE);

		/*
		 * ZME1 scales luma/chroma and converts 4:2:0 -> 4:2:2 when
		 * is_420. Channels 0/2 fetch horizontal coefficients, 1/3
		 * vertical, matching stock vdp_drv_set_zme_coef.
		 */
		dma_wmb();
		writel(dma, base + GK6323_V0_HLCOEFAD);
		writel(dma + 256, base + GK6323_V0_HCCOEFAD);
		writel(dma + 512, base + GK6323_V0_VLCOEFAD);
		writel(dma + 768, base + GK6323_V0_VCCOEFAD);
		writel(GENMASK(3, 0), base + GK6323_VID_PARAUP);

		hratio = div_u64((u64)(plan.z1_in_w / 2) << 20,
				 plan.z1_out_w) * 2;
		vratio = div_u64((u64)sh << 12, plan.z1_out_h);
		hsp = hratio | BIT(31) | BIT(30) | BIT(24);
		if (plan.z1_in_w != plan.z1_out_w)
			hsp |= BIT(26) | BIT(25);
		vsp = FIELD_PREP(GENMASK(20, 19), is_420 ? 1 : 0) |
		      BIT(31) | BIT(30) | BIT(23);
		voffset = is_420 ? (u16)-512 : 0;
		if (sh != plan.z1_out_h) {
			vsp |= BIT(24);
			voffset |= HISTB_VDP_GK6323_VL_HALF_LINE;
		}

		writel(hsp, base + GK6323_V0_ZME_HSP);
		writel(vsp, base + GK6323_V0_ZME_VSP);
		writel(vratio, base + GK6323_V0_ZME_VSR);
		writel(0, base + GK6323_V0_ZME_HLOFFSET);
		writel(0, base + GK6323_V0_ZME_HCOFFSET);
		writel(voffset, base + GK6323_V0_ZME_VOFFSET);
		writel(voffset, base + GK6323_V0_ZME_VBOFFSET);
		writel(MV310_SIZE(plan.z1_out_w, plan.z1_out_h),
		       base + GK6323_V0_ZME_ORESO);
		/* Stock enables shoot control only on the axes being upscaled. */
		histb_gk6323_zme_shoot(base + GK6323_V0_ZME_HL_SHOOT,
				       plan.z1_in_w < plan.z1_out_w);
		histb_gk6323_zme_shoot(base + GK6323_V0_ZME_VL_SHOOT,
				       sh < plan.z1_out_h);

		zme1->src_width = sw;
		zme1->src_height = sh;
		zme1->dst_width = plan.z1_out_w;
		zme1->dst_height = plan.z1_out_h;
		zme1->is_420 = is_420;
		zme1->hpzme = plan.hpzme;
		zme1->valid = true;
	}

	if (!plan.zme2_h && !plan.zme2_v) {
		writel(0, base + GK6323_V0_ZME2_HSP);
		writel(0, base + GK6323_V0_ZME2_VSP);
		writel(0, base + GK6323_V0_ZME2_VSR);
		if (zme2->valid) {
			histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_HL_SHOOT, false);
			histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_VL_SHOOT, false);
			zme2->valid = false;
		}
		return;
	}

	if (zme2->valid && zme2->src_width == plan.z1_out_w &&
	    zme2->src_height == plan.z1_out_h &&
	    zme2->dst_width == dw && zme2->dst_height == dh)
		return;

	/* Stock vdp_drv_set_vid_zme2: second-stage 4:2:2->4:2:2 scaler. */
	zme2->bank ^= 1;
	histb_vdp_gk6323_build_zme((u8 *)zme2->cpu +
				   zme2->bank * HISTB_VDP_CV200_ZME_SIZE,
				   plan.z1_out_w, plan.z1_out_h,
				   dw, dh, false);
	dma = lower_32_bits(zme2->dma + zme2->bank * HISTB_VDP_CV200_ZME_SIZE);

	dma_wmb();
	writel(dma, base + GK6323_V0_ZME2_HLCOEFAD);
	writel(dma + 256, base + GK6323_V0_ZME2_HCCOEFAD);
	writel(dma + 512, base + GK6323_V0_ZME2_VLCOEFAD);
	writel(dma + 768, base + GK6323_V0_ZME2_VCCOEFAD);
	/* Stock vdp_vid_set_para_upd triggers 0x0f00[8:5] for ZME2. */
	writel(GENMASK(8, 5), base + GK6323_VID_PARAUP);

	hratio = div_u64((u64)(plan.z1_out_w / 2) << 20, dw) * 2;
	vratio = div_u64((u64)plan.z1_out_h << 12, dh);
	hsp = hratio | BIT(24) |
	      (plan.zme2_h ? (BIT(31) | BIT(30) | BIT(26) | BIT(25)) : 0);
	vsp = plan.zme2_v ? (BIT(31) | BIT(30) | BIT(24) | BIT(23)) : 0;

	writel(hsp, base + GK6323_V0_ZME2_HSP);
	writel(0, base + GK6323_V0_ZME2_HLOFFSET);
	writel(0, base + GK6323_V0_ZME2_HCOFFSET);
	writel(vsp, base + GK6323_V0_ZME2_VSP);
	writel(vratio, base + GK6323_V0_ZME2_VSR);
	voffset = plan.zme2_v ? HISTB_VDP_GK6323_VL_HALF_LINE : 0;
	writel(voffset, base + GK6323_V0_ZME2_VOFFSET);
	writel(voffset, base + GK6323_V0_ZME2_VBOFFSET);
	writel(MV310_SIZE(dw, dh), base + GK6323_V0_ZME2_ORESO);
	histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_HL_SHOOT,
			       plan.z1_out_w < dw);
	histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_VL_SHOOT,
			       plan.z1_out_h < dh);

	zme2->src_width = plan.z1_out_w;
	zme2->src_height = plan.z1_out_h;
	zme2->dst_width = dw;
	zme2->dst_height = dh;
	zme2->is_420 = false;
	zme2->hpzme = false;
	zme2->valid = true;
}

static void histb_vdp_mmio_write(void *ctx, u32 off, u32 val)
{
	struct histb_vdp *vdp = ctx;

	writel(val, vdp->base + off);
}

static u32 histb_vdp_mmio_read(void *ctx, u32 off)
{
	struct histb_vdp *vdp = ctx;

	return readl(vdp->base + off);
}

const struct histb_vdp_mmio_ops histb_vdp_mmio = {
	.write = histb_vdp_mmio_write,
	.read = histb_vdp_mmio_read,
};

void histb_gk6323_video_csc(struct histb_vdp *vdp, unsigned int id,
				   enum drm_color_encoding encoding,
				   enum drm_color_range range)
{
	/* Stock 10-bit Q12 limited-range matrices (g_y2r_m33_{601,709,2020}_l). */
	static const s16 lim_601[9] = {
		4784, 0, 6557, 4784, -1610, -3340, 4784, 8279, 0,
	};
	static const s16 lim_709[9] = {
		4784, 0, 7365, 4784, -876, -2190, 4784, 8678, 0,
	};
	static const s16 lim_2020[9] = {
		4784, 0, 6896, 4784, -770, -2672, 4784, 8799, 0,
	};
	static const s16 full_601[9] = {
		4096, 0, 5743, 4096, -1410, -2925, 4096, 7258, 0,
	};
	static const s16 full_709[9] = {
		4096, 0, 6450, 4096, -767, -1917, 4096, 7601, 0,
	};
	static const s16 full_2020[9] = {
		4096, 0, 6040, 4096, -674, -2340, 4096, 7706, 0,
	};
	void __iomem *base = vdp->base;
	void __iomem *coef = base + (id ? GK6323_V1_CSC_COEF : GK6323_V0_CSC_COEF);
	void __iomem *dc = base + (id ? GK6323_V1_CSC_DC : GK6323_V0_CSC_DC);
	const struct histb_vdp_pq_cfg *pq = vdp->pipe.crtc.state ?
		&to_histb_vdp_crtc_state(vdp->pipe.crtc.state)->pq : NULL;
	struct histb_vdp_csc_words words;
	bool full = range == DRM_COLOR_YCBCR_FULL_RANGE;
	const s16 *matrix;
	unsigned int i;

	if (encoding == DRM_COLOR_YCBCR_BT601)
		matrix = full ? full_601 : lim_601;
	else if (encoding == DRM_COLOR_YCBCR_BT2020)
		matrix = full ? full_2020 : lim_2020;
	else
		matrix = full ? full_709 : lim_709;

	histb_vdp_pq_calc_csc(matrix, full, pq, &words);
	for (i = 0; i < 9; i++)
		writel(words.coef[i] & 0x7fff, coef + i * 4);
	for (i = 0; i < 3; i++)
		writel(words.idc[i] & 0x7ff, dc + i * 4);
	for (i = 0; i < 3; i++)
		writel(words.odc[i] & 0x7ff, dc + (i + 3) * 4);
}

static void histb_gk6323_video_setup(struct histb_vdp *vdp, unsigned int id,
				     const struct drm_plane_state *ps)
{
	void __iomem *base = vdp->base;
	void __iomem *fdr = base + id * GK6323_VIDEO_FDR_STRIDE;
	void __iomem *layer = base + id * GK6323_VIDEO_LAYER_STRIDE;
	unsigned int i;

	writel(BIT(31) | 1, fdr + GK6323_FDR_V0_MAC);
	writel(GENMASK(3, 0), fdr + GK6323_FDR_V0_BYPASS);
	writel(0, fdr + GK6323_FDR_V0_Y_ADDR_H);
	writel(0, fdr + GK6323_FDR_V0_C_ADDR_H);
	if (id) {
		/* Enable the V1 chroma filter with its stock two-tap coefficients. */
		writel(BIT(5) | BIT(1), base + GK6323_V1_IFIR_CTRL);
		writel(42 | ((-10 & 0x3ff) << 16), base + GK6323_V1_IFIR_COEF);
		for (i = 1; i < 4; i++)
			writel(0, base + GK6323_V1_IFIR_COEF + i * 4);
	} else {
		histb_gk6323_v0_ifir_init(vdp);
	}

	histb_gk6323_video_csc(vdp, id, ps->color_encoding, ps->color_range);
	writel(0x80200, layer + GK6323_V0_BK);
	writel(id ? 0 : 0xff, layer + GK6323_V0_BK_ALPHA);
	writel(0, layer + GK6323_V0_MUTE);
}

static void histb_gk6323_vp0_setup(struct histb_vdp *vdp)
{
	void __iomem *base = vdp->base;
	u32 size = MV310_SIZE(vdp->display_width, vdp->display_height);

	writel(0x44, base + GK6323_V0_CSC_SCALE);
	writel(0, base + GK6323_V0_CSC_CLIP_MIN);
	writel(0x03ff03ff, base + GK6323_V0_CSC_CLIP_MAX);
	writel(size, base + GK6323_VP0_IRESO);
	writel(0, base + GK6323_VP0_DFPOS);
	writel(size, base + GK6323_VP0_DLPOS);
	writel(0, base + GK6323_VP0_VFPOS);
	writel(size, base + GK6323_VP0_VLPOS);
	writel(0, base + GK6323_VP0_BK);
	writel(0xff, base + GK6323_VP0_BK_ALPHA);
	writel(0, base + GK6323_VP0_MUTE);
	writel(0, base + GK6323_MIXV0_BK);
}

u8 histb_gk6323_video_active(const struct histb_vdp *vdp)
{
	return (vdp->gk_video[0].active ? BIT(0) : 0) |
	       (vdp->gk_video[1].active ? BIT(1) : 0);
}

u8 histb_gk6323_video_visible(const struct histb_vdp *vdp)
{
	u8 mask = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdp->gk_video); i++) {
		struct drm_framebuffer *fb = (vdp->gk_video_pending & BIT(i)) ?
					     vdp->gk_video[i].next :
					     vdp->gk_video[i].active;

		if (fb)
			mask |= BIT(i);
	}
	return mask;
}

u8 histb_gk6323_video_next_visible(struct histb_vdp *vdp)
{
	u8 mask = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdp->gk_video); i++) {
		struct drm_framebuffer *fb = (vdp->gk_video_staged & BIT(i)) ?
					     vdp->gk_video[i].next :
					     vdp->gk_video[i].active;

		if (fb)
			mask |= BIT(i);
	}
	return mask;
}

void histb_gk6323_stage_mixer(struct histb_vdp *vdp, u8 visible)
{
	static const u8 mix[] = { 0, 1, 2, 0x21 };
	void __iomem *base = vdp->base;

	writel((visible << 4) | ((vdp->gk_vhdr_mask & visible) << 6) | !!visible,
	       base + GK6323_V0_CSC_CTRL);
	writel(mix[visible], base + GK6323_MIXV0_MIX);
	writel(BIT(29) | 0xff | (visible ? BIT(31) : 0), base + GK6323_VP0_CTRL);
}

void histb_mv310_latch_video(struct histb_vdp *vdp, u8 layers)
{
	unsigned int i;

	for (i = 0; i < GK6323_VIDEO_COUNT; i++)
		if (layers & BIT(i))
			writel(1, vdp->base + GK6323_V0_UPD + i * GK6323_VIDEO_LAYER_STRIDE);
	writel(1, vdp->base + GK6323_VP0_UPD);
}

void histb_gk6323_video_release(struct histb_vdp *vdp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdp->gk_video); i++) {
		if (vdp->gk_video[i].active)
			drm_framebuffer_put(vdp->gk_video[i].active);
		if (vdp->gk_video[i].next)
			drm_framebuffer_put(vdp->gk_video[i].next);
		vdp->gk_video[i].active = NULL;
		vdp->gk_video[i].next = NULL;
	}
	vdp->gk_video_pending = 0;
	vdp->gk_video_staged = 0;
}

/* The commit tail has observed the same DHD0 latch for all planes. */
void histb_gk6323_video_retire(struct histb_vdp *vdp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vdp->gk_video); i++) {
		if (!(vdp->gk_video_pending & BIT(i)))
			continue;
		if (vdp->gk_video[i].active)
			drm_framebuffer_put(vdp->gk_video[i].active);
		vdp->gk_video[i].active = vdp->gk_video[i].next;
		vdp->gk_video[i].next = NULL;
	}
	vdp->gk_video_pending = 0;
}

static u64 histb_gk6323_video_base_addr(struct drm_framebuffer *fb,
					unsigned int index)
{
	if (fb->format->format == DRM_FORMAT_P010) {
		const struct histb_vdp_p010_fb *packed =
			container_of(fb, struct histb_vdp_p010_fb, base);

		return (u64)packed->dma + packed->bank * packed->size +
		       (index ? (u64)packed->pitch * fb->height : 0);
	}
	return (u64)drm_fb_dma_get_gem_obj(fb, index)->dma_addr + fb->offsets[index];
}

int histb_gk6323_program_video(struct histb_vdp *vdp, unsigned int id,
			       const struct drm_display_mode *mode,
				      struct drm_plane_state *ps,
				      const struct drm_plane_state *old,
				      bool copy)
{
	struct drm_framebuffer *fb = histb_vdp_plane_visible(ps) ? ps->fb : NULL;
	void __iomem *layer = vdp->base + id * GK6323_VIDEO_LAYER_STRIDE;
	void __iomem *fdr = vdp->base + id * GK6323_VIDEO_FDR_STRIDE;
	u32 ctrl = BIT(29) | BIT(30) | (ps->alpha >> 8);
	bool csc_changed = !old || old->color_encoding != ps->color_encoding ||
			   old->color_range != ps->color_range;
	bool unchanged = fb && histb_vdp_plane_config_unchanged(old, ps) &&
			 old->fb->pitches[1] == fb->pitches[1] && !csc_changed;
	bool need_p010 = fb && copy && fb->format->format == DRM_FORMAT_P010;
	bool tiled = fb && histb_vdp_tiled(fb);
	struct histb_vdp_tile_layout tile;
	int ret;

	if (fb == vdp->gk_video[id].active && (!fb || (unchanged && !need_p010)))
		return 0;
	if (fb) {
		if (tiled) {
			ret = histb_vdp_tile_layout(fb, &tile);
			if (ret)
				return ret;
		}
		if (need_p010) {
			ret = histb_vdp_copy_p010(ps);
			if (ret)
				return ret;
		}
		drm_framebuffer_get(fb);
		if (!vdp->gk_video[id].active)
			histb_gk6323_video_setup(vdp, id, ps);
		else if (csc_changed)
			histb_gk6323_video_csc(vdp, id, ps->color_encoding,
					       ps->color_range);
		if (!vdp->gk_video[id].active || !unchanged) {
			u32 sx = ps->src.x1 >> 16;
			u32 sy = ps->src.y1 >> 16;
			u32 sw = drm_rect_width(&ps->src) >> 16;
			u32 sh = drm_rect_height(&ps->src) >> 16;
			u32 dw = drm_rect_width(&ps->dst);
			u32 dh = drm_rect_height(&ps->dst);
			u32 first = MV310_POS(ps->dst.x1, ps->dst.y1);
			u32 last = MV310_POS(ps->dst.x2 - 1, ps->dst.y2 - 1);
			u32 pitch = histb_vdp_video_pitch(fb, 0);
			u32 cpitch = tiled ? pitch : histb_vdp_video_pitch(fb, 1);
			bool is_420 = fb->format->vsub == 2;
			bool uv_order = !tiled && fb->format->format != DRM_FORMAT_NV21 &&
					fb->format->format != DRM_FORMAT_NV61;
			u32 src_info = (is_420 ? 2 : 3) |
				       (histb_vdp_ten_bit(fb) ? BIT(8) : 0);

			if (tiled)
				src_info |= BIT(3);
			writel(src_info, fdr + GK6323_FDR_V0_SRC_INFO);
			writel(MV310_SIZE(fb->width, fb->height),
			       fdr + GK6323_FDR_V0_SRC_RESO);
			writel(MV310_POS(sx, sy), fdr + GK6323_FDR_V0_SRC_CROP);
			writel(MV310_SIZE(sw, sh), fdr + GK6323_FDR_V0_IRESO);
			writel(first, layer + GK6323_V0_DFPOS);
			writel(last, layer + GK6323_V0_DLPOS);
			writel(first, layer + GK6323_V0_VFPOS);
			writel(last, layer + GK6323_V0_VLPOS);
			writel(uv_order ? BIT(4) : 0, fdr + GK6323_FDR_V0_CHROMA);
			writel(pitch | (cpitch << 16), fdr + GK6323_FDR_V0_STRIDE);
			if (!id)
				writel(tiled ? tile.low_pitch | tile.low_pitch << 16 : 0,
				       fdr + GK6323_FDR_V0_LOW_STRIDE);
			/* V1 expands 4:2:0 in its FDR and IFIR path. */
			if (id)
				writel(BIT(4) | BIT(0) | (is_420 ? BIT(13) : 0),
				       fdr + GK6323_FDR_V0_READ);
			else
				histb_gk6323_v0_zme(vdp, mode, sw, sh, dw, dh, is_420);
		}
		if (tiled) {
			writel(0, fdr + GK6323_FDR_V0_Y_LOW_H);
			writel(0, fdr + GK6323_FDR_V0_C_LOW_H);
			writel(tile.address[0], fdr + GK6323_FDR_V0_Y_ADDR_L);
			writel(tile.address[1], fdr + GK6323_FDR_V0_C_ADDR_L);
			writel(tile.address[2], fdr + GK6323_FDR_V0_Y_LOW_L);
			writel(tile.address[3], fdr + GK6323_FDR_V0_C_LOW_L);
		} else {
			writel(lower_32_bits(histb_gk6323_video_base_addr(fb, 0)),
			       fdr + GK6323_FDR_V0_Y_ADDR_L);
			writel(lower_32_bits(histb_gk6323_video_base_addr(fb, 1)),
			       fdr + GK6323_FDR_V0_C_ADDR_L);
		}
		ctrl |= BIT(31);
	} else if (!id) {
		void __iomem *base = vdp->base;

		histb_gk6323_zme_shoot(base + GK6323_V0_ZME_HL_SHOOT, false);
		histb_gk6323_zme_shoot(base + GK6323_V0_ZME_VL_SHOOT, false);
		histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_HL_SHOOT, false);
		histb_gk6323_zme_shoot(base + GK6323_V0_ZME2_VL_SHOOT, false);
		vdp->zme[0].valid = false;
		vdp->zme[1].valid = false;
	}
	writel(ctrl, layer + GK6323_V0_CTRL);
	vdp->gk_video[id].next = fb;
	vdp->gk_video_staged |= BIT(id);
	return 0;
}

void histb_gk6323_flush_video(struct histb_vdp *vdp)
{
	u8 visible;

	if (!vdp->gk_video_staged)
		return;
	visible = histb_gk6323_video_next_visible(vdp);
	if (!histb_gk6323_video_active(vdp) && visible)
		histb_gk6323_vp0_setup(vdp);
	histb_gk6323_stage_mixer(vdp, visible);
	vdp->gk_video_pending = vdp->gk_video_staged;
	vdp->gk_video_staged = 0;
}

int histb_gk6323_check_video(struct histb_vdp *vdp,
				    struct drm_plane_state *ps,
				    struct drm_crtc_state *cs, unsigned int id)
{
	const struct drm_display_mode *mode = &cs->adjusted_mode;
	struct drm_framebuffer *fb = ps->fb;
	const struct drm_format_info *fmt = fb->format;
	u32 sx, sw, sh, dw, dh;
	unsigned int i;
	int ret;

	/* V0 can reduce 16x or enlarge 8x through both stages. V1 has no ZME. */
	ret = drm_atomic_helper_check_plane_state(ps, cs,
						  id ? DRM_PLANE_NO_SCALING : 1 << 13,
						  id ? DRM_PLANE_NO_SCALING : 16 << 16,
						  true, true);
	if (ret || !ps->visible)
		return ret;
	if (mode->hdisplay > vdp->soc->max_width ||
	    mode->vdisplay > vdp->soc->max_height || mode->clock > 594000 ||
	    (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_3D_MASK)) ||
	    (fb->flags & DRM_MODE_FB_INTERLACED) ||
	    ((fb->width | fb->height) & 1))
		return -EINVAL;
	if ((ps->src.x1 | ps->src.y1 | drm_rect_width(&ps->src) |
	     drm_rect_height(&ps->src)) & ((2 << 16) - 1))
		return -EINVAL;

	sx = ps->src.x1 >> 16;
	sw = drm_rect_width(&ps->src) >> 16;
	sh = drm_rect_height(&ps->src) >> 16;
	dw = drm_rect_width(&ps->dst);
	dh = drm_rect_height(&ps->dst);
	if (sw < 2 || sh < 2 || dw < 2 || dh < 2 ||
	    ((ps->dst.x1 | ps->dst.y1 | dw | dh) & 1))
		return -EINVAL;
	if (histb_vdp_ten_bit(fb) && (id || (sx & 3)))
		return -EINVAL;
	if (!id) {
		struct histb_gk6323_zme_plan plan;

		ret = histb_gk6323_v0_zme_plan(mode, sw, sh, dw, dh, &plan);
		if (ret)
			return ret;
	}

	if (histb_vdp_tiled(fb)) {
		struct histb_vdp_tile_layout tile;

		ret = histb_vdp_tile_source_check(ps);
		return ret ? ret : histb_vdp_tile_layout(fb, &tile);
	}

	if (fmt->format == DRM_FORMAT_P010) {
		struct histb_vdp_p010_fb *packed =
			container_of(fb, struct histb_vdp_p010_fb, base);
		u64 end;

		if (!packed->packed || !packed->dma ||
		    !IS_ALIGNED(packed->dma, HISTB_VDP_V0_STRIDE_UNIT) ||
		    !IS_ALIGNED(packed->pitch, HISTB_VDP_V0_STRIDE_UNIT) ||
		    packed->pitch > U16_MAX ||
		    check_add_overflow((u64)packed->dma,
				       (u64)2 * packed->size - 1, &end) ||
		    end >= GK6323_PHYS_DMA_LIMIT)
			return -EINVAL;
		return 0;
	}

	/* Bypass consumes the native bus address, not a VDP IOVA or a shadow. */
	for (i = 0; i < fmt->num_planes; i++) {
		struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, i);
		u32 pitch = fb->pitches[i];
		u32 min_pitch = drm_format_info_min_pitch(fmt, i,
				drm_format_info_plane_width(fmt, fb->width, i));
		u32 rows = drm_format_info_plane_height(fmt, fb->height, i);
		u64 span = (u64)(rows - 1) * pitch + min_pitch;
		u64 end = (u64)fb->offsets[i] + span;
		u64 addr;

		if (!obj || to_histb_vdp_shadow_object(&obj->base) ||
		    !IS_ALIGNED(pitch, HISTB_VDP_V0_STRIDE_UNIT) ||
		    pitch < min_pitch || pitch > U16_MAX ||
		    end > obj->base.size ||
		    check_add_overflow((u64)obj->dma_addr,
				       (u64)fb->offsets[i], &addr) ||
		    !addr || !IS_ALIGNED(addr, HISTB_VDP_V0_STRIDE_UNIT) ||
		    addr >= GK6323_PHYS_DMA_LIMIT ||
		    span > GK6323_PHYS_DMA_LIMIT - addr)
			return -EINVAL;
		if (obj->base.import_attach && !histb_gk6323_direct_import(obj, end))
			return -EINVAL;
	}
	return 0;
}
