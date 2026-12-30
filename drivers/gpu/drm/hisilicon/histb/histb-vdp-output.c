// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB VDP CVBS/TV output, WBC writeback connector, and debugfs.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/seq_file.h>

#include <dt-bindings/display/sdtv-standards.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_writeback.h>

#include "histb-vdp-internal.h"

static void gk6323_tv_reset(struct drm_connector *connector)
{
	drm_atomic_helper_connector_reset(connector);
	if (connector->state)
		drm_atomic_helper_connector_tv_reset(connector);
}

static enum drm_connector_status gk6323_tv_detect(struct drm_connector *connector, bool force)
{
	/* No plug detection. Prefer a connected HDMI sink on the shared CRTC. */
	return connector_status_unknown;
}

static const struct drm_connector_funcs gk6323_tv_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.detect = gk6323_tv_detect,
	.reset = gk6323_tv_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static int gk6323_tv_check(struct drm_connector *connector, struct drm_atomic_state *state)
{
	struct drm_connector_state *conn = drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc;
	struct drm_display_mode *expected;
	bool matches;
	int ret;

	ret = drm_atomic_helper_connector_tv_check(connector, state);
	if (ret || !conn->crtc)
		return ret;
	crtc = drm_atomic_get_new_crtc_state(state, conn->crtc);
	if (crtc->connector_mask != drm_connector_mask(connector))
		return -EINVAL;

	switch (conn->tv.mode) {
	case DRM_MODE_TV_MODE_PAL:
		expected = drm_mode_analog_pal_576i(connector->dev);
		break;
	case DRM_MODE_TV_MODE_NTSC:
		expected = drm_mode_analog_ntsc_480i(connector->dev);
		break;
	default:
		return -EINVAL;
	}
	if (!expected)
		return -ENOMEM;
	matches = drm_mode_equal(&crtc->mode, expected);
	drm_mode_destroy(connector->dev, expected);
	return matches ? 0 : -EINVAL;
}

static const struct drm_connector_helper_funcs gk6323_tv_helpers = {
	.get_modes = drm_connector_helper_tv_get_modes,
	.atomic_check = gk6323_tv_check,
};

static void gk6323_cvbs_update(void __iomem *base, u32 reg, u32 mask, u32 value)
{
	writel((readl(base + reg) & ~mask) | (value & mask), base + reg);
}

void gk6323_cvbs_program(struct histb_vdp *vdp, bool pal)
{
	/* Ten packed SDATE source filter words, common to both standards. */
	static const u32 filter[] = {
		0x000007f9, 0x0000020e, 0x000007f9, 0x079f0014, 0x014d014d,
		0x0014079f, 0x00000001, 0x80808181, 0x00808080, 0x00000113,
	};
	void __iomem *base = vdp->base;
	unsigned int i;
	u32 active = pal ? 288 : 240;
	u32 back = pal ? 22 : 18;
	u32 front = pal ? 2 : 4;

	/* The second field has one extra blank line. The mid-line
	 * phase is a count in the high half of HSYNC2, without a bias.
	 */
	writel(HISTB_VDP_DHD0_REGUP, base + MV310_DHD0_CTRL);
	writel(MV310_SIZE(720, pal ? 132 : 119), base + MV310_DHD0_HSYNC1);
	writel(MV310_POS(pal ? 11 : 18, pal ? 300 : 310), base + MV310_DHD0_HSYNC2);
	writel(MV310_SIZE(active, back), base + MV310_DHD0_VSYNC);
	writel(front - 1, base + MV310_DHD0_VSYNC2);
	writel(MV310_SIZE(active, back + 1), base + MV310_DHD0_VPLUS);
	writel(front - 1, base + MV310_DHD0_VPLUS2);
	writel(MV310_SIZE(pal ? 63 : 62, 3), base + MV310_DHD0_PWR);
	gk6323_cvbs_update(base, MV310_VO_MUX, BIT(13), 0);

	/* Bits 24:17 of GP0_CTRL are RAZ on GK6323; clear only progressive flags. */
	gk6323_cvbs_update(base, MV310_GP0_CTRL,
			   MV310_GP0_READ_PROGRESSIVE | MV310_GP0_UPDATE_PROGRESSIVE,
			   0);
	gk6323_cvbs_update(base, MV310_GP0_ZME_VINFO, BIT(18), 0);
	writel(1, base + MV310_GP0_UPD);

	for (i = 0; i < ARRAY_SIZE(filter); i++)
		writel(filter[i], base + GK6323_SDATE_FILTER + 4 * i);
	writel(pal ? 0x6a8440dc : 0x008400dc, base + GK6323_SDATE_CTRL);
	gk6323_cvbs_update(base, GK6323_SDATE_CHROMA, GENMASK(31, 29), 0);
	writel(0xba, base + GK6323_SDATE_DELAY);
	gk6323_cvbs_update(base, GK6323_SDATE_ORDER, 0x777777, 0x653421);
	/*
	 * Stock vdp_vdac_reset -> vdp_vdac_ctrl(0): assert active-high BIT(21)
	 * power-down/reset while clearing VBG BIT(22) and [20:16], set drive,
	 * wait 1 ms, then clear VDAC_LINK before powering VDAC up.
	 */
	gk6323_cvbs_update(base, GK6323_VDAC_CTRL, GENMASK(22, 16), BIT(21));
	gk6323_cvbs_update(base, GK6323_VDAC_DRIVE, GENMASK(15, 0), 0x4100);
	usleep_range(1000, 1500);
	writel(0, base + GK6323_VDAC_LINK);
	gk6323_cvbs_update(base, GK6323_VDAC_CTRL, GENMASK(22, 0), BIT(22) | 8);
	writel(0x70, base + GK6323_VDAC0);
}

void gk6323_cvbs_off(struct histb_vdp *vdp)
{
	struct gk6323_cvbs *tv = vdp->cvbs;

	if (!tv || !tv->enabled)
		return;
	writel(0x70, vdp->base + GK6323_VDAC0);
	gk6323_cvbs_update(vdp->base, GK6323_VDAC_CTRL, GENMASK(22, 21), BIT(21));
	writel(0, vdp->base + GK6323_GDM_CTRL);
	clk_bulk_disable_unprepare(ARRAY_SIZE(tv->clocks), tv->clocks);
	tv->enabled = false;
}

static void histb_vdp_print_regs(struct drm_printer *p, struct histb_vdp *vdp)
{
	unsigned int i;

	drm_printf(p, "VDP g0=%08x dhd0=%08x irq=%08x mask=%08x\n",
		   readl(vdp->base + vdp->soc->g0_ctrl),
		   readl(vdp->base + vdp->soc->dhd0_ctrl),
		   readl(vdp->base + HISTB_VDP_VOINTSTA),
		   readl(vdp->base + HISTB_VDP_VOINTMSK));
	if (vdp->soc->g1_layer_offset) {
		drm_printf(p, "VDP g1=%08x src=%08x stride=%08x mixg0=%08x smmu=%08x err=%08x\n",
			   readl(vdp->base + vdp->soc->g0_ctrl + vdp->soc->g1_layer_offset),
			   readl(vdp->base + MV310_GFX_SRC_INFO + vdp->soc->g1_fdr_offset),
			   readl(vdp->base + MV310_GFX_STRIDE + vdp->soc->g1_fdr_offset),
			   readl(vdp->base + MV310_MIXG0_MIX),
			   readl(vdp->base + GK6323_SMMU_SCR),
			   readl(vdp->base + GK6323_MST_BUS_ERR_STA));
	}
	if (vdp->soc->g1_layer_offset && vdp->num_planes > GK6323_V0_PLANE)
		drm_printf(p, "VDP v0=%08x vp0=%08x fdr=%08x stride=%08x bypass=%08x csc=%08x mixv0=%08x cbm=%08x\n",
			   readl(vdp->base + GK6323_V0_CTRL), readl(vdp->base + GK6323_VP0_CTRL),
			   readl(vdp->base + GK6323_FDR_V0_SRC_INFO),
			   readl(vdp->base + GK6323_FDR_V0_STRIDE),
			   readl(vdp->base + GK6323_FDR_V0_BYPASS),
			   readl(vdp->base + GK6323_V0_CSC_CTRL),
			   readl(vdp->base + GK6323_MIXV0_MIX), readl(vdp->base + MV310_CBM_MIX1));
	if (vdp->soc->mv310)
		return;
	drm_printf(p, "VDP VO=%08x uf=%08x master=%08x/%08x mixg=%08x\n",
		   readl(vdp->base + HISTB_VDP_VOCTRL),
		   readl(vdp->base + 0x0050),
		   readl(vdp->base + HISTB_VDP_VOMASTERSEL),
		   readl(vdp->base + 0x003c),
		   readl(vdp->base + HISTB_VDP_MIXG0_MIX));
	for (i = 0; i < HISTB_VDP_GFX_COUNT; i++) {
		u32 off = histb_vdp_gfx_ids[i] * HISTB_VDP_GFX_OFFSET;

		drm_printf(p, "VDP G%u=%08x addr=%08x stride=%08x in=%08x src=%08x df=%08x/%08x vf=%08x/%08x\n",
			   histb_vdp_gfx_ids[i],
			   readl(vdp->base + HISTB_VDP_G0_CTRL + off),
			   readl(vdp->base + HISTB_VDP_G0_ADDR + off),
			   readl(vdp->base + HISTB_VDP_G0_STRIDE + off),
			   readl(vdp->base + HISTB_VDP_G0_IRESO + off),
			   readl(vdp->base + HISTB_VDP_G0_SFPOS + off),
			   readl(vdp->base + HISTB_VDP_G0_DFPOS + off),
			   readl(vdp->base + HISTB_VDP_G0_DLPOS + off),
			   readl(vdp->base + HISTB_VDP_G0_VFPOS + off),
			   readl(vdp->base + HISTB_VDP_G0_VLPOS + off));
	}
	drm_printf(p, "VDP V0=%08x in=%08x out=%08x y=%08x c=%08x stride=%08x region=%08x p0=%08x\n",
		   readl(vdp->base + HISTB_VDP_V0_CTRL),
		   readl(vdp->base + HISTB_VDP_V0_IRESO),
		   readl(vdp->base + HISTB_VDP_V0_ORESO),
		   readl(vdp->base + HISTB_VDP_V0_P0LADDR),
		   readl(vdp->base + HISTB_VDP_V0_P0CADDR),
		   readl(vdp->base + HISTB_VDP_V0_P0STRIDE),
		   readl(vdp->base + HISTB_VDP_V0_16REGIONENL),
		   readl(vdp->base + HISTB_VDP_V0_P0CTRL));
	drm_printf(p, "VDP ZME h=%08x v=%08x ratio=%08x hcoef=%08x vcoef=%08x\n",
		   readl(vdp->base + HISTB_VDP_V0_HSP),
		   readl(vdp->base + HISTB_VDP_V0_VSP),
		   readl(vdp->base + HISTB_VDP_V0_VSR),
		   readl(vdp->base + HISTB_VDP_V0_HLCOEFAD),
		   readl(vdp->base + HISTB_VDP_V0_VLCOEFAD));
	drm_printf(p, "VDP VDM=%08x csc=%08x scale=%08x dc=%08x/%08x/%08x rgb=%08x/%08x/%08x/%08x CVM=%08x/%08x/%08x\n",
		   readl(vdp->base + HISTB_VDP_VDM_CTRL),
		   readl(vdp->base + HISTB_VDP_VDM_YUV2RGB_CTRL),
		   readl(vdp->base + HISTB_VDP_VDM_YUV2RGB_SCALE2P),
		   readl(vdp->base + HISTB_VDP_VDM_YUV2RGB_IN_DC00),
		   readl(vdp->base + HISTB_VDP_VDM_YUV2RGB_IN_DC00 + 4),
		   readl(vdp->base + HISTB_VDP_VDM_YUV2RGB_IN_DC00 + 8),
		   readl(vdp->base + HISTB_VDP_VDM_RGB2LMS_CTRL),
		   readl(vdp->base + HISTB_VDP_VDM_RGB2LMS_SCALE2P),
		   readl(vdp->base + HISTB_VDP_VDM_RGB2LMS_MIN),
		   readl(vdp->base + HISTB_VDP_VDM_RGB2LMS_MAX),
		   readl(vdp->base + HISTB_VDP_CVM_CTRL),
		   readl(vdp->base + HISTB_VDP_CVM1_LMS2IPT_CTRL),
		   readl(vdp->base + HISTB_VDP_CVM1_LMS2IPT_SCALE2P));
	drm_printf(p, "VDP VP0=%08x/%08x/%08x CBM=%08x G0alpha=%08x GP0=%08x mixalpha=%08x\n",
		   readl(vdp->base + HISTB_VDP_VP0_CTRL),
		   readl(vdp->base + HISTB_VDP_VP0_IRESO),
		   readl(vdp->base + HISTB_VDP_VP0_GALPHA),
		   readl(vdp->base + HISTB_VDP_CBM_MIX1),
		   readl(vdp->base + HISTB_VDP_G0_CBMPARA),
		   readl(vdp->base + HISTB_VDP_GP0_CTRL),
		   readl(vdp->base + HISTB_VDP_MIXG0_BKALPHA));
}

static int histb_vdp_regs_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct drm_device *drm = entry->dev;
	struct histb_vdp *vdp = to_histb_vdp(drm);
	int idx;
	struct drm_printer p = drm_seq_file_printer(m);

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	mutex_lock(&vdp->power_lock);
	if (vdp->power_state == HISTB_VDP_ON && READ_ONCE(vdp->powered))
		histb_gk6323_check_master_error(vdp);
	seq_printf(m, "underflows=%lld master_errors=%lld\n",
		   atomic64_read(&vdp->underflows), atomic64_read(&vdp->master_errors));
	if (vdp->power_state != HISTB_VDP_ON || !READ_ONCE(vdp->powered)) {
		seq_puts(m, "VDP inactive (clocks/reset off)\n");
		goto out;
	}
	histb_vdp_print_regs(&p, vdp);
out:
	mutex_unlock(&vdp->power_lock);
	drm_dev_exit(idx);
	return 0;
}

static int histb_vdp_pq_hist_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct drm_device *drm = entry->dev;
	struct histb_vdp *vdp = to_histb_vdp(drm);
	struct histb_vdp_pq_cfg pq;
	struct histb_vdp_acc_hist hist;
	bool have_pq = false;
	int idx;
	unsigned int i;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	drm_modeset_lock(&vdp->pipe.crtc.mutex, NULL);
	if (vdp->pipe.crtc.state) {
		pq = to_histb_vdp_crtc_state(vdp->pipe.crtc.state)->pq;
		have_pq = true;
	}
	drm_modeset_unlock(&vdp->pipe.crtc.mutex);
	mutex_lock(&vdp->power_lock);
	seq_printf(m, "wbc_frames=%lld\n", atomic64_read(&vdp->wbc_frames));
	if (have_pq) {
		seq_printf(m, "pq: bri=%u con=%u sat=%u hue=%u sharp=%u acc=%u lcacm=%u\n",
			   pq.brightness, pq.contrast, pq.saturation,
			   pq.hue, pq.sharpness, pq.acc_level, pq.lcacm_enable);
	}
	if (vdp->power_state != HISTB_VDP_ON || !READ_ONCE(vdp->powered) ||
	    !vdp->soc->g1_layer_offset) {
		seq_puts(m, "VDP inactive\n");
		goto out;
	}
	histb_vdp_pq_read_acc_hist(&histb_vdp_mmio, vdp, &hist);
	seq_printf(m, "acc_cnt3: low=%u med=%u high=%u\n",
		   hist.cnt3[0], hist.cnt3[1], hist.cnt3[2]);
	seq_puts(m, "acc_hist64:");
	for (i = 0; i < GK6323_VDP_ACC_HIST_BINS; i++)
		seq_printf(m, " %u", hist.bins[i]);
	seq_putc(m, '\n');
out:
	mutex_unlock(&vdp->power_lock);
	drm_dev_exit(idx);
	return 0;
}

const struct drm_debugfs_info histb_vdp_debugfs_files[2] = {
	{ "vdp_regs", histb_vdp_regs_show, 0 },
	{ "vdp_pq_hist", histb_vdp_pq_hist_show, 0 },
};

static const u32 gk6323_wbc_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV61,
};

static int gk6323_wb_conn_get_modes(struct drm_connector *connector)
{
	return drm_add_modes_noedid(connector, GK6323_VDP_WBC_MAX_WIDTH,
				    GK6323_VDP_WBC_MAX_HEIGHT);
}

static int gk6323_wb_encoder_atomic_check(struct drm_encoder *encoder,
					  struct drm_crtc_state *crtc_state,
					  struct drm_connector_state *conn_state)
{
	struct drm_framebuffer *fb;
	struct drm_gem_dma_object *yobj, *cobj;
	struct histb_vdp_wbc_cfg cfg = {};

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;
	if (!crtc_state->active ||
	    (crtc_state->adjusted_mode.flags & DRM_MODE_FLAG_INTERLACE))
		return -EINVAL;
	fb = conn_state->writeback_job->fb;
	if (fb->modifier != DRM_FORMAT_MOD_LINEAR || fb->format->num_planes != 2)
		return -EINVAL;

	switch (fb->format->format) {
	case DRM_FORMAT_NV12:
		cfg.fmt = HISTB_VDP_WBC_NV12;
		break;
	case DRM_FORMAT_NV21:
		cfg.fmt = HISTB_VDP_WBC_NV21;
		break;
	case DRM_FORMAT_NV16:
		cfg.fmt = HISTB_VDP_WBC_NV16;
		break;
	case DRM_FORMAT_NV61:
		cfg.fmt = HISTB_VDP_WBC_NV61;
		break;
	default:
		return -EINVAL;
	}

	yobj = drm_fb_dma_get_gem_obj(fb, 0);
	cobj = drm_fb_dma_get_gem_obj(fb, 1);
	if (!yobj || !cobj ||
	    to_histb_vdp_shadow_object(&yobj->base) ||
	    to_histb_vdp_shadow_object(&cobj->base))
		return -EINVAL;

	{
		bool is_420 = cfg.fmt == HISTB_VDP_WBC_NV12 ||
			      cfg.fmt == HISTB_VDP_WBC_NV21;
		u64 y_span = (u64)fb->height * fb->pitches[0];
		u64 c_span = (u64)(is_420 ? fb->height / 2U : fb->height) *
			     fb->pitches[1];
		u64 y_size = yobj->base.size, c_size = cobj->base.size;
		u64 y_dma, c_dma, y_end, c_end;

		if (yobj->base.import_attach)
			y_size = min_t(u64, y_size,
				       yobj->base.import_attach->dmabuf->size);
		if (cobj->base.import_attach)
			c_size = min_t(u64, c_size,
				       cobj->base.import_attach->dmabuf->size);
		if (check_add_overflow((u64)fb->offsets[0], y_span, &y_end) ||
		    check_add_overflow((u64)fb->offsets[1], c_span, &c_end) ||
		    y_end > y_size || c_end > c_size ||
		    check_add_overflow((u64)yobj->dma_addr, (u64)fb->offsets[0], &y_dma) ||
		    check_add_overflow((u64)cobj->dma_addr, (u64)fb->offsets[1], &c_dma) ||
		    upper_32_bits(y_dma) || upper_32_bits(c_dma))
			return -EINVAL;
		if (yobj->base.import_attach &&
		    !histb_gk6323_direct_import(yobj, y_end))
			return -EINVAL;
		if (cobj->base.import_attach &&
		    !histb_gk6323_direct_import(cobj, c_end))
			return -EINVAL;

		cfg.src_w = crtc_state->adjusted_mode.hdisplay;
		cfg.src_h = crtc_state->adjusted_mode.vdisplay;
		cfg.dst_w = fb->width;
		cfg.dst_h = fb->height;
		cfg.y_dma = lower_32_bits(y_dma);
		cfg.c_dma = lower_32_bits(c_dma);
		cfg.y_stride = fb->pitches[0];
		cfg.c_stride = fb->pitches[1];
	}
	if (!histb_vdp_wbc_validate(&cfg))
		return -EINVAL;
	return 0;
}

static const struct drm_connector_helper_funcs gk6323_wb_conn_helpers = {
	.get_modes = gk6323_wb_conn_get_modes,
};

static const struct drm_connector_funcs gk6323_wb_conn_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_helper_funcs gk6323_wb_enc_helpers = {
	.atomic_check = gk6323_wb_encoder_atomic_check,
};

int gk6323_wbc_init(struct histb_vdp *vdp)
{
	int ret;

	drm_connector_helper_add(&vdp->wb_conn.base, &gk6323_wb_conn_helpers);
	ret = drm_writeback_connector_init(&vdp->drm, &vdp->wb_conn,
					   &gk6323_wb_conn_funcs,
					   &gk6323_wb_enc_helpers,
					   gk6323_wbc_formats,
					   ARRAY_SIZE(gk6323_wbc_formats),
					   drm_crtc_mask(&vdp->pipe.crtc));
	if (ret)
		return ret;
	/* Allow simultaneous HDMI + WBC_DHD0 capture on the same DHD0 CRTC. */
	vdp->pipe.encoder.possible_clones =
		drm_encoder_mask(&vdp->pipe.encoder) |
		drm_encoder_mask(&vdp->wb_conn.encoder);
	vdp->wb_conn.encoder.possible_clones = vdp->pipe.encoder.possible_clones;
	vdp->wb_state = HISTB_VDP_WBC_IDLE;
	return 0;
}

/* A stalled frame may never latch WBC disable. Retire it after clock gating. */
bool histb_vdp_abort_wbc(struct histb_vdp *vdp)
{
	guard(spinlock_irqsave)(&vdp->irq_lock);
	if (!histb_vdp_wb_active(vdp))
		return false;

	histb_vdp_wbc_disable(&histb_vdp_mmio, vdp);
	writel(readl(vdp->base + HISTB_VDP_VOINTMSK) & ~GK6323_VDP_WBC_DHD0_INT,
	       vdp->base + HISTB_VDP_VOINTMSK);
	vdp->wb_state = HISTB_VDP_WBC_DRAINING;
	return true;
}

void histb_vdp_commit_wbc_job(struct histb_vdp *vdp,
			      struct drm_atomic_state *state,
			      struct drm_crtc_state *new_state)
{
	struct drm_connector_state *wb_cs;
	struct drm_framebuffer *wfb;
	struct drm_gem_dma_object *yobj, *cobj;
	struct histb_vdp_wbc_cfg wcfg;
	unsigned int wb_timeout_ms;
	unsigned long flags;

	if (!histb_vdp_wb_ready(vdp))
		return;
	wb_cs = drm_atomic_get_new_connector_state(state, &vdp->wb_conn.base);
	if (!wb_cs || !wb_cs->writeback_job)
		return;
	if (!new_state || !new_state->active || !vdp->powered || READ_ONCE(vdp->scanout_fault) ||
	    !wb_cs->writeback_job->fb) {
		drm_writeback_queue_job(&vdp->wb_conn, wb_cs);
		drm_writeback_signal_completion(&vdp->wb_conn, -EIO);
		return;
	}

	wfb = wb_cs->writeback_job->fb;
	yobj = drm_fb_dma_get_gem_obj(wfb, 0);
	cobj = drm_fb_dma_get_gem_obj(wfb, 1);
	wcfg = (struct histb_vdp_wbc_cfg) {
		.src_w = vdp->display_width,
		.src_h = vdp->display_height,
		.dst_w = wfb->width,
		.dst_h = wfb->height,
		.y_dma = lower_32_bits(yobj->dma_addr + wfb->offsets[0]),
		.c_dma = lower_32_bits(cobj->dma_addr + wfb->offsets[1]),
		.y_stride = wfb->pitches[0],
		.c_stride = wfb->pitches[1],
		.bt601 = vdp->display_height < 720,
		.dither = true,
	};

	switch (wfb->format->format) {
	case DRM_FORMAT_NV21:
		wcfg.fmt = HISTB_VDP_WBC_NV21;
		break;
	case DRM_FORMAT_NV16:
		wcfg.fmt = HISTB_VDP_WBC_NV16;
		break;
	case DRM_FORMAT_NV61:
		wcfg.fmt = HISTB_VDP_WBC_NV61;
		break;
	default:
		wcfg.fmt = HISTB_VDP_WBC_NV12;
		break;
	}

	/* The single CRTC serializes job submission through completion or reset. */
	spin_lock_irqsave(&vdp->irq_lock, flags);
	reinit_completion(&vdp->wb_done);
	drm_writeback_queue_job(&vdp->wb_conn, wb_cs);
	vdp->wb_state = HISTB_VDP_WBC_ACTIVE;
	writel(GK6323_VDP_WBC_DHD0_INT, vdp->base + HISTB_VDP_VOMSKINTSTA);
	writel(readl(vdp->base + HISTB_VDP_VOINTMSK) | GK6323_VDP_WBC_DHD0_INT,
	       vdp->base + HISTB_VDP_VOINTMSK);
	histb_vdp_wbc_program(&histb_vdp_mmio, vdp, &wcfg);
	spin_unlock_irqrestore(&vdp->irq_lock, flags);

	wb_timeout_ms = max_t(unsigned int, 150U,
			      DIV_ROUND_UP(3U * vdp->close_delay_us, 1000U));
	if (!wait_for_completion_timeout(&vdp->wb_done,
					 msecs_to_jiffies(wb_timeout_ms))) {
		if (histb_vdp_abort_wbc(vdp)) {
			drm_warn(&vdp->drm, "WBC_DHD0 timeout; resetting VDP\n");
			WRITE_ONCE(vdp->scanout_fault, true);
		} else {
			/*
			 * IRQ already claimed wb_state = IDLE and will signal
			 * drm_writeback_signal_completion() right before complete().
			 */
			wait_for_completion(&vdp->wb_done);
		}
	}
}

int gk6323_cvbs_init(struct histb_vdp *vdp, struct device *dev)
{
	struct drm_device *drm = &vdp->drm;
	struct device_node *jack;
	struct gk6323_cvbs *tv;
	u32 standards = SDTV_STD_PAL | SDTV_STD_NTSC_M;
	unsigned int modes = 0;
	int ret;

	jack = of_graph_get_remote_node(dev->of_node, 1, 0);
	if (!jack)
		return 0;
	if (!of_device_is_compatible(jack, "composite-video-connector")) {
		of_node_put(jack);
		return -EINVAL;
	}
	of_property_read_u32(jack, "sdtv-standards", &standards);
	of_node_put(jack);
	if (standards & SDTV_STD_PAL)
		modes |= BIT(DRM_MODE_TV_MODE_PAL);
	if (standards & SDTV_STD_NTSC_M)
		modes |= BIT(DRM_MODE_TV_MODE_NTSC);
	if (!modes)
		return -EINVAL;

	tv = drmm_simple_encoder_alloc(drm, struct gk6323_cvbs, encoder, DRM_MODE_ENCODER_TVDAC);
	if (IS_ERR(tv))
		return PTR_ERR(tv);
	tv->standards = standards & (SDTV_STD_PAL | SDTV_STD_NTSC_M);
	tv->clocks[0].id = "sdate";
	tv->clocks[1].id = "vdac-ref";
	tv->clocks[2].id = "vdac";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(tv->clocks), tv->clocks);
	if (ret)
		return ret;
	tv->encoder.possible_crtcs = drm_crtc_mask(&vdp->pipe.crtc);
	ret = drm_mode_create_tv_properties(drm, modes);
	if (ret)
		return ret;
	ret = drmm_connector_init(drm, &tv->connector, &gk6323_tv_funcs,
				  DRM_MODE_CONNECTOR_Composite, NULL);
	if (ret)
		return ret;
	tv->connector.interlace_allowed = true;
	drm_connector_helper_add(&tv->connector, &gk6323_tv_helpers);
	drm_object_attach_property(&tv->connector.base, drm->mode_config.tv_mode_property,
				   modes & BIT(DRM_MODE_TV_MODE_PAL) ?
				   DRM_MODE_TV_MODE_PAL : DRM_MODE_TV_MODE_NTSC);
	vdp->cvbs = tv;
	return drm_connector_attach_encoder(&tv->connector, &tv->encoder);
}

