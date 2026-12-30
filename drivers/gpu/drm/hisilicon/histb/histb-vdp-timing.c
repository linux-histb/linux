// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB VDP hardware timing, AXI setup, clock/reset lifecycle,
 * vblank IRQ control, and CRTC enable/disable paths.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>

#include "histb-vdp-internal.h"

static void histb_vdp_program_axi(struct histb_vdp *vdp)
{
	u32 value;

	value = readl(vdp->base + HISTB_VDP_VOMIDORDER);
	value |= HISTB_VDP_VOMIDORDER_MID_ENABLE;
	writel(value, vdp->base + HISTB_VDP_VOMIDORDER);

	value = readl(vdp->base + HISTB_VDP_VOAXICTRL);
	value = (value & ~(HISTB_VDP_VOAXICTRL_MASK)) |
		HISTB_VDP_VOAXICTRL_VALUE;
	writel(value, vdp->base + HISTB_VDP_VOAXICTRL);

	value = readl(vdp->base + HISTB_VDP_VOAXICTRL1);
	value = (value & ~HISTB_VDP_VOAXICTRL1_FIELDS) |
		(HISTB_VDP_VOAXICTRL1_VALUE & HISTB_VDP_VOAXICTRL1_FIELDS);
	writel(value, vdp->base + HISTB_VDP_VOAXICTRL1);
}

static void histb_mv310_program_timing(struct histb_vdp *vdp,
				       const struct drm_display_mode *mode)
{
	u32 hfront = mode->hsync_start - mode->hdisplay;
	u32 hsync = mode->hsync_end - mode->hsync_start;
	u32 hblank = mode->htotal - mode->hsync_start;
	u32 vfront = mode->vsync_start - mode->vdisplay;
	u32 vsync = mode->vsync_end - mode->vsync_start;
	u32 vblank = mode->vtotal - mode->vsync_start;
	u32 last = MV310_POS(mode->hdisplay - 1, mode->vdisplay - 1);
	u32 inv = 0;

	/* MV310 master layout is unrelated to CV200 VOAXICTRL. */
	writel((readl(vdp->base + MV310_MST_OUTSTANDING) & ~0xff) | 0x2f,
	       vdp->base + MV310_MST_OUTSTANDING);
	writel((readl(vdp->base + MV310_MST_CTRL) & ~GENMASK(8, 0)) |
	       BIT(8) | BIT(4) | 1, vdp->base + MV310_MST_CTRL);
	writel(readl(vdp->base + MV310_MST_RCHN_PRIO0) | BIT(2),
	       vdp->base + MV310_MST_RCHN_PRIO0);
	/* No CV200 two-channel interleaver: MV310 BSP leaves it disabled. */
	writel(HISTB_VDP_VOCTRL_CLK_GATE_EN, vdp->base + HISTB_VDP_VOCTRL);
	writel(HISTB_VDP_DHD0_PROGRESSIVE | HISTB_VDP_DHD0_REGUP,
	       vdp->base + MV310_DHD0_CTRL);
	writel(0, vdp->base + MV310_DHD0_CTRL1);
	writel(MV310_POS(mode->hdisplay - 1, hblank - 1),
	       vdp->base + MV310_DHD0_HSYNC1);
	writel(hfront - 1, vdp->base + MV310_DHD0_HSYNC2);
	writel(MV310_POS(mode->vdisplay - 1, vblank - 1),
	       vdp->base + MV310_DHD0_VSYNC);
	writel(vfront - 1, vdp->base + MV310_DHD0_VSYNC2);
	writel(0, vdp->base + MV310_DHD0_VPLUS);
	writel(0, vdp->base + MV310_DHD0_VPLUS2);
	writel(MV310_POS(hsync - 1, vsync - 1),
	       vdp->base + MV310_DHD0_PWR);
	/* VTTHD1 line zero, frame mode: one vblank interrupt per frame. */
	writel(0, vdp->base + MV310_DHD0_VTTHD);
	writel(0, vdp->base + MV310_DHD0_VTTHD3);
	writel(0, vdp->base + MV310_DHD0_VTTHD5);
	writel(readl(vdp->base + MV310_VO_MUX) & ~BIT(12),
	       vdp->base + MV310_VO_MUX);
	/*
	 * RGB 4:4:4 output: stock vdp_disp_set_intf_rgb_mode_en (0x4b9a34) and
	 * vdp_disp_set_hdmi_mode (0x4b8a7c) clear BIT(6) for RGB so VDP swaps
	 * internal (R,G,B) onto HDMI's expected (G,B,R) parallel bus before
	 * HDMI CSC (0x0934) and VIDEO_DMUX (0x09a8 = 0x88 / 0xe3).
	 */
	writel(0, vdp->base + MV310_INTF_HDMI_CTRL);
	if (mode->flags & DRM_MODE_FLAG_NHSYNC)
		inv |= MV310_HDMI_HSYNC_INV;
	if (mode->flags & DRM_MODE_FLAG_NVSYNC)
		inv |= MV310_HDMI_VSYNC_INV;
	writel(inv, vdp->base + MV310_INTF_HDMI_SYNC_INV);
	writel(0, vdp->base + MV310_INTF_HDMI_CLIP_L);
	writel(HISTB_VDP_DHD0_CLIP_FULL, vdp->base + MV310_INTF_HDMI_CLIP_H);

	writel(0, vdp->base + MV310_MIXG0_BKG);
	writel(0, vdp->base + MV310_MIXG0_BKALPHA);
	/* MIXG0 slots are bottom-to-top: stock GP_Open uses G0 then G1. */
	if (vdp->soc->g1_layer_offset)
		histb_vdp_gfx_disable(vdp, 1);
	writel(vdp->soc->g1_layer_offset ? GK6323_MIXG0_G0_G1 : 1,
	       vdp->base + MV310_MIXG0_MIX);
	writel(0, vdp->base + MV310_CBM_BKG1);
	/* GK6323 enables GP0 and its CBM slot only for visible graphics. */
	writel(vdp->soc->g1_layer_offset ? 0 : 2, vdp->base + MV310_CBM_MIX1);
	/*
	 * VDP_GP_ORDER_NULL: direct RGB, bypass both ZME and CSC/HDR.
	 * Bits 24:17 are RAZ on GK6323; retain order-mux writes for MV310.
	 */
	writel(0xff | MV310_GP0_UPDATE_PROGRESSIVE | MV310_GP0_READ_PROGRESSIVE |
	       (vdp->soc->g1_layer_offset ? 0 :
		MV310_GP0_ENABLE | FIELD_PREP(MV310_GP0_MUX1, 3) |
		FIELD_PREP(MV310_GP0_MUX2, 2) | FIELD_PREP(MV310_GP0_BOUT, 1)),
	       vdp->base + MV310_GP0_CTRL);
	writel(MV310_SIZE(mode->hdisplay, mode->vdisplay),
	       vdp->base + MV310_GP0_IRESO);
	writel(mode->hdisplay - 1, vdp->base + MV310_GP0_ZME_HINFO);
	writel((mode->vdisplay - 1) | BIT(18),
	       vdp->base + MV310_GP0_ZME_VINFO);
	writel(0, vdp->base + MV310_GP0_ZME_HSP);
	writel(0, vdp->base + MV310_GP0_ZME_VSP);
	writel(0, vdp->base + MV310_GP0_DFPOS);
	writel(last, vdp->base + MV310_GP0_DLPOS);
	writel(0, vdp->base + MV310_GP0_VFPOS);
	writel(last, vdp->base + MV310_GP0_VLPOS);
	writel(1, vdp->base + MV310_GP0_UPD);
	readl(vdp->base + MV310_GP0_UPD);
}

static void histb_vdp_dhd0_stage(struct histb_vdp *vdp, u32 set, u32 clear)
{
	u32 ctrl;

	ctrl = readl(vdp->base + vdp->soc->dhd0_ctrl);
	ctrl &= ~clear;
	ctrl |= set | HISTB_VDP_DHD0_REGUP;
	writel(ctrl, vdp->base + vdp->soc->dhd0_ctrl);
}

static void histb_vdp_dhd0_update(struct histb_vdp *vdp)
{
	histb_vdp_dhd0_stage(vdp, 0, 0);
}

static void histb_vdp_program_rgb_identity_path(struct histb_vdp *vdp)
{
	unsigned int i;
	u32 value;

	/*
	 * The simple DRM pipe submits RGB. Clear optional color transforms,
	 * but keep the CV200 graphics precision conversion below active.
	 */
	writel(readl(vdp->base + HISTB_VDP_GDM_CTRL) &
	       ~HISTB_VDP_GDM_ENABLES,
	       vdp->base + HISTB_VDP_GDM_CTRL);
	writel(readl(vdp->base + HISTB_VDP_GDM_RGB2LMS_CTRL) &
	       ~HISTB_VDP_GDM_RGB2LMS_ENABLE,
	       vdp->base + HISTB_VDP_GDM_RGB2LMS_CTRL);
	writel(readl(vdp->base + HISTB_VDP_HDR_CTRL) &
	       ~HISTB_VDP_HDR_ENABLES,
	       vdp->base + HISTB_VDP_HDR_CTRL);
	writel(readl(vdp->base + HISTB_VDP_G0_CSC_IDC) &
	       ~HISTB_VDP_G0_CSC_ENABLE,
	       vdp->base + HISTB_VDP_G0_CSC_IDC);
	writel(readl(vdp->base + HISTB_VDP_GP0_CSC_IDC) &
	       ~HISTB_VDP_GP0_CSC_ENABLE,
	       vdp->base + HISTB_VDP_GP0_CSC_IDC);
	writel(readl(vdp->base + HISTB_VDP_DHD0_CSC_IDC) &
	       ~HISTB_VDP_DHD0_CSC_ENABLE,
	       vdp->base + HISTB_VDP_DHD0_CSC_IDC);

	/* Clear every CVM processing latch, but preserve output metadata bits. */
	value = readl(vdp->base + HISTB_VDP_CVM_CTRL);
	value &= ~HISTB_VDP_CVM_PIPE_ENABLES;
	writel(value, vdp->base + HISTB_VDP_CVM_CTRL);
	writel(readl(vdp->base + HISTB_VDP_CVM1_RGB2YUV_CTRL) & ~BIT(0),
	       vdp->base + HISTB_VDP_CVM1_RGB2YUV_CTRL);
	writel(readl(vdp->base + HISTB_VDP_CVM2_RGB2YUV_CTRL) &
	       ~HISTB_VDP_CVM2_RGB2YUV_ENABLE,
	       vdp->base + HISTB_VDP_CVM2_RGB2YUV_CTRL);
	/*
	 * CV200 HIFB uses the HDR/CVM2 block even for RGB-to-RGB CSC. Its
	 * Q10 identity coefficient is scaled by 2^(15-10) / 2, giving Q14
	 * unity. Bypassing CVM2 does not preserve the graphics sample width:
	 * adjacent pixel lanes overflow differently before the DHD mixer.
	 */
	for (i = 0; i < 9; i++)
		writel(i % 4 == 0 ? HISTB_VDP_CVM2_CSC_UNITY : 0,
		       vdp->base + HISTB_VDP_CVM2_RGB2YUV_COEF0 + i * 4);
	writel(HISTB_VDP_CVM2_CSC_PRECISION |
	       HISTB_VDP_CVM2_CSC_SCALE_ENABLE,
	       vdp->base + HISTB_VDP_CVM2_RGB2YUV_SCALE2P);
	writel(0, vdp->base + HISTB_VDP_CVM2_RGB2YUV_MIN);
	writel(0x7fff, vdp->base + HISTB_VDP_CVM2_RGB2YUV_MAX);
	writel(0, vdp->base + HISTB_VDP_CVM2_RGB2YUV_OUT_DC0);
	writel(0, vdp->base + HISTB_VDP_CVM2_RGB2YUV_OUT_DC1);
	writel(0, vdp->base + HISTB_VDP_CVM2_RGB2YUV_OUT_DC2);
	writel(value | HISTB_VDP_CVM_ENABLE,
	       vdp->base + HISTB_VDP_CVM_CTRL);
	writel(readl(vdp->base + HISTB_VDP_CVM2_RGB2YUV_CTRL) |
	       HISTB_VDP_CVM2_RGB2YUV_ENABLE,
	       vdp->base + HISTB_VDP_CVM2_RGB2YUV_CTRL);
	writel(HISTB_VDP_HDR_REGUP, vdp->base + HISTB_VDP_HDR_UPD);
}

static void histb_vdp_program_timing(struct histb_vdp *vdp,
				     const struct drm_display_mode *mode)
{
	u32 hfront = mode->hsync_start - mode->hdisplay;
	u32 hsync = mode->hsync_end - mode->hsync_start;
	u32 hback = mode->htotal - mode->hsync_end;
	u32 vfront = mode->vsync_start - mode->vdisplay;
	u32 vsync = mode->vsync_end - mode->vsync_start;
	u32 vback = mode->vtotal - mode->vsync_end;
	u32 sync_inv = HISTB_VDP_DATE_HSYNC_INV;
	u32 ctrl;

	/* CV200's blanking fields include the sync pulse width. */
	writel((mode->hdisplay - 1) | ((hback + hsync - 1) << 16),
	       vdp->base + HISTB_VDP_DHD0_HSYNC1);
	writel((hfront - 1), vdp->base + HISTB_VDP_DHD0_HSYNC2);
	writel((mode->vdisplay - 1) | ((vback + vsync - 1) << 12) |
	       ((vfront - 1) << 22), vdp->base + HISTB_VDP_DHD0_VSYNC);
	writel(0, vdp->base + HISTB_VDP_DHD0_VPLUS);
	writel((hsync - 1) | ((vsync - 1) << 16),
	       vdp->base + HISTB_VDP_DHD0_PWR);
	writel(0, vdp->base + HISTB_VDP_DHD0_VTTHD);

	/* Match the same-device DHD default while HDMI HS/VS stay non-inverted. */
	writel(sync_inv, vdp->base + HISTB_VDP_DHD0_SYNC_INV);

	/* DHD0 is source zero for the HDMI path. */
	writel(readl(vdp->base + HISTB_VDP_VO_MUX) & ~BIT(3),
	       vdp->base + HISTB_VDP_VO_MUX);
	writel(0, vdp->base + HISTB_VDP_DHD0_DATA_SEL);

	/* The DRM framebuffer is RGB; keep the VDP path an explicit identity. */
	histb_vdp_program_rgb_identity_path(vdp);
	writel(0, vdp->base + HISTB_VDP_DHD0_HDMI_CLIP_L);
	writel(HISTB_VDP_DHD0_CLIP_FULL,
	       vdp->base + HISTB_VDP_DHD0_HDMI_CLIP_H);

	/* Route G0 through GP0 and make GP0 the only DHD0 mixer input. */
	writel(1, vdp->base + HISTB_VDP_MIXG0_MIX);
	writel(0, vdp->base + HISTB_VDP_MIXG0_BKALPHA);
	writel(0, vdp->base + HISTB_VDP_CBM_BKG1);
	writel(2, vdp->base + HISTB_VDP_CBM_MIX1);

	writel(HISTB_VDP_GP0_READ_PROGRESSIVE |
	       HISTB_VDP_GP0_ROUTE_ZME_CSC,
	       vdp->base + HISTB_VDP_GP0_CTRL);
	writel(HISTB_VDP_HDR_REGUP, vdp->base + HISTB_VDP_HDR_UPD);

	/* Stock stages HDMI mode before the separate interface-enable update. */
	ctrl = readl(vdp->base + HISTB_VDP_DHD0_CTRL);
	ctrl &= ~(HISTB_VDP_DHD0_ENABLE | HISTB_VDP_DHD0_CBAR_MASK);
	ctrl |= HISTB_VDP_DHD0_PROGRESSIVE | HISTB_VDP_DHD0_HDMI_MODE |
		HISTB_VDP_DHD0_TWOCHN_DEBUG;
	writel(ctrl | HISTB_VDP_DHD0_REGUP,
	       vdp->base + HISTB_VDP_DHD0_CTRL);
}

int histb_vdp_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct histb_vdp *vdp = to_histb_vdp(pipe->crtc.dev);
	unsigned long flags;

	spin_lock_irqsave(&vdp->irq_lock, flags);
	vdp->vblank_enabled = true;
	if (vdp->powered)
		writel(readl(vdp->base + HISTB_VDP_VOINTMSK) |
		       HISTB_VDP_DHD0_VBLANK |
		       histb_vdp_error_irqs(vdp),
		       vdp->base + HISTB_VDP_VOINTMSK);
	spin_unlock_irqrestore(&vdp->irq_lock, flags);

	return 0;
}

void histb_vdp_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct histb_vdp *vdp = to_histb_vdp(pipe->crtc.dev);
	unsigned long flags;

	spin_lock_irqsave(&vdp->irq_lock, flags);
	vdp->vblank_enabled = false;
	if (vdp->powered)
		writel(readl(vdp->base + HISTB_VDP_VOINTMSK) &
		       ~HISTB_VDP_DHD0_VBLANK,
		       vdp->base + HISTB_VDP_VOINTMSK);
	spin_unlock_irqrestore(&vdp->irq_lock, flags);
}

/* The single CRTC serializes all waits through commit_hw_done. */
bool histb_vdp_wait_latch(struct histb_vdp *vdp, unsigned int frames)
{
	struct drm_crtc *crtc = &vdp->pipe.crtc;
	unsigned int timeout_us = max(60000U, 2 * vdp->close_delay_us);
	unsigned long left;

	if (drm_crtc_vblank_get(crtc))
		return false;

	/*
	 * UPD readback flushes writes but is not a portable latch indicator.
	 * Serialize with IRQ claim and skip any edge already pending after
	 * the final REGUP. An IRQ claimed earlier cannot consume this wait.
	 */
	reinit_completion(&vdp->latch_done);
	scoped_guard(spinlock_irqsave, &vdp->irq_lock) {
		u32 pending = readl(vdp->base + HISTB_VDP_VOINTSTA);

		vdp->latch_vblanks = frames + !!(pending & HISTB_VDP_DHD0_VBLANK);
	}
	left = wait_for_completion_timeout(&vdp->latch_done, usecs_to_jiffies(timeout_us));
	if (!left) {
		scoped_guard(spinlock_irqsave, &vdp->irq_lock)
			vdp->latch_vblanks = 0;
		/* Drain an IRQ that claimed the last edge before reusing latch_done. */
		synchronize_irq(vdp->irq);
	}
	drm_crtc_vblank_put(crtc);
	return left != 0;
}

/* Both BSPs expose VOU reset completion through the two VDPVERSION words. */
static int histb_vdp_wait_reset_finished(struct histb_vdp *vdp)
{
	u32 version1;

	return readl_poll_timeout(vdp->base + HISTB_VDP_VERSION1, version1,
				  !version1 &&
				  !readl(vdp->base + HISTB_VDP_VERSION2),
				  2000, 80000);
}

static void histb_vdp_clocks_off(struct histb_vdp *vdp)
{
	clk_bulk_disable_unprepare(vdp->num_clks, vdp->clks);
	reset_control_assert(vdp->div_reset);
}

/* Keep DMA in reset before restoring any clock, even on a failed shutdown. */
static int histb_vdp_start_reset(struct histb_vdp *vdp, unsigned long pixel_rate)
{
	int ret;

	ret = reset_control_assert(vdp->reset);
	if (ret)
		return ret;
	/* Order the main reset before releasing the secondary divider. */
	mb();
	ret = reset_control_deassert(vdp->div_reset);
	if (ret)
		return ret;
	if (vdp->div_reset) {
		/* HPLL programming requires the divider to be out of reset. */
		mb();
		usleep_range(10, 20);
	}
	if (pixel_rate) {
		ret = clk_set_rate(vdp->clks[1].clk, pixel_rate);
		if (ret)
			goto reset_div;
	}
	ret = clk_bulk_prepare_enable(vdp->num_clks, vdp->clks);
	if (ret)
		goto reset_div;
	return 0;

reset_div:
	reset_control_assert(vdp->div_reset);
	return ret;
}

static int histb_vdp_confirm_reset(struct histb_vdp *vdp)
{
	int ret;

	/* Ensure reset assertion is visible before polling VDPVERSION. */
	mb();
	udelay(10);
	ret = histb_vdp_wait_reset_finished(vdp);
	if (ret) {
		WRITE_ONCE(vdp->scanout_fault, true);
		drm_err(&vdp->drm, "VDP reset timed out: %d\n", ret);
	}
	return ret;
}

static int histb_vdp_resources_enable(struct histb_vdp *vdp, unsigned long pixel_rate)
{
	int ret;

	guard(mutex)(&vdp->power_lock);
	if (vdp->power_state == HISTB_VDP_ON)
		return 0;

	ret = histb_vdp_start_reset(vdp, pixel_rate);
	if (ret)
		return ret;
	ret = histb_vdp_confirm_reset(vdp);
	if (!ret)
		ret = reset_control_deassert(vdp->reset);
	if (ret) {
		histb_vdp_clocks_off(vdp);
		return ret;
	}
	/* Ensure reset deassert settles before touching VDP MMIO registers. */
	mb();
	udelay(10);

	vdp->power_state = HISTB_VDP_ON;
	vdp->zme[0].valid = false;
	vdp->zme[1].valid = false;
	if (vdp->soc->g1_layer_offset) {
		/* Explicitly enforce VDP SMMU global bypass, mask NS fault IRQs, and clear AXI errors. */
		writel(0x1, vdp->base + GK6323_SMMU_SCR);
		writel(GK6323_SMMU_FAULTS, vdp->base + GK6323_SMMU_INTMASK_NS);
		writel(GK6323_SMMU_FAULTS, vdp->base + GK6323_SMMU_INTCLR_NS);
		writel(BIT(0), vdp->base + GK6323_MST_BUS_ERR_CLR);
		writel(0, vdp->base + GK6323_MST_BUS_ERR_CLR);
	}
	/* Only CV200's BSP specifies this SRAM low-power value. */
	if (!vdp->soc->mv310)
		writel(HISTB_VDP_VOLOWPOWER_DEFAULT,
		       vdp->base + HISTB_VDP_VOLOWPOWER_CTRL);
	return 0;
}

void histb_vdp_resources_disable(struct histb_vdp *vdp)
{
	int ret;

	guard(mutex)(&vdp->power_lock);
	if (vdp->power_state == HISTB_VDP_OFF)
		return;

	ret = reset_control_assert(vdp->reset);
	if (ret) {
		WRITE_ONCE(vdp->scanout_fault, true);
		drm_err(&vdp->drm, "Failed to assert VDP reset: %d\n", ret);
	} else {
		histb_vdp_confirm_reset(vdp);
	}

	/* Gating the VDP clocks stops DMA even if VDPVERSION never cleared. */
	histb_vdp_clocks_off(vdp);
	vdp->power_state = HISTB_VDP_OFF;
	if (vdp->soc->g1_layer_offset)
		histb_gk6323_video_release(vdp);
	vdp->g0_ar_gb.held = false;
	if (vdp->wb_state == HISTB_VDP_WBC_DRAINING) {
		vdp->wb_state = HISTB_VDP_WBC_IDLE;
		drm_writeback_signal_completion(&vdp->wb_conn, -ETIMEDOUT);
		complete(&vdp->wb_done);
	}
}

static void histb_gk6323_gfx_csc(struct histb_vdp *vdp,
				 const struct histb_vdp_crtc_state *cs)
{
	bool cvbs = vdp->cvbs && vdp->cvbs->enabled;
	struct histb_vdp_csc_words words;
	void __iomem *base = vdp->base;
	unsigned int i;

	if (cs->hdr_eotf != HISTB_VDP_HDR_NONE ||
	    !histb_vdp_pq_gfx_csc(&cs->pq, cvbs, &words)) {
		writel(0, base + GK6323_GDM_CTRL);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(words.coef); i++)
		writel(words.coef[i] & 0x7fff, base + GK6323_GDM_COEF + 4 * i);
	for (i = 0; i < ARRAY_SIZE(words.idc); i++) {
		writel(words.idc[i] & 0x7ff, base + GK6323_GDM_DC + 4 * i);
		writel(words.odc[i] & 0x7ff, base + GK6323_GDM_DC + 4 * (i + 3));
	}
	writel(cvbs ? 5 : 4, base + GK6323_GDM_SCALE);
	writel(0, base + GK6323_GDM_MIN);
	writel(1023, base + GK6323_GDM_MAX);
	writel(BIT(0), base + GK6323_GDM_CTRL);
}

void histb_vdp_gk6323_pq_sync(struct histb_vdp *vdp,
			      const struct histb_vdp_crtc_state *cs,
			      u8 video_vis)
{
	struct histb_vdp_pq_cfg pq = cs->pq;
	u32 pq_w = vdp->display_width, pq_h = vdp->display_height;
	size_t sharp_off;

	/*
	 * Factory pq_mng_set_accen (0x459e78) and g_pf_pq_hal_get_hdr_lc_acm_cfg
	 * (0x1648c14): gate both SDR ACC and LCACM off on HDR10/HLG output.
	 */
	if (cs->hdr_eotf != HISTB_VDP_HDR_NONE) {
		pq.acc_level = 0;
		pq.lcacm_enable = false;
	}

	if (video_vis & BIT(0)) {
		struct drm_plane *vp = histb_vdp_plane(vdp, GK6323_V0_PLANE);

		if (vp && vp->state && vp->state->fb && vp->state->visible) {
			u32 sw = drm_rect_width(&vp->state->src) >> 16;
			u32 sh = drm_rect_height(&vp->state->src) >> 16;
			u32 dw = drm_rect_width(&vp->state->dst);
			u32 dh = drm_rect_height(&vp->state->dst);
			struct histb_gk6323_zme_plan plan;

			if (sw && sh && dw && dh &&
			    !histb_gk6323_v0_zme_plan(&cs->base.adjusted_mode,
						      sw, sh, dw, dh, &plan)) {
				pq_w = plan.z1_out_w;
				pq_h = plan.z1_out_h;
			}
			/* Factory pq_mng_set_sharp_reso_info checks both V0 in & ZME1 out. */
			if (sw > 1920U || sh > 1080U || pq_w > 1920U || pq_h > 1080U)
				pq.sharpness = 0;
		}
	} else {
		/* Disarm 2K SHARP whenever V0 turns off so a later 4K V0 starts clean. */
		pq.sharpness = 0;
	}

	histb_gk6323_gfx_csc(vdp, cs);
	vdp->gk_sharp_bank ^= 1;
	sharp_off = vdp->gk_sharp_bank * GK6323_VDP_SHARP_DMA_SIZE;
	histb_vdp_pq_program_all(&histb_vdp_mmio, vdp,
				 (u32 *)((u8 *)vdp->gk_sharp_coef + sharp_off),
				 lower_32_bits(vdp->gk_sharp_coef_dma + sharp_off),
				 &pq, pq_w, pq_h);
}

static void histb_vdp_enable_cv200_dhd0(struct histb_vdp *vdp,
					const struct drm_display_mode *mode)
{
	histb_vdp_program_axi(vdp);
	/*
	 * CV200's production VO HAL ignores the caller's value and hard-codes
	 * twochn_mode=1 together with DHD0 twochn_debug=1. Program that state
	 * before the DHD0 staging sequence, as done by the vendor driver.
	 */
	writel(readl(vdp->base + HISTB_VDP_VOCTRL) |
	       HISTB_VDP_VOCTRL_CLK_GATE_EN |
	       HISTB_VDP_VOCTRL_TWOCHN_EN |
	       HISTB_VDP_VOCTRL_TWOCHN_MODE,
	       vdp->base + HISTB_VDP_VOCTRL);
	/* Match stock's disabled DHD0 default/update boundary. */
	histb_vdp_dhd0_stage(vdp,
			     HISTB_VDP_DHD0_PROGRESSIVE |
			     HISTB_VDP_DHD0_TWOCHN_DEBUG,
			     HISTB_VDP_DHD0_ENABLE |
			     HISTB_VDP_DHD0_HDMI_MODE |
			     HISTB_VDP_DHD0_P2I_ENABLE |
			     HISTB_VDP_DHD0_CBAR_MASK);
	histb_vdp_program_timing(vdp, mode);
	/* Interface enable is a separate update, followed by stock's second request. */
	histb_vdp_dhd0_stage(vdp,
			     HISTB_VDP_DHD0_ENABLE |
			     HISTB_VDP_DHD0_PROGRESSIVE |
			     HISTB_VDP_DHD0_HDMI_MODE |
			     HISTB_VDP_DHD0_TWOCHN_DEBUG,
			     HISTB_VDP_DHD0_CBAR_MASK);
	histb_vdp_dhd0_update(vdp);
}

static void histb_vdp_sync_gk6323_color_pq(struct histb_vdp *vdp,
					   struct drm_crtc_state *crtc_state,
					   bool tv)
{
	struct histb_vdp_crtc_state *cs = to_histb_vdp_crtc_state(crtc_state);
	u8 video_vis = histb_gk6323_video_visible(vdp);
	size_t hdr_off;

	histb_vdp_gk6323_pq_sync(vdp, cs, video_vis);
	vdp->gk_hdr_bank ^= 1;
	hdr_off = vdp->gk_hdr_bank * HISTB_VDP_GK6323_HDR_COEF_SIZE;
	vdp->gk_vhdr_mask = histb_vdp_gk6323_color_setup(
		vdp->base, (u8 *)vdp->gk_hdr_coef + hdr_off,
		vdp->gk_hdr_coef_dma + hdr_off,
		crtc_state, video_vis,
		tv, cs->hdr_eotf, cs->gk_vhdr_mode,
		cs->gk_gfx_sdr_to_hdr, cs->mixer.gp0_swap_rb, true);

	/* Preload the fixed WBC taps before enabling DHD0 for the first capture after resume. */
	histb_vdp_wbc_load_coefs(&histb_vdp_mmio, vdp, lower_32_bits(vdp->gk_wbc_coef_dma));

	/*
	 * Latch VDP PQ registers (SHARP/ACC/LCACM + VHDR/GHDR) into the
	 * V0 and VP0 shadow domains before DHD0 interface enable so
	 * modesets and S3 resumes do not leave PQ unlatched.
	 */
	writel(1, vdp->base + GK6323_V0_UPD);
	writel(1, vdp->base + GK6323_VP0_UPD);
	readl(vdp->base + GK6323_VP0_UPD);
}

void histb_vdp_crtc_atomic_enable(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(crtc->dev);
	struct drm_simple_display_pipe *pipe = &vdp->pipe;
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	bool tv = crtc_state->adjusted_mode.flags & DRM_MODE_FLAG_INTERLACE;
	unsigned long flags;
	int ret;

	vdp->display_width = crtc_state->adjusted_mode.hdisplay;
	vdp->display_height = crtc_state->adjusted_mode.vdisplay;
	memset(vdp->video_enabled, 0, sizeof(vdp->video_enabled));
	ret = histb_vdp_resources_enable(vdp, vdp->soc->mv310 && !tv ?
					 crtc_state->adjusted_mode.clock * 1000UL : 0);
	if (ret) {
		drm_err(&vdp->drm, "failed to enable VDP resources: %pe\n",
			ERR_PTR(ret));
		goto fault;
	}
	if (tv) {
		ret = clk_set_rate(vdp->clks[1].clk, 13500000);
		if (ret) {
			drm_err(&vdp->drm, "cannot set TV pixel clock: %d\n", ret);
			goto disable;
		}
	}

	/* Cache the active period before a later commit replaces the CRTC mode. */
	vdp->close_delay_us = DIV_ROUND_UP_ULL(
		(u64)crtc_state->adjusted_mode.htotal *
		crtc_state->adjusted_mode.vtotal * 200000,
		(u64)crtc_state->adjusted_mode.clock * 99);

	/* Preserve the vblank request cached before the register clock started. */
	writel(histb_vdp_error_irqs(vdp) |
	       (vdp->vblank_enabled ? HISTB_VDP_DHD0_VBLANK : 0),
	       vdp->base + HISTB_VDP_VOINTMSK);
	writel(~0U, vdp->base + HISTB_VDP_VOMSKINTSTA);
	if (vdp->soc->mv310) {
		if (tv) {
			ret = clk_bulk_prepare_enable(ARRAY_SIZE(vdp->cvbs->clocks),
						      vdp->cvbs->clocks);
			if (ret) {
				drm_err(&vdp->drm, "cannot start TV clocks: %d\n", ret);
				goto disable;
			}
			vdp->cvbs->enabled = true;
		}
		histb_mv310_program_timing(vdp, &crtc_state->adjusted_mode);
		if (tv)
			gk6323_cvbs_program(vdp, vdp->display_height == 576);
	} else {
		histb_vdp_enable_cv200_dhd0(vdp, &crtc_state->adjusted_mode);
	}

	ret = histb_vdp_commit_inputs(vdp, state,
				      to_histb_vdp_crtc_state(crtc_state));
	if (ret)
		goto disable;
	histb_vdp_flush_inputs(vdp, to_histb_vdp_crtc_state(crtc_state), NULL, 0, false);
	if (vdp->soc->g1_layer_offset && vdp->gk_hdr_coef)
		histb_vdp_sync_gk6323_color_pq(vdp, crtc_state, tv);
	if (vdp->soc->mv310) {
		/* Latch G0/GP0 before the separate DHD interface-enable request. */
		histb_vdp_dhd0_stage(vdp, HISTB_VDP_DHD0_ENABLE, 0);
		histb_vdp_dhd0_update(vdp);
		if (tv)
			writel(BIT(31) | 0x70, vdp->base + GK6323_VDAC0);
	}
	spin_lock_irqsave(&vdp->irq_lock, flags);
	vdp->powered = true;
	if (vdp->vblank_enabled)
		writel(HISTB_VDP_DHD0_VBLANK | histb_vdp_error_irqs(vdp),
		       vdp->base + HISTB_VDP_VOINTMSK);
	spin_unlock_irqrestore(&vdp->irq_lock, flags);

	enable_irq(vdp->irq);

	/* Publish vblank availability only after the hardware IRQ is armed. */
	drm_crtc_vblank_on(&pipe->crtc);
	if (tv)
		gk6323_vbi_enable(vdp);
	WRITE_ONCE(vdp->scanout_fault, false);
	return;

disable:
	gk6323_cvbs_off(vdp);
	histb_vdp_resources_disable(vdp);
fault:
	WRITE_ONCE(vdp->scanout_fault, true);
}

void histb_vdp_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct histb_vdp *vdp = to_histb_vdp(pipe->crtc.dev);
	struct drm_crtc *crtc = &pipe->crtc;
	unsigned long flags;
	unsigned int i;
	u8 video_planes = histb_gk6323_video_active(vdp) |
			  vdp->gk_video_pending | vdp->gk_video_staged;

	if (!vdp->powered)
		return;
	histb_vdp_abort_wbc(vdp);
	if (video_planes) {
		for (i = 0; i < ARRAY_SIZE(vdp->gk_video); i++) {
			if (video_planes & BIT(i))
				writel(0, vdp->base + GK6323_V0_CTRL +
				       i * GK6323_VIDEO_LAYER_STRIDE);
		}
		histb_gk6323_stage_mixer(vdp, 0);
		writel(0, vdp->base + MV310_CBM_MIX1);
		histb_mv310_latch_video(vdp, video_planes);
		histb_vdp_dhd0_update(vdp);
		/* On a fault keep both buffers pinned until reset and clock gating. */
		if (!READ_ONCE(vdp->scanout_fault)) {
			if (histb_vdp_wait_latch(vdp, 2))
				histb_gk6323_video_release(vdp);
			else
				WRITE_ONCE(vdp->scanout_fault, true);
		}
	}
	/* Stop the core from queueing vblank work before the pipe goes away. */
	if (vdp->cvbs && vdp->cvbs->enabled)
		gk6323_vbi_disable(vdp);
	drm_crtc_vblank_off(crtc);

	if (!vdp->soc->mv310) {
		for (i = 0; i < HISTB_VDP_VIDEO_COUNT; i++) {
			histb_vdp_video_disable(vdp, i);
			writel(1, vdp->base + HISTB_VDP_V0_UPD + i * HISTB_VDP_VIDEO_OFFSET);
		}
		for (i = 0; i < HISTB_VDP_GFX_COUNT; i++)
			histb_vdp_gfx_disable(vdp, i);
		writel(1, vdp->base + HISTB_VDP_VP0_UPD);
		writel(0, vdp->base + HISTB_VDP_CBM_MIX1);
	}
	if (vdp->soc->g1_layer_offset)
		histb_vdp_gfx_disable(vdp, 1);
	spin_lock_irqsave(&vdp->irq_lock, flags);
	writel(0, vdp->base + HISTB_VDP_VOINTMSK);
	writel(~0U, vdp->base + HISTB_VDP_VOMSKINTSTA);
	writel(readl(vdp->base + vdp->soc->g0_ctrl) &
	       ~HISTB_VDP_G0_ENABLE, vdp->base + vdp->soc->g0_ctrl);
	if (vdp->soc->mv310) {
		if (!vdp->soc->g1_layer_offset) {
			histb_mv310_video_disable(vdp);
			histb_mv310_latch_video(vdp, BIT(0));
		}
		writel(readl(vdp->base + MV310_GP0_CTRL) & ~MV310_GP0_ENABLE,
		       vdp->base + MV310_GP0_CTRL);
	}
	/* G0 is latched through GP0 on the production graphics path. */
	histb_vdp_latch_gfx(vdp);
	writel((readl(vdp->base + vdp->soc->dhd0_ctrl) &
		~(HISTB_VDP_DHD0_ENABLE | HISTB_VDP_DHD0_CBAR_MASK)) |
	       HISTB_VDP_DHD0_REGUP, vdp->base + vdp->soc->dhd0_ctrl);
	readl(vdp->base + vdp->soc->dhd0_ctrl);
	spin_unlock_irqrestore(&vdp->irq_lock, flags);

	/*
	 * CV200 BSP requires two old-mode periods for DHD disable to settle.
	 * Do not return to bridge post_disable (which gates the pixel clock)
	 * while REGUP can still be pending. Allow the bridge's 1% clock-rate
	 * tolerance, including fractional-refresh modes and slower PLL plans.
	 */
	usleep_range(vdp->close_delay_us, vdp->close_delay_us + 1000);

	disable_irq(vdp->irq);

	spin_lock_irqsave(&vdp->irq_lock, flags);
	vdp->powered = false;
	spin_unlock_irqrestore(&vdp->irq_lock, flags);
	vdp->gk_vhdr_mask = 0;
	gk6323_cvbs_off(vdp);
}

void histb_vdp_crtc_atomic_disable(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct histb_vdp *vdp = to_histb_vdp(crtc->dev);

	/* Runs after bridge post_disable has gated the shared HDMI pixel clock. */
	histb_vdp_pipe_disable(&vdp->pipe);
	histb_vdp_resources_disable(vdp);
}

static void histb_vdp_encoder_atomic_disable(struct drm_encoder *encoder,
					     struct drm_atomic_state *state)
{
	struct drm_simple_display_pipe *pipe =
		container_of(encoder, struct drm_simple_display_pipe, encoder);

	/* Bridge post_disable gates the pixel clock before the CRTC callback. */
	histb_vdp_pipe_disable(pipe);
}

const struct drm_encoder_helper_funcs histb_vdp_encoder_helper_funcs = {
	.atomic_disable = histb_vdp_encoder_atomic_disable,
};

enum drm_mode_status
histb_vdp_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
			  const struct drm_display_mode *mode)
{
	struct histb_vdp *vdp = to_histb_vdp(pipe->crtc.dev);
	u32 hfront, hsync, hback;
	u32 vfront, vsync, vback;

	if (mode->flags & DRM_MODE_FLAG_INTERLACE) {
		if (vdp->cvbs && mode->clock == 13500 && mode->hdisplay == 720 &&
		    ((mode->vdisplay == 576 && mode->htotal == 864 && mode->vtotal == 625) ||
		     (mode->vdisplay == 480 && mode->htotal == 858 && mode->vtotal == 525)))
			return MODE_OK;
		return MODE_NO_INTERLACE;
	}
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		return MODE_NO_DBLESCAN;
	if (mode->clock <= 0)
		return MODE_CLOCK_LOW;
	if (vdp->soc->mv310) {
		if (mode->clock > 594000)
			return MODE_CLOCK_HIGH;
		if ((mode->flags & ~(DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_NHSYNC |
				     DRM_MODE_FLAG_PVSYNC | DRM_MODE_FLAG_NVSYNC)) ||
		    mode->vscan > 1 || drm_mode_vrefresh(mode) > 60)
			return MODE_BAD;
	}

	if (mode->hdisplay < HISTB_VDP_MIN_WIDTH ||
	    mode->hdisplay > vdp->soc->max_width)
		return MODE_BAD_HVALUE;
	if (mode->vdisplay < HISTB_VDP_MIN_HEIGHT ||
	    mode->vdisplay > vdp->soc->max_height)
		return MODE_BAD_VVALUE;

	if (mode->hsync_start <= mode->hdisplay ||
	    mode->hsync_end <= mode->hsync_start ||
	    mode->htotal <= mode->hsync_end)
		return MODE_H_ILLEGAL;
	if (mode->vsync_start <= mode->vdisplay ||
	    mode->vsync_end <= mode->vsync_start ||
	    mode->vtotal <= mode->vsync_end)
		return MODE_V_ILLEGAL;

	hfront = mode->hsync_start - mode->hdisplay;
	hsync = mode->hsync_end - mode->hsync_start;
	hback = mode->htotal - mode->hsync_end;
	vfront = mode->vsync_start - mode->vdisplay;
	vsync = mode->vsync_end - mode->vsync_start;
	vback = mode->vtotal - mode->vsync_end;

	if (hfront > 0x10000 || hback + hsync > 0x10000)
		return MODE_BAD_HVALUE;
	if (hsync > 0x10000)
		return MODE_HSYNC_WIDE;
	if (vfront > (vdp->soc->mv310 ? 0x10000 : 0x400) ||
	    vback + vsync > (vdp->soc->mv310 ? 0x10000 : 0x400))
		return MODE_BAD_VVALUE;
	if (vsync > 0x100)
		return MODE_VSYNC_WIDE;

	return MODE_OK;
}
