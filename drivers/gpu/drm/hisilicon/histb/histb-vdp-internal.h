/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon HiSTB VDP internal registers, types, and cross-unit interfaces.
 */
#ifndef _HISTB_VDP_INTERNAL_H
#define _HISTB_VDP_INTERNAL_H

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/hdmi.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_plane.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_writeback.h>
#include <drm/histb_drm.h>

#include "histb-vdp-hdr.h"
#include "histb-vdp-pq-wbc.h"

#define HISTB_VDP_VOINTSTA		0x0004
#define HISTB_VDP_VOMSKINTSTA		0x0008
#define HISTB_VDP_VOINTMSK		0x000c
#define HISTB_VDP_VO_MUX		0x0100
#define HISTB_VDP_VOCTRL		0x0000
#define HISTB_VDP_VOMIDORDER		0x0028
#define HISTB_VDP_VOLOWPOWER_CTRL	0x002c
#define HISTB_VDP_VOAXICTRL		0x0030
#define HISTB_VDP_VOAXICTRL1		0x0034
#define HISTB_VDP_VOMASTERSEL		0x0038
#define HISTB_VDP_VERSION1		0x0020
#define HISTB_VDP_VERSION2		0x0024

#define HISTB_VDP_VDM_CTRL		0x3400
#define HISTB_VDP_VDM_YUV2RGB_CTRL	0x3500
#define HISTB_VDP_VDM_YUV2RGB_COEF00	0x3504
#define HISTB_VDP_VDM_YUV2RGB_COEF01	0x3508
#define HISTB_VDP_VDM_YUV2RGB_COEF02	0x350c
#define HISTB_VDP_VDM_YUV2RGB_COEF03	0x3510
#define HISTB_VDP_VDM_YUV2RGB_COEF04	0x3514
#define HISTB_VDP_VDM_YUV2RGB_COEF05	0x3518
#define HISTB_VDP_VDM_YUV2RGB_COEF06	0x351c
#define HISTB_VDP_VDM_YUV2RGB_COEF07	0x3520
#define HISTB_VDP_VDM_YUV2RGB_COEF08	0x3524
#define HISTB_VDP_VDM_YUV2RGB_SCALE2P	0x354c
#define HISTB_VDP_VDM_YUV2RGB_IN_DC00	0x3550
#define HISTB_VDP_VDM_YUV2RGB_IN_DC01	0x3554
#define HISTB_VDP_VDM_YUV2RGB_IN_DC02	0x3558
#define HISTB_VDP_VDM_YUV2RGB_OUT_DC00	0x355c
#define HISTB_VDP_VDM_YUV2RGB_OUT_DC01	0x3560
#define HISTB_VDP_VDM_YUV2RGB_OUT_DC02	0x3564

#define HISTB_VDP_GDM_CTRL		0x3700
#define HISTB_VDP_GDM_RGB2LMS_CTRL	0x3800
#define HISTB_VDP_CVM_CTRL		0x3900
#define HISTB_VDP_CVM1_RGB2YUV_CTRL	0x3d00
#define HISTB_VDP_CVM2_RGB2YUV_CTRL	0x3e00
#define HISTB_VDP_CVM2_RGB2YUV_COEF0	0x3e04
#define HISTB_VDP_CVM2_RGB2YUV_SCALE2P	0x3e28
#define HISTB_VDP_CVM2_RGB2YUV_MIN	0x3e2c
#define HISTB_VDP_CVM2_RGB2YUV_MAX	0x3e30
#define HISTB_VDP_CVM2_RGB2YUV_OUT_DC0	0x3e34
#define HISTB_VDP_CVM2_RGB2YUV_OUT_DC1	0x3e38
#define HISTB_VDP_CVM2_RGB2YUV_OUT_DC2	0x3e3c
#define HISTB_VDP_HDR_CTRL		0x3f80
#define HISTB_VDP_HDR_UPD		0x3f84

#define HISTB_VDP_G0_CTRL		0x7000
#define HISTB_VDP_G0_UPD		0x7004
#define HISTB_VDP_G0_ADDR		0x7010
#define HISTB_VDP_G0_NADDR		0x7018
#define HISTB_VDP_G0_STRIDE		0x701c
#define HISTB_VDP_G0_IRESO		0x7020
#define HISTB_VDP_G0_SFPOS		0x7024
#define HISTB_VDP_G0_SMMU_BYPASS0	0x7028
#define HISTB_VDP_G0_CBMPARA		0x7030
#define HISTB_VDP_G0_DCMP_ADDR		0x7050
#define HISTB_VDP_G0_DCMP_NADDR		0x7054
#define HISTB_VDP_G0_DCMP_OFFSET	0x7058
#define HISTB_VDP_G0_DFPOS		0x7080
#define HISTB_VDP_G0_DLPOS		0x7084
#define HISTB_VDP_G0_VFPOS		0x7088
#define HISTB_VDP_G0_VLPOS		0x708c
#define HISTB_VDP_G0_ALPHA		0x7094
#define HISTB_VDP_G0_CSC_IDC		0x70c0

#define HISTB_VDP_GP0_CTRL		0x8000
#define HISTB_VDP_GP0_UPD		0x8004
#define HISTB_VDP_GP0_ORESO		0x8008
#define HISTB_VDP_GP0_IRESO		0x800c
#define HISTB_VDP_GP0_HCOEFAD		0x8010
#define HISTB_VDP_GP0_VCOEFAD		0x8014
#define HISTB_VDP_GP0_PARAUP		0x8018
#define HISTB_VDP_GP0_GALPHA		0x8020
#define HISTB_VDP_GP0_DFPOS		0x8100
#define HISTB_VDP_GP0_DLPOS		0x8104
#define HISTB_VDP_GP0_VFPOS		0x8108
#define HISTB_VDP_GP0_VLPOS		0x810c
#define HISTB_VDP_GP0_CSC_IDC		0x8120
#define HISTB_VDP_GP0_ZME_HSP		0x8140
#define HISTB_VDP_GP0_ZME_HLOFFSET	0x8144
#define HISTB_VDP_GP0_ZME_HCOFFSET	0x8148
#define HISTB_VDP_GP0_ZME_VSP		0x814c
#define HISTB_VDP_GP0_ZME_VSR		0x8150
#define HISTB_VDP_GP0_ZME_VOFFSET		0x8154
#define HISTB_VDP_GP0_ZME_LTICTRL		0x8160
#define HISTB_VDP_GP0_ZME_CTICTRL		0x8180

#define HISTB_VDP_MIXG0_BKALPHA		0xb204
#define HISTB_VDP_MIXG0_MIX		0xb208
#define HISTB_VDP_MIXV0_MIX		0xb008
#define HISTB_VDP_CBM_BKG1		0xb400
#define HISTB_VDP_CBM_MIX1		0xb408

#define HISTB_VDP_V0_CTRL		0x0800
#define HISTB_VDP_V0_UPD		0x0804
#define HISTB_VDP_V0_PRERD		0x0820
#define HISTB_VDP_V0_IRESO		0x0828
#define HISTB_VDP_V0_ORESO		0x082c
#define HISTB_VDP_V0_CBMPARA		0x0838
#define HISTB_VDP_V0_CPOS		0x0844
#define HISTB_VDP_V0_DFPOS		0x0860
#define HISTB_VDP_V0_DLPOS		0x0864
#define HISTB_VDP_V0_VFPOS		0x0868
#define HISTB_VDP_V0_VLPOS		0x086c
#define HISTB_VDP_V0_BK			0x0870
#define HISTB_VDP_V0_ALPHA		0x0874
#define HISTB_VDP_V0_MUTE_BK		0x0878
#define HISTB_VDP_V0_CSC_IDC		0x0880
#define HISTB_VDP_V0_NADDR		0x0e00
#define HISTB_VDP_V0_NCADDR		0x0e04
#define HISTB_VDP_V0_TILE_STRIDE	0x0e08
#define HISTB_VDP_V0_LADDROFFSET	0x0e40
#define HISTB_VDP_V0_CADDROFFSET	0x0e44
#define HISTB_VDP_V0_TILE_LOFFSET	0x0e48
#define HISTB_VDP_V0_TILE_COFFSET	0x0e4c
#define HISTB_VDP_V0_MULTI_MODE		0x0e30
#define HISTB_VDP_V0_16REGIONENL	0x0f00
#define HISTB_VDP_V0_SMMU_BYPASS0	0x09a0
#define HISTB_VDP_V0_SMMU_BYPASS1	0x09a4
#define HISTB_VDP_V0_SMMU_BYPASS2	0x09a8
#define HISTB_VDP_V0_SMMU_BYPASS3	0x09ac
#define HISTB_VDP_V0_P0RESO		0x0a00
#define HISTB_VDP_V0_P0LADDR		0x0a04
#define HISTB_VDP_V0_P0CADDR		0x0a08
#define HISTB_VDP_V0_P0STRIDE		0x0a0c
#define HISTB_VDP_V0_P0VFPOS		0x0a10
#define HISTB_VDP_V0_P0VLPOS		0x0a14
#define HISTB_VDP_V0_P0CTRL		0x0a18
#define HISTB_VDP_V0_PARAUP		0x0840
#define HISTB_VDP_V0_HLCOEFAD		0x0850
#define HISTB_VDP_V0_HCCOEFAD		0x0854
#define HISTB_VDP_V0_VLCOEFAD		0x0858
#define HISTB_VDP_V0_VCCOEFAD		0x085c
#define HISTB_VDP_V0_HSP		0x08c0
#define HISTB_VDP_V0_HLOFFSET		0x08c4
#define HISTB_VDP_V0_HCOFFSET		0x08c8
#define HISTB_VDP_V0_VSP		0x08d8
#define HISTB_VDP_V0_VSR		0x08dc
#define HISTB_VDP_V0_VOFFSET		0x08e0
#define HISTB_VDP_V0_VBOFFSET		0x08e4

#define HISTB_VDP_VDM_RGB2LMS_CTRL	0x3600
#define HISTB_VDP_VDM_RGB2LMS_COEF	0x3604
#define HISTB_VDP_VDM_RGB2LMS_SCALE2P	0x3628
#define HISTB_VDP_VDM_RGB2LMS_MIN		0x362c
#define HISTB_VDP_VDM_RGB2LMS_MAX		0x3630
#define HISTB_VDP_CVM_CTRL		0x3900
#define HISTB_VDP_CVM1_LMS2IPT_CTRL	0x3a00
#define HISTB_VDP_CVM1_LMS2IPT_COEF	0x3a04
#define HISTB_VDP_CVM1_LMS2IPT_SCALE2P	0x3a28
#define HISTB_VDP_CVM1_LMS2IPT_MIN	0x3a2c
#define HISTB_VDP_CVM1_LMS2IPT_MAX	0x3a30
#define HISTB_VDP_CVM1_LMS2IPT_OUT_DC	0x3a34

#define HISTB_VDP_VP0_CTRL		0x6000
#define HISTB_VDP_VP0_UPD		0x6004
#define HISTB_VDP_VP0_IRESO		0x6008
#define HISTB_VDP_VP0_GALPHA		0x6020
#define HISTB_VDP_VP0_DFPOS		0x6040
#define HISTB_VDP_VP0_DLPOS		0x6044
#define HISTB_VDP_VP0_VFPOS		0x6048
#define HISTB_VDP_VP0_VLPOS		0x604c
#define HISTB_VDP_VP0_ALPHA		0x6054

#define HISTB_VDP_DHD0_CTRL		0xc000
#define HISTB_VDP_DHD0_VSYNC		0xc004
#define HISTB_VDP_DHD0_HSYNC1		0xc008
#define HISTB_VDP_DHD0_HSYNC2		0xc00c
#define HISTB_VDP_DHD0_VPLUS		0xc010
#define HISTB_VDP_DHD0_PWR		0xc014
#define HISTB_VDP_DHD0_VTTHD		0xc01c
#define HISTB_VDP_DHD0_SYNC_INV		0xc020
#define HISTB_VDP_DHD0_DATA_SEL		0xc02c
#define HISTB_VDP_DHD0_CSC_IDC		0xc040
#define HISTB_VDP_DHD0_HDMI_CLIP_L	0xc090
#define HISTB_VDP_DHD0_HDMI_CLIP_H	0xc094

#define HISTB_VDP_DHD0_VBLANK		BIT(0)
#define HISTB_VDP_DHD0_UNDERFLOW	BIT(3)
#define HISTB_VDP_MASTER_ERRORS		GENMASK(31, 30)
/* GK6323 VOINTSTA BIT(29) is WBC_DHD0 low-delay part-finish; DHD0 underflow is BIT(3). */

#define HISTB_VDP_G0_IFMT		GENMASK(7, 0)
#define HISTB_VDP_G0_BITEXT		GENMASK(9, 8)
#define HISTB_VDP_G0_REQ_CTRL		GENMASK(15, 14)
#define HISTB_VDP_G0_FETCH_POLICY	GENMASK(18, 14)
#define HISTB_VDP_G0_READ_PROGRESSIVE	BIT(26)
#define HISTB_VDP_G0_UPDATE_PROGRESSIVE	BIT(27)
#define HISTB_VDP_G0_NONSECURE		BIT(30)
#define HISTB_VDP_G0_ENABLE		BIT(31)
#define HISTB_VDP_G0_PIXEL_ALPHA	BIT(12)
#define HISTB_VDP_G0_STRIDE_MASK	GENMASK(15, 0)
#define HISTB_VDP_G0_STRIDE_UNIT	16

#define HISTB_VDP_GP0_READ_PROGRESSIVE	BIT(31)
#define HISTB_VDP_GP0_CSC_ENABLE	BIT(22)
#define HISTB_VDP_GP0_MUX1_SEL		GENMASK(1, 0)
#define HISTB_VDP_GP0_MUX2_SEL		GENMASK(5, 4)
#define HISTB_VDP_GP0_AOUT_SEL		GENMASK(9, 8)
#define HISTB_VDP_GP0_BOUT_SEL		GENMASK(13, 12)
/* CV200 Linux HIFB/PQ channel A: ZME -> CSC, mux1=3, mux2=0, A=2, B=1. */
#define HISTB_VDP_GP0_ROUTE_ZME_CSC	(FIELD_PREP(HISTB_VDP_GP0_MUX1_SEL, 3) | \
					 FIELD_PREP(HISTB_VDP_GP0_MUX2_SEL, 0) | \
					 FIELD_PREP(HISTB_VDP_GP0_AOUT_SEL, 2) | \
					 FIELD_PREP(HISTB_VDP_GP0_BOUT_SEL, 1))
#define HISTB_VDP_GP0_ZME_H_ENABLE	BIT(31)
#define HISTB_VDP_GP0_ZME_V_ENABLE	BIT(31)
#define HISTB_VDP_GP0_ZME_H_RATIO	GENMASK(23, 0)
#define HISTB_VDP_GP0_ZME_VH		BIT(24)
#define HISTB_VDP_GP0_ZME_H_FIR		(BIT(25) | BIT(26))
#define HISTB_VDP_GP0_ZME_V_FIR		(BIT(23) | BIT(24))
#define HISTB_VDP_GP0_ZME_MID		GENMASK(30, 28)
#define HISTB_VDP_GP0_ZME_V_RATIO	GENMASK(15, 0)

#define HISTB_VDP_V0_IFMT		GENMASK(3, 0)
#define HISTB_VDP_V0_REQ_CTRL		GENMASK(7, 5)
#define HISTB_VDP_V0_NONSECURE		BIT(10)
#define HISTB_VDP_V0_UV_ORDER		BIT(11)
#define HISTB_VDP_V0_CHM_RMODE		GENMASK(13, 12)
#define HISTB_VDP_V0_LM_RMODE		GENMASK(15, 14)
#define HISTB_VDP_V0_IFIR_MODE		GENMASK(19, 18)
#define HISTB_VDP_V0_FLIP		BIT(26)
#define HISTB_VDP_V0_MUTE		BIT(27)
#define HISTB_VDP_V0_DATA_WIDTH		GENMASK(29, 28)
#define HISTB_VDP_V0_SURFACE_C_EN	BIT(30)
#define HISTB_VDP_V0_SURFACE_EN		BIT(31)
#define HISTB_VDP_V0_IFMT_SP_420	3
#define HISTB_VDP_V0_IFMT_SP_TILE_64	7
#define HISTB_VDP_V0_RMODE_PROGRESSIVE	1
#define HISTB_VDP_V0_STRIDE_UNIT	16

#define HISTB_VDP_GDM_ENABLES		GENMASK(3, 0)
#define HISTB_VDP_GDM_RGB2LMS_ENABLE	BIT(0)
#define HISTB_VDP_CVM_ENABLE		BIT(0)
#define HISTB_VDP_CVM_SELECT		BIT(1)
#define HISTB_VDP_CVM_PIPE_ENABLES	GENMASK(5, 0)
#define HISTB_VDP_CVM2_RGB2YUV_ENABLE	BIT(0)
#define HISTB_VDP_CVM2_CSC_PRECISION	15
#define HISTB_VDP_CVM2_CSC_SCALE_ENABLE	BIT(5)
#define HISTB_VDP_CVM2_CSC_UNITY		BIT(14)
#define HISTB_VDP_HDR_ENABLES		GENMASK(31, 30)
#define HISTB_VDP_HDR_REGUP		BIT(0)

#define HISTB_VDP_DHD0_REGUP		BIT(0)
#define HISTB_VDP_DHD0_PROGRESSIVE	BIT(4)
#define HISTB_VDP_DHD0_HDMI_MODE	BIT(14)
#define HISTB_VDP_DHD0_TWOCHN_DEBUG	BIT(15)
#define HISTB_VDP_DHD0_CSC_ENABLE	BIT(22)
#define HISTB_VDP_DHD0_P2I_ENABLE	BIT(28)
#define HISTB_VDP_DHD0_CBAR_SELECT	BIT(29)
#define HISTB_VDP_DHD0_CBAR_ENABLE	BIT(30)
#define HISTB_VDP_DHD0_CBAR_MASK	(HISTB_VDP_DHD0_CBAR_SELECT | \
					 HISTB_VDP_DHD0_CBAR_ENABLE)
#define HISTB_VDP_DHD0_ENABLE		BIT(31)

#define HISTB_VDP_DATE_HSYNC_INV	BIT(13)

#define HISTB_VDP_DHD0_CLIP_FULL	GENMASK(29, 0)

#define HISTB_VDP_VO_MUX_HDMI_SEL	BIT(3)

/* CV200 global pixel-interleaver controls. */
#define HISTB_VDP_VOCTRL_TWOCHN_EN	BIT(24)
#define HISTB_VDP_VOCTRL_TWOCHN_MODE	BIT(25)
#define HISTB_VDP_VOCTRL_CLK_GATE_EN	BIT(31)
#define HISTB_VDP_VOLOWPOWER_DEFAULT	0x00005b2b

#define HISTB_VDP_G0_SMMU_BYPASS_2D	BIT(0)
#define HISTB_VDP_G0_SMMU_BYPASS_3D_READ BIT(1)
#define HISTB_VDP_G0_CSC_ENABLE		BIT(22)
#define HISTB_VDP_G0_OFL_MASTER		BIT(29)
#define HISTB_VDP_VOMASTERSEL_G0		BIT(14)
#define HISTB_VDP_VOMIDORDER_MID_ENABLE	BIT(3)

/* Values used by the CV200 BSP VDP_DRIVER_Initial() AXI setup. */
#define HISTB_VDP_VOAXICTRL_FIELDS	GENMASK(11, 0)
#define HISTB_VDP_VOAXICTRL_MULTI0	BIT(15)
#define HISTB_VDP_VOAXICTRL_FIELDS1	GENMASK(27, 16)
#define HISTB_VDP_VOAXICTRL_MULTI1	BIT(31)
#define HISTB_VDP_VOAXICTRL_MASK	(HISTB_VDP_VOAXICTRL_FIELDS | \
					 HISTB_VDP_VOAXICTRL_MULTI0 | \
					 HISTB_VDP_VOAXICTRL_FIELDS1 | \
					 HISTB_VDP_VOAXICTRL_MULTI1)
#define HISTB_VDP_VOAXICTRL_VALUE	0x07ff87ff
#define HISTB_VDP_VOAXICTRL1_FIELDS	(GENMASK(11, 0) | GENMASK(27, 16))
#define HISTB_VDP_VOAXICTRL1_VALUE	0x07ff07ff

#define HISTB_VDP_SIZE(w, h)		(((w) - 1) | (((h) - 1) << 12))
#define HISTB_VDP_POS(x, y)		((x) | ((y) << 12))

#define HISTB_VDP_MIN_WIDTH		320
#define HISTB_VDP_MIN_HEIGHT		240
#define HISTB_VDP_MAX_WIDTH		4096
#define HISTB_VDP_MAX_HEIGHT		2160

/* MV310 splits graphics fetching from G0 and moves GP0 and DHD0. */
#define MV310_G0_CTRL			0x5000
#define MV310_G0_UPD			0x5004
#define MV310_G0_DFPOS			0x5080
#define MV310_G0_DLPOS			0x5084
#define MV310_G0_VFPOS			0x5088
#define MV310_G0_VLPOS			0x508c
#define MV310_G0_ALPHA			0x5094
#define MV310_GP0_CTRL			0x6800
#define MV310_GP0_UPD			0x6804
#define MV310_GP0_IRESO			0x6810
#define MV310_GP0_DFPOS			0x6880
#define MV310_GP0_DLPOS			0x6884
#define MV310_GP0_VFPOS			0x6888
#define MV310_GP0_VLPOS			0x688c
#define MV310_MIXG0_BKG			0x6900
#define MV310_MIXG0_BKALPHA		0x6904
#define MV310_MIXG0_MIX			0x6908
#define MV310_GP0_ZME_HINFO		0x6a00
#define MV310_GP0_ZME_HSP		0x6a04
#define GK6323_GP0_ZME_HLOFFSET		0x6a08
#define GK6323_GP0_ZME_HCOFFSET		0x6a0c
#define MV310_GP0_ZME_VINFO		0x6a10
#define MV310_GP0_ZME_VSP		0x6a14
#define GK6323_GP0_ZME_VSR		0x6a18
#define GK6323_GP0_ZME_VOFFSET		0x6a1c
#define GK6323_GP0_ZME_COEFAD		0x0e84
#define GK6323_GP0_ZME_PARAUP		BIT(16)
#define GK6323_GP0_ZME_TAB_V		BIT(26)
#define GK6323_GP0_DEPREMULT		BIT(27)
#define GK6323_GFX_PREMULTI		BIT(10)
#define MV310_MST_OUTSTANDING		0x8000
#define MV310_MST_CTRL			0x8004
#define MV310_MST_RCHN_PRIO0		0x8010
#define GK6323_MST_BUS_ERR_CLR		0x8040
#define GK6323_MST_BUS_ERR_STA		0x8044
#define GK6323_SMMU_SCR			0xe000
#define GK6323_SMMU_INTMASK_NS		0xe020
#define GK6323_SMMU_INTCLR_NS		0xe02c
#define GK6323_SMMU_FAULTS		GENMASK(3, 0)
#define GK6323_PHYS_DMA_LIMIT		0x80000000ULL
#define MV310_GFX_DTV_MODE		0x8980
#define MV310_GFX_READ_CTRL		0x8a00
#define  GK6323_GFX_FLIP		BIT(8)
#define MV310_GFX_MAC_CTRL		0x8a04
#define MV310_GFX_OUT_CTRL		0x8a08
#define MV310_GFX_SMMU_BYPASS		0x8a20
#define GK6323_ALPHA1555_DEFAULT	0xff00
#define MV310_GFX_1555_ALPHA		0x8a28
#define MV310_GFX_SRC_INFO		0x8a40
#define MV310_GFX_SRC_RESO		0x8a44
#define MV310_GFX_SRC_CROP		0x8a48
#define MV310_GFX_IRESO			0x8a4c
#define MV310_GFX_ADDR_H			0x8a50
#define MV310_GFX_ADDR_L			0x8a54
#define MV310_GFX_NADDR_H		0x8a58
#define MV310_GFX_NADDR_L		0x8a5c
#define MV310_GFX_STRIDE			0x8a60
#define GK6323_GFX_KEY_ENABLE		BIT(5)
#define GK6323_GFX_KEY_OUTSIDE		BIT(4)
#define GK6323_GFX_KEY_MAX		0x8aa0
#define GK6323_GFX_KEY_MIN		0x8aa4
#define GK6323_GFX_KEY_MASK		0x8aa8
#define GK6323_GFX_CLUT_ADDR(id)	(0x0e8c + 8 * (id))
#define GK6323_GFX_CLUT_UPDATE(id)	BIT(17 + (id))
#define GK6323_GFX_CLUT_SIZE		(DRM_HISTB_CLUT_ENTRIES * sizeof(u32))
#define GK6323_GFX_HEAD_STRIDE		0x8a88
#define GK6323_GFX_ACTIVE_AR_PAYLOAD	0x8b38
#define GK6323_GFX_DCMP_STATUS		0x8b80
#define GK6323_GFX_DCMP_ERROR		(BIT(2) | BIT(5))
#define GK6323_MIXG0_G0_G1		0x21

/* GK6323 factory V0/VP0 control, FDR and the SDR CSC. */
#define GK6323_V0_CTRL			0x2000
#define GK6323_V0_UPD			0x2004
#define GK6323_V0_DFPOS			0x2080
#define GK6323_V0_DLPOS			0x2084
#define GK6323_V0_VFPOS			0x2088
#define GK6323_V0_VLPOS			0x208c
#define GK6323_V0_BK			0x2090
#define GK6323_V0_BK_ALPHA		0x2094
#define GK6323_V0_MUTE			0x2098
#define GK6323_V0_HPZME			0x2100
#define GK6323_V0_HPZME_COEF		0x2104
#define GK6323_V0_ZME_HSP		0x22c0
#define GK6323_V0_ZME_HLOFFSET		0x22c4
#define GK6323_V0_ZME_HCOFFSET		0x22c8
#define GK6323_V0_ZME_VSP		0x22d8
#define GK6323_V0_ZME_VSR		0x22dc
#define GK6323_V0_ZME_VOFFSET		0x22e0
#define GK6323_V0_ZME_VBOFFSET		0x22e4
#define GK6323_V0_ZME_ORESO		0x22e8
#define GK6323_V0_ZME_HL_SHOOT		0x22f8
#define GK6323_V0_ZME_VL_SHOOT		0x2300
#define GK6323_V0_ZME2_HSP		0x24c0
#define GK6323_V0_ZME2_HLOFFSET		0x24c4
#define GK6323_V0_ZME2_HCOFFSET		0x24c8
#define GK6323_V0_ZME2_VSP		0x24d8
#define GK6323_V0_ZME2_VSR		0x24dc
#define GK6323_V0_ZME2_VOFFSET		0x24e0
#define GK6323_V0_ZME2_VBOFFSET		0x24e4
#define GK6323_V0_ZME2_ORESO		0x24e8
#define GK6323_V0_ZME2_HL_SHOOT		0x24f8
#define GK6323_V0_ZME2_VL_SHOOT		0x2500
#define  GK6323_ZME_SHOOT_LUMA_TUNING	0xe020
#define  GK6323_ZME_SHOOT_CHROMA	BIT(16)
#define  GK6323_ZME_SHOOT_EN		BIT(17)
#define GK6323_V0_IFIR_CTRL		0x2600
#define GK6323_V0_IFIR_COEF		0x2604
#define GK6323_V1_IFIR_CTRL		0x3300
#define GK6323_V1_IFIR_COEF		0x3304
#define GK6323_V0_LINK_CTRL		0x0c00
#define GK6323_V0_HLCOEFAD		0x0e04
#define GK6323_V0_VLCOEFAD		0x0e0c
#define GK6323_V0_HCCOEFAD		0x0e14
#define GK6323_V0_VCCOEFAD		0x0e1c
#define GK6323_V0_ZME2_HLCOEFAD		0x0e2c
#define GK6323_V0_ZME2_VLCOEFAD		0x0e34
#define GK6323_V0_ZME2_HCCOEFAD		0x0e3c
#define GK6323_V0_ZME2_VCCOEFAD		0x0e44
#define GK6323_VID_PARAUP		0x0f00
#define GK6323_VP0_CTRL			0x4000
#define GK6323_VP0_UPD			0x4004
#define GK6323_VP0_IRESO		0x4010
#define GK6323_VP0_DFPOS			0x4080
#define GK6323_VP0_DLPOS			0x4084
#define GK6323_VP0_VFPOS			0x4088
#define GK6323_VP0_VLPOS			0x408c
#define GK6323_VP0_BK			0x4090
#define GK6323_VP0_BK_ALPHA		0x4094
#define GK6323_VP0_MUTE			0x4098
#define GK6323_MIXV0_BK			0x4100
#define GK6323_MIXV0_MIX		0x4108
#define GK6323_FDR_V0_READ		0x8200
#define GK6323_FDR_LUMA_DRAW		GENMASK(29, 27)
#define GK6323_FDR_CHROMA_DRAW		GENMASK(26, 24)
#define GK6323_FDR_V0_MAC		0x8204
#define GK6323_FDR_V0_CHROMA		0x8210
#define GK6323_FDR_V0_BYPASS		0x8220
#define GK6323_FDR_V0_SRC_INFO		0x8240
#define GK6323_FDR_V0_SRC_RESO		0x8244
#define GK6323_FDR_V0_SRC_CROP		0x8248
#define GK6323_FDR_V0_IRESO		0x824c
#define GK6323_FDR_V0_Y_ADDR_H		0x8250
#define GK6323_FDR_V0_Y_ADDR_L		0x8254
#define GK6323_FDR_V0_C_ADDR_H		0x8258
#define GK6323_FDR_V0_C_ADDR_L		0x825c
#define GK6323_FDR_V0_Y_LOW_H		0x8280
#define GK6323_FDR_V0_Y_LOW_L		0x8284
#define GK6323_FDR_V0_C_LOW_H		0x8288
#define GK6323_FDR_V0_C_LOW_L		0x828c
#define GK6323_FDR_V0_STRIDE		0x8290
#define GK6323_FDR_V0_LOW_STRIDE	0x8294
#define GK6323_V0_CSC_CTRL		0xb000
#define GK6323_V0_CSC_COEF		0xb004
#define GK6323_V1_CSC_COEF		0xb028
#define GK6323_V0_CSC_SCALE		0xb04c
#define GK6323_V0_CSC_DC		0xb050
#define GK6323_V1_CSC_DC		0xb068
#define GK6323_V0_CSC_CLIP_MIN		0xb080
#define GK6323_V0_CSC_CLIP_MAX		0xb084
#define GK6323_VDAC_LINK		0x0104
#define GK6323_VDAC_CTRL		0x0120
/* Stock rotated VDAC channel map: dac0=0x0134, dac1=0x0138, dac2=0x013c, dac3=0x0130. */
#define GK6323_VDAC0			0x0134
#define GK6323_VDAC_DRIVE		0x0150
#define GK6323_SDATE_CTRL		0xce00
#define GK6323_SDATE_CHROMA		0xce04
#define GK6323_SDATE_ORDER		0xce54
#define GK6323_SDATE_DELAY		0xce58
#define GK6323_SDATE_FILTER		0xcec8
#define GK6323_GDM_CTRL			0xd500
#define GK6323_GDM_COEF			0xd504
#define GK6323_GDM_SCALE		0xd528
#define GK6323_GDM_DC			0xd52c
#define GK6323_GDM_MIN			0xd544
#define GK6323_GDM_MAX			0xd548
#define MV310_HIHDR_DITHER		0xb600

#define GK6323_V0_PLANE			2
#define GK6323_VIDEO_COUNT		2
#define GK6323_VIDEO_LAYER_STRIDE	0x1000
#define GK6323_VIDEO_FDR_STRIDE		0x200

#define MV310_CBM_BKG1			0x0200
#define MV310_CBM_MIX1			0x0208
#define MV310_VO_MUX			0xc004
#define MV310_DHD0_CTRL			0xc200
#define MV310_DHD0_CTRL1			0xc204
#define MV310_DHD0_VSYNC			0xc208
#define MV310_DHD0_VSYNC2		0xc20c
#define MV310_DHD0_HSYNC1		0xc210
#define MV310_DHD0_HSYNC2		0xc214
#define MV310_DHD0_VPLUS			0xc218
#define MV310_DHD0_VPLUS2		0xc21c
#define MV310_DHD0_PWR			0xc220
#define MV310_DHD0_VTTHD3		0xc224
#define MV310_DHD0_VTTHD			0xc228
#define MV310_DHD0_VTTHD5		0xc2e8
#define MV310_INTF_HDMI_CTRL		0xc600
#define MV310_INTF_HDMI_SYNC_INV		0xc604
#define MV310_INTF_HDMI_CLIP_L		0xc608
#define MV310_INTF_HDMI_CLIP_H		0xc60c
#define MV310_G0_UPDATE_PROGRESSIVE	BIT(29)
#define MV310_GFX_BITEXT			GENMASK(9, 8)
#define MV310_GFX_PIXEL_ALPHA		BIT(1)
#define MV310_GFX_ALPHA_FULL		BIT(0)
#define MV310_GP0_MUX1			GENMASK(20, 19)
#define MV310_GP0_MUX2			GENMASK(22, 21)
#define MV310_GP0_BOUT			GENMASK(18, 17)
#define MV310_GP0_UPDATE_PROGRESSIVE	BIT(29)
#define MV310_GP0_READ_PROGRESSIVE	BIT(30)
#define MV310_GP0_ENABLE			BIT(31)
#define MV310_INTF_HDMI_YUV		BIT(6)
#define MV310_HDMI_HSYNC_INV		BIT(1)
#define MV310_HDMI_VSYNC_INV		BIT(2)
#define MV310_POS(x, y)			((x) | ((y) << 16))
#define MV310_SIZE(w, h)			MV310_POS((w) - 1, (h) - 1)

/* CV200 HIFB maps logical HD2 to physical G3; there is no G2 gate. */
#define HISTB_VDP_GFX_COUNT	3
#define HISTB_VDP_VIDEO_COUNT	2
#define HISTB_VDP_PLANE_COUNT	5
#define HISTB_VDP_GFX_OFFSET	0x200
#define HISTB_VDP_VIDEO_OFFSET	0x800

struct histb_vdp_overlay {
	struct drm_plane plane;
	u8 id;
};

struct histb_vdp_zme {
	void *cpu;
	dma_addr_t dma;
	u32 src_width, src_height, dst_width, dst_height;
	u8 bank;
	bool is_420;
	bool hpzme;
	bool valid;
};

struct histb_vdp_mixer {
	u32 graphics, video, output;
	u32 clut_update;
	u32 gp0_input, gp0_output, gp0_hsp, gp0_vsp, gp0_vsr;
	u8 graphics_count, graphics_alpha, gp0_coef_slot;
	bool gp0_scaled, gp0_depremult, gp0_swap_rb;
	bool g0_ar_gb;
};

struct histb_vdp_crtc_state {
	struct drm_crtc_state base;
	struct histb_vdp_mixer mixer;
	struct drm_property_blob *clut;
	struct histb_vdp_pq_cfg pq;
	u32 plane_updates;
	enum histb_vdp_hdr_eotf hdr_eotf;
	enum histb_vdp_vhdr_mode gk_vhdr_mode;
	bool hdr;
	bool gk_gfx_sdr_to_hdr;
	bool g0_ar_gb_enabled;
	bool g0_ar_gb_requested;
	bool explicit_recovery;
};

struct histb_gk6323_plane_state {
	struct drm_shadow_plane_state base;
	struct drm_property_blob *key;
	u16 alpha1555;
	enum histb_vdp_hdr_eotf hdr_transfer;
};

struct histb_vdp_p010_fb {
	struct drm_framebuffer base;
	void *packed;
	dma_addr_t dma;
	size_t size;
	u32 pitch;
	u8 bank;
};

struct histb_vdp_tile_layout {
	u32 address[4];
	u32 pitch;
	u32 low_pitch;
};

struct histb_vdp_soc_data {
	u32 g0_ctrl;
	u32 g0_upd;
	u32 gp0_upd;
	u32 dhd0_ctrl;
	u32 dhd0_underflow_irq;
	u32 master_error_irqs;
	u32 max_width;
	u32 max_height;
	u32 g1_layer_offset;
	u32 g1_fdr_offset;
	u8 num_planes;
	bool mv310;
};

enum histb_vdp_gfx_format {
	GK6323_GFX_CLUT1 = 0x00,
	GK6323_GFX_CLUT2 = 0x10,
	GK6323_GFX_CLUT4 = 0x20,
	GK6323_GFX_CLUT8 = 0x30,
	GK6323_GFX_ACLUT44 = 0x38,
	GK6323_GFX_ACLUT88 = 0x46,
	HISTB_VDP_GFX_RGB565 = 0x42,
	GK6323_GFX_ARGB1555 = 0x49,
	GK6323_GFX_RGB888 = 0x50,
	GK6323_GFX_ABGR8888 = 0xef,
	HISTB_VDP_GFX_XRGB8888 = 0x60,
	HISTB_VDP_GFX_ARGB8888 = 0x68,
};

/*
 * GK6323 DISP1 maps to DHD0. The second timing generator is forced off
 * by the factory HAL, so a wired DAC is an alternative to HDMI.
 */
struct gk6323_cvbs {
	struct gk6323_vbi *vbi;
	u32 standards;
	struct drm_connector connector;
	struct drm_encoder encoder;
	struct clk_bulk_data clocks[3];
	bool enabled;
};

enum histb_vdp_wbc_state {
	HISTB_VDP_WBC_UNINIT = 0,
	HISTB_VDP_WBC_IDLE,
	HISTB_VDP_WBC_ACTIVE,
	HISTB_VDP_WBC_DRAINING,
};

enum histb_vdp_power_state {
	HISTB_VDP_OFF,
	HISTB_VDP_ON,
};

struct histb_vdp {
	struct gk6323_cvbs *cvbs;
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_crtc_helper_funcs crtc_helper_funcs;
	struct drm_crtc_funcs crtc_funcs;
	struct drm_property *g0_ar_gb_prop;
	struct drm_plane_helper_funcs primary_helper_funcs;
	struct histb_vdp_overlay overlays[HISTB_VDP_PLANE_COUNT - 1];
	struct drm_connector *connector;
	struct histb_vdp_zme zme[HISTB_VDP_VIDEO_COUNT];
	void *gp0_coefficients;
	dma_addr_t gp0_coefficients_dma;
	void *gk_hdr_coef;
	dma_addr_t gk_hdr_coef_dma;
	void *gk_sharp_coef;
	dma_addr_t gk_sharp_coef_dma;
	dma_addr_t gk_wbc_coef_dma;
	u8 gk_hdr_bank;
	u8 gk_sharp_bank;
	struct drm_property *pq_props[7];
	struct drm_writeback_connector wb_conn;
	struct completion wb_done;
	enum histb_vdp_wbc_state wb_state;
	atomic64_t wbc_frames;
	struct drm_property *gk_hdr_transfer_prop;
	struct drm_property *gk_clut_prop;
	struct drm_property *gk_key_prop;
	struct drm_property *gk_alpha1555_prop;
	void *gk_clut;
	dma_addr_t gk_clut_dma;
	u8 gk_clut_bank;
	u8 gk_vhdr_mask;
	/* Keep both surfaces of each staged plane until its latch retires. */
	struct {
		struct drm_framebuffer *active;
		struct drm_framebuffer *next;
	} gk_video[GK6323_VIDEO_COUNT];
	u8 gk_video_staged;
	u8 gk_video_pending;
	struct {
		void *cpu;
		dma_addr_t dma;
		size_t size;
		u32 ar_payload;
		u8 bank;
		bool held;
		bool fault;
	} g0_ar_gb;
	u32 display_width, display_height;
	bool video_enabled[HISTB_VDP_VIDEO_COUNT];
	void __iomem *base;
	const struct histb_vdp_soc_data *soc;
	struct clk_bulk_data clks[10];
	unsigned int num_clks;
	unsigned int num_planes;
	unsigned int close_delay_us;
	struct reset_control *reset;
	struct reset_control *div_reset;
	/* Serializes register snapshots against reset and clock removal. */
	struct mutex power_lock;
	enum histb_vdp_power_state power_state;
	atomic64_t underflows;
	atomic64_t master_errors;
	/* Protects interrupt state while the register clock is running. */
	spinlock_t irq_lock;
	struct completion latch_done;
	unsigned int latch_vblanks;
	int irq;
	bool powered;
	/* Accepted nonblocking tails can outlive drm_dev_unplug(). */
	atomic_t pending_commits;
	wait_queue_head_t commit_wq;
	bool shutting_down;
	/* Only a successful full modeset can recover a failed scanout. */
	struct delayed_work fault_work;
	bool scanout_fault;
	bool fault_retried;
	bool vblank_enabled;
};

/*
 * Both SoCs use a 32-bit, non-IOMMU AXI scanout path here. A PRIME
 * buffer exported by a renderer may be physically scattered, so retain the
 * imported attachment for the source while scanning out a private,
 * physically contiguous DMA shadow.
 */
struct histb_vdp_shadow_object {
	struct drm_gem_dma_object dma;
	struct sg_table *import_sgt;
	size_t source_size;
};

extern const struct drm_gem_object_funcs histb_vdp_shadow_object_funcs;

struct histb_gk6323_zme_plan {
	u32 vskip;
	u32 z1_in_w;
	u32 z1_out_w;
	u32 z1_out_h;
	bool hpzme;
	bool zme2_h;
	bool zme2_v;
};

static inline struct histb_vdp *to_histb_vdp(struct drm_device *drm)
{
	return container_of(drm, struct histb_vdp, drm);
}

static inline u32 histb_vdp_error_irqs(const struct histb_vdp *vdp)
{
	return vdp->soc->dhd0_underflow_irq | vdp->soc->master_error_irqs;
}

static inline enum histb_vdp_hdr_eotf
histb_vdp_parse_hdr_eotf(const struct drm_property_blob *blob)
{
	const struct hdr_output_metadata *meta;

	if (!blob || blob->length < sizeof(*meta))
		return HISTB_VDP_HDR_NONE;
	meta = blob->data;
	if (meta->metadata_type != HDMI_STATIC_METADATA_TYPE1)
		return HISTB_VDP_HDR_NONE;
	if (meta->hdmi_metadata_type1.eotf == HDMI_EOTF_SMPTE_ST2084)
		return HISTB_VDP_HDR_PQ;
	if (meta->hdmi_metadata_type1.eotf == HDMI_EOTF_BT_2100_HLG)
		return HISTB_VDP_HDR_HLG;
	return HISTB_VDP_HDR_NONE;
}

static inline struct histb_vdp_crtc_state *
to_histb_vdp_crtc_state(struct drm_crtc_state *state)
{
	return container_of(state, struct histb_vdp_crtc_state, base);
}

static inline struct histb_gk6323_plane_state *
to_histb_gk6323_state(struct drm_plane_state *state)
{
	return container_of(to_drm_shadow_plane_state(state),
			    struct histb_gk6323_plane_state, base);
}

static inline const struct histb_gk6323_plane_state *
to_histb_gk6323_state_const(const struct drm_plane_state *state)
{
	const struct drm_shadow_plane_state *shadow =
		container_of(state, const struct drm_shadow_plane_state, base);

	return container_of(shadow, const struct histb_gk6323_plane_state,
			    base);
}

static inline bool histb_gk6323_swap_rb(u32 format)
{
	/* ABGR8888 has its own fetch code. Other BGR inputs share the GP matrix. */
	return format == DRM_FORMAT_BGR565 || format == DRM_FORMAT_ABGR1555 ||
	       format == DRM_FORMAT_BGR888;
}

static inline struct drm_plane *histb_vdp_plane(struct histb_vdp *vdp, unsigned int id)
{
	return id ? &vdp->overlays[id - 1].plane : &vdp->pipe.plane;
}

static inline unsigned int histb_vdp_plane_id(struct histb_vdp *vdp,
				     struct drm_plane *plane)
{
	if (plane == &vdp->pipe.plane)
		return 0;
	return container_of(plane, struct histb_vdp_overlay, plane)->id;
}

static inline bool histb_vdp_plane_visible(const struct drm_plane_state *state)
{
	return state && state->fb && state->crtc && state->visible && state->alpha;
}

static inline bool histb_vdp_tile_modifier(struct histb_vdp *vdp, u64 modifier)
{
	if (vdp->soc->g1_layer_offset)
		return modifier == DRM_FORMAT_MOD_HISTB_GK6323_10BIT;
	return !vdp->soc->mv310 && modifier == DRM_FORMAT_MOD_HISTB_VDH_10BIT;
}

static inline bool histb_vdp_tiled(const struct drm_framebuffer *fb)
{
	return fb->format->format == DRM_FORMAT_YUV420_10BIT &&
	       (fb->modifier == DRM_FORMAT_MOD_HISTB_VDH_10BIT ||
		fb->modifier == DRM_FORMAT_MOD_HISTB_GK6323_10BIT);
}

static inline bool histb_vdp_ten_bit(const struct drm_framebuffer *fb)
{
	return fb->format->format == DRM_FORMAT_NV15 ||
	       fb->format->format == DRM_FORMAT_P010 || histb_vdp_tiled(fb);
}

static inline struct histb_vdp_shadow_object *
to_histb_vdp_shadow_object(struct drm_gem_object *obj)
{
	if (obj->funcs != &histb_vdp_shadow_object_funcs)
		return NULL;

	return container_of(to_drm_gem_dma_obj(obj),
				    struct histb_vdp_shadow_object, dma);
}

static inline bool histb_vdp_dma_address_valid(const struct histb_vdp *vdp,
					       dma_addr_t address, size_t size)
{
	u64 limit = vdp->soc->g1_layer_offset ? GK6323_PHYS_DMA_LIMIT :
						(1ULL << 32);
	u64 end;

	if (!address || !size || !IS_ALIGNED(address, HISTB_VDP_G0_STRIDE_UNIT))
		return false;
	if (check_add_overflow((u64)address, (u64)size, &end))
		return false;
	return end <= limit;
}

static inline bool histb_vdp_wb_ready(const struct histb_vdp *vdp)
{
	return vdp->wb_state != HISTB_VDP_WBC_UNINIT;
}

static inline bool histb_vdp_wb_active(const struct histb_vdp *vdp)
{
	return vdp->wb_state == HISTB_VDP_WBC_ACTIVE;
}

/* Graphics planes, shadow/AR+GB, GP0, and input dispatch (histb-vdp-gfx.c). */
extern const u8 histb_vdp_gfx_ids[3];
extern const struct drm_plane_helper_funcs histb_vdp_overlay_helper_funcs;
extern const struct drm_plane_funcs histb_vdp_overlay_funcs;

u64 histb_vdp_plane_address(const struct drm_plane_state *state,
			    unsigned int index);
struct drm_gem_object *
histb_vdp_prime_import_sg_table(struct drm_device *dev,
				struct dma_buf_attachment *attach,
				struct sg_table *sgt);
int histb_vdp_check_source(struct drm_framebuffer *fb);
int histb_vdp_copy_shadow(struct drm_plane_state *state);
bool histb_vdp_plane_config_unchanged(const struct drm_plane_state *old_state,
				      const struct drm_plane_state *new_state);
void histb_vdp_latch_gfx(struct histb_vdp *vdp);
void histb_vdp_gfx_disable(struct histb_vdp *vdp, unsigned int id);
bool histb_gk6323_direct_import(struct drm_gem_dma_object *obj, size_t end);
void histb_vdp_plane_atomic_update(struct drm_plane *plane,
				   struct drm_atomic_state *state);
int histb_vdp_overlay_check(struct drm_plane *plane,
			    struct drm_atomic_state *state);
bool histb_vdp_format_mod_supported(struct drm_plane *plane,
				    u32 format, u64 modifier);
void histb_vdp_pipe_update(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *old_state);
int histb_vdp_commit_inputs(struct histb_vdp *vdp,
			    struct drm_atomic_state *state,
			    struct histb_vdp_crtc_state *cs);
void histb_vdp_flush_inputs(struct histb_vdp *vdp,
			    const struct histb_vdp_crtc_state *cs,
			    const struct histb_vdp_crtc_state *old,
			    u8 pq_layers, bool hdr_updated);

/* GK6323 atomic plane state and indexed layouts (histb-vdp-plane.c). */
extern const struct drm_plane_funcs histb_gk6323_plane_funcs;
bool histb_gk6323_gfx_valid(const struct drm_plane_state *ps);
bool histb_gk6323_gfx_modifier(u32 format, u64 modifier);
const struct drm_format_info *histb_gk6323_format_info(u32 format, u64 modifier);

/* Video planes, ZME, CSC, tile/P010, and GK6323 lifecycle (histb-vdp-video.c). */
extern const struct histb_vdp_mmio_ops histb_vdp_mmio;
int histb_vdp_tile_layout(struct drm_framebuffer *fb,
			  struct histb_vdp_tile_layout *layout);
int histb_vdp_tile_source_check(const struct drm_plane_state *state);
u32 histb_vdp_video_pitch(struct drm_framebuffer *fb, unsigned int index);
u64 histb_vdp_video_address(struct drm_plane_state *state, unsigned int index);
void histb_vdp_video_disable(struct histb_vdp *vdp, unsigned int id);
void histb_mv310_video_disable(struct histb_vdp *vdp);
int histb_vdp_program_video(struct histb_vdp *vdp, unsigned int id,
			    struct drm_plane_state *state,
			    const struct drm_plane_state *old_state,
			    bool hdr, bool copy);
int histb_gk6323_v0_zme_plan(const struct drm_display_mode *mode,
			     u32 sw, u32 sh, u32 dw, u32 dh,
			     struct histb_gk6323_zme_plan *plan);
void histb_gk6323_video_csc(struct histb_vdp *vdp, unsigned int id,
			    enum drm_color_encoding encoding,
			    enum drm_color_range range);
u8 histb_gk6323_video_active(const struct histb_vdp *vdp);
u8 histb_gk6323_video_visible(const struct histb_vdp *vdp);
u8 histb_gk6323_video_next_visible(struct histb_vdp *vdp);
void histb_gk6323_stage_mixer(struct histb_vdp *vdp, u8 visible);
void histb_mv310_latch_video(struct histb_vdp *vdp, u8 layers);
void histb_gk6323_video_release(struct histb_vdp *vdp);
void histb_gk6323_video_retire(struct histb_vdp *vdp);
int histb_gk6323_program_video(struct histb_vdp *vdp, unsigned int id,
			       const struct drm_display_mode *mode,
			       struct drm_plane_state *ps,
			       const struct drm_plane_state *old, bool copy);
void histb_gk6323_flush_video(struct histb_vdp *vdp);
int histb_gk6323_check_video(struct histb_vdp *vdp, struct drm_plane_state *ps,
			     struct drm_crtc_state *cs, unsigned int id);

/* Hardware timing, clocks/resets, vblank, CRTC enable/disable (histb-vdp-timing.c). */
extern const struct drm_encoder_helper_funcs histb_vdp_encoder_helper_funcs;

int histb_vdp_enable_vblank(struct drm_simple_display_pipe *pipe);
void histb_vdp_disable_vblank(struct drm_simple_display_pipe *pipe);
bool histb_vdp_wait_latch(struct histb_vdp *vdp, unsigned int frames);
void histb_vdp_resources_disable(struct histb_vdp *vdp);
void histb_vdp_gk6323_pq_sync(struct histb_vdp *vdp,
			      const struct histb_vdp_crtc_state *cs,
			      u8 video_vis);
void histb_vdp_crtc_atomic_enable(struct drm_crtc *crtc,
				  struct drm_atomic_state *state);
void histb_vdp_pipe_disable(struct drm_simple_display_pipe *pipe);
void histb_vdp_crtc_atomic_disable(struct drm_crtc *crtc,
				   struct drm_atomic_state *state);
enum drm_mode_status
histb_vdp_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
			  const struct drm_display_mode *mode);

/* Core CRTC/IRQ helpers shared with outputs/debugfs (histb-vdp-drv.c). */
void histb_gk6323_check_master_error(struct histb_vdp *vdp);

/* CVBS TV, WBC writeback, and debugfs (histb-vdp-output.c). */
extern const struct drm_debugfs_info histb_vdp_debugfs_files[2];
#if IS_REACHABLE(CONFIG_VIDEO_DEV)
int gk6323_vbi_init(struct histb_vdp *vdp);
void gk6323_vbi_enable(struct histb_vdp *vdp);
void gk6323_vbi_disable(struct histb_vdp *vdp);
void gk6323_vbi_vblank(struct histb_vdp *vdp);
#else
static inline int gk6323_vbi_init(struct histb_vdp *vdp) { return 0; }
static inline void gk6323_vbi_enable(struct histb_vdp *vdp) { }
static inline void gk6323_vbi_disable(struct histb_vdp *vdp) { }
static inline void gk6323_vbi_vblank(struct histb_vdp *vdp) { }
#endif

void gk6323_cvbs_program(struct histb_vdp *vdp, bool pal);
void gk6323_cvbs_off(struct histb_vdp *vdp);
int gk6323_wbc_init(struct histb_vdp *vdp);
bool histb_vdp_abort_wbc(struct histb_vdp *vdp);
void histb_vdp_commit_wbc_job(struct histb_vdp *vdp,
			      struct drm_atomic_state *state,
			      struct drm_crtc_state *new_state);
int gk6323_cvbs_init(struct histb_vdp *vdp, struct device *dev);

#endif /* _HISTB_VDP_INTERNAL_H */
