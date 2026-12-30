/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon Hi3798CV200 / Hi3798MV310 / GK6323V100C VPSS internal interface.
 */
#ifndef _HISTB_VPSS_INTERNAL_H
#define _HISTB_VPSS_INTERNAL_H

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/types.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <uapi/linux/histb-vpss.h>

#include "histb-media-smmu.h"
#include "histb-vpss.h"

struct histb_vpss_reg_val {
	u16 reg;
	u32 val;
};

struct histb_vpss_pq_default {
	u32 reg;
	u32 value;
};

#define HISTB_VPSS_CTRL			0x000
#define HISTB_VPSS_CTRL2		0x004
#define HISTB_VPSS_CTRL3		0x008
#define HISTB_VPSS_IMG_SIZE		0x018
#define HISTB_VPSS_ZME_OUTPUT_SIZE	0x02c
#define HISTB_VPSS_LB_Y_ADDR		0x094
#define HISTB_VPSS_LB_C_ADDR		0x098
#define HISTB_VPSS_LB_STRIDE		0x09c
#define HISTB_VPSS_REE_Y_ADDR		0x188
#define HISTB_VPSS_REE_C_ADDR		0x18c
#define HISTB_VPSS_REE_STRIDE		0x190
#define HISTB_VPSS_PRJV_CUR_ADDR	0x194
#define HISTB_VPSS_PRJH_CUR_ADDR	0x198
#define HISTB_VPSS_PRJCUR_STRIDE	0x19c
#define HISTB_VPSS_RGMV_CUR_ADDR	0x1a0
#define HISTB_VPSS_RGMV_NX1_ADDR	0x1a4
#define HISTB_VPSS_RGMV_STRIDE		0x1a8
#define HISTB_VPSS_BLKMV_CUR_ADDR	0x1ac
#define HISTB_VPSS_BLKMV_REF_ADDR	0x1b0
#define HISTB_VPSS_BLKMV_STRIDE	0x1b4
#define HISTB_VPSS_CUE_Y_ADDR		0x1bc
#define HISTB_VPSS_CUE_C_ADDR		0x1c0
#define HISTB_VPSS_CUE_STRIDE		0x1c4
#define HISTB_VPSS_PRJV_NX2_ADDR	0x1c8
#define HISTB_VPSS_PRJH_NX2_ADDR	0x1cc
#define HISTB_VPSS_PRJNX2_STRIDE	0x1d0
#define HISTB_VPSS_RGMV_NX2_ADDR	0x1d4
#define HISTB_VPSS_RGMVNX2_STRIDE	0x1d8
#define HISTB_VPSS_BLKMV_NX1_ADDR	0x1dc
#define HISTB_VPSS_BLKMVNX1_STRIDE	0x1e0
#define HISTB_VPSS_RFR_Y_ADDR		0x144
#define HISTB_VPSS_RFR_C_ADDR		0x148
#define HISTB_VPSS_RFR_STRIDE		0x14c
#define HISTB_VPSS_CTRL_MCDI_EN		BIT(8)
#define HISTB_VPSS_CTRL_MEDS_EN		BIT(9)
#define HISTB_VPSS_STT_W_ADDR		0x170
#define HISTB_VPSS_MAD_R_ADDR		0x1e4
#define HISTB_VPSS_MAD_W_ADDR		0x1e8
#define HISTB_VPSS_SNR_MAD_R_ADDR	0x1ec
#define HISTB_VPSS_MAD_STRIDE		0x1f0
#define HISTB_VPSS_BLKMV_NX2_ADDR	0x1f4
#define HISTB_VPSS_BLKMVNX2_STRIDE	0x1f8
#define HISTB_VPSS_TNR_ADDR		0x210
#define HISTB_VPSS_TNR_CLUT_ADDR		0x214
#define HISTB_VPSS_TNR_PARAM_BASE	0x3800
#define HISTB_VPSS_TNR_CLUT_BASE		0x3b00
#define HISTB_VPSS_VHD0_CTRL		0x150
#define HISTB_VPSS_VHD0_SIZE		0x154
#define HISTB_VPSS_VHD0_Y_ADDR		0x158
#define HISTB_VPSS_VHD0_C_ADDR		0x15c
#define HISTB_VPSS_VHD0_STRIDE		0x160
#define HISTB_VPSS_CTRL2_VHD0_FORMAT	GENMASK(15, 12)
/* The hardware uses one 4:2:0 code for NV12/NV21; UV invert selects order. */
#define HISTB_VPSS_FMT_420		0
/*
 * CV200 default DEI register tuning block:
 *   0x1000 die_l_mode=0 die_c_mode=0 ma_only=0 mc_only=0 ...
 *   0x1004 chroma_mf_offset=8 rec_mode_en=1 motion_iir_en=1 frame_motion_smooth_en=1
 *   0x1008 ver_min_inten=-320 dir_inten_ver=2
 *   0x100c range_scale=2
 *   0x1010 ck1_gain=8 ck1_range_gain=2 ck1_max_range=30
 */
#define HISTB_VPSS_NODE_ID		0x0f8
#define HISTB_VPSS_INT_MASK		0x0fc
#define HISTB_VPSS_INPUT_CTRL		0x130
#define HISTB_VPSS_INPUT_Y_ADDR		0x134
#define HISTB_VPSS_INPUT_C_ADDR		0x138
#define HISTB_VPSS_INPUT_STRIDE		0x13c
#define HISTB_VPSS_OUTPUT_CTRL		0x150
#define HISTB_VPSS_OUTPUT_SIZE		0x154
#define HISTB_VPSS_OUTPUT_Y_ADDR	0x158
#define HISTB_VPSS_OUTPUT_C_ADDR	0x15c
#define HISTB_VPSS_OUTPUT_STRIDE	0x160
#define HISTB_VPSS_ZME_LH_COEF_ADDR	0x200
#define HISTB_VPSS_ZME_LV_COEF_ADDR	0x204
#define HISTB_VPSS_ZME_CH_COEF_ADDR	0x208
#define HISTB_VPSS_ZME_CV_COEF_ADDR	0x20c
#define HISTB_VPSS_RCH_BYPASS		0x280
#define HISTB_VPSS_WCH_BYPASS		0x284
#define HISTB_VPSS_SMMU_CTRL		0xf000
#define HISTB_VPSS_SMMU_SCB_TTBR	0xf208
#define HISTB_VPSS_SMMU_CB_TTBR		0xf20c
#define HISTB_VPSS_SMMU_ERR_RD_ADDR	0xf304
#define HISTB_VPSS_SMMU_ERR_WR_ADDR	0xf308
/* De-interlacer field registers, in groups of four: control, Y, C, stride. */
#define HISTB_VPSS_DEI_CUR_CTRL		0x100
#define HISTB_VPSS_DEI_CURYADDR		0x104
#define HISTB_VPSS_DEI_CURCADDR		0x108
#define HISTB_VPSS_DEI_CURSTRIDE	0x10c
#define HISTB_VPSS_DEI_REF_CTRL		0x110
#define HISTB_VPSS_DEI_REFYADDR		0x114
#define HISTB_VPSS_DEI_REFCADDR		0x118
#define HISTB_VPSS_DEI_REFSTRIDE	0x11c
#define HISTB_VPSS_DEI_NXT1_CTRL	0x120
#define HISTB_VPSS_DEI_NXT1YADDR	0x124
#define HISTB_VPSS_DEI_NXT1CADDR	0x128
#define HISTB_VPSS_DEI_NXT1STRIDE	0x12c
#define HISTB_VPSS_DEI_NXT2_CTRL	0x130
#define HISTB_VPSS_DEI_NXT2YADDR	0x134
#define HISTB_VPSS_DEI_NXT2CADDR	0x138
#define HISTB_VPSS_DEI_NXT2STRIDE	0x13c
#define HISTB_VPSS_DEI_PARAM_BASE	0x1000
#define GK6323_VPSS_IFMD_PARAM_BASE	0x10d4
/* VPSS_DIESTA: the de-interlacer's state, height and chroma counters. */
#define HISTB_VPSS_DIESTA		0x1028
#define HISTB_VPSS_DIECTRL		0x1000
#define HISTB_VPSS_DIE_RST		BIT(17)	/* DIECTRL.die_rst */
/* Port path registers VPSS_HAL_SetPortCfg() always programs. */
#define HISTB_VPSS_VHD0CROP_POS		0x024
#define HISTB_VPSS_VHD0CROP_SIZE	0x028
#define HISTB_VPSS_VHD0LBA_DSIZE	0x030
#define HISTB_VPSS_VHD0LBA_VFPOS	0x034
#define HISTB_VPSS_VHD0LBA_BK		0x038
#define HISTB_VPSS_CTRL3_VHD0_CROP_EN	BIT(17)
#define HISTB_VPSS_CTRL3_VHD0_LBA_EN	BIT(20)
/* System registers the engine may or may not copy out of the node. */
#define HISTB_VPSS_PFCNT		0x310
#define HISTB_VPSS_MACCFG		0x318
#define HISTB_VPSS_FTCONFIG		0x320
#define HISTB_VPSS_BUSCTRL		0x344
#define GK6323_VPSS_VERSION		0x340
#define GK6323_VPSS_VERSION_ACTIVE	0x4000U
#define GK6323_VPSS_CK_GT_EN		0x348
#define GK6323_VPSS_HARD_CK_GT_EN	0x354
/* GK6323 factory VPSS node & SMMU register offsets (disassembled from OEM kernel). */
#define GK6323_VPSS_RCH_BYPASS		0x010
#define GK6323_VPSS_WCH_BYPASS		0x014
#define GK6323_VPSS_VHD0_ZME_OSIZE	0x018
#define GK6323_VPSS_VHD0_SCL_LH		0x01c
#define GK6323_VPSS_VHD0_SCL_LV		0x020
#define GK6323_VPSS_VHD0_SCL_CH		0x024
#define GK6323_VPSS_VHD0_SCL_CV		0x028
#define GK6323_VPSS_TNR_CFG_ADDR	0x02c
#define GK6323_VPSS_SNR_CFG_ADDR	0x034
#define GK6323_VPSS_ZME_CFG_ADDR	0x03c
#define GK6323_VPSS_HDR_CFG_ADDR	0x044
#define GK6323_VPSS_WCH_STT_BYPASS	BIT(7)
#define GK6323_VPSS_CTRL_MAD_VFIR_EN	BIT(4)
#define GK6323_VPSS_CTRL_MCDI_EN	BIT(8)
#define GK6323_VPSS_ZME_MAX_OUT_WIDTH	2048
#define GK6323_VPSS_MCDI_SINGLE_MAX_WIDTH 960
#define GK6323_VPSS_MCDI_MAX_WIDTH	1920
#define GK6323_VPSS_MCDI_MAX_STRIPS	4
#define GK6323_VPSS_MCDI_OVERLAP	64
#define GK6323_VPSS_SPLIT_NODE_ID_BASE	100
#define GK6323_VPSS_STT_NODE_STRIDE	0x2520U
#define GK6323_VPSS_STT_DB_CNT_OFF	0x2200U
#define GK6323_VPSS_STT_MCNR_BASE	0x2500U
#define GK6323_VPSS_CTRL_MCNR_EN	BIT(2)
#define GK6323_VPSS_CTRL_RGME_EN	BIT(11)
#define GK6323_VPSS_CTRL_BIT10_BYPASS	BIT(12)
#define GK6323_VPSS_CTRL_BLK_DET_EN	BIT(13)
#define GK6323_VPSS_CTRL_SNR_EN		BIT(17)
#define GK6323_VPSS_CTRL_HDR_IN		BIT(21)
#define GK6323_VPSS_SOLO_EN1		BIT(27)
#define GK6323_VPSS_STT_W_SIZE		0x28000U
#define GK6323_VPSS_SNR_PARAM_BASE	0x2100
#define GK6323_VPSS_HDR_PARAM_BASE	0x2400
#define GK6323_VPSS_HDR_YLUT_BASE	0x2500
#define GK6323_VPSS_HDR_SATLUT_BASE	0x2580
#define GK6323_VPSS_HDR_SATLUT_LAST	0x2680
#define GK6323_VPSS_TNR_PARAM_BASE	0x3800
#define GK6323_VPSS_RCHN_RGME		0x5280
#define GK6323_VPSS_WCHN_RFR		0x5840
#define GK6323_VPSS_WCHN_RGME		0x5880
#define GK6323_VPSS_SOLO_RCHN(n)	(0x5300 + ((n) - 5) * 0x20)
#define GK6323_VPSS_SOLO_WCHN(n)	(0x58c0 + ((n) - 3) * 0x20)
#define GK6323_VPSS_VHD0_CROP_SIZE	0x688
#define GK6323_VPSS_VHD0_CROP_POS	0x68c
#define GK6323_VPSS_VHD0_LBA_DSIZE	0x690
#define GK6323_VPSS_VHD0_LBA_VFPOS	0x694
#define GK6323_VPSS_VHD0_LBA_BK		0x698
#define GK6323_VPSS_SMMU_INTS		0xf014
#define GK6323_VPSS_SMMU_INTS_CLR	0xf01c
#define GK6323_VPSS_SMMU_INTNS_MASK	0xf020
#define GK6323_VPSS_SMMU_INTNS_RAW	0xf024
#define GK6323_VPSS_SMMU_INTNS		0xf028
#define GK6323_VPSS_SMMU_INTNS_CLR	0xf02c
#define GK6323_VPSS_SMMU_FAULT_PTW_NS	0xf320
#define GK6323_VPSS_SMMU_FAULT_WR_NS	0xf340
#define GK6323_VPSS_SMMU_FAULT_RD_NS	0xf360
#define GK6323_VPSS_SMMU_INTNS_ALL	GENMASK(3, 0)
#define GK6323_VPSS_MAC_PROT		GENMASK(1, 0)
#define GK6323_VPSS_MAC_IMG_PRO_MODE	GENMASK(3, 2)
#define GK6323_VPSS_MAC_ROTATE_EN	BIT(4)
#define GK6323_VPSS_MAC_ROTATE_270	BIT(5)
#define GK6323_VPSS_MAC_MAX_REQ_NUM	GENMASK(9, 8)
#define GK6323_VPSS_MAC_MAX_REQ_LEN	GENMASK(11, 10)
#define GK6323_VPSS_MAC_CFG_DEFAULT	(FIELD_PREP(GK6323_VPSS_MAC_PROT, 2) | \
					 FIELD_PREP(GK6323_VPSS_MAC_MAX_REQ_NUM, 0) | \
					 FIELD_PREP(GK6323_VPSS_MAC_MAX_REQ_LEN, 0))
#define GK6323_VPSS_RCH_HV_OFF		0x0c
#define GK6323_VPSS_WCH_HV_OFF		0x04
#define GK6323_VPSS_RCH_HEAD_Y		0x50ac
#define GK6323_VPSS_RCH_HEAD_C		0x50b4
#define GK6323_VPSS_RCH_HEAD_STRIDE	0x50cc
#define GK6323_VPSS_RCH_EN		BIT(31)
#define GK6323_VPSS_RCH_2B_BYPASS	BIT(26)
#define GK6323_VPSS_RCH_LM_RMODE_PROG	BIT(23)
#define GK6323_VPSS_RCH_UV_INVERT	BIT(20)
#define GK6323_VPSS_RCH_DCMP		GENMASK(19, 16)
#define GK6323_VPSS_RCH_BITW		GENMASK(15, 12)
#define GK6323_VPSS_RCH_ORDER		GENMASK(11, 8)
#define GK6323_VPSS_RCH_TYPE		GENMASK(7, 4)
#define GK6323_VPSS_CH_FORMAT		GENMASK(3, 0)
#define GK6323_VPSS_DATA_TYPE_LINEAR	0U
#define GK6323_VPSS_DATA_TYPE_TILE	1U
#define GK6323_VPSS_DATA_TYPE_PACKAGE	2U
#define GK6323_VPSS_WCH_EN		BIT(31)
#define GK6323_VPSS_WCH_CTS10		BIT(26)
#define GK6323_VPSS_WCH_DITHER_MODE	BIT(20)
#define GK6323_VPSS_WCH_DITHER_EN	BIT(19)
#define GK6323_VPSS_WCH_FLIP		BIT(18)
#define GK6323_VPSS_WCH_MIRROR		BIT(17)
#define GK6323_VPSS_WCH_UV_INVERT	BIT(16)
#define GK6323_VPSS_WCH_BITW		GENMASK(11, 8)
#define GK6323_VPSS_WCH_TYPE		GENMASK(7, 4)

/* VPSS_CTRL */
#define HISTB_VPSS_CTRL_DEI_EN		BIT(7)
#define HISTB_VPSS_CTRL_IFMD_EN		BIT(25)
#define HISTB_VPSS_CTRL_BFIELD_FIRST	BIT(29)
#define HISTB_VPSS_CTRL_BFIELD_MODE	BIT(30)

/* VPSS_DIECTRL */
#define HISTB_VPSS_DIE_EDGE_SMOOTH_EN	BIT(20)
#define HISTB_VPSS_DIE_L_MODE		GENMASK(27, 26)
#define HISTB_VPSS_DIE_C_MODE		GENMASK(25, 24)
#define HISTB_VPSS_DIE_OUT_SEL_C	BIT(28)
#define HISTB_VPSS_DIE_OUT_SEL_L	BIT(29)

/* Field control: bit for "this field is in the decoder's tile format". */
#define HISTB_VPSS_DEI_TILE_FORMAT	BIT(4)	/* VPSS_NXT2_CTRL.nxt2_tile_format */
#define HISTB_VPSS_DEI_DCMP_EN		BIT(31)	/* nxt2_dcmp_en: must stay clear */
#define HISTB_VPSS_CTRL2_IN_FORMAT	GENMASK(20, 16)
#define HISTB_VPSS_CTRL2_IN_PIX_BITW	BIT(21)
#define HISTB_VPSS_CTRL2_REF_NXT_BITW	BIT(22)
#define HISTB_VPSS_CTRL2_RFR_PIX_BITW	BIT(23)
#define HISTB_VPSS_CTRL3_PRE_VFIR_MODE	GENMASK(5, 4)
#define HISTB_VPSS_CTRL3_PRE_VFIR_EN	BIT(6)
#define HISTB_VPSS_CTRL3_IN_CROP_EN	BIT(16)
#define HISTB_VPSS_REFSIZE		0x014
#define HISTB_VPSS_CTRL_PROT		GENMASK(24, 23)	/* prot is 2 bits */
#define HISTB_VPSS_CTRL_PROT_NONSECURE	BIT(24)
#define HISTB_VPSS_CTRL_IMG_PRO_MODE	GENMASK(28, 27)
#define HISTB_VPSS_CTRL_IGBM_EN		BIT(26)
#define HISTB_VPSS_CTRL_BFIELD		BIT(31)
#define HISTB_VPSS_DEI_ADDR		0x258
/*
 * Algorithm parameter block addresses.  VPSS_HAL_SetAlgParaAddr() in the
 * BSP programs both of these for every node it builds, so every node that
 * enables dbm_en carries a valid address; the address it writes is the
 * offset of the block's first register inside the node image, minus one
 * word, because the block fetcher counts the register that holds the
 * address as the first word of the block.
 */
#define HISTB_VPSS_SNR_ADDR		0x218
#define HISTB_VPSS_DBM_ADDR		0x21c
#define HISTB_VPSS_DB_PARA		0x2500
#define HISTB_VPSS_SNR_PARA		0x3000
#define HISTB_VPSS_RAW_INT		0x30c
#define HISTB_VPSS_EOF_CNT		0x330
/*
 * VPSS_DIECTRL, at offset 0x1000 inside the node image; the block is handed
 * that offset through VPSS_DEI_ADDR and fetches the tuning block itself.
 * U_VPSS_DIECTRL:
 *   edge_smooth_ratio[15:8] edge_smooth_en[20] ma_only[21] mc_only[22]
 *   die_c_mode[25:24] die_l_mode[27:26] die_out_sel_c[28] die_out_sel_l[29]
 */

#define HISTB_VPSS_ST_RD_ADDR		0x164
#define HISTB_VPSS_ST_WR_ADDR		0x168
#define HISTB_VPSS_ST_STRIDE		0x16c
#define HISTB_VPSS_DEI_ST_SLOTS		3
/* One CV200 statistics-writeback image (VPSS_STTWBC_SIZE in the BSP). */
#define HISTB_VPSS_STT_W_SIZE		SZ_32K
#define HISTB_VPSS_CTRL_TNR_EN		BIT(18)
#define HISTB_VPSS_CTRL_SNR_EN		BIT(17)
#define HISTB_VPSS_CTRL_RFR_EN		BIT(19)
#define HISTB_VPSS_CTRL_DBM_EN		BIT(11)
#define HISTB_VPSS_DEI_IN_FMT_NV12_TILE	3

/* The BSP bypasses the de-interlacer above these (vpss_in_3798cv200.c). */
#define HISTB_VPSS_DEI_MAX_WIDTH	1920
#define HISTB_VPSS_DEI_MAX_HEIGHT	1088

#define HISTB_VPSS_ZME_ADDR		0x240
#define HISTB_VPSS_NEXT			0x2fc
#define HISTB_VPSS_START		0x300
#define HISTB_VPSS_INT_STATE		0x304
#define HISTB_VPSS_INT_CLEAR		0x308
#define HISTB_VPSS_MISC			0x314
#define HISTB_VPSS_TIMEOUT		0x31c

#define HISTB_VPSS_ZME_HSP		0x2000
#define HISTB_VPSS_ZME_HL_OFFSET	0x2004
#define HISTB_VPSS_ZME_HC_OFFSET	0x2008
#define HISTB_VPSS_ZME_VSP		0x200c
#define HISTB_VPSS_ZME_VSR		0x2010
#define HISTB_VPSS_ZME_V_OFFSET		0x2014

#define HISTB_VPSS_CTRL_OUTPUT_EN	BIT(3)
#define HISTB_VPSS_CTRL_FOUR_PIX	BIT(20)
#define HISTB_VPSS_CTRL3_ZME_EN		BIT(3)
#define HISTB_VPSS_CTRL_ROTATE_270	BIT(21)
#define HISTB_VPSS_CTRL_ROTATE_EN	BIT(22)
#define HISTB_VPSS_CTRL_ROTATE_Y		BIT(27)
#define HISTB_VPSS_CTRL_ROTATE_C		BIT(28)
#define HISTB_VPSS_INPUT_TILE		BIT(4)
#define HISTB_VPSS_OUTPUT_MIRROR	BIT(4)
#define HISTB_VPSS_OUTPUT_FLIP		BIT(5)
#define HISTB_VPSS_OUTPUT_10BIT		BIT(6)
#define HISTB_VPSS_OUTPUT_DITHER	BIT(7)
#define HISTB_VPSS_OUTPUT_UV_INVERT	BIT(8)
#define HISTB_VPSS_OUTPUT_DITHER_ROUND	BIT(10)

#define HISTB_VPSS_ZME_H_RATIO_PRECISION	BIT(20)
#define HISTB_VPSS_ZME_V_RATIO_PRECISION	BIT(12)
#define HISTB_VPSS_ZME_MAX_REDUCTION	16

/* CV200 linear frame node and the separately selected UHD input mode. */
#define HISTB_VPSS_CV200_MIN_DIM		64
#define HISTB_VPSS_CV200_MAX_WIDTH	1920
#define HISTB_VPSS_CV200_MAX_HEIGHT	1088
#define HISTB_VPSS_CV200_UHD_WIDTH	3840
#define HISTB_VPSS_CV200_UHD_HEIGHT	2160
#define HISTB_VPSS_CV200_IN_PITCH_ALIGN	16
#define HISTB_VPSS_CV200_UHD_PITCH_ALIGN	64
#define HISTB_VPSS_CV200_OUT_PITCH_ALIGN	64
#define HISTB_VPSS_CV200_DMA_ALIGN	64
#define HISTB_VPSS_CV200_ROTATE_ALIGN	16

#define HISTB_VPSS_ZME_H_LUMA_EN		BIT(31)
#define HISTB_VPSS_ZME_H_CHROMA_EN	BIT(30)
#define HISTB_VPSS_ZME_H_LUMA_FIR_EN	BIT(26)
#define HISTB_VPSS_ZME_H_CHROMA_FIR_EN	BIT(25)
#define HISTB_VPSS_ZME_V_LUMA_EN		BIT(31)
#define HISTB_VPSS_ZME_V_CHROMA_EN	BIT(30)
#define HISTB_VPSS_ZME_V_LUMA_FIR_EN	BIT(24)
#define HISTB_VPSS_ZME_V_CHROMA_FIR_EN	BIT(23)
#define HISTB_VPSS_ZME_FMT_420_IN	BIT(19)
#define HISTB_VPSS_ZME_FMT_420_OUT	BIT(21)

#define HISTB_VPSS_INT_EOF		BIT(0)
#define HISTB_VPSS_INT_TIMEOUT		BIT(1)
#define HISTB_VPSS_INT_BUS_WRITE	BIT(2)
#define HISTB_VPSS_INT_EOF_END		BIT(3)
#define HISTB_VPSS_INT_DCMP		BIT(5)
#define HISTB_VPSS_INT_BUS_READ		BIT(6)
#define HISTB_VPSS_INT_IP_USED		BIT(7)
#define HISTB_VPSS_INT_IP_USING	BIT(8)
#define HISTB_VPSS_INT_DONE		(HISTB_VPSS_INT_EOF_END | \
					 HISTB_VPSS_INT_IP_USED)
#define HISTB_VPSS_INT_ERROR		(HISTB_VPSS_INT_TIMEOUT | \
					 HISTB_VPSS_INT_BUS_WRITE | \
					 HISTB_VPSS_INT_DCMP | \
					 HISTB_VPSS_INT_BUS_READ | \
					 HISTB_VPSS_INT_IP_USING)
#define HISTB_VPSS_INT_ALL		GENMASK(8, 0)

#define HISTB_VPSS_NODE_SIZE		SZ_64K
#define HISTB_VPSS_ZME_COEF_SIZE		SZ_4K
#define HISTB_VPSS_ZME_COEF_SLOT_SIZE	0x100
#define HISTB_VPSS_TOTAL_NODE_SIZE		(HISTB_VPSS_NODE_SIZE + HISTB_VPSS_ZME_COEF_SIZE)
#define GK6323_VPSS_NODE_COUNT		GK6323_VPSS_MCDI_MAX_STRIPS
#define GK6323_VPSS_TOTAL_NODE_SIZE	(GK6323_VPSS_NODE_COUNT * HISTB_VPSS_NODE_SIZE + \
					 HISTB_VPSS_ZME_COEF_SIZE)
#define HISTB_VPSS_ZME_HL_UP_OFFSET	0x000
#define HISTB_VPSS_ZME_HL_EXACT_OFFSET	0x100
#define HISTB_VPSS_ZME_HL_MID_OFFSET	0x200
#define HISTB_VPSS_ZME_HL_LOW_OFFSET	0x300
#define HISTB_VPSS_ZME_4T_EXACT_OFFSET	0x400
#define HISTB_VPSS_ZME_4T_MID_OFFSET	0x500
#define HISTB_VPSS_ZME_4T_LOW_OFFSET	0x600
#define HISTB_VPSS_ZME_HL8_BYTES	(17 * 3 * sizeof(__le32))
#define HISTB_VPSS_ZME_4T_BYTES		(17 * 2 * sizeof(__le32))
#define HISTB_VPSS_MISC_DEFAULT	0x03006466
#define HISTB_VPSS_JOB_TIMEOUT_MS	1000
#define HISTB_VPSS_CORE_RATE		400000000UL

/* MV310: active common/drv/include/hi3798mv310/hi_reg_vpss.h. */
#define MV310_VPSS_DEI_ADDR		0x40
#define MV310_VPSS_NODE_ID		0x2f8
#define MV310_VPSS_INT_MASK		0x324
#define MV310_VPSS_MST_OUTSTANDING	0x400
#define MV310_VPSS_MST_CTRL		0x404
#define MV310_VPSS_CHN_CFG		0x5000
#define MV310_VPSS_STT_ADDR		0x5010
#define MV310_VPSS_CF_CTRL		0x5080
#define MV310_VPSS_CF_SIZE		0x5088
#define MV310_VPSS_CF_Y			0x5094
#define MV310_VPSS_CF_C			0x509c
#define MV310_VPSS_CF_STRIDE		0x50c8
#define MV310_VPSS_CF_LOW_Y		0x50d4
#define MV310_VPSS_CF_LOW_C		0x50dc
#define MV310_VPSS_CF_LOW_STRIDE		0x50e0
#define MV310_VPSS_P1_CTRL		0x5100
#define MV310_VPSS_P1_Y			0x5114
#define MV310_VPSS_P1_C			0x511c
#define MV310_VPSS_P1_STRIDE		0x5148
#define MV310_VPSS_P2_CTRL		0x5180
#define MV310_VPSS_P2_Y			0x5194
#define MV310_VPSS_P2_C			0x519c
#define MV310_VPSS_P2_STRIDE		0x51c8
#define MV310_VPSS_P3_CTRL		0x5200
#define MV310_VPSS_P3_Y			0x5214
#define MV310_VPSS_P3_C			0x521c
#define MV310_VPSS_P3_STRIDE		0x5248
#define MV310_VPSS_DI_RST_CTRL		0x5320
#define MV310_VPSS_DI_RST_SIZE		0x5324
#define MV310_VPSS_DI_RST_ADDR		0x532c
#define MV310_VPSS_DI_RST_STRIDE	0x5330
#define MV310_VPSS_OUT_CTRL		0x5800
#define MV310_VPSS_OUT_Y			0x580c
#define MV310_VPSS_OUT_C			0x5814
#define MV310_VPSS_OUT_STRIDE		0x5818
#define MV310_VPSS_OUT_SIZE		0x5830
#define MV310_VPSS_DI_WST_CTRL		0x58e0
#define MV310_VPSS_DI_WST_ADDR		0x58e8
#define MV310_VPSS_DI_WST_STRIDE	0x58ec
#define MV310_VPSS_DI_WST_SIZE		0x58f0
#define MV310_VPSS_INT_ALL		GENMASK(6, 0)
#define MV310_VPSS_INT_ERROR		(BIT(1) | BIT(2) | BIT(5) | BIT(6))
#define MV310_VPSS_IRQ_ENABLE		(BIT(3) | MV310_VPSS_INT_ERROR)

static_assert(HISTB_VPSS_ZME_HL8_BYTES <= HISTB_VPSS_ZME_COEF_SLOT_SIZE);
static_assert(HISTB_VPSS_ZME_4T_BYTES <= HISTB_VPSS_ZME_COEF_SLOT_SIZE);
static_assert(HISTB_VPSS_ZME_4T_LOW_OFFSET +
	      HISTB_VPSS_ZME_COEF_SLOT_SIZE <= HISTB_VPSS_ZME_COEF_SIZE);
static_assert(GK6323_VPSS_MCDI_MAX_WIDTH == HISTB_VPSS_DEI_MAX_WIDTH);
static_assert(GK6323_VPSS_NODE_COUNT * GK6323_VPSS_STT_NODE_STRIDE <=
	      GK6323_VPSS_STT_W_SIZE);

struct histb_vpss;
struct histb_vpss_backend {
	bool mv310;
	bool gk6323;
	u32 int_mask_reg;
	u32 int_done;
	u32 int_error;
	u32 int_all;
	u32 irq_enable;
	unsigned long dma_bits;
	bool (*dma_valid)(struct histb_vpss *vpss, dma_addr_t dma, size_t size);
	void (*init)(struct histb_vpss *vpss);
	void (*load_coefficients)(struct histb_vpss *vpss);
	int (*detile)(struct histb_vpss *vpss,
		      const struct histb_vpss_frame *frame);
};

/* Per-stream or shared motion-statistics ring the de-interlacer reads/writes. */
struct histb_vpss_dei_st {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	u32 seq;
	u32 width;
	u32 height;
	dma_addr_t last_ref_dma;
	dma_addr_t last_cur_dma;
};

struct histb_vpss {
	const struct histb_vpss_backend *backend;
	struct device *dev;
	void __iomem *regs;
	struct clk *clock;
	struct reset_control *reset;
	int irq;
	bool mv310;
	void *stt_cpu;
	dma_addr_t stt_dma;
	size_t stt_size;
	struct histb_media_rmem *reserved_mem;
	bool smmu_prepared;
	bool removing;

	phys_addr_t regs_phys;
	__le32 *node;
	dma_addr_t node_dma;
	size_t node_alloc_size;
	__le32 *zme_coef;
	dma_addr_t zme_coef_dma;
	void *staging_cpu;
	dma_addr_t staging_dma;
	size_t staging_size;

	struct histb_vpss_dei_st dei_st;

	/* Zeroed 5-bpp MAD input buffer for standalone GK6323 SNR passes. */
	void *snr_mad_cpu;
	dma_addr_t snr_mad_dma;
	size_t snr_mad_size;

	struct histb_media_smmu smmu;
	/* Serialize decoder and M2M DMA against changes to quiescing. */
	struct mutex lock;
	struct completion completion;
	u32 irq_state;
	bool clock_enabled;
	bool quiescing;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;
	/* V4L2 and lifecycle operations take dev_mutex before lock. */
	struct mutex dev_mutex;
};

/* Progressive frame-mode feedback belongs to one M2M stream, not the IP. */
struct histb_vpss_nr {
	void *cpu;
	dma_addr_t dma;
	size_t frame_size;
	size_t mad_size;
	size_t aux_size;
	u32 stride;
	u32 mad_stride;
	u8 next;
	bool valid;
};

/* Stream-local GK6323 STT-driven dynamic PQ feedback state. */
struct histb_vpss_gk6323_pq_state {
	bool mcnr_valid;
	bool db_valid;
	u8 noise_level;
	u8 db_hy_size;
	u16 db_edges;
};

struct histb_vpss_transform {
	u32 rotation;
	u32 flips;
	u8 input_format;
	u8 output_format;
	bool snr;
	bool lchdr_full_range;
	struct v4l2_rect crop;
	struct histb_vpss_gk6323_pq_state *pq_state;
};

/* CV200 input and GK6323 channel format codes. */
enum histb_vpss_format {
	HISTB_VPSS_SP420 = 0,
	HISTB_VPSS_SP422 = 1,
	HISTB_VPSS_PACKED_YUYV = 0xb,
	HISTB_VPSS_PACKED_YVYU = 0xc,
	HISTB_VPSS_PACKED_UYVY = 0xd,
};

/* Module parameters (histb-vpss-core.c). */
extern bool histb_vpss_ifmd_alternate_sd;
extern bool histb_vpss_ifmd_active;

/* Static ZME / MV310 / PQ / IFMD tables (histb-vpss-tables.c). */
extern const s16 histb_vpss_zme_hl8_up[17][8];
extern const s16 histb_vpss_zme_hl8_exact[17][8];
extern const s16 histb_vpss_zme_hl8_mid[17][8];
extern const s16 histb_vpss_zme_hl8_low[17][8];
extern const s16 histb_vpss_zme_4t_exact[17][4];
extern const s16 histb_vpss_zme_4t_mid[17][4];
extern const s16 histb_vpss_zme_4t_low[17][4];
extern const s16 histb_vpss_mv310_hcoef[6][17][6];
extern const s16 histb_vpss_mv310_vcoef[3][17][4];
extern const struct histb_vpss_reg_val histb_vpss_mv310_dei_pq[84];
extern const u32 histb_vpss_gk6323_ifmd_pq[13];
extern const struct histb_vpss_pq_default histb_vpss_pq_defaults[352];
extern const struct histb_vpss_pq_default histb_vpss_pq_hd[9];

/* Core engine, node, DMA/staging helpers (histb-vpss-core.c). */
enum histb_vpss_format histb_vpss_format(u32 fourcc);
bool histb_vpss_vu(u32 fourcc);
bool histb_vpss_cv200_dma_valid(struct histb_vpss *vpss, dma_addr_t dma,
				size_t size);
bool histb_vpss_dma_valid(struct histb_vpss *vpss, dma_addr_t dma, size_t size);
void histb_vpss_program_smmu(struct histb_vpss *vpss, bool enable);
void histb_vpss_program_node_smmu(struct histb_vpss *vpss);
void histb_vpss_dump_state(struct histb_vpss *vpss, const char *tag);
__le32 *histb_vpss_node_slot(struct histb_vpss *vpss, unsigned int slot);
u32 histb_vpss_node_read(struct histb_vpss *vpss, u32 reg);
dma_addr_t histb_vpss_node_slot_dma(const struct histb_vpss *vpss,
				    unsigned int slot);
void histb_vpss_node_slot_write(struct histb_vpss *vpss, unsigned int slot,
				u32 reg, u32 value);
void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg, u32 value);
int histb_vpss_job_get(struct histb_vpss *vpss);
int histb_vpss_reset(struct histb_vpss *vpss);
size_t histb_vpss_output_stride(const struct histb_vpss_frame *frame);
int histb_vpss_output_size(const struct histb_vpss_frame *frame, size_t *size);
int histb_vpss_input_size(const struct histb_vpss_frame *frame, size_t *size);
int histb_vpss_prepare_staging(struct histb_vpss *vpss,
			       const struct histb_vpss_frame *frame);
u32 histb_vpss_dei_st_stride(u32 width);
void histb_vpss_free_dei_st(struct histb_vpss *vpss,
			    struct histb_vpss_dei_st *st);
int histb_vpss_prepare_dei_st(struct histb_vpss *vpss,
			      struct histb_vpss_dei_st *st,
			      u32 width, u32 field_height,
			      dma_addr_t ref_dma, dma_addr_t cur_dma,
			      bool prime, bool check_continuity);
void histb_vpss_unpack_p010(struct histb_vpss *vpss,
			    const struct histb_vpss_frame *frame);
void histb_vpss_copy_nv12(struct histb_vpss *vpss,
			  const struct histb_vpss_frame *frame);
int histb_vpss_dei_owned(struct histb_vpss *vpss,
			 const struct histb_vpss_dei_frame *frame,
			 dma_addr_t output_dma,
			 struct histb_vpss_dei_st *st,
			 bool check_continuity);
bool histb_vpss_cv200_scale_valid(u32 iw, u32 ih, u32 ow, u32 oh);
size_t histb_vpss_nr_size(const struct histb_vpss_nr *nr);
void histb_vpss_nr_free(struct histb_vpss *vpss, struct histb_vpss_nr *nr);
int histb_vpss_nr_alloc(struct histb_vpss *vpss, struct histb_vpss_nr *nr,
			u32 width, u32 height);
bool histb_vpss_rotation_valid(u32 iw, u32 ih, u32 ow, u32 oh);
int histb_vpss_submit(struct histb_vpss *vpss);
int histb_vpss_process(struct histb_vpss *vpss,
		       const struct histb_vpss_frame *frame,
		       struct histb_vpss_nr *nr,
		       const struct histb_vpss_transform *transform);

/* Isolated legacy CV200/MV310 VPSS backends (histb-vpss-cv200.c). */
extern const struct histb_vpss_backend histb_vpss_cv200_backend;
extern const struct histb_vpss_backend histb_vpss_mv310_backend;
void histb_vpss_config_dei_port(struct histb_vpss *vpss, u32 in_width,
				u32 in_height, u32 out_width, u32 out_height);
void histb_vpss_mv310_load_coefficients(struct histb_vpss *vpss);
u32 histb_vpss_mv310_hcoef_offset(u32 in, u32 out);
u32 histb_vpss_mv310_vcoef_offset(u32 in, u32 out);
bool histb_vpss_mv310_plane_valid(const struct histb_vpss_frame *frame,
				  u32 offset, u32 stride, u32 rows);
bool histb_vpss_cv200_uhd_input(u32 width, u32 height);
void histb_vpss_build_node(struct histb_vpss *vpss,
			   const struct histb_vpss_frame *frame,
			   dma_addr_t output_dma, u32 output_stride,
			   bool tnr, const struct histb_vpss_transform *transform);
void histb_vpss_dei_field(struct histb_vpss *vpss, u32 ctrl_off,
			  u32 y_off, u32 c_off, u32 stride_off,
			  dma_addr_t dma, u32 field_stride,
			  u32 chroma_off);
int histb_vpss_mv310_dei(struct histb_vpss *vpss,
			 const struct histb_vpss_dei_frame *frame,
			 dma_addr_t output_dma,
			 struct histb_vpss_dei_st *st,
			 bool check_continuity);
int histb_vpss_cv200_dei_owned(struct histb_vpss *vpss,
			       const struct histb_vpss_dei_frame *frame,
			       dma_addr_t output_dma,
			       struct histb_vpss_dei_st *st,
			       bool check_continuity);
int histb_vpss_cv200_process(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame,
			     struct histb_vpss_nr *nr,
			     const struct histb_vpss_transform *transform);

/* GK6323 PQ, LCHDR, TNR/SNR tables & STT feedback (histb-vpss-gk6323-pq.c). */
void histb_vpss_gk6323_solo_rchn_at(struct histb_vpss *vpss,
				    unsigned int slot, unsigned int ch,
				    dma_addr_t addr, u32 width,
				    u32 height, u32 stride);
void histb_vpss_gk6323_solo_wchn_at(struct histb_vpss *vpss,
				    unsigned int slot, unsigned int ch,
				    dma_addr_t addr, u32 width,
				    u32 height, u32 stride);
void histb_vpss_gk6323_solo_rchn(struct histb_vpss *vpss, unsigned int ch,
				 dma_addr_t addr, u32 width,
				 u32 height, u32 stride);
void histb_vpss_gk6323_solo_wchn(struct histb_vpss *vpss, unsigned int ch,
				 dma_addr_t addr, u32 width,
				 u32 height, u32 stride);
void histb_vpss_gk6323_load_dei_pq(struct histb_vpss *vpss, unsigned int slot);
void histb_vpss_gk6323_load_snr_pq(struct histb_vpss *vpss);
u32 histb_vpss_gk6323_configure_lchdr(struct histb_vpss *vpss, u8 mode, bool full_range);
void histb_vpss_gk6323_pq_update_from_stt(struct histb_vpss *vpss,
					  struct histb_vpss_gk6323_pq_state *pq,
					  u32 width, const struct histb_vpss_nr *nr,
					  bool update_db);
void histb_vpss_gk6323_pq_apply_snr_db_dm(struct histb_vpss *vpss,
					  const struct histb_vpss_gk6323_pq_state *pq);
size_t histb_vpss_gk6323_mcnr_size(u32 width, u32 height);
void histb_vpss_gk6323_nr_configure(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    const struct histb_vpss_nr *nr,
				    dma_addr_t nr_iova,
				    dma_addr_t stt_iova,
				    const struct histb_vpss_gk6323_pq_state *pq,
				    u32 width, u32 height, bool snr);

/* GK6323 MA-DEI, node builder, rotation and frame pipeline (histb-vpss-gk6323.c). */
bool histb_vpss_gk6323_scale_valid(u32 sw, u32 sh, u32 ow, u32 oh,
				   bool convert_chroma, bool lchdr);
int histb_vpss_gk6323_dei_owned(struct histb_vpss *vpss,
				const struct histb_vpss_dei_frame *frame,
				dma_addr_t output_dma,
				struct histb_vpss_dei_st *st,
				bool check_continuity);
int histb_vpss_gk6323_process(struct histb_vpss *vpss,
			      const struct histb_vpss_frame *frame,
			      struct histb_vpss_nr *nr,
			      const struct histb_vpss_transform *transform);

/* MCDI 4-strip motion-compensated DEI and IFMD cadence engine (histb-vpss-mcdi.c). */
enum histb_vpss_mcdi_pass {
	HISTB_VPSS_MCDI_DIRECT,
	HISTB_VPSS_MCDI_PRIME,
	HISTB_VPSS_MCDI_REPLAY,
	HISTB_VPSS_MCDI_HISTORY,
	HISTB_VPSS_MCDI_CAPTURE,
};

u64 histb_vpss_mcdi_trace_stream(const struct histb_vpss_mcdi *mcdi);
int histb_vpss_mcdi_process_job(struct histb_vpss *vpss,
				struct histb_vpss_mcdi **state,
				const struct histb_vpss_dei_frame *frame,
				const struct histb_vpss_field fields[4],
				dma_addr_t output,
				enum histb_vpss_mcdi_pass pass);

/* V4L2 M2M / VB2 / controls / ioctls frontend (histb-vpss-m2m.c). */
extern const struct v4l2_m2m_ops histb_vpss_m2m_ops;
extern const struct v4l2_ioctl_ops histb_vpss_m2m_ioctl_ops;
extern const struct v4l2_file_operations histb_vpss_m2m_fops;

#endif /* _HISTB_VPSS_INTERNAL_H */
