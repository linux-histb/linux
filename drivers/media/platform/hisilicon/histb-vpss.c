// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200 / Hi3798MV310 video post-processing subsystem
 *
 * Each SoC uses its own BSP vpss_v4_0 register/channel implementation.
 */

#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "histb-media-smmu.h"
#include "histb-vpss.h"
#include <uapi/linux/histb-vpss.h>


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
#define GK6323_VPSS_MCDI_SINGLE_MAX_WIDTH 960
#define GK6323_VPSS_MCDI_MAX_WIDTH	1920
#define GK6323_VPSS_MCDI_MAX_STRIPS	4
#define GK6323_VPSS_MCDI_OVERLAP	64
#define GK6323_VPSS_SPLIT_NODE_ID_BASE	100
#define GK6323_VPSS_STT_NODE_STRIDE	0x2520U
#define GK6323_VPSS_STT_DB_CNT_OFF	0x2200U
#define GK6323_VPSS_STT_MCNR_BASE	0x2500U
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
#define HISTB_VPSS_CTRL_MCDI_EN		BIT(8)
#define HISTB_VPSS_CTRL_MEDS_EN		BIT(9)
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

	phys_addr_t regs_phys;
	__le32 *node;
	dma_addr_t node_dma;
	size_t node_alloc_size;
	__le32 *zme_coef;
	dma_addr_t zme_coef_dma;
	void *staging_cpu;
	dma_addr_t staging_dma;
	size_t staging_size;

	/* Motion-statistics ring the de-interlacer reads from and writes to. */
	void *dei_st_cpu;
	dma_addr_t dei_st_dma;
	size_t dei_st_size;
	u32 dei_st_seq;

	/* Zeroed 5-bpp MAD input buffer for standalone GK6323 SNR passes. */
	void *snr_mad_cpu;
	dma_addr_t snr_mad_dma;
	size_t snr_mad_size;

	struct histb_media_smmu smmu;
	struct mutex lock;
	struct completion completion;
	u32 irq_state;
	bool clock_enabled;
	bool engine_faulted;
	/* Protected by lock; excludes both internal callers and the video node. */
	bool quiescing;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;
	struct mutex dev_mutex;
};

/* Progressive frame-mode feedback belongs to one M2M stream, not the IP. */
struct histb_vpss_nr {
	void *cpu;
	dma_addr_t dma;
	size_t frame_size;
	size_t mad_size;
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
	u8 db_blockiness;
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

static enum histb_vpss_format histb_vpss_format(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV16:
	case V4L2_PIX_FMT_NV61:
		return HISTB_VPSS_SP422;
	case V4L2_PIX_FMT_YUYV:
		return HISTB_VPSS_PACKED_YUYV;
	case V4L2_PIX_FMT_YVYU:
		return HISTB_VPSS_PACKED_YVYU;
	case V4L2_PIX_FMT_UYVY:
		return HISTB_VPSS_PACKED_UYVY;
	default:
		return HISTB_VPSS_SP420;
	}
}

static bool histb_vpss_vu(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV21 || fourcc == V4L2_PIX_FMT_NV61;
}

static void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg,
					  u32 value);
static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width);

static u32 histb_vpss_int_mask_reg(const struct histb_vpss *vpss)
{
	return vpss->backend->int_mask_reg;
}

static bool histb_vpss_cv200_dma_valid(struct histb_vpss *vpss,
				       dma_addr_t dma, size_t size)
{
	return histb_media_smmu_dma_range_valid(dma, size);
}

static bool histb_vpss_mv310_dma_valid(struct histb_vpss *vpss,
				       dma_addr_t dma, size_t size)
{
	return size && dma <= U32_MAX && size - 1 <= U32_MAX - dma;
}

static bool histb_vpss_dma_valid(struct histb_vpss *vpss,
			       dma_addr_t dma, size_t size)
{
	return vpss->backend->dma_valid(vpss, dma, size);
}

static void histb_vpss_mv310_init(struct histb_vpss *vpss)
{
	/* BSP SetMacCfg: read=15, write=7, arb=1, MID=1, split=256.
	 * cas_mmu_bypass also makes the linked-list fetch use physical DMA.
	 */
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(10) | BIT(8) | BIT(4) | 1,
	       vpss->regs + MV310_VPSS_MST_CTRL);
	writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + MV310_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static void histb_vpss_program_smmu(struct histb_vpss *vpss, bool enable)
{
	if (vpss->backend->mv310) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	if (!enable || !histb_media_smmu_ready(&vpss->smmu)) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_SCB_TTBR);
	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_CB_TTBR);
	writel(lower_32_bits(histb_media_smmu_err_rd_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_RD_ADDR);
	writel(lower_32_bits(histb_media_smmu_err_wr_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_WR_ADDR);
	/* Ensure SMMU tables and fault sinks are visible before enabling SMMU. */
	wmb();
	writel(BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
}

/*
 * GK6323 factory evidence establishes the VPSS register window, the 0x7e
 * interrupt mask and the linear RCH/WCH path.  It does not establish the
 * MV310 outstanding/MST programming, so do not copy those writes here.
 * The existing identity media-SMMU helper is used only for the proven
 * non-secure DMA window; compressed and private allocator contracts remain
 * outside this backend.
 */
static void histb_vpss_gk6323_init(struct histb_vpss *vpss)
{
	/* Match factory vpss_hal_set_clock_en + vpss_hal_set_mac_cfg + vpss_func_cfg_smmu. */
	writel(readl(vpss->regs + GK6323_VPSS_CK_GT_EN) | BIT(31),
	       vpss->regs + GK6323_VPSS_CK_GT_EN);
	writel((readl(vpss->regs + GK6323_VPSS_HARD_CK_GT_EN) & ~BIT(1)) | BIT(0),
	       vpss->regs + GK6323_VPSS_HARD_CK_GT_EN);
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(8) | BIT(4) | 1, vpss->regs + MV310_VPSS_MST_CTRL);
	writel(GK6323_VPSS_MAC_CFG_DEFAULT, vpss->regs + MV310_VPSS_CHN_CFG);
	histb_vpss_program_smmu(vpss, true);
	if (histb_media_smmu_ready(&vpss->smmu)) {
		writel((3 << 16) | BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		writel(readl(vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK) &
		       ~GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
	}
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + vpss->backend->int_mask_reg);
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static void histb_vpss_program_node_smmu(struct histb_vpss *vpss)
{
	u32 bypass = histb_media_smmu_ready(&vpss->smmu) ? 0 : U32_MAX;

	histb_vpss_node_write(vpss, HISTB_VPSS_RCH_BYPASS, bypass);
	histb_vpss_node_write(vpss, HISTB_VPSS_WCH_BYPASS, bypass);
}

/* CV200 VPSS FIR tables: 17 stored phases; hardware mirrors the other 15. */
static const s16 histb_vpss_zme_hl8_up[17][8] = {
	{ 4, -22, 40, 468, 40, -22, 4, 0 },
	{ 3, -18, 26, 468, 54, -26, 5, 0 },
	{ 2, -14, 14, 466, 68, -30, 6, 0 },
	{ 2, -11, 2, 462, 84, -34, 7, 0 },
	{ 1, -7, -9, 457, 100, -38, 8, 0 },
	{ 1, -4, -18, 450, 116, -42, 9, 0 },
	{ 1, -2, -27, 443, 133, -46, 10, 0 },
	{ 0, 2, -35, 434, 151, -50, 10, 0 },
	{ 0, 4, -42, 425, 168, -54, 11, 0 },
	{ 0, 6, -49, 414, 186, -57, 12, 0 },
	{ 0, 8, -54, 401, 204, -60, 13, 0 },
	{ 0, 10, -58, 387, 222, -62, 13, 0 },
	{ 0, 11, -62, 374, 240, -65, 14, 0 },
	{ 0, 12, -65, 359, 258, -66, 14, 0 },
	{ 0, 13, -67, 344, 276, -68, 14, 0 },
	{ 0, 14, -68, 327, 293, -68, 14, 0 },
	{ 0, 14, -68, 310, 310, -68, 14, 0 },
};

static const s16 histb_vpss_zme_hl8_exact[17][8] = {
	{ 0, 0, 0, 511, 0, 0, 0, 0 },
	{ -1, 3, -12, 511, 14, -4, 1, 0 },
	{ -2, 6, -23, 509, 28, -8, 2, 0 },
	{ -2, 9, -33, 503, 44, -12, 3, 0 },
	{ -3, 11, -41, 496, 61, -16, 4, 0 },
	{ -3, 13, -48, 488, 79, -21, 5, -1 },
	{ -3, 14, -54, 477, 98, -25, 7, -2 },
	{ -4, 16, -59, 465, 118, -30, 8, -2 },
	{ -4, 17, -63, 451, 138, -35, 9, -1 },
	{ -4, 18, -66, 437, 158, -39, 10, -2 },
	{ -4, 18, -68, 421, 180, -44, 11, -2 },
	{ -4, 18, -69, 404, 201, -48, 13, -3 },
	{ -4, 18, -70, 386, 222, -52, 14, -2 },
	{ -4, 18, -70, 368, 244, -56, 15, -3 },
	{ -4, 18, -69, 348, 265, -59, 16, -3 },
	{ -4, 18, -67, 329, 286, -63, 16, -3 },
	{ -3, 17, -65, 307, 307, -65, 17, -3 },
};

static const s16 histb_vpss_zme_hl8_mid[17][8] = {
	{ -16, 0, 145, 254, 145, 0, -16, 0 },
	{ -16, -2, 140, 253, 151, 3, -17, 0 },
	{ -15, -5, 135, 253, 157, 5, -18, 0 },
	{ -14, -7, 129, 252, 162, 8, -18, 0 },
	{ -13, -9, 123, 252, 167, 11, -19, 0 },
	{ -13, -11, 118, 250, 172, 15, -19, 0 },
	{ -12, -12, 112, 250, 177, 18, -20, -1 },
	{ -11, -14, 107, 247, 183, 21, -20, -1 },
	{ -10, -15, 101, 245, 188, 25, -21, -1 },
	{ -9, -16, 96, 243, 192, 29, -21, -2 },
	{ -8, -18, 90, 242, 197, 33, -22, -2 },
	{ -8, -19, 85, 239, 202, 37, -22, -2 },
	{ -7, -19, 80, 236, 206, 41, -22, -3 },
	{ -7, -20, 75, 233, 210, 46, -22, -3 },
	{ -6, -21, 69, 230, 215, 50, -22, -3 },
	{ -5, -21, 65, 226, 219, 55, -22, -5 },
	{ -5, -21, 60, 222, 222, 60, -21, -5 },
};

static const s16 histb_vpss_zme_hl8_low[17][8] = {
	{ -18, 18, 144, 226, 144, 19, -17, -4 },
	{ -17, 16, 139, 226, 148, 21, -17, -4 },
	{ -17, 13, 135, 227, 153, 24, -18, -5 },
	{ -17, 11, 131, 226, 157, 27, -18, -5 },
	{ -17, 9, 126, 225, 161, 30, -17, -5 },
	{ -16, 6, 122, 225, 165, 33, -17, -6 },
	{ -16, 4, 118, 224, 169, 37, -17, -7 },
	{ -16, 2, 113, 224, 173, 40, -17, -7 },
	{ -15, 0, 109, 222, 177, 43, -17, -7 },
	{ -15, -1, 104, 220, 181, 47, -16, -8 },
	{ -14, -3, 100, 218, 185, 51, -16, -9 },
	{ -14, -5, 96, 217, 188, 54, -15, -9 },
	{ -14, -6, 91, 214, 192, 58, -14, -9 },
	{ -13, -7, 87, 212, 195, 62, -14, -10 },
	{ -13, -9, 83, 210, 198, 66, -13, -10 },
	{ -12, -10, 79, 207, 201, 70, -12, -11 },
	{ -12, -11, 74, 205, 205, 74, -11, -12 },
};

static const s16 histb_vpss_zme_4t_exact[17][4] = {
	{ 0, 511, 0, 0 }, { -19, 511, 21, -1 },
	{ -37, 509, 42, -2 }, { -51, 504, 64, -5 },
	{ -64, 499, 86, -9 }, { -74, 492, 108, -14 },
	{ -82, 484, 129, -19 }, { -89, 474, 152, -25 },
	{ -94, 463, 174, -31 }, { -97, 451, 196, -38 },
	{ -98, 438, 217, -45 }, { -98, 424, 238, -52 },
	{ -98, 409, 260, -59 }, { -95, 392, 280, -65 },
	{ -92, 376, 300, -72 }, { -88, 358, 320, -78 },
	{ -83, 339, 339, -83 },
};

static const s16 histb_vpss_zme_4t_mid[17][4] = {
	{ 103, 335, 103, -29 },
	{ 92, 335, 112, -27 },
	{ 84, 335, 121, -28 },
	{ 75, 334, 131, -28 },
	{ 67, 332, 141, -28 },
	{ 59, 329, 152, -28 },
	{ 51, 326, 162, -27 },
	{ 43, 323, 173, -27 },
	{ 36, 319, 183, -26 },
	{ 30, 313, 194, -25 },
	{ 23, 308, 204, -23 },
	{ 17, 301, 215, -21 },
	{ 12, 295, 225, -20 },
	{ 6, 288, 235, -17 },
	{ 2, 280, 244, -14 },
	{ -3, 271, 254, -10 },
	{ -7, 263, 263, -7 },
};

static const s16 histb_vpss_zme_4t_low[17][4] = {
	{ 120, 281, 120, -9 }, { 113, 281, 127, -9 },
	{ 106, 280, 134, -8 }, { 99, 279, 141, -7 },
	{ 92, 277, 148, -5 }, { 85, 275, 156, -4 },
	{ 79, 273, 162, -2 }, { 72, 270, 170, 0 },
	{ 66, 267, 177, 2 }, { 61, 263, 184, 4 },
	{ 56, 259, 191, 6 }, { 50, 255, 198, 9 },
	{ 44, 251, 205, 12 }, { 40, 246, 211, 15 },
	{ 34, 241, 218, 19 }, { 31, 235, 224, 22 },
	{ 26, 230, 230, 26 },
};

static u32 histb_vpss_node_read(struct histb_vpss *vpss, u32 reg)
{
	return le32_to_cpu(vpss->node[reg / sizeof(*vpss->node)]);
}

static void histb_vpss_dump_state(struct histb_vpss *vpss, const char *tag)
{
	static const u32 words[] = {
		HISTB_VPSS_CTRL, HISTB_VPSS_CTRL2, HISTB_VPSS_CTRL3,
		HISTB_VPSS_REFSIZE, HISTB_VPSS_IMG_SIZE,
		HISTB_VPSS_VHD0CROP_POS, HISTB_VPSS_VHD0CROP_SIZE,
		HISTB_VPSS_VHD0LBA_DSIZE, HISTB_VPSS_VHD0LBA_VFPOS,
		HISTB_VPSS_VHD0LBA_BK,
		HISTB_VPSS_STT_W_ADDR, HISTB_VPSS_ST_RD_ADDR,
		HISTB_VPSS_ST_WR_ADDR, HISTB_VPSS_ST_STRIDE,
		HISTB_VPSS_NEXT, HISTB_VPSS_START, HISTB_VPSS_INT_STATE,
		HISTB_VPSS_RAW_INT, HISTB_VPSS_PFCNT, HISTB_VPSS_MACCFG,
		HISTB_VPSS_TIMEOUT, HISTB_VPSS_FTCONFIG, HISTB_VPSS_EOF_CNT,
		HISTB_VPSS_BUSCTRL, HISTB_VPSS_DIECTRL, HISTB_VPSS_DIESTA,
		HISTB_VPSS_DEI_ADDR, HISTB_VPSS_MISC, HISTB_VPSS_INT_MASK,
		HISTB_VPSS_OUTPUT_CTRL, HISTB_VPSS_OUTPUT_SIZE,
		HISTB_VPSS_RCH_BYPASS, HISTB_VPSS_WCH_BYPASS,
		HISTB_VPSS_SMMU_CTRL, HISTB_VPSS_SMMU_SCB_TTBR,
		HISTB_VPSS_SMMU_CB_TTBR, HISTB_VPSS_SMMU_ERR_RD_ADDR,
		HISTB_VPSS_SMMU_ERR_WR_ADDR,
	};
	unsigned int i, q;

	if (vpss->backend->gk6323)
		dev_err(vpss->dev,
			"gk node=%pad ctrl=%#x ctrl3=%#x crop=%#x/%#x cf_y=%#x cf_c=%#x out_y=%#x out_c=%#x zme=%#x hsp=%#x vsp=%#x vsr=%#x next=%#x\n",
			&vpss->node_dma,
			histb_vpss_node_read(vpss, HISTB_VPSS_CTRL),
			histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3),
			histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_POS),
			histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_SIZE),
			histb_vpss_node_read(vpss, MV310_VPSS_CF_Y),
			histb_vpss_node_read(vpss, MV310_VPSS_CF_C),
			histb_vpss_node_read(vpss, MV310_VPSS_OUT_Y),
			histb_vpss_node_read(vpss, MV310_VPSS_OUT_C),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_ADDR),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_HSP),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_VSP),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_VSR),
			histb_vpss_node_read(vpss, HISTB_VPSS_NEXT));
	dev_err(vpss->dev, "vpss[%s] state:\n", tag);
	for (i = 0; i < ARRAY_SIZE(words); i++)
		dev_err(vpss->dev, "vpss[%s] r[%03x]=%08x\n", tag,
			words[i], readl(vpss->regs + words[i]));
	for (q = 0x4000; q < 0x4100; q += 16)
		dev_err(vpss->dev, "vpss[%s] dbg[%04x]=%08x %08x %08x %08x\n",
			tag, q, readl(vpss->regs + q), readl(vpss->regs + q + 4),
			readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
}

static __le32 *histb_vpss_node_slot(struct histb_vpss *vpss, unsigned int slot)
{
	return (__le32 *)((u8 *)vpss->node + slot * HISTB_VPSS_NODE_SIZE);
}

static dma_addr_t histb_vpss_node_slot_dma(const struct histb_vpss *vpss,
					   unsigned int slot)
{
	return vpss->node_dma + slot * HISTB_VPSS_NODE_SIZE;
}

static void histb_vpss_node_slot_write(struct histb_vpss *vpss,
				       unsigned int slot, u32 reg, u32 value)
{
	__le32 *node = histb_vpss_node_slot(vpss, slot);

	node[reg / sizeof(*node)] = cpu_to_le32(value);
}

static void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg,
				  u32 value)
{
	vpss->node[reg / sizeof(*vpss->node)] = cpu_to_le32(value);
}

static u32 histb_vpss_pack_10bit(s16 c0, s16 c1, s16 c2)
{
	return ((u16)c0 & GENMASK(9, 0)) |
	       (((u16)c1 & GENMASK(9, 0)) << 10) |
	       (((u16)c2 & GENMASK(9, 0)) << 20);
}

static u32 histb_vpss_pack_16bit(s16 c0, s16 c1)
{
	return (u16)c0 | (u32)(u16)c1 << 16;
}

static void histb_vpss_load_zme_hl8(struct histb_vpss *vpss, u32 offset,
				     const s16 coef[17][8])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 3] =
			cpu_to_le32(histb_vpss_pack_10bit(c[0], c[1], c[2]));
		dst[phase * 3 + 1] =
			cpu_to_le32(histb_vpss_pack_10bit(c[3], c[4], c[5]));
		dst[phase * 3 + 2] =
			cpu_to_le32(histb_vpss_pack_10bit(c[6], c[7], 0));
	}
}

static void histb_vpss_load_zme_4t(struct histb_vpss *vpss, u32 offset,
				    const s16 coef[17][4])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 2] = cpu_to_le32(histb_vpss_pack_16bit(c[0], c[1]));
		dst[phase * 2 + 1] =
			cpu_to_le32(histb_vpss_pack_16bit(c[2], c[3]));
	}
}

static void histb_vpss_load_zme_coefficients(struct histb_vpss *vpss)
{
	memset(vpss->zme_coef, 0, HISTB_VPSS_ZME_COEF_SIZE);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_UP_OFFSET,
				 histb_vpss_zme_hl8_up);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_EXACT_OFFSET,
				 histb_vpss_zme_hl8_exact);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_MID_OFFSET,
				 histb_vpss_zme_hl8_mid);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_LOW_OFFSET,
				 histb_vpss_zme_hl8_low);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_EXACT_OFFSET,
				histb_vpss_zme_4t_exact);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_MID_OFFSET,
				histb_vpss_zme_4t_mid);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_LOW_OFFSET,
				histb_vpss_zme_4t_low);
}

static u32 histb_vpss_zme_hl8_offset(u32 input, u32 output)
{
	if (output > input)
		return HISTB_VPSS_ZME_HL_UP_OFFSET;
	if (output == input)
		return HISTB_VPSS_ZME_HL_EXACT_OFFSET;
	if ((u64)output * 2 >= input)
		return HISTB_VPSS_ZME_HL_MID_OFFSET;

	return HISTB_VPSS_ZME_HL_LOW_OFFSET;
}

static u32 histb_vpss_zme_4t_offset(u32 input, u32 output)
{
	if (output == input)
		return HISTB_VPSS_ZME_4T_EXACT_OFFSET;
	if (output > input || (u64)output * 2 >= input)
		return HISTB_VPSS_ZME_4T_MID_OFFSET;

	return HISTB_VPSS_ZME_4T_LOW_OFFSET;
}

/*
 * The BSP's VPSS_HAL_SetPortCfg() runs VHD0 through the ZME for every port,
 * including a 1:1 de-interlace output.  For a 1:1 conversion the vendor PQ
 * algorithm enables the four scaler channels but puts every FIR in copy
 * mode: bZmeMdHL/HC/VL/VC are all false when the ratios are exactly 1.0 and
 * the phase is zero.  Enabling the FIRs here exposes their vertical lead-in
 * at the top of every bottom-field result.  Program the vendor copy path and
 * the full-frame crop/LBA window.
 */
static void histb_vpss_config_dei_port(struct histb_vpss *vpss, u32 in_width,
				       u32 in_height, u32 out_width, u32 out_height)
{
	u32 hratio = div_u64((u64)in_width * HISTB_VPSS_ZME_H_RATIO_PRECISION, out_width);
	u32 vratio = div_u64((u64)in_height * HISTB_VPSS_ZME_V_RATIO_PRECISION, out_height);
	u32 hl_offset = histb_vpss_zme_hl8_offset(in_width, out_width);
	u32 vc_offset = histb_vpss_zme_4t_offset(in_height, out_height);
	u32 hc_offset = histb_vpss_zme_4t_offset(in_width, out_width);
	u32 ctrl3 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3);

	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_ZME_HSP));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hl_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
			      HISTB_VPSS_ZME_H_LUMA_EN |
			      HISTB_VPSS_ZME_H_CHROMA_EN | hratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
			      HISTB_VPSS_ZME_V_LUMA_EN |
			      HISTB_VPSS_ZME_V_CHROMA_EN |
			      HISTB_VPSS_ZME_FMT_420_IN |
			      HISTB_VPSS_ZME_FMT_420_OUT);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);

	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
			      (in_height - 1) << 16 | (in_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3,
			      ctrl3 | HISTB_VPSS_CTRL3_ZME_EN |
			      HISTB_VPSS_CTRL3_VHD0_CROP_EN |
			      HISTB_VPSS_CTRL3_VHD0_LBA_EN);
}

static int histb_vpss_gk6323_wait_version(struct histb_vpss *vpss, u32 expected)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(vpss->regs + GK6323_VPSS_VERSION, val,
				 val == expected, 10, 2000);
	if (ret)
		dev_warn(vpss->dev,
			 "VPSS version poll timed out (expected %#x, got %#x)\n",
			 expected, val);
	return ret;
}

/* PERI_CRG60.vpss_srst_req also resets the VPSS DMA engines. */
static int histb_vpss_reset(struct histb_vpss *vpss)
{
	int ret;

	disable_irq(vpss->irq);
	writel(0, vpss->regs + histb_vpss_int_mask_reg(vpss));
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323) {
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	}
	ret = reset_control_assert(vpss->reset);
	if (ret)
		goto stop_clock;
	if (vpss->backend->gk6323) {
		udelay(10);
		ret = histb_vpss_gk6323_wait_version(vpss, 0);
		if (ret)
			goto stop_clock;
	} else {
		udelay(1);
	}
	ret = reset_control_deassert(vpss->reset);
	if (ret)
		goto stop_clock;
	if (vpss->backend->gk6323) {
		udelay(10);
		ret = histb_vpss_gk6323_wait_version(vpss, GK6323_VPSS_VERSION_ACTIVE);
		if (ret)
			goto stop_clock;
	} else {
		udelay(1);
	}
	vpss->backend->init(vpss);
	goto enable_irq;

stop_clock:
	/* Do not let a failed reset leave DMA running on returned surfaces. */
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
	vpss->engine_faulted = true;
	return ret;

enable_irq:
	enable_irq(vpss->irq);
	return ret;
}

static irqreturn_t histb_vpss_irq(int irq, void *data)
{
	struct histb_vpss *vpss = data;
	u32 state, smmu_ns = 0;

	state = readl(vpss->regs + HISTB_VPSS_INT_STATE) &
		vpss->backend->int_all;
	if (vpss->backend->gk6323)
		smmu_ns = readl(vpss->regs + GK6323_VPSS_SMMU_INTNS) &
			  GK6323_VPSS_SMMU_INTNS_ALL;
	if (!state && !smmu_ns)
		return IRQ_NONE;

	if (state)
		writel(state, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (smmu_ns) {
		dev_err_ratelimited(vpss->dev,
				    "GK6323 VPSS SMMU NS fault=%#x rd=%#x wr=%#x ptw=%#x\n",
				    smmu_ns,
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_RD_NS),
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_WR_NS),
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_PTW_NS));
		writel(smmu_ns, vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		state |= vpss->backend->int_error;
	}
	vpss->irq_state |= state;
	if (state & (vpss->backend->int_done | vpss->backend->int_error))
		complete(&vpss->completion);

	return IRQ_HANDLED;
}

static size_t histb_vpss_output_stride(const struct histb_vpss_frame *frame)
{
	if (frame->output_ten_bit)
		return ALIGN(DIV_ROUND_UP((size_t)frame->width, 4) * 5, 64);

	return ALIGN(frame->width, 64);
}

static int histb_vpss_output_size(const struct histb_vpss_frame *frame,
				 size_t *size)
{
	size_t rows = frame->height;

	if (!frame->output_packed_yuv &&
	    check_add_overflow(rows, (size_t)frame->height / 2, &rows))
		return -EOVERFLOW;
	if (check_mul_overflow((size_t)frame->output_stride, rows, size))
		return -EOVERFLOW;

	return 0;
}

/*
 * CV200's Main10 tile surface is two NV12-sized regions: the high eight
 * bits, followed by the packed low two bits.  Keep the arithmetic here in
 * one place so the node builder and its caller agree on the addresses of the
 * low-bit planes, and so a malformed frame cannot wrap an address register.
 */
static int histb_vpss_input_size(const struct histb_vpss_frame *frame,
				 size_t *size)
{
	u32 input_height = frame->input_height ?: frame->height;
	u32 aligned_height;
	size_t high;
	size_t low;

	if (!frame->input_height_align)
		return -EINVAL;
	if (frame->input_ten_bit && frame->input_stride % 4)
		return -EINVAL;

	aligned_height = ALIGN(input_height, frame->input_height_align);
	if (check_mul_overflow((size_t)frame->input_stride, aligned_height,
			       &high))
		return -EOVERFLOW;
	if (check_mul_overflow(high, 3, &high))
		return -EOVERFLOW;
	high /= 2;
	if (!frame->input_ten_bit) {
		*size = high;
		return 0;
	}

	if (check_mul_overflow((size_t)frame->input_stride / 4,
			       aligned_height, &low))
		return -EOVERFLOW;
	if (check_mul_overflow(low, 3, &low))
		return -EOVERFLOW;
	low /= 2;
	if (check_add_overflow(high, low, size))
		return -EOVERFLOW;

	return 0;
}

static int histb_vpss_prepare_staging(struct histb_vpss *vpss,
				      const struct histb_vpss_frame *frame)
{
	size_t stride = histb_vpss_output_stride(frame);
	size_t size;

	if (check_mul_overflow(stride, (size_t)frame->height * 3 / 2, &size))
		return -EOVERFLOW;
	if (vpss->staging_cpu && vpss->staging_size >= size)
		return 0;

	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	vpss->staging_cpu = dma_alloc_noncoherent(vpss->dev, size,
						  &vpss->staging_dma,
						     DMA_FROM_DEVICE, GFP_KERNEL);
	if (!vpss->staging_cpu) {
		vpss->staging_size = 0;
		return -ENOMEM;
	}
	vpss->staging_size = size;
	if (!histb_vpss_dma_valid(vpss, vpss->staging_dma, size)) {
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
		vpss->staging_cpu = NULL;
		vpss->staging_size = 0;
		return -ERANGE;
	}

	return 0;
}

/*
 * The de-interlacer keeps per-field motion statistics in DDR: it reads the
 * previous field's block through VPSS_STRADDR and writes the current one to
 * VPSS_STWADDR, at VPSS_STSTRIDE.  The vendor sizes one block as
 * ((width + 3) / 4 * 2) rounded up to 16 and then to the 64-byte Y stride,
 * times half the woven frame height, and rotates three of them
 * (vpss_sttinf.c: VPSS_STTINFO_CalDieBufSize / VPSS_STTINFO_DieInit).
 *
 * The BSP halves the woven-frame height, leaving stride * field_height
 * bytes per motion-statistics slot.
 */
static u32 histb_vpss_dei_st_stride(u32 width)
{
	return ALIGN(((width + 3) / 4 * 2 + 15) / 16 * 16, 64);
}

static int histb_vpss_prepare_dei_st(struct histb_vpss *vpss, u32 width,
				     u32 field_height)
{
	size_t slot = (size_t)histb_vpss_dei_st_stride(width) * field_height;
	size_t size = slot * HISTB_VPSS_DEI_ST_SLOTS + HISTB_VPSS_STT_W_SIZE;

	if (!slot)
		return -EINVAL;
	if (vpss->dei_st_cpu && vpss->dei_st_size >= size)
		return 0;

	if (vpss->dei_st_cpu)
		dma_free_coherent(vpss->dev, vpss->dei_st_size,
				  vpss->dei_st_cpu, vpss->dei_st_dma);
	vpss->dei_st_cpu = dma_alloc_coherent(vpss->dev, size,
					      &vpss->dei_st_dma, GFP_KERNEL);
	if (!vpss->dei_st_cpu) {
		vpss->dei_st_size = 0;
		return -ENOMEM;
	}
	vpss->dei_st_size = size;
	vpss->dei_st_seq = 0;
	memset(vpss->dei_st_cpu, 0, size);
	if (!histb_vpss_dma_valid(vpss, vpss->dei_st_dma, size)) {
		dma_free_coherent(vpss->dev, size, vpss->dei_st_cpu,
				  vpss->dei_st_dma);
		vpss->dei_st_cpu = NULL;
		vpss->dei_st_size = 0;
		return -ERANGE;
	}

	return 0;
}

static __le64 histb_vpss_unpack_group(const u8 *src)
{
	u8 lsb[4];
	u8 msb[4];
	u64 packed;

	lsb[0] = src[0];
	msb[0] = src[1] & 3;
	lsb[1] = (src[1] >> 2) | ((src[2] & 3) << 6);
	msb[1] = (src[2] >> 2) & 3;
	lsb[2] = (src[2] >> 4) | ((src[3] & 0xf) << 4);
	msb[2] = (src[3] >> 4) & 3;
	lsb[3] = (src[3] >> 6) | ((src[4] & 0x3f) << 2);
	msb[3] = src[4] >> 6;

	packed = ((u64)(lsb[0] | (msb[0] << 8)) << 6) |
		 ((u64)(lsb[1] | (msb[1] << 8)) << 22) |
		 ((u64)(lsb[2] | (msb[2] << 8)) << 38) |
		 ((u64)(lsb[3] | (msb[3] << 8)) << 54);

	return cpu_to_le64(packed);
}

static void histb_vpss_unpack_p010(struct histb_vpss *vpss,
				   const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 packed_stride = histb_vpss_output_stride(frame);
	u32 plane, row, column;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *src_row = src + src_base + row * packed_stride;
			u8 *dst_row = dst + dst_base + row * frame->output_stride;

			for (column = 0; column < frame->width; column += 4)
				put_unaligned(histb_vpss_unpack_group(
						      src_row + column * 5 / 4),
					      (__le64 *)(dst_row + column * 2));
		}
	}
}

static void histb_vpss_copy_nv12(struct histb_vpss *vpss,
				 const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 source_stride = histb_vpss_output_stride(frame);
	u32 plane, row;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? source_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++)
			memcpy(dst + dst_base + row * frame->output_stride,
			       src + src_base + row * source_stride,
			       frame->width);
	}
}

/* MV310 VPSS ZME FIR tables: LH6/LV4/CH4/CV4, unity = 64, 17 mirrored phases. */
static const s16 histb_vpss_mv310_hcoef[6][17][6] = {
	{
		{ -4, 7, 56, 7, -4, 2 },
		{ -4, 6, 56, 9, -5, 2 },
		{ -3, 4, 55, 11, -5, 2 },
		{ -3, 3, 55, 13, -6, 2 },
		{ -2, 1, 55, 14, -6, 2 },
		{ -2, 0, 54, 16, -6, 2 },
		{ -1, -1, 53, 18, -7, 2 },
		{ -1, -2, 52, 20, -7, 2 },
		{ -1, -3, 51, 22, -7, 2 },
		{ 0, -4, 50, 24, -8, 2 },
		{ 0, -5, 49, 26, -8, 2 },
		{ 0, -6, 48, 28, -8, 2 },
		{ 1, -6, 45, 30, -8, 2 },
		{ 1, -7, 44, 32, -8, 2 },
		{ 1, -7, 42, 34, -8, 2 },
		{ 1, -8, 41, 36, -8, 2 },
		{ 2, -8, 38, 38, -8, 2 },
	},
	{
		{ 0, 0, 63, 1, 0, 0 },
		{ 0, -2, 63, 3, 0, 0 },
		{ 1, -3, 63, 4, -1, 0 },
		{ 1, -4, 62, 6, -1, 0 },
		{ 1, -5, 62, 8, -2, 0 },
		{ 1, -6, 61, 10, -2, 0 },
		{ 2, -7, 60, 12, -3, 0 },
		{ 2, -7, 58, 15, -4, 0 },
		{ 2, -8, 56, 17, -4, 1 },
		{ 2, -8, 54, 20, -5, 1 },
		{ 2, -8, 52, 22, -5, 1 },
		{ 2, -9, 51, 25, -6, 1 },
		{ 2, -9, 48, 28, -6, 1 },
		{ 2, -9, 47, 30, -7, 1 },
		{ 2, -8, 43, 33, -7, 1 },
		{ 2, -8, 41, 36, -8, 1 },
		{ 2, -8, 38, 38, -8, 2 },
	},
	{
		{ -4, 9, 53, 9, -4, 1 },
		{ -4, 8, 52, 11, -4, 1 },
		{ -4, 7, 52, 13, -5, 1 },
		{ -3, 5, 52, 14, -5, 1 },
		{ -3, 4, 51, 16, -5, 1 },
		{ -3, 3, 51, 18, -6, 1 },
		{ -2, 2, 49, 20, -6, 1 },
		{ -2, 1, 49, 21, -6, 1 },
		{ -2, 0, 48, 23, -6, 1 },
		{ -1, -1, 46, 25, -6, 1 },
		{ -1, -2, 45, 27, -6, 1 },
		{ -1, -3, 45, 28, -6, 1 },
		{ -1, -3, 43, 30, -6, 1 },
		{ 0, -4, 41, 32, -6, 1 },
		{ 0, -4, 39, 34, -6, 1 },
		{ 0, -4, 38, 36, -6, 0 },
		{ 0, -5, 37, 37, -5, 0 },
	},
	{
		{ -4, 13, 46, 13, -4, 0 },
		{ -4, 12, 46, 14, -4, 0 },
		{ -4, 11, 45, 16, -4, 0 },
		{ -3, 9, 45, 17, -4, 0 },
		{ -3, 8, 45, 18, -4, 0 },
		{ -3, 7, 44, 20, -4, 0 },
		{ -3, 6, 44, 21, -4, 0 },
		{ -3, 5, 44, 22, -4, 0 },
		{ -3, 4, 43, 24, -4, 0 },
		{ -2, 3, 42, 25, -4, 0 },
		{ -2, 2, 41, 27, -4, 0 },
		{ -2, 2, 39, 28, -3, 0 },
		{ -2, 1, 39, 29, -3, 0 },
		{ -2, 0, 39, 31, -3, -1 },
		{ -1, 0, 36, 32, -2, -1 },
		{ -1, -1, 36, 33, -2, -1 },
		{ -1, -2, 35, 35, -2, -1 },
	},
	{
		{ -2, 15, 39, 15, -2, -1 },
		{ -3, 15, 38, 17, -2, -1 },
		{ -3, 14, 38, 18, -2, -1 },
		{ -3, 13, 38, 19, -2, -1 },
		{ -3, 13, 37, 20, -2, -1 },
		{ -3, 12, 36, 21, -1, -1 },
		{ -3, 11, 36, 22, -1, -1 },
		{ -3, 10, 36, 23, -1, -1 },
		{ -3, 9, 36, 24, -1, -1 },
		{ -3, 8, 36, 25, 0, -2 },
		{ -3, 8, 35, 26, 0, -2 },
		{ -3, 7, 34, 27, 1, -2 },
		{ -3, 6, 34, 28, 1, -2 },
		{ -3, 5, 33, 29, 2, -2 },
		{ -3, 5, 33, 29, 2, -2 },
		{ -2, 4, 31, 30, 3, -2 },
		{ -2, 3, 31, 31, 3, -2 },
	},
	{
		{ -1, 17, 33, 17, -1, -1 },
		{ -1, 16, 33, 17, 0, -1 },
		{ -1, 15, 33, 18, 0, -1 },
		{ -1, 15, 32, 19, 0, -1 },
		{ -1, 14, 32, 19, 1, -1 },
		{ -2, 13, 32, 21, 1, -1 },
		{ -2, 13, 32, 22, 1, -2 },
		{ -2, 12, 32, 22, 2, -2 },
		{ -2, 11, 32, 23, 2, -2 },
		{ -2, 11, 31, 24, 2, -2 },
		{ -2, 10, 31, 24, 3, -2 },
		{ -2, 9, 31, 25, 3, -2 },
		{ -2, 8, 30, 26, 4, -2 },
		{ -2, 8, 30, 26, 4, -2 },
		{ -2, 7, 29, 27, 5, -2 },
		{ -2, 7, 28, 28, 5, -2 },
		{ -2, 6, 28, 28, 6, -2 },
	},
};

static const s16 histb_vpss_mv310_vcoef[3][17][4] = {
	{
		{ 0, 63, 1, 0 },
		{ -2, 63, 3, 0 },
		{ -4, 63, 5, 0 },
		{ -6, 63, 8, -1 },
		{ -8, 62, 11, -1 },
		{ -9, 62, 13, -2 },
		{ -10, 60, 16, -2 },
		{ -11, 59, 19, -3 },
		{ -12, 58, 22, -4 },
		{ -12, 57, 24, -5 },
		{ -12, 55, 27, -6 },
		{ -12, 52, 30, -6 },
		{ -12, 51, 32, -7 },
		{ -12, 49, 35, -8 },
		{ -12, 47, 38, -9 },
		{ -11, 45, 40, -10 },
		{ -10, 42, 42, -10 },
	},
	{
		{ 12, 44, 12, -4 },
		{ 11, 44, 13, -4 },
		{ 10, 44, 15, -5 },
		{ 9, 44, 16, -5 },
		{ 8, 43, 18, -5 },
		{ 7, 43, 19, -5 },
		{ 6, 42, 21, -5 },
		{ 5, 42, 22, -5 },
		{ 4, 41, 23, -4 },
		{ 3, 40, 25, -4 },
		{ 2, 40, 26, -4 },
		{ 1, 39, 28, -4 },
		{ 0, 39, 29, -4 },
		{ 0, 37, 30, -3 },
		{ -1, 36, 32, -3 },
		{ -1, 34, 33, -2 },
		{ -2, 34, 34, -2 },
	},
	{
		{ 15, 36, 15, -2 },
		{ 14, 36, 16, -2 },
		{ 13, 36, 17, -2 },
		{ 12, 36, 18, -2 },
		{ 11, 36, 19, -2 },
		{ 10, 35, 20, -1 },
		{ 9, 35, 21, -1 },
		{ 9, 35, 21, -1 },
		{ 8, 35, 22, -1 },
		{ 7, 34, 23, 0 },
		{ 6, 34, 24, 0 },
		{ 6, 33, 25, 0 },
		{ 5, 32, 26, 1 },
		{ 4, 32, 27, 1 },
		{ 4, 30, 28, 2 },
		{ 3, 30, 29, 2 },
		{ 3, 29, 29, 3 },
	},
};

static void histb_vpss_mv310_load_coefficients(struct histb_vpss *vpss)
{
	unsigned int table, phase, tap;

	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_hcoef); table++) {
		__le32 *dst = (void *)vpss->zme_coef + table * 0x100;

		for (phase = 0; phase < 17; phase++)
			for (tap = 0; tap < 6; tap += 2)
				*dst++ = cpu_to_le32(histb_vpss_pack_16bit(
					histb_vpss_mv310_hcoef[table][phase][tap],
					histb_vpss_mv310_hcoef[table][phase][tap + 1]));
	}
	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_vcoef); table++)
		histb_vpss_load_zme_4t(vpss, 0x600 + table * 0x100,
				     histb_vpss_mv310_vcoef[table]);
}

static u32 histb_vpss_mv310_hcoef_offset(u32 in, u32 out)
{
	if (out > in)
		return 0;
	if (out == in)
		return 0x100;
	if (out * 4 >= in * 3)
		return 0x200;
	if (out * 2 >= in)
		return 0x300;
	if (out * 3 >= in)
		return 0x400;
	return 0x500;
}

static u32 histb_vpss_mv310_vcoef_offset(u32 in, u32 out)
{
	return 0x600 + (out == in ? 0 : out * 2 >= in ? 1 : 2) * 0x100;
}

static void histb_vpss_mv310_build_node(struct histb_vpss *vpss,
				     const struct histb_vpss_frame *frame,
				     dma_addr_t output, u32 stride)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	bool tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	bool scale = iw != frame->width || ih != frame->height;
	u32 cf = BIT(31) | BIT(28) | BIT(27) | BIT(26) | BIT(23);
	u32 out = BIT(31) | BIT(29);
	u32 ctrl = BIT(3);

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (iw > 1920 || frame->output_ten_bit)
		ctrl |= BIT(20);
	if (tile)
		cf |= BIT(4);
	/* BSP 10->8 tiled conversion reads the high-eight-bit surface. */
	if (frame->input_ten_bit && (frame->output_ten_bit || !tile))
		cf |= BIT(12);
	if (frame->output_ten_bit)
		out |= BIT(8);
	if (frame->input_nv21)
		out |= BIT(16);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE, (ih - 1) << 16 | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma + frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + frame->input_c_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      frame->input_c_stride << 16 | frame->input_stride);
	if (frame->input_ten_bit && tile && frame->output_ten_bit) {
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_Y,
			lower_32_bits(frame->input_dma + frame->input_low_y_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_C,
			lower_32_bits(frame->input_dma + frame->input_low_c_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_STRIDE,
			frame->input_low_stride << 16 | frame->input_low_stride);
	}
	if (scale) {
		u32 hcoef = histb_vpss_mv310_hcoef_offset(iw, frame->width);
		u32 vcoef = histb_vpss_mv310_vcoef_offset(ih, frame->height);
		u32 ccoef = histb_vpss_mv310_vcoef_offset(iw, frame->width);

		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, BIT(3) | BIT(17));
		histb_vpss_node_write(vpss, 0x688, (ih - 1) << 16 | (iw - 1));
		histb_vpss_node_write(vpss, 0x18,
			(frame->height - 1) << 16 | (frame->width - 1));
		histb_vpss_node_write(vpss, 0x3c,
			lower_32_bits(vpss->node_dma + 0x2000));
		histb_vpss_node_write(vpss, 0x1c,
			lower_32_bits(vpss->zme_coef_dma + hcoef));
		histb_vpss_node_write(vpss, 0x20,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x24,
			lower_32_bits(vpss->zme_coef_dma + ccoef));
		histb_vpss_node_write(vpss, 0x28,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x2000, BIT(31) | BIT(30) |
			BIT(26) | BIT(25) | div_u64((u64)iw << 20, frame->width));
		histb_vpss_node_write(vpss, 0x200c, BIT(31) | BIT(30) |
			BIT(24) | BIT(23) | BIT(21));
		histb_vpss_node_write(vpss, 0x2010,
			div_u64((u64)ih << 12, frame->height));
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, out);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y, lower_32_bits(output));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output + stride * frame->height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE, stride << 16 | stride);
}

static bool histb_vpss_mv310_plane_valid(const struct histb_vpss_frame *frame,
				       u32 offset, u32 stride, u32 rows)
{
	u64 end = (u64)offset + (u64)stride * rows;

	return !(offset & 15) && end <= frame->input_size;
}

static void histb_vpss_mv310_unpack_nv12(struct histb_vpss *vpss,
				       const struct histb_vpss_frame *frame,
				       u32 packed_stride)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 plane, row, x;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *s = src + src_base + row * packed_stride;
			u8 *d = dst + dst_base + row * frame->output_stride;

			for (x = 0; x < frame->width; x += 4, s += 5, d += 4) {
				d[0] = (s[0] >> 2) | (s[1] << 6);
				d[1] = (s[1] >> 4) | (s[2] << 4);
				d[2] = (s[2] >> 6) | (s[3] << 2);
				d[3] = s[4];
			}
		}
	}
}

static int histb_vpss_mv310_detile(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame)
{
	struct histb_vpss_frame packed_frame;
	const struct histb_vpss_frame *hwframe = frame;
	dma_addr_t output;
	unsigned long timeout;
	u32 iw, ih, rows, crows, stride, min_stride;
	size_t required_output_size;
	bool tile, direct, downconvert;
	int ret;

	if (!frame || !frame->width || !frame->height || !frame->input_size)
		return -EINVAL;
	if (frame->input_layout != HISTB_VPSS_INPUT_MV310_TILE &&
	    frame->input_layout != HISTB_VPSS_INPUT_MV310_LINEAR)
		return -EINVAL;
	if (frame->input_packed_yuv || frame->output_packed_yuv ||
	    frame->output_packed_ten_bit ||
	    frame->output_nv21)
		return -EOPNOTSUPP;
	tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	downconvert = !tile && frame->input_ten_bit && !frame->output_ten_bit;
	iw = frame->input_width ?: frame->width;
	ih = frame->input_height ?: frame->height;
	if (iw < 32 || ih < 16 || iw > 4096 || ih > 2304 ||
	    frame->width < 32 || frame->height < 8 ||
	    frame->width > 4096 || frame->height > 2304 ||
	    (iw | frame->width) & 3 || (ih | frame->height) & 1 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > 256 ||
	    iw >= frame->width * 16 || ih >= frame->height * 16)
		return -EINVAL;
	if ((frame->output_ten_bit && !frame->input_ten_bit) ||
	    ((frame->output_ten_bit || downconvert) &&
	     (iw != frame->width || ih != frame->height)))
		return -EOPNOTSUPP;
	/* Four-pixel operation requires four-line-aligned geometry. */
	if ((iw > 1920 || frame->output_ten_bit || downconvert) &&
	    ((ih | frame->height) & 3))
		return -EINVAL;
	min_stride = !tile && frame->input_ten_bit ? iw * 5 / 4 : iw;
	if (frame->input_stride < min_stride || frame->input_stride > U16_MAX ||
	    frame->input_c_stride < min_stride || frame->input_c_stride > U16_MAX ||
	    (frame->input_stride | frame->input_c_stride) & 15 ||
	    (tile && ((frame->input_stride & 63) || frame->input_height_align < 16)))
		return -EINVAL;
	rows = ALIGN(ih, frame->input_height_align);
	crows = rows / 2;
	if (!histb_vpss_dma_valid(vpss, frame->input_dma, frame->input_size) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_y_offset,
					frame->input_stride, rows) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_c_offset,
					frame->input_c_stride, crows))
		return -ERANGE;
	if (tile && frame->input_ten_bit && frame->output_ten_bit &&
	    (frame->input_low_stride < DIV_ROUND_UP(iw, 4) ||
	     frame->input_low_stride > U16_MAX || frame->input_low_stride & 15 ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_y_offset,
					 frame->input_low_stride, rows) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_c_offset,
					 frame->input_low_stride, crows)))
		return -EINVAL;
	if (frame->output_stride > U16_MAX ||
	    frame->output_stride < frame->width * (frame->output_ten_bit ? 2 : 1))
		return -EINVAL;
	ret = histb_vpss_output_size(frame, &required_output_size);
	if (ret)
		return ret;
	if (frame->output_size < required_output_size)
		return -EINVAL;
	direct = !frame->output_ten_bit && !downconvert && frame->output_dma;
	if (!direct && !frame->output_cpu)
		return -EINVAL;
	if (direct && ((frame->output_stride & 63) || frame->output_stride > U16_MAX ||
	    !histb_vpss_dma_valid(vpss, frame->output_dma,
				  required_output_size)))
		return -EINVAL;
	/* Packed linear 10-bit has no separate high-eight-bit plane to select.
	 * Keep the documented native 10->10 hardware route and truncate only
	 * after CF/OUT have produced a linear surface; never CPU-detile it.
	 */
	if (downconvert) {
		packed_frame = *frame;
		packed_frame.output_ten_bit = true;
		hwframe = &packed_frame;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct) {
		output = frame->output_dma;
		stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, hwframe);
		if (ret)
			goto unlock;
		output = vpss->staging_dma;
		stride = histb_vpss_output_stride(hwframe);
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}
	histb_vpss_mv310_build_node(vpss, hwframe, output, stride);
	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	if (!direct)
		dma_sync_single_for_device(vpss->dev, output, vpss->staging_size,
					   DMA_FROM_DEVICE);
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		vpss->irq_state & MV310_VPSS_INT_ERROR ? -EIO : 0;
	if (ret) {
		/* Reset quiesces DMA before returning ownership to the decoder. */
		histb_vpss_reset(vpss);
	} else if (!direct) {
		dma_sync_single_for_cpu(vpss->dev, output, vpss->staging_size,
					DMA_FROM_DEVICE);
		/* Only linear packing changes here; detiling is done by CF. */
		if (downconvert)
			histb_vpss_mv310_unpack_nv12(vpss, frame, stride);
		else if (frame->output_ten_bit)
			histb_vpss_unpack_p010(vpss, frame);
		else
			histb_vpss_copy_nv12(vpss, frame);
	}
put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

/*
 * Hi3798MV310 default 4-field MA-DEI register tuning block (0x1000..0x11cc).
 */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_mv310_dei_pq[] = {
	{ 0x1000, 0x05004000 }, { 0x1004, 0x08000092 }, { 0x1008, 0x00000200 },
	{ 0x100c, 0x00000008 }, { 0x1010, 0x0004021e }, { 0x1014, 0x0004021e },
	{ 0x1018, 0x10101010 }, { 0x101c, 0x10101010 }, { 0x1020, 0x10101010 },
	{ 0x1024, 0x00000000 }, { 0x102c, 0x88766556 }, { 0x1030, 0x08888888 },
	{ 0x1034, 0x00001000 }, { 0x1038, 0x00000008 }, { 0x103c, 0x383eff00 },
	{ 0x1040, 0xffd09010 }, { 0x1044, 0x4020ffff }, { 0x1048, 0x20000081 },
	{ 0x104c, 0x40404040 }, { 0x1050, 0x000d0022 }, { 0x1054, 0x01000000 },
	{ 0x1058, 0xa0090fff }, { 0x105c, 0x00001410 }, { 0x1060, 0xffff4808 },
	{ 0x1064, 0x4000ffff }, { 0x1068, 0x00000008 }, { 0x106c, 0x40404040 },
	{ 0x1080, 0x00400040 }, { 0x109c, 0x00001800 }, { 0x10a8, 0x00080010 },
	{ 0x10ac, 0x03ff4040 }, { 0x10b0, 0x00000080 }, { 0x10b4, 0x00100000 },
	{ 0x10b8, 0x00100030 }, { 0x10bc, 0x00500070 }, { 0x10c0, 0x11c140c4 },
	{ 0x10c4, 0x00060164 }, { 0x10c8, 0x1f120f9f }, { 0x10cc, 0x0043c3c2 },
	{ 0x10d0, 0x00000008 }, { 0x1108, 0x03ffddff }, { 0x110c, 0x00907eff },
	{ 0x1110, 0x01820100 }, { 0x1114, 0x00000cff }, { 0x1118, 0x00508191 },
	{ 0x111c, 0x00045088 }, { 0x1120, 0x00000000 }, { 0x1124, 0x00064814 },
	{ 0x1128, 0x01310c10 }, { 0x112c, 0x01480f08 }, { 0x1130, 0x08410107 },
	{ 0x1134, 0x00c08808 }, { 0x1138, 0x01020040 }, { 0x113c, 0x0400c140 },
	{ 0x1140, 0x0101fea0 }, { 0x1144, 0x18704010 }, { 0x1148, 0x100040ff },
	{ 0x114c, 0x00001244 }, { 0x1150, 0x7c444412 }, { 0x1154, 0x00cc3200 },
	{ 0x1158, 0x02101120 }, { 0x115c, 0x00002410 }, { 0x1160, 0x000405fc },
	{ 0x1164, 0x038e1410 }, { 0x1168, 0x10801100 }, { 0x116c, 0x40201008 },
	{ 0x1170, 0x20402020 }, { 0x1174, 0x0001411f }, { 0x1178, 0x10824210 },
	{ 0x117c, 0x00000000 }, { 0x1180, 0x000001e8 }, { 0x1184, 0x00000488 },
	{ 0x118c, 0x00000000 }, { 0x1190, 0x20ffffff }, { 0x1194, 0x00000c10 },
	{ 0x11a0, 0x00009000 }, { 0x11a4, 0x00000000 }, { 0x11b0, 0x10000000 },
	{ 0x11b4, 0x00210100 }, { 0x11b8, 0x00000600 }, { 0x11c0, 0x00000000 },
	{ 0x11c4, 0x23108442 }, { 0x11c8, 0x02234631 }, { 0x11cc, 0x00000014 },
};

static int histb_vpss_mv310_dei(struct histb_vpss *vpss,
				const struct histb_vpss_dei_frame *frame,
				dma_addr_t output_dma)
{
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 frame_height = frame->height * 2;
	u32 field_stride = stride * 2;
	u32 chroma_off = stride * frame_height;
	u32 st_w, st_h, st_stride, st_slot;
	u32 read_slot, write_slot;
	u32 ctrl, cf_ctrl, cf_rmode;
	dma_addr_t nxt2_base;
	unsigned long timeout;
	unsigned int i;
	int ret;

	if (frame->ten_bit)
		return -EOPNOTSUPP;
	if (frame->width < 128 || frame->width > HISTB_VPSS_DEI_MAX_WIDTH ||
	    (frame->width & 1) ||
	    frame->height < 32 || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    (frame->height & 1))
		return -EINVAL;
	if ((stride & 15) || stride < frame->width || field_stride > U16_MAX)
		return -EINVAL;
	if ((output_stride & 15) || output_stride < frame->width ||
	    output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, frame->ref_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->cur_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt1_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt2_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, output_dma,
				  (size_t)output_stride * frame_height * 3 / 2))
		return -ERANGE;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}
	ret = histb_vpss_prepare_dei_st(vpss, frame->width, frame->height);
	if (ret < 0)
		goto put;

	st_w = (frame->width + 2) / 4;
	st_h = frame->height;
	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * st_h;
	read_slot = (vpss->dei_st_seq + HISTB_VPSS_DEI_ST_SLOTS - 2) %
		    HISTB_VPSS_DEI_ST_SLOTS;
	write_slot = vpss->dei_st_seq % HISTB_VPSS_DEI_ST_SLOTS;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
		histb_vpss_node_write(vpss, histb_vpss_mv310_dei_pq[i].reg,
				      histb_vpss_mv310_dei_pq[i].val);
	/* 4-field MA-DEI (ma_only=1, die_l_mode=1, die_c_mode=1). */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE,
			      0x05004000u | BIT(21));

	/* VPSS_CTRL: vhd0_en | dei_en | bfield_first (0=TFF, 1=BFF). */
	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN;
	if (!frame->top_field_first)
		ctrl |= BIT(29);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
			      lower_32_bits(vpss->stt_dma));

	/* CF = NX2 (same field parity as cur); cf_lm_rmode = 2(TOP)/3(BOTTOM). */
	nxt2_base = frame->nxt2_dma - (frame->bottom_field ? stride : 0);
	cf_rmode = frame->bottom_field ? 3U : 2U;
	cf_ctrl = BIT(31) | BIT(28) | BIT(27) | BIT(26) | (cf_rmode << 23);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y, lower_32_bits(nxt2_base));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(nxt2_base + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      stride << 16 | stride);

	/* P1 = NX1, P2 = CUR, P3 = REF (woven field stride = 2 * stride). */
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_Y,
			      lower_32_bits(frame->nxt1_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_C,
			      lower_32_bits(frame->nxt1_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y,
			      lower_32_bits(frame->cur_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C,
			      lower_32_bits(frame->cur_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_Y,
			      lower_32_bits(frame->ref_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_C,
			      lower_32_bits(frame->ref_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_STRIDE,
			      field_stride << 16 | field_stride);

	/* Motion-history ST read (ppre) and write (cur). */
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    read_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_STRIDE, st_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    write_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_STRIDE, st_stride);
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));

	/* OUT0: full progressive NV12 frame. */
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output_dma +
					    output_stride * frame_height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      output_stride << 16 | output_stride);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		(vpss->irq_state & MV310_VPSS_INT_ERROR) ? -EIO : 0;
	if (ret)
		histb_vpss_reset(vpss);
	else
		vpss->dei_st_seq++;

put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

static bool histb_vpss_cv200_uhd_input(u32 width, u32 height)
{
	return width == HISTB_VPSS_CV200_UHD_WIDTH &&
	       height == HISTB_VPSS_CV200_UHD_HEIGHT;
}

static void histb_vpss_build_node(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame,
				  dma_addr_t output_dma, u32 output_stride,
				  bool tnr, const struct histb_vpss_transform *transform)
{
	/*
	 * This is the CV200 BSP's single-node UHD path in Linux form.  The
	 * vendor selects VPSS_HAL_NODE_UHD for any source wider than 1920 and
	 * then programs the ordinary port ZME in that same node.  FOUR_PIX,
	 * tile input, the low-bit plane and output dither are therefore one
	 * operation for 4K Main10 -> 1080p NV12; there is no second "UHD"
	 * scaler to submit here.
	 *
	 * Do not set DCMP for every UHD frame.  The BSP only enables it for
	 * NV12/NV21 compressed-tile surfaces and supplies the corresponding
	 * header addresses/stride.  VDEC currently exports an uncompressed
	 * tile surface, so leaving nxt2_dcmp_en clear is required.
	 */
	u32 input_width = frame->input_width ?: frame->width;
	u32 input_height = frame->input_height ?: frame->height;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	bool in_420 = fmt_in == HISTB_VPSS_SP420;
	bool out_420 = fmt_out == HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	u32 scale_width = crop ? crop->width : input_width;
	u32 scale_height = crop ? crop->height : input_height;
	bool resize = scale_width != frame->width || scale_height != frame->height;
	bool scale = crop || resize || in_420 != out_420;
	u32 aligned_height = ALIGN(input_height, frame->input_height_align);
	u32 input_chroma = fmt_in > HISTB_VPSS_SP422 ? 0 :
			   frame->input_stride * aligned_height;
	bool linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR ||
		      frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = scale ? HISTB_VPSS_CTRL3_ZME_EN : 0;
	u32 ctrl2 = fmt_in << 16 | fmt_out << 12;
	u32 output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;

	if (linear) {
		/*
		 * Linear NEXT2 frame node and port configuration: nonsecure,
		 * native frame mode, with no crop or letterbox for full frames.
		 * Invert UV only when input and output chroma order differ.
		 */
		ctrl |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* SetUHDNode uses FOUR_PIX for linear NEXT2 too. */
		if (histb_vpss_cv200_uhd_input(input_width, input_height))
			ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (crop)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		/* The packed readers normalize all three layouts to Cr,Cb. */
		if ((frame->input_nv21 || fmt_in > HISTB_VPSS_SP422) != frame->output_nv21)
			output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;
		else
			output_ctrl = 0;
	} else {
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (scale)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN |
				 HISTB_VPSS_CTRL3_VHD0_LBA_EN;
	}

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (tnr)
		histb_vpss_load_pq(vpss, input_width);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	if (frame->input_ten_bit)
		ctrl2 |= HISTB_VPSS_CTRL2_IN_PIX_BITW;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2, ctrl2);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (input_height - 1) << 16 | (input_width - 1));
	if (scale || linear) {
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS,
				      crop ? (u32)crop->top << 16 | crop->left : 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
				      (scale_height - 1) << 16 | (scale_width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	}
	if (scale) {
		u32 hratio = div_u64((u64)scale_width *
				     HISTB_VPSS_ZME_H_RATIO_PRECISION,
				     frame->width);
		u32 vratio = div_u64((u64)scale_height *
				     HISTB_VPSS_ZME_V_RATIO_PRECISION,
				     frame->height);
		u32 hl_offset = histb_vpss_zme_hl8_offset(scale_width,
							     frame->width);
		u32 hc_offset = histb_vpss_zme_4t_offset(scale_width,
							    frame->width);
		u32 v_offset = histb_vpss_zme_4t_offset(scale_height,
							   frame->height);

		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_ZME_HSP));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hl_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hc_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
				      HISTB_VPSS_ZME_H_LUMA_EN |
				      HISTB_VPSS_ZME_H_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_H_LUMA_FIR_EN |
						HISTB_VPSS_ZME_H_CHROMA_FIR_EN : 0) |
				      hratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
				      HISTB_VPSS_ZME_V_LUMA_EN |
				      HISTB_VPSS_ZME_V_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_V_LUMA_FIR_EN : 0) |
				      (resize || in_420 != out_420 ? HISTB_VPSS_ZME_V_CHROMA_FIR_EN : 0) |
				      (in_420 ? HISTB_VPSS_ZME_FMT_420_IN : 0) |
				      (out_420 ? HISTB_VPSS_ZME_FMT_420_OUT : 0));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
	}
	if (frame->input_ten_bit) {
		u32 input_low_y = input_chroma * 3 / 2;
		u32 input_low_c = input_low_y + frame->input_stride / 4 * aligned_height;

		histb_vpss_node_write(vpss, HISTB_VPSS_LB_Y_ADDR,
				      lower_32_bits(frame->input_dma + input_low_y));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_C_ADDR,
				      lower_32_bits(frame->input_dma + input_low_c));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_STRIDE,
				      frame->input_stride / 4);
	}
	if (frame->output_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_10BIT;
	else if (scale || frame->input_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER |
			       HISTB_VPSS_OUTPUT_DITHER_ROUND;
	else if (!linear)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER;
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL,
			      linear ? 0 : HISTB_VPSS_INPUT_TILE);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + input_chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE,
			      frame->input_stride << 16 | frame->input_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_CTRL,
			      output_ctrl | (transform ? transform->flips : 0));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 |
				(ALIGN(frame->width, 4) - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(output_dma + output_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE,
			      output_stride << 16 | output_stride);
	histb_vpss_program_node_smmu(vpss);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC,
			      HISTB_VPSS_MISC_DEFAULT);
}

/*
 * Standalone GK6323V100C progressive linear node builder.
 *
 * Uses the GK6323-specific VPSS register layout kept separate from CV200/MV310.
 */
/* GK6323 neutral DB/DM (0x2100..0x21dc) and SNR (0x2300..0x235c) defaults. */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_snr_pq[] = {
	{ 0x2100, 0x0006200fu }, { 0x2104, 0x00000000u },
	{ 0x2108, 0x00000218u }, { 0x210c, 0x00000008u },
	{ 0x2110, 0x00008101u }, { 0x2114, 0x84000000u },
	{ 0x2118, 0x00e40000u }, { 0x211c, 0x00048040u },
	{ 0x2120, 0x88888884u }, { 0x2124, 0x00246888u },
	{ 0x2128, 0x000006e4u }, { 0x212c, 0x00000000u },
	{ 0x2130, 0x00001358u }, { 0x2134, 0x68888888u },
	{ 0x2138, 0x00000011u }, { 0x2150, 0x00000020u },
	{ 0x2154, 0x00000010u }, { 0x2158, 0xca752100u },
	{ 0x215c, 0xfffeeddcu }, { 0x2160, 0x00000014u },
	{ 0x2164, 0x0000005au }, { 0x2168, 0x00030010u },
	{ 0x216c, 0x00070050u }, { 0x2170, 0x000b0090u },
	{ 0x2174, 0x000000d0u }, { 0x2178, 0x00001004u },
	{ 0x217c, 0x00000014u }, { 0x2190, 0x00021298u },
	{ 0x2194, 0x02000002u }, { 0x2198, 0x20100804u },
	{ 0x219c, 0x00200840u }, { 0x21a0, 0x56888888u },
	{ 0x21a4, 0x68888888u }, { 0x21a8, 0x00000011u },
	{ 0x21ac, 0x803c0000u }, { 0x21b0, 0x00000000u },
	{ 0x21b4, 0x2000781eu }, { 0x21b8, 0x0230a014u },
	{ 0x21bc, 0x08c00000u }, { 0x21c0, 0x00007774u },
	{ 0x21c4, 0x040c2040u }, { 0x21c8, 0x09207185u },
	{ 0x21cc, 0x0e34c2cau }, { 0x21d0, 0x1349140fu },
	{ 0x21d4, 0x185d6554u }, { 0x21d8, 0x1d71b699u },
	{ 0x21dc, 0x0000001eu }, { 0x2300, 0x0000002eu },
	{ 0x2304, 0x00000f1fu }, { 0x2308, 0x0000000fu },
	/* Stock pq_hal_set_snrratio_map (0x230c..0x2324, 0x233c..0x2348). */
	{ 0x230c, 0x01804008u }, { 0x2310, 0x00020810u },
	{ 0x2314, 0x00801404u }, { 0x2318, 0x0120300au },
	{ 0x231c, 0x0000c020u }, { 0x2320, 0x00620600u },
	{ 0x2324, 0x00208314u }, { 0x2328, 0x00006aa9u },
	{ 0x232c, 0x00001818u }, { 0x2330, 0x000000e4u },
	{ 0x2334, 0x00000410u }, { 0x2338, 0x00000003u },
	{ 0x233c, 0x0058381eu }, { 0x2340, 0x002c2013u },
	{ 0x2344, 0x00003e04u }, { 0x2348, 0x00000fc4u },
	{ 0x234c, 0x00080200u }, { 0x2350, 0x00018000u },
	{ 0x2354, 0x00000008u }, { 0x2358, 0x0f000000u },
	{ 0x235c, 0x0f000000u },
	/* Stock pq_hal_set_snrmotion_edge_lut (16x16 4-bit LUT, 0x2360..0x23dc). */
	{ 0x2360, 0x00000000u }, { 0x2364, 0x42100000u },
	{ 0x2368, 0x00000000u }, { 0x236c, 0x75321000u },
	{ 0x2370, 0x00000000u }, { 0x2374, 0x86432100u },
	{ 0x2378, 0x00000000u }, { 0x237c, 0x98654321u },
	{ 0x2380, 0x10000000u }, { 0x2384, 0xba875432u },
	{ 0x2388, 0x21000000u }, { 0x238c, 0xdca97543u },
	{ 0x2390, 0x43210000u }, { 0x2394, 0xedca8765u },
	{ 0x2398, 0x54321000u }, { 0x239c, 0xedca9876u },
	{ 0x23a0, 0x65432100u }, { 0x23a4, 0xeedba987u },
	{ 0x23a8, 0x76543210u }, { 0x23ac, 0xfedcba98u },
	{ 0x23b0, 0x87654321u }, { 0x23b4, 0xffedcba9u },
	{ 0x23b8, 0x98765432u }, { 0x23bc, 0xfffedcbau },
	{ 0x23c0, 0xa9876543u }, { 0x23c4, 0xffffedcbu },
	{ 0x23c8, 0xba987654u }, { 0x23cc, 0xfffffedcu },
	{ 0x23d0, 0xcba98765u }, { 0x23d4, 0xffffffedu },
	{ 0x23d8, 0xdcba9876u }, { 0x23dc, 0xfffffffeu },
};

/* Stock pq_hal_set_tnrblending_alpha_lut (dual 32x5-bit curve, 0x3940..0x397c). */
static const u32 histb_vpss_gk6323_tnr_alpha_lut[16] = {
	0x00041ce7u, 0x0006ad28u, 0x000cda70u, 0x000f779bu,
	0x000ffffeu, 0x000fffffu, 0x000fffffu, 0x000fffffu,
	0x00041ce7u, 0x0006ad28u, 0x000cda70u, 0x000f779bu,
	0x000ffffeu, 0x000fffffu, 0x000fffffu, 0x000fffffu,
};

/* GK6323 neutral HD TNR register defaults (0x3800..0x390c). */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_tnr_hd_pq[] = {
	{ 0x3800, 0x00000007u }, { 0x3804, 0x0001f521u },
	{ 0x3808, 0x0000f00fu }, { 0x380c, 0x00000641u },
	{ 0x3810, 0x0020140cu }, { 0x3814, 0x00000009u },
	{ 0x3818, 0x7f3f7f3fu }, { 0x381c, 0x18a5301cu },
	{ 0x3820, 0x0000001fu }, { 0x3824, 0x2102115fu },
	{ 0x3828, 0x000001feu }, { 0x382c, 0x00000000u },
	{ 0x3830, 0x00000000u }, { 0x3834, 0x00000635u },
	{ 0x3838, 0x0000f01eu }, { 0x383c, 0x00000000u },
	{ 0x3840, 0x0000003cu }, { 0x3844, 0x00000085u },
	{ 0x3848, 0x00000000u }, { 0x384c, 0x0000780fu },
	{ 0x3850, 0x40380000u }, { 0x3854, 0x000f9d40u },
	{ 0x3858, 0x000f9d40u }, { 0x385c, 0x000ff84au },
	{ 0x3900, 0x00410410u }, { 0x3904, 0x00410410u },
	{ 0x3908, 0x00410410u }, { 0x390c, 0x00410410u },
};

/* GK6323 neutral SD TNR register defaults (0x3800..0x390c). */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_tnr_sd_pq[] = {
	{ 0x3800, 0x00000007u }, { 0x3804, 0x00014121u },
	{ 0x3808, 0x0000f00fu }, { 0x380c, 0x00000641u },
	{ 0x3810, 0x0020140cu }, { 0x3814, 0x00009011u },
	{ 0x3818, 0x3f7f3f7fu }, { 0x381c, 0x2108401cu },
	{ 0x3820, 0x0000001fu }, { 0x3824, 0x21021158u },
	{ 0x3828, 0x000001feu }, { 0x382c, 0x00000000u },
	{ 0x3830, 0x00000000u }, { 0x3834, 0x00000425u },
	{ 0x3838, 0x00018030u }, { 0x383c, 0x00000001u },
	{ 0x3840, 0x0000003fu }, { 0x3844, 0x00000109u },
	{ 0x3848, 0x00000000u }, { 0x384c, 0x0000780fu },
	{ 0x3850, 0x00380040u }, { 0x3854, 0x000fb200u },
	{ 0x3858, 0x000fb200u }, { 0x385c, 0x000fbd81u },
	{ 0x3900, 0x00410410u }, { 0x3904, 0x00410410u },
	{ 0x3908, 0x00410410u }, { 0x390c, 0x00410410u },
};

static void histb_vpss_gk6323_solo_rchn_at(struct histb_vpss *vpss,
					   unsigned int slot, unsigned int ch,
					   dma_addr_t addr, u32 width,
					   u32 height, u32 stride)
{
	u32 base = GK6323_VPSS_SOLO_RCHN(ch);
	u32 ctrl = BIT(31);

	/* Factory vpss_info_cfg_rgmv sets both en (BIT 31) and en1 (BIT 27) on RCHN 11/12. */
	if (ch == 11 || ch == 12)
		ctrl |= GK6323_VPSS_SOLO_EN1;
	histb_vpss_node_slot_write(vpss, slot, base + 0x00, ctrl);
	histb_vpss_node_slot_write(vpss, slot, base + 0x04,
				   ((height - 1) << 16) | (width - 1));
	histb_vpss_node_slot_write(vpss, slot, base + 0x0c, lower_32_bits(addr));
	histb_vpss_node_slot_write(vpss, slot, base + 0x10, stride);
}

static void histb_vpss_gk6323_solo_wchn_at(struct histb_vpss *vpss,
					   unsigned int slot, unsigned int ch,
					   dma_addr_t addr, u32 width,
					   u32 height, u32 stride)
{
	u32 base = GK6323_VPSS_SOLO_WCHN(ch);

	histb_vpss_node_slot_write(vpss, slot, base + 0x00, BIT(31));
	histb_vpss_node_slot_write(vpss, slot, base + 0x08, lower_32_bits(addr));
	histb_vpss_node_slot_write(vpss, slot, base + 0x0c, stride);
	histb_vpss_node_slot_write(vpss, slot, base + 0x10,
				   ((height - 1) << 16) | (width - 1));
}

static void histb_vpss_gk6323_solo_rchn(struct histb_vpss *vpss,
					unsigned int ch, dma_addr_t addr,
					u32 width, u32 height, u32 stride)
{
	histb_vpss_gk6323_solo_rchn_at(vpss, 0, ch, addr, width, height, stride);
}

static void histb_vpss_gk6323_solo_wchn(struct histb_vpss *vpss,
					unsigned int ch, dma_addr_t addr,
					u32 width, u32 height, u32 stride)
{
	histb_vpss_gk6323_solo_wchn_at(vpss, 0, ch, addr, width, height, stride);
}

/*
 * GK6323 VPSS LCHDR tone-mapping LUTs extracted verbatim from 802
 * (pq_hal_get_lchdr_hdr2_sdrcfg @ 0x005163e8,
 *  pq_hal_get_lchdr_hdr2_hlgcfg @ 0x005165b4,
 *  pq_hal_get_lchdr_hlg2_sdrcfg @ 0x0051677c).
 */
struct histb_vpss_gk6323_lchdr_cfg {
	u32 regs[9];
	const u16 *y_lim;
	const u16 *sat_lim;
	const u16 *y_full;
	const u16 *sat_full;
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_sdr_y_lim[64] = {
	 256,  256,  268,  278,  288,  298,  320,  343,
	 368,  395,  425,  457,  491,  529,  569,  612,
	 659,  709,  763,  821,  882,  949, 1019, 1095,
	1175, 1261, 1352, 1448, 1551, 1658, 1772, 1890,
	2014, 2143, 2276, 2412, 2551, 2690, 2828, 2964,
	3095, 3219, 3333, 3435, 3523, 3596, 3653, 3695,
	3724, 3742, 3752, 3757, 3759, 3760, 3760, 3760,
	3760, 3760, 3760, 3760, 3760, 3760, 3760, 3760,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_sdr_sat_lim[65] = {
	 102,  102,  102,  102,  102,  115,  136,  160,
	 179,  191,  197,  200,  203,  208,  217,  227,
	 236,  241,  244,  243,  241,  244,  259,  289,
	 332,  384,  441,  499,  558,  614,  666,  711,
	 746,  772,  791,  807,  824,  846,  872,  898,
	 922,  941,  961,  986, 1015, 1023, 1023, 1023,
	1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023,
	1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023,
	1023,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_sdr_y_full[64] = {
	   0,   13,   23,   32,   42,   53,   63,   74,
	  86,   97,  109,  122,  135,  148,  162,  177,
	 192,  207,  223,  240,  257,  274,  293,  372,
	 462,  564,  678,  807,  952, 1114, 1293, 1491,
	1709, 1945, 2199, 2467, 2744, 3021, 3157, 3289,
	3414, 3533, 3641, 3739, 3825, 3897, 3956, 4002,
	4036, 4060, 4075, 4084, 4088, 4091, 4092, 4092,
	4092, 4092, 4092, 4092, 4092, 4092, 4092, 4092,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_sdr_sat_full[65] = {
	 307,  314,  321,  327,  331,  334,  335,  336,
	 337,  337,  338,  340,  343,  345,  346,  347,
	 350,  361,  379,  402,  426,  448,  466,  482,
	 496,  508,  518,  529,  539,  550,  562,  576,
	 592,  610,  628,  645,  658,  667,  670,  672,
	 677,  689,  712,  741,  769,  791,  807,  819,
	 828,  835,  839,  842,  844,  845,  845,  845,
	 845,  846,  847,  849,  853,  858,  866,  876,
	 888,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_hlg_y_lim[64] = {
	 256,  257,  300,  336,  372,  409,  449,  492,
	 539,  588,  639,  693,  752,  816,  883,  955,
	1032, 1112, 1199, 1292, 1389, 1493, 1604, 1723,
	1848, 1984, 2120, 2248, 2368, 2484, 2592, 2699,
	2751, 2803, 2855, 2904, 2953, 3004, 3052, 3100,
	3148, 3196, 3243, 3288, 3336, 3383, 3428, 3473,
	3520, 3565, 3611, 3656, 3701, 3744, 3761, 3760,
	3760, 3760, 3760, 3760, 3760, 3760, 3760, 3760,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_hlg_sat_lim[65] = {
	 102,  102,  102,  102,  102,  119,  133,  144,
	 154,  164,  179,  202,  229,  257,  282,  307,
	 333,  360,  389,  416,  443,  467,  489,  509,
	 525,  538,  545,  548,  548,  546,  543,  540,
	 537,  536,  536,  537,  538,  538,  537,  537,
	 538,  539,  539,  535,  527,  515,  499,  479,
	 457,  434,  410,  385,  361,  338,  316,  294,
	 275,  257,  241,  227,  216,  208,  204,  202,
	 205,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_hlg_y_full[64] = {
	   0,   26,   46,   62,   81,   99,  116,  135,
	 154,  172,  192,  212,  232,  254,  275,  323,
	 370,  419,  472,  530,  589,  653,  719,  791,
	 865,  945, 1026, 1114, 1208, 1304, 1408, 1515,
	1630, 1750, 1877, 2014, 2152, 2280, 2404, 2519,
	2636, 2743, 2850, 2953, 3057, 3154, 3254, 3350,
	3446, 3537, 3633, 3724, 3816, 3906, 3997, 4082,
	4088, 4092, 4093, 4093, 4093, 4092, 4092, 4092,
};

static const u16 histb_vpss_gk6323_lchdr_hdr10_hlg_sat_full[65] = {
	 256,  290,  321,  348,  372,  393,  411,  427,
	 441,  453,  464,  473,  482,  489,  496,  504,
	 511,  518,  527,  536,  546,  558,  571,  586,
	 600,  613,  623,  631,  639,  646,  656,  668,
	 683,  700,  718,  733,  745,  752,  751,  743,
	 723,  692,  647,  586,  508,  416,  329,  270,
	 253,  256,  252,  244,  239,  237,  235,  234,
	 233,  232,  231,  231,  231,  230,  230,  230,
	 230,
};

static const u16 histb_vpss_gk6323_lchdr_hlg_sdr_y_lim[64] = {
	 256,  256,  273,  292,  312,  332,  375,  418,
	 463,  508,  555,  601,  648,  696,  744,  792,
	 841,  890,  938,  988, 1037, 1086, 1136, 1185,
	1235, 1284, 1333, 1383, 1432, 1481, 1530, 1580,
	1632, 1688, 1747, 1809, 1875, 1945, 2017, 2094,
	2173, 2256, 2343, 2432, 2524, 2618, 2715, 2813,
	2912, 3012, 3111, 3208, 3304, 3396, 3484, 3567,
	3643, 3713, 3721, 3729, 3737, 3745, 3752, 3760,
};

static const u16 histb_vpss_gk6323_lchdr_hlg_sdr_sat_lim[65] = {
	 216,  221,  225,  228,  230,  232,  234,  235,
	 236,  236,  237,  237,  237,  237,  238,  238,
	 239,  240,  240,  241,  241,  241,  241,  242,
	 244,  246,  248,  250,  251,  250,  248,  247,
	 248,  253,  261,  274,  290,  308,  329,  350,
	 371,  392,  412,  430,  445,  460,  472,  483,
	 493,  502,  510,  517,  524,  530,  536,  541,
	 547,  552,  558,  565,  572,  580,  588,  598,
	 609,
};

static const u16 histb_vpss_gk6323_lchdr_hlg_sdr_y_full[64] = {
	   0,   17,   35,   55,   75,   96,  117,  138,
	 160,  182,  204,  226,  249,  272,  294,  317,
	 341,  364,  387,  411,  434,  458,  482,  577,
	 674,  772,  870,  968, 1067, 1166, 1265, 1364,
	1462, 1562, 1671, 1791, 1923, 2066, 2143, 2222,
	2304, 2389, 2477, 2567, 2660, 2754, 2850, 2948,
	3047, 3146, 3246, 3345, 3442, 3538, 3631, 3721,
	3807, 3888, 3964, 4033, 4065, 4092, 4092, 4092,
};

static const u16 histb_vpss_gk6323_lchdr_hlg_sdr_sat_full[65] = {
	 230,  232,  234,  235,  236,  236,  236,  237,
	 237,  237,  237,  237,  238,  238,  239,  240,
	 240,  241,  241,  241,  241,  242,  242,  244,
	 246,  248,  250,  251,  251,  249,  248,  247,
	 248,  252,  259,  269,  282,  297,  314,  332,
	 351,  370,  388,  406,  422,  436,  450,  462,
	 473,  482,  491,  499,  507,  513,  519,  525,
	 530,  535,  540,  545,  550,  555,  560,  566,
	 572,
};

static const struct histb_vpss_gk6323_lchdr_cfg histb_vpss_gk6323_lchdr_cfgs[] = {
	[HISTB_VPSS_LCHDR_HDR10_TO_SDR] = {
		.regs = {
			0x15550000u, 0x00002000u, 0x000000d8u, 0x00006341u,
			0x01043406u, (64u << 16) | 96u, (928u << 16) | 940u,
			0x00000000u, 0x0000ffffu,
		},
		.y_lim = histb_vpss_gk6323_lchdr_hdr10_sdr_y_lim,
		.sat_lim = histb_vpss_gk6323_lchdr_hdr10_sdr_sat_lim,
		.y_full = histb_vpss_gk6323_lchdr_hdr10_sdr_y_full,
		.sat_full = histb_vpss_gk6323_lchdr_hdr10_sdr_sat_full,
	},
	[HISTB_VPSS_LCHDR_HDR10_TO_HLG] = {
		.regs = {
			0x1ccd0000u, 0x00002000u, 0x000000d8u, 0x00006438u,
			0x011e1701u, (64u << 16) | 544u, (728u << 16) | 984u,
			0x00000000u, 0x0000ffffu,
		},
		.y_lim = histb_vpss_gk6323_lchdr_hdr10_hlg_y_lim,
		.sat_lim = histb_vpss_gk6323_lchdr_hdr10_hlg_sat_lim,
		.y_full = histb_vpss_gk6323_lchdr_hdr10_hlg_y_full,
		.sat_full = histb_vpss_gk6323_lchdr_hdr10_hlg_sat_full,
	},
	[HISTB_VPSS_LCHDR_HLG_TO_SDR] = {
		.regs = {
			0x20000000u, 0x00003333u, 0x000000d8u, 0x00006341u,
			0x01043406u, (64u << 16) | 96u, (928u << 16) | 940u,
			0x00000000u, 0x0000ffffu,
		},
		.y_lim = histb_vpss_gk6323_lchdr_hlg_sdr_y_lim,
		.sat_lim = histb_vpss_gk6323_lchdr_hlg_sdr_sat_lim,
		.y_full = histb_vpss_gk6323_lchdr_hlg_sdr_y_full,
		.sat_full = histb_vpss_gk6323_lchdr_hlg_sdr_sat_full,
	},
};

static void histb_vpss_gk6323_configure_lchdr(struct histb_vpss *vpss,
					      u8 mode, bool full_range)
{
	const struct histb_vpss_gk6323_lchdr_cfg *cfg;
	const u16 *ylut, *satlut;
	unsigned int i;

	if (mode == HISTB_VPSS_LCHDR_OFF ||
	    mode >= ARRAY_SIZE(histb_vpss_gk6323_lchdr_cfgs))
		return;

	cfg = &histb_vpss_gk6323_lchdr_cfgs[mode];
	ylut = full_range ? cfg->y_full : cfg->y_lim;
	satlut = full_range ? cfg->sat_full : cfg->sat_lim;

	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    GK6323_VPSS_HDR_PARAM_BASE));
	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_PARAM_BASE,
			      full_range ? 0x3fu : 0x1fu);
	for (i = 0; i < ARRAY_SIZE(cfg->regs); i++)
		histb_vpss_node_write(vpss,
				      GK6323_VPSS_HDR_PARAM_BASE + (i + 1) * 4,
				      cfg->regs[i]);
	for (i = 0; i < 32; i++) {
		histb_vpss_node_write(vpss,
				      GK6323_VPSS_HDR_YLUT_BASE + i * 4,
				      ((u32)ylut[i * 2] << 16) |
				      ylut[i * 2 + 1]);
		histb_vpss_node_write(vpss,
				      GK6323_VPSS_HDR_SATLUT_BASE + i * 4,
				      ((u32)satlut[i * 2] << 16) |
				      satlut[i * 2 + 1]);
	}
	/* 65th SAT-LUT entry (pq_load_lut @ 0x00516368). */
	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_SATLUT_BASE + 32 * 4,
			      satlut[64]);
	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_SATLUT_LAST, satlut[64]);
}

/*
 * Parse GK6323 hardware STT write-back counters (vpss->stt_cpu) to drive
 * next-frame adaptive TNR/SNR/DB/DM parameters (matching 802
 * pq_mng_update_mcnrcfg @ 0x004f01f8, pq_mng_mcnd_get_noise_level @ 0x004ef15c,
 * and pq_mng_dbcalc_config_cfg @ 0x004f4dec).
 */
static void
histb_vpss_gk6323_pq_update_from_stt(struct histb_vpss *vpss,
				     struct histb_vpss_gk6323_pq_state *pq,
				     u32 width, bool update_mcnr,
				     bool update_db)
{
	if (!pq || !vpss->stt_cpu || (!update_mcnr && !update_db))
		return;

	dma_rmb();
	if (update_mcnr) {
		const __le32 *mcnr = vpss->stt_cpu + GK6323_VPSS_STT_MCNR_BASE;
		u32 c[7];
		u64 num, denom;
		u8 nl;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(c); i++)
			c[i] = le32_to_cpu(mcnr[i]);

		num = (u64)c[4] + 2ULL * c[5] + 3ULL * c[6];
		if (width >= 1920)
			denom = (u64)c[0] + 2ULL * c[1] + 3ULL * c[2];
		else
			denom = 3ULL * ((u64)c[1] + c[2]);

		if (denom)
			nl = clamp_t(u64, div64_u64(num * 31ULL, denom), 0, 31);
		else
			nl = 8;

		if (pq->mcnr_valid)
			pq->noise_level = (pq->noise_level * 3 + nl) / 4;
		else
			pq->noise_level = nl;
		pq->mcnr_valid = true;
	}

	if (update_db) {
		u32 db_word = le32_to_cpu(*(const __le32 *)(vpss->stt_cpu +
					  GK6323_VPSS_STT_DB_CNT_OFF));
		u8 blk = db_word & 0x7fU;

		if (blk <= 63) {
			if (pq->db_valid)
				pq->db_blockiness =
					(pq->db_blockiness * 3 + blk) / 4;
			else
				pq->db_blockiness = blk;
		}
		pq->db_edges = (db_word >> 16) & 0x0fffU;
		pq->db_valid = true;
	}
}

/*
 * Apply STT-adapted SNR/DB/DM soft registers (802 pq_hal_update_snr_soft_reg
 * @ 0x004eebe8, pq_hal_set_dbapi_reg @ 0x004f3ac8, pq_hal_set_dmapi_reg
 * @ 0x004f7a48).
 */
static void
histb_vpss_gk6323_pq_apply_snr_db_dm(struct histb_vpss *vpss,
				     const struct histb_vpss_gk6323_pq_state *pq)
{
	u32 val, snr_edge, snr_str, db_str, db_lvl, dm_str, dm_mode;
	bool db_on;

	if (!pq || (!pq->mcnr_valid && !pq->db_valid))
		return;

	if (pq->mcnr_valid) {
		snr_edge = clamp_t(u32, pq->noise_level, 8, 32);
		snr_str = clamp_t(u32, pq->noise_level * 2, 0, 63);
		val = histb_vpss_node_read(vpss, 0x2354);
		histb_vpss_node_write(vpss, 0x2354, (val & ~0x3fu) | snr_edge);
		val = histb_vpss_node_read(vpss, 0x2350);
		histb_vpss_node_write(vpss, 0x2350, (val & ~0xffu) | snr_str);
	}

	if (!pq->db_valid)
		return;

	db_on = pq->db_blockiness > 3 || pq->db_edges > 32;
	val = histb_vpss_node_read(vpss, 0x2100);
	if (db_on)
		val |= BIT(3);
	else
		val &= ~BIT(3);
	histb_vpss_node_write(vpss, 0x2100, val);

	db_str = clamp_t(u32, 8 + pq->db_blockiness / 3, 8, 31);
	val = histb_vpss_node_read(vpss, 0x2108);
	val = (val & ~0x1f1fu) | db_str | (db_str << 8);
	histb_vpss_node_write(vpss, 0x2108, val);

	val = histb_vpss_node_read(vpss, 0x210c);
	histb_vpss_node_write(vpss, 0x210c,
			      (val & ~0x7fu) | (pq->db_blockiness & 0x7fu));

	db_lvl = clamp_t(u32, pq->db_blockiness / 16, 0, 3);
	val = histb_vpss_node_read(vpss, 0x2110);
	val = (val & ~0x0303u) | db_lvl | (db_lvl << 8);
	histb_vpss_node_write(vpss, 0x2110, val);

	dm_str = clamp_t(u32, 0x10 + pq->noise_level, 0x10, 0x3f);
	val = histb_vpss_node_read(vpss, 0x2190);
	histb_vpss_node_write(vpss, 0x2190, (val & ~0xff00u) | (dm_str << 8));

	dm_mode = pq->noise_level >= 16 ? 2u : 1u;
	val = histb_vpss_node_read(vpss, 0x2194);
	histb_vpss_node_write(vpss, 0x2194,
			      (val & ~0x7u) | (dm_mode << 1) | 1u);
}

/*
 * Apply STT-adapted TNR soft registers (802 pq_hal_update_tnr_soft_reg
 * @ 0x004ee520 and pq_mng_mcnr_update_timing_param @ 0x004ef850).
 */
static void
histb_vpss_gk6323_pq_apply_tnr(struct histb_vpss *vpss,
			       const struct histb_vpss_gk6323_pq_state *pq)
{
	u32 nl, shift1, shift2, th, gain, tf_max, tf_word, gth, val;
	unsigned int i;

	if (!pq || !pq->mcnr_valid)
		return;

	nl = pq->noise_level;
	shift1 = clamp_t(int, (int)nl - 3, 0, 4);
	shift2 = clamp_t(int, (int)nl - 9, 0, 4);

	val = histb_vpss_node_read(vpss, 0x3804);
	val &= ~(GENMASK(22, 17));
	val |= (shift1 << 17) | (shift2 << 20);
	histb_vpss_node_write(vpss, 0x3804, val);

	th = clamp_t(u32, 12 + nl, 12, 48);
	val = histb_vpss_node_read(vpss, 0x3808);
	val = (val & ~GENMASK(23, 0)) | th | (th << 6) | (th << 12) | (th << 18);
	histb_vpss_node_write(vpss, 0x3808, val);

	val = histb_vpss_node_read(vpss, 0x3814);
	histb_vpss_node_write(vpss, 0x3814,
			      (val & ~GENMASK(7, 5)) | (shift1 << 5));

	gain = clamp_t(u32, 32 + nl * 3, 32, 127);
	histb_vpss_node_write(vpss, 0x3818,
			      (gain << 24) | ((gain >> 1) << 16) |
			      (gain << 8) | (gain >> 1));

	tf_max = clamp_t(u32, 16 + nl / 2, 16, 31);
	tf_word = tf_max | (tf_max << 5) | (tf_max << 10) |
		  (tf_max << 15) | (tf_max << 20) | (tf_max << 25);
	histb_vpss_node_write(vpss, 0x381c, tf_word);
	histb_vpss_node_write(vpss, 0x3824, tf_word);

	gth = clamp_t(u32, 8 + nl / 2, 8, 28);
	val = histb_vpss_node_read(vpss, 0x3838);
	val &= ~(GENMASK(22, 1));
	val |= (gth << 1) | (gth << 6) | (gth << 12) | (gth << 17);
	histb_vpss_node_write(vpss, 0x3838, val);

	val = histb_vpss_node_read(vpss, 0x383c);
	histb_vpss_node_write(vpss, 0x383c, (val & ~GENMASK(5, 1)) | (gth << 1));

	for (i = 0; i < 16; i++) {
		u32 base = (i & 7) * 4;
		u32 w = 0;
		unsigned int k;

		for (k = 0; k < 4; k++) {
			u32 idx = base + k;
			u32 floor = clamp_t(int, 16 - (int)nl / 2, 4, 16);
			u32 a = clamp_t(u32, floor + (idx * (31 - floor)) / 31,
					4, 31);

			w |= a << (k * 5);
		}
		val = histb_vpss_node_read(vpss, 0x3940 + i * 4);
		histb_vpss_node_write(vpss, 0x3940 + i * 4,
				      (val & ~GENMASK(19, 0)) |
				      (w & GENMASK(19, 0)));
	}
}

static void histb_vpss_gk6323_nr_configure(struct histb_vpss *vpss,
					   const struct histb_vpss_frame *frame,
					   const struct histb_vpss_nr *nr,
					   dma_addr_t nr_iova,
					   dma_addr_t stt_iova,
					   const struct histb_vpss_gk6323_pq_state *pq,
					   u32 width, u32 height)
{
	dma_addr_t frame_in = nr->valid ?
		nr_iova + (nr->next ^ 1) * nr->frame_size :
		frame->input_dma + frame->input_y_offset;
	dma_addr_t frame_in_c = nr->valid ?
		frame_in + nr->stride * height :
		(frame->input_c_offset ?
		 frame->input_dma + frame->input_c_offset :
		 frame_in + frame->input_stride * height);
	dma_addr_t frame_out = nr_iova + nr->next * nr->frame_size;
	dma_addr_t mad_base = nr_iova + 2 * nr->frame_size;
	dma_addr_t mad_in = mad_base + (nr->next ^ 1) * nr->mad_size;
	dma_addr_t mad_out = mad_base + nr->next * nr->mad_size;
	u32 ref_stride = nr->valid ? nr->stride : frame->input_stride;
	u32 ctrl;
	unsigned int i;

	if (!nr->valid)
		memset(nr->cpu + 2 * nr->frame_size, 0, 2 * nr->mad_size);

	if (width <= 720) {
		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_sd_pq); i++)
			histb_vpss_node_write(vpss,
					      histb_vpss_gk6323_tnr_sd_pq[i].reg,
					      histb_vpss_gk6323_tnr_sd_pq[i].val);
	} else {
		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_hd_pq); i++)
			histb_vpss_node_write(vpss,
					      histb_vpss_gk6323_tnr_hd_pq[i].reg,
					      histb_vpss_gk6323_tnr_hd_pq[i].val);
	}
	for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_alpha_lut); i++)
		histb_vpss_node_write(vpss, 0x3940 + i * 4,
				      histb_vpss_gk6323_tnr_alpha_lut[i]);
	histb_vpss_gk6323_pq_apply_tnr(vpss, pq);

	histb_vpss_node_write(vpss, GK6323_VPSS_TNR_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    GK6323_VPSS_TNR_PARAM_BASE));
	if (stt_iova) {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(stt_iova));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS, 0);
	} else {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(vpss->stt_dma));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS,
				      GK6323_VPSS_WCH_STT_BYPASS);
	}

	/* RCHN[2] (P2) reads previous denoised reference frame via SMMU. */
	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL,
			      GK6323_VPSS_RCH_EN |
			      GK6323_VPSS_RCH_LM_RMODE_PROG |
			      FIELD_PREP(GK6323_VPSS_CH_FORMAT, HISTB_VPSS_SP420));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL + 0x08,
			      ((height - 1) << 16) | (width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y, lower_32_bits(frame_in));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C, lower_32_bits(frame_in_c));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      (ref_stride << 16) | ref_stride);

	/* WCHN[1] (RFR) writes denoised reference frame for the next frame. */
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x00,
			      GK6323_VPSS_WCH_EN |
			      FIELD_PREP(GK6323_VPSS_CH_FORMAT, HISTB_VPSS_SP420));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x0c,
			      lower_32_bits(frame_out));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x14,
			      lower_32_bits(frame_out + nr->stride * height));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x18,
			      (nr->stride << 16) | nr->stride);
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x30,
			      ((height - 1) << 16) | (width - 1));

	/* Solo RCHN[5] / WCHN[3]: 5-bpp TNR MAD history ring. */
	histb_vpss_gk6323_solo_rchn(vpss, 5, mad_in, width, height,
				    nr->mad_stride);
	histb_vpss_gk6323_solo_wchn(vpss, 3, mad_out, width, height,
				    nr->mad_stride);

	ctrl = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);
	ctrl &= ~HISTB_VPSS_CTRL_FOUR_PIX;
	ctrl |= HISTB_VPSS_CTRL_TNR_EN;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
}

static int histb_vpss_submit(struct histb_vpss *vpss);

static int histb_vpss_gk6323_dei(struct histb_vpss *vpss,
				 const struct histb_vpss_dei_frame *frame,
				 dma_addr_t output_dma)
{
	struct histb_media_smmu_mapping fmaps[4] = {};
	struct histb_media_smmu_mapping out_map = {}, st_map = {};
	dma_addr_t field_in[4] = {
		frame->ref_dma, frame->cur_dma, frame->nxt1_dma, frame->nxt2_dma,
	};
	bool field_bot[4] = {
		!frame->bottom_field, frame->bottom_field,
		!frame->bottom_field, frame->bottom_field,
	};
	dma_addr_t field_iova[4];
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 frame_height = frame->height * 2;
	u32 field_stride = stride * 2;
	u32 chroma_off = stride * frame_height;
	size_t frame_bytes = (size_t)stride * frame_height * 3 / 2;
	size_t out_bytes = (size_t)output_stride * frame_height * 3 / 2;
	u32 st_w, st_h, st_stride, st_slot;
	u32 read_slot, write_slot;
	u32 ctrl, cf_ctrl, cf_rmode;
	dma_addr_t nxt2_base;
	unsigned int i, mapped = 0;
	int ret;

	if (frame->ten_bit)
		return -EOPNOTSUPP;
	if (frame->width < 128 || frame->width > HISTB_VPSS_DEI_MAX_WIDTH ||
	    (frame->width & 1) ||
	    frame->height < 32 || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    (frame->height & 1))
		return -EINVAL;
	if ((stride & 15) || stride < frame->width || field_stride > U16_MAX)
		return -EINVAL;
	if ((output_stride & 15) || output_stride < frame->width ||
	    output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	for (i = 0; i < 4; i++) {
		dma_addr_t base = field_in[i] - (field_bot[i] ? stride : 0);

		if (!histb_vpss_dma_valid(vpss, base, frame_bytes))
			return -ERANGE;
	}
	if (!histb_vpss_dma_valid(vpss, output_dma, out_bytes))
		return -ERANGE;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}
	ret = histb_vpss_prepare_dei_st(vpss, frame->width, frame->height);
	if (ret < 0)
		goto put;

	for (i = 0; i < 4; i++) {
		dma_addr_t base = field_in[i] - (field_bot[i] ? stride : 0);

		ret = histb_media_smmu_map_phys(&vpss->smmu, base, frame_bytes,
						SZ_4K, &fmaps[i]);
		if (ret)
			goto unmap;
		field_iova[i] = fmaps[i].iova + (field_bot[i] ? stride : 0);
		mapped++;
	}
	ret = histb_media_smmu_map_phys(&vpss->smmu, output_dma, out_bytes,
					SZ_4K, &out_map);
	if (ret)
		goto unmap;
	ret = histb_media_smmu_map_phys(&vpss->smmu, vpss->dei_st_dma,
					vpss->dei_st_size, SZ_4K, &st_map);
	if (ret)
		goto unmap_out;

	st_w = (frame->width + 2) / 4;
	st_h = frame->height;
	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * st_h;
	read_slot = (vpss->dei_st_seq + HISTB_VPSS_DEI_ST_SLOTS - 2) %
		    HISTB_VPSS_DEI_ST_SLOTS;
	write_slot = vpss->dei_st_seq % HISTB_VPSS_DEI_ST_SLOTS;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
		histb_vpss_node_write(vpss, histb_vpss_mv310_dei_pq[i].reg,
				      histb_vpss_mv310_dei_pq[i].val);
	/* 4-field MA-DEI (ma_only=1, die_l_mode=1, die_c_mode=1). */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE,
			      0x05004000u | BIT(21));

	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN;
	if (!frame->top_field_first)
		ctrl |= BIT(29);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));
	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    GK6323_VPSS_HDR_PARAM_BASE));
	histb_vpss_node_write(vpss, GK6323_VPSS_RCH_BYPASS, 0);
	histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS,
			      GK6323_VPSS_WCH_STT_BYPASS);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG,
			      GK6323_VPSS_MAC_CFG_DEFAULT);
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
			      lower_32_bits(vpss->stt_dma));

	/* CF = NX2 (SMMU enabled: dbypass = 0). */
	nxt2_base = fmaps[3].iova;
	cf_rmode = frame->bottom_field ? 3U : 2U;
	cf_ctrl = BIT(31) | BIT(27) | BIT(26) | (cf_rmode << 23);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y, lower_32_bits(nxt2_base));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(nxt2_base + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      (stride << 16) | stride);

	/* P1 = NX1, P2 = CUR, P3 = REF (woven field stride = 2 * stride). */
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_Y,
			      lower_32_bits(field_iova[2]));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_C,
			      lower_32_bits(field_iova[2] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_STRIDE,
			      (field_stride << 16) | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y,
			      lower_32_bits(field_iova[1]));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C,
			      lower_32_bits(field_iova[1] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      (field_stride << 16) | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_Y,
			      lower_32_bits(field_iova[0]));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_C,
			      lower_32_bits(field_iova[0] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_STRIDE,
			      (field_stride << 16) | field_stride);

	/* Solo RCHN[6] / WCHN[4]: DEI motion-history ST ring. */
	histb_vpss_gk6323_solo_rchn(vpss, 6, st_map.iova + read_slot * st_slot,
				    st_w, st_h, st_stride);
	histb_vpss_gk6323_solo_wchn(vpss, 4, st_map.iova + write_slot * st_slot,
				    st_w, st_h, st_stride);

	/* OUT0: full progressive NV12 frame. */
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y, lower_32_bits(out_map.iova));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(out_map.iova +
					    output_stride * frame_height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      (output_stride << 16) | output_stride);

	ret = histb_vpss_submit(vpss);
	if (ret)
		histb_vpss_reset(vpss);
	else
		vpss->dei_st_seq++;

	histb_media_smmu_unmap(&st_map);
unmap_out:
	histb_media_smmu_unmap(&out_map);
unmap:
	while (mapped--)
		histb_media_smmu_unmap(&fmaps[mapped]);
put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

static int histb_vpss_prepare_snr_mad(struct histb_vpss *vpss, u32 width,
				      u32 height, u32 *mad_stride)
{
	u32 stride = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	size_t need = (size_t)stride * (height >> 1);
	void *cpu;
	dma_addr_t dma;

	*mad_stride = stride;
	if (vpss->snr_mad_cpu && vpss->snr_mad_size >= need)
		return 0;

	cpu = dma_alloc_coherent(vpss->dev, need, &dma, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, dma, need)) {
		dma_free_coherent(vpss->dev, need, cpu, dma);
		return -ERANGE;
	}
	memset(cpu, 0, need);
	if (vpss->snr_mad_cpu)
		dma_free_coherent(vpss->dev, vpss->snr_mad_size,
				  vpss->snr_mad_cpu, vpss->snr_mad_dma);
	vpss->snr_mad_cpu = cpu;
	vpss->snr_mad_dma = dma;
	vpss->snr_mad_size = need;
	return 0;
}

static void histb_vpss_gk6323_build_node(struct histb_vpss *vpss,
					 const struct histb_vpss_frame *frame,
					 dma_addr_t output_dma, u32 output_stride,
					 const struct histb_vpss_transform *transform,
					 dma_addr_t snr_mad_iova, u32 snr_mad_stride,
					 dma_addr_t stt_iova)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	const struct v4l2_rect *crop = (transform && transform->crop.width) ?
		&transform->crop : NULL;
	bool tile = frame->input_layout == HISTB_VPSS_INPUT_GK6323_TILE;
	bool packed_in = frame->input_packed_yuv ||
		(transform && transform->input_format > HISTB_VPSS_SP422);
	bool packed_out = frame->output_packed_yuv ||
		(transform && transform->output_format > HISTB_VPSS_SP422);
	bool in_422 = packed_in ||
		(transform && transform->input_format == HISTB_VPSS_SP422);
	bool out_422 = packed_out ||
		(transform && transform->output_format == HISTB_VPSS_SP422);
	bool read_10bit = tile ?
		(frame->input_ten_bit &&
		 (frame->output_ten_bit || frame->input_low_stride > 0)) :
		frame->input_ten_bit;
	bool lchdr = frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF;
	bool use_snr = transform && transform->snr && snr_mad_iova;
	bool implicit_crop = frame->output_ten_bit && !crop &&
		(ow < iw || oh < ih);
	u32 sw = crop ? crop->width : (implicit_crop ? ow : iw);
	u32 sh = crop ? crop->height : (implicit_crop ? oh : ih);
	bool do_crop = implicit_crop ||
		(crop && (crop->left || crop->top ||
			  crop->width != iw || crop->height != ih));
	bool do_scale = sw != ow || sh != oh;
	bool cts10 = read_10bit && frame->output_ten_bit &&
		!do_scale && !lchdr;
	bool enable_zme;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = 0;
	u32 rch_ctrl, wch_ctrl;
	u32 rows = ALIGN(ih, frame->input_height_align ?: 1U);
	u32 c_off = packed_in ? frame->input_y_offset :
		(frame->input_c_offset ?: (frame->input_stride * rows));
	u32 c_stride = packed_in ? frame->input_stride :
		(frame->input_c_stride ?: frame->input_stride);
	u8 in_order = frame->input_packed_order;
	bool in_vu = packed_in ? false : frame->input_nv21;
	bool out_vu = frame->output_nv21;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/*
	 * 802 vpss_sys_config_check (0x008212b4..0x0082150c):
	 *   - FOUR_PIX is required for iw > 1920 and CTS10 10-bit output,
	 *   - FOUR_PIX must remain 0 for PACKAGE input/output and SNR/TNR.
	 */
	if (!packed_in && !packed_out && !use_snr &&
	    (iw > 1920 || frame->output_ten_bit || do_scale))
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;

	/*
	 * Enable ZME for scaling, 4:2:0 <-> 4:2:2 chroma conversion, CTS10
	 * 10-bit output (802 vpss_hal_set_port_cfg_cts10_bit @ 0x0082a448),
	 * or LCHDR under FOUR_PIX (802 vpss_sys_config_check @ 0x00821454).
	 */
	enable_zme = cts10 || do_scale || in_422 != out_422 ||
		     (lchdr && (ctrl & HISTB_VPSS_CTRL_FOUR_PIX));

	if (do_crop || enable_zme) {
		ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_POS,
				      crop ? (((u32)crop->top << 16) |
					      crop->left) : 0);
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_SIZE,
				      ((sh - 1) << 16) | (sw - 1));
	}

	if (enable_zme) {
		u32 hratio = div_u64((u64)sw * HISTB_VPSS_ZME_H_RATIO_PRECISION,
				     ow);
		u32 vratio = div_u64((u64)sh * HISTB_VPSS_ZME_V_RATIO_PRECISION,
				     oh);
		u32 hcoef = histb_vpss_mv310_hcoef_offset(sw, ow);
		u32 ccoef = histb_vpss_mv310_vcoef_offset(sw, ow);
		u32 vcoef = histb_vpss_mv310_vcoef_offset(sh, oh);
		u32 hsp = HISTB_VPSS_ZME_H_LUMA_EN |
			  HISTB_VPSS_ZME_H_CHROMA_EN | hratio;
		u32 vsp = HISTB_VPSS_ZME_V_LUMA_EN |
			  HISTB_VPSS_ZME_V_CHROMA_EN;

		if (!cts10) {
			hsp |= HISTB_VPSS_ZME_H_LUMA_FIR_EN |
			       HISTB_VPSS_ZME_H_CHROMA_FIR_EN;
			vsp |= HISTB_VPSS_ZME_V_LUMA_FIR_EN |
			       HISTB_VPSS_ZME_V_CHROMA_FIR_EN;
		}
		/* 802 pq_hal_vpss_zme_reg_cfg: VSP[21]=1 for 4:2:0, 0 for 4:2:2. */
		if (!out_422)
			vsp |= HISTB_VPSS_ZME_FMT_420_OUT;

		ctrl3 |= HISTB_VPSS_CTRL3_ZME_EN;
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_ZME_OSIZE,
				      ((oh - 1) << 16) | (ow - 1));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LH,
				      lower_32_bits(vpss->zme_coef_dma + hcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LV,
				      lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CH,
				      lower_32_bits(vpss->zme_coef_dma + ccoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CV,
				      lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_ZME_CFG_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_ZME_HSP));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP, hsp);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP, vsp);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
	}

	if (lchdr) {
		histb_vpss_gk6323_configure_lchdr(vpss, frame->lchdr_mode,
						  transform &&
						  transform->lchdr_full_range);
		ctrl |= GK6323_VPSS_CTRL_HDR_IN;
	} else {
		/*
		 * 802 vpss_hal_lchdr_config (0x00828194): always load the
		 * zeroed 0x2400 block so a prior LCHDR job does not stay
		 * latched in hardware.
		 */
		histb_vpss_node_write(vpss, GK6323_VPSS_HDR_CFG_ADDR,
				      lower_32_bits(vpss->node_dma +
						    GK6323_VPSS_HDR_PARAM_BASE));
	}

	if (use_snr) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_snr_pq); i++)
			histb_vpss_node_write(vpss,
					      histb_vpss_gk6323_snr_pq[i].reg,
					      histb_vpss_gk6323_snr_pq[i].val);
		histb_vpss_gk6323_pq_apply_snr_db_dm(vpss, transform->pq_state);
		histb_vpss_node_write(vpss, GK6323_VPSS_SNR_CFG_ADDR,
				      lower_32_bits(vpss->node_dma +
						    GK6323_VPSS_SNR_PARAM_BASE));
		/*
		 * Match factory vpss_hal_set_2d_sdsecond_node: SNR consumes
		 * half-height 5-bpp MAD on Solo RCHN[5] with MAD_VFIR_EN=1
		 * and requires FOUR_PIX=0.
		 */
		histb_vpss_gk6323_solo_rchn(vpss, 5, snr_mad_iova,
					    iw, ih >> 1, snr_mad_stride);
		ctrl &= ~HISTB_VPSS_CTRL_FOUR_PIX;
		ctrl |= GK6323_VPSS_CTRL_SNR_EN | GK6323_VPSS_CTRL_BLK_DET_EN |
			GK6323_VPSS_CTRL_MAD_VFIR_EN;
	}

	/*
	 * Always keep STT_ADDR valid (never 0). When STT feedback is enabled,
	 * clear WCH_BYPASS[7] so hardware writes real stats via SMMU.
	 */
	if (stt_iova) {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(stt_iova));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS, 0);
	} else {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(vpss->stt_dma));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS,
				      GK6323_VPSS_WCH_STT_BYPASS);
	}
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	/* All RCHN channels (data, HFBC headers, low-2b planes) use SMMU. */
	histb_vpss_node_write(vpss, GK6323_VPSS_RCH_BYPASS, 0);

	/* MAC config: non-secure prot=2, progressive img_pro_mode=0, burst=0. */
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG,
			      GK6323_VPSS_MAC_CFG_DEFAULT);

	/*
	 * RCHN_CF (0x5080): dbypass/hbypass/2b_bypass all 0 (SMMU enabled).
	 * 802 cbb_rfrm_pixel_fmt_map (0x00821f5c): packed 4:2:2 uses type=0,
	 * order=0, and format=0xb(YUYV)/0xc(YVYU)/0xd(UYVY).
	 */
	rch_ctrl = GK6323_VPSS_RCH_EN | GK6323_VPSS_RCH_LM_RMODE_PROG |
		   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
			      packed_in ? (HISTB_VPSS_PACKED_YUYV + in_order) :
			      in_422 ? HISTB_VPSS_SP422 : HISTB_VPSS_SP420);
	if (tile)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_TYPE,
				       GK6323_VPSS_DATA_TYPE_TILE);
	if (read_10bit)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_BITW, 1);
	if (frame->input_hfbc)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_DCMP, 1);

	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, rch_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      ((ih - 1) << 16) | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma +
					    frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + c_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      (c_stride << 16) | frame->input_stride);

	if (frame->input_hfbc) {
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_Y,
				      lower_32_bits(frame->input_dma +
						    frame->input_head_y_offset));
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_C,
				      lower_32_bits(frame->input_dma +
						    frame->input_head_c_offset));
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_STRIDE,
				      (frame->input_head_stride << 16) |
				      frame->input_head_stride);
	}

	if (tile && read_10bit) {
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_Y,
				      lower_32_bits(frame->input_dma +
						    frame->input_low_y_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_C,
				      lower_32_bits(frame->input_dma +
						    frame->input_low_c_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_STRIDE,
				      (frame->input_low_stride << 16) |
				      frame->input_low_stride);
	}

	/* WCHN_OUT0 (0x5800): semi-planar linear 4:2:0/4:2:2 or CTS10 10-bit. */
	wch_ctrl = GK6323_VPSS_WCH_EN |
		   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
			      out_422 ? HISTB_VPSS_SP422 : HISTB_VPSS_SP420);
	if (frame->output_ten_bit) {
		wch_ctrl |= FIELD_PREP(GK6323_VPSS_WCH_BITW, 1);
		if (cts10)
			wch_ctrl |= GK6323_VPSS_WCH_CTS10;
	} else if (read_10bit) {
		/* Enable hardware dithering for 10-bit -> 8-bit conversion. */
		wch_ctrl |= GK6323_VPSS_WCH_DITHER_EN |
			    GK6323_VPSS_WCH_DITHER_MODE;
	}
	if (in_vu != out_vu)
		wch_ctrl |= GK6323_VPSS_WCH_UV_INVERT;
	if (transform) {
		if (transform->flips & HISTB_VPSS_OUTPUT_MIRROR)
			wch_ctrl |= GK6323_VPSS_WCH_MIRROR;
		if (transform->flips & HISTB_VPSS_OUTPUT_FLIP)
			wch_ctrl |= GK6323_VPSS_WCH_FLIP;
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, wch_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      ((oh - 1) << 16) | (ow - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(packed_out ? output_dma :
					    output_dma + output_stride * oh));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      (output_stride << 16) | output_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
}

static void histb_vpss_build_rotation(struct histb_vpss *vpss,
				      const struct histb_vpss_frame *frame,
				      u32 rotate, bool chroma)
{
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_PROT_NONSECURE |
		   HISTB_VPSS_CTRL_ROTATE_EN |
		   (chroma ? HISTB_VPSS_CTRL_ROTATE_C : HISTB_VPSS_CTRL_ROTATE_Y);
	u32 in_stride = frame->input_stride, out_stride = frame->output_stride;

	/* BSP SetRotateNode uses the same full-frame layout for both passes. */
	if (rotate == 270)
		ctrl |= HISTB_VPSS_CTRL_ROTATE_270;
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (frame->input_height - 1) << 16 | (frame->input_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + in_stride * frame->input_height));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE, in_stride << 16 | in_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(frame->output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(frame->output_dma + out_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE, out_stride << 16 | out_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_program_node_smmu(vpss);
}

/*
 * One field of the de-interlacer's four-deep history.
 *
 * A field lives inside a frame-sized surface.  VPSS_IMG_CopyAddr() advances
 * the bottom field's luma and chroma addresses by one pitch; the caller has
 * already applied that offset to @dma.  CTRL.bfield_mode still identifies the
 * parity of the field being processed.  The chroma plane sits a whole woven
 * frame height away from the luma address of the same parity.
 */
static void histb_vpss_dei_field(struct histb_vpss *vpss, u32 ctrl_off,
				 u32 y_off, u32 c_off, u32 stride_off,
				 dma_addr_t dma, u32 field_stride,
				 u32 chroma_off)
{
	histb_vpss_node_write(vpss, ctrl_off, 0 /* linear, not tiled */);
	histb_vpss_node_write(vpss, y_off, lower_32_bits(dma));
	histb_vpss_node_write(vpss, c_off, lower_32_bits(dma + chroma_off));
	histb_vpss_node_write(vpss, stride_off,
			      field_stride | field_stride << 16);
}

/*
 * Hardware de-interlace: four consecutive fields in, one progressive frame
 * out.  The block lives in the VPSS at DIECTRL (0x1000) and is switched on
 * with VPSS_CTRL bit 7; it shares the input field registers with the ZME
 * path this driver already uses, which is why it cannot run as an
 * independent node at the same time as a scaler job.
 *
 * The tuning words below are the vendor's default PQ register image, folded
 * Apply the CV200 default VPSS PQ table row by row (one row per bitfield)
 * by read-modify-writing each field into its target node register word
 * offset, so the whole table lands in the register image in table order.
 * VPSS_REG_ResetAppReg() then copies that image over every node it hands to
 * the engine (memcpy(node, pstPqCfg, sizeof(VPSS_REG_S))), which is why a
 * node carries the tuning words of *every* block the VPSS owns and not just
 * those of the block the job uses: DEI and FMD at 0x1000, DB/DM/DR/DS at
 * 0x2500, SNR at 0x3000, TNR at 0x3800.
 *
 * The rows are the ones drv_pq.c registers as REG_TYPE_VPSS - DEI, FMD, DB,
 * DM, DR, DS, SNR and TNR register blocks that reside inside the VPSS
 * node register map. The remaining VDP modules (SHARPNESS, ACM/COLOR, DCI, ARTDS, the
 * VDP's CSC) are REG_TYPE_VDP and are not part of the node.
 *
 * DM and SNR have source-size variants. This image carries the common and
 * SD words; histb_vpss_pq_hd overrides the FHD words within the 1920x1088
 * limit enforced by this driver's DEI interface.
 */
struct histb_vpss_pq_default {
	u32 reg;
	u32 value;
};

static const struct histb_vpss_pq_default histb_vpss_pq_defaults[] = {
	{ 0x0000, 0x00000800u }, { 0x1000, 0x05002000u }, { 0x1004, 0x08000092u }, { 0x1008, 0xfec00200u },
	{ 0x100c, 0x00000002u }, { 0x1010, 0x0008021eu }, { 0x1014, 0x0008021eu }, { 0x1018, 0x1b201828u },
	{ 0x101c, 0x0b0c0f12u }, { 0x1020, 0x06070809u }, { 0x1024, 0x00030505u }, { 0x102c, 0x87766556u },
	{ 0x1030, 0x08888888u }, { 0x1034, 0x13880420u }, { 0x1038, 0x00000000u }, { 0x103c, 0x183eff00u },
	{ 0x1040, 0xffd09010u }, { 0x1044, 0x4020ffffu }, { 0x1048, 0x20000081u }, { 0x104c, 0x40404030u },
	{ 0x1050, 0x000d0022u }, { 0x1054, 0x01000000u }, { 0x1058, 0xa00a0fffu }, { 0x105c, 0x00001e40u },
	{ 0x1060, 0xffff4808u }, { 0x1064, 0x4000ffffu }, { 0x1068, 0x00000008u }, { 0x106c, 0x40404040u },
	{ 0x1070, 0xffff4808u }, { 0x1074, 0x4000ffffu }, { 0x1078, 0x00000008u }, { 0x107c, 0x40404040u },
	{ 0x1080, 0x00800080u }, { 0x1084, 0x000e3000u }, { 0x1088, 0x00073088u }, { 0x108c, 0x00084086u },
	{ 0x1090, 0x4008408cu }, { 0x1094, 0x2008f08eu }, { 0x1098, 0x40086087u }, { 0x109c, 0xff020010u },
	{ 0x10a0, 0x10000600u }, { 0x10a4, 0x10104010u }, { 0x10a8, 0x40084010u }, { 0x10ac, 0x03ff4040u },
	{ 0x10b0, 0x00000080u }, { 0x10b4, 0x00100000u }, { 0x10b8, 0x00100030u }, { 0x10bc, 0x00500070u },
	{ 0x10c0, 0x11c140c4u }, { 0x10c4, 0x00060164u }, { 0x10c8, 0x20201008u }, { 0x10cc, 0x00143214u },
	{ 0x10d0, 0x00000006u }, { 0x10d4, 0x01e00000u }, { 0x10d8, 0x00402008u }, { 0x10dc, 0x0010105au },
	{ 0x10e0, 0x00000010u }, { 0x10e4, 0x80402010u }, { 0x10e8, 0x20100804u }, { 0x10ec, 0x00200f14u },
	{ 0x10f0, 0x00000020u }, { 0x10f4, 0x00000000u }, { 0x10f8, 0x00000000u }, { 0x10fc, 0x03ffddffu },
	{ 0x1100, 0x00907effu }, { 0x1104, 0x01820100u }, { 0x1108, 0x00000cffu }, { 0x110c, 0x00508191u },
	{ 0x1110, 0x00045088u }, { 0x1114, 0x00000000u }, { 0x1118, 0x00064814u }, { 0x111c, 0x01310c10u },
	{ 0x1120, 0x01480f08u }, { 0x1124, 0x08410107u }, { 0x1128, 0x00c08808u }, { 0x112c, 0x01020040u },
	{ 0x1130, 0x0400c140u }, { 0x1134, 0x0101fea0u }, { 0x1138, 0x187a4010u }, { 0x113c, 0x100040ffu },
	{ 0x1140, 0x00001244u }, { 0x1144, 0x7c444412u }, { 0x1148, 0x00cc3200u }, { 0x114c, 0x02101120u },
	{ 0x1150, 0x00002410u }, { 0x1154, 0x000405fcu }, { 0x1158, 0x038e1410u }, { 0x115c, 0x10801100u },
	{ 0x1160, 0x40201008u }, { 0x1164, 0x20402020u }, { 0x1168, 0x0001411fu }, { 0x116c, 0x10824210u },
	{ 0x1170, 0x00000000u }, { 0x1174, 0x000001e8u }, { 0x1178, 0x00041488u }, { 0x117c, 0x41000000u },
	{ 0x1180, 0x00000000u }, { 0x1184, 0x20ffffffu }, { 0x1188, 0x00000c10u }, { 0x118c, 0x00000000u },
	{ 0x1190, 0x0008408cu }, { 0x1194, 0x00001000u }, { 0x1198, 0x00000014u }, { 0x2500, 0x0225a43fu },
	{ 0x258c, 0x00000110u }, { 0x2590, 0x00063210u }, { 0x2594, 0x0c8531d0u }, { 0x2598, 0x00000044u },
	{ 0x259c, 0x16c6b9f0u }, { 0x25a0, 0x02329d2au }, { 0x25a4, 0x0000012au }, { 0x25b4, 0x18c6b9f0u },
	{ 0x25b8, 0x0a63a54bu }, { 0x25bc, 0x04221085u }, { 0x25c0, 0x00110842u }, { 0x25c4, 0x00000000u },
	{ 0x25c8, 0x21084210u }, { 0x25cc, 0x00010990u }, { 0x25d0, 0x00000000u }, { 0x25d4, 0x0c8531d0u },
	{ 0x25d8, 0x00000044u }, { 0x25dc, 0x1c180c08u }, { 0x25e0, 0x78502824u }, { 0x25e4, 0x0e0681e0u },
	{ 0x25e8, 0x06338070u }, { 0x25f0, 0x2881c200u }, { 0x25f4, 0x00000f2cu }, { 0x25f8, 0x00001020u },
	{ 0x25fc, 0x00403420u }, { 0x2600, 0x00028000u }, { 0x2604, 0x00000000u }, { 0x2608, 0x00000000u },
	{ 0x260c, 0x00000000u }, { 0x2610, 0x88888884u }, { 0x2614, 0x00246888u }, { 0x2618, 0x00002460u },
	{ 0x261c, 0x00000000u }, { 0x2620, 0x00000008u }, { 0x2624, 0x00000000u }, { 0x2628, 0x00000000u },
	{ 0x2640, 0x00202020u }, { 0x2644, 0x00101010u }, { 0x2648, 0xca752100u }, { 0x264c, 0xfffeeddcu },
	{ 0x2650, 0x00101014u }, { 0x2654, 0x03c0b45au }, { 0x2658, 0x00030010u }, { 0x265c, 0x00070050u },
	{ 0x2660, 0x000b0090u }, { 0x2664, 0x000000d0u }, { 0x2668, 0x00030010u }, { 0x266c, 0x00070050u },
	{ 0x2670, 0x000b0090u }, { 0x2674, 0x000000d0u }, { 0x2678, 0x00030010u }, { 0x267c, 0x00070050u },
	{ 0x2680, 0x000b0090u }, { 0x2684, 0x000000d0u }, { 0x2688, 0x10101006u }, { 0x2700, 0x00021498u },
	{ 0x2704, 0x02115000u }, { 0x2708, 0x20100804u }, { 0x270c, 0x00481240u }, { 0x2710, 0x56888888u },
	{ 0x2714, 0x68888888u }, { 0x2718, 0x00000011u }, { 0x271c, 0xa4480000u }, { 0x2720, 0x00100802u },
	{ 0x2724, 0x2400781eu }, { 0x2728, 0x0280c819u }, { 0x272c, 0x0a000000u }, { 0x2730, 0x0000a014u },
	{ 0x2734, 0x00000000u }, { 0x2738, 0x00006775u }, { 0x273c, 0x00060202u }, { 0x2740, 0x01802008u },
	{ 0x2760, 0x00406006u }, { 0x2764, 0x01040584u }, { 0x2768, 0x0062c287u }, { 0x276c, 0x00010506u },
	{ 0x2770, 0x0005502du }, { 0x2774, 0x000c050au }, { 0x2778, 0x00b45b00u }, { 0x277c, 0x00082605u },
	{ 0x2780, 0x000a2d05u }, { 0x2784, 0x005a5a08u }, { 0x2788, 0x00140505u }, { 0x278c, 0x01401008u },
	{ 0x2790, 0x0040120au }, { 0x2794, 0x027102d0u }, { 0x2798, 0x01600000u }, { 0x279c, 0x00000020u },
	{ 0x27a0, 0x00000001u }, { 0x27a4, 0x00004c16u }, { 0x27b8, 0x04600000u }, { 0x2800, 0x00000018u },
	{ 0x2804, 0x03206406u }, { 0x2808, 0x0020c278u }, { 0x280c, 0x0c441208u }, { 0x2810, 0x23002820u },
	{ 0x2814, 0x00803c11u }, { 0x2818, 0x00014121u }, { 0x281c, 0x000008f0u }, { 0x2820, 0x00005000u },
	{ 0x2824, 0x00302820u }, { 0x2828, 0x000c1430u }, { 0x282c, 0x000c1430u }, { 0x2830, 0x02207838u },
	{ 0x2834, 0x05032008u }, { 0x2838, 0x00007850u }, { 0x283c, 0x1045b878u }, { 0x2840, 0x001e1f20u },
	{ 0x2844, 0x03211402u }, { 0x2848, 0x00000c14u }, { 0x284c, 0x00308064u }, { 0x2850, 0x005a5080u },
	{ 0x2854, 0x00ffab00u }, { 0x2858, 0x0000003eu }, { 0x285c, 0x000000c8u }, { 0x2860, 0x01428190u },
	{ 0x2864, 0x000a0322u }, { 0x2868, 0x010228f8u }, { 0x3000, 0x08001046u }, { 0x3004, 0x0400a008u },
	{ 0x3008, 0x3ff3fc80u }, { 0x300c, 0x00102040u }, { 0x3010, 0x00002040u }, { 0x3014, 0x00000000u },
	{ 0x3018, 0x00000000u }, { 0x301c, 0x0000007fu }, { 0x3020, 0x01f03c07u }, { 0x3024, 0x0ff1fc3fu },
	{ 0x3028, 0x000ffdffu }, { 0x302c, 0x0048a100u }, { 0x3030, 0x0003fb9eu }, { 0x3034, 0x00406080u },
	{ 0x3038, 0x00112030u }, { 0x303c, 0x00000fc0u }, { 0x3040, 0x00002ce4u }, { 0x3044, 0x00000000u },
	{ 0x3048, 0x00001882u }, { 0x304c, 0x0000571bu }, { 0x3050, 0x00000421u }, { 0x3054, 0x00004ab8u },
	{ 0x3058, 0x00000020u }, { 0x305c, 0x000000ffu }, { 0x3060, 0x00000000u }, { 0x3064, 0x00000087u },
	{ 0x3068, 0x00000000u }, { 0x306c, 0x00000022u }, { 0x3070, 0x00000003u }, { 0x3074, 0x00000400u },
	{ 0x3078, 0x00000007u }, { 0x307c, 0x00000007u }, { 0x3080, 0x00000000u }, { 0x3084, 0x00000000u },
	{ 0x3088, 0x00000000u }, { 0x308c, 0x00000000u }, { 0x3090, 0x00000000u }, { 0x3094, 0x00000000u },
	{ 0x3098, 0x00000000u }, { 0x309c, 0x00000000u }, { 0x30a0, 0x00000000u }, { 0x30a4, 0x00000000u },
	{ 0x30a8, 0x00000000u }, { 0x30ac, 0x00000000u }, { 0x30b0, 0x00000000u }, { 0x30b4, 0x00000000u },
	{ 0x30b8, 0x00000000u }, { 0x30bc, 0x00000000u }, { 0x30c0, 0x00000000u }, { 0x30c4, 0x00000000u },
	{ 0x30c8, 0x00000000u }, { 0x30cc, 0x00000000u }, { 0x30d0, 0x00000000u }, { 0x3800, 0x04202bc2u },
	{ 0x3804, 0x8003fc00u }, { 0x3808, 0x0600e005u }, { 0x380c, 0x0003fc90u }, { 0x3810, 0x04008000u },
	{ 0x3814, 0x0ff3fc80u }, { 0x3818, 0x0000501au }, { 0x381c, 0x0000380cu }, { 0x3820, 0x0003fc00u },
	{ 0x3824, 0x0600e005u }, { 0x3828, 0x0003fc90u }, { 0x382c, 0x04008000u }, { 0x3830, 0x0ff3fc80u },
	{ 0x3834, 0x0000501au }, { 0x3838, 0x0000380cu }, { 0x383c, 0x000ffc00u }, { 0x3840, 0x02008078u },
	{ 0x3844, 0x00008020u }, { 0x3848, 0x10009018u }, { 0x384c, 0x3fffffffu }, { 0x3850, 0x0000038bu },
	{ 0x3854, 0x00000000u }, { 0x3858, 0x000ffc00u }, { 0x385c, 0x02008020u }, { 0x3860, 0x00008020u },
	{ 0x3864, 0x0c819001u }, { 0x3868, 0x3ff6412cu }, { 0x386c, 0x00000000u }, { 0x3870, 0x00000000u },
	{ 0x3874, 0x02190182u }, { 0x3878, 0x02190182u }, { 0x3974, 0x00008000u }, { 0x3978, 0x00200000u },
	{ 0x397c, 0x00008000u }, { 0x3980, 0x0140140au }, { 0x3984, 0x0000801bu }, { 0x3988, 0x02001000u },
	{ 0x398c, 0x03f0e82eu }, { 0x3990, 0x000027ecu }, { 0x3994, 0x00001c08u }, { 0x3998, 0x00008000u },
	{ 0x399c, 0x0140140au }, { 0x39a0, 0x0000801bu }, { 0x39a4, 0x02001000u }, { 0x39a8, 0x03f0e82eu },
	{ 0x39ac, 0x000027bau }, { 0x39b0, 0x00001c08u }, { 0x39b4, 0x69cffc20u }, { 0x39b8, 0x00000282u },
	{ 0x39bc, 0x00008000u }, { 0x39c0, 0x00000000u }, { 0x39c4, 0x00004000u }, { 0x39c8, 0x00008000u },
	{ 0x39cc, 0x00000000u }, { 0x39d0, 0x00008000u }, { 0x39d4, 0x00000000u }, { 0x39d8, 0x00006400u },
	{ 0x39dc, 0x00007000u }, { 0x39e0, 0x00004000u }, { 0x39e4, 0x02200006u }, { 0x39e8, 0x00000c00u },
	{ 0x3e40, 0x06070707u }, { 0x3e44, 0x08070706u }, { 0x3e48, 0x0c0b0a09u }, { 0x3e4c, 0x11100f0du },
	{ 0x3e50, 0x15141312u }, { 0x3e54, 0x19181716u }, { 0x3e58, 0x1d1c1b1au }, { 0x3e5c, 0x1f1f1f1eu },
	{ 0x3e60, 0x06070707u }, { 0x3e64, 0x08070706u }, { 0x3e68, 0x0c0b0a09u }, { 0x3e6c, 0x11100f0du },
	{ 0x3e70, 0x15141312u }, { 0x3e74, 0x19181716u }, { 0x3e78, 0x1d1c1b1au }, { 0x3e7c, 0x1f1f1f1eu },
};

/*
 * VPSS SNR FHD overrides: diredgesmoothen (0x3000 bit 14) and the eight
 * winmeanhordiffthrdir* window thresholds, which the HD set raises from 0 to
 * 500.  Row order matches the table's, so they are applied over the image
 * above.
 */
static const struct histb_vpss_pq_default histb_vpss_pq_hd[] = {
	{ 0x3000, 0x08005046u }, { 0x3098, 0x0007d000u }, { 0x30a0, 0x0007d000u }, { 0x30a8, 0x0007d000u },
	{ 0x30b0, 0x0007d000u }, { 0x30b8, 0x0007d000u }, { 0x30c0, 0x0007d000u }, { 0x30c8, 0x0007d000u },
	{ 0x30d0, 0x0007d000u },
};

static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_defaults); i++)
		histb_vpss_node_write(vpss, histb_vpss_pq_defaults[i].reg,
				      histb_vpss_pq_defaults[i].value);
	if (width > 720)
		for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_hd); i++)
			histb_vpss_node_write(vpss, histb_vpss_pq_hd[i].reg,
					      histb_vpss_pq_hd[i].value);
}

static void histb_vpss_cv200_init(struct histb_vpss *vpss)
{
	histb_vpss_program_smmu(vpss, true);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + HISTB_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static const struct histb_vpss_backend histb_vpss_cv200_backend = {
	.int_mask_reg = HISTB_VPSS_INT_MASK,
	.int_all = HISTB_VPSS_INT_ALL,
	.int_done = HISTB_VPSS_INT_DONE,
	.int_error = HISTB_VPSS_INT_ERROR,
	.irq_enable = 0xfe,
	.dma_bits = 30,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_cv200_init,
	.load_coefficients = histb_vpss_load_zme_coefficients,
};

static const struct histb_vpss_backend histb_vpss_mv310_backend = {
	.mv310 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_mv310_dma_valid,
	.init = histb_vpss_mv310_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
	.detile = histb_vpss_mv310_detile,
};

static const struct histb_vpss_backend histb_vpss_gk6323_backend = {
	.gk6323 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_gk6323_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
};

int histb_vpss_dei(struct histb_vpss *vpss,
		   const struct histb_vpss_dei_frame *frame,
		   dma_addr_t output_dma)
{
	u32 stride = frame ? frame->stride : 0;
	u32 output_stride = frame ? frame->output_stride : 0;
	u32 field_stride;
	u32 chroma_off;
	u32 st_stride;
	u32 st_slot;
	u32 ctrl;
	u32 pnext_ack;
	unsigned long timeout;
	int ret;

	if (!vpss || !frame || !frame->width || !frame->height || !stride ||
	    !output_stride)
		return -EINVAL;
	if (vpss->backend->mv310)
		return histb_vpss_mv310_dei(vpss, frame, output_dma);
	if (vpss->backend->gk6323)
		return histb_vpss_gk6323_dei(vpss, frame, output_dma);
	if (frame->width > HISTB_VPSS_DEI_MAX_WIDTH || frame->width & 1 ||
	    frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2)
		return -EINVAL;
	if (stride & 15 || stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (output_stride & 15 ||
	    output_stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (stride > U16_MAX || output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (upper_32_bits(frame->ref_dma) || upper_32_bits(frame->cur_dma) ||
	    upper_32_bits(frame->nxt1_dma) || upper_32_bits(frame->nxt2_dma) ||
	    upper_32_bits(output_dma))
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->ref_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->cur_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt1_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt2_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(output_dma,
					      (size_t)output_stride * frame->height * 3))
		return -ERANGE;

	/*
	 * frame->height is the height of one field; the block reads a field out
	 * of the woven frame that holds it, so the image it is given is the
	 * whole frame.  VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace
	 * configuration - halves this on the way in:
	 *
	 *   SetImgSize(width, stInInfo.u32Height * 2, ...)
	 *   SetImgStride(LAST/CUR/NEXT1/NEXT2, u32Stride_Y, ...)
	 *
	 * i.e. the image size counts the woven frame's lines and the line step
	 * is the frame pitch, with bfield/bfield_first/bfield_mode telling the
	 * block which of the two fields to take from it.  Passing the field
	 * height instead makes the block treat half a field as its input.
	 */
	field_stride = stride;
	chroma_off = stride * frame->height * 2;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}

	ret = histb_vpss_prepare_dei_st(vpss, frame->width, frame->height);
	if (ret < 0)
		goto put;

	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * frame->height;

	/* VPSS_NEXT points to the complete register image in DMA memory. */
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/*
	 * VPSS_REG_ResetAppReg(): the BSP starts every node as a copy of the
	 * whole PQ register image, so the de-interlacer is handed a node whose
	 * DB, SNR and TNR parameter regions are filled in as well.  Those
	 * regions are what the blocks' own state machines read, and leaving
	 * them at zero is the one thing that still differed from the BSP with
	 * the whole DEI block byte for byte correct: the engine loaded the
	 * node, the DEI words appeared in the register file, and the block
	 * stayed idle - diesta (0x1028) = 0, rawint = 0, eof count = 0.
	 *
	 * Everything written after this point is one of the HAL's SetXXX()
	 * calls, which VPSS_HAL_SetNode_H265_Step2_Dei() issues *after*
	 * VPSS_REG_ResetAppReg(), so they override individual fields of this
	 * image and never the other way round.
	 */
	histb_vpss_load_pq(vpss, frame->width);

	if (frame->pq.sharpness && frame->pq.sharpness != 50) {
		u32 boost = (frame->pq.sharpness > 50) ? (frame->pq.sharpness - 50) : 0;

		histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE + 0x08,
				      0xfec00200u + (boost << 8));
	}
	if (frame->pq.brightness && frame->pq.brightness != 50) {
		s32 b_offset = ((s32)frame->pq.brightness - 50) * 4;
		u32 bk = 0x02080200;

		if (b_offset > 0)
			bk += (u32)b_offset;
		else
			bk -= (u32)(-b_offset);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, bk);
	}

	/*
	 * VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace configuration
	 * for this block - is what the control word below reproduces:
	 *
	 *   SetImgReadMod(TRUE)   CTRL.bfield[31]
	 *   EnDei(TRUE)           CTRL.dei_en[7]
	 *   SetDeiTopFirst()      CTRL.bfield_first[29]
	 *   SetDeiFieldMode()     CTRL.bfield_mode[30]
	 *   SetMode(4-field)      DIECTRL.die_l_mode/die_c_mode = 1
	 *   SetDeiParaAddr()      VPSS_DEI_ADDR = node + 0x1000
	 *   SetIglbEn(TRUE)       CTRL.igbm_en[26]
	 *   SetIfmdEn(TRUE)       CTRL.ifmd_en[25]
	 *
	 * and the port, dbm and four_pix bits come from the same node's
	 * SetPortCfg()/SetDbmEn()/ResetAppReg().
	 */
	ctrl = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);
	ctrl |= HISTB_VPSS_CTRL_DEI_EN | HISTB_VPSS_CTRL_OUTPUT_EN;
	/* The BSP's linear four-field node leaves four_pix_en clear. */
	ctrl &= ~(u32)HISTB_VPSS_CTRL_FOUR_PIX;
	/* The ordinary four-field mode has no motion-compensation feedback. */
	ctrl &= ~(u32)(HISTB_VPSS_CTRL_MCDI_EN | HISTB_VPSS_CTRL_MEDS_EN);
	ctrl |= HISTB_VPSS_CTRL_BFIELD;		/* SetImgReadMod(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IGBM_EN;	/* SetIglbEn(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IFMD_EN;	/* SetIfmdEn(HI_TRUE) */
	if (!frame->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (frame->bottom_field)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;	/* SetDeiFieldMode */
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_MODE;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	/* VPSS_REG_SetStRdAddr/SetStWrAddr/SetStStride - motion statistics. */
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_RD_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    (vpss->dei_st_seq % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_WR_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    ((vpss->dei_st_seq + 1) % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, st_stride);
	vpss->dei_st_seq++;
	/*
	 * The de-interlaced frame leaves through the port - VHD0YADDR/CADDR/
	 * STRIDE/SIZE and CTRL.vhd0_en below - which is what both of the BSP's
	 * de-interlace nodes do.  VPSS_NX2Y_LB_ADDR/NX2C_LB_ADDR/NX2_LB_STRIDE
	 * are the luma/chroma low-bit planes of a 10-bit input and remain clear
	 * for an 8-bit input.
	 */
	/*
	 * SetImgSize() of the de-interlace node: the image is the woven frame
	 * the four fields live in, not one field of it.  With bfield set, the
	 * block takes the field it wants out of that frame; giving it the field
	 * height instead makes it process half a field's worth of lines.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      ((frame->height * 2) - 1) << 16 |
			      (frame->width - 1));

	/* The four fields, in the same group-of-four layout as the registers. */
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_REF_CTRL,
			     HISTB_VPSS_DEI_REFYADDR, HISTB_VPSS_DEI_REFCADDR,
			     HISTB_VPSS_DEI_REFSTRIDE, frame->ref_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, frame->cur_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT1_CTRL,
			     HISTB_VPSS_DEI_NXT1YADDR, HISTB_VPSS_DEI_NXT1CADDR,
			     HISTB_VPSS_DEI_NXT1STRIDE, frame->nxt1_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT2_CTRL,
			     HISTB_VPSS_DEI_NXT2YADDR, HISTB_VPSS_DEI_NXT2CADDR,
			     HISTB_VPSS_DEI_NXT2STRIDE, frame->nxt2_dma,
			     field_stride, chroma_off);

	/* Follow VPSS_HAL_SetFieldNode() for field-node pipeline state. */
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	/*
	 * H.265 Step2 programs NEXT2_FIELD here.  The register helper maps
	 * that channel to ref_nxt_pix_bitw (bit 22), not in_pix_bitw (bit 21).
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
			      frame->ten_bit ? HISTB_VPSS_CTRL2_REF_NXT_BITW : 0);
	/* CTRL3: no input crop. */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, 0);

	/* The block reads its own tuning block from inside the register map. */
	/*
	 * VPSS_REG_SetDeiParaAddr(): the address the block fetches its tuning
	 * block from.  The BSP computes it as
	 *
	 *   u32AppPhy + VPSS_REG_SIZE_CALC(VPSS_CTRL, VPSS_DIECTRL)
	 *             - sizeof(HI_U32)
	 *
	 * and VPSS_REG_SIZE_CALC() adds sizeof(HI_U32) back, so the value is
	 * the plain offset of VPSS_DIECTRL inside the node: 0x1000.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));

	/* Configure the remaining field-node pipeline stages. */
	{
		u32 c = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);

		/* SetProtEn(FALSE) selects prot=2; zero is the secure encoding. */
		c &= ~(u32)(HISTB_VPSS_CTRL_PROT | HISTB_VPSS_CTRL_RFR_EN |
			    HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_SNR_EN);
		c |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* Match the four-field HAL's DBM size gate. */
		c &= ~(u32)HISTB_VPSS_CTRL_DBM_EN;
		if (frame->width > 128 && frame->height > 64)
			c |= HISTB_VPSS_CTRL_DBM_EN;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, c);

		/* SetDcmpEn(FALSE) - no compressed frame store. */
		histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL, 0);

		/*
		 * VPSS_REG_SetAlgParaAddr(): every BSP node builder calls it,
		 * and it is what gives the DBM and SNR blocks a parameter
		 * block to fetch.  The value is the plain offset of the
		 * block's first register inside the node - VPSS_DB_CTRL at
		 * 0x2500 and VPSS_SNR_ENABLE at 0x3000 (VPSS_REG_SIZE_CALC()
		 * adds back the word it subtracts).
		 */
		histb_vpss_node_write(vpss, HISTB_VPSS_DBM_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_DB_PARA));
		histb_vpss_node_write(vpss, HISTB_VPSS_SNR_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_SNR_PARA));
	}

	/* SetRefWidth / SetRefHight encode both dimensions as value minus one. */
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
				      ((((frame->height * 2) - 1) & 0x1fff) << 16) |
				      ((frame->width - 1) & 0x1fff));

	/* IGBM/IFMD write statistics to the region after the motion ring. */
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(vpss->dei_st_dma + vpss->dei_st_size -
					    HISTB_VPSS_STT_W_SIZE));
	u32 out_w = frame->target_width ? frame->target_width : frame->width;
	u32 out_h = frame->target_height ? frame->target_height : (frame->height * 2);

	histb_vpss_config_dei_port(vpss, frame->width, frame->height * 2,
				   out_w, out_h);
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3800));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3b00));
	/* Match the HAL's interrupt setup: EOF_END/IP_USED finish the job. */
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xfe);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(HISTB_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	/* VPSS_HAL_SetClockEn() writes the same mask to the live window. */
	writel(0xfe, vpss->regs + HISTB_VPSS_INT_MASK);
	/* The BSP submits the chain through live PNEXT and START registers. */
	/* Bypass only when no identity SMMU page tables are available. */
	histb_vpss_program_node_smmu(vpss);

	/*
	 * Port/VHD0 output: the de-interlaced frame is one progressive frame of
	 * twice the field height, written to the caller's surface at the
	 * caller's pitch.  VPSS_HAL_SetPortCfg() is the vendor's version -
	 * SetFrmSize(h, w), SetFrmAddr(Y, C), SetFrmStride(outYStride, ...),
	 * SetFrmFormat(format), EnPort(TRUE) - and it uses the *destination*
	 * stride, not the input's.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_SIZE,
			      ((out_h - 1) << 16) | (out_w - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_Y_ADDR, lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_C_ADDR,
			      lower_32_bits(output_dma + output_stride * out_h));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_STRIDE,
			      output_stride << 16 | output_stride);
	{
		u32 c2 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL2) &
			 ~(u32)HISTB_VPSS_CTRL2_VHD0_FORMAT;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
				      c2 | (HISTB_VPSS_FMT_420 << 12));
	}
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_CTRL,
			      HISTB_VPSS_OUTPUT_DITHER |
			      HISTB_VPSS_OUTPUT_DITHER_ROUND);

	/*
	 * With MCDI off the block never touches the block-motion, region-motion
	 * or projection buffers, so they stay clear: VPSS_HAL_SetNode_H265_
	 * Step2_Dei() leaves them at zero too, and only VPSS_HAL_SetMcDeiCfg()
	 * fills them in, from buffers sized by the MCDI allocator.
	 */

	/* This job has one node, at index zero, and no following node. */
	histb_vpss_node_write(vpss, HISTB_VPSS_NODE_ID, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_START, 1);
	/* Keep the live window's port copy consistent as the BSP does. */
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3),
	       vpss->regs + HISTB_VPSS_CTRL3);
	writel(0, vpss->regs + HISTB_VPSS_VHD0CROP_POS);
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_SIZE),
	       vpss->regs + HISTB_VPSS_VHD0CROP_SIZE);
	/* Publish the complete node before starting the engine. */
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	/* Match VPSS_DRV_Set_VPSS_PNEXT()'s posted-write readback. */
	pnext_ack = readl(vpss->regs + HISTB_VPSS_NEXT);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		{
			unsigned int q;

			dev_err(vpss->dev,
				"dei timed out: intstate=%#x intmask=%#x pnext=%#x ack=%#x start=%#x ctrl=%#x\n",
				readl(vpss->regs + HISTB_VPSS_INT_STATE),
				readl(vpss->regs + HISTB_VPSS_INT_MASK),
				readl(vpss->regs + HISTB_VPSS_NEXT),
				pnext_ack,
				readl(vpss->regs + HISTB_VPSS_START),
				readl(vpss->regs + HISTB_VPSS_CTRL));
			/* Record raw status and the field slots latched from the node. */
			dev_err(vpss->dev,
				"dei raw=%#x eofcnt=%#x ctrl2=%#x ctrl3=%#x imgsize=%#x refsize=%#x nodeid=%#x\n",
				readl(vpss->regs + HISTB_VPSS_RAW_INT),
				readl(vpss->regs + HISTB_VPSS_EOF_CNT),
				readl(vpss->regs + HISTB_VPSS_CTRL2),
				readl(vpss->regs + HISTB_VPSS_CTRL3),
				readl(vpss->regs + HISTB_VPSS_IMG_SIZE),
				readl(vpss->regs + HISTB_VPSS_REFSIZE),
				readl(vpss->regs + HISTB_VPSS_NODE_ID));
			dev_err(vpss->dev,
				"dei stra=%#x stwa=%#x stst=%#x stt=%#x dbm=%#x snr=%#x tnr=%#x dei=%#x zme=%#x misc=%#x to=%#x\n",
				readl(vpss->regs + HISTB_VPSS_ST_RD_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_WR_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_STRIDE),
				readl(vpss->regs + HISTB_VPSS_STT_W_ADDR),
				readl(vpss->regs + HISTB_VPSS_DBM_ADDR),
				readl(vpss->regs + HISTB_VPSS_SNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_TNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_DEI_ADDR),
				readl(vpss->regs + HISTB_VPSS_ZME_ADDR),
				readl(vpss->regs + HISTB_VPSS_MISC),
				readl(vpss->regs + HISTB_VPSS_TIMEOUT));
			for (q = 0x100; q < 0x140; q += 16)
				dev_err(vpss->dev,
					"fld[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1000; q < 0x10d0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1100; q < 0x11a0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			/* diesta: the de-interlacer's own state machine. */
			dev_err(vpss->dev, "dei diesta=%#x\n",
				readl(vpss->regs + HISTB_VPSS_DIESTA));
			histb_vpss_dump_state(vpss, "dei");
			/* Dump the PQ parameter regions at their node offsets. */
			{
				static const u32 pq_dump[] = {
					0x2000, 0x2500, 0x2600, 0x2700,
					0x2800, 0x3000, 0x3800, 0x3b00
				};
				unsigned int d;

				for (d = 0; d < ARRAY_SIZE(pq_dump); d++)
					for (q = pq_dump[d]; q < pq_dump[d] + 0x20;
					     q += 16)
						dev_err(vpss->dev,
							"pq[%04x]=%08x %08x %08x %08x\n",
							q, readl(vpss->regs + q),
							readl(vpss->regs + q + 4),
							readl(vpss->regs + q + 8),
							readl(vpss->regs + q + 12));
			}
			/*
			 * The vendor dumps VPSS_DEBUG0 when its logic times
			 * out; DEBUG22 carries vpss_zme_done and DEBUG27 the
			 * per-channel command counters, which is where a stuck
			 * DDR access shows up.
			 */
			for (q = 0x4000; q < 0x4070; q += 16)
				dev_err(vpss->dev,
					"dbg[%04x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
		}
		ret = -ETIMEDOUT;
	} else if (vpss->irq_state & HISTB_VPSS_INT_ERROR) {
		dev_err(vpss->dev, "dei failed, state=%#x raw=%#x eofcnt=%#x\n",
			vpss->irq_state,
			readl(vpss->regs + HISTB_VPSS_RAW_INT),
			readl(vpss->regs + HISTB_VPSS_EOF_CNT));
		histb_vpss_dump_state(vpss, "dei-err");
		ret = -EIO;
	} else {
		ret = 0;
	}

	/* A failed field node must stop touching the shared DMA surfaces. */
	if (ret)
		histb_vpss_reset(vpss);
	if (vpss->clock_enabled)
		writel(0, vpss->regs + HISTB_VPSS_CTRL);
put:
	pm_runtime_put(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(histb_vpss_dei);


static bool histb_vpss_cv200_scale_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	/* The ZME ratio registers encode less than 16:1 in each axis. */
	return (u64)iw < (u64)ow * HISTB_VPSS_ZME_MAX_REDUCTION &&
	       (u64)ih < (u64)oh * HISTB_VPSS_ZME_MAX_REDUCTION;
}

static size_t histb_vpss_nr_size(const struct histb_vpss_nr *nr)
{
	return 2 * (nr->frame_size + nr->mad_size) + HISTB_VPSS_STT_W_SIZE;
}

static void histb_vpss_nr_free(struct histb_vpss *vpss, struct histb_vpss_nr *nr)
{
	if (nr->cpu)
		dma_free_coherent(vpss->dev, histb_vpss_nr_size(nr), nr->cpu, nr->dma);
	*nr = (struct histb_vpss_nr) { };
}

static int histb_vpss_nr_alloc(struct histb_vpss *vpss, struct histb_vpss_nr *nr,
			       u32 width, u32 height)
{
	size_t size;

	/* WBC_MODE_NORMAL and NR_MODE_FRAME on CV200 both have two slots. */
	nr->stride = ALIGN(width, 64);
	nr->mad_stride = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	nr->frame_size = (size_t)nr->stride * (height + height / 2);
	nr->mad_size = (size_t)nr->mad_stride * height;
	size = histb_vpss_nr_size(nr);
	nr->cpu = dma_alloc_coherent(vpss->dev, size, &nr->dma, GFP_KERNEL);
	if (!nr->cpu)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, nr->dma, size)) {
		histb_vpss_nr_free(vpss, nr);
		return -ERANGE;
	}

	return 0;
}

static void histb_vpss_nr_configure(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    struct histb_vpss_nr *nr, u32 width, u32 height)
{
	dma_addr_t mad_base = nr->dma + 2 * nr->frame_size;
	dma_addr_t frame_out = nr->dma + nr->next * nr->frame_size;
	dma_addr_t mad_out = mad_base + nr->next * nr->mad_size;
	dma_addr_t mad_in = mad_base + (nr->next ^ 1) * nr->mad_size;
	dma_addr_t ref = nr->dma + (nr->next ^ 1) * nr->frame_size;
	u32 ref_stride = nr->stride;

	/* The BSP seeds CUR with NEXT2 until a reference has completed. */
	if (!nr->valid) {
		ref = frame->input_dma;
		ref_stride = frame->input_stride;
		memset(nr->cpu + 2 * nr->frame_size, 0, 2 * nr->mad_size);
	}

	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, ref, ref_stride,
			     ref_stride * height);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (height - 1) << 16 | (width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(frame_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR,
			      lower_32_bits(frame_out + nr->stride * height));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, nr->stride << 16 | nr->stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_R_ADDR, lower_32_bits(mad_in));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_W_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_SNR_MAD_R_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, nr->mad_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(mad_base + 2 * nr->mad_size));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_PARAM_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_CLUT_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL,
			      histb_vpss_node_read(vpss, HISTB_VPSS_CTRL) |
			      HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_RFR_EN);
}

static bool histb_vpss_rotation_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	return iw == oh && ih == ow &&
	       IS_ALIGNED(iw | ih, HISTB_VPSS_CV200_ROTATE_ALIGN);
}

static int histb_vpss_submit(struct histb_vpss *vpss)
{
	unsigned long timeout;

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323)
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* The engine must observe PNEXT only after the complete DDR node. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		histb_vpss_dump_state(vpss, "timeout");
		dev_err(vpss->dev, "post-processing timed out\n");
		return -ETIMEDOUT;
	}
	if (vpss->irq_state & vpss->backend->int_error) {
		histb_vpss_dump_state(vpss, "error");
		dev_err(vpss->dev, "post-processing failed, state=%#x\n", vpss->irq_state);
		return -EIO;
	}
	return 0;
}

static int histb_vpss_rotate(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame, u32 rotate)
{
	int ret;

	/* Both plane nodes report statistics to the same scratch area. */
	if (!vpss->stt_dma) {
		void *cpu = dmam_alloc_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE,
					       &vpss->stt_dma, GFP_KERNEL);

		if (!cpu)
			return -ENOMEM;
		if (!histb_vpss_dma_valid(vpss, vpss->stt_dma, HISTB_VPSS_STT_W_SIZE)) {
			dmam_free_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE, cpu, vpss->stt_dma);
			vpss->stt_dma = 0;
			return -ERANGE;
		}
	}
	/* Do not publish CAPTURE until both the luma and chroma passes retire. */
	histb_vpss_build_rotation(vpss, frame, rotate, false);
	ret = histb_vpss_submit(vpss);
	if (ret)
		return ret;
	histb_vpss_build_rotation(vpss, frame, rotate, true);
	return histb_vpss_submit(vpss);
}

static int histb_vpss_gk6323_rotate(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    dma_addr_t output_dma, u32 output_stride,
				    u32 rotate)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	u32 c_off = frame->input_c_offset ?: (frame->input_stride * ih);
	u32 c_stride = frame->input_c_stride ?: frame->input_stride;
	u32 base_mac = GK6323_VPSS_MAC_CFG_DEFAULT | GK6323_VPSS_MAC_ROTATE_EN |
		       (rotate == 270 ? GK6323_VPSS_MAC_ROTATE_270 : 0);
	unsigned int pass;

	/*
	 * Match factory vpss_hal_set_rota_y_node + vpss_hal_set_rota_c_node:
	 * link two 64 KiB nodes via PNEXT, running Y-only (img_pro_mode=1)
	 * followed by C-only (img_pro_mode=2) with ZME/crop/LBA disabled.
	 */
	for (pass = 0; pass < 2; pass++) {
		dma_addr_t next_dma = pass == 0 ?
			histb_vpss_node_slot_dma(vpss, 1) : 0;
		u32 mac_cfg = base_mac |
			      FIELD_PREP(GK6323_VPSS_MAC_IMG_PRO_MODE,
					 pass + 1);

		memset(histb_vpss_node_slot(vpss, pass), 0,
		       HISTB_VPSS_NODE_SIZE);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_CTRL,
					   HISTB_VPSS_CTRL_OUTPUT_EN);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_CTRL3, 0);
		histb_vpss_node_slot_write(vpss, pass, GK6323_VPSS_RCH_BYPASS,
					   0);
		histb_vpss_node_slot_write(vpss, pass, GK6323_VPSS_WCH_BYPASS,
					   GK6323_VPSS_WCH_STT_BYPASS);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CHN_CFG,
					   mac_cfg);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_STT_ADDR,
					   lower_32_bits(vpss->stt_dma +
							 pass *
							 GK6323_VPSS_STT_NODE_STRIDE));

		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_CTRL,
					   GK6323_VPSS_RCH_EN |
					   GK6323_VPSS_RCH_LM_RMODE_PROG |
					   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
						      HISTB_VPSS_SP420));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_SIZE,
					   ((ih - 1) << 16) | (iw - 1));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_Y,
					   lower_32_bits(frame->input_dma +
							 frame->input_y_offset));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_C,
					   lower_32_bits(frame->input_dma +
							 c_off));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_STRIDE,
					   (c_stride << 16) |
					   frame->input_stride);

		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_CTRL,
					   GK6323_VPSS_WCH_EN |
					   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
						      HISTB_VPSS_SP420));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_SIZE,
					   ((oh - 1) << 16) | (ow - 1));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_Y,
					   lower_32_bits(output_dma));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_C,
					   lower_32_bits(output_dma +
							 output_stride * oh));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_STRIDE,
					   (output_stride << 16) |
					   output_stride);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_NODE_ID,
					   GK6323_VPSS_SPLIT_NODE_ID_BASE +
					   pass);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_NEXT,
					   lower_32_bits(next_dma));
	}

	return histb_vpss_submit(vpss);
}

static int histb_vpss_gk6323_process(struct histb_vpss *vpss,
				     const struct histb_vpss_frame *frame,
				     struct histb_vpss_nr *nr,
				     const struct histb_vpss_transform *transform)
{
	struct histb_media_smmu_mapping input_map = { }, output_map = { };
	struct histb_media_smmu_mapping nr_map = { }, snr_mad_map = { };
	struct histb_media_smmu_mapping stt_map = { };
	struct histb_vpss_frame mapped_frame;
	struct histb_vpss_gk6323_pq_state *pq_state =
		transform ? transform->pq_state : NULL;
	const struct v4l2_rect *crop =
		(transform && transform->crop.width) ? &transform->crop : NULL;
	u32 rotate = transform ? transform->rotation : 0;
	bool use_snr = transform && transform->snr;
	bool tile, linear, packed_in, packed_out, in_sp422, out_sp422;
	bool read_10bit, direct_output, use_stt;
	bool nr_mapped = false, snr_mad_mapped = false, stt_mapped = false;
	bool pm_active = false, need_reset = false;
	u32 iw, ih, ow, oh, sw, sh, halign, rows, crows;
	u32 min_in_stride, c_stride, c_off, min_out_stride;
	u32 output_stride, snr_mad_stride = 0;
	size_t required_output_size, map_output_size;
	dma_addr_t output_dma, stt_iova = 0;
	int ret;

	if (!frame)
		return -EINVAL;
	tile = frame->input_layout == HISTB_VPSS_INPUT_GK6323_TILE;
	linear = frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	if (!tile && !linear)
		return -EOPNOTSUPP;
	if (frame->lchdr_mode > HISTB_VPSS_LCHDR_HLG_TO_SDR)
		return -EINVAL;

	packed_in = frame->input_packed_yuv ||
		(transform && transform->input_format > HISTB_VPSS_SP422);
	packed_out = frame->output_packed_yuv ||
		(transform && transform->output_format > HISTB_VPSS_SP422);
	in_sp422 = !packed_in && transform &&
		transform->input_format == HISTB_VPSS_SP422;
	out_sp422 = !packed_out && transform &&
		transform->output_format == HISTB_VPSS_SP422;

	iw = frame->input_width ?: frame->width;
	ih = frame->input_height ?: frame->height;
	ow = frame->width;
	oh = frame->height;
	if (!iw || !ih || !ow || !oh || !frame->input_stride ||
	    iw < 32 || iw > 4096 || ih < 16 || ih > 2304 ||
	    ow < 32 || ow > 4096 || oh < 8 || oh > 2304 ||
	    ((iw | ow) & 3) || ((ih | oh) & 1))
		return -EINVAL;

	halign = frame->input_height_align ?: (tile ? 64U : 1U);
	if (!is_power_of_2(halign) || halign > 256 || (tile && halign < 16))
		return -EINVAL;
	if ((frame->input_hfbc && (ih & 3)) || (iw > 1920 && (ih & 3)))
		return -EINVAL;

	if (packed_in && (!linear || frame->input_ten_bit || frame->input_hfbc ||
			  rotate || nr || use_snr || iw > 1920 ||
			  frame->input_packed_order > 2))
		return -EINVAL;
	/* 802 cbb_wfrm_pixel_fmt_map: WCHN_OUT0 supports SP_LINEAR only. */
	if (packed_out)
		return -EOPNOTSUPP;
	if (frame->input_hfbc && (!tile || packed_in || in_sp422 ||
				  rotate || nr || use_snr))
		return -EINVAL;
	if (frame->output_ten_bit) {
		if (!frame->input_ten_bit || packed_out || out_sp422 ||
		    frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF ||
		    rotate || nr || use_snr)
			return -EOPNOTSUPP;
		if (crop) {
			if (crop->width != ow || crop->height != oh)
				return -EOPNOTSUPP;
		} else if (ow > iw || oh > ih) {
			return -EOPNOTSUPP;
		}
	}
	if (frame->output_packed_ten_bit &&
	    (!frame->output_ten_bit || !frame->output_dma ||
	     !IS_ALIGNED(frame->output_dma, 64) ||
	     frame->output_stride != histb_vpss_output_stride(frame)))
		return -EOPNOTSUPP;

	if (rotate) {
		if (!linear || packed_in || packed_out || in_sp422 || out_sp422 ||
		    frame->input_ten_bit || frame->output_ten_bit ||
		    frame->input_hfbc ||
		    frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF ||
		    frame->input_nv21 != frame->output_nv21 ||
		    (rotate != 90 && rotate != 270) ||
		    nr || use_snr || crop ||
		    iw > HISTB_VPSS_CV200_MAX_WIDTH ||
		    ih > HISTB_VPSS_CV200_MAX_HEIGHT ||
		    !histb_vpss_rotation_valid(iw, ih, ow, oh))
			return -EINVAL;
	} else if (!frame->output_ten_bit) {
		sw = crop ? crop->width : iw;
		sh = crop ? crop->height : ih;
		if (!histb_vpss_cv200_scale_valid(sw, sh, ow, oh))
			return -EINVAL;
	}

	if ((nr || use_snr) &&
	    (iw > HISTB_VPSS_CV200_MAX_WIDTH ||
	     ih > HISTB_VPSS_CV200_MAX_HEIGHT ||
	     in_sp422 || out_sp422 ||
	     frame->input_ten_bit || frame->output_ten_bit))
		return -EINVAL;

	read_10bit = tile ?
		(frame->input_ten_bit &&
		 (frame->output_ten_bit || frame->input_low_stride > 0)) :
		frame->input_ten_bit;
	rows = ALIGN(ih, halign);
	crows = in_sp422 ? rows : rows / 2;
	min_in_stride = packed_in ? iw * 2 :
		(!tile && frame->input_ten_bit ? DIV_ROUND_UP(iw, 4) * 5 : iw);
	c_stride = packed_in ? frame->input_stride :
		(frame->input_c_stride ?: frame->input_stride);
	c_off = packed_in ? frame->input_y_offset :
		(frame->input_c_offset ?: frame->input_stride * rows);

	if (frame->input_stride < min_in_stride || frame->input_stride > U16_MAX ||
	    !IS_ALIGNED(frame->input_stride, tile ? 64 : 16) ||
	    c_stride < min_in_stride || c_stride > U16_MAX ||
	    !IS_ALIGNED(c_stride, 16) ||
	    !frame->input_size || upper_32_bits(frame->input_dma))
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, frame->input_dma, frame->input_size))
		return -ERANGE;
	if (!histb_vpss_mv310_plane_valid(frame, frame->input_y_offset,
					  frame->input_stride, rows) ||
	    (!packed_in && !histb_vpss_mv310_plane_valid(frame, c_off,
							 c_stride, crows)))
		return -ERANGE;
	if (frame->input_hfbc &&
	    (!frame->input_head_stride || frame->input_head_stride > U16_MAX ||
	     !IS_ALIGNED(frame->input_head_stride, 16) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_head_y_offset,
					   frame->input_head_stride, rows / 2) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_head_c_offset,
					   frame->input_head_stride, crows / 2)))
		return -EINVAL;
	if (tile && read_10bit &&
	    (frame->input_low_stride < DIV_ROUND_UP(iw, 4) ||
	     frame->input_low_stride > U16_MAX ||
	     !IS_ALIGNED(frame->input_low_stride, 16) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_y_offset,
					   frame->input_low_stride, rows) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_c_offset,
					   frame->input_low_stride, crows)))
		return -EINVAL;

	min_out_stride = frame->output_packed_ten_bit ?
		histb_vpss_output_stride(frame) :
		(frame->output_ten_bit || packed_out) ? ow * 2 : ow;
	if (frame->output_stride < min_out_stride ||
	    frame->output_stride > U16_MAX || upper_32_bits(frame->output_dma))
		return -EINVAL;
	if (packed_out) {
		required_output_size = (size_t)frame->output_stride * oh;
	} else if (out_sp422) {
		if (oh & 3)
			return -EINVAL;
		required_output_size = (size_t)frame->output_stride * oh * 2;
	} else {
		ret = histb_vpss_output_size(frame, &required_output_size);
		if (ret)
			return ret;
	}
	if (frame->output_size < required_output_size)
		return -EINVAL;

	direct_output = (!frame->output_ten_bit ||
			 frame->output_packed_ten_bit) && frame->output_dma;
	if (direct_output) {
		if (!IS_ALIGNED(frame->output_stride, 16) ||
		    !IS_ALIGNED(frame->output_dma, 16))
			return -EINVAL;
		if (!histb_vpss_dma_valid(vpss, frame->output_dma,
					  required_output_size))
			return -ERANGE;
		if (frame->input_dma < frame->output_dma + required_output_size &&
		    frame->output_dma < frame->input_dma + frame->input_size)
			return -EINVAL;
	} else {
		if (!frame->output_cpu || packed_out || out_sp422)
			return -EINVAL;
		if (histb_vpss_output_stride(frame) > U16_MAX)
			return -ERANGE;
	}

	use_stt = nr != NULL || use_snr;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct_output) {
		output_dma = frame->output_dma;
		output_stride = frame->output_stride;
		map_output_size = required_output_size;
	} else {
		ret = histb_vpss_prepare_staging(vpss, frame);
		if (ret)
			goto unlock;
		output_dma = vpss->staging_dma;
		output_stride = histb_vpss_output_stride(frame);
		map_output_size = (size_t)output_stride * oh * 3 / 2;
	}

	ret = histb_media_smmu_map_phys(&vpss->smmu, frame->input_dma,
					frame->input_size, SZ_4K, &input_map);
	if (ret)
		goto unlock;
	ret = histb_media_smmu_map_phys(&vpss->smmu, output_dma,
					map_output_size, SZ_4K, &output_map);
	if (ret)
		goto unmap_input;

	if (nr) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, nr->dma,
						histb_vpss_nr_size(nr),
						SZ_4K, &nr_map);
		if (ret)
			goto unmap_output;
		nr_mapped = true;
	} else if (use_snr) {
		ret = histb_vpss_prepare_snr_mad(vpss, iw, ih, &snr_mad_stride);
		if (ret)
			goto unmap_output;
		ret = histb_media_smmu_map_phys(&vpss->smmu, vpss->snr_mad_dma,
						vpss->snr_mad_size,
						SZ_4K, &snr_mad_map);
		if (ret)
			goto unmap_output;
		snr_mad_mapped = true;
	}
	if (use_stt) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, vpss->stt_dma,
						GK6323_VPSS_STT_W_SIZE,
						SZ_4K, &stt_map);
		if (ret)
			goto unmap_aux;
		stt_mapped = true;
		stt_iova = stt_map.iova;
	}

	mapped_frame = *frame;
	mapped_frame.input_dma = input_map.iova;
	mapped_frame.input_height_align = halign;
	output_dma = output_map.iova;

	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto cleanup_mapping;
	pm_active = true;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto cleanup_mapping;
	}

	if (rotate) {
		ret = histb_vpss_gk6323_rotate(vpss, &mapped_frame,
					       output_dma, output_stride,
					       rotate);
	} else if (nr && use_snr) {
		/*
		 * GK6323 TNR and SNR share Solo RCHN[5] (MAD read) and cannot
		 * run in one pass. Run TNR first (producing RFR, MAD, and MCNR
		 * STT), update PQ state from STT, then run the SNR pass.
		 */
		struct histb_vpss_transform pass1_xform = *transform;
		struct histb_vpss_frame pass2_frame = mapped_frame;
		dma_addr_t rfr_out = nr_map.iova + nr->next * nr->frame_size;
		dma_addr_t mad_out = nr_map.iova + 2 * nr->frame_size +
				     nr->next * nr->mad_size;

		pass1_xform.snr = false;
		if (vpss->stt_cpu)
			memset(vpss->stt_cpu + GK6323_VPSS_STT_DB_CNT_OFF, 0,
			       0x320);
		histb_vpss_gk6323_build_node(vpss, &mapped_frame, output_dma,
					     output_stride, &pass1_xform,
					     0, 0, stt_iova);
		histb_vpss_gk6323_nr_configure(vpss, &mapped_frame, nr,
					       nr_map.iova, stt_iova,
					       pq_state, iw, ih);
		ret = histb_vpss_submit(vpss);
		if (!ret) {
			histb_vpss_gk6323_pq_update_from_stt(vpss, pq_state, iw,
							     true, false);
			pass2_frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
			pass2_frame.input_dma = rfr_out;
			pass2_frame.input_y_offset = 0;
			pass2_frame.input_c_offset = 0;
			pass2_frame.input_stride = nr->stride;
			pass2_frame.input_c_stride = 0;
			pass2_frame.input_height_align = 1;
			pass2_frame.input_hfbc = false;
			if (vpss->stt_cpu)
				memset(vpss->stt_cpu +
				       GK6323_VPSS_STT_DB_CNT_OFF, 0, 0x320);
			histb_vpss_gk6323_build_node(vpss, &pass2_frame,
						     output_dma, output_stride,
						     transform, mad_out,
						     nr->mad_stride * 2,
						     stt_iova);
			ret = histb_vpss_submit(vpss);
			if (!ret)
				histb_vpss_gk6323_pq_update_from_stt(vpss,
								     pq_state,
								     iw, false,
								     true);
		}
	} else {
		if (use_stt && vpss->stt_cpu)
			memset(vpss->stt_cpu + GK6323_VPSS_STT_DB_CNT_OFF, 0,
			       0x320);
		histb_vpss_gk6323_build_node(vpss, &mapped_frame, output_dma,
					     output_stride, transform,
					     snr_mad_map.iova, snr_mad_stride,
					     stt_iova);
		if (nr)
			histb_vpss_gk6323_nr_configure(vpss, &mapped_frame, nr,
						       nr_map.iova, stt_iova,
						       pq_state, iw, ih);
		if (!direct_output)
			dma_sync_single_for_device(vpss->dev,
						   vpss->staging_dma,
						   vpss->staging_size,
						   DMA_FROM_DEVICE);
		ret = histb_vpss_submit(vpss);
		if (!ret && use_stt)
			histb_vpss_gk6323_pq_update_from_stt(vpss, pq_state, iw,
							     nr != NULL,
							     use_snr);
		if (!ret && !direct_output) {
			dma_sync_single_for_cpu(vpss->dev, vpss->staging_dma,
						vpss->staging_size,
						DMA_FROM_DEVICE);
			if (frame->output_ten_bit)
				histb_vpss_unpack_p010(vpss, frame);
			else
				histb_vpss_copy_nv12(vpss, frame);
		}
	}
	need_reset = ret != 0;

cleanup_mapping:
	if (need_reset)
		histb_vpss_reset(vpss);
	if (pm_active) {
		pm_runtime_mark_last_busy(vpss->dev);
		pm_runtime_put_autosuspend(vpss->dev);
	}
	if (stt_mapped)
		histb_media_smmu_unmap(&stt_map);
unmap_aux:
	if (snr_mad_mapped)
		histb_media_smmu_unmap(&snr_mad_map);
	if (nr_mapped)
		histb_media_smmu_unmap(&nr_map);
unmap_output:
	histb_media_smmu_unmap(&output_map);
unmap_input:
	histb_media_smmu_unmap(&input_map);
unlock:
	if (nr) {
		nr->valid = !ret;
		if (!ret)
			nr->next ^= 1;
	}
	mutex_unlock(&vpss->lock);
	return ret;
}

static int histb_vpss_process(struct histb_vpss *vpss,
			      const struct histb_vpss_frame *frame,
			      struct histb_vpss_nr *nr,
			      const struct histb_vpss_transform *transform)
{
	size_t required_input_size;
	size_t required_output_size;
	u32 input_width;
	u32 input_height;
	u32 rotate = transform ? transform->rotation : 0;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	bool linear;
	bool uhd;
	bool direct_output;
	bool pm_active = false;
	bool need_reset = false;
	dma_addr_t output_dma;
	u32 output_stride;
	int ret;

	if (vpss && vpss->backend->detile)
		return vpss->backend->detile(vpss, frame);

	if (vpss && vpss->backend->gk6323)
		return histb_vpss_gk6323_process(vpss, frame, nr, transform);

	if (!vpss || !frame || !frame->width || !frame->height ||
	    !frame->input_stride || frame->width & 3 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > U16_MAX ||
	    frame->width > U16_MAX || frame->height > U16_MAX ||
	    frame->input_stride > U16_MAX ||
	    frame->input_stride < (frame->input_width ?: frame->width) ||
	    upper_32_bits(frame->input_dma))
		return -EINVAL;
	input_width = frame->input_width ?: frame->width;
	input_height = frame->input_height ?: frame->height;
	if (!input_width || !input_height || input_width & 3 ||
	    input_width > U16_MAX || input_height > U16_MAX ||
	    input_height & 1 || frame->height & 1 ||
	    (!rotate && !histb_vpss_cv200_scale_valid(crop ? crop->width : input_width,
						      crop ? crop->height : input_height,
						      frame->width, frame->height)))
		return -EINVAL;
	linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR;
	uhd = linear && histb_vpss_cv200_uhd_input(input_width, input_height);
	if (rotate && (!linear || uhd || (rotate != 90 && rotate != 270) ||
		       !histb_vpss_rotation_valid(input_width, input_height,
						 frame->width, frame->height)))
		return -EINVAL;
	if (!linear && (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
			frame->output_nv21))
		return -EINVAL;
	if (linear && (frame->input_ten_bit || frame->output_ten_bit ||
		       frame->output_packed_ten_bit || frame->input_packed_yuv ||
		       frame->output_packed_yuv))
		return -EOPNOTSUPP;
	if ((fmt_in || fmt_out) && (!linear || rotate || uhd || nr))
		return -EINVAL;
	if (linear && (input_width < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width < HISTB_VPSS_CV200_MIN_DIM ||
		       input_height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		       (!uhd && (input_width > HISTB_VPSS_CV200_MAX_WIDTH ||
				 input_height > HISTB_VPSS_CV200_MAX_HEIGHT)) ||
		       (!rotate && frame->height > HISTB_VPSS_CV200_MAX_HEIGHT) ||
		       frame->input_height_align != 1 || !frame->input_size ||
		       !frame->output_dma ||
		       !IS_ALIGNED(frame->input_stride,
				   uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
					 HISTB_VPSS_CV200_IN_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->output_stride,
				   HISTB_VPSS_CV200_OUT_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->input_dma | frame->output_dma,
				   HISTB_VPSS_CV200_DMA_ALIGN)))
		return -EINVAL;
	/* Only the proven native CV200 ten-bit route may expose packed NV15. */
	if (frame->output_packed_ten_bit &&
	    (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
	     !frame->input_ten_bit || !frame->output_ten_bit ||
	     frame->input_packed_yuv || frame->output_packed_yuv ||
	     frame->input_nv21 || !frame->input_size ||
	     input_width != frame->width || input_height != frame->height ||
	     frame->width > 4096 || frame->height > 2304 ||
	     !frame->output_dma || (frame->output_dma & 63) ||
	     frame->output_stride != histb_vpss_output_stride(frame)))
		return -EOPNOTSUPP;
	if (fmt_in != HISTB_VPSS_SP420) {
		bool packed = fmt_in != HISTB_VPSS_SP422;

		if (frame->input_stride < input_width * (packed ? 2 : 1) ||
		    (!packed && input_height & 3))
			return -EINVAL;
		required_input_size = (size_t)frame->input_stride * input_height * (packed ? 1 : 2);
	} else {
		ret = histb_vpss_input_size(frame, &required_input_size);
		if (ret)
			return ret;
	}
	if (frame->input_size && frame->input_size < required_input_size)
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->input_dma,
					      required_input_size))
		return -ERANGE;
	if (fmt_out == HISTB_VPSS_SP422) {
		if (frame->height & 3)
			return -EINVAL;
		required_output_size = (size_t)frame->output_stride * frame->height * 2;
	} else {
		ret = histb_vpss_output_size(frame, &required_output_size);
		if (ret)
			return ret;
	}
	if (frame->output_size < required_output_size)
		return -EINVAL;
	if (frame->output_stride <
	    (frame->output_packed_ten_bit ? histb_vpss_output_stride(frame) :
	     frame->width * (frame->output_ten_bit ? 2 : 1)) ||
	    upper_32_bits(frame->output_dma))
		return -EINVAL;
	direct_output = (!frame->output_ten_bit ||
			 frame->output_packed_ten_bit) && frame->output_dma;
	if ((!direct_output && !frame->output_cpu) ||
	    (direct_output &&
	     frame->output_stride < histb_vpss_output_stride(frame)))
		return -EINVAL;
	if (histb_vpss_output_stride(frame) > U16_MAX ||
	    (direct_output &&
	     (frame->output_stride > U16_MAX ||
	      !histb_media_smmu_dma_range_valid(frame->output_dma,
					       required_output_size))))
		return -ERANGE;
	/* The linear reader and writer cannot safely operate in place. */
	if (linear && frame->input_dma < frame->output_dma + required_output_size &&
	    frame->output_dma < frame->input_dma + required_input_size)
		return -EINVAL;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct_output) {
		output_dma = frame->output_dma;
		output_stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, frame);
		if (ret)
			goto unlock;
		output_dma = vpss->staging_dma;
		output_stride = histb_vpss_output_stride(frame);
	}

	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto cleanup_mapping;
	pm_active = true;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto cleanup_mapping;
	}

	if (rotate) {
		ret = histb_vpss_rotate(vpss, frame, rotate);
	} else {
		histb_vpss_build_node(vpss, frame, output_dma,
				      output_stride, !!nr, transform);
		if (nr)
			histb_vpss_nr_configure(vpss, frame, nr,
						input_width, input_height);
		if (!direct_output)
			dma_sync_single_for_device(vpss->dev,
						   vpss->staging_dma,
						   vpss->staging_size,
						   DMA_FROM_DEVICE);
		ret = histb_vpss_submit(vpss);
		if (!ret && !direct_output) {
			dma_sync_single_for_cpu(vpss->dev, vpss->staging_dma,
						vpss->staging_size, DMA_FROM_DEVICE);
			if (frame->output_ten_bit)
				histb_vpss_unpack_p010(vpss, frame);
			else
				histb_vpss_copy_nv12(vpss, frame);
		}
	}
	need_reset = ret != 0;
cleanup_mapping:
	if (need_reset)
		histb_vpss_reset(vpss);
	if (pm_active) {
		pm_runtime_mark_last_busy(vpss->dev);
		pm_runtime_put_autosuspend(vpss->dev);
	}

unlock:
	if (nr) {
		nr->valid = !ret;
		if (!ret)
			nr->next ^= 1;
	}
	mutex_unlock(&vpss->lock);
	return ret;
}

int histb_vpss_detile(struct histb_vpss *vpss, const struct histb_vpss_frame *frame)
{
	return histb_vpss_process(vpss, frame, NULL, NULL);
}
EXPORT_SYMBOL_GPL(histb_vpss_detile);

struct histb_vpss_mcdi_strip {
	u32 in_off;
	u32 in_w;
	u32 crop_x;
	u32 out_off;
	u32 out_w;
};

struct histb_vpss_mcdi_bank {
	u32 offset;
	u32 slot;
	u32 pitch;
	u32 strip_off[GK6323_VPSS_MCDI_MAX_STRIPS];
	u32 strip_pitch[GK6323_VPSS_MCDI_MAX_STRIPS];
};

struct histb_vpss_mcdi {
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	u32 size;
	u32 width;
	u32 height;
	u32 stt;
	u8 head;
	bool valid;
	bool tff;
	struct histb_vpss_field history[3];
	struct histb_vpss_mcdi_bank wbc, blend, dei, mad, rgmv, blkmv, prjv, prjh;
	struct histb_vpss_mcdi_bank dicnt, blkmt, rgme_wbc;
	struct histb_vpss_mcdi_strip strips[GK6323_VPSS_MCDI_MAX_STRIPS];
	u8 nstrips;
	bool gk6323;
};

static u8
histb_vpss_gk6323_mcdi_calc_strips(u32 width,
				   struct histb_vpss_mcdi_strip strips[GK6323_VPSS_MCDI_MAX_STRIPS])
{
	u32 seams[GK6323_VPSS_MCDI_MAX_STRIPS + 1];
	u8 nstrips, s;

	if (width <= GK6323_VPSS_MCDI_SINGLE_MAX_WIDTH) {
		strips[0] = (struct histb_vpss_mcdi_strip) {
			.in_w = width,
			.out_w = width,
		};
		return 1;
	}

	/*
	 * Match factory vpss_hal_calc_split_wth (640/512/512/640 at 1920 with
	 * 64 px guard overlap per internal seam) and generalize for arbitrary
	 * widths 961..1920 so every strip stays <= 640 px with 64 B aligned
	 * horizontal offsets.
	 */
	if (width <= 1152) {
		nstrips = 2;
		seams[0] = 0;
		seams[1] = ALIGN(width / 2, GK6323_VPSS_MCDI_OVERLAP);
		seams[2] = width;
	} else if (width <= 1536) {
		nstrips = 3;
		seams[0] = 0;
		seams[1] = 512;
		seams[2] = 960;
		seams[3] = width;
	} else {
		nstrips = 4;
		seams[0] = 0;
		seams[1] = 576;
		seams[2] = 960;
		seams[3] = 1344;
		seams[4] = width;
	}

	for (s = 0; s < nstrips; s++) {
		u32 left_ov = s > 0 ? GK6323_VPSS_MCDI_OVERLAP : 0;
		u32 right_ov = (s + 1 < nstrips) ? GK6323_VPSS_MCDI_OVERLAP : 0;
		u32 in_start = seams[s] - left_ov;
		u32 in_end = seams[s + 1] + right_ov;

		strips[s] = (struct histb_vpss_mcdi_strip) {
			.in_off = in_start,
			.in_w = in_end - in_start,
			.crop_x = left_ov,
			.out_off = seams[s],
			.out_w = seams[s + 1] - seams[s],
		};
	}

	return nstrips;
}

static void histb_vpss_mcdi_reserve(struct histb_vpss_mcdi *mcdi,
				    struct histb_vpss_mcdi_bank *bank,
				    u32 pitch, u32 bytes, unsigned int slots)
{
	bank->offset = mcdi->size;
	bank->slot = ALIGN(bytes, 64);
	bank->pitch = pitch;
	mcdi->size += bank->slot * slots;
}

static void histb_vpss_mcdi_reserve_split(struct histb_vpss_mcdi *mcdi,
					  struct histb_vpss_mcdi_bank *bank,
					  const u32 strip_pitch[GK6323_VPSS_MCDI_MAX_STRIPS],
					  u32 rows, unsigned int slots)
{
	u32 off = 0;
	unsigned int s;

	bank->offset = mcdi->size;
	bank->pitch = strip_pitch[0];
	for (s = 0; s < mcdi->nstrips; s++) {
		u32 bytes = ALIGN(strip_pitch[s] * rows, 64);

		bank->strip_off[s] = off;
		bank->strip_pitch[s] = strip_pitch[s];
		off += bytes;
	}
	bank->slot = off;
	mcdi->size += bank->slot * slots;
}

void histb_vpss_mcdi_free(struct histb_vpss_mcdi *mcdi)
{
	if (!mcdi)
		return;
	dma_free_coherent(mcdi->dev, mcdi->size, mcdi->cpu, mcdi->dma);
	put_device(mcdi->dev);
	kfree(mcdi);
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_free);

static struct histb_vpss_mcdi *histb_vpss_mcdi_alloc(struct histb_vpss *vpss,
						    u32 width, u32 height)
{
	struct histb_vpss_mcdi *mcdi;
	bool gk6323 = vpss->backend->gk6323;
	u32 field_height = height / 2;

	mcdi = kzalloc(sizeof(*mcdi), GFP_KERNEL);
	if (!mcdi)
		return ERR_PTR(-ENOMEM);
	mcdi->width = width;
	mcdi->height = height;
	mcdi->gk6323 = gk6323;
	if (gk6323) {
		u32 p_dei[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_rgmv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_blkmv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_prjv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_prjh[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_dicnt[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_blkmt[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_rgme[GK6323_VPSS_MCDI_MAX_STRIPS];
		unsigned int s;

		mcdi->nstrips = histb_vpss_gk6323_mcdi_calc_strips(width,
								   mcdi->strips);
		for (s = 0; s < mcdi->nstrips; s++) {
			u32 sw = mcdi->strips[s].in_w;
			u32 cells = (sw + 33) / 64;

			p_dei[s] = histb_vpss_dei_st_stride(sw);
			p_rgmv[s] = ALIGN(cells * 16, 64);
			p_blkmv[s] = ALIGN(DIV_ROUND_UP(sw, 8) * 4, 64);
			p_prjv[s] = cells * 64;
			p_prjh[s] = cells * 256;
			p_dicnt[s] = ALIGN(DIV_ROUND_UP(ALIGN(sw, 4), 8), 64);
			p_blkmt[s] = ALIGN(DIV_ROUND_UP(sw, 8) * 4, 64);
			p_rgme[s] = ALIGN(sw, 64);
		}

		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->dei, p_dei,
					      field_height, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->rgmv, p_rgmv,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->blkmv, p_blkmv,
					      (field_height + 3) / 4, 4);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->prjv, p_prjv,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->prjh, p_prjh,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->dicnt, p_dicnt,
					      height + 32, 2);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->blkmt, p_blkmt,
					      (field_height + 16 + 3) / 4, 2);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->rgme_wbc, p_rgme,
					      field_height, 4);
	} else {
		u32 motion_width = width > 960 ? width / 2 : width;
		u32 cells = (motion_width + 33) / 64;
		u32 pitch;

		/* CV200 4-field WBC, packed 10-bit blend WBC, and MAD rings. */
		pitch = ALIGN(width, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->wbc, pitch,
					pitch * height * 3 / 2, 2);
		pitch = ALIGN(DIV_ROUND_UP(width * 10, 8), 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->blend, pitch,
					pitch * height * 3 / 2, 1);
		pitch = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->mad, pitch,
					pitch * height, 3);
		pitch = histb_vpss_dei_st_stride(width);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->dei, pitch,
					pitch * field_height, 3);
		pitch = ALIGN(cells * 16, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->rgmv, pitch,
					pitch * (field_height + 5) / 8, 3);
		pitch = ALIGN(DIV_ROUND_UP(motion_width, 8) * 4, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->blkmv, pitch,
					pitch * (field_height + 3) / 4, 4);
		pitch = cells * 64;
		histb_vpss_mcdi_reserve(mcdi, &mcdi->prjv, pitch,
					pitch * (field_height + 5) / 8, 3);
		pitch = cells * 256;
		histb_vpss_mcdi_reserve(mcdi, &mcdi->prjh, pitch,
					pitch * (field_height + 5) / 8, 3);
		mcdi->stt = mcdi->size;
		mcdi->size += HISTB_VPSS_STT_W_SIZE;
	}

	mcdi->cpu = dma_alloc_coherent(vpss->dev, mcdi->size, &mcdi->dma, GFP_KERNEL);
	if (!mcdi->cpu) {
		kfree(mcdi);
		return ERR_PTR(-ENOMEM);
	}
	mcdi->dev = get_device(vpss->dev);
	if (!histb_vpss_dma_valid(vpss, mcdi->dma, mcdi->size)) {
		histb_vpss_mcdi_free(mcdi);
		return ERR_PTR(-ERANGE);
	}
	return mcdi;
}

static void histb_vpss_mcdi_write(struct histb_vpss *vpss,
				  const struct histb_vpss_mcdi *mcdi, u32 reg,
				  const struct histb_vpss_mcdi_bank *bank, unsigned int slot)
{
	histb_vpss_node_write(vpss, reg, lower_32_bits(mcdi->dma + bank->offset + slot * bank->slot));
}

static void histb_vpss_mcdi_motion(struct histb_vpss *vpss,
				   const struct histb_vpss_mcdi *mcdi)
{
	u32 h = mcdi->head, h3 = h % 3, next3 = (h + 1) % 3, write3 = (h + 2) % 3;
	u32 rg = mcdi->rgmv.pitch, blk = mcdi->blkmv.pitch;
	u32 prj = mcdi->prjh.pitch << 16 | mcdi->prjv.pitch;
	u32 pitch = mcdi->blend.pitch, chroma = pitch * mcdi->height;
	dma_addr_t blend = mcdi->dma + mcdi->blend.offset;
	dma_addr_t ree = blend + (h & 1) * pitch, cue = blend + ((h + 1) & 1) * pitch;

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_CUR_ADDR, &mcdi->rgmv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX1_ADDR, &mcdi->rgmv, next3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX2_ADDR, &mcdi->rgmv, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMV_STRIDE, rg << 16 | rg);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMVNX2_STRIDE, rg);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_REF_ADDR, &mcdi->blkmv, h & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_CUR_ADDR, &mcdi->blkmv, (h + 1) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX1_ADDR, &mcdi->blkmv, (h + 2) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX2_ADDR, &mcdi->blkmv, (h + 3) & 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMV_STRIDE, blk << 16 | blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX1_STRIDE, blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX2_STRIDE, blk);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_CUR_ADDR, &mcdi->prjv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_CUR_ADDR, &mcdi->prjh, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_NX2_ADDR, &mcdi->prjv, write3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_NX2_ADDR, &mcdi->prjh, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJCUR_STRIDE, prj);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJNX2_STRIDE, prj);

	histb_vpss_node_write(vpss, HISTB_VPSS_REE_Y_ADDR, lower_32_bits(ree));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_C_ADDR, lower_32_bits(ree + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_Y_ADDR, lower_32_bits(cue));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_C_ADDR, lower_32_bits(cue + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_STRIDE, pitch << 16 | pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_STRIDE, pitch << 16 | pitch);
}

static dma_addr_t histb_vpss_mcdi_wbc(const struct histb_vpss_mcdi *mcdi, unsigned int i)
{
	i &= 3;
	return mcdi->dma + mcdi->wbc.offset + i / 2 * mcdi->wbc.slot + (i & 1) * mcdi->wbc.pitch;
}

static void histb_vpss_mcdi_node(struct histb_vpss *vpss, const struct histb_vpss_mcdi *mcdi,
				 const struct histb_vpss_dei_frame *dei,
				 const struct histb_vpss_field *field,
				 dma_addr_t output, bool prime)
{
	static const u32 ctrl_regs[] = {
		HISTB_VPSS_DEI_REF_CTRL, HISTB_VPSS_DEI_CUR_CTRL,
		HISTB_VPSS_DEI_NXT1_CTRL, HISTB_VPSS_DEI_NXT2_CTRL,
	};
	struct histb_vpss_frame frame = {
		.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR,
		.input_dma = field->addr,
		.input_stride = dei->stride,
		.input_height_align = 1,
		.width = mcdi->width,
		.height = mcdi->height,
	};
	u32 h = mcdi->head, pitch = mcdi->wbc.pitch;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_DEI_EN |
		   HISTB_VPSS_CTRL_PROT_NONSECURE | HISTB_VPSS_CTRL_RFR_EN |
		   HISTB_VPSS_CTRL_BFIELD | HISTB_VPSS_CTRL_IGBM_EN |
		   HISTB_VPSS_CTRL_IFMD_EN | HISTB_VPSS_CTRL_MCDI_EN;
	u32 die, chroma = pitch * mcdi->height;
	dma_addr_t in = field->addr + (field->bottom ? dei->stride : 0);
	dma_addr_t write = histb_vpss_mcdi_wbc(mcdi, h + 3);

	if (mcdi->width > 960)
		ctrl |= HISTB_VPSS_CTRL_MEDS_EN;
	if (!dei->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (field->bottom)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;

	/*
	 * The BSP startup blits NEXT2 before reading the four fields. Our
	 * CAPTURE buffers are already linear, so use the original address.
	 */
	histb_vpss_build_node(vpss, &frame, output, dei->output_stride, true, NULL);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (mcdi->height - 1) << 16 | (mcdi->width - 1));
	die = histb_vpss_node_read(vpss, HISTB_VPSS_DIECTRL);
	die &= ~(HISTB_VPSS_DIE_L_MODE | HISTB_VPSS_DIE_C_MODE |
		 HISTB_VPSS_DIE_OUT_SEL_L | HISTB_VPSS_DIE_OUT_SEL_C);
	histb_vpss_node_write(vpss, HISTB_VPSS_DIECTRL,
			      die | FIELD_PREP(HISTB_VPSS_DIE_L_MODE, 1) |
			      FIELD_PREP(HISTB_VPSS_DIE_C_MODE, 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_DEI_PARAM_BASE));

	for (unsigned int i = 0; i < ARRAY_SIZE(ctrl_regs); i++) {
		bool raw = i == 3 || (prime && !h);
		u32 reg = ctrl_regs[i], stride = raw ? dei->stride : pitch;
		unsigned int slot = h + i;

		/*
		 * Cold start: [new,new,new,new], [old,old,old,new],
		 * then [old,old,prev,new]; the normal ring takes over next.
		 */
		if (prime && ((h == 1 && i < 3) || (h == 2 && i < 2)))
			slot = 3;
		histb_vpss_dei_field(vpss, reg, reg + 4, reg + 8, reg + 12,
				     raw ? in : histb_vpss_mcdi_wbc(mcdi, slot),
				     stride, stride * mcdi->height);
	}

	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(write));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR, lower_32_bits(write + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, pitch << 16 | pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_RD_ADDR, &mcdi->dei, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_WR_ADDR, &mcdi->dei, (h + 1) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, mcdi->dei.pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_R_ADDR, &mcdi->mad, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_SNR_MAD_R_ADDR, &mcdi->mad, (h + 1) % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_W_ADDR, &mcdi->mad, (h + 2) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, mcdi->mad.pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(mcdi->dma + mcdi->stt));

	histb_vpss_mcdi_motion(vpss, mcdi);
	histb_vpss_config_dei_port(vpss, mcdi->width, mcdi->height, mcdi->width, mcdi->height);
}

static dma_addr_t histb_vpss_mcdi_strip_iova(dma_addr_t base,
					     const struct histb_vpss_mcdi_bank *bank,
					     unsigned int slot,
					     unsigned int strip)
{
	return base + bank->offset + slot * bank->slot + bank->strip_off[strip];
}

static void histb_vpss_gk6323_mcdi_node(struct histb_vpss *vpss,
					const struct histb_vpss_mcdi *mcdi,
					dma_addr_t mcdi_iova,
					const struct histb_vpss_dei_frame *dei,
					const dma_addr_t f_base[4],
					const dma_addr_t f_iova[4],
					dma_addr_t out_iova)
{
	u32 h = mcdi->height, fh = h / 2;
	u32 stride = dei->stride, fstride = stride * 2;
	u32 chroma_off = stride * h;
	u32 blk_h = (fh + 3) / 4;
	u32 rg_h = (fh + 5) / 8;
	u32 head = mcdi->head;
	u32 h2 = head & 1, h3 = head % 3, n3 = (head + 1) % 3, w3 = (head + 2) % 3;
	u32 h4 = head & 3;
	u32 ctrl, cf_rmode;
	bool split = mcdi->nstrips > 1;
	unsigned int s, i;

	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN |
	       HISTB_VPSS_CTRL_IGBM_EN | HISTB_VPSS_CTRL_IFMD_EN |
	       GK6323_VPSS_CTRL_MCDI_EN | GK6323_VPSS_CTRL_RGME_EN;
	if (!dei->top_field_first)
		ctrl |= BIT(29);
	cf_rmode = dei->bottom_field ? 3U : 2U;

	for (s = 0; s < mcdi->nstrips; s++) {
		const struct histb_vpss_mcdi_strip *st = &mcdi->strips[s];
		dma_addr_t node_dma = histb_vpss_node_slot_dma(vpss, s);
		dma_addr_t next_dma = (s + 1 < mcdi->nstrips) ?
			histb_vpss_node_slot_dma(vpss, s + 1) : 0;
		u32 sw = st->in_w;
		u32 cells = (sw + 33) / 64;
		u32 st_w = (sw + 2) / 4;
		u32 dicnt_w = (sw + 2) / 4;
		u32 blk_w = (sw + 7) / 8;
		dma_addr_t rgme_r, rgme_w;
		u32 rgme_stride;

		memset(histb_vpss_node_slot(vpss, s), 0, HISTB_VPSS_NODE_SIZE);
		for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
			histb_vpss_node_slot_write(vpss, s,
						   histb_vpss_mv310_dei_pq[i].reg,
						   histb_vpss_mv310_dei_pq[i].val);
		/* Full 4-field MCDI (ma_only=0, die_l_mode=1, die_c_mode=1). */
		histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_DEI_PARAM_BASE,
					   0x05004000u);

		histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_CTRL, ctrl);
		if (split) {
			histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_CTRL3,
						   HISTB_VPSS_CTRL3_VHD0_CROP_EN);
			histb_vpss_node_slot_write(vpss, s,
						   GK6323_VPSS_VHD0_CROP_POS,
						   st->crop_x);
			histb_vpss_node_slot_write(vpss, s,
						   GK6323_VPSS_VHD0_CROP_SIZE,
						   ((h - 1) << 16) |
						   (st->out_w - 1));
		}
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_DEI_ADDR,
					   lower_32_bits(node_dma +
							 HISTB_VPSS_DEI_PARAM_BASE));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCH_BYPASS, 0);
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCH_BYPASS,
					   GK6323_VPSS_WCH_STT_BYPASS);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CHN_CFG,
					   GK6323_VPSS_MAC_CFG_DEFAULT);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_STT_ADDR,
					   lower_32_bits(vpss->stt_dma +
							 s *
							 GK6323_VPSS_STT_NODE_STRIDE));

		/*
		 * CF = NX2 (uses RCH_CF HOR_OFF), P1 = NX1, P2 = CUR, P3 = REF
		 * (RCHN 1..3 have no HOR_OFF; shift linear NV12 Y/C bases by
		 * st->in_off bytes, which is always 64-byte aligned).
		 */
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_CTRL,
					   BIT(31) | BIT(27) | BIT(26) |
					   (cf_rmode << 23));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_SIZE,
					   ((h - 1) << 16) | (sw - 1));
		if (st->in_off)
			histb_vpss_node_slot_write(vpss, s,
						   MV310_VPSS_CF_CTRL +
						   GK6323_VPSS_RCH_HV_OFF,
						   st->in_off);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_Y,
					   lower_32_bits(f_base[3]));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_C,
					   lower_32_bits(f_base[3] + chroma_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_STRIDE,
					   (stride << 16) | stride);

		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_Y,
					   lower_32_bits(f_iova[2] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_C,
					   lower_32_bits(f_iova[2] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_STRIDE,
					   (fstride << 16) | fstride);

		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_Y,
					   lower_32_bits(f_iova[1] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_C,
					   lower_32_bits(f_iova[1] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_STRIDE,
					   (fstride << 16) | fstride);

		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_Y,
					   lower_32_bits(f_iova[0] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_C,
					   lower_32_bits(f_iova[0] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_STRIDE,
					   (fstride << 16) | fstride);

		/* RCHN[4] / WCHN[2]: 4-slot RGME reference ring (C mirrors Y). */
		rgme_r = histb_vpss_mcdi_strip_iova(mcdi_iova, &mcdi->rgme_wbc,
						    h4, s);
		rgme_w = histb_vpss_mcdi_strip_iova(mcdi_iova, &mcdi->rgme_wbc,
						    (h4 + 1) & 3, s);
		rgme_stride = (mcdi->rgme_wbc.strip_pitch[s] << 16) |
			      mcdi->rgme_wbc.strip_pitch[s];

		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x00,
					   BIT(31));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x08,
					   ((fh - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x14,
					   lower_32_bits(rgme_r));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x1c,
					   lower_32_bits(rgme_r));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x48,
					   rgme_stride);

		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x00,
					   BIT(31));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x0c,
					   lower_32_bits(rgme_w));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x14,
					   lower_32_bits(rgme_w));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x18,
					   rgme_stride);
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x30,
					   ((fh - 1) << 16) | (sw - 1));

		/* Solo RCHN[6] / WCHN[4]: DEI ST motion history (3 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 6,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dei,
									  h3, s),
					       st_w, fh,
					       mcdi->dei.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 4,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dei,
									  n3, s),
					       st_w, fh,
					       mcdi->dei.strip_pitch[s]);

		/* Solo RCHN[7] / WCHN[5]: DICNT (2 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 7,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dicnt,
									  h2, s),
					       dicnt_w, fh,
					       mcdi->dicnt.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 5,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dicnt,
									  h2 ^ 1, s),
					       dicnt_w, fh,
					       mcdi->dicnt.strip_pitch[s]);

		/* Solo RCHN[8] / WCHN[6]: BLKMT (2 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 8,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmt,
									  h2, s),
					       blk_w, blk_h,
					       mcdi->blkmt.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 6,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmt,
									  h2 ^ 1, s),
					       blk_w, blk_h,
					       mcdi->blkmt.strip_pitch[s]);

		/* Solo RCHN[9,10] / WCHN[7]: BLKMV (4 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 9,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  h4, s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 10,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  (h4 + 1) & 3,
									  s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 7,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  (h4 + 2) & 3,
									  s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);

		/* Solo RCHN[11,12] / WCHN[8]: RGMV (3 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 11,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  h3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 12,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  n3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 8,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  w3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);

		/* Solo RCHN[13] / WCHN[9]: PRJH (3 slots, width = cells << 7). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 13,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjh,
									  h3, s),
					       cells << 7, rg_h,
					       mcdi->prjh.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 9,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjh,
									  w3, s),
					       cells << 7, rg_h,
					       mcdi->prjh.strip_pitch[s]);

		/* Solo RCHN[14] / WCHN[10]: PRJV (3 slots, width = cells << 4). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 14,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjv,
									  h3, s),
					       cells << 4, rg_h,
					       mcdi->prjv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 10,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjv,
									  w3, s),
					       cells << 4, rg_h,
					       mcdi->prjv.strip_pitch[s]);

		/* OUT0: full progressive NV12 strip stitched via WCH_OUT0 HOR_OFF. */
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_CTRL, BIT(31));
		if (st->out_off)
			histb_vpss_node_slot_write(vpss, s,
						   MV310_VPSS_OUT_CTRL +
						   GK6323_VPSS_WCH_HV_OFF,
						   st->out_off);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_SIZE,
					   ((h - 1) << 16) | (st->out_w - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_Y,
					   lower_32_bits(out_iova));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_C,
					   lower_32_bits(out_iova +
							 dei->output_stride * h));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_STRIDE,
					   (dei->output_stride << 16) |
					   dei->output_stride);

		if (split) {
			histb_vpss_node_slot_write(vpss, s, MV310_VPSS_NODE_ID,
						   GK6323_VPSS_SPLIT_NODE_ID_BASE +
						   s);
			histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_NEXT,
						   lower_32_bits(next_dma));
		}
	}
}

static int histb_vpss_gk6323_mcdi_run(struct histb_vpss *vpss,
				      struct histb_vpss_mcdi *mcdi,
				      const struct histb_vpss_dei_frame *frame,
				      const struct histb_vpss_field fields[4],
				      dma_addr_t output)
{
	struct histb_media_smmu_mapping fmaps[4] = {};
	struct histb_media_smmu_mapping out_map = {}, mcdi_map = {};
	dma_addr_t f_base[4], f_iova[4];
	u32 stride = frame->stride;
	u32 height = frame->height * 2;
	size_t frame_bytes = (size_t)stride * height * 3 / 2;
	size_t out_bytes = (size_t)frame->output_stride * height * 3 / 2;
	unsigned int i, mapped = 0;
	int ret;

	for (i = 0; i < 4; i++) {
		dma_addr_t base = fields[i].addr - (fields[i].bottom ? stride : 0);

		ret = histb_media_smmu_map_phys(&vpss->smmu, base, frame_bytes,
						SZ_4K, &fmaps[i]);
		if (ret)
			goto unmap;
		f_base[i] = fmaps[i].iova;
		f_iova[i] = fmaps[i].iova + (fields[i].bottom ? stride : 0);
		mapped++;
	}
	ret = histb_media_smmu_map_phys(&vpss->smmu, output, out_bytes,
					SZ_4K, &out_map);
	if (ret)
		goto unmap;
	ret = histb_media_smmu_map_phys(&vpss->smmu, mcdi->dma, mcdi->size,
					SZ_4K, &mcdi_map);
	if (ret)
		goto unmap_out;

	histb_vpss_gk6323_mcdi_node(vpss, mcdi, mcdi_map.iova, frame,
				    f_base, f_iova, out_map.iova);
	ret = histb_vpss_submit(vpss);
	if (ret)
		histb_vpss_reset(vpss);
	else
		mcdi->head = (mcdi->head + 1) % 12;

	histb_media_smmu_unmap(&mcdi_map);
unmap_out:
	histb_media_smmu_unmap(&out_map);
unmap:
	while (mapped--)
		histb_media_smmu_unmap(&fmaps[mapped]);
	return ret;
}

static bool histb_vpss_field_equal(const struct histb_vpss_field *a, const struct histb_vpss_field *b)
{
	return a->addr == b->addr && a->timestamp == b->timestamp && a->bottom == b->bottom;
}

int histb_vpss_mcdi_process(struct histb_vpss *vpss, struct histb_vpss_mcdi **state,
			    const struct histb_vpss_dei_frame *frame,
			    const struct histb_vpss_field fields[4], dma_addr_t output)
{
	struct histb_vpss_mcdi *mcdi = *state;
	u32 width = frame->width, height = frame->height * 2;
	bool prime;
	int ret;

	if (!vpss || vpss->backend->mv310)
		return -EOPNOTSUPP;
	if (vpss->backend->gk6323 &&
	    (frame->ten_bit || width > GK6323_VPSS_MCDI_MAX_WIDTH))
		return -EOPNOTSUPP;
	if (width < HISTB_VPSS_CV200_MIN_DIM || height < HISTB_VPSS_CV200_MIN_DIM ||
	    width > HISTB_VPSS_DEI_MAX_WIDTH || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    !IS_ALIGNED(width | height, 4) || !IS_ALIGNED(frame->stride | frame->output_stride, 64) ||
	    frame->stride < width || frame->output_stride < width ||
	    frame->stride > (vpss->backend->gk6323 ? U16_MAX / 2 : U16_MAX) ||
	    frame->output_stride > U16_MAX ||
	    fields[0].bottom == fields[1].bottom ||
	    fields[2].bottom == fields[1].bottom || fields[3].bottom != fields[1].bottom)
		return -EINVAL;
	if (!output || !histb_vpss_dma_valid(vpss, output, (size_t)frame->output_stride * height * 3 / 2))
		return -ERANGE;
	for (unsigned int i = 0; i < 4; i++) {
		dma_addr_t base;

		if (!fields[i].addr)
			return -ERANGE;
		if (vpss->backend->gk6323) {
			if (fields[i].bottom && fields[i].addr < frame->stride)
				return -ERANGE;
			base = fields[i].addr - (fields[i].bottom ? frame->stride : 0);
		} else {
			base = fields[i].addr;
		}
		if (!histb_vpss_dma_valid(vpss, base,
					  (size_t)frame->stride * height * 3 / 2))
			return -ERANGE;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		mutex_unlock(&vpss->lock);
		return -EBUSY;
	}
	if (!mcdi || mcdi->width != width || mcdi->height != height) {
		histb_vpss_mcdi_free(mcdi);
		*state = NULL;
		mcdi = histb_vpss_mcdi_alloc(vpss, width, height);
		if (IS_ERR(mcdi)) {
			mutex_unlock(&vpss->lock);
			return PTR_ERR(mcdi);
		}
		*state = mcdi;
	}
	prime = !mcdi->valid || mcdi->tff != frame->top_field_first ||
		histb_vpss_field_equal(&fields[0], &fields[1]);
	if (!prime) {
		bool step1 = true;
		bool step2 = vpss->backend->gk6323 &&
			     fields[0].timestamp != 0 &&
			     fields[0].addr != fields[2].addr &&
			     fields[1].timestamp == fields[0].timestamp + 1 &&
			     fields[2].timestamp == fields[1].timestamp + 1 &&
			     fields[0].timestamp == mcdi->history[1].timestamp &&
			     fields[1].timestamp == mcdi->history[2].timestamp &&
			     fields[0].bottom == mcdi->history[1].bottom &&
			     fields[1].bottom == mcdi->history[2].bottom;

		for (unsigned int i = 0; i < ARRAY_SIZE(mcdi->history); i++) {
			if (!histb_vpss_field_equal(&mcdi->history[i], &fields[i])) {
				step1 = false;
				break;
			}
		}
		prime = !step1 && !step2;
	}
	if (prime) {
		memset(mcdi->cpu, 0, mcdi->size);
		mcdi->head = 0;
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}

	if (vpss->backend->gk6323) {
		ret = histb_vpss_gk6323_mcdi_run(vpss, mcdi, frame, fields,
						 output);
		if (ret)
			goto put;
	} else {
		/* VHD0 trails each field by two. Prime with CUR and NEXT1 so
		 * that ingesting NEXT2 writes CUR to the user's destination,
		 * including the first output.
		 */
		for (unsigned int i = prime ? 1 : 3; i < 4; i++) {
			histb_vpss_mcdi_node(vpss, mcdi, frame, &fields[i],
					     output, prime);
			ret = histb_vpss_submit(vpss);
			if (ret) {
				histb_vpss_reset(vpss);
				goto put;
			}
			/* The scratch rings contain two, three and four slots. */
			mcdi->head = (mcdi->head + 1) % 12;
		}
	}
	memcpy(mcdi->history, fields + 1, sizeof(mcdi->history));
	mcdi->tff = frame->top_field_first;
put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mcdi->valid = !ret;
	mutex_unlock(&vpss->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_process);


struct histb_vpss *histb_vpss_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct device_node *node;
	struct histb_vpss *vpss;

	node = of_parse_phandle(consumer->of_node, "hisilicon,vpss", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	vpss = platform_get_drvdata(pdev);
	if (!vpss) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	if (!device_link_add(consumer, &pdev->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER | DL_FLAG_PM_RUNTIME)) {
		put_device(&pdev->dev);
		return ERR_PTR(-ENOMEM);
	}

	return vpss;
}
EXPORT_SYMBOL_GPL(histb_vpss_get);

void histb_vpss_put(struct histb_vpss *vpss)
{
	if (vpss)
		put_device(vpss->dev);
}
EXPORT_SYMBOL_GPL(histb_vpss_put);

static int histb_vpss_runtime_resume(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	if (vpss->backend->gk6323) {
		/* Match 802 vpss_drv_set_clock_en: enable clock before reset handshake. */
		ret = clk_prepare_enable(vpss->clock);
		if (ret)
			return ret;
		vpss->clock_enabled = true;
		udelay(10);
		ret = reset_control_assert(vpss->reset);
		if (ret)
			goto err_clock;
		udelay(10);
		ret = histb_vpss_gk6323_wait_version(vpss, 0);
		if (ret)
			goto err_clock;
		ret = reset_control_deassert(vpss->reset);
		if (ret)
			goto err_clock;
		udelay(10);
		ret = histb_vpss_gk6323_wait_version(vpss, GK6323_VPSS_VERSION_ACTIVE);
		if (ret) {
			reset_control_assert(vpss->reset);
			goto err_clock;
		}
	} else {
		ret = reset_control_assert(vpss->reset);
		if (ret)
			return ret;
		udelay(1);
		if (!vpss->backend->mv310) {
			ret = clk_set_rate(vpss->clock, HISTB_VPSS_CORE_RATE);
			if (ret)
				return ret;
			if (clk_get_rate(vpss->clock) != HISTB_VPSS_CORE_RATE) {
				dev_err(vpss->dev, "VPSS core clock did not reach %lu Hz\n",
					HISTB_VPSS_CORE_RATE);
				return -EIO;
			}
		}
		ret = clk_prepare_enable(vpss->clock);
		if (ret)
			return ret;
		vpss->clock_enabled = true;
		udelay(1);
		ret = reset_control_deassert(vpss->reset);
		if (ret)
			goto err_clock;
		udelay(1);
	}
	vpss->engine_faulted = false;
	vpss->backend->init(vpss);
	enable_irq(vpss->irq);
	return 0;

err_clock:
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
	return ret;
}

static int histb_vpss_runtime_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	if (!vpss->clock_enabled)
		return 0;

	disable_irq(vpss->irq);
	writel(0, vpss->regs + histb_vpss_int_mask_reg(vpss));
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323) {
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	}
	histb_vpss_program_smmu(vpss, false);
	ret = reset_control_assert(vpss->reset);
	if (ret) {
		enable_irq(vpss->irq);
		return ret;
	}
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
	return 0;
}

static int __maybe_unused histb_vpss_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	/* Do not hold lock while M2M waits: device_run itself takes it. */
	mutex_lock(&vpss->dev_mutex);
	v4l2_m2m_suspend(vpss->m2m_dev);
	/* Internal decoder calls are not M2M jobs. Join their DMA/completion
	 * owner, then reject further calls before runtime PM can reset VPSS.
	 */
	mutex_lock(&vpss->lock);
	vpss->quiescing = true;
	ret = pm_runtime_force_suspend(dev);
	mutex_unlock(&vpss->lock);
	mutex_unlock(&vpss->dev_mutex);
	return ret;
}

static int __maybe_unused histb_vpss_resume(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&vpss->lock);
	ret = pm_runtime_force_resume(dev);
	if (!ret)
		vpss->quiescing = false;
	mutex_unlock(&vpss->lock);
	/* resume may synchronously enter device_run, which needs lock. */
	if (!ret)
		v4l2_m2m_resume(vpss->m2m_dev);
	return ret;
}

static const struct dev_pm_ops histb_vpss_pm_ops = {
	SET_RUNTIME_PM_OPS(histb_vpss_runtime_suspend,
			   histb_vpss_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(histb_vpss_suspend, histb_vpss_resume)
};
struct histb_vpss_ctx {
	struct v4l2_fh fh;
	struct histb_vpss *vpss;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	struct v4l2_rect crop;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *tnr;
	struct v4l2_ctrl *snr;
	struct v4l2_ctrl *mcdi_ctrl;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *rotate;
	struct histb_vpss_transform transform;
	struct histb_vpss_nr nr;
	struct histb_vpss_gk6323_pq_state pq_state;
	struct histb_vpss_mcdi *mcdi;
	void *dei_prev_cpu;
	dma_addr_t dei_prev_dma;
	size_t dei_prev_size;
	bool dei_prev_valid;
	bool use_dei;
	bool use_mcdi;
	u32 src_sequence;
	u32 dst_sequence;
};

static inline struct histb_vpss_ctx *fh_to_vpss_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct histb_vpss_ctx, fh);
}

static bool histb_vpss_crop_valid(const struct v4l2_pix_format *pix,
				 const struct v4l2_rect *r)
{
	return r->left >= 0 && r->top >= 0 &&
	       IS_ALIGNED(r->left | r->width, 4) &&
	       IS_ALIGNED(r->top | r->height, 2) &&
	       r->width >= HISTB_VPSS_CV200_MIN_DIM && r->height >= HISTB_VPSS_CV200_MIN_DIM &&
	       r->width <= pix->width && r->height <= pix->height &&
	       r->left <= pix->width - r->width && r->top <= pix->height - r->height;
}

static int histb_vpss_m2m_queue_setup(struct vb2_queue *vq,
				      unsigned int *nbuffers, unsigned int *nplanes,
				      unsigned int sizes[], struct device *alloc_devs[])
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
				      &ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < pix->sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = pix->sizeimage;
	return 0;
}

static int histb_vpss_m2m_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = vq->is_output ? &ctx->src_fmt : &ctx->dst_fmt;
	dma_addr_t dma;

	if (vb2_plane_size(vb, 0) < pix->sizeimage)
		return -EINVAL;
	if (ctx->vpss->backend->mv310)
		return 0;

	if (vq->is_output) {
		struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

		if (vb2_get_plane_payload(vb, 0) < pix->sizeimage ||
		    (vbuf->field != V4L2_FIELD_ANY && vbuf->field != pix->field))
			return -EINVAL;
		vbuf->field = pix->field;
	}
	dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (!IS_ALIGNED(dma, HISTB_VPSS_CV200_DMA_ALIGN) ||
	    !histb_vpss_dma_valid(ctx->vpss, dma, pix->sizeimage))
		return -ERANGE;

	return 0;
}

static void histb_vpss_m2m_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static const struct v4l2_ctrl_config histb_vpss_tnr_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_TNR,
	.name = "Temporal Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_vpss_snr_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_SNR,
	.name = "Spatial Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_vpss_mcdi_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_MCDI,
	.name = "Motion Compensated Deinterlace",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static struct vb2_queue *histb_vpss_other_queue(struct histb_vpss_ctx *ctx,
					       struct vb2_queue *vq)
{
	return vq->is_output ? v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx) :
			       v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
}

static void histb_vpss_grab_controls(struct histb_vpss_ctx *ctx, bool grab)
{
	v4l2_ctrl_grab(ctx->tnr, grab);
	v4l2_ctrl_grab(ctx->snr, grab);
	v4l2_ctrl_grab(ctx->mcdi_ctrl, grab);
	v4l2_ctrl_grab(ctx->hflip, grab);
	v4l2_ctrl_grab(ctx->vflip, grab);
	v4l2_ctrl_grab(ctx->rotate, grab);
}

static bool histb_vpss_is_packed(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_YUYV ||
	       fourcc == V4L2_PIX_FMT_YVYU ||
	       fourcc == V4L2_PIX_FMT_UYVY;
}

static u8 histb_vpss_packed_order(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_YVYU:
		return 1;
	case V4L2_PIX_FMT_UYVY:
		return 2;
	default:
		return 0;
	}
}

static u32 histb_vpss_gk6323_vdh_pitch(u32 width)
{
	if (width & 255U)
		return (width & ~255U) + ((width & 256U) ? 512U : 256U);
	return width;
}

static u8 histb_vpss_gk6323_lchdr_mode(const struct v4l2_pix_format *src,
				       const struct v4l2_pix_format *dst)
{
	if (src->xfer_func == V4L2_XFER_FUNC_SMPTE2084) {
		if (dst->xfer_func == V4L2_XFER_FUNC_ARIB_STD_B67)
			return HISTB_VPSS_LCHDR_HDR10_TO_HLG;
		if (dst->xfer_func != V4L2_XFER_FUNC_SMPTE2084)
			return HISTB_VPSS_LCHDR_HDR10_TO_SDR;
	} else if (src->xfer_func == V4L2_XFER_FUNC_ARIB_STD_B67) {
		if (dst->xfer_func != V4L2_XFER_FUNC_ARIB_STD_B67 &&
		    dst->xfer_func != V4L2_XFER_FUNC_SMPTE2084)
			return HISTB_VPSS_LCHDR_HLG_TO_SDR;
	}

	return HISTB_VPSS_LCHDR_OFF;
}

static int histb_vpss_m2m_prepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_queue *other = histb_vpss_other_queue(ctx, vq);
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	const struct v4l2_pix_format *dst = &ctx->dst_fmt;
	bool gk6323 = ctx->vpss->backend->gk6323;
	bool tnr, snr, mcdi, interlaced;
	u32 rotate, flips;
	enum histb_vpss_format fmt_in, fmt_out;

	if (ctx->vpss->backend->mv310)
		return 0;
	if (!vb2_is_streaming(other)) {
		histb_vpss_grab_controls(ctx, true);
		return 0;
	}

	rotate = v4l2_ctrl_g_ctrl(ctx->rotate);
	flips = (v4l2_ctrl_g_ctrl(ctx->hflip) ? HISTB_VPSS_OUTPUT_MIRROR : 0) |
		(v4l2_ctrl_g_ctrl(ctx->vflip) ? HISTB_VPSS_OUTPUT_FLIP : 0);
	tnr = ctx->tnr && v4l2_ctrl_g_ctrl(ctx->tnr);
	snr = ctx->snr && v4l2_ctrl_g_ctrl(ctx->snr);
	mcdi = ctx->mcdi_ctrl && v4l2_ctrl_g_ctrl(ctx->mcdi_ctrl);
	interlaced = gk6323 && (src->field == V4L2_FIELD_INTERLACED_TB ||
				src->field == V4L2_FIELD_INTERLACED_BT);
	fmt_in = histb_vpss_format(src->pixelformat);
	fmt_out = histb_vpss_format(dst->pixelformat);

	ctx->use_dei = false;
	ctx->use_mcdi = false;
	ctx->dei_prev_valid = false;
	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));

	if (interlaced) {
		if (src->pixelformat != V4L2_PIX_FMT_NV12 ||
		    dst->pixelformat != V4L2_PIX_FMT_NV12 ||
		    src->width != dst->width || src->height != dst->height ||
		    src->width < 128 || src->width > HISTB_VPSS_DEI_MAX_WIDTH ||
		    src->height < 64 || src->height > HISTB_VPSS_DEI_MAX_HEIGHT ||
		    (src->height & 3) || flips || rotate || ctx->crop.width ||
		    tnr || snr)
			return -EINVAL;
		if (mcdi && src->width <= GK6323_VPSS_MCDI_MAX_WIDTH) {
			if (!IS_ALIGNED(src->width, 4) ||
			    !IS_ALIGNED(src->bytesperline | dst->bytesperline, 64) ||
			    src->bytesperline > U16_MAX / 2)
				return -EINVAL;
		} else {
			mcdi = false;
		}
		ctx->dei_prev_cpu = dma_alloc_coherent(ctx->vpss->dev,
						       src->sizeimage,
						       &ctx->dei_prev_dma,
						       GFP_KERNEL);
		if (!ctx->dei_prev_cpu)
			return -ENOMEM;
		if (!histb_vpss_dma_valid(ctx->vpss, ctx->dei_prev_dma,
					  src->sizeimage)) {
			dma_free_coherent(ctx->vpss->dev, src->sizeimage,
					  ctx->dei_prev_cpu, ctx->dei_prev_dma);
			ctx->dei_prev_cpu = NULL;
			return -ERANGE;
		}
		ctx->dei_prev_size = src->sizeimage;
		ctx->use_dei = true;
		ctx->use_mcdi = mcdi;
		return 0;
	}

	if (gk6323) {
		bool ht10_in = src->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10;
		bool p010_out = dst->pixelformat == V4L2_PIX_FMT_P010;
		bool packed_in = histb_vpss_is_packed(src->pixelformat);
		bool packed_out = histb_vpss_is_packed(dst->pixelformat);
		u32 sw = ctx->crop.width ?: src->width;
		u32 sh = ctx->crop.height ?: src->height;

		if (rotate == 180) {
			flips ^= HISTB_VPSS_OUTPUT_MIRROR | HISTB_VPSS_OUTPUT_FLIP;
			rotate = 0;
		}
		if (rotate) {
			if (flips || tnr || snr || ctx->crop.width ||
			    ht10_in || p010_out || packed_in || packed_out ||
			    fmt_in != HISTB_VPSS_SP420 ||
			    src->pixelformat != dst->pixelformat ||
			    histb_vpss_gk6323_lchdr_mode(src, dst) !=
			    HISTB_VPSS_LCHDR_OFF ||
			    src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
			    src->height > HISTB_VPSS_CV200_MAX_HEIGHT ||
			    !histb_vpss_rotation_valid(src->width, src->height,
						       dst->width, dst->height))
				return -EINVAL;
			ctx->transform = (struct histb_vpss_transform) {
				.rotation = rotate,
			};
			return 0;
		}
		if (p010_out) {
			if (!ht10_in || tnr || snr ||
			    histb_vpss_gk6323_lchdr_mode(src, dst) !=
			    HISTB_VPSS_LCHDR_OFF)
				return -EINVAL;
			if (ctx->crop.width) {
				if (sw != dst->width || sh != dst->height)
					return -EINVAL;
			} else if (dst->width > src->width ||
				   dst->height > src->height) {
				return -EINVAL;
			}
		}
		if ((packed_in || packed_out) &&
		    (tnr || snr || p010_out ||
		     src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		     dst->width > HISTB_VPSS_CV200_MAX_WIDTH))
			return -EINVAL;
		if ((tnr || snr) &&
		    (ht10_in || p010_out || fmt_in || fmt_out ||
		     src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		     src->height > HISTB_VPSS_CV200_MAX_HEIGHT))
			return -EINVAL;
		if (!p010_out &&
		    !histb_vpss_cv200_scale_valid(sw, sh, dst->width, dst->height))
			return -EINVAL;

		ctx->transform = (struct histb_vpss_transform) {
			.flips = flips,
			.input_format = fmt_in,
			.output_format = fmt_out,
			.snr = snr,
			.lchdr_full_range =
				src->quantization == V4L2_QUANTIZATION_FULL_RANGE,
			.crop = ctx->crop,
			.pq_state = (tnr || snr) ? &ctx->pq_state : NULL,
		};
		if (tnr)
			return histb_vpss_nr_alloc(ctx->vpss, &ctx->nr,
						   src->width, src->height);
		return 0;
	}

	if ((fmt_in || fmt_out) && (tnr || snr || rotate == 90 || rotate == 270 ||
				   histb_vpss_cv200_uhd_input(src->width, src->height)))
		return -EINVAL;
	if (rotate == 180) {
		flips ^= HISTB_VPSS_OUTPUT_MIRROR | HISTB_VPSS_OUTPUT_FLIP;
		rotate = 0;
	}
	if (rotate) {
		if (flips || tnr || snr || ctx->crop.width ||
		    src->pixelformat != dst->pixelformat ||
		    histb_vpss_cv200_uhd_input(src->width, src->height) ||
		    !histb_vpss_rotation_valid(src->width, src->height, dst->width, dst->height))
			return -EINVAL;
		ctx->transform = (struct histb_vpss_transform) { .rotation = rotate };
		return 0;
	}

	/* Check the pair when the second queue starts. Neither can then change. */
	if (!histb_vpss_cv200_scale_valid(ctx->crop.width ?: src->width,
					ctx->crop.height ?: src->height, dst->width, dst->height))
		return -EINVAL;
	ctx->transform = (struct histb_vpss_transform) {
		.flips = flips,
		.input_format = fmt_in,
		.output_format = fmt_out,
		.snr = snr,
		.crop = ctx->crop,
	};
	if (tnr) {
		if (histb_vpss_cv200_uhd_input(src->width, src->height))
			return -EINVAL;
		return histb_vpss_nr_alloc(ctx->vpss, &ctx->nr, src->width, src->height);
	}

	return 0;
}

static void histb_vpss_m2m_unprepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	if (ctx->vpss->backend->mv310)
		return;
	/* vb2 and M2M have already drained any in-flight job for this handle. */
	histb_vpss_nr_free(ctx->vpss, &ctx->nr);
	histb_vpss_mcdi_free(ctx->mcdi);
	ctx->mcdi = NULL;
	if (ctx->dei_prev_cpu) {
		dma_free_coherent(ctx->vpss->dev, ctx->dei_prev_size,
				  ctx->dei_prev_cpu, ctx->dei_prev_dma);
		ctx->dei_prev_cpu = NULL;
		ctx->dei_prev_size = 0;
	}
	ctx->dei_prev_valid = false;
	ctx->use_dei = false;
	ctx->use_mcdi = false;
	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));
	if (!vb2_is_streaming(histb_vpss_other_queue(ctx, vq)))
		histb_vpss_grab_controls(ctx, false);
}

static int histb_vpss_m2m_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	if (vq->is_output)
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;
	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));

	return 0;
}

static void histb_vpss_m2m_stop_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops histb_vpss_m2m_qops = {
	.queue_setup = histb_vpss_m2m_queue_setup,
	.buf_prepare = histb_vpss_m2m_buf_prepare,
	.buf_queue = histb_vpss_m2m_buf_queue,
	.prepare_streaming = histb_vpss_m2m_prepare_streaming,
	.unprepare_streaming = histb_vpss_m2m_unprepare_streaming,
	.start_streaming = histb_vpss_m2m_start_streaming,
	.stop_streaming = histb_vpss_m2m_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static void histb_vpss_m2m_device_run(void *priv)
{
	struct histb_vpss_ctx *ctx = priv;
	struct histb_vpss *vpss = ctx->vpss;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct histb_vpss_frame frame = { 0 };
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	frame.input_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	frame.input_size = vb2_plane_size(&src_buf->vb2_buf, 0);
	frame.output_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	frame.output_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	frame.input_width = ctx->src_fmt.width;
	frame.input_height = ctx->src_fmt.height;
	frame.width = ctx->dst_fmt.width;
	frame.height = ctx->dst_fmt.height;
	frame.input_stride = ctx->src_fmt.bytesperline;
	frame.output_stride = ctx->dst_fmt.bytesperline;
	frame.input_height_align = 1;
	frame.input_nv21 = histb_vpss_vu(ctx->src_fmt.pixelformat);
	if (vpss->backend->mv310) {
		frame.input_layout = HISTB_VPSS_INPUT_MV310_LINEAR;
		frame.input_c_offset = frame.input_stride * frame.input_height;
		frame.input_c_stride = frame.input_stride;
	} else if (vpss->backend->gk6323) {
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) {
			u32 alloc_h = ALIGN(frame.input_height, 64U);

			frame.input_layout = HISTB_VPSS_INPUT_GK6323_TILE;
			frame.input_ten_bit = true;
			frame.input_height_align = 64U;
			frame.input_nv21 = true;
			frame.input_y_offset = 0;
			frame.input_c_offset = frame.input_stride * alloc_h;
			frame.input_c_stride = frame.input_stride;
			frame.input_low_y_offset =
				frame.input_stride * alloc_h * 3 / 2;
			frame.input_low_stride = frame.input_stride / 4;
			frame.input_low_c_offset =
				frame.input_low_y_offset +
				frame.input_low_stride * alloc_h;
		} else if (histb_vpss_is_packed(ctx->src_fmt.pixelformat)) {
			frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
			frame.input_packed_yuv = true;
			frame.input_packed_order =
				histb_vpss_packed_order(ctx->src_fmt.pixelformat);
			frame.input_c_offset = 0;
			frame.input_c_stride = frame.input_stride;
		} else {
			frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
			frame.input_c_offset =
				frame.input_stride * frame.input_height;
			frame.input_c_stride = frame.input_stride;
		}

		if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010) {
			frame.output_ten_bit = true;
			frame.output_nv21 = false;
			frame.output_cpu = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
		} else if (histb_vpss_is_packed(ctx->dst_fmt.pixelformat)) {
			frame.output_packed_yuv = true;
			frame.output_packed_order =
				histb_vpss_packed_order(ctx->dst_fmt.pixelformat);
		} else {
			frame.output_nv21 =
				histb_vpss_vu(ctx->dst_fmt.pixelformat);
		}

		frame.lchdr_mode = histb_vpss_gk6323_lchdr_mode(&ctx->src_fmt,
								&ctx->dst_fmt);
	} else {
		frame.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR;
		frame.output_nv21 = histb_vpss_vu(ctx->dst_fmt.pixelformat);
	}

	if (ctx->use_dei) {
		bool tff = ctx->src_fmt.field == V4L2_FIELD_INTERLACED_TB;
		u32 stride = ctx->src_fmt.bytesperline;
		dma_addr_t cur_base = frame.input_dma;
		dma_addr_t prev_base = ctx->dei_prev_valid ?
			ctx->dei_prev_dma : cur_base;
		dma_addr_t f0 = prev_base + (tff ? 0 : stride);
		dma_addr_t f1 = prev_base + (tff ? stride : 0);
		dma_addr_t f2 = cur_base + (tff ? 0 : stride);
		dma_addr_t f3 = cur_base + (tff ? stride : 0);
		struct histb_vpss_dei_frame dei = {
			.ref_dma = f0,
			.cur_dma = f1,
			.nxt1_dma = f2,
			.nxt2_dma = f3,
			.width = ctx->src_fmt.width,
			.height = ctx->src_fmt.height / 2,
			.stride = stride,
			.output_stride = ctx->dst_fmt.bytesperline,
			.top_field_first = tff,
			.bottom_field = tff,
		};

		if (ctx->use_mcdi) {
			u64 ts = ctx->dei_prev_valid ? (u64)ctx->src_sequence * 2 : 0;
			struct histb_vpss_field fields[4] = {
				{ .addr = f0, .timestamp = ts, .bottom = !tff },
				{ .addr = f1, .timestamp = ts + 1, .bottom = tff },
				{ .addr = f2, .timestamp = ts + 2, .bottom = !tff },
				{ .addr = f3, .timestamp = ts + 3, .bottom = tff },
			};

			ret = histb_vpss_mcdi_process(vpss, &ctx->mcdi, &dei,
						      fields, frame.output_dma);
		} else {
			ret = histb_vpss_dei(vpss, &dei, frame.output_dma);
		}
		if (!ret && ctx->dei_prev_cpu) {
			void *src_vaddr = vb2_plane_vaddr(&src_buf->vb2_buf, 0);

			if (src_vaddr) {
				memcpy(ctx->dei_prev_cpu, src_vaddr,
				       ctx->dei_prev_size);
				ctx->dei_prev_valid = true;
			}
		}
	} else {
		ret = histb_vpss_process(vpss, &frame,
					 ctx->nr.cpu ? &ctx->nr : NULL,
					 &ctx->transform);
	}

	if (vpss->backend->mv310) {
		dst_buf->vb2_buf.timestamp = src_buf->vb2_buf.timestamp;
	} else {
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, false);
		src_buf->sequence = ctx->src_sequence++;
		dst_buf->sequence = ctx->dst_sequence++;
		dst_buf->field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
				      ret ? 0 : ctx->dst_fmt.sizeimage);
	}
	v4l2_m2m_buf_done_and_job_finish(vpss->m2m_dev, ctx->fh.m2m_ctx,
					ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static const struct v4l2_m2m_ops histb_vpss_m2m_ops = {
	.device_run = histb_vpss_m2m_device_run,
};

static int histb_vpss_m2m_querycap(struct file *file, void *priv,
				   struct v4l2_capability *cap)
{
	struct histb_vpss *vpss = video_drvdata(file);
	const char *card = "HiSilicon Hi3798CV200 VPSS";

	if (of_device_is_compatible(vpss->dev->of_node, "goke,gk6323v100c-vpss"))
		card = "Goke GK6323V100C VPSS";
	else if (of_device_is_compatible(vpss->dev->of_node, "hisilicon,hi3798mv310-vpss"))
		card = "HiSilicon Hi3798MV310 VPSS";

	strscpy(cap->driver, "histb-vpss", sizeof(cap->driver));
	strscpy(cap->card, card, sizeof(cap->card));
	return 0;
}

static const u32 histb_vpss_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YVYU, V4L2_PIX_FMT_UYVY,
};

static const u32 histb_vpss_gk6323_out_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YVYU, V4L2_PIX_FMT_UYVY,
	V4L2_PIX_FMT_HISTB_TILED_10,
};

static const u32 histb_vpss_gk6323_cap_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_P010,
};

static const u32 *histb_vpss_format_table(const struct histb_vpss_ctx *ctx,
					  bool output, unsigned int *count)
{
	if (ctx->vpss->backend->gk6323) {
		if (output) {
			*count = ARRAY_SIZE(histb_vpss_gk6323_out_formats);
			return histb_vpss_gk6323_out_formats;
		}
		*count = ARRAY_SIZE(histb_vpss_gk6323_cap_formats);
		return histb_vpss_gk6323_cap_formats;
	}
	if (ctx->vpss->backend->mv310) {
		*count = output ? 2 : 1;
		return histb_vpss_formats;
	}
	*count = output ? ARRAY_SIZE(histb_vpss_formats) : 4;
	return histb_vpss_formats;
}

static int histb_vpss_m2m_enum_fmt(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	unsigned int count;
	const u32 *fmts = histb_vpss_format_table(ctx,
						  V4L2_TYPE_IS_OUTPUT(f->type),
						  &count);

	if (f->index >= count)
		return -EINVAL;
	f->pixelformat = fmts[f->index];
	return 0;
}

static void histb_vpss_m2m_capture_colorimetry(const struct histb_vpss_ctx *ctx,
					      struct v4l2_pix_format *pix)
{
	/* The standalone CV200 path resizes/reorders samples, not colors. */
	pix->colorspace = ctx->src_fmt.colorspace;
	pix->xfer_func = ctx->src_fmt.xfer_func;
	pix->ycbcr_enc = ctx->src_fmt.ycbcr_enc;
	pix->quantization = ctx->src_fmt.quantization;
}

static int histb_vpss_m2m_g_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	if (!ctx->vpss->backend->mv310 && !ctx->vpss->backend->gk6323 &&
	    !V4L2_TYPE_IS_OUTPUT(f->type))
		histb_vpss_m2m_capture_colorimetry(ctx, &f->fmt.pix);
	return 0;
}

static int histb_vpss_m2m_try_fmt(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	bool mv310 = ctx->vpss->backend->mv310;
	bool gk6323 = ctx->vpss->backend->gk6323;
	unsigned int i, rows, count;
	const u32 *fmts = histb_vpss_format_table(ctx, output, &count);

	for (i = 0; i < count; i++)
		if (pix->pixelformat == fmts[i])
			break;
	if (i == count)
		pix->pixelformat = V4L2_PIX_FMT_NV12;
	if (gk6323 && output && pix->pixelformat == V4L2_PIX_FMT_NV12 &&
	    (pix->field == V4L2_FIELD_INTERLACED_TB ||
	     pix->field == V4L2_FIELD_INTERLACED_BT ||
	     pix->field == V4L2_FIELD_INTERLACED)) {
		if (pix->field == V4L2_FIELD_INTERLACED)
			pix->field = V4L2_FIELD_INTERLACED_TB;
	} else {
		pix->field = V4L2_FIELD_NONE;
	}
	if (gk6323) {
		int angle = v4l2_ctrl_g_ctrl(ctx->rotate);
		bool rotate = angle == 90 || angle == 270;
		bool ht10 = pix->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10;
		bool p010 = pix->pixelformat == V4L2_PIX_FMT_P010;
		bool packed = histb_vpss_is_packed(pix->pixelformat);
		bool sp422 = histb_vpss_format(pix->pixelformat) == HISTB_VPSS_SP422;
		u32 max_w, max_h, h_align, min_pitch;

		if (rotate && !ht10 && !p010 && !packed && !sp422) {
			max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			max_h = HISTB_VPSS_CV200_MAX_HEIGHT;
			if (!output)
				swap(max_w, max_h);
		} else if (packed || sp422) {
			max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			max_h = HISTB_VPSS_CV200_MAX_HEIGHT;
		} else {
			max_w = 4096;
			max_h = 2304;
		}

		pix->width = ALIGN(clamp_t(u32, pix->width,
					   HISTB_VPSS_CV200_MIN_DIM, max_w),
				   (rotate && !ht10 && !p010 && !packed && !sp422) ?
				   HISTB_VPSS_CV200_ROTATE_ALIGN : 4);
		h_align = (rotate && !ht10 && !p010 && !packed && !sp422) ?
			  HISTB_VPSS_CV200_ROTATE_ALIGN :
			  (ht10 || sp422 || pix->width > 1920) ? 4 : 2;
		pix->height = ALIGN(clamp_t(u32, pix->height,
					    HISTB_VPSS_CV200_MIN_DIM, max_h),
				    h_align);

		if (ht10) {
			u32 alloc_h = ALIGN(pix->height, 64U);
			u32 def_pitch = histb_vpss_gk6323_vdh_pitch(pix->width);

			if (pix->bytesperline >= ALIGN(pix->width, 64U))
				pix->bytesperline = ALIGN(min_t(u32,
								pix->bytesperline,
								round_down(U16_MAX, 64)),
							  64);
			else
				pix->bytesperline = def_pitch;
			pix->sizeimage = (size_t)pix->bytesperline * alloc_h * 15 / 8;
			return 0;
		}

		min_pitch = pix->width * ((p010 || packed) ? 2 : 1);
		pix->bytesperline = ALIGN(clamp_t(u32, pix->bytesperline,
						  min_pitch,
						  round_down(U16_MAX, 64)), 64);
		if (packed)
			rows = pix->height;
		else if (sp422)
			rows = pix->height * 2;
		else
			rows = pix->height + pix->height / 2;
	} else if (mv310) {
		pix->width = clamp_t(u32, ALIGN(pix->width, 16), 32, 1920);
		pix->height = clamp_t(u32, ALIGN(pix->height, 16), 16, 1088);
		pix->bytesperline = ALIGN(pix->width, 64);
		rows = pix->height + pix->height / 2;
	} else {
		int angle = v4l2_ctrl_g_ctrl(ctx->rotate);
		bool rotate = angle == 90 || angle == 270;
		enum histb_vpss_format format = histb_vpss_format(pix->pixelformat);
		bool uhd = !format && !rotate && output &&
			   histb_vpss_cv200_uhd_input(pix->width, pix->height);
		u32 min_pitch;
		u32 align = uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
			    output ? HISTB_VPSS_CV200_IN_PITCH_ALIGN :
				     HISTB_VPSS_CV200_OUT_PITCH_ALIGN;

		if (!uhd) {
			u32 max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			u32 max_h = HISTB_VPSS_CV200_MAX_HEIGHT;

			if (rotate && !output)
				swap(max_w, max_h);
			pix->width = ALIGN(clamp_t(u32, pix->width, HISTB_VPSS_CV200_MIN_DIM, max_w),
					   rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN : 4);
			pix->height = ALIGN(clamp_t(u32, pix->height, HISTB_VPSS_CV200_MIN_DIM, max_h),
					    rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN :
					    format == HISTB_VPSS_SP422 ? 4 : 2);
		}
		min_pitch = pix->width * (format > HISTB_VPSS_SP422 ? 2 : 1);
		pix->bytesperline = ALIGN(clamp_t(u32, pix->bytesperline, min_pitch,
						 round_down(U16_MAX, align)), align);
		rows = pix->height;
		if (format == HISTB_VPSS_SP420)
			rows += pix->height / 2;
		else if (format == HISTB_VPSS_SP422)
			rows += pix->height;
		if (!output)
			histb_vpss_m2m_capture_colorimetry(ctx, pix);
	}
	pix->sizeimage = pix->bytesperline * rows;
	return 0;
}

static int histb_vpss_m2m_s_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = histb_vpss_m2m_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src_fmt = f->fmt.pix;
		ctx->crop = (struct v4l2_rect) { };
	} else {
		ctx->dst_fmt = f->fmt.pix;
	}

	return 0;
}

static int histb_vpss_m2m_g_selection(struct file *file, void *priv,
				     struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		if (ctx->crop.width) {
			sel->r = ctx->crop;
			return 0;
		}
		fallthrough;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = ctx->src_fmt.width,
					     .height = ctx->src_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int histb_vpss_m2m_s_selection(struct file *file, void *priv,
				     struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	    sel->target != V4L2_SEL_TGT_CROP || !histb_vpss_crop_valid(&ctx->src_fmt, &sel->r))
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;

	ctx->crop = sel->r.width == ctx->src_fmt.width && sel->r.height == ctx->src_fmt.height ?
		    (struct v4l2_rect) { } : sel->r;
	return 0;
}

static const struct v4l2_ioctl_ops histb_vpss_m2m_ioctl_ops = {
	.vidioc_querycap = histb_vpss_m2m_querycap,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_enum_fmt_vid_cap = histb_vpss_m2m_enum_fmt,
	.vidioc_enum_fmt_vid_out = histb_vpss_m2m_enum_fmt,
	.vidioc_g_fmt_vid_cap = histb_vpss_m2m_g_fmt,
	.vidioc_g_fmt_vid_out = histb_vpss_m2m_g_fmt,
	.vidioc_try_fmt_vid_cap = histb_vpss_m2m_try_fmt,
	.vidioc_try_fmt_vid_out = histb_vpss_m2m_try_fmt,
	.vidioc_s_fmt_vid_cap = histb_vpss_m2m_s_fmt,
	.vidioc_s_fmt_vid_out = histb_vpss_m2m_s_fmt,
	.vidioc_g_selection = histb_vpss_m2m_g_selection,
	.vidioc_s_selection = histb_vpss_m2m_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int histb_vpss_m2m_queue_init(void *priv, struct vb2_queue *src_vq,
				     struct vb2_queue *dst_vq)
{
	struct histb_vpss_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &histb_vpss_m2m_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vpss->dev_mutex;
	src_vq->dev = ctx->vpss->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &histb_vpss_m2m_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vpss->dev_mutex;
	dst_vq->dev = ctx->vpss->dev;

	return vb2_queue_init(dst_vq);
}

static int histb_vpss_m2m_open(struct file *file)
{
	struct histb_vpss *vpss = video_drvdata(file);
	struct histb_vpss_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->vpss = vpss;

	ctx->src_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	if (!vpss->backend->mv310)
		ctx->src_fmt.field = V4L2_FIELD_NONE;
	ctx->src_fmt.width = 1280;
	ctx->src_fmt.height = 720;
	ctx->src_fmt.bytesperline = 1280;
	ctx->src_fmt.sizeimage = 1280 * 720 * 3 / 2;
	ctx->dst_fmt = ctx->src_fmt;
	if (!vpss->backend->mv310) {
		bool gk6323 = vpss->backend->gk6323;

		v4l2_ctrl_handler_init(&ctx->ctrls, gk6323 ? 6 : 4);
		ctx->tnr = v4l2_ctrl_new_custom(&ctx->ctrls, &histb_vpss_tnr_ctrl, NULL);
		if (gk6323) {
			ctx->snr = v4l2_ctrl_new_custom(&ctx->ctrls,
							&histb_vpss_snr_ctrl, NULL);
			ctx->mcdi_ctrl = v4l2_ctrl_new_custom(&ctx->ctrls,
							      &histb_vpss_mcdi_ctrl,
							      NULL);
		}
		ctx->hflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_HFLIP, 0, 1, 1, 0);
		ctx->vflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_VFLIP, 0, 1, 1, 0);
		ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrls, NULL,
						V4L2_CID_ROTATE, 0, 270, 90, 0);
		ret = ctx->ctrls.error;
		if (ret)
			goto free_fh;
		ctx->fh.ctrl_handler = &ctx->ctrls;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vpss->m2m_dev, ctx,
					    histb_vpss_m2m_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_fh;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_fh:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int histb_vpss_m2m_release(struct file *file)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file->private_data);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	histb_vpss_mcdi_free(ctx->mcdi);
	if (ctx->dei_prev_cpu)
		dma_free_coherent(ctx->vpss->dev, ctx->dei_prev_size,
				  ctx->dei_prev_cpu, ctx->dei_prev_dma);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations histb_vpss_m2m_fops = {
	.owner = THIS_MODULE,
	.open = histb_vpss_m2m_open,
	.release = histb_vpss_m2m_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};


static int histb_vpss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_vpss *vpss;
	int ret;

	vpss = devm_kzalloc(dev, sizeof(*vpss), GFP_KERNEL);
	if (!vpss)
		return -ENOMEM;
	vpss->dev = dev;
	vpss->mv310 = of_device_is_compatible(dev->of_node,
					    "hisilicon,hi3798mv310-vpss");
	if (of_device_is_compatible(dev->of_node, "goke,gk6323v100c-vpss"))
		vpss->backend = &histb_vpss_gk6323_backend;
	else
		vpss->backend = vpss->mv310 ? &histb_vpss_mv310_backend :
					&histb_vpss_cv200_backend;
	vpss->regs = devm_platform_ioremap_resource(pdev, 0);
	{
		struct resource *res = platform_get_resource(pdev,
							     IORESOURCE_MEM, 0);

		vpss->regs_phys = res ? res->start : 0;
		if (vpss->backend->mv310 && (!res || resource_size(res) < SZ_64K))
			return dev_err_probe(dev, -EINVAL,
					     "MV310 requires a 64 KiB aperture\n");
		if (vpss->backend->gk6323 &&
		    (!res || resource_size(res) < 0xf540))
			return dev_err_probe(dev, -EINVAL,
					     "GK6323 requires the factory VPSS aperture\n");
	}
	if (IS_ERR(vpss->regs))
		return PTR_ERR(vpss->regs);
	vpss->clock = devm_clk_get(dev, "core");
	if (IS_ERR(vpss->clock))
		return dev_err_probe(dev, PTR_ERR(vpss->clock),
				     "failed to get core clock\n");
	vpss->reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(vpss->reset))
		return dev_err_probe(dev, PTR_ERR(vpss->reset),
				     "failed to get reset\n");
	vpss->irq = platform_get_irq(pdev, 0);
	if (vpss->irq < 0)
		return vpss->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(vpss->backend->dma_bits));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");
	if (vpss->backend->mv310) {
		if (!dmam_alloc_coherent(dev, HISTB_VPSS_STT_W_SIZE,
					 &vpss->stt_dma, GFP_KERNEL))
			return -ENOMEM;
	} else {
		ret = histb_media_smmu_prepare_identity(&vpss->smmu, dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to prepare media SMMU\n");
		ret = devm_add_action_or_reset(dev,
					histb_media_smmu_release_identity,
					&vpss->smmu);
		if (ret)
			return ret;
		if (vpss->backend->gk6323) {
			void *stt = dmam_alloc_coherent(dev,
							GK6323_VPSS_STT_W_SIZE,
							&vpss->stt_dma,
							GFP_KERNEL);

			if (!stt)
				return -ENOMEM;
			if (!histb_vpss_dma_valid(vpss, vpss->stt_dma,
						  GK6323_VPSS_STT_W_SIZE))
				return dev_err_probe(dev, -ERANGE,
						     "invalid WSTT DMA range\n");
			vpss->stt_cpu = stt;
		}
	}

	{
		size_t node_bytes = vpss->backend->gk6323 ?
			GK6323_VPSS_NODE_COUNT * HISTB_VPSS_NODE_SIZE :
			HISTB_VPSS_NODE_SIZE;

		vpss->node_alloc_size = vpss->backend->gk6323 ?
			GK6323_VPSS_TOTAL_NODE_SIZE : HISTB_VPSS_TOTAL_NODE_SIZE;
		vpss->node = dma_alloc_coherent(dev, vpss->node_alloc_size,
						&vpss->node_dma, GFP_KERNEL);
		if (!vpss->node)
			return -ENOMEM;
		if (!histb_vpss_dma_valid(vpss, vpss->node_dma,
					  vpss->node_alloc_size)) {
			ret = -ERANGE;
			goto free_node;
		}
		vpss->zme_coef = (void *)vpss->node + node_bytes;
		vpss->zme_coef_dma = vpss->node_dma + node_bytes;
	}
	vpss->backend->load_coefficients(vpss);
	mutex_init(&vpss->lock);
	init_completion(&vpss->completion);
	platform_set_drvdata(pdev, vpss);
	mutex_init(&vpss->dev_mutex);
	ret = v4l2_device_register(dev, &vpss->v4l2_dev);
	if (ret)
		goto free_node;
	vpss->m2m_dev = v4l2_m2m_init(&histb_vpss_m2m_ops);
	if (IS_ERR(vpss->m2m_dev)) {
		ret = PTR_ERR(vpss->m2m_dev);
		vpss->m2m_dev = NULL;
		goto unregister_v4l2;
	}
	strscpy(vpss->vfd.name, "histb-vpss", sizeof(vpss->vfd.name));
	vpss->vfd.fops = &histb_vpss_m2m_fops;
	vpss->vfd.ioctl_ops = &histb_vpss_m2m_ioctl_ops;
	vpss->vfd.minor = -1;
	vpss->vfd.release = video_device_release_empty;
	vpss->vfd.lock = &vpss->dev_mutex;
	vpss->vfd.v4l2_dev = &vpss->v4l2_dev;
	vpss->vfd.vfl_dir = VFL_DIR_M2M;
	vpss->vfd.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&vpss->vfd, vpss);
	ret = devm_request_irq(dev, vpss->irq, histb_vpss_irq,
			       IRQF_NO_AUTOEN, dev_name(dev), vpss);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto release_m2m;
	}
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = video_register_device(&vpss->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_disable(dev);
		ret = dev_err_probe(dev, ret, "failed to register video device\n");
		goto release_m2m;
	}
	dev_info(dev, "registered /dev/video%d for video post-processing\n",
		 vpss->vfd.num);
	dev_info(dev, "registered native tile post-processor\n");
	return 0;

release_m2m:
	v4l2_m2m_release(vpss->m2m_dev);
unregister_v4l2:
	v4l2_device_unregister(&vpss->v4l2_dev);
free_node:
	dma_free_coherent(dev, vpss->node_alloc_size,
			  vpss->node, vpss->node_dma);
	return ret;
}

static void histb_vpss_remove(struct platform_device *pdev)
{
	struct histb_vpss *vpss = platform_get_drvdata(pdev);

	pm_runtime_disable(vpss->dev);
	if (vpss->vfd.v4l2_dev) {
		video_unregister_device(&vpss->vfd);
		v4l2_m2m_release(vpss->m2m_dev);
		v4l2_device_unregister(&vpss->v4l2_dev);
	}
	if (!pm_runtime_status_suspended(vpss->dev))
		histb_vpss_runtime_suspend(vpss->dev);
	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	if (vpss->snr_mad_cpu)
		dma_free_coherent(vpss->dev, vpss->snr_mad_size,
				  vpss->snr_mad_cpu, vpss->snr_mad_dma);
	if (vpss->dei_st_cpu)
		dma_free_coherent(vpss->dev, vpss->dei_st_size,
				  vpss->dei_st_cpu, vpss->dei_st_dma);
	dma_free_coherent(vpss->dev, vpss->node_alloc_size,
			  vpss->node, vpss->node_dma);
}

static const struct of_device_id histb_vpss_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-vpss" },
	{ .compatible = "hisilicon,hi3798mv310-vpss" },
	{ .compatible = "goke,gk6323v100c-vpss" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_vpss_of_match);

static struct platform_driver histb_vpss_driver = {
	.probe = histb_vpss_probe,
	.remove = histb_vpss_remove,
	.driver = {
		.name = "histb-vpss",
		.of_match_table = histb_vpss_of_match,
		.pm = &histb_vpss_pm_ops,
	},
};
module_platform_driver(histb_vpss_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798CV200 video post-processing engine");
MODULE_LICENSE("GPL");
