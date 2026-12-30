/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_VDP_PQ_WBC_H__
#define __HISTB_VDP_PQ_WBC_H__

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/io.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_color_mgmt.h>
#else
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int16_t s16;
typedef int32_t s32;
typedef uint64_t u64;
typedef uint32_t dma_addr_t;
#endif

/* VDP PQ register offsets (0xf8ccxxxx, Ref802 & Stock GK6323V100C identical). */
#define GK6323_VDP_SHARP_COEFAD		0x0e24
#define GK6323_VDP_WBC_HZME_COEFAD	0x0e5c
#define GK6323_VDP_WBC_VZME_COEFAD	0x0e64
#define GK6323_VDP_PARA_UP_VHD		0x0f00
#define  GK6323_VDP_PARA_UP_SHARP	(1U << 4)
#define  GK6323_VDP_PARA_UP_WBC_H	(1U << 11)
#define  GK6323_VDP_PARA_UP_WBC_V	(1U << 12)

#define GK6323_VDP_ARTDS_ZME1_HC	0x22fc
#define GK6323_VDP_ARTDS_ZME1_VC	0x2304
#define GK6323_VDP_ARTDS_ZME2_HC	0x24fc
#define GK6323_VDP_ARTDS_ZME2_VC	0x2504

#define GK6323_VDP_SHARP_CTRL		0x7000
#define GK6323_VDP_SHARP_PARAM_BASE	0x7004
#define GK6323_VDP_SHARP_PARAM_WORDS	19
#define GK6323_VDP_SHARP_DMA_SIZE	4096

#define GK6323_VDP_ACC_CFG		0x7200
#define GK6323_VDP_ACC_CTRL		0x7204
#define GK6323_VDP_ACC_DEMO		0x7208
#define GK6323_VDP_ACC_LOW_TAB0		0x720c
#define GK6323_VDP_ACC_MID_TAB0		0x7218
#define GK6323_VDP_ACC_HIGH_TAB0	0x7224
#define GK6323_VDP_ACC_CNT3_LOW		0x7230
#define GK6323_VDP_ACC_CNT3_MED		0x7234
#define GK6323_VDP_ACC_CNT3_HIGH	0x7238
#define GK6323_VDP_ACC_PIX_TOTAL	0x723c
#define GK6323_VDP_ACC_HIST0		0x7240
#define GK6323_VDP_ACC_HIST_BINS	64

#define GK6323_VDP_LCACM_REG0_U		0xb800
#define GK6323_VDP_LCACM_REG0_V		0xb804
#define GK6323_VDP_LCACM_REG1_U		0xb808
#define GK6323_VDP_LCACM_REG1_V		0xb80c
#define GK6323_VDP_LCACM_REG2_U		0xb810
#define GK6323_VDP_LCACM_REG2_V		0xb814
#define GK6323_VDP_LCACM_REG3_U		0xb818
#define GK6323_VDP_LCACM_REG3_V		0xb81c

/* WBC_DHD0 register offsets (0xf8ccxxxx, Ref802 & live GK6323 silicon verified). */
#define GK6323_VDP_WBC_DHD0_INT		(1U << 9)
#define GK6323_VDP_WBC_CTRL		0x6000
#define  GK6323_VDP_WBC_CTRL_EN		(1U << 31)
#define  GK6323_VDP_WBC_CTRL_UPD_AUTO	(1U << 29)
#define  GK6323_VDP_WBC_CTRL_AUTO_STOP	(1U << 26)
#define  GK6323_VDP_WBC_CTRL_DEF	0x48000004U
#define GK6323_VDP_WBC_UPD		0x6004
#define GK6323_VDP_WBC_HZME_CTRL	0x6080
#define GK6323_VDP_WBC_HZME_HSP		0x6084
#define GK6323_VDP_WBC_HZME_HLOFF	0x6088
#define GK6323_VDP_WBC_HZME_HCOFF	0x608c
#define GK6323_VDP_WBC_CSC_IDC		0x6100
#define  GK6323_VDP_WBC_CSC_EN		(1U << 27)
#define GK6323_VDP_WBC_CSC_ODC		0x6104
#define GK6323_VDP_WBC_CSC_P0		0x6108
#define GK6323_VDP_WBC_CSC_P1		0x610c
#define GK6323_VDP_WBC_CSC_P2		0x6110
#define GK6323_VDP_WBC_CSC_P3		0x6114
#define GK6323_VDP_WBC_CSC_P4		0x6118
#define GK6323_VDP_WBC_CDS_CTRL		0x6210
#define  GK6323_VDP_WBC_CDS_EN		(1U << 31)
#define GK6323_VDP_WBC_DITHER_CTRL	0x6280
#define  GK6323_VDP_WBC_DITHER_EN	(1U << 31)
#define  GK6323_VDP_WBC_DITHER_MODE	(1U << 30)
#define  GK6323_VDP_WBC_DITHER_ROUND	(1U << 29)
#define GK6323_VDP_WBC_DITHER_COEF0	0x6284
#define GK6323_VDP_WBC_DITHER_COEF1	0x6288
#define GK6323_VDP_WBC_VZME_CTRL	0x6300
#define GK6323_VDP_WBC_VZME_VSP		0x6304
#define GK6323_VDP_WBC_VZME_VSR		0x6308
#define GK6323_VDP_WBC_VZME_VOFF	0x630c
#define GK6323_VDP_WBC_VZME_VBOFF	0x6310
#define GK6323_VDP_WBC_CROP_POS		0x6524
#define GK6323_VDP_WBC_CROP_SIZE	0x6528

#define GK6323_VDP_WBC_CAP_CTRL		0x9200
#define  GK6323_VDP_WBC_CAP_10BIT	(1U << 4)
#define  GK6323_VDP_WBC_CAP_UV_VU	(1U << 8)
#define  GK6323_VDP_WBC_CAP_CK_GT	(1U << 14)
#define GK6323_VDP_WBC_CAP_MAC		0x9204
#define GK6323_VDP_WBC_CAP_BYPASS	0x9214
#define  GK6323_VDP_WBC_CAP_BYPASS_ALL	0x7U
#define GK6323_VDP_WBC_CAP_YADDR_H	0x9250
#define GK6323_VDP_WBC_CAP_YADDR_L	0x9254
#define GK6323_VDP_WBC_CAP_CADDR_H	0x9258
#define GK6323_VDP_WBC_CAP_CADDR_L	0x925c
#define GK6323_VDP_WBC_CAP_YSTRIDE	0x9260
#define GK6323_VDP_WBC_CAP_CSTRIDE	0x9264
#define GK6323_VDP_WBC_CAP_SIZE		0x92b8

#define GK6323_VDP_WBC_COEF_SIZE	4096U
#define GK6323_VDP_WBC_VCOEF_OFF	1024U
#define GK6323_VDP_WBC_MAX_WIDTH	1920U
#define GK6323_VDP_WBC_VZME_MAX_WIDTH	1280U
#define GK6323_VDP_WBC_MAX_HEIGHT	1080U
#define GK6323_VDP_WBC_MIN_WIDTH	64U
#define GK6323_VDP_WBC_MIN_HEIGHT	64U
#define GK6323_VDP_WBC_BURST		32U
#define GK6323_VDP_WBC_DMA_LIMIT	0x80000000ULL

struct histb_vdp_pq_cfg {
	u8 brightness;   /* 0..100, neutral 50 */
	u8 contrast;     /* 0..100, neutral 50 */
	u8 saturation;   /* 0..100, neutral 50 */
	u8 hue;          /* 0..100, neutral 50 */
	u8 sharpness;    /* 0..100, 0 = bypass */
	u8 acc_level;    /* 0..100, 0 = bypass */
	u8 lcacm_enable; /* 0 = bypass, 1 = 4-region chroma protect */
};

struct histb_vdp_csc_words {
	s16 coef[9];
	s16 idc[3];
	s16 odc[3];
};

struct histb_vdp_acc_hist {
	u32 cnt3[3];
	u32 bins[GK6323_VDP_ACC_HIST_BINS];
};

enum histb_vdp_wbc_fmt {
	HISTB_VDP_WBC_NV12 = 0,
	HISTB_VDP_WBC_NV21 = 1,
	HISTB_VDP_WBC_NV16 = 2,
	HISTB_VDP_WBC_NV61 = 3,
};

struct histb_vdp_wbc_cfg {
	u32 src_w;
	u32 src_h;
	u32 dst_w;
	u32 dst_h;
	u32 y_dma;
	u32 c_dma;
	u32 y_stride;
	u32 c_stride;
	enum histb_vdp_wbc_fmt fmt;
	bool bt601;
	bool dither;
};

struct histb_vdp_mmio_ops {
	void (*write)(void *ctx, u32 off, u32 val);
	u32 (*read)(void *ctx, u32 off);
};

static inline void histb_vdp_pq_cfg_default(struct histb_vdp_pq_cfg *cfg)
{
	cfg->brightness = 50;
	cfg->contrast = 50;
	cfg->saturation = 50;
	cfg->hue = 50;
	cfg->sharpness = 0;
	cfg->acc_level = 0;
	cfg->lcacm_enable = 0;
}

void histb_vdp_pq_calc_csc(const s16 base_coef[9], bool full_range,
			   const struct histb_vdp_pq_cfg *pq,
			   struct histb_vdp_csc_words *out);

bool histb_vdp_pq_gfx_csc(const struct histb_vdp_pq_cfg *pq, bool cvbs,
			  struct histb_vdp_csc_words *out);

void histb_vdp_pq_program_sharp(const struct histb_vdp_mmio_ops *ops, void *ctx,
				u32 *sharp_dma_cpu, u32 sharp_dma,
				u8 strength, bool hd);

void histb_vdp_pq_program_acc(const struct histb_vdp_mmio_ops *ops, void *ctx,
			      u8 level, u32 width, u32 height);

void histb_vdp_pq_read_acc_hist(const struct histb_vdp_mmio_ops *ops, void *ctx,
				struct histb_vdp_acc_hist *hist);

void histb_vdp_pq_program_lcacm(const struct histb_vdp_mmio_ops *ops, void *ctx,
				bool enable);

void histb_vdp_pq_program_all(const struct histb_vdp_mmio_ops *ops, void *ctx,
			      u32 *sharp_dma_cpu, u32 sharp_dma,
			      const struct histb_vdp_pq_cfg *pq,
			      u32 width, u32 height);

bool histb_vdp_wbc_validate(const struct histb_vdp_wbc_cfg *cfg);

void histb_vdp_wbc_build_coefs(void *coef_cpu);

void histb_vdp_wbc_load_coefs(const struct histb_vdp_mmio_ops *ops, void *ctx, u32 dma);

void histb_vdp_wbc_program(const struct histb_vdp_mmio_ops *ops, void *ctx,
			   const struct histb_vdp_wbc_cfg *cfg);

void histb_vdp_wbc_disable(const struct histb_vdp_mmio_ops *ops, void *ctx);

#endif /* __HISTB_VDP_PQ_WBC_H__ */
