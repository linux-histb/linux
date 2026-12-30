// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDP Picture Quality (SHARP / ACC / LCACM / Picture CSC)
 * and Display Writeback (WBC_DHD0: ZME / CSC / Dither / CAP MAC).
 *
 * Register offsets, bitfields, default tables, and DMA channels follow the
 * verified GK6323V100C PQ Hardware Atlas and Ref802 vdp_wbc_* HAL.
 */

#ifdef __KERNEL__
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/math64.h>
#else
#include <string.h>
#include <linux/const.h>
#define ALIGN(x, a) __ALIGN_KERNEL(x, a)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

#include "histb-vdp-pq-wbc.h"

#ifdef __KERNEL__
static inline s32 clamp_s32(s32 v, s32 lo, s32 hi)
{
	return clamp_t(s32, v, lo, hi);
}
#else
static inline s32 clamp_s32(s32 v, s32 lo, s32 hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}
static inline u64 div_u64(u64 n, u32 d) { return n / d; }
#endif

/* Q10 cos/sin table for hue offset -30..+30 deg (step 1 deg, 61 entries). */
static const s16 gk6323_cos_q10[61] = {
	 887,  896,  904,  912,  920,  928,  935,  942,  949,  955,
	 962,  967,  973,  978,  983,  987,  991,  995,  998, 1001,
	1004, 1007, 1009, 1011, 1013, 1015, 1017, 1018, 1020, 1021,
	1024,
	1021, 1020, 1018, 1017, 1015, 1013, 1011, 1009, 1007, 1004,
	1001,  998,  995,  991,  987,  983,  978,  973,  967,  962,
	 955,  949,  942,  935,  928,  920,  912,  904,  896,  887,
};

static const s16 gk6323_sin_q10[61] = {
	-512, -496, -481, -465, -449, -433, -417, -400, -384, -367,
	-350, -333, -316, -299, -282, -265, -248, -230, -213, -195,
	-178, -160, -142, -125, -107,  -89,  -71,  -54,  -36,  -18,
	   0,
	  18,   36,   54,   71,   89,  107,  125,  142,  160,  178,
	 195,  213,  230,  248,  265,  282,  299,  316,  333,  350,
	 367,  384,  400,  417,  433,  449,  465,  481,  496,  512,
};

/*
 * Fold brightness/contrast/saturation/hue (0..100, neutral 50) into the
 * Y2R matrix, keeping its coefficient precision and 10-bit DC units.
 * Neutral (50, 50, 50, 50) returns the exact unmodified base matrix and DCs.
 */
void histb_vdp_pq_calc_csc(const s16 base_coef[9], bool full_range,
			   const struct histb_vdp_pq_cfg *pq,
			   struct histb_vdp_csc_words *out)
{
	s32 bri = pq ? (s32)pq->brightness - 50 : 0;
	s32 con = pq ? (s32)pq->contrast : 50;
	s32 sat = pq ? (s32)pq->saturation : 50;
	s32 hue = pq ? (s32)pq->hue : 50;
	s32 con_q10, sat_q10, cos_v, sin_v, hue_idx;
	s32 bri_dc;
	int row;

	out->idc[0] = full_range ? 0 : -64;
	out->idc[1] = -512;
	out->idc[2] = -512;

	if (!pq || (bri == 0 && con == 50 && sat == 50 && hue == 50)) {
		memcpy(out->coef, base_coef, sizeof(out->coef));
		out->odc[0] = 0;
		out->odc[1] = 0;
		out->odc[2] = 0;
		return;
	}

	/* Contrast 0..100 -> 0..2.0x (50 = 1.0x = 1024 in Q10). */
	con_q10 = clamp_s32(con, 0, 100) * 1024 / 50;
	/* Saturation 0..100 -> 0..2.0x (50 = 1.0x = 1024 in Q10). */
	sat_q10 = clamp_s32(sat, 0, 100) * 1024 / 50;
	/* Hue 0..100 -> -30..+30 deg (50 = 0 deg -> index 30). */
	hue_idx = clamp_s32((hue - 50) * 30 / 50 + 30, 0, 60);
	cos_v = gk6323_cos_q10[hue_idx];
	sin_v = gk6323_sin_q10[hue_idx];

	for (row = 0; row < 3; row++) {
		s32 c0 = base_coef[row * 3 + 0];
		s32 c1 = base_coef[row * 3 + 1];
		s32 c2 = base_coef[row * 3 + 2];
		/* Rotate (Cb, Cr) by hue, scale chroma by contrast*saturation. */
		s32 r1 = (c1 * cos_v + c2 * sin_v) >> 10;
		s32 r2 = (-c1 * sin_v + c2 * cos_v) >> 10;
		s32 m0 = (c0 * con_q10) >> 10;
		s32 m1 = (((r1 * con_q10) >> 10) * sat_q10) >> 10;
		s32 m2 = (((r2 * con_q10) >> 10) * sat_q10) >> 10;

		out->coef[row * 3 + 0] = (s16)clamp_s32(m0, -16384, 16383);
		out->coef[row * 3 + 1] = (s16)clamp_s32(m1, -16384, 16383);
		out->coef[row * 3 + 2] = (s16)clamp_s32(m2, -16384, 16383);
	}

	/* Brightness -50..+50 -> -256..+256 in 10-bit signed 11-bit output DC. */
	bri_dc = clamp_s32(bri * 256 / 50, -512, 511);
	out->odc[0] = (s16)bri_dc;
	out->odc[1] = (s16)bri_dc;
	out->odc[2] = (s16)bri_dc;
}

/*
 * The two graphics planes share one RGB input to GDM. Compose the video
 * controls in YCbCr space, then return RGB to the mixer or limited BT.601
 * to SDATE. Q11 leaves room for the full contrast and saturation range.
 */
bool histb_vdp_pq_gfx_csc(const struct histb_vdp_pq_cfg *pq, bool cvbs,
			  struct histb_vdp_csc_words *out)
{
	static const s16 y2r_709[9] = {
		2048, 0, 3225, 2048, -384, -959, 2048, 3800, 0,
	};
	static const s16 identity[9] = {
		2048, 0, 0, 0, 2048, 0, 0, 0, 2048,
	};
	static const s16 rgb_to_709_q12[9] = {
		871, 2929, 296, -469, -1579, 2048, 2048, -1860, -188,
	};
	static const s16 rgb_to_601_q13[9] = {
		2112, 4128, 800, -1216, -2384, 3600, 3600, -3016, -584,
	};
	const s16 *matrix = cvbs ? rgb_to_601_q13 : rgb_to_709_q12;
	struct histb_vdp_csc_words adj;
	unsigned int i;

	if (!cvbs && pq->brightness == 50 && pq->contrast == 50 &&
	    pq->saturation == 50 && pq->hue == 50)
		return false;

	histb_vdp_pq_calc_csc(cvbs ? identity : y2r_709, true, pq, &adj);
	for (i = 0; i < 9; i++) {
		const s16 *row = &adj.coef[i / 3 * 3];
		const s16 *col = matrix + i % 3;
		s32 v = row[0] * col[0] + row[1] * col[3] + row[2] * col[6];

		out->coef[i] = clamp_s32((v + 1024) >> 11, -16384, 16383);
	}

	memset(out->idc, 0, sizeof(out->idc));
	if (cvbs) {
		out->odc[0] = 64 + adj.odc[0] * 219 / 255;
		out->odc[1] = 512;
		out->odc[2] = 512;
	} else {
		memcpy(out->odc, adj.odc, sizeof(out->odc));
	}
	return true;
}

/* Factory VDP SHARP 19-word parameter tables (0x7004..0x704c, PQ Atlas 4.5). */
static const u32 gk6323_sharp_sd[GK6323_VDP_SHARP_PARAM_WORDS] = {
	0x208c0100U, 0x14600000U, 0x02010080U, 0x02010080U,
	0x0f0f0f0fU, 0x60600f0fU, 0x60020303U, 0x0383bdefU,
	0x00800fb6U, 0x80404040U, 0x80707070U, 0x070381c0U,
	0x06030180U, 0x06432190U, 0x80800a0aU, 0x10046444U,
	0x0040a008U, 0x00190010U, 0x3fff2004U,
};

static const u32 gk6323_sharp_hd[GK6323_VDP_SHARP_PARAM_WORDS] = {
	0x20820060U, 0x03600f0fU, 0x02010080U, 0x02010080U,
	0x0f0f0f0fU, 0x60600f0fU, 0x60020203U, 0x0383bdefU,
	0x00800fb6U, 0x80404040U, 0x80707070U, 0x070381c0U,
	0x06030180U, 0x06432190U, 0x80800a0aU, 0x10046444U,
	0x0040a008U, 0x00190010U, 0x3fff2004U,
};

void histb_vdp_pq_program_sharp(const struct histb_vdp_mmio_ops *ops, void *ctx,
				u32 *sharp_dma_cpu, u32 sharp_dma,
				u8 strength, bool hd)
{
	const u32 *src = hd ? gk6323_sharp_hd : gk6323_sharp_sd;
	u32 ctrl = hd ? 0x49f80000U : 0x48f80000U;
	u32 w0, peak, edge, dir;
	unsigned int i;

	if (!strength) {
		ops->write(ctx, GK6323_VDP_SHARP_CTRL, ctrl);
		return;
	}

	if (strength > 100)
		strength = 100;

	/* Scale peak_gain[9:0], edge_gain[19:10], dir_gain[27:20] around 50=1.0x. */
	w0 = src[0];
	peak = ((w0 & 0x3ffU) * strength + 25U) / 50U;
	edge = (((w0 >> 10) & 0x3ffU) * strength + 25U) / 50U;
	dir = (((w0 >> 20) & 0xffU) * strength + 25U) / 50U;
	if (peak > 0x3ffU)
		peak = 0x3ffU;
	if (edge > 0x3ffU)
		edge = 0x3ffU;
	if (dir > 0xffU)
		dir = 0xffU;
	w0 = (w0 & 0xf0000000U) | (dir << 20) | (edge << 10) | peak;

	if (sharp_dma_cpu && sharp_dma) {
		memset(sharp_dma_cpu, 0, GK6323_VDP_SHARP_DMA_SIZE);
		sharp_dma_cpu[0] = w0;
		for (i = 1; i < GK6323_VDP_SHARP_PARAM_WORDS; i++)
			sharp_dma_cpu[i] = src[i];
#ifdef __KERNEL__
		dma_wmb();
#endif
		ops->write(ctx, GK6323_VDP_SHARP_COEFAD, sharp_dma);
		ops->write(ctx, GK6323_VDP_PARA_UP_VHD, GK6323_VDP_PARA_UP_SHARP);
	}

	/* Also mirror to shadow MMIO 0x7004..0x704c matching pq_hal_update_vdp_pq. */
	ops->write(ctx, GK6323_VDP_SHARP_PARAM_BASE, w0);
	for (i = 1; i < GK6323_VDP_SHARP_PARAM_WORDS; i++)
		ops->write(ctx, GK6323_VDP_SHARP_PARAM_BASE + i * 4U, src[i]);

	ops->write(ctx, GK6323_VDP_SHARP_CTRL, ctrl | (1U << 1));
}

/* Factory ACC 3x9 10-bit contrast tables (PQ Atlas 4.6). */
static const u32 gk6323_acc_default[9] = {
	0x12d25400U, 0x28d925bbU, 0x3ffe7731U, /* LOW  */
	0x0c516c00U, 0x2b17fd55U, 0x3ffea747U, /* MID  */
	0x0d919400U, 0x24d72549U, 0x3ffe7705U, /* HIGH */
};

static u32 acc_blend_word(u32 def_word, unsigned int base_knot, u8 level)
{
	u32 out = 0;
	unsigned int k;

	for (k = 0; k < 3; k++) {
		u32 idx = base_knot + k;
		u32 ident = idx == 8 ? 1023U : idx * 128U;
		u32 target = (def_word >> (k * 10U)) & 0x3ffU;
		s32 val = (s32)ident + (((s32)target - (s32)ident) * (s32)level) / 50;

		out |= (u32)clamp_s32(val, 0, 1023) << (k * 10U);
	}
	return out;
}

void histb_vdp_pq_program_acc(const struct histb_vdp_mmio_ops *ops, void *ctx,
			      u8 level, u32 width, u32 height)
{
	unsigned int i;

	if (!level) {
		ops->write(ctx, GK6323_VDP_ACC_CFG, 0x1189b190U);
		ops->write(ctx, GK6323_VDP_ACC_CTRL, 0x000002e4U);
		ops->write(ctx, GK6323_VDP_ACC_DEMO, 0);
		return;
	}
	if (level > 100)
		level = 100;

	ops->write(ctx, GK6323_VDP_ACC_CTRL, 0x000002e4U);
	ops->write(ctx, GK6323_VDP_ACC_DEMO, 0);
	for (i = 0; i < 9; i++) {
		u32 w = acc_blend_word(gk6323_acc_default[i], (i % 3U) * 3U, level);

		ops->write(ctx, GK6323_VDP_ACC_LOW_TAB0 + i * 4U, w);
	}
	ops->write(ctx, GK6323_VDP_ACC_PIX_TOTAL, (width * height) & 0x00ffffffU);
	ops->write(ctx, GK6323_VDP_ACC_CFG, 0x9189b190U);
}

void histb_vdp_pq_read_acc_hist(const struct histb_vdp_mmio_ops *ops, void *ctx,
				struct histb_vdp_acc_hist *hist)
{
	unsigned int i;

	hist->cnt3[0] = ops->read(ctx, GK6323_VDP_ACC_CNT3_LOW) & 0x00ffffffU;
	hist->cnt3[1] = ops->read(ctx, GK6323_VDP_ACC_CNT3_MED) & 0x00ffffffU;
	hist->cnt3[2] = ops->read(ctx, GK6323_VDP_ACC_CNT3_HIGH) & 0x00ffffffU;
	for (i = 0; i < GK6323_VDP_ACC_HIST_BINS; i++)
		hist->bins[i] = ops->read(ctx, GK6323_VDP_ACC_HIST0 + i * 4U) & 0x00ffffffU;
}

void histb_vdp_pq_program_lcacm(const struct histb_vdp_mmio_ops *ops, void *ctx,
				bool enable)
{
	/*
	 * Factory HDR10-to-SDR 4-region U/V calibration vector
	 * (stock g_hdr_acm_reg_cfg_default[0] @ 0x1648c64, packed by
	 * pq_hal_set_lcacmpara @ 0x456d78 into 0xf8ccb800..0xf8ccb81c;
	 * retail SDR pq-registers.tsv defaults to zero offsets and
	 * pq_hal_set_norm_lcacm_cfg supplies Blue/Green/BG presets; gated off
	 * on HDR10/HLG output in histb_vdp_gk6323_pq_sync()).
	 */
	static const u32 gk6323_lcacm_sdr[8] = {
		0xf88f7bdeU, 0x004c7398U, 0x079ad79cU, 0x00000000U,
		0x08608463U, 0x000f7ffeU, 0x0b5a5294U, 0x00000000U,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gk6323_lcacm_sdr); i++)
		ops->write(ctx, GK6323_VDP_LCACM_REG0_U + i * 4U,
			   enable ? gk6323_lcacm_sdr[i] : 0U);
}

void histb_vdp_pq_program_all(const struct histb_vdp_mmio_ops *ops, void *ctx,
			      u32 *sharp_dma_cpu, u32 sharp_dma,
			      const struct histb_vdp_pq_cfg *pq,
			      u32 width, u32 height)
{
	bool hd = width >= 1280 || height >= 720;
	/* Factory pq_mng_set_sharp_reso_info (0x46080c): 2K line-buffer limit. */
	bool sharp_ok = width <= 1920U && height <= 1080U;

	histb_vdp_pq_program_sharp(ops, ctx, sharp_dma_cpu, sharp_dma,
				   (pq && sharp_ok) ? pq->sharpness : 0, hd);
	histb_vdp_pq_program_acc(ops, ctx, pq ? pq->acc_level : 0, width, height);
	histb_vdp_pq_program_lcacm(ops, ctx, pq && pq->lcacm_enable);
}

bool histb_vdp_wbc_validate(const struct histb_vdp_wbc_cfg *cfg)
{
	bool is_420;
	u64 y_end, c_end;
	u32 row_bytes;

	if (!cfg)
		return false;
	if (cfg->src_w < GK6323_VDP_WBC_MIN_WIDTH || cfg->src_w > 3840U ||
	    cfg->src_h < GK6323_VDP_WBC_MIN_HEIGHT || cfg->src_h > 2160U ||
	    cfg->dst_w < GK6323_VDP_WBC_MIN_WIDTH || cfg->dst_w > GK6323_VDP_WBC_MAX_WIDTH ||
	    cfg->dst_h < GK6323_VDP_WBC_MIN_HEIGHT || cfg->dst_h > GK6323_VDP_WBC_MAX_HEIGHT)
		return false;
	if ((cfg->dst_w & 1U) || (cfg->dst_h & 1U))
		return false;
	/* WBC_DHD0 is a downscaler/1:1 writer (<16x Q20/Q12 phase increment). */
	if (cfg->dst_w > cfg->src_w || cfg->dst_h > cfg->src_h)
		return false;
	if (cfg->src_w >= 16ULL * cfg->dst_w || cfg->src_h >= 16ULL * cfg->dst_h)
		return false;
	is_420 = cfg->fmt == HISTB_VDP_WBC_NV12 || cfg->fmt == HISTB_VDP_WBC_NV21;
	/*
	 * Live GK6323V100C silicon VZME linebuffer is physically 1280 pixels wide;
	 * 4:2:0 vertical chroma subsampling or vertical downscaling requires dst_w <= 1280,
	 * while 1:1 4:2:2 (NV16/NV61, VZME bypassed) supports full 1920x1080.
	 */
	if ((is_420 || cfg->dst_h != cfg->src_h) &&
	    cfg->dst_w > GK6323_VDP_WBC_VZME_MAX_WIDTH)
		return false;
	/* CAP writes the entire last burst, including on the last row. */
	row_bytes = ALIGN(cfg->dst_w, GK6323_VDP_WBC_BURST);
	if ((cfg->y_dma & 15U) || (cfg->c_dma & 15U) ||
	    (cfg->y_stride & 15U) || (cfg->c_stride & 15U) ||
	    cfg->y_stride < row_bytes || cfg->c_stride < row_bytes ||
	    cfg->y_stride > 0xffffU || cfg->c_stride > 0xffffU)
		return false;
	if (!cfg->y_dma || !cfg->c_dma)
		return false;
	y_end = (u64)cfg->y_dma + (u64)cfg->y_stride * cfg->dst_h;
	c_end = (u64)cfg->c_dma + (u64)cfg->c_stride * (is_420 ? (cfg->dst_h / 2U) : cfg->dst_h);
	if (y_end > GK6323_VDP_WBC_DMA_LIMIT || c_end > GK6323_VDP_WBC_DMA_LIMIT)
		return false;
	return true;
}

/*
 * Pack 17-phase bilinear Q6 (sum=64, max signed 7-bit tap 63) 8-tap H and
 * 4-tap-in-8 V FIR tables into WBC_DHD0 DMA slots (CHN11 at +0, CHN12 at +1024).
 * Each channel fetches 544 B (272 B luma + 272 B chroma), matching Ref802
 * vzme_load_wbcdhd_coef_h (forward) and _v (reversed t ^ 7) contiguous slots.
 */
void histb_vdp_wbc_build_coefs(void *coef_cpu)
{
	s16 *h = (s16 *)coef_cpu;
	s16 *v = (s16 *)((u8 *)coef_cpu + GK6323_VDP_WBC_VCOEF_OFF);
	unsigned int phase;

	memset(coef_cpu, 0, GK6323_VDP_WBC_COEF_SIZE);

	for (phase = 0; phase < 17; phase++) {
		s16 w1 = (s16)(phase * 2U);
		s16 w0 = (s16)(64 - w1);
		s16 hrow[8] = { 0, 0, w0 == 64 ? 63 : w0, w0 == 64 ? 1 : w1, 0, 0, 0, 0 };
		s16 vrow[8] = { 0, 0, 0, 0, 0, w0 == 64 ? 63 : w0, w0 == 64 ? 1 : w1, 0 };
		unsigned int t;

		for (t = 0; t < 8; t++) {
			h[phase * 8 + t] = hrow[t];
			v[phase * 8 + t] = vrow[t ^ 7U];
		}
	}
	/* Duplicate 272-byte luma table into immediately following 272-byte chroma slot. */
	memcpy(h + 17 * 8, h, 17 * 8 * sizeof(s16));
	memcpy(v + 17 * 8, v, 17 * 8 * sizeof(s16));
}

void histb_vdp_wbc_load_coefs(const struct histb_vdp_mmio_ops *ops, void *ctx, u32 dma)
{
#ifdef __KERNEL__
	dma_wmb();
#endif
	ops->write(ctx, GK6323_VDP_WBC_HZME_COEFAD, dma);
	ops->write(ctx, GK6323_VDP_WBC_VZME_COEFAD, dma + GK6323_VDP_WBC_VCOEF_OFF);
	ops->write(ctx, GK6323_VDP_PARA_UP_VHD,
		   GK6323_VDP_PARA_UP_WBC_H | GK6323_VDP_PARA_UP_WBC_V);
}

static u32 wbc_pack_pair(s16 a, s16 b)
{
	return ((u32)(a & 0x7fff)) | (((u32)(b & 0x7fff)) << 16);
}

void histb_vdp_wbc_program(const struct histb_vdp_mmio_ops *ops, void *ctx,
			   const struct histb_vdp_wbc_cfg *cfg)
{
	/*
	 * GK6323 CBM supplies full-range RGB. These Q10 BT.709 and BT.601
	 * matrices produce limited-range YCbCr (Y 16..235, Cb/Cr 16..240)
	 * with IDC = [0, 0, 0] and ODC = [16, 128, 128].
	 */
	static const s16 r2y_709[9] = {
		 187,  629,   63,
		-103, -347,  450,
		 450, -409,  -41,
	};
	static const s16 r2y_601[9] = {
		 263,  516,  100,
		-152, -298,  450,
		 450, -377,  -73,
	};
	const s16 *csc = cfg->bt601 ? r2y_601 : r2y_709;
	bool is_420 = cfg->fmt == HISTB_VDP_WBC_NV12 || cfg->fmt == HISTB_VDP_WBC_NV21;
	bool vu = cfg->fmt == HISTB_VDP_WBC_NV21 || cfg->fmt == HISTB_VDP_WBC_NV61;
	bool hscale = cfg->src_w != cfg->dst_w;
	bool vscale = cfg->src_h != cfg->dst_h;
	u32 hratio = (u32)div_u64((u64)(cfg->src_w / 2U) << 20, cfg->dst_w) * 2U;
	u32 vratio = (u32)div_u64((u64)cfg->src_h << 12, cfg->dst_h);
	u32 hsp, vsp;

	/*
	 * Ref802 chip_specific_set_wbc_3d_info (0xc05a77d8): CROP runs after HZME,
	 * so crop width is dst_w - 1 while crop height is src_h - 1.
	 */
	ops->write(ctx, GK6323_VDP_WBC_CROP_POS, 0);
	ops->write(ctx, GK6323_VDP_WBC_CROP_SIZE,
		   ((cfg->src_h - 1U) << 12) | (cfg->dst_w - 1U));

	/*
	 * HZME (0x6080..0x608c): out_fmt=2 (BIT(18)), ck_gt_en=1 (BIT(16)).
	 * When hscale is active, enable H luma+chroma FIR with hfir_order=0 (H-before-V)
	 * so the 1280-pixel VZME linebuffer receives dst_w pixels.
	 */
	ops->write(ctx, GK6323_VDP_WBC_HZME_CTRL,
		   (1U << 18) | (1U << 16) | (cfg->dst_w - 1U));
	/* The input is RGB. Bypassing just one path skews the color channels. */
	hsp = hratio & 0x00ffffffU;
	if (hscale)
		hsp |= (1U << 31) | (1U << 30) | (1U << 26) | (1U << 25);
	else
		hsp |= 1U << 24;
	ops->write(ctx, GK6323_VDP_WBC_HZME_HSP, hsp);
	ops->write(ctx, GK6323_VDP_WBC_HZME_HLOFF, 0);
	ops->write(ctx, GK6323_VDP_WBC_HZME_HCOFF, 0);

	/*
	 * VZME (0x6300..0x6310): ck_gt_en=BIT(14), out_fld=BIT(13), out_pro=BIT(12),
	 * zme_in_fmt=0 (422), zme_out_fmt=is_420 (420 vs 422).
	 */
	ops->write(ctx, GK6323_VDP_WBC_VZME_CTRL,
		   (1U << 14) | (1U << 13) | (1U << 12) | ((cfg->dst_h - 1U) & 0xfffU));
	vsp = ((is_420 ? 1U : 0U) << 21) |
	      (vscale ? ((1U << 31) | (1U << 24)) : 0U) |
	      ((vscale || is_420) ? ((1U << 30) | (1U << 23)) : 0U);
	ops->write(ctx, GK6323_VDP_WBC_VZME_VSP, vsp);
	ops->write(ctx, GK6323_VDP_WBC_VZME_VSR, vratio & 0xffffU);
	ops->write(ctx, GK6323_VDP_WBC_VZME_VOFF, 0);
	ops->write(ctx, GK6323_VDP_WBC_VZME_VBOFF, 0);

	/* WBC CSC RGB -> YCbCr (0x6100..0x6118): idc=[0,0,0], odc=[16,128,128]. */
	ops->write(ctx, GK6323_VDP_WBC_CSC_IDC, GK6323_VDP_WBC_CSC_EN);
	ops->write(ctx, GK6323_VDP_WBC_CSC_ODC,
		   (128U << 18) | (128U << 9) | 16U);
	ops->write(ctx, GK6323_VDP_WBC_CSC_P0, wbc_pack_pair(csc[0], csc[1]));
	ops->write(ctx, GK6323_VDP_WBC_CSC_P1, wbc_pack_pair(csc[2], csc[3]));
	ops->write(ctx, GK6323_VDP_WBC_CSC_P2, wbc_pack_pair(csc[4], csc[5]));
	ops->write(ctx, GK6323_VDP_WBC_CSC_P3, wbc_pack_pair(csc[6], csc[7]));
	ops->write(ctx, GK6323_VDP_WBC_CSC_P4, wbc_pack_pair(csc[8], 0));

	/* WBC CDS (0x6210): 4:4:4 -> 4:2:2 chroma downsampler enabled (copy mode). */
	ops->write(ctx, GK6323_VDP_WBC_CDS_CTRL, GK6323_VDP_WBC_CDS_EN);

	/* WBC Dither (0x6280..0x6288): 10->8 bit rounding dither. */
	ops->write(ctx, GK6323_VDP_WBC_DITHER_CTRL,
		   cfg->dither ? (GK6323_VDP_WBC_DITHER_EN | GK6323_VDP_WBC_DITHER_ROUND) : 0U);
	ops->write(ctx, GK6323_VDP_WBC_DITHER_COEF0, 0);
	ops->write(ctx, GK6323_VDP_WBC_DITHER_COEF1, 0);

	/* CAP MAC (0x9200..0x92b8): 8-bit, ck_gt_en=0 (Ref802), BIT(8)=1 UV / 0 VU. */
	ops->write(ctx, GK6323_VDP_WBC_CAP_CTRL,
		   !vu ? GK6323_VDP_WBC_CAP_UV_VU : 0U);
	/* Ref802 vdp_wbc_init_cap_cfg: req_interval=1 (bits[9:0]), wbc_len=0. */
	ops->write(ctx, GK6323_VDP_WBC_CAP_MAC, 1U);
	ops->write(ctx, GK6323_VDP_WBC_CAP_BYPASS, GK6323_VDP_WBC_CAP_BYPASS_ALL);
	ops->write(ctx, GK6323_VDP_WBC_CAP_YADDR_H, 0);
	ops->write(ctx, GK6323_VDP_WBC_CAP_YADDR_L, cfg->y_dma);
	ops->write(ctx, GK6323_VDP_WBC_CAP_CADDR_H, 0);
	ops->write(ctx, GK6323_VDP_WBC_CAP_CADDR_L, cfg->c_dma);
	ops->write(ctx, GK6323_VDP_WBC_CAP_YSTRIDE, cfg->y_stride & 0xffffU);
	ops->write(ctx, GK6323_VDP_WBC_CAP_CSTRIDE, cfg->c_stride & 0xffffU);
	ops->write(ctx, GK6323_VDP_WBC_CAP_SIZE,
		   ((cfg->dst_h - 1U) << 16) | (cfg->dst_w - 1U));

	/*
	 * Enable one-shot auto-stop (BIT(26)) alongside vsync register-latch
	 * mode (BIT(29)) and channel enable (BIT(31)) so WBC_DHD0 captures
	 * exactly one frame per atomic writeback job without overwriting into
	 * the next vblank before software services the completion IRQ.
	 */
	ops->write(ctx, GK6323_VDP_WBC_CTRL,
		   ops->read(ctx, GK6323_VDP_WBC_CTRL) |
		   GK6323_VDP_WBC_CTRL_EN |
		   GK6323_VDP_WBC_CTRL_UPD_AUTO |
		   GK6323_VDP_WBC_CTRL_AUTO_STOP);
	ops->write(ctx, GK6323_VDP_WBC_UPD, 1U);
}

void histb_vdp_wbc_disable(const struct histb_vdp_mmio_ops *ops, void *ctx)
{
	ops->write(ctx, GK6323_VDP_WBC_CTRL,
		   ops->read(ctx, GK6323_VDP_WBC_CTRL) & ~GK6323_VDP_WBC_CTRL_EN);
	ops->write(ctx, GK6323_VDP_WBC_UPD, 1U);
}
