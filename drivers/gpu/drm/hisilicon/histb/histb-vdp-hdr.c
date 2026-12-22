// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798CV200 and Goke GK6323V100C VDP HDR, 10-bit pixel format and DRM CRTC
 * color-management helpers.
 *
 * CV200 linear 10-bit SP420 (NV15) packs four 10-bit samples LSB-first into
 * five bytes with 16-byte aligned row strides. Separate low-2-bit planes are
 * used only for tiled fetch, not linear NV15.
 *
 * GK6323 exposes parallel video (VHDR, 0xb100..0xb538) and graphics (GHDR,
 * 0xd000..0xd328) hardware color pipelines with signed 16-bit 3x3 gamut
 * matrices (right-shift = 8 + scale[2:0]) and 8-segment 64-entry DMA LUTs
 * packed LSB-first into 128-bit rows (6 x 21-bit entries/row for VHDR degamma;
 * 10 x 12-bit entries/row for VHDR and GHDR gamma).
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc.h>

#include "histb-vdp-hdr.h"

#define CV200_V0_CSC_IDC		0x0880
#define CV200_VDM_CTRL			0x3400
#define CV200_VDM_YUV2RGB_CTRL		0x3500
#define CV200_VDM_YUV2RGB_COEF		0x3504
#define CV200_VDM_YUV2RGB_SCALE		0x354c
#define CV200_VDM_YUV2RGB_IN_DC		0x3550
#define CV200_VDM_YUV2RGB_OUT_DC	0x355c

/* GK6323 VDP coefficient DMA and GP0/VP0/VHDR/GHDR registers. */
#define GK6323_VHDR_SCOEF_ADDR		0x0e54
#define GK6323_GHDR_TMAP_COEF_ADDR	0x0e74
#define GK6323_GHDR_GMM_COEF_ADDR	0x0e7c
#define GK6323_VID_PARAUP		0x0f00
#define GK6323_PARAUP_VHDR_SCOEF	BIT(10)
#define GK6323_PARAUP_GHDR_TMAP		BIT(14)
#define GK6323_PARAUP_GHDR_GMM		BIT(15)
#define GK6323_VP0_UPD			0x4004
#define GK6323_GP0_UPD			0x6804

#define GK6323_V0_CSC_CTRL		0xb000
#define GK6323_VHDR_CTRL		0xb100
#define GK6323_VHDR_DEGMM_CTRL		0xb200
#define GK6323_VHDR_DEGMM_STEP0		0xb20c
#define GK6323_VHDR_DEGMM_STEP1		0xb210
#define GK6323_VHDR_DEGMM_POS(n)	(0xb214 + (n) * 4)
#define GK6323_VHDR_DEGMM_NUM0		0xb224
#define GK6323_VHDR_DEGMM_NUM1		0xb228
#define GK6323_VHDR_GAMUT_CTRL		0xb300
#define GK6323_VHDR_GAMUT_COEF		0xb304
#define GK6323_VHDR_GAMUT_SCALE		0xb328
#define GK6323_VHDR_GAMUT_DC		0xb32c
#define GK6323_VHDR_GAMUT_MIN		0xb344
#define GK6323_VHDR_GAMUT_MAX		0xb348
#define GK6323_VHDR_TMAP_CTRL		0xb400
#define GK6323_VHDR_GMM_CTRL		0xb500
#define GK6323_VHDR_GMM_STEP0		0xb50c
#define GK6323_VHDR_GMM_STEP1		0xb510
#define GK6323_VHDR_GMM_POS(n)		(0xb514 + (n) * 4)
#define GK6323_VHDR_GMM_NUM0		0xb534
#define GK6323_VHDR_GMM_NUM1		0xb538
#define GK6323_VHDR_DITHER_CTRL		0xb600
#define GK6323_VHDR_R2Y_CTRL		0xb700

#define GK6323_GHDR_CTRL		0xd000
#define GK6323_GHDR_GAMUT_CTRL		0xd100
#define GK6323_GHDR_GAMUT_COEF		0xd104
#define GK6323_GHDR_GAMUT_SCALE		0xd128
#define GK6323_GHDR_GAMUT_MIN		0xd12c
#define GK6323_GHDR_GAMUT_MAX		0xd130
#define GK6323_GHDR_TMAP_CTRL		0xd200
#define GK6323_GHDR_TMAP_STEP		0xd20c
#define GK6323_GHDR_TMAP_POS(n)		(0xd210 + (n) * 4)
#define GK6323_GHDR_TMAP_NUM		0xd220
#define GK6323_GHDR_TMAP_LUMA_COEF(n)	(0xd224 + (n) * 4)
#define GK6323_GHDR_TMAP_LUMA_SCALE	0xd230
#define GK6323_GHDR_TMAP_COEF_SCALE	0xd234
#define GK6323_GHDR_TMAP_CLIP_MIN	0xd238
#define GK6323_GHDR_TMAP_CLIP_MAX	0xd23c
#define GK6323_GHDR_GMM_CTRL		0xd300
#define GK6323_GHDR_GMM_STEP0		0xd30c
#define GK6323_GHDR_GMM_STEP1		0xd310
#define GK6323_GHDR_GMM_POS(n)		(0xd314 + (n) * 4)
#define GK6323_GHDR_GMM_NUM0		0xd324
#define GK6323_GHDR_GMM_NUM1		0xd328
#define GK6323_GHDR_DITHER_CTRL		0xd400
#define GK6323_GHDR_DITHER_THR		0xd404
#define GK6323_GHDR_DITHER_SED0(n)	(0xd408 + (n) * 4)
#define GK6323_GHDR_DITHER_SED1(n)	(0xd418 + (n) * 4)
#define GK6323_GHDR_R2Y_CTRL		0xd500

#define GK6323_VHDR_DEGMM_BYTES		(11U * 16U)
#define GK6323_GHDR_GMM_OFFSET		0x140U
#define GK6323_GHDR_TMAP_OFFSET		0x1c0U
#define GK6323_GHDR_TMAP_SIZE		32U

void histb_vdp_cv200_p010_to_nv15(u8 *dst, u32 dst_pitch,
			       const u8 *src, u32 src_pitch,
			       u32 width, u32 rows)
{
	u32 y;

	for (y = 0; y < rows; y++) {
		const u8 *in = src;
		u8 *out = dst;
		u32 x = 0;

		for (; x + 4 <= width; x += 4) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;
			u32 c = get_unaligned_le16(in + 4) >> 6;
			u32 d = get_unaligned_le16(in + 6) >> 6;

			put_unaligned_le32(a | b << 10 | c << 20 | d << 30,
					   out);
			out[4] = d >> 2;
			in += 8;
			out += 5;
		}
		/* SP420 has even width: the only partial group has two samples. */
		if (x < width) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;

			put_unaligned_le32(a | b << 10, out);
			out[4] = 0;
		}
		src += src_pitch;
		dst += dst_pitch;
	}
}

void histb_vdp_cv200_hdr_bt2020_csc(void __iomem *base)
{
	static const s16 q10[9] = {
		1192, 0, 1719,
		1192, -192, -666,
		1192, 2193, 0,
	};
	static const s16 dc[3] = { -1024, -8192, -8192 };
	unsigned int i;

	for (i = 0; i < 9; i++)
		writel((q10[i] * 8) & 0xffff,
		       base + CV200_VDM_YUV2RGB_COEF + i * 4);
	writel(13, base + CV200_VDM_YUV2RGB_SCALE);
	for (i = 0; i < 3; i++) {
		writel(dc[i] & 0x3fff, base + CV200_VDM_YUV2RGB_IN_DC + i * 4);
		writel(0, base + CV200_VDM_YUV2RGB_OUT_DC + i * 4);
	}
	writel(0, base + CV200_V0_CSC_IDC);
	writel(BIT(0) | BIT(1), base + CV200_VDM_YUV2RGB_CTRL);
	/* VDM + YCbCr input + internal 14-bit; transfer/normalization OFF. */
	writel(BIT(0) | BIT(4) | BIT(6), base + CV200_VDM_CTRL);
}

static void gk6323_pack_lut128(u8 *dst, const u32 *vals, unsigned int count,
			       unsigned int bits, unsigned int per_row)
{
	u32 mask = GENMASK(bits - 1, 0);
	unsigned int i;

	for (i = 0; i < count; i += per_row) {
		u32 words[4] = {};
		unsigned int j, bit = 0;

		for (j = 0; j < per_row && i + j < count; j++) {
			u32 v = vals[i + j] & mask;
			unsigned int w = bit >> 5;
			unsigned int s = bit & 31;

			words[w] |= v << s;
			if (s + bits > 32 && w + 1 < 4)
				words[w + 1] |= v >> (32 - s);
			bit += bits;
		}
		for (j = 0; j < 4; j++)
			put_unaligned_le32(words[j], dst + j * 4);
		dst += 16;
	}
}

static void gk6323_ctm_to_gamut(const struct drm_color_ctm *ctm,
				s16 coef[9], u32 *scale_out)
{
	u64 max_abs = 0;
	u32 scale = 6;
	unsigned int i;

	for (i = 0; i < 9; i++)
		max_abs = max_t(u64, max_abs, ctm->matrix[i] & ~BIT_ULL(63));

	/*
	 * Hardware right-shift is (8 + scale[2:0]). Pick the largest scale
	 * in [0..6] whose Q(8+scale) representation fits in signed 16-bit.
	 */
	while (scale > 0) {
		u64 scaled = (max_abs + (1ULL << (23 - scale))) >> (24 - scale);

		if (scaled <= 32767)
			break;
		scale--;
	}

	for (i = 0; i < 9; i++) {
		u64 raw = ctm->matrix[i];
		bool neg = !!(raw & BIT_ULL(63));
		u64 mag = raw & ~BIT_ULL(63);
		u64 scaled = (mag + (1ULL << (23 - scale))) >> (24 - scale);
		s32 val = min_t(u64, scaled, neg ? 32768U : 32767U);

		coef[i] = neg ? -val : val;
	}
	*scale_out = scale;
}

static u32 gk6323_lut_luma16(const struct drm_color_lut *entry)
{
	return ((u32)entry->red + (u32)entry->green + (u32)entry->blue + 1U) / 3U;
}

struct gk6323_lut_segments {
	u8 step[8];
	u32 pos[8];
	u8 num[8];
	u32 max_in;
};

/*
 * Exact stock non-uniform log-spaced 8-segment tables (g_de_gmm_*, g_gmm_*,
 * g_gfx_hdr_gmm_*). Unlike uniform segments, knot 63 lands on the exact
 * hardware full-scale endpoint (1023, 2097151, 65535) with dense shadow knots.
 */
static const struct gk6323_lut_segments gk6323_vhdr_degmm_seg = {
	.step = { 0, 1, 2, 3, 4, 5, 4, 0 },
	.pos = { 0, 0, 16, 96, 640, 928, 1023, 1023 },
	.num = { 0, 0, 4, 14, 48, 57, 63, 63 },
	.max_in = 1023U,
};

static const struct gk6323_lut_segments gk6323_vhdr_gmm_seg = {
	.step = { 5, 7, 9, 10, 11, 13, 15, 17 },
	.pos = { 128, 1024, 2048, 6144, 16384, 131072, 655360, 2097151 },
	.num = { 4, 11, 13, 17, 22, 36, 52, 63 },
	.max_in = 2097151U,
};

static const struct gk6323_lut_segments gk6323_ghdr_gmm_seg = {
	.step = { 0, 2, 4, 5, 6, 8, 10, 12 },
	.pos = { 4, 32, 64, 192, 512, 4096, 20480, 65535 },
	.num = { 4, 11, 13, 17, 22, 36, 52, 63 },
	.max_in = 65535U,
};

/* Stock g_gfx_hdr_m33_g_map_709to2020 (Q14, scale=6). */
static const s16 gk6323_ghdr_gamut_709to2020[9] = {
	10279, 5396, 710,
	1134, 15064, 187,
	268, 1442, 14673,
};

/* Stock g_gfx_hdr_tm_lut_sdr2hdr_1500 (32 entries, coef_scale=15). */
static const u32 gk6323_ghdr_tmap_pq[GK6323_GHDR_TMAP_SIZE] = {
	0, 4080, 3996, 3952, 3940, 3930, 3937, 3944,
	3953, 3974, 3983, 4002, 4023, 4043, 4074, 4094,
	4126, 4173, 4225, 4284, 4351, 4414, 4474, 4533,
	4611, 4899, 5221, 5943, 6835, 7914, 9252, 10923,
};

/* Stock g_gfx_hdr_gmm_lut_pq1500 (64 x 12-bit entries). */
static const u32 gk6323_ghdr_gmm_pq[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 132, 181, 217, 246, 327, 384, 429,
	466, 498, 526, 551, 634, 697, 794, 867,
	927, 978, 1061, 1129, 1186, 1235, 1279, 1417,
	1519, 1600, 1668, 1727, 1778, 1824, 1865, 1903,
	1938, 1970, 2000, 2028, 2054, 2146, 2222, 2287,
	2344, 2394, 2440, 2481, 2518, 2553, 2586, 2616,
	2644, 2671, 2696, 2720, 2742, 2823, 2891, 2950,
	3003, 3050, 3092, 3131, 3167, 3200, 3231, 3260,
};

/* Stock g_gfx_hdr_gmm_lut_hlg (64 x 12-bit entries). */
static const u32 gk6323_ghdr_gmm_hlg[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 28, 39, 48, 55, 78, 96, 111,
	124, 136, 147, 157, 192, 222, 271, 313,
	350, 384, 443, 496, 543, 586, 627, 768,
	887, 991, 1086, 1173, 1254, 1330, 1402, 1470,
	1536, 1598, 1659, 1717, 1773, 1982, 2165, 2313,
	2436, 2541, 2633, 2714, 2788, 2854, 2916, 2972,
	3024, 3073, 3119, 3162, 3203, 3346, 3466, 3569,
	3660, 3740, 3812, 3878, 3939, 3995, 4047, 4095,
};

static u32 gk6323_pack4(const u8 v[4])
{
	return (u32)v[0] | ((u32)v[1] << 8) | ((u32)v[2] << 16) |
	       ((u32)v[3] << 24);
}

static void gk6323_segment_knots(const struct gk6323_lut_segments *seg,
				 u32 xs[HISTB_VDP_GK6323_LUT_SIZE])
{
	unsigned int idx = 0, s;
	u32 cur = 0;

	xs[0] = 0;
	for (s = 0; s < 8 && idx < HISTB_VDP_GK6323_LUT_SIZE - 1; s++) {
		u32 inc = 1U << seg->step[s];

		while (idx < seg->num[s] && idx < HISTB_VDP_GK6323_LUT_SIZE - 1) {
			idx++;
			cur += inc;
			xs[idx] = min(cur, seg->max_in);
		}
	}
	while (++idx < HISTB_VDP_GK6323_LUT_SIZE)
		xs[idx] = seg->max_in;
}

static void gk6323_build_lut(const struct drm_property_blob *blob, u32 *out,
			     unsigned int out_bits,
			     const struct gk6323_lut_segments *seg)
{
	const struct drm_color_lut *lut = blob ? blob->data : NULL;
	unsigned int len = blob ? drm_color_lut_size(blob) : 0;
	u32 xs[HISTB_VDP_GK6323_LUT_SIZE];
	u32 max_val = GENMASK(out_bits - 1, 0);
	unsigned int i;

	gk6323_segment_knots(seg, xs);
	for (i = 0; i < HISTB_VDP_GK6323_LUT_SIZE; i++) {
		u32 x = xs[i];

		if (lut && len > 1) {
			u32 rem, lo, hi, v0, v1;
			u64 scaled;

			lo = div_u64_rem((u64)x * (len - 1), seg->max_in, &rem);
			hi = min_t(u32, lo + 1, len - 1);
			v0 = gk6323_lut_luma16(&lut[lo]);
			v1 = gk6323_lut_luma16(&lut[hi]);
			scaled = (u64)v0 * (seg->max_in - rem) + (u64)v1 * rem;
			out[i] = DIV_ROUND_CLOSEST_ULL(scaled * max_val,
						       (u64)seg->max_in * 65535U);
		} else if (lut && len == 1) {
			u32 sample = gk6323_lut_luma16(&lut[0]);

			out[i] = DIV_ROUND_CLOSEST_ULL((u64)sample * max_val,
						       65535U);
		} else {
			out[i] = DIV_ROUND_CLOSEST_ULL((u64)x * max_val,
						       seg->max_in);
		}
	}
}

static void gk6323_program_vhdr_segments(void __iomem *base)
{
	const struct gk6323_lut_segments *d = &gk6323_vhdr_degmm_seg;
	const struct gk6323_lut_segments *g = &gk6323_vhdr_gmm_seg;
	unsigned int i;

	writel(gk6323_pack4(&d->step[0]), base + GK6323_VHDR_DEGMM_STEP0);
	writel(gk6323_pack4(&d->step[4]), base + GK6323_VHDR_DEGMM_STEP1);
	for (i = 0; i < 4; i++)
		writel(d->pos[i * 2] | (d->pos[i * 2 + 1] << 16),
		       base + GK6323_VHDR_DEGMM_POS(i));
	writel(gk6323_pack4(&d->num[0]), base + GK6323_VHDR_DEGMM_NUM0);
	writel(gk6323_pack4(&d->num[4]), base + GK6323_VHDR_DEGMM_NUM1);

	writel(gk6323_pack4(&g->step[0]), base + GK6323_VHDR_GMM_STEP0);
	writel(gk6323_pack4(&g->step[4]), base + GK6323_VHDR_GMM_STEP1);
	for (i = 0; i < 8; i++)
		writel(g->pos[i], base + GK6323_VHDR_GMM_POS(i));
	writel(gk6323_pack4(&g->num[0]), base + GK6323_VHDR_GMM_NUM0);
	writel(gk6323_pack4(&g->num[4]), base + GK6323_VHDR_GMM_NUM1);
}

static void gk6323_program_ghdr_segments(void __iomem *base)
{
	const struct gk6323_lut_segments *g = &gk6323_ghdr_gmm_seg;
	unsigned int i;

	writel(gk6323_pack4(&g->step[0]), base + GK6323_GHDR_GMM_STEP0);
	writel(gk6323_pack4(&g->step[4]), base + GK6323_GHDR_GMM_STEP1);
	for (i = 0; i < 4; i++)
		writel(g->pos[i * 2] | (g->pos[i * 2 + 1] << 16),
		       base + GK6323_GHDR_GMM_POS(i));
	writel(gk6323_pack4(&g->num[0]), base + GK6323_GHDR_GMM_NUM0);
	writel(gk6323_pack4(&g->num[4]), base + GK6323_GHDR_GMM_NUM1);
}

static u32 gk6323_program_ghdr_sdr_to_hdr(void __iomem *base, void *coef_cpu,
					  dma_addr_t coef_dma,
					  enum histb_vdp_hdr_eotf hdr_eotf)
{
	static const u8 tmap_step[4] = { 9, 10, 12, 13 };
	static const u16 tmap_pos[4] = { 8192, 16384, 24576, 65535 };
	static const u8 tmap_num[4] = { 16, 8, 2, 5 };
	static const u16 luma_coef[3] = { 1076, 2777, 243 };
	u32 tmap_hlg[GK6323_GHDR_TMAP_SIZE];
	const u32 *tmap_lut, *gmm_lut;
	bool hlg = hdr_eotf == HISTB_VDP_HDR_HLG;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gk6323_ghdr_gamut_709to2020); i++)
		writel((u16)gk6323_ghdr_gamut_709to2020[i],
		       base + GK6323_GHDR_GAMUT_COEF + i * 4);
	writel(6, base + GK6323_GHDR_GAMUT_SCALE);
	writel(0, base + GK6323_GHDR_GAMUT_MIN);
	writel(0xffff, base + GK6323_GHDR_GAMUT_MAX);
	writel(BIT(0), base + GK6323_GHDR_GAMUT_CTRL);

	if (hlg) {
		for (i = 0; i < GK6323_GHDR_TMAP_SIZE; i++)
			tmap_hlg[i] = 256U;
		tmap_lut = tmap_hlg;
		gmm_lut = gk6323_ghdr_gmm_hlg;
	} else {
		tmap_lut = gk6323_ghdr_tmap_pq;
		gmm_lut = gk6323_ghdr_gmm_pq;
	}

	gk6323_pack_lut128((u8 *)coef_cpu + GK6323_GHDR_TMAP_OFFSET,
			   tmap_lut, GK6323_GHDR_TMAP_SIZE, 16, 8);
	writel(gk6323_pack4(tmap_step), base + GK6323_GHDR_TMAP_STEP);
	for (i = 0; i < ARRAY_SIZE(tmap_pos); i++)
		writel(tmap_pos[i], base + GK6323_GHDR_TMAP_POS(i));
	writel(gk6323_pack4(tmap_num), base + GK6323_GHDR_TMAP_NUM);
	for (i = 0; i < ARRAY_SIZE(luma_coef); i++)
		writel(luma_coef[i], base + GK6323_GHDR_TMAP_LUMA_COEF(i));
	writel(12, base + GK6323_GHDR_TMAP_LUMA_SCALE);
	writel(hlg ? 8 : 15, base + GK6323_GHDR_TMAP_COEF_SCALE);
	writel(0, base + GK6323_GHDR_TMAP_CLIP_MIN);
	writel(0xffff, base + GK6323_GHDR_TMAP_CLIP_MAX);
	writel(lower_32_bits(coef_dma + GK6323_GHDR_TMAP_OFFSET),
	       base + GK6323_GHDR_TMAP_COEF_ADDR);
	writel(BIT(0), base + GK6323_GHDR_TMAP_CTRL);

	gk6323_pack_lut128((u8 *)coef_cpu + GK6323_GHDR_GMM_OFFSET,
			   gmm_lut, HISTB_VDP_GK6323_LUT_SIZE, 12, 10);
	gk6323_program_ghdr_segments(base);
	writel(lower_32_bits(coef_dma + GK6323_GHDR_GMM_OFFSET),
	       base + GK6323_GHDR_GMM_COEF_ADDR);
	writel(BIT(0), base + GK6323_GHDR_GMM_CTRL);

	/* Stock GHDR dither: en=1, mode=1, round=1, seeds 0x7fffffff / 0x7f8dcf00. */
	writel(0xffff0000, base + GK6323_GHDR_DITHER_THR);
	for (i = 0; i < 4; i++) {
		writel(0x7fffffff, base + GK6323_GHDR_DITHER_SED0(i));
		writel(0x7f8dcf00, base + GK6323_GHDR_DITHER_SED1(i));
	}
	writel(BIT(5) | BIT(4) | BIT(3), base + GK6323_GHDR_DITHER_CTRL);
	writel(0, base + GK6323_GHDR_R2Y_CTRL);
	/* Enable GHDR with fixed-function sRGB EOTF degamma (BIT(1)). */
	writel(BIT(0) | BIT(1) | BIT(2), base + GK6323_GHDR_CTRL);

	return GK6323_PARAUP_GHDR_TMAP | GK6323_PARAUP_GHDR_GMM;
}

static void gk6323_disable_vhdr(void __iomem *base)
{
	writel(0, base + GK6323_VHDR_CTRL);
	writel(0, base + GK6323_VHDR_DEGMM_CTRL);
	writel(0, base + GK6323_VHDR_GAMUT_CTRL);
	writel(0, base + GK6323_VHDR_TMAP_CTRL);
	writel(0, base + GK6323_VHDR_GMM_CTRL);
	writel(0, base + GK6323_VHDR_DITHER_CTRL);
	writel(0, base + GK6323_VHDR_R2Y_CTRL);
	writel(readl(base + GK6323_V0_CSC_CTRL) & ~(BIT(6) | BIT(7)),
	       base + GK6323_V0_CSC_CTRL);
}

static void gk6323_disable_ghdr(void __iomem *base)
{
	writel(0, base + GK6323_GHDR_CTRL);
	writel(0, base + GK6323_GHDR_GAMUT_CTRL);
	writel(0, base + GK6323_GHDR_TMAP_CTRL);
	writel(0, base + GK6323_GHDR_GMM_CTRL);
	writel(0, base + GK6323_GHDR_DITHER_CTRL);
}

bool histb_vdp_gk6323_color_setup(void __iomem *base, void *coef_cpu,
				  dma_addr_t coef_dma,
				  const struct drm_crtc_state *crtc_state,
				  u8 video_visible, bool cvbs,
				  enum histb_vdp_hdr_eotf hdr_eotf,
				  bool gfx_sdr_to_hdr)
{
	const struct drm_property_blob *degamma = crtc_state->degamma_lut;
	const struct drm_property_blob *ctm_blob = crtc_state->ctm;
	const struct drm_property_blob *gamma = crtc_state->gamma_lut;
	u32 lut_vals[HISTB_VDP_GK6323_LUT_SIZE];
	s16 gamut[9];
	u32 scale, paraup = 0;
	unsigned int i;
	bool color_mgmt = degamma || ctm_blob || gamma;
	bool sdr_to_hdr = !cvbs && gfx_sdr_to_hdr &&
			  hdr_eotf != HISTB_VDP_HDR_NONE;

	if (!color_mgmt && !sdr_to_hdr) {
		gk6323_disable_vhdr(base);
		gk6323_disable_ghdr(base);
		writel(1, base + GK6323_GP0_UPD);
		if (video_visible)
			writel(1, base + GK6323_VP0_UPD);
		return false;
	}

	memset(coef_cpu, 0, HISTB_VDP_GK6323_HDR_COEF_SIZE);

	if (color_mgmt) {
		if (ctm_blob) {
			gk6323_ctm_to_gamut(ctm_blob->data, gamut, &scale);
			for (i = 0; i < 9; i++)
				writel((u16)gamut[i],
				       base + GK6323_VHDR_GAMUT_COEF + i * 4);
			writel(scale, base + GK6323_VHDR_GAMUT_SCALE);
			for (i = 0; i < 6; i++)
				writel(0, base + GK6323_VHDR_GAMUT_DC + i * 4);
			writel(0, base + GK6323_VHDR_GAMUT_MIN);
			writel(0x1fffff, base + GK6323_VHDR_GAMUT_MAX);
			writel(BIT(0), base + GK6323_VHDR_GAMUT_CTRL);
		} else {
			writel(0, base + GK6323_VHDR_GAMUT_CTRL);
		}

		if (degamma || gamma) {
			gk6323_build_lut(degamma, lut_vals, 21,
					 &gk6323_vhdr_degmm_seg);
			gk6323_pack_lut128(coef_cpu, lut_vals,
					   HISTB_VDP_GK6323_LUT_SIZE, 21, 6);
			gk6323_build_lut(gamma, lut_vals, 12,
					 &gk6323_vhdr_gmm_seg);
			gk6323_pack_lut128((u8 *)coef_cpu +
					   GK6323_VHDR_DEGMM_BYTES,
					   lut_vals, HISTB_VDP_GK6323_LUT_SIZE,
					   12, 10);
			gk6323_program_vhdr_segments(base);
			writel(lower_32_bits(coef_dma),
			       base + GK6323_VHDR_SCOEF_ADDR);
			paraup |= GK6323_PARAUP_VHDR_SCOEF;
		}
		/*
		 * VHDR_DEGMM expands 10-bit input to 21-bit linear and VHDR_GMM
		 * maps 21-bit linear back to 12-bit. Enable both whenever either
		 * LUT is active (using the identity curve for a NULL side).
		 * Note: GK6323 VHDR/GHDR LUT hardware is 1D shared-luma.
		 */
		writel((degamma || gamma) ? BIT(0) : 0,
		       base + GK6323_VHDR_DEGMM_CTRL);
		writel(0, base + GK6323_VHDR_TMAP_CTRL);
		writel((degamma || gamma) ? BIT(0) : 0,
		       base + GK6323_VHDR_GMM_CTRL);
		writel(0, base + GK6323_VHDR_DITHER_CTRL);
		writel(0, base + GK6323_VHDR_R2Y_CTRL);
		writel(BIT(0) | BIT(2), base + GK6323_VHDR_CTRL);
		writel((readl(base + GK6323_V0_CSC_CTRL) & ~(BIT(6) | BIT(7))) |
		       ((u32)video_visible << 6), base + GK6323_V0_CSC_CTRL);
	} else {
		gk6323_disable_vhdr(base);
	}

	if (sdr_to_hdr) {
		paraup |= gk6323_program_ghdr_sdr_to_hdr(base, coef_cpu,
							 coef_dma, hdr_eotf);
	} else if (color_mgmt) {
		if (ctm_blob) {
			for (i = 0; i < 9; i++)
				writel((u16)gamut[i],
				       base + GK6323_GHDR_GAMUT_COEF + i * 4);
			writel(scale, base + GK6323_GHDR_GAMUT_SCALE);
			writel(0, base + GK6323_GHDR_GAMUT_MIN);
			writel(0xffff, base + GK6323_GHDR_GAMUT_MAX);
			writel(BIT(0), base + GK6323_GHDR_GAMUT_CTRL);
		} else {
			writel(0, base + GK6323_GHDR_GAMUT_CTRL);
		}
		if (gamma) {
			gk6323_build_lut(gamma, lut_vals, 12,
					 &gk6323_ghdr_gmm_seg);
			gk6323_pack_lut128((u8 *)coef_cpu +
					   GK6323_GHDR_GMM_OFFSET,
					   lut_vals, HISTB_VDP_GK6323_LUT_SIZE,
					   12, 10);
			gk6323_program_ghdr_segments(base);
			writel(lower_32_bits(coef_dma + GK6323_GHDR_GMM_OFFSET),
			       base + GK6323_GHDR_GMM_COEF_ADDR);
			paraup |= GK6323_PARAUP_GHDR_GMM;
		}
		/*
		 * GHDR has no programmable degamma LUT (BIT(1) enables a
		 * fixed-function sRGB EOTF), so leave degmm_en clear for
		 * arbitrary userspace DEGAMMA_LUT.
		 */
		writel(0, base + GK6323_GHDR_TMAP_CTRL);
		writel(gamma ? BIT(0) : 0, base + GK6323_GHDR_GMM_CTRL);
		writel(0, base + GK6323_GHDR_DITHER_CTRL);
		writel(BIT(0) | BIT(2), base + GK6323_GHDR_CTRL);
	} else {
		gk6323_disable_ghdr(base);
	}

	dma_wmb();
	if (paraup)
		writel(paraup, base + GK6323_VID_PARAUP);
	writel(1, base + GK6323_GP0_UPD);
	if (video_visible)
		writel(1, base + GK6323_VP0_UPD);
	return color_mgmt;
}
