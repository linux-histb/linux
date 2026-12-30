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
#if IS_ENABLED(CONFIG_KERNEL_MODE_NEON) && IS_ENABLED(CONFIG_ARM64)
#include <asm/neon.h>
#include <asm/simd.h>
#endif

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
#define GK6323_VHDR_DCOEF_ADDR		0x0e4c
#define GK6323_VHDR_SCOEF_ADDR		0x0e54
#define GK6323_GHDR_TMAP_COEF_ADDR	0x0e74
#define GK6323_GHDR_GMM_COEF_ADDR	0x0e7c
#define GK6323_VID_PARAUP		0x0f00
#define GK6323_PARAUP_VHDR_DCOEF	BIT(9)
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
#define GK6323_VHDR_TMAP_STEP0		0xb410
#define GK6323_VHDR_TMAP_STEP1		0xb414
#define GK6323_VHDR_TMAP_POS(n)		(0xb418 + (n) * 4)
#define GK6323_VHDR_TMAP_NUM0		0xb438
#define GK6323_VHDR_TMAP_NUM1		0xb43c
#define GK6323_VHDR_SMAP_STEP0		0xb440
#define GK6323_VHDR_SMAP_STEP1		0xb444
#define GK6323_VHDR_SMAP_POS(n)		(0xb448 + (n) * 4)
#define GK6323_VHDR_SMAP_NUM0		0xb468
#define GK6323_VHDR_SMAP_NUM1		0xb46c
#define GK6323_VHDR_TMAP_LUMA_COEF(n)	(0xb470 + (n) * 4)
#define GK6323_VHDR_TMAP_LUMA_SCALE	0xb47c
#define GK6323_VHDR_TMAP_COEF_SCALE	0xb480
#define GK6323_VHDR_TMAP_CLIP_MIN	0xb484
#define GK6323_VHDR_TMAP_CLIP_MAX	0xb488
#define GK6323_VHDR_TMAP_OUT_DC(n)	(0xb48c + (n) * 4)
#define GK6323_VHDR_TMAP_MIX_ALPHA	0xb498
#define GK6323_VHDR_GMM_CTRL		0xb500
#define GK6323_VHDR_GMM_STEP0		0xb50c
#define GK6323_VHDR_GMM_STEP1		0xb510
#define GK6323_VHDR_GMM_POS(n)		(0xb514 + (n) * 4)
#define GK6323_VHDR_GMM_NUM0		0xb534
#define GK6323_VHDR_GMM_NUM1		0xb538
#define GK6323_VHDR_DITHER_CTRL		0xb600
#define GK6323_VHDR_DITHER_THR		0xb604
#define GK6323_VHDR_DITHER_SED0(n)	(0xb608 + (n) * 4)
#define GK6323_VHDR_DITHER_SED1(n)	(0xb618 + (n) * 4)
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
#define GK6323_VHDR_DCOEF_OFFSET	0x200U
#define GK6323_VHDR_TMAP_BYTES		(8U * 16U)
#define GK6323_VHDR_SMAP_SIZE		32U

static void histb_vdp_nv15_scalar(u8 *dst, const u8 *src, u32 width)
{
	/* Keep scalar packing off the write-combined framebuffer mappings. */
	enum { CHUNK = 128 };
	u8 in[CHUNK * 2], out[CHUNK / 4 * 5];
	u32 x;

	for (x = 0; x < width; x += CHUNK) {
		u32 count = min(width - x, (u32)CHUNK);
		u32 groups = DIV_ROUND_UP(count, 4);
		u32 i;

		memcpy(in, src + x * 2, count * 2);
		if (count % 4)
			memset(in + count * 2, 0, groups * 8 - count * 2);

		for (i = 0; i < groups; i++) {
			const u8 *p = in + i * 8;
			u32 a = get_unaligned_le16(p) >> 6;
			u32 b = get_unaligned_le16(p + 2) >> 6;
			u32 c = get_unaligned_le16(p + 4) >> 6;
			u32 d = get_unaligned_le16(p + 6) >> 6;

			put_unaligned_le32(a | b << 10 | c << 20 | d << 30,
					   out + i * 5);
			out[i * 5 + 4] = d >> 2;
		}
		memcpy(dst + x / 4 * 5, out, groups * 5);
	}
}

#if IS_ENABLED(CONFIG_KERNEL_MODE_NEON) && IS_ENABLED(CONFIG_ARM64)
/* Each 64-bit lane holds four packed samples in its top five bytes. */
static const u8 histb_vdp_nv15_tbl[80] = {
	3, 4, 5, 6, 7, 11, 12, 13, 14, 15, 19, 20, 21, 22, 23, 27,
	12, 13, 14, 15, 19, 20, 21, 22, 23, 27, 28, 29, 30, 31, 35, 36,
	5, 6, 7, 11, 12, 13, 14, 15, 19, 20, 21, 22, 23, 27, 28, 29,
	14, 15, 19, 20, 21, 22, 23, 27, 28, 29, 30, 31, 35, 36, 37, 38,
	7, 11, 12, 13, 14, 15, 19, 20, 21, 22, 23, 27, 28, 29, 30, 31,
};

static void histb_vdp_nv15_neon(u8 *dst, const u8 *src, u32 blocks)
{
	const u8 *tbl = histb_vdp_nv15_tbl;

	/*
	 * Join pairs at bit 12, then pairs of pairs at bit 24. Each insert
	 * drops the low padding of the upper sample, even if it is nonzero.
	 * Use independent load pairs for write-combined GEM mappings.
	 */
	asm volatile(".arch_extension simd\n"
		     "ld1	{v16.16b-v19.16b}, [%[tbl]], #64\n"
		     "ldr	q20, [%[tbl]]\n"
		     "1:\n"
		     "ldp	q0, q1, [%[src]]\n"
		     "ldp	q2, q3, [%[src], #32]\n"
		     "ldp	q4, q5, [%[src], #64]\n"
		     "ldp	q6, q7, [%[src], #96]\n"
		     "add	%[src], %[src], #128\n"
		     ".irp	reg, v0,v1,v2,v3,v4,v5,v6,v7\n"
		     "shl	v26.4s, \\reg\\().4s, #16\n"
		     "sri	\\reg\\().4s, v26.4s, #10\n"
		     "shl	v26.2d, \\reg\\().2d, #32\n"
		     "sri	\\reg\\().2d, v26.2d, #20\n"
		     ".endr\n"
		     "tbl	v21.16b, {v0.16b-v1.16b}, v16.16b\n"
		     "tbl	v22.16b, {v1.16b-v3.16b}, v17.16b\n"
		     "tbl	v23.16b, {v3.16b-v4.16b}, v18.16b\n"
		     "tbl	v24.16b, {v4.16b-v6.16b}, v19.16b\n"
		     "tbl	v25.16b, {v6.16b-v7.16b}, v20.16b\n"
		     "st1	{v21.16b-v24.16b}, [%[dst]], #64\n"
		     "str	q25, [%[dst]], #16\n"
		     "subs	%w[blocks], %w[blocks], #1\n"
		     "b.ne	1b\n"
		     : [dst] "+&r" (dst), [src] "+&r" (src), [blocks] "+&r" (blocks),
		       [tbl] "+&r" (tbl)
		     :
		     : "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		       "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		       "v24", "v25", "v26", "memory", "cc");
}
#endif

void histb_vdp_cv200_p010_to_nv15(u8 *dst, u32 dst_pitch,
				  const u8 *src, u32 src_pitch,
				  u32 width, u32 rows)
{
	u32 y;

#if IS_ENABLED(CONFIG_KERNEL_MODE_NEON) && IS_ENABLED(CONFIG_ARM64)
	if (width >= 64 && may_use_simd()) {
		u32 blocks = width / 64;

		kernel_neon_begin();
		for (y = 0; y < rows; y++)
			histb_vdp_nv15_neon(dst + y * dst_pitch,
					    src + y * src_pitch, blocks);
		kernel_neon_end();

		width %= 64;
		if (!width)
			return;
		dst += blocks * 80;
		src += blocks * 128;
	}
#endif
	for (y = 0; y < rows; y++) {
		histb_vdp_nv15_scalar(dst, src, width);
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

/* Stock VHDR SMAP 8-segment non-uniform table (g_s_map_*). */
static const struct gk6323_lut_segments gk6323_vhdr_smap_seg = {
	.step = { 1, 3, 5, 6, 7, 9, 11, 13 },
	.pos = { 4, 28, 92, 220, 476, 4060, 18396, 65535 },
	.num = { 2, 5, 7, 9, 11, 18, 25, 31 },
	.max_in = 65535U,
};

/* Stock g_m33_g_map_2020to709 (Q14, scale=6). */
static const s16 gk6323_vhdr_gamut_2020to709[9] = {
	19842, -3458, 0,
	-2028, 18412, 0,
	-300, -1618, 18302,
};

/* Stock g_de_gmm_lut_pq (64 x 21-bit ST.2084 EOTF). */
static const u32 gk6323_vhdr_degmm_pq[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 0, 0, 1, 1, 3, 5, 7,
	11, 15, 21, 28, 36, 46, 58, 87,
	125, 174, 238, 317, 416, 537, 686, 867,
	1085, 1346, 1659, 2031, 2472, 2993, 3607, 4328,
	5173, 6163, 7317, 8663, 10229, 12048, 14160, 16607,
	19440, 22718, 26507, 30884, 35936, 41765, 48488, 56239,
	65172, 87326, 116731, 155767, 207621, 276578, 368425, 491012,
	655041, 875176, 1012329, 1171636, 1356864, 1572464, 1823705, 2097151,
};

/* Stock g_de_gmm_lut_hlg (64 x 21-bit HLG inverse OETF). */
static const u32 gk6323_vhdr_degmm_hlg[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 11, 43, 96, 171, 385, 684, 1069,
	1539, 2095, 2736, 3463, 4275, 5173, 6156, 8379,
	10944, 13851, 17100, 20691, 24624, 28899, 33516, 38475,
	43776, 49419, 55404, 61731, 68400, 75411, 82764, 90459,
	98496, 106875, 115596, 124659, 134064, 143811, 153900, 164331,
	175105, 186562, 199066, 212713, 227607, 243862, 261603, 280966,
	302098, 350333, 407789, 476226, 557745, 654846, 770507, 908276,
	1072379, 1267850, 1379179, 1500683, 1633293, 1778022, 1935979, 2097151,
};

/* Stock g_gmm_lut_22 (64 x 12-bit SDR gamma 2.2 OETF). */
static const u32 gk6323_vhdr_gmm_22[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 26, 36, 44, 50, 68, 82, 93,
	103, 112, 120, 128, 154, 175, 211, 240,
	266, 289, 329, 364, 396, 425, 451, 543,
	618, 684, 744, 798, 847, 894, 938, 979,
	1019, 1057, 1093, 1128, 1161, 1285, 1396, 1498,
	1591, 1679, 1761, 1839, 1913, 1984, 2052, 2118,
	2181, 2242, 2301, 2358, 2413, 2622, 2812, 2988,
	3153, 3307, 3454, 3593, 3726, 3854, 3977, 4095,
};

/* Stock g_gmm_lut_hlg (64 x 12-bit HLG OETF). */
static const u32 gk6323_vhdr_gmm_hlg[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 28, 39, 48, 55, 78, 96, 111,
	124, 136, 147, 157, 192, 222, 271, 313,
	350, 384, 443, 496, 543, 586, 627, 768,
	887, 991, 1086, 1173, 1254, 1330, 1402, 1470,
	1536, 1598, 1659, 1717, 1773, 1982, 2165, 2313,
	2436, 2541, 2633, 2714, 2788, 2854, 2916, 2972,
	3024, 3073, 3119, 3162, 3203, 3346, 3466, 3569,
	3660, 3740, 3812, 3878, 3939, 3995, 4047, 4095,
};

/* Stock g_gmm_lut_pq1250 (64 x 12-bit ST.2084 PQ OETF). */
static const u32 gk6323_vhdr_gmm_pq1250[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 121, 167, 201, 227, 304, 358, 400,
	435, 466, 493, 517, 596, 657, 749, 820,
	878, 927, 1008, 1074, 1129, 1177, 1220, 1354,
	1454, 1533, 1600, 1657, 1708, 1753, 1794, 1831,
	1865, 1897, 1926, 1954, 1980, 2071, 2146, 2210,
	2267, 2317, 2361, 2402, 2440, 2474, 2506, 2536,
	2564, 2591, 2616, 2639, 2662, 2742, 2810, 2869,
	2922, 2969, 3011, 3050, 3086, 3119, 3150, 3178,
};

/* Stock g_tmlut_pq2sdr_gk6323v100c / g_tm_lut_hdr2_sdr_1200 (coef_scale=8). */
static const u32 gk6323_vhdr_tmap_pq2sdr[HISTB_VDP_GK6323_LUT_SIZE] = {
	0, 1968, 2606, 3022, 3464, 4607, 5057, 5072,
	5021, 5004, 5013, 5027, 5049, 5022, 4996, 5049,
	5119, 5142, 5088, 5000, 4998, 5022, 5059, 5066,
	5038, 5053, 5069, 5086, 5102, 5158, 5049, 4838,
	4638, 4441, 4229, 4036, 3850, 3237, 2800, 2485,
	2237, 2039, 1867, 1717, 1586, 1472, 1371, 1282,
	1206, 1138, 1078, 1024, 976, 819, 703, 616,
	548, 494, 449, 411, 379, 351, 328, 307,
};

/* Stock g_sm_lut_hdr2sdr (32 x 10-bit saturation map). */
static const u32 gk6323_vhdr_smap_pq2sdr[GK6323_VHDR_SMAP_SIZE] = {
	167, 227, 260, 289, 292, 289, 276, 269,
	263, 261, 261, 263, 263, 258, 244, 222,
	209, 203, 200, 194, 190, 187, 185, 182,
	180, 179, 175, 174, 173, 173, 174, 174,
};

/* Stock g_tm_new_lut_hlg2sdr (64 x 16-bit, coef_scale=15). */
static const u32 gk6323_vhdr_tmap_hlg2sdr[HISTB_VDP_GK6323_LUT_SIZE] = {
	5094, 10251, 11739, 12718, 13464, 15454, 16755, 17745,
	18554, 19242, 19843, 20380, 22100, 23408, 25384, 26887,
	28114, 29158, 30885, 32294, 33493, 34542, 35477, 38474,
	40752, 42612, 44194, 45578, 46812, 47927, 48948, 49890,
	50766, 51585, 52355, 53083, 53772, 56226, 58315, 60140,
	61768, 63240, 64587, 65535, 65535, 65535, 65535, 65535,
	65535, 65535, 65535, 65535, 65535, 62507, 58999, 55396,
	51873, 48518, 45369, 42438, 39723, 37215, 34901, 32768,
};

/* Stock g_sm_new_lut_hlg2sdr (32 x 10-bit saturation map). */
static const u32 gk6323_vhdr_smap_hlg2sdr[GK6323_VHDR_SMAP_SIZE] = {
	164, 172, 175, 182, 186, 188, 194, 197,
	201, 204, 208, 210, 216, 220, 223, 225,
	226, 228, 229, 233, 236, 238, 239, 240,
	240, 239, 235, 229, 223, 217, 212, 208,
};

/* Stock g_tm_lut_hlg2hdr (64 x 16-bit, coef_scale=15). */
static const u32 gk6323_vhdr_tmap_hlg2pq[HISTB_VDP_GK6323_LUT_SIZE] = {
	2853, 2853, 3277, 3554, 3764, 4324, 4689, 4967,
	5193, 5386, 5555, 5705, 6187, 6554, 7107, 7528,
	7872, 8164, 8648, 9042, 9378, 9672, 9933, 10773,
	11411, 11931, 12374, 12762, 13107, 13420, 13705, 13969,
	14214, 14444, 14659, 14863, 15056, 15743, 16328, 16839,
	17295, 17707, 18084, 18432, 18756, 19059, 19343, 19612,
	19867, 20109, 20340, 20562, 20774, 21545, 22220, 22821,
	23365, 23863, 24322, 24749, 25148, 25524, 25878, 26214,
};

/* Stock g_tm_lut_hdr2hlg (64 x 16-bit, coef_scale=8). */
static const u32 gk6323_vhdr_tmap_pq2hlg[HISTB_VDP_GK6323_LUT_SIZE] = {
	11074, 11074, 9866, 9221, 8790, 7831, 7319, 6976,
	6722, 6521, 6355, 6215, 5809, 5537, 5175, 4933,
	4753, 4611, 4395, 4234, 4108, 4004, 3915, 3660,
	3488, 3361, 3260, 3178, 3108, 3047, 2994, 2947,
	2905, 2866, 2831, 2799, 2769, 2668, 2588, 2341,
	2048, 1820, 1638, 1489, 1365, 1260, 1170, 1092,
	1024, 964, 910, 862, 819, 683, 585, 512,
	455, 410, 372, 341, 315, 293, 273, 256,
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
			/* Atomic check guarantees identical R, G and B samples. */
			v0 = lut[lo].red;
			v1 = lut[hi].red;
			scaled = (u64)v0 * (seg->max_in - rem) + (u64)v1 * rem;
			/* 21-bit knots need a 37-bit divisor. The product fits in 58 bits. */
			out[i] = DIV64_U64_ROUND_CLOSEST(scaled * max_val,
							 (u64)seg->max_in * U16_MAX);
		} else if (lut && len == 1) {
			out[i] = DIV_ROUND_CLOSEST_ULL((u64)lut[0].red * max_val, U16_MAX);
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

static void gk6323_ghdr_gamut(void __iomem *base, const s16 *matrix, u32 scale, bool swap_rb)
{
	unsigned int i;

	/* Swap the input columns before any requested color transform. */
	for (i = 0; i < 9; i++) {
		unsigned int src = swap_rb ? i + 2 - 2 * (i % 3) : i;

		writel((u16)matrix[src], base + GK6323_GHDR_GAMUT_COEF + i * 4);
	}
	writel(scale, base + GK6323_GHDR_GAMUT_SCALE);
	writel(0, base + GK6323_GHDR_GAMUT_MIN);
	writel(0xffff, base + GK6323_GHDR_GAMUT_MAX);
	writel(BIT(0), base + GK6323_GHDR_GAMUT_CTRL);
}

static u32 gk6323_program_ghdr_sdr_to_hdr(void __iomem *base, void *coef_cpu,
					  dma_addr_t coef_dma,
					  enum histb_vdp_hdr_eotf hdr_eotf, bool swap_rb)
{
	static const u8 tmap_step[4] = { 9, 10, 12, 13 };
	static const u16 tmap_pos[4] = { 8192, 16384, 24576, 65535 };
	static const u8 tmap_num[4] = { 16, 8, 2, 5 };
	static const u16 luma_coef[3] = { 1076, 2777, 243 };
	u32 tmap_hlg[GK6323_GHDR_TMAP_SIZE];
	const u32 *tmap_lut, *gmm_lut;
	bool hlg = hdr_eotf == HISTB_VDP_HDR_HLG;
	unsigned int i;

	gk6323_ghdr_gamut(base, gk6323_ghdr_gamut_709to2020, 6, swap_rb);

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

static void gk6323_vhdr_dcoef(void __iomem *base, void *coef_cpu, dma_addr_t coef_dma,
			      const u32 *tmap_lut, const u32 *smap_lut)
{
	/* Pack dcoef (0x0e4c): 64 x 16-bit TMAP + 32 x 10-bit SMAP (8/row). */
	gk6323_pack_lut128((u8 *)coef_cpu + GK6323_VHDR_DCOEF_OFFSET, tmap_lut,
			   HISTB_VDP_GK6323_LUT_SIZE, 16, 8);
	gk6323_pack_lut128((u8 *)coef_cpu + GK6323_VHDR_DCOEF_OFFSET +
			   GK6323_VHDR_TMAP_BYTES, smap_lut,
			   GK6323_VHDR_SMAP_SIZE, 10, 8);
	writel(lower_32_bits(coef_dma + GK6323_VHDR_DCOEF_OFFSET),
	       base + GK6323_VHDR_DCOEF_ADDR);
}

bool histb_vdp_gk6323_hdr_feedback(void __iomem *base, u8 *coef_cpu, dma_addr_t coef_dma,
				   u8 *bank, u32 *cdf)
{
	u32 knots[HISTB_VDP_GK6323_LUT_SIZE], curve[HISTB_VDP_GK6323_LUT_SIZE];
	size_t off = *bank * HISTB_VDP_GK6323_HDR_COEF_SIZE;
	const __le16 *previous = (const __le16 *)(coef_cpu + off + GK6323_VHDR_DCOEF_OFFSET);

	/* The last submitted bank holds the previous Q8 curve, including after a modeset. */
	gk6323_segment_knots(&gk6323_vhdr_gmm_seg, knots);
	if (!histb_vdp_gk6323_tonemap(cdf, knots, gk6323_vhdr_tmap_pq2sdr, previous, curve))
		return false;

	*bank ^= 1;
	off = *bank * HISTB_VDP_GK6323_HDR_COEF_SIZE;
	gk6323_vhdr_dcoef(base, coef_cpu + off, coef_dma + off, curve, gk6323_vhdr_smap_pq2sdr);
	dma_wmb();
	writel(GK6323_PARAUP_VHDR_DCOEF, base + GK6323_VID_PARAUP);
	return true;
}

static u32 gk6323_program_vhdr_tonemap(void __iomem *base, void *coef_cpu,
				       dma_addr_t coef_dma,
				       enum histb_vdp_vhdr_mode mode)
{
	/* Stock g_tm_m3_luma_cal_2020 (Q12 BT.2020 luma weights). */
	static const u16 luma_coef[3] = { 1076, 2777, 243 };
	const struct gk6323_lut_segments *t = &gk6323_vhdr_gmm_seg;
	const struct gk6323_lut_segments *s = &gk6323_vhdr_smap_seg;
	u32 smap_linear[GK6323_VHDR_SMAP_SIZE];
	const u32 *degmm_lut, *tmap_lut, *smap_lut, *gmm_lut;
	u32 coef_scale, mix_alpha;
	bool gamut_2020to709;
	unsigned int i;

	switch (mode) {
	case HISTB_VDP_VHDR_HDR10_TO_SDR:
		degmm_lut = gk6323_vhdr_degmm_pq;
		tmap_lut = gk6323_vhdr_tmap_pq2sdr;
		smap_lut = gk6323_vhdr_smap_pq2sdr;
		gmm_lut = gk6323_vhdr_gmm_22;
		coef_scale = 8;
		mix_alpha = 64;
		gamut_2020to709 = true;
		break;
	case HISTB_VDP_VHDR_HLG_TO_SDR:
		degmm_lut = gk6323_vhdr_degmm_hlg;
		tmap_lut = gk6323_vhdr_tmap_hlg2sdr;
		smap_lut = gk6323_vhdr_smap_hlg2sdr;
		gmm_lut = gk6323_vhdr_gmm_22;
		coef_scale = 15;
		mix_alpha = BIT(8);
		gamut_2020to709 = true;
		break;
	case HISTB_VDP_VHDR_HLG_TO_PQ:
		for (i = 0; i < GK6323_VHDR_SMAP_SIZE; i++)
			smap_linear[i] = 256U;
		degmm_lut = gk6323_vhdr_degmm_hlg;
		tmap_lut = gk6323_vhdr_tmap_hlg2pq;
		smap_lut = smap_linear;
		gmm_lut = gk6323_vhdr_gmm_pq1250;
		coef_scale = 15;
		mix_alpha = 0;
		gamut_2020to709 = false;
		break;
	case HISTB_VDP_VHDR_PQ_TO_HLG:
		for (i = 0; i < GK6323_VHDR_SMAP_SIZE; i++)
			smap_linear[i] = 256U;
		degmm_lut = gk6323_vhdr_degmm_pq;
		tmap_lut = gk6323_vhdr_tmap_pq2hlg;
		smap_lut = smap_linear;
		gmm_lut = gk6323_vhdr_gmm_hlg;
		coef_scale = 8;
		mix_alpha = 0;
		gamut_2020to709 = false;
		break;
	default:
		return 0;
	}

	/* Pack scoef (0x0e54): 64 x 21-bit degamma + 64 x 12-bit gamma. */
	gk6323_pack_lut128(coef_cpu, degmm_lut, HISTB_VDP_GK6323_LUT_SIZE, 21, 6);
	gk6323_pack_lut128((u8 *)coef_cpu + GK6323_VHDR_DEGMM_BYTES, gmm_lut,
			   HISTB_VDP_GK6323_LUT_SIZE, 12, 10);
	gk6323_program_vhdr_segments(base);
	writel(lower_32_bits(coef_dma), base + GK6323_VHDR_SCOEF_ADDR);

	gk6323_vhdr_dcoef(base, coef_cpu, coef_dma, tmap_lut, smap_lut);

	/* Program TMAP & SMAP 8-segment tables and BT.2020 luma/scale regs. */
	writel(gk6323_pack4(&t->step[0]), base + GK6323_VHDR_TMAP_STEP0);
	writel(gk6323_pack4(&t->step[4]), base + GK6323_VHDR_TMAP_STEP1);
	for (i = 0; i < 8; i++)
		writel(t->pos[i], base + GK6323_VHDR_TMAP_POS(i));
	writel(gk6323_pack4(&t->num[0]), base + GK6323_VHDR_TMAP_NUM0);
	writel(gk6323_pack4(&t->num[4]), base + GK6323_VHDR_TMAP_NUM1);

	writel(gk6323_pack4(&s->step[0]), base + GK6323_VHDR_SMAP_STEP0);
	writel(gk6323_pack4(&s->step[4]), base + GK6323_VHDR_SMAP_STEP1);
	for (i = 0; i < 8; i++)
		writel(s->pos[i], base + GK6323_VHDR_SMAP_POS(i));
	writel(gk6323_pack4(&s->num[0]), base + GK6323_VHDR_SMAP_NUM0);
	writel(gk6323_pack4(&s->num[4]), base + GK6323_VHDR_SMAP_NUM1);

	for (i = 0; i < ARRAY_SIZE(luma_coef); i++)
		writel(luma_coef[i], base + GK6323_VHDR_TMAP_LUMA_COEF(i));
	/* Stock vdp_gkhdr_v_set_vtmap masks 12 to 3 bits (8 + 4 = Q12). */
	writel(4, base + GK6323_VHDR_TMAP_LUMA_SCALE);
	writel(coef_scale, base + GK6323_VHDR_TMAP_COEF_SCALE);
	writel(0, base + GK6323_VHDR_TMAP_CLIP_MIN);
	writel(0x1fffff, base + GK6323_VHDR_TMAP_CLIP_MAX);
	for (i = 0; i < 3; i++)
		writel(0, base + GK6323_VHDR_TMAP_OUT_DC(i));
	writel(mix_alpha, base + GK6323_VHDR_TMAP_MIX_ALPHA);

	if (gamut_2020to709) {
		for (i = 0; i < ARRAY_SIZE(gk6323_vhdr_gamut_2020to709); i++)
			writel((u16)gk6323_vhdr_gamut_2020to709[i],
			       base + GK6323_VHDR_GAMUT_COEF + i * 4);
		writel(6, base + GK6323_VHDR_GAMUT_SCALE);
		for (i = 0; i < 6; i++)
			writel(0, base + GK6323_VHDR_GAMUT_DC + i * 4);
		writel(0, base + GK6323_VHDR_GAMUT_MIN);
		writel(0x1fffff, base + GK6323_VHDR_GAMUT_MAX);
		writel(BIT(0), base + GK6323_VHDR_GAMUT_CTRL);
	} else {
		writel(0, base + GK6323_VHDR_GAMUT_CTRL);
	}

	/* Stock VHDR dither: 12->10-bit rounded dither, RGB output (R2Y off). */
	writel(0xffff0000, base + GK6323_VHDR_DITHER_THR);
	for (i = 0; i < 4; i++) {
		writel(0xffff, base + GK6323_VHDR_DITHER_SED0(i));
		writel(0x7f8dcf00, base + GK6323_VHDR_DITHER_SED1(i));
	}
	writel(BIT(5) | BIT(4) | BIT(3), base + GK6323_VHDR_DITHER_CTRL);
	writel(0, base + GK6323_VHDR_R2Y_CTRL);

	writel(BIT(0), base + GK6323_VHDR_DEGMM_CTRL);
	writel(BIT(0), base + GK6323_VHDR_TMAP_CTRL);
	writel(BIT(0), base + GK6323_VHDR_GMM_CTRL);
	/* BIT(1) gamut_bind: apply TMAP in BT.2020 before 2020->709 gamut. */
	writel(BIT(0) | BIT(1) | BIT(2), base + GK6323_VHDR_CTRL);
	writel((readl(base + GK6323_V0_CSC_CTRL) & ~(BIT(6) | BIT(7))) | BIT(6),
	       base + GK6323_V0_CSC_CTRL);

	return GK6323_PARAUP_VHDR_SCOEF | GK6323_PARAUP_VHDR_DCOEF;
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

u8 histb_vdp_gk6323_color_setup(void __iomem *base, void *coef_cpu,
				dma_addr_t coef_dma,
				const struct drm_crtc_state *crtc_state,
				u8 video_visible, bool cvbs,
				enum histb_vdp_hdr_eotf hdr_eotf,
				enum histb_vdp_vhdr_mode vhdr_mode,
				bool gfx_sdr_to_hdr, bool swap_rb, bool latch)
{
	const struct drm_property_blob *degamma = crtc_state->degamma_lut;
	const struct drm_property_blob *ctm_blob = crtc_state->ctm;
	const struct drm_property_blob *gamma = crtc_state->gamma_lut;
	u32 lut_vals[HISTB_VDP_GK6323_LUT_SIZE];
	s16 gamut[9];
	u32 scale, paraup = 0;
	u8 vhdr_mask = 0;
	unsigned int i;
	bool color_mgmt = degamma || ctm_blob || gamma;
	bool vhdr_tonemap = !cvbs && vhdr_mode != HISTB_VDP_VHDR_OFF &&
			    (video_visible & BIT(0));
	bool sdr_to_hdr = !cvbs && gfx_sdr_to_hdr &&
			  hdr_eotf != HISTB_VDP_HDR_NONE;

	if (!color_mgmt && !vhdr_tonemap && !sdr_to_hdr && !swap_rb) {
		gk6323_disable_vhdr(base);
		gk6323_disable_ghdr(base);
		if (latch) {
			writel(1, base + GK6323_GP0_UPD);
			if (video_visible || !cvbs)
				writel(1, base + GK6323_VP0_UPD);
		}
		return 0;
	}

	memset(coef_cpu, 0, HISTB_VDP_GK6323_HDR_COEF_SIZE);

	if (vhdr_tonemap) {
		paraup |= gk6323_program_vhdr_tonemap(base, coef_cpu, coef_dma,
						      vhdr_mode);
		vhdr_mask = BIT(0);
	} else if (color_mgmt) {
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
		vhdr_mask = video_visible;
	} else {
		gk6323_disable_vhdr(base);
	}

	if (sdr_to_hdr) {
		paraup |= gk6323_program_ghdr_sdr_to_hdr(base, coef_cpu,
							 coef_dma, hdr_eotf, swap_rb);
	} else if (color_mgmt || swap_rb) {
		static const s16 identity[9] = { 16384, 0, 0, 0, 16384, 0, 0, 0, 16384 };

		if (ctm_blob)
			gk6323_ghdr_gamut(base, gamut, scale, swap_rb);
		else if (swap_rb)
			gk6323_ghdr_gamut(base, identity, 6, true);
		else
			writel(0, base + GK6323_GHDR_GAMUT_CTRL);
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
		/* The fixed sRGB EOTF is reserved for SDR-to-HDR conversion. */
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
	if (latch) {
		writel(1, base + GK6323_GP0_UPD);
		if (video_visible || !cvbs)
			writel(1, base + GK6323_VP0_UPD);
	}
	return vhdr_mask;
}
