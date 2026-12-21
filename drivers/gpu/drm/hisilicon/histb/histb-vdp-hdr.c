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
#define GK6323_GHDR_GMM_COEF_ADDR	0x0e7c
#define GK6323_VID_PARAUP		0x0f00
#define GK6323_PARAUP_VHDR_SCOEF	BIT(10)
#define GK6323_PARAUP_GHDR_GMM		BIT(15)
#define GK6323_VP0_UPD			0x4004
#define GK6323_GP0_CTRL			0x6800
#define GK6323_GP0_UPD			0x6804
#define GK6323_GP0_ORDER_MASK		GENMASK(24, 17)
#define GK6323_GP0_ORDER_NULL		(BIT(22) | BIT(20) | BIT(19) | BIT(17))
#define GK6323_GP0_ORDER_CSC		(BIT(24) | BIT(22) | BIT(21) | BIT(17))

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
#define GK6323_GHDR_GMM_CTRL		0xd300
#define GK6323_GHDR_GMM_STEP0		0xd30c
#define GK6323_GHDR_GMM_STEP1		0xd310
#define GK6323_GHDR_GMM_POS(n)		(0xd314 + (n) * 4)
#define GK6323_GHDR_GMM_NUM0		0xd324
#define GK6323_GHDR_GMM_NUM1		0xd328
#define GK6323_GHDR_DITHER_CTRL		0xd400

#define GK6323_VHDR_DEGMM_BYTES		(11U * 16U)
#define GK6323_GHDR_GMM_OFFSET		0x140U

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

static void gk6323_build_lut(const struct drm_property_blob *blob, u32 *out,
			     unsigned int out_bits)
{
	const struct drm_color_lut *lut = blob ? blob->data : NULL;
	unsigned int len = blob ? drm_color_lut_size(blob) : 0;
	u32 max_val = GENMASK(out_bits - 1, 0);
	unsigned int i;

	for (i = 0; i < HISTB_VDP_GK6323_LUT_SIZE; i++) {
		u32 sample;

		if (lut && len) {
			unsigned int idx = len == HISTB_VDP_GK6323_LUT_SIZE ?
				i : (i * (len - 1)) / (HISTB_VDP_GK6323_LUT_SIZE - 1);

			sample = gk6323_lut_luma16(&lut[idx]);
			if (out_bits > 16)
				out[i] = (sample << (out_bits - 16)) |
					 (sample >> (32 - out_bits));
			else
				out[i] = sample >> (16 - out_bits);
		} else {
			out[i] = DIV_ROUND_CLOSEST_ULL((u64)i * max_val,
						       HISTB_VDP_GK6323_LUT_SIZE - 1);
		}
	}
}

static void gk6323_program_vhdr_segments(void __iomem *base)
{
	static const u32 num0 = 8U | (16U << 8) | (24U << 16) | (32U << 24);
	static const u32 num1 = 40U | (48U << 8) | (56U << 16) | (63U << 24);
	static const u16 degmm_pos[8] = {
		128, 256, 384, 512, 640, 768, 896, 1023,
	};
	static const u32 gmm_pos[8] = {
		262144, 524288, 786432, 1048576,
		1310720, 1572864, 1835008, 2097151,
	};
	unsigned int i;

	/* VHDR Degamma: 10-bit input [0..1023], 8 uniform segments, step=2^4. */
	writel(0x04040404, base + GK6323_VHDR_DEGMM_STEP0);
	writel(0x04040404, base + GK6323_VHDR_DEGMM_STEP1);
	for (i = 0; i < 4; i++)
		writel(degmm_pos[i * 2] | ((u32)degmm_pos[i * 2 + 1] << 16),
		       base + GK6323_VHDR_DEGMM_POS(i));
	writel(num0, base + GK6323_VHDR_DEGMM_NUM0);
	writel(num1, base + GK6323_VHDR_DEGMM_NUM1);

	/* VHDR Gamma: 21-bit input [0..2097151], 8 uniform segments, step=2^15. */
	writel(0x0f0f0f0f, base + GK6323_VHDR_GMM_STEP0);
	writel(0x0f0f0f0f, base + GK6323_VHDR_GMM_STEP1);
	for (i = 0; i < 8; i++)
		writel(gmm_pos[i], base + GK6323_VHDR_GMM_POS(i));
	writel(num0, base + GK6323_VHDR_GMM_NUM0);
	writel(num1, base + GK6323_VHDR_GMM_NUM1);
}

static void gk6323_program_ghdr_segments(void __iomem *base)
{
	static const u32 num0 = 8U | (16U << 8) | (24U << 16) | (32U << 24);
	static const u32 num1 = 40U | (48U << 8) | (56U << 16) | (63U << 24);
	static const u16 gmm_pos[8] = {
		8192, 16384, 24576, 32768, 40960, 49152, 57344, 65535,
	};
	unsigned int i;

	/* GHDR Gamma: 16-bit input [0..65535], 8 uniform segments, step=2^10. */
	writel(0x0a0a0a0a, base + GK6323_GHDR_GMM_STEP0);
	writel(0x0a0a0a0a, base + GK6323_GHDR_GMM_STEP1);
	for (i = 0; i < 4; i++)
		writel(gmm_pos[i * 2] | ((u32)gmm_pos[i * 2 + 1] << 16),
		       base + GK6323_GHDR_GMM_POS(i));
	writel(num0, base + GK6323_GHDR_GMM_NUM0);
	writel(num1, base + GK6323_GHDR_GMM_NUM1);
}

bool histb_vdp_gk6323_color_setup(void __iomem *base, void *coef_cpu,
				  dma_addr_t coef_dma,
				  const struct drm_crtc_state *crtc_state,
				  u8 video_visible, bool cvbs)
{
	const struct drm_property_blob *degamma = crtc_state->degamma_lut;
	const struct drm_property_blob *ctm_blob = crtc_state->ctm;
	const struct drm_property_blob *gamma = crtc_state->gamma_lut;
	u32 lut_vals[HISTB_VDP_GK6323_LUT_SIZE];
	s16 gamut[9];
	u32 scale, gp0, paraup = 0;
	unsigned int i;
	bool active = degamma || ctm_blob || gamma;

	if (!active) {
		writel(0, base + GK6323_VHDR_CTRL);
		writel(0, base + GK6323_VHDR_DEGMM_CTRL);
		writel(0, base + GK6323_VHDR_GAMUT_CTRL);
		writel(0, base + GK6323_VHDR_TMAP_CTRL);
		writel(0, base + GK6323_VHDR_GMM_CTRL);
		writel(0, base + GK6323_VHDR_DITHER_CTRL);
		writel(0, base + GK6323_VHDR_R2Y_CTRL);
		writel(readl(base + GK6323_V0_CSC_CTRL) & ~(BIT(6) | BIT(7)),
		       base + GK6323_V0_CSC_CTRL);
		writel(0, base + GK6323_GHDR_CTRL);
		writel(0, base + GK6323_GHDR_GAMUT_CTRL);
		writel(0, base + GK6323_GHDR_TMAP_CTRL);
		writel(0, base + GK6323_GHDR_GMM_CTRL);
		writel(0, base + GK6323_GHDR_DITHER_CTRL);
		if (!cvbs) {
			gp0 = readl(base + GK6323_GP0_CTRL);
			gp0 = (gp0 & ~GK6323_GP0_ORDER_MASK) |
			      GK6323_GP0_ORDER_NULL;
			writel(gp0, base + GK6323_GP0_CTRL);
		}
		writel(1, base + GK6323_GP0_UPD);
		if (video_visible)
			writel(1, base + GK6323_VP0_UPD);
		return false;
	}

	if (ctm_blob) {
		gk6323_ctm_to_gamut(ctm_blob->data, gamut, &scale);
		for (i = 0; i < 9; i++) {
			writel((u16)gamut[i], base + GK6323_VHDR_GAMUT_COEF + i * 4);
			writel((u16)gamut[i], base + GK6323_GHDR_GAMUT_COEF + i * 4);
		}
		writel(scale, base + GK6323_VHDR_GAMUT_SCALE);
		for (i = 0; i < 6; i++)
			writel(0, base + GK6323_VHDR_GAMUT_DC + i * 4);
		writel(0, base + GK6323_VHDR_GAMUT_MIN);
		writel(0x1fffff, base + GK6323_VHDR_GAMUT_MAX);
		writel(BIT(0), base + GK6323_VHDR_GAMUT_CTRL);

		writel(scale, base + GK6323_GHDR_GAMUT_SCALE);
		writel(0, base + GK6323_GHDR_GAMUT_MIN);
		writel(0xffff, base + GK6323_GHDR_GAMUT_MAX);
		writel(BIT(0), base + GK6323_GHDR_GAMUT_CTRL);
	} else {
		writel(0, base + GK6323_VHDR_GAMUT_CTRL);
		writel(0, base + GK6323_GHDR_GAMUT_CTRL);
	}

	memset(coef_cpu, 0, HISTB_VDP_GK6323_HDR_COEF_SIZE);
	if (degamma || gamma) {
		gk6323_build_lut(degamma, lut_vals, 21);
		gk6323_pack_lut128(coef_cpu, lut_vals,
				   HISTB_VDP_GK6323_LUT_SIZE, 21, 6);
		gk6323_build_lut(gamma, lut_vals, 12);
		gk6323_pack_lut128((u8 *)coef_cpu + GK6323_VHDR_DEGMM_BYTES,
				   lut_vals, HISTB_VDP_GK6323_LUT_SIZE, 12, 10);
		gk6323_program_vhdr_segments(base);
		writel(lower_32_bits(coef_dma), base + GK6323_VHDR_SCOEF_ADDR);
		paraup |= GK6323_PARAUP_VHDR_SCOEF;
	}
	/*
	 * VHDR_DEGMM expands 10-bit input to 21-bit linear and VHDR_GMM maps
	 * 21-bit linear back to 12-bit. Enable both whenever either LUT is
	 * active (using the identity curve already generated for a NULL side).
	 * Note: GK6323 VHDR/GHDR LUT hardware is 1D shared-luma.
	 */
	writel((degamma || gamma) ? BIT(0) : 0, base + GK6323_VHDR_DEGMM_CTRL);
	writel(0, base + GK6323_VHDR_TMAP_CTRL);
	writel((degamma || gamma) ? BIT(0) : 0, base + GK6323_VHDR_GMM_CTRL);
	writel(0, base + GK6323_VHDR_DITHER_CTRL);
	writel(0, base + GK6323_VHDR_R2Y_CTRL);
	writel(BIT(0) | BIT(2), base + GK6323_VHDR_CTRL);
	writel((readl(base + GK6323_V0_CSC_CTRL) & ~(BIT(6) | BIT(7))) |
	       ((u32)video_visible << 6), base + GK6323_V0_CSC_CTRL);

	if (gamma) {
		gk6323_build_lut(gamma, lut_vals, 12);
		gk6323_pack_lut128((u8 *)coef_cpu + GK6323_GHDR_GMM_OFFSET,
				   lut_vals, HISTB_VDP_GK6323_LUT_SIZE, 12, 10);
		gk6323_program_ghdr_segments(base);
		writel(lower_32_bits(coef_dma + GK6323_GHDR_GMM_OFFSET),
		       base + GK6323_GHDR_GMM_COEF_ADDR);
		paraup |= GK6323_PARAUP_GHDR_GMM;
	}
	/*
	 * GHDR has no programmable degamma LUT (BIT(1) enables a fixed-function
	 * sRGB EOTF), so leave degmm_en clear for arbitrary userspace DEGAMMA_LUT.
	 */
	writel(0, base + GK6323_GHDR_TMAP_CTRL);
	writel(gamma ? BIT(0) : 0, base + GK6323_GHDR_GMM_CTRL);
	writel(0, base + GK6323_GHDR_DITHER_CTRL);
	writel(BIT(0) | BIT(2), base + GK6323_GHDR_CTRL);

	if (!cvbs) {
		gp0 = readl(base + GK6323_GP0_CTRL);
		gp0 = (gp0 & ~GK6323_GP0_ORDER_MASK) | GK6323_GP0_ORDER_CSC;
		writel(gp0, base + GK6323_GP0_CTRL);
	}

	dma_wmb();
	if (paraup)
		writel(paraup, base + GK6323_VID_PARAUP);
	writel(1, base + GK6323_GP0_UPD);
	if (video_visible)
		writel(1, base + GK6323_VP0_UPD);
	return true;
}
