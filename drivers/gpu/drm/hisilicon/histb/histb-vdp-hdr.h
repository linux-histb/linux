/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_VDP_HDR_H__
#define __HISTB_VDP_HDR_H__

#include <linux/io.h>
#include <linux/types.h>

struct drm_crtc_state;

#define HISTB_VDP_GK6323_LUT_SIZE	64U
/*
 * 288 B VHDR scoef (0x000: 176 B degamma + 112 B gamma) + pad +
 * 112 B GHDR gamma (0x140) + pad + 64 B GHDR TMAP (0x1c0) +
 * 192 B VHDR dcoef (0x200: 128 B TMAP + 64 B SMAP).
 */
#define HISTB_VDP_GK6323_HDR_COEF_SIZE	768U

enum histb_vdp_hdr_eotf {
	HISTB_VDP_HDR_NONE = 0,
	HISTB_VDP_HDR_PQ,
	HISTB_VDP_HDR_HLG,
};

enum histb_vdp_vhdr_mode {
	HISTB_VDP_VHDR_OFF = 0,
	HISTB_VDP_VHDR_HDR10_TO_SDR,
	HISTB_VDP_VHDR_HLG_TO_SDR,
	HISTB_VDP_VHDR_HLG_TO_PQ,
	HISTB_VDP_VHDR_PQ_TO_HLG,
};

/*
 * CV200 linear 10-bit SP420 is NV15, not P010 and not tiled high8/low2.
 * Pitches are bytes; each group of four samples occupies five bytes.
 * For P010 import, allocate/reuse a DMA shadow outside these helpers, then
 * convert Y (height rows) and interleaved CbCr (height / 2 rows) separately.
 * Destination pitch >= DIV_ROUND_UP(width, 4) * 5, source pitch >= width * 2.
 * Width must be even; allocation/object bounds and overflow are caller checks.
 * A partial final group is padded with zero samples, never read past width.
 * Only the ten significant P010 bits are packed; this is not tone mapping.
 * No DMA ownership, mapping, allocation, cache sync or register update here.
 */
void histb_vdp_cv200_p010_to_nv15(u8 *dst, u32 dst_pitch,
			       const u8 *src, u32 src_pitch,
			       u32 width, u32 rows);

/*
 * Convert nonlinear BT.2020 non-constant-luminance limited YCbCr to full RGB.
 * PQ/HLG remain PQ/HLG: no EOTF/OETF, gamut conversion or tone mapping.
 * Call after the normal CV200 V0 identity-chain setup; that setup must bypass
 * VDM gamma/degamma/norm, GDM and CVM tone mapping and leave RGB output unclipped
 * (DHD HDMI clip 0..1023). The parent owns HDR_UPD and the plane/CRTC latch.
 * Restrict HDR composition to already-HDR video: SDR graphics cannot be mixed
 * into this nonlinear RGB domain without their own real GDM conversion.
 * To restore SDR, run the existing SDR identity-chain and SDR CSC programming;
 * never retain this BT.2020 matrix for BT.601/709 frames.
 */
void histb_vdp_cv200_hdr_bt2020_csc(void __iomem *base);

bool histb_vdp_gk6323_tonemap(u32 *cdf, const u32 *knots, const u32 *base,
			      const __le16 *previous, u32 *curve);
bool histb_vdp_gk6323_hdr_feedback(void __iomem *base, u8 *coef_cpu, dma_addr_t coef_dma,
				   u8 *bank, u32 *cdf);

/*
 * Program GK6323 VHDR (0xb100..0xb748) and GHDR (0xd000..0xd424) hardware
 * pipelines from DRM CRTC color management (DEGAMMA_LUT, CTM, GAMMA_LUT),
 * V0 HDR10/HLG tone-mapping/conversion (vhdr_mode, via 0x0e4c dcoef + 0x0e54
 * scoef), and/or SDR-to-HDR graphics conversion (gfx_sdr_to_hdr).
 * Returns the bitmask of video layers (BIT(0)=V0, BIT(1)=V1) routed through
 * VHDR so the caller can program 0xb000[7:6] alongside video layer latches.
 */
u8 histb_vdp_gk6323_color_setup(void __iomem *base, void *coef_cpu,
				dma_addr_t coef_dma,
				const struct drm_crtc_state *crtc_state,
				u8 video_visible, bool cvbs,
				enum histb_vdp_hdr_eotf hdr_eotf,
				enum histb_vdp_vhdr_mode vhdr_mode,
				bool gfx_sdr_to_hdr, bool swap_rb, bool latch);

#endif
