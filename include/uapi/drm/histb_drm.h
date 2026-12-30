/* SPDX-License-Identifier: MIT */
/*
 * Copyright (c) 2026 HiSTB DRM contributors
 */
#ifndef _UAPI_HISTB_DRM_H_
#define _UAPI_HISTB_DRM_H_

#include "drm_fourcc.h"

/*
 * PROJECT-LOCAL EXPERIMENTAL namespace, NOT an upstream-assigned DRM vendor ID.
 * Do not exchange this modifier outside matching HiSTB kernel/userspace builds.
 * Formal upstream registration is required before publishing a stable ABI; a
 * future registered namespace must be negotiated as a distinct modifier.
 */
#define DRM_FORMAT_MOD_VENDOR_HISTB 0x7e

/*
 * Uncompressed Hi3798CV200 VDH HEVC Main10 reconstruction surface, consumed
 * directly by VDP V0 SP_TILE_64 (ifmt 7, data_width 1). This is NOT linear
 * NV15 or P010, NOT the older SP_TILE format, and NOT compressed tile data.
 *
 * Canonical pair: DRM_FORMAT_YUV420_10BIT / DRM_FORMAT_MOD_HISTB_VDH_10BIT.
 * Exactly ONE memory plane and ONE DMA object, with offset[0] == 0. Chroma is
 * interleaved Cr,Cb (VDH order; VDP uv_order = 0). Each component is split
 * into its high eight and low two bits, in the CV200 VDH tile ordering
 * (64-byte high-eight tile rows; separate two-bit tile rows encode four
 * adjacent samples per byte). Both portions retain VDH ordering, not rows.
 *
 * AddFB2 width/height MUST be the full VDH CODED dimensions, not the visible
 * rectangle or a cropped AVFrame height. Consumers must obtain coded geometry
 * from the producer; it cannot be recovered from a DMA object's total size
 * (decoder tail guards may follow the surface). Visible geometry/crop belongs
 * in the plane source rectangle. Never infer coded height from visible height,
 * even when their difference is small: crossing a 64-line boundary changes all
 * subsequent regions. A consumer without exact coded geometry must reject.
 *
 * Let S = ALIGN(coded_width, 256), H = ALIGN(coded_height, 64). pitch[0] is S,
 * in BYTES of the high-eight region per logical row (not 10-bit packed pitch).
 * All offsets below are bytes from the single object's start:
 *
 *   high-eight Y:     offset 0,          size S * H
 *   high-eight CrCb:  offset S * H,      size S * H / 2
 *   low-two Y:        offset S * H * 3/2,size (S / 4) * H
 *   low-two CrCb:     offset S * H * 7/4,size (S / 4) * H / 2
 *
 * Minimum object size is S * H * 15/8. A producer may append a tail guard;
 * it does not change region offsets. All four region addresses must be
 * 64-byte aligned and the complete surface must fit the 32-bit DMA aperture.
 * No auxiliary memory planes, headers, compression metadata or second object.
 *
 * Current KMS implementation: CV200 V0 only, progressive 2D, even coded
 * dimensions; even source width/height/y and source x a multiple of 64 pixels.
 * No rotation/reflection. Tile crop registers select the source rectangle;
 * region base addresses never incorporate a linear source-x/source-y offset.
 * V1, graphics and MV310 cannot consume this pair. Explicit
 * DRM_MODE_FB_MODIFIERS is mandatory; implicit/LINEAR YUV420_10BIT is invalid.
 */
#define DRM_FORMAT_MOD_HISTB_VDH_10BIT fourcc_mod_code(HISTB, 1)

/*
 * Uncompressed GK6323 VDH HT10 reconstruction for V0. Use the same
 * DRM_FORMAT_YUV420_10BIT fourcc, single object, coded geometry, plane
 * offsets and crop rules as above. The whole buffer must be directly
 * addressable below 2 GiB. The pitch differs from CV200. A width exactly
 * divisible by 256 keeps its width in bytes. Otherwise round upwards
 * to an odd multiple of 256 (e.g. 1920 -> 2304, 3840 -> 3840).
 *
 * In each high-eight region, tiles run left to right with 64 samples
 * per row and R rows (16 luma, 8 interleaved CrCb). In tile column t,
 * logical row r within the tile maps to r XOR ((4 * t) % R).
 * Each low region uses 64-sample by 2-row tiles, 16 bytes per row,
 * four samples per byte in increasing order from the least significant
 * pair of bits. Tile columns include pitch padding in all four regions.
 */
#define DRM_FORMAT_MOD_HISTB_GK6323_10BIT fourcc_mod_code(HISTB, 2)

/*
 * GK6323 G0/G1 read sub-byte indices from the low bits first.
 * C1, C2 and C4 use this explicit modifier. C8 uses LINEAR.
 */
#define DRM_FORMAT_MOD_HISTB_GK6323_CLUT_LSB fourcc_mod_code(HISTB, 3)

/*
 * GK6323 per-pixel alpha followed by the palette index in the low bits.
 * C4 uses one byte per pixel (A4:C4), C8 one little-endian word (A8:C8).
 */
#define DRM_FORMAT_MOD_HISTB_GK6323_CLUT_ALPHA fourcc_mod_code(HISTB, 4)

/*
 * The CRTC GK6323_CLUT blob holds 256 native-endian 0xAARRGGBB entries
 * shared by G0 and G1. Indexed scanout requires a palette.
 */
#define DRM_HISTB_CLUT_ENTRIES 256

/*
 * GK6323_COLORKEY takes a drm_histb_colorkey blob. ID zero disables keying.
 * Each field ending in _rgb is 0x00RRGGBB. The key makes a pixel transparent
 * when all masked components lie in their inclusive intervals. OUTSIDE keys
 * pixels where each component is <= its minimum or >= its maximum.
 */
#define DRM_HISTB_COLORKEY_OUTSIDE (1U << 0)

struct drm_histb_colorkey {
	__u32 min_rgb;
	__u32 max_rgb;
	__u32 mask_rgb;
	__u32 flags;
};

#endif /* _UAPI_HISTB_DRM_H_ */
