/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_VDP_AR_GB_H__
#define __HISTB_VDP_AR_GB_H__

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/types.h>

#define HISTB_G0_AR_GB_READ_CTRL		0x8a00
#define HISTB_G0_AR_GB_ADDR_MAP_EN	BIT(13)
#define HISTB_G0_AR_GB_SMMU_BYPASS	0x8a20
#define HISTB_G0_AR_GB_BYPASS_MASK	GENMASK(3, 0)
#define HISTB_G0_AR_GB_SRC_INFO		0x8a40
#define HISTB_G0_AR_GB_IFMT		GENMASK(7, 0)
#define HISTB_G0_AR_GB_ARGB8888		0x68
#define HISTB_G0_AR_GB_DCMP_TYPE		GENMASK(21, 20)
#define HISTB_G0_AR_GB_AR_PAYLOAD_H	0x8a50
#define HISTB_G0_AR_GB_STRIDE		0x8a60
#define HISTB_G0_AR_GB_GB_PAYLOAD_H	0x8a70
#define HISTB_G0_AR_GB_AR_HEADER_H	0x8a80
#define HISTB_G0_AR_GB_HEAD_STRIDE	0x8a88
#define HISTB_G0_AR_GB_GB_HEADER_H	0x8a90

struct histb_g0_ar_gb_layout {
	u32 pitch;
	u32 header_bytes;
	u32 payload_bytes;
	u32 total_bytes;
};

struct histb_g0_ar_gb_surface {
	u32 ar_header;
	u32 ar_payload;
	u32 gb_header;
	u32 gb_payload;
	u32 pitch;
};

static inline bool
histb_g0_ar_gb_layout(u32 width, u32 height, struct histb_g0_ar_gb_layout *layout)
{
	u32 pitch, header, payload;

	if (width < 32 || width > 1920 || (width & 1) ||
	    height < 32 || height > 1080)
		return false;

	/* Each stream uses the first odd multiple of 256 that fits its row. */
	pitch = ((width * 2 + 255) & ~511U) + 256;
	header = ALIGN(height * 16, 256);
	payload = pitch * height;
	*layout = (struct histb_g0_ar_gb_layout) {
		.pitch = pitch,
		.header_bytes = header,
		.payload_bytes = payload,
		.total_bytes = 2 * (header + payload),
	};

	return true;
}

static inline bool
histb_g0_ar_gb_resolve(u32 width, u32 height, u64 base, u64 buffer_bytes,
		       struct histb_g0_ar_gb_surface *surface)
{
	struct histb_g0_ar_gb_layout layout;
	u64 gb_header, gb_payload;

	if (!histb_g0_ar_gb_layout(width, height, &layout) ||
	    buffer_bytes < layout.total_bytes || !base ||
	    !IS_ALIGNED(base, 256) || base > U32_MAX - (layout.total_bytes - 1))
		return false;

	gb_header = base + layout.header_bytes + layout.payload_bytes;
	gb_payload = gb_header + layout.header_bytes;
	/* Bound the entire 4-stream surface strictly within the 2 GiB physical aperture. */
	if (gb_payload > S32_MAX || base + layout.total_bytes > 0x80000000ULL)
		return false;

	*surface = (struct histb_g0_ar_gb_surface) {
		.ar_header = base,
		.ar_payload = base + layout.header_bytes,
		.gb_header = gb_header,
		.gb_payload = gb_payload,
		.pitch = layout.pitch,
	};

	return true;
}

static inline void
histb_g0_ar_gb_write_address(void __iomem *base, u32 reg, u32 address)
{
	writel(0, base + reg);
	writel(address, base + reg + sizeof(u32));
}

/* Stage the G0 fetch fields before the caller latches G0 and GP0. */
static inline void
histb_g0_ar_gb_program(void __iomem *base,
		       const struct histb_g0_ar_gb_surface *surface)
{
	u32 stride = surface->pitch / 16;
	u32 val;

	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_AR_PAYLOAD_H, surface->ar_payload);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_GB_PAYLOAD_H, surface->gb_payload);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_AR_HEADER_H, surface->ar_header);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_GB_HEADER_H, surface->gb_header);
	writel(stride | (stride << 16), base + HISTB_G0_AR_GB_STRIDE);
	writel(0x00010001, base + HISTB_G0_AR_GB_HEAD_STRIDE);

	val = readl(base + HISTB_G0_AR_GB_SMMU_BYPASS);
	writel(val | HISTB_G0_AR_GB_BYPASS_MASK, base + HISTB_G0_AR_GB_SMMU_BYPASS);
	val = readl(base + HISTB_G0_AR_GB_READ_CTRL);
	writel(val | HISTB_G0_AR_GB_ADDR_MAP_EN, base + HISTB_G0_AR_GB_READ_CTRL);
	val = readl(base + HISTB_G0_AR_GB_SRC_INFO);
	val &= ~(HISTB_G0_AR_GB_IFMT | HISTB_G0_AR_GB_DCMP_TYPE);
	val |= FIELD_PREP(HISTB_G0_AR_GB_IFMT, HISTB_G0_AR_GB_ARGB8888) |
	       FIELD_PREP(HISTB_G0_AR_GB_DCMP_TYPE, 1);
	writel(val, base + HISTB_G0_AR_GB_SRC_INFO);
}

/* Restore the Linux linear fetch policy and leave format selection to the caller. */
static inline void
histb_g0_ar_gb_restore_linear(void __iomem *base, u32 address, u32 pitch)
{
	u32 val;

	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_AR_PAYLOAD_H, address);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_GB_PAYLOAD_H, 0);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_AR_HEADER_H, 0);
	histb_g0_ar_gb_write_address(base, HISTB_G0_AR_GB_GB_HEADER_H, 0);
	writel(pitch / 16, base + HISTB_G0_AR_GB_STRIDE);
	writel(1, base + HISTB_G0_AR_GB_HEAD_STRIDE);

	val = readl(base + HISTB_G0_AR_GB_SMMU_BYPASS);
	writel(val | HISTB_G0_AR_GB_BYPASS_MASK, base + HISTB_G0_AR_GB_SMMU_BYPASS);
	writel(1, base + HISTB_G0_AR_GB_READ_CTRL);
	val = readl(base + HISTB_G0_AR_GB_SRC_INFO);
	writel(val & ~HISTB_G0_AR_GB_DCMP_TYPE, base + HISTB_G0_AR_GB_SRC_INFO);
}

#endif
