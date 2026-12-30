/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C TDE internal registers, state machine, and cross-unit API.
 */
#ifndef _GK_TDE_INTERNAL_H
#define _GK_TDE_INTERNAL_H

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>

#include "gk-tde-hwc.h"

#define TDE_HEAD		0x04fc
#define TDE_START		0x0500
#define TDE_STATUS		0x0504
#define TDE_ACK			0x0508
#define TDE_LIST_CTRL		0x0514
#define TDE_BUS_CTRL		0x0600
#define TDE_BUSY		0x4000
#define TDE_SMMU		0xf000
#define TDE_SMMU_INTMASK_NS	0xf020
#define TDE_SMMU_INTCLR_NS	0xf02c
#define TDE_SMMU_BYPASS		BIT(0)
#define TDE_INT_DONE		BIT(0)
#define TDE_INT_TIMEOUT		BIT(1)
#define TDE_INT_ERROR		BIT(2)
#define TDE_INT_LIST_DONE	BIT(3)
#define TDE_IRQS		(TDE_INT_DONE | TDE_INT_TIMEOUT | TDE_INT_ERROR)
#define TDE_ALL_IRQS		(TDE_IRQS | TDE_INT_LIST_DONE)
#define TDE_CRG_STATUS		0x174
#define TDE_RESET_OK		BIT(5)

/* Each descriptor mirrors the register image up to the list pointer. */
#define TDE_SRC1		0x000
#define TDE_SRC2		0x040
#define TDE_DST			0x1c0
#define TDE_SCAN_UP		BIT(19)
#define TDE_SCAN_LEFT		BIT(20)
#define TDE_ENABLE		BIT(31)
#define TDE_DIRECT		BIT(29)
#define TDE_FILL		BIT(30)
#define TDE_SRC2_PATTERN	BIT(30)
#define TDE_PATTERN_MAX_WIDTH	256
#define TDE_DST_BYPASS		GENMASK(28, 27)
#define TDE_BYPASS		0x1fc
#define TDE_CSC			0x230
#define TDE_CSC_MUX		0x2b0
#define TDE_HSCALE		0x280
#define TDE_VSCALE		0x28c
#define TDE_ALU			0x300
#define TDE_BLEND1		0x320
#define TDE_BLEND2		0x328
#define TDE_HCOEF		0x490
#define TDE_VCOEF		0x494
#define TDE_INT_EN		0x4f8
#define TDE_COEFF_BANK		256
#define TDE_COEFF_SIZE		(7 * TDE_COEFF_BANK)
#define TDE_MAX_DIM		4096
#define TDE_YUV_MAX_DIM		8192U
#define TDE_NODE_SIZE		0x510
#define TDE_MAX_SLICES		DIV_ROUND_UP(TDE_MAX_DIM, GK_HWC_YUV_STRIPE)
#define TDE_NODE_ALLOC_SIZE	(TDE_MAX_SLICES * TDE_NODE_SIZE)
#define TDE_CLUT_ADDR		0x4a0
#define TDE_CLUT_PALETTE_SIZE	(GK_TDE_CLUT_PALETTE_ENTRIES * sizeof(__le32))
#define TDE_DMA_GUARD		SZ_64K
#define TDE_MAX_DMA		SZ_2G
#define TDE_PIX_FMT_HWC_STACK		v4l2_fourcc('G', 'K', 'C', 'P')
#define TDE_PIX_FMT_HWC_COMPRESSED	v4l2_fourcc('G', 'K', 'C', 'M')
#define TDE_PIX_FMT_HWC_POSITIONED	v4l2_fourcc('G', 'K', 'P', 'L')
#define TDE_PIX_FMT_TDE2D		v4l2_fourcc('G', 'K', '2', 'D')

/* TDE 2D diagnostic sub-mode packet (GK2D, gated by diag_hwc=1). */
#define TDE2D_OP_QUICK_FILL	0
#define TDE2D_OP_SOLID_DRAW	1
#define TDE2D_OP_ALPHA_BLEND	2
#define TDE2D_OP_ROP		3
#define TDE2D_OP_COLORKEY	4
#define TDE2D_OP_COLORIZE	5
#define TDE2D_OP_CLUT		6
#define TDE2D_OP_DEFLICKER	7
#define TDE2D_OP_MB_BLIT	8
#define TDE2D_OP_OVERLAP_COPY	9
#define TDE2D_OP_PATTERN_FILL	10

#define TDE2D_FLAG_CLIP		BIT(0)
#define TDE2D_FLAG_CLIP_OUT	BIT(1)
#define TDE2D_FLAG_ALPHA_ROP	BIT(2)
#define TDE2D_FLAG_SWAP_CHROMA	BIT(3)
#define TDE2D_FLAG_DEFLICKER	BIT(4)
#define TDE2D_FLAG_PATTERN	BIT(5)	/* Repeat SRC2 on blend, ROP, key or colorize */

struct tde_2d_packet {
	__le32 version;		/* 1 */
	__le32 op;
	__le32 flags;
	__le32 dst_stride;	/* 0 = tightly packed capture stride */
	__le32 src1_off;
	__le32 src1_stride;
	__le32 src1_w;
	__le32 src1_h;
	__le32 src2_off;
	__le32 src2_stride;
	__le32 src2_w;
	__le32 src2_h;
	__le32 src2_c_off;	/* chroma or CLUT palette offset */
	__le32 src2_c_stride;	/* chroma stride or CLUT depth (1/2/4/8) */
	__le32 src2_fmt;	/* MB: 0x20..25 packed, 0x30 luma, 0x31..34 semiplanar */
	__le32 color;		/* fill / solid / colorize ARGB */
	__le32 blend1;		/* TDE_BLEND1 (0x320) */
	__le32 blend2;		/* TDE_BLEND2 (0x328) */
	__le32 rop;		/* [3:0]=rgb_rop, [7:4]=alpha_rop */
	__le32 ck_ctrl;		/* [7:0]=comp_modes, [9:8]=hw ck_mode (0=bg, 2=fg pre-ALU, 3=fg post-ALU) */
	__le32 ck_max;
	__le32 ck_min;
	__le32 ck_mask;
	__le32 clip_x;
	__le32 clip_y;
	__le32 clip_w;
	__le32 clip_h;
	__le32 ov_src_x;	/* overlap copy src/dst rect inside dst surface */
	__le32 ov_src_y;
	__le32 ov_dst_x;
	__le32 ov_dst_y;
	__le32 ov_w;
	__le32 ov_h;
	__le32 reserved[3];
};

#define GK_HWC_V5_FLAG_OUT_CLIP		BIT(0)
#define GK_HWC_V5_FLAG_OUT_CLIP_OUTSIDE	BIT(1)

/*
 * Explicit hardware lifecycle state machine serialized by hw_lock:
 *   OFF         -> clocks gated, registers inaccessible
 *   UNINIT      -> needs tde_hw_init(), no DMA in flight (safe to free buffers)
 *   READY       -> initialized and idle, ready for descriptor submission
 *   DMA_RUNNING -> descriptor DMA active on AXI bus
 *   DMA_STUCK   -> reset failed after DMA started; buffers remain pinned
 */
enum gk_tde_hw_state {
	TDE_HW_OFF = 0,
	TDE_HW_UNINIT,
	TDE_HW_READY,
	TDE_HW_DMA_RUNNING,
	TDE_HW_DMA_STUCK,
};

struct gk_tde_dev {
	struct device *dev;
	void __iomem *regs;
	struct regmap *crg;
	struct clk_bulk_data clocks[2];
	struct reset_control *core_reset;
	struct reset_control *smmu_reset;
	int irq;
	/* Serializes video ioctls, both queues and device teardown. */
	struct mutex mutex;
	/* Serializes descriptor writes, engine jobs and system power changes. */
	struct mutex hw_lock;
	struct list_head quarantine;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *workqueue;
	wait_queue_head_t wait;
	atomic_t status;
	u32 irq_mask;
	enum gk_tde_hw_state hw_state;
	bool removing;
	bool system_suspended;
	void *readback;
	dma_addr_t readback_dma;
	size_t readback_size;
	void *bounce;
	dma_addr_t bounce_dma;
	size_t bounce_size;
	__le32 *node;
	dma_addr_t node_dma;
	__le32 *coeff;
	dma_addr_t coeff_dma;
	struct vb2_mem_ops memops;
};

struct gk_tde_yuv_format {
	u32 fourcc;
	u16 control;
	u8 cpp;
	u8 hsub, vsub;		/* zero for single-plane data */
};

struct gk_tde_format {
	u32 fourcc;
	u16 control;
	u8 cpp;
};

const struct gk_tde_format *tde_find_format(u32 fourcc);

struct gk_tde_ctx {
	struct v4l2_fh fh;
	struct gk_tde_dev *tde;
	struct v4l2_pix_format output;
	struct v4l2_pix_format capture;
	struct work_struct work;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *background;
	struct v4l2_ctrl *alpha_threshold;
	struct v4l2_ctrl *filter;
	struct v4l2_ctrl *flip[2];
	bool aborting;
	u32 out_sequence;
	u32 cap_sequence;
};

extern struct platform_driver gk_tde_driver;
extern bool gk_tde_diag_mirror;
extern bool gk_tde_diag_hwc;

static inline bool tde_hw_dma_busy(const struct gk_tde_dev *tde)
{
	return tde->hw_state >= TDE_HW_DMA_RUNNING;
}

static inline bool tde_hw_needs_init(const struct gk_tde_dev *tde)
{
	return tde->hw_state != TDE_HW_READY;
}

/* Contiguous NV formats have the same padding in pixels on both planes. */
static inline u32 tde_chroma_stride(u32 luma_stride, u32 hsub)
{
	return 2 * luma_stride / hsub;
}

static inline struct gk_tde_ctx *tde_ctx(void *priv)
{
	return container_of(priv, struct gk_tde_ctx, fh);
}

static inline void tde_put(struct gk_tde_dev *tde, unsigned int reg, u32 value)
{
	tde->node[reg / 4] = cpu_to_le32(value);
}

static inline u32 tde_size(const struct v4l2_pix_format *fmt)
{
	return (fmt->height - 1) << 16 | (fmt->width - 1);
}

static inline unsigned int tde_bank(u32 ratio)
{
	if (ratio < BIT(20))
		return 0;
	if (ratio == BIT(20))
		return 1;
	if (ratio <= 0x155555)
		return 2;
	if (ratio <= 0x200000)
		return 3;
	if (ratio <= 0x307c1f)
		return 4;
	if (ratio <= 0x400000)
		return 5;
	return 6;
}

static inline bool tde_direct_copy(const struct gk_tde_ctx *ctx)
{
	return ctx->output.width == ctx->capture.width &&
	       ctx->output.height == ctx->capture.height &&
	       ctx->output.pixelformat == ctx->capture.pixelformat;
}

static inline u32 tde_scan_flags(struct gk_tde_ctx *ctx)
{
	u32 flags = 0;

	if (ctx->flip[0]) {
		v4l2_ctrl_lock(ctx->flip[0]);
		if (ctx->flip[0]->cur.val)
			flags |= TDE_SCAN_LEFT;
		if (ctx->flip[1]->cur.val)
			flags |= TDE_SCAN_UP;
		v4l2_ctrl_unlock(ctx->flip[0]);
	}

	return flags;
}

static inline bool tde_cancelled(struct gk_tde_dev *tde, const bool *aborting)
{
	return READ_ONCE(tde->removing) || (aborting && READ_ONCE(*aborting));
}

/* Core hardware engine, reset, DMA bounce & engine lookup (gk-tde-core.c). */
int tde_hw_get(struct gk_tde_dev *tde, const bool *aborting);
void tde_hw_put(struct gk_tde_dev *tde);
int tde_execute(struct gk_tde_dev *tde, const bool *aborting, bool hwc,
		dma_addr_t head);
int tde_execute_src2_sliced(struct gk_tde_dev *tde, const bool *aborting,
			    u32 src_w, u32 dst_w, bool has_out_clip);
void tde_bounce_free(struct gk_tde_dev *tde);
int tde_bounce_alloc(struct gk_tde_dev *tde, size_t size);
struct device *tde_get_engine(struct device *consumer);

/* 2D graphics, resize, CSC, CLUT, and GK2D sub-mode blits (gk-tde-2d.c). */
void tde_readback_free(struct gk_tde_dev *tde);
bool tde_scale_fits(u32 sw, u32 sh, u32 dw, u32 dh, u32 pitch, u32 chroma_pitch);
void tde_build(struct gk_tde_ctx *ctx, dma_addr_t src, dma_addr_t dst,
	       bool fill, u32 scan);
int tde_yuv_blit(struct gk_tde_ctx *ctx, const struct gk_tde_yuv_format *fmt,
		 dma_addr_t src, dma_addr_t dst);
int tde_2d_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
		struct vb2_buffer *dst);

/* HWC stacked/positioned/AR+GB composition (gk-tde-hwc.c). */
unsigned int tde_hwc_layers(const struct gk_tde_ctx *ctx);
bool tde_hwc_yuv_cap_fmt(u32 fourcc, u32 *code, bool *swap,
			 u32 *hsub, u32 *vsub);
bool tde_is_hwc_yuv_cap(u32 fourcc);
bool tde_hwc_positioned_format(const struct gk_tde_ctx *ctx);
bool tde_hwc_plane_fits(u32 offset, u32 pitch, u32 row_bytes, u32 rows,
			size_t metadata_bytes, size_t bytes);
int tde_hwc_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
		 struct vb2_buffer *dst, unsigned int count);
int tde_hwc_positioned_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
			    struct vb2_buffer *dst);

/* V4L2 M2M / VB2 interface (gk-tde-v4l2.c). */
extern const struct v4l2_ioctl_ops gk_tde_ioctl_ops;
extern const struct v4l2_file_operations gk_tde_fops;
extern const struct v4l2_m2m_ops gk_tde_m2m_ops;
void gk_tde_device_release(struct v4l2_device *v4l2);

#endif /* _GK_TDE_INTERNAL_H */
