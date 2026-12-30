/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon Hi3798 / Goke GK6323 PNG decoder internal definitions and API.
 */
#ifndef _HISTB_PNG_INTERNAL_H
#define _HISTB_PNG_INTERNAL_H

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>

#define PNG_FOURCC		v4l2_fourcc('P', 'N', 'G', ' ')
#define PNG_MAX_DIM		8191U
#define PNG_MAX_STREAM		(272U * SZ_1M)
#define PNG_SEGMENT_SIZE	SZ_256K
#define PNG_RDC_SIZE		SZ_32K
#define PNG_FILTER_SIZE(sample_bytes) ALIGN(PNG_MAX_DIM * 4 * (sample_bytes), 16)
#define PNG_TIMEOUT_MS		10000
#define PNG_INDEX_GUARD		SZ_64K

#define PNG_START		0x000
#define PNG_RESUME		0x004
#define PNG_STRIDE		0x008
#define PNG_SIZE		0x00c
#define PNG_TYPE		0x010
#define PNG_TRANSFORM		0x014
#define PNG_BUFFER_START	0x020
#define PNG_BUFFER_END		0x024
#define PNG_STREAM_START	0x028
#define PNG_STREAM_END		0x02c
#define PNG_TARGET_START	0x04c
#define PNG_TARGET_END		0x050
#define PNG_TRANS_COLOR0	0x078
#define PNG_TRANS_COLOR1	0x07c
#define PNG_RDC_START		0x080
#define PNG_FILTER_START	0x088
#define PNG_FILTER_END		0x08c
#define PNG_AXI			0x090
#define PNG_TIMEOUT		0x094
#define PNG_BYPASS		0x098
#define PNG_INT			0x100
#define PNG_INT_MASK		0x104
#define PNG_ERROR_MODE		0x108
#define PNG_RESET_BUSY		0x110
#define PNG_SMMU_SCR		0xf000
#define PNG_SMMU_INTMASK_NS	0xf020
#define PNG_SMMU_INTCLR_NS	0xf02c
#define GK6323_PNG_SMMU_REG_SIZE 0xf030
#define GK6323_PNG_MAX_DMA	SZ_2G

#define PNG_INT_DONE		BIT(0)
#define PNG_INT_RESUME		BIT(1)
#define PNG_INT_ERROR		(BIT(2) | GENMASK(31, 16))
#define PNG_GRAY_MSB_FIRST	BIT(0)
#define PNG_GRAY_EXPAND		BIT(1)
#define PNG_GRAY_TO_RGB		BIT(2)
#define PNG_ADD_ALPHA		BIT(3)
#define PNG_STRIP_ALPHA		BIT(4)
#define PNG_BGR			BIT(5)
#define PNG_SWAP_ALPHA		BIT(6)
#define PNG_STRIP_16		BIT(8)
#define PNG_PACK_16		BIT(9)
#define PNG_GRAY_REPLICATE	BIT(16)
#define PNG_USE_TRNS		BIT(18)
#define PNG_PACK_ARGB4444	(PNG_PACK_16 | (0U << 19))
#define PNG_PACK_ARGB1555	(PNG_PACK_16 | (1U << 19))
#define PNG_PACK_RGB565		(PNG_PACK_16 | (2U << 19))
#define PNG_PACK_RGB555		(PNG_PACK_16 | (3U << 19))
#define PNG_PACK_RGB444		(PNG_PACK_16 | (4U << 19))

#define PNG_CHUNK(a, b, c, d)	(((u32)(a) << 24) | ((u32)(b) << 16) | \
				 ((u32)(c) << 8) | (d))
#define PNG_IHDR		PNG_CHUNK('I', 'H', 'D', 'R')
#define PNG_IDAT		PNG_CHUNK('I', 'D', 'A', 'T')
#define PNG_IEND		PNG_CHUNK('I', 'E', 'N', 'D')
#define PNG_PLTE		PNG_CHUNK('P', 'L', 'T', 'E')
#define PNG_TRNS		PNG_CHUNK('t', 'R', 'N', 'S')

struct histb_png_format {
	u32 fourcc;
	u32 transform;
	u8 bytes_per_pixel;
	bool alpha;
};

struct histb_png_image {
	u32 width;
	u32 height;
	u32 idat_offset;
	u32 idat_length;
	u8 depth;
	u8 color;
	u8 channels;
	bool interlace;
	bool transparent;
	u16 red;
	u16 green;
	u16 blue;
	const u8 *palette;
	const u8 *palette_alpha;
	u16 palette_entries;
	u16 palette_alpha_entries;
};

enum histb_png_hw_state {
	PNG_HW_OFF,
	PNG_HW_READY,
	PNG_HW_DMA_RUNNING,
	PNG_HW_DMA_STUCK,	/* Clocks gated, DMA ownership still unconfirmed. */
};

struct histb_png_dev {
	struct device *dev;
	const char *card;
	void __iomem *regs;
	struct clk_bulk_data clocks[2];
	struct reset_control *core_reset;
	struct reset_control *smmu_reset;
	int irq;
	struct mutex mutex;
	struct mutex hw_lock;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *workqueue;
	wait_queue_head_t wait;
	atomic_t status;
	bool removing;
	enum histb_png_hw_state hw_state;
	bool gk6323;
	unsigned int capture_formats;
	bool depth_transform;
	bool trns_red_low;
	void *indices;
	size_t indices_size;
	dma_addr_t indices_dma;
	struct dma_buf *active_capture;
	struct vb2_mem_ops cap_memops;
	void *segment;
	dma_addr_t segment_dma;
	void *dictionary;
	dma_addr_t dictionary_dma;
	void *filter;
	size_t filter_size;
	dma_addr_t filter_dma;
};

struct histb_png_ctx {
	struct v4l2_fh fh;
	struct histb_png_dev *png;
	struct v4l2_pix_format output;
	struct v4l2_pix_format capture;
	struct work_struct work;
	bool aborting;
	u32 out_sequence;
	u32 cap_sequence;
};

static inline struct histb_png_ctx *png_ctx(void *priv)
{
	return container_of(priv, struct histb_png_ctx, fh);
}

static inline bool png_cancelled(struct histb_png_ctx *ctx)
{
	return READ_ONCE(ctx->aborting) || READ_ONCE(ctx->png->removing);
}

/* Format table & core HW decode (histb-png-core.c). */
extern const struct histb_png_format histb_png_capture_formats[];
extern const unsigned int histb_png_num_capture_formats;

const struct histb_png_format *png_find_capture_format(u32 fourcc,
						       unsigned int count);
int png_parse(const u8 *data, size_t size, struct histb_png_image *im,
	      bool depth_transform);
int png_hw_get(struct histb_png_ctx *ctx);
void png_hw_put(struct histb_png_dev *png);
int png_decode(struct histb_png_ctx *ctx, const u8 *data,
	       const struct histb_png_image *im,
	       struct vb2_buffer *dst_vb, dma_addr_t target,
	       u32 stride, u32 size);
int png_decode_indexed(struct histb_png_ctx *ctx, const u8 *data,
		       const struct histb_png_image *im,
		       struct vb2_v4l2_buffer *dst);
void png_free_dma_buffers(struct histb_png_dev *png);

/* V4L2 M2M / VB2 interface (histb-png-v4l2.c). */
extern const struct v4l2_ioctl_ops histb_png_ioctl_ops;
extern const struct v4l2_file_operations histb_png_fops;
extern const struct v4l2_m2m_ops histb_png_m2m_ops;
void histb_png_device_release(struct v4l2_device *v4l2);

#endif /* _HISTB_PNG_INTERNAL_H */
