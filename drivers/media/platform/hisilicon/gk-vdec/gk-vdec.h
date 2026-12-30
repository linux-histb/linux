/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C VDH (V5R7B5) video decoder.
 * Standalone driver isolated from HiSilicon CV200/MV310 histb-vdec.
 */
#ifndef GK_VDEC_H
#define GK_VDEC_H

#include <linux/completion.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <media/gk-vdh.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "../histb-vpss.h"

#define GK_VDEC_NAME			"gk-vdec"

#define GK_VDEC_MIN_WIDTH		64U
#define GK_VDEC_MIN_HEIGHT		64U
#define GK_VDEC_MAX_WIDTH		4096U
#define GK_VDEC_MAX_HEIGHT		2304U
#define GK_VDEC_DEFAULT_WIDTH		1280U
#define GK_VDEC_DEFAULT_HEIGHT		720U
#define GK_VDEC_DEFAULT_BITSTREAM	SZ_1M
#define GK_VDEC_MAX_BITSTREAM		SZ_8M
#define GK_VDEC_STREAM_GUARD		64U

/* Unified DOWN message arena layout */
#define GK_VDEC_DOWN_SIZE		0x3dc00U /* 252928 bytes */
#define GK_VDEC_DOWN_CORE_OFF		0x00100U
#define GK_VDEC_DOWN_PIC_OFF		0x00800U
#define GK_VDEC_DOWN_SLICE_OFF		0x00e00U
#define GK_VDEC_DOWN_REPORT_OFF		0x32e80U
#define GK_VDEC_DOWN_TILE_POS_OFF	0x33b00U
#define GK_VDEC_SLICE_SLOT_SIZE		0x00400U
#define GK_VDEC_H264_MAX_SLICES		136U
#define GK_VDEC_HEVC_MAX_SLICES		200U
#define GK_VDEC_HEVC_MAX_ENTRY_POINTS	256U
#define GK_VDEC_AVS_MAX_SLICES		200U
#define GK_VDEC_MAX_UP_REPORTS		200U

/* Shared VDH external scratch layout (512 KiB) */
#define GK_VDEC_EXT_SIZE		SZ_512K
#define GK_VDEC_EXT_H264_CABAC_OFF	0x00000U
#define GK_VDEC_EXT_HEVC_CABAC_OFF	0x01800U
#define GK_VDEC_EXT_SCRATCH_OFF		0x02000U
/* Base scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_BASE_SED_OFF	0x00000U
#define GK_VDEC_EXT_BASE_PMV_OFF	0x02d00U
#define GK_VDEC_EXT_BASE_RCN_OFF	0x06900U
#define GK_VDEC_EXT_BASE_DBLK_OFF	0x0a500U
/* H.264 top-line scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_H264_SED_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x00000U)
#define GK_VDEC_EXT_H264_PMV_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x06000U)
#define GK_VDEC_EXT_H264_RCN_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x0e000U)
#define GK_VDEC_EXT_H264_DBLK_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x1e000U)
/* HEVC scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_HEVC_SED_OFF	0x00000U
#define GK_VDEC_EXT_HEVC_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_HEVC_PMV_LEFT_OFF	0x04000U
#define GK_VDEC_EXT_HEVC_RCN_OFF	0x05b00U
#define GK_VDEC_EXT_HEVC_DBLK_TOP_OFF	0x08300U
#define GK_VDEC_EXT_HEVC_SAO_TOP_OFF	0x13400U
#define GK_VDEC_EXT_HEVC_DBLK_LEFT_OFF	0x19700U
#define GK_VDEC_EXT_HEVC_SAO_LEFT_OFF	0x1cf00U
/* VP9 scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_VP9_SED_OFF		0x00000U
#define GK_VDEC_EXT_VP9_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_VP9_RCN_OFF		0x05800U
#define GK_VDEC_EXT_VP9_DBLK_TOP_OFF	0x08800U
#define GK_VDEC_EXT_VP9_SAO_TOP_OFF	0x1c8f0U
#define GK_VDEC_EXT_VP9_PUB34_OFF	0x285f0U
#define GK_VDEC_EXT_VP9_CORE60_OFF	0x6bdf0U
/* AVS2 scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_AVS2_SED_OFF	0x00000U
#define GK_VDEC_EXT_AVS2_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_AVS2_RCN_OFF	0x04000U
#define GK_VDEC_EXT_AVS2_DBLK_TOP_OFF	0x06800U
#define GK_VDEC_EXT_AVS2_SAO_TOP_OFF	0x11900U
#define GK_VDEC_EXT_AVS2_SAO_LEFT_OFF	0x17c00U

/*
 * Full 4 MiB flat 1-level 32-bit SMMU page table (1,048,576 4-byte PTEs):
 * [1 MiB, 2 GiB) is 1:1 mapped and [0, 1 MiB) + [2 GiB, 4 GiB) stay zeroed
 * because HiSTB SMMU v2 has no TTBCR/upper-IOVA bound register.
 */
#define GK_VDEC_SMMU_PAGE_SHIFT		12U
#define GK_VDEC_SMMU_PAGE_SIZE		SZ_4K
#define GK_VDEC_SMMU_PAGE_MASK		(~(GK_VDEC_SMMU_PAGE_SIZE - 1U))
#define GK_VDEC_SMMU_MAX_PHYS		0x80000000ULL
#define GK_VDEC_SMMU_PT_SIZE		SZ_4M

/* Independent reset handshakes in the shared VDH wrapper. */
#define GK_WRAP_RESET_SCD	BIT(0)
#define GK_WRAP_RESET_VDH	BIT(1)
#define GK_WRAP_RESET_MDMA	BIT(2)
#define GK_WRAP_RESET_BPD	BIT(3)

/* VDH local SMMU registers (0xf8c3d000) shared by VDH, MDMA0, BPD, and SCD */
#define GK_MMU_CTRL			0x0000
#define GK_MMU_MASK			0x0020
#define GK_MMU_RAW			0x0024
#define GK_MMU_STATUS			0x0028
#define GK_MMU_CLEAR			0x002c
#define GK_MMU_SCB_TTBR			0x0208
#define GK_MMU_ROOT			0x020c
#define GK_MMU_RD_SINK			0x0304
#define GK_MMU_WR_SINK			0x0308
#define GK_MMU_FAULT_WR_NS		0x0340
#define GK_MMU_FAULT_RD_NS		0x0360
#define GK_MMU_FAULTS			GENMASK(3, 0)

/* Shared DPB / APC constants */
#define GK_VDEC_DPB_SIZE		16U
#define GK_VDEC_H264_DPB_SIZE		GK_VDEC_DPB_SIZE
#define GK_VDEC_APC_INVALID		(-1)
/* Factory pdt_get_cmp_flag (0x0077350c): HFBC auto threshold (> 3840*2160-1) */
#define GK_VDEC_HFBC_PIX_THRESH		0x7e8fffU
/* Factory mdma_repair_hal_write_msg (0x006afe98): max 200 repair ranges */
#define GK_VDEC_MDMA_MAX_RANGES		200U

struct gk_vdec_dma_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	bool noncoherent;
};

struct gk_vdec_avs_meta {
	bool valid;
	bool anchor;
	bool interlaced;
	bool top_field_first;
	u8 picture_structure;
	u8 picture_coding_type;
	u32 picture_distance;
};

struct gk_vdec_frame_buf {
	struct v4l2_m2m_buffer m2m_buf;
	struct gk_vdec_dma_buf recon;
	struct gk_vdec_dma_buf pmv;
	struct gk_vdec_avs_meta avs;
	s8 apc_slot;
	s8 vp9_slot_id;
	u64 ref_ts;
	u64 decode_gen;
	u32 width;
	u32 height;
	u32 pitch;
	u32 y_bytes;
	u32 stride_2b;
	u32 offset_2b;
	u32 y_bytes_2b;
	u32 head_stride;
	u32 head_y_size;
	bool linear;
	bool ten_bit;
	bool hfbc;
	bool uv_order_nv12;
	bool direct_capture;
	bool recon_valid;
	bool monochrome;
	bool decode_error;
};

#define GK_HEVC_MAX_TILE_COLS		20U
#define GK_HEVC_MAX_TILE_ROWS		22U

struct gk_hevc_tiles {
	u32 cols;
	u32 rows;
	u32 col_bd[GK_HEVC_MAX_TILE_COLS + 1];
	u32 row_bd[GK_HEVC_MAX_TILE_ROWS + 1];
};

struct gk_vdec_mb_range {
	u32 first;
	u32 last;
};

struct gk_vdec_repair_info {
	struct gk_vdec_frame_buf *cur;
	struct gk_vdec_frame_buf *ref;
	u32 units_w;
	u32 units_h;
	u8 log2_unit;
	u8 pic_struct;
	bool valid;
	bool h264_mbaff;
	u32 hevc_slices;
	struct gk_hevc_tiles hevc_tiles;
};

struct gk_vdec_hw_result {
	u32 pxp_status;
	u32 reports;
	u32 mmu_fault;
	bool timed_out;
	bool needs_repair;
};

struct gk_vdec_scd_span {
	u32 input_dma;
	u32 byte_count;
};

struct gk_vdec_scd_job {
	unsigned int factory_codec;
	unsigned int avs_flags;
	void *down_cpu;
	u32 down_dma;
	u32 up_dma;
	u32 up_records;
	u32 segment_dma;
	u32 segment_bytes;
	u32 segment_cursor;
	u8 carry[6];
};

struct gk_vdec_scd_result {
	u32 pending;
	u32 up_status;
	u32 count;
	u32 status_top;
	u32 next_address;
	u32 report_48;
	u32 report_4c;
	u32 pre_valid;
	u32 mmu_fault;
	u32 mmu_rd;
	u32 mmu_wr;
	u8 carry[6];
	u8 carry_bytes;
};

struct gk_vdec_dev {
	struct device *dev;
	struct regmap *crg;
	struct histb_vpss *vpss;
	void __iomem *core;
	void __iomem *wrap;
	void __iomem *mmu;
	void __iomem *scd;

	int pxp_irq;
	int smmu_irq;
	int mdma_irq;
	int scd_irq;
	bool pxp_irq_req;
	bool smmu_irq_req;
	bool mdma_irq_req;
	bool scd_irq_req;
	bool disable_vp9;
	bool disable_avs2;
	bool hfbc_vpss_broken;
	bool removing;

	struct histb_media_rmem *rmem;
	struct media_device mdev;
	void (*media_release)(struct media_devnode *node);
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex dev_mutex;

	struct mutex hw_lock;
	spinlock_t irq_lock;
	struct completion job_done;
	struct completion mdma_done;
	struct completion scd_done;
	u16 mdma_tag;
	u32 irq_pxp_status;
	u32 irq_reports;
	u32 irq_mmu_fault;
	u32 irq_mmu_rd;
	u32 irq_mmu_wr;
	bool irq_active;
	bool scd_active;
	u32 scd_irq_pending;
	u32 scd_pre_lsb;
	u32 scd_pre_msb;
	u32 scd_pre_valid;
	u32 scd_up_status;
	u32 scd_next_word;
	u32 scd_report_48;
	u32 scd_report_4c;
	bool suspended;
	bool resume_failed;
	u32 pending_reset;
	unsigned int active_users;
	u16 job_seq;

	/* Shared local SMMU page table & fault sinks */
	struct gk_vdec_dma_buf smmu_pt;
	struct gk_vdec_dma_buf smmu_rd_sink;
	struct gk_vdec_dma_buf smmu_wr_sink;
	/* Shared VDH external scratch + CABAC tables */
	struct gk_vdec_dma_buf ext_mem;

	/* Diagnostics counters */
	atomic64_t jobs_ok;
	atomic64_t jobs_err;
	atomic64_t scd_irqs;
};

struct gk_vdec_ctx {
	struct v4l2_fh fh;
	struct gk_vdec_dev *vdec;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl_handler *job_ctrls;
	/* Serializes stateless device_run() against CAPTURE VB2 buffer mutations. */
	struct mutex cap_buf_lock;
	/* Protects formats, stateful queue readiness and pending DRC completion. */
	spinlock_t state_lock;

	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	u32 dst_seq;
	/* The streaming CAPTURE layout can outlive a reported format change. */
	u32 cap_sizeimage;
	bool drc_last_pending;
	/* Completed LAST markers from earlier runs still in the CAPTURE FIFO. */
	unsigned int stale_last;
	u32 src_seq;
	u64 decode_gen;

	/* Per-context DOWN message & RBSP bitstream buffers */
	struct gk_vdec_dma_buf down_msg;
	struct gk_vdec_dma_buf bitstream;

	/* Shared per-job metadata */
	bool job_inner_ram;
	bool job_ref_error;
	u32 job_total_units;
	struct gk_vdec_repair_info job_repair;

	/* H.264 per-stream & multi-slice state */
	struct gk_vdec_frame_buf *apc[GK_VDEC_DPB_SIZE];
	struct v4l2_ctrl_h264_decode_params h264_decode;
	struct v4l2_ctrl_h264_sps h264_sps;
	struct v4l2_ctrl_h264_pps h264_pps;
	u64 h264_apc_gen[GK_VDEC_H264_DPB_SIZE];
	bool h264_controls_valid;
	bool h264_partial;
	struct vb2_v4l2_buffer *h264_partial_dst;
	u64 h264_partial_ts;
	struct gk_vdec_repair_info h264_partial_repair;
	u32 h264_slices;
	u32 h264_stream_bytes;
	u32 h264_total_mbs;
	u32 h264_last_first_mb;
	bool h264_inner_ram;
	struct gk_vdec_frame_buf *h264_cur_frame;
	struct vb2_v4l2_buffer *h264_pending_dst;
	bool h264_pending_field;
	bool h264_pending_bottom;
	u64 h264_pending_ts;

	/* Sequential HEVC requests may omit an unchanged sequence. */
	struct v4l2_ctrl_hevc_sps hevc_sps;

	/* VP9 per-context persistent buffers & frame state */
	struct gk_vdec_dma_buf vp9_seg_id;
	struct gk_vdec_dma_buf vp9_prob_tab;
	struct gk_vdec_dma_buf vp9_pmv;
	struct v4l2_vp9_segmentation vp9_seg;
	struct v4l2_vp9_segmentation vp9_pending_seg;
	struct gk_vdec_frame_buf *vp9_dpb[8];
	struct gk_vdec_frame_buf *vp9_pending_dpb[8];
	bool vp9_have_state;
	bool vp9_pending_valid;
	bool vp9_pending_refresh_valid;
	bool vp9_gop_hfbc;
	bool vp9_gop_linear;
	bool vp9_pending_hfbc;
	bool vp9_pending_linear;
	u32 vp9_last_flags;
	u32 vp9_pending_flags;
	u32 vp9_prev_w;
	u32 vp9_prev_h;
	u32 vp9_pending_w;
	u32 vp9_pending_h;
	struct gk_vdec_frame_buf *vp9_pending_frame;
	s8 vp9_pending_slot_id;
	u8 vp9_pending_refresh;
	u8 vp9_next_slot_id;
	u8 vp9_pmv_idx;

	/* MPEG-2 interlaced field-pair state */
	struct vb2_v4l2_buffer *mpeg2_pending_dst;
	u8 mpeg2_pending_structure;
	u8 mpeg2_pending_coding_type;
	u16 mpeg2_pending_width;
	u16 mpeg2_pending_height;
	u64 mpeg2_pending_ts;


	/* MPEG-1 stateful M2M decoder state */
	struct gk_vdec_mpeg1 *mpeg1;
	struct gk_vdec_mpeg4 *mpeg4;
	struct gk_vdec_vc1 *vc1;
	struct gk_vdec_vp6 *vp6;
	/* VP8 per-context persistent buffers & frame state */
	struct gk_vdec_dma_buf vp8_seg_id;
	struct gk_vdec_dma_buf vp8_prob_tab;
	bool vp8_have_state;
	bool vp8_pending_valid;
	u8 vp8_last_frame_type;
	u8 vp8_last_filter_type;
	u8 vp8_last_sharpness;
	u8 vp8_pending_frame_type;
	u8 vp8_pending_filter_type;
	u8 vp8_pending_sharpness;

	/* AVS2 stateful M2M decoder state */
	struct gk_vdec_avs2 *avs2;
};

extern int gk_vdec_uv_order_override;
extern int gk_vdec_force_linear;
extern int gk_vdec_hfbc;

static inline void gk_vdec_vp9_drop_dpb_ref(struct gk_vdec_ctx *ctx,
					    const struct gk_vdec_frame_buf *frame)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->vp9_dpb); i++) {
		if (ctx->vp9_dpb[i] == frame)
			ctx->vp9_dpb[i] = NULL;
		if (ctx->vp9_pending_dpb[i] == frame)
			ctx->vp9_pending_dpb[i] = NULL;
	}
}

static inline struct gk_vdec_ctx *fh_to_gk_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct gk_vdec_ctx, fh);
}

static inline struct gk_vdec_frame_buf *
vb2_to_gk_frame(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct gk_vdec_frame_buf, m2m_buf.vb);
}

static inline dma_addr_t gk_vdec_capture_dma(struct vb2_buffer *vb)
{
	dma_addr_t *cookie;

	if (!vb->planes[0].mem_priv ||
	    (vb->memory == VB2_MEMORY_DMABUF && !vb->planes[0].dbuf_mapped))
		return 0;
	cookie = vb2_plane_cookie(vb, 0);
	return cookie ? *cookie : 0;
}

static inline dma_addr_t gk_vdec_frame_dma(struct gk_vdec_frame_buf *frame)
{
	if (frame->direct_capture)
		return gk_vdec_capture_dma(&frame->m2m_buf.vb.vb2_buf);
	return frame->recon.dma;
}

static inline enum v4l2_field gk_vdec_field_order(bool interlaced, bool top_first)
{
	if (!interlaced)
		return V4L2_FIELD_NONE;
	return top_first ? V4L2_FIELD_INTERLACED_TB : V4L2_FIELD_INTERLACED_BT;
}

static inline void gk_vdec_use_ref(struct gk_vdec_ctx *ctx,
				    const struct gk_vdec_frame_buf *ref)
{
	if (ref && ref->decode_error)
		ctx->job_ref_error = true;
}

static inline bool gk_vdec_ref_valid(struct gk_vdec_frame_buf *frame)
{
	return frame && frame->recon_valid && frame->decode_gen &&
	       frame->pmv.cpu && gk_vdec_frame_dma(frame);
}

/* Factory pdt_get_dec_size (0x007736b8): HFBC header stride & luma header size */
static inline u32 gk_vdec_hfbc_head_stride(u32 width)
{
	return ALIGN(width, 2048U) >> 7;
}

static inline u32 gk_vdec_hfbc_head_y_size(u32 width, u32 height)
{
	return (gk_vdec_hfbc_head_stride(width) * ALIGN(height, 64U)) >> 1;
}

/*
 * A linear picture still needs a whole 64-line slot. The chroma offset
 * describes the active picture and cannot be used to size that slot.
 */
static inline size_t gk_vdec_recon_size(u32 pitch, u32 height, bool ten_bit)
{
	size_t size = (size_t)pitch * ALIGN(height, 64) * 3 / 2 + SZ_1K;

	return ten_bit ? size + size / 4 : size;
}

static inline size_t gk_vdec_recon_size_hfbc(u32 pitch, u32 width, u32 height,
					     bool ten_bit, bool hfbc)
{
	size_t size = gk_vdec_recon_size(pitch, height, ten_bit);

	if (hfbc)
		size += (size_t)gk_vdec_hfbc_head_y_size(width, height) * 3U / 2U;
	return size;
}

static inline bool gk_vdec_dma_ok(dma_addr_t dma, size_t size)
{
	u64 end;

	if ((u64)dma < SZ_1M || !size)
		return false;
	if (check_add_overflow((u64)dma, (u64)size, &end))
		return false;
	return end <= GK_VDEC_SMMU_MAX_PHYS;
}

static inline int gk_vdec_vb2_begin_cpu_access(struct vb2_buffer *vb,
					       enum dma_data_direction dir)
{
	if (vb && vb->planes[0].dbuf)
		return dma_buf_begin_cpu_access(vb->planes[0].dbuf, dir);
	return 0;
}

static inline void gk_vdec_vb2_end_cpu_access(struct vb2_buffer *vb,
					      enum dma_data_direction dir)
{
	if (vb && vb->planes[0].dbuf)
		dma_buf_end_cpu_access(vb->planes[0].dbuf, dir);
}

static inline void gk_vdec_down_put(void *down, u32 offset, u32 val)
{
	((__le32 *)down)[offset / sizeof(__le32)] = cpu_to_le32(val);
}

static inline u32 gk_vdec_down_get(const void *down, u32 offset)
{
	return le32_to_cpu(((__le32 *)down)[offset / sizeof(__le32)]);
}

/* Hardware engine interface (gk-vdec-hw.c) */
int gk_vdec_hw_init(struct gk_vdec_dev *vdec, struct platform_device *pdev);
void gk_vdec_hw_quiesce(struct gk_vdec_dev *vdec);
void gk_vdec_hw_free_bufs(struct gk_vdec_dev *vdec);
void gk_vdec_hw_deinit(struct gk_vdec_dev *vdec);
int gk_vdec_hw_get(struct gk_vdec_dev *vdec);
void gk_vdec_hw_put(struct gk_vdec_dev *vdec);
int gk_vdec_hw_suspend(struct gk_vdec_dev *vdec);
int gk_vdec_hw_resume(struct gk_vdec_dev *vdec);
int gk_vdec_hw_recover(struct gk_vdec_dev *vdec, u32 mask);
int gk_vdec_hw_mdma(struct gk_vdec_dev *vdec, dma_addr_t msg);
int gk_vdec_hw_submit(struct gk_vdec_dev *vdec, dma_addr_t down_dma,
		      bool inner_ram, struct gk_vdec_hw_result *res);

/* DMA & frame buffer helpers (gk-vdec-mem.c) */
int gk_vdec_dma_alloc(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf,
		      size_t size, bool noncoherent);
void gk_vdec_dma_free(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf);
void gk_vdec_dma_sync_for_device(struct gk_vdec_dev *vdec,
				 struct gk_vdec_dma_buf *buf);
void gk_vdec_dma_sync_for_cpu(struct gk_vdec_dev *vdec,
			      struct gk_vdec_dma_buf *buf);
bool gk_vdec_can_hfbc(struct gk_vdec_ctx *ctx, u32 width, u32 height,
		      bool progressive);
bool gk_vdec_want_hfbc(struct gk_vdec_ctx *ctx, u32 width, u32 height,
		       bool progressive);
bool gk_vdec_want_linear(struct gk_vdec_ctx *ctx, u32 width, u32 height,
			 bool ten_bit, bool progressive, bool hfbc);
u32 gk_vdec_uv_order(const struct gk_vdec_ctx *ctx, bool linear, bool hfbc);
int gk_vdec_ensure_frame_buf(struct gk_vdec_ctx *ctx,
			     struct gk_vdec_frame_buf *frame,
			     struct vb2_v4l2_buffer *dst,
			     u32 width, u32 height, bool linear,
			     bool ten_bit, bool hfbc);
void gk_vdec_release_frame_buf(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame);
void gk_vdec_reset_apc(struct gk_vdec_ctx *ctx);
int gk_vdec_present_frame_rect(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame,
			       struct vb2_v4l2_buffer *dst,
			       u32 src_w, u32 src_h,
			       u32 dst_w, u32 dst_h, bool scale);
int gk_vdec_present_frame(struct gk_vdec_ctx *ctx,
			  struct gk_vdec_frame_buf *frame,
			  struct vb2_v4l2_buffer *dst);
void gk_vdec_set_job_repair(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *cur,
			    struct gk_vdec_frame_buf *ref,
			    u32 units_w, u32 units_h,
			    u8 log2_unit, u8 pic_struct);
int gk_vdec_mdma_copy_to_dma(struct gk_vdec_ctx *ctx, dma_addr_t dst_dma,
			     struct gk_vdec_frame_buf *src, u8 log2_unit,
			     u8 pic_struct);
int gk_vdec_mdma_copy_frame(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *dst,
			    struct gk_vdec_frame_buf *src,
			    u8 log2_unit, u8 pic_struct);
int gk_vdec_mdma_repair(struct gk_vdec_ctx *ctx,
			const struct gk_vdec_hw_result *res);
const void *gk_vdec_req_data(struct v4l2_ctrl_handler *hdl, u32 id, u32 *elems);

static inline const void *gk_vdec_find_ctrl_data(struct gk_vdec_ctx *ctx, u32 id)
{
	return gk_vdec_req_data(ctx->job_ctrls, id, NULL);
}

struct gk_vdec_frame_buf *gk_vdec_find_ref_by_ts(struct gk_vdec_ctx *ctx,
						 u64 ts);
size_t gk_vdec_ebsp_to_rbsp(u8 *dst, const u8 *src, size_t size);
int gk_vdec_ensure_bitstream(struct gk_vdec_ctx *ctx, size_t required,
			     size_t preserve);
bool gk_vdec_src_is_stateful(u32 fourcc);
void gk_vdec_fill_cap_fmt(struct v4l2_pix_format *pix,
			  const struct v4l2_pix_format *src);
void gk_vdec_complete_empty_last(struct gk_vdec_ctx *ctx);
extern const struct v4l2_event gk_vdec_eos_event;

/* H.264 stateless decoder (gk-vdec-h264.c) */
void gk_vdec_h264_reset_state(struct gk_vdec_ctx *ctx);
int gk_vdec_h264_finish_held(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *dst);
void gk_vdec_h264_reset_apc(struct gk_vdec_ctx *ctx);
int gk_vdec_h264_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw,
		     enum v4l2_field *field);
int gk_vdec_h264_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res);

int gk_vdec_h264_mbaff_repair_ranges(u32 width, u32 height, const __le32 *report,
				    u32 count, struct gk_vdec_mb_range *ranges);

/* H.265 / HEVC stateless decoder (gk-vdec-hevc.c) */
static inline u8 gk_vdec_hevc_bit_depth(const struct v4l2_ctrl_hevc_sps *sps)
{
	if (sps->bit_depth_luma_minus8 != sps->bit_depth_chroma_minus8 ||
	    (sps->bit_depth_luma_minus8 && sps->bit_depth_luma_minus8 != 2))
		return 0;
	return 8 + sps->bit_depth_luma_minus8;
}

int gk_vdec_hevc_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw,
		     enum v4l2_field *field);
int gk_vdec_hevc_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res);

unsigned long *gk_vdec_hevc_repair_map(const struct gk_vdec_ctx *ctx,
				      const __le32 *report, u32 count,
				      u32 total_ctbs);

/* VP9 stateless decoder (gk-vdec-vp9.c) */
static inline u8 gk_vdec_vp9_bit_depth(const struct v4l2_ctrl_vp9_frame *vp9)
{
	if ((vp9->profile == 0 && vp9->bit_depth == 8) ||
	    (vp9->profile == 2 && vp9->bit_depth == 10))
		return vp9->bit_depth;
	return 0;
}

void gk_vdec_vp9_reset_state(struct gk_vdec_ctx *ctx);
void gk_vdec_vp9_free_bufs(struct gk_vdec_ctx *ctx);
int gk_vdec_vp9_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw);
void gk_vdec_vp9_commit_state(struct gk_vdec_ctx *ctx);
int gk_vdec_vp9_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* MPEG-2 / MPEG-1 stateless decoder (gk-vdec-mpeg2.c) */
void gk_vdec_mpeg2_reset_state(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg2_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		      struct vb2_v4l2_buffer *dst, bool *run_hw,
		      enum v4l2_field *field);
int gk_vdec_mpeg2_check_report(struct gk_vdec_ctx *ctx,
			       const struct gk_vdec_hw_result *res);

/* MPEG-1 stateful M2M decoder (gk-vdec-mpeg1.c) */
int gk_vdec_mpeg1_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_free(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_try_cap_fmt(struct gk_vdec_ctx *ctx,
			       struct v4l2_pix_format *pix);
void gk_vdec_mpeg1_s_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix);
int gk_vdec_mpeg1_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_mpeg1_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_mpeg1_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg1_decoder_cmd(struct gk_vdec_ctx *ctx,
			       struct v4l2_decoder_cmd *dc);
bool gk_vdec_mpeg1_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

/* MPEG-4 Part 2 stateful M2M decoder (gk-vdec-mpeg4.c) */
int gk_vdec_mpeg4_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_free(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_try_cap_fmt(struct gk_vdec_ctx *ctx,
			       struct v4l2_pix_format *pix);
void gk_vdec_mpeg4_s_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix);
int gk_vdec_mpeg4_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_mpeg4_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_mpeg4_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg4_decoder_cmd(struct gk_vdec_ctx *ctx,
			       struct v4l2_decoder_cmd *dc);
bool gk_vdec_mpeg4_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

/* VC-1 / WMV3 stateful M2M decoder (gk-vdec-vc1.c) */
int gk_vdec_hw_run_bpd(struct gk_vdec_dev *vdec, const u32 cfg[12],
		       u32 *state, u32 *out0, u32 *out1);
int gk_vdec_vc1_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_free(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_try_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix);
void gk_vdec_vc1_s_cap_fmt(struct gk_vdec_ctx *ctx,
			   struct v4l2_pix_format *pix);
int gk_vdec_vc1_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_vc1_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_vc1_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_vc1_decoder_cmd(struct gk_vdec_ctx *ctx,
			    struct v4l2_decoder_cmd *dc);
bool gk_vdec_vc1_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

/* VP6 / VP6F stateful M2M decoder (gk-vdec-vp6.c) */
int gk_vdec_vp6_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_free(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_try_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix);
void gk_vdec_vp6_s_cap_fmt(struct gk_vdec_ctx *ctx,
			   struct v4l2_pix_format *pix);
int gk_vdec_vp6_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_vp6_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_vp6_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_vp6_decoder_cmd(struct gk_vdec_ctx *ctx,
			    struct v4l2_decoder_cmd *dc);
bool gk_vdec_vp6_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

/* VP8 stateless decoder (gk-vdec-vp8.c) */
void gk_vdec_vp8_reset_state(struct gk_vdec_ctx *ctx);
void gk_vdec_vp8_free_bufs(struct gk_vdec_ctx *ctx);
void gk_vdec_vp8_commit_state(struct gk_vdec_ctx *ctx);
int gk_vdec_vp8_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_vp8_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* AVS / AVS+ stateless decoder (gk-vdec-avs.c) */
void gk_vdec_avs_commit_state(struct gk_vdec_ctx *ctx,
			      struct gk_vdec_frame_buf *frame);
int gk_vdec_avs_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw,
		    enum v4l2_field *field);
int gk_vdec_avs_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* AVS2 stateful M2M decoder (gk-vdec-avs2.c) */
int gk_vdec_avs2_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_free(struct gk_vdec_ctx *ctx);
u8 gk_vdec_avs2_bit_depth(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_try_cap_fmt(struct gk_vdec_ctx *ctx,
			      struct v4l2_pix_format *pix);
void gk_vdec_avs2_s_cap_fmt(struct gk_vdec_ctx *ctx,
			    struct v4l2_pix_format *pix);
int gk_vdec_avs2_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_avs2_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_avs2_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_avs2_decoder_cmd(struct gk_vdec_ctx *ctx,
			     struct v4l2_decoder_cmd *dc);
bool gk_vdec_avs2_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

/* Core V4L2/M2M frontend (gk-vdec-core.c & gk-vdec-v4l2.c) */
extern const u32 gk_vdec_out_formats[];
extern const unsigned int gk_vdec_out_formats_count;
extern const u32 gk_vdec_cap_formats[];
extern const unsigned int gk_vdec_cap_formats_count;
extern const struct v4l2_m2m_ops gk_vdec_m2m_ops;
extern const struct v4l2_ioctl_ops gk_vdec_ioctl_ops;
bool gk_vdec_out_fmt_enabled(const struct gk_vdec_dev *vdec, u32 fourcc);
u8 gk_vdec_cap_bit_depth(struct gk_vdec_ctx *ctx, u32 src);
bool gk_vdec_src_mb_aligned(u32 fourcc);
void gk_vdec_fill_out_fmt(const struct gk_vdec_dev *vdec,
			  struct v4l2_pix_format *pix);
bool gk_vdec_queue_fits(struct vb2_queue *vq, u32 size);
void gk_vdec_abort_output(struct v4l2_m2m_ctx *m2m);
int gk_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
		       struct vb2_queue *dst_vq);

/* SCD start-code scanner (gk-vdec-scd.c) */
int gk_vdec_hw_prepare_cluster(struct gk_vdec_dev *vdec);
void gk_vdec_hw_reprogram_smmu(struct gk_vdec_dev *vdec);
int gk_vdec_scd_init(struct gk_vdec_dev *vdec, struct platform_device *pdev);
void gk_vdec_scd_quiesce_irqs(struct gk_vdec_dev *vdec);
void gk_vdec_scd_free_irq(struct gk_vdec_dev *vdec);
void gk_vdec_scd_suspend(struct gk_vdec_dev *vdec);
void gk_vdec_scd_resume(struct gk_vdec_dev *vdec);
int gk_vdec_hw_scd_scan(struct gk_vdec_dev *vdec,
			const struct gk_vdec_scd_job *job,
			const struct gk_vdec_scd_span *spans,
			unsigned int span_count,
			struct gk_vdec_scd_result *res);
extern struct device_attribute dev_attr_scd_selftest;

#endif /* GK_VDEC_H */
