/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HiSilicon Hi3798CV200 VEDU and Hi3798MV310 / GK6323 V500 internal definitions.
 */
#ifndef _HISTB_VENC_INTERNAL_H
#define _HISTB_VENC_INTERNAL_H

#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <uapi/linux/histb-venc.h>

#include "histb-media-smmu.h"
#include "histb-venc-avbr-policy.h"
#include "histb-venc-rc.h"
#include "histb-venc-v500.h"

#define HISTB_VENC_INTSTAT(v) ((v)->backend->status_reg)
#define HISTB_VENC_INTMASK(v) ((v)->backend->int_mask_reg)
#define HISTB_VENC_INTCLR(v) ((v)->backend->int_clear_reg)
#define HISTB_VENC_START(v) ((v)->backend->start_reg)

struct histb_venc_dev;
struct histb_venc_ctx;

struct histb_venc_backend {
	const char *name;
	unsigned int status_reg, int_mask_reg, int_clear_reg, start_reg;
	u32 int_all;
	u32 int_drop_mask;
	unsigned int num_clocks;
	const char *core_clock, *core_reset, *smmu_reset;
	unsigned int min_width, min_height;
	bool hevc, packed_yuv, multislice, roi;
	bool v500_layout;
	bool gk6323;
	int (*setup)(struct histb_venc_dev *venc);
	int (*reset_smmu)(struct histb_venc_dev *venc);
	int (*alloc_recon)(struct histb_venc_ctx *ctx);
	int (*program_frame)(struct histb_venc_ctx *ctx, dma_addr_t src_y,
				dma_addr_t src_c, dma_addr_t dst, unsigned int size,
				u64 timestamp);
	int (*complete)(struct histb_venc_ctx *ctx,
			struct histb_venc_rc_feedback *feedback);
	void (*start)(struct histb_venc_dev *venc);
};
#define HISTB_VENC_MODE			0x0020
#define HISTB_VENC_PICFG0		0x0024
#define HISTB_VENC_PICFG1		0x0028
#define HISTB_VENC_PICFG2		0x002c
#define HISTB_VENC_PICFG3		0x0030
#define HISTB_VENC_PICFG4		0x0034
#define HISTB_VENC_PICFG5		0x0038
#define HISTB_VENC_ENCUPDATE		0x0040
#define HISTB_VENC_IMAGE_SIZE		0x0050
#define HISTB_VENC_PTBITS		0x0058
#define HISTB_VENC_SLICE_HEADER(n)	(0x0060 + (n) * 4)
#define HISTB_VENC_SLICE_HEADER_PARAM	0x0080
#define HISTB_VENC_PTS0			0x0090
#define HISTB_VENC_PTS1			0x0094
#define HISTB_VENC_PTS2			0x0098
#define HISTB_VENC_PTS3			0x009c
#define HISTB_VENC_TIMEOUT		0x00a0
#define HISTB_VENC_OUTSTANDING		0x00a4
#define HISTB_VENC_TIMER		0x00a8
#define HISTB_VENC_IDLE_TIMER		0x00ac
#define HISTB_VENC_VERSION0		0x00f8
#define HISTB_VENC_SRC_Y		0x0100
#define HISTB_VENC_SRC_C		0x0104
#define HISTB_VENC_SRC_V		0x0108
#define HISTB_VENC_RECON_Y		0x0110
#define HISTB_VENC_RECON_C		0x0114
#define HISTB_VENC_REF_Y		0x0120
#define HISTB_VENC_REF_C		0x0124
#define HISTB_VENC_SRC_STRIDE		0x0130
#define HISTB_VENC_RECON_STRIDE		0x0134
#define HISTB_VENC_STREAM_ADDR		0x0140
#define HISTB_VENC_STREAM_RPTR_ADDR	0x0144
#define HISTB_VENC_STREAM_WPTR_ADDR	0x0148
#define HISTB_VENC_STREAM_LEN		0x014c
#define HISTB_VENC_ME_CFG0		0x0200
#define HISTB_VENC_ME_CFG1		0x0204
#define HISTB_VENC_ME_RECT(n)		(0x0208 + (n) * 4)
#define HISTB_VENC_ME_THRESHOLD0	0x0220
#define HISTB_VENC_ME_THRESHOLD1	0x0224
#define HISTB_VENC_ME_RDO		0x0228
#define HISTB_VENC_CREF_MODE		0x022c
#define HISTB_VENC_MD_CFG		0x0230
#define HISTB_VENC_MCTF_CFG0		0x02a0
#define HISTB_VENC_ROI_CFG		0x0300
#define HISTB_VENC_ROI_QP0		0x0304
#define HISTB_VENC_ROI_QP1		0x0308
#define HISTB_VENC_ROI_SIZE(n)		(0x030c + (n) * 4)
#define HISTB_VENC_ROI_POS(n)		(0x032c + (n) * 4)
#define HISTB_VENC_QP_THRESHOLD		0x0350
#define HISTB_VENC_RC_CFG		0x0354
#define HISTB_VENC_QP_DELTA0		0x0358
#define HISTB_VENC_QP_DELTA1		0x035c
#define HISTB_VENC_QP_DELTA2		0x0360
#define HISTB_VENC_TARGET_BITS		0x0364
#define HISTB_VENC_PICTURE_BITS		0x0374
#define HISTB_VENC_MEAN_QP		0x0388
#define HISTB_VENC_PICINFO1		0x0a24
#define HISTB_VENC_PICINFO6		0x0a38
#define HISTB_VENC_PICINFO7		0x0a3c
#define HISTB_VENC_PICINFO8		0x0a40
#define HISTB_VENC_MODE_LAMBDA(n)	(0x03a0 + (n) * 4)
#define HISTB_VENC_OSD_CFG		0x0500
#define HISTB_VENC_SECURE		0x05d8
#define HISTB_VENC_CHANNEL_BYPASS	0x05dc
#define HISTB_VENC_SCALE(n)		(0x5e00 + (n) * 4)
#define HISTB_VENC_SMMU_SCB_TTBR	0xf208
#define HISTB_VENC_SMMU_PGTABLE_ADDR	0xf20c
#define HISTB_VENC_SMMU_ERR_RD_ADDR	0xf304
#define HISTB_VENC_SMMU_ERR_WR_ADDR	0xf308
#define HISTB_VENC_SMMU_CTRL		0xf000
#define HISTB_VENC_SMMU_INTMASK_NS	0xf020

#define HISTB_VENC_INT_DONE		BIT(0)
#define HISTB_VENC_INT_BUF_FULL		BIT(1)
#define HISTB_VENC_INT_BITS_OVERFLOW	BIT(3)
#define HISTB_VENC_INT_TIMEOUT		BIT(27)
#define HISTB_VENC_INT_CFG_ERROR	BIT(30)
#define HISTB_VENC_INT_ALL(v)		((v)->backend->int_all)
#define HISTB_VENC_INT_ERRORS(v)		(HISTB_VENC_INT_ALL(v) & ~HISTB_VENC_INT_DONE)

#define HISTB_VENC_MODE_ENABLE		BIT(1)
#define HISTB_VENC_MODE_TIMEOUT		GENMASK(11, 10)
#define HISTB_VENC_MODE_CLOCK_GATE	GENMASK(14, 13)
#define HISTB_VENC_MODE_MEMORY_GATE	BIT(15)
#define HISTB_VENC_MODE_PACKAGE_SEL	GENMASK(24, 17)
#define HISTB_VENC_PACKAGE_V_U		0
#define HISTB_VENC_PACKAGE_U_V		1

#define HISTB_VENC_PICFG1_SLICE_SIZE		GENMASK(15, 0)
#define HISTB_VENC_PICFG1_SLICE_SPLIT_MOD	BIT(16)
#define HISTB_VENC_PICFG1_SLICE_SPLIT		BIT(17)
#define HISTB_VENC_PICFG0_PTBITS_ENABLE	BIT(8)
#define HISTB_VENC_PICFG0_I_PICTURE	BIT(13)
#define HISTB_VENC_PICFG0_TRANSFORM	GENMASK(15, 14)
#define HISTB_VENC_PICFG0_NAL_REF_IDC	GENMASK(17, 16)
#define HISTB_VENC_PICFG0_ENTROPY_CABAC	BIT(19)
#define HISTB_VENC_PICFG2_IPCM		BIT(0)
#define HISTB_VENC_PICFG2_INTRA_4X4	BIT(1)
#define HISTB_VENC_PICFG2_INTRA_16X16	BIT(3)
#define HISTB_VENC_PICFG2_LOW_POWER	BIT(31)
#define HISTB_VENC_PICFG3_INTER_MODES	GENMASK(4, 0)
#define HISTB_VENC_PICFG3_FRAC_LOW_POWER BIT(29)
#define HISTB_VENC_PICFG3_INTP_LOW_POWER BIT(30)
#define HISTB_VENC_PICFG3_EXTENDED_EDGE	BIT(31)
#define HISTB_VENC_IMAGE_WIDTH		GENMASK(12, 0)
#define HISTB_VENC_IMAGE_HEIGHT		GENMASK(28, 16)
#define HISTB_VENC_SLICE_IDR		BIT(1)
#define HISTB_VENC_SLICE_PARAM_WORDS	GENMASK(14, 8)
#define HISTB_VENC_SLICE_REORDER_WORDS	GENMASK(21, 16)
#define HISTB_VENC_SLICE_MARKING_WORDS	GENMASK(27, 22)
#define HISTB_VENC_OUTSTANDING_WRITE	GENMASK(2, 0)
#define HISTB_VENC_OUTSTANDING_READ	GENMASK(11, 8)
#define HISTB_VENC_ME_H_SEARCH		GENMASK(3, 0)
#define HISTB_VENC_ME_V_SEARCH		GENMASK(6, 4)
#define HISTB_VENC_ME_FRAC_THRESHOLD	GENMASK(19, 16)
#define HISTB_VENC_QP_MIN		GENMASK(5, 0)
#define HISTB_VENC_QP_MAX		GENMASK(13, 8)
#define HISTB_VENC_QP_START		GENMASK(21, 16)
#define HISTB_VENC_RC_QP_DELTA		GENMASK(5, 0)
#define HISTB_VENC_RC_MADP_DELTA	GENMASK(15, 8)
#define HISTB_VENC_LAMBDA_LOW		GENMASK(11, 0)
#define HISTB_VENC_LAMBDA_HIGH		GENMASK(23, 12)
#define HISTB_VENC_SMMU_BYPASS		BIT(0)

#define HISTB_VENC_MIN_WIDTH		176
#define HISTB_VENC_MIN_HEIGHT		144
#define HISTB_VENC_MAX_WIDTH		1920
#define HISTB_VENC_MAX_HEIGHT		1088
#define HISTB_VENC_MAX_STRIDE		8192
#define HISTB_VENC_DEFAULT_WIDTH	1280
#define HISTB_VENC_DEFAULT_HEIGHT	720
#define HISTB_VENC_DEFAULT_QP		26
#define HISTB_VENC_DEFAULT_BITRATE	(4 * 1024 * 1024)
#define HISTB_VENC_DEFAULT_FPS		25
#define HISTB_VENC_DEFAULT_MIN_QP	10
#define HISTB_VENC_DEFAULT_MAX_QP	51
#define HISTB_VENC_MIN_BITRATE		(32 * 1024)
#define HISTB_VENC_MAX_BITRATE		(50 * 1024 * 1024)
#define HISTB_VENC_CORE_RATE		270000000UL
#define HISTB_VENC_HW_TIMEOUT_CYCLES	20000000U
#define HISTB_VENC_STREAM_META_SIZE	256
#define HISTB_VENC_STREAM_DESC_SIZE	64
#define HISTB_VENC_STREAM_ALIGN		64
#define HISTB_V500_STREAM_SLOTS		4
#define HISTB_V500_STREAM_LENGTH	0x3844
#define HISTB_V500_STREAM_TAIL		0x3848
#define HISTB_V500_STREAM_ENTRY_SIZE	8
#define HISTB_V500_STREAM_LENGTH_MASK	GENMASK(28, 0)
#define HISTB_V500_STREAM_PAD_MASK	GENMASK(6, 0)
#define HISTB_V500_STREAM_LAST		BIT(31)
#define HISTB_VENC_STREAM_MIN_SIZE	SZ_256K
#define HISTB_VENC_STREAM_MAX_SIZE	(20 * SZ_1M)
#define HISTB_VENC_HEADER_MAX		64
#define HISTB_VENC_WATCHDOG_MS		1000
#define HISTB_VENC_V500_MAX_RETRIES	3

struct histb_venc_stream_desc {
	__le32 packet_len;
	__le32 invalid_bytes;
	u8 type;
	u8 bottom_field;
	u8 field;
	u8 last_slice;
	__le32 channel;
	__le32 pts[4];
	__le32 reserved[8];
};


static_assert(sizeof(struct histb_venc_stream_desc) ==
	      HISTB_VENC_STREAM_DESC_SIZE);
static_assert(sizeof(struct histb_venc_avbr_report) ==
	      HISTB_VENC_AVBR_WORDS * sizeof(u32));

struct histb_venc_q_data {
	struct v4l2_pix_format pix;
	u32 sequence;
	bool pm_active;
};

struct histb_venc_src_buf {
	struct v4l2_m2m_buffer m2m;
	bool force_keyframe;
};

static inline struct histb_venc_src_buf *histb_venc_to_src_buf(struct vb2_buffer *vb)
{
	return container_of(vb, struct histb_venc_src_buf, m2m.vb.vb2_buf);
}

struct histb_venc_qp {
	u32 i_qp;
	u32 p_qp;
	u32 min_qp;
	u32 max_qp;
};

struct histb_venc_v500_job {
	dma_addr_t src_y_dma;
	dma_addr_t src_c_dma;
	dma_addr_t dst_dma;
	void *dst_cpu;
	unsigned int dst_size;
	u32 frame_num;
	u32 idr_pic_id;
	u32 poc;
	u32 recon_index;
	u32 pme_index;
	unsigned int slots;
	unsigned int slot_size;
	unsigned int slice_index;
	u32 slice_bytes;
	u64 deadline_ns;
	unsigned int retry_count;
	bool active;
};

enum histb_venc_order {
	HISTB_VENC_IN_ORDER,
	HISTB_VENC_WAIT_PAIR,
	HISTB_VENC_AHEAD,
	HISTB_VENC_B,
	HISTB_VENC_B_INTRA,
};

struct histb_venc_ctx {
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler ctrl_handler;
	struct histb_venc_dev *venc;
	struct histb_venc_q_data src;
	struct histb_venc_q_data dst;
	struct v4l2_rect crop;
	struct histb_v500_memory v500_memory;
	struct histb_venc_v500_job v500_job;
	u32 v500_poc;
	u32 anchors;
	enum histb_venc_order order;
	bool b_frames;
	u8 b_qp;
	u8 b_merge_sizes;
	unsigned int split_rows;
	unsigned int capture_slices;
	struct histb_v500_refresh refresh;
	void *recon_cpu;
	dma_addr_t recon_dma;
	dma_addr_t recon_iova;
	struct histb_media_smmu_mapping recon_map;
	size_t recon_size;
	size_t recon_frame_size;
	struct histb_venc_qp qp[2]; /* H.264, HEVC */
	u32 gop_size;
	u32 requested_bitrate;
	u32 bitrate;
	u32 profile;
	struct v4l2_fract timeperframe;
	u32 sar_idc;
	u16 sar_width;
	u16 sar_height;
	bool sar_enabled;
	struct histb_venc_rc rc;
	struct histb_venc_rc_decision rc_decision;
	u64 avbr_trace_id;
	u64 avbr_trace_pts;
	struct histb_venc_avbr_policy *avbr_policy;
	bool avbr_policy_armed;
	bool avbr_active_job;
	u32 frame_num;
	u32 idr_pic_id;
	bool frame_rc;
	bool rc_initialized;
	bool rc_dirty;
	struct v4l2_ctrl *roi_ctrl;
	u32 bitrate_mode;
	bool slice_output;
	u32 slice_mode;
	u32 slice_max_mb;
	u32 slice_max_bytes;
	bool force_key_next;
	bool needs_idr;
	bool curr_intra;
	bool job_aborting;
	/* OUTPUT restarted before the old CAPTURE LAST was dequeued. */
	bool resume_after_last;
};

struct histb_venc_dev {
	struct device *dev;
	void __iomem *regs;
	struct clk_bulk_data clocks[3];
	unsigned int num_clocks;
	const struct histb_venc_backend *backend;
	struct reset_control *reset;
	struct reset_control *smmu_reset;
	int irq;

	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	/* Serializes open, release, V4L2 ioctls and both vb2 queues. */
	struct mutex lock;
	bool m2m_paused;

	/* Protects the active hardware context against IRQ and watchdog races. */
	spinlock_t irqlock;
	struct histb_venc_ctx *curr_ctx;
	/* Serializes synchronous setup/launch with IRQ and streamoff teardown. */
	struct mutex launch_lock;
	struct delayed_work watchdog_work;
	u64 watchdog_deadline_ns;
	u64 avbr_trace_next_id;
	bool engine_faulted;
	bool clocks_enabled;
	bool irq_enabled;
	bool removing;
	struct histb_media_smmu smmu;
	bool smmu_prepared;
	/* Coherent VENC pool buffers do not need cache maintenance. */
	struct histb_media_rmem *rmem;
	/* Count each active hardware job once, shared with sysfs readers. */
	bool job_count_pending;
	u64 jobs;
	u64 errors;
	u64 recodes;
};

static inline struct histb_venc_q_data *
histb_venc_get_q_data(struct histb_venc_ctx *ctx, enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->src;

	return &ctx->dst;
}

static inline bool histb_venc_is_packed_yuv(u32 format)
{
	return format == V4L2_PIX_FMT_YUYV ||
	       format == V4L2_PIX_FMT_UYVY ||
	       format == V4L2_PIX_FMT_YVYU ||
	       format == V4L2_PIX_FMT_VYUY;
}

static inline bool histb_venc_is_planar(u32 format)
{
	return format == V4L2_PIX_FMT_YUV420 || format == V4L2_PIX_FMT_YVU420;
}

static inline bool histb_venc_is_single_420(u32 format)
{
	return format == V4L2_PIX_FMT_NV12 || format == V4L2_PIX_FMT_NV21 ||
	       histb_venc_is_planar(format);
}

static inline unsigned int histb_venc_raw_luma_size(const struct histb_venc_q_data *q_data)
{
	return q_data->pix.bytesperline * q_data->pix.height;
}

static inline unsigned int histb_venc_raw_chroma_size(const struct histb_venc_q_data *q_data)
{
	if (histb_venc_is_packed_yuv(q_data->pix.pixelformat))
		return 0;
	return q_data->pix.bytesperline * DIV_ROUND_UP(q_data->pix.height, 2);
}

static inline unsigned int histb_venc_raw_plane_size(const struct histb_venc_q_data *q_data,
					      unsigned int plane)
{
	if (histb_venc_is_packed_yuv(q_data->pix.pixelformat))
		return plane == 0 ? histb_venc_raw_luma_size(q_data) : 0;
	if (histb_venc_is_single_420(q_data->pix.pixelformat))
		return plane == 0 ? histb_venc_raw_luma_size(q_data) +
			histb_venc_raw_chroma_size(q_data) : 0;
	return plane == 0 ? histb_venc_raw_luma_size(q_data) :
		histb_venc_raw_chroma_size(q_data);
}

static inline void histb_venc_pix_to_mplane(const struct v4l2_pix_format *pix,
				     struct v4l2_pix_format_mplane *pix_mp,
				     bool raw)
{
	bool is_packed = histb_venc_is_packed_yuv(pix->pixelformat);
	bool is_single = histb_venc_is_single_420(pix->pixelformat);

	memset(pix_mp, 0, sizeof(*pix_mp));
	pix_mp->width = pix->width;
	pix_mp->height = pix->height;
	pix_mp->pixelformat = pix->pixelformat;
	pix_mp->field = pix->field;
	pix_mp->colorspace = pix->colorspace;
	pix_mp->ycbcr_enc = pix->ycbcr_enc;
	pix_mp->quantization = pix->quantization;
	pix_mp->xfer_func = pix->xfer_func;
	pix_mp->num_planes = (raw && !is_packed && !is_single) ? 2 : 1;
	pix_mp->plane_fmt[0].bytesperline = pix->bytesperline;
	pix_mp->plane_fmt[0].sizeimage = raw ?
		pix->bytesperline * pix->height * (is_single ? 3 : 2) / 2 :
		pix->sizeimage;
	if (raw && !is_packed && !is_single) {
		pix_mp->plane_fmt[1].bytesperline = pix->bytesperline;
		pix_mp->plane_fmt[1].sizeimage =
			pix->bytesperline * DIV_ROUND_UP(pix->height, 2);
	}
}

static inline void histb_venc_mplane_to_pix(const struct v4l2_pix_format_mplane *pix_mp,
				     struct v4l2_pix_format *pix)
{
	memset(pix, 0, sizeof(*pix));
	pix->width = pix_mp->width;
	pix->height = pix_mp->height;
	pix->pixelformat = pix_mp->pixelformat;
	pix->field = pix_mp->field;
	pix->colorspace = pix_mp->colorspace;
	pix->ycbcr_enc = pix_mp->ycbcr_enc;
	pix->quantization = pix_mp->quantization;
	pix->xfer_func = pix_mp->xfer_func;
	pix->bytesperline = pix_mp->plane_fmt[0].bytesperline;
	pix->sizeimage = pix_mp->plane_fmt[0].sizeimage;
	if (pix_mp->num_planes > 1)
		pix->sizeimage += pix_mp->plane_fmt[1].sizeimage;
}


/* Core hardware engine / RC helpers (histb-venc-core.c). */
extern const struct v4l2_event histb_venc_eos_event;
u8 histb_venc_yuv_package(u32 format);
void histb_venc_abort(struct histb_venc_ctx *ctx);

/* GK6323 HEVC display order and prediction (histb-venc-bframe.c). */
static inline bool histb_venc_is_b(const struct histb_venc_ctx *ctx)
{
	return ctx->order == HISTB_VENC_B || ctx->order == HISTB_VENC_B_INTRA;
}

static inline u32 histb_venc_refresh_index(const struct histb_venc_ctx *ctx)
{
	if (ctx->curr_intra || histb_venc_is_b(ctx))
		return 0;

	/* The previous anchors include the IDR, so the first P has index 1. */
	return ctx->b_frames ? ctx->anchors : ctx->v500_poc;
}

bool histb_venc_pair_ready(struct histb_venc_ctx *ctx);
struct vb2_v4l2_buffer *histb_venc_select_source(struct histb_venc_ctx *ctx,
						 struct vb2_v4l2_buffer *src);
void histb_venc_finish_order(struct histb_venc_ctx *ctx, bool done);
void histb_venc_prepare_b(struct histb_venc_ctx *ctx);
void histb_venc_program_b(struct histb_venc_ctx *ctx, u32 *image);
bool histb_venc_explicit_motion(void __iomem *regs);

/* DMA output layout and Annex B packaging (histb-venc-stream.c). */
int histb_venc_v500_setup_picture(struct histb_venc_ctx *ctx);
int histb_venc_dst_plane_dma(struct histb_venc_dev *venc, struct vb2_buffer *vb,
			     dma_addr_t *dma, unsigned int *size);
int histb_venc_v500_set_streams(struct histb_venc_ctx *ctx, struct histb_v500_config *config);
int histb_venc_collect_stream(struct histb_venc_ctx *ctx, struct vb2_v4l2_buffer *dst);
int histb_venc_slice_done(struct histb_venc_ctx *ctx);
void histb_venc_capture_metadata(struct histb_venc_ctx *ctx, struct vb2_v4l2_buffer *src,
				 struct vb2_v4l2_buffer *dst, enum vb2_buffer_state state);

/* Legacy CV200 VEDU backend & H.264 SPS/PPS builders (histb-venc-cv200.c). */
extern const struct histb_venc_backend histb_venc_cv200_backend;
int histb_venc_build_sps(struct histb_venc_ctx *ctx, u8 *data,
			 unsigned int size);
int histb_venc_build_pps(const struct histb_venc_ctx *ctx, u8 *data,
			 unsigned int size);

/* V4L2 M2M / VB2 / ioctl / control frontend (histb-venc-v4l2.c). */
void histb_venc_v4l2_release_pm_refs(struct histb_venc_dev *venc);
extern const struct v4l2_ioctl_ops histb_venc_ioctl_ops;
extern const struct v4l2_file_operations histb_venc_fops;

#endif /* _HISTB_VENC_INTERNAL_H */
