// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798CV200 VEDU and Hi3798MV310/GK6323V100C V500 H.264 and HEVC encoders
 *
 * The V4L2 frontend is shared; private backend descriptors select the
 * generation-specific resources, policy, frame programming and completion.
 * Register definitions and CV200 programming follow the BSP venc/venc_v1.0
 * drv_venc_reg_98cv200.h and hal_venc.c.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <uapi/linux/histb-venc.h>

#include "histb-media-smmu.h"
#include "histb-vb2-isolated.h"
#include "histb-venc-rc.h"
#include "histb-venc-v500.h"
#include "histb-venc-v500-syntax.h"

#define CREATE_TRACE_POINTS
#include "histb-venc-avbr-trace.h"

#include "histb-venc-internal.h"

static bool avbr_active = true;
module_param(avbr_active, bool, 0644);
MODULE_PARM_DESC(avbr_active,
		 "Use active Ref802 AVBR rate control and same-frame overflow recode on GK6323 V500");

const struct v4l2_event histb_venc_eos_event = {
	.type = V4L2_EVENT_EOS,
};

u8 histb_venc_yuv_package(u32 format)
{
	switch (format) {
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_NV21M:
		return HISTB_VENC_PACKAGE_V_U;
	/* Packed selectors hold the byte positions of Y0, Y1, Cb, Cr from bit 0. */
	case V4L2_PIX_FMT_YUYV:
		return 0xd8;
	case V4L2_PIX_FMT_UYVY:
		return 0x8d;
	case V4L2_PIX_FMT_YVYU:
		return 0x78;
	case V4L2_PIX_FMT_VYUY:
		return 0x2d;
	default:
		return HISTB_VENC_PACKAGE_U_V;
	}
}

static void histb_venc_account_job(struct histb_venc_dev *venc, bool error)
{
	unsigned long flags;

	spin_lock_irqsave(&venc->irqlock, flags);
	if (venc->job_count_pending) {
		venc->job_count_pending = false;
		venc->jobs++;
		if (error)
			venc->errors++;
	}
	spin_unlock_irqrestore(&venc->irqlock, flags);
}

static ssize_t histb_venc_jobs_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	unsigned long flags;
	u64 jobs;

	spin_lock_irqsave(&venc->irqlock, flags);
	jobs = venc->jobs;
	spin_unlock_irqrestore(&venc->irqlock, flags);

	return sysfs_emit(buf, "%llu\n", jobs);
}

static ssize_t histb_venc_errors_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	unsigned long flags;
	u64 errors;

	spin_lock_irqsave(&venc->irqlock, flags);
	errors = venc->errors;
	spin_unlock_irqrestore(&venc->irqlock, flags);

	return sysfs_emit(buf, "%llu\n", errors);
}

static ssize_t histb_venc_recodes_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	unsigned long flags;
	u64 recodes;

	spin_lock_irqsave(&venc->irqlock, flags);
	recodes = venc->recodes;
	spin_unlock_irqrestore(&venc->irqlock, flags);

	return sysfs_emit(buf, "%llu\n", recodes);
}

static DEVICE_ATTR_RO(histb_venc_jobs);
static DEVICE_ATTR_RO(histb_venc_errors);
static DEVICE_ATTR_RO(histb_venc_recodes);

static struct attribute *histb_venc_attrs[] = {
	&dev_attr_histb_venc_jobs.attr,
	&dev_attr_histb_venc_errors.attr,
	&dev_attr_histb_venc_recodes.attr,
	NULL,
};

static const struct attribute_group histb_venc_attr_group = {
	.attrs = histb_venc_attrs,
};

static int histb_venc_reset_smmu_v500(struct histb_venc_dev *venc)
{
	int ret;

	ret = reset_control_assert(venc->smmu_reset);
	if (ret)
		return ret;
	udelay(5);
	ret = reset_control_deassert(venc->smmu_reset);
	udelay(10);
	return ret;
}

static int histb_venc_reset_smmu(struct histb_venc_dev *venc)
{
	return venc->backend->reset_smmu(venc);
}
static int histb_venc_setup_v500(struct histb_venc_dev *venc)
{
	(void)venc;
	return 0;

}

static int histb_venc_reset_engine(struct histb_venc_dev *venc)
{
	int ret;

	lockdep_assert_held(&venc->launch_lock);
	writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
	writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTCLR(venc));
	ret = reset_control_assert(venc->reset);
	if (ret)
		goto fault;
	udelay(5);
	clk_bulk_disable_unprepare(venc->num_clocks, venc->clocks);
	venc->clocks_enabled = false;
	ret = clk_bulk_prepare_enable(venc->num_clocks, venc->clocks);
	if (ret)
		goto fault;
	venc->clocks_enabled = true;
	ret = histb_venc_reset_smmu(venc);
	if (ret)
		goto fault;
	ret = reset_control_deassert(venc->reset);
	if (ret)
		goto fault;
	udelay(10);
	writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
	writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTCLR(venc));
	WRITE_ONCE(venc->engine_faulted, false);

	return 0;

fault:
	/* A failed recovery must not leave a deasserted engine able to DMA. */
	if (venc->irq_enabled) {
		disable_irq_nosync(venc->irq);
		venc->irq_enabled = false;
	}
	reset_control_assert(venc->reset);
	if (venc->backend->smmu_reset)
		reset_control_assert(venc->smmu_reset);
	if (venc->clocks_enabled) {
		clk_bulk_disable_unprepare(venc->num_clocks, venc->clocks);
		venc->clocks_enabled = false;
	}
	WRITE_ONCE(venc->engine_faulted, true);
	return ret;
}

static int histb_venc_configure_rc(struct histb_venc_ctx *ctx)
{
	const struct histb_venc_qp *qp =
		&ctx->qp[ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC];

	struct histb_venc_rc_config config = {
		.bitrate = ctx->bitrate,
		.fps_num = ctx->timeperframe.denominator,
		.fps_den = ctx->timeperframe.numerator,
		.gop_size = ctx->gop_size,
		.width = ctx->crop.width,
		.height = ctx->crop.height,
		.min_qp = qp->min_qp,
		.max_qp = qp->max_qp,
	};
	int ret;

	ret = histb_venc_rc_init(&ctx->rc, &config);
	if (ret) {
		ctx->rc_initialized = false;
		return ret;
	}

	ctx->rc_initialized = true;
	ctx->rc_dirty = false;
	return 0;
}

static int histb_venc_prepare_rc(struct histb_venc_ctx *ctx)
{
	const struct histb_venc_qp *settings =
		&ctx->qp[ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC];
	u64 target_bits;
	u32 qp;
	int ret;

	/* Headers are built at completion, after a possible bitrate update. */
	if (!histb_venc_is_b(ctx) && ctx->bitrate != ctx->requested_bitrate) {
		ctx->bitrate = ctx->requested_bitrate;
		ctx->rc_dirty = true;
		ctx->needs_idr = true;
	}

	if (ctx->frame_rc && ctx->bitrate_mode != V4L2_MPEG_VIDEO_BITRATE_MODE_CQ) {
		if (!ctx->rc_initialized || (ctx->rc_dirty && !histb_venc_is_b(ctx))) {
			ret = histb_venc_configure_rc(ctx);
			if (ret)
				return ret;
		}

		ret = histb_venc_rc_prepare(&ctx->rc, ctx->needs_idr,
					    &ctx->rc_decision);
		if (ret)
			return ret;
	} else {
		target_bits = div_u64((u64)ctx->bitrate *
				      ctx->timeperframe.numerator,
				      ctx->timeperframe.denominator);
		if (!target_bits || target_bits > U32_MAX)
			return -ERANGE;
		if (ctx->b_frames)
			ctx->rc_decision.intra = ctx->needs_idr ||
				(!histb_venc_is_b(ctx) && ctx->v500_poc >= ctx->gop_size);
		else
			ctx->rc_decision.intra = ctx->needs_idr ||
				!((u32)ctx->src.sequence % ctx->gop_size);
		if (histb_venc_is_b(ctx))
			qp = ctx->b_qp;
		else
			qp = ctx->rc_decision.intra ? settings->i_qp : settings->p_qp;
		qp = clamp(qp, settings->min_qp, settings->max_qp);
		ctx->rc_decision.target_bits = target_bits;
		ctx->rc_decision.start_qp = qp;
		ctx->rc_decision.min_qp = qp;
		ctx->rc_decision.max_qp = qp;
		ctx->rc_decision.token = 0;
	}

	ctx->curr_intra = ctx->rc_decision.intra;
	return 0;
}

static void histb_venc_cancel_rc(struct histb_venc_ctx *ctx, bool dropped)
{
	if (!ctx->rc.pending)
		return;

	if (dropped)
		histb_venc_rc_drop(&ctx->rc, ctx->rc_decision.token);
	else
		histb_venc_rc_abort(&ctx->rc, ctx->rc_decision.token);
}

static void histb_venc_avbr_finish_policy(struct histb_venc_ctx *ctx, u32 sequence,
					  u32 payload, bool done)
{
	if (ctx->avbr_policy_armed) {
		struct histb_venc_avbr_policy *policy = ctx->avbr_policy;

		if (!done)
			histb_venc_avbr_abort_retry(policy);
		histb_venc_avbr_end(policy, done);
		if (ctx->avbr_trace_id && trace_histb_venc_avbr_policy_enabled())
			trace_histb_venc_avbr_policy(dev_name(ctx->venc->dev),
						     ctx->avbr_trace_id,
						     &policy->job,
						     &policy->decision);
		ctx->avbr_policy_armed = false;
	}
	if (ctx->avbr_trace_id) {
		trace_histb_venc_avbr_result(dev_name(ctx->venc->dev),
					     ctx->avbr_trace_id,
					     sequence, payload, done);
		ctx->avbr_trace_id = 0;
	}
	ctx->avbr_active_job = false;
	ctx->v500_job.active = false;
}

static void histb_venc_finish_job(struct histb_venc_ctx *ctx,
				  enum vb2_buffer_state state)
{
	struct histb_venc_dev *venc = ctx->venc;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src, *dst;
	bool empty_last = v4l2_m2m_dst_buf_is_last(m2m);
	u32 payload = 0;
	bool last;

	src = v4l2_m2m_next_src_buf(m2m);
	dst = v4l2_m2m_next_dst_buf(m2m);
	if (WARN_ON(!src || !dst)) {
		histb_venc_avbr_finish_policy(ctx, ctx->dst.sequence, 0, false);
		v4l2_m2m_job_finish(venc->m2m_dev, m2m);
		return;
	}

	src->sequence = ctx->src.sequence++;
	histb_venc_capture_metadata(ctx, src, dst, state);
	if (state == VB2_BUF_STATE_DONE) {
		payload = ctx->v500_job.slice_bytes + vb2_get_plane_payload(&dst->vb2_buf, 0) -
			  dst->vb2_buf.planes[0].data_offset;
		if (ctx->curr_intra) {
			ctx->needs_idr = false;
			ctx->frame_num = 1;
			if (venc->backend->v500_layout)
				ctx->idr_pic_id++;
		} else {
			ctx->frame_num = (ctx->frame_num + 1) & 0xf;
		}
		ctx->v500_poc = ctx->curr_intra ? 1 : ctx->v500_poc + 1;
	} else {
		dst->vb2_buf.planes[0].data_offset = 0;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		ctx->needs_idr = true;
		ctx->frame_num = 0;
	}
	if (ctx->b_frames)
		histb_venc_finish_order(ctx, state == VB2_BUF_STATE_DONE);
	last = empty_last || v4l2_m2m_is_last_draining_src_buf(m2m, src);
	if (last) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
	}
	histb_venc_avbr_finish_policy(ctx, dst->sequence, payload, state == VB2_BUF_STATE_DONE);
	v4l2_m2m_buf_done_and_job_finish_states(venc->m2m_dev, m2m, state,
						empty_last ? VB2_BUF_STATE_DONE : state);
	if (last)
		v4l2_event_queue_fh(&ctx->fh, &histb_venc_eos_event);
}

static u32 histb_venc_v500_read_register(void *data, u32 reg)
{
	struct histb_venc_dev *venc = data;

	return readl(venc->regs + reg);
}

static int histb_venc_complete_v500(struct histb_venc_ctx *ctx,
					struct histb_venc_rc_feedback *feedback)
{
	struct histb_venc_dev *venc = ctx->venc;
	struct histb_venc_rc_v500_readback raw = {};
	bool hevc = ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC;
	u32 blocks = DIV_ROUND_UP(ctx->crop.width, 16) * DIV_ROUND_UP(ctx->crop.height, 16);

	raw.picture_bits = readl(venc->regs + (hevc ? 0x37c0 : 0x3840)) << 3;
	raw.mhb_bits = readl(venc->regs + 0x37c8);
	raw.texture_bits = readl(venc->regs + 0x37cc);
	raw.madi = readl(venc->regs + 0x31c0) & 0x1ffffff;
	raw.madp = readl(venc->regs + 0x31c4) & 0x1ffffff;
	raw.intra_units = histb_venc_v500_intra_units(hevc, venc->backend->gk6323,
						      histb_venc_v500_read_register, venc);
	return histb_venc_rc_feedback_from_v500(feedback, &raw, blocks, blocks,
						ctx->rc_decision.start_qp);
}

static noinline void histb_venc_avbr_ingest_report(struct histb_venc_ctx *ctx,
						  u32 status, bool stage)
{
	struct histb_venc_avbr_report report;
	struct histb_venc_dev *venc = ctx->venc;
	bool hevc = ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC;

	histb_venc_avbr_read_report(&report, status, hevc, histb_venc_v500_read_register, venc);
	if (ctx->avbr_trace_id && trace_histb_venc_avbr_report_enabled())
		trace_histb_venc_avbr_report(dev_name(venc->dev), ctx->avbr_trace_id, status,
					     ctx->avbr_trace_pts, ctx->rc_decision.target_bits,
					     ctx->rc_decision.start_qp, ctx->curr_intra, hevc,
					     ctx->job_aborting, &report);
	if (ctx->avbr_policy_armed && stage) {
		/* The final slice can set both interrupt bits. Stage one frame report. */
		if (ctx->capture_slices)
			report.irq1 = 0;
		histb_venc_avbr_stage_ex(ctx->avbr_policy, &report,
					 ctx->avbr_active_job && !ctx->capture_slices);
	}
}

static int histb_venc_program_v500_snapshot(struct histb_venc_ctx *ctx,
					    const struct histb_venc_v500_job *job);

static int histb_venc_clear_dst_meta(struct histb_venc_dev *venc,
				     struct vb2_v4l2_buffer *dst,
				     void *dst_cpu, dma_addr_t dst_dma,
				     unsigned int dst_size)
{
	struct dma_buf *dbuf = dst->vb2_buf.planes[0].dbuf;

	if (dbuf && dma_buf_begin_cpu_access(dbuf, DMA_BIDIRECTIONAL))
		return -EIO;
	memset(dst_cpu, 0, HISTB_VENC_STREAM_META_SIZE);
	if (dbuf)
		return dma_buf_end_cpu_access(dbuf, DMA_BIDIRECTIONAL);
	if (!venc->rmem)
		dma_sync_single_for_device(venc->dev, dst_dma, dst_size, DMA_BIDIRECTIONAL);
	return 0;
}

static int histb_venc_v500_retry_job(struct histb_venc_ctx *ctx, u32 status, u8 qp)
{
	struct histb_venc_dev *venc = ctx->venc;
	struct histb_venc_v500_job *job = &ctx->v500_job;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	unsigned long flags, delay;
	u64 now = ktime_get_ns();
	int ret;

	if (!dst || now >= job->deadline_ns)
		return -ETIMEDOUT;

	writel(status, venc->regs + HISTB_VENC_INTCLR(venc));
	writel(0, venc->regs + HISTB_VENC_INTMASK(venc));

	ret = histb_venc_reset_engine(venc);
	if (ret)
		return ret;

	ret = histb_venc_clear_dst_meta(venc, dst, job->dst_cpu, job->dst_dma, job->dst_size);
	if (ret)
		return ret;

	ctx->rc_decision.start_qp = qp;
	if (ctx->avbr_policy_armed && !ctx->avbr_active_job)
		ctx->avbr_policy->job.actual_qp = qp;
	ret = histb_venc_program_v500_snapshot(ctx, job);
	if (ret)
		return ret;

	job->retry_count++;
	spin_lock_irqsave(&venc->irqlock, flags);
	venc->curr_ctx = ctx;
	venc->watchdog_deadline_ns = job->deadline_ns;
	venc->recodes++;
	spin_unlock_irqrestore(&venc->irqlock, flags);

	delay = max_t(unsigned long, nsecs_to_jiffies(job->deadline_ns - now), 1);
	writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTMASK(venc));
	mod_delayed_work(system_wq, &venc->watchdog_work, delay);
	/* Ensure descriptor and register writes reach DMA/MMIO before start. */
	wmb();
	venc->backend->start(venc);
	return 0;
}

static const char *histb_venc_codec(const struct histb_venc_ctx *ctx)
{
	return ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC ? "HEVC" : "H.264";
}

static void histb_venc_watchdog(struct work_struct *work)
{
	struct histb_venc_dev *venc =
		container_of(to_delayed_work(work), struct histb_venc_dev,
			     watchdog_work);
	struct histb_venc_ctx *ctx;
	unsigned long flags;
	u64 deadline, now;
	unsigned long delay;

	mutex_lock(&venc->launch_lock);
	now = ktime_get_ns();
	spin_lock_irqsave(&venc->irqlock, flags);
	ctx = venc->curr_ctx;
	deadline = venc->watchdog_deadline_ns;
	if (ctx && deadline && now < deadline) {
		delay = max_t(unsigned long,
			      nsecs_to_jiffies(deadline - now), 1);
		spin_unlock_irqrestore(&venc->irqlock, flags);
		mod_delayed_work(system_wq, &venc->watchdog_work, delay);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	if (ctx) {
		venc->curr_ctx = NULL;
		venc->watchdog_deadline_ns = 0;
	}
	spin_unlock_irqrestore(&venc->irqlock, flags);
	if (!ctx) {
		mutex_unlock(&venc->launch_lock);
		return;
	}

	dev_err(venc->dev, "%s encode timed out\n", histb_venc_codec(ctx));
	ctx->job_aborting = false;
	histb_venc_cancel_rc(ctx, false);
	if (histb_venc_reset_engine(venc))
		dev_err(venc->dev, "failed to reset %s encoder\n", histb_venc_codec(ctx));
	histb_venc_account_job(venc, true);
	histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
	mutex_unlock(&venc->launch_lock);
}

static int histb_venc_commit_frame(struct histb_venc_ctx *ctx,
				   const struct histb_venc_rc_feedback *feedback)
{
	struct vb2_v4l2_buffer *dst;
	int ret;

	/* A threaded IRQ may observe multiple completed slices at once. */
	while (ctx->v500_job.slice_index + 1 < ctx->capture_slices) {
		ret = histb_venc_slice_done(ctx);
		if (ret)
			return ret;
	}
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (WARN_ON(!dst))
		return -EIO;

	/* A DONE interrupt alone does not guarantee a complete bitstream. */
	ret = histb_venc_collect_stream(ctx, dst);
	if (ret || !ctx->rc.pending)
		return ret;

	ret = histb_venc_rc_commit(&ctx->rc, &ctx->rc_decision, feedback);
	if (ret)
		ctx->rc_initialized = false;
	return ret;
}

static irqreturn_t histb_venc_irq_thread(int irq, void *data)
{
	struct histb_venc_dev *venc = data;
	struct histb_venc_rc_feedback feedback = {};
	struct histb_venc_ctx *ctx;
	unsigned long flags;
	bool hw_error, overflow, can_retry;
	u32 raw_status, status;
	u8 qp;
	int ret;

	mutex_lock(&venc->launch_lock);
	if (!venc->clocks_enabled) {
		mutex_unlock(&venc->launch_lock);
		return IRQ_HANDLED;
	}
	raw_status = readl(venc->regs + HISTB_VENC_INTSTAT(venc));
	status = raw_status & HISTB_VENC_INT_ALL(venc);
	if (venc->backend->gk6323 && (raw_status & HISTB_V500_SLICE_DONE)) {
		writel(HISTB_V500_SLICE_DONE, venc->regs + HISTB_V500_INT_CLEAR);
		if (!status) {
			/* Keep the source, watchdog and RC token until frame completion. */
			ctx = venc->curr_ctx;
			if (ctx && !ctx->job_aborting &&
			    ctx->v500_job.slice_index + 1 < ctx->capture_slices &&
			    histb_venc_slice_done(ctx))
				ctx->job_aborting = true;
			mutex_unlock(&venc->launch_lock);
			return IRQ_HANDLED;
		}
	}
	if (!status) {
		mutex_unlock(&venc->launch_lock);
		return IRQ_NONE;
	}

	spin_lock_irqsave(&venc->irqlock, flags);
	ctx = venc->curr_ctx;
	if (ctx) {
		venc->curr_ctx = NULL;
		venc->watchdog_deadline_ns = 0;
	}
	spin_unlock_irqrestore(&venc->irqlock, flags);
	if (!ctx) {
		writel(status, venc->regs + HISTB_VENC_INTCLR(venc));
		writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
		mutex_unlock(&venc->launch_lock);
		return IRQ_HANDLED;
	}

	cancel_delayed_work(&venc->watchdog_work);
	hw_error = (status & HISTB_VENC_INT_ERRORS(venc)) ||
		   !(status & HISTB_VENC_INT_DONE);
	overflow = !ctx->job_aborting && (status & HISTB_VENC_INT_DONE) &&
		   (status & venc->backend->int_drop_mask) &&
		   !(status & (BIT(6) | BIT(7)));
	if (ctx->job_aborting)
		ret = -ECANCELED;
	else if (hw_error)
		ret = -EIO;
	else if (histb_venc_is_b(ctx) && histb_venc_explicit_motion(venc->regs)) {
		/*
		 * Even with FME disabled the hardware can select an explicit
		 * vector, omitting inter_pred_idc. Keep the CAPTURE buffer and
		 * encode this non-reference B once more with intra CUs only.
		 */
		ret = -EIO;
		if (ctx->order == HISTB_VENC_B) {
			ctx->order = HISTB_VENC_B_INTRA;
			ret = histb_venc_v500_retry_job(ctx, status, ctx->rc_decision.start_qp);
			if (!ret) {
				mutex_unlock(&venc->launch_lock);
				return IRQ_HANDLED;
			}
		}
	} else {
		ret = venc->backend->complete(ctx, &feedback);
	}

	/* A delivered slice commits the picture to one attempt. */
	can_retry = !ctx->capture_slices && (!ret || overflow) &&
		    venc->backend->gk6323 && ctx->rc.pending &&
		    ctx->v500_job.active && ctx->v500_job.retry_count < HISTB_VENC_V500_MAX_RETRIES;
	qp = ctx->rc_decision.start_qp;
	if (can_retry && ctx->bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)
		qp = histb_venc_cbr_retry_qp(&ctx->rc_decision, feedback.picture_bits, overflow,
					     ctx->v500_job.slots, ctx->v500_job.retry_count);
	if (!ret && qp == ctx->rc_decision.start_qp)
		ret = histb_venc_commit_frame(ctx, &feedback);

	/* Trace each attempt, but only stage the final CBR sample in shadow mode. */
	if ((ctx->avbr_policy_armed && ctx->avbr_policy->decision.outcome ==
	     HISTB_VENC_AVBR_PREPARED) ||
	    (ctx->avbr_trace_id && trace_histb_venc_avbr_report_enabled()))
		histb_venc_avbr_ingest_report(ctx, raw_status, (!ret || overflow) &&
					      qp == ctx->rc_decision.start_qp);
	ctx->job_aborting = false;
	if (can_retry && overflow && ctx->avbr_active_job &&
	    histb_venc_avbr_retry_open(ctx->avbr_policy))
		qp = ctx->avbr_policy->decision.qp;
	if (qp != ctx->rc_decision.start_qp) {
		ret = histb_venc_v500_retry_job(ctx, status, qp);
		if (!ret) {
			mutex_unlock(&venc->launch_lock);
			return IRQ_HANDLED;
		}
	}

	if (venc->clocks_enabled) {
		writel(status, venc->regs + HISTB_VENC_INTCLR(venc));
		writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
	}

	if (hw_error) {
		dev_err(venc->dev, "%s encode failed, status %#x\n",
			histb_venc_codec(ctx), status);
		if (venc->clocks_enabled) {
			int err = histb_venc_reset_engine(venc);

			if (err)
				dev_err(venc->dev,
					"failed to reset %s encoder: %d\n",
					histb_venc_codec(ctx), err);
		}
	}
	if (ret)
		histb_venc_cancel_rc(ctx, hw_error && (status & venc->backend->int_drop_mask));
	histb_venc_account_job(venc, ret != 0);
	histb_venc_finish_job(ctx, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	mutex_unlock(&venc->launch_lock);

	return IRQ_HANDLED;
}

void histb_venc_abort(struct histb_venc_ctx *ctx)
{
	struct histb_venc_dev *venc = ctx->venc;

	mutex_lock(&venc->launch_lock);
	/* Let an active frame drain; hardware errors and watchdog own reset. */
	ctx->job_aborting = true;
	mutex_unlock(&venc->launch_lock);
}

static int histb_venc_program_v500_snapshot(struct histb_venc_ctx *ctx,
					    const struct histb_venc_v500_job *job)
{
	struct histb_v500_memory *memory = &ctx->v500_memory;
	struct histb_v500_config config = {};
	struct histb_venc_v500_slice slice;
	struct histb_venc_v500_picture picture = {
		.width = ctx->crop.width, .height = ctx->crop.height,
		.poc = job->poc, .reorder = ctx->b_frames,
		.intra = ctx->curr_intra, .qp = ctx->rc_decision.start_qp,
	};
	u32 base = lower_32_bits(memory->dma);
	u32 recon = memory->tiles ? lower_32_bits(memory->tile_dma) : base;
	u32 *image = memory->cpu + memory->image_offset;
	u32 *pointers = memory->cpu + memory->pointers_offset;
	bool hevc = ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC;
	u32 format = ctx->src.pix.pixelformat;
	bool packed = histb_venc_is_packed_yuv(format);
	unsigned int i;
	int ret;

	if (!job->slots || !job->slot_size)
		return -EINVAL;

	if (ctx->order == HISTB_VENC_AHEAD)
		picture.rps = HISTB_V500_ANCHOR;
	else if (histb_venc_is_b(ctx))
		picture.rps = HISTB_V500_BOTH;
	if (hevc)
		ret = histb_venc_v500_hevc_slice(&picture, &slice);
	else
		ret = histb_venc_v500_h264_slice(job->frame_num,
			job->idr_pic_id, ctx->curr_intra, &slice);
	if (ret)
		return ret;
	memset(image, 0, HISTB_V500_IMAGE_SIZE);
	memset(pointers, 0, 32);
	config.control.protocol = hevc ? 2 : 0;
	config.control.profile = ctx->profile == V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE ?
		0 : ctx->profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN ? 1 : 3;
	config.control.width = ctx->crop.width;
	config.control.height = ctx->crop.height;
	if (ctx->split_rows) {
		config.control.split_enable = 1;
		config.control.split_size = ctx->split_rows - 1;
		config.control.low_delay = !!ctx->capture_slices;
	}
	config.control.timeout = 2;
	config.control.ddr_mode = 1;
	config.buffer.source_y = lower_32_bits(job->src_y_dma);
	config.buffer.source_c = lower_32_bits(job->src_c_dma);
	config.buffer.source_stride_y = ctx->src.pix.bytesperline;
	config.buffer.source_stride_c = packed ? 0 : ctx->src.pix.bytesperline;
	/* The V500 command builder translates packed store mode 1 to 6. */
	config.buffer.store = packed ? 1 : 0;
	config.buffer.package = histb_venc_yuv_package(format);
	if (histb_venc_is_planar(format)) {
		u32 chroma_plane = histb_venc_raw_chroma_size(&ctx->src) / 2;

		config.buffer.store = 2;
		config.buffer.source_stride_c /= 2;
		config.buffer.source_v = config.buffer.source_c + chroma_plane;
		if (format == V4L2_PIX_FMT_YVU420)
			swap(config.buffer.source_c, config.buffer.source_v);
	}
	for (i = 0; i < 2; i++) {
		config.buffer.recon_y[i] = recon + i * memory->luma_size * 3 / 2;
		config.buffer.recon_c[i] = config.buffer.recon_y[i] + memory->luma_size;
		config.buffer.tmv[i] = memory->tmv[i];
		config.buffer.pme[i] = memory->pme[i];
	}
	for (i = 0; i < 3; i++)
		config.buffer.pme_info[i] = memory->pme_info[i];
	config.buffer.recon_stride_y = memory->stride;
	config.buffer.recon_stride_c = memory->stride;
	config.buffer.recon_index = job->recon_index;
	config.buffer.pme_index = job->pme_index;
	config.buffer.poc[0] = picture.poc;
	config.buffer.poc[1] = picture.poc ? picture.poc - 1 : 0;
	config.buffer.poc[3] = config.buffer.poc[1];
	config.buffer.poc[4] = picture.poc > 1 ? picture.poc - 2 : 0;
	ret = histb_venc_v500_set_streams(ctx, &config);
	if (ret)
		return ret;
	config.buffer.stream_rp = base + memory->pointers_offset;
	config.buffer.stream_wp = config.buffer.stream_rp + 16;
	config.rc.intra = ctx->curr_intra;
	config.rc.target_bits = ctx->rc_decision.target_bits;
	config.rc.qp = ctx->rc_decision.start_qp;
	config.rc.min_qp = ctx->rc_decision.min_qp;
	config.rc.max_qp = ctx->rc_decision.max_qp;
	config.rc.i_delta = 2;
	config.rc.p_delta = 2;
	config.rc.avbr = ctx->avbr_active_job ? 1 : 0;
	memcpy(config.slice.header, slice.slc_hdr_stream, sizeof(config.slice.header));
	memcpy(config.slice.reorder, slice.reorder_stream, sizeof(config.slice.reorder));
	memcpy(config.slice.marking, slice.marking_stream, sizeof(config.slice.marking));
	memcpy(config.slice.bits, slice.slc_hdr_bits, sizeof(config.slice.bits));
	memcpy(config.slice.cabac, slice.cabac, sizeof(config.slice.cabac));
	config.slice.part1 = slice.part1;
	config.image_dma = base + memory->image_offset;
	histb_v500_configure(ctx->venc->regs, &config, image,
			     memory->cpu + memory->image_offset + HISTB_V500_IMAGE_SIZE,
			     ctx->venc->backend->gk6323);
	histb_v500_set_refresh(image, &ctx->refresh, histb_venc_refresh_index(ctx));
	if (ctx->roi_ctrl)
		histb_v500_set_roi(image, (const void *)ctx->roi_ctrl->p_cur.p_u32);
	if (ctx->b_frames)
		image[0x11c] = 0; /* No temporal MV candidate across reordered pictures. */
	if (histb_venc_is_b(ctx))
		histb_venc_program_b(ctx, image);
	histb_v500_bypass(ctx->venc->regs);
	return 0;
}

static int histb_venc_program_v500_frame(struct histb_venc_ctx *ctx,
					 dma_addr_t src_y, dma_addr_t src_c,
					 dma_addr_t dst, unsigned int size, u64 timestamp)
{
	(void)src_y;
	(void)src_c;
	(void)dst;
	(void)size;
	(void)timestamp;
	return histb_venc_program_v500_snapshot(ctx, &ctx->v500_job);
}

static void histb_venc_start_v500(struct histb_venc_dev *venc)
{
	writel(1, venc->regs + HISTB_VENC_START(venc));
}

static void histb_venc_job_abort(void *priv)
{
	histb_venc_abort(priv);
}

static int histb_venc_plane_dma(struct histb_venc_dev *venc,
				struct vb2_buffer *vb, unsigned int plane,
				size_t required, unsigned int align,
				dma_addr_t *dma)
{
	size_t offset = vb->planes[plane].data_offset;
	size_t size = vb2_plane_size(vb, plane);
	dma_addr_t base;

	if (offset > size || required > size - offset ||
	    vb2_get_plane_payload(vb, plane) < offset + required)
		return -EINVAL;
	base = vb2_dma_contig_plane_dma_addr(vb, plane);
	*dma = base + offset;
	if (*dma < base || *dma + required - 1 < *dma ||
	    upper_32_bits(*dma) ||
	    upper_32_bits(*dma + required - 1) ||
	    !IS_ALIGNED(*dma, align))
		return -EINVAL;
	/* The CV200 identity SMMU aperture is not used in V500 bypass mode. */
	if (!venc->backend->v500_layout &&
	    !histb_media_smmu_dma_range_valid(*dma, required))
		return -ERANGE;
	if (venc->backend->gk6323 &&
	    (!*dma || (u64)*dma + required > SZ_2G))
		return -ERANGE;

	return 0;
}

static void histb_venc_fail_job(struct histb_venc_ctx *ctx)
{
	histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
}

static noinline void histb_venc_avbr_prepare_policy(struct histb_venc_ctx *ctx,
						    unsigned int slots,
						    unsigned int slot_size,
						    bool force_reset)
{
	const struct histb_venc_rc_config *cfg = &ctx->rc.cfg;
	bool hevc = ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC;
	struct histb_venc_avbr_job job = {
		.config = {
			.width = cfg->width, .height = cfg->height,
			.bitrate = cfg->bitrate, .gop = cfg->gop_size,
			.min_qp = ctx->rc_decision.min_qp,
			.max_qp = ctx->rc_decision.max_qp,
			.hevc = hevc,
		},
		.sequence = ctx->src.sequence,
		.actual_qp = ctx->rc_decision.start_qp,
		.actual_target = ctx->rc_decision.target_bits,
		.slot_bytes = slot_size,
		.stream_slots = slots,
		.intra = ctx->curr_intra,
		.reset = force_reset,
	};

	if (!ctx->avbr_policy) {
		ctx->avbr_policy = kvzalloc(sizeof(*ctx->avbr_policy), GFP_KERNEL);
		if (!ctx->avbr_policy)
			return;
	}
	if (ctx->rc.pending && cfg->fps_den)
		job.config.fps = DIV_ROUND_CLOSEST(cfg->fps_num, cfg->fps_den);
	histb_venc_avbr_begin(ctx->avbr_policy, &job);
	ctx->avbr_policy_armed = true;
}

static void histb_venc_prepare_avbr_job(struct histb_venc_ctx *ctx,
					unsigned int slots,
					unsigned int slot_size,
					bool *trace_policy_out)
{
	struct histb_venc_dev *venc = ctx->venc;
	bool trace_policy = venc->backend->gk6323 &&
		trace_histb_venc_avbr_policy_enabled();
	bool want_active = venc->backend->gk6323 && READ_ONCE(avbr_active) &&
		ctx->frame_rc &&
		ctx->bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;

	ctx->avbr_active_job = false;
	*trace_policy_out = trace_policy;

	if (want_active || trace_policy) {
		histb_venc_avbr_prepare_policy(ctx, slots, slot_size, ctx->needs_idr);
		if (want_active && ctx->avbr_policy_armed &&
		    ctx->avbr_policy->decision.outcome == HISTB_VENC_AVBR_PREPARED) {
			ctx->avbr_active_job = true;
			ctx->rc_decision.start_qp = ctx->avbr_policy->decision.qp;
			ctx->rc_decision.target_bits =
				ctx->avbr_policy->decision.target_bits;
			ctx->avbr_policy->job.actual_qp =
				ctx->rc_decision.start_qp;
			ctx->avbr_policy->job.actual_target =
				ctx->rc_decision.target_bits;
		}
	} else if (ctx->avbr_policy) {
		ctx->avbr_policy->valid = false;
	}
}

static void histb_venc_device_run(void *priv)
{
	struct histb_venc_ctx *ctx = priv;
	struct histb_venc_dev *venc = ctx->venc;
	struct vb2_v4l2_buffer *src, *dst;
	dma_addr_t src_y_dma, src_c_dma, dst_dma;
	void *dst_cpu;
	unsigned long flags;
	unsigned int dst_size, slots = 1, slot_size = 0;
	struct histb_venc_q_data *q_data = &ctx->src;
	size_t y_size = histb_venc_raw_luma_size(q_data);
	size_t c_size = histb_venc_raw_chroma_size(q_data);
	bool is_packed = histb_venc_is_packed_yuv(ctx->src.pix.pixelformat);
	bool is_single = histb_venc_is_single_420(ctx->src.pix.pixelformat);
	unsigned int req_planes = is_packed || is_single ? 1 : 2;
	bool trace_policy;
	u64 deadline_ns;
	int ret;

	mutex_lock(&venc->launch_lock);
	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (WARN_ON(!src || !dst)) {
		ctx->job_aborting = false;
		v4l2_m2m_job_finish(venc->m2m_dev, ctx->fh.m2m_ctx);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	if (ctx->job_aborting) {
		ctx->job_aborting = false;
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	if (!venc->clocks_enabled || READ_ONCE(venc->engine_faulted) ||
	    READ_ONCE(venc->removing)) {
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}

	if (ctx->order == HISTB_VENC_WAIT_PAIR)
		src = histb_venc_select_source(ctx, src);
	if (src->vb2_buf.num_planes != req_planes ||
	    (is_single ?
	     histb_venc_plane_dma(venc, &src->vb2_buf, 0, y_size + c_size,
				  16, &src_y_dma) :
	     (histb_venc_plane_dma(venc, &src->vb2_buf, 0, y_size, 16,
				   &src_y_dma) ||
	      (!is_packed && histb_venc_plane_dma(venc, &src->vb2_buf, 1,
						  c_size, 16, &src_c_dma)))) ||
	    histb_venc_dst_plane_dma(venc, &dst->vb2_buf, &dst_dma, &dst_size) ||
	    upper_32_bits(ctx->recon_dma) ||
	    upper_32_bits(ctx->recon_iova)) {
		histb_venc_fail_job(ctx);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	if (is_single)
		src_c_dma = src_y_dma + y_size;
	else if (is_packed)
		src_c_dma = 0;
	dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!dst_cpu) {
		histb_venc_fail_job(ctx);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	dst_cpu += dst->vb2_buf.planes[0].data_offset;

	if (venc->backend->v500_layout) {
		slots = ctx->split_rows ? HISTB_V500_STREAM_SLOTS : 1;
		if (ctx->capture_slices)
			slot_size = ctx->dst.pix.sizeimage - HISTB_VENC_STREAM_META_SIZE;
		else
			slot_size = (dst_size - HISTB_VENC_STREAM_META_SIZE) / slots;
		slot_size = round_down(slot_size, HISTB_VENC_STREAM_ALIGN);
		if (!slot_size) {
			histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
			mutex_unlock(&venc->launch_lock);
			return;
		}
	}

	if (histb_venc_to_src_buf(&src->vb2_buf)->force_keyframe)
		ctx->needs_idr = true;
	if (histb_venc_prepare_rc(ctx)) {
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	histb_venc_prepare_avbr_job(ctx, slots, slot_size, &trace_policy);

	if (histb_venc_clear_dst_meta(venc, dst, dst_cpu, dst_dma, dst_size)) {
		histb_venc_cancel_rc(ctx, false);
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}

	deadline_ns = ktime_get_ns() +
		(u64)HISTB_VENC_WATCHDOG_MS * NSEC_PER_MSEC;
	if (venc->backend->v500_layout) {
		u32 poc = ctx->curr_intra ? 0 : ctx->v500_poc;
		u32 index = ctx->src.sequence;

		if (ctx->b_frames)
			index = ctx->curr_intra ? 0 : ctx->anchors;
		if (ctx->order == HISTB_VENC_AHEAD)
			poc++;
		else if (histb_venc_is_b(ctx)) {
			poc--;
			histb_venc_prepare_b(ctx);
		}
		ctx->v500_job = (struct histb_venc_v500_job) {
			.src_y_dma = src_y_dma,
			.src_c_dma = src_c_dma,
			.dst_dma = dst_dma,
			.dst_cpu = dst_cpu,
			.dst_size = dst_size,
			.frame_num = ctx->frame_num,
			.idr_pic_id = ctx->idr_pic_id,
			.poc = poc,
			.recon_index = index & 1,
			.pme_index = index % 3,
			.slots = slots,
			.slot_size = slot_size,
			.deadline_ns = deadline_ns,
			.retry_count = 0,
			.active = true,
		};
	}

	spin_lock_irqsave(&venc->irqlock, flags);
	if (WARN_ON(venc->curr_ctx)) {
		spin_unlock_irqrestore(&venc->irqlock, flags);
		histb_venc_cancel_rc(ctx, false);
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	venc->curr_ctx = ctx;
	venc->job_count_pending = true;
	venc->watchdog_deadline_ns = deadline_ns;
	spin_unlock_irqrestore(&venc->irqlock, flags);

	writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
	writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTCLR(venc));
	ret = venc->backend->program_frame(ctx, src_y_dma, src_c_dma, dst_dma,
					   dst_size, src->vb2_buf.timestamp);
	if (ret) {
		spin_lock_irqsave(&venc->irqlock, flags);
		venc->curr_ctx = NULL;
		venc->watchdog_deadline_ns = 0;
		spin_unlock_irqrestore(&venc->irqlock, flags);
		histb_venc_account_job(venc, true);
		histb_venc_cancel_rc(ctx, false);
		histb_venc_finish_job(ctx, VB2_BUF_STATE_ERROR);
		mutex_unlock(&venc->launch_lock);
		return;
	}
	if (venc->backend->gk6323 && (trace_policy || trace_histb_venc_avbr_report_enabled() ||
				      trace_histb_venc_avbr_result_enabled())) {
		if (!++venc->avbr_trace_next_id)
			venc->avbr_trace_next_id++;
		ctx->avbr_trace_id = venc->avbr_trace_next_id;
		ctx->avbr_trace_pts = src->vb2_buf.timestamp;
	}
	writel(HISTB_VENC_INT_ALL(venc) | (ctx->capture_slices ? HISTB_V500_SLICE_DONE : 0),
	       venc->regs + HISTB_VENC_INTMASK(venc));
	mod_delayed_work(system_wq, &venc->watchdog_work,
			 msecs_to_jiffies(HISTB_VENC_WATCHDOG_MS));
	/* Publish DMA metadata and register programming before starting VEDU. */
	/* Ensure all relaxed frame setup writes complete before hardware launch. */
	wmb();
	venc->backend->start(venc);
	mutex_unlock(&venc->launch_lock);
}

static int histb_venc_job_ready(void *priv)
{
	struct histb_venc_ctx *ctx = priv;

	if (ctx->b_frames)
		return histb_venc_pair_ready(ctx);
	return !ctx->capture_slices ||
	       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) >= ctx->capture_slices;
}

static const struct v4l2_m2m_ops histb_venc_m2m_ops = {
	.job_ready = histb_venc_job_ready,
	.device_run = histb_venc_device_run,
	.job_abort = histb_venc_job_abort,
};

static int histb_venc_alloc_recon_v500(struct histb_venc_ctx *ctx)
{
	int ret = histb_v500_alloc(ctx->venc->dev, &ctx->v500_memory,
				   ctx->crop.width, ctx->crop.height,
				   ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC,
				   ctx->b_frames);

	if (ret)
		return ret;
	if (ctx->venc->backend->gk6323 &&
	    (!ctx->v500_memory.dma ||
	     (u64)ctx->v500_memory.dma + ctx->v500_memory.size > SZ_2G)) {
		histb_v500_free(ctx->venc->dev, &ctx->v500_memory);
		return -ERANGE;
	}
	return 0;
}

static int histb_venc_runtime_resume(struct device *dev)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	bool enable_venc_irq = false;
	int ret;

	mutex_lock(&venc->launch_lock);
	WRITE_ONCE(venc->engine_faulted, true);
	ret = clk_bulk_prepare_enable(venc->num_clocks, venc->clocks);
	if (ret) {
		mutex_unlock(&venc->launch_lock);
		return ret;
	}

	ret = reset_control_assert(venc->reset);
	if (!ret)
		ret = histb_venc_reset_smmu(venc);
	if (!ret) {
		udelay(5);
		ret = reset_control_deassert(venc->reset);
	}
	if (ret) {
		reset_control_assert(venc->reset);
		if (venc->backend->smmu_reset)
			reset_control_assert(venc->smmu_reset);
		clk_bulk_disable_unprepare(venc->num_clocks, venc->clocks);
		venc->clocks_enabled = false;
		mutex_unlock(&venc->launch_lock);
		return ret;
	}
	udelay(10);

	writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
	writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTCLR(venc));
	venc->clocks_enabled = true;
	if (!venc->irq_enabled) {
		venc->irq_enabled = true;
		enable_venc_irq = true;
	}
	WRITE_ONCE(venc->engine_faulted, false);
	mutex_unlock(&venc->launch_lock);

	if (enable_venc_irq)
		enable_irq(venc->irq);

	return 0;
}

static int histb_venc_runtime_suspend(struct device *dev)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	bool need_disable_irq;
	bool faulted;

	mutex_lock(&venc->launch_lock);
	faulted = READ_ONCE(venc->engine_faulted);
	WRITE_ONCE(venc->engine_faulted, true);
	need_disable_irq = venc->irq_enabled;
	if (need_disable_irq)
		venc->irq_enabled = false;
	mutex_unlock(&venc->launch_lock);

	if (need_disable_irq)
		disable_irq(venc->irq);
	else
		synchronize_irq(venc->irq);

	mutex_lock(&venc->launch_lock);
	if (!faulted && venc->clocks_enabled) {
		writel(0, venc->regs + HISTB_VENC_INTMASK(venc));
		writel(HISTB_VENC_INT_ALL(venc), venc->regs + HISTB_VENC_INTCLR(venc));
	}
	reset_control_assert(venc->reset);
	if (venc->backend->smmu_reset)
		reset_control_assert(venc->smmu_reset);
	if (venc->clocks_enabled) {
		clk_bulk_disable_unprepare(venc->num_clocks, venc->clocks);
		venc->clocks_enabled = false;
	}
	mutex_unlock(&venc->launch_lock);

	return 0;
}

static void histb_venc_set_paused(struct histb_venc_dev *venc, bool paused)
{
	lockdep_assert_held(&venc->lock);
	if (venc->m2m_paused == paused)
		return;

	venc->m2m_paused = paused;
	if (paused)
		v4l2_m2m_suspend(venc->m2m_dev);
	else
		v4l2_m2m_resume(venc->m2m_dev);
}

static int __maybe_unused histb_venc_suspend(struct device *dev)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&venc->lock);
	histb_venc_set_paused(venc, true);
	synchronize_irq(venc->irq);
	cancel_delayed_work_sync(&venc->watchdog_work);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		histb_venc_set_paused(venc, false);

	return ret;
}

static int __maybe_unused histb_venc_resume(struct device *dev)
{
	struct histb_venc_dev *venc = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&venc->lock);
	ret = pm_runtime_force_resume(dev);
	if (ret)
		histb_vb2_m2m_error_streaming_queues(&venc->vfd);
	/* device_run rejects jobs until runtime resume restores the clocks. */
	histb_venc_set_paused(venc, false);

	return ret;
}

static const struct dev_pm_ops histb_venc_pm_ops = {
	SET_RUNTIME_PM_OPS(histb_venc_runtime_suspend,
			   histb_venc_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(histb_venc_suspend, histb_venc_resume)
};

static void histb_venc_device_release(struct v4l2_device *v4l2_dev)
{
	struct histb_venc_dev *venc =
		container_of(v4l2_dev, struct histb_venc_dev, v4l2_dev);

	if (venc->m2m_dev)
		v4l2_m2m_release(venc->m2m_dev);
	if (venc->smmu_prepared)
		histb_media_smmu_release_identity(&venc->smmu);
	histb_media_rmem_put(venc->rmem);
	clk_bulk_put(venc->num_clocks, venc->clocks);
	put_device(venc->dev);
	kfree(venc);
}

static const struct histb_venc_backend histb_venc_v500_backend = {
	.name = "mv310-v500",
	.status_reg = HISTB_V500_STATUS, .int_mask_reg = HISTB_V500_INT_MASK,
	.int_clear_reg = HISTB_V500_INT_CLEAR, .start_reg = HISTB_V500_START,
	.int_all = 0xcd, .int_drop_mask = BIT(2) | HISTB_VENC_INT_BITS_OVERFLOW,
	.num_clocks = 3, .core_clock = "core",
	.core_reset = "core", .smmu_reset = "smmu",
	.min_width = 256, .min_height = 128, .hevc = true,
	.v500_layout = true, .setup = histb_venc_setup_v500,
	.reset_smmu = histb_venc_reset_smmu_v500,
	.alloc_recon = histb_venc_alloc_recon_v500,
	.program_frame = histb_venc_program_v500_frame,
	.complete = histb_venc_complete_v500,
	.start = histb_venc_start_v500,
};

static const struct histb_venc_backend histb_venc_gk6323_backend = {
	.name = "gk6323-v500",
	.status_reg = HISTB_V500_STATUS, .int_mask_reg = HISTB_V500_INT_MASK,
	.int_clear_reg = HISTB_V500_INT_CLEAR, .start_reg = HISTB_V500_START,
	.int_all = 0xcd, .int_drop_mask = BIT(2) | HISTB_VENC_INT_BITS_OVERFLOW,
	.num_clocks = 3, .core_clock = "core",
	.core_reset = "core", .smmu_reset = "smmu",
	.min_width = 256, .min_height = 128, .hevc = true,
	.packed_yuv = true, .v500_layout = true, .gk6323 = true,
	.multislice = true, .roi = true,
	.setup = histb_venc_setup_v500,
	.reset_smmu = histb_venc_reset_smmu_v500,
	.alloc_recon = histb_venc_alloc_recon_v500,
	.program_frame = histb_venc_program_v500_frame,
	.complete = histb_venc_complete_v500,
	.start = histb_venc_start_v500,
};

static int histb_venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_venc_dev *venc;
	int ret;

	venc = kzalloc(sizeof(*venc), GFP_KERNEL);
	if (!venc)
		return -ENOMEM;

	venc->dev = get_device(dev);
	venc->backend = of_device_get_match_data(dev);
	if (!venc->backend) {
		ret = -ENODEV;
		goto err_free;
	}
	venc->num_clocks = venc->backend->num_clocks;
	venc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(venc->regs)) {
		ret = PTR_ERR(venc->regs);
		goto err_free;
	}

	/* The embedded clock array can be freed before devres teardown. */
	venc->clocks[0].id = venc->backend->core_clock;
	venc->clocks[1].id = "axi";
	venc->clocks[2].id = "smmu";
	ret = clk_bulk_get(dev, venc->num_clocks, venc->clocks);
	if (ret) {
		dev_err_probe(dev, ret, "failed to get clocks\n");
		goto err_free;
	}

	venc->reset = devm_reset_control_get_exclusive(dev,
						       venc->backend->core_reset);
	if (IS_ERR(venc->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(venc->reset),
				    "failed to get reset\n");
		goto err_clocks;
	}
	if (venc->backend->smmu_reset) {
		venc->smmu_reset = devm_reset_control_get_exclusive(dev,
								 venc->backend->smmu_reset);
		if (IS_ERR(venc->smmu_reset)) {
			ret = dev_err_probe(dev, PTR_ERR(venc->smmu_reset),
					    "failed to get SMMU reset\n");
			goto err_clocks;
		}
	}

	if (venc->backend->gk6323 && device_iommu_mapped(dev)) {
		ret = dev_err_probe(dev, -EINVAL,
				    "GK6323 VENC requires physical SMMU bypass\n");
		goto err_clocks;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err_probe(dev, ret, "failed to set DMA mask\n");
		goto err_clocks;
	}
	ret = venc->backend->setup(venc);
	if (ret) {
		dev_err_probe(dev, ret, "failed to set up encoder backend\n");
		goto err_clocks;
	}
	venc->rmem = histb_media_rmem_get(dev);
	if (IS_ERR(venc->rmem)) {
		ret = dev_err_probe(dev, PTR_ERR(venc->rmem),
				    "failed to get the encoder memory pool\n");
		goto err_smmu;
	}

	venc->irq = platform_get_irq(pdev, 0);
	if (venc->irq < 0) {
		ret = venc->irq;
		goto err_mem;
	}

	mutex_init(&venc->lock);
	mutex_init(&venc->launch_lock);
	spin_lock_init(&venc->irqlock);
	INIT_DELAYED_WORK(&venc->watchdog_work, histb_venc_watchdog);
	platform_set_drvdata(pdev, venc);

	ret = devm_request_threaded_irq(dev, venc->irq, NULL,
					histb_venc_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), venc);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_mem;
	}

	ret = v4l2_device_register(dev, &venc->v4l2_dev);
	if (ret)
		goto err_irq;

	venc->m2m_dev = v4l2_m2m_init(&histb_venc_m2m_ops);
	if (IS_ERR(venc->m2m_dev)) {
		ret = PTR_ERR(venc->m2m_dev);
		venc->m2m_dev = NULL;
		goto unregister_v4l2;
	}
	venc->v4l2_dev.release = histb_venc_device_release;

	strscpy(venc->vfd.name, "histb-venc", sizeof(venc->vfd.name));
	venc->vfd.fops = &histb_venc_fops;
	venc->vfd.ioctl_ops = &histb_venc_ioctl_ops;
	venc->vfd.v4l2_dev = &venc->v4l2_dev;
	venc->vfd.lock = &venc->lock;
	venc->vfd.release = video_device_release_empty;
	venc->vfd.vfl_dir = VFL_DIR_M2M;
	venc->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE |
				V4L2_CAP_STREAMING;
	venc->vfd.entity.function = MEDIA_ENT_F_PROC_VIDEO_ENCODER;
	video_set_drvdata(&venc->vfd, venc);

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = device_add_group(dev, &histb_venc_attr_group);
	if (ret)
		goto disable_runtime_pm;

	ret = video_register_device(&venc->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto remove_group;

	dev_info(dev, "registered as /dev/%s\n",
		 video_device_node_name(&venc->vfd));
	return 0;

remove_group:
	device_remove_group(dev, &histb_venc_attr_group);
disable_runtime_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	v4l2_m2m_release(venc->m2m_dev);
	venc->m2m_dev = NULL;
unregister_v4l2:
	v4l2_device_unregister(&venc->v4l2_dev);
err_irq:
	devm_free_irq(dev, venc->irq, venc);
err_mem:
	histb_media_rmem_put(venc->rmem);
err_smmu:
	if (venc->smmu_prepared)
		histb_media_smmu_release_identity(&venc->smmu);
err_clocks:
	clk_bulk_put(venc->num_clocks, venc->clocks);
err_free:
	put_device(venc->dev);
	kfree(venc);
	return ret;
}

static void histb_venc_shutdown(struct platform_device *pdev)
{
	histb_venc_suspend(&pdev->dev);
}

static void histb_venc_remove(struct platform_device *pdev)
{
	struct histb_venc_dev *venc = platform_get_drvdata(pdev);

	mutex_lock(&venc->lock);
	WRITE_ONCE(venc->removing, true);
	histb_vb2_m2m_unregister(&venc->vfd);
	v4l2_device_disconnect(&venc->v4l2_dev);
	histb_venc_set_paused(venc, true);
	synchronize_irq(venc->irq);
	cancel_delayed_work_sync(&venc->watchdog_work);
	histb_venc_v4l2_release_pm_refs(venc);
	pm_runtime_dont_use_autosuspend(venc->dev);
	pm_runtime_disable(venc->dev);
	if (!pm_runtime_status_suspended(venc->dev))
		histb_venc_runtime_suspend(venc->dev);
	devm_free_irq(venc->dev, venc->irq, venc);
	device_remove_group(venc->dev, &histb_venc_attr_group);
	mutex_unlock(&venc->lock);
	v4l2_device_unregister(&venc->v4l2_dev);
	v4l2_device_put(&venc->v4l2_dev);
}

static const struct of_device_id histb_venc_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-venc",
	  .data = &histb_venc_cv200_backend },
	{ .compatible = "hisilicon,hi3798mv310-venc",
	  .data = &histb_venc_v500_backend },
	{ .compatible = "goke,gk6323v100c-venc",
	  .data = &histb_venc_gk6323_backend },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_venc_of_match);

static struct platform_driver histb_venc_driver = {
	.probe = histb_venc_probe,
	.remove = histb_venc_remove,
	.shutdown = histb_venc_shutdown,
	.driver = {
		.name = "histb-venc",
		.of_match_table = histb_venc_of_match,
		.pm = &histb_venc_pm_ops,
	},
};
module_platform_driver(histb_venc_driver);

MODULE_DESCRIPTION("Hi3798CV200, Hi3798MV310 and GK6323V100C H.264/HEVC encoders");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
