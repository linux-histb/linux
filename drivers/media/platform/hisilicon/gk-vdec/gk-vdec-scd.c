// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDEC Start-Code Detector (SCD, 0xf8c39c00, GIC SPI 104).
 *
 * Shares the VDH cluster clock/wrapper (0xf8c3a000), local SMMU (0xf8c3d000),
 * and hardware submission mutex with VDH/MDMA0/BPD.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "gk-vdec.h"

#define GK_SCD_PHYS_BASE	0xf8c39c00U
#define GK_SCD_PHYS_SIZE	0x00000400U
#define GK_SCD_SPI_HWIRQ	104U

/* SCD register map (0xf8c39c00) */
#define GK_SCD_START		0x00U
#define GK_SCD_IRQ_MASK		0x04U
#define GK_SCD_IRQ_CLEAR	0x08U
#define GK_SCD_IRQ_PENDING	0x0cU
#define GK_SCD_MODE		0x14U
#define GK_SCD_PRE_LSB		0x18U
#define GK_SCD_PRE_MSB		0x1cU
#define GK_SCD_DOWN		0x20U
#define GK_SCD_UP		0x24U
#define GK_SCD_UP_WORDS		0x28U
#define GK_SCD_SEG_FIRST	0x2cU
#define GK_SCD_SEG_LIMIT	0x30U
#define GK_SCD_SEG_INIT		0x34U
#define GK_SCD_JOB_ZERO		0x38U
#define GK_SCD_PRE_VALID	0x3cU
#define GK_SCD_UP_STATUS	0x40U
#define GK_SCD_NEXT_WORD	0x44U
#define GK_SCD_REPORT_48	0x48U
#define GK_SCD_REPORT_4C	0x4cU

#define GK_SCD_MAX_DOWN		1024U
#define GK_SCD_MAX_UP		4096U
#define GK_SCD_TIMEOUT_MS	500U

struct gk_scd_down_entry {
	__le32 first;
	__le32 rsvd0;
	__le32 last;
	__le32 rsvd1;
	__le32 next_word;
};

struct gk_scd_up_entry {
	__le32 seg_addr;
	__le32 consumed;
	__le32 flags;
};

static u32 gk_scd_codec_mode(unsigned int factory_codec)
{
	switch (factory_codec) {
	case 1:
	case 2:
	case 16:
	case 17:
		return 0;
	case 3:
		return 2;
	case 4:
		return 3;
	case 7:
	case 19:
		return 6;
	default:
		return factory_codec & 0xfU;
	}
}

static u32 gk_scd_load_le(const u8 *bytes, unsigned int count)
{
	u32 word = 0;
	unsigned int i;

	for (i = 0; i < count; i++)
		word |= (u32)bytes[i] << (8 * i);
	return word;
}

static irqreturn_t gk_vdec_scd_irq(int irq, void *data)
{
	struct gk_vdec_dev *vdec = data;
	unsigned long flags;
	u32 pending;

	pending = readl(vdec->scd + GK_SCD_IRQ_PENDING);
	if (!(pending & BIT(0)))
		return IRQ_NONE;

	spin_lock_irqsave(&vdec->irq_lock, flags);
	if (vdec->scd_active) {
		vdec->scd_irq_pending = pending;
		vdec->scd_pre_lsb = readl(vdec->scd + GK_SCD_PRE_LSB);
		vdec->scd_pre_msb = readl(vdec->scd + GK_SCD_PRE_MSB);
		vdec->scd_pre_valid = readl(vdec->scd + GK_SCD_PRE_VALID);
		vdec->scd_up_status = readl(vdec->scd + GK_SCD_UP_STATUS);
		vdec->scd_next_word = readl(vdec->scd + GK_SCD_NEXT_WORD);
		vdec->scd_report_48 = readl(vdec->scd + GK_SCD_REPORT_48);
		vdec->scd_report_4c = readl(vdec->scd + GK_SCD_REPORT_4C);
		vdec->scd_active = false;
		atomic64_inc(&vdec->scd_irqs);
		complete(&vdec->scd_done);
	}
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
	readl(vdec->scd + GK_SCD_IRQ_PENDING);
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	return IRQ_HANDLED;
}

static int gk_vdec_hw_scd_scan_locked(struct gk_vdec_dev *vdec,
				      const struct gk_vdec_scd_job *job,
				      const struct gk_vdec_scd_span *spans,
				      unsigned int span_count,
				      struct gk_vdec_scd_result *res)
{
	struct gk_scd_down_entry *down;
	unsigned long flags, rem;
	u32 limit, mode, mmu_fault, mmu_rd, mmu_wr;
	unsigned int i;
	int ret = 0;

	lockdep_assert_held(&vdec->hw_lock);

	if (!vdec->scd || !job || !spans || !res)
		return -EINVAL;
	memset(res, 0, sizeof(*res));

	if (!span_count || span_count > GK_SCD_MAX_DOWN ||
	    !job->up_records || job->up_records > GK_SCD_MAX_UP ||
	    !job->down_cpu ||
	    job->segment_bytes < 4 ||
	    job->segment_bytes > U32_MAX - job->segment_dma ||
	    ((job->segment_dma | job->segment_bytes | job->segment_cursor) & 3U) ||
	    ((job->down_dma | job->up_dma) & 15U) ||
	    job->factory_codec > 19 || job->avs_flags > 3)
		return -EINVAL;

	limit = job->segment_dma + job->segment_bytes;
	if (job->segment_cursor < job->segment_dma || job->segment_cursor >= limit)
		return -EINVAL;

	down = job->down_cpu;
	for (i = 0; i < span_count; i++) {
		u32 next_dma;

		if (!spans[i].byte_count ||
		    spans[i].byte_count - 1 > U32_MAX - spans[i].input_dma)
			return -EINVAL;
		next_dma = (i + 1 < span_count) ?
			(job->down_dma + (i + 1) * sizeof(*down)) : 0;
		down[i].first = cpu_to_le32(spans[i].input_dma);
		down[i].rsvd0 = 0;
		down[i].last = cpu_to_le32(spans[i].input_dma + spans[i].byte_count - 1);
		down[i].rsvd1 = 0;
		down[i].next_word = cpu_to_le32(next_dma >> 2);
	}

	if (vdec->suspended || vdec->removing)
		return vdec->removing ? -ENODEV : -EBUSY;
	ret = gk_vdec_hw_prepare_cluster(vdec);
	if (ret)
		return ret;

	/* Mask, clear and drain stale SCD & SMMU IRQs before arming */
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	if (vdec->scd_irq > 0)
		synchronize_irq(vdec->scd_irq);
	if (vdec->smmu_irq > 0)
		synchronize_irq(vdec->smmu_irq);

	spin_lock_irqsave(&vdec->irq_lock, flags);
	reinit_completion(&vdec->scd_done);
	vdec->scd_active = true;
	vdec->scd_irq_pending = 0;
	vdec->irq_mmu_fault = 0;
	vdec->irq_mmu_rd = 0;
	vdec->irq_mmu_wr = 0;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	mode = 0x2200U | ((u32)job->avs_flags << 7) |
	       (((0x80098U >> job->factory_codec) & 1U) << 4) |
	       gk_scd_codec_mode(job->factory_codec);

	writel(job->down_dma >> 2, vdec->scd + GK_SCD_DOWN);
	writel(job->up_dma >> 2, vdec->scd + GK_SCD_UP);
	writel(job->up_records * 3U, vdec->scd + GK_SCD_UP_WORDS);
	writel(job->segment_dma >> 2, vdec->scd + GK_SCD_SEG_FIRST);
	writel(limit >> 2, vdec->scd + GK_SCD_SEG_LIMIT);
	writel(job->segment_cursor, vdec->scd + GK_SCD_SEG_INIT);
	writel(0, vdec->scd + GK_SCD_JOB_ZERO);
	writel(mode, vdec->scd + GK_SCD_MODE);
	writel(gk_scd_load_le(job->carry, 4), vdec->scd + GK_SCD_PRE_LSB);
	writel(gk_scd_load_le(job->carry + 4, 2), vdec->scd + GK_SCD_PRE_MSB);
	writel(0, vdec->mmu + GK_MMU_MASK);
	writel(0, vdec->scd + GK_SCD_IRQ_MASK);

	/* Ensure descriptor & input writes are visible before 0->1 start edge */
	wmb();
	writel(0, vdec->scd + GK_SCD_START);
	writel(1, vdec->scd + GK_SCD_START);

	if (vdec->scd_irq > 0) {
		rem = wait_for_completion_timeout(&vdec->scd_done,
						  msecs_to_jiffies(GK_SCD_TIMEOUT_MS));
	} else {
		u32 p = 0;
		int poll_rc = readl_poll_timeout(vdec->scd + GK_SCD_IRQ_PENDING,
						 p, p & BIT(0), 20,
						 GK_SCD_TIMEOUT_MS * 1000);
		rem = poll_rc ? 0 : 1;
		if (!poll_rc) {
			spin_lock_irqsave(&vdec->irq_lock, flags);
			vdec->scd_irq_pending = p;
			vdec->scd_pre_lsb = readl(vdec->scd + GK_SCD_PRE_LSB);
			vdec->scd_pre_msb = readl(vdec->scd + GK_SCD_PRE_MSB);
			vdec->scd_pre_valid = readl(vdec->scd + GK_SCD_PRE_VALID);
			vdec->scd_up_status = readl(vdec->scd + GK_SCD_UP_STATUS);
			vdec->scd_next_word = readl(vdec->scd + GK_SCD_NEXT_WORD);
			vdec->scd_report_48 = readl(vdec->scd + GK_SCD_REPORT_48);
			vdec->scd_report_4c = readl(vdec->scd + GK_SCD_REPORT_4C);
			vdec->scd_active = false;
			spin_unlock_irqrestore(&vdec->irq_lock, flags);
			writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
		}
	}

	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);

	spin_lock_irqsave(&vdec->irq_lock, flags);
	if (vdec->scd_active) {
		u32 p = readl(vdec->scd + GK_SCD_IRQ_PENDING);

		vdec->scd_active = false;
		if (p & BIT(0)) {
			vdec->scd_irq_pending = p;
			vdec->scd_pre_lsb = readl(vdec->scd + GK_SCD_PRE_LSB);
			vdec->scd_pre_msb = readl(vdec->scd + GK_SCD_PRE_MSB);
			vdec->scd_pre_valid = readl(vdec->scd + GK_SCD_PRE_VALID);
			vdec->scd_up_status = readl(vdec->scd + GK_SCD_UP_STATUS);
			vdec->scd_next_word = readl(vdec->scd + GK_SCD_NEXT_WORD);
			vdec->scd_report_48 = readl(vdec->scd + GK_SCD_REPORT_48);
			vdec->scd_report_4c = readl(vdec->scd + GK_SCD_REPORT_4C);
			writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
		}
	}
	mmu_fault = vdec->irq_mmu_fault;
	mmu_rd = vdec->irq_mmu_rd;
	mmu_wr = vdec->irq_mmu_wr;
	{
		u32 raw_mmu = readl(vdec->mmu + GK_MMU_RAW) & GK_MMU_FAULTS;

		if (raw_mmu) {
			if (!mmu_fault) {
				mmu_rd = readl(vdec->mmu + GK_MMU_FAULT_RD_NS);
				mmu_wr = readl(vdec->mmu + GK_MMU_FAULT_WR_NS);
			}
			mmu_fault |= raw_mmu;
			writel(raw_mmu, vdec->mmu + GK_MMU_CLEAR);
		}
	}
	res->pending = vdec->scd_irq_pending;
	res->up_status = vdec->scd_up_status;
	res->count = vdec->scd_up_status & 0xffffU;
	res->status_top = vdec->scd_up_status >> 22;
	res->next_address = vdec->scd_next_word << 2;
	res->report_48 = vdec->scd_report_48;
	res->report_4c = vdec->scd_report_4c;
	res->pre_valid = vdec->scd_pre_valid;
	res->mmu_fault = mmu_fault;
	res->mmu_rd = mmu_rd;
	res->mmu_wr = mmu_wr;
	memset(res->carry, 0xff, sizeof(res->carry));
	res->carry_bytes = 0;
	for (i = 0; i < 6 && (vdec->scd_pre_valid & BIT(i)); i++) {
		u32 w = i < 4 ? vdec->scd_pre_lsb : vdec->scd_pre_msb;

		res->carry[i] = (u8)(w >> (8 * (i % 4)));
		res->carry_bytes++;
	}
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	dma_rmb();

	if (mmu_fault || !rem || !(res->pending & BIT(0))) {
		/*
		 * Quiesce and reset VDH/SCD cluster after timeout or SMMU fault,
		 * then restore cluster clock and SMMU page table.
		 */
		if (gk_vdec_hw_recover(vdec, GK_WRAP_RESET_SCD))
			return -EIO;
		gk_vdec_hw_reprogram_smmu(vdec);
		writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
		writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
		ret = mmu_fault ? -EIO : -ETIMEDOUT;
	} else {
		if (res->next_address == limit)
			res->next_address = job->segment_dma;
	}

	return ret;
}

int gk_vdec_hw_scd_scan(struct gk_vdec_dev *vdec,
			const struct gk_vdec_scd_job *job,
			const struct gk_vdec_scd_span *spans,
			unsigned int span_count,
			struct gk_vdec_scd_result *res)
{
	int ret;

	mutex_lock(&vdec->hw_lock);
	ret = gk_vdec_hw_scd_scan_locked(vdec, job, spans, span_count, res);
	mutex_unlock(&vdec->hw_lock);
	return ret;
}

struct gk_scd_selftest {
	struct gk_vdec_dev *vdec;
	struct gk_vdec_dma_buf down_buf;
	struct gk_vdec_dma_buf up_buf;
	struct gk_vdec_dma_buf in_buf;
	struct gk_vdec_dma_buf seg_buf;
	struct gk_vdec_scd_job job;
	char *buf;
	int len;
	int fails;
};

static void scd_selftest_run_basic(struct gk_scd_selftest *st)
{
	struct gk_vdec_dev *vdec = st->vdec;
	struct gk_vdec_scd_job *job = &st->job;
	struct gk_vdec_scd_span spans[3] = {};
	struct gk_vdec_scd_result res = {};
	struct gk_scd_up_entry *up = st->up_buf.cpu;
	u8 *in_bytes = st->in_buf.cpu;
	u8 *seg_bytes = st->seg_buf.cpu;
	u64 irq0;
	unsigned int i;
	int ret;

	/*
	 * T1: H.264 Annex-B multi-span (3 spans) with 4B/3B start codes & emulation
	 * prevention (00 00 03 01 must NOT trigger false start code).
	 */
	memset(in_bytes, 0, SZ_4K);
	memset(seg_bytes, 0xcc, SZ_4K);
	memset(up, 0, SZ_16K);
	{
		static const u8 s0[] = {
			0x00, 0x00, 0x00, 0x01, 0x67, 0x64, 0x00, 0x1f,
			0x00, 0x00, 0x03, 0x01, 0xaa, 0xbb, 0xcc, 0xdd,
		};
		static const u8 s1[] = {
			0x00, 0x00, 0x01, 0x68, 0xee, 0x3c, 0xb0, 0x00,
			0x00, 0x00, 0x01, 0x65,
		};
		static const u8 s2[] = {
			0xb8, 0x42, 0xff, 0x86, 0x00, 0x00, 0x00, 0x01,
			0x41, 0x9a, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
		};
		memcpy(in_bytes + 0, s0, sizeof(s0));
		memcpy(in_bytes + 64, s1, sizeof(s1));
		memcpy(in_bytes + 128, s2, sizeof(s2));
		spans[0] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma), sizeof(s0) };
		spans[1] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma) + 64, sizeof(s1) };
		spans[2] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma) + 128, sizeof(s2) };
	}
	memset(job, 0, sizeof(*job));
	job->factory_codec = 0; /* H.264 */
	job->down_cpu = st->down_buf.cpu;
	job->down_dma = lower_32_bits(st->down_buf.dma);
	job->up_dma = lower_32_bits(st->up_buf.dma);
	job->up_records = 64;
	job->segment_dma = lower_32_bits(st->seg_buf.dma);
	job->segment_bytes = SZ_4K;
	job->segment_cursor = job->segment_dma;
	memset(job->carry, 0xff, sizeof(job->carry));

	irq0 = atomic64_read(&vdec->scd_irqs);
	ret = gk_vdec_hw_scd_scan(vdec, job, spans, 3, &res);
	{
		bool ok = !ret && res.count >= 4 &&
			  (vdec->scd_irq <= 0 || atomic64_read(&vdec->scd_irqs) > irq0);
		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T1-H264-3Span: rc=%d irqs=+%lld cnt=%u top=%#x next=%#x (+%u) r48=%#x r4c=%#x carry=%u\n",
					 ok ? "PASS" : "FAIL", ret,
					 atomic64_read(&vdec->scd_irqs) - irq0,
					 res.count, res.status_top, res.next_address,
					 res.next_address - job->segment_dma,
					 res.report_48, res.report_4c, res.carry_bytes);
		for (i = 0; i < min_t(unsigned int, res.count, 6); i++) {
			u32 a = le32_to_cpu(up[i].seg_addr);
			u32 c = le32_to_cpu(up[i].consumed);
			u32 f = le32_to_cpu(up[i].flags);
			u32 off = (a >= job->segment_dma && a < job->segment_dma + SZ_4K) ?
				(a - job->segment_dma) : 0xffffffffU;
			u8 b0 = off < SZ_4K - 4 ? seg_bytes[off] : 0;
			u8 b1 = off < SZ_4K - 4 ? seg_bytes[off + 1] : 0;
			u8 b2 = off < SZ_4K - 4 ? seg_bytes[off + 2] : 0;
			u8 b3 = off < SZ_4K - 4 ? seg_bytes[off + 3] : 0;

			st->len += sysfs_emit_at(st->buf, st->len,
						 "  UP[%u]: off=%u consumed=%#x flags=%#x bytes=%02x %02x %02x %02x\n",
						 i, off, c, f, b0, b1, b2, b3);
		}
		if (!ok)
			st->fails++;
	}

	/* T2: HEVC Annex-B scan (factory_codec=19 -> mode=6) */
	memset(in_bytes, 0, SZ_4K);
	memset(seg_bytes, 0xcc, SZ_4K);
	memset(up, 0, SZ_16K);
	{
		static const u8 hevc_bs[] = {
			0x00, 0x00, 0x00, 0x01, 0x40, 0x01, 0x0c, 0x01,
			0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01, 0x01,
			0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xc1, 0x72,
			0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0xaf, 0x08,
			0x11, 0x22, 0x33, 0x44,
		};
		memcpy(in_bytes, hevc_bs, sizeof(hevc_bs));
		spans[0] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma), sizeof(hevc_bs) };
	}
	job->factory_codec = 19; /* HEVC */
	job->segment_cursor = job->segment_dma;
	memset(job->carry, 0xff, sizeof(job->carry));
	ret = gk_vdec_hw_scd_scan(vdec, job, spans, 1, &res);
	{
		bool ok = !ret && res.count >= 4;

		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T2-HEVC: rc=%d cnt=%u next=+%u r48=%#x r4c=%#x\n",
					 ok ? "PASS" : "FAIL", ret, res.count,
					 res.next_address - job->segment_dma,
					 res.report_48, res.report_4c);
		if (!ok)
			st->fails++;
	}

	/* T3: Split start code carry across two jobs (00 00 00 | 01 65 ...) */
	memset(in_bytes, 0, SZ_4K);
	memset(seg_bytes, 0xcc, SZ_4K);
	memset(up, 0, SZ_16K);
	{
		static const u8 part_a[] = { 0x00, 0x00, 0x00, 0x01, 0x67, 0x11, 0x22, 0x00, 0x00, 0x00 };
		static const u8 part_b[] = { 0x01, 0x65, 0x88, 0x99, 0xaa, 0xbb, 0x00, 0x00, 0x01, 0x41, 0x12, 0x34 };
		struct gk_vdec_scd_result res_a = {}, res_b = {};
		int rc_a, rc_b;
		bool ok;

		memcpy(in_bytes, part_a, sizeof(part_a));
		memcpy(in_bytes + 64, part_b, sizeof(part_b));
		job->factory_codec = 0;
		job->segment_cursor = job->segment_dma;
		memset(job->carry, 0xff, sizeof(job->carry));
		spans[0] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma), sizeof(part_a) };
		rc_a = gk_vdec_hw_scd_scan(vdec, job, spans, 1, &res_a);

		memcpy(job->carry, res_a.carry, sizeof(job->carry));
		job->segment_cursor = ALIGN(res_a.next_address, 4);
		if (job->segment_cursor >= job->segment_dma + job->segment_bytes)
			job->segment_cursor = job->segment_dma;
		spans[0] = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma) + 64, sizeof(part_b) };
		rc_b = gk_vdec_hw_scd_scan(vdec, job, spans, 1, &res_b);

		ok = !rc_a && !rc_b && res_a.carry_bytes >= 3 && res_b.count >= 2;
		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T3-SplitCarry: rc_a=%d cnt_a=%u carry=%u(%02x%02x%02x%02x%02x%02x) rc_b=%d cnt_b=%u\n",
					 ok ? "PASS" : "FAIL", rc_a, res_a.count, res_a.carry_bytes,
					 res_a.carry[0], res_a.carry[1], res_a.carry[2],
					 res_a.carry[3], res_a.carry[4], res_a.carry[5],
					 rc_b, res_b.count);
		if (!ok)
			st->fails++;
	}
}

static void scd_selftest_run_ring_and_smmu(struct gk_scd_selftest *st)
{
	struct gk_vdec_dev *vdec = st->vdec;
	struct gk_vdec_scd_job *job = &st->job;
	struct gk_vdec_scd_span span = {};
	struct gk_vdec_scd_result res = {};
	struct gk_scd_up_entry *up = st->up_buf.cpu;
	u8 *in_bytes = st->in_buf.cpu;
	u8 *seg_bytes = st->seg_buf.cpu;
	int ret;

	/* T4: Output ring wraparound (cursor = limit - 64, write 96 bytes) */
	memset(in_bytes, 0, SZ_4K);
	memset(seg_bytes, 0xee, SZ_4K);
	memset(up, 0, SZ_16K);
	{
		static const u8 wrap_bs[96] = {
			0x00, 0x00, 0x00, 0x01, 0x67, 0xaa, 0xbb, 0xcc,
			0xdd, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
			0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
			0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
			0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
			0x28, 0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x2e, 0x2f,
			0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
			0x38, 0x39, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f,
			0x00, 0x00, 0x00, 0x01, 0x68, 0xde, 0xad, 0xbe,
			0xef, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
			0x00, 0x00, 0x00, 0x01, 0x65, 0x99, 0x88, 0x77,
			0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x00, 0xff,
		};
		u32 end_off, u0, u1, u2;
		bool wrapped;

		memcpy(in_bytes, wrap_bs, sizeof(wrap_bs));
		job->factory_codec = 0;
		job->segment_cursor = job->segment_dma + SZ_4K - 64;
		memset(job->carry, 0xff, sizeof(job->carry));
		span = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma), sizeof(wrap_bs) };
		ret = gk_vdec_hw_scd_scan(vdec, job, &span, 1, &res);

		end_off = (res.report_4c >= job->segment_dma &&
			   res.report_4c < job->segment_dma + SZ_4K) ?
			  (res.report_4c - job->segment_dma) : 0xffffffffU;
		u0 = le32_to_cpu(up[0].seg_addr) - job->segment_dma;
		u1 = le32_to_cpu(up[1].seg_addr) - job->segment_dma;
		u2 = le32_to_cpu(up[2].seg_addr) - job->segment_dma;
		wrapped = !ret && res.count >= 3 &&
			  u0 == SZ_4K - 63 && u1 == 1 && u2 == 17 &&
			  end_off == 32 &&
			  seg_bytes[SZ_4K - 60] == 0x67 &&
			  seg_bytes[4] == 0x68 && seg_bytes[20] == 0x65;
		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T4-RingWrap: rc=%d cnt=%u start=+%u next44=+%u end4c=+%u up=(%u,%u,%u) tail=%02x%02x%02x%02x%02x head=%02x%02x%02x%02x%02x\n",
					 wrapped ? "PASS" : "FAIL", ret, res.count,
					 job->segment_cursor - job->segment_dma,
					 res.next_address - job->segment_dma, end_off,
					 u0, u1, u2,
					 seg_bytes[SZ_4K - 64], seg_bytes[SZ_4K - 63],
					 seg_bytes[SZ_4K - 62], seg_bytes[SZ_4K - 61],
					 seg_bytes[SZ_4K - 60],
					 seg_bytes[0], seg_bytes[1], seg_bytes[2],
					 seg_bytes[3], seg_bytes[4]);
		if (!wrapped)
			st->fails++;
	}

	/*
	 * T5: Positive VDH SMMU (0xf8c3d000) non-1:1 IOVA translation proof!
	 * Map unmapped IOVA 0x00090000 (PFN 0x90) -> in_buf.dma, run SCD with
	 * input=0x00090000, confirm exact start-code detection via remapped PTE.
	 */
	memset(seg_bytes, 0xcc, SZ_4K);
	memset(up, 0, SZ_16K);
	{
		__le32 *pt = vdec->smmu_pt.cpu;
		u32 remap_iova = 0x00090000U;
		u32 pfn = remap_iova >> GK_VDEC_SMMU_PAGE_SHIFT;
		bool ok;

		job->factory_codec = 0;
		job->segment_cursor = job->segment_dma;
		memset(job->carry, 0xff, sizeof(job->carry));
		span = (struct gk_vdec_scd_span) { remap_iova, 96 };

		/*
		 * Hold active_users + hw_lock across PTE install + scan + teardown
		 * and abort cleanly if suspended so we never unmask 0xf8c3d000
		 * while VDEC is suspended or wrapper clocks are gated.
		 */
		ret = gk_vdec_hw_get(vdec);
		if (!ret) {
			mutex_lock(&vdec->hw_lock);
			if (vdec->suspended || gk_vdec_hw_prepare_cluster(vdec)) {
				ret = -EBUSY;
			} else {
				u32 addr = lower_32_bits(st->in_buf.dma);

				pt[pfn] = cpu_to_le32((addr & GK_VDEC_SMMU_PAGE_MASK) | BIT(0));
				gk_vdec_hw_reprogram_smmu(vdec);
				ret = gk_vdec_hw_scd_scan_locked(vdec, job, &span, 1, &res);
				pt[pfn] = 0;
				if (!vdec->pending_reset)
					gk_vdec_hw_reprogram_smmu(vdec);
			}
			mutex_unlock(&vdec->hw_lock);
			gk_vdec_hw_put(vdec);
		}

		ok = !ret && res.count >= 3 && !res.mmu_fault &&
		     seg_bytes[4] == 0x67 && seg_bytes[68] == 0x68;
		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T5-SMMU-RemapIOVA: rc=%d iova=%#x cnt=%u fault=%#x bytes=%02x,%02x\n",
					 ok ? "PASS" : "FAIL", ret, remap_iova,
					 res.count, res.mmu_fault, seg_bytes[4], seg_bytes[68]);
		if (!ok)
			st->fails++;
	}

	/*
	 * T6: Positive VDH SMMU (0xf8c3d000) controlled fault attribution proof!
	 * Submit unmapped IOVA 0x00080000 (PFN 0x80, PTE=0) with VDH/MDMA idle.
	 * Confirm VDH SMMU SPI 149 captures FAULT_RD_NS == 0x00080000.
	 */
	{
		u32 bad_iova = 0x00080000U;
		bool ok;

		job->factory_codec = 0;
		job->segment_cursor = job->segment_dma;
		memset(job->carry, 0xff, sizeof(job->carry));
		span = (struct gk_vdec_scd_span) { bad_iova, 32 };
		ret = gk_vdec_hw_scd_scan(vdec, job, &span, 1, &res);
		ok = (ret == -EIO) && res.mmu_fault &&
		     ((res.mmu_rd & GK_VDEC_SMMU_PAGE_MASK) == bad_iova);
		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T6-SMMU-FaultAttr: rc=%d fault=%#x rd=%#x wr=%#x\n",
					 ok ? "PASS" : "FAIL", ret, res.mmu_fault,
					 res.mmu_rd, res.mmu_wr);
		if (!ok)
			st->fails++;
	}

	/* T7: Post-fault clean recovery scan */
	memset(seg_bytes, 0xcc, SZ_4K);
	memset(up, 0, SZ_16K);
	job->factory_codec = 0;
	job->segment_cursor = job->segment_dma;
	memset(job->carry, 0xff, sizeof(job->carry));
	span = (struct gk_vdec_scd_span) { lower_32_bits(st->in_buf.dma), 96 };
	ret = gk_vdec_hw_scd_scan(vdec, job, &span, 1, &res);
	{
		bool ok = !ret && res.count >= 3 && !res.mmu_fault &&
			  seg_bytes[4] == 0x67 && seg_bytes[68] == 0x68;

		st->len += sysfs_emit_at(st->buf, st->len,
					 "[%s] T7-PostFault-Recovery: rc=%d cnt=%u fault=%#x\n",
					 ok ? "PASS" : "FAIL", ret, res.count, res.mmu_fault);
		if (!ok)
			st->fails++;
	}
}

static ssize_t scd_selftest_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(dev);
	struct gk_scd_selftest st = {
		.vdec = vdec,
		.buf = buf,
	};
	u32 ack_mask = 0;
	unsigned int i;
	int ret;

	if (!vdec->scd)
		return sysfs_emit(buf, "SCD not mapped\n");

	/* hw_get() may restart the scheduler after a failed system resume. */
	guard(mutex)(&vdec->dev_mutex);
	ret = gk_vdec_hw_get(vdec);
	if (ret)
		return ret;

	/* Allocate coherent buffers inside VDH SMMU 1:1 range */
	if (gk_vdec_dma_alloc(vdec, &st.down_buf, SZ_4K, false) ||
	    gk_vdec_dma_alloc(vdec, &st.up_buf, SZ_16K, false) ||
	    gk_vdec_dma_alloc(vdec, &st.in_buf, SZ_4K, false) ||
	    gk_vdec_dma_alloc(vdec, &st.seg_buf, SZ_4K, false)) {
		st.len += sysfs_emit_at(buf, st.len, "FAIL: dma_alloc\n");
		goto out_free;
	}

	/* Probe 0: wrapper reset bits BIT(0..3) handshake check */
	mutex_lock(&vdec->hw_lock);
	if (!vdec->suspended && !gk_vdec_hw_prepare_cluster(vdec)) {
		for (i = 0; i < 4; i++) {
			if (gk_vdec_hw_recover(vdec, BIT(i)))
				break;
			ack_mask |= BIT(i);
		}
		if (!vdec->pending_reset)
			gk_vdec_hw_reprogram_smmu(vdec);
	}
	mutex_unlock(&vdec->hw_lock);
	st.len += sysfs_emit_at(buf, st.len,
				"PROBE scd_irq=%d wrap_reset_ack_mask=%#x scd_reset_bit=%#x\n",
				vdec->scd_irq, ack_mask, (u32)GK_WRAP_RESET_SCD);

	if (ack_mask != GENMASK(3, 0)) {
		st.len += sysfs_emit_at(buf, st.len, "FAIL: wrapper reset\n");
		goto out_free;
	}

	scd_selftest_run_basic(&st);
	scd_selftest_run_ring_and_smmu(&st);

	st.len += sysfs_emit_at(buf, st.len, "SUMMARY: fails=%d scd_irqs=%lld\n",
				st.fails, atomic64_read(&vdec->scd_irqs));

out_free:
	if (st.seg_buf.cpu)
		gk_vdec_dma_free(vdec, &st.seg_buf);
	if (st.in_buf.cpu)
		gk_vdec_dma_free(vdec, &st.in_buf);
	if (st.up_buf.cpu)
		gk_vdec_dma_free(vdec, &st.up_buf);
	if (st.down_buf.cpu)
		gk_vdec_dma_free(vdec, &st.down_buf);
	gk_vdec_hw_put(vdec);
	return st.len;
}
DEVICE_ATTR_ADMIN_RO(scd_selftest);

int gk_vdec_scd_init(struct gk_vdec_dev *vdec, struct platform_device *pdev)
{
	struct device *dev = vdec->dev;
	struct resource *res;
	int ret;

	init_completion(&vdec->scd_done);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scd");
	if (res)
		vdec->scd = devm_ioremap_resource(dev, res);
	else
		vdec->scd = devm_ioremap(dev, GK_SCD_PHYS_BASE, GK_SCD_PHYS_SIZE);
	if (IS_ERR_OR_NULL(vdec->scd)) {
		dev_warn(dev, "SCD aperture unavailable, disabling SCD\n");
		vdec->scd = NULL;
		return 0;
	}

	vdec->scd_irq = platform_get_irq_byname_optional(pdev, "scd");
	if (vdec->scd_irq < 0) {
		struct device_node *ic = of_irq_find_parent(dev->of_node);

		if (ic) {
			struct of_phandle_args oirq = {
				.np = ic,
				.args_count = 3,
				.args = { 0, GK_SCD_SPI_HWIRQ, IRQ_TYPE_LEVEL_HIGH },
			};
			vdec->scd_irq = irq_create_of_mapping(&oirq);
			of_node_put(ic);
		}
	}

	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);

	if (vdec->scd_irq > 0) {
		ret = devm_request_irq(dev, vdec->scd_irq, gk_vdec_scd_irq,
				       IRQF_SHARED, GK_VDEC_NAME "-scd", vdec);
		if (ret) {
			dev_warn(dev, "SCD IRQ %d request failed (%d), using poll\n",
				 vdec->scd_irq, ret);
			vdec->scd_irq = 0;
		} else {
			vdec->scd_irq_req = true;
		}
	}

	dev_info(dev, "GK6323V100C SCD initialized (irq=%d reset_bit=%#x)\n",
		 vdec->scd_irq, (u32)GK_WRAP_RESET_SCD);
	return 0;
}

void gk_vdec_scd_quiesce_irqs(struct gk_vdec_dev *vdec)
{
	if (!vdec->scd)
		return;
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
	if (vdec->scd_irq_req)
		synchronize_irq(vdec->scd_irq);
}

void gk_vdec_scd_free_irq(struct gk_vdec_dev *vdec)
{
	if (!vdec->scd_irq_req)
		return;
	devm_free_irq(vdec->dev, vdec->scd_irq, vdec);
	vdec->scd_irq_req = false;
}

void gk_vdec_scd_suspend(struct gk_vdec_dev *vdec)
{
	if (!vdec->scd)
		return;
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
	if (vdec->scd_irq > 0)
		disable_irq(vdec->scd_irq);
}

void gk_vdec_scd_resume(struct gk_vdec_dev *vdec)
{
	if (!vdec->scd)
		return;
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_MASK);
	writel(BIT(0), vdec->scd + GK_SCD_IRQ_CLEAR);
	if (vdec->scd_irq > 0)
		enable_irq(vdec->scd_irq);
}
