// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH hardware engine, wrapper clock/reset, and local SMMU.
 *
 * Hardware clock, reset, IRQ, and VDH/BPD register control for GK6323V100C.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "gk-vdec.h"
#include "gk-vdec-tables.h"

/* VDH core registers (0xf8c30000) */
#define GK_CORE_CFG		0x0008
#define GK_CORE_CFG2		0x0014
#define GK_BSP_CLEAR		0x0024
#define GK_BSP_MASK		0x0028
#define GK_CURRENT_SLOT		0x002c
#define GK_PXP_STATUS		0x0030
#define GK_PXP_CLEAR		0x0034
#define GK_PXP_MASK		0x0038
#define GK_REPORT_COUNT		0x0040

#define GK_SLOT_BASE(s)		(0x0100 + ((s) << 5))
#define GK_SLOT_BSP_START(s)	(GK_SLOT_BASE(s) + 0x00)
#define GK_SLOT_CFG(s)		(GK_SLOT_BASE(s) + 0x04)
#define GK_SLOT_DOWN(s)		(GK_SLOT_BASE(s) + 0x08)
#define GK_SLOT_PXP_START(s)	(GK_SLOT_BASE(s) + 0x10)

#define GK_SLOT_CANCEL		BIT(28)
#define GK_SLOT_ACK		GENMASK(30, 29)
#define GK_SLOT_ID		GENMASK(27, 12)
#define GK_SLOT_INNER_RAM	(BIT(9) | BIT(8))

#define GK_PXP_DONE		BIT(17)
#define GK_PXP_ERROR		BIT(18)
#define GK_PXP_PARTIAL		BIT(19)
#define GK_PXP_CAUSES		(GK_PXP_DONE | GK_PXP_ERROR | GK_PXP_PARTIAL)
#define GK_PXP_ID		GENMASK(15, 0)
#define GK_PXP_SLOT		GENMASK(26, 24)

/* VDH wrapper registers (0xf8c3a000) */
#define GK_WRAP_CLOCK		0x0004
#define GK_WRAP_CLOCK_MASK	0x3fffU
#define GK_WRAP_CLOCK_VAL	0x2aaaU
#define GK_WRAP_REQ		0x000c
#define GK_WRAP_ACK		0x0014

/* MDMA0 registers (0xf8c3a600) */
#define GK_MDMA_START		0x0600
#define GK_MDMA_MSG		0x0604
#define GK_MDMA_CFG		0x0608
#define GK_MDMA_TAG		0x060c
#define GK_MDMA_CANCEL		0x0610
#define GK_MDMA_MASK		0x0614
#define GK_MDMA_CLEAR		0x0618
#define GK_MDMA_STATUS		0x061c
#define GK_MDMA_DONE		BIT(0)
#define GK_MDMA_CANCEL_ACK	BIT(16)

/*
 * GK6323V100C VC-1 Bit-Plane Decoder (BPD) at wrapper + 0x700 (0xf8c3a700),
 * verified against factory bpd_open / bpd_process / bpd_cancel.
 */
#define GK_BPD_OFF		0x0700U
#define GK_BPD_START		0x00U
#define GK_BPD_CFG(n)		(0x04U + (n) * 4U)
#define GK_BPD_INT_MASK		0x34U
#define GK_BPD_STATE		0x40U
#define GK_BPD_STATE_DONE	BIT(0)
#define GK_BPD_STATE_ERROR	BIT(1)
#define GK_BPD_OUT0		0x50U
#define GK_BPD_OUT1		0x54U
#define GK_BPD_CANCEL		0x58U
#define GK_BPD_INT_CLR		0x5cU

/* CRG register (0xf8a22000 + 0x78) */
#define GK_CRG_VDH_CLK		0x0078
#define GK_CRG_VDH_FIELDS	(GENMASK(17, 12) | GENMASK(9, 8))

/* VDH local SMMU translation control (register offsets in gk-vdec.h) */
/* Enable SMMU translation + fault IRQ (BIT(3)) with 4-entry PTW prefetch (3 << 16). */
#define GK_MMU_TRANSLATE	((3U << 16) | 8U)

#define GK_HW_TIMEOUT_MS	2000U

static irqreturn_t gk_vdec_pxp_irq(int irq, void *data)
{
	struct gk_vdec_dev *vdec = data;
	unsigned long flags;
	u32 status;

	status = readl(vdec->core + GK_PXP_STATUS);
	if (!(status & GK_PXP_CAUSES))
		return IRQ_NONE;

	spin_lock_irqsave(&vdec->irq_lock, flags);
	if (vdec->irq_active) {
		vdec->irq_pxp_status = status;
		vdec->irq_reports = readl(vdec->core + GK_REPORT_COUNT) & 0xffff;
		vdec->irq_active = false;
		complete(&vdec->job_done);
	}
	writel((status & GK_PXP_CAUSES) >> 17, vdec->core + GK_PXP_CLEAR);
	readl(vdec->core + GK_PXP_STATUS);
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	return IRQ_HANDLED;
}

static irqreturn_t gk_vdec_smmu_irq(int irq, void *data)
{
	struct gk_vdec_dev *vdec = data;
	unsigned long flags;
	u32 fault, rd, wr;

	fault = readl(vdec->mmu + GK_MMU_STATUS) & GK_MMU_FAULTS;
	if (!fault)
		return IRQ_NONE;

	rd = readl(vdec->mmu + GK_MMU_FAULT_RD_NS);
	wr = readl(vdec->mmu + GK_MMU_FAULT_WR_NS);
	dev_err_ratelimited(vdec->dev,
			    "VDH SMMU fault=%#x rd=%#x wr=%#x\n",
			    fault, rd, wr);

	spin_lock_irqsave(&vdec->irq_lock, flags);
	vdec->irq_mmu_fault |= fault;
	vdec->irq_mmu_rd = rd;
	vdec->irq_mmu_wr = wr;
	if (vdec->mdma_tag)
		complete(&vdec->mdma_done);
	if (vdec->scd_active) {
		vdec->scd_active = false;
		complete(&vdec->scd_done);
	}
	/*
	 * Mask SMMU fault IRQs until the active job finishes/aborts and
	 * reprograms the SMMU, preventing SPI 149 fault storms.
	 */
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	readl(vdec->mmu + GK_MMU_STATUS);
	if (vdec->irq_active) {
		vdec->irq_active = false;
		complete(&vdec->job_done);
	}
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	return IRQ_HANDLED;
}

static int gk_vdec_open_clock(struct gk_vdec_dev *vdec)
{
	u32 val;
	int ret;

	ret = regmap_update_bits(vdec->crg, GK_CRG_VDH_CLK,
				 GK_CRG_VDH_FIELDS, 0);
	if (ret)
		return ret;

	val = readl(vdec->wrap + GK_WRAP_CLOCK);
	val = (val & ~GK_WRAP_CLOCK_MASK) | GK_WRAP_CLOCK_VAL;
	writel(val, vdec->wrap + GK_WRAP_CLOCK);
	return 0;
}

static void gk_vdec_close_clock(struct gk_vdec_dev *vdec)
{
	u32 val = readl(vdec->wrap + GK_WRAP_CLOCK);

	/*
	 * Gate VDH sub-block functional clocks while keeping the CRG APB
	 * register interface clocked so shared IRQs (SPI 104) remain safe.
	 */
	writel(val & ~GK_WRAP_CLOCK_MASK, vdec->wrap + GK_WRAP_CLOCK);
	readl(vdec->wrap + GK_WRAP_CLOCK);
}

static int gk_vdec_ensure_clock(struct gk_vdec_dev *vdec)
{
	if ((readl(vdec->wrap + GK_WRAP_CLOCK) & GK_WRAP_CLOCK_MASK) !=
	    GK_WRAP_CLOCK_VAL)
		return gk_vdec_open_clock(vdec);
	return 0;
}

static int gk_vdec_wrap_reset_bit(struct gk_vdec_dev *vdec, u32 bit,
				  const char *name)
{
	u32 req, ack;
	int rise, fall, ret;

	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		return ret;

	req = readl(vdec->wrap + GK_WRAP_REQ);
	writel(req | bit, vdec->wrap + GK_WRAP_REQ);
	rise = readl_poll_timeout(vdec->wrap + GK_WRAP_ACK, ack,
				  ack & bit, 30, 30000);
	writel(readl(vdec->wrap + GK_WRAP_REQ) & ~bit,
	       vdec->wrap + GK_WRAP_REQ);
	fall = readl_poll_timeout(vdec->wrap + GK_WRAP_ACK, ack,
				  !(ack & bit), 30, 30000);
	if (rise || fall) {
		dev_err(vdec->dev,
			"%s reset timeout: bit=%#x rise=%d fall=%d ack=%#x\n",
			name, bit, rise, fall, ack);
		return rise ?: fall;
	}

	return gk_vdec_ensure_clock(vdec);
}

static int gk_vdec_hw_reset(struct gk_vdec_dev *vdec)
{
	u32 bsp_mask, pxp_mask;
	int ret;

	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		return ret;

	bsp_mask = readl(vdec->core + GK_BSP_MASK);
	pxp_mask = readl(vdec->core + GK_PXP_MASK);

	ret = gk_vdec_wrap_reset_bit(vdec, GK_WRAP_RESET_VDH, "VDH");
	if (ret)
		return ret;

	writel(bsp_mask, vdec->core + GK_BSP_MASK);
	writel(pxp_mask, vdec->core + GK_PXP_MASK);
	return 0;
}

static void gk_vdec_program_smmu(struct gk_vdec_dev *vdec)
{
	u32 pt_dma = lower_32_bits(vdec->smmu_pt.dma);

	/* Ensure any PTE updates in coherent memory complete before enabling */
	wmb();
	writel(0, vdec->mmu + GK_MMU_CTRL);
	writel(pt_dma, vdec->mmu + GK_MMU_SCB_TTBR);
	writel(pt_dma, vdec->mmu + GK_MMU_ROOT);
	writel(lower_32_bits(vdec->smmu_rd_sink.dma), vdec->mmu + GK_MMU_RD_SINK);
	writel(lower_32_bits(vdec->smmu_wr_sink.dma), vdec->mmu + GK_MMU_WR_SINK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	writel(0, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_TRANSLATE, vdec->mmu + GK_MMU_CTRL);
}

static bool gk_vdec_smmu_ready(struct gk_vdec_dev *vdec)
{
	u32 pt_dma = lower_32_bits(vdec->smmu_pt.dma);

	return readl(vdec->mmu + GK_MMU_CTRL) == GK_MMU_TRANSLATE &&
	       readl(vdec->mmu + GK_MMU_SCB_TTBR) == pt_dma &&
	       readl(vdec->mmu + GK_MMU_ROOT) == pt_dma;
}

/* Never restart DMA or enable translations after an unacknowledged reset. */
int gk_vdec_hw_recover(struct gk_vdec_dev *vdec, u32 mask)
{
	u32 peripherals;

	lockdep_assert_held(&vdec->hw_lock);
	vdec->pending_reset |= mask | GK_WRAP_RESET_VDH;
	peripherals = vdec->pending_reset & ~GK_WRAP_RESET_VDH;
	while (peripherals) {
		u32 bit = BIT(__ffs(peripherals));

		peripherals &= ~bit;
		if (!gk_vdec_wrap_reset_bit(vdec, bit, "VDH peripheral"))
			vdec->pending_reset &= ~bit;
	}
	if (!gk_vdec_hw_reset(vdec))
		vdec->pending_reset &= ~GK_WRAP_RESET_VDH;
	if (!vdec->pending_reset)
		return 0;

	gk_vdec_close_clock(vdec);
	return -EIO;
}

int gk_vdec_hw_prepare_cluster(struct gk_vdec_dev *vdec)
{
	int ret = gk_vdec_ensure_clock(vdec);

	if (ret)
		return ret;
	if (vdec->pending_reset && gk_vdec_hw_recover(vdec, vdec->pending_reset))
		return -EIO;
	if (!gk_vdec_smmu_ready(vdec))
		gk_vdec_program_smmu(vdec);
	return 0;
}

static int gk_vdec_hw_resume_locked(struct gk_vdec_dev *vdec);

int gk_vdec_hw_get(struct gk_vdec_dev *vdec)
{
	bool resumed = false;
	int ret = 0;

	lockdep_assert_held(&vdec->dev_mutex);
	mutex_lock(&vdec->hw_lock);
	if (vdec->removing) {
		ret = -ENODEV;
		goto unlock;
	}
	if (vdec->suspended) {
		if (!vdec->resume_failed || gk_vdec_hw_resume_locked(vdec)) {
			ret = -EIO;
			goto unlock;
		}
		resumed = true;
	}
	if (!vdec->active_users) {
		ret = gk_vdec_open_clock(vdec);
		if (!ret && vdec->pending_reset)
			ret = gk_vdec_hw_recover(vdec, vdec->pending_reset);
		if (!ret)
			gk_vdec_program_smmu(vdec);
	}
	if (!ret)
		vdec->active_users++;
unlock:
	mutex_unlock(&vdec->hw_lock);
	/* Resuming the scheduler may submit a job inline and take hw_lock. */
	if (resumed)
		v4l2_m2m_resume(vdec->m2m_dev);
	return ret;
}

void gk_vdec_hw_put(struct gk_vdec_dev *vdec)
{
	mutex_lock(&vdec->hw_lock);
	if (vdec->active_users > 0) {
		vdec->active_users--;
		if (vdec->active_users == 0 && !vdec->suspended &&
		    !vdec->removing)
			gk_vdec_close_clock(vdec);
	}
	mutex_unlock(&vdec->hw_lock);
}

void gk_vdec_hw_reprogram_smmu(struct gk_vdec_dev *vdec)
{
	gk_vdec_program_smmu(vdec);
}

/* MDMA0 shares the VDH wrapper clock, SMMU and submission lock. */
static irqreturn_t gk_vdec_mdma_irq(int irq, void *data)
{
	struct gk_vdec_dev *vdec = data;
	void __iomem *wrap = vdec->wrap;
	unsigned long flags;
	u16 tag;

	if (!(readl(wrap + GK_MDMA_STATUS) & GK_MDMA_DONE))
		return IRQ_NONE;

	spin_lock_irqsave(&vdec->irq_lock, flags);
	tag = readl(wrap + GK_MDMA_TAG);
	writel(GK_MDMA_DONE, wrap + GK_MDMA_CLEAR);
	readl(wrap + GK_MDMA_STATUS);
	if (vdec->mdma_tag && tag == vdec->mdma_tag)
		complete(&vdec->mdma_done);
	spin_unlock_irqrestore(&vdec->irq_lock, flags);
	return IRQ_HANDLED;
}

int gk_vdec_hw_mdma(struct gk_vdec_dev *vdec, dma_addr_t msg)
{
	void __iomem *wrap = vdec->wrap;
	unsigned long flags, rem;
	u32 status;
	u16 tag;
	int ret;

	if (vdec->mdma_irq <= 0)
		return -EOPNOTSUPP;
	if (!IS_ALIGNED(msg, 16) || !gk_vdec_dma_ok(msg, GK_VDEC_DOWN_SIZE))
		return -EINVAL;

	mutex_lock(&vdec->hw_lock);
	if (vdec->suspended || vdec->removing) {
		ret = vdec->removing ? -ENODEV : -EBUSY;
		goto unlock;
	}
	ret = gk_vdec_hw_prepare_cluster(vdec);
	if (ret)
		goto unlock;
	gk_vdec_program_smmu(vdec);
	tag = ++vdec->job_seq;
	if (!tag)
		tag = ++vdec->job_seq;

	writel(GK_MDMA_DONE, wrap + GK_MDMA_MASK);
	writel(GK_MDMA_DONE, wrap + GK_MDMA_CLEAR);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	synchronize_irq(vdec->mdma_irq);
	if (vdec->smmu_irq > 0)
		synchronize_irq(vdec->smmu_irq);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	reinit_completion(&vdec->mdma_done);
	vdec->mdma_tag = tag;
	vdec->irq_mmu_fault = 0;
	vdec->irq_mmu_rd = 0;
	vdec->irq_mmu_wr = 0;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	writel(lower_32_bits(msg) >> 4, wrap + GK_MDMA_MSG);
	writel(1, wrap + GK_MDMA_CFG);
	writel(tag, wrap + GK_MDMA_TAG);
	writel(0, vdec->mmu + GK_MMU_MASK);
	writel(0, wrap + GK_MDMA_MASK);
	writel(0, wrap + GK_MDMA_START);
	writel(1, wrap + GK_MDMA_START);

	rem = wait_for_completion_timeout(&vdec->mdma_done, msecs_to_jiffies(GK_HW_TIMEOUT_MS));
	writel(GK_MDMA_DONE, wrap + GK_MDMA_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	vdec->mdma_tag = 0;
	{
		u32 raw_mmu = readl(vdec->mmu + GK_MMU_RAW) & GK_MMU_FAULTS;

		if (raw_mmu) {
			if (!vdec->irq_mmu_fault) {
				vdec->irq_mmu_rd = readl(vdec->mmu + GK_MMU_FAULT_RD_NS);
				vdec->irq_mmu_wr = readl(vdec->mmu + GK_MMU_FAULT_WR_NS);
			}
			vdec->irq_mmu_fault |= raw_mmu;
			writel(raw_mmu, vdec->mmu + GK_MMU_CLEAR);
		}
	}
	status = vdec->irq_mmu_fault;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);
	if (!rem || status) {
		u32 mmu_fault = status;
		u32 ack = 0;
		int cancel_rc;

		writel(1, wrap + GK_MDMA_CANCEL);
		cancel_rc = readl_poll_timeout(wrap + GK_MDMA_STATUS, ack,
					       ack & GK_MDMA_CANCEL_ACK,
					       30, 300000);
		if ((cancel_rc || mmu_fault) &&
		    gk_vdec_hw_recover(vdec, GK_WRAP_RESET_MDMA)) {
			ret = -EIO;
			goto unlock;
		}
		writel(GK_MDMA_DONE, wrap + GK_MDMA_MASK);
		gk_vdec_program_smmu(vdec);
		ret = cancel_rc || mmu_fault ? -EIO : -ETIMEDOUT;
	}
	writel(GK_MDMA_DONE, wrap + GK_MDMA_CLEAR);
unlock:
	mutex_unlock(&vdec->hw_lock);
	return ret;
}

static int gk_vdec_hw_cancel(struct gk_vdec_dev *vdec, u32 slot, u16 id)
{
	u32 before = readl(vdec->core + GK_SLOT_CFG(slot));
	u32 after = before;
	int ret;

	if (FIELD_GET(GK_SLOT_ID, before) != id)
		return -EIO;
	if ((before & GK_SLOT_ACK) == GK_SLOT_ACK)
		return 0;
	if (!(before & GK_SLOT_CANCEL))
		writel(before | GK_SLOT_CANCEL, vdec->core + GK_SLOT_CFG(slot));
	ret = readl_poll_timeout(vdec->core + GK_SLOT_CFG(slot), after,
				 (after & GK_SLOT_ACK) == GK_SLOT_ACK,
				 30, 300000);
	dev_dbg(vdec->dev, "VDH cancel slot=%u id=%u before=%#x after=%#x rc=%d\n",
		 slot, id, before, after, ret);
	return ret;
}

static int gk_vdec_hw_abort(struct gk_vdec_dev *vdec, u32 slot, u16 id)
{
	int ret = gk_vdec_hw_cancel(vdec, slot, id);

	if (gk_vdec_hw_recover(vdec, GK_WRAP_RESET_VDH) || ret)
		return -EIO;
	gk_vdec_program_smmu(vdec);
	return 0;
}

int gk_vdec_hw_submit(struct gk_vdec_dev *vdec, dma_addr_t down_dma,
		      bool inner_ram, struct gk_vdec_hw_result *res)
{
	unsigned long flags, rem;
	u32 slot, slot_cfg;
	u16 id;
	int ret = 0;

	memset(res, 0, sizeof(*res));
	if (!gk_vdec_dma_ok(down_dma, GK_VDEC_DOWN_SIZE) ||
	    !IS_ALIGNED(down_dma, 16))
		return -EINVAL;

	mutex_lock(&vdec->hw_lock);
	if (vdec->suspended || vdec->removing) {
		ret = vdec->removing ? -ENODEV : -EBUSY;
		goto unlock;
	}

	/* Ensure wrapper clock gate (0xf8c3a004[13:0] = 0x2aaa) and SMMU stay programmed */
	ret = gk_vdec_hw_prepare_cluster(vdec);
	if (ret)
		goto unlock;

	slot = readl(vdec->core + GK_CURRENT_SLOT) & 7U;
	id = ++vdec->job_seq;
	if (!id)
		id = ++vdec->job_seq;

	/* Mask, clear and drain any stale pending PXP/BSP/SMMU IRQs before arming */
	writel(0x40, vdec->core + GK_CORE_CFG2);
	writel(0xb0003, vdec->core + GK_CORE_CFG);
	writel(1, vdec->core + GK_BSP_MASK);
	writel(1, vdec->core + GK_BSP_CLEAR);
	writel(7, vdec->core + GK_PXP_MASK);
	writel(7, vdec->core + GK_PXP_CLEAR);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	if (vdec->pxp_irq > 0)
		synchronize_irq(vdec->pxp_irq);
	if (vdec->smmu_irq > 0)
		synchronize_irq(vdec->smmu_irq);

	spin_lock_irqsave(&vdec->irq_lock, flags);
	reinit_completion(&vdec->job_done);
	vdec->irq_pxp_status = 0;
	vdec->irq_reports = 0;
	vdec->irq_mmu_fault = 0;
	vdec->irq_mmu_rd = 0;
	vdec->irq_mmu_wr = 0;
	vdec->irq_active = true;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	slot_cfg = FIELD_PREP(GK_SLOT_ID, id);
	if (inner_ram)
		slot_cfg |= GK_SLOT_INNER_RAM;
	writel(slot_cfg, vdec->core + GK_SLOT_CFG(slot));
	writel(lower_32_bits(down_dma) >> 4, vdec->core + GK_SLOT_DOWN(slot));
	writel(0, vdec->core + GK_PXP_MASK);
	writel(0, vdec->mmu + GK_MMU_MASK);
	/* Make the DOWN message visible before starting the slot. */
	wmb();
	writel(1, vdec->core + GK_SLOT_BSP_START(slot));
	writel(1, vdec->core + GK_SLOT_PXP_START(slot));

	rem = wait_for_completion_timeout(&vdec->job_done,
					  msecs_to_jiffies(GK_HW_TIMEOUT_MS));
	writel(7, vdec->core + GK_PXP_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);

	spin_lock_irqsave(&vdec->irq_lock, flags);
	if (vdec->irq_active) {
		u32 raw = readl(vdec->core + GK_PXP_STATUS);

		vdec->irq_active = false;
		if (raw & GK_PXP_CAUSES) {
			vdec->irq_pxp_status = raw;
			vdec->irq_reports =
				readl(vdec->core + GK_REPORT_COUNT) & 0xffff;
			writel((raw & GK_PXP_CAUSES) >> 17,
			       vdec->core + GK_PXP_CLEAR);
		}
	}
	res->pxp_status = vdec->irq_pxp_status;
	res->reports = vdec->irq_reports;
	{
		u32 raw_mmu = readl(vdec->mmu + GK_MMU_RAW) & GK_MMU_FAULTS;

		if (raw_mmu) {
			if (!vdec->irq_mmu_fault) {
				vdec->irq_mmu_rd = readl(vdec->mmu + GK_MMU_FAULT_RD_NS);
				vdec->irq_mmu_wr = readl(vdec->mmu + GK_MMU_FAULT_WR_NS);
			}
			vdec->irq_mmu_fault |= raw_mmu;
			writel(raw_mmu, vdec->mmu + GK_MMU_CLEAR);
		}
	}
	res->mmu_fault = vdec->irq_mmu_fault;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	dma_rmb();

	if (!rem && !(res->pxp_status & GK_PXP_CAUSES) && !res->mmu_fault) {
		res->timed_out = true;
		dev_err(vdec->dev,
			"VDH timeout slot=%u id=%u cur_slot=%#x slot_cfg=%#x pxp=%#x\n",
			slot, id, readl(vdec->core + GK_CURRENT_SLOT),
			readl(vdec->core + GK_SLOT_CFG(slot)),
			readl(vdec->core + GK_PXP_STATUS));
		ret = gk_vdec_hw_abort(vdec, slot, id) ?: -ETIMEDOUT;
	} else if (res->mmu_fault || !(res->pxp_status & GK_PXP_CAUSES) ||
		   FIELD_GET(GK_PXP_ID, res->pxp_status) != id ||
		   FIELD_GET(GK_PXP_SLOT, res->pxp_status) != slot) {
		dev_err_ratelimited(vdec->dev,
			"VDH job failed slot=%u id=%u pxp=%#x reports=%u fault=%#x\n",
			slot, id, res->pxp_status, res->reports, res->mmu_fault);
		ret = gk_vdec_hw_abort(vdec, slot, id) ?: -EIO;
	} else if (res->pxp_status & (GK_PXP_ERROR | GK_PXP_PARTIAL)) {
		/*
		 * Preserve already-reconstructed macroblocks in DRAM and let
		 * the caller conceal damaged ranges via MDMA0. If VDH did not
		 * also signal DONE, cancel/reset VDH so the next job starts
		 * from a clean hardware state.
		 */
		dev_dbg(vdec->dev,
			"VDH partial/error slot=%u id=%u pxp=%#x reports=%u\n",
			slot, id, res->pxp_status, res->reports);
		if (!(res->pxp_status & GK_PXP_DONE))
			ret = gk_vdec_hw_abort(vdec, slot, id);
		res->needs_repair = !ret;
	}

	if (!ret)
		atomic64_inc(&vdec->jobs_ok);
	else
		atomic64_inc(&vdec->jobs_err);

unlock:
	mutex_unlock(&vdec->hw_lock);
	return ret;
}

int gk_vdec_hw_run_bpd(struct gk_vdec_dev *vdec, const u32 cfg[12],
		       u32 *state, u32 *out0, u32 *out1)
{
	void __iomem *bpd = vdec->wrap + GK_BPD_OFF;
	unsigned long flags;
	u32 st = 0, ack = 0, fault;
	unsigned int i;
	int ret, cancel_rc;

	mutex_lock(&vdec->hw_lock);
	if (vdec->suspended || vdec->removing) {
		mutex_unlock(&vdec->hw_lock);
		return vdec->removing ? -ENODEV : -EBUSY;
	}

	ret = gk_vdec_hw_prepare_cluster(vdec);
	if (ret) {
		mutex_unlock(&vdec->hw_lock);
		return ret;
	}

	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	if (vdec->smmu_irq > 0)
		synchronize_irq(vdec->smmu_irq);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	vdec->irq_mmu_fault = 0;
	vdec->irq_mmu_rd = 0;
	vdec->irq_mmu_wr = 0;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);
	writel(0, vdec->mmu + GK_MMU_MASK);

	writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
	writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
	for (i = 0; i < 12; i++)
		writel(cfg[i], bpd + GK_BPD_CFG(i));
	/* Order BPD config register writes before triggering start pulse */
	wmb();

	writel(0, bpd + GK_BPD_START);
	writel(1, bpd + GK_BPD_START);
	writel(0, bpd + GK_BPD_START);

	ret = readl_poll_timeout(bpd + GK_BPD_STATE, st,
				 st & (GK_BPD_STATE_DONE | GK_BPD_STATE_ERROR),
				 10, 50000);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	{
		u32 raw_mmu = readl(vdec->mmu + GK_MMU_RAW) & GK_MMU_FAULTS;

		if (raw_mmu) {
			if (!vdec->irq_mmu_fault) {
				vdec->irq_mmu_rd = readl(vdec->mmu + GK_MMU_FAULT_RD_NS);
				vdec->irq_mmu_wr = readl(vdec->mmu + GK_MMU_FAULT_WR_NS);
			}
			vdec->irq_mmu_fault |= raw_mmu;
			writel(raw_mmu, vdec->mmu + GK_MMU_CLEAR);
		}
	}
	fault = vdec->irq_mmu_fault;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	if (ret || fault || (st & GK_BPD_STATE_ERROR)) {
		dev_warn_ratelimited(vdec->dev,
				     "BPD abort state=%#x rc=%d fault=%#x\n",
				     st, ret, fault);
		writel(1, bpd + GK_BPD_CANCEL);
		cancel_rc = readl_poll_timeout(bpd + GK_BPD_INT_CLR, ack,
					       ack & 1U, 30, 30000);
		writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
		if ((cancel_rc || fault || (st & GK_BPD_STATE_ERROR)) &&
		    gk_vdec_hw_recover(vdec, GK_WRAP_RESET_BPD)) {
			mutex_unlock(&vdec->hw_lock);
			return -EIO;
		}
		writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
		writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
		gk_vdec_program_smmu(vdec);
		mutex_unlock(&vdec->hw_lock);
		if (cancel_rc || fault || (st & GK_BPD_STATE_ERROR))
			return -EIO;
		return -ETIMEDOUT;
	}

	*state = st;
	*out0 = readl(bpd + GK_BPD_OUT0);
	*out1 = readl(bpd + GK_BPD_OUT1);
	writel(0xffffffffU, bpd + GK_BPD_INT_CLR);

	mutex_unlock(&vdec->hw_lock);
	return 0;
}

int gk_vdec_hw_init(struct gk_vdec_dev *vdec, struct platform_device *pdev)
{
	struct device *dev = vdec->dev;
	__le32 *pt;
	u32 pfn;
	int ret;

	mutex_init(&vdec->hw_lock);
	spin_lock_init(&vdec->irq_lock);
	init_completion(&vdec->job_done);
	init_completion(&vdec->mdma_done);

	vdec->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,crg");
	if (IS_ERR(vdec->crg))
		return dev_err_probe(dev, PTR_ERR(vdec->crg),
				     "failed to lookup goke,crg\n");

	vdec->core = devm_platform_ioremap_resource_byname(pdev, "engine");
	if (IS_ERR(vdec->core))
		vdec->core = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vdec->core))
		return PTR_ERR(vdec->core);

	vdec->wrap = devm_platform_ioremap_resource_byname(pdev, "wrapper");
	if (IS_ERR(vdec->wrap))
		vdec->wrap = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(vdec->wrap))
		return PTR_ERR(vdec->wrap);

	vdec->mmu = devm_platform_ioremap_resource_byname(pdev, "smmu");
	if (IS_ERR(vdec->mmu))
		vdec->mmu = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(vdec->mmu))
		return PTR_ERR(vdec->mmu);

	vdec->pxp_irq = platform_get_irq_byname_optional(pdev, "pxp");
	if (vdec->pxp_irq < 0)
		vdec->pxp_irq = platform_get_irq(pdev, 0);
	if (vdec->pxp_irq < 0)
		return vdec->pxp_irq;

	vdec->smmu_irq = platform_get_irq_byname_optional(pdev, "smmu");
	if (vdec->smmu_irq < 0)
		vdec->smmu_irq = platform_get_irq(pdev, 1);
	if (vdec->smmu_irq < 0)
		return vdec->smmu_irq;

	vdec->mdma_irq = platform_get_irq_byname_optional(pdev, "mdma");
	if (vdec->mdma_irq < 0 && vdec->mdma_irq != -ENXIO)
		return vdec->mdma_irq;

	/* Allocate full 4 MiB 32-bit flat 1:1 SMMU page table (0x00100000..0x7fffffff) */
	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_pt, GK_VDEC_SMMU_PT_SIZE, false);
	if (ret)
		return ret;
	if (!IS_ALIGNED(vdec->smmu_pt.dma, GK_VDEC_SMMU_PAGE_SIZE)) {
		ret = -EINVAL;
		goto err_pt;
	}
	pt = vdec->smmu_pt.cpu;
	memset(pt, 0, GK_VDEC_SMMU_PT_SIZE);
	for (pfn = SZ_1M >> GK_VDEC_SMMU_PAGE_SHIFT;
	     pfn < (GK_VDEC_SMMU_MAX_PHYS >> GK_VDEC_SMMU_PAGE_SHIFT); pfn++)
		pt[pfn] = cpu_to_le32((pfn << GK_VDEC_SMMU_PAGE_SHIFT) | BIT(0));

	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_rd_sink,
				GK_VDEC_SMMU_PAGE_SIZE, false);
	if (ret)
		goto err_pt;
	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_wr_sink,
				GK_VDEC_SMMU_PAGE_SIZE, false);
	if (ret)
		goto err_rd;

	/* Shared VDH external scratch + CABAC init tables */
	ret = gk_vdec_dma_alloc(vdec, &vdec->ext_mem, GK_VDEC_EXT_SIZE, false);
	if (ret)
		goto err_wr;
	if (!IS_ALIGNED(vdec->ext_mem.dma, 1024)) {
		ret = -EINVAL;
		goto err_ext;
	}
	memcpy(vdec->ext_mem.cpu + GK_VDEC_EXT_H264_CABAC_OFF,
	       gk_vdec_h264_cabac_table, sizeof(gk_vdec_h264_cabac_table));
	memcpy(vdec->ext_mem.cpu + GK_VDEC_EXT_HEVC_CABAC_OFF,
	       gk_vdec_hevc_cabac_table, sizeof(gk_vdec_hevc_cabac_table));

	ret = gk_vdec_open_clock(vdec);
	if (ret)
		goto err_ext;
	ret = gk_vdec_hw_reset(vdec);
	if (ret)
		goto err_clk;

	/* Mask interrupts until handlers are registered, then enable SMMU */
	writel(1, vdec->core + GK_BSP_MASK);
	writel(1, vdec->core + GK_BSP_CLEAR);
	writel(7, vdec->core + GK_PXP_MASK);
	writel(7, vdec->core + GK_PXP_CLEAR);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);

	ret = devm_request_irq(dev, vdec->pxp_irq, gk_vdec_pxp_irq, 0,
			       GK_VDEC_NAME "-pxp", vdec);
	if (ret)
		goto err_clk;
	vdec->pxp_irq_req = true;

	ret = devm_request_irq(dev, vdec->smmu_irq, gk_vdec_smmu_irq, 0,
			       GK_VDEC_NAME "-smmu", vdec);
	if (ret)
		goto err_irq;
	vdec->smmu_irq_req = true;

	if (vdec->mdma_irq > 0) {
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_MASK);
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_CLEAR);
		ret = devm_request_irq(dev, vdec->mdma_irq, gk_vdec_mdma_irq, 0,
				       GK_VDEC_NAME "-mdma", vdec);
		if (ret)
			goto err_irq;
		vdec->mdma_irq_req = true;
	}

	gk_vdec_program_smmu(vdec);
	writel(0, vdec->core + GK_PXP_MASK);
	gk_vdec_scd_init(vdec, pdev);
	/* Gate VDH sub-block clocks while idle (active_users == 0) */
	gk_vdec_close_clock(vdec);

	dev_info(dev, "GK6323V100C VDH initialized (pt=%pad ext=%pad pxp_irq=%d smmu_irq=%d)\n",
		 &vdec->smmu_pt.dma, &vdec->ext_mem.dma,
		 vdec->pxp_irq, vdec->smmu_irq);
	return 0;

err_irq:
	if (vdec->mdma_irq_req) {
		devm_free_irq(dev, vdec->mdma_irq, vdec);
		vdec->mdma_irq_req = false;
	}
	if (vdec->smmu_irq_req) {
		devm_free_irq(dev, vdec->smmu_irq, vdec);
		vdec->smmu_irq_req = false;
	}
	if (vdec->pxp_irq_req) {
		devm_free_irq(dev, vdec->pxp_irq, vdec);
		vdec->pxp_irq_req = false;
	}
err_clk:
	gk_vdec_close_clock(vdec);
err_ext:
	gk_vdec_dma_free(vdec, &vdec->ext_mem);
err_wr:
	gk_vdec_dma_free(vdec, &vdec->smmu_wr_sink);
err_rd:
	gk_vdec_dma_free(vdec, &vdec->smmu_rd_sink);
err_pt:
	gk_vdec_dma_free(vdec, &vdec->smmu_pt);
	return ret;
}

int gk_vdec_hw_suspend(struct gk_vdec_dev *vdec)
{
	void __iomem *bpd = vdec->wrap + GK_BPD_OFF;

	mutex_lock(&vdec->hw_lock);
	if (vdec->suspended) {
		mutex_unlock(&vdec->hw_lock);
		return 0;
	}
	WRITE_ONCE(vdec->suspended, true);

	writel(1, vdec->core + GK_BSP_MASK);
	writel(1, vdec->core + GK_BSP_CLEAR);
	writel(7, vdec->core + GK_PXP_MASK);
	writel(7, vdec->core + GK_PXP_CLEAR);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
	writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
	if (vdec->mdma_irq > 0) {
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_MASK);
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_CLEAR);
	}

	disable_irq(vdec->pxp_irq);
	disable_irq(vdec->smmu_irq);
	if (vdec->mdma_irq > 0)
		disable_irq(vdec->mdma_irq);
	gk_vdec_scd_suspend(vdec);
	gk_vdec_close_clock(vdec);

	mutex_unlock(&vdec->hw_lock);
	return 0;
}

static int gk_vdec_hw_resume_locked(struct gk_vdec_dev *vdec)
{
	void __iomem *bpd = vdec->wrap + GK_BPD_OFF;
	int ret;

	lockdep_assert_held(&vdec->hw_lock);
	if (!vdec->suspended)
		return 0;

	/* Unconditionally restore CRG 0x78 and wrapper clock gate 0xf8c3a004 = 0x2aaa */
	ret = gk_vdec_open_clock(vdec);
	if (!ret)
		ret = gk_vdec_hw_recover(vdec, vdec->pending_reset);
	if (!ret)
		ret = gk_vdec_open_clock(vdec);
	if (ret) {
		dev_err(vdec->dev, "VDH resume clock/reset restore failed: %d\n",
			ret);
		vdec->resume_failed = true;
		return ret;
	}

	writel(1, vdec->core + GK_BSP_MASK);
	writel(1, vdec->core + GK_BSP_CLEAR);
	writel(7, vdec->core + GK_PXP_MASK);
	writel(7, vdec->core + GK_PXP_CLEAR);
	writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
	writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
	if (vdec->mdma_irq > 0) {
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_MASK);
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_CLEAR);
	}

	gk_vdec_program_smmu(vdec);
	writel(0, vdec->core + GK_PXP_MASK);

	vdec->resume_failed = false;
	WRITE_ONCE(vdec->suspended, false);
	enable_irq(vdec->pxp_irq);
	enable_irq(vdec->smmu_irq);
	if (vdec->mdma_irq > 0)
		enable_irq(vdec->mdma_irq);
	gk_vdec_scd_resume(vdec);
	if (vdec->active_users == 0)
		gk_vdec_close_clock(vdec);

	return 0;
}

int gk_vdec_hw_resume(struct gk_vdec_dev *vdec)
{
	guard(mutex)(&vdec->hw_lock);
	return gk_vdec_hw_resume_locked(vdec);
}

void gk_vdec_hw_quiesce(struct gk_vdec_dev *vdec)
{
	void __iomem *bpd = vdec->wrap + GK_BPD_OFF;

	mutex_lock(&vdec->hw_lock);
	WRITE_ONCE(vdec->removing, true);
	if (!vdec->suspended) {
		writel(1, vdec->core + GK_BSP_MASK);
		writel(1, vdec->core + GK_BSP_CLEAR);
		writel(7, vdec->core + GK_PXP_MASK);
		writel(7, vdec->core + GK_PXP_CLEAR);
		writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
		writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
		writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
		writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
		if (vdec->mdma_irq > 0) {
			writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_MASK);
			writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_CLEAR);
		}
		gk_vdec_scd_quiesce_irqs(vdec);
		if (vdec->pxp_irq_req)
			synchronize_irq(vdec->pxp_irq);
		if (vdec->smmu_irq_req)
			synchronize_irq(vdec->smmu_irq);
		if (vdec->mdma_irq_req)
			synchronize_irq(vdec->mdma_irq);
		gk_vdec_hw_recover(vdec, GK_WRAP_RESET_MDMA | GK_WRAP_RESET_BPD |
				    (vdec->scd ? GK_WRAP_RESET_SCD : 0));
		writel(0, vdec->mmu + GK_MMU_CTRL);
		gk_vdec_close_clock(vdec);
	}
	mutex_unlock(&vdec->hw_lock);

	gk_vdec_scd_free_irq(vdec);
	if (vdec->mdma_irq_req) {
		devm_free_irq(vdec->dev, vdec->mdma_irq, vdec);
		vdec->mdma_irq_req = false;
	}
	if (vdec->smmu_irq_req) {
		devm_free_irq(vdec->dev, vdec->smmu_irq, vdec);
		vdec->smmu_irq_req = false;
	}
	if (vdec->pxp_irq_req) {
		devm_free_irq(vdec->dev, vdec->pxp_irq, vdec);
		vdec->pxp_irq_req = false;
	}
}

void gk_vdec_hw_free_bufs(struct gk_vdec_dev *vdec)
{
	gk_vdec_dma_free(vdec, &vdec->ext_mem);
	gk_vdec_dma_free(vdec, &vdec->smmu_wr_sink);
	gk_vdec_dma_free(vdec, &vdec->smmu_rd_sink);
	gk_vdec_dma_free(vdec, &vdec->smmu_pt);
}

void gk_vdec_hw_deinit(struct gk_vdec_dev *vdec)
{
	gk_vdec_hw_quiesce(vdec);
	gk_vdec_hw_free_bufs(vdec);
}
