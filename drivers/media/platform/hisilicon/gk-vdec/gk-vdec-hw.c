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
#define GK_WRAP_RESET_VDH	BIT(1)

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
#define GK_BPD_OUT0		0x50U
#define GK_BPD_OUT1		0x54U
#define GK_BPD_CANCEL		0x58U
#define GK_BPD_INT_CLR		0x5cU

/* CRG register (0xf8a22000 + 0x78) */
#define GK_CRG_VDH_CLK		0x0078
#define GK_CRG_VDH_FIELDS	(GENMASK(17, 12) | GENMASK(9, 8))

/* VDH local SMMU registers (0xf8c3d000) */
#define GK_MMU_CTRL		0x0000
#define GK_MMU_MASK		0x0020
#define GK_MMU_STATUS		0x0028
#define GK_MMU_CLEAR		0x002c
#define GK_MMU_ROOT		0x020c
#define GK_MMU_RD_SINK		0x0304
#define GK_MMU_WR_SINK		0x0308
#define GK_MMU_FAULT_WR_NS	0x0340
#define GK_MMU_FAULT_RD_NS	0x0360
#define GK_MMU_FAULTS		GENMASK(3, 0)
#define GK_MMU_TRANSLATE	8U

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
	u32 fault;

	fault = readl(vdec->mmu + GK_MMU_STATUS) & GK_MMU_FAULTS;
	if (!fault)
		return IRQ_NONE;

	dev_err_ratelimited(vdec->dev,
			    "VDH SMMU fault=%#x rd=%#x wr=%#x\n",
			    fault,
			    readl(vdec->mmu + GK_MMU_FAULT_RD_NS),
			    readl(vdec->mmu + GK_MMU_FAULT_WR_NS));

	spin_lock_irqsave(&vdec->irq_lock, flags);
	vdec->irq_mmu_fault |= fault;
	if (vdec->mdma_tag)
		complete(&vdec->mdma_done);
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

static int gk_vdec_ensure_clock(struct gk_vdec_dev *vdec)
{
	if ((readl(vdec->wrap + GK_WRAP_CLOCK) & GK_WRAP_CLOCK_MASK) !=
	    GK_WRAP_CLOCK_VAL)
		return gk_vdec_open_clock(vdec);
	return 0;
}

int gk_vdec_hw_reset(struct gk_vdec_dev *vdec)
{
	u32 bsp_mask, pxp_mask;
	u32 req, ack;
	int rise, fall, ret;

	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		return ret;

	bsp_mask = readl(vdec->core + GK_BSP_MASK);
	pxp_mask = readl(vdec->core + GK_PXP_MASK);

	req = readl(vdec->wrap + GK_WRAP_REQ);
	writel(req | GK_WRAP_RESET_VDH, vdec->wrap + GK_WRAP_REQ);
	rise = readl_poll_timeout(vdec->wrap + GK_WRAP_ACK, ack,
				  ack & GK_WRAP_RESET_VDH, 30, 30000);
	writel(readl(vdec->wrap + GK_WRAP_REQ) & ~GK_WRAP_RESET_VDH,
	       vdec->wrap + GK_WRAP_REQ);
	fall = readl_poll_timeout(vdec->wrap + GK_WRAP_ACK, ack,
				  !(ack & GK_WRAP_RESET_VDH), 30, 30000);
	if (rise || fall) {
		dev_err(vdec->dev, "VDH reset timeout: rise=%d fall=%d ack=%#x\n",
			rise, fall, ack);
		return rise ?: fall;
	}

	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		return ret;

	writel(bsp_mask, vdec->core + GK_BSP_MASK);
	writel(pxp_mask, vdec->core + GK_PXP_MASK);
	return 0;
}

static void gk_vdec_program_smmu(struct gk_vdec_dev *vdec)
{
	writel(lower_32_bits(vdec->smmu_pt.dma), vdec->mmu + GK_MMU_ROOT);
	writel(lower_32_bits(vdec->smmu_rd_sink.dma), vdec->mmu + GK_MMU_RD_SINK);
	writel(lower_32_bits(vdec->smmu_wr_sink.dma), vdec->mmu + GK_MMU_WR_SINK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	writel(0, vdec->mmu + GK_MMU_MASK);
	writel(GK_MMU_TRANSLATE, vdec->mmu + GK_MMU_CTRL);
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
	if (vdec->suspended) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		goto unlock;
	gk_vdec_program_smmu(vdec);
	tag = ++vdec->job_seq;
	if (!tag)
		tag = ++vdec->job_seq;

	writel(GK_MDMA_DONE, wrap + GK_MDMA_MASK);
	writel(GK_MDMA_DONE, wrap + GK_MDMA_CLEAR);
	synchronize_irq(vdec->mdma_irq);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	reinit_completion(&vdec->mdma_done);
	vdec->mdma_tag = tag;
	vdec->irq_mmu_fault = 0;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	writel(lower_32_bits(msg) >> 4, wrap + GK_MDMA_MSG);
	writel(1, wrap + GK_MDMA_CFG);
	writel(tag, wrap + GK_MDMA_TAG);
	writel(0, wrap + GK_MDMA_MASK);
	writel(0, wrap + GK_MDMA_START);
	writel(1, wrap + GK_MDMA_START);

	rem = wait_for_completion_timeout(&vdec->mdma_done, msecs_to_jiffies(GK_HW_TIMEOUT_MS));
	writel(GK_MDMA_DONE, wrap + GK_MDMA_MASK);
	spin_lock_irqsave(&vdec->irq_lock, flags);
	vdec->mdma_tag = 0;
	status = vdec->irq_mmu_fault | (readl(vdec->mmu + GK_MMU_STATUS) & GK_MMU_FAULTS);
	spin_unlock_irqrestore(&vdec->irq_lock, flags);
	if (!rem || status) {
		writel(1, wrap + GK_MDMA_CANCEL);
		if (readl_poll_timeout(wrap + GK_MDMA_STATUS, status, status & GK_MDMA_CANCEL_ACK,
				       30, 300000))
			gk_vdec_hw_reset(vdec);
		ret = rem ? -EIO : -ETIMEDOUT;
	}
	writel(GK_MDMA_DONE, wrap + GK_MDMA_CLEAR);
unlock:
	mutex_unlock(&vdec->hw_lock);
	return ret;
}

static void gk_vdec_hw_cancel(struct gk_vdec_dev *vdec, u32 slot, u16 id)
{
	u32 before = readl(vdec->core + GK_SLOT_CFG(slot));
	u32 after = before;
	int ret;

	if (FIELD_GET(GK_SLOT_ID, before) != id ||
	    (before & GK_SLOT_CANCEL) ||
	    (before & GK_SLOT_ACK) == GK_SLOT_ACK)
		return;

	writel(before | GK_SLOT_CANCEL, vdec->core + GK_SLOT_CFG(slot));
	ret = readl_poll_timeout(vdec->core + GK_SLOT_CFG(slot), after,
				 (after & GK_SLOT_ACK) == GK_SLOT_ACK,
				 30, 300000);
	dev_dbg(vdec->dev, "VDH cancel slot=%u id=%u before=%#x after=%#x rc=%d\n",
		 slot, id, before, after, ret);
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
	if (vdec->suspended) {
		ret = -EBUSY;
		goto unlock;
	}

	/* Ensure wrapper clock gate (0xf8c3a004[13:0] = 0x2aaa) and SMMU stay programmed */
	ret = gk_vdec_ensure_clock(vdec);
	if (ret)
		goto unlock;
	if (readl(vdec->mmu + GK_MMU_CTRL) != GK_MMU_TRANSLATE ||
	    readl(vdec->mmu + GK_MMU_ROOT) != lower_32_bits(vdec->smmu_pt.dma))
		gk_vdec_program_smmu(vdec);

	slot = readl(vdec->core + GK_CURRENT_SLOT) & 7U;
	id = ++vdec->job_seq;
	if (!id)
		id = ++vdec->job_seq;

	spin_lock_irqsave(&vdec->irq_lock, flags);
	reinit_completion(&vdec->job_done);
	vdec->irq_pxp_status = 0;
	vdec->irq_reports = 0;
	vdec->irq_mmu_fault = 0;
	vdec->irq_active = true;
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	/* Clear any stale pending PXP/BSP/SMMU state before launching */
	writel(0x40, vdec->core + GK_CORE_CFG2);
	writel(0xb0003, vdec->core + GK_CORE_CFG);
	writel(1, vdec->core + GK_BSP_CLEAR);
	writel(1, vdec->core + GK_BSP_MASK);
	writel(7, vdec->core + GK_PXP_CLEAR);
	writel(0, vdec->core + GK_PXP_MASK);
	writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_CLEAR);
	writel(0, vdec->mmu + GK_MMU_MASK);

	slot_cfg = FIELD_PREP(GK_SLOT_ID, id);
	if (inner_ram)
		slot_cfg |= GK_SLOT_INNER_RAM;
	writel(slot_cfg, vdec->core + GK_SLOT_CFG(slot));
	writel(lower_32_bits(down_dma) >> 4, vdec->core + GK_SLOT_DOWN(slot));
	/* Order DOWN message writes before starting VDH slot execution */
	wmb();
	writel(1, vdec->core + GK_SLOT_BSP_START(slot));
	writel(1, vdec->core + GK_SLOT_PXP_START(slot));

	rem = wait_for_completion_timeout(&vdec->job_done,
					  msecs_to_jiffies(GK_HW_TIMEOUT_MS));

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
	res->mmu_fault = vdec->irq_mmu_fault |
			 (readl(vdec->mmu + GK_MMU_STATUS) & GK_MMU_FAULTS);
	spin_unlock_irqrestore(&vdec->irq_lock, flags);

	dma_rmb();

	if (!rem && !(res->pxp_status & GK_PXP_CAUSES) && !res->mmu_fault) {
		res->timed_out = true;
		dev_err(vdec->dev,
			"VDH timeout slot=%u id=%u cur_slot=%#x slot_cfg=%#x pxp=%#x\n",
			slot, id, readl(vdec->core + GK_CURRENT_SLOT),
			readl(vdec->core + GK_SLOT_CFG(slot)),
			readl(vdec->core + GK_PXP_STATUS));
		gk_vdec_hw_cancel(vdec, slot, id);
		gk_vdec_hw_reset(vdec);
		gk_vdec_program_smmu(vdec);
		ret = -ETIMEDOUT;
	} else if (res->mmu_fault || !(res->pxp_status & GK_PXP_CAUSES) ||
		   FIELD_GET(GK_PXP_ID, res->pxp_status) != id ||
		   FIELD_GET(GK_PXP_SLOT, res->pxp_status) != slot) {
		dev_err_ratelimited(vdec->dev,
			"VDH job failed slot=%u id=%u pxp=%#x reports=%u fault=%#x\n",
			slot, id, res->pxp_status, res->reports, res->mmu_fault);
		gk_vdec_hw_cancel(vdec, slot, id);
		gk_vdec_hw_reset(vdec);
		gk_vdec_program_smmu(vdec);
		ret = -EIO;
	} else if (res->pxp_status & (GK_PXP_ERROR | GK_PXP_PARTIAL)) {
		/*
		 * Preserve already-reconstructed macroblocks in DRAM and let
		 * the caller conceal damaged ranges via MDMA0. If VDH did not
		 * also signal DONE, cancel/reset VDH so the next job starts
		 * from a clean hardware state.
		 */
		res->needs_repair = true;
		dev_dbg(vdec->dev,
			"VDH partial/error slot=%u id=%u pxp=%#x reports=%u\n",
			slot, id, res->pxp_status, res->reports);
		if (!(res->pxp_status & GK_PXP_DONE)) {
			gk_vdec_hw_cancel(vdec, slot, id);
			gk_vdec_hw_reset(vdec);
			gk_vdec_program_smmu(vdec);
		}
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
	u32 st = 0, ack = 0;
	unsigned int i;
	int ret;

	mutex_lock(&vdec->hw_lock);
	if (vdec->suspended) {
		mutex_unlock(&vdec->hw_lock);
		return -EBUSY;
	}

	ret = gk_vdec_ensure_clock(vdec);
	if (ret) {
		mutex_unlock(&vdec->hw_lock);
		return ret;
	}
	if (readl(vdec->mmu + GK_MMU_CTRL) != GK_MMU_TRANSLATE ||
	    readl(vdec->mmu + GK_MMU_ROOT) != lower_32_bits(vdec->smmu_pt.dma))
		gk_vdec_program_smmu(vdec);

	writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
	writel(0xffffffffU, bpd + GK_BPD_INT_MASK);
	for (i = 0; i < 12; i++)
		writel(cfg[i], bpd + GK_BPD_CFG(i));
	/* Order BPD config register writes before triggering start pulse */
	wmb();

	writel(0, bpd + GK_BPD_START);
	writel(1, bpd + GK_BPD_START);
	writel(0, bpd + GK_BPD_START);

	ret = readl_poll_timeout(bpd + GK_BPD_STATE, st, st & 1U, 10, 50000);
	if (ret) {
		dev_warn_ratelimited(vdec->dev, "BPD timeout state=%#x\n", st);
		writel(1, bpd + GK_BPD_CANCEL);
		readl_poll_timeout(bpd + GK_BPD_INT_CLR, ack, ack & 1U,
				   30, 30000);
		writel(0xffffffffU, bpd + GK_BPD_INT_CLR);
		mutex_unlock(&vdec->hw_lock);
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

	/* Allocate 2 MiB flat 1:1 SMMU page table (0x00100000..0x7fffffff) */
	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_pt, GK_VDEC_SMMU_PT_SIZE, false);
	if (ret)
		return ret;
	if (!IS_ALIGNED(vdec->smmu_pt.dma, SZ_4K)) {
		ret = -EINVAL;
		goto err_pt;
	}
	pt = vdec->smmu_pt.cpu;
	memset(pt, 0, GK_VDEC_SMMU_PT_SIZE);
	for (pfn = 0x100; pfn < (GK_VDEC_SMMU_MAX_PHYS >> PAGE_SHIFT); pfn++)
		pt[pfn] = cpu_to_le32((pfn << PAGE_SHIFT) | BIT(0));

	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_rd_sink, SZ_4K, false);
	if (ret)
		goto err_pt;
	ret = gk_vdec_dma_alloc(vdec, &vdec->smmu_wr_sink, SZ_4K, false);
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
		goto err_ext;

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
		goto err_ext;

	ret = devm_request_irq(dev, vdec->smmu_irq, gk_vdec_smmu_irq, 0,
			       GK_VDEC_NAME "-smmu", vdec);
	if (ret)
		goto err_ext;

	if (vdec->mdma_irq > 0) {
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_MASK);
		writel(GK_MDMA_DONE, vdec->wrap + GK_MDMA_CLEAR);
		ret = devm_request_irq(dev, vdec->mdma_irq, gk_vdec_mdma_irq, 0,
				       GK_VDEC_NAME "-mdma", vdec);
		if (ret)
			goto err_ext;
	}

	gk_vdec_program_smmu(vdec);
	writel(0, vdec->core + GK_PXP_MASK);

	dev_info(dev, "GK6323V100C VDH initialized (pt=%pad ext=%pad pxp_irq=%d smmu_irq=%d)\n",
		 &vdec->smmu_pt.dma, &vdec->ext_mem.dma,
		 vdec->pxp_irq, vdec->smmu_irq);
	return 0;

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
	vdec->suspended = true;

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

	mutex_unlock(&vdec->hw_lock);
	return 0;
}

int gk_vdec_hw_resume(struct gk_vdec_dev *vdec)
{
	void __iomem *bpd = vdec->wrap + GK_BPD_OFF;
	int ret;

	mutex_lock(&vdec->hw_lock);
	if (!vdec->suspended) {
		mutex_unlock(&vdec->hw_lock);
		return 0;
	}

	/* Unconditionally restore CRG 0x78 and wrapper clock gate 0xf8c3a004 = 0x2aaa */
	ret = gk_vdec_open_clock(vdec);
	if (!ret)
		ret = gk_vdec_hw_reset(vdec);
	if (!ret)
		ret = gk_vdec_open_clock(vdec);
	if (ret) {
		dev_err(vdec->dev, "VDH resume clock/reset restore failed: %d\n",
			ret);
		mutex_unlock(&vdec->hw_lock);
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

	vdec->suspended = false;
	enable_irq(vdec->pxp_irq);
	enable_irq(vdec->smmu_irq);
	if (vdec->mdma_irq > 0)
		enable_irq(vdec->mdma_irq);

	mutex_unlock(&vdec->hw_lock);
	return 0;
}

void gk_vdec_hw_deinit(struct gk_vdec_dev *vdec)
{
	mutex_lock(&vdec->hw_lock);
	if (!vdec->suspended) {
		writel(7, vdec->core + GK_PXP_MASK);
		writel(GK_MMU_FAULTS, vdec->mmu + GK_MMU_MASK);
		gk_vdec_hw_reset(vdec);
		writel(0, vdec->mmu + GK_MMU_CTRL);
	}
	mutex_unlock(&vdec->hw_lock);

	gk_vdec_dma_free(vdec, &vdec->ext_mem);
	gk_vdec_dma_free(vdec, &vdec->smmu_wr_sink);
	gk_vdec_dma_free(vdec, &vdec->smmu_rd_sink);
	gk_vdec_dma_free(vdec, &vdec->smmu_pt);
}
