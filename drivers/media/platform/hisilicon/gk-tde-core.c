// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C TDE hardware engine core, reset/IRQ, DMA bounce, and PM.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#include "gk-tde-coeff.h"
#include "gk-tde-internal.h"
#include "histb-vb2-isolated.h"

bool gk_tde_diag_mirror;
module_param_named(diag_mirror, gk_tde_diag_mirror, bool, 0444);
MODULE_PARM_DESC(diag_mirror, "Enable packed-copy mirror controls for hardware validation");

bool gk_tde_diag_hwc;
module_param_named(diag_hwc, gk_tde_diag_hwc, bool, 0444);
MODULE_PARM_DESC(diag_hwc, "Expose packed, positioned and compressed HWC test formats");

static irqreturn_t tde_irq(int irq, void *priv)
{
	struct gk_tde_dev *tde = priv;
	u32 status = readl(tde->regs + TDE_STATUS) & READ_ONCE(tde->irq_mask);

	if (!status)
		return IRQ_NONE;
	writel(status, tde->regs + TDE_ACK);
	atomic_or(status, &tde->status);
	wake_up(&tde->wait);
	return IRQ_HANDLED;
}

static int tde_reset(struct gk_tde_dev *tde)
{
	u32 val;
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	/* Preserve DMA-busy ownership across reset until hardware confirms idle. */
	tde->hw_state = tde_hw_dma_busy(tde) ? TDE_HW_DMA_STUCK : TDE_HW_UNINIT;
	ret = reset_control_assert(tde->core_reset);
	if (ret)
		return ret;
	ret = reset_control_assert(tde->smmu_reset);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(tde->crg, TDE_CRG_STATUS, val,
				       val & TDE_RESET_OK, 10, 100000);
	if (ret)
		return ret;
	/*
	 * Stock tde_hal_set_clock writes 0xffffffff to TDE_BASE (0xf8c10000)
	 * while reset is asserted and polls for zero before gating clocks off.
	 */
	writel(0xffffffff, tde->regs + TDE_SRC1);
	ret = readl_poll_timeout(tde->regs + TDE_SRC1, val, !val, 100, 10000);
	if (!ret) {
		tde->hw_state = TDE_HW_UNINIT;
		histb_vb2_isolated_unpin(&tde->quarantine);
	}
	return ret;
}

static int tde_enable_clocks(struct gk_tde_dev *tde)
{
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	if (tde->hw_state != TDE_HW_OFF)
		return 0;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(tde->clocks), tde->clocks);
	if (!ret)
		tde->hw_state = TDE_HW_UNINIT;
	return ret;
}

static int tde_hw_init(struct gk_tde_dev *tde)
{
	void __iomem *base = tde->regs;
	int ret;

	/* Without runtime PM the first submission also owns clock bring-up. */
	ret = tde_enable_clocks(tde);
	if (ret)
		return ret;
	ret = tde_reset(tde);
	if (ret)
		return ret;
	ret = reset_control_deassert(tde->core_reset);
	if (ret)
		return ret;
	ret = reset_control_deassert(tde->smmu_reset);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	writel(0xf, base + TDE_SMMU_INTMASK_NS);
	writel(0xf, base + TDE_SMMU_INTCLR_NS);
	writel(TDE_SMMU_BYPASS, base + TDE_SMMU);
	writel(TDE_ALL_IRQS, base + TDE_ACK);
	writel(0, base + TDE_HEAD);
	writel(0x03006466, base + TDE_LIST_CTRL);
	writel(0x66, base + TDE_BUS_CTRL);
	tde->hw_state = TDE_HW_READY;
	return 0;
}

void tde_hw_put(struct gk_tde_dev *tde)
{
	mutex_unlock(&tde->hw_lock);
	pm_runtime_mark_last_busy(tde->dev);
	pm_runtime_put_autosuspend(tde->dev);
}

/* PM callbacks also reset the engine. Always acquire power before hw_lock. */
int tde_hw_get(struct gk_tde_dev *tde, const bool *aborting)
{
	int ret;

	ret = pm_runtime_resume_and_get(tde->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&tde->hw_lock);
	if (tde_cancelled(tde, aborting) || tde->system_suspended)
		ret = -ECANCELED;
	else if (tde_hw_needs_init(tde))
		ret = tde_hw_init(tde);
	if (ret)
		tde_hw_put(tde);
	return ret;
}

int tde_execute(struct gk_tde_dev *tde, const bool *aborting, bool hwc,
		dma_addr_t head)
{
	void __iomem *base = tde->regs;
	u32 done = hwc ? TDE_INT_LIST_DONE : TDE_INT_DONE;
	u32 val;
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	if (tde_cancelled(tde, aborting))
		return -ECANCELED;
	if (tde_hw_needs_init(tde)) {
		ret = tde_hw_init(tde);
		if (ret)
			return ret;
	}
	writel(hwc ? 0x0300647f : 0x03006466, base + TDE_LIST_CTRL);
	writel(TDE_ALL_IRQS, base + TDE_ACK);
	WRITE_ONCE(tde->irq_mask, done | TDE_INT_TIMEOUT | TDE_INT_ERROR);
	atomic_set(&tde->status, 0);
	enable_irq(tde->irq);
	tde->hw_state = TDE_HW_DMA_RUNNING;
	dma_wmb();
	writel(lower_32_bits(head), base + TDE_HEAD);
	writel(1, base + TDE_START);

	ret = wait_event_timeout(tde->wait, atomic_read(&tde->status) ||
				 tde_cancelled(tde, aborting),
				 msecs_to_jiffies(500));
	disable_irq(tde->irq);
	if (!ret) {
		tde_reset(tde);
		return -ETIMEDOUT;
	}
	if (tde_cancelled(tde, aborting)) {
		tde_reset(tde);
		return -ECANCELED;
	}
	val = atomic_read(&tde->status);
	if (val & TDE_INT_ERROR) {
		tde_reset(tde);
		return -EIO;
	}
	if ((val & TDE_INT_TIMEOUT) || !(val & done)) {
		tde_reset(tde);
		return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(base + TDE_BUSY, val, !(val & BIT(0)), 10, 100000);
	if (!ret) {
		/* An error can arrive after completion while the IRQ is masked. */
		val = readl(base + TDE_STATUS) & (TDE_INT_ERROR | TDE_INT_TIMEOUT);
		if (val) {
			writel(val, base + TDE_ACK);
			ret = val & TDE_INT_ERROR ? -EIO : -ETIMEDOUT;
		}
	}
	if (ret)
		tde_reset(tde);
	else
		tde->hw_state = TDE_HW_READY;
	return ret;
}

/*
 * Stock tde_osi_calc_slice (0x554d14): SRC2/VHD vertical ZME, deflicker, and
 * semi-planar 4:2:0 vertical filtering share a 256-pixel internal line buffer
 * after HZME. Split any >256-wide SRC2 filtered job into chained 256-pixel
 * horizontal slices with per-slice phase continuity.
 */
int tde_execute_src2_sliced(struct gk_tde_dev *tde, const bool *aborting,
			    u32 src_w, u32 dst_w, bool has_out_clip)
{
	unsigned int i, stripes;
	dma_addr_t head = 0;
	__le32 *prev = NULL;

	if (dst_w <= GK_HWC_YUV_STRIPE)
		return tde_execute(tde, aborting, false, tde->node_dma);

	stripes = DIV_ROUND_UP(dst_w, GK_HWC_YUV_STRIPE);
	if (stripes > TDE_MAX_SLICES)
		return -EINVAL;

	for (i = stripes; i-- > 0; ) {
		__le32 *slice = tde->node + i * (TDE_NODE_SIZE / 4);
		u32 first = i * GK_HWC_YUV_STRIPE;
		u32 width = min_t(u32, dst_w - first, GK_HWC_YUV_STRIPE);

		if (i > 0)
			memcpy(slice, tde->node, TDE_NODE_SIZE);
		gk_tde_hwc_yuv_stripe(slice, first, width, 0);
		if (has_out_clip)
			gk_tde_hwc_project_out_clip(slice, first, width);
		if (!gk_tde_hwc_yuv_fetch_fits(slice, src_w))
			return -EINVAL;
	}

	for (i = 0; i < stripes; i++) {
		__le32 *slice = tde->node + i * (TDE_NODE_SIZE / 4);
		dma_addr_t slice_dma = tde->node_dma + i * TDE_NODE_SIZE;

		if (!(le32_to_cpu(slice[TDE_DST / 4]) & TDE_ENABLE))
			continue;
		slice[TDE_INT_EN / 4] = cpu_to_le32(TDE_INT_TIMEOUT | TDE_INT_ERROR);
		if (!head)
			head = slice_dma;
		if (prev)
			prev[TDE_HEAD / 4] = cpu_to_le32(lower_32_bits(slice_dma));
		prev = slice;
	}
	if (!head || !prev)
		return 0;
	prev[TDE_INT_EN / 4] = cpu_to_le32(TDE_IRQS);
	return tde_execute(tde, aborting, false, head);
}

void tde_bounce_free(struct gk_tde_dev *tde)
{
	if (tde->bounce && !tde_hw_dma_busy(tde)) {
		dma_free_coherent(tde->dev, tde->bounce_size, tde->bounce, tde->bounce_dma);
		tde->bounce = NULL;
	}
}

int tde_bounce_alloc(struct gk_tde_dev *tde, size_t size)
{
	lockdep_assert_held(&tde->hw_lock);
	if (tde_hw_dma_busy(tde))
		return -EIO;
	tde_bounce_free(tde);
	tde->bounce_size = size;
	tde->bounce = dma_alloc_coherent(tde->dev, size, &tde->bounce_dma, GFP_KERNEL);
	if (!tde->bounce)
		return -ENOMEM;
	if (!tde->bounce_dma || !IS_ALIGNED(tde->bounce_dma, 16) ||
	    tde->bounce_dma > U32_MAX || size - 1 > U32_MAX - tde->bounce_dma ||
	    (u64)tde->bounce_dma + size > TDE_MAX_DMA) {
		tde_bounce_free(tde);
		return -ERANGE;
	}
	return 0;
}

struct device *tde_get_engine(struct device *consumer)
{
	struct device_node *parent = of_get_parent(consumer->of_node);
	struct device *dev = NULL;
	bool found = false;

	/* Only use a uniquely identified engine in the consumer's SoC. */
	for_each_available_child_of_node_scoped(parent, node) {
		struct platform_device *pdev;

		if (!of_device_is_compatible(node, "goke,gk6323v100c-tde"))
			continue;
		if (found) {
			put_device(dev);
			dev = NULL;
			break;
		}
		found = true;
		pdev = of_find_device_by_node(node);
		if (pdev)
			dev = &pdev->dev;
	}
	of_node_put(parent);
	return dev;
}

static int tde_runtime_resume(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&tde->hw_lock);
	/* Reset is retried by the submitter, outside the PM transition. */
	ret = tde_enable_clocks(tde);
	if (ret) {
		dev_err_ratelimited(dev, "TDE clock enable failed (%d)\n", ret);
		return -EAGAIN;
	}
	return 0;
}

static int tde_runtime_suspend(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&tde->hw_lock);
	if (tde->hw_state == TDE_HW_OFF)
		return 0;
	ret = tde_reset(tde);
	if (ret) {
		/* Match stock tde_hal_set_clock: never gate clocks on an undrained AXI burst. */
		dev_err(dev, "TDE reset failed on suspend (%d); keeping clocks enabled\n", ret);
		/* Leave PM active so the next submission can retry the reset. */
		return -EBUSY;
	}
	tde_readback_free(tde);
	clk_bulk_disable_unprepare(ARRAY_SIZE(tde->clocks), tde->clocks);
	tde->hw_state = TDE_HW_OFF;
	return 0;
}

static int tde_suspend(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&tde->mutex);
	v4l2_m2m_suspend(tde->m2m);
	ret = pm_runtime_force_suspend(dev);
	if (!ret) {
		guard(mutex)(&tde->hw_lock);
		tde->system_suspended = true;
	} else {
		v4l2_m2m_resume(tde->m2m);
	}
	return ret;
}

static int tde_resume(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&tde->mutex);
	ret = pm_runtime_force_resume(dev);
	/* Each submission retries runtime power before touching the hardware. */
	mutex_lock(&tde->hw_lock);
	tde->system_suspended = false;
	mutex_unlock(&tde->hw_lock);
	v4l2_m2m_resume(tde->m2m);
	return ret;
}

static const struct dev_pm_ops tde_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(tde_suspend, tde_resume)
	RUNTIME_PM_OPS(tde_runtime_suspend, tde_runtime_resume, NULL)
};

static int tde_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk_tde_dev *tde;
	unsigned int i, j;
	__le32 *coeff;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	tde = kzalloc(sizeof(*tde), GFP_KERNEL);
	if (!tde)
		return -ENOMEM;
	tde->dev = get_device(dev);
	mutex_init(&tde->mutex);
	mutex_init(&tde->hw_lock);
	INIT_LIST_HEAD(&tde->quarantine);
	init_waitqueue_head(&tde->wait);
	tde->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tde->regs)) {
		ret = PTR_ERR(tde->regs);
		goto free_tde;
	}
	tde->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,crg");
	if (IS_ERR(tde->crg)) {
		ret = PTR_ERR(tde->crg);
		goto free_tde;
	}
	tde->clocks[0].id = "smmu";
	tde->clocks[1].id = "core";
	ret = clk_bulk_get(dev, ARRAY_SIZE(tde->clocks), tde->clocks);
	if (ret)
		goto free_tde;
	tde->core_reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(tde->core_reset)) {
		ret = PTR_ERR(tde->core_reset);
		goto put_clocks;
	}
	tde->smmu_reset = devm_reset_control_get_exclusive(dev, "smmu");
	if (IS_ERR(tde->smmu_reset)) {
		ret = PTR_ERR(tde->smmu_reset);
		goto put_clocks;
	}
	tde->irq = platform_get_irq(pdev, 0);
	if (tde->irq < 0) {
		ret = tde->irq;
		goto put_clocks;
	}
	tde->node = dma_alloc_coherent(dev, TDE_NODE_ALLOC_SIZE, &tde->node_dma, GFP_KERNEL);
	tde->coeff = dma_alloc_coherent(dev, 3 * TDE_COEFF_SIZE, &tde->coeff_dma, GFP_KERNEL);
	coeff = tde->coeff;
	if (!tde->node || !coeff) {
		ret = -ENOMEM;
		goto free_dma;
	}
	if (!tde->node_dma || (u64)tde->node_dma + TDE_NODE_ALLOC_SIZE > TDE_MAX_DMA ||
	    !tde->coeff_dma || (u64)tde->coeff_dma + 3 * TDE_COEFF_SIZE > TDE_MAX_DMA) {
		ret = -ERANGE;
		goto free_dma;
	}
	for (i = 0; i < ARRAY_SIZE(tde_horizontal); i++) {
		for (j = 0; j < ARRAY_SIZE(tde_horizontal[i]); j++)
			coeff[j] = cpu_to_le32(tde_horizontal[i][j]);
		for (j = 0; j < ARRAY_SIZE(tde_vertical[i]); j++)
			coeff[TDE_COEFF_SIZE / 4 + j] = cpu_to_le32(tde_vertical[i][j]);
		for (j = 0; j < ARRAY_SIZE(tde_deflicker[i]); j++)
			coeff[2 * TDE_COEFF_SIZE / 4 + j] = cpu_to_le32(tde_deflicker[i][j]);
		coeff += TDE_COEFF_BANK / 4;
	}
	ret = devm_request_irq(dev, tde->irq, tde_irq, IRQF_NO_AUTOEN, dev_name(dev), tde);
	if (ret)
		goto free_dma;
	tde->workqueue = alloc_ordered_workqueue("gk-tde", WQ_MEM_RECLAIM);
	if (!tde->workqueue) {
		ret = -ENOMEM;
		goto free_irq;
	}
	ret = v4l2_device_register(dev, &tde->v4l2);
	if (ret)
		goto destroy_queue;
	tde->m2m = v4l2_m2m_init(&gk_tde_m2m_ops);
	if (IS_ERR(tde->m2m)) {
		ret = PTR_ERR(tde->m2m);
		goto unregister_v4l2;
	}
	histb_vb2_isolated_memops_init(&tde->memops);
	tde->v4l2.release = gk_tde_device_release;
	strscpy(tde->video.name, "gk-tde", sizeof(tde->video.name));
	tde->video.fops = &gk_tde_fops;
	tde->video.ioctl_ops = &gk_tde_ioctl_ops;
	tde->video.lock = &tde->mutex;
	tde->video.v4l2_dev = &tde->v4l2;
	tde->video.vfl_dir = VFL_DIR_M2M;
	tde->video.release = video_device_release_empty;
	tde->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&tde->video, tde);
	platform_set_drvdata(pdev, tde);
	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	/* Video core holds v4l2 while registered or file handles remain open. */
	ret = video_register_device(&tde->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		v4l2_m2m_release(tde->m2m);
		goto unregister_v4l2;
	}
	return 0;

unregister_v4l2:
	v4l2_device_unregister(&tde->v4l2);
destroy_queue:
	destroy_workqueue(tde->workqueue);
free_irq:
	devm_free_irq(dev, tde->irq, tde);
free_dma:
	if (tde->coeff)
		dma_free_coherent(dev, 3 * TDE_COEFF_SIZE, tde->coeff, tde->coeff_dma);
	if (tde->node)
		dma_free_coherent(dev, TDE_NODE_ALLOC_SIZE, tde->node, tde->node_dma);
put_clocks:
	clk_bulk_put(ARRAY_SIZE(tde->clocks), tde->clocks);
free_tde:
	put_device(tde->dev);
	kfree(tde);
	return dev_err_probe(dev, ret, "failed to initialize graphics engine\n");
}

static void tde_quiesce(struct gk_tde_dev *tde)
{
	lockdep_assert_held(&tde->mutex);
	if (tde->removing)
		return;
	WRITE_ONCE(tde->removing, true);
	wake_up(&tde->wait);
	v4l2_m2m_suspend(tde->m2m);
	flush_workqueue(tde->workqueue);
	pm_runtime_disable(tde->dev);
	pm_runtime_dont_use_autosuspend(tde->dev);
	tde_runtime_suspend(tde->dev);
}

static void gk_tde_shutdown(struct platform_device *pdev)
{
	struct gk_tde_dev *tde = platform_get_drvdata(pdev);

	guard(mutex)(&tde->mutex);
	histb_vb2_m2m_error_queues(&tde->video);
	tde_quiesce(tde);
}

static void gk_tde_remove(struct platform_device *pdev)
{
	struct gk_tde_dev *tde = platform_get_drvdata(pdev);

	mutex_lock(&tde->mutex);
	v4l2_device_disconnect(&tde->v4l2);
	histb_vb2_m2m_unregister(&tde->video);
	tde_quiesce(tde);
	mutex_lock(&tde->hw_lock);
	devm_free_irq(tde->dev, tde->irq, tde);
	tde_bounce_free(tde);
	/* The engine may retain the descriptor, coefficient and bounce buffers. */
	if (tde_hw_dma_busy(tde)) {
		dev_err(tde->dev, "retaining TDE allocations after unconfirmed reset\n");
	} else {
		tde_readback_free(tde);
		histb_vb2_isolated_unpin(&tde->quarantine);
		dma_free_coherent(tde->dev, 3 * TDE_COEFF_SIZE,
				  tde->coeff, tde->coeff_dma);
		dma_free_coherent(tde->dev, TDE_NODE_ALLOC_SIZE, tde->node, tde->node_dma);
	}
	mutex_unlock(&tde->hw_lock);
	mutex_unlock(&tde->mutex);
	v4l2_device_unregister(&tde->v4l2);
	v4l2_device_put(&tde->v4l2);
}

static const struct of_device_id tde_of_match[] = {
	{ .compatible = "goke,gk6323v100c-tde" },
	{ }
};
MODULE_DEVICE_TABLE(of, tde_of_match);

struct platform_driver gk_tde_driver = {
	.probe = tde_probe,
	.remove = gk_tde_remove,
	.shutdown = gk_tde_shutdown,
	.driver = {
		.name = "gk-tde",
		.of_match_table = tde_of_match,
		.pm = pm_ptr(&tde_pm_ops),
	},
};
module_platform_driver(gk_tde_driver);

MODULE_DESCRIPTION("Goke GK6323V100C two-dimensional graphics engine");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
