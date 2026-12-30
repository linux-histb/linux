// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798CV200, Hi3798MV310 and GK6323V100C video post-processing subsystem
 *
 * Each SoC uses its own BSP vpss_v4_0 register/channel implementation.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>

#include "histb-media-smmu.h"
#include "histb-vb2-isolated.h"
#include "histb-vpss-internal.h"
#include <uapi/linux/histb-vpss.h>

bool histb_vpss_ifmd_alternate_sd;
module_param_named(ifmd_alternate_sd, histb_vpss_ifmd_alternate_sd, bool, 0644);
MODULE_PARM_DESC(ifmd_alternate_sd, "Force alternating-field GK6323 MCDI when ifmd_active=0");

bool histb_vpss_ifmd_active = true;
module_param_named(ifmd_active, histb_vpss_ifmd_active, bool, 0644);
MODULE_PARM_DESC(ifmd_active, "Apply IFMD cadence decisions to active GK6323 MCDI DEI control");

enum histb_vpss_format histb_vpss_format(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV16:
	case V4L2_PIX_FMT_NV61:
		return HISTB_VPSS_SP422;
	case V4L2_PIX_FMT_YUYV:
		return HISTB_VPSS_PACKED_YUYV;
	case V4L2_PIX_FMT_YVYU:
		return HISTB_VPSS_PACKED_YVYU;
	case V4L2_PIX_FMT_VYUY:
	case V4L2_PIX_FMT_UYVY:
		/* GK6323 selects the U/V order separately in RCH_ORDER. */
		return HISTB_VPSS_PACKED_UYVY;
	default:
		return HISTB_VPSS_SP420;
	}
}

bool histb_vpss_vu(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV21 || fourcc == V4L2_PIX_FMT_NV61;
}

static u32 histb_vpss_int_mask_reg(const struct histb_vpss *vpss)
{
	return vpss->backend->int_mask_reg;
}

bool histb_vpss_cv200_dma_valid(struct histb_vpss *vpss,
				dma_addr_t dma, size_t size)
{
	return histb_media_smmu_dma_range_valid(dma, size);
}

bool histb_vpss_dma_valid(struct histb_vpss *vpss,
			  dma_addr_t dma, size_t size)
{
	return vpss->backend->dma_valid(vpss, dma, size);
}

void histb_vpss_program_smmu(struct histb_vpss *vpss, bool enable)
{
	if (vpss->backend->mv310) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	if (!enable || !histb_media_smmu_ready(&vpss->smmu)) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_SCB_TTBR);
	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_CB_TTBR);
	writel(lower_32_bits(histb_media_smmu_err_rd_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_RD_ADDR);
	writel(lower_32_bits(histb_media_smmu_err_wr_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_WR_ADDR);
	/* Ensure SMMU tables and fault sinks are visible before enabling SMMU. */
	wmb();
	writel(BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
}

/*
 * GK6323 factory init contract (ref802):
 *  - vpss_hal_set_clock_en (0x82672c) / vpss_sys_set_hard_ck_gt_en (0x83b028):
 *    0x348[31]=1, 0x354[1]=1, 0x354[0]=0.
 *  - vpss_hal_set_mac_cfg (0x826608) -> vpss_base_opt_set_out_std (0x820904):
 *    0x400 (mstr0_routstanding[3:0]=15, mstr0_woutstanding[7:4]=7 -> 0x7f),
 *    0x404 (split_mode[3:0]=1, arb_mode[7:4]=1, mid_enable[8]=1 -> 0x111),
 *    and MAC channel config 0x5000 (prot[1:0]=2).
 *  - Local non-secure SMMU v2 (0xf000..0xf360) and 0x7e interrupt mask.
 */
static void histb_vpss_gk6323_init(struct histb_vpss *vpss)
{
	writel(readl(vpss->regs + GK6323_VPSS_CK_GT_EN) | BIT(31),
	       vpss->regs + GK6323_VPSS_CK_GT_EN);
	writel((readl(vpss->regs + GK6323_VPSS_HARD_CK_GT_EN) & ~BIT(0)) | BIT(1),
	       vpss->regs + GK6323_VPSS_HARD_CK_GT_EN);
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(8) | BIT(4) | 1, vpss->regs + MV310_VPSS_MST_CTRL);
	writel(GK6323_VPSS_MAC_CFG_DEFAULT, vpss->regs + MV310_VPSS_CHN_CFG);
	histb_vpss_program_smmu(vpss, true);
	if (histb_media_smmu_ready(&vpss->smmu)) {
		writel((3 << 16) | BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		writel(readl(vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK) &
		       ~GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
	}
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + vpss->backend->int_mask_reg);
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
}

void histb_vpss_program_node_smmu(struct histb_vpss *vpss)
{
	u32 bypass = histb_media_smmu_ready(&vpss->smmu) ? 0 : U32_MAX;

	histb_vpss_node_write(vpss, HISTB_VPSS_RCH_BYPASS, bypass);
	histb_vpss_node_write(vpss, HISTB_VPSS_WCH_BYPASS, bypass);
}

/* CV200 VPSS FIR tables: 17 stored phases; hardware mirrors the other 15. */
u32 histb_vpss_node_read(struct histb_vpss *vpss, u32 reg)
{
	return le32_to_cpu(vpss->node[reg / sizeof(*vpss->node)]);
}

void histb_vpss_dump_state(struct histb_vpss *vpss, const char *tag)
{
	static const u32 words[] = {
		HISTB_VPSS_CTRL, HISTB_VPSS_CTRL2, HISTB_VPSS_CTRL3,
		HISTB_VPSS_REFSIZE, HISTB_VPSS_IMG_SIZE,
		HISTB_VPSS_VHD0CROP_POS, HISTB_VPSS_VHD0CROP_SIZE,
		HISTB_VPSS_VHD0LBA_DSIZE, HISTB_VPSS_VHD0LBA_VFPOS,
		HISTB_VPSS_VHD0LBA_BK,
		HISTB_VPSS_STT_W_ADDR, HISTB_VPSS_ST_RD_ADDR,
		HISTB_VPSS_ST_WR_ADDR, HISTB_VPSS_ST_STRIDE,
		HISTB_VPSS_NEXT, HISTB_VPSS_START, HISTB_VPSS_INT_STATE,
		HISTB_VPSS_RAW_INT, HISTB_VPSS_PFCNT, HISTB_VPSS_MACCFG,
		HISTB_VPSS_TIMEOUT, HISTB_VPSS_FTCONFIG, HISTB_VPSS_EOF_CNT,
		HISTB_VPSS_BUSCTRL, HISTB_VPSS_DIECTRL, HISTB_VPSS_DIESTA,
		HISTB_VPSS_DEI_ADDR, HISTB_VPSS_MISC, HISTB_VPSS_INT_MASK,
		HISTB_VPSS_OUTPUT_CTRL, HISTB_VPSS_OUTPUT_SIZE,
		HISTB_VPSS_RCH_BYPASS, HISTB_VPSS_WCH_BYPASS,
		HISTB_VPSS_SMMU_CTRL, HISTB_VPSS_SMMU_SCB_TTBR,
		HISTB_VPSS_SMMU_CB_TTBR, HISTB_VPSS_SMMU_ERR_RD_ADDR,
		HISTB_VPSS_SMMU_ERR_WR_ADDR,
	};
	unsigned int i, q;

	if (vpss->backend->gk6323) {
		static const u32 node[] = {
			HISTB_VPSS_CTRL, HISTB_VPSS_CTRL3, GK6323_VPSS_VHD0_CROP_POS,
			GK6323_VPSS_VHD0_CROP_SIZE, MV310_VPSS_CF_Y, MV310_VPSS_CF_C,
			MV310_VPSS_OUT_Y, MV310_VPSS_OUT_C, GK6323_VPSS_ZME_CFG_ADDR,
			GK6323_VPSS_RCH_BYPASS, GK6323_VPSS_WCH_BYPASS, HISTB_VPSS_NEXT,
		};
		static const u32 regs[] = {
			HISTB_VPSS_INT_STATE, HISTB_VPSS_RAW_INT, MV310_VPSS_INT_MASK,
			GK6323_VPSS_SMMU_FAULT_PTW_NS, GK6323_VPSS_SMMU_FAULT_WR_NS,
			GK6323_VPSS_SMMU_FAULT_RD_NS,
		};

		for (i = 0; i < ARRAY_SIZE(node); i++)
			dev_err(vpss->dev, "vpss[%s] node %pad [%04x]=%08x\n", tag,
				&vpss->node_dma, node[i], histb_vpss_node_read(vpss, node[i]));
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			dev_err(vpss->dev, "vpss[%s] r[%04x]=%08x\n", tag,
				regs[i], readl(vpss->regs + regs[i]));
		return;
	}
	dev_err(vpss->dev, "vpss[%s] state:\n", tag);
	for (i = 0; i < ARRAY_SIZE(words); i++)
		dev_err(vpss->dev, "vpss[%s] r[%03x]=%08x\n", tag,
			words[i], readl(vpss->regs + words[i]));
	for (q = 0x4000; q < 0x4100; q += 16)
		dev_err(vpss->dev, "vpss[%s] dbg[%04x]=%08x %08x %08x %08x\n",
			tag, q, readl(vpss->regs + q), readl(vpss->regs + q + 4),
			readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
}

__le32 *histb_vpss_node_slot(struct histb_vpss *vpss, unsigned int slot)
{
	return (__le32 *)((u8 *)vpss->node + slot * HISTB_VPSS_NODE_SIZE);
}

dma_addr_t histb_vpss_node_slot_dma(const struct histb_vpss *vpss,
				    unsigned int slot)
{
	return vpss->node_dma + slot * HISTB_VPSS_NODE_SIZE;
}

void histb_vpss_node_slot_write(struct histb_vpss *vpss,
				unsigned int slot, u32 reg, u32 value)
{
	__le32 *node = histb_vpss_node_slot(vpss, slot);

	node[reg / sizeof(*node)] = cpu_to_le32(value);
}

void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg,
			   u32 value)
{
	vpss->node[reg / sizeof(*vpss->node)] = cpu_to_le32(value);
}

static int histb_vpss_gk6323_wait_version(struct histb_vpss *vpss, u32 expected)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(vpss->regs + GK6323_VPSS_VERSION, val,
				 val == expected, 10, 2000);
	if (ret)
		dev_warn_ratelimited(vpss->dev,
				     "VPSS version poll timed out (expected %#x, got %#x)\n",
				     expected, val);
	return ret;
}

static void histb_vpss_gate_clock(struct histb_vpss *vpss)
{
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
}

static void histb_vpss_mask_irqs(struct histb_vpss *vpss)
{
	disable_irq(vpss->irq);
	writel(0, vpss->regs + histb_vpss_int_mask_reg(vpss));
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323) {
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	}
}

/* PERI_CRG60.vpss_srst_req also resets the VPSS DMA engines. */
static int histb_vpss_assert_reset(struct histb_vpss *vpss)
{
	int ret = reset_control_assert(vpss->reset);

	if (ret)
		return ret;
	if (vpss->backend->gk6323) {
		fsleep(10);
		return histb_vpss_gk6323_wait_version(vpss, 0);
	}
	udelay(1);
	return 0;
}

static int histb_vpss_start(struct histb_vpss *vpss)
{
	int ret = reset_control_deassert(vpss->reset);

	if (ret)
		return ret;
	if (vpss->backend->gk6323) {
		fsleep(10);
		ret = histb_vpss_gk6323_wait_version(vpss, GK6323_VPSS_VERSION_ACTIVE);
		if (ret) {
			reset_control_assert(vpss->reset);
			return ret;
		}
	} else {
		udelay(1);
	}
	vpss->backend->init(vpss);
	enable_irq(vpss->irq);
	return 0;
}

int histb_vpss_reset(struct histb_vpss *vpss)
{
	int ret;

	if (!vpss->clock_enabled)
		return -EIO;

	histb_vpss_mask_irqs(vpss);
	ret = histb_vpss_assert_reset(vpss);
	if (!ret)
		ret = histb_vpss_start(vpss);
	/* Do not let a failed reset leave DMA running on returned surfaces. */
	if (ret)
		histb_vpss_gate_clock(vpss);
	return ret;
}

static irqreturn_t histb_vpss_irq(int irq, void *data)
{
	struct histb_vpss *vpss = data;
	u32 state, smmu_ns = 0;

	state = readl(vpss->regs + HISTB_VPSS_INT_STATE) &
		vpss->backend->int_all;
	if (vpss->backend->gk6323)
		smmu_ns = readl(vpss->regs + GK6323_VPSS_SMMU_INTNS) &
			  GK6323_VPSS_SMMU_INTNS_ALL;
	if (!state && !smmu_ns)
		return IRQ_NONE;

	if (state)
		writel(state, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (smmu_ns) {
		dev_err_ratelimited(vpss->dev,
				    "GK6323 VPSS SMMU NS fault=%#x rd=%#x wr=%#x ptw=%#x\n",
				    smmu_ns,
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_RD_NS),
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_WR_NS),
				    readl(vpss->regs + GK6323_VPSS_SMMU_FAULT_PTW_NS));
		/* Mask SMMU NS fault IRQs until next submit/reset to prevent IRQ storms. */
		writel(readl(vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK) |
		       GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
		writel(smmu_ns, vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		state |= vpss->backend->int_error;
	}
	vpss->irq_state |= state;
	if (state & (vpss->backend->int_done | vpss->backend->int_error))
		complete(&vpss->completion);

	return IRQ_HANDLED;
}

size_t histb_vpss_output_stride(const struct histb_vpss_frame *frame)
{
	if (frame->output_ten_bit)
		return ALIGN(DIV_ROUND_UP((size_t)frame->width, 4) * 5, 64);

	return ALIGN(frame->width, 64);
}

int histb_vpss_output_size(const struct histb_vpss_frame *frame,
			   size_t *size)
{
	size_t rows = frame->height;

	if (!frame->output_packed_yuv &&
	    check_add_overflow(rows, (size_t)frame->height / 2, &rows))
		return -EOVERFLOW;
	if (check_mul_overflow((size_t)frame->output_stride, rows, size))
		return -EOVERFLOW;

	return 0;
}

/*
 * CV200's Main10 tile surface is two NV12-sized regions: the high eight
 * bits, followed by the packed low two bits.  Keep the arithmetic here in
 * one place so the node builder and its caller agree on the addresses of the
 * low-bit planes, and so a malformed frame cannot wrap an address register.
 */
int histb_vpss_input_size(const struct histb_vpss_frame *frame,
			  size_t *size)
{
	u32 input_height = frame->input_height ?: frame->height;
	u32 aligned_height;
	size_t high;
	size_t low;

	if (!frame->input_height_align)
		return -EINVAL;
	if (frame->input_ten_bit && frame->input_stride % 4)
		return -EINVAL;

	aligned_height = ALIGN(input_height, frame->input_height_align);
	if (check_mul_overflow((size_t)frame->input_stride, aligned_height,
			       &high))
		return -EOVERFLOW;
	if (check_mul_overflow(high, 3, &high))
		return -EOVERFLOW;
	high /= 2;
	if (!frame->input_ten_bit) {
		*size = high;
		return 0;
	}

	if (check_mul_overflow((size_t)frame->input_stride / 4,
			       aligned_height, &low))
		return -EOVERFLOW;
	if (check_mul_overflow(low, 3, &low))
		return -EOVERFLOW;
	low /= 2;
	if (check_add_overflow(high, low, size))
		return -EOVERFLOW;

	return 0;
}

int histb_vpss_prepare_staging(struct histb_vpss *vpss,
			       const struct histb_vpss_frame *frame)
{
	size_t stride = histb_vpss_output_stride(frame);
	size_t size;

	if (check_mul_overflow(stride, (size_t)frame->height * 3 / 2, &size))
		return -EOVERFLOW;
	if (vpss->staging_cpu && vpss->staging_size >= size)
		return 0;

	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	vpss->staging_cpu = dma_alloc_noncoherent(vpss->dev, size,
						  &vpss->staging_dma,
						     DMA_FROM_DEVICE, GFP_KERNEL);
	if (!vpss->staging_cpu) {
		vpss->staging_size = 0;
		return -ENOMEM;
	}
	vpss->staging_size = size;
	if (!histb_vpss_dma_valid(vpss, vpss->staging_dma, size)) {
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
		vpss->staging_cpu = NULL;
		vpss->staging_size = 0;
		return -ERANGE;
	}

	return 0;
}

/*
 * The de-interlacer keeps per-field motion statistics in DDR: it reads the
 * previous field's block through VPSS_STRADDR and writes the current one to
 * VPSS_STWADDR, at VPSS_STSTRIDE.  The vendor sizes one block as
 * ((width + 3) / 4 * 2) rounded up to 16 and then to the 64-byte Y stride,
 * times half the woven frame height, and rotates three of them
 * (vpss_sttinf.c: VPSS_STTINFO_CalDieBufSize / VPSS_STTINFO_DieInit).
 *
 * The BSP halves the woven-frame height, leaving stride * field_height
 * bytes per motion-statistics slot.
 */
u32 histb_vpss_dei_st_stride(u32 width)
{
	return ALIGN(((width + 3) / 4 * 2 + 15) / 16 * 16, 64);
}

void histb_vpss_free_dei_st(struct histb_vpss *vpss,
			    struct histb_vpss_dei_st *st)
{
	if (st->cpu)
		dma_free_coherent(vpss->dev, st->size, st->cpu, st->dma);
	*st = (struct histb_vpss_dei_st) { };
}

int histb_vpss_prepare_dei_st(struct histb_vpss *vpss,
			      struct histb_vpss_dei_st *st,
			      u32 width, u32 field_height,
			      dma_addr_t ref_dma, dma_addr_t cur_dma,
			      bool prime, bool check_continuity)
{
	size_t slot = (size_t)histb_vpss_dei_st_stride(width) * field_height;
	size_t size = slot * HISTB_VPSS_DEI_ST_SLOTS + HISTB_VPSS_STT_W_SIZE;
	bool discontinuous = check_continuity && st->seq > 0 &&
			     ref_dma != st->last_ref_dma &&
			     ref_dma != st->last_cur_dma;

	if (!slot)
		return -EINVAL;
	if (st->cpu && st->size >= size) {
		if (prime || discontinuous || st->width != width ||
		    st->height != field_height) {
			memset(st->cpu, 0, size);
			st->seq = 0;
			st->width = width;
			st->height = field_height;
		}
		st->last_ref_dma = ref_dma;
		st->last_cur_dma = cur_dma;
		return 0;
	}

	if (st->cpu)
		dma_free_coherent(vpss->dev, st->size, st->cpu, st->dma);
	st->cpu = dma_alloc_coherent(vpss->dev, size, &st->dma, GFP_KERNEL);
	if (!st->cpu) {
		*st = (struct histb_vpss_dei_st) { };
		return -ENOMEM;
	}
	st->size = size;
	st->seq = 0;
	st->width = width;
	st->height = field_height;
	st->last_ref_dma = ref_dma;
	st->last_cur_dma = cur_dma;
	memset(st->cpu, 0, size);
	if (!histb_vpss_dma_valid(vpss, st->dma, size)) {
		histb_vpss_free_dei_st(vpss, st);
		return -ERANGE;
	}

	return 0;
}

static __le64 histb_vpss_unpack_group(const u8 *src)
{
	u8 lsb[4];
	u8 msb[4];
	u64 packed;

	lsb[0] = src[0];
	msb[0] = src[1] & 3;
	lsb[1] = (src[1] >> 2) | ((src[2] & 3) << 6);
	msb[1] = (src[2] >> 2) & 3;
	lsb[2] = (src[2] >> 4) | ((src[3] & 0xf) << 4);
	msb[2] = (src[3] >> 4) & 3;
	lsb[3] = (src[3] >> 6) | ((src[4] & 0x3f) << 2);
	msb[3] = src[4] >> 6;

	packed = ((u64)(lsb[0] | (msb[0] << 8)) << 6) |
		 ((u64)(lsb[1] | (msb[1] << 8)) << 22) |
		 ((u64)(lsb[2] | (msb[2] << 8)) << 38) |
		 ((u64)(lsb[3] | (msb[3] << 8)) << 54);

	return cpu_to_le64(packed);
}

void histb_vpss_unpack_p010(struct histb_vpss *vpss,
			    const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 packed_stride = histb_vpss_output_stride(frame);
	u32 plane, row, column;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *src_row = src + src_base + row * packed_stride;
			u8 *dst_row = dst + dst_base + row * frame->output_stride;

			for (column = 0; column < frame->width; column += 4)
				put_unaligned(histb_vpss_unpack_group(src_row + column * 5 / 4),
					      (__le64 *)(dst_row + column * 2));
		}
	}
}

void histb_vpss_copy_nv12(struct histb_vpss *vpss,
			  const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 source_stride = histb_vpss_output_stride(frame);
	u32 plane, row;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? source_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++)
			memcpy(dst + dst_base + row * frame->output_stride,
			       src + src_base + row * source_stride,
			       frame->width);
	}
}

/* MV310 VPSS ZME FIR tables: LH6/LV4/CH4/CV4, unity = 64, 17 mirrored phases. */
static const struct histb_vpss_backend histb_vpss_gk6323_backend = {
	.gk6323 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_gk6323_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
};

int histb_vpss_dei_owned(struct histb_vpss *vpss,
			 const struct histb_vpss_dei_frame *frame,
			 dma_addr_t output_dma,
			 struct histb_vpss_dei_st *st,
			 bool check_continuity)
{
	if (!vpss || !st || !frame || !frame->width || !frame->height ||
	    !frame->stride || !frame->output_stride)
		return -EINVAL;
	if (vpss->backend->mv310)
		return histb_vpss_mv310_dei(vpss, frame, output_dma, st,
					    check_continuity);
	if (vpss->backend->gk6323)
		return histb_vpss_gk6323_dei_owned(vpss, frame, output_dma, st,
						   check_continuity);
	return histb_vpss_cv200_dei_owned(vpss, frame, output_dma, st,
					  check_continuity);
}

int histb_vpss_dei(struct histb_vpss *vpss,
		   const struct histb_vpss_dei_frame *frame,
		   dma_addr_t output_dma)
{
	return histb_vpss_dei_owned(vpss, frame, output_dma,
				    vpss ? &vpss->dei_st : NULL, true);
}
EXPORT_SYMBOL_GPL(histb_vpss_dei);

bool histb_vpss_cv200_scale_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	/* The ZME ratio registers encode less than 16:1 in each axis. */
	return (u64)iw < (u64)ow * HISTB_VPSS_ZME_MAX_REDUCTION &&
	       (u64)ih < (u64)oh * HISTB_VPSS_ZME_MAX_REDUCTION;
}

size_t histb_vpss_nr_size(const struct histb_vpss_nr *nr)
{
	return 2 * (nr->frame_size + nr->mad_size) + nr->aux_size;
}

void histb_vpss_nr_free(struct histb_vpss *vpss, struct histb_vpss_nr *nr)
{
	if (nr->cpu)
		dma_free_coherent(vpss->dev, histb_vpss_nr_size(nr), nr->cpu, nr->dma);
	*nr = (struct histb_vpss_nr) { };
}

int histb_vpss_nr_alloc(struct histb_vpss *vpss, struct histb_vpss_nr *nr,
			u32 width, u32 height)
{
	size_t size;

	/* WBC_MODE_NORMAL and NR_MODE_FRAME on CV200 both have two slots. */
	nr->stride = ALIGN(width, 64);
	nr->mad_stride = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	nr->frame_size = (size_t)nr->stride * (height + height / 2);
	nr->mad_size = (size_t)nr->mad_stride * height;
	nr->aux_size = vpss->backend->gk6323 ?
		histb_vpss_gk6323_mcnr_size(width, height) : HISTB_VPSS_STT_W_SIZE;
	size = histb_vpss_nr_size(nr);
	nr->cpu = dma_alloc_coherent(vpss->dev, size, &nr->dma, GFP_KERNEL);
	if (!nr->cpu)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, nr->dma, size)) {
		histb_vpss_nr_free(vpss, nr);
		return -ERANGE;
	}

	return 0;
}

bool histb_vpss_rotation_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	return iw == oh && ih == ow &&
	       IS_ALIGNED(iw | ih, HISTB_VPSS_CV200_ROTATE_ALIGN);
}

int histb_vpss_submit(struct histb_vpss *vpss)
{
	unsigned long timeout;
	int ret;

	if (!vpss->backend->mv310 &&
	    histb_media_smmu_consume_tlb_sync(&vpss->smmu)) {
		ret = histb_vpss_reset(vpss);
		if (ret)
			return ret;
	}

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323) {
		writel(GK6323_VPSS_SMMU_INTNS_ALL,
		       vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		if (histb_media_smmu_ready(&vpss->smmu))
			writel(readl(vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK) &
			       ~GK6323_VPSS_SMMU_INTNS_ALL,
			       vpss->regs + GK6323_VPSS_SMMU_INTNS_MASK);
	}
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* The engine must observe PNEXT only after the complete DDR node. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		histb_vpss_dump_state(vpss, "timeout");
		dev_err(vpss->dev, "post-processing timed out\n");
		return -ETIMEDOUT;
	}
	if (vpss->irq_state & vpss->backend->int_error) {
		histb_vpss_dump_state(vpss, "error");
		dev_err(vpss->dev, "post-processing failed, state=%#x\n", vpss->irq_state);
		return -EIO;
	}
	return 0;
}

int histb_vpss_process(struct histb_vpss *vpss,
		       const struct histb_vpss_frame *frame,
		       struct histb_vpss_nr *nr,
		       const struct histb_vpss_transform *transform)
{
	if (vpss && vpss->backend->detile)
		return vpss->backend->detile(vpss, frame);
	if (vpss && vpss->backend->gk6323)
		return histb_vpss_gk6323_process(vpss, frame, nr, transform);
	return histb_vpss_cv200_process(vpss, frame, nr, transform);
}

int histb_vpss_detile(struct histb_vpss *vpss, const struct histb_vpss_frame *frame)
{
	return histb_vpss_process(vpss, frame, NULL, NULL);
}
EXPORT_SYMBOL_GPL(histb_vpss_detile);

static struct platform_driver histb_vpss_driver;

struct histb_vpss *histb_vpss_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct device_node *node;
	struct histb_vpss *vpss;

	node = of_parse_phandle(consumer->of_node, "hisilicon,vpss", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (!device_trylock(&pdev->dev)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	if (pdev->dev.driver != &histb_vpss_driver.driver ||
	    !device_is_bound(&pdev->dev) ||
	    READ_ONCE(pdev->dev.links.status) != DL_DEV_DRIVER_BOUND) {
		device_unlock(&pdev->dev);
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	vpss = platform_get_drvdata(pdev);
	if (!vpss || READ_ONCE(vpss->removing)) {
		device_unlock(&pdev->dev);
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	if (!device_link_add(consumer, &pdev->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER | DL_FLAG_PM_RUNTIME)) {
		device_unlock(&pdev->dev);
		put_device(&pdev->dev);
		return ERR_PTR(-ENOMEM);
	}
	device_unlock(&pdev->dev);

	return vpss;
}
EXPORT_SYMBOL_GPL(histb_vpss_get);

void histb_vpss_put(struct histb_vpss *vpss)
{
	if (vpss)
		put_device(vpss->dev);
}
EXPORT_SYMBOL_GPL(histb_vpss_put);

static int histb_vpss_power_on(struct histb_vpss *vpss)
{
	int ret;

	/* Only GK6323 requires a running core clock for the reset handshake. */
	if (!vpss->backend->gk6323) {
		ret = histb_vpss_assert_reset(vpss);
		if (ret)
			return ret;
		if (!vpss->backend->mv310) {
			ret = clk_set_rate(vpss->clock, HISTB_VPSS_CORE_RATE);
			if (ret)
				return ret;
			if (clk_get_rate(vpss->clock) != HISTB_VPSS_CORE_RATE) {
				dev_err_ratelimited(vpss->dev,
						    "VPSS core clock did not reach %lu Hz\n",
						    HISTB_VPSS_CORE_RATE);
				return -EIO;
			}
		}
	}

	ret = clk_prepare_enable(vpss->clock);
	if (ret)
		return ret;
	vpss->clock_enabled = true;
	if (vpss->backend->gk6323) {
		fsleep(10);
		ret = histb_vpss_assert_reset(vpss);
	} else {
		udelay(1);
	}
	if (!ret)
		ret = histb_vpss_start(vpss);
	if (ret)
		histb_vpss_gate_clock(vpss);
	return ret;
}

static int histb_vpss_runtime_resume(struct device *dev)
{
	int ret = histb_vpss_power_on(dev_get_drvdata(dev));

	if (ret) {
		/* Keep transient clock/reset failures retryable by runtime PM. */
		dev_err_ratelimited(dev, "VPSS power up failed (%d)\n", ret);
		return -EAGAIN;
	}
	return 0;
}

int histb_vpss_job_get(struct histb_vpss *vpss)
{
	int ret;

	lockdep_assert_held(&vpss->lock);
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		return ret;

	/* A failed job reset can gate the clock while a decoder still holds PM. */
	if (vpss->clock_enabled)
		return 0;

	ret = histb_vpss_power_on(vpss);
	if (ret)
		pm_runtime_put_autosuspend(vpss->dev);
	return ret;
}

static int histb_vpss_stop(struct histb_vpss *vpss)
{
	int ret;

	histb_vpss_mask_irqs(vpss);
	histb_vpss_program_smmu(vpss, false);
	ret = histb_vpss_assert_reset(vpss);
	if (ret)
		dev_err_ratelimited(vpss->dev, "VPSS suspend reset failed (%d)\n", ret);
	return ret;
}

static int histb_vpss_runtime_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);

	if (!vpss->clock_enabled)
		return 0;

	if (histb_vpss_stop(vpss)) {
		/* PM stays active. Restore the SMMU and IRQs or force a cold retry. */
		if (histb_vpss_start(vpss))
			histb_vpss_gate_clock(vpss);
		return -EBUSY;
	}
	histb_vpss_gate_clock(vpss);
	return 0;
}

static void histb_vpss_set_paused(struct histb_vpss *vpss, bool paused)
{
	lockdep_assert_held(&vpss->dev_mutex);
	if (vpss->quiescing == paused)
		return;

	/* Both M2M calls can depend on device_run, which takes lock. */
	if (paused)
		v4l2_m2m_suspend(vpss->m2m_dev);

	/* Join internal decoder DMA as well as the video node. */
	scoped_guard(mutex, &vpss->lock)
		vpss->quiescing = paused;

	if (!paused)
		v4l2_m2m_resume(vpss->m2m_dev);
}

static int __maybe_unused histb_vpss_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&vpss->dev_mutex);
	histb_vpss_set_paused(vpss, true);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		histb_vpss_set_paused(vpss, false);
	return ret;
}

static int __maybe_unused histb_vpss_resume(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&vpss->dev_mutex);
	ret = pm_runtime_force_resume(dev);
	if (ret)
		histb_vb2_m2m_error_streaming_queues(&vpss->vfd);
	histb_vpss_set_paused(vpss, false);
	return ret;
}

static const struct dev_pm_ops histb_vpss_pm_ops = {
	SET_RUNTIME_PM_OPS(histb_vpss_runtime_suspend,
			   histb_vpss_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(histb_vpss_suspend, histb_vpss_resume)
};

static void histb_vpss_device_release(struct v4l2_device *v4l2_dev)
{
	struct histb_vpss *vpss = container_of(v4l2_dev, struct histb_vpss,
					       v4l2_dev);

	if (vpss->m2m_dev)
		v4l2_m2m_release(vpss->m2m_dev);
	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	if (vpss->snr_mad_cpu)
		dma_free_coherent(vpss->dev, vpss->snr_mad_size,
				  vpss->snr_mad_cpu, vpss->snr_mad_dma);
	histb_vpss_free_dei_st(vpss, &vpss->dei_st);
	if (vpss->node)
		dma_free_coherent(vpss->dev, vpss->node_alloc_size,
				  vpss->node, vpss->node_dma);
	if (vpss->stt_cpu)
		dma_free_coherent(vpss->dev, vpss->stt_size,
				  vpss->stt_cpu, vpss->stt_dma);
	if (vpss->smmu_prepared)
		histb_media_smmu_release_identity(&vpss->smmu);
	histb_media_rmem_put(vpss->reserved_mem);
	put_device(vpss->dev);
	kfree(vpss);
}

static int histb_vpss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_vpss *vpss;
	int ret;

	vpss = kzalloc(sizeof(*vpss), GFP_KERNEL);
	if (!vpss)
		return -ENOMEM;
	vpss->dev = get_device(dev);
	vpss->mv310 = of_device_is_compatible(dev->of_node,
					      "hisilicon,hi3798mv310-vpss");
	if (of_device_is_compatible(dev->of_node, "goke,gk6323v100c-vpss"))
		vpss->backend = &histb_vpss_gk6323_backend;
	else
		vpss->backend = vpss->mv310 ? &histb_vpss_mv310_backend :
					&histb_vpss_cv200_backend;
	vpss->regs = devm_platform_ioremap_resource(pdev, 0);
	{
		struct resource *res = platform_get_resource(pdev,
							     IORESOURCE_MEM, 0);

		vpss->regs_phys = res ? res->start : 0;
		if (vpss->backend->mv310 && (!res || resource_size(res) < SZ_64K)) {
			ret = dev_err_probe(dev, -EINVAL,
					    "MV310 requires a 64 KiB aperture\n");
			goto err_free;
		}
		if (vpss->backend->gk6323 &&
		    (!res || resource_size(res) < 0xf540)) {
			ret = dev_err_probe(dev, -EINVAL,
					    "GK6323 requires the factory VPSS aperture\n");
			goto err_free;
		}
	}
	if (IS_ERR(vpss->regs)) {
		ret = PTR_ERR(vpss->regs);
		goto err_free;
	}
	vpss->clock = devm_clk_get(dev, "core");
	if (IS_ERR(vpss->clock)) {
		ret = dev_err_probe(dev, PTR_ERR(vpss->clock),
				    "failed to get core clock\n");
		goto err_free;
	}
	vpss->reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(vpss->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(vpss->reset),
				    "failed to get reset\n");
		goto err_free;
	}
	vpss->irq = platform_get_irq(pdev, 0);
	if (vpss->irq < 0) {
		ret = vpss->irq;
		goto err_free;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(vpss->backend->dma_bits));
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to set DMA mask\n");
		goto err_free;
	}
	vpss->reserved_mem = histb_media_rmem_get(dev);
	if (IS_ERR(vpss->reserved_mem)) {
		ret = dev_err_probe(dev, PTR_ERR(vpss->reserved_mem),
				    "failed to attach reserved DMA pool\n");
		goto err_free;
	}
	if (vpss->backend->mv310) {
		vpss->stt_size = HISTB_VPSS_STT_W_SIZE;
		vpss->stt_cpu = dma_alloc_coherent(dev, vpss->stt_size,
						   &vpss->stt_dma, GFP_KERNEL);
		if (!vpss->stt_cpu) {
			ret = -ENOMEM;
			goto err_mem;
		}
	} else {
		ret = histb_media_smmu_prepare_identity(&vpss->smmu, dev);
		if (ret) {
			ret = dev_err_probe(dev, ret,
					    "failed to prepare media SMMU\n");
			goto err_mem;
		}
		vpss->smmu_prepared = true;
		if (vpss->backend->gk6323) {
			void *stt = dma_alloc_coherent(dev,
						       GK6323_VPSS_STT_W_SIZE,
						       &vpss->stt_dma,
						       GFP_KERNEL);

			if (!stt) {
				ret = -ENOMEM;
				goto err_smmu;
			}
			vpss->stt_cpu = stt;
			vpss->stt_size = GK6323_VPSS_STT_W_SIZE;
			if (!histb_vpss_dma_valid(vpss, vpss->stt_dma,
						  GK6323_VPSS_STT_W_SIZE)) {
				ret = dev_err_probe(dev, -ERANGE,
						    "invalid WSTT DMA range\n");
				goto err_stt;
			}
		}
	}

	{
		size_t node_bytes = vpss->backend->gk6323 ?
			GK6323_VPSS_NODE_COUNT * HISTB_VPSS_NODE_SIZE :
			HISTB_VPSS_NODE_SIZE;

		vpss->node_alloc_size = vpss->backend->gk6323 ?
			GK6323_VPSS_TOTAL_NODE_SIZE : HISTB_VPSS_TOTAL_NODE_SIZE;
		vpss->node = dma_alloc_coherent(dev, vpss->node_alloc_size,
						&vpss->node_dma, GFP_KERNEL);
		if (!vpss->node) {
			ret = -ENOMEM;
			goto err_stt;
		}
		if (!histb_vpss_dma_valid(vpss, vpss->node_dma,
					  vpss->node_alloc_size)) {
			ret = -ERANGE;
			goto free_node;
		}
		vpss->zme_coef = (void *)vpss->node + node_bytes;
		vpss->zme_coef_dma = vpss->node_dma + node_bytes;
	}
	vpss->backend->load_coefficients(vpss);
	mutex_init(&vpss->lock);
	init_completion(&vpss->completion);
	mutex_init(&vpss->dev_mutex);
	ret = v4l2_device_register(dev, &vpss->v4l2_dev);
	if (ret)
		goto free_node;
	vpss->m2m_dev = v4l2_m2m_init(&histb_vpss_m2m_ops);
	if (IS_ERR(vpss->m2m_dev)) {
		ret = PTR_ERR(vpss->m2m_dev);
		vpss->m2m_dev = NULL;
		goto unregister_v4l2;
	}
	vpss->v4l2_dev.release = histb_vpss_device_release;
	strscpy(vpss->vfd.name, "histb-vpss", sizeof(vpss->vfd.name));
	vpss->vfd.fops = &histb_vpss_m2m_fops;
	vpss->vfd.ioctl_ops = &histb_vpss_m2m_ioctl_ops;
	vpss->vfd.minor = -1;
	vpss->vfd.release = video_device_release_empty;
	vpss->vfd.lock = &vpss->dev_mutex;
	vpss->vfd.v4l2_dev = &vpss->v4l2_dev;
	vpss->vfd.vfl_dir = VFL_DIR_M2M;
	vpss->vfd.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&vpss->vfd, vpss);
	ret = devm_request_irq(dev, vpss->irq, histb_vpss_irq,
			       IRQF_NO_AUTOEN, dev_name(dev), vpss);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto release_m2m;
	}
	platform_set_drvdata(pdev, vpss);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = video_register_device(&vpss->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		platform_set_drvdata(pdev, NULL);
		devm_free_irq(dev, vpss->irq, vpss);
		ret = dev_err_probe(dev, ret, "failed to register video device\n");
		goto release_m2m;
	}
	dev_info(dev, "registered /dev/video%d for video post-processing\n",
		 vpss->vfd.num);
	dev_info(dev, "registered native tile post-processor\n");
	return 0;

release_m2m:
	v4l2_m2m_release(vpss->m2m_dev);
	vpss->m2m_dev = NULL;
unregister_v4l2:
	v4l2_device_unregister(&vpss->v4l2_dev);
free_node:
	dma_free_coherent(dev, vpss->node_alloc_size,
			  vpss->node, vpss->node_dma);
err_stt:
	if (vpss->stt_cpu)
		dma_free_coherent(dev, vpss->stt_size,
				  vpss->stt_cpu, vpss->stt_dma);
err_smmu:
	if (vpss->smmu_prepared)
		histb_media_smmu_release_identity(&vpss->smmu);
err_mem:
	histb_media_rmem_put(vpss->reserved_mem);
err_free:
	put_device(vpss->dev);
	kfree(vpss);
	return ret;
}

static void histb_vpss_quiesce(struct histb_vpss *vpss)
{
	lockdep_assert_held(&vpss->dev_mutex);
	if (vpss->removing)
		return;

	video_unregister_device(&vpss->vfd);
	v4l2_device_disconnect(&vpss->v4l2_dev);
	WRITE_ONCE(vpss->removing, true);
	histb_vpss_set_paused(vpss, true);
	histb_vb2_m2m_error_queues(&vpss->vfd);
	pm_runtime_disable(vpss->dev);
	pm_runtime_dont_use_autosuspend(vpss->dev);
	if (vpss->clock_enabled) {
		histb_vpss_stop(vpss);
		histb_vpss_gate_clock(vpss);
	}
}

static void histb_vpss_shutdown(struct platform_device *pdev)
{
	struct histb_vpss *vpss = platform_get_drvdata(pdev);

	if (!vpss)
		return;

	guard(mutex)(&vpss->dev_mutex);
	histb_vpss_quiesce(vpss);
}

static void histb_vpss_remove(struct platform_device *pdev)
{
	struct histb_vpss *vpss = platform_get_drvdata(pdev);

	mutex_lock(&vpss->dev_mutex);
	histb_vpss_quiesce(vpss);
	devm_free_irq(vpss->dev, vpss->irq, vpss);
	mutex_unlock(&vpss->dev_mutex);

	platform_set_drvdata(pdev, NULL);
	v4l2_device_unregister(&vpss->v4l2_dev);
	v4l2_device_put(&vpss->v4l2_dev);
}

static const struct of_device_id histb_vpss_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-vpss" },
	{ .compatible = "hisilicon,hi3798mv310-vpss" },
	{ .compatible = "goke,gk6323v100c-vpss" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_vpss_of_match);

static struct platform_driver histb_vpss_driver = {
	.probe = histb_vpss_probe,
	.remove = histb_vpss_remove,
	.shutdown = histb_vpss_shutdown,
	.driver = {
		.name = "histb-vpss",
		.of_match_table = histb_vpss_of_match,
		.pm = &histb_vpss_pm_ops,
	},
};
module_platform_driver(histb_vpss_driver);

MODULE_DESCRIPTION("Hi3798CV200, Hi3798MV310 and GK6323V100C video post-processing");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
