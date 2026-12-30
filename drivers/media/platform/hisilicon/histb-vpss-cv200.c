// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy HiSilicon Hi3798CV200 and Hi3798MV310 VPSS backend implementations.
 *
 * Isolated from the shared VPSS core and GK6323V100C pipeline so legacy
 * CV200/MV310 register programming and DMA contracts remain self-contained.
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "histb-media-smmu.h"
#include "histb-vpss-internal.h"

static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width);

static bool histb_vpss_mv310_dma_valid(struct histb_vpss *vpss,
				       dma_addr_t dma, size_t size)
{
	return size && dma <= U32_MAX && size - 1 <= U32_MAX - dma;
}


static void histb_vpss_mv310_init(struct histb_vpss *vpss)
{
	/* BSP SetMacCfg: read=15, write=7, arb=1, MID=1, split=256.
	 * cas_mmu_bypass also makes the linked-list fetch use physical DMA.
	 */
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(10) | BIT(8) | BIT(4) | 1,
	       vpss->regs + MV310_VPSS_MST_CTRL);
	writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + MV310_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}


static u32 histb_vpss_pack_10bit(s16 c0, s16 c1, s16 c2)
{
	return ((u16)c0 & GENMASK(9, 0)) |
	       (((u16)c1 & GENMASK(9, 0)) << 10) |
	       (((u16)c2 & GENMASK(9, 0)) << 20);
}

static u32 histb_vpss_pack_16bit(s16 c0, s16 c1)
{
	return (u16)c0 | (u32)(u16)c1 << 16;
}

static void histb_vpss_load_zme_hl8(struct histb_vpss *vpss, u32 offset,
				     const s16 coef[17][8])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 3] =
			cpu_to_le32(histb_vpss_pack_10bit(c[0], c[1], c[2]));
		dst[phase * 3 + 1] =
			cpu_to_le32(histb_vpss_pack_10bit(c[3], c[4], c[5]));
		dst[phase * 3 + 2] =
			cpu_to_le32(histb_vpss_pack_10bit(c[6], c[7], 0));
	}
}

static void histb_vpss_load_zme_4t(struct histb_vpss *vpss, u32 offset,
				    const s16 coef[17][4])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 2] = cpu_to_le32(histb_vpss_pack_16bit(c[0], c[1]));
		dst[phase * 2 + 1] =
			cpu_to_le32(histb_vpss_pack_16bit(c[2], c[3]));
	}
}

static void histb_vpss_load_zme_coefficients(struct histb_vpss *vpss)
{
	memset(vpss->zme_coef, 0, HISTB_VPSS_ZME_COEF_SIZE);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_UP_OFFSET,
				 histb_vpss_zme_hl8_up);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_EXACT_OFFSET,
				 histb_vpss_zme_hl8_exact);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_MID_OFFSET,
				 histb_vpss_zme_hl8_mid);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_LOW_OFFSET,
				 histb_vpss_zme_hl8_low);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_EXACT_OFFSET,
				histb_vpss_zme_4t_exact);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_MID_OFFSET,
				histb_vpss_zme_4t_mid);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_LOW_OFFSET,
				histb_vpss_zme_4t_low);
}

static u32 histb_vpss_zme_hl8_offset(u32 input, u32 output)
{
	if (output > input)
		return HISTB_VPSS_ZME_HL_UP_OFFSET;
	if (output == input)
		return HISTB_VPSS_ZME_HL_EXACT_OFFSET;
	if ((u64)output * 2 >= input)
		return HISTB_VPSS_ZME_HL_MID_OFFSET;

	return HISTB_VPSS_ZME_HL_LOW_OFFSET;
}

static u32 histb_vpss_zme_4t_offset(u32 input, u32 output)
{
	if (output == input)
		return HISTB_VPSS_ZME_4T_EXACT_OFFSET;
	if (output > input || (u64)output * 2 >= input)
		return HISTB_VPSS_ZME_4T_MID_OFFSET;

	return HISTB_VPSS_ZME_4T_LOW_OFFSET;
}

/*
 * The BSP's VPSS_HAL_SetPortCfg() runs VHD0 through the ZME for every port,
 * including a 1:1 de-interlace output.  For a 1:1 conversion the vendor PQ
 * algorithm enables the four scaler channels but puts every FIR in copy
 * mode: bZmeMdHL/HC/VL/VC are all false when the ratios are exactly 1.0 and
 * the phase is zero.  Enabling the FIRs here exposes their vertical lead-in
 * at the top of every bottom-field result.  Program the vendor copy path and
 * the full-frame crop/LBA window.
 */
void histb_vpss_config_dei_port(struct histb_vpss *vpss, u32 in_width,
				       u32 in_height, u32 out_width, u32 out_height)
{
	u32 hratio = div_u64((u64)in_width * HISTB_VPSS_ZME_H_RATIO_PRECISION, out_width);
	u32 vratio = div_u64((u64)in_height * HISTB_VPSS_ZME_V_RATIO_PRECISION, out_height);
	u32 hl_offset = histb_vpss_zme_hl8_offset(in_width, out_width);
	u32 vc_offset = histb_vpss_zme_4t_offset(in_height, out_height);
	u32 hc_offset = histb_vpss_zme_4t_offset(in_width, out_width);
	u32 ctrl3 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3);

	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_ZME_HSP));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hl_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
			      HISTB_VPSS_ZME_H_LUMA_EN |
			      HISTB_VPSS_ZME_H_CHROMA_EN | hratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
			      HISTB_VPSS_ZME_V_LUMA_EN |
			      HISTB_VPSS_ZME_V_CHROMA_EN |
			      HISTB_VPSS_ZME_FMT_420_IN |
			      HISTB_VPSS_ZME_FMT_420_OUT);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);

	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
			      (in_height - 1) << 16 | (in_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3,
			      ctrl3 | HISTB_VPSS_CTRL3_ZME_EN |
			      HISTB_VPSS_CTRL3_VHD0_CROP_EN |
			      HISTB_VPSS_CTRL3_VHD0_LBA_EN);
}


void histb_vpss_mv310_load_coefficients(struct histb_vpss *vpss)
{
	unsigned int table, phase, tap;

	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_hcoef); table++) {
		__le32 *dst = (void *)vpss->zme_coef + table * 0x100;

		for (phase = 0; phase < 17; phase++)
			for (tap = 0; tap < 6; tap += 2)
				*dst++ = cpu_to_le32(histb_vpss_pack_16bit(
					histb_vpss_mv310_hcoef[table][phase][tap],
					histb_vpss_mv310_hcoef[table][phase][tap + 1]));
	}
	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_vcoef); table++)
		histb_vpss_load_zme_4t(vpss, 0x600 + table * 0x100,
				     histb_vpss_mv310_vcoef[table]);
}

u32 histb_vpss_mv310_hcoef_offset(u32 in, u32 out)
{
	if (out > in)
		return 0;
	if (out == in)
		return 0x100;
	if (out * 4 >= in * 3)
		return 0x200;
	if (out * 2 >= in)
		return 0x300;
	if (out * 3 >= in)
		return 0x400;
	return 0x500;
}

u32 histb_vpss_mv310_vcoef_offset(u32 in, u32 out)
{
	return 0x600 + (out == in ? 0 : out * 2 >= in ? 1 : 2) * 0x100;
}

static void histb_vpss_mv310_build_node(struct histb_vpss *vpss,
				     const struct histb_vpss_frame *frame,
				     dma_addr_t output, u32 stride)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	bool tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	bool scale = iw != frame->width || ih != frame->height;
	u32 cf = BIT(31) | BIT(28) | BIT(27) | BIT(26) | BIT(23);
	u32 out = BIT(31) | BIT(29);
	u32 ctrl = BIT(3);

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (iw > 1920 || frame->output_ten_bit)
		ctrl |= BIT(20);
	if (tile)
		cf |= BIT(4);
	/* BSP 10->8 tiled conversion reads the high-eight-bit surface. */
	if (frame->input_ten_bit && (frame->output_ten_bit || !tile))
		cf |= BIT(12);
	if (frame->output_ten_bit)
		out |= BIT(8);
	if (frame->input_nv21)
		out |= BIT(16);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE, (ih - 1) << 16 | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma + frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + frame->input_c_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      frame->input_c_stride << 16 | frame->input_stride);
	if (frame->input_ten_bit && tile && frame->output_ten_bit) {
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_Y,
			lower_32_bits(frame->input_dma + frame->input_low_y_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_C,
			lower_32_bits(frame->input_dma + frame->input_low_c_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_STRIDE,
			frame->input_low_stride << 16 | frame->input_low_stride);
	}
	if (scale) {
		u32 hcoef = histb_vpss_mv310_hcoef_offset(iw, frame->width);
		u32 vcoef = histb_vpss_mv310_vcoef_offset(ih, frame->height);
		u32 ccoef = histb_vpss_mv310_vcoef_offset(iw, frame->width);

		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, BIT(3) | BIT(17));
		histb_vpss_node_write(vpss, 0x688, (ih - 1) << 16 | (iw - 1));
		histb_vpss_node_write(vpss, 0x18,
			(frame->height - 1) << 16 | (frame->width - 1));
		histb_vpss_node_write(vpss, 0x3c,
			lower_32_bits(vpss->node_dma + 0x2000));
		histb_vpss_node_write(vpss, 0x1c,
			lower_32_bits(vpss->zme_coef_dma + hcoef));
		histb_vpss_node_write(vpss, 0x20,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x24,
			lower_32_bits(vpss->zme_coef_dma + ccoef));
		histb_vpss_node_write(vpss, 0x28,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x2000, BIT(31) | BIT(30) |
			BIT(26) | BIT(25) | div_u64((u64)iw << 20, frame->width));
		histb_vpss_node_write(vpss, 0x200c, BIT(31) | BIT(30) |
			BIT(24) | BIT(23) | BIT(21));
		histb_vpss_node_write(vpss, 0x2010,
			div_u64((u64)ih << 12, frame->height));
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, out);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y, lower_32_bits(output));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output + stride * frame->height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE, stride << 16 | stride);
}

bool histb_vpss_mv310_plane_valid(const struct histb_vpss_frame *frame,
				       u32 offset, u32 stride, u32 rows)
{
	u64 end = (u64)offset + (u64)stride * rows;

	return !(offset & 15) && end <= frame->input_size;
}

static void histb_vpss_mv310_unpack_nv12(struct histb_vpss *vpss,
				       const struct histb_vpss_frame *frame,
				       u32 packed_stride)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 plane, row, x;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *s = src + src_base + row * packed_stride;
			u8 *d = dst + dst_base + row * frame->output_stride;

			for (x = 0; x < frame->width; x += 4, s += 5, d += 4) {
				d[0] = (s[0] >> 2) | (s[1] << 6);
				d[1] = (s[1] >> 4) | (s[2] << 4);
				d[2] = (s[2] >> 6) | (s[3] << 2);
				d[3] = s[4];
			}
		}
	}
}

static int histb_vpss_mv310_detile(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame)
{
	struct histb_vpss_frame packed_frame;
	const struct histb_vpss_frame *hwframe = frame;
	dma_addr_t output;
	unsigned long timeout;
	u32 iw, ih, rows, crows, stride, min_stride;
	size_t required_output_size;
	bool tile, direct, downconvert;
	int ret;

	if (!frame || !frame->width || !frame->height || !frame->input_size)
		return -EINVAL;
	if (frame->input_layout != HISTB_VPSS_INPUT_MV310_TILE &&
	    frame->input_layout != HISTB_VPSS_INPUT_MV310_LINEAR)
		return -EINVAL;
	if (frame->input_packed_yuv || frame->output_packed_yuv ||
	    frame->output_packed_ten_bit ||
	    frame->output_nv21)
		return -EOPNOTSUPP;
	tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	downconvert = !tile && frame->input_ten_bit && !frame->output_ten_bit;
	iw = frame->input_width ?: frame->width;
	ih = frame->input_height ?: frame->height;
	if (iw < 32 || ih < 16 || iw > 4096 || ih > 2304 ||
	    frame->width < 32 || frame->height < 8 ||
	    frame->width > 4096 || frame->height > 2304 ||
	    (iw | frame->width) & 3 || (ih | frame->height) & 1 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > 256 ||
	    iw >= frame->width * 16 || ih >= frame->height * 16)
		return -EINVAL;
	if ((frame->output_ten_bit && !frame->input_ten_bit) ||
	    ((frame->output_ten_bit || downconvert) &&
	     (iw != frame->width || ih != frame->height)))
		return -EOPNOTSUPP;
	/* Four-pixel operation requires four-line-aligned geometry. */
	if ((iw > 1920 || frame->output_ten_bit || downconvert) &&
	    ((ih | frame->height) & 3))
		return -EINVAL;
	min_stride = !tile && frame->input_ten_bit ? iw * 5 / 4 : iw;
	if (frame->input_stride < min_stride || frame->input_stride > U16_MAX ||
	    frame->input_c_stride < min_stride || frame->input_c_stride > U16_MAX ||
	    (frame->input_stride | frame->input_c_stride) & 15 ||
	    (tile && ((frame->input_stride & 63) || frame->input_height_align < 16)))
		return -EINVAL;
	rows = ALIGN(ih, frame->input_height_align);
	crows = rows / 2;
	if (!histb_vpss_dma_valid(vpss, frame->input_dma, frame->input_size) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_y_offset,
					frame->input_stride, rows) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_c_offset,
					frame->input_c_stride, crows))
		return -ERANGE;
	if (tile && frame->input_ten_bit && frame->output_ten_bit &&
	    (frame->input_low_stride < DIV_ROUND_UP(iw, 4) ||
	     frame->input_low_stride > U16_MAX || frame->input_low_stride & 15 ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_y_offset,
					 frame->input_low_stride, rows) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_c_offset,
					 frame->input_low_stride, crows)))
		return -EINVAL;
	if (frame->output_stride > U16_MAX ||
	    frame->output_stride < frame->width * (frame->output_ten_bit ? 2 : 1))
		return -EINVAL;
	ret = histb_vpss_output_size(frame, &required_output_size);
	if (ret)
		return ret;
	if (frame->output_size < required_output_size)
		return -EINVAL;
	direct = !frame->output_ten_bit && !downconvert && frame->output_dma;
	if (!direct && !frame->output_cpu)
		return -EINVAL;
	if (direct && ((frame->output_stride & 63) || frame->output_stride > U16_MAX ||
	    !histb_vpss_dma_valid(vpss, frame->output_dma,
				  required_output_size)))
		return -EINVAL;
	/* Packed linear 10-bit has no separate high-eight-bit plane to select.
	 * Keep the documented native 10->10 hardware route and truncate only
	 * after CF/OUT have produced a linear surface; never CPU-detile it.
	 */
	if (downconvert) {
		packed_frame = *frame;
		packed_frame.output_ten_bit = true;
		hwframe = &packed_frame;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct) {
		output = frame->output_dma;
		stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, hwframe);
		if (ret)
			goto unlock;
		output = vpss->staging_dma;
		stride = histb_vpss_output_stride(hwframe);
	}
	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unlock;
	histb_vpss_mv310_build_node(vpss, hwframe, output, stride);
	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	if (!direct)
		dma_sync_single_for_device(vpss->dev, output, vpss->staging_size,
					   DMA_FROM_DEVICE);
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		vpss->irq_state & MV310_VPSS_INT_ERROR ? -EIO : 0;
	if (ret) {
		/* Reset quiesces DMA before returning ownership to the decoder. */
		histb_vpss_reset(vpss);
	} else if (!direct) {
		dma_sync_single_for_cpu(vpss->dev, output, vpss->staging_size,
					DMA_FROM_DEVICE);
		/* Only linear packing changes here; detiling is done by CF. */
		if (downconvert)
			histb_vpss_mv310_unpack_nv12(vpss, frame, stride);
		else if (frame->output_ten_bit)
			histb_vpss_unpack_p010(vpss, frame);
		else
			histb_vpss_copy_nv12(vpss, frame);
	}
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

int histb_vpss_mv310_dei(struct histb_vpss *vpss,
				const struct histb_vpss_dei_frame *frame,
				dma_addr_t output_dma,
				struct histb_vpss_dei_st *st,
				bool check_continuity)
{
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 frame_height = frame->height * 2;
	u32 field_stride = stride * 2;
	u32 chroma_off = stride * frame_height;
	u32 st_w, st_h, st_stride, st_slot;
	u32 read_slot, write_slot;
	u32 ctrl, cf_ctrl, cf_rmode;
	dma_addr_t nxt2_base;
	unsigned long timeout;
	unsigned int i;
	int ret;

	if (frame->ten_bit)
		return -EOPNOTSUPP;
	if (frame->width < 128 || frame->width > HISTB_VPSS_DEI_MAX_WIDTH ||
	    (frame->width & 1) ||
	    frame->height < 32 || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    (frame->height & 1))
		return -EINVAL;
	if ((stride & 15) || stride < frame->width || field_stride > U16_MAX)
		return -EINVAL;
	if ((output_stride & 15) || output_stride < frame->width ||
	    output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, frame->ref_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->cur_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt1_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt2_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, output_dma,
				  (size_t)output_stride * frame_height * 3 / 2))
		return -ERANGE;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unlock;
	ret = histb_vpss_prepare_dei_st(vpss, st, frame->width, frame->height,
					frame->ref_dma, frame->cur_dma,
					frame->ref_dma == frame->nxt1_dma ||
					frame->ref_dma == frame->cur_dma,
					check_continuity);
	if (ret < 0)
		goto put;

	st_w = (frame->width + 2) / 4;
	st_h = frame->height;
	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * st_h;
	read_slot = (st->seq + HISTB_VPSS_DEI_ST_SLOTS - 2) %
		    HISTB_VPSS_DEI_ST_SLOTS;
	write_slot = st->seq % HISTB_VPSS_DEI_ST_SLOTS;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
		histb_vpss_node_write(vpss, histb_vpss_mv310_dei_pq[i].reg,
				      histb_vpss_mv310_dei_pq[i].val);
	/* 4-field MA-DEI (ma_only=1, die_l_mode=1, die_c_mode=1). */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE,
			      0x05004000u | BIT(21));

	/* VPSS_CTRL: vhd0_en | dei_en | bfield_first (0=TFF, 1=BFF). */
	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN;
	if (!frame->top_field_first)
		ctrl |= BIT(29);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
			      lower_32_bits(vpss->stt_dma));

	/* CF = NX2 (same field parity as cur); cf_lm_rmode = 2(TOP)/3(BOTTOM). */
	nxt2_base = frame->nxt2_dma - (frame->bottom_field ? stride : 0);
	cf_rmode = frame->bottom_field ? 3U : 2U;
	cf_ctrl = BIT(31) | BIT(28) | BIT(27) | BIT(26) | (cf_rmode << 23);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y, lower_32_bits(nxt2_base));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(nxt2_base + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      stride << 16 | stride);

	/* P1 = NX1, P2 = CUR, P3 = REF (woven field stride = 2 * stride). */
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_Y,
			      lower_32_bits(frame->nxt1_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_C,
			      lower_32_bits(frame->nxt1_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y,
			      lower_32_bits(frame->cur_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C,
			      lower_32_bits(frame->cur_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_Y,
			      lower_32_bits(frame->ref_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_C,
			      lower_32_bits(frame->ref_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_STRIDE,
			      field_stride << 16 | field_stride);

	/* Motion-history ST read (ppre) and write (cur). */
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_ADDR,
			      lower_32_bits(st->dma + read_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_STRIDE, st_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_ADDR,
			      lower_32_bits(st->dma + write_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_STRIDE, st_stride);
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));

	/* OUT0: full progressive NV12 frame. */
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output_dma +
					    output_stride * frame_height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      output_stride << 16 | output_stride);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		(vpss->irq_state & MV310_VPSS_INT_ERROR) ? -EIO : 0;
	if (ret)
		histb_vpss_reset(vpss);
	else
		st->seq++;

put:
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

bool histb_vpss_cv200_uhd_input(u32 width, u32 height)
{
	return width == HISTB_VPSS_CV200_UHD_WIDTH &&
	       height == HISTB_VPSS_CV200_UHD_HEIGHT;
}

void histb_vpss_build_node(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame,
				  dma_addr_t output_dma, u32 output_stride,
				  bool tnr, const struct histb_vpss_transform *transform)
{
	/*
	 * This is the CV200 BSP's single-node UHD path in Linux form.  The
	 * vendor selects VPSS_HAL_NODE_UHD for any source wider than 1920 and
	 * then programs the ordinary port ZME in that same node.  FOUR_PIX,
	 * tile input, the low-bit plane and output dither are therefore one
	 * operation for 4K Main10 -> 1080p NV12; there is no second "UHD"
	 * scaler to submit here.
	 *
	 * Do not set DCMP for every UHD frame.  The BSP only enables it for
	 * NV12/NV21 compressed-tile surfaces and supplies the corresponding
	 * header addresses/stride.  VDEC currently exports an uncompressed
	 * tile surface, so leaving nxt2_dcmp_en clear is required.
	 */
	u32 input_width = frame->input_width ?: frame->width;
	u32 input_height = frame->input_height ?: frame->height;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	bool in_420 = fmt_in == HISTB_VPSS_SP420;
	bool out_420 = fmt_out == HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	u32 scale_width = crop ? crop->width : input_width;
	u32 scale_height = crop ? crop->height : input_height;
	bool resize = scale_width != frame->width || scale_height != frame->height;
	bool scale = crop || resize || in_420 != out_420;
	u32 aligned_height = ALIGN(input_height, frame->input_height_align);
	u32 input_chroma = fmt_in > HISTB_VPSS_SP422 ? 0 :
			   frame->input_stride * aligned_height;
	bool linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR ||
		      frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = scale ? HISTB_VPSS_CTRL3_ZME_EN : 0;
	u32 ctrl2 = fmt_in << 16 | fmt_out << 12;
	u32 output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;

	if (linear) {
		/*
		 * Linear NEXT2 frame node and port configuration: nonsecure,
		 * native frame mode, with no crop or letterbox for full frames.
		 * Invert UV only when input and output chroma order differ.
		 */
		ctrl |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* SetUHDNode uses FOUR_PIX for linear NEXT2 too. */
		if (histb_vpss_cv200_uhd_input(input_width, input_height))
			ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (crop)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		/* The packed readers normalize all three layouts to Cr,Cb. */
		if ((frame->input_nv21 || fmt_in > HISTB_VPSS_SP422) != frame->output_nv21)
			output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;
		else
			output_ctrl = 0;
	} else {
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (scale)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN |
				 HISTB_VPSS_CTRL3_VHD0_LBA_EN;
	}

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (tnr)
		histb_vpss_load_pq(vpss, input_width);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	if (frame->input_ten_bit)
		ctrl2 |= HISTB_VPSS_CTRL2_IN_PIX_BITW;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2, ctrl2);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (input_height - 1) << 16 | (input_width - 1));
	if (scale || linear) {
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS,
				      crop ? (u32)crop->top << 16 | crop->left : 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
				      (scale_height - 1) << 16 | (scale_width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	}
	if (scale) {
		u32 hratio = div_u64((u64)scale_width *
				     HISTB_VPSS_ZME_H_RATIO_PRECISION,
				     frame->width);
		u32 vratio = div_u64((u64)scale_height *
				     HISTB_VPSS_ZME_V_RATIO_PRECISION,
				     frame->height);
		u32 hl_offset = histb_vpss_zme_hl8_offset(scale_width,
							     frame->width);
		u32 hc_offset = histb_vpss_zme_4t_offset(scale_width,
							    frame->width);
		u32 v_offset = histb_vpss_zme_4t_offset(scale_height,
							   frame->height);

		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_ZME_HSP));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hl_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hc_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
				      HISTB_VPSS_ZME_H_LUMA_EN |
				      HISTB_VPSS_ZME_H_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_H_LUMA_FIR_EN |
						HISTB_VPSS_ZME_H_CHROMA_FIR_EN : 0) |
				      hratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
				      HISTB_VPSS_ZME_V_LUMA_EN |
				      HISTB_VPSS_ZME_V_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_V_LUMA_FIR_EN : 0) |
				      (resize || in_420 != out_420 ? HISTB_VPSS_ZME_V_CHROMA_FIR_EN : 0) |
				      (in_420 ? HISTB_VPSS_ZME_FMT_420_IN : 0) |
				      (out_420 ? HISTB_VPSS_ZME_FMT_420_OUT : 0));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
	}
	if (frame->input_ten_bit) {
		u32 input_low_y = input_chroma * 3 / 2;
		u32 input_low_c = input_low_y + frame->input_stride / 4 * aligned_height;

		histb_vpss_node_write(vpss, HISTB_VPSS_LB_Y_ADDR,
				      lower_32_bits(frame->input_dma + input_low_y));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_C_ADDR,
				      lower_32_bits(frame->input_dma + input_low_c));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_STRIDE,
				      frame->input_stride / 4);
	}
	if (frame->output_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_10BIT;
	else if (scale || frame->input_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER |
			       HISTB_VPSS_OUTPUT_DITHER_ROUND;
	else if (!linear)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER;
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL,
			      linear ? 0 : HISTB_VPSS_INPUT_TILE);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + input_chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE,
			      frame->input_stride << 16 | frame->input_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_CTRL,
			      output_ctrl | (transform ? transform->flips : 0));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 |
				(ALIGN(frame->width, 4) - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(output_dma + output_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE,
			      output_stride << 16 | output_stride);
	histb_vpss_program_node_smmu(vpss);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC,
			      HISTB_VPSS_MISC_DEFAULT);
}

/*
 * Standalone GK6323V100C progressive linear node builder.
 *
 * Uses the GK6323-specific VPSS register layout kept separate from CV200/MV310.
 */
static void histb_vpss_build_rotation(struct histb_vpss *vpss,
				      const struct histb_vpss_frame *frame,
				      u32 rotate, bool chroma)
{
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_PROT_NONSECURE |
		   HISTB_VPSS_CTRL_ROTATE_EN |
		   (chroma ? HISTB_VPSS_CTRL_ROTATE_C : HISTB_VPSS_CTRL_ROTATE_Y);
	u32 in_stride = frame->input_stride, out_stride = frame->output_stride;

	/* BSP SetRotateNode uses the same full-frame layout for both passes. */
	if (rotate == 270)
		ctrl |= HISTB_VPSS_CTRL_ROTATE_270;
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (frame->input_height - 1) << 16 | (frame->input_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + in_stride * frame->input_height));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE, in_stride << 16 | in_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(frame->output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(frame->output_dma + out_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE, out_stride << 16 | out_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_program_node_smmu(vpss);
}

/*
 * One field of the de-interlacer's four-deep history.
 *
 * A field lives inside a frame-sized surface.  VPSS_IMG_CopyAddr() advances
 * the bottom field's luma and chroma addresses by one pitch; the caller has
 * already applied that offset to @dma.  CTRL.bfield_mode still identifies the
 * parity of the field being processed.  The chroma plane sits a whole woven
 * frame height away from the luma address of the same parity.
 */
void histb_vpss_dei_field(struct histb_vpss *vpss, u32 ctrl_off,
				 u32 y_off, u32 c_off, u32 stride_off,
				 dma_addr_t dma, u32 field_stride,
				 u32 chroma_off)
{
	histb_vpss_node_write(vpss, ctrl_off, 0 /* linear, not tiled */);
	histb_vpss_node_write(vpss, y_off, lower_32_bits(dma));
	histb_vpss_node_write(vpss, c_off, lower_32_bits(dma + chroma_off));
	histb_vpss_node_write(vpss, stride_off,
			      field_stride | field_stride << 16);
}


static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_defaults); i++)
		histb_vpss_node_write(vpss, histb_vpss_pq_defaults[i].reg,
				      histb_vpss_pq_defaults[i].value);
	if (width > 720)
		for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_hd); i++)
			histb_vpss_node_write(vpss, histb_vpss_pq_hd[i].reg,
					      histb_vpss_pq_hd[i].value);
}

static void histb_vpss_cv200_init(struct histb_vpss *vpss)
{
	histb_vpss_program_smmu(vpss, true);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + HISTB_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}

const struct histb_vpss_backend histb_vpss_cv200_backend = {
	.int_mask_reg = HISTB_VPSS_INT_MASK,
	.int_all = HISTB_VPSS_INT_ALL,
	.int_done = HISTB_VPSS_INT_DONE,
	.int_error = HISTB_VPSS_INT_ERROR,
	.irq_enable = 0xfe,
	.dma_bits = 30,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_cv200_init,
	.load_coefficients = histb_vpss_load_zme_coefficients,
};

const struct histb_vpss_backend histb_vpss_mv310_backend = {
	.mv310 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_mv310_dma_valid,
	.init = histb_vpss_mv310_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
	.detile = histb_vpss_mv310_detile,
};


int histb_vpss_cv200_dei_owned(struct histb_vpss *vpss,
			       const struct histb_vpss_dei_frame *frame,
			       dma_addr_t output_dma,
			       struct histb_vpss_dei_st *st,
			       bool check_continuity)
{
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 field_stride;
	u32 chroma_off;
	u32 st_stride;
	u32 st_slot;
	u32 ctrl;
	u32 pnext_ack;
	unsigned long timeout;
	int ret;

	if (frame->width > HISTB_VPSS_DEI_MAX_WIDTH || frame->width & 1 ||
	    frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2)
		return -EINVAL;
	if (stride & 15 || stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (output_stride & 15 ||
	    output_stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (stride > U16_MAX || output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (upper_32_bits(frame->ref_dma) || upper_32_bits(frame->cur_dma) ||
	    upper_32_bits(frame->nxt1_dma) || upper_32_bits(frame->nxt2_dma) ||
	    upper_32_bits(output_dma))
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->ref_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->cur_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt1_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt2_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(output_dma,
					      (size_t)output_stride * frame->height * 3))
		return -ERANGE;

	/*
	 * frame->height is the height of one field; the block reads a field out
	 * of the woven frame that holds it, so the image it is given is the
	 * whole frame.  VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace
	 * configuration - halves this on the way in:
	 *
	 *   SetImgSize(width, stInInfo.u32Height * 2, ...)
	 *   SetImgStride(LAST/CUR/NEXT1/NEXT2, u32Stride_Y, ...)
	 *
	 * i.e. the image size counts the woven frame's lines and the line step
	 * is the frame pitch, with bfield/bfield_first/bfield_mode telling the
	 * block which of the two fields to take from it.  Passing the field
	 * height instead makes the block treat half a field as its input.
	 */
	field_stride = stride;
	chroma_off = stride * frame->height * 2;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unlock;

	ret = histb_vpss_prepare_dei_st(vpss, st, frame->width, frame->height,
					frame->ref_dma, frame->cur_dma,
					frame->ref_dma == frame->nxt1_dma ||
					frame->ref_dma == frame->cur_dma,
					check_continuity);
	if (ret < 0)
		goto put;

	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * frame->height;

	/* VPSS_NEXT points to the complete register image in DMA memory. */
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/*
	 * VPSS_REG_ResetAppReg(): the BSP starts every node as a copy of the
	 * whole PQ register image, so the de-interlacer is handed a node whose
	 * DB, SNR and TNR parameter regions are filled in as well.  Those
	 * regions are what the blocks' own state machines read, and leaving
	 * them at zero is the one thing that still differed from the BSP with
	 * the whole DEI block byte for byte correct: the engine loaded the
	 * node, the DEI words appeared in the register file, and the block
	 * stayed idle - diesta (0x1028) = 0, rawint = 0, eof count = 0.
	 *
	 * Everything written after this point is one of the HAL's SetXXX()
	 * calls, which VPSS_HAL_SetNode_H265_Step2_Dei() issues *after*
	 * VPSS_REG_ResetAppReg(), so they override individual fields of this
	 * image and never the other way round.
	 */
	histb_vpss_load_pq(vpss, frame->width);

	if (frame->pq.sharpness && frame->pq.sharpness != 50) {
		u32 boost = (frame->pq.sharpness > 50) ? (frame->pq.sharpness - 50) : 0;

		histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE + 0x08,
				      0xfec00200u + (boost << 8));
	}
	if (frame->pq.brightness && frame->pq.brightness != 50) {
		s32 b_offset = ((s32)frame->pq.brightness - 50) * 4;
		u32 bk = 0x02080200;

		if (b_offset > 0)
			bk += (u32)b_offset;
		else
			bk -= (u32)(-b_offset);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, bk);
	}

	/*
	 * VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace configuration
	 * for this block - is what the control word below reproduces:
	 *
	 *   SetImgReadMod(TRUE)   CTRL.bfield[31]
	 *   EnDei(TRUE)           CTRL.dei_en[7]
	 *   SetDeiTopFirst()      CTRL.bfield_first[29]
	 *   SetDeiFieldMode()     CTRL.bfield_mode[30]
	 *   SetMode(4-field)      DIECTRL.die_l_mode/die_c_mode = 1
	 *   SetDeiParaAddr()      VPSS_DEI_ADDR = node + 0x1000
	 *   SetIglbEn(TRUE)       CTRL.igbm_en[26]
	 *   SetIfmdEn(TRUE)       CTRL.ifmd_en[25]
	 *
	 * and the port, dbm and four_pix bits come from the same node's
	 * SetPortCfg()/SetDbmEn()/ResetAppReg().
	 */
	ctrl = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);
	ctrl |= HISTB_VPSS_CTRL_DEI_EN | HISTB_VPSS_CTRL_OUTPUT_EN;
	/* The BSP's linear four-field node leaves four_pix_en clear. */
	ctrl &= ~(u32)HISTB_VPSS_CTRL_FOUR_PIX;
	/* The ordinary four-field mode has no motion-compensation feedback. */
	ctrl &= ~(u32)(HISTB_VPSS_CTRL_MCDI_EN | HISTB_VPSS_CTRL_MEDS_EN);
	ctrl |= HISTB_VPSS_CTRL_BFIELD;		/* SetImgReadMod(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IGBM_EN;	/* SetIglbEn(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IFMD_EN;	/* SetIfmdEn(HI_TRUE) */
	if (!frame->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (frame->bottom_field)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;	/* SetDeiFieldMode */
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_MODE;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	/* VPSS_REG_SetStRdAddr/SetStWrAddr/SetStStride - motion statistics. */
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_RD_ADDR,
			      lower_32_bits(st->dma + (st->seq % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_WR_ADDR,
			      lower_32_bits(st->dma + ((st->seq + 1) % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, st_stride);
	st->seq++;
	/*
	 * The de-interlaced frame leaves through the port - VHD0YADDR/CADDR/
	 * STRIDE/SIZE and CTRL.vhd0_en below - which is what both of the BSP's
	 * de-interlace nodes do.  VPSS_NX2Y_LB_ADDR/NX2C_LB_ADDR/NX2_LB_STRIDE
	 * are the luma/chroma low-bit planes of a 10-bit input and remain clear
	 * for an 8-bit input.
	 */
	/*
	 * SetImgSize() of the de-interlace node: the image is the woven frame
	 * the four fields live in, not one field of it.  With bfield set, the
	 * block takes the field it wants out of that frame; giving it the field
	 * height instead makes it process half a field's worth of lines.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      ((frame->height * 2) - 1) << 16 |
			      (frame->width - 1));

	/* The four fields, in the same group-of-four layout as the registers. */
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_REF_CTRL,
			     HISTB_VPSS_DEI_REFYADDR, HISTB_VPSS_DEI_REFCADDR,
			     HISTB_VPSS_DEI_REFSTRIDE, frame->ref_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, frame->cur_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT1_CTRL,
			     HISTB_VPSS_DEI_NXT1YADDR, HISTB_VPSS_DEI_NXT1CADDR,
			     HISTB_VPSS_DEI_NXT1STRIDE, frame->nxt1_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT2_CTRL,
			     HISTB_VPSS_DEI_NXT2YADDR, HISTB_VPSS_DEI_NXT2CADDR,
			     HISTB_VPSS_DEI_NXT2STRIDE, frame->nxt2_dma,
			     field_stride, chroma_off);

	/* Follow VPSS_HAL_SetFieldNode() for field-node pipeline state. */
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	/*
	 * H.265 Step2 programs NEXT2_FIELD here.  The register helper maps
	 * that channel to ref_nxt_pix_bitw (bit 22), not in_pix_bitw (bit 21).
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
			      frame->ten_bit ? HISTB_VPSS_CTRL2_REF_NXT_BITW : 0);
	/* CTRL3: no input crop. */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, 0);

	/* The block reads its own tuning block from inside the register map. */
	/*
	 * VPSS_REG_SetDeiParaAddr(): the address the block fetches its tuning
	 * block from.  The BSP computes it as
	 *
	 *   u32AppPhy + VPSS_REG_SIZE_CALC(VPSS_CTRL, VPSS_DIECTRL)
	 *             - sizeof(HI_U32)
	 *
	 * and VPSS_REG_SIZE_CALC() adds sizeof(HI_U32) back, so the value is
	 * the plain offset of VPSS_DIECTRL inside the node: 0x1000.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));

	/* Configure the remaining field-node pipeline stages. */
	{
		u32 c = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);

		/* SetProtEn(FALSE) selects prot=2; zero is the secure encoding. */
		c &= ~(u32)(HISTB_VPSS_CTRL_PROT | HISTB_VPSS_CTRL_RFR_EN |
			    HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_SNR_EN);
		c |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* Match the four-field HAL's DBM size gate. */
		c &= ~(u32)HISTB_VPSS_CTRL_DBM_EN;
		if (frame->width > 128 && frame->height > 64)
			c |= HISTB_VPSS_CTRL_DBM_EN;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, c);

		/* SetDcmpEn(FALSE) - no compressed frame store. */
		histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL, 0);

		/*
		 * VPSS_REG_SetAlgParaAddr(): every BSP node builder calls it,
		 * and it is what gives the DBM and SNR blocks a parameter
		 * block to fetch.  The value is the plain offset of the
		 * block's first register inside the node - VPSS_DB_CTRL at
		 * 0x2500 and VPSS_SNR_ENABLE at 0x3000 (VPSS_REG_SIZE_CALC()
		 * adds back the word it subtracts).
		 */
		histb_vpss_node_write(vpss, HISTB_VPSS_DBM_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_DB_PARA));
		histb_vpss_node_write(vpss, HISTB_VPSS_SNR_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_SNR_PARA));
	}

	/* SetRefWidth / SetRefHight encode both dimensions as value minus one. */
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
				      ((((frame->height * 2) - 1) & 0x1fff) << 16) |
				      ((frame->width - 1) & 0x1fff));

	/* IGBM/IFMD write statistics to the region after the motion ring. */
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(st->dma + st->size -
					    HISTB_VPSS_STT_W_SIZE));
	u32 out_w = frame->target_width ? frame->target_width : frame->width;
	u32 out_h = frame->target_height ? frame->target_height : (frame->height * 2);

	histb_vpss_config_dei_port(vpss, frame->width, frame->height * 2,
				   out_w, out_h);
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3800));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3b00));
	/* Match the HAL's interrupt setup: EOF_END/IP_USED finish the job. */
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xfe);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(HISTB_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	/* VPSS_HAL_SetClockEn() writes the same mask to the live window. */
	writel(0xfe, vpss->regs + HISTB_VPSS_INT_MASK);
	/* The BSP submits the chain through live PNEXT and START registers. */
	/* Bypass only when no identity SMMU page tables are available. */
	histb_vpss_program_node_smmu(vpss);

	/*
	 * Port/VHD0 output: the de-interlaced frame is one progressive frame of
	 * twice the field height, written to the caller's surface at the
	 * caller's pitch.  VPSS_HAL_SetPortCfg() is the vendor's version -
	 * SetFrmSize(h, w), SetFrmAddr(Y, C), SetFrmStride(outYStride, ...),
	 * SetFrmFormat(format), EnPort(TRUE) - and it uses the *destination*
	 * stride, not the input's.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_SIZE,
			      ((out_h - 1) << 16) | (out_w - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_Y_ADDR, lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_C_ADDR,
			      lower_32_bits(output_dma + output_stride * out_h));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_STRIDE,
			      output_stride << 16 | output_stride);
	{
		u32 c2 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL2) &
			 ~(u32)HISTB_VPSS_CTRL2_VHD0_FORMAT;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
				      c2 | (HISTB_VPSS_FMT_420 << 12));
	}
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_CTRL,
			      HISTB_VPSS_OUTPUT_DITHER |
			      HISTB_VPSS_OUTPUT_DITHER_ROUND);

	/*
	 * With MCDI off the block never touches the block-motion, region-motion
	 * or projection buffers, so they stay clear: VPSS_HAL_SetNode_H265_
	 * Step2_Dei() leaves them at zero too, and only VPSS_HAL_SetMcDeiCfg()
	 * fills them in, from buffers sized by the MCDI allocator.
	 */

	/* This job has one node, at index zero, and no following node. */
	histb_vpss_node_write(vpss, HISTB_VPSS_NODE_ID, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_START, 1);
	/* Keep the live window's port copy consistent as the BSP does. */
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3),
	       vpss->regs + HISTB_VPSS_CTRL3);
	writel(0, vpss->regs + HISTB_VPSS_VHD0CROP_POS);
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_SIZE),
	       vpss->regs + HISTB_VPSS_VHD0CROP_SIZE);
	/* Publish the complete node before starting the engine. */
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* Order PNEXT write before starting the engine. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	/* Match VPSS_DRV_Set_VPSS_PNEXT()'s posted-write readback. */
	pnext_ack = readl(vpss->regs + HISTB_VPSS_NEXT);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		{
			unsigned int q;

			dev_err(vpss->dev,
				"dei timed out: intstate=%#x intmask=%#x pnext=%#x ack=%#x start=%#x ctrl=%#x\n",
				readl(vpss->regs + HISTB_VPSS_INT_STATE),
				readl(vpss->regs + HISTB_VPSS_INT_MASK),
				readl(vpss->regs + HISTB_VPSS_NEXT),
				pnext_ack,
				readl(vpss->regs + HISTB_VPSS_START),
				readl(vpss->regs + HISTB_VPSS_CTRL));
			/* Record raw status and the field slots latched from the node. */
			dev_err(vpss->dev,
				"dei raw=%#x eofcnt=%#x ctrl2=%#x ctrl3=%#x imgsize=%#x refsize=%#x nodeid=%#x\n",
				readl(vpss->regs + HISTB_VPSS_RAW_INT),
				readl(vpss->regs + HISTB_VPSS_EOF_CNT),
				readl(vpss->regs + HISTB_VPSS_CTRL2),
				readl(vpss->regs + HISTB_VPSS_CTRL3),
				readl(vpss->regs + HISTB_VPSS_IMG_SIZE),
				readl(vpss->regs + HISTB_VPSS_REFSIZE),
				readl(vpss->regs + HISTB_VPSS_NODE_ID));
			dev_err(vpss->dev,
				"dei stra=%#x stwa=%#x stst=%#x stt=%#x dbm=%#x snr=%#x tnr=%#x dei=%#x zme=%#x misc=%#x to=%#x\n",
				readl(vpss->regs + HISTB_VPSS_ST_RD_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_WR_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_STRIDE),
				readl(vpss->regs + HISTB_VPSS_STT_W_ADDR),
				readl(vpss->regs + HISTB_VPSS_DBM_ADDR),
				readl(vpss->regs + HISTB_VPSS_SNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_TNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_DEI_ADDR),
				readl(vpss->regs + HISTB_VPSS_ZME_ADDR),
				readl(vpss->regs + HISTB_VPSS_MISC),
				readl(vpss->regs + HISTB_VPSS_TIMEOUT));
			for (q = 0x100; q < 0x140; q += 16)
				dev_err(vpss->dev,
					"fld[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1000; q < 0x10d0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1100; q < 0x11a0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			/* diesta: the de-interlacer's own state machine. */
			dev_err(vpss->dev, "dei diesta=%#x\n",
				readl(vpss->regs + HISTB_VPSS_DIESTA));
			histb_vpss_dump_state(vpss, "dei");
			/* Dump the PQ parameter regions at their node offsets. */
			{
				static const u32 pq_dump[] = {
					0x2000, 0x2500, 0x2600, 0x2700,
					0x2800, 0x3000, 0x3800, 0x3b00
				};
				unsigned int d;

				for (d = 0; d < ARRAY_SIZE(pq_dump); d++)
					for (q = pq_dump[d]; q < pq_dump[d] + 0x20;
					     q += 16)
						dev_err(vpss->dev,
							"pq[%04x]=%08x %08x %08x %08x\n",
							q, readl(vpss->regs + q),
							readl(vpss->regs + q + 4),
							readl(vpss->regs + q + 8),
							readl(vpss->regs + q + 12));
			}
			/*
			 * The vendor dumps VPSS_DEBUG0 when its logic times
			 * out; DEBUG22 carries vpss_zme_done and DEBUG27 the
			 * per-channel command counters, which is where a stuck
			 * DDR access shows up.
			 */
			for (q = 0x4000; q < 0x4070; q += 16)
				dev_err(vpss->dev,
					"dbg[%04x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
		}
		ret = -ETIMEDOUT;
	} else if (vpss->irq_state & HISTB_VPSS_INT_ERROR) {
		dev_err(vpss->dev, "dei failed, state=%#x raw=%#x eofcnt=%#x\n",
			vpss->irq_state,
			readl(vpss->regs + HISTB_VPSS_RAW_INT),
			readl(vpss->regs + HISTB_VPSS_EOF_CNT));
		histb_vpss_dump_state(vpss, "dei-err");
		ret = -EIO;
	} else {
		ret = 0;
	}

	/* A failed field node must stop touching the shared DMA surfaces. */
	if (ret)
		histb_vpss_reset(vpss);
	if (vpss->clock_enabled)
		writel(0, vpss->regs + HISTB_VPSS_CTRL);
put:
	pm_runtime_put(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}


static void histb_vpss_nr_configure(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    struct histb_vpss_nr *nr, u32 width, u32 height)
{
	dma_addr_t mad_base = nr->dma + 2 * nr->frame_size;
	dma_addr_t frame_out = nr->dma + nr->next * nr->frame_size;
	dma_addr_t mad_out = mad_base + nr->next * nr->mad_size;
	dma_addr_t mad_in = mad_base + (nr->next ^ 1) * nr->mad_size;
	dma_addr_t ref = nr->dma + (nr->next ^ 1) * nr->frame_size;
	u32 ref_stride = nr->stride;

	/* The BSP seeds CUR with NEXT2 until a reference has completed. */
	if (!nr->valid) {
		ref = frame->input_dma;
		ref_stride = frame->input_stride;
		memset(nr->cpu + 2 * nr->frame_size, 0, 2 * nr->mad_size);
	}

	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, ref, ref_stride,
			     ref_stride * height);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (height - 1) << 16 | (width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(frame_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR,
			      lower_32_bits(frame_out + nr->stride * height));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, nr->stride << 16 | nr->stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_R_ADDR, lower_32_bits(mad_in));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_W_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_SNR_MAD_R_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, nr->mad_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(mad_base + 2 * nr->mad_size));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_PARAM_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_CLUT_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL,
			      histb_vpss_node_read(vpss, HISTB_VPSS_CTRL) |
			      HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_RFR_EN);
}


static int histb_vpss_rotate(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame, u32 rotate)
{
	int ret;

	/* Both plane nodes report statistics to the same scratch area. */
	if (!vpss->stt_dma) {
		void *cpu = dmam_alloc_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE,
					       &vpss->stt_dma, GFP_KERNEL);

		if (!cpu)
			return -ENOMEM;
		if (!histb_vpss_dma_valid(vpss, vpss->stt_dma, HISTB_VPSS_STT_W_SIZE)) {
			dmam_free_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE, cpu, vpss->stt_dma);
			vpss->stt_dma = 0;
			return -ERANGE;
		}
	}
	/* Do not publish CAPTURE until both the luma and chroma passes retire. */
	histb_vpss_build_rotation(vpss, frame, rotate, false);
	ret = histb_vpss_submit(vpss);
	if (ret)
		return ret;
	histb_vpss_build_rotation(vpss, frame, rotate, true);
	return histb_vpss_submit(vpss);
}


int histb_vpss_cv200_process(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame,
			     struct histb_vpss_nr *nr,
			     const struct histb_vpss_transform *transform)
{
	size_t required_input_size;
	size_t required_output_size;
	u32 input_width;
	u32 input_height;
	u32 rotate = transform ? transform->rotation : 0;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	bool linear;
	bool uhd;
	bool direct_output;
	dma_addr_t output_dma;
	u32 output_stride;
	int ret;

	if (!vpss || !frame || !frame->width || !frame->height ||
	    !frame->input_stride || frame->width & 3 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > U16_MAX ||
	    frame->width > U16_MAX || frame->height > U16_MAX ||
	    frame->input_stride > U16_MAX ||
	    frame->input_stride < (frame->input_width ?: frame->width) ||
	    upper_32_bits(frame->input_dma))
		return -EINVAL;
	input_width = frame->input_width ?: frame->width;
	input_height = frame->input_height ?: frame->height;
	if (!input_width || !input_height || input_width & 3 ||
	    input_width > U16_MAX || input_height > U16_MAX ||
	    input_height & 1 || frame->height & 1 ||
	    (!rotate && !histb_vpss_cv200_scale_valid(crop ? crop->width : input_width,
						      crop ? crop->height : input_height,
						      frame->width, frame->height)))
		return -EINVAL;
	linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR;
	uhd = linear && histb_vpss_cv200_uhd_input(input_width, input_height);
	if (rotate && (!linear || uhd || (rotate != 90 && rotate != 270) ||
		       !histb_vpss_rotation_valid(input_width, input_height,
						 frame->width, frame->height)))
		return -EINVAL;
	if (!linear && (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
			frame->output_nv21))
		return -EINVAL;
	if (linear && (frame->input_ten_bit || frame->output_ten_bit ||
		       frame->output_packed_ten_bit || frame->input_packed_yuv ||
		       frame->output_packed_yuv))
		return -EOPNOTSUPP;
	if ((fmt_in || fmt_out) && (!linear || rotate || uhd || nr))
		return -EINVAL;
	if (linear && (input_width < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width < HISTB_VPSS_CV200_MIN_DIM ||
		       input_height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		       (!uhd && (input_width > HISTB_VPSS_CV200_MAX_WIDTH ||
				 input_height > HISTB_VPSS_CV200_MAX_HEIGHT)) ||
		       (!rotate && frame->height > HISTB_VPSS_CV200_MAX_HEIGHT) ||
		       frame->input_height_align != 1 || !frame->input_size ||
		       !frame->output_dma ||
		       !IS_ALIGNED(frame->input_stride,
				   uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
					 HISTB_VPSS_CV200_IN_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->output_stride,
				   HISTB_VPSS_CV200_OUT_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->input_dma | frame->output_dma,
				   HISTB_VPSS_CV200_DMA_ALIGN)))
		return -EINVAL;
	/* Only the proven native CV200 ten-bit route may expose packed NV15. */
	if (frame->output_packed_ten_bit &&
	    (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
	     !frame->input_ten_bit || !frame->output_ten_bit ||
	     frame->input_packed_yuv || frame->output_packed_yuv ||
	     frame->input_nv21 || !frame->input_size ||
	     input_width != frame->width || input_height != frame->height ||
	     frame->width > 4096 || frame->height > 2304 ||
	     !frame->output_dma || (frame->output_dma & 63) ||
	     frame->output_stride != histb_vpss_output_stride(frame)))
		return -EOPNOTSUPP;
	if (fmt_in != HISTB_VPSS_SP420) {
		bool packed = fmt_in != HISTB_VPSS_SP422;

		if (frame->input_stride < input_width * (packed ? 2 : 1) ||
		    (!packed && input_height & 3))
			return -EINVAL;
		required_input_size = (size_t)frame->input_stride * input_height * (packed ? 1 : 2);
	} else {
		ret = histb_vpss_input_size(frame, &required_input_size);
		if (ret)
			return ret;
	}
	if (frame->input_size && frame->input_size < required_input_size)
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->input_dma,
					      required_input_size))
		return -ERANGE;
	if (fmt_out == HISTB_VPSS_SP422) {
		if (frame->height & 3)
			return -EINVAL;
		required_output_size = (size_t)frame->output_stride * frame->height * 2;
	} else {
		ret = histb_vpss_output_size(frame, &required_output_size);
		if (ret)
			return ret;
	}
	if (frame->output_size < required_output_size)
		return -EINVAL;
	if (frame->output_stride <
	    (frame->output_packed_ten_bit ? histb_vpss_output_stride(frame) :
	     frame->width * (frame->output_ten_bit ? 2 : 1)) ||
	    upper_32_bits(frame->output_dma))
		return -EINVAL;
	direct_output = (!frame->output_ten_bit ||
			 frame->output_packed_ten_bit) && frame->output_dma;
	if ((!direct_output && !frame->output_cpu) ||
	    (direct_output &&
	     frame->output_stride < histb_vpss_output_stride(frame)))
		return -EINVAL;
	if (histb_vpss_output_stride(frame) > U16_MAX ||
	    (direct_output &&
	     (frame->output_stride > U16_MAX ||
	      !histb_media_smmu_dma_range_valid(frame->output_dma,
					       required_output_size))))
		return -ERANGE;
	/* The linear reader and writer cannot safely operate in place. */
	if (linear && frame->input_dma < frame->output_dma + required_output_size &&
	    frame->output_dma < frame->input_dma + required_input_size)
		return -EINVAL;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct_output) {
		output_dma = frame->output_dma;
		output_stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, frame);
		if (ret)
			goto unlock;
		output_dma = vpss->staging_dma;
		output_stride = histb_vpss_output_stride(frame);
	}

	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unlock;

	if (rotate) {
		ret = histb_vpss_rotate(vpss, frame, rotate);
	} else {
		histb_vpss_build_node(vpss, frame, output_dma,
				      output_stride, !!nr, transform);
		if (nr)
			histb_vpss_nr_configure(vpss, frame, nr,
						input_width, input_height);
		if (!direct_output)
			dma_sync_single_for_device(vpss->dev,
						   vpss->staging_dma,
						   vpss->staging_size,
						   DMA_FROM_DEVICE);
		ret = histb_vpss_submit(vpss);
		if (!ret && !direct_output) {
			dma_sync_single_for_cpu(vpss->dev, vpss->staging_dma,
						vpss->staging_size, DMA_FROM_DEVICE);
			if (frame->output_ten_bit)
				histb_vpss_unpack_p010(vpss, frame);
			else
				histb_vpss_copy_nv12(vpss, frame);
		}
	}
	if (ret)
		histb_vpss_reset(vpss);
	pm_runtime_put_autosuspend(vpss->dev);

unlock:
	if (nr) {
		nr->valid = !ret;
		if (!ret)
			nr->next ^= 1;
	}
	mutex_unlock(&vpss->lock);
	return ret;
}

