// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy HiSilicon Hi3798CV200 VEDU H.264 backend and H.264 Annex B
 * SPS/PPS header builders.
 *
 * Isolated from histb-venc-core.c so CV200 register programming and
 * legacy VEDU memory layout remain cleanly decoupled from V500/GK6323.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/gcd.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/sizes.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <uapi/linux/histb-venc.h>

#include "histb-media-smmu.h"
#include "histb-venc-rc.h"
#include "histb-venc-v500-syntax.h"
#include "histb-venc-internal.h"

struct histb_venc_bit_writer {
	u8 *data;
	size_t size;
	size_t bitpos;
	bool overflow;
};

struct histb_venc_reg_bits {
	u32 value;
	u8 count;
};

static const u16 histb_venc_mode_lambda[] = {
	1, 1, 1, 2, 2, 3, 3, 4, 5, 7,
	9, 11, 14, 17, 22, 27, 34, 43, 54, 69,
	86, 109, 137, 173, 218, 274, 345, 435, 548, 691,
	870, 1097, 1382, 1741, 2193, 2763, 3482, 4095, 4095, 4095,
};

static const u8 histb_venc_scaling_list[] = {
	6, 10, 13, 16, 18, 23, 25, 27,
	10, 11, 16, 18, 23, 25, 27, 29,
	13, 16, 18, 23, 25, 27, 29, 31,
	16, 18, 23, 25, 27, 29, 31, 33,
	18, 23, 25, 27, 29, 31, 33, 36,
	23, 25, 27, 29, 31, 33, 36, 38,
	25, 27, 29, 31, 33, 36, 38, 40,
	27, 29, 31, 33, 36, 38, 40, 42,
	9, 13, 15, 17, 19, 21, 22, 24,
	13, 13, 17, 19, 21, 22, 24, 25,
	15, 17, 19, 21, 22, 24, 25, 27,
	17, 19, 21, 22, 24, 25, 27, 28,
	19, 21, 22, 24, 25, 27, 28, 30,
	21, 22, 24, 25, 27, 28, 30, 32,
	22, 24, 25, 27, 28, 30, 32, 33,
	24, 25, 27, 28, 30, 32, 33, 35,
};


static void histb_venc_put_bits(struct histb_venc_bit_writer *writer,
				u32 value, unsigned int count)
{
	int bit;

	if (!count)
		return;

	for (bit = count - 1; bit >= 0; bit--) {
		size_t byte = writer->bitpos / 8;
		unsigned int shift = 7 - writer->bitpos % 8;

		if (byte >= writer->size) {
			writer->overflow = true;
			return;
		}
		writer->data[byte] |= ((value >> bit) & 1) << shift;
		writer->bitpos++;
	}
}

static void histb_venc_put_ue(struct histb_venc_bit_writer *writer, u32 value)
{
	u32 code = value + 1;
	unsigned int bits = fls(code);

	histb_venc_put_bits(writer, 0, bits - 1);
	histb_venc_put_bits(writer, code, bits);
}

static void histb_venc_put_se(struct histb_venc_bit_writer *writer, s32 value)
{
	u32 code = value <= 0 ? -2 * value : 2 * value - 1;

	histb_venc_put_ue(writer, code);
}

static int histb_venc_finish_nal(struct histb_venc_bit_writer *writer)
{
	unsigned long escape[BITS_TO_LONGS(HISTB_VENC_V500_HEVC_PS_MAX_BYTES)] = {};
	size_t length, output, i;
	unsigned int zeros = 0;

	histb_venc_put_bits(writer, 1, 1);
	if (writer->overflow)
		return -ENOSPC;
	histb_venc_put_bits(writer, 0, (8 - writer->bitpos % 8) % 8);
	if (writer->overflow)
		return -ENOSPC;

	length = writer->bitpos / 8;
	if (length > HISTB_VENC_V500_HEVC_PS_MAX_BYTES)
		return -ENOSPC;
	output = length;
	/* Keep the Annex B prefix and NAL header; escape only the RBSP. */
	for (i = 5; i < length; i++) {
		if (zeros == 2 && writer->data[i] <= 3) {
			__set_bit(i, escape);
			output++;
			zeros = 0;
		}
		zeros = writer->data[i] ? 0 : zeros + 1;
	}
	if (output > writer->size)
		return -ENOSPC;
	length = output;
	/* Expand backwards so inserted bytes cannot overwrite unread RBSP. */
	for (i = writer->bitpos / 8; i > 5;) {
		i--;
		writer->data[--output] = writer->data[i];
		if (test_bit(i, escape))
			writer->data[--output] = 3;
	}
	return length;
}

static u8 histb_venc_level_idc(const struct histb_venc_ctx *ctx)
{
	/* H.264 Tables A-1 and A-2, with MaxBR in cpbBrVclFactor units. */
	static const struct {
		u8 idc;
		u16 max_fs;
		u32 max_mbps;
		u32 max_br;
	} levels[] = {
		{ 10,   99,   1485,    64 },
		{ 11,  396,   3000,   192 },
		{ 12,  396,   6000,   384 },
		{ 13,  396,  11880,   768 },
		{ 20,  396,  11880,  2000 },
		{ 21,  792,  19800,  4000 },
		{ 22, 1620,  20250,  4000 },
		{ 30, 1620,  40500, 10000 },
		{ 31, 3600, 108000, 14000 },
		{ 32, 5120, 216000, 20000 },
		{ 40, 8192, 245760, 20000 },
		{ 41, 8192, 245760, 50000 },
		{ 42, 8704, 522240, 50000 },
	};
	u32 br_factor = ctx->profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH ? 1250 : 1000;
	u32 mb_w = DIV_ROUND_UP(ctx->crop.width, 16);
	u32 mb_h = DIV_ROUND_UP(ctx->crop.height, 16);
	u32 longest = max(mb_w, mb_h);
	u32 macroblocks = mb_w * mb_h;
	u64 macroblocks_per_second = DIV_ROUND_UP_ULL((u64)macroblocks *
						     ctx->timeperframe.denominator,
						     ctx->timeperframe.numerator);
	/* H.264 A.3.1 also requires both dimensions squared <= 8 * MaxFS. */
	u32 required_fs = max(macroblocks, DIV_ROUND_UP(longest * longest, 8));
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(levels); i++)
		if (required_fs <= levels[i].max_fs &&
		    macroblocks_per_second <= levels[i].max_mbps &&
		    ctx->bitrate <= levels[i].max_br * br_factor)
			return levels[i].idc;

	/* Baseline and Main can exceed 50 Mbit/s at the driver's 50 Mibit/s limit. */
	return 50;
}

static u8 histb_venc_h264_profile_idc(const struct histb_venc_ctx *ctx)
{
	switch (ctx->profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		return 100;
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
	default:
		return 66;
	}
}

static bool histb_venc_h264_cabac(const struct histb_venc_ctx *ctx)
{
	return ctx->profile != V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE;
}

int histb_venc_build_sps(struct histb_venc_ctx *ctx, u8 *data,
				unsigned int size)
{
	struct histb_venc_bit_writer writer = { .data = data, .size = size };
	unsigned int width_mb = DIV_ROUND_UP(ctx->crop.width, 16);
	unsigned int height_mb = DIV_ROUND_UP(ctx->crop.height, 16);
	unsigned int crop_right = (width_mb * 16 - ctx->crop.width) / 2;
	unsigned int crop_bottom = (height_mb * 16 - ctx->crop.height) / 2;
	u8 profile_idc = histb_venc_h264_profile_idc(ctx);
	u8 level_idc = histb_venc_level_idc(ctx);
	bool cropped = crop_right || crop_bottom;
	bool full_range = ctx->src.pix.quantization == V4L2_QUANTIZATION_FULL_RANGE;

	memset(data, 0, size);
	histb_venc_put_bits(&writer, 1, 32);
	histb_venc_put_bits(&writer, 0x67, 8);
	histb_venc_put_bits(&writer, profile_idc, 8);
	histb_venc_put_bits(&writer, 0, 8);
	histb_venc_put_bits(&writer, level_idc, 8);
	histb_venc_put_ue(&writer, 0);
	if (profile_idc >= 100) {
		/* CV200 uses 4:2:0 8-bit video and no scaling matrix. */
		histb_venc_put_ue(&writer, 1); /* chroma_format_idc */
		histb_venc_put_ue(&writer, 0); /* bit_depth_luma_minus8 */
		histb_venc_put_ue(&writer, 0); /* bit_depth_chroma_minus8 */
		histb_venc_put_bits(&writer, 0, 1); /* qpprime_y_zero_transform_bypass */
		histb_venc_put_bits(&writer, 0, 1); /* seq_scaling_matrix_present */
	}
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_ue(&writer, 2);
	histb_venc_put_ue(&writer, 1);
	histb_venc_put_bits(&writer, 0, 1);
	histb_venc_put_ue(&writer, width_mb - 1);
	histb_venc_put_ue(&writer, height_mb - 1);
	histb_venc_put_bits(&writer, 1, 1);
	/* Annex A requires direct_8x8_inference_flag at Level 3 and above. */
	histb_venc_put_bits(&writer, level_idc >= 30 || width_mb * height_mb >= 1620, 1);
	histb_venc_put_bits(&writer, cropped, 1);
	if (cropped) {
		histb_venc_put_ue(&writer, 0);
		histb_venc_put_ue(&writer, crop_right);
		histb_venc_put_ue(&writer, 0);
		histb_venc_put_ue(&writer, crop_bottom);
	}
	/*
	 * VUI timing is required for raw H.264 consumers to recover the
	 * negotiated frame rate.  H.264 defines frame_rate as time_scale /
	 * (2 * num_units_in_tick) for progressive fixed-rate video.
	 */
	histb_venc_put_bits(&writer, 1, 1); /* vui_parameters_present_flag */
	histb_venc_put_bits(&writer, ctx->sar_enabled, 1);
	if (ctx->sar_enabled) {
		histb_venc_put_bits(&writer,
			ctx->sar_idc == V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED ?
			255 : ctx->sar_idc, 8);
		if (ctx->sar_idc == V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED) {
			histb_venc_put_bits(&writer, ctx->sar_width, 16);
			histb_venc_put_bits(&writer, ctx->sar_height, 16);
		}
	}
	histb_venc_put_bits(&writer, 0, 1); /* overscan_info_present */
	histb_venc_put_bits(&writer, full_range, 1); /* video_signal_type_present */
	if (full_range) {
		histb_venc_put_bits(&writer, 5, 3); /* unspecified video_format */
		histb_venc_put_bits(&writer, 1, 1); /* video_full_range_flag */
		histb_venc_put_bits(&writer, 0, 1); /* colour_description_present */
	}
	histb_venc_put_bits(&writer, 0, 1); /* chroma_loc_info_present */
	histb_venc_put_bits(&writer, 1, 1); /* timing_info_present */
	histb_venc_put_bits(&writer, ctx->timeperframe.numerator, 32);
	histb_venc_put_bits(&writer,
			    2 * ctx->timeperframe.denominator, 32);
	histb_venc_put_bits(&writer, 1, 1); /* fixed_frame_rate_flag */
	histb_venc_put_bits(&writer, 0, 1); /* nal_hrd_parameters_present */
	histb_venc_put_bits(&writer, 0, 1); /* vcl_hrd_parameters_present */
	histb_venc_put_bits(&writer, 0, 1); /* pic_struct_present_flag */
	histb_venc_put_bits(&writer, 0, 1); /* bitstream_restriction_flag */

	return histb_venc_finish_nal(&writer);
}

int histb_venc_build_pps(const struct histb_venc_ctx *ctx, u8 *data,
				unsigned int size)
{
	struct histb_venc_bit_writer writer = { .data = data, .size = size };

	memset(data, 0, size);
	histb_venc_put_bits(&writer, 1, 32);
	histb_venc_put_bits(&writer, 0x68, 8);
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_bits(&writer, histb_venc_h264_cabac(ctx), 1);
	histb_venc_put_bits(&writer, 0, 1);
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_ue(&writer, 0);
	histb_venc_put_bits(&writer, 0, 1);
	histb_venc_put_bits(&writer, 0, 2);
	histb_venc_put_se(&writer, 0);
	histb_venc_put_se(&writer, 0);
	histb_venc_put_se(&writer, 0);
	histb_venc_put_bits(&writer, 1, 1);
	histb_venc_put_bits(&writer, 0, 1);
	histb_venc_put_bits(&writer, 0, 1);
	if (ctx->profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH) {
		/* CV200 uses 4x4 transforms; V500 High enables 8x8 transforms. */
		histb_venc_put_bits(&writer, ctx->venc->backend->v500_layout, 1);
		histb_venc_put_bits(&writer, 0, 1); /* pic_scaling_matrix_present */
		histb_venc_put_se(&writer, 0); /* second_chroma_qp_index_offset */
	}

	return histb_venc_finish_nal(&writer);
}

static void histb_venc_reg_put_bits(struct histb_venc_reg_bits *bits,
				    u32 value, unsigned int count)
{
	if (!count)
		return;

	bits->value = bits->value << count | (value & GENMASK(count - 1, 0));
	bits->count += count;
}

static void histb_venc_reg_put_ue(struct histb_venc_reg_bits *bits, u32 value)
{
	u32 code = value + 1;
	unsigned int count = fls(code);

	histb_venc_reg_put_bits(bits, 0, count - 1);
	histb_venc_reg_put_bits(bits, code, count);
}

static u32 histb_venc_build_slice_header(struct histb_venc_ctx *ctx,
					 u32 header[8], bool intra)
{
	struct histb_venc_reg_bits params = {};
	struct histb_venc_reg_bits reorder = {};
	struct histb_venc_reg_bits marking = {};

	memset(header, 0, sizeof(u32) * 8);
	histb_venc_reg_put_ue(&params, intra ? 2 : 0);
	histb_venc_reg_put_ue(&params, 0);
	histb_venc_reg_put_bits(&params, intra ? 0 : ctx->frame_num, 4);
	if (intra)
		histb_venc_reg_put_ue(&params, ctx->idr_pic_id++ & 0xf);
	else
		histb_venc_reg_put_bits(&params, 0, 1);
	histb_venc_reg_put_bits(&reorder, 0, 1);
	histb_venc_reg_put_bits(&marking, 0, intra ? 2 : 1);
	header[0] = params.value;
	header[4] = reorder.value;
	header[6] = marking.value;

	return (intra ? HISTB_VENC_SLICE_IDR : 0) |
		FIELD_PREP(HISTB_VENC_SLICE_PARAM_WORDS, params.count - 1) |
		FIELD_PREP(HISTB_VENC_SLICE_REORDER_WORDS,
			   reorder.count - 1) |
		FIELD_PREP(HISTB_VENC_SLICE_MARKING_WORDS,
			   marking.count - 1);
}


static int histb_venc_reset_smmu_cv200(struct histb_venc_dev *venc)
{
	(void)venc;
	return 0;

}

static int histb_venc_setup_cv200(struct histb_venc_dev *venc)
{
	int ret;

	ret = clk_set_rate(venc->clocks[0].clk, HISTB_VENC_CORE_RATE);
	if (ret || clk_get_rate(venc->clocks[0].clk) != HISTB_VENC_CORE_RATE)
		return ret ? ret : -EIO;
	ret = histb_media_smmu_prepare_identity(&venc->smmu, venc->dev);
	if (ret)
		return ret;
	venc->smmu_prepared = true;
	return 0;
}


static int histb_venc_complete_cv200(struct histb_venc_ctx *ctx,
					struct histb_venc_rc_feedback *feedback)
{
	struct histb_venc_dev *venc = ctx->venc;

	histb_venc_rc_feedback_from_raw(feedback,
		readl(venc->regs + HISTB_VENC_PICTURE_BITS),
		readl(venc->regs + HISTB_VENC_MEAN_QP),
		readl(venc->regs + HISTB_VENC_TIMER),
		readl(venc->regs + HISTB_VENC_IDLE_TIMER),
		readl(venc->regs + HISTB_VENC_PICINFO1),
		readl(venc->regs + HISTB_VENC_PICINFO6),
		readl(venc->regs + HISTB_VENC_PICINFO7),
		readl(venc->regs + HISTB_VENC_PICINFO8));
	return 0;
}


static void histb_venc_program_scaling(struct histb_venc_dev *venc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_venc_scaling_list) / 4; i++) {
		u32 value = histb_venc_scaling_list[i * 4] |
			    histb_venc_scaling_list[i * 4 + 1] << 8 |
			    histb_venc_scaling_list[i * 4 + 2] << 16 |
			    histb_venc_scaling_list[i * 4 + 3] << 24;

		writel_relaxed(value, venc->regs + HISTB_VENC_SCALE(i));
	}
}

static void histb_venc_program_smmu(struct histb_venc_dev *venc, bool enable)
{
	bool translated = enable && histb_media_smmu_ready(&venc->smmu);

	/* BSP enables translation only after every VEDU channel bypass is clear. */
	writel_relaxed(translated ? 0 : U32_MAX,
		       venc->regs + HISTB_VENC_CHANNEL_BYPASS);
	if (!translated) {
		writel_relaxed(HISTB_VENC_SMMU_BYPASS,
			       venc->regs + HISTB_VENC_SMMU_CTRL);
		return;
	}

	writel_relaxed(lower_32_bits(histb_media_smmu_pt_dma(&venc->smmu)),
		       venc->regs + HISTB_VENC_SMMU_SCB_TTBR);
	writel_relaxed(lower_32_bits(histb_media_smmu_pt_dma(&venc->smmu)),
		       venc->regs + HISTB_VENC_SMMU_PGTABLE_ADDR);
	writel_relaxed(lower_32_bits(histb_media_smmu_err_rd_dma(&venc->smmu)),
		       venc->regs + HISTB_VENC_SMMU_ERR_RD_ADDR);
	writel_relaxed(lower_32_bits(histb_media_smmu_err_wr_dma(&venc->smmu)),
		       venc->regs + HISTB_VENC_SMMU_ERR_WR_ADDR);
	writel_relaxed(0, venc->regs + HISTB_VENC_SMMU_INTMASK_NS);
	/* Flush SMMU page-table and fault register writes before enabling translation. */
	wmb();
	writel_relaxed(BIT(3), venc->regs + HISTB_VENC_SMMU_CTRL);
}



static void histb_venc_program_frame(struct histb_venc_ctx *ctx,
				     dma_addr_t src_y, dma_addr_t src_c,
				     dma_addr_t dst_dma,
				     unsigned int dst_size,
				     u64 timestamp)
{
	struct histb_venc_dev *venc = ctx->venc;
	unsigned int width = ctx->crop.width;
	unsigned int height = ctx->crop.height;
	unsigned int recon_height = ALIGN(ctx->src.pix.height, 16);
	unsigned int stride = ctx->src.pix.bytesperline;
	unsigned int stream_len = (dst_size - HISTB_VENC_STREAM_META_SIZE) &
				  ~(HISTB_VENC_STREAM_ALIGN - 1);
	unsigned int recon_index = ctx->src.sequence & 1;
	dma_addr_t recon = (ctx->recon_iova ?: ctx->recon_dma) +
			   recon_index * ctx->recon_frame_size;
	dma_addr_t reference = (ctx->recon_iova ?: ctx->recon_dma) +
				!recon_index * ctx->recon_frame_size;
	u32 slice_header[8], slice_param, me_h, me_v;
	u32 mode, ptbits, qp, value;
	bool intra = ctx->curr_intra;
	unsigned int i;

	u32 package_sel = histb_venc_yuv_package(ctx->src.pix.pixelformat);
	u32 store_fmt = histb_venc_is_packed_yuv(ctx->src.pix.pixelformat);

	mode = HISTB_VENC_MODE_ENABLE |
		FIELD_PREP(HISTB_VENC_MODE_TIMEOUT, 3) |
		FIELD_PREP(HISTB_VENC_MODE_CLOCK_GATE, 2) |
		HISTB_VENC_MODE_MEMORY_GATE |
		(store_fmt << 26) |
		FIELD_PREP(HISTB_VENC_MODE_PACKAGE_SEL, package_sel);
	writel_relaxed(mode, venc->regs + HISTB_VENC_MODE);
	writel_relaxed(HISTB_VENC_PICFG0_PTBITS_ENABLE |
			 (intra ? HISTB_VENC_PICFG0_I_PICTURE : 0) |
			 (histb_venc_h264_cabac(ctx) ?
			  HISTB_VENC_PICFG0_ENTROPY_CABAC : 0) |
			 FIELD_PREP(HISTB_VENC_PICFG0_TRANSFORM, 1) |
			 FIELD_PREP(HISTB_VENC_PICFG0_NAL_REF_IDC, 3),
			 venc->regs + HISTB_VENC_PICFG0);
	value = 0;
	if (ctx->slice_mode == V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB &&
	    ctx->slice_max_mb > 0) {
		value = HISTB_VENC_PICFG1_SLICE_SPLIT |
			HISTB_VENC_PICFG1_SLICE_SPLIT_MOD |
			FIELD_PREP(HISTB_VENC_PICFG1_SLICE_SIZE, ctx->slice_max_mb);
	} else if (ctx->slice_mode == V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_BYTES &&
		   ctx->slice_max_bytes > 0) {
		value = HISTB_VENC_PICFG1_SLICE_SPLIT |
			FIELD_PREP(HISTB_VENC_PICFG1_SLICE_SIZE, ctx->slice_max_bytes);
	}
	writel_relaxed(value, venc->regs + HISTB_VENC_PICFG1);
	writel_relaxed(HISTB_VENC_PICFG2_IPCM |
			 HISTB_VENC_PICFG2_INTRA_4X4 |
			 HISTB_VENC_PICFG2_INTRA_16X16 |
			 HISTB_VENC_PICFG2_LOW_POWER,
			 venc->regs + HISTB_VENC_PICFG2);
	writel_relaxed(HISTB_VENC_PICFG3_INTER_MODES |
			 HISTB_VENC_PICFG3_FRAC_LOW_POWER |
			 HISTB_VENC_PICFG3_INTP_LOW_POWER |
			 HISTB_VENC_PICFG3_EXTENDED_EDGE,
			 venc->regs + HISTB_VENC_PICFG3);
	writel_relaxed(0, venc->regs + HISTB_VENC_PICFG4);
	writel_relaxed(16 | 235 << 8 | 16 << 16 | 240 << 24,
		       venc->regs + HISTB_VENC_PICFG5);
	writel_relaxed(0, venc->regs + HISTB_VENC_ENCUPDATE);
	writel_relaxed(FIELD_PREP(HISTB_VENC_IMAGE_WIDTH, width - 1) |
			 FIELD_PREP(HISTB_VENC_IMAGE_HEIGHT, height - 1),
			 venc->regs + HISTB_VENC_IMAGE_SIZE);
	/* Limit the picture to the negotiated capture buffer, not 500 KiB. */
	ptbits = (stream_len - HISTB_VENC_STREAM_DESC_SIZE) * 8;
	writel_relaxed(ptbits, venc->regs + HISTB_VENC_PTBITS);

	slice_param = histb_venc_build_slice_header(ctx, slice_header, intra);
	for (i = 0; i < ARRAY_SIZE(slice_header); i++)
		writel_relaxed(slice_header[i],
			       venc->regs + HISTB_VENC_SLICE_HEADER(i));
	writel_relaxed(slice_param, venc->regs + HISTB_VENC_SLICE_HEADER_PARAM);
	writel_relaxed(lower_32_bits(timestamp), venc->regs + HISTB_VENC_PTS0);
	writel_relaxed(upper_32_bits(timestamp), venc->regs + HISTB_VENC_PTS1);
	writel_relaxed(0, venc->regs + HISTB_VENC_PTS2);
	writel_relaxed(0, venc->regs + HISTB_VENC_PTS3);
	/* 20M cycles leaves about 74 ms at the 270 MHz CV200 core rate. */
	writel_relaxed(HISTB_VENC_HW_TIMEOUT_CYCLES,
		       venc->regs + HISTB_VENC_TIMEOUT);
	if (ctx->timeperframe.denominator >
	    30ULL * ctx->timeperframe.numerator)
		value = FIELD_PREP(HISTB_VENC_OUTSTANDING_WRITE, 3) |
			FIELD_PREP(HISTB_VENC_OUTSTANDING_READ, 4);
	else
		value = FIELD_PREP(HISTB_VENC_OUTSTANDING_WRITE, 1) |
			FIELD_PREP(HISTB_VENC_OUTSTANDING_READ, 1);
	writel_relaxed(value, venc->regs + HISTB_VENC_OUTSTANDING);

	writel_relaxed(lower_32_bits(src_y), venc->regs + HISTB_VENC_SRC_Y);
	writel_relaxed(lower_32_bits(src_c), venc->regs + HISTB_VENC_SRC_C);
	writel_relaxed(0, venc->regs + HISTB_VENC_SRC_V);
	writel_relaxed(lower_32_bits(recon), venc->regs + HISTB_VENC_RECON_Y);
	writel_relaxed(lower_32_bits(recon + stride * recon_height),
			       venc->regs + HISTB_VENC_RECON_C);
	writel_relaxed(lower_32_bits(reference), venc->regs + HISTB_VENC_REF_Y);
	writel_relaxed(lower_32_bits(reference + stride * recon_height),
			       venc->regs + HISTB_VENC_REF_C);
	writel_relaxed(stride | stride << 16,
		       venc->regs + HISTB_VENC_SRC_STRIDE);
	writel_relaxed(stride | stride << 16,
		       venc->regs + HISTB_VENC_RECON_STRIDE);
	writel_relaxed(lower_32_bits(dst_dma + HISTB_VENC_STREAM_META_SIZE),
		       venc->regs + HISTB_VENC_STREAM_ADDR);
	writel_relaxed(lower_32_bits(dst_dma),
		       venc->regs + HISTB_VENC_STREAM_RPTR_ADDR);
	writel_relaxed(lower_32_bits(dst_dma + 16),
		       venc->regs + HISTB_VENC_STREAM_WPTR_ADDR);
	writel_relaxed(stream_len, venc->regs + HISTB_VENC_STREAM_LEN);

	if (width > 1280) {
		me_h = 5;
		me_v = 0;
	} else if (width > 720) {
		me_h = 5;
		me_v = 1;
	} else if (width > 352) {
		me_h = 5;
		me_v = 2;
	} else {
		me_h = 3;
		me_v = 2;
	}
	writel_relaxed(FIELD_PREP(HISTB_VENC_ME_H_SEARCH, me_h) |
			 FIELD_PREP(HISTB_VENC_ME_V_SEARCH, me_v) |
			 FIELD_PREP(HISTB_VENC_ME_FRAC_THRESHOLD, 15),
			 venc->regs + HISTB_VENC_ME_CFG0);
	writel_relaxed(GENMASK(3, 0), venc->regs + HISTB_VENC_ME_CFG1);
	writel_relaxed(2 | 2 << 8, venc->regs + HISTB_VENC_ME_RECT(0));
	writel_relaxed(8 | 8 << 8, venc->regs + HISTB_VENC_ME_RECT(1));
	writel_relaxed(13 | 13 << 8 | BIT(16) | BIT(24),
		       venc->regs + HISTB_VENC_ME_RECT(2));
	writel_relaxed(4 | 4 << 8, venc->regs + HISTB_VENC_ME_RECT(3));
	writel_relaxed(1500 << 16, venc->regs + HISTB_VENC_ME_THRESHOLD0);
	writel_relaxed(4096, venc->regs + HISTB_VENC_ME_THRESHOLD1);
	writel_relaxed(0, venc->regs + HISTB_VENC_ME_RDO);
	writel_relaxed(1, venc->regs + HISTB_VENC_CREF_MODE);
	writel_relaxed(BIT(16) | ((u32)-1024 & GENMASK(13, 0)),
		       venc->regs + HISTB_VENC_MD_CFG);
	writel_relaxed(4 << 8 | 4 << 12 | 2000 << 16,
		       venc->regs + HISTB_VENC_MCTF_CFG0);

	qp = FIELD_PREP(HISTB_VENC_QP_MIN, ctx->rc_decision.min_qp) |
	     FIELD_PREP(HISTB_VENC_QP_MAX, ctx->rc_decision.max_qp) |
	     FIELD_PREP(HISTB_VENC_QP_START, ctx->rc_decision.start_qp);
	writel_relaxed(qp, venc->regs + HISTB_VENC_QP_THRESHOLD);
	writel_relaxed(FIELD_PREP(HISTB_VENC_RC_QP_DELTA, 0) |
			 FIELD_PREP(HISTB_VENC_RC_MADP_DELTA, (u8)-8),
			 venc->regs + HISTB_VENC_RC_CFG);
	writel_relaxed(0x09070707, venc->regs + HISTB_VENC_QP_DELTA0);
	writel_relaxed(0x19120e0c, venc->regs + HISTB_VENC_QP_DELTA1);
	writel_relaxed(0xffffffff, venc->regs + HISTB_VENC_QP_DELTA2);
	writel_relaxed(ctx->rc_decision.target_bits,
		       venc->regs + HISTB_VENC_TARGET_BITS);
	for (i = 0; i < ARRAY_SIZE(histb_venc_mode_lambda) / 2; i++) {
		value = FIELD_PREP(HISTB_VENC_LAMBDA_LOW,
				   histb_venc_mode_lambda[i * 2]) |
			FIELD_PREP(HISTB_VENC_LAMBDA_HIGH,
				   histb_venc_mode_lambda[i * 2 + 1]);
		writel_relaxed(value,
			       venc->regs + HISTB_VENC_MODE_LAMBDA(i));
	}
	histb_venc_program_scaling(venc);
	/* ROI size registers contain macroblock counts, not last indices. */
	if (ctx->roi_ctrl) {
		const struct histb_venc_roi_region *region =
			(const void *)ctx->roi_ctrl->p_cur.p_u32;
		u32 mask = 0, qp[2] = {};
		unsigned int i;

		for (i = 0; i < HISTB_VENC_ROI_COUNT; i++, region++) {
			if (!region->width)
				continue;
			mask |= BIT(i);
			qp[i / 4] |= (region->qp_delta & 0x7fU) << ((i % 4) * 7);
			writel_relaxed(region->width | (region->height << 10),
				       venc->regs + HISTB_VENC_ROI_SIZE(i));
			writel_relaxed(region->x | (region->y << 9),
				       venc->regs + HISTB_VENC_ROI_POS(i));
		}
		if (mask) {
			writel_relaxed(qp[0], venc->regs + HISTB_VENC_ROI_QP0);
			writel_relaxed(qp[1], venc->regs + HISTB_VENC_ROI_QP1);
		}
		writel_relaxed(mask, venc->regs + HISTB_VENC_ROI_CFG);
	}
	writel_relaxed(0, venc->regs + HISTB_VENC_OSD_CFG);
	writel_relaxed(0, venc->regs + HISTB_VENC_SECURE);
	histb_venc_program_smmu(venc, true);
}


static int histb_venc_program_cv200_frame(struct histb_venc_ctx *ctx,
					dma_addr_t src_y, dma_addr_t src_c,
					dma_addr_t dst, unsigned int size, u64 timestamp)
{
	histb_venc_program_frame(ctx, src_y, src_c, dst, size, timestamp);
	return 0;
}

static void histb_venc_start_cv200(struct histb_venc_dev *venc)
{
	writel(0, venc->regs + HISTB_VENC_START(venc));
	writel(1, venc->regs + HISTB_VENC_START(venc));
}


static int histb_venc_alloc_recon_cv200(struct histb_venc_ctx *ctx)
{
	struct histb_venc_dev *venc = ctx->venc;
	size_t frame_size = ctx->src.pix.bytesperline *
				    ALIGN(ctx->src.pix.height, 16) * 3 / 2;
	size_t size = ALIGN(frame_size, HISTB_VENC_STREAM_ALIGN) * 2;
	int ret;

	frame_size = ALIGN(frame_size, HISTB_VENC_STREAM_ALIGN);
	if (ctx->recon_cpu && ctx->recon_size == size) {
		ctx->recon_frame_size = frame_size;
		return 0;
	}
	if (ctx->recon_cpu) {
		histb_media_smmu_unmap(&ctx->recon_map);
		dma_free_coherent(venc->dev, ctx->recon_size, ctx->recon_cpu,
				  ctx->recon_dma);
	}

	ctx->recon_cpu = dma_alloc_coherent(venc->dev, size, &ctx->recon_dma,
					    GFP_KERNEL);
	if (!ctx->recon_cpu) {
		ctx->recon_size = 0;
		return -ENOMEM;
	}
	ret = histb_media_smmu_map_phys(&venc->smmu, ctx->recon_dma, size,
					HISTB_VENC_STREAM_ALIGN, &ctx->recon_map);
	if (ret) {
		dma_free_coherent(venc->dev, size, ctx->recon_cpu, ctx->recon_dma);
		ctx->recon_cpu = NULL;
		ctx->recon_size = 0;
		return ret;
	}
	ctx->recon_iova = ctx->recon_map.iova;
	ctx->recon_size = size;
	ctx->recon_frame_size = frame_size;

	return 0;
}


const struct histb_venc_backend histb_venc_cv200_backend = {
	.name = "cv200-vedu",
	.status_reg = 0x0000, .int_mask_reg = 0x0004,
	.int_clear_reg = 0x000c, .start_reg = 0x0010,
	.int_all = HISTB_VENC_INT_DONE | HISTB_VENC_INT_BUF_FULL |
		HISTB_VENC_INT_BITS_OVERFLOW | HISTB_VENC_INT_TIMEOUT |
		HISTB_VENC_INT_CFG_ERROR,
	.int_drop_mask = HISTB_VENC_INT_BUF_FULL | HISTB_VENC_INT_BITS_OVERFLOW,
	.num_clocks = 2, .core_clock = "core", .core_reset = "venc",
	.min_width = HISTB_VENC_MIN_WIDTH, .min_height = HISTB_VENC_MIN_HEIGHT,
	.packed_yuv = true, .multislice = true, .roi = true,
	.setup = histb_venc_setup_cv200,
	.reset_smmu = histb_venc_reset_smmu_cv200,
	.alloc_recon = histb_venc_alloc_recon_cv200,
	.program_frame = histb_venc_program_cv200_frame,
	.complete = histb_venc_complete_cv200,
	.start = histb_venc_start_cv200,
};

