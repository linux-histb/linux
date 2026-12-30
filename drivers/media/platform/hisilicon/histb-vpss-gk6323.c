// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VPSS MA-DEI, node builder, rotation, and progressive
 * frame pipeline.
 */
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include "histb-vpss-internal.h"

struct histb_vpss_gk6323_job_spec {
	u32 iw;
	u32 ih;
	u32 ow;
	u32 oh;
	u32 halign;
	bool tile;
	bool direct_output;
	size_t required_output_size;
};

int histb_vpss_gk6323_dei_owned(struct histb_vpss *vpss,
				const struct histb_vpss_dei_frame *frame,
				dma_addr_t output_dma,
				struct histb_vpss_dei_st *st,
				bool check_continuity)
{
	struct histb_media_smmu_mapping fmaps[4] = {};
	struct histb_media_smmu_mapping out_map = {}, st_map = {};
	dma_addr_t field_in[4] = {
		frame->ref_dma, frame->cur_dma, frame->nxt1_dma, frame->nxt2_dma,
	};
	bool field_bot[4] = {
		!frame->bottom_field, frame->bottom_field,
		!frame->bottom_field, frame->bottom_field,
	};
	dma_addr_t field_iova[4];
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 frame_height = frame->height * 2;
	u32 field_stride = stride * 2;
	u32 chroma_off = stride * frame_height;
	size_t frame_bytes = (size_t)stride * frame_height * 3 / 2;
	size_t out_bytes = (size_t)output_stride * frame_height * 3 / 2;
	u32 st_w, st_h, st_stride, st_slot;
	u32 read_slot, write_slot;
	u32 ctrl, cf_ctrl, cf_rmode;
	dma_addr_t nxt2_base;
	unsigned int i, mapped = 0;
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
	for (i = 0; i < 4; i++) {
		dma_addr_t base = field_in[i] - (field_bot[i] ? stride : 0);

		if (!IS_ALIGNED(base, 16U))
			return -EINVAL;
		if (!histb_vpss_dma_valid(vpss, base, frame_bytes))
			return -ERANGE;
	}
	if (!IS_ALIGNED(output_dma, 16U))
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, output_dma, out_bytes))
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

	for (i = 0; i < 4; i++) {
		dma_addr_t base = field_in[i] - (field_bot[i] ? stride : 0);

		ret = histb_media_smmu_map_phys(&vpss->smmu, base, frame_bytes,
						16U, &fmaps[i]);
		if (ret)
			goto unmap;
		field_iova[i] = fmaps[i].iova + (field_bot[i] ? stride : 0);
		mapped++;
	}
	ret = histb_media_smmu_map_phys(&vpss->smmu, output_dma, out_bytes,
					16U, &out_map);
	if (ret)
		goto unmap;
	ret = histb_media_smmu_map_phys(&vpss->smmu, st->dma,
					st->size, SZ_4K, &st_map);
	if (ret)
		goto unmap_out;

	st_w = (frame->width + 2) / 4;
	st_h = frame->height;
	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * st_h;
	read_slot = (st->seq + HISTB_VPSS_DEI_ST_SLOTS - 2) %
		    HISTB_VPSS_DEI_ST_SLOTS;
	write_slot = st->seq % HISTB_VPSS_DEI_ST_SLOTS;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	histb_vpss_gk6323_load_dei_pq(vpss, 0);
	/* 4-field MA-DEI (ma_only=1, die_l_mode=1, die_c_mode=1). */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE,
			      0x05004000u | BIT(21));

	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN;
	if (!frame->top_field_first)
		ctrl |= BIT(29);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, GK6323_VPSS_HDR_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    GK6323_VPSS_HDR_PARAM_BASE));
	histb_vpss_node_write(vpss, GK6323_VPSS_RCH_BYPASS, 0);
	histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS,
			      GK6323_VPSS_WCH_STT_BYPASS);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG,
			      GK6323_VPSS_MAC_CFG_DEFAULT);
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
			      lower_32_bits(vpss->stt_dma));

	/* CF = NX2 (SMMU enabled: dbypass = 0). */
	nxt2_base = fmaps[3].iova;
	cf_rmode = frame->bottom_field ? 3U : 2U;
	cf_ctrl = BIT(31) | BIT(27) | BIT(26) | (cf_rmode << 23);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y, lower_32_bits(nxt2_base));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(nxt2_base + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      (stride << 16) | stride);

	/*
	 * P1 = NX1, P2 = CUR, P3 = REF (woven field stride = 2 * stride).
	 * Match ref802 vpss_hal_set_node (0x82cd34..0x82ce58) ->
	 * 0x822268..0x82227c -> vpss_mac_set_rchn_cfg (0x822568): DEI field
	 * channels RCHN[1..3] take full woven frame height (frame_height - 1)
	 * in 0x5108/0x5188/0x5208 with LM_RMODE = 0 (unlike RCHN_RGME 0x5288
	 * which uses fh - 1); DEI hardware consumes one field (fh lines).
	 */
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL + 0x08,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_Y,
			      lower_32_bits(field_iova[2]));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_C,
			      lower_32_bits(field_iova[2] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_STRIDE,
			      (field_stride << 16) | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL + 0x08,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y,
			      lower_32_bits(field_iova[1]));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C,
			      lower_32_bits(field_iova[1] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      (field_stride << 16) | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL + 0x08,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_Y,
			      lower_32_bits(field_iova[0]));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_C,
			      lower_32_bits(field_iova[0] + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_STRIDE,
			      (field_stride << 16) | field_stride);

	/* Solo RCHN[6] / WCHN[4]: DEI motion-history ST ring. */
	histb_vpss_gk6323_solo_rchn(vpss, 6, st_map.iova + read_slot * st_slot,
				    st_w, st_h, st_stride);
	histb_vpss_gk6323_solo_wchn(vpss, 4, st_map.iova + write_slot * st_slot,
				    st_w, st_h, st_stride);

	/* OUT0: full progressive NV12 frame. */
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, BIT(31));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      ((frame_height - 1) << 16) | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y, lower_32_bits(out_map.iova));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(out_map.iova +
					    output_stride * frame_height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      (output_stride << 16) | output_stride);

	ret = histb_vpss_submit(vpss);
	if (ret)
		histb_vpss_reset(vpss);
	else
		st->seq++;

	histb_media_smmu_unmap(&st_map);
unmap_out:
	histb_media_smmu_unmap(&out_map);
unmap:
	while (mapped--)
		histb_media_smmu_unmap(&fmaps[mapped]);
put:
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

static int histb_vpss_prepare_snr_mad(struct histb_vpss *vpss, u32 width,
				      u32 height, u32 *mad_stride)
{
	u32 stride = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	size_t need = (size_t)stride * (height >> 1);
	void *cpu;
	dma_addr_t dma;

	*mad_stride = stride;
	if (vpss->snr_mad_cpu && vpss->snr_mad_size >= need)
		return 0;

	cpu = dma_alloc_coherent(vpss->dev, need, &dma, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, dma, need)) {
		dma_free_coherent(vpss->dev, need, cpu, dma);
		return -ERANGE;
	}
	memset(cpu, 0, need);
	if (vpss->snr_mad_cpu)
		dma_free_coherent(vpss->dev, vpss->snr_mad_size,
				  vpss->snr_mad_cpu, vpss->snr_mad_dma);
	vpss->snr_mad_cpu = cpu;
	vpss->snr_mad_dma = dma;
	vpss->snr_mad_size = need;
	return 0;
}

static void histb_vpss_gk6323_program_zme(struct histb_vpss *vpss,
					  u32 sw, u32 sh, u32 ow, u32 oh,
					  bool out_422, bool cts10)
{
	u32 hratio = div_u64((u64)sw * HISTB_VPSS_ZME_H_RATIO_PRECISION, ow);
	u32 vratio = div_u64((u64)sh * HISTB_VPSS_ZME_V_RATIO_PRECISION, oh);
	u32 hcoef = histb_vpss_mv310_hcoef_offset(sw, ow);
	u32 ccoef = histb_vpss_mv310_vcoef_offset(sw, ow);
	u32 vcoef = histb_vpss_mv310_vcoef_offset(sh, oh);
	u32 hsp = HISTB_VPSS_ZME_H_LUMA_EN |
		  HISTB_VPSS_ZME_H_CHROMA_EN | hratio;
	u32 vsp = HISTB_VPSS_ZME_V_LUMA_EN | HISTB_VPSS_ZME_V_CHROMA_EN;

	if (!cts10) {
		hsp |= HISTB_VPSS_ZME_H_LUMA_FIR_EN |
		       HISTB_VPSS_ZME_H_CHROMA_FIR_EN;
		vsp |= HISTB_VPSS_ZME_V_LUMA_FIR_EN |
		       HISTB_VPSS_ZME_V_CHROMA_FIR_EN;
	}
	/* 802 pq_hal_vpss_zme_reg_cfg: VSP[21]=1 for 4:2:0, 0 for 4:2:2. */
	if (!out_422)
		vsp |= HISTB_VPSS_ZME_FMT_420_OUT;

	histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_ZME_OSIZE,
			      ((oh - 1) << 16) | (ow - 1));
	histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LH,
			      lower_32_bits(vpss->zme_coef_dma + hcoef));
	histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LV,
			      lower_32_bits(vpss->zme_coef_dma + vcoef));
	histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CH,
			      lower_32_bits(vpss->zme_coef_dma + ccoef));
	histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CV,
			      lower_32_bits(vpss->zme_coef_dma + vcoef));
	histb_vpss_node_write(vpss, GK6323_VPSS_ZME_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_ZME_HSP));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP, hsp);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP, vsp);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
}

static void histb_vpss_gk6323_program_channels(struct histb_vpss *vpss,
					       const struct histb_vpss_frame *frame,
					       dma_addr_t output_dma,
					       u32 output_stride,
					       const struct histb_vpss_transform *transform,
					       bool tile, bool packed_in,
					       bool packed_out, bool in_422,
					       bool out_422, bool read_10bit)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	u32 rows = ALIGN(ih, frame->input_height_align ?: 1U);
	u32 c_off = packed_in ? frame->input_y_offset :
		(frame->input_c_offset ?: (frame->input_stride * rows));
	u32 c_stride = packed_in ? frame->input_stride :
		(frame->input_c_stride ?: frame->input_stride);
	bool in_vu = packed_in ? false : frame->input_nv21;
	bool out_vu = frame->output_nv21;
	u32 rch_ctrl, wch_ctrl;

	/*
	 * RCHN_CF (0x5080): dbypass/hbypass/2b_bypass all 0 (SMMU enabled).
	 * GK6323 silicon uses RCH_FORMAT=SP422 (1), RCH_TYPE=PACKAGE (2), and
	 * RCH_ORDER 0=UYVY / 1=VYUY / 2=YUYV / 3=YVYU for packed 4:2:2 input.
	 */
	rch_ctrl = GK6323_VPSS_RCH_EN | GK6323_VPSS_RCH_LM_RMODE_PROG |
		   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
			      in_422 ? HISTB_VPSS_SP422 : HISTB_VPSS_SP420);
	if (tile)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_TYPE,
				       GK6323_VPSS_DATA_TYPE_TILE);
	else if (packed_in)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_TYPE,
				       GK6323_VPSS_DATA_TYPE_PACKAGE) |
			    FIELD_PREP(GK6323_VPSS_RCH_ORDER,
				       frame->input_packed_order);
	/* LCHDR applies its chroma matrix in Cr/Cb order, before WCH inversion. */
	if (frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF && !in_vu) {
		rch_ctrl |= GK6323_VPSS_RCH_UV_INVERT;
		in_vu = true;
	}
	if (read_10bit)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_BITW, 1);
	if (frame->input_hfbc)
		rch_ctrl |= FIELD_PREP(GK6323_VPSS_RCH_DCMP, 1);

	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, rch_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      ((ih - 1) << 16) | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma +
					    frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + c_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      (c_stride << 16) | frame->input_stride);

	if (frame->input_hfbc) {
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_Y,
				      lower_32_bits(frame->input_dma +
						    frame->input_head_y_offset));
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_C,
				      lower_32_bits(frame->input_dma +
						    frame->input_head_c_offset));
		histb_vpss_node_write(vpss, GK6323_VPSS_RCH_HEAD_STRIDE,
				      (frame->input_head_stride << 16) |
				      frame->input_head_stride);
	}

	if (tile && read_10bit) {
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_Y,
				      lower_32_bits(frame->input_dma +
						    frame->input_low_y_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_C,
				      lower_32_bits(frame->input_dma +
						    frame->input_low_c_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_STRIDE,
				      (frame->input_low_stride << 16) |
				      frame->input_low_stride);
	}

	/*
	 * WCHN_OUT0 (0x5800): semi-planar linear 4:2:0/4:2:2, compact 10-bit
	 * (BITW=1, CTS10=0), or native 16-bit LE P010 (BITW=1, CTS10=BIT(26)).
	 */
	wch_ctrl = GK6323_VPSS_WCH_EN |
		   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
			      out_422 ? HISTB_VPSS_SP422 : HISTB_VPSS_SP420);
	if (frame->output_ten_bit) {
		wch_ctrl |= FIELD_PREP(GK6323_VPSS_WCH_BITW, 1);
		if (!frame->output_packed_ten_bit)
			wch_ctrl |= GK6323_VPSS_WCH_CTS10;
	} else if (read_10bit) {
		/* Enable hardware dithering for 10-bit -> 8-bit conversion. */
		wch_ctrl |= GK6323_VPSS_WCH_DITHER_EN |
			    GK6323_VPSS_WCH_DITHER_MODE;
	}
	if (in_vu != out_vu)
		wch_ctrl |= GK6323_VPSS_WCH_UV_INVERT;
	if (transform) {
		if (transform->flips & HISTB_VPSS_OUTPUT_MIRROR)
			wch_ctrl |= GK6323_VPSS_WCH_MIRROR;
		if (transform->flips & HISTB_VPSS_OUTPUT_FLIP)
			wch_ctrl |= GK6323_VPSS_WCH_FLIP;
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, wch_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      ((oh - 1) << 16) | (ow - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(packed_out ? output_dma :
					    output_dma +
					    (frame->output_c_offset ?:
					     (output_stride * oh))));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      (output_stride << 16) | output_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
}

static void histb_vpss_gk6323_build_node(struct histb_vpss *vpss,
					 const struct histb_vpss_frame *frame,
					 dma_addr_t output_dma, u32 output_stride,
					 const struct histb_vpss_transform *transform,
					 dma_addr_t snr_mad_iova, u32 snr_mad_stride,
					 dma_addr_t stt_iova)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	const struct v4l2_rect *crop = (transform && transform->crop.width) ?
		&transform->crop : NULL;
	bool tile = frame->input_layout == HISTB_VPSS_INPUT_GK6323_TILE;
	bool packed_in = frame->input_packed_yuv ||
		(transform && transform->input_format > HISTB_VPSS_SP422);
	bool packed_out = frame->output_packed_yuv ||
		(transform && transform->output_format > HISTB_VPSS_SP422);
	bool in_422 = packed_in ||
		(transform && transform->input_format == HISTB_VPSS_SP422);
	bool out_422 = packed_out ||
		(transform && transform->output_format == HISTB_VPSS_SP422);
	bool read_10bit = tile ?
		(frame->input_ten_bit &&
		 (frame->output_ten_bit || frame->input_low_stride > 0)) :
		frame->input_ten_bit;
	bool lchdr = frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF;
	bool use_snr = transform && transform->snr && snr_mad_iova;
	bool implicit_crop = (frame->output_ten_bit || frame->input_crop_top_left) &&
		!crop && (ow < iw || oh < ih);
	u32 sw = crop ? crop->width : (implicit_crop ? ow : iw);
	u32 sh = crop ? crop->height : (implicit_crop ? oh : ih);
	bool do_crop = implicit_crop ||
		(crop && (crop->left || crop->top ||
			  crop->width != iw || crop->height != ih));
	bool do_scale = sw != ow || sh != oh;
	bool cts10 = read_10bit && frame->output_ten_bit &&
		!do_scale && !lchdr;
	bool enable_zme;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = 0;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/*
	 * 802 vpss_sys_config_check (0x008212b4..0x0082150c):
	 *   - FOUR_PIX is required for iw > 1920, CTS10 10-bit output, and ZME,
	 *   - FOUR_PIX must remain 0 for PACKAGE input/output and SNR/TNR.
	 */
	if (!packed_in && !packed_out && !use_snr &&
	    (iw > 1920 || frame->output_ten_bit || do_scale))
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;

	/*
	 * Enable ZME for scaling, 4:2:0 <-> 4:2:2 chroma conversion,
	 * or LCHDR under FOUR_PIX (802 vpss_sys_config_check @ 0x00821454).
	 */
	enable_zme = do_scale || in_422 != out_422 ||
		     (lchdr && (ctrl & HISTB_VPSS_CTRL_FOUR_PIX));

	if (do_crop || enable_zme) {
		ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_POS,
				      crop ? (((u32)crop->top << 16) |
					      crop->left) : 0);
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_SIZE,
				      ((sh - 1) << 16) | (sw - 1));
	}

	if (enable_zme) {
		ctrl3 |= HISTB_VPSS_CTRL3_ZME_EN;
		histb_vpss_gk6323_program_zme(vpss, sw, sh, ow, oh,
					      out_422, cts10);
	}

	ctrl |= histb_vpss_gk6323_configure_lchdr(vpss, frame->lchdr_mode,
						 transform && transform->lchdr_full_range);

	if (use_snr) {
		histb_vpss_gk6323_load_snr_pq(vpss);
		histb_vpss_gk6323_pq_apply_snr_db_dm(vpss, transform->pq_state);
		histb_vpss_node_write(vpss, GK6323_VPSS_SNR_CFG_ADDR,
				      lower_32_bits(vpss->node_dma +
						    GK6323_VPSS_SNR_PARAM_BASE));
		/*
		 * Match factory vpss_hal_set_2d_sdsecond_node: SNR consumes
		 * half-height 5-bpp MAD on Solo RCHN[5] with MAD_VFIR_EN=1
		 * and requires FOUR_PIX=0.
		 */
		histb_vpss_gk6323_solo_rchn(vpss, 5, snr_mad_iova,
					    iw, ih >> 1, snr_mad_stride);
		ctrl &= ~HISTB_VPSS_CTRL_FOUR_PIX;
		ctrl |= GK6323_VPSS_CTRL_SNR_EN | GK6323_VPSS_CTRL_BLK_DET_EN |
			GK6323_VPSS_CTRL_MAD_VFIR_EN;
	}

	/*
	 * Always keep STT_ADDR valid (never 0). When STT feedback is enabled,
	 * clear WCH_BYPASS[7] so hardware writes real stats via SMMU.
	 */
	if (stt_iova) {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(stt_iova));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS, 0);
	} else {
		histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
				      lower_32_bits(vpss->stt_dma));
		histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS,
				      GK6323_VPSS_WCH_STT_BYPASS);
	}
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	/* All RCHN channels (data, HFBC headers, low-2b planes) use SMMU. */
	histb_vpss_node_write(vpss, GK6323_VPSS_RCH_BYPASS, 0);

	/* MAC config: non-secure prot=2, progressive img_pro_mode=0, burst=0. */
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG,
			      GK6323_VPSS_MAC_CFG_DEFAULT);

	histb_vpss_gk6323_program_channels(vpss, frame, output_dma,
					   output_stride, transform, tile,
					   packed_in, packed_out, in_422,
					   out_422, read_10bit);
}

static int histb_vpss_gk6323_rotate(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    dma_addr_t output_dma, u32 output_stride,
				    u32 rotate)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	u32 c_off = frame->input_c_offset ?: (frame->input_stride * ih);
	u32 c_stride = frame->input_c_stride ?: frame->input_stride;
	u32 base_mac = GK6323_VPSS_MAC_CFG_DEFAULT | GK6323_VPSS_MAC_ROTATE_EN |
		       (rotate == 270 ? GK6323_VPSS_MAC_ROTATE_270 : 0);
	unsigned int pass;

	/*
	 * Match factory vpss_hal_set_rota_y_node + vpss_hal_set_rota_c_node:
	 * link two 64 KiB nodes via PNEXT, running Y-only (img_pro_mode=1)
	 * followed by C-only (img_pro_mode=2) with ZME/crop/LBA disabled.
	 */
	for (pass = 0; pass < 2; pass++) {
		dma_addr_t slot_dma = histb_vpss_node_slot_dma(vpss, pass);
		dma_addr_t next_dma = pass == 0 ?
			histb_vpss_node_slot_dma(vpss, 1) : 0;
		u32 mac_cfg = base_mac |
			      FIELD_PREP(GK6323_VPSS_MAC_IMG_PRO_MODE,
					 pass + 1);

		memset(histb_vpss_node_slot(vpss, pass), 0,
		       HISTB_VPSS_NODE_SIZE);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_CTRL,
					   HISTB_VPSS_CTRL_OUTPUT_EN);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_CTRL3, 0);
		histb_vpss_node_slot_write(vpss, pass, GK6323_VPSS_HDR_CFG_ADDR,
					   lower_32_bits(slot_dma +
							 GK6323_VPSS_HDR_PARAM_BASE));
		histb_vpss_node_slot_write(vpss, pass, GK6323_VPSS_RCH_BYPASS,
					   0);
		histb_vpss_node_slot_write(vpss, pass, GK6323_VPSS_WCH_BYPASS,
					   GK6323_VPSS_WCH_STT_BYPASS);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CHN_CFG,
					   mac_cfg);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_STT_ADDR,
					   lower_32_bits(vpss->stt_dma +
							 pass *
							 GK6323_VPSS_STT_NODE_STRIDE));

		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_CTRL,
					   GK6323_VPSS_RCH_EN |
					   GK6323_VPSS_RCH_LM_RMODE_PROG |
					   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
						      HISTB_VPSS_SP420));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_SIZE,
					   ((ih - 1) << 16) | (iw - 1));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_Y,
					   lower_32_bits(frame->input_dma +
							 frame->input_y_offset));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_C,
					   lower_32_bits(frame->input_dma +
							 c_off));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_CF_STRIDE,
					   (c_stride << 16) |
					   frame->input_stride);

		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_CTRL,
					   GK6323_VPSS_WCH_EN |
					   FIELD_PREP(GK6323_VPSS_CH_FORMAT,
						      HISTB_VPSS_SP420));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_SIZE,
					   ((oh - 1) << 16) | (ow - 1));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_Y,
					   lower_32_bits(output_dma));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_C,
					   lower_32_bits(output_dma +
							 output_stride * oh));
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_OUT_STRIDE,
					   (output_stride << 16) |
					   output_stride);
		histb_vpss_node_slot_write(vpss, pass, MV310_VPSS_NODE_ID,
					   GK6323_VPSS_SPLIT_NODE_ID_BASE +
					   pass);
		histb_vpss_node_slot_write(vpss, pass, HISTB_VPSS_NEXT,
					   lower_32_bits(next_dma));
	}

	return histb_vpss_submit(vpss);
}

bool histb_vpss_gk6323_scale_valid(u32 sw, u32 sh, u32 ow, u32 oh,
				   bool convert_chroma, bool lchdr)
{
	/*
	 * VHD0 wraps at 2048 output pixels with ZME enabled. Wider 1:1
	 * surfaces use FOUR_PIX, so even LCHDR alone would enable ZME.
	 */
	if (ow > GK6323_VPSS_ZME_MAX_OUT_WIDTH)
		return sw == ow && sh == oh && !convert_chroma && !lchdr;

	return histb_vpss_cv200_scale_valid(sw, sh, ow, oh);
}

static int
histb_vpss_gk6323_validate_frame(struct histb_vpss *vpss,
				 const struct histb_vpss_frame *frame,
				 const struct histb_vpss_nr *nr,
				 const struct histb_vpss_transform *transform,
				 struct histb_vpss_gk6323_job_spec *spec)
{
	const struct v4l2_rect *crop =
		(transform && transform->crop.width) ? &transform->crop : NULL;
	u32 rotate = transform ? transform->rotation : 0;
	bool use_snr = transform && transform->snr;
	bool tile, linear, packed_in, packed_out, in_sp422, out_sp422;
	bool read_10bit, direct_output;
	u32 iw, ih, ow, oh, sw, sh, halign, rows, crows;
	u32 min_in_stride, c_stride, c_off, min_out_stride;
	size_t required_output_size;
	int ret;

	if (!frame)
		return -EINVAL;
	tile = frame->input_layout == HISTB_VPSS_INPUT_GK6323_TILE;
	linear = frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	if (!tile && !linear)
		return -EOPNOTSUPP;
	if (frame->lchdr_mode >= HISTB_VPSS_LCHDR_COUNT)
		return -EINVAL;

	packed_in = frame->input_packed_yuv ||
		(transform && transform->input_format > HISTB_VPSS_SP422);
	packed_out = frame->output_packed_yuv ||
		(transform && transform->output_format > HISTB_VPSS_SP422);
	in_sp422 = !packed_in && transform &&
		transform->input_format == HISTB_VPSS_SP422;
	out_sp422 = !packed_out && transform &&
		transform->output_format == HISTB_VPSS_SP422;

	iw = frame->input_width ?: frame->width;
	ih = frame->input_height ?: frame->height;
	ow = frame->width;
	oh = frame->height;
	if (!iw || !ih || !ow || !oh || !frame->input_stride ||
	    iw < 32 || iw > 4096 || ih < 16 || ih > 2304 ||
	    ow < 32 || ow > 4096 || oh < 8 || oh > 2304 ||
	    ((iw | ow) & 3) || ((ih | oh) & 1))
		return -EINVAL;

	halign = frame->input_height_align ?: (tile ? 64U : 1U);
	if (!is_power_of_2(halign) || halign > 256 || (tile && halign < 16))
		return -EINVAL;
	if ((frame->input_hfbc && (ih & 3)) || (iw > 1920 && (ih & 3)))
		return -EINVAL;

	if (packed_in && (!linear || frame->input_ten_bit || frame->input_hfbc ||
			  rotate || nr || use_snr || iw > 1920 ||
			  frame->input_packed_order > 3))
		return -EINVAL;
	/* 802 cbb_wfrm_pixel_fmt_map: WCHN_OUT0 supports SP_LINEAR only. */
	if (packed_out)
		return -EOPNOTSUPP;
	if (frame->input_hfbc && (!tile || packed_in || in_sp422 ||
				  rotate || nr || use_snr))
		return -EINVAL;
	if (frame->output_ten_bit) {
		/*
		 * GK6323 RCHN_CF TYPE=1 (TILE) ignores the 0x50d4/0x50dc low-2b
		 * plane and zero-extends the 8-bit high plane; reject 10-bit
		 * tiled -> P010 here so callers (e.g. gk-vdec) use an exact
		 * 8+2b detiler instead of silently losing the low 2 bits.
		 * 10-bit linear -> native P010 (WCH_CTS10) and 10-bit tiled ->
		 * 8-bit NV12/NV21 remain hardware-accelerated.
		 */
		if (!frame->input_ten_bit || tile || packed_out || out_sp422 ||
		    frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF ||
		    rotate || nr || use_snr)
			return -EOPNOTSUPP;
		if (crop) {
			if (crop->width != ow || crop->height != oh)
				return -EOPNOTSUPP;
		} else if (ow > iw || oh > ih) {
			return -EOPNOTSUPP;
		}
	}
	if (frame->output_packed_ten_bit &&
	    (!frame->output_ten_bit || !frame->output_dma ||
	     !IS_ALIGNED(frame->output_dma, 64) ||
	     frame->output_stride != histb_vpss_output_stride(frame)))
		return -EOPNOTSUPP;

	if (rotate) {
		if (!linear || packed_in || packed_out || in_sp422 || out_sp422 ||
		    frame->input_ten_bit || frame->output_ten_bit ||
		    frame->input_hfbc ||
		    frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF ||
		    frame->input_nv21 != frame->output_nv21 ||
		    (rotate != 90 && rotate != 270) ||
		    nr || use_snr || crop ||
		    iw > HISTB_VPSS_CV200_MAX_WIDTH ||
		    ih > HISTB_VPSS_CV200_MAX_HEIGHT ||
		    !histb_vpss_rotation_valid(iw, ih, ow, oh))
			return -EINVAL;
	} else {
		bool implicit_crop = (frame->output_ten_bit || frame->input_crop_top_left) &&
			!crop && (ow < iw || oh < ih);
		bool convert_chroma = (packed_in || in_sp422) != out_sp422;

		if (frame->input_crop_top_left && (ow > iw || oh > ih))
			return -EINVAL;
		sw = crop ? crop->width : (implicit_crop ? ow : iw);
		sh = crop ? crop->height : (implicit_crop ? oh : ih);
		if (!histb_vpss_gk6323_scale_valid(sw, sh, ow, oh, convert_chroma,
						   frame->lchdr_mode != HISTB_VPSS_LCHDR_OFF))
			return -EINVAL;
	}

	if ((nr || use_snr) &&
	    (iw > HISTB_VPSS_CV200_MAX_WIDTH ||
	     ih > HISTB_VPSS_CV200_MAX_HEIGHT ||
	     in_sp422 || out_sp422 ||
	     frame->input_ten_bit || frame->output_ten_bit))
		return -EINVAL;
	/* Factory g_pq_soft_reg enables SNR only on SD (<=720x576); HD wraps line buffers. */
	if (use_snr && (iw > 720 || ih > 576))
		return -EINVAL;

	read_10bit = tile ?
		(frame->input_ten_bit &&
		 (frame->output_ten_bit || frame->input_low_stride > 0)) :
		frame->input_ten_bit;
	rows = ALIGN(ih, halign);
	crows = in_sp422 ? rows : rows / 2;
	min_in_stride = packed_in ? iw * 2 :
		(!tile && frame->input_ten_bit ? DIV_ROUND_UP(iw, 4) * 5 : iw);
	c_stride = packed_in ? frame->input_stride :
		(frame->input_c_stride ?: frame->input_stride);
	c_off = packed_in ? frame->input_y_offset :
		(frame->input_c_offset ?: frame->input_stride * rows);

	if (frame->input_stride < min_in_stride || frame->input_stride > U16_MAX ||
	    !IS_ALIGNED(frame->input_stride, tile ? 64 : 16) ||
	    !IS_ALIGNED(frame->input_dma, tile ? 64 : 16) ||
	    c_stride < min_in_stride || c_stride > U16_MAX ||
	    !IS_ALIGNED(c_stride, 16) ||
	    !frame->input_size || upper_32_bits(frame->input_dma))
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, frame->input_dma, frame->input_size))
		return -ERANGE;
	if (!histb_vpss_mv310_plane_valid(frame, frame->input_y_offset,
					  frame->input_stride, rows) ||
	    (!packed_in && !histb_vpss_mv310_plane_valid(frame, c_off,
							 c_stride, crows)))
		return -ERANGE;
	if (frame->input_hfbc &&
	    (!frame->input_head_stride || frame->input_head_stride > U16_MAX ||
	     !IS_ALIGNED(frame->input_head_stride, 16) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_head_y_offset,
					   frame->input_head_stride, rows / 2) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_head_c_offset,
					   frame->input_head_stride, crows / 2)))
		return -EINVAL;
	if (tile && read_10bit &&
	    (frame->input_low_stride < DIV_ROUND_UP(iw, 4) ||
	     frame->input_low_stride > U16_MAX ||
	     !IS_ALIGNED(frame->input_low_stride, 16) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_y_offset,
					   frame->input_low_stride, rows) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_c_offset,
					   frame->input_low_stride, crows)))
		return -EINVAL;

	min_out_stride = frame->output_packed_ten_bit ?
		histb_vpss_output_stride(frame) :
		(frame->output_ten_bit || packed_out) ? ow * 2 : ow;
	if (frame->output_stride < min_out_stride ||
	    frame->output_stride > U16_MAX || upper_32_bits(frame->output_dma))
		return -EINVAL;
	if (packed_out) {
		if (frame->output_c_offset)
			return -EINVAL;
		required_output_size = (size_t)frame->output_stride * oh;
	} else if (out_sp422) {
		size_t y_bytes = (size_t)frame->output_stride * oh;

		if (oh & 3)
			return -EINVAL;
		if (frame->output_c_offset) {
			if (rotate || !frame->output_dma ||
			    frame->output_c_offset < y_bytes ||
			    !IS_ALIGNED(frame->output_c_offset, 16) ||
			    check_add_overflow((size_t)frame->output_c_offset,
					       y_bytes, &required_output_size))
				return -EINVAL;
		} else {
			required_output_size = y_bytes * 2;
		}
	} else if (frame->output_c_offset) {
		size_t y_bytes = (size_t)frame->output_stride * oh;
		size_t c_bytes = (size_t)frame->output_stride * (oh / 2);

		if (rotate || !frame->output_dma ||
		    frame->output_c_offset < y_bytes ||
		    !IS_ALIGNED(frame->output_c_offset,
				frame->output_packed_ten_bit ? 64 : 16) ||
		    check_add_overflow((size_t)frame->output_c_offset,
				       c_bytes, &required_output_size))
			return -EINVAL;
	} else {
		ret = histb_vpss_output_size(frame, &required_output_size);
		if (ret)
			return ret;
	}
	if (frame->output_size < required_output_size)
		return -EINVAL;

	direct_output = frame->output_dma != 0;
	if (direct_output) {
		if (!IS_ALIGNED(frame->output_stride, 16) ||
		    !IS_ALIGNED(frame->output_dma, 16))
			return -EINVAL;
		if (!histb_vpss_dma_valid(vpss, frame->output_dma,
					  required_output_size))
			return -ERANGE;
		if (frame->input_dma < frame->output_dma + required_output_size &&
		    frame->output_dma < frame->input_dma + frame->input_size)
			return -EINVAL;
	} else {
		if (!frame->output_cpu || packed_out || out_sp422 ||
		    frame->output_ten_bit)
			return -EINVAL;
		if (histb_vpss_output_stride(frame) > U16_MAX)
			return -ERANGE;
	}

	spec->iw = iw;
	spec->ih = ih;
	spec->ow = ow;
	spec->oh = oh;
	spec->halign = halign;
	spec->tile = tile;
	spec->direct_output = direct_output;
	spec->required_output_size = required_output_size;
	return 0;
}

/*
 * GK6323 TNR and SNR share Solo RCHN[5] (MAD read) and cannot run in one pass.
 * Run TNR first (producing pre-LCHDR RFR, MAD, and MCNR STT), update PQ state
 * from STT, then run the SNR pass (applying any requested LCHDR tone mapping
 * to output_dma).
 */
static int
histb_vpss_gk6323_exec_tnr_snr_2pass(struct histb_vpss *vpss,
				     const struct histb_vpss_frame *mapped_frame,
				     dma_addr_t output_dma, u32 output_stride,
				     struct histb_vpss_nr *nr,
				     dma_addr_t nr_iova, dma_addr_t stt_iova,
				     const struct histb_vpss_transform *transform,
				     u32 iw, u32 ih)
{
	struct histb_vpss_gk6323_pq_state *pq_state = transform->pq_state;
	struct histb_vpss_frame pass1_frame = *mapped_frame;
	struct histb_vpss_transform pass1_xform = *transform;
	struct histb_vpss_frame pass2_frame = *mapped_frame;
	dma_addr_t rfr_out = nr_iova + (nr->next & 1) * nr->frame_size;
	dma_addr_t mad_out = nr_iova + 2 * nr->frame_size +
			     (nr->next & 1) * nr->mad_size;
	int ret;

	pass1_frame.lchdr_mode = HISTB_VPSS_LCHDR_OFF;
	pass1_xform.snr = false;
	if (vpss->stt_cpu)
		memset(vpss->stt_cpu + GK6323_VPSS_STT_DB_CNT_OFF, 0, 0x320);
	histb_vpss_gk6323_build_node(vpss, &pass1_frame, output_dma,
				     output_stride, &pass1_xform,
				     0, 0, stt_iova);
	histb_vpss_gk6323_nr_configure(vpss, &pass1_frame, nr,
				       nr_iova, stt_iova, pq_state, iw, ih, true);
	ret = histb_vpss_submit(vpss);
	if (ret)
		return ret;

	histb_vpss_gk6323_pq_update_from_stt(vpss, pq_state, iw, nr, false);
	pass2_frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
	pass2_frame.input_dma = rfr_out;
	pass2_frame.input_y_offset = 0;
	pass2_frame.input_c_offset = 0;
	pass2_frame.input_stride = nr->stride;
	pass2_frame.input_c_stride = 0;
	pass2_frame.input_height_align = 1;
	pass2_frame.input_hfbc = false;
	if (vpss->stt_cpu)
		memset(vpss->stt_cpu + GK6323_VPSS_STT_DB_CNT_OFF, 0, 0x320);
	histb_vpss_gk6323_build_node(vpss, &pass2_frame, output_dma,
				     output_stride, transform, mad_out,
				     nr->mad_stride * 2, stt_iova);
	ret = histb_vpss_submit(vpss);
	if (!ret)
		histb_vpss_gk6323_pq_update_from_stt(vpss, pq_state, iw,
						     NULL, true);
	return ret;
}

int histb_vpss_gk6323_process(struct histb_vpss *vpss,
			      const struct histb_vpss_frame *frame,
			      struct histb_vpss_nr *nr,
			      const struct histb_vpss_transform *transform)
{
	struct histb_vpss_gk6323_job_spec spec;
	struct histb_media_smmu_mapping input_map = { }, output_map = { };
	struct histb_media_smmu_mapping nr_map = { }, snr_mad_map = { };
	struct histb_media_smmu_mapping stt_map = { };
	struct histb_vpss_frame mapped_frame;
	struct histb_vpss_gk6323_pq_state *pq_state =
		transform ? transform->pq_state : NULL;
	u32 rotate = transform ? transform->rotation : 0;
	bool use_snr = transform && transform->snr;
	bool use_stt = nr != NULL || use_snr;
	bool nr_mapped = false, snr_mad_mapped = false, stt_mapped = false;
	u32 output_stride, snr_mad_stride = 0;
	size_t map_output_size;
	dma_addr_t output_dma, stt_iova = 0;
	int ret;

	ret = histb_vpss_gk6323_validate_frame(vpss, frame, nr, transform, &spec);
	if (ret)
		return ret;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (spec.direct_output) {
		output_dma = frame->output_dma;
		output_stride = frame->output_stride;
		map_output_size = spec.required_output_size;
	} else {
		ret = histb_vpss_prepare_staging(vpss, frame);
		if (ret)
			goto unlock;
		output_dma = vpss->staging_dma;
		output_stride = histb_vpss_output_stride(frame);
		map_output_size = (size_t)output_stride * spec.oh * 3 / 2;
	}

	ret = histb_media_smmu_map_phys(&vpss->smmu, frame->input_dma,
					frame->input_size,
					spec.tile ? 64U : 16U, &input_map);
	if (ret)
		goto unlock;
	ret = histb_media_smmu_map_phys(&vpss->smmu, output_dma,
					map_output_size,
					frame->output_packed_ten_bit ? 64U : 16U,
					&output_map);
	if (ret)
		goto unmap_input;

	if (nr) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, nr->dma,
						histb_vpss_nr_size(nr),
						SZ_4K, &nr_map);
		if (ret)
			goto unmap_output;
		nr_mapped = true;
	} else if (use_snr) {
		ret = histb_vpss_prepare_snr_mad(vpss, spec.iw, spec.ih,
						 &snr_mad_stride);
		if (ret)
			goto unmap_output;
		ret = histb_media_smmu_map_phys(&vpss->smmu, vpss->snr_mad_dma,
						vpss->snr_mad_size,
						SZ_4K, &snr_mad_map);
		if (ret)
			goto unmap_output;
		snr_mad_mapped = true;
	}
	if (use_stt) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, vpss->stt_dma,
						GK6323_VPSS_STT_W_SIZE,
						SZ_4K, &stt_map);
		if (ret)
			goto unmap_aux;
		stt_mapped = true;
		stt_iova = stt_map.iova;
	}

	mapped_frame = *frame;
	mapped_frame.input_dma = input_map.iova;
	mapped_frame.input_height_align = spec.halign;
	output_dma = output_map.iova;

	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unmap_stt;

	if (!spec.direct_output)
		dma_sync_single_for_device(vpss->dev, vpss->staging_dma,
					   vpss->staging_size,
					   DMA_FROM_DEVICE);

	if (rotate) {
		ret = histb_vpss_gk6323_rotate(vpss, &mapped_frame,
					       output_dma, output_stride,
					       rotate);
	} else if (nr && use_snr) {
		ret = histb_vpss_gk6323_exec_tnr_snr_2pass(vpss, &mapped_frame,
							   output_dma,
							   output_stride,
							   nr, nr_map.iova,
							   stt_iova, transform,
							   spec.iw, spec.ih);
	} else {
		if (use_stt && vpss->stt_cpu)
			memset(vpss->stt_cpu + GK6323_VPSS_STT_DB_CNT_OFF, 0,
			       0x320);
		histb_vpss_gk6323_build_node(vpss, &mapped_frame, output_dma,
					     output_stride, transform,
					     snr_mad_map.iova, snr_mad_stride,
					     stt_iova);
		if (nr)
			histb_vpss_gk6323_nr_configure(vpss, &mapped_frame, nr,
						       nr_map.iova, stt_iova,
						       pq_state, spec.iw,
						       spec.ih, false);
		ret = histb_vpss_submit(vpss);
		if (!ret && use_stt)
			histb_vpss_gk6323_pq_update_from_stt(vpss, pq_state,
							     spec.iw, nr, use_snr);
	}
	if (!ret && !spec.direct_output) {
		dma_sync_single_for_cpu(vpss->dev, vpss->staging_dma,
					vpss->staging_size,
					DMA_FROM_DEVICE);
		if (frame->output_ten_bit)
			histb_vpss_unpack_p010(vpss, frame);
		else
			histb_vpss_copy_nv12(vpss, frame);
	}
	if (ret)
		histb_vpss_reset(vpss);
	pm_runtime_put_autosuspend(vpss->dev);
unmap_stt:
	if (stt_mapped)
		histb_media_smmu_unmap(&stt_map);
unmap_aux:
	if (snr_mad_mapped)
		histb_media_smmu_unmap(&snr_mad_map);
	if (nr_mapped)
		histb_media_smmu_unmap(&nr_map);
unmap_output:
	histb_media_smmu_unmap(&output_map);
unmap_input:
	histb_media_smmu_unmap(&input_map);
unlock:
	if (nr) {
		nr->valid = !ret;
		/* RFR and MAD have two slots, motion vectors and projections three. */
		nr->next = ret ? 0 : (nr->next + 1) % 6;
	}
	mutex_unlock(&vpss->lock);
	return ret;
}
