// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200 / GK6323V100C VPSS motion-compensated deinterlacer
 * (MCDI 4-strip) and IFMD film-cadence engine.
 */
#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include "histb-vpss-ifmd-alternating.h"
#include "histb-vpss-ifmd-shadow.h"
#include "histb-vpss-internal.h"

#define CREATE_TRACE_POINTS
#include "histb-vpss-trace.h"

/* Keep the GK6323 IFMD edge smoothing ratio (0x20) over the MV310 DEI table. */
#define GK6323_MCDI_DEI_CTRL	0x05002000U

struct histb_vpss_mcdi_strip {
	u32 in_off;
	u32 in_w;
	u32 crop_x;
	u32 out_off;
	u32 out_w;
};

struct histb_vpss_mcdi_bank {
	u32 offset;
	u32 slot;
	u32 pitch;
	u32 strip_off[GK6323_VPSS_MCDI_MAX_STRIPS];
	u32 strip_pitch[GK6323_VPSS_MCDI_MAX_STRIPS];
};

struct histb_vpss_mcdi {
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	u32 size;
	u32 width;
	u32 height;
	u32 stt;
	u64 ifmd_trace_stream;
	u64 ifmd_trace_job;
	struct histb_ifmd_shadow *ifmd_shadow;
	struct histb_ifmd_shadow_result ifmd_result;
	u8 head;
	bool valid;
	bool tff;
	struct histb_vpss_field history[3];
	struct histb_vpss_mcdi_bank wbc, blend, dei, mad, rgmv, blkmv, prjv, prjh;
	struct histb_vpss_mcdi_bank dicnt, blkmt, rgme_wbc;
	struct histb_vpss_mcdi_strip strips[GK6323_VPSS_MCDI_MAX_STRIPS];
	u8 nstrips;
	bool gk6323;
};

static u8
histb_vpss_gk6323_mcdi_calc_strips(u32 width,
				   struct histb_vpss_mcdi_strip strips[GK6323_VPSS_MCDI_MAX_STRIPS])
{
	u32 seams[GK6323_VPSS_MCDI_MAX_STRIPS + 1];
	u8 nstrips, s;

	if (width <= GK6323_VPSS_MCDI_SINGLE_MAX_WIDTH) {
		strips[0] = (struct histb_vpss_mcdi_strip) {
			.in_w = width,
			.out_w = width,
		};
		return 1;
	}

	/*
	 * Match factory vpss_hal_calc_split_wth (640/512/512/640 at 1920 with
	 * 64 px guard overlap per internal seam) and generalize for arbitrary
	 * widths 961..1920 so every strip stays <= 640 px with 64 B aligned
	 * horizontal offsets.
	 */
	if (width <= 1152) {
		nstrips = 2;
		seams[0] = 0;
		seams[1] = ALIGN(width / 2, GK6323_VPSS_MCDI_OVERLAP);
		seams[2] = width;
	} else if (width <= 1536) {
		nstrips = 3;
		seams[0] = 0;
		seams[1] = 512;
		seams[2] = 960;
		seams[3] = width;
	} else {
		nstrips = 4;
		seams[0] = 0;
		seams[1] = 576;
		seams[2] = 960;
		seams[3] = 1344;
		seams[4] = width;
	}

	for (s = 0; s < nstrips; s++) {
		u32 left_ov = s > 0 ? GK6323_VPSS_MCDI_OVERLAP : 0;
		u32 right_ov = (s + 1 < nstrips) ? GK6323_VPSS_MCDI_OVERLAP : 0;
		u32 in_start = seams[s] - left_ov;
		u32 in_end = seams[s + 1] + right_ov;

		strips[s] = (struct histb_vpss_mcdi_strip) {
			.in_off = in_start,
			.in_w = in_end - in_start,
			.crop_x = left_ov,
			.out_off = seams[s],
			.out_w = seams[s + 1] - seams[s],
		};
	}

	return nstrips;
}

static void histb_vpss_mcdi_reserve(struct histb_vpss_mcdi *mcdi,
				    struct histb_vpss_mcdi_bank *bank,
				    u32 pitch, u32 bytes, unsigned int slots)
{
	bank->offset = mcdi->size;
	bank->slot = ALIGN(bytes, 64);
	bank->pitch = pitch;
	mcdi->size += bank->slot * slots;
}

static void histb_vpss_mcdi_reserve_split(struct histb_vpss_mcdi *mcdi,
					  struct histb_vpss_mcdi_bank *bank,
					  const u32 strip_pitch[GK6323_VPSS_MCDI_MAX_STRIPS],
					  u32 rows, unsigned int slots)
{
	u32 off = 0;
	unsigned int s;

	bank->offset = mcdi->size;
	bank->pitch = strip_pitch[0];
	for (s = 0; s < mcdi->nstrips; s++) {
		u32 bytes = ALIGN(strip_pitch[s] * rows, 64);

		bank->strip_off[s] = off;
		bank->strip_pitch[s] = strip_pitch[s];
		off += bytes;
	}
	bank->slot = off;
	mcdi->size += bank->slot * slots;
}

void histb_vpss_mcdi_free(struct histb_vpss_mcdi *mcdi)
{
	if (!mcdi)
		return;
	dma_free_coherent(mcdi->dev, mcdi->size, mcdi->cpu, mcdi->dma);
	put_device(mcdi->dev);
	kfree(mcdi->ifmd_shadow);
	kfree(mcdi);
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_free);

static struct histb_vpss_mcdi *histb_vpss_mcdi_alloc(struct histb_vpss *vpss,
						    u32 width, u32 height)
{
	struct histb_vpss_mcdi *mcdi;
	bool gk6323 = vpss->backend->gk6323;
	u32 field_height = height / 2;

	mcdi = kzalloc(sizeof(*mcdi), GFP_KERNEL);
	if (!mcdi)
		return ERR_PTR(-ENOMEM);
	mcdi->width = width;
	mcdi->height = height;
	mcdi->gk6323 = gk6323;
	if (gk6323) {
		u32 p_dei[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_rgmv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_blkmv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_prjv[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_prjh[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_dicnt[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_blkmt[GK6323_VPSS_MCDI_MAX_STRIPS];
		u32 p_rgme[GK6323_VPSS_MCDI_MAX_STRIPS];
		unsigned int s;

		mcdi->nstrips = histb_vpss_gk6323_mcdi_calc_strips(width,
								   mcdi->strips);
		for (s = 0; s < mcdi->nstrips; s++) {
			u32 sw = mcdi->strips[s].in_w;
			u32 cells = (sw + 33) / 64;

			p_dei[s] = histb_vpss_dei_st_stride(sw);
			p_rgmv[s] = ALIGN(cells * 16, 64);
			p_blkmv[s] = ALIGN(DIV_ROUND_UP(sw, 8) * 4, 64);
			p_prjv[s] = cells * 64;
			p_prjh[s] = cells * 256;
			p_dicnt[s] = ALIGN(DIV_ROUND_UP(ALIGN(sw, 4), 8), 64);
			p_blkmt[s] = ALIGN(DIV_ROUND_UP(sw, 8) * 4, 64);
			p_rgme[s] = ALIGN(sw, 64);
		}

		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->dei, p_dei,
					      field_height, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->rgmv, p_rgmv,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->blkmv, p_blkmv,
					      (field_height + 3) / 4, 4);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->prjv, p_prjv,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->prjh, p_prjh,
					      (field_height + 5) / 8, 3);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->dicnt, p_dicnt,
					      height + 32, 2);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->blkmt, p_blkmt,
					      (field_height + 16 + 3) / 4, 2);
		histb_vpss_mcdi_reserve_split(mcdi, &mcdi->rgme_wbc, p_rgme,
					      field_height +
					      DIV_ROUND_UP(field_height, 2), 4);
	} else {
		u32 motion_width = width > 960 ? width / 2 : width;
		u32 cells = (motion_width + 33) / 64;
		u32 pitch;

		/* CV200 4-field WBC, packed 10-bit blend WBC, and MAD rings. */
		pitch = ALIGN(width, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->wbc, pitch,
					pitch * height * 3 / 2, 2);
		pitch = ALIGN(DIV_ROUND_UP(width * 10, 8), 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->blend, pitch,
					pitch * height * 3 / 2, 1);
		pitch = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->mad, pitch,
					pitch * height, 3);
		pitch = histb_vpss_dei_st_stride(width);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->dei, pitch,
					pitch * field_height, 3);
		pitch = ALIGN(cells * 16, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->rgmv, pitch,
					pitch * (field_height + 5) / 8, 3);
		pitch = ALIGN(DIV_ROUND_UP(motion_width, 8) * 4, 64);
		histb_vpss_mcdi_reserve(mcdi, &mcdi->blkmv, pitch,
					pitch * (field_height + 3) / 4, 4);
		pitch = cells * 64;
		histb_vpss_mcdi_reserve(mcdi, &mcdi->prjv, pitch,
					pitch * (field_height + 5) / 8, 3);
		pitch = cells * 256;
		histb_vpss_mcdi_reserve(mcdi, &mcdi->prjh, pitch,
					pitch * (field_height + 5) / 8, 3);
		mcdi->stt = mcdi->size;
		mcdi->size += HISTB_VPSS_STT_W_SIZE;
	}

	mcdi->cpu = dma_alloc_coherent(vpss->dev, mcdi->size, &mcdi->dma, GFP_KERNEL);
	if (!mcdi->cpu) {
		kfree(mcdi);
		return ERR_PTR(-ENOMEM);
	}
	mcdi->dev = get_device(vpss->dev);
	if (!histb_vpss_dma_valid(vpss, mcdi->dma, mcdi->size)) {
		histb_vpss_mcdi_free(mcdi);
		return ERR_PTR(-ERANGE);
	}
	return mcdi;
}

static void histb_vpss_mcdi_write(struct histb_vpss *vpss,
				  const struct histb_vpss_mcdi *mcdi, u32 reg,
				  const struct histb_vpss_mcdi_bank *bank, unsigned int slot)
{
	histb_vpss_node_write(vpss, reg, lower_32_bits(mcdi->dma + bank->offset + slot * bank->slot));
}

static void histb_vpss_mcdi_motion(struct histb_vpss *vpss,
				   const struct histb_vpss_mcdi *mcdi)
{
	u32 h = mcdi->head, h3 = h % 3, next3 = (h + 1) % 3, write3 = (h + 2) % 3;
	u32 rg = mcdi->rgmv.pitch, blk = mcdi->blkmv.pitch;
	u32 prj = mcdi->prjh.pitch << 16 | mcdi->prjv.pitch;
	u32 pitch = mcdi->blend.pitch, chroma = pitch * mcdi->height;
	dma_addr_t blend = mcdi->dma + mcdi->blend.offset;
	dma_addr_t ree = blend + (h & 1) * pitch, cue = blend + ((h + 1) & 1) * pitch;

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_CUR_ADDR, &mcdi->rgmv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX1_ADDR, &mcdi->rgmv, next3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX2_ADDR, &mcdi->rgmv, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMV_STRIDE, rg << 16 | rg);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMVNX2_STRIDE, rg);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_REF_ADDR, &mcdi->blkmv, h & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_CUR_ADDR, &mcdi->blkmv, (h + 1) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX1_ADDR, &mcdi->blkmv, (h + 2) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX2_ADDR, &mcdi->blkmv, (h + 3) & 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMV_STRIDE, blk << 16 | blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX1_STRIDE, blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX2_STRIDE, blk);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_CUR_ADDR, &mcdi->prjv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_CUR_ADDR, &mcdi->prjh, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_NX2_ADDR, &mcdi->prjv, write3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_NX2_ADDR, &mcdi->prjh, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJCUR_STRIDE, prj);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJNX2_STRIDE, prj);

	histb_vpss_node_write(vpss, HISTB_VPSS_REE_Y_ADDR, lower_32_bits(ree));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_C_ADDR, lower_32_bits(ree + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_Y_ADDR, lower_32_bits(cue));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_C_ADDR, lower_32_bits(cue + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_STRIDE, pitch << 16 | pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_STRIDE, pitch << 16 | pitch);
}

static dma_addr_t histb_vpss_mcdi_wbc(const struct histb_vpss_mcdi *mcdi, unsigned int i)
{
	i &= 3;
	return mcdi->dma + mcdi->wbc.offset + i / 2 * mcdi->wbc.slot + (i & 1) * mcdi->wbc.pitch;
}

static void histb_vpss_mcdi_node(struct histb_vpss *vpss, const struct histb_vpss_mcdi *mcdi,
				 const struct histb_vpss_dei_frame *dei,
				 const struct histb_vpss_field *field,
				 dma_addr_t output, bool prime)
{
	static const u32 ctrl_regs[] = {
		HISTB_VPSS_DEI_REF_CTRL, HISTB_VPSS_DEI_CUR_CTRL,
		HISTB_VPSS_DEI_NXT1_CTRL, HISTB_VPSS_DEI_NXT2_CTRL,
	};
	struct histb_vpss_frame frame = {
		.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR,
		.input_dma = field->addr,
		.input_stride = dei->stride,
		.input_height_align = 1,
		.width = mcdi->width,
		.height = mcdi->height,
	};
	u32 h = mcdi->head, pitch = mcdi->wbc.pitch;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_DEI_EN |
		   HISTB_VPSS_CTRL_PROT_NONSECURE | HISTB_VPSS_CTRL_RFR_EN |
		   HISTB_VPSS_CTRL_BFIELD | HISTB_VPSS_CTRL_IGBM_EN |
		   HISTB_VPSS_CTRL_IFMD_EN | HISTB_VPSS_CTRL_MCDI_EN;
	u32 die, chroma = pitch * mcdi->height;
	dma_addr_t in = field->addr + (field->bottom ? dei->stride : 0);
	dma_addr_t write = histb_vpss_mcdi_wbc(mcdi, h + 3);

	if (mcdi->width > 960)
		ctrl |= HISTB_VPSS_CTRL_MEDS_EN;
	if (!dei->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (field->bottom)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;

	/*
	 * The BSP startup blits NEXT2 before reading the four fields. Our
	 * CAPTURE buffers are already linear, so use the original address.
	 */
	histb_vpss_build_node(vpss, &frame, output, dei->output_stride, true, NULL);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (mcdi->height - 1) << 16 | (mcdi->width - 1));
	die = histb_vpss_node_read(vpss, HISTB_VPSS_DIECTRL);
	die &= ~(HISTB_VPSS_DIE_L_MODE | HISTB_VPSS_DIE_C_MODE |
		 HISTB_VPSS_DIE_OUT_SEL_L | HISTB_VPSS_DIE_OUT_SEL_C);
	histb_vpss_node_write(vpss, HISTB_VPSS_DIECTRL,
			      die | FIELD_PREP(HISTB_VPSS_DIE_L_MODE, 1) |
			      FIELD_PREP(HISTB_VPSS_DIE_C_MODE, 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_DEI_PARAM_BASE));

	for (unsigned int i = 0; i < ARRAY_SIZE(ctrl_regs); i++) {
		bool raw = i == 3 || (prime && !h);
		u32 reg = ctrl_regs[i], stride = raw ? dei->stride : pitch;
		unsigned int slot = h + i;

		/*
		 * Cold start: [new,new,new,new], [old,old,old,new],
		 * then [old,old,prev,new]; the normal ring takes over next.
		 */
		if (prime && ((h == 1 && i < 3) || (h == 2 && i < 2)))
			slot = 3;
		histb_vpss_dei_field(vpss, reg, reg + 4, reg + 8, reg + 12,
				     raw ? in : histb_vpss_mcdi_wbc(mcdi, slot),
				     stride, stride * mcdi->height);
	}

	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(write));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR, lower_32_bits(write + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, pitch << 16 | pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_RD_ADDR, &mcdi->dei, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_WR_ADDR, &mcdi->dei, (h + 1) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, mcdi->dei.pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_R_ADDR, &mcdi->mad, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_SNR_MAD_R_ADDR, &mcdi->mad, (h + 1) % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_W_ADDR, &mcdi->mad, (h + 2) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, mcdi->mad.pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(mcdi->dma + mcdi->stt));

	histb_vpss_mcdi_motion(vpss, mcdi);
	histb_vpss_config_dei_port(vpss, mcdi->width, mcdi->height, mcdi->width, mcdi->height);
}

static dma_addr_t histb_vpss_mcdi_strip_iova(dma_addr_t base,
					     const struct histb_vpss_mcdi_bank *bank,
					     unsigned int slot,
					     unsigned int strip)
{
	return base + bank->offset + slot * bank->slot + bank->strip_off[strip];
}

static void histb_vpss_gk6323_mcdi_node(struct histb_vpss *vpss,
					const struct histb_vpss_mcdi *mcdi,
					dma_addr_t mcdi_iova,
					const struct histb_vpss_dei_frame *dei,
					const dma_addr_t f_base[4],
					const dma_addr_t f_iova[4],
					dma_addr_t out_iova, u32 dei_ctrl)
{
	u32 h = mcdi->height, fh = h / 2;
	u32 stride = dei->stride, fstride = stride * 2;
	u32 chroma_off = stride * h;
	u32 blk_h = (fh + 3) / 4;
	u32 rg_h = (fh + 5) / 8;
	u32 head = mcdi->head;
	u32 h2 = head & 1, h3 = head % 3, n3 = (head + 1) % 3, w3 = (head + 2) % 3;
	u32 h4 = head & 3;
	u32 ctrl, cf_rmode;
	bool split = mcdi->nstrips > 1;
	unsigned int s, i;

	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN |
	       HISTB_VPSS_CTRL_IGBM_EN | HISTB_VPSS_CTRL_IFMD_EN |
	       GK6323_VPSS_CTRL_MCDI_EN | GK6323_VPSS_CTRL_RGME_EN;
	if (!dei->top_field_first)
		ctrl |= BIT(29);
	cf_rmode = dei->bottom_field ? 3U : 2U;

	for (s = 0; s < mcdi->nstrips; s++) {
		const struct histb_vpss_mcdi_strip *st = &mcdi->strips[s];
		dma_addr_t node_dma = histb_vpss_node_slot_dma(vpss, s);
		dma_addr_t next_dma = (s + 1 < mcdi->nstrips) ?
			histb_vpss_node_slot_dma(vpss, s + 1) : 0;
		u32 sw = st->in_w;
		u32 cells = (sw + 33) / 64;
		u32 st_w = (sw + 2) / 4;
		u32 dicnt_w = (sw + 2) / 4;
		u32 blk_w = (sw + 7) / 8;
		dma_addr_t rgme_r, rgme_w;
		u32 rgme_stride;

		memset(histb_vpss_node_slot(vpss, s), 0, HISTB_VPSS_NODE_SIZE);
		histb_vpss_gk6323_load_dei_pq(vpss, s);
		/* Full MCDI enables IFMD and writes statistics for each strip. */
		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_ifmd_pq); i++)
			histb_vpss_node_slot_write(vpss, s,
						   GK6323_VPSS_IFMD_PARAM_BASE + i * 4,
						   histb_vpss_gk6323_ifmd_pq[i]);
		/* Full 4-field MCDI (ma_only=0, die_l_mode=1, die_c_mode=1), or active IFMD DEI word. */
		histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_DEI_PARAM_BASE,
					   dei_ctrl);

		histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_CTRL, ctrl);
		if (split) {
			histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_CTRL3,
						   HISTB_VPSS_CTRL3_VHD0_CROP_EN);
			histb_vpss_node_slot_write(vpss, s,
						   GK6323_VPSS_VHD0_CROP_POS,
						   st->crop_x);
			histb_vpss_node_slot_write(vpss, s,
						   GK6323_VPSS_VHD0_CROP_SIZE,
						   ((h - 1) << 16) |
						   (st->out_w - 1));
		}
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_HDR_CFG_ADDR,
					   lower_32_bits(node_dma +
							 GK6323_VPSS_HDR_PARAM_BASE));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCH_BYPASS, 0);
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCH_BYPASS,
					   GK6323_VPSS_WCH_STT_BYPASS);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CHN_CFG,
					   GK6323_VPSS_MAC_CFG_DEFAULT);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_STT_ADDR,
					   lower_32_bits(vpss->stt_dma +
							 s *
							 GK6323_VPSS_STT_NODE_STRIDE));

		/*
		 * CF = NX2 (uses RCH_CF HOR_OFF), P1 = NX1, P2 = CUR, P3 = REF
		 * (RCHN 1..3 have no HOR_OFF; shift linear NV12 Y/C bases by
		 * st->in_off bytes, which is always 64-byte aligned).
		 */
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_CTRL,
					   BIT(31) | BIT(27) | BIT(26) |
					   (cf_rmode << 23));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_SIZE,
					   ((h - 1) << 16) | (sw - 1));
		if (st->in_off)
			histb_vpss_node_slot_write(vpss, s,
						   MV310_VPSS_CF_CTRL +
						   GK6323_VPSS_RCH_HV_OFF,
						   st->in_off);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_Y,
					   lower_32_bits(f_base[3]));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_C,
					   lower_32_bits(f_base[3] + chroma_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_CF_STRIDE,
					   (stride << 16) | stride);

		/*
		 * Match ref802 vpss_hal_set_node (0x82cd34..0x82ce58) ->
		 * 0x822268..0x82227c -> vpss_mac_set_rchn_cfg (0x822568):
		 * P1/P2/P3 (0x5108/0x5188/0x5208) take full woven frame height
		 * (h - 1) with LM_RMODE = 0 and fstride = 2 * stride; DEI
		 * consumes one field (fh lines), whereas RCHN_RGME (0x5288)
		 * below takes field height (fh - 1).
		 */
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_Y,
					   lower_32_bits(f_iova[2] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_C,
					   lower_32_bits(f_iova[2] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P1_STRIDE,
					   (fstride << 16) | fstride);

		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_Y,
					   lower_32_bits(f_iova[1] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_C,
					   lower_32_bits(f_iova[1] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P2_STRIDE,
					   (fstride << 16) | fstride);

		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_CTRL, BIT(31));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_CTRL + 0x08,
					   ((h - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_Y,
					   lower_32_bits(f_iova[0] + st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_C,
					   lower_32_bits(f_iova[0] + chroma_off +
							 st->in_off));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_P3_STRIDE,
					   (fstride << 16) | fstride);

		/*
		 * RCHN[4] (REE) / WCHN[2] (CUE): 4-slot SP420 temporal blend
		 * ring (matches ref802 vpss_blend_init / vpss_wbc_init_frame
		 * 0x80ad9c..0x80ada8: distinct Y and C planes separated by
		 * strip_pitch * fh).
		 */
		rgme_r = histb_vpss_mcdi_strip_iova(mcdi_iova, &mcdi->rgme_wbc,
						    h4, s);
		rgme_w = histb_vpss_mcdi_strip_iova(mcdi_iova, &mcdi->rgme_wbc,
						    (h4 + 1) & 3, s);
		rgme_stride = (mcdi->rgme_wbc.strip_pitch[s] << 16) |
			      mcdi->rgme_wbc.strip_pitch[s];

		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x00,
					   BIT(31));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x08,
					   ((fh - 1) << 16) | (sw - 1));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x14,
					   lower_32_bits(rgme_r));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x1c,
					   lower_32_bits(rgme_r +
							 mcdi->rgme_wbc.strip_pitch[s] * fh));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_RCHN_RGME + 0x48,
					   rgme_stride);

		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x00,
					   BIT(31));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x0c,
					   lower_32_bits(rgme_w));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x14,
					   lower_32_bits(rgme_w +
							 mcdi->rgme_wbc.strip_pitch[s] * fh));
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x18,
					   rgme_stride);
		histb_vpss_node_slot_write(vpss, s, GK6323_VPSS_WCHN_RGME + 0x30,
					   ((fh - 1) << 16) | (sw - 1));

		/*
		 * Solo RCHN[6] / WCHN[4]: DEI ST motion history (3 slots, T-2 lag).
		 * Matches ref802 vpss_sttinfo_die_get_info/vpss_hal_set_dei_cfg/
		 * vpss_info_cfg_dei_st: RCHN[6] reads ppre (h3) and WCHN[4] writes
		 * cur (w3 = (head + 2) % 3), matching histb_vpss_gk6323_dei_owned().
		 */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 6,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dei,
									  h3, s),
					       st_w, fh,
					       mcdi->dei.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 4,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dei,
									  w3, s),
					       st_w, fh,
					       mcdi->dei.strip_pitch[s]);

		/* Solo RCHN[7] / WCHN[5]: DICNT (2 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 7,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dicnt,
									  h2, s),
					       dicnt_w, fh,
					       mcdi->dicnt.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 5,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->dicnt,
									  h2 ^ 1, s),
					       dicnt_w, fh,
					       mcdi->dicnt.strip_pitch[s]);

		/* Solo RCHN[8] / WCHN[6]: BLKMT (2 slots). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 8,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmt,
									  h2, s),
					       blk_w, blk_h,
					       mcdi->blkmt.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 6,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmt,
									  h2 ^ 1, s),
					       blk_w, blk_h,
					       mcdi->blkmt.strip_pitch[s]);

		/*
		 * Solo RCHN[9,10] / WCHN[7]: BLKMV (4 slots).
		 * Matches ref802 vpss_info_cfg_blkmv (0x824734..0x82481c):
		 * RCHN[9] reads T-1 ((h4 + 1) & 3), RCHN[10] reads T-2 (h4),
		 * WCHN[7] writes T ((h4 + 2) & 3).
		 */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 9,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  (h4 + 1) & 3,
									  s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 10,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  h4, s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 7,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->blkmv,
									  (h4 + 2) & 3,
									  s),
					       blk_w, blk_h,
					       mcdi->blkmv.strip_pitch[s]);

		/*
		 * Solo RCHN[11,12] / WCHN[8]: RGMV (3 slots).
		 * Matches ref802 vpss_info_cfg_rgmv (0x824a8c..0x824b7c):
		 * RCHN[11] reads T-1 (n3), RCHN[12] reads T-2 (h3),
		 * WCHN[8] writes T (w3).
		 */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 11,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  n3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 12,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  h3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 8,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->rgmv,
									  w3, s),
					       cells, rg_h,
					       mcdi->rgmv.strip_pitch[s]);

		/* Solo RCHN[13] / WCHN[9]: PRJH (3 slots, width = cells << 7). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 13,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjh,
									  h3, s),
					       cells << 7, rg_h,
					       mcdi->prjh.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 9,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjh,
									  w3, s),
					       cells << 7, rg_h,
					       mcdi->prjh.strip_pitch[s]);

		/* Solo RCHN[14] / WCHN[10]: PRJV (3 slots, width = cells << 4). */
		histb_vpss_gk6323_solo_rchn_at(vpss, s, 14,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjv,
									  h3, s),
					       cells << 4, rg_h,
					       mcdi->prjv.strip_pitch[s]);
		histb_vpss_gk6323_solo_wchn_at(vpss, s, 10,
					       histb_vpss_mcdi_strip_iova(mcdi_iova,
									  &mcdi->prjv,
									  w3, s),
					       cells << 4, rg_h,
					       mcdi->prjv.strip_pitch[s]);

		/* OUT0: full progressive NV12 strip stitched via WCH_OUT0 HOR_OFF. */
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_CTRL, BIT(31));
		if (st->out_off)
			histb_vpss_node_slot_write(vpss, s,
						   MV310_VPSS_OUT_CTRL +
						   GK6323_VPSS_WCH_HV_OFF,
						   st->out_off);
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_SIZE,
					   ((h - 1) << 16) | (st->out_w - 1));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_Y,
					   lower_32_bits(out_iova));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_C,
					   lower_32_bits(out_iova +
							 dei->output_stride * h));
		histb_vpss_node_slot_write(vpss, s, MV310_VPSS_OUT_STRIDE,
					   (dei->output_stride << 16) |
					   dei->output_stride);

		if (split) {
			histb_vpss_node_slot_write(vpss, s, MV310_VPSS_NODE_ID,
						   GK6323_VPSS_SPLIT_NODE_ID_BASE +
						   s);
			histb_vpss_node_slot_write(vpss, s, HISTB_VPSS_NEXT,
						   lower_32_bits(next_dma));
		}
	}
}

#define HISTB_VPSS_IFMD_TRACE_SLOTS (GK6323_VPSS_MCDI_MAX_STRIPS + 1)

static_assert(HISTB_VPSS_IFMD_TRACE_SLOTS * GK6323_VPSS_STT_NODE_STRIDE <=
	      GK6323_VPSS_STT_W_SIZE);

static void histb_vpss_ifmd_read_wbc(const struct histb_vpss *vpss, unsigned int slot,
				    u32 words[HISTB_VPSS_IFMD_WBC_WORDS])
{
	const __le32 *wbc = vpss->stt_cpu + slot * GK6323_VPSS_STT_NODE_STRIDE;

	words[0] = le32_to_cpu(READ_ONCE(wbc[0x2300 / sizeof(*wbc)]));
	wbc += 0x2344 / sizeof(*wbc);
	for (unsigned int i = 1; i < HISTB_VPSS_IFMD_WBC_WORDS; i++)
		words[i] = le32_to_cpu(READ_ONCE(wbc[i - 1]));
}

static void histb_vpss_ifmd_trace_stats(struct histb_vpss *vpss,
				       const struct histb_vpss_mcdi *mcdi, u64 job,
				       u32 before[][HISTB_VPSS_IFMD_WBC_WORDS])
{
	const struct histb_vpss_mcdi_strip guard = {};
	u32 words[HISTB_VPSS_IFMD_WBC_WORDS];

	/* Read writeback only after the successful hardware completion. */
	dma_rmb();
	for (unsigned int s = 0; s < HISTB_VPSS_IFMD_TRACE_SLOTS; s++) {
		const struct histb_vpss_mcdi_strip *strip = &guard;
		u32 ctrl = 0, dei = 0;
		u16 changed = 0;

		if (s < mcdi->nstrips) {
			const __le32 *node = histb_vpss_node_slot(vpss, s);

			strip = &mcdi->strips[s];
			ctrl = le32_to_cpu(node[HISTB_VPSS_CTRL / sizeof(*node)]);
			dei = le32_to_cpu(node[HISTB_VPSS_DEI_PARAM_BASE / sizeof(*node)]);
		}
		histb_vpss_ifmd_read_wbc(vpss, s, words);
		for (unsigned int i = 0; i < HISTB_VPSS_IFMD_WBC_WORDS; i++) {
			if (words[i] != before[s][i])
				changed |= BIT(i);
		}
		trace_histb_vpss_ifmd_wbc(mcdi->ifmd_trace_stream, job, s,
					 strip->in_off, strip->in_w, strip->crop_x,
					 strip->out_off, strip->out_w, ctrl, dei,
					 changed, words);
	}
}

static atomic64_t histb_vpss_ifmd_streams = ATOMIC64_INIT(0);

static void histb_vpss_ifmd_read_sample(const struct histb_vpss *vpss,
				       unsigned int nstrips,
				       struct histb_ifmd_sample *sample)
{
	bool split = nstrips > 1;
	unsigned int records = split ? nstrips : 1;
	unsigned int s, i;

	memset(sample, 0, sizeof(*sample));
	for (s = 0; s < records; s++) {
		const __le32 *wbc = vpss->stt_cpu + s * GK6323_VPSS_STT_NODE_STRIDE;

		for (i = 0; i < ARRAY_SIZE(ifmd22_cadence_offsets); i++) {
			u16 offset = ifmd22_cadence_offsets[i];
			u32 val;

			if (!offset)
				continue;
			val = le32_to_cpu(READ_ONCE(wbc[offset / 4]));
			sample->cadence[i] += split ? (val << 3) / 10 : val;
		}
		for (i = 0; i < ARRAY_SIZE(sample->order); i++) {
			u32 val = le32_to_cpu(READ_ONCE(wbc[0x2394 / 4 + i]));

			sample->order[i] += split ? (val << 3) / 10 : val;
		}
		for (i = 0; i < ARRAY_SIZE(sample->regions); i++) {
			u32 val = le32_to_cpu(READ_ONCE(wbc[0x2304 / 4 + i]));

			sample->regions[i] += split ? (val << 3) / 10 : val;
		}
	}
}

static bool histb_vpss_ifmd_consecutive(const struct histb_vpss_field fields[4])
{
	for (unsigned int i = 1; i < 4; i++) {
		if (fields[i].timestamp <= fields[i - 1].timestamp ||
		    fields[i].timestamp - fields[i - 1].timestamp != 1)
			return false;
	}
	return true;
}

static bool histb_vpss_ifmd_prepare(struct histb_vpss *vpss,
				    struct histb_vpss_mcdi *mcdi,
				    const struct histb_vpss_dei_frame *frame,
				    const struct histb_vpss_field fields[4],
				    bool supported, bool prime,
				    enum histb_vpss_mcdi_pass pass)
{
	const struct histb_vpss_field *current_field = &fields[1];
	struct histb_ifmd_shadow_result *result = &mcdi->ifmd_result;

	lockdep_assert_held(&vpss->lock);
	/*
	 * CAPTURE already consumed the preceding field's statistics. Replay
	 * the same control word with real NX2 without stepping IFMD twice.
	 */
	if (supported && !prime && pass == HISTB_VPSS_MCDI_REPLAY &&
	    result->status == HISTB_IFMD_SHADOW_DECISION)
		return true;

	memset(result, 0, sizeof(*result));
	result->candidate = GK6323_MCDI_DEI_CTRL;

	if (!supported) {
		result->status = HISTB_IFMD_SHADOW_UNSUPPORTED;
	} else if (prime) {
		result->status = HISTB_IFMD_SHADOW_PRIME;
	} else if (frame->bottom_field != current_field->bottom ||
		   !histb_vpss_ifmd_consecutive(fields)) {
		result->status = HISTB_IFMD_SHADOW_BAD_WINDOW;
	} else {
		if (!mcdi->ifmd_shadow)
			mcdi->ifmd_shadow = kzalloc(sizeof(*mcdi->ifmd_shadow), GFP_KERNEL);
		if (mcdi->ifmd_shadow) {
			histb_ifmd_shadow_prepare(mcdi->ifmd_shadow, GK6323_MCDI_DEI_CTRL,
						  current_field->timestamp,
						  current_field->bottom,
						  frame->top_field_first,
						  frame->width, frame->height,
						  result);
			return pass != HISTB_VPSS_MCDI_CAPTURE;
		}
		result->status = HISTB_IFMD_SHADOW_NO_MEMORY;
	}

	if (mcdi->ifmd_shadow)
		mcdi->ifmd_shadow->previous_valid = false;
	return false;
}

static void histb_vpss_ifmd_finish(struct histb_vpss *vpss,
				   struct histb_vpss_mcdi *mcdi,
				   const struct histb_vpss_dei_frame *frame,
				   const struct histb_vpss_field fields[4],
				   const struct histb_ifmd_sample *before,
				   u64 job, bool supported, bool valid_window,
				   int ret, bool emit_trace)
{
	const struct histb_vpss_field *current_field = &fields[1];
	struct histb_ifmd_shadow_result *result = &mcdi->ifmd_result;
	struct histb_ifmd_sample after;

	lockdep_assert_held(&vpss->lock);
	result->actual = histb_vpss_node_read(vpss, HISTB_VPSS_DEI_PARAM_BASE);
	if (supported && ret) {
		result->status = HISTB_IFMD_SHADOW_FAILED;
		result->candidate = result->actual;
		memset(result->decision, 0, sizeof(result->decision));
		if (mcdi->ifmd_shadow) {
			mcdi->ifmd_shadow->previous_valid = false;
			ifmd_pipeline_init(&mcdi->ifmd_shadow->pipeline);
			memset(&mcdi->ifmd_shadow->shared, 0,
			       sizeof(mcdi->ifmd_shadow->shared));
		}
	} else if (valid_window) {
		dma_rmb();
		histb_vpss_ifmd_read_sample(vpss, mcdi->nstrips, &after);
		histb_ifmd_shadow_commit(mcdi->ifmd_shadow, before, &after,
					 current_field->timestamp,
					 current_field->bottom,
					 frame->top_field_first, result);
	}
	if (emit_trace)
		trace_histb_vpss_ifmd_shadow(mcdi->ifmd_trace_stream, job,
					     current_field->timestamp,
					     frame->width, frame->height,
					     current_field->bottom, result);
}

static int histb_vpss_gk6323_mcdi_run(struct histb_vpss *vpss,
				      struct histb_vpss_mcdi *mcdi,
				      const struct histb_vpss_dei_frame *frame,
				      const struct histb_vpss_field fields[4],
				      dma_addr_t output, bool prime,
				      enum histb_vpss_mcdi_pass pass)
{
	struct histb_media_smmu_mapping fmaps[4] = {};
	struct histb_media_smmu_mapping out_map = {}, mcdi_map = {};
	dma_addr_t f_base[4], f_iova[4];
	u32 stride = frame->stride;
	u32 height = frame->height * 2;
	size_t frame_bytes = (size_t)stride * height * 3 / 2;
	size_t out_bytes = (size_t)frame->output_stride * height * 3 / 2;
	u32 before[HISTB_VPSS_IFMD_TRACE_SLOTS][HISTB_VPSS_IFMD_WBC_WORDS];
	struct histb_ifmd_sample shadow_before;
	bool trace_wbc = trace_histb_vpss_ifmd_wbc_enabled();
	bool trace_job = trace_histb_vpss_ifmd_job_enabled();
	bool trace_shadow = trace_histb_vpss_ifmd_shadow_enabled();
	bool active = READ_ONCE(histb_vpss_ifmd_active);
	bool run_ifmd = trace_shadow || active;
	bool shadow_supported = frame->width <= GK6323_VPSS_MCDI_MAX_WIDTH &&
				frame->height <= 544;
	bool ifmd_valid_window = false;
	u64 job = 0;
	unsigned int i, mapped = 0;
	int ret;

	for (i = 0; i < 4; i++) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, fields[i].addr, frame_bytes,
						HISTB_VPSS_CV200_DMA_ALIGN,
						&fmaps[i]);
		if (ret)
			goto unmap;
		f_base[i] = fmaps[i].iova;
		f_iova[i] = fmaps[i].iova + (fields[i].bottom ? stride : 0);
		mapped++;
	}
	ret = histb_media_smmu_map_phys(&vpss->smmu, output, out_bytes,
					HISTB_VPSS_CV200_DMA_ALIGN, &out_map);
	if (ret)
		goto unmap;
	ret = histb_media_smmu_map_phys(&vpss->smmu, mcdi->dma, mcdi->size,
					SZ_4K, &mcdi_map);
	if (ret)
		goto unmap_out;

	ifmd_valid_window = histb_vpss_ifmd_prepare(vpss, mcdi, frame, fields,
						    run_ifmd && shadow_supported,
						    prime, pass);
	histb_vpss_gk6323_mcdi_node(vpss, mcdi, mcdi_map.iova, frame,
				    f_base, f_iova, out_map.iova,
				    active ? mcdi->ifmd_result.candidate : GK6323_MCDI_DEI_CTRL);
	if (trace_wbc || trace_job || trace_shadow ||
	    (pass != HISTB_VPSS_MCDI_DIRECT && trace_histb_vpss_ifmd_alternate_enabled())) {
		if (!mcdi->ifmd_trace_stream)
			mcdi->ifmd_trace_stream = atomic64_inc_return(&histb_vpss_ifmd_streams);
		job = mcdi->ifmd_trace_job++;
	}
	if ((trace_wbc || ifmd_valid_window) && vpss->stt_cpu) {
		/*
		 * Pre-poison each strip's IFMD STT region (0x2300..0x239f) so
		 * static scenes that write identical zero/constant counters on
		 * back-to-back fields still register as fresh hardware writeback.
		 */
		for (i = 0; i < mcdi->nstrips; i++)
			memset(vpss->stt_cpu + i * GK6323_VPSS_STT_NODE_STRIDE +
			       0x2300, 0xff, 0xa0);
		dma_wmb();
	}
	if (trace_wbc) {
		dma_rmb();
		for (i = 0; i < HISTB_VPSS_IFMD_TRACE_SLOTS; i++)
			histb_vpss_ifmd_read_wbc(vpss, i, before[i]);
	}
	if (ifmd_valid_window) {
		dma_rmb();
		histb_vpss_ifmd_read_sample(vpss, mcdi->nstrips, &shadow_before);
	}
	ret = histb_vpss_submit(vpss);
	if (trace_job)
		trace_histb_vpss_ifmd_job(mcdi->ifmd_trace_stream, job, fields[1].timestamp,
					 frame->width, height, mcdi->nstrips,
					 frame->top_field_first, frame->bottom_field, prime,
					 ret, vpss->irq_state);
	if (trace_wbc && !ret)
		histb_vpss_ifmd_trace_stats(vpss, mcdi, job, before);
	if (run_ifmd)
		histb_vpss_ifmd_finish(vpss, mcdi, frame, fields, &shadow_before,
				       job, shadow_supported, ifmd_valid_window,
				       ret, trace_shadow);
	if (ret)
		histb_vpss_reset(vpss);
	else if (pass != HISTB_VPSS_MCDI_CAPTURE)
		mcdi->head = (mcdi->head + 1) % 12;

	histb_media_smmu_unmap(&mcdi_map);
unmap_out:
	histb_media_smmu_unmap(&out_map);
unmap:
	while (mapped--)
		histb_media_smmu_unmap(&fmaps[mapped]);
	return ret;
}

static bool histb_vpss_field_equal(const struct histb_vpss_field *a, const struct histb_vpss_field *b)
{
	return a->addr == b->addr && a->timestamp == b->timestamp && a->bottom == b->bottom;
}

int histb_vpss_mcdi_process_job(struct histb_vpss *vpss, struct histb_vpss_mcdi **state,
				       const struct histb_vpss_dei_frame *frame,
				       const struct histb_vpss_field fields[4], dma_addr_t output,
				       enum histb_vpss_mcdi_pass pass)
{
	struct histb_vpss_mcdi *mcdi = *state;
	u32 width = frame->width, height = frame->height * 2;
	size_t frame_bytes = (size_t)frame->stride * height * 3 / 2;
	bool prime;
	int ret;

	if (!vpss || vpss->backend->mv310)
		return -EOPNOTSUPP;
	if (vpss->backend->gk6323 &&
	    (frame->ten_bit || width > GK6323_VPSS_MCDI_MAX_WIDTH))
		return -EOPNOTSUPP;
	if (width < HISTB_VPSS_CV200_MIN_DIM || height < HISTB_VPSS_CV200_MIN_DIM ||
	    width > HISTB_VPSS_DEI_MAX_WIDTH || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    !IS_ALIGNED(width | height, 4) || !IS_ALIGNED(frame->stride | frame->output_stride, 64) ||
	    frame->stride < width || frame->output_stride < width ||
	    frame->stride > (vpss->backend->gk6323 ? U16_MAX / 2 : U16_MAX) ||
	    frame->output_stride > U16_MAX ||
	    fields[0].bottom == fields[1].bottom ||
	    fields[2].bottom == fields[1].bottom || fields[3].bottom != fields[1].bottom)
		return -EINVAL;
	if (!output || !histb_vpss_dma_valid(vpss, output, (size_t)frame->output_stride * height * 3 / 2))
		return -ERANGE;
	for (unsigned int i = 0; i < 4; i++) {
		if (!fields[i].addr ||
		    !histb_vpss_dma_valid(vpss, fields[i].addr, frame_bytes))
			return -ERANGE;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		mutex_unlock(&vpss->lock);
		return -EBUSY;
	}
	if (!mcdi || mcdi->width != width || mcdi->height != height) {
		histb_vpss_mcdi_free(mcdi);
		*state = NULL;
		mcdi = histb_vpss_mcdi_alloc(vpss, width, height);
		if (IS_ERR(mcdi)) {
			mutex_unlock(&vpss->lock);
			return PTR_ERR(mcdi);
		}
		*state = mcdi;
	}
	prime = pass == HISTB_VPSS_MCDI_PRIME || !mcdi->valid ||
		mcdi->tff != frame->top_field_first ||
		histb_vpss_field_equal(&fields[0], &fields[1]);
	if (!prime && pass != HISTB_VPSS_MCDI_DIRECT) {
		prime = !histb_vpss_alternate_overlap(mcdi->history, fields);
	} else if (!prime) {
		bool step1 = true;
		bool step2 = vpss->backend->gk6323 &&
			     fields[0].timestamp != 0 &&
			     fields[0].addr != fields[2].addr &&
			     fields[1].timestamp == fields[0].timestamp + 1 &&
			     fields[2].timestamp == fields[1].timestamp + 1 &&
			     fields[0].timestamp == mcdi->history[1].timestamp &&
			     fields[1].timestamp == mcdi->history[2].timestamp &&
			     fields[0].bottom == mcdi->history[1].bottom &&
			     fields[1].bottom == mcdi->history[2].bottom;

		for (unsigned int i = 0; i < ARRAY_SIZE(mcdi->history); i++) {
			if (!histb_vpss_field_equal(&mcdi->history[i], &fields[i])) {
				step1 = false;
				break;
			}
		}
		prime = !step1 && !step2;
	}
	if (prime) {
		if (pass != HISTB_VPSS_MCDI_DIRECT)
			pass = HISTB_VPSS_MCDI_PRIME;
		memset(mcdi->cpu, 0, mcdi->size);
		mcdi->head = 0;
	}
	ret = histb_vpss_job_get(vpss);
	if (ret < 0)
		goto unlock;

	if (vpss->backend->gk6323) {
		ret = histb_vpss_gk6323_mcdi_run(vpss, mcdi, frame, fields,
						 output, prime, pass);
		if (ret)
			goto put;
	} else {
		/* VHD0 trails each field by two. Prime with CUR and NEXT1 so
		 * that ingesting NEXT2 writes CUR to the user's destination,
		 * including the first output.
		 */
		for (unsigned int i = prime ? 1 : 3; i < 4; i++) {
			histb_vpss_mcdi_node(vpss, mcdi, frame, &fields[i],
					     output, prime);
			ret = histb_vpss_submit(vpss);
			if (ret) {
				histb_vpss_reset(vpss);
				goto put;
			}
			/* The scratch rings contain two, three and four slots. */
			mcdi->head = (mcdi->head + 1) % 12;
		}
	}
	if (pass != HISTB_VPSS_MCDI_CAPTURE) {
		memcpy(mcdi->history, fields + 1, sizeof(mcdi->history));
		mcdi->tff = frame->top_field_first;
	}
put:
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mcdi->valid = !ret;
	mutex_unlock(&vpss->lock);
	return ret;
}

int histb_vpss_mcdi_process(struct histb_vpss *vpss, struct histb_vpss_mcdi **state,
			    const struct histb_vpss_dei_frame *frame,
			    const struct histb_vpss_field fields[4], dma_addr_t output)
{
	return histb_vpss_mcdi_process_job(vpss, state, frame, fields, output,
					   HISTB_VPSS_MCDI_DIRECT);
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_process);

u64 histb_vpss_mcdi_trace_stream(const struct histb_vpss_mcdi *mcdi)
{
	return mcdi ? mcdi->ifmd_trace_stream : 0;
}
