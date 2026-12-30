// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VPSS PQ, TNR/SNR/DB/DM tables and STT feedback.
 */
#include <linux/io.h>

#include "histb-vpss-internal.h"

/* GK6323 neutral DB/DM (0x2100..0x21dc) and SNR (0x2300..0x23dc) defaults. */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_snr_pq[] = {
	{ 0x2100, 0x0006200fu }, { 0x2104, 0x00000000u },
	{ 0x2108, 0x00000218u }, { 0x210c, 0x00000008u },
	{ 0x2110, 0x00008101u }, { 0x2114, 0x84000000u },
	{ 0x2118, 0x00e40000u }, { 0x211c, 0x00048040u },
	{ 0x2120, 0x88888884u }, { 0x2124, 0x00246888u },
	{ 0x2128, 0x000006e4u }, { 0x212c, 0x00000000u },
	{ 0x2130, 0x00001358u }, { 0x2134, 0x68888888u },
	{ 0x2138, 0x00000011u }, { 0x2150, 0x00000020u },
	{ 0x2154, 0x00000010u }, { 0x2158, 0xca752100u },
	{ 0x215c, 0xfffeeddcu }, { 0x2160, 0x00000014u },
	{ 0x2164, 0x0000005au }, { 0x2168, 0x00030010u },
	{ 0x216c, 0x00070050u }, { 0x2170, 0x000b0090u },
	{ 0x2174, 0x000000d0u }, { 0x2178, 0x00001004u },
	{ 0x217c, 0x00000014u }, { 0x2190, 0x00021298u },
	{ 0x2194, 0x02000002u }, { 0x2198, 0x20100804u },
	{ 0x219c, 0x00200840u }, { 0x21a0, 0x56888888u },
	{ 0x21a4, 0x68888888u }, { 0x21a8, 0x00000011u },
	{ 0x21ac, 0x803c0000u }, { 0x21b0, 0x00000000u },
	{ 0x21b4, 0x2000781eu }, { 0x21b8, 0x0230a014u },
	{ 0x21bc, 0x08c00000u }, { 0x21c0, 0x00007774u },
	{ 0x21c4, 0x040c2040u }, { 0x21c8, 0x09207185u },
	{ 0x21cc, 0x0e34c2cau }, { 0x21d0, 0x1349140fu },
	{ 0x21d4, 0x185d6554u }, { 0x21d8, 0x1d71b699u },
	{ 0x21dc, 0x0000001eu }, { 0x2300, 0x0000002eu },
	{ 0x2304, 0x00000f1fu }, { 0x2308, 0x0000000fu },
	/* Stock pq_hal_set_snrratio_map (0x230c..0x2324, 0x233c..0x2348). */
	{ 0x230c, 0x01804008u }, { 0x2310, 0x00020810u },
	{ 0x2314, 0x00801404u }, { 0x2318, 0x0120300au },
	{ 0x231c, 0x0000c020u }, { 0x2320, 0x00620600u },
	{ 0x2324, 0x00208314u }, { 0x2328, 0x00006aa9u },
	{ 0x232c, 0x00001818u }, { 0x2330, 0x000000e4u },
	{ 0x2334, 0x00000410u }, { 0x2338, 0x00000003u },
	{ 0x233c, 0x0058381eu }, { 0x2340, 0x002c2013u },
	{ 0x2344, 0x00003e04u }, { 0x2348, 0x00000fc4u },
	{ 0x234c, 0x00080200u }, { 0x2350, 0x00018000u },
	{ 0x2354, 0x00000008u }, { 0x2358, 0x0f000000u },
	{ 0x235c, 0x0f000000u },
	/* Stock pq_hal_set_snrmotion_edge_lut (16x16 4-bit LUT, 0x2360..0x23dc). */
	{ 0x2360, 0x00000000u }, { 0x2364, 0x42100000u },
	{ 0x2368, 0x00000000u }, { 0x236c, 0x75321000u },
	{ 0x2370, 0x00000000u }, { 0x2374, 0x86432100u },
	{ 0x2378, 0x00000000u }, { 0x237c, 0x98654321u },
	{ 0x2380, 0x10000000u }, { 0x2384, 0xba875432u },
	{ 0x2388, 0x21000000u }, { 0x238c, 0xdca97543u },
	{ 0x2390, 0x43210000u }, { 0x2394, 0xedca8765u },
	{ 0x2398, 0x54321000u }, { 0x239c, 0xedca9876u },
	{ 0x23a0, 0x65432100u }, { 0x23a4, 0xeedba987u },
	{ 0x23a8, 0x76543210u }, { 0x23ac, 0xfedcba98u },
	{ 0x23b0, 0x87654321u }, { 0x23b4, 0xffedcba9u },
	{ 0x23b8, 0x98765432u }, { 0x23bc, 0xfffedcbau },
	{ 0x23c0, 0xa9876543u }, { 0x23c4, 0xffffedcbu },
	{ 0x23c8, 0xba987654u }, { 0x23cc, 0xfffffedcu },
	{ 0x23d0, 0xcba98765u }, { 0x23d4, 0xffffffedu },
	{ 0x23d8, 0xdcba9876u }, { 0x23dc, 0xfffffffeu },
};

/* Stock pq_hal_set_tnrblending_alpha_lut (dual 32x5-bit curve, 0x3940..0x397c). */
static const u32 histb_vpss_gk6323_tnr_alpha_lut[16] = {
	0x00041ce7u, 0x0006ad28u, 0x000cda70u, 0x000f779bu,
	0x000ffffeu, 0x000fffffu, 0x000fffffu, 0x000fffffu,
	0x00041ce7u, 0x0006ad28u, 0x000cda70u, 0x000f779bu,
	0x000ffffeu, 0x000fffffu, 0x000fffffu, 0x000fffffu,
};

/* GK6323 neutral HD TNR register defaults (0x3800..0x390c). */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_tnr_hd_pq[] = {
	{ 0x3800, 0x00000007u }, { 0x3804, 0x0001f521u },
	{ 0x3808, 0x0000f00fu }, { 0x380c, 0x00000641u },
	{ 0x3810, 0x0020140cu }, { 0x3814, 0x00000009u },
	{ 0x3818, 0x7f3f7f3fu }, { 0x381c, 0x18a5301cu },
	{ 0x3820, 0x0000001fu }, { 0x3824, 0x2102115fu },
	{ 0x3828, 0x000001feu }, { 0x382c, 0x00000000u },
	{ 0x3830, 0x00000000u }, { 0x3834, 0x00000635u },
	{ 0x3838, 0x0000f01eu }, { 0x383c, 0x00000000u },
	{ 0x3840, 0x0000003cu }, { 0x3844, 0x00000085u },
	{ 0x3848, 0x00000000u }, { 0x384c, 0x0000780fu },
	{ 0x3850, 0x40380000u }, { 0x3854, 0x000f9d40u },
	{ 0x3858, 0x000f9d40u }, { 0x385c, 0x000ff84au },
	{ 0x3900, 0x00410410u }, { 0x3904, 0x00410410u },
	{ 0x3908, 0x00410410u }, { 0x390c, 0x00410410u },
};

/* GK6323 neutral SD TNR register defaults (0x3800..0x390c). */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_gk6323_tnr_sd_pq[] = {
	{ 0x3800, 0x00000007u }, { 0x3804, 0x00014121u },
	{ 0x3808, 0x0000f00fu }, { 0x380c, 0x00000641u },
	{ 0x3810, 0x0020140cu }, { 0x3814, 0x00009011u },
	{ 0x3818, 0x3f7f3f7fu }, { 0x381c, 0x2108401cu },
	{ 0x3820, 0x0000001fu }, { 0x3824, 0x21021158u },
	{ 0x3828, 0x000001feu }, { 0x382c, 0x00000000u },
	{ 0x3830, 0x00000000u }, { 0x3834, 0x00000425u },
	{ 0x3838, 0x00018030u }, { 0x383c, 0x00000001u },
	{ 0x3840, 0x0000003fu }, { 0x3844, 0x00000109u },
	{ 0x3848, 0x00000000u }, { 0x384c, 0x0000780fu },
	{ 0x3850, 0x00380040u }, { 0x3854, 0x000fb200u },
	{ 0x3858, 0x000fb200u }, { 0x385c, 0x000fbd81u },
	{ 0x3900, 0x00410410u }, { 0x3904, 0x00410410u },
	{ 0x3908, 0x00410410u }, { 0x390c, 0x00410410u },
};

void histb_vpss_gk6323_solo_rchn_at(struct histb_vpss *vpss,
					   unsigned int slot, unsigned int ch,
					   dma_addr_t addr, u32 width,
					   u32 height, u32 stride)
{
	u32 base = GK6323_VPSS_SOLO_RCHN(ch);
	u32 ctrl = BIT(31);

	/* Factory vpss_info_cfg_rgmv sets both en (BIT 31) and en1 (BIT 27) on RCHN 11/12. */
	if (ch == 11 || ch == 12)
		ctrl |= GK6323_VPSS_SOLO_EN1;
	histb_vpss_node_slot_write(vpss, slot, base + 0x00, ctrl);
	histb_vpss_node_slot_write(vpss, slot, base + 0x04,
				   ((height - 1) << 16) | (width - 1));
	histb_vpss_node_slot_write(vpss, slot, base + 0x0c, lower_32_bits(addr));
	histb_vpss_node_slot_write(vpss, slot, base + 0x10, stride);
}

void histb_vpss_gk6323_solo_wchn_at(struct histb_vpss *vpss,
					   unsigned int slot, unsigned int ch,
					   dma_addr_t addr, u32 width,
					   u32 height, u32 stride)
{
	u32 base = GK6323_VPSS_SOLO_WCHN(ch);

	histb_vpss_node_slot_write(vpss, slot, base + 0x00, BIT(31));
	histb_vpss_node_slot_write(vpss, slot, base + 0x08, lower_32_bits(addr));
	histb_vpss_node_slot_write(vpss, slot, base + 0x0c, stride);
	histb_vpss_node_slot_write(vpss, slot, base + 0x10,
				   ((height - 1) << 16) | (width - 1));
}

void histb_vpss_gk6323_solo_rchn(struct histb_vpss *vpss,
					unsigned int ch, dma_addr_t addr,
					u32 width, u32 height, u32 stride)
{
	histb_vpss_gk6323_solo_rchn_at(vpss, 0, ch, addr, width, height, stride);
}

void histb_vpss_gk6323_solo_wchn(struct histb_vpss *vpss,
					unsigned int ch, dma_addr_t addr,
					u32 width, u32 height, u32 stride)
{
	histb_vpss_gk6323_solo_wchn_at(vpss, 0, ch, addr, width, height, stride);
}

/*
 * Parse GK6323 hardware STT write-back counters (vpss->stt_cpu) to drive
 * next-frame adaptive TNR/SNR/DB/DM parameters (matching 802
 * pq_mng_update_mcnrcfg @ 0x004f01f8, pq_mng_mcnd_get_noise_level @ 0x004ef15c,
 * and pq_mng_dbcalc_config_cfg @ 0x004f4dec).
 */
void histb_vpss_gk6323_pq_update_from_stt(struct histb_vpss *vpss,
				     struct histb_vpss_gk6323_pq_state *pq,
				     u32 width, const struct histb_vpss_nr *nr,
				     bool update_db)
{
	if (!pq || !vpss->stt_cpu || (!nr && !update_db))
		return;

	dma_rmb();
	if (nr) {
		const __le32 *mcnr = vpss->stt_cpu + GK6323_VPSS_STT_MCNR_BASE;
		u32 c[7];
		u64 num, denom;
		u8 nl;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(c); i++)
			c[i] = le32_to_cpu(mcnr[i]);

		/*
		 * Stock pq_mng_update_mcnrcfg (0x45db78..0x45dbac) unpacks WSTT
		 * 0x2500..0x2518 into reversed triplets (arg0[0..2]=c[2..0],
		 * arg0[4..6]=c[6..4]), giving flattest bucket 0 weight 3.
		 */
		num = (u64)c[6] + 2ULL * c[5] + 3ULL * c[4];
		if (width >= 1920)
			denom = (u64)c[2] + 2ULL * c[1] + 3ULL * c[0];
		else
			denom = 3ULL * ((u64)c[1] + c[0]);

		if (denom)
			nl = clamp_t(u64, div64_u64(num + denom / 2, denom),
				     0, 31);
		else
			nl = 8;

		/* The seed picture compares against itself and has no noise sample. */
		if (nr->aux_size && !nr->valid)
			pq->noise_level = 8;
		else if (pq->mcnr_valid)
			pq->noise_level = (pq->noise_level * 3 + nl) / 4;
		else
			pq->noise_level = nl;
		pq->mcnr_valid = true;
	}

	if (update_db) {
		u32 db_word = le32_to_cpu(*(const __le32 *)(vpss->stt_cpu +
					  GK6323_VPSS_STT_DB_CNT_OFF));
		u8 hy_size = db_word & 0x7fU;

		/*
		 * Stock pq_mng_dbcalc_config_cfg (0x462bc4..0x462d48):
		 * wstt[0x2200][6:0] is the raw detected horizontal block-grid
		 * period hy_size in pixels (valid 4..63, e.g. 8 or 16); never
		 * IIR-average it into a bogus non-power-of-two grid period.
		 */
		pq->db_hy_size = (hy_size >= 4 && hy_size <= 63) ? hy_size : 0;
		pq->db_edges = (db_word >> 16) & 0x0fffU;
		pq->db_valid = true;
	}
}

/*
 * Apply STT-adapted SNR/DB/DM soft registers (stock pq_hal_update_snr_soft_reg,
 * pq_mng_dbcalc_config_cfg @ 0x46299c + pq_hal_set_dbapi_reg @ 0x46159c).
 */
void histb_vpss_gk6323_pq_apply_snr_db_dm(struct histb_vpss *vpss,
				     const struct histb_vpss_gk6323_pq_state *pq)
{
	u32 val, snr_edge, snr_str, db_str, db_lvl, dm_str, dm_mode;
	bool db_on;

	if (!pq || (!pq->mcnr_valid && !pq->db_valid))
		return;

	if (pq->mcnr_valid) {
		snr_edge = clamp_t(u32, pq->noise_level, 8, 32);
		snr_str = clamp_t(u32, pq->noise_level / 2, 0, 24);
		val = histb_vpss_node_read(vpss, 0x2354);
		histb_vpss_node_write(vpss, 0x2354, (val & ~0x3fu) | snr_edge);
		val = histb_vpss_node_read(vpss, 0x2350);
		histb_vpss_node_write(vpss, 0x2350, (val & ~0xffu) | snr_str);
	}

	if (!pq->db_valid)
		return;

	/* Stock 0x462ca8..0x463188: force db_hy_en (0x2100[3]) = 0 when hy_size <= 3. */
	db_on = pq->db_hy_size >= 4;
	val = histb_vpss_node_read(vpss, 0x2100);
	if (db_on)
		val |= BIT(3);
	else
		val &= ~BIT(3);
	histb_vpss_node_write(vpss, 0x2100, val);

	/* Stock 0x462b34 + 0x463044: keep chroma 0x2108[12:8] = 0x02, adapt luma [4:0]. */
	db_str = db_on ? clamp_t(u32, 12 + pq->db_edges / 64U, 12, 24) : 0U;
	val = histb_vpss_node_read(vpss, 0x2108);
	val = (val & ~0x1f1fu) | db_str | (0x02u << 8);
	histb_vpss_node_write(vpss, 0x2108, val);

	val = histb_vpss_node_read(vpss, 0x210c);
	histb_vpss_node_write(vpss, 0x210c,
			      (val & ~0x7fu) | (pq->db_hy_size & 0x7fu));

	/* Stock 0x462d2c..0x462d48: grid-size code = (hy_size + 7) >> 3 (1=8px, 2=16px). */
	db_lvl = db_on ? clamp_t(u32, (pq->db_hy_size + 7U) >> 3, 1, 3) : 0U;
	val = histb_vpss_node_read(vpss, 0x2110);
	val = (val & ~0x0303u) | db_lvl | (db_lvl << 8);
	histb_vpss_node_write(vpss, 0x2110, val);

	if (pq->mcnr_valid) {
		dm_str = clamp_t(u32, 0x10 + pq->noise_level, 0x10, 0x3f);
		val = histb_vpss_node_read(vpss, 0x2190);
		histb_vpss_node_write(vpss, 0x2190,
				      (val & ~0xff00u) | (dm_str << 8));

		dm_mode = pq->noise_level >= 16 ? 2u : 1u;
		val = histb_vpss_node_read(vpss, 0x2194);
		histb_vpss_node_write(vpss, 0x2194,
				      (val & ~0x7u) | (dm_mode << 1) | 1u);
	}
}

/*
 * Apply STT-adapted TNR soft registers (802 pq_hal_update_tnr_soft_reg
 * @ 0x004ee520 and pq_mng_mcnr_update_timing_param @ 0x004ef850).
 */
static void
histb_vpss_gk6323_pq_apply_tnr(struct histb_vpss *vpss,
			       const struct histb_vpss_gk6323_pq_state *pq, u32 motion_gain)
{
	u32 nl, shift1, shift2, slope, gain_hi, tf1, tf3, tf4, tf_word, gth;
	u32 global_th, val;
	int d7, d8;
	unsigned int i;

	if (!pq || !pq->mcnr_valid)
		return;

	nl = pq->noise_level;
	shift1 = clamp_t(int, (int)nl - 3, 0, 4);
	shift2 = clamp_t(int, (int)nl - 9, 0, 4);

	val = histb_vpss_node_read(vpss, 0x3804);
	val &= ~GENMASK(22, 17);
	val |= (shift1 << 17) | (shift2 << 20);
	histb_vpss_node_write(vpss, 0x3804, val);

	/*
	 * Keep the base thresholds at [5:0] and [17:12]. The nominal slopes
	 * at [11:6] and [23:18] span 0..9. With region motion estimates, cap
	 * them at two to avoid blending stale moving edges.
	 */
	slope = clamp_t(int, ((int)nl - 9) / 2, 0, motion_gain ? 2 : 9);
	val = histb_vpss_node_read(vpss, 0x3808);
	val &= ~(GENMASK(23, 18) | GENMASK(11, 6));
	val |= (slope << 6) | (slope << 18);
	histb_vpss_node_write(vpss, 0x3808, val);

	val = histb_vpss_node_read(vpss, 0x3814);
	histb_vpss_node_write(vpss, 0x3814,
			      (val & ~GENMASK(7, 5)) | (shift1 << 5));

	gain_hi = clamp_t(u32, 0x3fu + nl, 0x3fu, 0x7fu);
	histb_vpss_node_write(vpss, 0x3818,
			      (gain_hi << 24) | (0x7fu << 16) |
			      (gain_hi << 8) | 0x7fu);

	d7 = max_t(int, (int)nl - 7, 0);
	d8 = max_t(int, (int)nl - 8, 0);
	tf1 = clamp_t(int, d7 * 5 / 2, 0, 16);
	tf3 = clamp_t(int, 16 - d7 * 2, 10, 16);
	tf4 = clamp_t(int, 16 - d8 * 3 / 2, 10, 16);
	tf_word = 28u | (tf1 << 5) | (16u << 10) | (tf3 << 15) |
		  (tf4 << 20) | (16u << 25);
	histb_vpss_node_write(vpss, 0x381c, tf_word);

	/*
	 * 0x3838: update only unsigned 5-bit [5:1] and [16:12] motion gains;
	 * keep signed 6-bit [11:6] and [22:17] untouched (0x45c010..0x45c04c).
	 */
	gth = motion_gain ?: clamp_t(u32, 16 + nl / 2, 16, 31);
	val = histb_vpss_node_read(vpss, 0x3838);
	val &= ~(GENMASK(16, 12) | GENMASK(5, 1));
	val |= (gth << 1) | (gth << 12);
	histb_vpss_node_write(vpss, 0x3838, val);

	global_th = clamp_t(u32, nl / 2, 0, 15);
	val = histb_vpss_node_read(vpss, 0x383c);
	histb_vpss_node_write(vpss, 0x383c,
			      (val & ~GENMASK(5, 1)) | (global_th << 1));

	for (i = 0; i < 16; i++) {
		u32 base = (i & 7) * 4;
		u32 w = 0;
		unsigned int k;

		for (k = 0; k < 4; k++) {
			u32 idx = base + k;
			u32 floor = clamp_t(int, 16 - (int)nl / 2, 4, 16);
			u32 a = clamp_t(u32, floor + (idx * (31 - floor)) / 31,
					4, 31);

			w |= a << (k * 5);
		}
		val = histb_vpss_node_read(vpss, 0x3940 + i * 4);
		histb_vpss_node_write(vpss, 0x3940 + i * 4,
				      (val & ~GENMASK(19, 0)) |
				      (w & GENMASK(19, 0)));
	}
}

/* Progressive RGME uses the motion thresholds in the DEI parameter block. */
void histb_vpss_gk6323_load_dei_pq(struct histb_vpss *vpss, unsigned int slot)
{
	dma_addr_t node = histb_vpss_node_slot_dma(vpss, slot);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
		histb_vpss_node_slot_write(vpss, slot, histb_vpss_mv310_dei_pq[i].reg,
					   histb_vpss_mv310_dei_pq[i].val);
	histb_vpss_node_slot_write(vpss, slot, MV310_VPSS_DEI_ADDR,
				   lower_32_bits(node + HISTB_VPSS_DEI_PARAM_BASE));
}

struct gk6323_mcnr_grid {
	u32 cols, rows;
	u32 mv_pitch, h_pitch, v_pitch;
};

static struct gk6323_mcnr_grid gk6323_mcnr_grid(u32 width, u32 height)
{
	u32 cols = (width + 33) / 64;

	/* Each unsplit region carries one 64-bit vector and two projections. */
	return (struct gk6323_mcnr_grid) {
		.cols = cols,
		.rows = (height + 5) / 8,
		.mv_pitch = ALIGN(cols * 8, 64),
		.h_pitch = cols * 256,
		.v_pitch = cols * 64,
	};
}

size_t histb_vpss_gk6323_mcnr_size(u32 width, u32 height)
{
	struct gk6323_mcnr_grid grid;

	if (width < 128 || width > 720 || height > 576)
		return 0;
	grid = gk6323_mcnr_grid(width, height);
	return 3 * grid.rows * (grid.mv_pitch + grid.h_pitch + grid.v_pitch);
}

#define GK6323_MCNR_MAX_GAIN	28U

static u32 gk6323_mcnr_gain(const struct histb_vpss_nr *nr, u32 width, u32 height)
{
	struct gk6323_mcnr_grid g = gk6323_mcnr_grid(width, height);
	size_t size = nr->aux_size / 3;
	const u8 *prev = nr->cpu + 2 * (nr->frame_size + nr->mad_size) +
			 ((nr->next + 2) % 3) * size;
	unsigned int x, y, moving = 0;

	/* Sample the completed t-1 vector slot, ignoring row padding. */
	dma_rmb();
	for (y = 0; y < g.rows; y++) {
		const __le64 *row = (const __le64 *)(prev + g.mv_pitch * y);

		for (x = 0; x < g.cols; x++) {
			u64 mv = le64_to_cpu(row[x]);
			int dx = sign_extend32(mv, 8);
			int dy = sign_extend32(mv >> 37, 6);

			/* Measured fast-motion cutoffs in native vector units. */
			if (abs(dx) > 36 || abs(dy) >= 7)
				moving++;
		}
	}

	/* Increase the current-frame weight until half the regions move quickly. */
	return min(16U + moving * 24 / (g.cols * g.rows), GK6323_MCNR_MAX_GAIN);
}

static void gk6323_mcnr_configure(struct histb_vpss *vpss, const struct histb_vpss_nr *nr,
				  dma_addr_t base, u32 width, u32 height)
{
	struct gk6323_mcnr_grid g = gk6323_mcnr_grid(width, height);
	size_t size = nr->aux_size / 3;
	dma_addr_t dst = base + (nr->next % 3) * size;
	dma_addr_t prev = base + (nr->next + 2) % 3 * size;
	dma_addr_t older = base + (nr->next + 1) % 3 * size;
	u32 horiz = g.mv_pitch * g.rows;
	u32 vert = horiz + g.h_pitch * g.rows;

	histb_vpss_gk6323_load_dei_pq(vpss, 0);

	/* RGMV reads t-1 and t-2. Both projections read t-2 and write t. */
	histb_vpss_gk6323_solo_rchn(vpss, 11, prev, g.cols, g.rows, g.mv_pitch);
	histb_vpss_gk6323_solo_rchn(vpss, 12, older, g.cols, g.rows, g.mv_pitch);
	histb_vpss_gk6323_solo_wchn(vpss, 8, dst, g.cols, g.rows, g.mv_pitch);
	histb_vpss_gk6323_solo_rchn(vpss, 13, older + horiz, g.cols * 128, g.rows, g.h_pitch);
	histb_vpss_gk6323_solo_wchn(vpss, 9, dst + horiz, g.cols * 128, g.rows, g.h_pitch);
	histb_vpss_gk6323_solo_rchn(vpss, 14, older + vert, g.cols * 16, g.rows, g.v_pitch);
	histb_vpss_gk6323_solo_wchn(vpss, 10, dst + vert, g.cols * 16, g.rows, g.v_pitch);
}

void histb_vpss_gk6323_nr_configure(struct histb_vpss *vpss,
					   const struct histb_vpss_frame *frame,
					   const struct histb_vpss_nr *nr,
					   dma_addr_t nr_iova,
					   dma_addr_t stt_iova,
					   const struct histb_vpss_gk6323_pq_state *pq,
					   u32 width, u32 height, bool snr)
{
	u32 slot = nr->next & 1;
	dma_addr_t frame_in = nr->valid ?
		nr_iova + (slot ^ 1) * nr->frame_size :
		frame->input_dma + frame->input_y_offset;
	dma_addr_t frame_in_c = nr->valid ?
		frame_in + nr->stride * height :
		(frame->input_c_offset ?
		 frame->input_dma + frame->input_c_offset :
		 frame_in + frame->input_stride * height);
	dma_addr_t frame_out = nr_iova + slot * nr->frame_size;
	dma_addr_t mad_base = nr_iova + 2 * nr->frame_size;
	dma_addr_t mad_in = mad_base + (slot ^ 1) * nr->mad_size;
	dma_addr_t mad_out = mad_base + slot * nr->mad_size;
	u32 ref_stride = nr->valid ? nr->stride : frame->input_stride;
	u32 motion_gain = 0;
	u32 ctrl;
	unsigned int i;

	if (!nr->valid)
		memset(nr->cpu + 2 * nr->frame_size, 0, 2 * nr->mad_size + nr->aux_size);

	if (width <= 720) {
		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_sd_pq); i++)
			histb_vpss_node_write(vpss,
					      histb_vpss_gk6323_tnr_sd_pq[i].reg,
					      histb_vpss_gk6323_tnr_sd_pq[i].val);
	} else {
		for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_hd_pq); i++)
			histb_vpss_node_write(vpss,
					      histb_vpss_gk6323_tnr_hd_pq[i].reg,
					      histb_vpss_gk6323_tnr_hd_pq[i].val);
	}
	for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_tnr_alpha_lut); i++)
		histb_vpss_node_write(vpss, 0x3940 + i * 4,
				      histb_vpss_gk6323_tnr_alpha_lut[i]);

	histb_vpss_node_write(vpss, GK6323_VPSS_TNR_CFG_ADDR,
			      lower_32_bits(vpss->node_dma +
					    GK6323_VPSS_TNR_PARAM_BASE));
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

	/* RCHN[2] (P2) reads previous denoised reference frame via SMMU. */
	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL,
			      GK6323_VPSS_RCH_EN |
			      GK6323_VPSS_RCH_LM_RMODE_PROG |
			      FIELD_PREP(GK6323_VPSS_CH_FORMAT, HISTB_VPSS_SP420));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL + 0x08,
			      ((height - 1) << 16) | (width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y, lower_32_bits(frame_in));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C, lower_32_bits(frame_in_c));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      (ref_stride << 16) | ref_stride);

	/* WCHN[1] (RFR) writes denoised reference frame for the next frame. */
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x00,
			      GK6323_VPSS_WCH_EN |
			      FIELD_PREP(GK6323_VPSS_CH_FORMAT, HISTB_VPSS_SP420));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x0c,
			      lower_32_bits(frame_out));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x14,
			      lower_32_bits(frame_out + nr->stride * height));
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x18,
			      (nr->stride << 16) | nr->stride);
	histb_vpss_node_write(vpss, GK6323_VPSS_WCHN_RFR + 0x30,
			      ((height - 1) << 16) | (width - 1));

	/* Solo RCHN[5] / WCHN[3]: 5-bpp TNR MAD history ring. */
	histb_vpss_gk6323_solo_rchn(vpss, 5, mad_in, width, height,
				    nr->mad_stride);
	histb_vpss_gk6323_solo_wchn(vpss, 3, mad_out, width, height,
				    nr->mad_stride);

	ctrl = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);
	ctrl &= ~HISTB_VPSS_CTRL_FOUR_PIX;
	ctrl |= HISTB_VPSS_CTRL_TNR_EN;
	if (nr->valid && nr->aux_size) {
		gk6323_mcnr_configure(vpss, nr, mad_base + 2 * nr->mad_size, width, height);
		ctrl |= GK6323_VPSS_CTRL_MCNR_EN | GK6323_VPSS_CTRL_RGME_EN;
		/* Leave spatial smoothing to the second pass when SNR follows. */
		motion_gain = snr ? GK6323_MCNR_MAX_GAIN : gk6323_mcnr_gain(nr, width, height);
	}
	if (nr->valid)
		histb_vpss_gk6323_pq_apply_tnr(vpss, pq, motion_gain);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
}

void histb_vpss_gk6323_load_snr_pq(struct histb_vpss *vpss)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_vpss_gk6323_snr_pq); i++)
		histb_vpss_node_write(vpss,
				      histb_vpss_gk6323_snr_pq[i].reg,
				      histb_vpss_gk6323_snr_pq[i].val);
}
