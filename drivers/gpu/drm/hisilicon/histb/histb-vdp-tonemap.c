// SPDX-License-Identifier: GPL-2.0-only
/* GK6323 V0 histogram feedback for HDR10 to SDR conversion. */
#include <linux/bitops.h>
#include <linux/math64.h>
#include <linux/minmax.h>

#include "histb-vdp-hdr.h"

#define TM_SAMPLES	(3840U * 2160U)
#define TM_WHITE	0x1fffffU
#define TM_WEIGHT	1024U

/* PQ luminance at histogram bin ends (Q24) and legal-range centres (Q21). */
static const u32 bin_end[] = {
	0, 0, 0, 0, 11, 47, 118,
	236, 416, 675, 1035, 1520, 2161, 2994,
	4061, 5412, 7108, 9218, 11826, 15030, 18944,
	23705, 29472, 36432, 44804, 54849, 66868, 81219,
	98320, 118662, 142822, 171480, 205433, 245618, 293140,
	349299, 415626, 493928, 586337, 695370, 824005, 975768,
	1154834, 1366160, 1615633, 1910254, 2258367, 2669922, 3156812,
	3733269, 4416357, 5226573, 6188583, 7332131, 8693158, 10315192,
	12251067, 14565068, 16777215, 16777215, 16777215, 16777215, 16777215,
	16777215,
};

static const u32 bin_centre[] = {
	0, 3, 10, 22, 41, 68, 108,
	161, 232, 325, 445, 597, 789, 1029,
	1327, 1693, 2142, 2688, 3351, 4153, 5119,
	6278, 7668, 9328, 11308, 13666, 16467, 19792,
	23733, 28400, 33921, 40446, 48156, 57258, 68002,
	80680, 95637, 113284, 134104, 158672, 187671, 221912,
	262361, 310168, 366709, 433628, 512894, 606873, 718406,
	850918, 1008544, 1196285, 1420209, 1687687, 2007703, 2097151,
};

static unsigned int percentile(const u32 *cdf, u32 rank)
{
	unsigned int i = 0;

	while (i < HISTB_VDP_GK6323_LUT_SIZE - 1 && cdf[i] <= rank)
		i++;
	if (i && rank - cdf[i - 1] < cdf[i] - rank)
		i--;
	return i;
}

static u32 scene_weight(const u32 *cdf)
{
	static const struct {
		u32 rank, low, high;
	} bands[] = {
		{ 82944, 1678, 13422 },
		{ 2073600, 13422, 83886 },
		{ 4147200, 83886, 251658 },
		{ 6220800, 251658, 503316 },
		{ 7464960, 503316, 838861 },
		{ 7879680, 838861, 1342177 },
		{ 8292741, 1677722, 3355443 },
	};
	u32 sum = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bands); i++) {
		u32 luma = bin_end[percentile(cdf, bands[i].rank)];
		u32 low = bands[i].low, high = bands[i].high;

		sum += (clamp(luma, low, high) - low) * TM_WEIGHT / (high - low);
	}

	/* The retail default weights the bright-scene estimate by 600/1024. */
	return (sum / ARRAY_SIZE(bands)) * 600 / TM_WEIGHT;
}

static u32 highlight(const u32 *cdf)
{
	static const u32 ranks[] = {
		8211456, 8236339, 8252928, 8277811, 8281958,
		8286106, 8290253, 8292741, 8293571, 8294317,
	};
	static const struct {
		u16 start, below;
	} steps[] = {
		{ 940, 920 }, { 919, 894 }, { 893, 864 },
		{ 863, 829 }, { 828, 792 }, { 791, 768 },
	};
	unsigned int i, level = 7, bin = percentile(cdf, ranks[level]);
	u32 code = 16 * bin + 15;

	/* Suppress isolated highlights by stepping down the top percentile. */
	if (code <= 700) {
		bin = percentile(cdf, ranks[8]);
		if (16 * bin + 15 <= 700)
			bin = percentile(cdf, ranks[9]);
	} else {
		for (i = 0; i < ARRAY_SIZE(steps); i++) {
			if (code < steps[i].start)
				continue;
			while (level && 16 * bin + 15 >= steps[i].below)
				bin = percentile(cdf, ranks[--level]);
			break;
		}
	}
	/* PQ codes 510 and 900 in the linear Q21 domain. */
	return clamp(bin_end[bin] >> 3, 21192U, 1360458U);
}

/* Cube root in Q30. Normalize to [1/8, 1] for bounded integer Newton steps. */
static u32 density_root(u32 x)
{
	u32 shift, y = BIT(30);
	unsigned int i;

	if (!x)
		return 0;
	shift = (30 - fls(x - 1)) / 3;
	x <<= 3 * shift;
	for (i = 0; i < 7; i++) {
		u32 square = (u64)y * y >> 30;
		u32 next = (2 * y + div_u64((u64)x << 30, square)) / 3;

		if (next >= y)
			break;
		y = next;
	}
	return y >> shift;
}

static u32 integrate(const u32 *cdf, u32 x, unsigned int *bin)
{
	unsigned int n = *bin;
	u32 weight;

	while (n + 2 < ARRAY_SIZE(bin_centre) && x > bin_centre[n + 1])
		n++;
	*bin = n;
	weight = div_u64((u64)(bin_centre[n + 1] - x) << 20,
			 bin_centre[n + 1] - bin_centre[n]);
	return cdf[5 + n] - DIV_ROUND_UP_ULL((u64)(cdf[5 + n] - cdf[4 + n]) * weight,
					    BIT(20));
}

bool histb_vdp_gk6323_tonemap(u32 *cdf, const u32 *knots, const u32 *base,
			      const __le16 *previous, u32 *curve)
{
	u32 samples = cdf[HISTB_VDP_GK6323_LUT_SIZE - 1];
	u64 integral[HISTB_VDP_GK6323_LUT_SIZE];
	u32 strength, peak, divisor, x = 0, last = 0;
	unsigned int i, bin = 0, end = 0;
	bool changed = false;
	u64 total = 0;

	/* ACC returns half-pixel cumulative counts. Skip a torn or empty frame. */
	if (!samples)
		return false;
	for (i = 0; i < HISTB_VDP_GK6323_LUT_SIZE; i++) {
		if (cdf[i] > samples || (i && cdf[i] < last))
			return false;
		last = cdf[i];
		cdf[i] = div_u64((u64)cdf[i] * TM_SAMPLES, samples);
	}

	strength = scene_weight(cdf);
	peak = highlight(cdf);
	last = 0;
	for (i = 0; i < HISTB_VDP_GK6323_LUT_SIZE; i++) {
		u32 next = min(knots[i] + 1, TM_WHITE);
		u32 count = integrate(cdf, next, &bin);
		u32 width = next - x;
		u32 density = div_u64(div_u64((u64)(count - last) << 30, width), TM_SAMPLES);

		if (i)
			density = min(density, 0x6666666U);
		total += (u64)density_root(density) * width >> 10;
		integral[i] = total;
		last = count;
		x = next;
		end = i;
		if (x >= peak)
			break;
	}

	divisor = max_t(u32, 1, total >> 21);
	for (i = 0; i < HISTB_VDP_GK6323_LUT_SIZE; i++) {
		unsigned int idx = clamp(i, 1U, end);
		u32 gain = div_u64(div_u64(integral[idx], divisor) << 8, knots[idx] + 1);
		u32 old = le16_to_cpu(previous[i]);
		u32 target;

		gain = min(gain, 32768U);
		target = (base[i] * (TM_WEIGHT - strength) + gain * strength) / TM_WEIGHT;
		curve[i] = (old * 500 + target * 524) / TM_WEIGHT;
		changed |= curve[i] != old;
	}
	return changed;
}
