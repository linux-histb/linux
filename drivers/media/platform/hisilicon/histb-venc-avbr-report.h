/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VENC_AVBR_REPORT_H
#define HISTB_VENC_AVBR_REPORT_H

#include <linux/types.h>

#define HISTB_VENC_AVBR_SLICES	16
#define HISTB_VENC_AVBR_WORDS	44

struct histb_venc_avbr_report {
	u32 irq6;
	u32 irq1;
	u32 frame_done;
	u32 buffer_full;
	u32 bits_overflow;
	u32 picture_bits;
	u32 reserved;
	u32 intra_units;
	u32 mhb_bits;
	u32 texture_bits;
	u32 madi;
	u32 madp;
	u32 slice_length[HISTB_VENC_AVBR_SLICES];
	u32 tail[HISTB_VENC_AVBR_SLICES];
};

enum histb_venc_avbr_route {
	HISTB_VENC_AVBR_NO_FRAME,
	HISTB_VENC_AVBR_CLOSE,
	HISTB_VENC_AVBR_UPDATE,
};

static inline bool histb_venc_avbr_has_frame_report(u32 status)
{
	return status & 0xd;
}

static inline enum histb_venc_avbr_route
histb_venc_avbr_route(const struct histb_venc_avbr_report *report)
{
	if (report->irq6 || report->irq1 || !report->frame_done)
		return HISTB_VENC_AVBR_NO_FRAME;
	if (report->picture_bits || report->buffer_full || report->bits_overflow)
		return HISTB_VENC_AVBR_UPDATE;
	return HISTB_VENC_AVBR_CLOSE;
}

static inline u32 histb_venc_v500_intra_units(bool hevc, bool gk6323,
					      u32 (*read)(void *data, u32 reg), void *data)
{
	u32 intra;

	if (hevc) {
		intra = read(data, 0x3ac4) & 0x7ffff;
		intra += read(data, 0x3ae4) & 0x1ffff;
	} else {
		intra = read(data, 0x3ac8) & 0x7ffff;
		intra += read(data, 0x3ae8) & 0x7ffff;
		/* GK6323 counts Intra16x16 at 0x3ae4. Its 0x3acc keeps changing after DONE. */
		if (gk6323)
			intra += read(data, 0x3ae4) & 0x1ffff;
		else
			intra += read(data, 0x3acc) & 0x7ffff;
	}
	return intra >> 2;
}

/* The caller supplies the raw IRQ status read while it owns the in-flight job. */
static inline void histb_venc_avbr_read_report(struct histb_venc_avbr_report *report,
					      u32 status, bool hevc,
					      u32 (*read)(void *data, u32 reg), void *data)
{
	u32 i;

	*report = (struct histb_venc_avbr_report) {
		.irq6 = (status >> 6) & 1,
		.irq1 = (status >> 1) & 1,
		.frame_done = status & 1,
		.buffer_full = (status >> 2) & 1,
		.bits_overflow = (status >> 3) & 1,
	};
	if (!histb_venc_avbr_has_frame_report(status))
		return;

	if (!report->buffer_full && !report->bits_overflow) {
		report->picture_bits = read(data, hevc ? 0x37c0 : 0x3840) << 3;
		report->intra_units = histb_venc_v500_intra_units(hevc, true, read, data);
		report->mhb_bits = read(data, 0x37c8);
		report->texture_bits = read(data, 0x37cc);
		report->madi = read(data, 0x31c0) & 0x1ffffff;
		report->madp = read(data, 0x31c4) & 0x1ffffff;
	}
	for (i = 0; i < HISTB_VENC_AVBR_SLICES; i++) {
		u32 length = read(data, 0x3844 + i * 8);
		u32 tail = read(data, 0x3848 + i * 8);

		report->slice_length[i] = (length & 0x1fffffff) - (tail & 0x7f);
		report->tail[i] = tail >> 31;
	}
}

#endif /* HISTB_VENC_AVBR_REPORT_H */
