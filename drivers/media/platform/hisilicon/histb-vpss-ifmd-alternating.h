/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VPSS_IFMD_ALTERNATING_H
#define HISTB_VPSS_IFMD_ALTERNATING_H

#include "histb-vpss.h"

/*
 * CUR is slot 1 and IFMD compares it with the same parity in slot 3.
 * Offsets 0 and 1 process both previous fields with real lookahead.
 * Offset 2 delivers the current first field immediately, padding NX2
 * until offset 0 can replay it with the next buffer.
 */
static inline void histb_vpss_dei_window(struct histb_vpss_field fields[6],
					 dma_addr_t older,
					 dma_addr_t previous,
					 dma_addr_t current_dma,
					 u32 sequence, bool tff)
{
	u64 t = (u64)sequence * 2;

	fields[0] = (struct histb_vpss_field){ older, t + 1, tff };
	fields[1] = (struct histb_vpss_field){ previous, t + 2, !tff };
	fields[2] = (struct histb_vpss_field){ previous, t + 3, tff };
	fields[3] = (struct histb_vpss_field){ current_dma, t + 4, !tff };
	fields[4] = (struct histb_vpss_field){ current_dma, t + 5, tff };
	fields[5] = (struct histb_vpss_field){ current_dma, t + 6, !tff };
}

/* History copies move between DMA surfaces, so compare field slots. */
static inline bool histb_vpss_alternate_overlap(const struct histb_vpss_field previous[3],
						const struct histb_vpss_field fields[4])
{
	for (unsigned int i = 0; i < 3; i++) {
		if (previous[i].timestamp != fields[i].timestamp ||
		    previous[i].bottom != fields[i].bottom)
			return false;
	}
	return true;
}

#endif /* HISTB_VPSS_IFMD_ALTERNATING_H */
