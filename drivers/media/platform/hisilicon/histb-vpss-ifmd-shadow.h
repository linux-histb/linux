/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VPSS_IFMD_SHADOW_H
#define HISTB_VPSS_IFMD_SHADOW_H

#include <linux/string.h>

#include "histb-vpss-ifmd-model.h"

enum histb_ifmd_shadow_status {
	HISTB_IFMD_SHADOW_UNSUPPORTED,
	HISTB_IFMD_SHADOW_NO_MEMORY,
	HISTB_IFMD_SHADOW_FAILED,
	HISTB_IFMD_SHADOW_PRIME,
	HISTB_IFMD_SHADOW_BAD_WINDOW,
	HISTB_IFMD_SHADOW_NO_PREVIOUS,
	HISTB_IFMD_SHADOW_FIELD_GAP,
	HISTB_IFMD_SHADOW_REPEAT_PARITY,
	HISTB_IFMD_SHADOW_DECISION,
};

struct histb_ifmd_sample {
	u32 cadence[34];
	u32 order[3];
	u32 regions[IFMD_ORDER_REGIONS];
};

struct histb_ifmd_shadow {
	struct ifmd_pipeline pipeline;
	struct ifmd_pipeline_shared shared;
	struct histb_ifmd_sample previous;
	u64 previous_field;
	bool previous_bottom;
	bool previous_tff;
	bool previous_valid;
};

struct histb_ifmd_shadow_result {
	u64 previous_field;
	u32 actual;
	u32 candidate;
	u32 decision[IFMD_RESULT_WORDS];
	enum histb_ifmd_shadow_status status;
	bool previous_valid;
	bool previous_bottom;
	bool changed;
};

static void histb_ifmd_shadow_prepare(struct histb_ifmd_shadow *shadow,
				      u32 base_ctrl, u64 field, bool bottom,
				      bool tff, u32 width, u32 field_height,
				      struct histb_ifmd_shadow_result *result)
{
	struct ifmd_pipeline_input input = {
		.field = {
			.order_hint = !tff,
			.incoming_field = bottom,
			.use_latest_field = true,
			.enable22 = true,
			.enable32 = true,
			.width = width,
			.field_height = field_height,
			.rate_min = 23800,
			.rate_max = 24200,
		},
		.output_mode = 1,
		.field_order_mode = 1,
	};

	result->previous_valid = shadow->previous_valid;
	result->previous_bottom = shadow->previous_bottom;
	result->previous_field = shadow->previous_field;
	result->candidate = base_ctrl;
	if (!shadow->previous_valid) {
		result->status = HISTB_IFMD_SHADOW_NO_PREVIOUS;
	} else if (tff != shadow->previous_tff || field <= shadow->previous_field ||
		   field - shadow->previous_field != 1) {
		result->status = HISTB_IFMD_SHADOW_FIELD_GAP;
	} else if (bottom == shadow->previous_bottom) {
		result->status = HISTB_IFMD_SHADOW_REPEAT_PARITY;
	} else {
		result->status = HISTB_IFMD_SHADOW_DECISION;
	}

	if (result->status == HISTB_IFMD_SHADOW_DECISION) {
		memcpy(input.cadence_stats, shadow->previous.cadence, sizeof(input.cadence_stats));
		memcpy(input.order_stats, shadow->previous.order, sizeof(input.order_stats));
		memcpy(input.region_stats, shadow->previous.regions, sizeof(input.region_stats));
		ifmd_pipeline_step_shared(&shadow->pipeline, &shadow->shared, &input, result->decision);
		result->candidate = ifmd_dei_control(base_ctrl, result->decision[0],
						     result->decision[1], result->decision[3], 0);
	} else {
		ifmd_pipeline_init(&shadow->pipeline);
		memset(&shadow->shared, 0, sizeof(shadow->shared));
	}
}

static void histb_ifmd_shadow_commit(struct histb_ifmd_shadow *shadow,
				     const struct histb_ifmd_sample *before,
				     const struct histb_ifmd_sample *after,
				     u64 field, bool bottom, bool tff,
				     struct histb_ifmd_shadow_result *result)
{
	result->changed = memcmp(before, after, sizeof(*after)) != 0;
	if (result->changed)
		shadow->previous = *after;
	shadow->previous_valid = result->changed;
	shadow->previous_field = field;
	shadow->previous_bottom = bottom;
	shadow->previous_tff = tff;
}

#endif /* HISTB_VPSS_IFMD_SHADOW_H */
