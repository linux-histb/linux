/* SPDX-License-Identifier: GPL-2.0-only */
/* Generated from the independently replayed CM311-5 V500 AVBR sources. */
#ifndef HISTB_VENC_AVBR_MODEL_H
#define HISTB_VENC_AVBR_MODEL_H

#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>

#include "histb-venc-avbr-policy.h"

struct v500_avbr_weight_state {
	u32 last_frame_bits;
	u32 gop_size;
	u32 last_intra;
	u32 intra_history[2];
	u32 inter_history[5];
	u32 intra_cursor;
	u32 inter_cursor;
	u32 intra_weight;
	u32 inter_weight;
};

struct v500_avbr_qp_state {
	u32 last_frame_bits;
	u32 target_bitrate;
	u32 previous_target_bits;
	u32 factor_q8;
	u32 min_qp;
	u32 max_qp;
	u32 gop_size;
	u32 qp_q6;
	u32 current_qp;
	u32 high_qp_threshold;
	u32 last_intra;
	u32 last_intra_qp_q6;
	u32 last_intra_floor_q6;
	u32 nominal_frame_bits;
	u64 nominal_gop_bits;
	u32 intra_weight;
	u32 intra_delta;
	u64 actual_window_bits;
	u64 comparison_window_bits;
	u32 scaled_bitrate;
	u32 scaled_gop_kibibits;
	u64 feedback_sum_bits;
	u64 feedback_smoothed_bits;
	s32 frame_delta_q6;
	s32 window_delta_q6;
	s32 feedback_sum_delta_q6;
	s32 feedback_smoothed_delta_q6;
	s32 limit_delta_q6;
};

static int v500_avbr_frame_weights(struct v500_avbr_weight_state *state);

static void v500_avbr_select_qp(struct v500_avbr_qp_state *state);

enum { V500_AVBR_HISTORY = 8 };

struct v500_avbr_motion_state {
	u32 current_qp;
	u32 sensitivity;
	u32 intra_bits[2];
	u32 intra_qp[2];
	u32 inter_bits[V500_AVBR_HISTORY];
	u32 primary_activity[V500_AVBR_HISTORY];
	u32 secondary_activity[V500_AVBR_HISTORY];
	u32 motion_percent;
	u32 bits_factor;
	u32 activity_factor;
	u32 combined_factor;
};

struct v500_avbr_motion_feedback {
	u32 intra;
	u32 encoded_bits;
	u32 primary_activity;
	u32 secondary_activity;
};

static u32 v500_avbr_moving_decision(struct v500_avbr_motion_state *state);

static void v500_avbr_record_motion(struct v500_avbr_motion_state *state,
			    const struct v500_avbr_motion_feedback *feedback);

struct v500_avbr_target_state {
	u32 bitrate;
	u32 frames_per_second;
	u32 gop_size;
	u32 intra;
	u32 qp_q6;
	u32 factor_raise_qp;
	u32 intra_weight;
	u32 inter_weight;
	u32 intra_weight_min;
	u32 intra_weight_max;
	u32 cached_bitrate;
	u32 cached_gop_size;
	u32 nominal_frame_bits;
	u64 gop_bits;
	u32 factor_q8;
	u32 scaled_bitrate;
	u32 scaled_gop_bits;
	u32 scaled_gop_kibibits;
	u32 target_bits;
	u32 last_intra;
};

static void v500_avbr_target_bits(struct v500_avbr_target_state *state,
			   u32 moving_factor_q8);

enum {
	V500_AVBR_RC_WORDS = 0x1330 / sizeof(u32),
	V500_AVBR_OPEN_UNSUPPORTED = -2,
};

enum { V500_AVBR_RECODE_NO_PROGRESS = -2 };

struct v500_avbr_recode_state {
	u32 low_delay;
	u32 buffer_full;
	u32 bits_overflow;
	u32 avbr;
	u32 intra;
	u32 attempts;
	u32 target_bits;
	u32 encoded_bits;
	u32 overflow_base;
	u32 min_qp;
	u32 max_qp;
	u32 qp_q6;
	u32 saved_qp_q6;
};

static int v500_avbr_recode_needed(struct v500_avbr_recode_state *state);

static int v500_avbr_prepare_recode_qp(struct v500_avbr_recode_state *state);

enum { V500_AVBR_CLOSE_UNSUPPORTED = -2 };

struct v500_avbr_bit_fifo {
	u32 *samples;
	u32 capacity;
	u32 cursor;
	u64 total;
};

static int v500_avbr_close_frame(u32 *image, struct v500_avbr_bit_fifo *fifo,
			  u32 *cadence_account, u32 *consecutive_inter);

enum {
	V500_AVBR_READBACK_WORDS = 0x3aec / sizeof(u32),
	V500_AVBR_REPORT_WORDS = 0xb0 / sizeof(u32),
	V500_AVBR_CHANNEL_WORDS = 0x2360 / sizeof(u32),
	V500_AVBR_UPDATE_UNSUPPORTED = -2,
	V500_AVBR_REPORT_NO_FRAME = 0,
	V500_AVBR_REPORT_CLOSE = 1,
	V500_AVBR_REPORT_RECODE = 2,
};

#define V500_AVBR_ATTR_NULL 0x801d0003U
#define V500_AVBR_ATTR_INVALID_CHANNEL 0x801d000aU
#define V500_AVBR_ATTR_INVALID_MODE 0x801d0002U

struct v500_avbr_attributes {
	u32 bitrate;
	u32 output_rate;
	u32 input_rate;
	u32 gop;
};

static const u32 max_intra_delta[52] = {
	10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10,
	10, 10, 9, 9, 8, 8, 7, 7, 6, 6, 5, 5,
	5, 4, 4, 4, 3, 3, 3, 3, 3, 2, 2, 2,
	2, 2, 2, 1, 1, 1, 1, 1, 1, 0, 0, 0,
	0, 0, 0, 0,
};

static const s32 window_log_q6[64] = {
	0, -1216, -972, -830, -729, -651, -587, -533, -486, -445,
	-408, -374, -344, -316, -290, -265, -243, -221, -201, -182,
	-164, -147, -131, -115, -100, -86, -72, -59, -46, -34,
	-22, -11, 0, 10, 21, 31, 41, 50, 60, 69,
	78, 86, 95, 103, 111, 119, 127, 134, 142, 149,
	156, 163, 170, 177, 183, 190, 196, 202, 208, 214,
	220, 226, 232, 237,
};

static u32 frame_divide64_or_zero(u64 numerator, u32 denominator)
{
	u64 quotient;

	if (!denominator)
		return 0;
	quotient = div_u64(numerator, denominator);
	return quotient > U32_MAX ? U32_MAX : (u32)quotient;
}

static int v500_avbr_frame_weights(struct v500_avbr_weight_state *state)
{
	u64 intra_bits;
	u64 inter_bits = 0;
	u64 ratio;

	if (state->last_intra) {
		state->intra_cursor++;
		if (state->intra_cursor >= 2)
			state->intra_cursor = 0;
		state->intra_history[state->intra_cursor] = state->last_frame_bits;
	} else {
		state->inter_cursor++;
		if (state->inter_cursor >= 5)
			state->inter_cursor = 0;
		state->inter_history[state->inter_cursor] = state->last_frame_bits;
	}

	intra_bits = (u64)state->intra_history[0] + state->intra_history[1];
	for (unsigned int i = 0; i < 5; i++)
		inter_bits += state->inter_history[i];
	if (!intra_bits || !inter_bits)
		return -1;

	ratio = div64_u64(5ULL * intra_bits, 2ULL * inter_bits);
	state->inter_weight = 1;
	state->intra_weight = state->gop_size == 1 ? 1 :
			      (u32)clamp_t(u64, ratio, 3, 50);
	return 0;
}

static void frame_update_intra_delta(struct v500_avbr_qp_state *state)
{
	u32 intra_qp = state->last_intra_qp_q6 >> 6;
	u32 budget;
	s64 correction;
	u32 maximum;

	if (state->nominal_gop_bits > U32_MAX)
		budget = 20 * state->nominal_frame_bits;
	else
		budget = frame_divide64_or_zero(20ULL * state->nominal_gop_bits,
						state->gop_size + 19);
	if (budget > 0xff0000U)
		budget = 0x1fe0000U;
	if (budget >= state->last_frame_bits && !state->intra_delta)
		return;

	correction = (s64)state->last_frame_bits - budget;
	correction = budget ? div64_s64(correction * 256, budget) : 0;
	correction = state->intra_delta + clamp_t(s64, correction, -256, 256) / 64;
	maximum = max_intra_delta[intra_qp > 51 ? 51 : intra_qp];
	state->intra_delta = clamp_t(s64, correction, 0, maximum);
}

static s32 frame_recent_frame_delta(const struct v500_avbr_qp_state *state)
{
	u32 target = state->previous_target_bits;
	u32 actual = state->last_frame_bits;
	s32 weight = state->intra_weight / 16;
	s32 delta;

	if (actual >= target) {
		u64 q = target ? div_u64((u64)(actual - target) << 6, target) : 0;

		q = (q * state->factor_q8) >> 8;
		delta = q > 256 ? 256 : (u32)q;
	} else {
		u64 q = target ? div_u64((u64)(target - actual) * 56, target) : 0;

		delta = -(s32)min_t(u64, q, 54);
	}
	delta = delta * 10 / clamp(weight, 10, 200);
	if (state->intra_weight > 640)
		delta = clamp(delta, -16, 32);
	return delta;
}

static s32 frame_rate_window_delta(const struct v500_avbr_qp_state *state)
{
	u64 actual = state->actual_window_bits;
	u64 comparison = state->comparison_window_bits;
	u32 margin = state->scaled_bitrate >> 4;
	u32 actual_index = frame_divide64_or_zero(actual << 5, state->target_bitrate);
	u32 comparison_index = frame_divide64_or_zero(comparison << 5, state->target_bitrate);
	/* Ratios below 1/32 saturate at the lowest finite logarithm. */
	s32 delta = window_log_q6[clamp(actual_index, 1, 63)] -
		    window_log_q6[clamp(comparison_index, 1, 63)];

	if (actual > comparison && actual > state->scaled_bitrate - margin)
		delta *= 6;
	else if (comparison > actual && comparison < state->scaled_bitrate + margin)
		delta *= 3;
	else
		return 0;

	delta /= 4;
	if (state->intra_weight > 640)
		return clamp(delta, -16, 32);
	return clamp(delta, -128, 256);
}

static s32 frame_feedback_delta(u64 bits, u32 target, u32 multiplier)
{
	s64 difference = (s64)(bits >> 10) - target;
	s64 adjustment = target ? div64_s64(multiplier * difference, target) : 0;

	return clamp_t(s64, adjustment, -1, 1);
}

static void v500_avbr_select_qp(struct v500_avbr_qp_state *state)
{
	u32 min_qp = state->min_qp << 6;
	u32 max_qp = state->max_qp << 6;
	s64 qp = state->qp_q6;
	s32 delta;

	if (state->last_intra)
		frame_update_intra_delta(state);
	state->frame_delta_q6 = frame_recent_frame_delta(state);
	state->window_delta_q6 = frame_rate_window_delta(state);
	state->feedback_sum_delta_q6 = frame_feedback_delta(state->feedback_sum_bits,
						      state->scaled_gop_kibibits, 24);
	state->feedback_smoothed_delta_q6 = frame_feedback_delta(state->feedback_smoothed_bits,
							   state->scaled_gop_kibibits, 48);
	state->limit_delta_q6 = 0;
	delta = state->frame_delta_q6 + state->window_delta_q6 +
		state->feedback_sum_delta_q6 + state->feedback_smoothed_delta_q6;
	if (state->actual_window_bits <= state->target_bitrate && delta > 0 &&
	    qp >= (state->high_qp_threshold << 6)) {
		delta -= state->frame_delta_q6;
		state->frame_delta_q6 = 0;
		state->limit_delta_q6 = -6;
	}
	qp += delta + state->limit_delta_q6;
	if (state->last_intra && qp < state->last_intra_floor_q6 && state->gop_size > 1)
		qp = (qp + state->last_intra_floor_q6) >> 1;
	state->qp_q6 = clamp_t(s64, qp, min_qp, max_qp);
	state->current_qp = state->qp_q6 >> 6;
}

static const u32 bits_qp_weight[16] = {
	14, 15, 16, 18, 20, 22, 25, 28, 32, 36, 40, 44, 50, 56, 64, 72,
};

static const u32 bits_percent[100] = {
	99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
	99, 95, 90, 85, 80, 75, 72, 69, 66, 64,
	62, 60, 58, 57, 56, 55, 54, 53, 52, 51,
	50, 49, 48, 47, 47, 46, 46, 45, 45, 44,
	44, 43, 43, 43, 42, 42, 42, 41, 41, 41,
	40, 40, 40, 39, 39, 39, 38, 38, 38, 37,
	37, 37, 37, 37, 37, 37, 36, 36, 36, 36,
	36, 36, 36, 35, 35, 35, 34, 34, 34, 34,
	34, 33, 33, 33, 33, 33, 33, 33, 33, 33,
	32, 32, 32, 32, 32, 32, 32, 32, 32, 32,
};

static const u32 activity_qp_weight[16] = {
	6, 7, 8, 9, 10, 11, 13, 14, 16, 18, 20, 22, 25, 28, 32, 36,
};

static const u32 activity_percent[17] = {
	5, 5, 28, 40, 50, 57, 64, 70, 76, 81, 85, 89, 92, 95, 97, 99, 100,
};

static u32 motion_qp_index(u32 difference)
{
	if (difference & 0x80000000U)
		return 0;
	return difference > 15 ? 15 : difference;
}

static u32 motion_intra_weight(u32 historic_qp, u32 reference)
{
	if (historic_qp == U32_MAX)
		return 32;
	return bits_qp_weight[motion_qp_index(historic_qp + 8 - reference)];
}

static u32 motion_bit_ratio_q8(const struct v500_avbr_motion_state *state)
{
	u32 older_weight = motion_intra_weight(state->intra_qp[0], state->current_qp);
	u32 newer_weight = motion_intra_weight(state->intra_qp[1], older_weight);
	u64 older_bits = (u64)state->intra_bits[0] * older_weight;
	u64 newer_bits = (u64)state->intra_bits[1] * newer_weight;
	u64 intra_bits = (older_bits >> 5) + (newer_bits >> 5);
	u64 inter_bits = 0;
	u64 index;

	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++)
		inter_bits += state->inter_bits[i];
	if (!inter_bits || !intra_bits)
		return 255;
	index = div64_u64(intra_bits << 6, inter_bits) >> 4;
	if (index < 1)
		index = 1;
	if (index > 99)
		index = 99;
	return (bits_percent[index] << 8) / 100;
}

static u64 motion_trimmed_sum(const u32 history[static V500_AVBR_HISTORY])
{
	u32 smallest = history[0];
	u32 largest = history[0];
	u64 sum = 0;

	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++) {
		u32 sample = history[i];

		if (sample < smallest)
			smallest = sample;
		if (sample > largest)
			largest = sample;
		sum += sample;
	}
	return sum - smallest - largest;
}

static u32 motion_activity_ratio_q8(struct v500_avbr_motion_state *state)
{
	u64 primary = motion_trimmed_sum(state->primary_activity);
	u64 secondary;
	u32 factor;
	u64 index;
	u64 pct;

	if (!primary) {
		state->motion_percent = 100;
		return 256;
	}
	secondary = motion_trimmed_sum(state->secondary_activity);
	factor = activity_qp_weight[motion_qp_index(state->current_qp - 22)];
	index = div64_u64(secondary * factor, primary);
	if (!index)
		index = 1;
	if (index > 16)
		index = 16;
	pct = div64_u64(secondary * 100, primary);
	state->motion_percent = pct > U32_MAX ? U32_MAX : (u32)pct;
	return (activity_percent[index] << 8) / 100;
}

static u32 v500_avbr_moving_decision(struct v500_avbr_motion_state *state)
{
	u32 complement = 100 - state->sensitivity;
	u32 bits_bias = (state->sensitivity - 30) << 8;
	u32 activity_bias = (state->sensitivity - 5) << 8;
	u32 bits = motion_bit_ratio_q8(state);
	u32 activity = motion_activity_ratio_q8(state);

	state->bits_factor = (bits * complement + bits_bias) / 70;
	state->activity_factor = (activity * complement + activity_bias) / 95;
	state->combined_factor = (state->bits_factor + 1 + state->activity_factor) >> 1;
	return state->combined_factor;
}

static void v500_avbr_record_motion(struct v500_avbr_motion_state *state,
			    const struct v500_avbr_motion_feedback *feedback)
{
	if (feedback->intra) {
		state->intra_bits[0] = state->intra_bits[1];
		state->intra_qp[0] = state->intra_qp[1];
		state->intra_bits[1] = feedback->encoded_bits;
		state->intra_qp[1] = state->current_qp;
		return;
	}

	for (unsigned int i = 1; i < V500_AVBR_HISTORY; i++) {
		state->inter_bits[i - 1] = state->inter_bits[i];
		state->primary_activity[i - 1] = state->primary_activity[i];
		state->secondary_activity[i - 1] = state->secondary_activity[i];
	}
	state->inter_bits[V500_AVBR_HISTORY - 1] = feedback->encoded_bits;
	state->primary_activity[V500_AVBR_HISTORY - 1] = feedback->primary_activity;
	state->secondary_activity[V500_AVBR_HISTORY - 1] = feedback->secondary_activity;
}

static u32 target_divide_or_zero(u32 numerator, u32 denominator)
{
	/* Ref802's unsigned division helper returns zero after reporting divide-by-zero. */
	return denominator ? numerator / denominator : 0;
}

static int target_signed_less(u32 left, u32 right)
{
	const u32 sign = 0x80000000U;

	return (left ^ sign) < (right ^ sign);
}

static u32 target_frame_weight(struct v500_avbr_target_state *state)
{
	u32 weight = state->intra_weight;

	if (!state->intra)
		return state->inter_weight;
	if (state->gop_size == 1) {
		weight = 1;
	} else {
		if (target_signed_less(weight, state->intra_weight_min))
			weight = state->intra_weight_min;
		if (!target_signed_less(weight, state->intra_weight_max))
			weight = state->intra_weight_max;
	}
	state->intra_weight = weight;
	return weight;
}

static void v500_avbr_target_bits(struct v500_avbr_target_state *state,
			   u32 moving_factor_q8)
{
	u32 old_factor = state->factor_q8;
	u32 factor_floor = old_factor - 2;
	u32 factor = moving_factor_q8;
	u32 weight;
	u64 scaled_gop_bits;
	u64 weighted_bits;

	if (state->cached_bitrate != state->bitrate) {
		state->nominal_frame_bits = target_divide_or_zero(state->bitrate,
								  state->frames_per_second);
		state->cached_bitrate = state->bitrate;
	}
	state->gop_bits = (u64)state->nominal_frame_bits * state->gop_size;

	if (factor < factor_floor)
		factor = factor_floor;
	state->factor_q8 = factor;
	if (state->qp_q6 >= (state->factor_raise_qp << 6) && old_factor > factor) {
		u32 next_factor = old_factor + 1;

		/* The current frame still uses factor in this branch. */
		state->factor_q8 = target_signed_less(254, next_factor) ? 255 : next_factor;
	}
	state->scaled_bitrate = (u32)(((u64)state->bitrate * factor) >> 8);
	scaled_gop_bits = (state->gop_bits * factor) >> 8;
	state->scaled_gop_bits = scaled_gop_bits > U32_MAX ?
				 U32_MAX : (u32)scaled_gop_bits;
	state->scaled_gop_kibibits = (u32)min_t(u64, scaled_gop_bits >> 10,
						U32_MAX);
	if (!state->scaled_gop_kibibits)
		state->scaled_gop_kibibits = 1;

	weight = target_frame_weight(state);
	if (state->gop_size >= 1000) {
		u64 raw = (u64)state->nominal_frame_bits * weight;

		state->target_bits = raw > U32_MAX ? U32_MAX : (u32)raw;
	} else {
		/* The HAL helper recomputes the same gop_bits on a GOP cache miss. */
		state->cached_gop_size = state->gop_size;
		weighted_bits = scaled_gop_bits * weight;
		state->target_bits = frame_divide64_or_zero(weighted_bits,
							    state->gop_size - 1 +
							    state->intra_weight);
	}
	state->last_intra = state->intra != 0;
}

#define RC(image, offset) ((image)[(offset) / sizeof(u32)])

static u64 open_read_pair(const u32 *image, unsigned int offset)
{
	return RC(image, offset) | ((u64)RC(image, offset + 4) << 32);
}

static void open_set_qp(u32 *image, const struct histb_venc_avbr_stats *stats)
{
	struct v500_avbr_qp_state state = {
		.last_frame_bits = RC(image, 0x01c),
		.target_bitrate = RC(image, 0x040),
		.previous_target_bits = RC(image, 0x1168),
		.factor_q8 = RC(image, 0x13c),
		.min_qp = RC(image, 0x004),
		.max_qp = RC(image, 0x008),
		.gop_size = RC(image, 0x044),
		.qp_q6 = RC(image, 0x11a8),
		.high_qp_threshold = RC(image, 0x094),
		.last_intra = RC(image, 0x11e0),
		.last_intra_qp_q6 = RC(image, 0x1160),
		.last_intra_floor_q6 = RC(image, 0x1164),
		.nominal_frame_bits = RC(image, 0x080),
		.nominal_gop_bits = open_read_pair(image, 0x078),
		.intra_weight = RC(image, 0x11cc),
		.intra_delta = RC(image, 0x11d4),
		.actual_window_bits = stats->window_bits,
		.comparison_window_bits = stats->previous_window_bits,
		.scaled_bitrate = RC(image, 0x088),
		.scaled_gop_kibibits = RC(image, 0x090),
		.feedback_sum_bits = open_read_pair(image, 0x188),
		.feedback_smoothed_bits = open_read_pair(image, 0x190),
	};

	v500_avbr_select_qp(&state);
	RC(image, 0x11a8) = state.qp_q6;
	RC(image, 0x11b0) = state.current_qp;
	RC(image, 0x11d4) = state.intra_delta;
	RC(image, 0x1a0) = state.frame_delta_q6;
	RC(image, 0x1a4) = state.window_delta_q6;
	RC(image, 0x1a8) = state.feedback_sum_delta_q6;
	RC(image, 0x1ac) = state.feedback_smoothed_delta_q6;
	RC(image, 0x1b0) = state.limit_delta_q6;
}

static int open_set_weights(u32 *image)
{
	struct v500_avbr_weight_state state = {
		.last_frame_bits = RC(image, 0x01c),
		.gop_size = RC(image, 0x044),
		.last_intra = RC(image, 0x11e0),
		.intra_cursor = RC(image, 0x1200),
		.inter_cursor = RC(image, 0x1204),
		.intra_weight = RC(image, 0x11cc),
		.inter_weight = RC(image, 0x11d0),
	};
	int result;

	for (unsigned int i = 0; i < 2; i++)
		state.intra_history[i] = RC(image, 0x11e4 + 4 * i);
	for (unsigned int i = 0; i < 5; i++)
		state.inter_history[i] = RC(image, 0x11ec + 4 * i);
	result = v500_avbr_frame_weights(&state);
	RC(image, 0x1200) = state.intra_cursor;
	RC(image, 0x1204) = state.inter_cursor;
	RC(image, 0x11cc) = state.intra_weight;
	RC(image, 0x11d0) = state.inter_weight;
	for (unsigned int i = 0; i < 2; i++)
		RC(image, 0x11e4 + 4 * i) = state.intra_history[i];
	for (unsigned int i = 0; i < 5; i++)
		RC(image, 0x11ec + 4 * i) = state.inter_history[i];
	return result;
}

static u32 open_moving_factor(u32 *image)
{
	struct v500_avbr_motion_state state = {
		.current_qp = RC(image, 0x11b0),
		.sensitivity = RC(image, 0x034),
		.intra_bits = { RC(image, 0x098), RC(image, 0x09c) },
		.intra_qp = { RC(image, 0x0d8), RC(image, 0x0dc) },
	};
	u32 factor;

	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++) {
		state.inter_bits[i] = RC(image, 0x0b8 + 4 * i);
		state.primary_activity[i] = RC(image, 0x0f8 + 4 * i);
		state.secondary_activity[i] = RC(image, 0x118 + 4 * i);
	}
	factor = v500_avbr_moving_decision(&state);
	RC(image, 0x138) = state.motion_percent;
	RC(image, 0x1b4) = state.bits_factor;
	RC(image, 0x1b8) = state.activity_factor;
	RC(image, 0x1bc) = state.combined_factor;
	return factor;
}

static void open_set_target(u32 *image)
{
	struct v500_avbr_target_state state = {
		.bitrate = RC(image, 0x040),
		.frames_per_second = RC(image, 0x038),
		.gop_size = RC(image, 0x044),
		.intra = RC(image, 0x048),
		.qp_q6 = RC(image, 0x11a8),
		.factor_raise_qp = RC(image, 0x094),
		.intra_weight = RC(image, 0x11cc),
		.inter_weight = RC(image, 0x11d0),
		.intra_weight_min = RC(image, 0x11b8),
		.intra_weight_max = RC(image, 0x11bc),
		.cached_bitrate = RC(image, 0x132c),
		.cached_gop_size = RC(image, 0x1328),
		.nominal_frame_bits = RC(image, 0x080),
		.factor_q8 = RC(image, 0x13c),
	};

	v500_avbr_target_bits(&state, open_moving_factor(image));
	RC(image, 0x078) = (u32)state.gop_bits;
	RC(image, 0x07c) = (u32)(state.gop_bits >> 32);
	RC(image, 0x080) = state.nominal_frame_bits;
	RC(image, 0x088) = state.scaled_bitrate;
	RC(image, 0x08c) = state.scaled_gop_bits;
	RC(image, 0x090) = state.scaled_gop_kibibits;
	RC(image, 0x13c) = state.factor_q8;
	RC(image, 0x11ac) = state.target_bits;
	RC(image, 0x11cc) = state.intra_weight;
	RC(image, 0x11e0) = state.last_intra;
	RC(image, 0x1328) = state.cached_gop_size;
	RC(image, 0x132c) = state.cached_bitrate;
}

static void v500_avbr_finalize_open_qp(u32 *image)
{
	u32 qp = RC(image, 0x11b0);

	if (RC(image, 0x068)) {
		qp++;
		if (qp >= 35)
			qp = 35;
		if (qp < 23)
			qp = 23;
		RC(image, 0x068) = 0;
	}
	if (RC(image, 0x064))
		qp++;
	RC(image, 0x11b0) = clamp(qp, RC(image, 0x004), RC(image, 0x008));
}

static int v500_avbr_open_frame(u32 *image, const struct histb_venc_avbr_stats *stats)
{
	if (!image)
		return -1;
	if (RC(image, 0x1208)) {
		u32 qp = RC(image, 0x120c);

		RC(image, 0x1164) = qp + 128;
		RC(image, 0x11a8) = qp;
		RC(image, 0x11b0) = qp >> 6;
		return 0;
	}
	if (RC(image, 0x014) || !RC(image, 0x084))
		return V500_AVBR_OPEN_UNSUPPORTED;

	RC(image, 0x1314) = RC(image, 0x038);
	open_set_qp(image, stats);
	if (open_set_weights(image))
		return -1;
	open_set_target(image);
	v500_avbr_finalize_open_qp(image);
	return 0;
}

#undef RC

#define RC(image, offset) ((image)[(offset) / sizeof(u32)])

static u32 reset_divide_or_zero(u32 numerator, u32 denominator)
{
	return denominator ? numerator / denominator : 0;
}

static int reset_signed_less(u32 left, u32 right)
{
	const u32 sign = 0x80000000U;

	return (left ^ sign) < (right ^ sign);
}

static void reset_write_pair(u32 *image, unsigned int offset, u64 value)
{
	RC(image, offset) = (u32)value;
	RC(image, offset + 4) = (u32)(value >> 32);
}

static u32 reset_reset_target(u32 *image, u32 gop_size, u32 nominal_bits,
			     u64 gop_bits)
{
	u32 intra_weight = RC(image, 0x11cc);
	u32 frame_weight = 1;
	u64 weighted_bits;
	u32 target;

	if (RC(image, 0x048)) {
		if (gop_size == 1) {
			intra_weight = 1;
		} else {
			u32 minimum = RC(image, 0x11b8);
			u32 maximum = RC(image, 0x11bc);

			if (reset_signed_less(intra_weight, minimum))
				intra_weight = minimum;
			if (!reset_signed_less(intra_weight, maximum))
				intra_weight = maximum;
		}
		RC(image, 0x11cc) = intra_weight;
		frame_weight = intra_weight;
	}

	if (gop_size >= 1000) {
		u64 raw = (u64)nominal_bits * frame_weight;

		target = raw > U32_MAX ? U32_MAX : (u32)raw;
	} else {
		weighted_bits = gop_bits * frame_weight;
		target = frame_divide64_or_zero(weighted_bits,
						gop_size - 1 + intra_weight);
	}
	RC(image, 0x11e0) = RC(image, 0x048) != 0;
	return target;
}

static void reset_seed_qp(u32 *image, u32 target)
{
	static const struct {
		u32 lower;
		u32 qp;
	} seed[] = {
		{ 171, 7 }, { 121, 15 }, { 81, 20 }, { 41, 25 },
		{ 16, 30 }, { 6, 38 }, { 3, 40 }, { 0, 43 },
	};
	u32 numerator = target > 0x28f5c28U ? U32_MAX - 95 : 100 * target;
	u32 samples = (3 * RC(image, 0x00c) * RC(image, 0x010)) >> 1;
	u32 ratio = reset_divide_or_zero(numerator, samples);
	unsigned int index = 0;
	u32 qp;

	while (ratio < seed[index].lower)
		index++;
	qp = clamp(seed[index].qp, RC(image, 0x004), RC(image, 0x008));
	RC(image, 0x1164) = (qp + 2) << 6;
	RC(image, 0x11a8) = qp << 6;
	RC(image, 0x11b0) = qp;
	RC(image, 0x11b4) = qp;
}

static void reset_seed_feedback(u32 *image, u32 gop_size, u64 gop_bits)
{
	u32 ring_length = gop_size > 1000 ? 1000 : gop_size;

	RC(image, 0x098) = RC(image, 0x1210);
	RC(image, 0x09c) = RC(image, 0x1210);
	RC(image, 0x0d8) = U32_MAX;
	RC(image, 0x0dc) = U32_MAX;
	for (unsigned int i = 0; i < 8; i++) {
		RC(image, 0x0b8 + 4 * i) = RC(image, 0x1214);
		RC(image, 0x0f8 + 4 * i) = 0;
		RC(image, 0x118 + 4 * i) = 0;
		RC(image, 0x140 + 4 * i) = 0;
		RC(image, 0x160 + 4 * i) = 0;
	}
	RC(image, 0x180) = 0;
	RC(image, 0x184) = ring_length;
	reset_write_pair(image, 0x188, gop_bits);
	reset_write_pair(image, 0x190, gop_bits);
	RC(image, 0x13c) = 100;
	RC(image, 0x138) = 100;
	for (u32 i = 0; i < ring_length; i++)
		RC(image, 0x1c0 + 4 * i) = 0;
}

static int v500_avbr_open_reset_frame(u32 *image, struct histb_venc_avbr_stats *stats)
{
	u32 gop_size;
	u32 rate;
	u32 bitrate;
	u32 intra_weight;
	u32 maximum;
	u32 nominal_bits;
	u64 gop_bits;
	u32 bits_per_weight;
	u32 target;

	if (!image)
		return -1;
	if (!RC(image, 0x014) || !RC(image, 0x084) || RC(image, 0x1208) || RC(image, 0x038) > 60)
		return V500_AVBR_OPEN_UNSUPPORTED;
	gop_size = RC(image, 0x044);
	rate = RC(image, 0x038);
	bitrate = RC(image, 0x040);
	intra_weight = RC(image, 0x11b8);
	maximum = RC(image, 0x11bc);
	if (reset_signed_less(intra_weight, 8))
		intra_weight = 8;
	if (reset_signed_less(maximum, intra_weight))
		intra_weight = maximum;
	if (gop_size == 1)
		intra_weight = 1;
	RC(image, 0x11cc) = intra_weight;
	RC(image, 0x11d0) = 1;
	RC(image, 0x11d4) = 0;
	stats->balance_bits = (10ULL * bitrate) >> 3;
	RC(image, 0x11e0) = 1;
	RC(image, 0x1314) = rate;
	RC(image, 0x131c) = 0;
	RC(image, 0x1324) = rate;
	RC(image, 0x1328) = gop_size;
	RC(image, 0x132c) = bitrate;
	if (RC(image, 0x068))
		RC(image, 0x070) = 0;

	nominal_bits = reset_divide_or_zero(bitrate, rate);
	gop_bits = (u64)nominal_bits * gop_size;
	reset_write_pair(image, 0x078, gop_bits);
	RC(image, 0x080) = nominal_bits;
	RC(image, 0x090) = (u32)(gop_bits >> 10);
	for (unsigned int i = 0; i < 65; i++)
		RC(image, 0x1210 + 4 * i) = 0;
	bits_per_weight = frame_divide64_or_zero(gop_bits,
						 gop_size - 1 + intra_weight);
	RC(image, 0x1210) = bits_per_weight * intra_weight;
	stats->window_bits = RC(image, 0x1210);
	for (u32 i = 1; i < rate; i++) {
		RC(image, 0x1210 + 4 * i) = bits_per_weight;
		stats->window_bits += bits_per_weight;
	}
	stats->previous_window_bits = stats->window_bits;
	target = reset_reset_target(image, gop_size, nominal_bits, gop_bits);
	RC(image, 0x11ac) = target > 0x28f5c28U ? 0x28f5c28U : target;
	RC(image, 0x1200) = U32_MAX;
	RC(image, 0x1204) = U32_MAX;
	RC(image, 0x11e4) = target;
	RC(image, 0x11e8) = target;
	for (unsigned int i = 0; i < 5; i++)
		RC(image, 0x11ec + 4 * i) = reset_divide_or_zero(target, RC(image, 0x11cc));

	reset_seed_qp(image, target);
	reset_seed_feedback(image, gop_size, gop_bits);
	v500_avbr_finalize_open_qp(image);
	return 0;
}
#undef RC

static int v500_avbr_recode_needed(struct v500_avbr_recode_state *state)
{
	u64 overflow_threshold;

	if (!state)
		return -1;
	if (state->low_delay) {
		state->attempts = 0;
		return -1;
	}
	if (state->buffer_full || state->bits_overflow) {
		state->attempts++;
		return state->attempts ? 0 : -1;
	}
	if (state->attempts || state->avbr) {
		state->attempts = 0;
		return -1;
	}

	overflow_threshold = state->intra ? ((u64)3 * state->target_bits) >> 1 :
					    (u64)state->target_bits << 1;
	if ((u64)state->encoded_bits <= overflow_threshold)
		return -1;
	state->attempts = 1;
	return 0;
}

static u64 recode_next_threshold(u64 threshold)
{
	return (88ULL * threshold) >> 6;
}

static int v500_avbr_prepare_recode_qp(struct v500_avbr_recode_state *state)
{
	u64 estimate;
	u64 threshold;
	u64 cycle_check;
	u32 increase = 0;
	u32 saved_qp;
	u32 min_qp;
	u32 max_qp;

	if (!state)
		return -1;

	estimate = state->encoded_bits;
	if (state->buffer_full || state->bits_overflow)
		estimate = state->overflow_base * (state->attempts + 2ULL);
	threshold = state->target_bits;
	cycle_check = threshold;
	while (estimate >= threshold) {
		threshold = recode_next_threshold(threshold);
		increase += 64;
		/* Stop advancing the cycle check once it finds the factory exit. */
		if (estimate >= cycle_check)
			cycle_check = recode_next_threshold(cycle_check);
		if (estimate >= cycle_check)
			cycle_check = recode_next_threshold(cycle_check);
		if (estimate >= threshold && threshold == cycle_check)
			return V500_AVBR_RECODE_NO_PROGRESS;
	}

	min_qp = state->min_qp << 6;
	max_qp = state->max_qp << 6;
	saved_qp = state->qp_q6 + increase;
	if (saved_qp < min_qp)
		saved_qp = min_qp;
	if (saved_qp > max_qp)
		saved_qp = max_qp;
	state->saved_qp_q6 = saved_qp;
	return saved_qp == state->qp_q6 ? -1 : 0;
}

#define RC(image, offset) ((image)[(offset) / sizeof(u32)])

static void close_write_pair(u32 *image, unsigned int offset, u64 value)
{
	RC(image, offset) = (u32)value;
	RC(image, offset + 4) = (u32)(value >> 32);
}

static void close_fifo_write(struct v500_avbr_bit_fifo *fifo, u32 bits)
{
	if (!fifo->samples)
		return;
	fifo->total -= fifo->samples[fifo->cursor];
	fifo->total += bits;
	fifo->samples[fifo->cursor] = bits;
	fifo->cursor++;
	if (fifo->cursor >= fifo->capacity)
		fifo->cursor -= fifo->capacity;
}

static void close_advance_recent_average(u32 *image)
{
	u32 sum = 0;
	u32 count = 0;

	if (RC(image, 0x06c) == 1)
		RC(image, 0x1170) = RC(image, 0x118c);
	for (unsigned int i = 0x1188; i >= 0x1174; i -= 4) {
		u32 sample = RC(image, i - 4);

		RC(image, i) = sample;
		sum += sample;
		count += sample != 0;
	}
	if (!count)
		sum = 0;
	else if (sum & 0x80000000U)
		sum = 0 - ((0 - sum) / count);
	else
		sum /= count;
	RC(image, 0x118c) = sum;
}

static void close_advance_motion(u32 *image, u32 bits)
{
	struct v500_avbr_motion_state state = {
		.current_qp = RC(image, 0x11b0),
		.intra_bits = { RC(image, 0x098), RC(image, 0x09c) },
		.intra_qp = { RC(image, 0x0d8), RC(image, 0x0dc) },
	};
	struct v500_avbr_motion_feedback feedback = {
		.intra = RC(image, 0x048),
		.encoded_bits = bits,
		.primary_activity = RC(image, 0x024),
		.secondary_activity = RC(image, 0x028),
	};

	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++) {
		state.inter_bits[i] = RC(image, 0x0b8 + 4 * i);
		state.primary_activity[i] = RC(image, 0x0f8 + 4 * i);
		state.secondary_activity[i] = RC(image, 0x118 + 4 * i);
	}
	v500_avbr_record_motion(&state, &feedback);
	if (feedback.intra) {
		RC(image, 0x098) = state.intra_bits[0];
		RC(image, 0x09c) = state.intra_bits[1];
		RC(image, 0x0d8) = state.intra_qp[0];
		RC(image, 0x0dc) = state.intra_qp[1];
		return;
	}
	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++) {
		RC(image, 0x0b8 + 4 * i) = state.inter_bits[i];
		RC(image, 0x0f8 + 4 * i) = state.primary_activity[i];
		RC(image, 0x118 + 4 * i) = state.secondary_activity[i];
	}
	for (unsigned int i = 1; i < V500_AVBR_HISTORY; i++) {
		RC(image, 0x13c + 4 * i) = RC(image, 0x140 + 4 * i);
		RC(image, 0x15c + 4 * i) = RC(image, 0x160 + 4 * i);
	}
	RC(image, 0x15c) = RC(image, 0x030);
	RC(image, 0x17c) = RC(image, 0x02c);
}

static void close_advance_gop_statistics(u32 *image, u32 bits)
{
	u32 length = RC(image, 0x184);
	u32 cursor = RC(image, 0x180);
	u64 intra_average = ((u64)RC(image, 0x098) + RC(image, 0x09c)) >> 1;
	u64 inter_total = 0;
	u64 frame_count = length ? length - 1 : U64_MAX;
	u64 sum = 0;

	for (unsigned int i = 0; i < V500_AVBR_HISTORY; i++)
		inter_total += RC(image, 0x0b8 + 4 * i);
	RC(image, 0x1c0 + 4 * cursor) = bits;
	RC(image, 0x180) = cursor + 1 < length ? cursor + 1 : 0;
	for (u32 i = 0; i < length; i++)
		sum += RC(image, 0x1c0 + 4 * i);
	close_write_pair(image, 0x188, sum);
	close_write_pair(image, 0x190, frame_count * (inter_total >> 3) + intra_average);
}

static int v500_avbr_close_frame(u32 *image, struct v500_avbr_bit_fifo *fifo,
			  u32 *cadence_account, u32 *consecutive_inter)
{
	u32 bits;
	int fault;

	if (!image || !fifo || !cadence_account || !consecutive_inter)
		return -1;
	if (!RC(image, 0x084))
		return V500_AVBR_CLOSE_UNSUPPORTED;
	fault = RC(image, 0x058) || RC(image, 0x05c);
	if ((!fault || !RC(image, 0x014)) && fifo->samples &&
	    (!fifo->capacity || fifo->cursor >= fifo->capacity))
		return V500_AVBR_CLOSE_UNSUPPORTED;
	if (fault) {
		RC(image, 0x054)--;
		RC(image, 0x050) = RC(image, 0x050) ? RC(image, 0x050) - 1 : 2;
		RC(image, 0x04c) = !RC(image, 0x04c);
		if (!RC(image, 0x014))
			close_fifo_write(fifo, 0);
		RC(image, 0x01c) = RC(image, 0x116c);
		return -1;
	}
	if (RC(image, 0x184) > 1000 || RC(image, 0x180) >= 1000)
		return V500_AVBR_CLOSE_UNSUPPORTED;

	bits = RC(image, 0x01c);
	RC(image, 0x014) = 0;
	*cadence_account -= RC(image, 0x03c);
	*consecutive_inter = RC(image, 0x048) ? 0 : *consecutive_inter + 1;
	close_fifo_write(fifo, bits);
	close_advance_recent_average(image);
	close_advance_motion(image, bits);
	close_advance_gop_statistics(image, bits);
	RC(image, 0x116c) = bits;
	if (RC(image, 0x048))
		RC(image, 0x1160) = RC(image, 0x11a8);
	else
		RC(image, 0x1164) = RC(image, 0x11a8);
	RC(image, 0x1168) = RC(image, 0x11ac);
	return 0;
}
#undef RC

#define WORD(image, offset) ((image)[(offset) / sizeof(u32)])
#define RATE_HISTORY 0x1210
#define RATE_HISTORY_WORDS 65


static int v500_avbr_update_info(u32 *image, struct histb_venc_avbr_stats *stats)
{
	u32 rate = WORD(image, 0x1314);
	u32 cursor = WORD(image, 0x131c);
	u32 bits = WORD(image, 0x01c);
	u32 previous;
	u64 sum = stats->window_bits;
	bool replace = WORD(image, 0x1208) && stats->sample_slot != U32_MAX;
	bool rate_changed = rate != WORD(image, 0x1324);
	bool skip_intra = WORD(image, 0x048) && WORD(image, 0x044) > (WORD(image, 0x038) << 1);

	if (skip_intra)
		return 0;
	if (rate_changed) {
		u32 out_rate = WORD(image, 0x038);
		u32 seed;

		sum = WORD(image, 0x040);
		seed = out_rate ? div_u64(sum, out_rate) : 0;
		for (unsigned int i = 0; i < RATE_HISTORY_WORDS; i++)
			WORD(image, RATE_HISTORY + 4 * i) = seed;
		WORD(image, 0x1324) = rate;
		cursor = 0;
	}
	if (replace)
		cursor = stats->sample_slot;
	if (cursor >= RATE_HISTORY_WORDS)
		return V500_AVBR_UPDATE_UNSUPPORTED;
	if (!replace) {
		stats->sample_slot = cursor;
		stats->previous_window_bits = sum;
		WORD(image, 0x131c) = cursor + 1 < rate ? cursor + 1 : 0;
	}

	previous = WORD(image, RATE_HISTORY + 4 * cursor);
	stats->balance_bits += (s64)bits - (replace ? previous : WORD(image, 0x11ac));
	stats->window_bits = sum + bits - previous;
	WORD(image, RATE_HISTORY + 4 * cursor) = bits;
	return 0;
}

static u32 update_bitrate_ratio(u64 current_rate, u32 nominal)
{
	if (!nominal)
		return 0;
	if (current_rate > nominal)
		return frame_divide64_or_zero(100ULL * (current_rate - nominal),
					      nominal);
	return 0 - frame_divide64_or_zero(100ULL * (nominal - current_rate),
					  nominal);
}

static int v500_avbr_ingest_completion(u32 *channel, const u32 *report,
				       struct histb_venc_avbr_stats *stats)
{
	u32 *image = channel + 0x948 / sizeof(u32);
	int result;

	if (WORD(report, 0x00) || WORD(report, 0x04) || !WORD(report, 0x08))
		return V500_AVBR_REPORT_NO_FRAME;

	WORD(channel, 0x650) = WORD(report, 0x08);
	WORD(channel, 0x654) = WORD(report, 0x18);
	WORD(channel, 0x1ab8) = WORD(report, 0x1c);
	WORD(image, 0x058) = WORD(report, 0x0c);
	WORD(image, 0x05c) = WORD(report, 0x10);
	WORD(image, 0x01c) = WORD(report, 0x14);
	WORD(image, 0x020) = WORD(report, 0x18);
	for (unsigned int i = 0; i < 4; i++)
		WORD(image, 0x024 + 4 * i) = WORD(report, 0x020 + 4 * i);
	for (unsigned int i = 0; i < 16; i++) {
		WORD(channel, 0x658 + 4 * i) = WORD(report, 0x30 + 4 * i);
		WORD(channel, 0x698 + 4 * i) = WORD(report, 0x70 + 4 * i);
	}
	if (!WORD(report, 0x14) && !WORD(report, 0x0c) && !WORD(report, 0x10))
		return V500_AVBR_REPORT_CLOSE;

	WORD(channel, 0x235c) = update_bitrate_ratio(stats->window_bits, WORD(image, 0x040));
	result = v500_avbr_update_info(image, stats);
	return result ? result : V500_AVBR_REPORT_RECODE;
}

static int v500_avbr_prepare_completion_retry(u32 *channel, int parameters_ready)
{
	u32 *image = channel + 0x948 / sizeof(u32);
	struct v500_avbr_recode_state state = {
		.low_delay = WORD(image, 0x060),
		.buffer_full = WORD(image, 0x058),
		.bits_overflow = WORD(image, 0x05c),
		.avbr = WORD(image, 0x084),
		.intra = WORD(image, 0x048),
		.attempts = WORD(image, 0x1208),
		.target_bits = WORD(image, 0x11ac),
		.encoded_bits = WORD(image, 0x01c),
		.overflow_base = WORD(channel, 0x13c),
		.min_qp = WORD(image, 0x004),
		.max_qp = WORD(image, 0x008),
		.qp_q6 = WORD(image, 0x11a8),
		.saved_qp_q6 = WORD(image, 0x120c),
	};
	int result;

	WORD(image, 0x018) = state.overflow_base;
	result = v500_avbr_recode_needed(&state);
	if (!result)
		result = v500_avbr_prepare_recode_qp(&state);
	WORD(image, 0x120c) = state.saved_qp_q6;
	WORD(image, 0x1208) = !result && parameters_ready ? state.attempts : 0;
	if (result == V500_AVBR_RECODE_NO_PROGRESS)
		return V500_AVBR_UPDATE_UNSUPPORTED;
	return !result && parameters_ready ? 0 : -1;
}
#undef WORD
#undef RATE_HISTORY
#undef RATE_HISTORY_WORDS

#define WORD(image, offset) ((image)[(offset) / sizeof(u32)])
#define FIFO_DATA 0x844

static int attr_valid_rate_pair(const struct v500_avbr_attributes *attributes)
{
	return attributes->output_rate && attributes->output_rate <= attributes->input_rate &&
	       attributes->input_rate <= 60;
}

static int attr_changed_rate_pair(const u32 *channel, const struct v500_avbr_attributes *attributes)
{
	return WORD(channel, 0x980) != attributes->output_rate ||
	       WORD(channel, 0x984) != attributes->input_rate;
}

static void attr_prime_cadence_fifo(u32 *channel, const struct v500_avbr_attributes *attributes,
				    int store_cadence, struct histb_venc_avbr_stats *stats)
{
	u32 input_rate = attributes->input_rate;
	u32 output_rate = attributes->output_rate;
	u32 bits_per_output = attributes->bitrate / output_rate;
	u32 cadence = input_rate;
	u64 total = 0;

	WORD(channel, 0x82c) = FIFO_DATA;
	WORD(channel, 0x830) = input_rate;
	WORD(channel, 0x834) = 0;
	for (u32 i = 0; i < input_rate; i++) {
		u32 sample = 0;

		cadence += output_rate;
		if (cadence > input_rate) {
			cadence -= input_rate;
			sample = bits_per_output;
		}
		WORD(channel, FIFO_DATA + i * 4) = sample;
		total += sample;
	}
	stats->fifo_bits = total;
	if (store_cadence)
		WORD(channel, 0x500) = cadence;
}


static u32 v500_avbr_init_attributes(u32 *channel, const struct v500_avbr_attributes *attributes,
				     struct histb_venc_avbr_stats *stats)
{
	int store_cadence;

	if (!channel || !attributes)
		return V500_AVBR_ATTR_NULL;
	if (!attr_valid_rate_pair(attributes))
		return U32_MAX;
	store_cadence = attr_changed_rate_pair(channel, attributes);
	WORD(channel, 0x988) = attributes->bitrate;
	WORD(channel, 0x980) = attributes->output_rate;
	WORD(channel, 0x984) = attributes->input_rate;
	WORD(channel, 0x97c) = 5;
	WORD(channel, 0x9dc) = 30;
	attr_prime_cadence_fifo(channel, attributes, store_cadence, stats);
	WORD(channel, 0x95c) = 1;
	return 0;
}
#undef WORD
#undef FIFO_DATA

#endif /* HISTB_VENC_AVBR_MODEL_H */
