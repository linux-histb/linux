/* SPDX-License-Identifier: GPL-2.0-only */
/* Generated from the independently replayed CM311-5 IFMD model. */
#ifndef HISTB_VPSS_IFMD_MODEL_H
#define HISTB_VPSS_IFMD_MODEL_H

#include <linux/limits.h>
#include <linux/stddef.h>
#include <linux/types.h>

static const u16 ifmd22_cadence_offsets[34] = {
	[0] = 0x2300,
	[1] = 0x2354,
	[2] = 0x2358,
	[3] = 0x235c,
	[4] = 0x2360,
	[5] = 0x2364,
	[6] = 0x2368,
	[7] = 0x236c,
	[8] = 0x2370,
	[10] = 0x2374,
	[11] = 0x2378,
	[30] = 0x2344,
	[31] = 0x2348,
	[32] = 0x234c,
	[33] = 0x2350,
};

#define IFMD_WBC_RECORD_SIZE 0x2520
#define IFMD_WBC_SPLIT_RECORDS 5

struct ifmd22_state {
	s32 history[5];
	s32 previous_mean;
	s32 mean;
	s32 cut_accumulator;
	s32 previous_weighted_motion;
	s32 rejection_run;
	s32 paired_difference;
	s32 paired_match;
	u8 reserved0[0x28];
	s8 field_confidence[2];
	u8 reserved1[2];
	u32 locked;
	u32 prefer_motion_adaptive;
	s8 motion_confidence;
	u8 reserved2[3];
};

static void ifmd22_step(const u32 stats[34], u32 field,
		 struct ifmd22_state *state, u32 asymmetric,
		 u32 horizontal_scale, u32 vertical_scale);

#define IFMD32_HISTORY_SIZE 16
#define IFMD32_PHASES 5

struct ifmd32_result {
	u32 locked;
	u32 high_motion;
	u8 confidence;
	u8 phase_zero;
	u8 phase_code;
};

struct ifmd32_state {
	u32 history[IFMD32_HISTORY_SIZE];
	unsigned int read;
	unsigned int write;
	unsigned int count;
	int previous_phase;
	s32 score[IFMD32_PHASES];
	struct ifmd32_result result;
};

static void ifmd32_init(struct ifmd32_state *state);

/* One completed field. field is the value chosen by the caller's field policy. */
static void ifmd32_step(struct ifmd32_state *state, u32 sample, u32 motion_a,
		 u32 motion_b, bool reject, u32 field);

static inline u32 ifmd32_sample(const u32 stats[34])
{
	return 2U * (stats[31] + 2U * stats[32] + 4U * stats[33]);
}

#define IFMD_SCENE_HISTORY_SIZE 6

static bool ifmd_scene_step(u32 history[IFMD_SCENE_HISTORY_SIZE], u32 sample);

enum ifmd_field_action {
	IFMD_FIELD_FIRST,
	IFMD_FIELD_CACHED,
	IFMD_FIELD_PROCESS,
};

enum ifmd_detect22_action {
	IFMD_DETECT22_OFF,
	IFMD_DETECT22_STEP,
	IFMD_DETECT22_KEEP_LOCK,
	IFMD_DETECT22_FORCE_LOCK,
};

enum ifmd_detect32_action {
	IFMD_DETECT32_OFF,
	IFMD_DETECT32_STEP,
	IFMD_DETECT32_CLEAR_HISTORY,
};

struct ifmd_field_policy {
	bool started;
	u8 field[3];
	u8 detected_order[3];
	/* Outer offsets 0x1c4 and 0x1d0, in oldest-to-newest order. */
	u32 phase_flag[3];
	s32 hold_flag[3];
};

struct ifmd_field_input {
	/* Inverted top-first hint and incoming source field code. */
	u32 order_hint;
	u32 incoming_field;
	/* Input +0x30 and +0x44, respectively. */
	bool use_latest_field;
	bool cache_only;
	/* Input +0x34 and +0x38. The normal manager supplies zero. */
	u32 phase_flag;
	s32 hold_flag;
	bool enable22;
	bool enable32;
	bool ip_detect;
	/* Keep the full +0x48 value. The IP branch distinguishes 0, 1 and others. */
	u32 source_copy_hint;
	bool film_rate_hint;
	s32 field_height;
	s32 width;
	u32 rate;
	u32 rate_min;
	u32 rate_max;
};

struct ifmd_field_decision {
	enum ifmd_field_action action;
	enum ifmd_detect22_action detect22;
	enum ifmd_detect32_action detect32;
	bool detector_field;
	bool direction;
	/* Signed index into the outer history. -1 selects the leaf result. */
	int history32_index;
};

static void ifmd_field_init(struct ifmd_field_policy *state);
static struct ifmd_field_decision ifmd_field_begin(struct ifmd_field_policy *state,
					    const struct ifmd_field_input *input);
/* Call only for IFMD_FIELD_PROCESS after the chosen field order is known. */
static void ifmd_field_finish(struct ifmd_field_policy *state,
		       const struct ifmd_field_input *input,
		       bool auto_order, u32 field_order);

enum ifmd_mode {
	IFMD_MODE_VIDEO,
	IFMD_MODE_32,
	IFMD_MODE_22,
};

struct ifmd_selection {
	enum ifmd_mode mode;
	bool direction_match;
	bool copy;
	bool edge_smooth;
};

/*
 * Arbitration consumes the current 2:2 signal and the delayed 3:2 result.
 * field_direction and delay are the values derived from outer field history.
 */
static struct ifmd_selection ifmd_select(enum ifmd_mode previous, bool lock22, bool lock32,
				  unsigned int phase_code, bool field_direction,
				  unsigned int delay, u32 output_mode);

#define IFMD_ORDER_REGIONS 16
#define IFMD_DELAYED_RESULTS 5
#define IFMD_RESULT_WORDS 7

struct ifmd_pipeline_input {
	struct ifmd_field_input field;
	u32 output_mode;
	u32 field_order_mode;
	u32 cadence_stats[34];
	/* Raw manager statistics 34 through 36 and 38 through 53. */
	u32 order_stats[3];
	u32 region_stats[IFMD_ORDER_REGIONS];
};

/* One VPSS PQ instance. Initializing or resetting a handle leaves this shared state alone. */
struct ifmd_pipeline_shared {
	u32 ip_mode;
	u32 rate_min;
	u32 rate_max;
	unsigned int order_evidence;
	unsigned int previous_order_evidence[3];
	bool tuning_loaded;
};

struct ifmd_pipeline {
	struct ifmd_field_policy field;
	struct ifmd22_state cadence22;
	struct ifmd32_state cadence32;
	struct ifmd32_result delayed32[IFMD_DELAYED_RESULTS];
	u32 scene_history[IFMD_SCENE_HISTORY_SIZE];
	bool scene[2];
	u16 regions[IFMD_ORDER_REGIONS][2];
	s32 order_score;
	u32 order;
	unsigned int order_evidence; /* Used by the single-stream entry point. */
	enum ifmd_mode mode;
	u32 cached[IFMD_RESULT_WORDS];
};

static void ifmd_pipeline_init(struct ifmd_pipeline *state);




/*
 * Supply a zero-initialized shared instance to handles in the same VPSS PQ subsystem.
 * Callers serialize updates. Until PQ tuning is loaded, rate bounds come from the input.
 * Result order is direction, copy, 2:2 marker, edge, scene, field order, film type.
 */
static void ifmd_pipeline_step_shared(struct ifmd_pipeline *state, struct ifmd_pipeline_shared *shared,
			       const struct ifmd_pipeline_input *input, u32 output[IFMD_RESULT_WORDS]);

/* VPSS DEI control at command offset 0x1000. Each input supplies one bit. */
#define IFMD_DEI_DIR_MATCH_MASK (3U << 18)
#define IFMD_DEI_EDGE_SMOOTH_MASK (1U << 20)
#define IFMD_DEI_COPY_MASK (3U << 28)

static inline u32 ifmd_dei_control(u32 control, u32 dir_match,
					u32 copy, u32 edge_smooth,
					u32 field_mode)
{
	/* The factory exposes auto (0), FIR (1) and copy (2). */
	if (field_mode == 1 || field_mode == 2)
		copy = field_mode == 2;

	return (control & ~(IFMD_DEI_DIR_MATCH_MASK | IFMD_DEI_EDGE_SMOOTH_MASK |
			    IFMD_DEI_COPY_MASK)) |
	       (dir_match & 1) * IFMD_DEI_DIR_MATCH_MASK |
	       (edge_smooth & 1) * IFMD_DEI_EDGE_SMOOTH_MASK |
	       (copy & 1) * IFMD_DEI_COPY_MASK;
}

_Static_assert(offsetof(struct ifmd22_state, field_confidence) == 0x58,
	       "field confidence offset");
_Static_assert(offsetof(struct ifmd22_state, locked) == 0x5c,
	       "lock offset");
_Static_assert(offsetof(struct ifmd22_state, motion_confidence) == 0x64,
	       "motion confidence offset");
_Static_assert(sizeof(struct ifmd22_state) == 0x68, "state size");


struct ifmd22_decision {
	int delta;
	bool rejected;
	bool reset;
};

static s32 ifmd22_min(s32 a, s32 b)
{
	return a < b ? a : b;
}

static s32 ifmd22_max(s32 a, s32 b)
{
	return a > b ? a : b;
}

/* Interpret a 32-bit ARM register as signed after arithmetic modulo 2^32. */
static s32 ifmd22_signed_word(u32 word)
{
	return word <= S32_MAX ? (s32)word : -1 - (s32)(U32_MAX - word);
}

static s32 ifmd22_abs_diff(s32 a, s32 b)
{
	u32 difference = (u32)a - (u32)b;

	return ifmd22_signed_word(ifmd22_signed_word(difference) < 0 ? 0U - difference : difference);
}

static struct ifmd22_decision low_motion_decision(const u32 stats[34],
						  const struct ifmd22_state *state,
						  s32 current_motion, s32 paired,
						  s32 difference, bool asymmetric)
{
	s32 earlier = ifmd22_signed_word(stats[1]);
	s32 later = ifmd22_signed_word(stats[2]);
	s32 earlier_other_field = ifmd22_signed_word(stats[3]);
	s32 later_other_field = ifmd22_signed_word(stats[4]);
	s32 rejection = state->rejection_run + 1;

	if (earlier > 5499 || earlier > (later ? later : 20))
		return (struct ifmd22_decision){ .rejected = true, .reset = true };
	if ((!asymmetric && (earlier_other_field > 5499 ||
			     earlier_other_field > ifmd22_signed_word(stats[4] + 150))) ||
	    (current_motion > 39 && current_motion >= ifmd22_signed_word(2U * paired)))
		return (struct ifmd22_decision){ .rejected = true, .reset = true };
	if (difference > 80 &&
	    ifmd22_abs_diff(paired, difference) > ifmd22_signed_word(2U * ifmd22_min(paired, difference) + 50) &&
	    state->previous_weighted_motion > 10) {
		if (state->locked || state->previous_weighted_motion > 5000)
			return (struct ifmd22_decision){ -rejection, true, false };
		return (struct ifmd22_decision){ .rejected = true };
	}
	if (later <= 1000)
		return (struct ifmd22_decision){ -1, true, false };
	if (ifmd22_signed_word(8U * stats[1]) < ifmd22_signed_word(2U * stats[2]) &&
	    (asymmetric || later_other_field > ifmd22_signed_word(2U * stats[3]))) {
		if (later > 9000)
			return (struct ifmd22_decision){ .delta = 1 };
		return (struct ifmd22_decision){ .rejected = true };
	}
	if (!state->locked)
		return (struct ifmd22_decision){ -1, true, false };
	if (ifmd22_signed_word(8U * stats[1]) > ifmd22_signed_word(4U * stats[2]) &&
	    (asymmetric || ifmd22_signed_word(8U * stats[3]) > ifmd22_signed_word(2U * stats[4])))
		rejection *= 2;
	return (struct ifmd22_decision){ -rejection, true, false };
}

static struct ifmd22_decision field_motion_decision(const u32 stats[34],
						    const struct ifmd22_state *state,
						    s32 current_motion, s32 paired,
						    s32 difference)
{
	if (ifmd22_signed_word(3U * current_motion) > ifmd22_signed_word(2U * paired))
		return (struct ifmd22_decision){ .rejected = true, .reset = true };
	if (difference > ifmd22_signed_word(5U * paired) / 2 ||
	    (difference > 1000 && ifmd22_signed_word(5U * difference) >= ifmd22_signed_word(7U * paired)))
		return (struct ifmd22_decision){ -1, true, false };
	if (current_motion > 99)
		return (struct ifmd22_decision){ -ifmd22_min(current_motion / 100, 5), true, false };
	if ((ifmd22_signed_word((u32)current_motion * paired) <= 7 ||
	     ifmd22_signed_word(2U * difference) < 8 * ifmd22_max(current_motion, 10)) &&
	    ifmd22_abs_diff(paired, difference) >
		    ifmd22_signed_word((u32)ifmd22_max(ifmd22_signed_word(2U * ifmd22_min(paired, difference)), 150) + 50) &&
	    state->previous_weighted_motion > 10)
		return (struct ifmd22_decision){ -5, true, false };
	if (ifmd22_signed_word(2U * paired) > ifmd22_signed_word(8U * current_motion) &&
	    (ifmd22_signed_word(8U * current_motion) < ifmd22_signed_word(2U * difference) ||
	     state->previous_weighted_motion <= 9)) {
		if (ifmd22_signed_word(stats[33] + 100) < ifmd22_signed_word(4U * current_motion))
			return (struct ifmd22_decision){ -15, true, false };
		return (struct ifmd22_decision){ .delta = 1 };
	}
	/* At this point stats[7] is either paired or current_motion, which is <= 99. */
	if (current_motion > ifmd22_signed_word((u32)paired + 150))
		return (struct ifmd22_decision){ state->locked ? -1 : -3, true, false };
	return (struct ifmd22_decision){ .rejected = true };
}

static void ifmd22_step(const u32 stats[34], u32 field,
		 struct ifmd22_state *state, u32 asymmetric,
		 u32 horizontal_scale, u32 vertical_scale)
{
	struct ifmd22_decision decision;
	unsigned int slot = field ? 0 : 1;
	s32 current_motion, paired, difference;
	s32 confidence, travel, luma_motion;
	u32 sum, scale, current_detail, opposite_detail;

	if (field) {
		current_motion = ifmd22_signed_word(stats[6]);
		paired = ifmd22_signed_word(stats[7]);
		difference = ifmd22_signed_word(stats[8]);
		state->paired_match = paired;
		state->paired_difference = difference;
	} else {
		current_motion = ifmd22_signed_word(stats[7]);
		paired = state->paired_match;
		difference = state->paired_difference;
	}

	if (current_motion <= 80 && paired <= 80)
		decision = low_motion_decision(stats, state, current_motion, paired,
					       difference, asymmetric);
	else
		decision = field_motion_decision(stats, state, current_motion, paired, difference);
	confidence = decision.reset ? 0 : state->field_confidence[slot] + decision.delta;
	scale = (horizontal_scale * vertical_scale) >> 16;
	current_detail = (scale * stats[field ? 10 : 11]) >> 2;
	opposite_detail = (scale * stats[field ? 11 : 10]) >> 2;
	if (!(opposite_detail > 400 && current_detail < 30) &&
	    ifmd22_signed_word(16 * current_detail) > 127)
		confidence -= 5;
	state->field_confidence[slot] = ifmd22_max(0, ifmd22_min((s8)confidence, 32));
	state->rejection_run = decision.rejected ? ifmd22_max(0, ifmd22_min(state->rejection_run + 1, 50)) : 0;

	if (state->field_confidence[0] > 24 && state->field_confidence[1] > 24)
		state->locked = 1;
	else if (state->field_confidence[0] <= 19 || state->field_confidence[1] <= 19)
		state->locked = 0;

	sum = stats[0];
	for (int i = 4; i > 0; i--) {
		state->history[i] = state->history[i - 1];
		sum += state->history[i];
	}
	state->history[0] = ifmd22_signed_word(stats[0]);
	state->mean = ifmd22_signed_word(sum) / 5;
	travel = ifmd22_signed_word((u32)state->mean + state->cut_accumulator - state->previous_mean);
	state->previous_mean = state->mean;
	state->cut_accumulator = state->locked ? ifmd22_max(-3000, ifmd22_min(travel, 3000)) : 0;
	if (state->locked && travel >= 1000) {
		state->field_confidence[0] = 0;
		state->field_confidence[1] = 0;
		state->locked = 0;
	}

	confidence = ifmd22_max(0, ifmd22_min(state->motion_confidence, 100));
	luma_motion = ifmd22_signed_word(stats[2] - stats[1]);
	if (luma_motion > 100000)
		confidence += 10;
	else if (ifmd22_signed_word((u32)paired - current_motion) > 1000 && luma_motion > 20000)
		confidence += 6;
	else
		confidence -= 5;
	state->motion_confidence = confidence;
	state->prefer_motion_adaptive = confidence <= 59;
	state->previous_weighted_motion =
		ifmd22_signed_word(stats[30] + 2 * stats[31] + 4 * stats[32] + 8 * stats[33]);
}

static s32 ifmd32_signed_word(u32 word)
{
	return word <= S32_MAX ? (s32)word : -1 - (s32)(U32_MAX - word);
}

static bool phase_matches(const u32 window[IFMD32_PHASES], unsigned int phase,
			  s32 minimum, s32 maximum)
{
	unsigned int repeat = IFMD32_PHASES - 1 - phase;

	if (ifmd32_signed_word(window[repeat]) != minimum)
		return false;
	for (unsigned int i = 0; i < IFMD32_PHASES; i++) {
		if (i != repeat && ifmd32_signed_word(window[i] << 5) <= maximum)
			return false;
	}
	return true;
}

static void ifmd32_init(struct ifmd32_state *state)
{
	*state = (struct ifmd32_state){ .previous_phase = -1 };
}

static void ifmd32_step(struct ifmd32_state *state, u32 sample, u32 motion_a,
		 u32 motion_b, bool reject, u32 field)
{
	struct ifmd32_result *result = &state->result;
	u32 window[IFMD32_PHASES];
	s32 minimum = S32_MAX, second = S32_MAX, maximum = S32_MIN;
	int raw_phase = -1, accepted = -1;

	state->history[state->write] = sample;
	state->write = (state->write + 1) % IFMD32_HISTORY_SIZE;
	if (state->count < IFMD32_PHASES - 1) {
		state->count++;
		state->previous_phase = -1;
		result->locked = 0;
		result->confidence = 0;
		result->phase_zero = 0;
		return;
	}

	for (unsigned int i = 0; i < IFMD32_PHASES; i++) {
		s32 value;

		window[i] = state->history[(state->read + i) % IFMD32_HISTORY_SIZE];
		value = ifmd32_signed_word(window[i]);
		if (value < minimum) {
			second = minimum;
			minimum = value;
		} else if (value < second) {
			second = value;
		}
		if (value > maximum)
			maximum = value;
	}
	state->read = (state->read + 1) % IFMD32_HISTORY_SIZE;

	if (second >= ifmd32_signed_word((u32)minimum << 1)) {
		for (int phase = 0; phase < IFMD32_PHASES; phase++) {
			if (!phase_matches(window, phase, minimum, maximum))
				continue;
			raw_phase = phase;
			if (phase == state->previous_phase + 1 ||
			    state->previous_phase == phase + IFMD32_PHASES - 1)
				accepted = phase;
		}
	}

	result->high_motion = ifmd32_signed_word(motion_a) > 64 && ifmd32_signed_word(motion_b) > 64;
	if (accepted < 0 || reject || result->high_motion) {
		/* The ARM leaf narrows the decremented confidence to a signed byte. */
		u8 confidence = (u8)(result->confidence - 1);

		if (result->high_motion || confidence >= 128)
			confidence = 0;
		else if (confidence > 4)
			confidence = 4;
		for (unsigned int i = 0; i < IFMD32_PHASES; i++)
			state->score[i] = confidence;
		result->locked = 0;
		result->confidence = confidence;
		result->phase_zero = 0;
		result->phase_code = 0;
		state->previous_phase = raw_phase;
		return;
	}

	s32 score = ifmd32_signed_word((u32)state->score[accepted] + 1);

	if (score < 0)
		score = 0;
	else if (score > 5)
		score = 5;
	if (score >= 4) {
		for (int phase = 0; phase < IFMD32_PHASES; phase++) {
			if (phase != accepted)
				state->score[phase] = 3;
		}
	}
	state->score[accepted] = score;
	result->locked = score >= 4;
	result->confidence = (u8)score;
	result->phase_zero = accepted == 0;
	result->phase_code = accepted + (field == (u32)(accepted & 1) ? 0 : IFMD32_PHASES);
	state->previous_phase = accepted;
}

static s32 ifmd_scene_signed_word(u32 word)
{
	return word <= S32_MAX ? (s32)word : -1 - (s32)(U32_MAX - word);
}

static bool ifmd_scene_step(u32 history[IFMD_SCENE_HISTORY_SIZE], u32 sample)
{
	s32 minimum = S32_MAX, maximum = S32_MIN;
	u32 sum = 0;

	for (unsigned int i = 0; i < IFMD_SCENE_HISTORY_SIZE; i++) {
		u32 word = history[i];
		s32 value = ifmd_scene_signed_word(word);

		if (value < minimum)
			minimum = value;
		if (value > maximum)
			maximum = value;
		sum += word;
		if (i)
			history[i - 1] = word;
	}
	history[IFMD_SCENE_HISTORY_SIZE - 1] = sample;

	/* The ARM sum and subtraction wrap before the signed divide. */
	s32 inner_mean = ifmd_scene_signed_word(sum - (u32)minimum - (u32)maximum) / 4;
	s32 limit = 2 * inner_mean;

	if (limit < 200000)
		limit = 200000;
	return ifmd_scene_signed_word(sample) > limit;
}

static void ifmd_field_init(struct ifmd_field_policy *state)
{
	*state = (struct ifmd_field_policy) {
		.field = { U8_MAX, U8_MAX, U8_MAX },
		.detected_order = { U8_MAX, U8_MAX, U8_MAX },
	};
}

/* Values outside the two known field-order encodings are mismatches. */
static bool field_mismatch(u32 left, u32 right)
{
	return (left || right) && (left != 1 || right != 1);
}

static enum ifmd_detect22_action detect22(const struct ifmd_field_policy *state,
					  const struct ifmd_field_input *input)
{
	bool film_rate = input->film_rate_hint && input->width > 720 &&
			 input->rate >= input->rate_min && input->rate < input->rate_max;
	bool source_copy = input->source_copy_hint == 1;

	if (!input->enable22)
		return IFMD_DETECT22_OFF;
	if (input->ip_detect ? (source_copy || (!input->source_copy_hint && film_rate)) :
	    (film_rate || (source_copy && input->field_height <= 288)))
		return IFMD_DETECT22_FORCE_LOCK;
	if (state->phase_flag[0])
		return IFMD_DETECT22_KEEP_LOCK;
	return IFMD_DETECT22_STEP;
}

static struct ifmd_field_decision ifmd_field_begin(struct ifmd_field_policy *state,
					    const struct ifmd_field_input *input)
{
	struct ifmd_field_decision result = { .action = IFMD_FIELD_PROCESS };
	unsigned int order_index = input->use_latest_field ? 2 : 1;
	int history_index = input->use_latest_field ? 1 : 2;

	if (!state->started) {
		state->started = true;
		return (struct ifmd_field_decision) { .action = IFMD_FIELD_FIRST };
	}
	if (input->cache_only)
		return (struct ifmd_field_decision) { .action = IFMD_FIELD_CACHED };

	if (state->detected_order[0] == U8_MAX || state->detected_order[1] == U8_MAX ||
	    state->detected_order[2] == U8_MAX) {
		state->detected_order[0] = input->order_hint;
		state->detected_order[1] = input->order_hint;
		state->detected_order[2] = input->order_hint;
	}
	if (state->field[0] == U8_MAX || state->field[1] == U8_MAX ||
	    state->field[2] == U8_MAX) {
		state->field[0] = input->use_latest_field ? !input->order_hint : input->order_hint;
		state->field[1] = input->use_latest_field ? input->order_hint : !input->order_hint;
		state->field[2] = state->field[0];
	}
	result.detector_field = field_mismatch(state->detected_order[order_index],
					       state->field[order_index]);
	if (input->use_latest_field)
		result.direction = field_mismatch(input->order_hint, input->incoming_field);
	else
		result.direction = field_mismatch(state->detected_order[2], state->field[2]);

	state->phase_flag[0] = state->phase_flag[1];
	state->phase_flag[1] = state->phase_flag[2];
	state->phase_flag[2] = input->phase_flag;
	state->hold_flag[0] = state->hold_flag[1];
	state->hold_flag[1] = state->hold_flag[2];
	state->hold_flag[2] = input->hold_flag;

	result.detect22 = detect22(state, input);
	if (input->enable32 && !state->phase_flag[0]) {
		result.detect32 = state->hold_flag[0] <= 1 ?
				  IFMD_DETECT32_STEP : IFMD_DETECT32_CLEAR_HISTORY;
	}
	result.history32_index = history_index - !!state->phase_flag[1] -
				 !!state->phase_flag[2];
	return result;
}

static void ifmd_field_finish(struct ifmd_field_policy *state,
		       const struct ifmd_field_input *input,
		       bool auto_order, u32 field_order)
{
	state->detected_order[0] = state->detected_order[1];
	state->detected_order[1] = state->detected_order[2];
	if (auto_order && field_order != 2)
		state->detected_order[2] = field_order;
	state->field[0] = state->field[1];
	state->field[1] = state->field[2];
	state->field[2] = input->incoming_field;
}

static struct ifmd_selection ifmd_select(enum ifmd_mode previous, bool lock22, bool lock32,
				  unsigned int phase_code, bool field_direction,
				  unsigned int delay, u32 output_mode)
{
	static const bool directions[] = { 0, 1, 0, 1, 0, 0, 1, 0, 1, 0 };
	struct ifmd_selection result = { 0 };

	if (lock32 && (previous != IFMD_MODE_22 || !lock22)) {
		result.mode = IFMD_MODE_32;
		if (output_mode <= 1)
			result.direction_match = directions[(phase_code + output_mode + 1) % 10];
	} else {
		result.mode = lock22 ? IFMD_MODE_22 : IFMD_MODE_VIDEO;
		result.direction_match = field_direction != (bool)(delay & 1);
		result.edge_smooth = lock22;
	}
	result.copy = result.mode != IFMD_MODE_VIDEO;
	return result;
}

static s32 ifmd_pipeline_signed_word(u32 word)
{
	return word <= S32_MAX ? (s32)word : -1 - (s32)(U32_MAX - word);
}

static s32 ifmd_pipeline_clamp(s32 value, s32 low, s32 high)
{
	if (value < low)
		return low;
	if (value > high)
		return high;
	return value;
}

static s32 order_margin(s32 value)
{
	return value > 254 ? value / 5 : 50;
}

static bool distinctly_above(s32 value, s32 other)
{
	return value > ifmd_pipeline_signed_word((u32)other + order_margin(other));
}

static bool distinctly_below(s32 value, s32 other)
{
	return value < ifmd_pipeline_signed_word((u32)other - order_margin(other));
}

static unsigned int active_regions(struct ifmd_pipeline *state,
				   const struct ifmd_pipeline_input *input, u32 area)
{
	unsigned int active = 0;

	for (unsigned int i = 0; i < IFMD_ORDER_REGIONS; i++) {
		u16 *history = state->regions[i];

		/* Factory shifts the three halfwords, tests, then writes the new sample. */
		active += (area >> 11) > history[0] && (area >> 11) > history[1];
		history[1] = history[0];
		history[0] = (u16)input->region_stats[i];
	}
	return active;
}

static void accumulate_order(struct ifmd_pipeline *state, struct ifmd_pipeline_shared *shared,
			     s32 a, s32 b, s32 c, u32 area, unsigned int active)
{
	s32 scale = (s32)((IFMD_ORDER_REGIONS - active) * (area >> 14) / 16 * 3 / 2);
	s32 vote = ifmd_pipeline_signed_word((u32)a - (u32)b) / (scale < 6 ? 6 : scale);
	unsigned int evidence = 0;
	s32 high = a > b ? a : b;
	s32 low = a < b ? a : b;
	bool a_above = distinctly_above(a, b > c ? b : c);
	bool b_above = distinctly_above(b, a > c ? a : c);
	bool c_above = distinctly_above(c, high);
	bool a_below = distinctly_below(a, b < c ? b : c);
	bool b_below = distinctly_below(b, a < c ? a : c);
	bool c_below = distinctly_below(c, low);
	bool positive_vote = a_above && !b_below;

	if (vote > 0 && distinctly_above(a, b))
		evidence = 1;
	if (vote < 0 && distinctly_above(b, a))
		evidence = 2;
	if (evidence != shared->order_evidence ||
	    (high > 100 && ifmd_pipeline_signed_word(100U * ((u32)high - (u32)low)) / high <= 19))
		vote = 0;
	for (unsigned int i = 0; i < 3; i++)
		shared->previous_order_evidence[i] = shared->order_evidence;
	shared->order_evidence = evidence;
	vote = ifmd_pipeline_clamp(vote, -500, 500);

	if (vote < -20 || vote > 20) {
		if (positive_vote) {
			if (vote < 50)
				vote = 50;
		} else if (b_above && !a_below && vote >= -50) {
			vote = -50;
		}
	}
	if (c_above || b_below || a_below)
		vote = 0;
	if (!a_above && !b_above && !c_above && !a_below && !b_below && !c_below)
		vote = ifmd_pipeline_clamp(vote, -50, 50);
	if ((vote > -50 && vote < 50) || (vote <= 99 && c <= 1))
		vote = 0;

	state->order_score = ifmd_pipeline_clamp(state->order_score + vote, -1000, 1000);
	if (state->order_score > 200)
		state->order = 0;
	if (state->order_score < -200)
		state->order = 1;
}

static u32 field_order(struct ifmd_pipeline *state, struct ifmd_pipeline_shared *shared,
			    const struct ifmd_pipeline_input *input,
			    const struct ifmd_field_decision *decision)
{
	u32 area = (u32)input->field.width * (u32)input->field.field_height;
	unsigned int active = active_regions(state, input, area);
	unsigned int index = input->field.use_latest_field ? 2 : 1;
	u8 previous_order = state->field.detected_order[index];
	unsigned int first = previous_order == 1 ? 1 : 0;

	if (input->field_order_mode == 2)
		return 0;
	if (input->field_order_mode == 3)
		return 1;
	if (input->field_order_mode != 1 || state->field.phase_flag[0])
		return 2;
	if (input->output_mode == 2)
		state->order = 2;
	else if (decision->detector_field)
		accumulate_order(state, shared, ifmd_pipeline_signed_word(input->order_stats[first]),
				 ifmd_pipeline_signed_word(input->order_stats[1 - first]),
				 ifmd_pipeline_signed_word(input->order_stats[2]), area, active);
	return state->order;
}

static bool detect_scene(struct ifmd_pipeline *state, bool field, u32 sample)
{
	bool reject;

	state->scene[field] = ifmd_scene_step(state->scene_history, sample);
	reject = field && state->scene[0] && state->scene[1];

	state->scene[field] = ifmd_scene_step(state->scene_history, sample);
	return reject;
}

static bool step22(struct ifmd_pipeline *state, const struct ifmd_pipeline_input *input,
		   const struct ifmd_field_decision *decision)
{
	if (decision->detect22 == IFMD_DETECT22_OFF)
		return false;
	if (decision->detect22 == IFMD_DETECT22_FORCE_LOCK)
		return true;
	if (decision->detect22 == IFMD_DETECT22_STEP)
		ifmd22_step(input->cadence_stats, decision->detector_field, &state->cadence22,
			    input->output_mode, input->field.width, input->field.field_height);
	return state->cadence22.locked == 1;
}

static struct ifmd32_result step32(struct ifmd_pipeline *state,
				   const struct ifmd_pipeline_input *input,
				   const struct ifmd_field_decision *decision,
				   u32 sample, bool scene)
{
	struct ifmd32_result *history = state->delayed32;
	struct ifmd32_state *leaf = &state->cadence32;

	if (!input->field.enable32)
		return (struct ifmd32_result){ 0 };
	if (decision->detect32 == IFMD_DETECT32_CLEAR_HISTORY) {
		for (unsigned int i = 0; i < IFMD_DELAYED_RESULTS; i++)
			history[i] = (struct ifmd32_result){ 0 };
		for (unsigned int i = 0; i < IFMD32_PHASES; i++)
			leaf->score[i] = 0;
		return history[0];
	}
	if (decision->detect32 == IFMD_DETECT32_STEP) {
		ifmd32_step(leaf, sample, input->cadence_stats[10], input->cadence_stats[11],
			    scene, decision->detector_field);
		if (history[3].locked == 1 && !leaf->result.locked) {
			for (unsigned int i = 1; i < IFMD_DELAYED_RESULTS; i++) {
				history[i].locked = 0;
				history[i].confidence = 2;
			}
		}
		for (unsigned int i = 0; i < IFMD_DELAYED_RESULTS - 1; i++)
			history[i] = history[i + 1];
		history[IFMD_DELAYED_RESULTS - 1] = leaf->result;
	}
	return decision->history32_index < 0 ? leaf->result : history[decision->history32_index];
}

static void ifmd_pipeline_init(struct ifmd_pipeline *state)
{
	*state = (struct ifmd_pipeline){ .order = 2 };
	ifmd_field_init(&state->field);
	ifmd32_init(&state->cadence32);
}


static void ifmd_pipeline_step_shared(struct ifmd_pipeline *state, struct ifmd_pipeline_shared *shared,
			       const struct ifmd_pipeline_input *input, u32 output[IFMD_RESULT_WORDS])
{
	static const u32 film_types[] = { U32_MAX, 32, 22 };
	struct ifmd_field_input field = input->field;
	struct ifmd_field_decision decision;

	field.ip_detect = shared->ip_mode == 1;
	if (shared->tuning_loaded) {
		field.rate_min = shared->rate_min;
		field.rate_max = shared->rate_max;
	}
	decision = ifmd_field_begin(&state->field, &field);

	if (decision.action == IFMD_FIELD_FIRST)
		state->cached[5] = input->field.order_hint;
	if (decision.action == IFMD_FIELD_PROCESS) {
		u32 sample = ifmd32_sample(input->cadence_stats);
		u32 order = field_order(state, shared, input, &decision);
		bool scene = detect_scene(state, decision.detector_field, sample);
		bool lock22 = step22(state, input, &decision);
		struct ifmd32_result delayed = step32(state, input, &decision, sample, scene);
		struct ifmd_selection selection = ifmd_select(state->mode, lock22, delayed.locked == 1,
				delayed.phase_code, decision.direction, input->field.use_latest_field ? 1 : 2,
				input->output_mode);

		state->mode = selection.mode;
		state->cached[0] = selection.direction_match;
		state->cached[1] = selection.copy;
		state->cached[2] = selection.mode == IFMD_MODE_22;
		state->cached[3] = selection.edge_smooth;
		state->cached[4] = scene;
		state->cached[5] = order;
		state->cached[6] = film_types[selection.mode];
		ifmd_field_finish(&state->field, &input->field, input->field_order_mode == 1, order);
	}
	for (unsigned int i = 0; i < IFMD_RESULT_WORDS; i++)
		output[i] = state->cached[i];
}

#endif /* HISTB_VPSS_IFMD_MODEL_H */
