// SPDX-License-Identifier: GPL-2.0-only
#include <linux/string.h>

#include "histb-venc-avbr-model.h"
#include "histb-venc-avbr-policy.h"
#include "histb-venc-rc.h"

#define WORD(image, offset) ((image)[(offset) / sizeof(u32)])
#define RC(channel) ((channel) + 0x948 / sizeof(u32))

static bool same_config(const struct histb_venc_avbr_config *a,
			const struct histb_venc_avbr_config *b)
{
	return a->width == b->width && a->height == b->height && a->bitrate == b->bitrate &&
	       a->fps == b->fps && a->gop == b->gop && a->hevc == b->hevc;
}

static u32 avbr_qp_bias(const struct histb_venc_avbr_job *job)
{
	return job->intra && job->config.hevc ? 2 : 0;
}

static bool supported(const struct histb_venc_avbr_job *job)
{
	const struct histb_venc_avbr_config *config = &job->config;

	return config->bitrate && config->fps && config->fps <= 60 &&
	       config->gop && config->gop <= 1000 &&
	       config->width >= 256 && config->width <= 1920 &&
	       config->height >= 128 && config->height <= 1088 && job->actual_qp <= 51 &&
	       (job->stream_slots == 1 || job->stream_slots == 4) &&
	       config->min_qp <= config->max_qp && config->max_qp <= 51;
}

static int seed_policy(struct histb_venc_avbr_policy *policy,
		       const struct histb_venc_avbr_config *config)
{
	u32 *channel = policy->channel;
	struct v500_avbr_attributes attrs = {
		.bitrate = config->bitrate,
		.output_rate = config->fps,
		.input_rate = config->fps,
		.gop = config->gop,
	};

	memset(channel, 0, V500_AVBR_CHANNEL_WORDS * sizeof(u32));
	WORD(channel, 0x954) = config->width;
	WORD(channel, 0x958) = config->height;
	WORD(channel, 0x98c) = config->gop;
	WORD(channel, 0x9cc) = 1;
	WORD(channel, 0x1b00) = 3;
	WORD(channel, 0x1b04) = 200;
	return v500_avbr_init_attributes(channel, &attrs, &policy->stats) ? -1 : 0;
}

static u32 picture_qp(u32 qp, const struct histb_venc_avbr_job *job)
{
	qp -= min(qp, avbr_qp_bias(job));
	return clamp(qp, job->config.min_qp, job->config.max_qp);
}

static u32 list_retry_base(u32 target_bits, u32 stream_slots)
{
	u64 bits = (u64)(stream_slots == 4 ? 20 : 15) * target_bits;
	u64 bytes = ((bits >> 3) + 63) & ~63ULL;

	/* Ref802 list_buf_get_write_buf stores a frame estimate in bytes. */
	return bytes > U32_MAX ? U32_MAX : (u32)bytes;
}

/* CBR shares the V500 retry thresholds, but keeps its own GOP and bit history. */
u8 histb_venc_cbr_retry_qp(const struct histb_venc_rc_decision *rc, u32 bits, bool overflow,
			   u32 slots, u32 retries)
{
	struct v500_avbr_recode_state state = {
		.intra = rc->intra,
		.attempts = retries,
		.target_bits = rc->target_bits,
		.encoded_bits = bits,
		.buffer_full = overflow,
		.min_qp = rc->min_qp,
		.max_qp = rc->max_qp,
		.qp_q6 = rc->start_qp << 6,
	};

	if (overflow)
		state.overflow_base = list_retry_base(rc->target_bits, slots);
	if (v500_avbr_recode_needed(&state) || v500_avbr_prepare_recode_qp(&state))
		return rc->start_qp;
	return state.saved_qp_q6 >> 6;
}

void histb_venc_avbr_begin(struct histb_venc_avbr_policy *policy,
			  const struct histb_venc_avbr_job *job)
{
	u32 *image = RC(policy->channel);
	struct histb_venc_avbr_prediction *decision = &policy->decision;
	bool continuous = policy->valid && !job->reset &&
			  job->sequence == policy->job.sequence + 1 &&
			  same_config(&policy->job.config, &job->config);
	u32 bias = avbr_qp_bias(job);
	int result;

	policy->valid = false;
	policy->staged = false;
	policy->fault = false;
	policy->job = *job;
	policy->stats.sample_slot = U32_MAX;
	*decision = (struct histb_venc_avbr_prediction) { .intra = job->intra };
	if (!supported(job))
		return;
	if (!continuous && !job->intra) {
		decision->outcome = HISTB_VENC_AVBR_WAIT_INTRA;
		return;
	}
	decision->outcome = HISTB_VENC_AVBR_MODEL_ERROR;
	if (!continuous && seed_policy(policy, &job->config))
		return;

	WORD(image, 0x048) = job->intra;
	WORD(image, 0x06c) = job->intra ? 0 : WORD(policy->channel, 0x508) + 1;
	WORD(policy->channel, 0x500) += job->config.fps;
	/* The HEVC intra model works two QP steps above picture QP. */
	WORD(image, 0x004) = job->config.min_qp + bias;
	WORD(image, 0x008) = job->config.max_qp + bias;
	decision->reset = WORD(image, 0x014) != 0;
	if (decision->reset)
		result = v500_avbr_open_reset_frame(image, &policy->stats);
	else
		result = v500_avbr_open_frame(image, &policy->stats);
	if (result || !WORD(image, 0x11ac))
		return;
	decision->qp_q6 = WORD(image, 0x11a8);
	decision->qp = picture_qp(WORD(image, 0x11b0), job);
	decision->target_bits = WORD(image, 0x11ac);
	decision->retry_base_bytes = list_retry_base(decision->target_bits, job->stream_slots);
	WORD(policy->channel, 0x13c) = decision->retry_base_bytes;
	decision->outcome = HISTB_VENC_AVBR_PREPARED;
}

void histb_venc_avbr_stage_ex(struct histb_venc_avbr_policy *policy,
			      const struct histb_venc_avbr_report *report,
			      bool keep_retry)
{
	u32 words[V500_AVBR_REPORT_WORDS];
	u32 *image = RC(policy->channel);
	struct histb_venc_avbr_prediction *decision = &policy->decision;
	u32 observed_qp = policy->job.actual_qp;
	int result;

	if (decision->outcome != HISTB_VENC_AVBR_PREPARED || policy->staged)
		return;
	memcpy(words, report, sizeof(words));
	result = v500_avbr_ingest_completion(policy->channel, words, &policy->stats);
	if (result == V500_AVBR_REPORT_NO_FRAME)
		return;
	if (result == V500_AVBR_UPDATE_UNSUPPORTED) {
		decision->outcome = HISTB_VENC_AVBR_MODEL_ERROR;
		return;
	}
	policy->staged = true;
	policy->fault = report->buffer_full || report->bits_overflow;
	/* History receives measured bits from the QP that Linux actually programmed. */
	WORD(image, 0x11b0) = observed_qp;
	if (observed_qp != decision->qp) {
		observed_qp += avbr_qp_bias(&policy->job);
		WORD(image, 0x11a8) = observed_qp << 6;
	}
	if (result != V500_AVBR_REPORT_RECODE)
		return;
	decision->retry_checked = true;
	if (!v500_avbr_prepare_completion_retry(policy->channel, true)) {
		decision->retry = true;
		decision->retry_q6 = WORD(image, 0x120c);
		decision->retry_qp = picture_qp(decision->retry_q6 >> 6, &policy->job);
		if (!keep_retry)
			/* Shadow mode discards the faulted attempt. */
			WORD(image, 0x1208) = 0;
	}
}

void histb_venc_avbr_stage(struct histb_venc_avbr_policy *policy,
			  const struct histb_venc_avbr_report *report)
{
	histb_venc_avbr_stage_ex(policy, report, false);
}

bool histb_venc_avbr_retry_open(struct histb_venc_avbr_policy *policy)
{
	u32 *image = RC(policy->channel);

	if (policy->decision.outcome != HISTB_VENC_AVBR_PREPARED ||
	    !policy->decision.retry || !WORD(image, 0x1208))
		return false;
	if (v500_avbr_open_frame(image, &policy->stats))
		return false;
	policy->decision.qp_q6 = WORD(image, 0x11a8);
	policy->decision.qp = picture_qp(WORD(image, 0x11b0), &policy->job);
	policy->job.actual_qp = policy->decision.qp;
	policy->staged = false;
	policy->fault = false;
	policy->decision.retry = false;
	policy->decision.retry_checked = false;
	return true;
}

void histb_venc_avbr_abort_retry(struct histb_venc_avbr_policy *policy)
{
	if (!policy)
		return;
	WORD(RC(policy->channel), 0x1208) = 0;
}

void histb_venc_avbr_end(struct histb_venc_avbr_policy *policy, bool done)
{
	u32 *channel = policy->channel;
	struct v500_avbr_bit_fifo fifo = {
		.samples = &WORD(channel, 0x844),
		.capacity = WORD(channel, 0x830),
		.cursor = WORD(channel, 0x834),
		.total = policy->stats.fifo_bits,
	};
	int result;

	if (policy->decision.outcome != HISTB_VENC_AVBR_PREPARED)
		return;
	if (!policy->staged || (!done && !policy->fault)) {
		policy->decision.outcome = HISTB_VENC_AVBR_MISSING_RESULT;
		return;
	}
	result = v500_avbr_close_frame(RC(channel), &fifo,
				       &WORD(channel, 0x500), &WORD(channel, 0x508));
	WORD(channel, 0x834) = fifo.cursor;
	policy->stats.fifo_bits = fifo.total;
	if (result != (policy->fault ? -1 : 0)) {
		policy->decision.outcome = HISTB_VENC_AVBR_MODEL_ERROR;
		return;
	}
	if (policy->fault) {
		policy->decision.outcome = HISTB_VENC_AVBR_FAULT;
		return;
	}
	policy->valid = true;
	policy->decision.outcome = WORD(RC(channel), 0x01c) ? HISTB_VENC_AVBR_ACCEPTED :
							  HISTB_VENC_AVBR_ZERO_ACCEPTED;
}
