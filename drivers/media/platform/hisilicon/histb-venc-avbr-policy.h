/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VENC_AVBR_POLICY_H
#define HISTB_VENC_AVBR_POLICY_H

#include "histb-venc-avbr-report.h"

enum histb_venc_avbr_outcome {
	HISTB_VENC_AVBR_UNSUPPORTED,
	HISTB_VENC_AVBR_WAIT_INTRA,
	HISTB_VENC_AVBR_MODEL_ERROR,
	HISTB_VENC_AVBR_PREPARED,
	HISTB_VENC_AVBR_ACCEPTED,
	HISTB_VENC_AVBR_ZERO_ACCEPTED,
	HISTB_VENC_AVBR_FAULT,
	HISTB_VENC_AVBR_MISSING_RESULT,
};

struct histb_venc_avbr_config {
	u32 width;
	u32 height;
	u32 bitrate;
	u32 fps;
	u32 gop;
	u32 min_qp;
	u32 max_qp;
	bool hevc;
};

struct histb_venc_avbr_job {
	struct histb_venc_avbr_config config;
	u32 sequence;
	u32 actual_qp;
	u32 actual_target;
	u32 slot_bytes;
	u32 stream_slots;
	bool intra;
	bool reset;
};

struct histb_venc_avbr_prediction {
	u32 qp;
	u32 qp_q6;
	u32 target_bits;
	u32 retry_base_bytes;
	u32 retry_qp;
	u32 retry_q6;
	bool reset;
	bool retry_checked;
	bool retry;
	bool intra;
	enum histb_venc_avbr_outcome outcome;
};

/* The replay image has only one 32-bit word per rolling total. */
struct histb_venc_avbr_stats {
	u64 window_bits;
	u64 previous_window_bits;
	u64 fifo_bits;
	s64 balance_bits;
	/* A recode replaces only a sample inserted for this picture. */
	u32 sample_slot;
};

struct histb_venc_avbr_policy {
	u32 channel[0x2360 / sizeof(u32)];
	struct histb_venc_avbr_stats stats;
	struct histb_venc_avbr_job job;
	struct histb_venc_avbr_prediction decision;
	bool valid;
	bool staged;
	bool fault;
};

struct histb_venc_rc_decision;

u8 histb_venc_cbr_retry_qp(const struct histb_venc_rc_decision *rc, u32 bits, bool overflow,
			   u32 slots, u32 retries);
void histb_venc_avbr_begin(struct histb_venc_avbr_policy *policy,
			  const struct histb_venc_avbr_job *job);
void histb_venc_avbr_stage(struct histb_venc_avbr_policy *policy,
			  const struct histb_venc_avbr_report *report);
void histb_venc_avbr_stage_ex(struct histb_venc_avbr_policy *policy,
			      const struct histb_venc_avbr_report *report,
			      bool keep_retry);
bool histb_venc_avbr_retry_open(struct histb_venc_avbr_policy *policy);
void histb_venc_avbr_abort_retry(struct histb_venc_avbr_policy *policy);
void histb_venc_avbr_end(struct histb_venc_avbr_policy *policy, bool done);

#endif /* HISTB_VENC_AVBR_POLICY_H */
