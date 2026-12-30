/* SPDX-License-Identifier: GPL-2.0-only */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM histb_venc

#if !defined(HISTB_VENC_AVBR_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define HISTB_VENC_AVBR_TRACE_H

#include <linux/tracepoint.h>

#include "histb-venc-avbr-policy.h"

TRACE_EVENT(histb_venc_avbr_report,
	TP_PROTO(const char *name, u64 id, u32 status, u64 pts, u32 target_bits,
		 u8 qp, bool intra, bool hevc, bool aborted,
		 const struct histb_venc_avbr_report *report),
	TP_ARGS(name, id, status, pts, target_bits, qp, intra, hevc, aborted, report),
	TP_STRUCT__entry(
		__string(device, name)
		__field(u64, id)
		__field(u32, status)
		__field(u64, pts)
		__field(u32, target_bits)
		__field(u8, qp)
		__field(bool, intra)
		__field(bool, hevc)
		__field(bool, aborted)
		__field(bool, has_report)
		__field(u8, route)
		__array(u32, words, HISTB_VENC_AVBR_WORDS)
	),
	TP_fast_assign(
		__assign_str(device);
		__entry->id = id;
		__entry->status = status;
		__entry->pts = pts;
		__entry->target_bits = target_bits;
		__entry->qp = qp;
		__entry->intra = intra;
		__entry->hevc = hevc;
		__entry->aborted = aborted;
		__entry->has_report = histb_venc_avbr_has_frame_report(status);
		__entry->route = histb_venc_avbr_route(report);
		memcpy(__entry->words, report, sizeof(*report));
	),
	TP_printk("dev=%s job=%llu status=%#x pts=%llu target=%u qp=%u intra=%u hevc=%u aborted=%u report=%u route=%u words=%s",
		  __get_str(device), __entry->id, __entry->status, __entry->pts,
		  __entry->target_bits, __entry->qp, __entry->intra, __entry->hevc,
		  __entry->aborted, __entry->has_report, __entry->route,
		  __print_array(__entry->words, HISTB_VENC_AVBR_WORDS, sizeof(u32)))
);

TRACE_EVENT(histb_venc_avbr_result,
	TP_PROTO(const char *name, u64 id, u32 sequence, u32 payload, bool done),
	TP_ARGS(name, id, sequence, payload, done),
	TP_STRUCT__entry(
		__string(device, name)
		__field(u64, id)
		__field(u32, sequence)
		__field(u32, payload)
		__field(bool, done)
	),
	TP_fast_assign(
		__assign_str(device);
		__entry->id = id;
		__entry->sequence = sequence;
		__entry->payload = payload;
		__entry->done = done;
	),
	TP_printk("dev=%s job=%llu sequence=%u payload=%u done=%u", __get_str(device),
		  __entry->id, __entry->sequence, __entry->payload, __entry->done)
);

TRACE_EVENT(histb_venc_avbr_policy,
	TP_PROTO(const char *name, u64 id, const struct histb_venc_avbr_job *job,
		 const struct histb_venc_avbr_prediction *decision),
	TP_ARGS(name, id, job, decision),
	TP_STRUCT__entry(
		__string(device, name)
		__field(u64, id)
		__field(u32, seq)
		__field(u32, actual_qp)
		__field(u32, actual_target)
		__field(u32, bitrate)
		__field(u32, fps)
		__field(u32, gop)
		__field(u32, stream_slots)
		__field(u32, slot_bytes)
		__field(u32, qp)
		__field(u32, qp_q6)
		__field(u32, target_bits)
		__field(u32, retry_base_bytes)
		__field(u32, retry_qp)
		__field(u32, retry_q6)
		__field(bool, hevc)
		__field(bool, intra)
		__field(bool, reset)
		__field(bool, retry_checked)
		__field(bool, retry)
		__field(u8, outcome)
	),
	TP_fast_assign(
		__assign_str(device);
		__entry->id = id;
		__entry->seq = job->sequence;
		__entry->actual_qp = job->actual_qp;
		__entry->actual_target = job->actual_target;
		__entry->bitrate = job->config.bitrate;
		__entry->fps = job->config.fps;
		__entry->gop = job->config.gop;
		__entry->stream_slots = job->stream_slots;
		__entry->slot_bytes = job->slot_bytes;
		__entry->qp = decision->qp;
		__entry->qp_q6 = decision->qp_q6;
		__entry->target_bits = decision->target_bits;
		__entry->retry_base_bytes = decision->retry_base_bytes;
		__entry->retry_qp = decision->retry_qp;
		__entry->retry_q6 = decision->retry_q6;
		__entry->hevc = job->config.hevc;
		__entry->intra = job->intra;
		__entry->reset = decision->reset;
		__entry->retry_checked = decision->retry_checked;
		__entry->retry = decision->retry;
		__entry->outcome = decision->outcome;
	),
	TP_printk("dev=%s job=%llu seq=%u hevc=%u intra=%u reset=%u outcome=%u rate=%u/%u gop=%u slots=%u slot=%u actual=%u/%u predicted=%u/%u q6=%u retry_base=%u retry_checked=%u retry=%u qp=%u q6=%u",
		  __get_str(device), __entry->id, __entry->seq, __entry->hevc,
		  __entry->intra, __entry->reset, __entry->outcome, __entry->bitrate,
		  __entry->fps, __entry->gop, __entry->stream_slots, __entry->slot_bytes,
		  __entry->actual_qp, __entry->actual_target, __entry->qp, __entry->target_bits,
		  __entry->qp_q6,
		  __entry->retry_base_bytes, __entry->retry_checked, __entry->retry,
		  __entry->retry_qp, __entry->retry_q6)
);

#endif /* HISTB_VENC_AVBR_TRACE_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH ../../drivers/media/platform/hisilicon
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE histb-venc-avbr-trace
#include <trace/define_trace.h>
