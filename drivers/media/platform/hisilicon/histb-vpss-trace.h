/* SPDX-License-Identifier: GPL-2.0-only */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM histb_vpss

#if !defined(_HISTB_VPSS_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _HISTB_VPSS_TRACE_H

#include <linux/tracepoint.h>

struct histb_ifmd_shadow_result;

/* WBC word 0x2300 followed by the 14 words at 0x2344..0x2378. */
#define HISTB_VPSS_IFMD_WBC_WORDS 15

TRACE_EVENT(histb_vpss_ifmd_job,
	TP_PROTO(u64 stream, u64 job, u64 field, u32 width, u32 height,
		 u8 slots, bool tff, bool bottom, bool prime, int status, u32 irq),
	TP_ARGS(stream, job, field, width, height,
		slots, tff, bottom, prime, status,
		irq),
	TP_STRUCT__entry(
		__field(u64, stream)
		__field(u64, job)
		__field(u64, field)
		__field(u32, width)
		__field(u32, height)
		__field(u8, slots)
		__field(bool, tff)
		__field(bool, bottom)
		__field(bool, prime)
		__field(int, status)
		__field(u32, irq)
	),
	TP_fast_assign(
		__entry->stream = stream;
		__entry->job = job;
		__entry->field = field;
		__entry->width = width;
		__entry->height = height;
		__entry->slots = slots;
		__entry->tff = tff;
		__entry->bottom = bottom;
		__entry->prime = prime;
		__entry->status = status;
		__entry->irq = irq;
	),
	TP_printk("stream=%llu job=%llu field=%llu width=%u height=%u slots=%u tff=%u bottom=%u prime=%u status=%d irq=%#x",
		  __entry->stream, __entry->job, __entry->field, __entry->width,
		  __entry->height, __entry->slots, __entry->tff, __entry->bottom,
		  __entry->prime, __entry->status, __entry->irq)
);

TRACE_EVENT(histb_vpss_ifmd_wbc,
	TP_PROTO(u64 stream, u64 job, u8 slot, u32 input_x, u32 input_width,
		 u32 crop_x, u32 output_x, u32 output_width, u32 ctrl, u32 dei,
		 u16 changed, const u32 *words),
	TP_ARGS(stream, job, slot, input_x, input_width,
		crop_x, output_x, output_width, ctrl, dei,
		changed, words),
	TP_STRUCT__entry(
		__field(u64, stream)
		__field(u64, job)
		__field(u8, slot)
		__field(u32, input_x)
		__field(u32, input_width)
		__field(u32, crop_x)
		__field(u32, output_x)
		__field(u32, output_width)
		__field(u32, ctrl)
		__field(u32, dei)
		__field(u16, changed)
		__array(u32, words, HISTB_VPSS_IFMD_WBC_WORDS)
	),
	TP_fast_assign(
		__entry->stream = stream;
		__entry->job = job;
		__entry->slot = slot;
		__entry->input_x = input_x;
		__entry->input_width = input_width;
		__entry->crop_x = crop_x;
		__entry->output_x = output_x;
		__entry->output_width = output_width;
		__entry->ctrl = ctrl;
		__entry->dei = dei;
		__entry->changed = changed;
		memcpy(__entry->words, words, sizeof(__entry->words));
	),
	TP_printk("stream=%llu job=%llu slot=%u input_x=%u input_width=%u crop_x=%u output_x=%u output_width=%u ctrl=%#x dei=%#x changed=%#x words=%s",
		  __entry->stream, __entry->job, __entry->slot, __entry->input_x,
		  __entry->input_width, __entry->crop_x, __entry->output_x,
		  __entry->output_width, __entry->ctrl, __entry->dei, __entry->changed,
		  __print_array(__entry->words, HISTB_VPSS_IFMD_WBC_WORDS, sizeof(u32)))
);

TRACE_EVENT(histb_vpss_ifmd_shadow,
	TP_PROTO(u64 stream, u64 job, u64 field, u32 width, u32 field_height,
		 bool bottom, const struct histb_ifmd_shadow_result *result),
	TP_ARGS(stream, job, field, width, field_height, bottom, result),
	TP_STRUCT__entry(
		__field(u64, stream)
		__field(u64, job)
		__field(u64, field)
		__field(u64, previous_field)
		__field(u32, width)
		__field(u32, field_height)
		__field(u32, actual)
		__field(u32, candidate)
		__field(u8, bottom)
		__field(u8, previous_bottom)
		__field(u8, previous_valid)
		__field(u8, changed)
		__field(u8, status)
		__array(u32, decision, IFMD_RESULT_WORDS)
	),
	TP_fast_assign(
		__entry->stream = stream;
		__entry->job = job;
		__entry->field = field;
		__entry->width = width;
		__entry->field_height = field_height;
		__entry->actual = result->actual;
		__entry->candidate = result->candidate;
		__entry->bottom = bottom;
		__entry->previous_field = result->previous_field;
		__entry->previous_bottom = result->previous_bottom;
		__entry->previous_valid = result->previous_valid;
		__entry->changed = result->changed;
		__entry->status = result->status;
		memcpy(__entry->decision, result->decision, sizeof(__entry->decision));
	),
	TP_printk("stream=%llu job=%llu field=%llu previous_field=%llu width=%u field_height=%u bottom=%u previous_bottom=%u previous_valid=%u changed=%u actual=%#x candidate=%#x status=%s decision=%s",
		  __entry->stream, __entry->job, __entry->field, __entry->previous_field,
		  __entry->width, __entry->field_height, __entry->bottom,
		  __entry->previous_bottom, __entry->previous_valid, __entry->changed,
		  __entry->actual, __entry->candidate,
		  __print_symbolic(__entry->status,
				   { HISTB_IFMD_SHADOW_UNSUPPORTED, "unsupported" },
				   { HISTB_IFMD_SHADOW_NO_MEMORY, "no-memory" },
				   { HISTB_IFMD_SHADOW_FAILED, "failed" },
				   { HISTB_IFMD_SHADOW_PRIME, "prime" },
				   { HISTB_IFMD_SHADOW_BAD_WINDOW, "field-window" },
				   { HISTB_IFMD_SHADOW_NO_PREVIOUS, "no-previous-sample" },
				   { HISTB_IFMD_SHADOW_FIELD_GAP, "field-gap" },
				   { HISTB_IFMD_SHADOW_REPEAT_PARITY, "repeat-parity" },
				   { HISTB_IFMD_SHADOW_DECISION, "decision" }),
		  __print_array(__entry->decision, IFMD_RESULT_WORDS, sizeof(u32)))
);

TRACE_EVENT(histb_vpss_ifmd_alternate,
	TP_PROTO(u64 stream, u32 sequence, u64 field, bool bottom, bool scratch,
		 bool force_prime, int status),
	TP_ARGS(stream, sequence, field, bottom, scratch, force_prime, status),
	TP_STRUCT__entry(
		__field(u64, stream)
		__field(u32, sequence)
		__field(u64, field)
		__field(u8, bottom)
		__field(u8, scratch)
		__field(u8, force_prime)
		__field(int, status)
	),
	TP_fast_assign(
		__entry->stream = stream;
		__entry->sequence = sequence;
		__entry->field = field;
		__entry->bottom = bottom;
		__entry->scratch = scratch;
		__entry->force_prime = force_prime;
		__entry->status = status;
	),
	TP_printk("stream=%llu sequence=%u field=%llu bottom=%u scratch=%u force_prime=%u status=%d",
		  __entry->stream, __entry->sequence, __entry->field, __entry->bottom,
		  __entry->scratch, __entry->force_prime, __entry->status)
);

#endif

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH ../../drivers/media/platform/hisilicon
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE histb-vpss-trace

#include <trace/define_trace.h>
