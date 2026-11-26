/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2011-2020, The Linux Foundation. All rights reserved.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM kgsl

#if !defined(_KGSL_GAME_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _KGSL_GAME_TRACE_H

#include <linux/tracepoint.h>

#include "kgsl_device.h"

TRACE_EVENT(kgsl_issueibcmds,

	TP_PROTO(struct kgsl_device *device, unsigned int context_id,
		 unsigned int numibs, unsigned int timestamp,
		 unsigned long flags, int result, unsigned int type),

	TP_ARGS(device, context_id, numibs, timestamp, flags, result, type),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned int, drawctxt_id)
		__field(unsigned int, numibs)
		__field(unsigned int, timestamp)
		__field(unsigned long, flags)
		__field(int, result)
		__field(unsigned int, drawctxt_type)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->drawctxt_id = context_id;
		__entry->numibs = numibs;
		__entry->timestamp = timestamp;
		__entry->flags = flags;
		__entry->result = result;
		__entry->drawctxt_type = type;
	),

	TP_printk("d_name=%s ctx=%u numibs=%u ts=%u flags=%lx result=%d type=%u",
		  __get_str(device_name), __entry->drawctxt_id, __entry->numibs,
		  __entry->timestamp, __entry->flags, __entry->result,
		  __entry->drawctxt_type)
);

TRACE_EVENT(kgsl_mmu_pagefault,

	TP_PROTO(struct kgsl_device *device, unsigned long page,
		 unsigned int pt, const char *name, const char *op),

	TP_ARGS(device, page, pt, name, op),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned long, page)
		__field(unsigned int, pt)
		__string(name, name)
		__string(op, op)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->page = page;
		__entry->pt = pt;
		__assign_str(name, name);
		__assign_str(op, op);
	),

	TP_printk("d_name=%s page=%lx pt=%u op=%s name=%s",
		  __get_str(device_name), __entry->page, __entry->pt,
		  __get_str(op), __get_str(name))
);

TRACE_EVENT(kgsl_mem_sync_cache,

	TP_PROTO(struct kgsl_mem_entry *mem_entry, u64 offset, u64 length,
		 unsigned int op),

	TP_ARGS(mem_entry, offset, length, op),

	TP_STRUCT__entry(
		__field(u64, gpuaddr)
		__field(u64, offset)
		__field(u64, length)
		__field(unsigned int, id)
		__field(unsigned int, op)
		__field(pid_t, tgid)
	),

	TP_fast_assign(
		__entry->gpuaddr = mem_entry->memdesc.gpuaddr;
		__entry->offset = offset;
		__entry->length = length;
		__entry->id = mem_entry->id;
		__entry->op = op;
		__entry->tgid = mem_entry->priv ?
			pid_nr(mem_entry->priv->pid) : 0;
	),

	TP_printk("gpuaddr=%llx offset=%llu length=%llu id=%u op=%x tgid=%d",
		  __entry->gpuaddr, __entry->offset, __entry->length,
		  __entry->id, __entry->op, __entry->tgid)
);

TRACE_EVENT(kgsl_gpubusy,

	TP_PROTO(struct kgsl_device *device, u64 busy, u64 elapsed),

	TP_ARGS(device, busy, elapsed),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(u64, busy)
		__field(u64, elapsed)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->busy = busy;
		__entry->elapsed = elapsed;
	),

	TP_printk("d_name=%s busy=%llu elapsed=%llu",
		  __get_str(device_name), __entry->busy, __entry->elapsed)
);

TRACE_EVENT(kgsl_pwrlevel,

	TP_PROTO(struct kgsl_device *device, unsigned int pwrlevel,
		 unsigned int freq, unsigned int prev_pwrlevel,
		 unsigned int prev_freq),

	TP_ARGS(device, pwrlevel, freq, prev_pwrlevel, prev_freq),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned int, pwrlevel)
		__field(unsigned int, freq)
		__field(unsigned int, prev_pwrlevel)
		__field(unsigned int, prev_freq)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->pwrlevel = pwrlevel;
		__entry->freq = freq;
		__entry->prev_pwrlevel = prev_pwrlevel;
		__entry->prev_freq = prev_freq;
	),

	TP_printk("d_name=%s pwrlevel=%u freq=%u prev_pwrlevel=%u prev_freq=%u",
		  __get_str(device_name), __entry->pwrlevel, __entry->freq,
		  __entry->prev_pwrlevel, __entry->prev_freq)
);

TRACE_EVENT(kgsl_pool_alloc,

	TP_PROTO(unsigned int order, unsigned int next_order, bool pooled,
		 int status),

	TP_ARGS(order, next_order, pooled, status),

	TP_STRUCT__entry(
		__field(unsigned int, order)
		__field(unsigned int, next_order)
		__field(bool, pooled)
		__field(int, status)
	),

	TP_fast_assign(
		__entry->order = order;
		__entry->next_order = next_order;
		__entry->pooled = pooled;
		__entry->status = status;
	),

	TP_printk("order=%u next_order=%u pooled=%u status=%d",
		  __entry->order, __entry->next_order, __entry->pooled,
		  __entry->status)
);

TRACE_EVENT(kgsl_pool_reclaim,

	TP_PROTO(unsigned long requested_pages, unsigned long freed_pages),

	TP_ARGS(requested_pages, freed_pages),

	TP_STRUCT__entry(
		__field(unsigned long, requested_pages)
		__field(unsigned long, freed_pages)
	),

	TP_fast_assign(
		__entry->requested_pages = requested_pages;
		__entry->freed_pages = freed_pages;
	),

	TP_printk("requested_pages=%lu freed_pages=%lu",
		  __entry->requested_pages, __entry->freed_pages)
);

TRACE_EVENT(adreno_cmdbatch_queued,

	TP_PROTO(struct kgsl_drawobj *drawobj, unsigned int queued),

	TP_ARGS(drawobj, queued),

	TP_STRUCT__entry(
		__field(unsigned int, id)
		__field(unsigned int, timestamp)
		__field(unsigned int, queued)
		__field(unsigned int, prio)
		__field(unsigned int, type)
		__field(unsigned long, flags)
		__field(pid_t, tgid)
	),

	TP_fast_assign(
		__entry->id = drawobj->context->id;
		__entry->timestamp = drawobj->timestamp;
		__entry->queued = queued;
		__entry->prio = drawobj->context->priority;
		__entry->type = drawobj->type;
		__entry->flags = drawobj->flags;
		__entry->tgid = drawobj->context->proc_priv ?
			pid_nr(drawobj->context->proc_priv->pid) : 0;
	),

	TP_printk("ctx=%u ctx_prio=%u ts=%u queued=%u type=%u flags=%lx tgid=%d",
		  __entry->id, __entry->prio, __entry->timestamp,
		  __entry->queued, __entry->type, __entry->flags, __entry->tgid)
);

TRACE_EVENT(kgsl_drawobj_retired,

	TP_PROTO(struct kgsl_drawobj *drawobj),

	TP_ARGS(drawobj),

	TP_STRUCT__entry(
		__field(unsigned int, context_id)
		__field(unsigned int, timestamp)
		__field(unsigned int, type)
		__field(unsigned long, flags)
		__field(pid_t, tgid)
	),

	TP_fast_assign(
		__entry->context_id = drawobj->context->id;
		__entry->timestamp = drawobj->timestamp;
		__entry->type = drawobj->type;
		__entry->flags = drawobj->flags;
		__entry->tgid = drawobj->context->proc_priv ?
			pid_nr(drawobj->context->proc_priv->pid) : 0;
	),

	TP_printk("ctx=%u ts=%u type=%u flags=%lx tgid=%d",
		  __entry->context_id, __entry->timestamp, __entry->type,
		  __entry->flags, __entry->tgid)
);

TRACE_EVENT(adreno_cmdbatch_submitted,

	TP_PROTO(struct kgsl_drawobj *drawobj, unsigned int ring_id),

	TP_ARGS(drawobj, ring_id),

	TP_STRUCT__entry(
		__field(unsigned int, context_id)
		__field(unsigned int, timestamp)
		__field(unsigned int, ring_id)
	),

	TP_fast_assign(
		__entry->context_id = drawobj->context->id;
		__entry->timestamp = drawobj->timestamp;
		__entry->ring_id = ring_id;
	),

	TP_printk("ctx=%u ts=%u ring=%u", __entry->context_id,
		  __entry->timestamp, __entry->ring_id)
);

TRACE_EVENT(kgsl_buslevel,

	TP_PROTO(struct kgsl_device *device, unsigned int buslevel,
		 unsigned long ab_mbytes),

	TP_ARGS(device, buslevel, ab_mbytes),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned int, buslevel)
		__field(unsigned long, ab_mbytes)
		__field(unsigned int, pwrlevel)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->buslevel = buslevel;
		__entry->ab_mbytes = ab_mbytes;
		__entry->pwrlevel = device->pwrctrl.active_pwrlevel;
	),

	TP_printk("d_name=%s pwrlevel=%u ib_level=%u ab_mib=%lu",
		  __get_str(device_name), __entry->pwrlevel, __entry->buslevel,
		  __entry->ab_mbytes)
);

TRACE_EVENT(kgsl_gmu_dcvs,

	TP_PROTO(struct kgsl_device *device, unsigned int freq_index,
		 unsigned int bw_index, int result),

	TP_ARGS(device, freq_index, bw_index, result),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned int, freq_index)
		__field(unsigned int, bw_index)
		__field(int, result)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->freq_index = freq_index;
		__entry->bw_index = bw_index;
		__entry->result = result;
	),

	TP_printk("d_name=%s freq_index=%u bw_index=%u ret=%d",
		  __get_str(device_name), __entry->freq_index,
		  __entry->bw_index, __entry->result)
);

TRACE_EVENT(kgsl_pwr_set_state,

	TP_PROTO(struct kgsl_device *device, unsigned int state),

	TP_ARGS(device, state),

	TP_STRUCT__entry(
		__string(device_name, device->name)
		__field(unsigned int, old_state)
		__field(unsigned int, state)
	),

	TP_fast_assign(
		__assign_str(device_name, device->name);
		__entry->old_state = device->state;
		__entry->state = state;
	),

	TP_printk("d_name=%s old_state=%#x state=%#x", __get_str(device_name),
		  __entry->old_state, __entry->state)
);

#endif /* _KGSL_GAME_TRACE_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE kgsl_game_trace
#include <trace/define_trace.h>
