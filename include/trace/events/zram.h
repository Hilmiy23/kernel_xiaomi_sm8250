/* SPDX-License-Identifier: GPL-2.0-only */
#ifdef CONFIG_ZRAM_TRACE

#undef TRACE_SYSTEM
#define TRACE_SYSTEM zram

#if !defined(_TRACE_ZRAM_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_ZRAM_H

#include <linux/sched.h>
#include <linux/tracepoint.h>

TRACE_EVENT(zram_stream_wait,
	TP_PROTO(const char *compressor, u32 index, bool write, u64 elapsed_ns),
	TP_ARGS(compressor, index, write, elapsed_ns),
	TP_STRUCT__entry(
		__string(compressor, compressor)
		__field(u32, index)
		__field(bool, write)
		__field(u64, elapsed_ns)
		__field(pid_t, tgid)
	),
	TP_fast_assign(
		__assign_str(compressor, compressor);
		__entry->index = index;
		__entry->write = write;
		__entry->elapsed_ns = elapsed_ns;
		__entry->tgid = current->tgid;
	),
	TP_printk("tgid=%d compressor=%s index=%u write=%d elapsed_ns=%llu",
		__entry->tgid, __get_str(compressor), __entry->index,
		__entry->write, (unsigned long long)__entry->elapsed_ns)
);

DECLARE_EVENT_CLASS(zram_operation,
	TP_PROTO(const char *compressor, u32 index, u32 size, u64 elapsed_ns,
		 int ret),
	TP_ARGS(compressor, index, size, elapsed_ns, ret),
	TP_STRUCT__entry(
		__string(compressor, compressor)
		__field(u32, index)
		__field(u32, size)
		__field(u64, elapsed_ns)
		__field(int, ret)
		__field(pid_t, tgid)
	),
	TP_fast_assign(
		__assign_str(compressor, compressor);
		__entry->index = index;
		__entry->size = size;
		__entry->elapsed_ns = elapsed_ns;
		__entry->ret = ret;
		__entry->tgid = current->tgid;
	),
	TP_printk("tgid=%d compressor=%s index=%u size=%u elapsed_ns=%llu ret=%d",
		__entry->tgid, __get_str(compressor), __entry->index,
		__entry->size, (unsigned long long)__entry->elapsed_ns,
		__entry->ret)
);

DEFINE_EVENT(zram_operation, zram_decompress,
	TP_PROTO(const char *compressor, u32 index, u32 size, u64 elapsed_ns,
		 int ret),
	TP_ARGS(compressor, index, size, elapsed_ns, ret)
);

DEFINE_EVENT(zram_operation, zram_store_alloc,
	TP_PROTO(const char *compressor, u32 index, u32 size, u64 elapsed_ns,
		 int ret),
	TP_ARGS(compressor, index, size, elapsed_ns, ret)
);

#endif /* _TRACE_ZRAM_H */

#include <trace/define_trace.h>

#else /* CONFIG_ZRAM_TRACE */

#ifndef _TRACE_ZRAM_STUBS_H
#define _TRACE_ZRAM_STUBS_H

#include <linux/types.h>

#define trace_zram_stream_wait_enabled() false
#define trace_zram_decompress_enabled() false
#define trace_zram_store_alloc_enabled() false
static inline void trace_zram_stream_wait(const char *compressor, u32 index,
					 bool write, u64 elapsed_ns)
{
}

static inline void trace_zram_decompress(const char *compressor, u32 index,
				       u32 size, u64 elapsed_ns, int ret)
{
}

static inline void trace_zram_store_alloc(const char *compressor, u32 index,
					u32 size, u64 elapsed_ns, int ret)
{
}

#endif /* _TRACE_ZRAM_STUBS_H */
#endif /* CONFIG_ZRAM_TRACE */
