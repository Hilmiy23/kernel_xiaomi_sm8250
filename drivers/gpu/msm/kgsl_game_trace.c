// SPDX-License-Identifier: GPL-2.0-only
#include <linux/module.h>

#include "kgsl_device.h"

#define CREATE_TRACE_POINTS
#include "kgsl_game_trace.h"

EXPORT_TRACEPOINT_SYMBOL(kgsl_issueibcmds);
EXPORT_TRACEPOINT_SYMBOL(kgsl_mmu_pagefault);
EXPORT_TRACEPOINT_SYMBOL(kgsl_mem_sync_cache);
EXPORT_TRACEPOINT_SYMBOL(kgsl_gpubusy);
EXPORT_TRACEPOINT_SYMBOL(kgsl_pwrlevel);
EXPORT_TRACEPOINT_SYMBOL(adreno_cmdbatch_queued);
EXPORT_TRACEPOINT_SYMBOL(adreno_cmdbatch_submitted);
EXPORT_TRACEPOINT_SYMBOL(kgsl_drawobj_retired);
