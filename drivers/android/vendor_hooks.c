// SPDX-License-Identifier: GPL-2.0-only
/*
 * Android Vendor Hook Support
 * Copyright (C) 2020 Google, Inc.
 */

#include <linux/export.h>
#include <trace/hooks/mm.h>

DEFINE_TRACE(android_vh_workingset_memcg_refault_skip_account);
EXPORT_TRACEPOINT_SYMBOL_GPL(android_vh_workingset_memcg_refault_skip_account);
