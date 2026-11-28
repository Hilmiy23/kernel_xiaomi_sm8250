/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _TRACE_HOOK_MM_H
#define _TRACE_HOOK_MM_H

struct lruvec;
struct page;

#ifdef CONFIG_ANDROID_VENDOR_HOOKS
#include <linux/tracepoint.h>

DECLARE_TRACE(android_vh_workingset_memcg_refault_skip_account,
	      TP_PROTO(struct page *page, struct lruvec *lruvec, bool *skip),
	      TP_ARGS(page, lruvec, skip));
#else
#include <linux/types.h>

static inline void
trace_android_vh_workingset_memcg_refault_skip_account(struct page *page,
						       struct lruvec *lruvec,
						       bool *skip)
{
}
#endif

#endif /* _TRACE_HOOK_MM_H */
