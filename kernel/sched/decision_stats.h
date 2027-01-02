/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _SCHED_DECISION_STATS_H
#define _SCHED_DECISION_STATS_H

#ifdef CONFIG_SCHED_DECISION_STATS
#include <linux/percpu.h>

struct sched_decisions {
	u64 cass_rt_blocked;
	u64 cass_clamp;
	u64 cass_overload;
	u64 cass_pressure;
	u64 cass_pinned;
	u64 cass_softirq;
	u64 cass_fit;
	u64 cass_prime;
	u64 cass_util;
	u64 cass_runnable;
	u64 cass_idle;
	u64 cass_sync;
	u64 cass_latency;
	u64 cass_capacity;
	u64 cass_previous;
	u64 cass_cache;
	u64 cass_tie;
	u64 sugov_calls;
	u64 sugov_same_time;
	u64 fie_updates;
	u64 fie_fallback;
	u64 sugov_iowait_apply;
	u64 sugov_iowait_decay;
	u64 sugov_iowait_reuse;
};

DECLARE_PER_CPU(struct sched_decisions, sched_decisions);
#define sched_count_local(field) this_cpu_inc(sched_decisions.field)
/* Caller serializes updates to this field on the target CPU. */
#define sched_count_cpu(cpu, field) (per_cpu(sched_decisions, cpu).field++)
#else
#define sched_count_local(field) do { } while (0)
#define sched_count_cpu(cpu, field) do { } while (0)
#endif
#endif
