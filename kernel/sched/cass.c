// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2023-2025 Sultan Alsawaf <sultan@kerneltoast.com>.
 */

/**
 * DOC: Capacity Aware Superset Scheduler (CASS) description
 *
 * The Capacity Aware Superset Scheduler (CASS) optimizes runqueue selection of
 * CFS tasks. By using CPU capacity as a basis for comparing the relative
 * utilization between different CPUs, CASS fairly balances load across CPUs of
 * varying capacities. This results in improved multi-core performance,
 * especially when CPUs are overutilized because CASS doesn't clip a CPU's
 * utilization when it eclipses the CPU's capacity.
 *
 * As a superset of capacity aware scheduling, CASS implements a hierarchy of
 * criteria to determine the better CPU to wake a task upon between CPUs that
 * have the same relative utilization. This way, single-core performance,
 * latency, and cache affinity are all optimized where possible.
 *
 * CASS doesn't feature explicit energy awareness but its basic load balancing
 * principle results in decreased overall energy, often better than what is
 * possible with explicit energy awareness. By fairly balancing load based on
 * relative utilization, all CPUs are kept at their lowest P-state necessary to
 * satisfy the overall load at any given moment.
 */

#include "decision_stats.h"

struct cass_cpu_cand {
	int cpu;
	bool fits;
	bool overloaded;
	bool rt_blocked;
	bool rt_pinned;
	bool softirq_busy;
	bool idle;
	unsigned int exit_lat;
	unsigned int nr_running;
	unsigned long cap;
	unsigned long cap_max;
	unsigned long cap_uclamp;
	unsigned long util_cap;
	unsigned long cap_orig;
	unsigned long eff_util;
	unsigned long util;
};

/* Mirror scale_rt_capacity() and keep the ranking divisor positive. */
static __always_inline unsigned long
cass_scale_capacity(unsigned long cap, unsigned long used, unsigned long irq)
{
	if (unlikely(used >= cap || irq >= cap))
		return 1;
	if (!used || !irq)
		return cap - used - irq;
	return max(scale_irq_capacity(cap - used, irq, cap), 1UL);
}

static __always_inline
void cass_cpu_util(struct cass_cpu_cand *c, int this_cpu, bool sync,
		   int p_cpu, unsigned long p_util_avg,
		   unsigned long p_util_est, unsigned long uc_min,
		   unsigned long uc_max)
{
	struct rq *rq = cpu_rq(c->cpu);
	struct cfs_rq *cfs_rq = &rq->cfs;
	unsigned long est, irq, used;

	/* PELT includes the wakee's blocked load on its previous CPU. */
	c->util = READ_ONCE(cfs_rq->avg.util_avg);
	if (c->cpu != p_cpu)
		c->util += p_util_avg;

	/*
	 * Deduct @current's util from this CPU if this is a sync wake, unless
	 * @current is an RT task; RT tasks don't have per-entity load tracking.
	 */
	if (sync && c->cpu == this_cpu && !rt_task(current))
		c->util -= min(c->util, task_util(current));

	/*
	 * Unlike PELT, util_est only includes enqueued tasks. Add the wakee's
	 * estimate on every candidate, including its previous CPU, and keep
	 * @current's estimate since a sync wake need not make it sleep.
	 */
	if (sched_feat(UTIL_EST)) {
		est = READ_ONCE(cfs_rq->avg.util_est.enqueued) + p_util_est;
		c->util = max(c->util, est);
	}

	/* Get the utilization of everything other than CFS tasks */
	irq = cpu_util_irq(rq);
	used = cpu_util_rt(rq) + cpu_util_dl(rq);

	/*
	 * Account for lost capacity due to time spent in RT/DL tasks and IRQs.
	 * Capacity is considered lost to RT tasks even when @p is an RT task in
	 * order to produce consistently balanced task placement results between
	 * CFS and RT tasks when CASS selects a CPU for them.
	 */
	c->cap = cass_scale_capacity(c->cap_max, used, irq);
	c->util_cap = c->cap;
	if (c->cap_orig != c->cap_max)
		c->util_cap = cass_scale_capacity(c->cap_orig, used, irq);

	/* Preserve IRQ and deadline bandwidth under an explicit clamp. */
	c->eff_util = c->util + used + irq;
	if (uc_max < SCHED_CAPACITY_SCALE)
		c->eff_util = min(c->eff_util, uc_max);
	c->eff_util = max3(c->eff_util, uc_min, irq + cpu_bw_dl(rq));
	/* No task can use a CPU whose entire capacity is spent in IRQs. */
	c->overloaded = irq >= c->cap_max || c->eff_util > c->cap_max;
	c->util = max(c->util, uc_min);
}

/*
 * Returns true if @c is a CPU with the maximum possible original capacity and
 * there's only one such CPU in the system (i.e., if @c is the prime CPU).
 */
static __always_inline
bool cass_prime_cpu(const struct cass_cpu_cand *c)
{
	/*
	 * On arm64, the prime CPU is always the last CPU. If it doesn't have
	 * the same original capacity as the prior CPU, then it is prime.
	 */
	return c->cpu == nr_cpu_ids - 1 &&
	       arch_scale_cpu_capacity(nr_cpu_ids - 2) != SCHED_CAPACITY_SCALE;
}

/*
 * Rank against capacity before thermal pressure so a throttled CPU does
 * not push a disproportionate share of its load onto the other CPUs.
 * Keep the integer quotient for ties and reuse it if this candidate wins.
 */
static __always_inline void cass_scale_util(struct cass_cpu_cand *c)
{
	if (c->util && c->util_cap != SCHED_CAPACITY_SCALE) {
		c->util = c->util * SCHED_CAPACITY_SCALE / c->util_cap;
		c->util_cap = SCHED_CAPACITY_SCALE;
	}
}

/* Zero means unsampled. A sync-idle candidate starts at the minimum. */
static __always_inline unsigned int cass_exit_latency(struct cass_cpu_cand *c)
{
	if (!c->exit_lat) {
		struct cpuidle_state *state = idle_get_state(cpu_rq(c->cpu));

		c->exit_lat = 1;
		if (state)
			c->exit_lat += state->exit_latency;
	}

	return c->exit_lat;
}

/* Returns true if @a is a better CPU than @b */
static __always_inline
bool cass_cpu_better(struct cass_cpu_cand *a, struct cass_cpu_cand *b,
		     unsigned long uc_min,
		     int this_cpu, int prev_cpu, int prev_llc_id, bool sync)
{
#define cass_cmp(a, b) ({				\
	typeof(a) _a = (a);			\
	typeof(b) _b = (b);			\
	res = (_a > _b) - (_a < _b);		\
})
#define cass_eq(a, b) ({ res = (a) == (b); })
	long res;

	/* Prefer a CPU that can dispatch the RT wakee immediately. */
	if (cass_cmp(b->rt_blocked, a->rt_blocked)) {
		sched_count_local(cass_rt_blocked);
		goto done;
	}

	/* Honor uclamp even when neither CPU can reach the minimum. */
	if ((a->cap_uclamp < uc_min || b->cap_uclamp < uc_min) &&
	    cass_cmp(a->cap_uclamp, b->cap_uclamp)) {
		sched_count_local(cass_clamp);
		goto done;
	}

	/* Prefer the CPU that's not overloaded */
	if (cass_cmp(b->overloaded, a->overloaded)) {
		sched_count_local(cass_overload);
		goto done;
	}

	/* Both candidates have the same overload status here. */
	if (a->overloaded) {
		u64 ua = a->eff_util, ub = b->eff_util;

		if (a->cap_max != b->cap_max) {
			ua *= b->cap_max;
			ub *= a->cap_max;
		}
		if (cass_cmp(ub, ua)) {
			sched_count_local(cass_pressure);
			goto done;
		}
	}

	/* Avoid displacing a pinned RT task when capacity permits. */
	if (cass_cmp(b->rt_pinned, a->rt_pinned)) {
		sched_count_local(cass_pinned);
		goto done;
	}

	/* Avoid CPUs occupied by long softirqs. */
	if (cass_cmp(b->softirq_busy, a->softirq_busy)) {
		sched_count_local(cass_softirq);
		goto done;
	}

	/* Prefer the CPU that fits the task */
	if (cass_cmp(a->fits, b->fits)) {
		sched_count_local(cass_fit);
		goto done;
	}

	/* Avoid the prime CPU only when both CPUs fit the task. */
	if (a->fits && cass_cmp(cass_prime_cpu(b), cass_prime_cpu(a))) {
		sched_count_local(cass_prime);
		goto done;
	}

	/*
	 * For equal divisors up to SCHED_CAPACITY_SCALE each unit of
	 * utilization advances the quotient by at least one. Cached
	 * quotients are already expressed in SCHED_CAPACITY_SCALE units.
	 */
	if (a->util_cap != b->util_cap || a->util_cap > SCHED_CAPACITY_SCALE) {
		cass_scale_util(a);
		cass_scale_util(b);
	}
	if (cass_cmp(b->util, a->util)) {
		sched_count_local(cass_util);
		goto done;
	}

	/* PELT may not distinguish CPUs during a burst of wakeups. */
	if (cass_cmp(b->nr_running, a->nr_running)) {
		sched_count_local(cass_runnable);
		goto done;
	}

	/* Prefer an idle CPU before comparing idle states. */
	if (cass_cmp(a->idle, b->idle)) {
		sched_count_local(cass_idle);
		goto done;
	}

	/* Prefer the current CPU for sync wakes */
	if (sync && (cass_eq(a->cpu, this_cpu) ||
		     !cass_cmp(b->cpu, this_cpu))) {
		sched_count_local(cass_sync);
		goto done;
	}

	/* Prefer the CPU with lower idle exit latency */
	if (a->idle && cass_cmp(cass_exit_latency(b), cass_exit_latency(a))) {
		sched_count_local(cass_latency);
		goto done;
	}

	/* Prefer the CPU with higher capacity */
	if (cass_cmp(a->cap, b->cap)) {
		sched_count_local(cass_capacity);
		goto done;
	}

	/* Prefer the previous CPU */
	if (cass_eq(a->cpu, prev_cpu) || !cass_cmp(b->cpu, prev_cpu)) {
		sched_count_local(cass_previous);
		goto done;
	}

	/*
	 * Prefer the CPU that shares a cache with the previous CPU.
	 *
	 * prev_llc_id is negative when all CPUs share the same LLC (DynamIQ)
	 * or when sched domains are torn down. In both cases, sd_llc_id cannot
	 * differentiate candidates. So, we skip it.
	 */
	if (prev_llc_id >= 0 &&
	    cass_cmp(per_cpu(sd_llc_id, a->cpu) == prev_llc_id,
		     per_cpu(sd_llc_id, b->cpu) == prev_llc_id)) {
		sched_count_local(cass_cache);
		goto done;
	}

	sched_count_local(cass_tie);
	res = 0;
done:
	return res > 0;
}
#undef cass_cmp
#undef cass_eq

static int cass_best_cpu(struct task_struct *p, int prev_cpu, bool sync,
			 bool rt, const struct cpumask *cpus)
{
	struct cass_cpu_cand cands[2], *best = NULL;
	int this_cpu = raw_smp_processor_id();
	int p_cpu = task_cpu(p);
	unsigned long p_util, p_util_avg, p_util_est, uc_min, uc_max;
	bool latency_sensitive = false;
	bool has_idle = false;
	int cidx = 0, cpu, prev_llc_id;

	/*
	 * Get the utilization and clamp thresholds for this task. RT tasks
	 * lack per-entity load tracking.
	 */
	p_util_avg = rt ? 0 : task_util(p);
	p_util_est = rt ? 0 : _task_util_est(p);
	p_util = IS_ENABLED(CONFIG_SCHED_WALT) ? p_util_avg :
		 max(p_util_avg, p_util_est);
	uc_min = uclamp_eff_value(p, UCLAMP_MIN);
	uc_max = uclamp_eff_value(p, UCLAMP_MAX);
	uc_min = min(uc_min, uc_max);

	if (IS_ENABLED(CONFIG_UCLAMP_TASK_GROUP) && uc_min) {
		rcu_read_lock();
		latency_sensitive = uclamp_latency_sensitive(p);
		rcu_read_unlock();
	}

	/*
	 * When the LLC spans all CPUs (e.g. DynamIQ), every candidate shares
	 * the cache with prev_cpu and the comparison can never produce a winner.
	 * When sched domains are torn down, sd_llc_id holds stale values. We
	 * identify this by making sd_llc RCU-safe. There is no need of rcu_read_lock()
	 * here since this is a non-preemptible context.
	 *
	 * In such scenarios, set prev_llc_id to -1 so that cass_cpu_better() skips
	 * the check entirely, avoiding unnecessary per_cpu() reads in the hot-path.
	 */
	if (unlikely(!rcu_dereference(per_cpu(sd_llc, prev_cpu))) ||
	    per_cpu(sd_llc_size, prev_cpu) >= nr_cpu_ids)
		prev_llc_id = -1;
	else
		prev_llc_id = per_cpu(sd_llc_id, prev_cpu);

	/*
	 * Find the best CPU to wake @p on. Although idle_get_state() requires
	 * an RCU read lock, an RCU read lock isn't needed because we're not
	 * preemptible and RCU-sched is unified with normal RCU. Therefore,
	 * non-preemptible contexts are implicitly RCU-safe.
	 */
	for_each_cpu_and(cpu, cpus, cpu_active_mask) {
		/* Use the free candidate slot for @curr */
		struct cass_cpu_cand *curr = &cands[cidx];
		struct rq *rq = cpu_rq(cpu);
		unsigned long eff_min = uc_min, eff_max = uc_max;
		bool sync_idle = false;

		/*
		 * Check if this CPU is idle or only has SCHED_IDLE tasks. For
		 * sync wakes, treat the current CPU as idle if @current is the
		 * only running task. For fair wakes, exclude delayed tasks
		 * from the runnable count.
		 */
		curr->cpu = cpu;
		if (!rt && sync && cpu == this_cpu) {
			unsigned int delayed = cfs_h_nr_delayed(rq);

			sync_idle = rq->nr_running - delayed == 1;
		}

		curr->rt_blocked = false;
		curr->rt_pinned = false;
		curr->softirq_busy = false;
		/*
		 * The RT wrapper holds RCU and handles valid sync handoffs
		 * before calling CASS.
		 */
		if (rt) {
			struct task_struct *rq_curr = READ_ONCE(rq->curr);

			if (rq_curr) {
				int prio = READ_ONCE(rq_curr->prio);
				bool realtime = rt_prio(prio);

				curr->rt_blocked = realtime &&
						   prio <= p->prio;
				curr->rt_pinned = realtime &&
					READ_ONCE(rq_curr->nr_cpus_allowed) < 2;
				curr->softirq_busy =
					task_may_not_preempt(rq_curr, cpu);
			}
		}

		/* Once an idle CPU fits, a busy candidate cannot replace it. */
		if (has_idle && !sync_idle && !choose_idle_cpu(cpu, p))
			continue;

		/* Use the fitness ceiling to rank boosted tasks. */
		curr->cap_uclamp = 0;
		curr->fits = __util_fits_cpu(p_util, uc_min, uc_max, cpu,
					     &curr->cap_uclamp) > 0;

		if (has_idle && !curr->fits)
			continue;

		/* Bypass the boost check when only @curr can dispatch RT. */
		if (best && curr->cap_uclamp < uc_min &&
		    curr->cap_uclamp < best->cap_uclamp &&
		    (curr->rt_blocked || !best->rt_blocked))
			continue;

		curr->idle = sync_idle || has_idle || choose_idle_cpu(cpu, p);
		curr->exit_lat = sync_idle ? 1 : 0;

		/* RT and DL load is accounted for separately. */
		curr->nr_running = READ_ONCE(rq->cfs.h_nr_runnable);
		if (sync && cpu == this_cpu && !rt_task(current) &&
		    curr->nr_running)
			curr->nr_running--;

		/* Get the original, maximum _possible_ capacity of this CPU */
		curr->cap_orig = max(arch_scale_cpu_capacity(cpu), 1UL);

		/* Count overlapping policy and thermal ceilings only once. */
		curr->cap_max =
			max(capacity_limit_of(cpu, thermal_load_avg(rq)), 1UL);

		/* Keep active clamps, including those from SCHED_IDLE tasks. */
		if (!sync_idle && uclamp_is_used() && !uclamp_rq_is_idle(rq)) {
			eff_min = max(eff_min, uclamp_rq_get(rq, UCLAMP_MIN));
			eff_max = max(eff_max, uclamp_rq_get(rq, UCLAMP_MAX));
		}
		cass_cpu_util(curr, this_cpu, sync, p_cpu, p_util_avg,
			      p_util_est, eff_min, eff_max);

		/*
		 * A busy candidate may be more energy efficient when @p is
		 * boosted above the idle CPU's minimum capacity or the idle
		 * CPU is prime. Latency-sensitive tasks may bypass the
		 * frequency floor if the current capacity meets their boost.
		 * Only discard busy candidates once an idle CPU fits @p and
		 * can handle the projected load.
		 */
		if (curr->idle && !has_idle && curr->fits &&
		    !curr->rt_blocked && !curr->rt_pinned &&
		    !curr->softirq_busy && !curr->overloaded &&
		    ((latency_sensitive && uc_min <= curr->cap_uclamp) ||
		     uc_min <= arch_scale_min_freq_capacity(cpu)) &&
		    !cass_prime_cpu(curr)) {
			best = curr;
			has_idle = true;
		}

		/*
		 * Check if this CPU is better than the best CPU found so far.
		 * If @best == @curr then there's no need to compare them, but
		 * cidx still needs to be changed to the other candidate slot.
		 */
		if (!best || best == curr ||
		    cass_cpu_better(curr, best, uc_min, this_cpu, prev_cpu,
				    prev_llc_id, sync)) {
			best = curr;
			cidx ^= 1;
		}
	}

	/* CPU hotplug may empty the active mask after the caller's check. */
	return best ? best->cpu : prev_cpu;
}

static int cass_select_task_rq(struct task_struct *p, int prev_cpu,
			       int wake_flags, bool rt,
			       const struct cpumask *cpus)
{
	bool sync;

	/* Don't balance on exec since we don't know what @p will look like */
	if (wake_flags & SD_BALANCE_EXEC)
		return prev_cpu;

	/*
	 * If there aren't any valid CPUs which are active, then just return the
	 * first valid CPU since it's possible for certain types of tasks to run
	 * on inactive CPUs.
	 */
	if (unlikely(!cpumask_intersects(cpus, cpu_active_mask)))
		return cpumask_first(&p->cpus_allowed);

	/* cass_best_cpu() needs the CFS task's utilization, so sync it up */
	if (!rt && !(wake_flags & SD_BALANCE_FORK))
		sync_entity_load_avg(&p->se);

	/* An interrupted task is not a waker about to sleep. */
	sync = (wake_flags & WF_SYNC) && in_task() &&
	       !(current->flags & PF_EXITING);
	return cass_best_cpu(p, prev_cpu, sync, rt, cpus);
}

static int cass_select_task_rq_fair(struct task_struct *p, int prev_cpu,
				    int wake_flags)
{
	return cass_select_task_rq(p, prev_cpu, wake_flags, false,
				   &p->cpus_allowed);
}

int cass_select_task_rq_rt(struct task_struct *p, int prev_cpu, int wake_flags,
			   const struct cpumask *cpus)
{
	return cass_select_task_rq(p, prev_cpu, wake_flags, true, cpus);
}
