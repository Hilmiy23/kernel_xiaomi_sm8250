// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024-2025 Sultan Alsawaf <sultan@kerneltoast.com>.
 */

#include <linux/arch_topology.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/fie.h>
#include <linux/gcd.h>
#include <linux/perf/arm_pmu.h>
#include <linux/perf_event.h>
#include <linux/math64.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <asm/arch_timer.h>
#include <asm/perf_event.h>
#include "sched.h"
#include "decision_stats.h"

/* At 19.2 MHz, two timer ticks contribute less than 0.6% sample error. */
#define CPU_MIN_SAMPLE_NS	(20 * NSEC_PER_USEC)

struct pmu_stat {
	u64 cycles;
	u64 ticks;
};

struct cpu_pmu {
	struct perf_event *event;
	struct pmu_stat prev;
	u64 last_read;
	u64 mult;
	u64 div;
	u64 max_cycles;
	u64 max_ticks;
	unsigned int max_freq;
	bool valid;
	bool idle;
	bool counter_active;
};

static DEFINE_PER_CPU(struct cpu_pmu, cpu_pmu_evs);
static DEFINE_STATIC_KEY_FALSE(fie_ready);
static u64 counter_rate __read_mostly;
static u64 min_sample_ticks __read_mostly;
static int cpuhp_state;
static bool fie_suspended;

void fie_init_cpu_domain(const struct cpumask *cpus, unsigned int max_freq)
{
	int cpu;

	for_each_cpu(cpu, cpus)
		topology_set_freq_reference(cpu, max_freq);
}

/*
 * MEMLAT may already own the dedicated cycle counter. The perf allocator can
 * place this event in programmable counters, or share an existing cycles event.
 * Read its assigned hardware counter without modifying shared perf accounting.
 * The PMU driver reconstructs the cumulative count across period reloads using
 * the returned event's actual counter width and allocation.
 */
static bool fie_read_counters(struct cpu_pmu *pmu, struct pmu_stat *stat,
			      u64 before)
{
	u64 after;

	if (!arm_pmu_read_event(pmu->event, &stat->cycles))
		return false;
	after = arch_counter_get_cntpct();
	stat->ticks = before + (after - before) / 2;
	return true;
}

/* All sampler state is owned by the local CPU with IRQs disabled. */
static void fie_invalidate(unsigned int cpu, struct cpu_pmu *pmu)
{
	pmu->valid = false;
	if (pmu->counter_active) {
		topology_clear_counter_freq_scale(cpu);
		pmu->counter_active = false;
	}
}

static void fie_set_reference(struct cpu_pmu *pmu, unsigned int max_freq)
{
	u64 mult = counter_rate * SCHED_CAPACITY_SCALE;
	u64 div = (u64)max_freq * 1000;
	u64 common = gcd(mult, div);

	/* Reduce once to avoid intermediate kHz rounding in each sample. */
	pmu->mult = div64_u64(mult, common);
	pmu->div = div64_u64(div, common);
	pmu->max_cycles = div64_u64(U64_MAX, pmu->mult);
	pmu->max_ticks = min(counter_rate, div64_u64(U64_MAX, pmu->div));
	pmu->max_freq = max_freq;
}

static void fie_sample(unsigned int cpu, struct cpu_pmu *pmu, bool force)
{
	unsigned int max_freq = READ_ONCE(per_cpu(freq_scale_reference, cpu));
	struct pmu_stat cur;
	u64 now, cycles, ticks, scale;

	if (pmu->idle)
		return;

	if (!pmu->event || !max_freq) {
		fie_invalidate(cpu, pmu);
		return;
	}
	if (unlikely(pmu->max_freq != max_freq)) {
		fie_invalidate(cpu, pmu);
		fie_set_reference(pmu, max_freq);
	}

	/* Short rq updates must not pay for another PMU register read. */
	now = arch_counter_get_cntpct();
	if (!force && now - pmu->last_read < min_sample_ticks)
		return;
	pmu->last_read = now;
	if (!fie_read_counters(pmu, &cur, now)) {
		fie_invalidate(cpu, pmu);
		return;
	}
	pmu->last_read = cur.ticks;
	if (!pmu->valid) {
		pmu->prev = cur;
		pmu->valid = true;
		return;
	}

	cycles = cur.cycles - pmu->prev.cycles;
	ticks = cur.ticks - pmu->prev.ticks;
	/* Reject counter resets, long gaps and overflowing scale products. */
	if (unlikely(cur.cycles < pmu->prev.cycles ||
		     cycles > pmu->max_cycles || ticks > pmu->max_ticks)) {
		fie_invalidate(cpu, pmu);
		return;
	}
	if (ticks < min_sample_ticks)
		return;

	/* Small positive deltas can also truncate to a zero scale. */
	scale = div64_u64(cycles * pmu->mult, ticks * pmu->div);
	if (unlikely(!scale)) {
		fie_invalidate(cpu, pmu);
		return;
	}

	pmu->prev = cur;
	scale = min_t(u64, scale, SCHED_CAPACITY_SCALE);
	/* A concurrent cpufreq reference change must reject this old sample. */
	if (!topology_set_counter_freq_scale(cpu, scale, pmu->max_freq)) {
		fie_invalidate(cpu, pmu);
		return;
	}
	pmu->counter_active = true;
}

/* Called just before PELT consumes the runqueue's frequency scale. */
void fie_update_rq_clock(struct rq *rq)
{
	unsigned int cpu = raw_smp_processor_id();
	unsigned long flags;

	if (!static_branch_unlikely(&fie_ready))
		return;
	if (cpu_of(rq) != cpu || !cpu_active(cpu))
		return;

	/* Remote rq updates consume the last scale published by their CPU. */
	local_irq_save(flags);
	fie_sample(cpu, &per_cpu(cpu_pmu_evs, cpu), false);
#ifdef CONFIG_SCHED_DECISION_STATS
	sched_count_local(fie_updates);
	if (!per_cpu(cpu_pmu_evs, cpu).counter_active)
		sched_count_local(fie_fallback);
#endif
	local_irq_restore(flags);
}

void fie_idle_enter(void)
{
	unsigned int cpu = raw_smp_processor_id();
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	unsigned long flags;

	local_irq_save(flags);
	/* Idle exit discards any baseline seeded here. */
	if (static_branch_unlikely(&fie_ready) && cpu_active(cpu) && pmu->valid)
		fie_sample(cpu, pmu, true);
	/* Keep tracking idle boundaries while sampling is paused. */
	pmu->idle = true;
	local_irq_restore(flags);
}

void fie_idle_exit(void)
{
	unsigned int cpu = raw_smp_processor_id();
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	unsigned long flags;

	local_irq_save(flags);
	pmu->idle = false;
	if (static_branch_unlikely(&fie_ready) && cpu_active(cpu)) {
		/* Drop the old sample and scale after PMU restoration. */
		fie_invalidate(cpu, pmu);
		fie_sample(cpu, pmu, true);
	}
	local_irq_restore(flags);
}

static int fie_cpuhp_up(unsigned int cpu)
{
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	struct perf_event_attr attr = {
		.type = PERF_TYPE_RAW,
		.size = sizeof(attr),
		.config = ARMV8_PMUV3_PERFCTR_CPU_CYCLES,
		.pinned = 1,
		.exclude_idle = 1,
	};
	struct perf_event *event;
	unsigned long flags;

	event = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(event)) {
		pr_warn("FIE: CPU%u counter unavailable (%ld), using cpufreq\n",
			cpu, PTR_ERR(event));
		return 0;
	}

	local_irq_save(flags);
	/* The first active scheduler or idle update seeds the baseline. */
	*pmu = (struct cpu_pmu) { .event = event };
	local_irq_restore(flags);
	return 0;
}

static int fie_cpuhp_down(unsigned int cpu)
{
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	struct perf_event *event = pmu->event;
	unsigned long flags;

	local_irq_save(flags);
	fie_invalidate(cpu, pmu);
	pmu->event = NULL;
	local_irq_restore(flags);
	if (event)
		perf_event_release_kernel(event);
	return 0;
}

static void fie_pause(void)
{
	int cpu;

	WRITE_ONCE(fie_suspended, true);
	static_branch_disable(&fie_ready);
	/* Wait until every IRQ-disabled counter reader has finished. */
	kick_all_cpus_sync();
	cpus_read_lock();
	for_each_possible_cpu(cpu)
		topology_clear_counter_freq_scale(cpu);
	cpus_read_unlock();
}

static void fie_resume_cpu(void *unused)
{
	unsigned int cpu = raw_smp_processor_id();
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);

	pmu->valid = false;
	pmu->counter_active = false;
	pmu->last_read = 0;
}

static int fie_pm_notify(struct notifier_block *nb, unsigned long event,
			 void *unused)
{
	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		fie_pause();
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		if (!READ_ONCE(fie_suspended))
			break;
		/* No counter delta may span firmware suspend or a PMU reset. */
		cpus_read_lock();
		WRITE_ONCE(fie_suspended, false);
		on_each_cpu(fie_resume_cpu, NULL, 1);
		cpus_read_unlock();
		static_branch_enable(&fie_ready);
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block fie_pm_nb = {
	.notifier_call = fie_pm_notify,
};

static int fie_reboot(struct notifier_block *nb, unsigned long val, void *cmd)
{
	/* A later PM completion must not restart the hooks during shutdown. */
	unregister_pm_notifier(&fie_pm_nb);
	/* Drain the hooks before KVM tears down PMU access. */
	fie_pause();
	cpuhp_remove_state_nocalls(cpuhp_state);
	return NOTIFY_OK;
}

static struct notifier_block fie_reboot_nb = {
	.notifier_call = fie_reboot,
	.priority = INT_MAX,
};

static int __init fie_init(void)
{
	int ret;

	counter_rate = arch_timer_get_rate();
	if (!counter_rate)
		return -ENODEV;
	min_sample_ticks = DIV_ROUND_UP_ULL(CPU_MIN_SAMPLE_NS * counter_rate,
					  NSEC_PER_SEC);

	/* Register before enabling the scheduler hooks. */
	ret = register_reboot_notifier(&fie_reboot_nb);
	if (ret)
		return ret;

	ret = register_pm_notifier(&fie_pm_nb);
	if (ret) {
		unregister_reboot_notifier(&fie_reboot_nb);
		return ret;
	}

	cpuhp_state = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "sched/fie:online",
				      fie_cpuhp_up, fie_cpuhp_down);
	if (cpuhp_state < 0) {
		unregister_pm_notifier(&fie_pm_nb);
		unregister_reboot_notifier(&fie_reboot_nb);
		return cpuhp_state;
	}

	static_branch_enable(&fie_ready);
	pr_info("FIE: counter-based frequency invariance enabled\n");
	return 0;
}
late_initcall(fie_init);
