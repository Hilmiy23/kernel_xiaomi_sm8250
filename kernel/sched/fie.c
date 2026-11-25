// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024-2025 Sultan Alsawaf <sultan@kerneltoast.com>.
 */

#include <linux/arch_topology.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/fie.h>
#include <linux/perf_event.h>
#include <linux/math64.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <asm/arch_timer.h>
#include <asm/perf_event.h>
#include "sched.h"

/* Allow for the overhead of a perf read instead of raw PMU register access. */
#define CPU_MIN_SAMPLE_NS	(100 * NSEC_PER_USEC)

struct pmu_stat {
	u64 cycles;
	u64 ticks;
};

struct sfd_data {
	raw_spinlock_t lock;
	u64 cycles;
	u64 ticks;
	bool stale;
};

struct cpu_pmu {
	struct perf_event *event;
	struct pmu_stat prev;
	struct sfd_data sfd;
	bool valid;
	bool idle;
};

static DEFINE_PER_CPU(struct cpu_pmu, cpu_pmu_evs) = {
	.sfd.lock = __RAW_SPIN_LOCK_UNLOCKED(cpu_pmu_evs.sfd.lock),
};
static DEFINE_PER_CPU_READ_MOSTLY(unsigned int, fie_cpu_max_freq);
static DEFINE_STATIC_KEY_FALSE(fie_ready);
static u64 counter_rate __read_mostly;
static u64 min_sample_ticks __read_mostly;
static int cpuhp_state;
static bool fie_suspended;

void fie_init_cpu_domain(const struct cpumask *cpus, unsigned int max_freq)
{
	int cpu;

	for_each_cpu(cpu, cpus)
		WRITE_ONCE(per_cpu(fie_cpu_max_freq, cpu), max_freq);
}

/*
 * MEMLAT may already own the dedicated cycle counter. The perf allocator can
 * place this event in programmable counters, or share an existing cycles event.
 * Read the cumulative count independently of counter placement and width.
 * Unlike perf_event_read_value(), this helper does not take a sleeping mutex or
 * issue a synchronous cross-CPU call under a runqueue lock.
 */
static bool fie_read_counters(struct cpu_pmu *pmu, struct pmu_stat *stat)
{
	u64 before, after;

	if (!pmu->event)
		return false;

	before = arch_counter_get_cntpct();
	if (perf_event_read_local(pmu->event, &stat->cycles, NULL, NULL))
		return false;
	after = arch_counter_get_cntpct();
	stat->ticks = before + (after - before) / 2;
	return true;
}

/* The caller holds sfd->lock against remote runqueue consumers. */
static void reset_sfd_data(struct sfd_data *sfd)
{
	sfd->cycles = 0;
	sfd->ticks = 0;
	sfd->stale = false;
}

static void fie_invalidate(unsigned int cpu, struct cpu_pmu *pmu)
{
	pmu->valid = false;
	raw_spin_lock(&pmu->sfd.lock);
	reset_sfd_data(&pmu->sfd);
	raw_spin_unlock(&pmu->sfd.lock);
	topology_clear_counter_freq_scale(cpu);
}

/* Called on the owning CPU with IRQs disabled, without holding sfd->lock. */
static void fie_rebase(unsigned int cpu, struct cpu_pmu *pmu)
{
	if (!READ_ONCE(per_cpu(fie_cpu_max_freq, cpu)) ||
	    !fie_read_counters(pmu, &pmu->prev)) {
		fie_invalidate(cpu, pmu);
		return;
	}

	pmu->valid = true;
}

static void fie_collect(unsigned int cpu)
{
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	struct sfd_data *sfd = &pmu->sfd;
	struct pmu_stat cur, prev;
	u64 ticks;

	if (pmu->idle)
		return;

	if (!READ_ONCE(per_cpu(fie_cpu_max_freq, cpu)) ||
	    !fie_read_counters(pmu, &cur)) {
		fie_invalidate(cpu, pmu);
		return;
	}

	prev = pmu->prev;
	pmu->prev = cur;
	if (!pmu->valid) {
		pmu->valid = true;
		return;
	}

	ticks = cur.ticks - prev.ticks;
	/* Bound the multiplication and reject counter discontinuities. */
	if (cur.cycles < prev.cycles || ticks > counter_rate) {
		fie_invalidate(cpu, pmu);
		return;
	}
	raw_spin_lock(&sfd->lock);
	if (sfd->stale && ticks >= min_sample_ticks)
		reset_sfd_data(sfd);
	sfd->cycles += cur.cycles - prev.cycles;
	sfd->ticks += ticks;
	if (sfd->ticks > counter_rate)
		reset_sfd_data(sfd);
	raw_spin_unlock(&sfd->lock);
}

static void fie_update_scale(unsigned int cpu)
{
	struct sfd_data *sfd = &per_cpu(cpu_pmu_evs, cpu).sfd;
	unsigned int max_freq = READ_ONCE(per_cpu(fie_cpu_max_freq, cpu));
	u64 freq, scale;

	if (!max_freq)
		return;

	raw_spin_lock(&sfd->lock);
	if (sfd->ticks >= min_sample_ticks) {
		/* Hz / 1000 gives kHz, matching the cpufreq table's units. */
		freq = div64_u64(sfd->cycles * counter_rate,
				 sfd->ticks * 1000);
		freq = min_t(u64, freq, max_freq);
		scale = div64_u64(freq * SCHED_CAPACITY_SCALE, max_freq);
		topology_set_counter_freq_scale(cpu, scale);
		reset_sfd_data(sfd);
	} else if (sfd->ticks) {
		/* Retain short samples until enough active time accumulates. */
		sfd->stale = true;
	}
	raw_spin_unlock(&sfd->lock);
}

/* Called just before PELT consumes the runqueue's frequency scale. */
void fie_update_rq_clock(struct rq *rq)
{
	unsigned int cpu = raw_smp_processor_id();
	unsigned long flags;

	if (!static_branch_unlikely(&fie_ready))
		return;
	if (!cpu_active(cpu) || !cpu_active(cpu_of(rq)))
		return;

	/* Local samples use IRQ exclusion; remote consumers take sfd->lock. */
	local_irq_save(flags);
	fie_collect(cpu);
	fie_update_scale(cpu_of(rq));
	local_irq_restore(flags);
}

void fie_idle_enter(void)
{
	unsigned int cpu = raw_smp_processor_id();
	struct cpu_pmu *pmu = &per_cpu(cpu_pmu_evs, cpu);
	unsigned long flags;

	local_irq_save(flags);
	if (static_branch_unlikely(&fie_ready) && cpu_active(cpu))
		fie_collect(cpu);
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
	/* PMU hardware may have been reset and restored by cpu_pm_exit(). */
	if (static_branch_unlikely(&fie_ready) && cpu_active(cpu))
		fie_rebase(cpu, pmu);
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

	pmu->event = event;
	pmu->idle = false;
	pmu->valid = false;
	local_irq_save(flags);
	reset_sfd_data(&pmu->sfd);
	/* A pinned event may be unscheduled despite successful allocation. */
	if (static_branch_unlikely(&fie_ready) && !READ_ONCE(fie_suspended))
		fie_rebase(cpu, pmu);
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
	reset_sfd_data(&pmu->sfd);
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
