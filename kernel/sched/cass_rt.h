// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024 Sultan Alsawaf <sultan@kerneltoast.com>.
 */

#ifdef CONFIG_SCHED_CASS
int cass_select_task_rq_rt(struct task_struct *p, int prev_cpu, int wake_flags,
			   const struct cpumask *cpus);

static bool cass_rt_fits_capacity(struct task_struct *p, int cpu)
{
	unsigned long min_util = uclamp_eff_value(p, UCLAMP_MIN);
	unsigned long capacity;

	if (!min_util)
		return true;

	capacity = capacity_limit_of(cpu, arch_scale_thermal_pressure(cpu));
	return min(min_util, uclamp_eff_value(p, UCLAMP_MAX)) <= capacity;
}

static int
cass_select_task_rq_rt_filtered(struct task_struct *p, int cpu, int wake_flags)
{
	struct cpumask *lowest_mask = this_cpu_cpumask_var_ptr(local_cpu_mask);
	int this_cpu = raw_smp_processor_id();
	bool sync = !!(wake_flags & WF_SYNC);
	int target;

	if (!(wake_flags & (WF_TTWU | WF_FORK)) ||
	    p->nr_cpus_allowed == 1 || unlikely(!lowest_mask))
		return select_task_rq_rt(p, cpu, wake_flags);

	rcu_read_lock();
	/* Keep RT priority and softirq admission ahead of load balancing. */
	if (!cpupri_find_fitness(&task_rq(p)->rd->cpupri, p, lowest_mask,
				 cass_rt_fits_capacity)) {
		rcu_read_unlock();
		return select_task_rq_rt(p, cpu, wake_flags);
	}

	if (should_honor_rt_sync(cpu_rq(this_cpu), p, sync) &&
	    cpumask_test_cpu(this_cpu, lowest_mask))
		target = this_cpu;
	else
		target = cass_select_task_rq_rt(p, cpu, wake_flags & ~WF_SYNC,
						lowest_mask);
	rcu_read_unlock();

	return target;
}

#define select_task_rq_rt cass_select_task_rq_rt_filtered
#endif /* CONFIG_SCHED_CASS */
