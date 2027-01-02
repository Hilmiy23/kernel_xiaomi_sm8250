// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include "decision_stats.h"

DEFINE_PER_CPU(struct sched_decisions, sched_decisions);

static int sched_decisions_show(struct seq_file *m, void *v)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		struct sched_decisions *s = &per_cpu(sched_decisions, cpu);

		seq_printf(m, "cpu%d", cpu);
#define show_count(field) seq_printf(m, " " #field "=%llu", READ_ONCE(s->field))
		show_count(cass_rt_blocked);
		show_count(cass_clamp);
		show_count(cass_overload);
		show_count(cass_pressure);
		show_count(cass_pinned);
		show_count(cass_softirq);
		show_count(cass_fit);
		show_count(cass_prime);
		show_count(cass_util);
		show_count(cass_runnable);
		show_count(cass_idle);
		show_count(cass_sync);
		show_count(cass_latency);
		show_count(cass_capacity);
		show_count(cass_previous);
		show_count(cass_cache);
		show_count(cass_tie);
		show_count(sugov_calls);
		show_count(sugov_same_time);
		show_count(fie_updates);
		show_count(fie_fallback);
		show_count(sugov_iowait_apply);
		show_count(sugov_iowait_decay);
		show_count(sugov_iowait_reuse);
#undef show_count
		seq_putc(m, '\n');
	}
	return 0;
}

static int __init sched_decisions_init(void)
{
	return proc_create_single("sched_decisions", 0400, NULL,
				  sched_decisions_show) ? 0 : -ENOMEM;
}
late_initcall(sched_decisions_init);
