// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2018, 2019, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "arm-memlat-mon: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/cpu_pm.h>
#include <linux/cpu.h>
#include <linux/of_fdt.h>
#include "governor.h"
#include "governor_memlat.h"
#include <linux/perf_event.h>
#include <linux/of_device.h>
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/freezer.h>
#include <linux/timer.h>
#include <linux/jiffies.h>
#include <linux/spinlock.h>
#include <linux/math64.h>

enum common_ev_idx {
	INST_IDX,
	CYC_IDX,
	STALL_IDX,
	NUM_COMMON_EVS
};
#define INST_EV		0x08
#define CYC_EV		0x11

enum mon_type {
	MEMLAT_CPU_GRP,
	MEMLAT_MON,
	COMPUTE_MON,
	NUM_MON_TYPES
};

struct event_data {
	struct perf_event *pevent;
	unsigned long prev_count;
	unsigned long last_delta;
};

struct cpu_data {
	struct timer_list	timer;
	struct memlat_cpu_grp	*cpu_grp;
	unsigned int		cpu;
	struct event_data common_evs[NUM_COMMON_EVS];
	struct event_data *last_miss;
	unsigned long freq;
	unsigned long stall_pct;
};

/**
 * struct memlat_mon - A specific consumer of cpu_grp generic counters.
 *
 * @is_active:			Whether or not this mon is currently running
 *				memlat.
 * @is_suspended:		Whether private updates are suspended.
 * @cpus:			CPUs this mon votes on behalf of. Must be a
 *				subset of @cpu_grp's CPUs. If no CPUs provided,
 *				defaults to using all of @cpu_grp's CPUs.
 * @miss_ev_id:			The event code corresponding to the @miss_ev
 *				perf event. Will be 0 for compute.
 * @access_ev_id:		The event code corresponding to the @access_ev
 *				perf event. Optional - only needed for writeback
 *				percent.
 * @wb_ev_id:			The event code corresponding to the @wb_ev perf
 *				event. Optional - only needed for writeback
 *				percent.
 * @miss_ev:			The cache miss perf event exclusive to this
 *				mon. Will be NULL for compute.
 * @access_ev:			The cache access perf event exclusive to this
 *				mon. Optional - only needed for writeback
 *				percent.
 * @wb_ev:			The cache writeback perf event exclusive to this
 *				mon. Optional - only needed for writeback
 *				percent.
 * @requested_update_ms:	The mon's desired polling rate. The lowest
 *				@requested_update_ms of all mons determines
 *				@cpu_grp's update_ms.
 * @hw:				The memlat_hwmon struct corresponding to this
 *				mon's specific memlat instance.
 * @cpu_grp:			The cpu_grp who owns this mon.
 */
struct memlat_mon {
	bool			is_active;
	bool			is_suspended;
	cpumask_t		cpus;
	unsigned int		miss_ev_id;
	unsigned int		access_ev_id;
	unsigned int		wb_ev_id;
	unsigned int		requested_update_ms;
	struct event_data	*miss_ev;
	struct event_data	*access_ev;
	struct event_data	*wb_ev;
	struct memlat_hwmon	hw;

	struct memlat_cpu_grp	*cpu_grp;
};

/**
 * struct memlat_cpu_grp - A coordinator of both HW reads and devfreq updates
 * for one or more memlat_mons.
 *
 * @cpus:			The CPUs this cpu_grp will read events from.
 * @common_ev_ids:		The event codes of the events all mons need.
 * @cpus_data:			The cpus data array of length #cpus. Includes
 *				event_data of all the events all mons need as
 *				well as common computed cpu data like freq.
 * @last_update_ts:		Used to avoid redundant reads.
 * @last_ts_delta_us:		The time difference between the most recent
 *				update and the one before that. Used to compute
 *				effective frequency.
 * @thread:			The kthread used for handling updates.
 * @waitq:			Waitqueue to wake the kthread.
 * @kick:			Atomic flag to signal the kthread.
 * @timer_lock:		Protects periodic sampling state and the deadline.
 * @sampling:			Whether periodic sampling is enabled.
 * @next_sample:		The next group sampling deadline, in jiffies.
 * @hp_node:			CPU hotplug instance for this group.
 * @update_ms:			The requested sampling interval in milliseconds.
 * @num_mons:		The number of @mons for this cpu_grp.
 * @num_inited_mons:	The number of @mons who have probed.
 * @num_active_mons:	The number of @mons currently running
 *				memlat.
 * @mons:			All of the memlat_mon structs representing
 *				the different voters who share this cpu_grp.
 * @mons_lock:		A lock used to protect the @mons.
 * @state_lock:		Serializes start/stop through kthread teardown.
 * @init_mons_lock:		Serializes monitor probing.
 */
struct memlat_cpu_grp {
	cpumask_t		cpus;
	unsigned int		common_ev_ids[NUM_COMMON_EVS];
	struct cpu_data		*cpus_data;
	ktime_t			last_update_ts;
	unsigned long		last_ts_delta_us;

	struct task_struct	*thread;
	wait_queue_head_t	waitq;
	atomic_t		kick;
	spinlock_t		timer_lock;
	bool			sampling;
	unsigned long		next_sample;
	struct hlist_node	hp_node;
	unsigned int		update_ms;

	unsigned int		num_mons;
	unsigned int		num_inited_mons;
	unsigned int		num_active_mons;
	struct memlat_mon	*mons;
	struct mutex		mons_lock;
	struct mutex		state_lock;
	struct mutex		init_mons_lock;
#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
	u64			samples;
	u64			sample_us;
	u64			kicks;
	u64			late_kicks;
	u64			coalesced;
#endif
};

#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
static ssize_t memlat_stats_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct memlat_cpu_grp *grp = dev_get_drvdata(dev);
	unsigned long flags;
	u64 samples, us, kicks, late, coalesced;

	mutex_lock(&grp->mons_lock);
	samples = grp->samples;
	us = grp->sample_us;
	spin_lock_irqsave(&grp->timer_lock, flags);
	kicks = grp->kicks;
	late = grp->late_kicks;
	coalesced = grp->coalesced;
	spin_unlock_irqrestore(&grp->timer_lock, flags);
	mutex_unlock(&grp->mons_lock);

	return scnprintf(buf, PAGE_SIZE,
			 "samples=%llu us=%llu kicks=%llu late=%llu coalesced=%llu\n",
			 samples, us, kicks, late, coalesced);
}

static struct device_attribute dev_attr_memlat_stats =
	__ATTR_RO_MODE(memlat_stats, 0400);
static struct attribute *memlat_stats_attrs[] = {
	&dev_attr_memlat_stats.attr, NULL,
};
ATTRIBUTE_GROUPS(memlat_stats);
#endif

struct memlat_mon_spec {
	enum mon_type type;
};

/* Arrays contain one entry per CPU in the mask, including sparse masks. */
static inline unsigned int memlat_cpu_index(const cpumask_t *cpus,
					    unsigned int cpu)
{
	return bitmap_weight(cpumask_bits(cpus), cpu);
}

#define to_cpu_data(cpu_grp, cpu) \
	(&cpu_grp->cpus_data[memlat_cpu_index(&cpu_grp->cpus, cpu)])
#define to_common_evs(cpu_grp, cpu) \
	(to_cpu_data(cpu_grp, cpu)->common_evs)
#define to_devstats(mon, cpu) \
	(&mon->hw.core_stats[memlat_cpu_index(&mon->cpus, cpu)])
#define to_mon(hwmon) container_of(hwmon, struct memlat_mon, hw)

static int memlat_hp_state;

static inline void read_event(struct event_data *event,
			      const struct event_data *sample)
{
	struct perf_event *pevent = event->pevent;
	u64 total, enabled, running;

	if (!pevent)
		return;

	/* Share the absolute count, never another monitor's baseline. */
	if (sample && sample->pevent == pevent)
		total = sample->prev_count;
	else
		total = perf_event_read_value(pevent, &enabled, &running);

	event->last_delta = total - event->prev_count;
	event->prev_count = total;
}

static void update_counts(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int cpu, i;
	struct memlat_mon *mon;
	ktime_t now = ktime_get();
	unsigned long delta = ktime_us_delta(now, cpu_grp->last_update_ts);

	cpu_grp->last_ts_delta_us = delta;
	cpu_grp->last_update_ts = now;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct cpu_data *cpu_data = to_cpu_data(cpu_grp, cpu);
		struct event_data *common_evs = cpu_data->common_evs;
		unsigned long cycles;

		cpu_data->last_miss = NULL;
		for (i = 0; i < NUM_COMMON_EVS; i++)
			read_event(&common_evs[i], NULL);

		cycles = common_evs[CYC_IDX].last_delta;
		cpu_data->freq = cycles / max(1UL, delta);
		if (!cycles)
			cpu_data->stall_pct = 0;
		else if (!common_evs[STALL_IDX].pevent)
			cpu_data->stall_pct = 100;
		else
			cpu_data->stall_pct = div64_u64(
				100ULL * common_evs[STALL_IDX].last_delta,
				cycles);
	}

	for (i = 0; i < cpu_grp->num_mons; i++) {
		mon = &cpu_grp->mons[i];

		/* Keep suspended monitors aligned with the shared counters. */
		if (!mon->is_active || !mon->miss_ev)
			continue;

		for_each_cpu(cpu, &mon->cpus) {
			unsigned int mon_idx =
				memlat_cpu_index(&mon->cpus, cpu);
			struct cpu_data *data = to_cpu_data(cpu_grp, cpu);
			struct event_data *miss = &mon->miss_ev[mon_idx];

			read_event(miss, data->last_miss);
			data->last_miss = miss;

			if (mon->wb_ev_id && mon->access_ev_id) {
				read_event(&mon->wb_ev[mon_idx], NULL);
				read_event(&mon->access_ev[mon_idx], NULL);
			}
		}
	}
}

/* Publish only complete samples to asynchronous devfreq updates. */
static void memlat_publish_stats(struct memlat_mon *mon)
{
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;
	unsigned int cpu;

	lockdep_assert_held(&mon->hw.df->lock);

	for_each_cpu(cpu, &mon->cpus) {
		struct cpu_data *cpu_data = to_cpu_data(cpu_grp, cpu);
		struct event_data *common_evs = cpu_data->common_evs;
		unsigned int mon_idx =
			memlat_cpu_index(&mon->cpus, cpu);
		struct dev_stats *devstats = to_devstats(mon, cpu);

		devstats->freq = cpu_data->freq;
		devstats->stall_pct = cpu_data->stall_pct;
		devstats->inst_count = common_evs[INST_IDX].last_delta;

		if (mon->miss_ev)
			devstats->mem_count =
				mon->miss_ev[mon_idx].last_delta;
		else {
			devstats->inst_count = 0;
			devstats->mem_count = 1;
		}

		if (mon->access_ev_id && mon->wb_ev_id &&
		    mon->access_ev[mon_idx].last_delta)
			devstats->wb_pct = div64_u64(
				100ULL * mon->wb_ev[mon_idx].last_delta,
				mon->access_ev[mon_idx].last_delta);
		else
			devstats->wb_pct = 0;
	}
}

static void delete_event(struct event_data *event)
{
	event->prev_count = event->last_delta = 0;
	if (event->pevent) {
		perf_event_release_kernel(event->pevent);
		event->pevent = NULL;
	}
}

static struct perf_event_attr *alloc_attr(void)
{
	struct perf_event_attr *attr;

	attr = kzalloc(sizeof(struct perf_event_attr), GFP_KERNEL);
	if (!attr)
		return attr;

	attr->type = PERF_TYPE_RAW;
	attr->size = sizeof(struct perf_event_attr);
	attr->pinned = 1;
	attr->exclude_idle = 1;

	return attr;
}

static int set_event(struct event_data *ev, int cpu, unsigned int event_id,
		     struct perf_event_attr *attr)
{
	struct perf_event *pevent;
	u64 enabled, running;

	if (!event_id)
		return 0;

	attr->config = event_id;
	pevent = perf_event_create_kernel_counter(attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(pevent))
		return PTR_ERR(pevent);

	ev->pevent = pevent;
	perf_event_enable(pevent);
	/* Another monitor may already own this shared perf event. */
	ev->prev_count = perf_event_read_value(pevent, &enabled, &running);
	ev->last_delta = 0;

	return 0;
}

static int init_common_evs(struct memlat_cpu_grp *cpu_grp,
			   struct perf_event_attr *attr)
{
	unsigned int cpu, i;
	int ret = 0;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct event_data *common_evs = to_common_evs(cpu_grp, cpu);

		for (i = 0; i < NUM_COMMON_EVS; i++) {
			ret = set_event(&common_evs[i], cpu,
					cpu_grp->common_ev_ids[i], attr);
			if (ret)
				return ret;
		}
	}

	return ret;
}

static void free_common_evs(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int cpu, i;

	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct event_data *common_evs = to_common_evs(cpu_grp, cpu);

		for (i = 0; i < NUM_COMMON_EVS; i++)
			delete_event(&common_evs[i]);
	}
}

static void free_mon_evs(struct memlat_mon *mon)
{
	unsigned int cpu;

	for_each_cpu(cpu, &mon->cpus) {
		unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

		if (mon->miss_ev)
			delete_event(&mon->miss_ev[idx]);
		if (mon->access_ev)
			delete_event(&mon->access_ev[idx]);
		if (mon->wb_ev)
			delete_event(&mon->wb_ev[idx]);
	}
}

/* A pinned deferrable timer never wakes an idle CPU just to sample. */
static void memlat_timer(struct timer_list *timer)
{
	struct cpu_data *data = from_timer(data, timer, timer);
	struct memlat_cpu_grp *cpu_grp = data->cpu_grp;
	unsigned long flags, period;

	spin_lock_irqsave(&cpu_grp->timer_lock, flags);
	if (!cpu_grp->sampling || data->cpu != smp_processor_id())
		goto unlock;

	period = msecs_to_jiffies(cpu_grp->update_ms);
	if (time_after_eq(jiffies, cpu_grp->next_sample)) {
#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
		cpu_grp->kicks++;
		if (time_after_eq(jiffies, cpu_grp->next_sample + period))
			cpu_grp->late_kicks++;
#endif
		cpu_grp->next_sample = jiffies + period;
		if (!atomic_xchg(&cpu_grp->kick, 1))
			wake_up(&cpu_grp->waitq);
#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
		else
			cpu_grp->coalesced++;
#endif
	}
	mod_timer(timer, jiffies + period);

unlock:
	spin_unlock_irqrestore(&cpu_grp->timer_lock, flags);
}

static int memlat_cpu_online(unsigned int cpu, struct hlist_node *node)
{
	struct memlat_cpu_grp *cpu_grp =
		container_of(node, struct memlat_cpu_grp, hp_node);
	struct timer_list *timer;
	unsigned long flags;

	if (!cpumask_test_cpu(cpu, &cpu_grp->cpus))
		return 0;

	timer = &to_cpu_data(cpu_grp, cpu)->timer;
	spin_lock_irqsave(&cpu_grp->timer_lock, flags);
	if (cpu_grp->sampling)
		mod_timer(timer,
			  jiffies + msecs_to_jiffies(cpu_grp->update_ms));
	spin_unlock_irqrestore(&cpu_grp->timer_lock, flags);

	return 0;
}

static int memlat_cpu_offline(unsigned int cpu, struct hlist_node *node)
{
	struct memlat_cpu_grp *cpu_grp =
		container_of(node, struct memlat_cpu_grp, hp_node);

	if (cpumask_test_cpu(cpu, &cpu_grp->cpus))
		del_timer_sync(&to_cpu_data(cpu_grp, cpu)->timer);

	return 0;
}

/* The caller holds mons_lock, before taking any devfreq lock. */
static void memlat_update_freqs(struct memlat_cpu_grp *cpu_grp)
{
	unsigned int i;

	for (i = 0; i < cpu_grp->num_mons; i++) {
		struct memlat_mon *mon = &cpu_grp->mons[i];
		struct devfreq *df;
		int ret;

		if (!mon->is_active || mon->is_suspended)
			continue;

		df = mon->hw.df;
		mutex_lock(&df->lock);
		memlat_publish_stats(mon);
		ret = update_devfreq(df);
		if (ret < 0)
			dev_err_ratelimited(mon->hw.dev,
					    "Memlat update failed: %d\n", ret);
		mutex_unlock(&df->lock);
	}
}

static int memlat_thread(void *data)
{
	struct memlat_cpu_grp *cpu_grp = data;

	set_freezable();

	while (true) {
		wait_event_interruptible(cpu_grp->waitq,
					 atomic_read(&cpu_grp->kick) ||
					 kthread_should_stop() ||
					 freezing(current));

		if (kthread_freezable_should_stop(NULL))
			break;

		if (!atomic_xchg(&cpu_grp->kick, 0))
			continue;
		if (oops_in_progress)
			continue;

		mutex_lock(&cpu_grp->mons_lock);
		if (cpu_grp->num_active_mons &&
		    cpu_grp->update_ms != UINT_MAX) {
			update_counts(cpu_grp);
#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
			cpu_grp->samples++;
			cpu_grp->sample_us += cpu_grp->last_ts_delta_us;
#endif
			memlat_update_freqs(cpu_grp);
		}

		mutex_unlock(&cpu_grp->mons_lock);
	}

	return 0;
}

static void set_update_ms(struct memlat_cpu_grp *cpu_grp);

static int start_hwmon(struct memlat_hwmon *hw)
{
	int ret = 0;
	unsigned int cpu;
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;
	struct task_struct *thread = NULL;
	bool should_init_cpu_grp;
	struct perf_event_attr *attr = alloc_attr();

	if (!attr)
		return -ENOMEM;

	mutex_lock(&cpu_grp->state_lock);
	mutex_lock(&cpu_grp->mons_lock);
	if (mon->is_active)
		goto unlock_out;

	should_init_cpu_grp = !cpu_grp->num_active_mons;
	if (should_init_cpu_grp) {
		ret = init_common_evs(cpu_grp, attr);
		if (ret)
			goto fail;

		atomic_set(&cpu_grp->kick, 0);
		cpu_grp->thread = kthread_run(memlat_thread, cpu_grp,
					      "memlat_%d",
					      cpumask_first(&cpu_grp->cpus));
		if (IS_ERR(cpu_grp->thread)) {
			ret = PTR_ERR(cpu_grp->thread);
			dev_err(mon->hw.dev, "Failed to create memlat kthread: %d\n",
				ret);
			cpu_grp->thread = NULL;
			goto fail;
		}
	}

	if (!should_init_cpu_grp) {
		update_counts(cpu_grp);
		memlat_update_freqs(cpu_grp);
	}

	if (mon->miss_ev) {
		for_each_cpu(cpu, &mon->cpus) {
			unsigned int idx = memlat_cpu_index(&mon->cpus, cpu);

			ret = set_event(&mon->miss_ev[idx], cpu,
					mon->miss_ev_id, attr);
			if (ret)
				goto fail;

			if (mon->access_ev_id && mon->wb_ev_id) {
				ret = set_event(&mon->access_ev[idx], cpu,
						mon->access_ev_id, attr);
				if (ret)
					goto fail;

				ret = set_event(&mon->wb_ev[idx], cpu,
						mon->wb_ev_id, attr);
				if (ret)
					goto fail;
			}
		}
	}

	mon->is_suspended = false;
	mon->is_active = true;
	cpu_grp->num_active_mons++;
	mon->requested_update_ms = hw->df->profile->polling_ms;
	if (should_init_cpu_grp)
		cpu_grp->last_update_ts = ktime_get();
	set_update_ms(cpu_grp);
	goto unlock_out;

fail:
	free_mon_evs(mon);
	if (should_init_cpu_grp) {
		thread = cpu_grp->thread;

		cpu_grp->thread = NULL;
		free_common_evs(cpu_grp);
	}

unlock_out:
	mutex_unlock(&cpu_grp->mons_lock);
	if (thread)
		kthread_stop(thread);
	mutex_unlock(&cpu_grp->state_lock);
	kfree(attr);

	return ret;
}

static void stop_hwmon(struct memlat_hwmon *hw)
{
	unsigned int cpu;
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;
	struct task_struct *thread = NULL;

	mutex_lock(&cpu_grp->state_lock);
	mutex_lock(&cpu_grp->mons_lock);
	if (!mon->is_active)
		goto unlock_out;

	mon->is_active = false;
	mon->is_suspended = false;
	cpu_grp->num_active_mons--;
	set_update_ms(cpu_grp);
	free_mon_evs(mon);

	for_each_cpu(cpu, &mon->cpus) {
		struct dev_stats *devstats = to_devstats(mon, cpu);

		devstats->inst_count = 0;
		devstats->mem_count = 0;
		devstats->freq = 0;
		devstats->stall_pct = 0;
		devstats->wb_pct = 0;
	}

	if (!cpu_grp->num_active_mons) {
		thread = cpu_grp->thread;
		cpu_grp->thread = NULL;
		free_common_evs(cpu_grp);
	}

unlock_out:
	mutex_unlock(&cpu_grp->mons_lock);
	if (thread)
		kthread_stop(thread);
	mutex_unlock(&cpu_grp->state_lock);
}

/**
 * We should set update_ms to the lowest requested_update_ms of all of the
 * running mons, or UINT_MAX (i.e. stop polling) if none requests polling.
 * This is expected to be called with cpu_grp->mons_lock taken.
 */
static void set_update_ms(struct memlat_cpu_grp *cpu_grp)
{
	struct memlat_mon *mon;
	unsigned int i, cpu, new_update_ms = UINT_MAX;
	unsigned long flags;

	for (i = 0; i < cpu_grp->num_mons; i++) {
		mon = &cpu_grp->mons[i];
		if (mon->is_active && !mon->is_suspended &&
		    mon->requested_update_ms)
			new_update_ms =
				min(new_update_ms, mon->requested_update_ms);
	}

	if (new_update_ms == cpu_grp->update_ms)
		return;

	/* Exclude online/offline callbacks while moving the pinned timers. */
	get_online_cpus();
	spin_lock_irqsave(&cpu_grp->timer_lock, flags);
	cpu_grp->sampling = false;
	spin_unlock_irqrestore(&cpu_grp->timer_lock, flags);

	for_each_cpu(cpu, &cpu_grp->cpus)
		del_timer_sync(&to_cpu_data(cpu_grp, cpu)->timer);
	atomic_set(&cpu_grp->kick, 0);

	spin_lock_irqsave(&cpu_grp->timer_lock, flags);
	cpu_grp->update_ms = new_update_ms;
	if (new_update_ms != UINT_MAX) {
		unsigned long expires;

		expires = jiffies + msecs_to_jiffies(new_update_ms);

		cpu_grp->next_sample = expires;
		cpu_grp->sampling = true;
		for_each_cpu_and(cpu, &cpu_grp->cpus, cpu_online_mask) {
			struct timer_list *timer;

			timer = &to_cpu_data(cpu_grp, cpu)->timer;

			timer->expires = expires;
			add_timer_on(timer, cpu);
		}
	}
	spin_unlock_irqrestore(&cpu_grp->timer_lock, flags);
	put_online_cpus();
}

static void suspend_hwmon(struct memlat_hwmon *hw)
{
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;

	mutex_lock(&cpu_grp->mons_lock);
	if (mon->is_active) {
		mon->is_suspended = true;
		set_update_ms(cpu_grp);
	}
	mutex_unlock(&cpu_grp->mons_lock);
}

static void resume_hwmon(struct memlat_hwmon *hw)
{
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;

	mutex_lock(&cpu_grp->mons_lock);
	if (mon->is_active) {
		/* Discard activity while every private vote was quiesced. */
		if (cpu_grp->update_ms == UINT_MAX)
			update_counts(cpu_grp);
		mon->is_suspended = false;
		set_update_ms(cpu_grp);
	}
	mutex_unlock(&cpu_grp->mons_lock);
}

static void request_update_ms(struct memlat_hwmon *hw, unsigned int update_ms)
{
	struct devfreq *df = hw->df;
	struct memlat_mon *mon = to_mon(hw);
	struct memlat_cpu_grp *cpu_grp = mon->cpu_grp;

	mutex_lock(&df->lock);
	df->profile->polling_ms = update_ms;
	mutex_unlock(&df->lock);

	mutex_lock(&cpu_grp->mons_lock);
	mon->requested_update_ms = update_ms;
	set_update_ms(cpu_grp);
	mutex_unlock(&cpu_grp->mons_lock);
}

static int get_mask_from_dev_handle(struct platform_device *pdev,
					cpumask_t *mask)
{
	struct device *dev = &pdev->dev;
	struct device_node *dev_phandle;
	struct device *cpu_dev;
	int cpu, i = 0;
	int ret = -ENOENT;

	dev_phandle = of_parse_phandle(dev->of_node, "qcom,cpulist", i++);
	while (dev_phandle) {
		for_each_possible_cpu(cpu) {
			cpu_dev = get_cpu_device(cpu);
			if (cpu_dev && cpu_dev->of_node == dev_phandle) {
				cpumask_set_cpu(cpu, mask);
				ret = 0;
				break;
			}
		}
		of_node_put(dev_phandle);
		dev_phandle = of_parse_phandle(dev->of_node,
						"qcom,cpulist", i++);
	}

	return ret;
}

static struct device_node *parse_child_nodes(struct device *dev)
{
	struct device_node *of_child;
	int ddr_type_of = -1;
	int ddr_type = of_fdt_get_ddrtype();
	int ret;

	for_each_child_of_node(dev->of_node, of_child) {
		ret = of_property_read_u32(of_child, "qcom,ddr-type",
							&ddr_type_of);
		if (!ret && (ddr_type == ddr_type_of)) {
			dev_dbg(dev,
				"ddr-type = %d, is matching DT entry\n",
				ddr_type_of);
			return of_child;
		}
	}
	return NULL;
}

static void memlat_unregister_notifiers(void *data)
{
	struct memlat_cpu_grp *cpu_grp = data;

	cpuhp_state_remove_instance(memlat_hp_state, &cpu_grp->hp_node);
}

static int memlat_cpu_grp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct memlat_cpu_grp *cpu_grp;
	int ret = 0;
	unsigned int event_id, num_cpus, num_mons, cpu;

	cpu_grp = devm_kzalloc(dev, sizeof(*cpu_grp), GFP_KERNEL);
	if (!cpu_grp)
		return -ENOMEM;

	if (get_mask_from_dev_handle(pdev, &cpu_grp->cpus)) {
		dev_err(dev, "No CPUs specified.\n");
		return -ENODEV;
	}

	num_mons = of_get_available_child_count(dev->of_node);

	if (!num_mons) {
		dev_err(dev, "No mons provided.\n");
		return -ENODEV;
	}

	cpu_grp->num_mons = num_mons;
	cpu_grp->num_inited_mons = 0;

	cpu_grp->mons =
		devm_kzalloc(dev, num_mons * sizeof(*cpu_grp->mons),
			     GFP_KERNEL);
	if (!cpu_grp->mons)
		return -ENOMEM;

	ret = of_property_read_u32(dev->of_node, "qcom,inst-ev", &event_id);
	if (ret) {
		dev_dbg(dev, "Inst event not specified. Using def:0x%x\n",
			INST_EV);
		event_id = INST_EV;
	}
	cpu_grp->common_ev_ids[INST_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,cyc-ev", &event_id);
	if (ret) {
		dev_dbg(dev, "Cyc event not specified. Using def:0x%x\n",
			CYC_EV);
		event_id = CYC_EV;
	}
	cpu_grp->common_ev_ids[CYC_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,stall-ev", &event_id);
	if (ret)
		dev_dbg(dev, "Stall event not specified. Skipping.\n");
	else
		cpu_grp->common_ev_ids[STALL_IDX] = event_id;

	num_cpus = cpumask_weight(&cpu_grp->cpus);
	cpu_grp->cpus_data =
		devm_kzalloc(dev, num_cpus * sizeof(*cpu_grp->cpus_data),
			     GFP_KERNEL);
	if (!cpu_grp->cpus_data)
		return -ENOMEM;

	mutex_init(&cpu_grp->mons_lock);
	mutex_init(&cpu_grp->state_lock);
	mutex_init(&cpu_grp->init_mons_lock);
	spin_lock_init(&cpu_grp->timer_lock);
	for_each_cpu(cpu, &cpu_grp->cpus) {
		struct cpu_data *data = to_cpu_data(cpu_grp, cpu);

		data->cpu_grp = cpu_grp;
		data->cpu = cpu;
		timer_setup(&data->timer, memlat_timer,
			    TIMER_DEFERRABLE | TIMER_PINNED);
	}
	init_waitqueue_head(&cpu_grp->waitq);
	atomic_set(&cpu_grp->kick, 0);
	cpu_grp->update_ms = UINT_MAX;

	ret = cpuhp_state_add_instance(memlat_hp_state, &cpu_grp->hp_node);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, memlat_unregister_notifiers,
				      cpu_grp);
	if (ret)
		return ret;

	dev_set_drvdata(dev, cpu_grp);
#ifdef CONFIG_DEVFREQ_MEMLAT_STATS
	if (devm_device_add_groups(dev, memlat_stats_groups))
		dev_warn(dev, "Could not expose memlat counters\n");
#endif
	return 0;
}

static int memlat_mon_probe(struct platform_device *pdev, bool is_compute)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	struct memlat_cpu_grp *cpu_grp;
	struct memlat_mon *mon;
	struct memlat_hwmon *hw;
	unsigned int event_id, num_cpus, cpu;

	cpu_grp = dev_get_drvdata(dev->parent);
	if (!cpu_grp) {
		dev_err(dev, "Mon initialized without cpu_grp.\n");
		return -ENODEV;
	}

	mutex_lock(&cpu_grp->init_mons_lock);
	if (cpu_grp->num_inited_mons >= cpu_grp->num_mons) {
		mutex_unlock(&cpu_grp->init_mons_lock);
		return -ENOSPC;
	}

	mon = &cpu_grp->mons[cpu_grp->num_inited_mons];
	mon->cpu_grp = cpu_grp;

	if (get_mask_from_dev_handle(pdev, &mon->cpus)) {
		cpumask_copy(&mon->cpus, &cpu_grp->cpus);
	} else {
		if (!cpumask_subset(&mon->cpus, &cpu_grp->cpus)) {
			dev_err(dev,
				"Mon CPUs must be a subset of cpu_grp CPUs. mon=%*pbl cpu_grp=%*pbl\n",
				cpumask_pr_args(&mon->cpus),
				cpumask_pr_args(&cpu_grp->cpus));
			ret = -EINVAL;
			goto unlock_out;
		}
	}

	num_cpus = cpumask_weight(&mon->cpus);

	hw = &mon->hw;
	hw->of_node = of_parse_phandle(dev->of_node, "qcom,target-dev", 0);
	if (!hw->of_node) {
		dev_err(dev, "Couldn't find a target device.\n");
		ret = -ENODEV;
		goto unlock_out;
	}
	hw->dev = dev;
	hw->num_cores = num_cpus;
	hw->should_ignore_df_monitor = true;
	hw->core_stats = devm_kzalloc(dev, num_cpus * sizeof(*(hw->core_stats)),
				      GFP_KERNEL);
	if (!hw->core_stats) {
		ret = -ENOMEM;
		goto unlock_out;
	}

	for_each_cpu(cpu, &mon->cpus)
		to_devstats(mon, cpu)->id = cpu;

	hw->start_hwmon = &start_hwmon;
	hw->stop_hwmon = &stop_hwmon;
	hw->suspend_hwmon = &suspend_hwmon;
	hw->resume_hwmon = &resume_hwmon;
	if (of_get_child_count(dev->of_node))
		hw->get_child_of_node = &parse_child_nodes;
	hw->request_update_ms = &request_update_ms;

	/*
	 * Compute mons rely solely on common events.
	 */
	if (is_compute) {
		mon->miss_ev_id = 0;
		mon->access_ev_id = 0;
		mon->wb_ev_id = 0;
		ret = register_compute(dev, hw);
	} else {
		mon->miss_ev =
			devm_kzalloc(dev, num_cpus * sizeof(*mon->miss_ev),
				     GFP_KERNEL);
		if (!mon->miss_ev) {
			ret = -ENOMEM;
			goto unlock_out;
		}

		ret = of_property_read_u32(dev->of_node, "qcom,cachemiss-ev",
						&event_id);
		if (ret) {
			dev_err(dev, "Cache miss event missing for mon: %d\n",
					ret);
			ret = -EINVAL;
			goto unlock_out;
		}
		mon->miss_ev_id = event_id;

		ret = of_property_read_u32(dev->of_node, "qcom,access-ev",
					   &event_id);
		if (ret)
			dev_dbg(dev, "Access event not specified. Skipping.\n");
		else
			mon->access_ev_id = event_id;

		ret = of_property_read_u32(dev->of_node, "qcom,wb-ev",
					   &event_id);
		if (ret)
			dev_dbg(dev, "WB event not specified. Skipping.\n");
		else
			mon->wb_ev_id = event_id;

		if (mon->wb_ev_id && mon->access_ev_id) {
			mon->access_ev =
				devm_kzalloc(dev, num_cpus *
					     sizeof(*mon->access_ev),
					     GFP_KERNEL);
			if (!mon->access_ev) {
				ret = -ENOMEM;
				goto unlock_out;
			}

			mon->wb_ev =
				devm_kzalloc(dev, num_cpus *
					     sizeof(*mon->wb_ev), GFP_KERNEL);
			if (!mon->wb_ev) {
				ret = -ENOMEM;
				goto unlock_out;
			}
		}

		ret = register_memlat(dev, hw);
	}

	if (!ret)
		cpu_grp->num_inited_mons++;

unlock_out:
	if (ret) {
		of_node_put(mon->hw.of_node);
		/* A different child can claim this slot on the next probe. */
		mutex_lock(&cpu_grp->mons_lock);
		memset(mon, 0, sizeof(*mon));
		mutex_unlock(&cpu_grp->mons_lock);
	}
	mutex_unlock(&cpu_grp->init_mons_lock);
	return ret;
}

static int arm_memlat_mon_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	const struct memlat_mon_spec *spec = of_device_get_match_data(dev);
	enum mon_type type = NUM_MON_TYPES;

	if (spec)
		type = spec->type;

	switch (type) {
	case MEMLAT_CPU_GRP:
		ret = memlat_cpu_grp_probe(pdev);
		if (!ret && of_get_available_child_count(dev->of_node))
			of_platform_populate(dev->of_node, NULL, NULL, dev);
		break;
	case MEMLAT_MON:
		ret = memlat_mon_probe(pdev, false);
		break;
	case COMPUTE_MON:
		ret = memlat_mon_probe(pdev, true);
		break;
	default:
		/*
		 * This should never happen.
		 */
		dev_err(dev, "Invalid memlat mon type specified: %u\n", type);
		return -EINVAL;
	}

	if (ret) {
		dev_err(dev, "Failure to probe memlat device: %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct memlat_mon_spec spec[] = {
	[0] = { MEMLAT_CPU_GRP },
	[1] = { MEMLAT_MON },
	[2] = { COMPUTE_MON },
};

static const struct of_device_id memlat_match_table[] = {
	{ .compatible = "qcom,arm-memlat-cpugrp", .data = &spec[0] },
	{ .compatible = "qcom,arm-memlat-mon", .data = &spec[1] },
	{ .compatible = "qcom,arm-compute-mon", .data = &spec[2] },
	{}
};

static struct platform_driver arm_memlat_mon_driver = {
	.probe = arm_memlat_mon_driver_probe,
	.driver = {
		.name = "arm-memlat-mon",
		.of_match_table = memlat_match_table,
		.suppress_bind_attrs = true,
	},
};

static int __init arm_memlat_mon_init(void)
{
	int ret;

	ret = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN,
				      "devfreq/memlat:online",
				      memlat_cpu_online, memlat_cpu_offline);
	if (ret < 0)
		return ret;
	memlat_hp_state = ret;

	ret = platform_driver_register(&arm_memlat_mon_driver);
	if (ret)
		cpuhp_remove_multi_state(memlat_hp_state);

	return ret;
}
module_init(arm_memlat_mon_init);

static void __exit arm_memlat_mon_exit(void)
{
	platform_driver_unregister(&arm_memlat_mon_driver);
	cpuhp_remove_multi_state(memlat_hp_state);
}
module_exit(arm_memlat_mon_exit);

MODULE_LICENSE("GPL v2");
