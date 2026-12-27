// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2010-2019, The Linux Foundation. All rights reserved.
 */

#include <drm/drm_refresh_rate.h>
#include <linux/devfreq_cooling.h>
#include <linux/slab.h>

#include "kgsl_device.h"
#include "kgsl_pwrscale.h"
#include "kgsl_trace.h"

/*
 * "SLEEP" is generic counting both NAP & SLUMBER
 * PERIODS generally won't exceed 9 for the relavent 150msec
 * window, but can be significantly smaller and still POPP
 * pushable in cases where SLUMBER is involved.  Hence the
 * additional reliance on PERCENT to make sure a reasonable
 * amount of down-time actually exists.
 */
#define MIN_SLEEP_PERIODS	3
#define MIN_SLEEP_PERCENT	5

static struct kgsl_popp popp_param[POPP_MAX] = {
	{0, 0},
	{-5, 20},
	{-5, 0},
	{0, 0},
};

/**
 * struct kgsl_midframe_info - midframe power stats sampling info
 * @timer - midframe sampling timer
 * @timer_check_ws - Updates powerstats on midframe expiry
 * @device - pointer to kgsl_device
 * @deadline - Current expiry, or zero if cancelled or handled
 * @first_sample_us - Optional first-sample delay for 120 Hz and above
 * @early - Whether this expiry may bypass the ordinary sampling interval
 * @periodic - Whether to rearm the timer after ordinary updates
 */
struct kgsl_midframe_info {
	struct hrtimer timer;
	struct work_struct timer_check_ws;
	struct kgsl_device *device;
	ktime_t deadline;
	u32 first_sample_us;
	bool early;
	bool periodic;
};

static void do_devfreq_suspend(struct work_struct *work);
static void do_devfreq_resume(struct work_struct *work);
static void do_devfreq_notify(struct work_struct *work);

/*
 * kgsl_pwrscale_sleep - notify governor that device is going off
 * @device: The device
 *
 * Called shortly after all pending work is completed.
 */
void kgsl_pwrscale_sleep(struct kgsl_device *device)
{
	struct kgsl_pwrscale *psc = &device->pwrscale;

	psc->bus_status.total_time = 0;
	psc->bus_sample.epoch++;

	if (!device->pwrscale.enabled)
		return;
	device->pwrscale.on_time = 0;

	psc->popp_level = 0;
	clear_bit(POPP_PUSH, &device->pwrscale.popp_state);

	/* to call devfreq_suspend_device() from a kernel thread */
	queue_work(device->pwrscale.devfreq_wq,
		&device->pwrscale.devfreq_suspend_ws);
}
EXPORT_SYMBOL(kgsl_pwrscale_sleep);

/*
 * kgsl_pwrscale_wake - notify governor that device is going on
 * @device: The device
 *
 * Called when the device is returning to an active state.
 */
void kgsl_pwrscale_wake(struct kgsl_device *device)
{
	struct kgsl_power_stats stats;
	struct kgsl_pwrscale *psc = &device->pwrscale;

	if (!device->pwrscale.enabled)
		return;
	/* clear old stats before waking */
	memset(&psc->accum_stats, 0, sizeof(psc->accum_stats));
	psc->bus_status.total_time = 0;

	/* and any hw activity from waking up*/
	device->ftbl->power_stats(device, &stats);

	psc->time = ktime_get();

	psc->next_governor_call = ktime_add_us(psc->time,
			KGSL_GOVERNOR_CALL_INTERVAL);

	/* to call devfreq_resume_device() from a kernel thread */
	queue_work(psc->devfreq_wq, &psc->devfreq_resume_ws);
}
EXPORT_SYMBOL(kgsl_pwrscale_wake);

/*
 * kgsl_pwrscale_busy - update pwrscale state for new work
 * @device: The device
 *
 * Called when new work is submitted to the device.
 * This function must be called with the device mutex locked.
 */
void kgsl_pwrscale_busy(struct kgsl_device *device)
{
	if (!device->pwrscale.enabled)
		return;
	if (device->pwrscale.on_time == 0)
		device->pwrscale.on_time = ktime_to_us(ktime_get());
}
EXPORT_SYMBOL(kgsl_pwrscale_busy);

/**
 * kgsl_pwrscale_update_stats() - update device busy statistics
 * @device: The device
 *
 * Read hardware busy counters and accumulate the results.
 */
void kgsl_pwrscale_update_stats(struct kgsl_device *device)
{
	struct kgsl_pwrctrl *pwrctrl = &device->pwrctrl;
	struct kgsl_pwrscale *psc = &device->pwrscale;

	if (WARN_ON(!mutex_is_locked(&device->mutex)))
		return;

	if (!psc->enabled)
		return;

	if (device->state == KGSL_STATE_ACTIVE) {
		struct kgsl_power_stats stats;

		device->ftbl->power_stats(device, &stats);
		if (psc->popp_level) {
			u64 x = stats.busy_time;
			u64 y = stats.ram_time;

			do_div(x, 100);
			do_div(y, 100);
			x *= popp_param[psc->popp_level].gpu_x;
			y *= popp_param[psc->popp_level].ddr_y;
			trace_kgsl_popp_mod(device, x, y);
			stats.busy_time += x;
			stats.ram_time += y;
		}
		device->pwrscale.accum_stats.busy_time += stats.busy_time;
		device->pwrscale.accum_stats.ram_time += stats.ram_time;
		device->pwrscale.accum_stats.ram_wait += stats.ram_wait;
		pwrctrl->clock_times[pwrctrl->active_pwrlevel] +=
				stats.busy_time;
	}
}
EXPORT_SYMBOL(kgsl_pwrscale_update_stats);

static void kgsl_pwrscale_midframe_arm(struct kgsl_midframe_info *midframe,
				      ktime_t deadline, bool early)
{
	midframe->deadline = deadline;
	midframe->early = early;
	hrtimer_start(&midframe->timer, deadline, HRTIMER_MODE_ABS);
}

/**
 * kgsl_pwrscale_update() - update device busy statistics
 * @device: The device
 *
 * If enough time has passed schedule the next call to devfreq
 * get_dev_status.
 */
void kgsl_pwrscale_update(struct kgsl_device *device)
{
	struct kgsl_pwrscale *psc = &device->pwrscale;
	struct kgsl_midframe_info *midframe = psc->midframe;
	ktime_t t;

	if (WARN_ON(!mutex_is_locked(&device->mutex)))
		return;

	if (!psc->enabled)
		return;

	t = ktime_get();
	if (ktime_before(t, psc->next_governor_call))
		return;

	psc->next_governor_call = ktime_add_us(t, KGSL_GOVERNOR_CALL_INTERVAL);

	/* to call srcu_notifier_call_chain() from a kernel thread */
	if (device->state != KGSL_STATE_SLUMBER)
		queue_work(psc->devfreq_wq, &psc->devfreq_notify_ws);

	if (midframe && midframe->periodic && !midframe->early)
		kgsl_pwrscale_midframe_arm(midframe, psc->next_governor_call,
					  false);
}
EXPORT_SYMBOL(kgsl_pwrscale_update);

void kgsl_pwrscale_midframe_timer_restart(struct kgsl_device *device)
{
	struct kgsl_midframe_info *midframe = device->pwrscale.midframe;
	bool early;
	u32 delay;

	lockdep_assert_held(&device->mutex);
	if (!midframe || !device->pwrscale.enabled)
		return;

	early = midframe->first_sample_us &&
		dsi_panel_get_refresh_rate() >= 120;
	if (!early && !midframe->periodic)
		return;

	delay = early ? midframe->first_sample_us : KGSL_GOVERNOR_CALL_INTERVAL;
	kgsl_pwrscale_midframe_arm(midframe, ktime_add_us(ktime_get(), delay),
				  early);
}
EXPORT_SYMBOL(kgsl_pwrscale_midframe_timer_restart);

void kgsl_pwrscale_midframe_timer_cancel(struct kgsl_device *device)
{
	struct kgsl_midframe_info *midframe = device->pwrscale.midframe;

	lockdep_assert_held(&device->mutex);
	if (midframe) {
		midframe->deadline = 0;
		midframe->early = false;
		hrtimer_cancel(&midframe->timer);
	}
}
EXPORT_SYMBOL(kgsl_pwrscale_midframe_timer_cancel);

static void kgsl_pwrscale_midframe_timer_check(struct work_struct *work)
{
	struct kgsl_midframe_info *midframe = container_of(work,
			struct kgsl_midframe_info, timer_check_ws);
	struct kgsl_device *device = midframe->device;
	struct kgsl_pwrscale *psc = &device->pwrscale;
	ktime_t now;

	mutex_lock(&device->mutex);
	now = ktime_get();
	if (!midframe->deadline || ktime_before(now, midframe->deadline))
		goto out;

	midframe->deadline = 0;
	if (midframe->early && dsi_panel_get_refresh_rate() >= 120)
		psc->next_governor_call = now;
	midframe->early = false;
	if (device->state == KGSL_STATE_ACTIVE)
		kgsl_pwrscale_update(device);

out:
	mutex_unlock(&device->mutex);
}

static enum hrtimer_restart kgsl_pwrscale_midframe_timer(struct hrtimer *timer)
{
	struct kgsl_midframe_info *midframe = container_of(timer,
			struct kgsl_midframe_info, timer);

	queue_work(midframe->device->pwrscale.devfreq_wq,
			&midframe->timer_check_ws);

	return HRTIMER_NORESTART;
}

/*
 * kgsl_pwrscale_disable - temporarily disable the governor
 * @device: The device
 * @turbo: Indicates if pwrlevel should be forced to turbo
 *
 * Temporarily disable the governor, to prevent interference
 * with profiling tools that expect a fixed clock frequency.
 * This function must be called with the device mutex locked.
 */
void kgsl_pwrscale_disable(struct kgsl_device *device, bool turbo)
{
	struct kgsl_pwrscale *psc = &device->pwrscale;

	if (WARN_ON(!mutex_is_locked(&device->mutex)))
		return;

	if (device->pwrscale.devfreqptr)
		queue_work(device->pwrscale.devfreq_wq,
			&device->pwrscale.devfreq_suspend_ws);
	device->pwrscale.enabled = false;
	kgsl_pwrscale_midframe_timer_cancel(device);
	psc->bus_status.total_time = 0;
	psc->bus_sample.epoch++;
	if (turbo)
		kgsl_pwrctrl_pwrlevel_change(device, KGSL_PWRLEVEL_TURBO);
}
EXPORT_SYMBOL(kgsl_pwrscale_disable);

/*
 * kgsl_pwrscale_enable - re-enable the governor
 * @device: The device
 *
 * Reenable the governor after a kgsl_pwrscale_disable() call.
 * This function must be called with the device mutex locked.
 */
void kgsl_pwrscale_enable(struct kgsl_device *device)
{
	if (WARN_ON(!mutex_is_locked(&device->mutex)))
		return;

	if (device->pwrscale.devfreqptr) {
		queue_work(device->pwrscale.devfreq_wq,
			&device->pwrscale.devfreq_resume_ws);
		device->pwrscale.enabled = true;
	} else {
		/*
		 * Don't enable it if devfreq is not set and let the device
		 * run at default level;
		 */
		kgsl_pwrctrl_pwrlevel_change(device,
					device->pwrctrl.default_pwrlevel);
		device->pwrscale.enabled = false;
	}
}
EXPORT_SYMBOL(kgsl_pwrscale_enable);

static int _thermal_adjust(struct kgsl_pwrctrl *pwr, int level)
{
	if (level < pwr->active_pwrlevel)
		return pwr->active_pwrlevel;

	/*
	 * A lower frequency has been recommended!  Stop thermal
	 * cycling (but keep the upper thermal limit) and switch to
	 * the lower frequency.
	 */
	pwr->thermal_cycle = CYCLE_ENABLE;
	del_timer_sync(&pwr->thermal_timer);
	return level;
}

/*
 * Use various metrics including level stability, NAP intervals, and
 * overall GPU freq / DDR freq combination to decide if POPP should
 * be activated.
 */
static bool popp_stable(struct kgsl_device *device)
{
	s64 t;
	s64 nap_time = 0;
	s64 go_time = 0;
	int i, index;
	int nap = 0;
	s64 percent_nap = 0;
	struct kgsl_pwr_event *e;
	struct kgsl_pwrctrl *pwr = &device->pwrctrl;
	struct kgsl_pwrscale *psc = &device->pwrscale;

	if (!test_bit(POPP_ON, &psc->popp_state))
		return false;

	/* If already pushed or running naturally at min don't push further */
	if (test_bit(POPP_PUSH, &psc->popp_state))
		return false;
	if (!psc->popp_level &&
			(pwr->active_pwrlevel == pwr->min_pwrlevel))
		return false;
	if (psc->history[KGSL_PWREVENT_STATE].events == NULL)
		return false;

	t = ktime_to_ms(ktime_get());
	/* Check for recent NAP statistics: NAPping regularly and well? */
	if (pwr->active_pwrlevel == 0) {
		index = psc->history[KGSL_PWREVENT_STATE].index;
		i = index > 0 ? (index - 1) :
			(psc->history[KGSL_PWREVENT_STATE].size - 1);
		while (i != index) {
			e = &psc->history[KGSL_PWREVENT_STATE].events[i];
			if (e->data == KGSL_STATE_NAP ||
				e->data == KGSL_STATE_SLUMBER) {
				if (ktime_to_ms(e->start) + STABLE_TIME > t) {
					nap++;
					nap_time += e->duration;
				}
			} else if (e->data == KGSL_STATE_ACTIVE) {
				if (ktime_to_ms(e->start) + STABLE_TIME > t)
					go_time += e->duration;
			}
			if (i == 0)
				i = psc->history[KGSL_PWREVENT_STATE].size - 1;
			else
				i--;
		}
		if (nap_time && go_time) {
			percent_nap = 100 * nap_time;
			div64_s64(percent_nap, nap_time + go_time);
		}
		trace_kgsl_popp_nap(device, (int)nap_time / 1000, nap,
				percent_nap);
		/* If running high at turbo, don't push */
		if (nap < MIN_SLEEP_PERIODS || percent_nap < MIN_SLEEP_PERCENT)
			return false;
	}

	/* Finally check that there hasn't been a recent change */
	if ((device->pwrscale.freq_change_time + STABLE_TIME) < t) {
		device->pwrscale.freq_change_time = t;
		return true;
	}
	return false;
}

bool kgsl_popp_check(struct kgsl_device *device)
{
	int i;
	unsigned int index;
	struct kgsl_pwrscale *psc = &device->pwrscale;
	struct kgsl_pwr_event *e;

	if (!test_bit(POPP_ON, &psc->popp_state))
		return false;
	if (!test_bit(POPP_PUSH, &psc->popp_state))
		return false;
	if (psc->history[KGSL_PWREVENT_STATE].events == NULL) {
		clear_bit(POPP_PUSH, &psc->popp_state);
		return false;
	}
	index = psc->history[KGSL_PWREVENT_STATE].index;

	e = &psc->history[KGSL_PWREVENT_STATE].events[index];
	if (e->data == KGSL_STATE_SLUMBER)
		e->duration = ktime_us_delta(ktime_get(), e->start);

	/* If there's been a long SLUMBER in recent history, clear the _PUSH */
	for (i = 0; i < psc->history[KGSL_PWREVENT_STATE].size; i++) {
		e = &psc->history[KGSL_PWREVENT_STATE].events[i];
		if ((e->data == KGSL_STATE_SLUMBER) &&
			 (e->duration > POPP_RESET_TIME)) {
			clear_bit(POPP_PUSH, &psc->popp_state);
			return false;
		}
	}
	return true;
}

/*
 * The GPU has been running at the current frequency for a while.  Attempt
 * to lower the frequency for boarderline cases.
 */
static void popp_trans1(struct kgsl_device *device)
{
	struct kgsl_pwrctrl *pwr = &device->pwrctrl;
	struct kgsl_pwrlevel *pl = &pwr->pwrlevels[pwr->active_pwrlevel];
	struct kgsl_pwrscale *psc = &device->pwrscale;
	int old_level = psc->popp_level;

	switch (old_level) {
	case 0:
		psc->popp_level = 2;
		/* If the current level has a high default bus don't push it */
		if (pl->bus_freq == pl->bus_max)
			pwr->bus_mod = 1;
		kgsl_pwrctrl_pwrlevel_change(device, pwr->active_pwrlevel + 1);
		break;
	case 1:
	case 2:
		psc->popp_level++;
		break;
	case 3:
		set_bit(POPP_PUSH, &psc->popp_state);
		psc->popp_level = 0;
		break;
	case POPP_MAX:
	default:
		psc->popp_level = 0;
		break;
	}
}

/*
 * The GPU DCVS algorithm recommends a level change.  Apply any
 * POPP restrictions and update the level accordingly
 */
static int popp_trans2(struct kgsl_device *device, int level)
{
	struct kgsl_pwrctrl *pwr = &device->pwrctrl;
	struct kgsl_pwrscale *psc = &device->pwrscale;

	if (!test_bit(POPP_ON, &psc->popp_state))
		return level;

	clear_bit(POPP_PUSH, &psc->popp_state);
	/* If the governor recommends going down, do it! */
	if (pwr->active_pwrlevel < level) {
		psc->popp_level = 0;
		return level;
	}

	switch (psc->popp_level) {
	case 0:
		/* If the feature isn't engaged, go up immediately */
		break;
	case 1:
		/* Turn off mitigation, and go up a level */
		psc->popp_level = 0;
		break;
	case 2:
	case 3:
		/* Try a more aggressive mitigation */
		psc->popp_level--;
		level++;
		/* Update the stable timestamp */
		device->pwrscale.freq_change_time = ktime_to_ms(ktime_get());
		break;
	case POPP_MAX:
	default:
		psc->popp_level = 0;
		break;
	}

	return level;
}

#ifdef DEVFREQ_FLAG_WAKEUP_MAXFREQ
static inline bool _check_maxfreq(u32 flags)
{
	return (flags & DEVFREQ_FLAG_WAKEUP_MAXFREQ);
}
#else
static inline bool _check_maxfreq(u32 flags)
{
	return false;
}
#endif

static unsigned int kgsl_freq_to_pwrlevel(struct kgsl_pwrctrl *pwr,
					unsigned long freq, bool floor)
{
	int level;
	int bottom = pwr->num_pwrlevels - 2;

	if (floor) {
		for (level = 0; level < bottom; level++)
			if (pwr->pwrlevels[level].gpu_freq <= freq)
				break;
	} else {
		for (level = bottom; level > 0; level--)
			if (pwr->pwrlevels[level].gpu_freq >= freq)
				break;
	}

	return level;
}

/*
 * kgsl_devfreq_target - devfreq_dev_profile.target callback
 * @dev: see devfreq.h
 * @freq: see devfreq.h
 * @flags: see devfreq.h
 *
 * This function expects the device mutex to be unlocked.
 */
int kgsl_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct kgsl_device *device = dev_get_drvdata(dev);
	struct devfreq *devfreq;
	struct kgsl_pwrctrl *pwr;
	struct dev_pm_opp *opp;
	unsigned int level;
	unsigned long rec_freq;
	bool limits_changed = false;

	if (device == NULL)
		return -ENODEV;
	if (freq == NULL)
		return -EINVAL;

	pwr = &device->pwrctrl;
	mutex_lock(&device->mutex);
	devfreq = device->pwrscale.devfreqptr;
	if (devfreq) {
		unsigned int max_level, min_level;

		max_level = kgsl_freq_to_pwrlevel(pwr, devfreq->max_freq, true);
		min_level = kgsl_freq_to_pwrlevel(pwr, devfreq->min_freq,
						false);
		limits_changed = max_level != pwr->devfreq_max_pwrlevel ||
				 min_level != pwr->devfreq_min_pwrlevel;
		pwr->devfreq_max_pwrlevel = max_level;
		pwr->devfreq_min_pwrlevel = min_level;
	}

	if (!device->pwrscale.enabled) {
		if (limits_changed)
			kgsl_pwrctrl_pwrlevel_change(device,
						    pwr->active_pwrlevel);
		goto out;
	}

	if (_check_maxfreq(flags)) {
		/*
		 * The GPU is about to get suspended,
		 * but it needs to be at the max power level when waking up
		 */
		pwr->wakeup_maxpwrlevel = 1;
		goto out;
	}

	rec_freq = *freq;
	opp = devfreq_recommended_opp(dev, &rec_freq, flags);
	if (IS_ERR(opp)) {
		mutex_unlock(&device->mutex);
		return PTR_ERR(opp);
	}
	dev_pm_opp_put(opp);

	level = kgsl_freq_to_pwrlevel(pwr, rec_freq,
					flags & DEVFREQ_FLAG_LEAST_UPPER_BOUND);
	if (level != pwr->active_pwrlevel || limits_changed) {
		if (pwr->thermal_cycle == CYCLE_ACTIVE)
			level = _thermal_adjust(pwr, level);
		else
			level = popp_trans2(device, level);
		kgsl_pwrctrl_pwrlevel_change(device, level);
	} else if (popp_stable(device)) {
		popp_trans1(device);
	}

out:
	*freq = kgsl_pwrctrl_active_freq(pwr);

	mutex_unlock(&device->mutex);
	return 0;
}
EXPORT_SYMBOL(kgsl_devfreq_target);

static bool kgsl_busmon_active(struct kgsl_device *device)
{
	return device->pwrscale.enabled && device->pwrctrl.bus_control &&
		device->pwrctrl.bus_vote_valid &&
		device->state == KGSL_STATE_ACTIVE &&
		!test_bit(GMU_DCVS_REPLAY, &device->gmu_core.flags) &&
		!test_bit(GMU_FAULT, &device->gmu_core.flags);
}

/*
 * kgsl_devfreq_get_dev_status - devfreq_dev_profile.get_dev_status callback
 * @dev: see devfreq.h
 * @freq: see devfreq.h
 * @flags: see devfreq.h
 *
 * This function expects the device mutex to be unlocked.
 */
int kgsl_devfreq_get_dev_status(struct device *dev,
				struct devfreq_dev_status *stat)
{
	struct kgsl_device *device = dev_get_drvdata(dev);
	struct kgsl_pwrctrl *pwrctrl;
	struct kgsl_pwrscale *pwrscale;
	struct devfreq_dev_status *bus_status;
	ktime_t tmp1, tmp2;

	if (device == NULL)
		return -ENODEV;
	if (stat == NULL)
		return -EINVAL;

	pwrscale = &device->pwrscale;
	pwrctrl = &device->pwrctrl;
	bus_status = &pwrscale->bus_status;

	mutex_lock(&device->mutex);

	tmp1 = ktime_get();
	/*
	 * If the GPU clock is on grab the latest power counter
	 * values.  Otherwise the most recent ACTIVE values will
	 * already be stored in accum_stats.
	 */
	kgsl_pwrscale_update_stats(device);

	tmp2 = ktime_get();
	stat->total_time = ktime_us_delta(tmp2, pwrscale->time);
	pwrscale->time = tmp1;

	stat->busy_time = pwrscale->accum_stats.busy_time;

	stat->current_frequency = kgsl_pwrctrl_active_freq(&device->pwrctrl);

	stat->private_data = &device->active_context_count;

	bus_status->total_time = 0;
	if (kgsl_busmon_active(device)) {
		struct xstats *sample = &pwrscale->bus_sample;
		unsigned int min_level = kgsl_pwrctrl_adjust_pwrlevel(device,
						pwrctrl->num_pwrlevels - 2);

		if (sample->reset_counter != device->reset_counter) {
			sample->epoch++;
			sample->reset_counter = device->reset_counter;
		}

		bus_status->total_time = stat->total_time;
		bus_status->busy_time = stat->busy_time;
		sample->gpu_freq = stat->current_frequency;
		sample->ram_time = pwrscale->accum_stats.ram_time;
		sample->ram_wait = pwrscale->accum_stats.ram_wait;
		sample->bus_vote = pwrctrl->bus_vote;
		sample->bus_level = pwrctrl->bus_index[sample->bus_vote];
		sample->gpu_minfreq = pwrctrl->pwrlevels[min_level].gpu_freq;
	}

	kgsl_pwrctrl_busy_time(device, stat->total_time, stat->busy_time);
	trace_kgsl_pwrstats(device, stat->total_time,
		&pwrscale->accum_stats, device->active_context_count);
	memset(&pwrscale->accum_stats, 0, sizeof(pwrscale->accum_stats));

	mutex_unlock(&device->mutex);

	return 0;
}
EXPORT_SYMBOL(kgsl_devfreq_get_dev_status);

/*
 * kgsl_devfreq_get_cur_freq - devfreq_dev_profile.get_cur_freq callback
 * @dev: see devfreq.h
 * @freq: see devfreq.h
 * @flags: see devfreq.h
 *
 * This function expects the device mutex to be unlocked.
 */
int kgsl_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct kgsl_device *device = dev_get_drvdata(dev);

	if (device == NULL)
		return -ENODEV;
	if (freq == NULL)
		return -EINVAL;

	mutex_lock(&device->mutex);
	*freq = kgsl_pwrctrl_active_freq(&device->pwrctrl);
	mutex_unlock(&device->mutex);

	return 0;
}
EXPORT_SYMBOL(kgsl_devfreq_get_cur_freq);

/*
 * kgsl_devfreq_add_notifier - add a fine grained notifier.
 * @dev: The device
 * @nb: Notifier block that will receive updates.
 *
 * Add a notifier to receive ADRENO_DEVFREQ_NOTIFY_* events
 * from the device.
 */
int kgsl_devfreq_add_notifier(struct device *dev,
		struct notifier_block *nb)
{
	struct kgsl_device *device = dev_get_drvdata(dev);

	if (device == NULL)
		return -ENODEV;

	if (nb == NULL)
		return -EINVAL;

	return srcu_notifier_chain_register(&device->pwrscale.nh, nb);
}
EXPORT_SYMBOL(kgsl_devfreq_add_notifier);

/*
 * kgsl_devfreq_del_notifier - remove a fine grained notifier.
 * @dev: The device
 * @nb: The notifier block.
 *
 * Remove a notifier registered with kgsl_devfreq_add_notifier().
 */
int kgsl_devfreq_del_notifier(struct device *dev, struct notifier_block *nb)
{
	struct kgsl_device *device = dev_get_drvdata(dev);

	if (device == NULL)
		return -ENODEV;

	if (nb == NULL)
		return -EINVAL;

	return srcu_notifier_chain_unregister(&device->pwrscale.nh, nb);
}
EXPORT_SYMBOL(kgsl_devfreq_del_notifier);


/*
 * kgsl_busmon_get_dev_status - devfreq_dev_profile.get_dev_status callback
 * @dev: see devfreq.h
 * @freq: see devfreq.h
 * @flags: see devfreq.h
 *
 * This function expects the device mutex to be unlocked.
 */
int kgsl_busmon_get_dev_status(struct device *dev,
			struct devfreq_dev_status *stat)
{
	struct kgsl_device *device = dev_get_drvdata(dev);
	struct kgsl_pwrscale *psc;
	struct kgsl_pwrctrl *pwr;

	if (!device)
		return -ENODEV;

	psc = &device->pwrscale;
	pwr = &device->pwrctrl;
	mutex_lock(&device->mutex);
	stat->total_time = 0;
	stat->busy_time = 0;
	stat->current_frequency = kgsl_pwrctrl_active_freq(pwr);
	/* The GPU governor may have changed the OPP since this sample. */
	if (kgsl_busmon_active(device) && psc->bus_status.total_time &&
	    psc->bus_sample.reset_counter == device->reset_counter) {
		stat->total_time = psc->bus_status.total_time;
		stat->busy_time = psc->bus_status.busy_time;
		if (stat->private_data) {
			struct xstats *sample = stat->private_data;

			*sample = psc->bus_sample;
			sample->current_bus_vote = pwr->bus_vote;
		}
	}
	psc->bus_status.total_time = 0;
	mutex_unlock(&device->mutex);

	return 0;
}

static int _read_hint(u32 flags)
{
	switch (flags) {
	case BUSMON_FLAG_FAST_HINT:
		return 1;
	case BUSMON_FLAG_SUPER_FAST_HINT:
		return 2;
	case BUSMON_FLAG_SLOW_HINT:
		return -1;
	default:
		return 0;
	}
}

/*
 * kgsl_busmon_target - devfreq_dev_profile.target callback
 * @dev: see devfreq.h
 * @freq: see devfreq.h
 * @flags: see devfreq.h
 *
 * This function expects the device mutex to be unlocked.
 */
int kgsl_busmon_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct kgsl_device *device = dev_get_drvdata(dev);
	struct msm_busmon_extended_profile *profile;
	struct kgsl_pwrctrl *pwr;
	struct kgsl_pwrlevel *level;
	const struct xstats *sample;
	unsigned long ab_mbytes, old_ab;
	unsigned int old_percent;
	bool vote_pending;
	unsigned int vote;
	int hint, requested, old_mod;

	if (device == NULL)
		return -ENODEV;
	if (freq == NULL)
		return -EINVAL;

	pwr = &device->pwrctrl;
	profile = &device->pwrscale.bus_profile;
	sample = &profile->sample;

	mutex_lock(&device->mutex);
	level = &pwr->pwrlevels[pwr->active_pwrlevel];
	vote_pending = profile->vote_pending;
	profile->vote_pending = false;

	/* Reject changes after the bus governor computed its recommendation. */
	if (!vote_pending || !kgsl_busmon_active(device) ||
	    level->gpu_freq != *freq ||
	    pwr->bus_vote != sample->current_bus_vote ||
	    device->pwrscale.bus_sample.epoch != sample->epoch ||
	    device->reset_counter != sample->reset_counter)
		goto out;

	hint = _read_hint(profile->flag);
	requested = (int)sample->bus_vote + hint;
	/* Only carry upward peak demand across a clock or bus vote change. */
	if (level->gpu_freq != sample->gpu_freq ||
	    pwr->bus_vote != sample->bus_vote) {
		if (hint > 0)
			requested = max_t(int, requested, pwr->bus_vote);
		else
			requested = pwr->bus_vote;
	}
	vote = kgsl_pwrctrl_clamp_buslevel(level, requested);
	old_mod = pwr->bus_mod;
	old_ab = pwr->bus_ab_mbytes;
	old_percent = pwr->bus_percent_ab;
	ab_mbytes = profile->ab_mbytes;

	/* Update bus vote if AB or IB is modified */
	if (vote != pwr->bus_vote || old_ab != ab_mbytes ||
	    old_percent != profile->percent_ab) {
		pwr->bus_mod = (int)vote - (int)level->bus_freq;
		pwr->bus_percent_ab = profile->percent_ab;
		pwr->bus_ab_mbytes = ab_mbytes;
		if (kgsl_pwrctrl_buslevel_update(device, true)) {
			pwr->bus_mod = old_mod;
			pwr->bus_ab_mbytes = old_ab;
			pwr->bus_percent_ab = old_percent;
		}
	}

out:
	*freq = level->gpu_freq;
	mutex_unlock(&device->mutex);
	return 0;
}

int kgsl_busmon_get_cur_freq(struct device *dev, unsigned long *freq)
{
	return kgsl_devfreq_get_cur_freq(dev, freq);
}

/*
 * opp_notify - Callback function registered to receive OPP events.
 * @nb: The notifier block
 * @type: The event type. Two OPP events are expected in this function:
 *      - OPP_EVENT_ENABLE: an GPU OPP is enabled. The in_opp parameter
 *	contains the OPP that is enabled
 *	- OPP_EVENT_DISALBE: an GPU OPP is disabled. The in_opp parameter
 *	contains the OPP that is disabled.
 * @in_opp: the GPU OPP whose status is changed and triggered the event
 *
 * GPU OPP event callback function. The function subscribe GPU OPP status
 * change and update thermal power level accordingly.
 */

static int opp_notify(struct notifier_block *nb,
	unsigned long type, void *in_opp)
{
	struct kgsl_pwrctrl *pwr = container_of(nb, struct kgsl_pwrctrl, nb);
	struct kgsl_device *device = container_of(pwr,
			struct kgsl_device, pwrctrl);
	struct device *dev = &device->pdev->dev;
	struct dev_pm_opp *opp;
	unsigned long min_freq = 0, max_freq = pwr->pwrlevels[0].gpu_freq;

	if (type != OPP_EVENT_ENABLE && type != OPP_EVENT_DISABLE)
		return NOTIFY_DONE;

	mutex_lock(&device->mutex);
	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (IS_ERR(opp))
		goto out;

	dev_pm_opp_put(opp);

	opp = dev_pm_opp_find_freq_ceil(dev, &min_freq);
	if (IS_ERR(opp))
		goto out;
	dev_pm_opp_put(opp);

	trace_kgsl_opp_notify(min_freq, max_freq);
	pwr->thermal_opp_pwrlevel = kgsl_freq_to_pwrlevel(pwr, max_freq, true);
	pwr->thermal_pwrlevel_floor =
		kgsl_freq_to_pwrlevel(pwr, min_freq, false);

	kgsl_pwrctrl_apply_thermal_limits(device);

out:
	mutex_unlock(&device->mutex);
	return NOTIFY_OK;
}


/*
 * kgsl_pwrscale_init - Initialize pwrscale.
 * @dev: The device
 * @governor: The initial governor to use.
 *
 * Initialize devfreq and any non-constant profile data.
 */
int kgsl_pwrscale_init(struct device *dev, const char *governor)
{
	struct kgsl_device *device;
	struct kgsl_pwrscale *pwrscale;
	struct kgsl_pwrctrl *pwr;
	struct devfreq *devfreq;
	struct devfreq *bus_devfreq = NULL;
	struct kgsl_midframe_info *midframe = NULL;
	struct msm_adreno_extended_profile *gpu_profile;
	struct devfreq_dev_profile *profile;
	struct devfreq_dev_profile *bus_profile;
	struct devfreq_msm_adreno_tz_data *data;
	bool periodic_midframe;
	u32 first_sample_us = 0;
	int i, out = 0;
	int ret;

	device = dev_get_drvdata(dev);
	if (device == NULL)
		return -ENODEV;

	pwrscale = &device->pwrscale;
	pwr = &device->pwrctrl;
	gpu_profile = &pwrscale->gpu_profile;
	profile = &pwrscale->gpu_profile.profile;

	pwrscale->devfreq_wq = alloc_ordered_workqueue("kgsl_devfreq_wq",
						WQ_FREEZABLE | WQ_MEM_RECLAIM);
	if (!pwrscale->devfreq_wq)
		return -ENOMEM;

	INIT_WORK(&pwrscale->devfreq_suspend_ws, do_devfreq_suspend);
	INIT_WORK(&pwrscale->devfreq_resume_ws, do_devfreq_resume);
	INIT_WORK(&pwrscale->devfreq_notify_ws, do_devfreq_notify);
	srcu_init_notifier_head(&pwrscale->nh);

	pwr->nb.notifier_call = opp_notify;
	ret = dev_pm_opp_register_notifier(dev, &pwr->nb);
	if (ret)
		goto err_srcu;

	profile->initial_freq =
		pwr->pwrlevels[pwr->default_pwrlevel].gpu_freq;
	/* Let's start with 10 ms and tune in later */
	profile->polling_ms = 10;

	/* do not include the 'off' level or duplicate freq. levels */
	for (i = 0; i < (pwr->num_pwrlevels - 1); i++)
		pwrscale->freq_table[out++] = pwr->pwrlevels[i].gpu_freq;

	/*
	 * Max_state is the number of valid power levels.
	 * The valid power levels range from 0 - (max_state - 1)
	 */
	profile->max_state = pwr->num_pwrlevels - 1;
	/* link storage array to the devfreq profile pointer */
	profile->freq_table = pwrscale->freq_table;

	/* if there is only 1 freq, no point in running a governor */
	if (profile->max_state == 1)
		governor = "performance";

	/* initialize msm-adreno-tz governor specific data here */
	data = gpu_profile->private_data;

	data->disable_busy_time_burst = of_property_read_bool(
		device->pdev->dev.of_node, "qcom,disable-busy-time-burst");

	if (pwrscale->ctxt_aware_enable) {
		data->ctxt_aware_enable = pwrscale->ctxt_aware_enable;
		data->bin.ctxt_aware_target_pwrlevel =
			pwrscale->ctxt_aware_target_pwrlevel;
		data->bin.ctxt_aware_busy_penalty =
			pwrscale->ctxt_aware_busy_penalty;
	}

	/*
	 * If there is a separate GX power rail, allow
	 * independent modification to its voltage through
	 * the bus bandwidth vote.
	 */
	if (pwr->bus_control) {
		data->bus.num = pwr->num_bus_ib;
		data->bus.ib = &pwr->bus_ib[0];
		data->bus.width = pwr->bus_width;
		if (!kgsl_of_property_read_ddrtype(device->pdev->dev.of_node,
			"qcom,bus-accesses", &data->bus.max))
			data->bus.floating = false;
	} else
		data->bus.num = 0;

	devfreq = devfreq_add_device(dev, profile, governor, NULL);
	if (IS_ERR(devfreq) && !strcmp(governor, "msm-adreno-tz")) {
		dev_warn(dev, "GPU TZ governor failed (%ld), using %s\n",
			 PTR_ERR(devfreq), DEVFREQ_GOV_SIMPLE_ONDEMAND);
		devfreq = devfreq_add_device(dev, profile,
					    DEVFREQ_GOV_SIMPLE_ONDEMAND, NULL);
	}
	if (IS_ERR(devfreq)) {
		ret = PTR_ERR(devfreq);
		goto err_notifier;
	}

	periodic_midframe = of_property_read_bool(dev->of_node,
						 "qcom,enable-midframe-timer");
	ret = of_property_read_u32(dev->of_node, "qcom,high-refresh-sample-us",
				   &first_sample_us);
	/* Default only for missing Munch DT data. Zero opts out. */
	if (IS_ENABLED(CONFIG_BOARD_MUNCH) && ret == -EINVAL)
		first_sample_us = 5000;

	if (first_sample_us >= KGSL_GOVERNOR_CALL_INTERVAL)
		first_sample_us = 0;

	if (periodic_midframe || first_sample_us) {
		midframe = kzalloc(sizeof(*midframe), GFP_KERNEL);
		if (midframe) {
			hrtimer_init(&midframe->timer, CLOCK_MONOTONIC,
				     HRTIMER_MODE_ABS);
			midframe->timer.function = kgsl_pwrscale_midframe_timer;
			midframe->device = device;
			midframe->first_sample_us = first_sample_us;
			midframe->periodic = periodic_midframe;
			INIT_WORK(&midframe->timer_check_ws,
				  kgsl_pwrscale_midframe_timer_check);
		} else {
			dev_warn(dev, "GPU midframe timer unavailable\n");
		}
	}

	if (data->bus.num && device->busmondev) {
		bus_profile = &pwrscale->bus_profile.profile;
		bus_profile->max_state = profile->max_state;
		bus_profile->freq_table = profile->freq_table;
		bus_profile->initial_freq = profile->initial_freq;

		/*
		 * Restrict the companion profile to the same speed bin as the
		 * GPU. Its OPP table belongs to the bus monitor device.
		 */
		ret = dev_pm_opp_of_add_table(device->busmondev);
		if (!ret) {
			kgsl_pwrctrl_disable_unused_opp(device,
						       device->busmondev);
			bus_devfreq = devfreq_add_device(device->busmondev,
							bus_profile,
							"gpubw_mon", NULL);
			if (IS_ERR(bus_devfreq)) {
				ret = PTR_ERR(bus_devfreq);
				bus_devfreq = NULL;
				dev_pm_opp_of_remove_table(device->busmondev);
			}
		}
		if (ret)
			dev_warn(dev, "GPU bandwidth monitor unavailable (%d)\n",
				 ret);
	} else if (data->bus.num) {
		dev_warn(dev, "GPU bandwidth monitor device missing\n");
	}

	ret = sysfs_create_link(&device->dev->kobj,
			&devfreq->dev.kobj, "devfreq");
	if (ret)
		dev_warn(dev, "Failed to link GPU devfreq (%d)\n", ret);

	if (IS_ENABLED(CONFIG_DEVFREQ_THERMAL) &&
	    of_property_read_bool(dev->of_node, "#cooling-cells")) {
		pwrscale->cooling_dev =
			of_devfreq_cooling_register(dev->of_node, devfreq);
		if (IS_ERR(pwrscale->cooling_dev)) {
			dev_warn(dev, "Failed to register GPU cooling device (%ld)\n",
				 PTR_ERR(pwrscale->cooling_dev));
			pwrscale->cooling_dev = NULL;
		}
	}

	/* Set up the history and optional timer before publishing devfreq. */
	for (i = 0; i < KGSL_PWREVENT_MAX; i++) {
		struct kgsl_pwr_history *history = &pwrscale->history[i];
		struct kgsl_pwr_event *events;

		events = kcalloc(history->size, sizeof(*events), GFP_KERNEL);
		mutex_lock(&device->mutex);
		history->type = i;
		history->index = 0;
		history->events = events;
		mutex_unlock(&device->mutex);
	}

	mutex_lock(&device->mutex);
	pwrscale->midframe = midframe;
	pwrscale->time = ktime_get();
	pwrscale->next_governor_call = ktime_add_us(pwrscale->time,
						KGSL_GOVERNOR_CALL_INTERVAL);
	gpu_profile->bus_devfreq = bus_devfreq;
	WRITE_ONCE(pwrscale->devfreqptr, devfreq);
	pwrscale->enabled = true;
	mutex_unlock(&device->mutex);

	/* Add links to the devfreq sysfs nodes */
	kgsl_gpu_sysfs_add_link(device->gpu_sysfs_kobj,
			 &pwrscale->devfreqptr->dev.kobj, "governor",
			"gpu_governor");
	kgsl_gpu_sysfs_add_link(device->gpu_sysfs_kobj,
			 &pwrscale->devfreqptr->dev.kobj,
			"available_governors", "gpu_available_governor");

	return 0;

err_notifier:
	dev_pm_opp_unregister_notifier(dev, &pwr->nb);
err_srcu:
	srcu_cleanup_notifier_head(&pwrscale->nh);
	destroy_workqueue(pwrscale->devfreq_wq);
	pwrscale->devfreq_wq = NULL;
	return ret;
}
EXPORT_SYMBOL(kgsl_pwrscale_init);

/*
 * kgsl_pwrscale_close - clean up pwrscale
 * @device: the device
 *
 * May wait for work which takes the device mutex.
 */
void kgsl_pwrscale_close(struct kgsl_device *device)
{
	int i;
	struct kgsl_pwrscale *pwrscale = &device->pwrscale;
	struct devfreq *devfreq;
	struct kgsl_midframe_info *midframe;

	mutex_lock(&device->mutex);
	devfreq = pwrscale->devfreqptr;
	if (!devfreq) {
		mutex_unlock(&device->mutex);
		return;
	}
	pwrscale->enabled = false;
	WRITE_ONCE(pwrscale->devfreqptr, NULL);
	kgsl_pwrscale_midframe_timer_cancel(device);
	midframe = pwrscale->midframe;
	pwrscale->midframe = NULL;
	mutex_unlock(&device->mutex);

	sysfs_remove_link(&device->dev->kobj, "devfreq");
	if (device->gpu_sysfs_kobj) {
		sysfs_remove_link(device->gpu_sysfs_kobj, "gpu_governor");
		sysfs_remove_link(device->gpu_sysfs_kobj,
				  "gpu_available_governor");
	}

	if (pwrscale->cooling_dev)
		devfreq_cooling_unregister(pwrscale->cooling_dev);
	pwrscale->cooling_dev = NULL;
	dev_pm_opp_unregister_notifier(&device->pdev->dev, &device->pwrctrl.nb);

	destroy_workqueue(pwrscale->devfreq_wq);
	pwrscale->devfreq_wq = NULL;
	devfreq_remove_device(devfreq);
	if (pwrscale->gpu_profile.bus_devfreq) {
		devfreq_remove_device(pwrscale->gpu_profile.bus_devfreq);
		pwrscale->gpu_profile.bus_devfreq = NULL;
		dev_pm_opp_of_remove_table(device->busmondev);
	}
	srcu_cleanup_notifier_head(&pwrscale->nh);
	kfree(midframe);

	mutex_lock(&device->mutex);
	for (i = 0; i < KGSL_PWREVENT_MAX; i++) {
		kfree(pwrscale->history[i].events);
		pwrscale->history[i].events = NULL;
	}
	mutex_unlock(&device->mutex);
}
EXPORT_SYMBOL(kgsl_pwrscale_close);

static void do_devfreq_suspend(struct work_struct *work)
{
	struct kgsl_pwrscale *pwrscale = container_of(work,
			struct kgsl_pwrscale, devfreq_suspend_ws);
	struct devfreq *devfreq = READ_ONCE(pwrscale->devfreqptr);

	if (!devfreq)
		return;
	devfreq_suspend_device(devfreq);
	if (pwrscale->gpu_profile.bus_devfreq)
		devfreq_suspend_device(pwrscale->gpu_profile.bus_devfreq);
}

static void do_devfreq_resume(struct work_struct *work)
{
	struct kgsl_pwrscale *pwrscale = container_of(work,
			struct kgsl_pwrscale, devfreq_resume_ws);
	struct devfreq *devfreq = READ_ONCE(pwrscale->devfreqptr);

	if (!devfreq)
		return;
	devfreq_resume_device(devfreq);
	if (pwrscale->gpu_profile.bus_devfreq)
		devfreq_resume_device(pwrscale->gpu_profile.bus_devfreq);
}

static void do_devfreq_notify(struct work_struct *work)
{
	struct kgsl_pwrscale *pwrscale = container_of(work,
			struct kgsl_pwrscale, devfreq_notify_ws);
	struct devfreq *devfreq = READ_ONCE(pwrscale->devfreqptr);
	struct devfreq *bus = pwrscale->gpu_profile.bus_devfreq;

	if (!devfreq)
		return;
	srcu_notifier_call_chain(&pwrscale->nh,
				 ADRENO_DEVFREQ_NOTIFY_RETIRE,
				 devfreq);

	if (bus) {
		mutex_lock(&bus->event_lock);
		if (!bus->dev_suspended) {
			mutex_lock(&bus->lock);
			update_devfreq(bus);
			mutex_unlock(&bus->lock);
		}
		mutex_unlock(&bus->event_lock);
	}
}
