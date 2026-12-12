// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/devfreq.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/msm_adreno_devfreq.h>
#include <linux/of.h>
#include <linux/slab.h>

#include "devfreq_trace.h"
#include "governor.h"

#define LONG_FLOOR              50000
#define HIST                    5
#define TARGET                  80
#define CAP                     75
#define WAIT_THRESHOLD          10
/* AB vote is in multiple of BW_STEP Mega bytes */
#define BW_STEP                 160

static void _update_cutoff(struct devfreq_msm_adreno_tz_data *priv,
					unsigned int norm_max)
{
	int i;

	priv->bus.max = norm_max;
	for (i = 0; i < priv->bus.num; i++) {
		priv->bus.up[i] = div_u64((u64)priv->bus.p_up[i] * norm_max,
					 100);
		priv->bus.down[i] = div_u64((u64)priv->bus.p_down[i] * norm_max,
					   100);
	}
}

static inline int devfreq_get_freq_level(struct devfreq *devfreq,
	unsigned long freq)
{
	int lev;

	for (lev = 0; lev < devfreq->profile->max_state; lev++)
		if (freq == devfreq->profile->freq_table[lev])
			return lev;

	return -EINVAL;
}

static ssize_t cur_ab_show(struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);

	return scnprintf(buf, PAGE_SIZE, "%lu\n",
			 READ_ONCE(bus_profile->ab_mbytes));
}

static ssize_t sampling_interval_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);

	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 READ_ONCE(bus_profile->sampling_ms));
}

static ssize_t sampling_interval_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct devfreq *df = to_devfreq(dev);
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(df->profile),
					struct msm_busmon_extended_profile,
					profile);
	u32 value;
	int ret;

	ret = kstrtou32(buf, 0, &value);
	if (ret)
		return ret;

	WRITE_ONCE(bus_profile->sampling_ms, value);

	return count;
}

static DEVICE_ATTR_RW(sampling_interval);
static DEVICE_ATTR_RO(cur_ab);

static const struct device_attribute *gpubw_attr_list[] = {
	&dev_attr_sampling_interval,
	&dev_attr_cur_ab,
	NULL
};

static void reset_sample(struct devfreq_msm_adreno_tz_data *priv)
{
	priv->bus.total_time = 0;
	priv->bus.gpu_time = 0;
	priv->bus.ram_time = 0;
	priv->bus.ram_wait = 0;
}

static u32 generate_hint(struct devfreq_msm_adreno_tz_data *priv, int gpu_level,
			 unsigned int bus_level, bool at_min_freq,
			 u32 norm_ab)
{
	u64 norm_cycles, wait_active_percent, gpu_percent;

	norm_cycles = div64_u64(priv->bus.ram_time + priv->bus.ram_wait,
			       priv->bus.total_time);
	if (priv->bus.ram_time)
		wait_active_percent = div64_u64(100 * priv->bus.ram_wait,
						priv->bus.ram_time);
	else
		wait_active_percent = priv->bus.ram_wait ? 100 : 0;
	gpu_percent = div64_u64(100 * priv->bus.gpu_time,
				priv->bus.total_time);

	/*
	 * If there's a new high watermark, update the cutoffs and send the
	 * FAST hint, provided that we are using a floating watermark.
	 * Otherwise check the current value against the current
	 * cutoffs.
	 */
	if (norm_ab > priv->bus.max && priv->bus.floating) {
		_update_cutoff(priv, norm_ab);
		return BUSMON_FLAG_FAST_HINT;
	}

	if (at_min_freq && wait_active_percent > 40)
		return BUSMON_FLAG_SUPER_FAST_HINT;

	if (at_min_freq && wait_active_percent > 20)
		return BUSMON_FLAG_FAST_HINT;

	/* GPU votes for IB not AB so don't under vote the system */
	norm_cycles = div_u64(100 * norm_cycles, TARGET);

	if ((norm_cycles > priv->bus.up[bus_level] ||
			wait_active_percent > WAIT_THRESHOLD) &&
			gpu_percent > CAP)
		return BUSMON_FLAG_FAST_HINT;

	if (norm_cycles < priv->bus.down[bus_level] && gpu_level)
		return BUSMON_FLAG_SLOW_HINT;

	return 0;
}

static int devfreq_gpubw_get_target(struct devfreq *df, unsigned long *freq)
{
	struct devfreq_msm_adreno_tz_data *priv = df->data;
	struct msm_busmon_extended_profile *bus_profile = container_of(
			(df->profile),
			struct msm_busmon_extended_profile,
			profile);
	struct devfreq_dev_status *stats = &df->last_status;
	struct xstats b = { 0 };
	int result;
	int level;
	u64 norm_ab;
	unsigned long ab_mbytes = 0;

	/*
	 * Normalized AB should at max usage be the gpu_bimc frequency in MHz.
	 * Start with a reasonable value and let the system push it up to max.
	 */
	static u32 norm_ab_max = 300;

	bus_profile->vote_pending = false;
	if (!priv)
		return -ENODEV;

	stats->private_data = &b;
	result = devfreq_update_stats(df);
	stats->private_data = NULL;
	if (result)
		return result;

	*freq = stats->current_frequency;

	level = devfreq_get_freq_level(df, *freq);
	if (!stats->total_time || level < 0 || b.bus_level >= priv->bus.num)
		return 0;

	if (b.epoch != priv->bus.epoch) {
		reset_sample(priv);
		priv->bus.epoch = b.epoch;
	}

	priv->bus.total_time += stats->total_time;
	priv->bus.gpu_time += stats->busy_time;
	priv->bus.ram_time += b.ram_time;
	priv->bus.ram_wait += b.ram_wait;

	if (priv->bus.total_time < READ_ONCE(bus_profile->sampling_ms))
		return 0;

	norm_ab = div64_u64(priv->bus.ram_time, priv->bus.total_time);
	norm_ab = min_t(u64, norm_ab, U32_MAX);
	bus_profile->flag = generate_hint(priv, level, b.bus_level,
					  *freq == b.gpu_minfreq, norm_ab);

	/* Calculate the AB vote based on bus width if defined */
	if (priv->bus.width) {
		/* Calculate AB in Mega Bytes and roundup in BW_STEP */
		ab_mbytes = ((u64)norm_ab * priv->bus.width * 1000000) >> 20;
		WRITE_ONCE(bus_profile->ab_mbytes, roundup(ab_mbytes, BW_STEP));
	} else if (bus_profile->flag) {
		/* Re-calculate the AB percentage for a new IB vote */
		if (norm_ab > norm_ab_max)
			norm_ab_max = norm_ab;
		bus_profile->percent_ab = div_u64(100 * norm_ab, norm_ab_max);
	}

	bus_profile->bus_vote = b.bus_vote;
	bus_profile->epoch = b.epoch;
	bus_profile->vote_pending = true;

	reset_sample(priv);
	return 0;
}

static int gpubw_start(struct devfreq *devfreq)
{
	struct msm_busmon_extended_profile *bus_profile = container_of(
					(devfreq->profile),
					struct msm_busmon_extended_profile,
					profile);
	struct devfreq_msm_adreno_tz_data *priv = bus_profile->private_data;
	unsigned int t1, t2 = 2 * HIST;
	u64 max_ib;
	u32 *cutoffs;
	int i;

	if (devfreq->data)
		return 0;
	if (!priv || !priv->bus.num || !priv->bus.ib[priv->bus.num - 1])
		return -EINVAL;

	cutoffs = kcalloc(priv->bus.num, 4 * sizeof(*cutoffs), GFP_KERNEL);
	if (!cutoffs)
		return -ENOMEM;

	priv->bus.up = cutoffs;
	priv->bus.down = priv->bus.up + priv->bus.num;
	priv->bus.p_up = priv->bus.down + priv->bus.num;
	priv->bus.p_down = priv->bus.p_up + priv->bus.num;

	/* Set up the cut-over percentages for the bus calculation. */
	max_ib = priv->bus.ib[priv->bus.num - 1];
	for (i = 0; i < priv->bus.num; i++) {
		t1 = div64_u64(100 * min(priv->bus.ib[i], max_ib), max_ib);
		priv->bus.p_up[i] = max_t(int, (int)t1 - HIST, 0);
		priv->bus.p_down[i] = max_t(int, (int)t2 - 2 * HIST, 0);
		t2 = t1;
	}
	/* Set the upper-most and lower-most bounds correctly. */
	priv->bus.p_down[0] = 0;
	if (priv->bus.num > 1)
		priv->bus.p_down[1] = max(priv->bus.p_down[1], 2U * HIST);
	priv->bus.p_up[priv->bus.num - 1] = 100;
	_update_cutoff(priv, priv->bus.max);

	reset_sample(priv);
	bus_profile->vote_pending = false;
	bus_profile->percent_ab = 0;
	bus_profile->ab_mbytes = 0;
	bus_profile->sampling_ms = LONG_FLOOR;
	devfreq->data = priv;

	for (i = 0; gpubw_attr_list[i] != NULL; i++)
		device_create_file(&devfreq->dev, gpubw_attr_list[i]);

	return 0;
}

static int gpubw_stop(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
	int i;

	if (!priv)
		return 0;

	for (i = 0; gpubw_attr_list[i] != NULL; i++)
		device_remove_file(&devfreq->dev, gpubw_attr_list[i]);

	kfree(priv->bus.up);
	devfreq->data = NULL;
	return 0;
}

static int devfreq_gpubw_event_handler(struct devfreq *devfreq,
				unsigned int event, void *data)
{
	struct devfreq_msm_adreno_tz_data *priv;
	int result = 0;

	/* The core also sends STOP after a failed START. */
	if ((event == DEVFREQ_GOV_START || event == DEVFREQ_GOV_STOP) &&
	    !of_device_is_compatible(devfreq->dev.parent->of_node,
				     "qcom,kgsl-busmon"))
		return -EINVAL;

	mutex_lock(&devfreq->lock);
	priv = devfreq->data;
	switch (event) {
	case DEVFREQ_GOV_START:
		result = gpubw_start(devfreq);
		break;
	case DEVFREQ_GOV_STOP:
		result = gpubw_stop(devfreq);
		break;
	case DEVFREQ_GOV_SUSPEND:
		if (priv)
			reset_sample(priv);
		break;
	default:
		result = 0;
		break;
	}
	mutex_unlock(&devfreq->lock);
	return result;
}

static struct devfreq_governor devfreq_gpubw = {
	.name = "gpubw_mon",
	.get_target_freq = devfreq_gpubw_get_target,
	.event_handler = devfreq_gpubw_event_handler,
};

static int __init devfreq_gpubw_init(void)
{
	return devfreq_add_governor(&devfreq_gpubw);
}
subsys_initcall(devfreq_gpubw_init);

static void __exit devfreq_gpubw_exit(void)
{
	int ret;

	ret = devfreq_remove_governor(&devfreq_gpubw);
	if (ret)
		pr_err("%s: failed remove governor %d\n", __func__, ret);

}
module_exit(devfreq_gpubw_exit);

MODULE_DESCRIPTION("GPU bus bandwidth voting driver. Uses VBIF counters");
MODULE_LICENSE("GPL v2");

