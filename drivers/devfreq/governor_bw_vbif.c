// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/devfreq.h>
#include <linux/module.h>
#include <linux/msm_adreno_devfreq.h>

#include "governor.h"

static getbw_func extern_get_bw;
static void *extern_get_bw_data;
static unsigned long *dev_ab;

static DEFINE_MUTEX(df_lock);
static struct devfreq *df;

/*
 * This function is 'get_target_freq' API for the governor.
 * It just calls an external function that should be registered
 * by KGSL driver to get and return a value for frequency.
 */
static int devfreq_vbif_get_freq(struct devfreq *devfreq,
				 unsigned long *freq)
{
	if (devfreq != df || !dev_ab)
		return -ENODEV;

	if (extern_get_bw)
		extern_get_bw(freq, dev_ab, extern_get_bw_data);
	else {
		*freq = 0;
		*dev_ab = 0;
	}

	return 0;
}

/*
 * Registers a function to be used to request a frequency
 * value from legacy vbif based bus bandwidth governor.
 * This function is called by KGSL driver.
 */
void devfreq_vbif_register_callback(getbw_func func, void *data)
{
	extern_get_bw = func;
	extern_get_bw_data = data;
}

int devfreq_vbif_update_bw(void)
{
	int ret = 0;

	mutex_lock(&df_lock);
	if (df) {
		mutex_lock(&df->lock);
		ret = update_devfreq(df);
		mutex_unlock(&df->lock);
	}
	mutex_unlock(&df_lock);
	return ret;
}

static int devfreq_vbif_ev_handler(struct devfreq *devfreq,
					unsigned int event, void *data)
{
	struct devfreq_dev_status stat = {};
	int ret = 0;

	switch (event) {
	case DEVFREQ_GOV_START:
		if (!devfreq->profile->get_dev_status)
			return -ENODEV;

		ret = devfreq->profile->get_dev_status(devfreq->dev.parent,
						       &stat);
		if (ret || !stat.private_data)
			return ret ?: -ENODEV;

		mutex_lock(&df_lock);
		if (df) {
			ret = -EBUSY;
			goto unlock;
		}

		/* Keep external requests out until the first vote succeeds. */
		mutex_lock(&devfreq->lock);
		df = devfreq;
		dev_ab = stat.private_data;
		ret = update_devfreq(devfreq);
		if (ret) {
			df = NULL;
			dev_ab = NULL;
		}
		mutex_unlock(&devfreq->lock);
		break;

	case DEVFREQ_GOV_STOP:
		mutex_lock(&df_lock);
		if (df == devfreq) {
			mutex_lock(&devfreq->lock);
			df = NULL;
			dev_ab = NULL;
			mutex_unlock(&devfreq->lock);
		}
		break;
	default:
		return 0;
	}

unlock:
	mutex_unlock(&df_lock);
	return ret;
}

static struct devfreq_governor devfreq_vbif = {
	.name = "bw_vbif",
	.get_target_freq = devfreq_vbif_get_freq,
	.event_handler = devfreq_vbif_ev_handler,
};

static int __init devfreq_vbif_init(void)
{
	return devfreq_add_governor(&devfreq_vbif);
}
subsys_initcall(devfreq_vbif_init);

static void __exit devfreq_vbif_exit(void)
{
	int ret;

	ret = devfreq_remove_governor(&devfreq_vbif);
	if (ret)
		pr_err("%s: failed remove governor %d\n", __func__, ret);

}
module_exit(devfreq_vbif_exit);

MODULE_DESCRIPTION("VBIF based GPU bus BW voting governor");
MODULE_LICENSE("GPL v2");


