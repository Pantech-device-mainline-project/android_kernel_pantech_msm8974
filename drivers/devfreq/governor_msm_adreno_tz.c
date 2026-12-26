// SPDX-License-Identifier: GPL-2.0-only
/*
 * The Adreno GPU governor of Qualcomm, which asks the DCVS algorithm of the
 * TrustZone for the next level, from kgsl.
 *
 * Copyright (c) 2010-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2025, Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

/*
 * FLOOR is 5msec to capture up to 3 re-draws
 * per frame for 60fps content.
 */
#define FLOOR			5000
/* MIN_BUSY is 1 msec for the sample to be sent */
#define MIN_BUSY		1000
/*
 * CEILING is 50msec, larger than any standard
 * frame length, but less than the idle timer.
 */
#define CEILING			50000

/* kgsl calls the governor every 10 ms while the GPU works */
#define POLL_MS			10

/* The size of the level table of kgsl, KGSL_MAX_PWRLEVELS */
#define MAX_LEVELS		9

#define TAG "msm_adreno_tz: "

static DEFINE_SPINLOCK(tz_lock);

struct tz_data {
	/*
	 * kgsl numbers the levels from the fastest, and leaves out the
	 * slowest one, at which the GPU only idles: the TZ knows these.
	 * devfreq has them all, from the slowest.
	 */
	unsigned int first;	/* index in freq_table of the TZ level last */
	unsigned int num;	/* number of TZ levels */
	unsigned int old_polling_ms;
	struct {
		s64 total_time;
		s64 busy_time;
	} bin;
};

static int tz_level(struct devfreq *devfreq, struct tz_data *priv,
		    unsigned long freq)
{
	int i;

	for (i = devfreq->max_state - 1; i > priv->first; i--)
		if (devfreq->freq_table[i] <= freq)
			break;

	return devfreq->max_state - 1 - i;
}

static int tz_get_target_freq(struct devfreq *devfreq, unsigned long *freq)
{
	struct tz_data *priv = devfreq->governor_data;
	struct devfreq_dev_status *stats = &devfreq->last_status;
	int result, val, level;

	if (!priv)
		return 0;

	result = devfreq_update_stats(devfreq);
	if (result) {
		pr_err(TAG "get_status failed %d\n", result);
		return result;
	}

	*freq = stats->current_frequency;
	priv->bin.total_time += stats->total_time;
	priv->bin.busy_time += min(stats->busy_time, stats->total_time);

	/*
	 * Do not waste CPU cycles running this algorithm if
	 * the GPU just started, or if less than FLOOR time
	 * has passed since the last run or the gpu hasn't been
	 * busier than MIN_BUSY.
	 */
	if (stats->total_time == 0 || priv->bin.total_time < FLOOR ||
	    priv->bin.busy_time < MIN_BUSY)
		return 0;

	level = tz_level(devfreq, priv, stats->current_frequency);

	/*
	 * If there is an extended block of busy processing,
	 * increase frequency.  Otherwise run the normal algorithm.
	 */
	if (priv->bin.busy_time > CEILING) {
		val = -1 * level;
	} else {
		spin_lock(&tz_lock);
		val = qcom_scm_dcvs_update(level, priv->bin.total_time,
					   priv->bin.busy_time);
		spin_unlock(&tz_lock);
	}

	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;

	/*
	 * If the decision is to move to a different level, make sure the GPU
	 * frequency changes.
	 */
	if (val) {
		level += val;
		level = max(level, 0);
		level = min_t(int, level, priv->num - 1);
	}

	*freq = devfreq->freq_table[devfreq->max_state - 1 - level];
	return 0;
}

static int tz_start(struct devfreq *devfreq)
{
	u32 levels[MAX_LEVELS + 1] = {};
	struct tz_data *priv;
	unsigned int i;
	int ret;

	if (!qcom_scm_dcvs_core_available())
		return -ENODEV;

	priv = kzalloc_obj(*priv);
	if (!priv)
		return -ENOMEM;

	/* The slowest level is for the idle GPU, as in kgsl */
	priv->first = devfreq->max_state > 1 ? 1 : 0;
	priv->num = devfreq->max_state - priv->first;
	if (priv->num > MAX_LEVELS) {
		priv->first = devfreq->max_state - MAX_LEVELS;
		priv->num = MAX_LEVELS;
	}

	levels[0] = priv->num;
	for (i = 0; i < priv->num; i++)
		levels[1 + i] = devfreq->freq_table[devfreq->max_state - 1 - i];

	/* As kgsl, all of the array: some TZ refuse a shorter one */
	ret = qcom_scm_dcvs_init(levels, ARRAY_SIZE(levels));
	if (ret) {
		pr_err(TAG "tz_init failed: %d\n", ret);
		kfree(priv);
		return ret;
	}

	devfreq->governor_data = priv;

	priv->old_polling_ms = devfreq->profile->polling_ms;
	devfreq->profile->polling_ms = POLL_MS;
	devfreq_monitor_start(devfreq);

	return 0;
}

static void tz_reset(struct tz_data *priv)
{
	spin_lock(&tz_lock);
	qcom_scm_io_reset();
	spin_unlock(&tz_lock);

	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
}

static int tz_handler(struct devfreq *devfreq, unsigned int event, void *data)
{
	struct tz_data *priv = devfreq->governor_data;

	switch (event) {
	case DEVFREQ_GOV_START:
		return tz_start(devfreq);

	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(devfreq);
		if (priv) {
			devfreq->profile->polling_ms = priv->old_polling_ms;
			devfreq->governor_data = NULL;
			kfree(priv);
		}
		break;

	case DEVFREQ_GOV_UPDATE_INTERVAL:
		devfreq_update_interval(devfreq, (unsigned int *)data);
		break;

	case DEVFREQ_GOV_SUSPEND:
		devfreq_monitor_suspend(devfreq);
		if (priv)
			tz_reset(priv);
		break;

	case DEVFREQ_GOV_RESUME:
		devfreq_monitor_resume(devfreq);
		break;

	default:
		break;
	}

	return 0;
}

static struct devfreq_governor msm_adreno_tz = {
	.name = "msm-adreno-tz",
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL | DEVFREQ_GOV_ATTR_TIMER,
	.get_target_freq = tz_get_target_freq,
	.event_handler = tz_handler,
};

static int __init msm_adreno_tz_init(void)
{
	return devfreq_add_governor(&msm_adreno_tz);
}
subsys_initcall(msm_adreno_tz_init);

static void __exit msm_adreno_tz_exit(void)
{
	int ret;

	ret = devfreq_remove_governor(&msm_adreno_tz);
	if (ret)
		pr_err(TAG "failed to remove governor %d\n", ret);
}
module_exit(msm_adreno_tz_exit);

MODULE_DESCRIPTION("The Adreno GPU governor of the DCVS of the TrustZone");
MODULE_LICENSE("GPL");
