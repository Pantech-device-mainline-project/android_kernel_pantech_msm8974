// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phase control of the supply of the Qualcomm Krait cores
 *
 * The cores of MSM8974 share a supply of four phases. The fewer of them run,
 * the less is lost at a light load, but the less current they can deliver.
 * The number needed is estimated from the frequency and the voltage of the
 * online cores as the vendor kernel does (krait-regulator.c). It is raised
 * before a core speeds up and lowered after a core slowed down.
 *
 * Copyright (c) 2012-2014, The Linux Foundation. All rights reserved.
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/suspend.h>

#include <soc/qcom/spm.h>

#define KRAIT_MAX_PHASES	4
#define KRAIT_ONE_PHASE		1000000
#define KRAIT_TWO_PHASES	2000000
#define KRAIT_SETTLE_US		50

struct krait_core {
	bool online;
	/* What it needs at its frequency, 0 if that is not known */
	unsigned int mv;
	unsigned int ma;
};

struct krait_phases {
	struct device *dev;
	struct spm_driver_data *spm;
	struct notifier_block transition_nb;
	struct notifier_block pm_nb;
	enum cpuhp_state hp_state;
	struct mutex lock;
	struct krait_core cores[NR_CPUS];
	unsigned int phases;
};

static struct krait_phases *krait_phases;

/* The part of the estimate that only depends on the voltage */
static unsigned int krait_static_load(unsigned int mv)
{
	if (mv <= 850)
		return max(612229 * mv / 1000, 211258U) - 211258;

	return 892564 * mv / 1000 - 449543;
}

static unsigned int krait_phases_needed(struct krait_phases *kp)
{
	unsigned int cpu, online = 0, mv = 0, load = 0, phases;

	for_each_possible_cpu(cpu) {
		struct krait_core *core = &kp->cores[cpu];

		if (!core->online)
			continue;
		if (!core->mv || !core->ma)
			return KRAIT_MAX_PHASES;

		online++;
		mv = max(mv, core->mv);
	}

	/* All the cores run at the voltage of the one that needs the most */
	for_each_possible_cpu(cpu) {
		struct krait_core *core = &kp->cores[cpu];

		if (!core->online)
			continue;

		load += core->ma * (330 + 673 * mv / core->mv);
		load += krait_static_load(mv);
	}

	if (load < KRAIT_ONE_PHASE)
		phases = 1;
	else if (load < KRAIT_TWO_PHASES)
		phases = 2;
	else
		phases = KRAIT_MAX_PHASES;

	return clamp(online, 1U, phases);
}

static void krait_phases_update(struct krait_phases *kp)
{
	unsigned int phases = krait_phases_needed(kp);
	int ret;

	if (phases == kp->phases)
		return;

	ret = spm_set_phases(kp->spm, phases);
	if (ret) {
		dev_err_ratelimited(kp->dev, "failed to set %u phases: %d\n",
				    phases, ret);
		/* Whatever it is now, set it again the next time */
		kp->phases = 0;
		return;
	}

	if (phases > kp->phases)
		udelay(KRAIT_SETTLE_US);

	kp->phases = phases;
}

static void krait_core_get(unsigned int cpu, unsigned int khz,
			   struct krait_core *core)
{
	struct device *cpu_dev = get_cpu_device(cpu);
	struct dev_pm_opp_supply supply = { };
	struct dev_pm_opp *opp;

	if (!cpu_dev)
		return;

	opp = dev_pm_opp_find_freq_exact(cpu_dev, khz * 1000UL, true);
	if (IS_ERR(opp))
		return;

	if (!dev_pm_opp_get_supplies(opp, &supply)) {
		core->mv = supply.u_volt / 1000;
		core->ma = supply.u_amp / 1000;
	}
	dev_pm_opp_put(opp);
}

static int krait_phases_transition(struct notifier_block *nb,
				   unsigned long event, void *data)
{
	struct krait_phases *kp = container_of(nb, struct krait_phases,
					       transition_nb);
	struct cpufreq_freqs *freqs = data;
	unsigned int cpu = freqs->policy->cpu;
	struct krait_core new = { }, *core = &kp->cores[cpu];

	krait_core_get(cpu, freqs->new, &new);

	mutex_lock(&kp->lock);
	if (event == CPUFREQ_POSTCHANGE || !new.mv) {
		core->mv = new.mv;
		core->ma = new.ma;
	} else if (core->mv) {
		/* Only up: the core still runs at its old frequency */
		core->mv = max(core->mv, new.mv);
		core->ma = max(core->ma, new.ma);
	}
	krait_phases_update(kp);
	mutex_unlock(&kp->lock);

	return NOTIFY_OK;
}

static int krait_phases_set_online(unsigned int cpu, bool online)
{
	struct krait_phases *kp = krait_phases;

	mutex_lock(&kp->lock);
	/* All the phases run until its frequency is known */
	kp->cores[cpu] = (struct krait_core){ .online = online };
	krait_phases_update(kp);
	mutex_unlock(&kp->lock);

	return 0;
}

static int krait_phases_cpu_prepare(unsigned int cpu)
{
	return krait_phases_set_online(cpu, true);
}

static int krait_phases_cpu_dead(unsigned int cpu)
{
	return krait_phases_set_online(cpu, false);
}

/* The sleep sequence of the L2 cache sets the phases on its own */
static int krait_phases_pm(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct krait_phases *kp = container_of(nb, struct krait_phases, pm_nb);

	if (event == PM_POST_SUSPEND) {
		mutex_lock(&kp->lock);
		kp->phases = 0;
		krait_phases_update(kp);
		mutex_unlock(&kp->lock);
	}

	return NOTIFY_OK;
}

static int krait_phases_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct krait_phases *kp;
	int ret;

	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	if (!kp)
		return -ENOMEM;

	kp->dev = dev;
	kp->spm = dev_get_drvdata(dev->parent);
	mutex_init(&kp->lock);
	krait_phases = kp;
	platform_set_drvdata(pdev, kp);

	ret = cpuhp_setup_state(CPUHP_BP_PREPARE_DYN, "soc/qcom/krait-phases",
				krait_phases_cpu_prepare,
				krait_phases_cpu_dead);
	if (ret < 0)
		return ret;
	kp->hp_state = ret;

	kp->transition_nb.notifier_call = krait_phases_transition;
	ret = cpufreq_register_notifier(&kp->transition_nb,
					CPUFREQ_TRANSITION_NOTIFIER);
	if (ret)
		goto remove_state;

	kp->pm_nb.notifier_call = krait_phases_pm;
	ret = register_pm_notifier(&kp->pm_nb);
	if (ret)
		goto unregister_transition;

	return 0;

unregister_transition:
	cpufreq_unregister_notifier(&kp->transition_nb,
				    CPUFREQ_TRANSITION_NOTIFIER);
remove_state:
	cpuhp_remove_state_nocalls(kp->hp_state);
	spm_set_phases(kp->spm, KRAIT_MAX_PHASES);

	return ret;
}

static struct platform_driver krait_phases_driver = {
	.probe = krait_phases_probe,
	.driver = {
		.name = "qcom-krait-phases",
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(krait_phases_driver);
