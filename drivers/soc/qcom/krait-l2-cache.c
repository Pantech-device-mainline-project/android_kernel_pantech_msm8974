// SPDX-License-Identifier: GPL-2.0
/*
 * Clock scaling of the L2 cache of the Qualcomm Krait cores.
 *
 * The L2 cache has its own HFPLL and has to keep up with the cores: a core
 * that runs much faster than the cache is slow and, by the reports of other
 * boards, unstable. Each OPP of a CPU names the OPP the cache needs for it
 * (required-opps); the cache runs at the highest one any core asks for. It
 * is raised before a core speeds up and lowered after a core slowed down.
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

struct krait_l2 {
	struct device *dev;
	struct opp_table *opp_table;
	struct notifier_block transition_nb;
	struct notifier_block policy_nb;
	struct mutex lock;
	/* What each core needs, in Hz */
	unsigned long want[NR_CPUS];
	unsigned long rate;
};

/* The rate of the cache a core needs to run at @khz, 0 if it is not known */
static unsigned long krait_l2_rate_for(struct krait_l2 *l2, unsigned int cpu,
				       unsigned int khz)
{
	struct device *cpu_dev = get_cpu_device(cpu);
	struct dev_pm_opp *cpu_opp, *l2_opp;
	struct opp_table *cpu_table;
	unsigned long rate = 0;

	if (!cpu_dev)
		return 0;

	cpu_table = dev_pm_opp_get_opp_table(cpu_dev);
	if (IS_ERR(cpu_table))
		return 0;

	cpu_opp = dev_pm_opp_find_freq_exact(cpu_dev, khz * 1000UL, true);
	if (IS_ERR(cpu_opp))
		goto put_table;

	l2_opp = dev_pm_opp_xlate_required_opp(cpu_table, l2->opp_table,
					       cpu_opp);
	if (!IS_ERR_OR_NULL(l2_opp)) {
		rate = dev_pm_opp_get_freq(l2_opp);
		dev_pm_opp_put(l2_opp);
	}

	dev_pm_opp_put(cpu_opp);
put_table:
	dev_pm_opp_put_opp_table(cpu_table);

	return rate;
}

/* Runs the cache at the highest rate a core needs */
static void krait_l2_update(struct krait_l2 *l2)
{
	unsigned long rate = 0;
	unsigned int cpu;
	int ret;

	for_each_possible_cpu(cpu)
		rate = max(rate, l2->want[cpu]);

	if (!rate || rate == l2->rate)
		return;

	ret = dev_pm_opp_set_rate(l2->dev, rate);
	if (ret) {
		dev_err_ratelimited(l2->dev, "failed to set %lu Hz: %d\n",
				    rate, ret);
		return;
	}

	l2->rate = rate;
}

static int krait_l2_transition(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct krait_l2 *l2 = container_of(nb, struct krait_l2, transition_nb);
	struct cpufreq_freqs *freqs = data;
	unsigned int cpu = freqs->policy->cpu;
	unsigned long rate;

	rate = krait_l2_rate_for(l2, cpu, freqs->new);
	if (!rate)
		return NOTIFY_OK;

	mutex_lock(&l2->lock);
	if (event == CPUFREQ_PRECHANGE) {
		/* Only up: the core still runs at its old frequency */
		if (rate > l2->want[cpu])
			l2->want[cpu] = rate;
	} else {
		l2->want[cpu] = rate;
	}
	krait_l2_update(l2);
	mutex_unlock(&l2->lock);

	return NOTIFY_OK;
}

static int krait_l2_policy(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct krait_l2 *l2 = container_of(nb, struct krait_l2, policy_nb);
	struct cpufreq_policy *policy = data;

	/* A core that went away no longer holds the cache up */
	if (event == CPUFREQ_REMOVE_POLICY) {
		mutex_lock(&l2->lock);
		l2->want[policy->cpu] = 0;
		krait_l2_update(l2);
		mutex_unlock(&l2->lock);
	}

	return NOTIFY_OK;
}

static int krait_l2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct krait_l2 *l2;
	struct clk *clk;
	unsigned int cpu;
	int ret;

	l2 = devm_kzalloc(dev, sizeof(*l2), GFP_KERNEL);
	if (!l2)
		return -ENOMEM;

	l2->dev = dev;
	mutex_init(&l2->lock);

	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");

	ret = devm_pm_opp_set_clkname(dev, NULL);
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no OPP table\n");

	l2->opp_table = dev_pm_opp_get_opp_table(dev);
	if (IS_ERR(l2->opp_table))
		return PTR_ERR(l2->opp_table);

	/*
	 * Until a core has reported a frequency it may run at any: hold the
	 * cache at the rate the bootloader left for it.
	 */
	l2->rate = clk_get_rate(clk);
	for_each_possible_cpu(cpu)
		l2->want[cpu] = l2->rate;

	platform_set_drvdata(pdev, l2);

	l2->transition_nb.notifier_call = krait_l2_transition;
	ret = cpufreq_register_notifier(&l2->transition_nb,
					CPUFREQ_TRANSITION_NOTIFIER);
	if (ret)
		goto put_table;

	l2->policy_nb.notifier_call = krait_l2_policy;
	ret = cpufreq_register_notifier(&l2->policy_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		goto unregister_transition;

	return 0;

unregister_transition:
	cpufreq_unregister_notifier(&l2->transition_nb,
				    CPUFREQ_TRANSITION_NOTIFIER);
put_table:
	dev_pm_opp_put_opp_table(l2->opp_table);

	return ret;
}

static void krait_l2_remove(struct platform_device *pdev)
{
	struct krait_l2 *l2 = platform_get_drvdata(pdev);

	cpufreq_unregister_notifier(&l2->policy_nb, CPUFREQ_POLICY_NOTIFIER);
	cpufreq_unregister_notifier(&l2->transition_nb,
				    CPUFREQ_TRANSITION_NOTIFIER);
	dev_pm_opp_put_opp_table(l2->opp_table);
}

static const struct of_device_id krait_l2_match_table[] = {
	{ .compatible = "qcom,krait-l2-cache" },
	{ }
};
MODULE_DEVICE_TABLE(of, krait_l2_match_table);

static struct platform_driver krait_l2_driver = {
	.probe = krait_l2_probe,
	.remove = krait_l2_remove,
	.driver = {
		.name = "qcom-krait-l2",
		.of_match_table = krait_l2_match_table,
		.suppress_bind_attrs = true,
	},
};

static int __init krait_l2_init(void)
{
	struct device_node *np;

	/* The cache node sits under /cpus, where no devices are created */
	np = of_find_matching_node(NULL, krait_l2_match_table);
	if (np) {
		if (of_device_is_available(np))
			of_platform_device_create(np, NULL, NULL);
		of_node_put(np);
	}

	return platform_driver_register(&krait_l2_driver);
}
device_initcall(krait_l2_init);

MODULE_DESCRIPTION("Qualcomm Krait L2 cache clock scaling");
MODULE_LICENSE("GPL");
