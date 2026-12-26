// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011-2014, The Linux Foundation. All rights reserved.
 * Copyright (c) 2014,2015, Linaro Ltd.
 *
 * SAW power controller driver
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/err.h>
#include <linux/platform_device.h>
#include <linux/cpuidle.h>
#include <linux/cpu_pm.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/of_address.h>
#include <linux/pm_domain.h>
#include <linux/spinlock.h>
#include <soc/qcom/spm.h>

#include <asm/cacheflush.h>
#include <asm/proc-fns.h>
#include <asm/suspend.h>

#include "dt_idle_states.h"

struct cpuidle_qcom_spm_data {
	struct cpuidle_driver cpuidle_driver;
	struct spm_driver_data *spm;
};

/*
 * The sleep of the whole system, which is only entered from suspend-to-idle.
 *
 * The CPU that goes down last takes the L2 cache down with it, by the power
 * collapse sequence of the SAW of the L2 cache. With that sequence the SAW
 * tells the RPM that the processor is asleep, and the RPM applies the sleep
 * set of the resource votes and, votes of the other processors permitting,
 * shuts XO down and lowers the rails. Before that the wakeup interrupts are
 * handed to the MPM, which is the only thing that still sees them then: that
 * is the power domain of the MPM going off.
 */
struct qcom_system_sleep {
	struct spm_driver_data *l2_spm;
	/* In the power domain of the MPM */
	struct device *dev;
	/* The lock the secure world lets go of once it has decided */
	void __iomem *handoff_lock;
	raw_spinlock_t lock;
	struct cpumask cpus_down;
	bool down;
	unsigned int count;
};

/* Whether suspend-to-idle puts the whole system to sleep */
static bool system_sleep = true;
module_param(system_sleep, bool, 0644);

static struct qcom_system_sleep qcom_system = {
	.lock = __RAW_SPIN_LOCK_UNLOCKED(qcom_system.lock),
};

static DEFINE_PER_CPU(struct spm_driver_data *, qcom_cpu_spm);

/* Lock 7 of the TCSR mutexes, taken with 128 + cpu as the vendor kernel does */
#define QCOM_PC_HANDOFF_LOCK	(7 * 0x80)
#define QCOM_PC_HANDOFF_ID(cpu)	(128 + (cpu))

static int qcom_pm_collapse_system(unsigned long cpu)
{
	struct qcom_system_sleep *sys = &qcom_system;
	u32 flags = QCOM_SCM_CPU_PWR_DOWN_L2_ON;
	u32 id = QCOM_PC_HANDOFF_ID(cpu);

	raw_spin_lock(&sys->lock);
	cpumask_set_cpu(cpu, &sys->cpus_down);
	if (cpumask_equal(&sys->cpus_down, cpu_online_mask)) {
		spm_set_low_power_mode(sys->l2_spm, PM_SLEEP_MODE_PC);
		dev_pm_genpd_suspend(sys->dev);
		sys->down = true;
		sys->count++;
		flags = QCOM_SCM_CPU_PWR_DOWN_L2_OFF;
	}

	/*
	 * The secure world of the Pro looks at the other CPUs itself before it
	 * takes the L2 cache down, under this lock, which it releases.
	 */
	while (sys->handoff_lock) {
		writel_relaxed(id, sys->handoff_lock);
		smp_mb();
		if (readl_relaxed(sys->handoff_lock) == id)
			break;
	}
	raw_spin_unlock(&sys->lock);

	if (flags == QCOM_SCM_CPU_PWR_DOWN_L2_OFF)
		flush_cache_all();

	qcom_scm_cpu_power_down(flags);

	/* Not powered down: there was an interrupt pending */
	if (sys->handoff_lock && readl_relaxed(sys->handoff_lock) == id)
		writel_relaxed(0, sys->handoff_lock);

	return -1;
}

static int qcom_cpu_system_pc(struct spm_driver_data *drv)
{
	struct qcom_system_sleep *sys = &qcom_system;
	unsigned int cpu = smp_processor_id();
	int ret;

	/* With its part of the handshake with the RPM */
	spm_set_low_power_mode(drv, PM_SLEEP_MODE_PC);
	ret = cpu_suspend(cpu, qcom_pm_collapse_system);
	spm_set_low_power_mode(drv, PM_SLEEP_MODE_STBY);

	/* The first CPU that is back takes the system out of its sleep */
	raw_spin_lock(&sys->lock);
	cpumask_clear_cpu(cpu, &sys->cpus_down);
	if (sys->down) {
		spm_disable_low_power_mode(sys->l2_spm);
		dev_pm_genpd_resume(sys->dev);
		sys->down = false;
	}
	raw_spin_unlock(&sys->lock);

	return ret;
}

static int qcom_pm_collapse(unsigned long int unused)
{
	qcom_scm_cpu_power_down(QCOM_SCM_CPU_PWR_DOWN_L2_ON);

	/*
	 * Returns here only if there was a pending interrupt and we did not
	 * power down as a result.
	 */
	return -1;
}

static int qcom_cpu_collapse(struct spm_driver_data *drv,
			     enum pm_sleep_mode mode)
{
	int ret;

	spm_set_low_power_mode(drv, mode);
	ret = cpu_suspend(0, qcom_pm_collapse);
	/*
	 * ARM common code executes WFI without calling into our driver and
	 * if the SPM mode is not reset, then we may accidentally power down the
	 * cpu when we intended only to gate the cpu clock.
	 * Ensure the state is set to standby before returning.
	 */
	spm_set_low_power_mode(drv, PM_SLEEP_MODE_STBY);

	return ret;
}

static int qcom_cpu_spc(struct spm_driver_data *drv)
{
	return qcom_cpu_collapse(drv, PM_SLEEP_MODE_SPC);
}

/*
 * An offline core is power collapsed rather than left in WFI, as the vendor
 * kernel does: a core in WFI is still powered, so the L2 cache and with it
 * the system could never go down while one is offline. The call of the
 * hotplug code ends it as an interrupt would.
 */
static void qcom_spm_die_wait(void)
{
	qcom_cpu_collapse(__this_cpu_read(qcom_cpu_spm),
			  qcom_system.dev ? PM_SLEEP_MODE_PC : PM_SLEEP_MODE_SPC);
}

static __cpuidle int spm_enter_idle_state(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int idx)
{
	struct cpuidle_qcom_spm_data *data = container_of(drv, struct cpuidle_qcom_spm_data,
							  cpuidle_driver);

	return CPU_PM_CPU_IDLE_ENTER_PARAM(qcom_cpu_spc, idx, data->spm);
}

static __cpuidle int spm_enter_s2idle(struct cpuidle_device *dev,
				      struct cpuidle_driver *drv, int idx)
{
	struct cpuidle_qcom_spm_data *data = container_of(drv, struct cpuidle_qcom_spm_data,
							  cpuidle_driver);

	if (!qcom_system.dev || !READ_ONCE(system_sleep))
		return CPU_PM_CPU_IDLE_ENTER_PARAM(qcom_cpu_spc, idx, data->spm);

	return CPU_PM_CPU_IDLE_ENTER_PARAM(qcom_cpu_system_pc, idx, data->spm);
}

static struct cpuidle_driver qcom_spm_idle_driver = {
	.name = "qcom_spm",
	.owner = THIS_MODULE,
	.states[0] = {
		.enter			= spm_enter_idle_state,
		.exit_latency		= 1,
		.target_residency	= 1,
		.power_usage		= UINT_MAX,
		.name			= "WFI",
		.desc			= "ARM WFI",
	}
};

static const struct of_device_id qcom_idle_state_match[] = {
	{ .compatible = "qcom,idle-state-spc", .data = spm_enter_idle_state },
	{ },
};

static int spm_cpuidle_register(struct device *cpuidle_dev, int cpu)
{
	struct platform_device *pdev;
	struct device_node *cpu_node, *saw_node;
	struct cpuidle_qcom_spm_data *data;
	int i, ret;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
	of_node_put(cpu_node);
	if (!saw_node)
		return -ENODEV;

	pdev = of_find_device_by_node(saw_node);
	of_node_put(saw_node);
	if (!pdev)
		return -ENODEV;

	data = devm_kzalloc_obj(cpuidle_dev, *data);
	if (!data) {
		put_device(&pdev->dev);
		return -ENOMEM;
	}

	data->spm = dev_get_drvdata(&pdev->dev);
	put_device(&pdev->dev);
	if (!data->spm)
		return -EINVAL;

	per_cpu(qcom_cpu_spm, cpu) = data->spm;
	data->cpuidle_driver = qcom_spm_idle_driver;
	data->cpuidle_driver.cpumask = (struct cpumask *)cpumask_of(cpu);

	ret = dt_init_idle_driver(&data->cpuidle_driver,
				  qcom_idle_state_match, 1);
	if (ret <= 0)
		return ret ? : -ENODEV;

	/* Suspend-to-idle takes the deepest state that can be entered from it */
	for (i = 1; i < data->cpuidle_driver.state_count; i++)
		data->cpuidle_driver.states[i].enter_s2idle = spm_enter_s2idle;

	return cpuidle_register(&data->cpuidle_driver, NULL);
}

/*
 * The system can be put to sleep where the SAW of the L2 cache is in the
 * power domain of the MPM. This device joins it there: the domain goes off
 * when both are suspended, the SAW by the system suspend and this one by the
 * last CPU, and comes back with the first CPU.
 */
static int qcom_system_sleep_init(struct device *dev)
{
	struct qcom_system_sleep *sys = &qcom_system;
	struct device_node *cpu_node, *l2_node, *saw_node, *lock_node;
	struct platform_device *saw_pdev;
	struct spm_driver_data *l2_spm;
	void __iomem *locks = NULL;
	int ret;

	cpu_node = of_cpu_device_node_get(cpumask_first(cpu_possible_mask));
	l2_node = cpu_node ? of_find_next_cache_node(cpu_node) : NULL;
	of_node_put(cpu_node);
	saw_node = l2_node ? of_parse_phandle(l2_node, "qcom,saw", 0) : NULL;
	of_node_put(l2_node);
	if (!saw_node)
		return 0;

	if (!of_device_is_compatible(saw_node, "qcom,msm8974-saw2-v2.1-l2") ||
	    !of_property_present(saw_node, "power-domains")) {
		of_node_put(saw_node);
		return 0;
	}

	saw_pdev = of_find_device_by_node(saw_node);
	l2_spm = saw_pdev ? dev_get_drvdata(&saw_pdev->dev) : NULL;
	if (saw_pdev)
		put_device(&saw_pdev->dev);
	if (!l2_spm) {
		of_node_put(saw_node);
		return -EPROBE_DEFER;
	}

	/* The secure world before the Pro knows of no handoff lock */
	lock_node = of_find_compatible_node(NULL, NULL,
					    "qcom,msm8974-v2-saw2-v2.1-cpu");
	if (!lock_node) {
		lock_node = of_find_compatible_node(NULL, NULL, "qcom,tcsr-mutex");
		locks = lock_node ? of_iomap(lock_node, 0) : NULL;
		if (!locks) {
			of_node_put(lock_node);
			of_node_put(saw_node);
			return -ENODEV;
		}
	}
	of_node_put(lock_node);

	/* The node of the SAW, for its power domain only */
	dev->of_node = saw_node;
	dev_set_of_node_reused(dev);
	ret = dev_pm_domain_attach(dev, PD_FLAG_ATTACH_POWER_ON);
	if (ret || !dev->pm_domain) {
		dev->of_node = NULL;
		dev_clear_of_node_reused(dev);
		of_node_put(saw_node);
		if (locks)
			iounmap(locks);
		return ret ? : -ENODEV;
	}

	/* Suspended by the last CPU, not by the system suspend */
	dev_pm_syscore_device(dev, true);

	sys->l2_spm = l2_spm;
	sys->handoff_lock = locks ? locks + QCOM_PC_HANDOFF_LOCK : NULL;
	sys->dev = dev;

	return 0;
}

static ssize_t system_sleep_count_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", qcom_system.count);
}
static DEVICE_ATTR_RO(system_sleep_count);

static int spm_cpuidle_drv_probe(struct platform_device *pdev)
{
	int cpu, ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	ret = qcom_system_sleep_init(&pdev->dev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(&pdev->dev, "no system sleep: %d\n", ret);
	else if (qcom_system.dev)
		device_create_file(&pdev->dev, &dev_attr_system_sleep_count);

	ret = qcom_scm_set_warm_boot_addr(cpu_resume_arm);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "set warm boot addr failed");

	for_each_present_cpu(cpu) {
		ret = spm_cpuidle_register(&pdev->dev, cpu);
		if (ret && ret != -ENODEV) {
			dev_err(&pdev->dev,
				"Cannot register for CPU%d: %d\n", cpu, ret);
		}
	}

	for_each_present_cpu(cpu)
		if (!per_cpu(qcom_cpu_spm, cpu))
			return 0;
	qcom_smp_set_die_wait(qcom_spm_die_wait);

	return 0;
}

static struct platform_driver spm_cpuidle_driver = {
	.probe = spm_cpuidle_drv_probe,
	.driver = {
		.name = "qcom-spm-cpuidle",
		.suppress_bind_attrs = true,
	},
};

static bool __init qcom_spm_find_any_cpu(void)
{
	struct device_node *cpu_node, *saw_node;

	for_each_of_cpu_node(cpu_node) {
		saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
		if (of_device_is_available(saw_node)) {
			of_node_put(saw_node);
			of_node_put(cpu_node);
			return true;
		}
		of_node_put(saw_node);
	}
	return false;
}

static int __init qcom_spm_cpuidle_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&spm_cpuidle_driver);
	if (ret)
		return ret;

	/* Make sure there is actually any CPU managed by the SPM */
	if (!qcom_spm_find_any_cpu())
		return 0;

	pdev = platform_device_register_simple("qcom-spm-cpuidle",
					       -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&spm_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(qcom_spm_cpuidle_init);
