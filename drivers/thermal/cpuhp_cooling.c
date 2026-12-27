// SPDX-License-Identifier: GPL-2.0
/*
 * Cooling devices that take a CPU offline
 *
 * One is made for every CPU with a "thermal-hotplug" child node. The CPUs go
 * one at a time, the highest first, and come back the lowest first.
 */
#define pr_fmt(fmt) "cpuhp cooling: " fmt

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

static void cpuhp_cooling_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(cpuhp_work, cpuhp_cooling_work);
static struct workqueue_struct *cpuhp_wq;
static struct cpumask cpuhp_hot;	/* to be kept offline */
static struct cpumask cpuhp_taken;	/* taken offline here, only for the work */

static int cpuhp_take_one(void)
{
	int cpu, ret;

	for (cpu = nr_cpu_ids - 1; cpu >= 0; cpu--) {
		if (!cpumask_test_cpu(cpu, &cpuhp_hot) || !cpu_online(cpu))
			continue;

		ret = remove_cpu(cpu);
		if (ret)
			pr_warn_ratelimited("cannot take CPU%d offline: %d\n", cpu, ret);
		else
			pr_info("CPU%d is too hot, offline\n", cpu);
		if (!ret)
			cpumask_set_cpu(cpu, &cpuhp_taken);
		return 1;
	}

	return 0;
}

static int cpuhp_return_one(void)
{
	int cpu, ret;

	for_each_cpu(cpu, &cpuhp_taken) {
		if (cpumask_test_cpu(cpu, &cpuhp_hot))
			continue;

		ret = cpu_online(cpu) ? 0 : add_cpu(cpu);
		if (ret) {
			pr_warn_ratelimited("cannot bring CPU%d back: %d\n", cpu, ret);
		} else {
			pr_info("CPU%d has cooled down, online\n", cpu);
			cpumask_clear_cpu(cpu, &cpuhp_taken);
		}
		return 1;
	}

	return 0;
}

static void cpuhp_cooling_work(struct work_struct *work)
{
	if (cpuhp_take_one() || cpuhp_return_one())
		queue_delayed_work(cpuhp_wq, &cpuhp_work, HZ);
}

static int cpuhp_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = 1;
	return 0;
}

static int cpuhp_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = cpumask_test_cpu((long)cdev->devdata, &cpuhp_hot);
	return 0;
}

/* Called with the thermal locks held, so the hotplug is left to the work */
static int cpuhp_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	if (state)
		cpumask_set_cpu((long)cdev->devdata, &cpuhp_hot);
	else
		cpumask_clear_cpu((long)cdev->devdata, &cpuhp_hot);

	queue_delayed_work(cpuhp_wq, &cpuhp_work, 0);
	return 0;
}

static const struct thermal_cooling_device_ops cpuhp_cooling_ops = {
	.get_max_state = cpuhp_get_max_state,
	.get_cur_state = cpuhp_get_cur_state,
	.set_cur_state = cpuhp_set_cur_state,
};

static int __init cpuhp_cooling_init(void)
{
	struct thermal_cooling_device *cdev;
	char name[THERMAL_NAME_LENGTH];
	long cpu;

	for_each_possible_cpu(cpu) {
		struct device_node *cpu_np __free(device_node) = of_cpu_device_node_get(cpu);
		struct device_node *np __free(device_node) =
			of_get_child_by_name(cpu_np, "thermal-hotplug");

		if (!np)
			continue;

		if (!cpuhp_wq) {
			cpuhp_wq = alloc_workqueue("cpuhp_cooling", WQ_UNBOUND | WQ_FREEZABLE, 1);
			if (!cpuhp_wq)
				return -ENOMEM;
		}

		snprintf(name, sizeof(name), "hotplug-cpu%ld", cpu);
		cdev = thermal_of_cooling_device_register(np, 0, name, (void *)cpu,
							  &cpuhp_cooling_ops);
		if (IS_ERR(cdev))
			pr_err("cannot register CPU%ld: %pe\n", cpu, cdev);
	}

	return 0;
}
late_initcall(cpuhp_cooling_init);
