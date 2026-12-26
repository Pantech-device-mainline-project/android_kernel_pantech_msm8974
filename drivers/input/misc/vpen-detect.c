// SPDX-License-Identifier: GPL-2.0
/*
 * The slot of the V pen of the Pantech VEGA Secret Note phones: a switch on a
 * GPIO, closed while the pen is in.
 *
 * The vendor kernel told userspace through its gpio_switch driver, with a
 * uevent of the Android switch class that the pen app waits for. Here the
 * change goes out as a uevent with PEN_STATE=IN or OUT, as SW_PEN_INSERTED
 * and in the state attribute (1: in).
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/workqueue.h>

struct vpen {
	struct device *dev;
	struct gpio_desc *gpio;
	struct input_dev *input;
	struct delayed_work work;
	unsigned int debounce_ms;
	int irq;
	int state;
};

static void vpen_work(struct work_struct *work)
{
	struct vpen *pen = container_of(to_delayed_work(work),
					       struct vpen, work);
	char *envp[] = { NULL, NULL };
	int state;

	state = gpiod_get_value_cansleep(pen->gpio);
	if (state < 0 || state == pen->state)
		return;

	pen->state = state;

	input_report_switch(pen->input, SW_PEN_INSERTED, state);
	input_sync(pen->input);

	sysfs_notify(&pen->dev->kobj, NULL, "state");
	envp[0] = state ? "PEN_STATE=IN" : "PEN_STATE=OUT";
	kobject_uevent_env(&pen->dev->kobj, KOBJ_CHANGE, envp);

	/* Give userspace the time to see it when it woke the system */
	pm_wakeup_dev_event(pen->dev, 1000, false);
}

static irqreturn_t vpen_irq(int irq, void *data)
{
	struct vpen *pen = data;

	/* Stay up for the debounce when it woke the system */
	pm_wakeup_dev_event(pen->dev, pen->debounce_ms + 100, false);
	mod_delayed_work(system_wq, &pen->work,
			 msecs_to_jiffies(pen->debounce_ms));

	return IRQ_HANDLED;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct vpen *pen = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", pen->state);
}
static DEVICE_ATTR_RO(state);

static struct attribute *vpen_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(vpen);

static void vpen_cancel(void *data)
{
	struct vpen *pen = data;

	cancel_delayed_work_sync(&pen->work);
}

static int vpen_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vpen *pen;
	int ret;

	pen = devm_kzalloc(dev, sizeof(*pen), GFP_KERNEL);
	if (!pen)
		return -ENOMEM;

	pen->dev = dev;
	platform_set_drvdata(pdev, pen);

	pen->gpio = devm_gpiod_get(dev, NULL, GPIOD_IN);
	if (IS_ERR(pen->gpio))
		return dev_err_probe(dev, PTR_ERR(pen->gpio), "no GPIO\n");

	pen->irq = gpiod_to_irq(pen->gpio);
	if (pen->irq < 0)
		return dev_err_probe(dev, pen->irq, "no interrupt\n");

	pen->debounce_ms = 10;
	device_property_read_u32(dev, "debounce-interval", &pen->debounce_ms);

	pen->state = gpiod_get_value_cansleep(pen->gpio);
	if (pen->state < 0)
		return dev_err_probe(dev, pen->state, "cannot read the GPIO\n");

	pen->input = devm_input_allocate_device(dev);
	if (!pen->input)
		return -ENOMEM;

	pen->input->name = "V pen";
	pen->input->phys = "vpen-detect/input0";
	pen->input->id.bustype = BUS_HOST;
	input_set_capability(pen->input, EV_SW, SW_PEN_INSERTED);
	input_report_switch(pen->input, SW_PEN_INSERTED, pen->state);

	ret = input_register_device(pen->input);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&pen->work, vpen_work);
	ret = devm_add_action(dev, vpen_cancel, pen);
	if (ret)
		return ret;

	device_init_wakeup(dev, device_property_read_bool(dev, "wakeup-source"));

	ret = devm_request_threaded_irq(dev, pen->irq, NULL, vpen_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"vpen", pen);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");

	return 0;
}

static int vpen_suspend(struct device *dev)
{
	struct vpen *pen = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(pen->irq);

	return 0;
}

static int vpen_resume(struct device *dev)
{
	struct vpen *pen = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(pen->irq);

	/* A change while asleep */
	mod_delayed_work(system_wq, &pen->work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vpen_pm_ops, vpen_suspend,
				vpen_resume);

static const struct of_device_id vpen_of_match[] = {
	{ .compatible = "pantech,vpen-detect" },
	{ }
};
MODULE_DEVICE_TABLE(of, vpen_of_match);

static struct platform_driver vpen_driver = {
	.probe = vpen_probe,
	.driver = {
		.name = "vpen-detect",
		.of_match_table = vpen_of_match,
		.dev_groups = vpen_groups,
		.pm = pm_sleep_ptr(&vpen_pm_ops),
	},
};
module_platform_driver(vpen_driver);

MODULE_DESCRIPTION("Pantech V pen slot");
MODULE_LICENSE("GPL");
