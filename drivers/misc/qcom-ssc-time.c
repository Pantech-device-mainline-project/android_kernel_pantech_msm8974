// SPDX-License-Identifier: GPL-2.0-only
/*
 * The time of the sensor core of the Qualcomm audio DSP.
 *
 * The sensors of the older Snapdragon phones hang off the audio DSP, which
 * stamps their samples with its own clock: the system counter, in ticks of
 * the sleep clock (32768 Hz). The sensor daemon of the vendor reads that
 * clock from the application processor through /dev/sensors, to put the
 * samples on the time base of Android. This is that device, with the ioctl
 * of the driver of the vendor kernels (sensors_adsp.c).
 */

#include <linux/fs.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/uaccess.h>

#include <clocksource/arm_arch_timer.h>
#include <asm/arch_timer.h>

#define DSPS_IOCTL_MAGIC		'd'
#define DSPS_IOCTL_READ_SLOW_TIMER	_IOR(DSPS_IOCTL_MAGIC, 3, unsigned int *)

/* The rate of the system counter */
static u32 ssc_time_rate;

static long ssc_time_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	u64 ticks;

	if (cmd != DSPS_IOCTL_READ_SLOW_TIMER)
		return -EINVAL;

	/* From the rate of the counter to 32768 Hz, without overflowing */
	ticks = mul_u64_u32_div(arch_timer_read_counter(), 32768,
				ssc_time_rate);

	return put_user((u32)ticks, (u32 __user *)arg);
}

static const struct file_operations ssc_time_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ssc_time_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice ssc_time_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "sensors",
	.fops = &ssc_time_fops,
};

static int __init ssc_time_init(void)
{
	struct device_node *np;

	/* As the timer driver does: the firmware may not have set CNTFRQ */
	np = of_find_compatible_node(NULL, NULL, "arm,armv7-timer");
	if (!np)
		np = of_find_compatible_node(NULL, NULL, "arm,armv8-timer");
	if (np) {
		of_property_read_u32(np, "clock-frequency", &ssc_time_rate);
		of_node_put(np);
	}
	if (!ssc_time_rate)
		ssc_time_rate = arch_timer_get_cntfrq();
	if (!ssc_time_rate)
		return -ENODEV;

	return misc_register(&ssc_time_misc);
}
module_init(ssc_time_init);

static void __exit ssc_time_exit(void)
{
	misc_deregister(&ssc_time_misc);
}
module_exit(ssc_time_exit);

MODULE_DESCRIPTION("Time of the sensor core of the Qualcomm audio DSP");
MODULE_LICENSE("GPL");
