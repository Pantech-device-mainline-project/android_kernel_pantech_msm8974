/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Glue for building the msm-4.19 camera_v2 stack on a mainline kernel.
 * Included before every source file of the stack.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */
#ifndef __CAMV2_COMPAT_H
#define __CAMV2_COMPAT_H

#include <linux/types.h>
#include <linux/time_types.h>
#include <linux/time32.h>
#include <linux/time64.h>

/*
 * The uapi structures still carry struct timeval, which the kernel no
 * longer defines: __kernel_old_timeval has the same layout. The compat
 * side used compat_timeval, now old_timeval32.
 */
#define timeval		__kernel_old_timeval
#define compat_timeval	old_timeval32

#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/timekeeping.h>
#include <linux/pinctrl/consumer.h>
#include <linux/gpio.h>
#include <media/v4l2-dev.h>

/* Renamed or removed kernel interfaces */
#define kzfree			kfree_sensitive
#define strlcpy			strscpy
#define del_timer		timer_delete
#define del_timer_sync		timer_delete_sync
#define VFL_TYPE_GRABBER	VFL_TYPE_VIDEO
#define timespec		timespec64

static inline void do_gettimeofday(struct __kernel_old_timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / NSEC_PER_USEC;
}

static inline void get_monotonic_boottime(struct timespec64 *ts)
{
	ktime_get_boottime_ts64(ts);
}

static inline void getnstimeofday(struct timespec64 *ts)
{
	ktime_get_real_ts64(ts);
}

/* The struct gpio arrays of the legacy GPIO API */
struct gpio {
	unsigned int gpio;
	unsigned long flags;
	const char *label;
};

static inline int gpio_request_array(const struct gpio *array, size_t num)
{
	size_t i;
	int err;

	for (i = 0; i < num; i++) {
		err = gpio_request_one(array[i].gpio, array[i].flags,
				       array[i].label);
		if (err) {
			while (i--)
				gpio_free(array[i].gpio);
			return err;
		}
	}
	return 0;
}

static inline void gpio_free_array(const struct gpio *array, size_t num)
{
	while (num--)
		gpio_free(array[num].gpio);
}

/* Raw formats of the Qualcomm videodev2.h */
#ifndef V4L2_PIX_FMT_SBGGR10DPCM6
#define V4L2_PIX_FMT_SBGGR10DPCM6 v4l2_fourcc('b', 'B', 'A', '6')
#define V4L2_PIX_FMT_SGBRG10DPCM6 v4l2_fourcc('b', 'G', 'A', '6')
#define V4L2_PIX_FMT_SGRBG10DPCM6 v4l2_fourcc('B', 'D', '1', '6')
#define V4L2_PIX_FMT_SRGGB10DPCM6 v4l2_fourcc('b', 'R', 'A', '6')
#endif

/* msm-3.4 to Linux 7.4 */
#include <linux/regulator/consumer.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>
#include <media/media-entity.h>
#include <media/v4l2-mediabus.h>

#define __devinit
#define __devexit
#define __devinitdata
#define __devinitconst
#define __devexit_p(x)		(x)
#define pr_warning		pr_warn
#define ktime_get_ts		ktime_get_ts64
#define regulator_set_optimum_mode(reg, load) regulator_set_load(reg, load)

/* The entity types of old are the function codes of the same value */
#define MEDIA_ENT_T_V4L2_SUBDEV	MEDIA_ENT_F_V4L2_SUBDEV_UNKNOWN
#define MEDIA_ENT_T_DEVNODE_V4L	MEDIA_ENT_F_IO_V4L
#define media_entity_init(entity, num_pads, pads, extra_links) \
	media_entity_pads_init(entity, num_pads, pads)

static inline void gpio_set_value_cansleep(unsigned int gpio, int value)
{
	gpiod_set_raw_value_cansleep(gpio_to_desc(gpio), value);
}

static inline u64 camv2_timeval_to_ns(const struct __kernel_old_timeval *tv)
{
	return (u64)tv->tv_sec * NSEC_PER_SEC + (u64)tv->tv_usec * NSEC_PER_USEC;
}

/* The media bus codes of msm-3.4, kept by name for the sensor drivers */
enum v4l2_mbus_pixelcode {
	V4L2_MBUS_FMT_FIXED = MEDIA_BUS_FMT_FIXED,
	V4L2_MBUS_FMT_SBGGR8_1X8 = MEDIA_BUS_FMT_SBGGR8_1X8,
	V4L2_MBUS_FMT_SGBRG8_1X8 = MEDIA_BUS_FMT_SGBRG8_1X8,
	V4L2_MBUS_FMT_SGRBG8_1X8 = MEDIA_BUS_FMT_SGRBG8_1X8,
	V4L2_MBUS_FMT_SRGGB8_1X8 = MEDIA_BUS_FMT_SRGGB8_1X8,
	V4L2_MBUS_FMT_SBGGR10_1X10 = MEDIA_BUS_FMT_SBGGR10_1X10,
	V4L2_MBUS_FMT_SGBRG10_1X10 = MEDIA_BUS_FMT_SGBRG10_1X10,
	V4L2_MBUS_FMT_SGRBG10_1X10 = MEDIA_BUS_FMT_SGRBG10_1X10,
	V4L2_MBUS_FMT_SRGGB10_1X10 = MEDIA_BUS_FMT_SRGGB10_1X10,
	V4L2_MBUS_FMT_SBGGR12_1X12 = MEDIA_BUS_FMT_SBGGR12_1X12,
	V4L2_MBUS_FMT_SGBRG12_1X12 = MEDIA_BUS_FMT_SGBRG12_1X12,
	V4L2_MBUS_FMT_SGRBG12_1X12 = MEDIA_BUS_FMT_SGRBG12_1X12,
	V4L2_MBUS_FMT_SRGGB12_1X12 = MEDIA_BUS_FMT_SRGGB12_1X12,
	V4L2_MBUS_FMT_YUYV8_2X8 = MEDIA_BUS_FMT_YUYV8_2X8,
	V4L2_MBUS_FMT_YVYU8_2X8 = MEDIA_BUS_FMT_YVYU8_2X8,
	V4L2_MBUS_FMT_UYVY8_2X8 = MEDIA_BUS_FMT_UYVY8_2X8,
	V4L2_MBUS_FMT_VYUY8_2X8 = MEDIA_BUS_FMT_VYUY8_2X8,
};


/*
 * platform_driver_probe() binds only to the devices there at its call, and
 * the sensors, the EEPROM, the actuator and the OIS are children the CCI
 * adds when it probes. Register them as ordinary drivers that probe
 * asynchronously instead, so that they bind whenever the CCI comes up and
 * that a failure of theirs does not take the boot down with it. A driver that
 * sets a probe type keeps it: the sensors probe one after the other.
 */
static inline int camv2_platform_driver_probe(struct platform_driver *drv,
		int (*probe)(struct platform_device *))
{
	drv->probe = probe;
	if (drv->driver.probe_type == PROBE_DEFAULT_STRATEGY)
		drv->driver.probe_type = PROBE_PREFER_ASYNCHRONOUS;
	return platform_driver_register(drv);
}
#undef platform_driver_probe
#define platform_driver_probe(drv, probe) \
	camv2_platform_driver_probe(drv, probe)

/*
 * Platform devices made from the device tree no longer carry their
 * interrupts as resources: look them up and hand them out as the IRQ
 * resources the stack asks for.
 */
static inline struct resource *camv2_irq_resource(struct platform_device *pdev,
		int irq, const char *name)
{
	struct resource *res;

	if (irq < 0)
		return NULL;
	res = devm_kzalloc(&pdev->dev, sizeof(*res), GFP_KERNEL);
	if (!res)
		return NULL;
	res->start = res->end = irq;
	res->flags = IORESOURCE_IRQ;
	res->name = name;
	return res;
}

static inline struct resource *camv2_get_resource_byname(
		struct platform_device *pdev, unsigned int type,
		const char *name)
{
	if (type == IORESOURCE_IRQ)
		return camv2_irq_resource(pdev,
				platform_get_irq_byname_optional(pdev, name),
				name);
	return platform_get_resource_byname(pdev, type, name);
}

static inline struct resource *camv2_get_resource(
		struct platform_device *pdev, unsigned int type,
		unsigned int num)
{
	if (type == IORESOURCE_IRQ)
		return camv2_irq_resource(pdev,
				platform_get_irq_optional(pdev, num),
				dev_name(&pdev->dev));
	return platform_get_resource(pdev, type, num);
}
#define platform_get_resource_byname(pdev, type, name) \
	camv2_get_resource_byname(pdev, type, name)
#define platform_get_resource(pdev, type, num) \
	camv2_get_resource(pdev, type, num)

#endif
