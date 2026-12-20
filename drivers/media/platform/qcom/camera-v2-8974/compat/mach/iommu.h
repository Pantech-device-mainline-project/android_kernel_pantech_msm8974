/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The IOMMU contexts of msm-3.4, by name. Each name stands for a client
 * device of the camera SMMUs in the device tree.
 */
#ifndef __CAMV2_MACH_IOMMU_H
#define __CAMV2_MACH_IOMMU_H

#include <linux/device.h>
#include <mach/iommu_domains.h>

struct device *msm_iommu_get_ctx(const char *ctx_name);

#endif
