/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The IOMMU domains of msm-3.4, numbered, each with its own range of
 * addresses. A domain gets its page tables when a context first attaches
 * to it, from the SMMU of that context.
 */
#ifndef __CAMV2_MACH_IOMMU_DOMAINS_H
#define __CAMV2_MACH_IOMMU_DOMAINS_H

#include <linux/iommu.h>

struct msm_iova_partition {
	unsigned long start;
	unsigned long size;
};

struct msm_iova_layout {
	struct msm_iova_partition *partitions;
	int npartitions;
	const char *client_name;
	unsigned int domain_flags;
	unsigned int is_secure;
};

int msm_register_domain(struct msm_iova_layout *layout);
struct iommu_domain *msm_get_iommu_domain(int domain_num);

/*
 * The domains handed out are ours, not the IOMMU core's: attaching goes
 * through the domain bookkeeping.
 */
int camv2_iommu_attach_device(struct iommu_domain *domain, struct device *dev);
void camv2_iommu_detach_device(struct iommu_domain *domain, struct device *dev);
#define iommu_attach_device	camv2_iommu_attach_device
#define iommu_detach_device	camv2_iommu_detach_device

#endif
