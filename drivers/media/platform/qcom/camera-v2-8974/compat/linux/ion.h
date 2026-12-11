/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The in-kernel ION interface of msm-3.4 the camera_v2 stack uses, on
 * dma-buf: a handle is the dma-buf of the imported fd, and mapping it into
 * a camera IOMMU domain maps its pages at an address of that domain.
 */
#ifndef __CAMV2_ION_H
#define __CAMV2_ION_H

#include <linux/dma-buf.h>
#include <linux/err.h>

struct ion_client;
struct ion_handle;

/* The ION ioctl arguments of msm-3.4, which <media/msm_camera.h> embeds */
struct ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_mask;
	unsigned int flags;
	struct ion_handle *handle;
};

struct ion_fd_data {
	struct ion_handle *handle;
	int fd;
};

struct ion_client *msm_ion_client_create(unsigned int heap_mask,
					 const char *name);
void ion_client_destroy(struct ion_client *client);
struct ion_handle *ion_import_dma_buf(struct ion_client *client, int fd);
void ion_free(struct ion_client *client, struct ion_handle *handle);
int ion_map_iommu(struct ion_client *client, struct ion_handle *handle,
		  int domain_num, int partition_num, unsigned long align,
		  unsigned long iova_length, unsigned long *iova,
		  unsigned long *buffer_size, unsigned long flags,
		  unsigned long iommu_flags);
void ion_unmap_iommu(struct ion_client *client, struct ion_handle *handle,
		     int domain_num, int partition_num);

#endif
