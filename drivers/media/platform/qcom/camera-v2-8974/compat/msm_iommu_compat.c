// SPDX-License-Identifier: GPL-2.0-only
/*
 * The msm-3.4 IOMMU domains and in-kernel ION interface, as the camera_v2
 * stack of the MSM8974 uses them, on the IOMMU and dma-buf frameworks.
 *
 * The VFE, CPP and JPEG blocks master through the VFE and JPEG SMMUs,
 * which the qcom_iommu driver programs. Their contexts were devices of
 * their own downstream, found by label: here every set of contexts that
 * shares a domain is a client device in the device tree,
 *
 *	camera-iommu-vfe {
 *		compatible = "qcom,camv2-iommu-ctx";
 *		qcom,iommu-ctx-names = "vfe0", "vfe1";
 *		iommus = <&vfe_iommu 0>, <&vfe_iommu 1>;
 *	};
 *
 * so that attaching it puts all of them on the same page tables.
 *
 * A domain is a number and a range of addresses until a context first
 * attaches to it; it then gets page tables of the SMMU of that context,
 * which it keeps, mappings and all, for good. Mapping a buffer imports
 * its dma-buf on a device without an IOMMU, for the pages and the cache
 * maintenance, and maps the pages at an address of the domain's range.
 * Each buffer is mapped once per domain and counted, as ION did.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <linux/ion.h>
#include <mach/iommu.h>

#if defined(CONFIG_ARM_DMA_USE_IOMMU)
#include <asm/dma-iommu.h>
#else
#define arm_iommu_detach_device(...)	({ })
#define arm_iommu_release_mapping(...)	({ })
#define to_dma_iommu_mapping(dev)	NULL
#endif

#undef iommu_attach_device
#undef iommu_detach_device

#define CAMV2_MAX_DOMAINS	8
#define CAMV2_MAX_CTX		8

struct camv2_attach {
	struct list_head node;
	struct device *dev;
	unsigned int refs;
};

struct camv2_map {
	struct list_head node;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	unsigned long iova;
	unsigned long len;
	unsigned int refs;
};

struct camv2_domain {
	int num;
	const char *name;
	struct iommu_domain *domain;
	struct gen_pool *pool;
	struct list_head attached;
	struct list_head maps;
};

struct camv2_ctx {
	const char *name;
	struct device *dev;
};

static DEFINE_MUTEX(camv2_lock);
static struct camv2_domain *camv2_domains[CAMV2_MAX_DOMAINS];
static struct camv2_ctx camv2_ctxs[CAMV2_MAX_CTX];
static struct device *camv2_dma_dev;

/* Any non-NULL pointer will do: clients carry no state of their own */
static struct { int unused; } camv2_ion_client;

int msm_register_domain(struct msm_iova_layout *layout)
{
	struct camv2_domain *cd;
	int i, num = -ENOSPC, ret;

	if (!layout || layout->npartitions < 1)
		return -EINVAL;

	cd = kzalloc(sizeof(*cd), GFP_KERNEL);
	if (!cd)
		return -ENOMEM;

	cd->name = layout->client_name;
	INIT_LIST_HEAD(&cd->attached);
	INIT_LIST_HEAD(&cd->maps);

	cd->pool = gen_pool_create(PAGE_SHIFT, -1);
	if (!cd->pool) {
		kfree(cd);
		return -ENOMEM;
	}

	for (i = 0; i < layout->npartitions; i++) {
		ret = gen_pool_add(cd->pool, layout->partitions[i].start,
				   layout->partitions[i].size, -1);
		if (ret)
			goto err;
	}

	mutex_lock(&camv2_lock);
	for (i = 0; i < CAMV2_MAX_DOMAINS; i++) {
		if (!camv2_domains[i]) {
			cd->num = num = i;
			camv2_domains[i] = cd;
			break;
		}
	}
	mutex_unlock(&camv2_lock);

	if (num < 0) {
		ret = num;
		goto err;
	}

	return num;

err:
	gen_pool_destroy(cd->pool);
	kfree(cd);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_register_domain);

static struct camv2_domain *camv2_domain_get(int num)
{
	if (num < 0 || num >= CAMV2_MAX_DOMAINS)
		return NULL;
	return camv2_domains[num];
}

/*
 * What callers get is a handle to our domain, which they only pass back
 * to attach and detach.
 */
struct iommu_domain *msm_get_iommu_domain(int domain_num)
{
	return (struct iommu_domain *)camv2_domain_get(domain_num);
}
EXPORT_SYMBOL_GPL(msm_get_iommu_domain);

int camv2_iommu_attach_device(struct iommu_domain *domain, struct device *dev)
{
	struct camv2_domain *cd = (struct camv2_domain *)domain;
	struct camv2_attach *at;
	int ret = 0;

	if (!cd || IS_ERR_OR_NULL(dev))
		return -EINVAL;

	mutex_lock(&camv2_lock);

	list_for_each_entry(at, &cd->attached, node) {
		if (at->dev == dev) {
			at->refs++;
			goto out;
		}
	}

	at = kzalloc(sizeof(*at), GFP_KERNEL);
	if (!at) {
		ret = -ENOMEM;
		goto out;
	}

	if (!cd->domain) {
		cd->domain = iommu_paging_domain_alloc(dev);
		if (IS_ERR(cd->domain)) {
			ret = PTR_ERR(cd->domain);
			cd->domain = NULL;
			kfree(at);
			goto out;
		}
	}

	/*
	 * The SMMU follows the runtime PM of its masters, the context
	 * devices, and the camera drivers never resume those: hold the
	 * context active while it is attached. Otherwise the SMMU stays
	 * suspended, the camera drivers power its GDSC up behind its back,
	 * and the hardware comes out of reset with the translation off and
	 * the context banks lost: the VFE then writes its frames to the IO
	 * virtual addresses as physical ones, over the kernel.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "cannot resume the %s context: %d\n",
			cd->name, ret);
		kfree(at);
		goto out;
	}

	ret = iommu_attach_device(cd->domain, dev);
	if (ret) {
		dev_err(dev, "cannot attach to the %s domain: %d\n",
			cd->name, ret);
		pm_runtime_put_sync(dev);
		kfree(at);
		goto out;
	}

	at->dev = dev;
	at->refs = 1;
	list_add(&at->node, &cd->attached);
out:
	mutex_unlock(&camv2_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(camv2_iommu_attach_device);

void camv2_iommu_detach_device(struct iommu_domain *domain, struct device *dev)
{
	struct camv2_domain *cd = (struct camv2_domain *)domain;
	struct camv2_attach *at;

	if (!cd || IS_ERR_OR_NULL(dev))
		return;

	mutex_lock(&camv2_lock);
	list_for_each_entry(at, &cd->attached, node) {
		if (at->dev != dev)
			continue;
		if (!--at->refs) {
			iommu_detach_device(cd->domain, dev);
			pm_runtime_put_sync(dev);
			list_del(&at->node);
			kfree(at);
		}
		break;
	}
	mutex_unlock(&camv2_lock);
}
EXPORT_SYMBOL_GPL(camv2_iommu_detach_device);

struct device *msm_iommu_get_ctx(const char *ctx_name)
{
	struct device *dev = ERR_PTR(-EPROBE_DEFER);
	int i;

	mutex_lock(&camv2_lock);
	for (i = 0; i < CAMV2_MAX_CTX; i++) {
		if (camv2_ctxs[i].name &&
		    !strcmp(camv2_ctxs[i].name, ctx_name)) {
			dev = camv2_ctxs[i].dev;
			break;
		}
	}
	mutex_unlock(&camv2_lock);

	return dev;
}
EXPORT_SYMBOL_GPL(msm_iommu_get_ctx);

struct ion_client *msm_ion_client_create(unsigned int heap_mask,
					 const char *name)
{
	return (struct ion_client *)&camv2_ion_client;
}
EXPORT_SYMBOL_GPL(msm_ion_client_create);

void ion_client_destroy(struct ion_client *client)
{
}
EXPORT_SYMBOL_GPL(ion_client_destroy);

struct ion_handle *ion_import_dma_buf(struct ion_client *client, int fd)
{
	return (struct ion_handle *)dma_buf_get(fd);
}
EXPORT_SYMBOL_GPL(ion_import_dma_buf);

void ion_free(struct ion_client *client, struct ion_handle *handle)
{
	if (!IS_ERR_OR_NULL(handle))
		dma_buf_put((struct dma_buf *)handle);
}
EXPORT_SYMBOL_GPL(ion_free);

static struct camv2_map *camv2_map_find(struct camv2_domain *cd,
					struct dma_buf *dmabuf)
{
	struct camv2_map *map;

	list_for_each_entry(map, &cd->maps, node)
		if (map->dmabuf == dmabuf)
			return map;
	return NULL;
}

int ion_map_iommu(struct ion_client *client, struct ion_handle *handle,
		  int domain_num, int partition_num, unsigned long align,
		  unsigned long iova_length, unsigned long *iova,
		  unsigned long *buffer_size, unsigned long flags,
		  unsigned long iommu_flags)
{
	struct dma_buf *dmabuf = (struct dma_buf *)handle;
	struct genpool_data_align data;
	struct camv2_domain *cd;
	struct camv2_map *map;
	ssize_t mapped;
	int ret;

	cd = camv2_domain_get(domain_num);
	if (!cd || IS_ERR_OR_NULL(dmabuf) || !camv2_dma_dev)
		return -EINVAL;

	mutex_lock(&camv2_lock);

	map = camv2_map_find(cd, dmabuf);
	if (map) {
		map->refs++;
		goto out;
	}

	if (!cd->domain) {
		ret = -ENODEV;
		goto err_unlock;
	}

	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map) {
		ret = -ENOMEM;
		goto err_unlock;
	}

	map->len = PAGE_ALIGN(max_t(unsigned long, iova_length, dmabuf->size));

	map->attach = dma_buf_attach(dmabuf, camv2_dma_dev);
	if (IS_ERR(map->attach)) {
		ret = PTR_ERR(map->attach);
		goto err_free;
	}

	map->sgt = dma_buf_map_attachment_unlocked(map->attach,
						   DMA_BIDIRECTIONAL);
	if (IS_ERR(map->sgt)) {
		ret = PTR_ERR(map->sgt);
		goto err_detach;
	}

	data.align = max_t(unsigned long, align, PAGE_SIZE) >> PAGE_SHIFT;
	data.align = roundup_pow_of_two(data.align);
	map->iova = gen_pool_alloc_algo(cd->pool, map->len,
					gen_pool_first_fit_align, &data);
	if (!map->iova) {
		ret = -ENOMEM;
		goto err_unmap_buf;
	}

	mapped = iommu_map_sgtable(cd->domain, map->iova, map->sgt,
				   IOMMU_READ | IOMMU_WRITE);
	if (mapped < (ssize_t)dmabuf->size) {
		if (mapped > 0)
			iommu_unmap(cd->domain, map->iova, mapped);
		ret = -ENOMEM;
		goto err_free_iova;
	}

	get_dma_buf(dmabuf);
	map->dmabuf = dmabuf;
	map->refs = 1;
	list_add(&map->node, &cd->maps);
out:
	*iova = map->iova;
	*buffer_size = map->len;
	mutex_unlock(&camv2_lock);
	return 0;

err_free_iova:
	gen_pool_free(cd->pool, map->iova, map->len);
err_unmap_buf:
	dma_buf_unmap_attachment_unlocked(map->attach, map->sgt,
					  DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dmabuf, map->attach);
err_free:
	kfree(map);
err_unlock:
	mutex_unlock(&camv2_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ion_map_iommu);

void ion_unmap_iommu(struct ion_client *client, struct ion_handle *handle,
		     int domain_num, int partition_num)
{
	struct dma_buf *dmabuf = (struct dma_buf *)handle;
	struct camv2_domain *cd;
	struct camv2_map *map;

	cd = camv2_domain_get(domain_num);
	if (!cd || IS_ERR_OR_NULL(dmabuf))
		return;

	mutex_lock(&camv2_lock);
	map = camv2_map_find(cd, dmabuf);
	if (map && !--map->refs) {
		list_del(&map->node);
		iommu_unmap(cd->domain, map->iova, map->len);
		gen_pool_free(cd->pool, map->iova, map->len);
		dma_buf_unmap_attachment_unlocked(map->attach, map->sgt,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(dmabuf, map->attach);
		dma_buf_put(dmabuf);
		kfree(map);
	}
	mutex_unlock(&camv2_lock);
}
EXPORT_SYMBOL_GPL(ion_unmap_iommu);

static int camv2_ctx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const char *name;
	int n, i, j, ret;

	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -EPROBE_DEFER, "no IOMMU yet\n");

	/*
	 * ARM32 gives every IOMMU-backed device its own DMA mapping domain,
	 * which makes iommu_attach_device() of the camera domains fail with
	 * -EBUSY.  Buffers are mapped through camv2_dma_dev and then put in
	 * the camera domains by hand, so the context devices never use the
	 * DMA API: drop that mapping, as drm/msm does.
	 */
	if (IS_ENABLED(CONFIG_ARM_DMA_USE_IOMMU)) {
		struct dma_iommu_mapping *mapping = to_dma_iommu_mapping(dev);

		if (mapping) {
			arm_iommu_detach_device(dev);
			arm_iommu_release_mapping(mapping);
		}
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	n = of_property_count_strings(dev->of_node, "qcom,iommu-ctx-names");
	if (n <= 0)
		return dev_err_probe(dev, -EINVAL, "no context names\n");

	mutex_lock(&camv2_lock);
	for (i = 0; i < n; i++) {
		ret = of_property_read_string_index(dev->of_node,
						    "qcom,iommu-ctx-names",
						    i, &name);
		if (ret)
			break;

		for (j = 0; j < CAMV2_MAX_CTX && camv2_ctxs[j].name; j++)
			;
		if (j == CAMV2_MAX_CTX) {
			ret = -ENOSPC;
			break;
		}
		camv2_ctxs[j].name = name;
		camv2_ctxs[j].dev = dev;
	}
	mutex_unlock(&camv2_lock);

	return ret;
}

static const struct of_device_id camv2_ctx_of_match[] = {
	{ .compatible = "qcom,camv2-iommu-ctx" },
	{ }
};

static struct platform_driver camv2_ctx_driver = {
	.probe = camv2_ctx_probe,
	.driver = {
		.name = "camv2-iommu-ctx",
		.of_match_table = camv2_ctx_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init camv2_iommu_init(void)
{
	struct platform_device_info info = {
		.name = "camv2-dma",
		.id = PLATFORM_DEVID_NONE,
		.dma_mask = DMA_BIT_MASK(32),
	};
	struct platform_device *pdev;

	pdev = platform_device_register_full(&info);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	camv2_dma_dev = &pdev->dev;

	return platform_driver_register(&camv2_ctx_driver);
}
subsys_initcall(camv2_iommu_init);
