// SPDX-License-Identifier: GPL-2.0

/*
 * Symbols exported from the Ashmem Rust driver for loadable kernel modules to use.
 *
 * Copyright (c) 2025, Google LLC.
 */

#include <linux/export.h>
#include <linux/mm.h>
#include <linux/spinlock.h>

#include "ashmem.h"

/*
 * List symbols that need to be exported to loadable kernel modules below. This is needed because
 * the logic that exports symbols from Rust crates only considers the crates under the rust/
 * directory at the root of the kernel repo. It currently does not support exporting symbols from
 * other crates.
 */
EXPORT_SYMBOL_GPL(is_ashmem_file);
EXPORT_SYMBOL_GPL(ashmem_area_name);
EXPORT_SYMBOL_GPL(ashmem_area_size);
EXPORT_SYMBOL_GPL(ashmem_area_vmfile);

/*
 * Since "mm/vma: only allow mmap to clear VMA_MAYWRITE_BIT if not
 * mm-managed", an mmap hook may no longer clear VM_MAYWRITE on a shmem
 * mapping, which is what ashmem maps. Keep a region the prot mask makes
 * unwritable from becoming writable through mprotect() instead: give its
 * mappings the vm_ops of shmem with an mprotect hook that refuses
 * VM_WRITE.
 */
static int ashmem_ro_mprotect(struct vm_area_struct *vma, unsigned long start,
			      unsigned long end, unsigned long newflags)
{
	return newflags & VM_WRITE ? -EACCES : 0;
}

static struct vm_operations_struct ashmem_ro_vm_ops;
static const struct vm_operations_struct *ashmem_ro_vm_ops_base;
static DEFINE_SPINLOCK(ashmem_ro_vm_ops_lock);

int ashmem_vma_deny_write(struct vm_area_struct *vma)
{
	const struct vm_operations_struct *base = vma->vm_ops;
	int ret = 0;

	if (base == &ashmem_ro_vm_ops)
		return 0;

	spin_lock(&ashmem_ro_vm_ops_lock);
	if (!ashmem_ro_vm_ops_base) {
		ashmem_ro_vm_ops = *base;
		ashmem_ro_vm_ops.mprotect = ashmem_ro_mprotect;
		ashmem_ro_vm_ops_base = base;
	} else if (ashmem_ro_vm_ops_base != base) {
		/* Only ever the anonymous shmem vm_ops are expected here */
		ret = -EINVAL;
	}
	spin_unlock(&ashmem_ro_vm_ops_lock);

	if (!ret)
		vma->vm_ops = &ashmem_ro_vm_ops;
	return ret;
}
