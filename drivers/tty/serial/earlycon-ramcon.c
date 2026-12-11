// SPDX-License-Identifier: GPL-2.0-only
/*
 * Debug-only early console that writes into the console zone of a
 * ramoops region, in the persistent_ram format, so that the next
 * kernel reads it back from /sys/fs/pstore. For boards without a
 * reachable UART whose kernels die before ramoops comes up.
 *
 * Use with: earlycon=ramcon,<phys address of the console zone> keep_bootcon
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/serial_core.h>
#include <asm/fixmap.h>

#define RAMCON_SIG	0x43474244	/* DBGC, as in persistent_ram */
#define RAMCON_PAGES	(FIX_EARLYCON_MEM_END - FIX_EARLYCON_MEM_BASE + 1)
#define RAMCON_HDR	12
#define RAMCON_CAP	(RAMCON_PAGES * PAGE_SIZE - RAMCON_HDR)

static void __iomem *ramcon_buf;

static void ramcon_write(struct console *con, const char *s, unsigned int n)
{
	u32 start, size;

	if (!ramcon_buf)
		return;

	start = readl_relaxed(ramcon_buf + 4);
	size = readl_relaxed(ramcon_buf + 8);

	while (n--) {
		if (start >= RAMCON_CAP)
			start = 0;
		writeb_relaxed(*s++, ramcon_buf + RAMCON_HDR + start++);
		if (size < start)
			size = start;
	}

	writel_relaxed(start, ramcon_buf + 4);
	writel_relaxed(size, ramcon_buf + 8);
}

static int __init ramcon_setup(struct earlycon_device *dev, const char *opt)
{
	phys_addr_t base = dev->port.mapbase & PAGE_MASK;
	int i;

	if (!base)
		return -ENODEV;

	/* Lowest virtual address for the first page: map from the top index */
	for (i = 0; i < RAMCON_PAGES; i++)
		__set_fixmap(FIX_EARLYCON_MEM_END - i, base + i * PAGE_SIZE,
			     FIXMAP_PAGE_IO);
	ramcon_buf = (void __iomem *)fix_to_virt(FIX_EARLYCON_MEM_END);

	if (readl_relaxed(ramcon_buf) != RAMCON_SIG ||
	    readl_relaxed(ramcon_buf + 4) > RAMCON_CAP ||
	    readl_relaxed(ramcon_buf + 8) > RAMCON_CAP) {
		writel_relaxed(RAMCON_SIG, ramcon_buf);
		writel_relaxed(0, ramcon_buf + 4);
		writel_relaxed(0, ramcon_buf + 8);
	}

	dev->con->write = ramcon_write;
	return 0;
}
EARLYCON_DECLARE(ramcon, ramcon_setup);
