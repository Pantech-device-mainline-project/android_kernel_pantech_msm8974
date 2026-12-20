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
#define RAMCON_CAP	(CONFIG_SERIAL_EARLYCON_RAMCON_SIZE - RAMCON_HDR)
/* One page maps the header, the others the part of the zone to write */
#define RAMCON_WIN	((RAMCON_PAGES - 1) * PAGE_SIZE)

static void __iomem *ramcon_hdr;
static void __iomem *ramcon_win;
/* Where in the zone the window starts */
static u32 ramcon_win_off;
/* Where the next write goes, as long as nobody else writes */
static u32 ramcon_pos;

static void ramcon_write(struct console *con, const char *s, unsigned int n)
{
	u32 start, size, off;

	if (!ramcon_hdr)
		return;

	start = readl_relaxed(ramcon_hdr + 4);
	size = readl_relaxed(ramcon_hdr + 8);

	/*
	 * ramoops came up: it read what is here for the next boot, emptied
	 * the zone and writes the whole log of this boot itself.
	 */
	if (start != ramcon_pos) {
		ramcon_hdr = NULL;
		return;
	}

	while (n--) {
		off = RAMCON_HDR + start - ramcon_win_off;
		if (off >= RAMCON_WIN)
			break;
		writeb_relaxed(*s++, ramcon_win + off);
		start++;
		if (size < start)
			size = start;
	}

	writel_relaxed(start, ramcon_hdr + 4);
	writel_relaxed(size, ramcon_hdr + 8);
	ramcon_pos = start;
}

static int __init ramcon_setup(struct earlycon_device *dev, const char *opt)
{
	phys_addr_t base = dev->port.mapbase & PAGE_MASK;
	u32 start, size;
	int i;

	if (!base)
		return -ENODEV;

	/* The lowest virtual address belongs to the highest index */
	__set_fixmap(FIX_EARLYCON_MEM_END, base, FIXMAP_PAGE_IO);
	ramcon_hdr = (void __iomem *)fix_to_virt(FIX_EARLYCON_MEM_END);

	start = readl_relaxed(ramcon_hdr + 4);
	size = readl_relaxed(ramcon_hdr + 8);
	if (readl_relaxed(ramcon_hdr) != RAMCON_SIG || size > RAMCON_CAP ||
	    start > size) {
		start = 0;
		size = 0;
		writel_relaxed(RAMCON_SIG, ramcon_hdr);
		writel_relaxed(size, ramcon_hdr + 8);
	}

	/*
	 * Append to the log of the boots before this one. Close to the end
	 * of the zone go on from its start, as the log does when it is full.
	 */
	ramcon_win_off = (RAMCON_HDR + start) & PAGE_MASK;
	if (ramcon_win_off + RAMCON_WIN > CONFIG_SERIAL_EARLYCON_RAMCON_SIZE) {
		ramcon_win_off = 0;
		start = 0;
	}
	writel_relaxed(start, ramcon_hdr + 4);
	ramcon_pos = start;

	for (i = 1; i < RAMCON_PAGES; i++)
		__set_fixmap(FIX_EARLYCON_MEM_END - i,
			     base + ramcon_win_off + (i - 1) * PAGE_SIZE,
			     FIXMAP_PAGE_IO);
	ramcon_win = (void __iomem *)fix_to_virt(FIX_EARLYCON_MEM_END - 1);

	dev->con->write = ramcon_write;
	return 0;
}
EARLYCON_DECLARE(ramcon, ramcon_setup);
