// SPDX-License-Identifier: GPL-2.0-only
/*
 * The name of the SoC for "Hardware" in /proc/cpuinfo, as the stock kernel has
 * it: that is where applications take the one they show from. All the rest is
 * as in the generic machine of setup_machine_fdt().
 */

#include <linux/init.h>

#include <asm/mach/arch.h>

static const char * const ef63_dt_match[] __initconst = {
	"pantech,ef63",
	NULL
};

DT_MACHINE_START(EF63_DT, "Qualcomm MSM8974PRO-AA")
	.l2c_aux_val	= 0x0,
	.l2c_aux_mask	= ~0x0,
	.dt_compat	= ef63_dt_match,
MACHINE_END
