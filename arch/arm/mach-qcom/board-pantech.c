// SPDX-License-Identifier: GPL-2.0-only
/*
 * The name of the SoC of the Pantech phones for "Hardware" in /proc/cpuinfo:
 * that is where applications take the one they show from. All the rest is as
 * in the generic machine of setup_machine_fdt().
 */

#include <linux/init.h>

#include <asm/mach/arch.h>

static const char * const msm8974_dt_match[] __initconst = {
	"pantech,ef56",
	"pantech,ef59",
	"pantech,ef60",
	"pantech,ef65",
	NULL
};

DT_MACHINE_START(PANTECH_MSM8974_DT, "Qualcomm MSM8974")
	.l2c_aux_val	= 0x0,
	.l2c_aux_mask	= ~0x0,
	.dt_compat	= msm8974_dt_match,
MACHINE_END

static const char * const ef63_dt_match[] __initconst = {
	"pantech,ef63",
	NULL
};

DT_MACHINE_START(EF63_DT, "Qualcomm MSM8974PRO-AA")
	.l2c_aux_val	= 0x0,
	.l2c_aux_mask	= ~0x0,
	.dt_compat	= ef63_dt_match,
MACHINE_END
