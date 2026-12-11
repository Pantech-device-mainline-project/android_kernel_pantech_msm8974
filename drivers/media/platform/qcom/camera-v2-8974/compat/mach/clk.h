/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The msm-3.4 clock extensions. The block resets of the camera go through
 * the reset controller of the MMSS clock controller instead.
 */
#ifndef __CAMV2_MACH_CLK_H
#define __CAMV2_MACH_CLK_H

#include <linux/clk.h>

enum clk_reset_action {
	CLK_RESET_DEASSERT	= 0,
	CLK_RESET_ASSERT	= 1
};

static inline int clk_reset(struct clk *clk, enum clk_reset_action action)
{
	return 0;
}

#endif
