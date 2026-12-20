// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2015-2016, The Linux Foundation. All rights reserved.
// Copyright (c) 2017-2018, Linaro Limited

/*
 * Supply of the output amplifiers of the WCD9320.
 *
 * The earpiece amplifier runs in class H: a buck converter and a negative
 * charge pump (NCP) track the signal under the class-H controller.
 *
 * The headphone amplifiers run in class AB ("high performance mode", the
 * default of the vendor driver): the NCP runs at its full clock all the time
 * and the controller stays out of it.
 */

#include <linux/slab.h>
#include <sound/soc.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include "wcd9320.h"
#include "wcd9320-clsh.h"

struct wcd9320_clsh_ctrl {
	struct snd_soc_component *comp;
	bool ear_on;
	int clsh_users;
	int cp_users;
	int buck_users;
	int ncp_users;
};

struct wcd9320_clsh_reg_mask_val {
	u16 reg;
	u8 mask;
	u8 val;
};

#define BUCK_VREF_2V		0xFF
#define BUCK_SETTLE_TIME_US	50
#define NCP_SETTLE_TIME_US	50
#define NCP_FCLK_LEVEL_8	0x08

static void wcd9320_clsh_update(struct snd_soc_component *comp,
				const struct wcd9320_clsh_reg_mask_val *set,
				int n)
{
	int i;

	for (i = 0; i < n; i++)
		snd_soc_component_update_bits(comp, set[i].reg, set[i].mask,
					      set[i].val);
}

static void wcd9320_clsh_param_ear(struct snd_soc_component *comp)
{
	static const struct wcd9320_clsh_reg_mask_val reg_set[] = {
		/* Parameters every class-H output shares */
		{WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x3 << 0, 0},
		{WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x3 << 2, 1 << 2},
		{WCD9320_CDC_CLSH_BUCK_NCP_VARS, 0x1 << 4, 0},
		{WCD9320_CDC_CLSH_B2_CTL, 0x3 << 0, 0x01},
		{WCD9320_CDC_CLSH_B2_CTL, 0x3 << 2, 0x01 << 2},
		{WCD9320_CDC_CLSH_B2_CTL, 0xf << 4, 0x03 << 4},
		{WCD9320_CDC_CLSH_B3_CTL, 0xf << 4, 0x03 << 4},
		{WCD9320_CDC_CLSH_B3_CTL, 0xf << 0, 0x0B},
		{WCD9320_CDC_CLSH_B1_CTL, 0x1 << 5, 0x01 << 5},
		{WCD9320_CDC_CLSH_B1_CTL, 0x1 << 1, 0x01 << 1},

		/* The earpiece, taken as a load of 10.7 ohm */
		{WCD9320_CDC_CLSH_B1_CTL, 0x1 << 7, 0},
		{WCD9320_CDC_CLSH_V_PA_HD_EAR, 0x3f, 0x0D},
		{WCD9320_CDC_CLSH_V_PA_MIN_EAR, 0x3f, 0x3A},
		{WCD9320_CDC_CLSH_IDLE_EAR_THSD, 0x3f, 0x26},
		{WCD9320_CDC_CLSH_FCLKONLY_EAR_THSD, 0x3f, 0x2C},
		{WCD9320_CDC_CLSH_I_PA_FACT_EAR_L, 0xff, 0xA9},
		{WCD9320_CDC_CLSH_I_PA_FACT_EAR_U, 0xff, 0x07},
		{WCD9320_CDC_CLSH_K_ADDR, 0x1 << 7, 0},
		{WCD9320_CDC_CLSH_K_ADDR, 0xf, 0x08},
	};
	/* The K table goes in through one register, a byte at a time */
	static const u8 k_data[] = {
		0x1b, 0x00, 0x2d, 0x00, 0x36, 0x00, 0x37, 0x00,
	};
	int i;

	wcd9320_clsh_update(comp, reg_set, ARRAY_SIZE(reg_set));
	for (i = 0; i < ARRAY_SIZE(k_data); i++)
		snd_soc_component_write(comp, WCD9320_CDC_CLSH_K_DATA,
					k_data[i]);
}

static void wcd9320_clsh_block(struct wcd9320_clsh_ctrl *ctrl, bool enable)
{
	if ((enable && ++ctrl->clsh_users == 1) ||
	    (!enable && --ctrl->clsh_users == 0))
		snd_soc_component_update_bits(ctrl->comp,
					      WCD9320_CDC_CLSH_B1_CTL, 0x01,
					      enable);
	if (ctrl->clsh_users < 0)
		ctrl->clsh_users = 0;
}

static void wcd9320_clsh_chargepump(struct wcd9320_clsh_ctrl *ctrl, bool enable)
{
	if ((enable && ++ctrl->cp_users == 1) ||
	    (!enable && --ctrl->cp_users == 0))
		snd_soc_component_update_bits(ctrl->comp,
					      WCD9320_CDC_CLK_OTHR_CTL, 0x01,
					      enable);
	if (ctrl->cp_users < 0)
		ctrl->cp_users = 0;
}

static void wcd9320_clsh_buck(struct wcd9320_clsh_ctrl *ctrl, bool enable)
{
	if ((enable && ++ctrl->buck_users == 1) ||
	    (!enable && --ctrl->buck_users == 0))
		snd_soc_component_update_bits(ctrl->comp, WCD9320_BUCK_MODE_1,
					      0x80, enable ? 0x80 : 0x00);
	if (ctrl->buck_users < 0)
		ctrl->buck_users = 0;
}

/* The NCP at clock level 8; the mode bits are those of the caller */
static void wcd9320_clsh_ncp_get(struct wcd9320_clsh_ctrl *ctrl, u8 mode_mask,
				 u8 mode)
{
	struct snd_soc_component *comp = ctrl->comp;

	ctrl->ncp_users++;
	snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, 0x0F,
				      NCP_FCLK_LEVEL_8);
	snd_soc_component_update_bits(comp, WCD9320_NCP_STATIC, mode_mask,
				      mode);
	if (snd_soc_component_update_bits(comp, WCD9320_NCP_EN, 0x01, 0x01))
		usleep_range(NCP_SETTLE_TIME_US, NCP_SETTLE_TIME_US + 10);
}

static void wcd9320_clsh_ncp_put(struct wcd9320_clsh_ctrl *ctrl)
{
	if (--ctrl->ncp_users == 0)
		snd_soc_component_update_bits(ctrl->comp, WCD9320_NCP_EN,
					      0x01, 0x00);
	if (ctrl->ncp_users < 0)
		ctrl->ncp_users = 0;
}

/* Before the earpiece DAC powers up */
void wcd9320_clsh_ear_pre_dac(struct wcd9320_clsh_ctrl *ctrl)
{
	static const struct wcd9320_clsh_reg_mask_val buck_mode[] = {
		{WCD9320_BUCK_MODE_5, 0x02, 0x02},
		{WCD9320_BUCK_MODE_4, 0xFF, BUCK_VREF_2V},
		{WCD9320_BUCK_MODE_1, 0x04, 0x04},
		{WCD9320_BUCK_MODE_3, 0x04, 0x00},
		{WCD9320_BUCK_MODE_3, 0x08, 0x00},
	};
	struct snd_soc_component *comp = ctrl->comp;

	if (ctrl->ear_on)
		return;

	wcd9320_clsh_param_ear(comp);
	wcd9320_clsh_block(ctrl, true);
	wcd9320_clsh_chargepump(ctrl, true);
	/* Have the controller compute for the earpiece */
	snd_soc_component_update_bits(comp, WCD9320_CDC_CLSH_B1_CTL, 0x10,
				      0x10);
	wcd9320_clsh_update(comp, buck_mode, ARRAY_SIZE(buck_mode));
	usleep_range(BUCK_SETTLE_TIME_US, BUCK_SETTLE_TIME_US + 10);
	wcd9320_clsh_buck(ctrl, true);
	/* NCP not bypassed, its clock forced on until the amplifier is up */
	wcd9320_clsh_ncp_get(ctrl, 0x30, 0x20);
	ctrl->ear_on = true;
}
EXPORT_SYMBOL_GPL(wcd9320_clsh_ear_pre_dac);

/* After the earpiece amplifier powered up: let the controller track */
void wcd9320_clsh_ear_post_pa(struct wcd9320_clsh_ctrl *ctrl)
{
	static const struct wcd9320_clsh_reg_mask_val reg_set[] = {
		{WCD9320_BUCK_MODE_5, 0x02, 0x00},
		{WCD9320_NCP_STATIC, 0x20, 0x00},
		{WCD9320_BUCK_MODE_3, 0x04, 0x04},
		{WCD9320_BUCK_MODE_3, 0x08, 0x08},
	};

	if (ctrl->ear_on)
		wcd9320_clsh_update(ctrl->comp, reg_set, ARRAY_SIZE(reg_set));
}
EXPORT_SYMBOL_GPL(wcd9320_clsh_ear_post_pa);

/* After the earpiece amplifier powered down */
void wcd9320_clsh_ear_off(struct wcd9320_clsh_ctrl *ctrl)
{
	if (!ctrl->ear_on)
		return;

	wcd9320_clsh_ncp_put(ctrl);
	wcd9320_clsh_buck(ctrl, false);
	snd_soc_component_update_bits(ctrl->comp, WCD9320_CDC_CLSH_B1_CTL,
				      0x10, 0x00);
	wcd9320_clsh_chargepump(ctrl, false);
	wcd9320_clsh_block(ctrl, false);
	ctrl->ear_on = false;
}
EXPORT_SYMBOL_GPL(wcd9320_clsh_ear_off);

/*
 * Class AB for one headphone channel: called before its DAC powers up and
 * after its amplifier powered down.
 */
void wcd9320_clsab_hph(struct wcd9320_clsh_ctrl *ctrl, bool enable)
{
	struct snd_soc_component *comp = ctrl->comp;

	if (enable) {
		snd_soc_component_write(comp, WCD9320_RX_HPH_BIAS_PA, 0x7A);
		snd_soc_component_write(comp, WCD9320_RX_HPH_L_PA_CTL, 0x48);
		snd_soc_component_write(comp, WCD9320_RX_HPH_R_PA_CTL, 0x48);
		wcd9320_clsh_chargepump(ctrl, true);
		snd_soc_component_update_bits(comp, WCD9320_CDC_CLSH_B1_CTL,
					      0x02, 0x02);
		/* NCP bypassed and its clock forced on */
		wcd9320_clsh_ncp_get(ctrl, 0x30, 0x30);
	} else {
		snd_soc_component_update_bits(comp, WCD9320_RX_HPH_CHOP_CTL,
					      0x20, 0x20);
		snd_soc_component_write(comp, WCD9320_RX_HPH_L_PA_CTL, 0x42);
		snd_soc_component_write(comp, WCD9320_RX_HPH_R_PA_CTL, 0x42);
		snd_soc_component_write(comp, WCD9320_RX_HPH_BIAS_PA, 0x55);
		wcd9320_clsh_chargepump(ctrl, false);
		if (!ctrl->ear_on)
			snd_soc_component_update_bits(comp,
						      WCD9320_CDC_CLSH_B1_CTL,
						      0x02, 0x00);
		wcd9320_clsh_ncp_put(ctrl);
	}
}
EXPORT_SYMBOL_GPL(wcd9320_clsab_hph);

struct wcd9320_clsh_ctrl *wcd9320_clsh_ctrl_alloc(struct snd_soc_component *comp,
					  int version)
{
	struct wcd9320_clsh_ctrl *ctrl;

	ctrl = kzalloc(sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return ERR_PTR(-ENOMEM);

	ctrl->comp = comp;

	return ctrl;
}

void wcd9320_clsh_ctrl_free(struct wcd9320_clsh_ctrl *ctrl)
{
	kfree(ctrl);
}
