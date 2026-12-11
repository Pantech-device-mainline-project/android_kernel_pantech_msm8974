/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The types of the msm-3.4 GPIO mux. The pins of the cameras are set up by
 * pinctrl from the device tree instead: installing a mux table does nothing.
 */
#ifndef __CAMV2_MACH_GPIOMUX_H
#define __CAMV2_MACH_GPIOMUX_H

enum msm_gpiomux_setting {
	GPIOMUX_ACTIVE = 0,
	GPIOMUX_SUSPENDED,
	GPIOMUX_NSETTINGS
};

enum gpiomux_drv {
	GPIOMUX_DRV_2MA = 0,
	GPIOMUX_DRV_4MA,
	GPIOMUX_DRV_6MA,
	GPIOMUX_DRV_8MA,
	GPIOMUX_DRV_10MA,
	GPIOMUX_DRV_12MA,
	GPIOMUX_DRV_14MA,
	GPIOMUX_DRV_16MA,
};

enum gpiomux_func {
	GPIOMUX_FUNC_GPIO = 0,
	GPIOMUX_FUNC_1,
	GPIOMUX_FUNC_2,
	GPIOMUX_FUNC_3,
};

enum gpiomux_pull {
	GPIOMUX_PULL_NONE = 0,
	GPIOMUX_PULL_DOWN,
	GPIOMUX_PULL_KEEPER,
	GPIOMUX_PULL_UP,
};

enum gpiomux_dir {
	GPIOMUX_IN = 0,
	GPIOMUX_OUT_HIGH,
	GPIOMUX_OUT_LOW,
};

struct gpiomux_setting {
	enum gpiomux_func func;
	enum gpiomux_drv  drv;
	enum gpiomux_pull pull;
	enum gpiomux_dir  dir;
};

struct msm_gpiomux_config {
	unsigned int gpio;
	struct gpiomux_setting *settings[GPIOMUX_NSETTINGS];
};

static inline void msm_gpiomux_install(struct msm_gpiomux_config *configs,
				       unsigned int nconfigs)
{
}

#endif
