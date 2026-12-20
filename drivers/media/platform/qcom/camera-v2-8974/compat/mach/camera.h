/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The msm-3.4 <mach/camera.h>, for what the camera_v2 stack takes of it:
 * the camera board types, and the register and clock helpers, which live
 * in sensor/io now.
 */
#ifndef __CAMV2_MACH_CAMERA_H
#define __CAMV2_MACH_CAMERA_H

#include <mach/camera2.h>
#include "msm_camera_io_util.h"

#ifndef CDBG
#define CDBG(fmt, args...) pr_debug(fmt, ##args)
#endif

#endif
