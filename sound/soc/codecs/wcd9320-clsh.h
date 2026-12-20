/* SPDX-License-Identifier: GPL-2.0 */

#ifndef _WCD9320_CLSH_H_
#define _WCD9320_CLSH_H_
#include <sound/soc.h>

struct wcd9320_clsh_ctrl;

extern struct wcd9320_clsh_ctrl *wcd9320_clsh_ctrl_alloc(
				struct snd_soc_component *component,
				int version);
extern void wcd9320_clsh_ctrl_free(struct wcd9320_clsh_ctrl *ctrl);
extern void wcd9320_clsh_ear_pre_dac(struct wcd9320_clsh_ctrl *ctrl);
extern void wcd9320_clsh_ear_post_pa(struct wcd9320_clsh_ctrl *ctrl);
extern void wcd9320_clsh_ear_off(struct wcd9320_clsh_ctrl *ctrl);
extern void wcd9320_clsab_hph(struct wcd9320_clsh_ctrl *ctrl, bool enable);

#endif /* _WCD9320_CLSH_H_ */
