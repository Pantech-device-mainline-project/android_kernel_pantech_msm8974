/* SPDX-License-Identifier: GPL-2.0 */

#ifndef _WCD9320_CLSH_H_
#define _WCD9320_CLSH_H_
#include <sound/soc.h>

enum wcd9320_clsh_event {
	WCD_CLSH_EVENT_PRE_DAC = 1,
	WCD_CLSH_EVENT_POST_PA,
};

/*
 * Basic states for Class H state machine.
 * represented as a bit mask within a u8 data type
 * bit 0: EAR mode
 * bit 1: HPH Left mode
 * bit 2: HPH Right mode
 * bit 3: Lineout mode
 */
#define	WCD_CLSH_STATE_IDLE	0
#define	WCD_CLSH_STATE_EAR	BIT(0)
#define	WCD_CLSH_STATE_HPHL	BIT(1)
#define	WCD_CLSH_STATE_HPHR	BIT(2)
#define	WCD_CLSH_STATE_LO	BIT(3)
#define WCD_CLSH_STATE_MAX	4
#define NUM_CLSH_STATES	BIT(WCD_CLSH_STATE_MAX)

struct wcd9320_clsh_ctrl;

extern struct wcd9320_clsh_ctrl *wcd9320_clsh_ctrl_alloc(
				struct snd_soc_component *component,
				int version);
extern void wcd9320_clsh_ctrl_free(struct wcd9320_clsh_ctrl *ctrl);
extern int wcd9320_clsh_ctrl_get_state(struct wcd9320_clsh_ctrl *ctrl);
extern int wcd9320_clsh_ctrl_set_state(struct wcd9320_clsh_ctrl *ctrl,
				   enum wcd9320_clsh_event event,
				   int state);

#endif /* _WCD9320_CLSH_H_ */
