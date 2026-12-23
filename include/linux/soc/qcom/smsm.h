/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __QCOM_SMSM_H__
#define __QCOM_SMSM_H__

#include <linux/errno.h>

#if IS_ENABLED(CONFIG_QCOM_SMSM)
int qcom_smsm_reset_remote_state(int irq);
#else
static inline int qcom_smsm_reset_remote_state(int irq)
{
	return -ENODEV;
}
#endif

#endif
