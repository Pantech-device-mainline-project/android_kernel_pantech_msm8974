/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include <linux/types.h>
#include "q6voice.h"

#define Q6CVP_MAX_COLUMN_INFO	324

enum q6cvp_cal_type {
	Q6CVP_CAL_DEVICE_CONFIG,
	Q6CVP_CAL_VOCPROC,
	Q6CVP_CAL_VOLUME,
};

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology, u32 rx_topology);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);
int q6cvp_set_tx_mute(struct q6voice_session *cvp, bool mute);
int q6cvp_register_cal(struct q6voice_session *cvp, enum q6cvp_cal_type type,
		       u32 mem_handle, dma_addr_t addr, u32 size,
		       const void *column_info, size_t column_size);
int q6cvp_deregister_cal(struct q6voice_session *cvp, enum q6cvp_cal_type type);

#endif /*_Q6_CVP_H */
