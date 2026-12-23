/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_MVM_H
#define _Q6_MVM_H

#include <linux/types.h>
#include "q6voice.h"

struct q6voice_session;

const char *q6mvm_get_session_name(enum q6voice_path_type path);
struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state);
int q6mvm_start(struct q6voice_session *mvm, bool state);
int q6mvm_map_memory(struct q6voice_session *mvm, dma_addr_t table,
		     u32 table_size, u32 *mem_handle);
int q6mvm_unmap_memory(struct q6voice_session *mvm, u32 mem_handle);
int q6mvm_attach_stream(struct q6voice_session *mvm,
			struct q6voice_session *cvs, bool state);
int q6mvm_set_network(struct q6voice_session *mvm, u32 media_type,
		      u32 network_id);

#endif /*_Q6_MVM_H */
