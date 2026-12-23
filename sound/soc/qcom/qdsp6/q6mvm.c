// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/soc/qcom/apr.h>
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x000110FF
#define VSS_IMVM_CMD_CREATE_FULL_CONTROL_SESSION	0x000110FE

struct vss_imvm_cmd_create_control_session_cmd {
	struct apr_hdr hdr;

	/* A variable-sized stream name. */
	char name[20];
} __packed;

#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL		0x00011327

/* This command is required to let MVM know who is in control of session. */
struct vss_imvm_cmd_set_policy_dual_control_cmd {
	struct apr_hdr hdr;

	/* Set to TRUE to enable modem state machine control */
	bool enable;
} __packed;

#define VSS_IMVM_CMD_ATTACH_VOCPROC			0x0001123E
#define VSS_IMVM_CMD_DETACH_VOCPROC			0x0001123F

/*
 * Attach/detach a vocproc to the MVM.
 * The MVM will symmetrically connect/disconnect this vocproc
 * to/from all the streams currently attached to it.
 */
struct vss_imvm_cmd_attach_vocproc_cmd {
	struct apr_hdr hdr;

	/* Handle of vocproc being attached. */
	u16 handle;
} __packed;

#define VSS_IMVM_CMD_START_VOICE			0x00011190
#define VSS_IMVM_CMD_STOP_VOICE				0x00011192

static inline const char *q6mvm_session_name(enum q6voice_path_type path)
{
	switch (path) {
	case Q6VOICE_PATH_VOICE:
		return "default modem voice";
	case Q6VOICE_PATH_VOIP:
		return "default voip";
	case Q6VOICE_PATH_VOLTE:
		/* The name the modem gives its VoLTE session, not the VSID */
		return "default volte voice";
	case Q6VOICE_PATH_VOICE2:
		return "10DC1000";
	case Q6VOICE_PATH_QCHAT:
		return "10803000";
	case Q6VOICE_PATH_VOWLAN:
		return "10002000";
	case Q6VOICE_PATH_VOICEMMODE1:
		return "11C05000";
	case Q6VOICE_PATH_VOICEMMODE2:
		return "11DC5000";
	default:
		return NULL;
	}
}

static int q6mvm_set_dual_control(struct q6voice_session *mvm)
{
	struct vss_imvm_cmd_set_policy_dual_control_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL;

	cmd.enable = true;

	return q6voice_common_send(mvm, &cmd.hdr);
}

/* The streams of the modem go by the name of its sessions */
const char *q6mvm_get_session_name(enum q6voice_path_type path)
{
	return q6mvm_session_name(path);
}
EXPORT_SYMBOL_GPL(q6mvm_get_session_name);

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path)
{
	struct vss_imvm_cmd_create_control_session_cmd cmd = { };
	struct q6voice_session *mvm;
	const char *session_name;
	int ret;

	cmd.hdr.pkt_size = sizeof(cmd);
	/* The AP runs the calls of its own apps, the modem the others */
	cmd.hdr.opcode = path == Q6VOICE_PATH_VOIP ?
			 VSS_IMVM_CMD_CREATE_FULL_CONTROL_SESSION :
			 VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6mvm_session_name(path);
	if (session_name)
		strscpy(cmd.name, session_name, sizeof(cmd.name));

	mvm = q6voice_session_create(Q6VOICE_SERVICE_MVM, path, &cmd.hdr);
	if (IS_ERR(mvm))
		return mvm;

	/* The modem has no part in the calls of the AP */
	if (path == Q6VOICE_PATH_VOIP)
		return mvm;

	ret = q6mvm_set_dual_control(mvm);
	if (ret) {
		dev_err(mvm->dev, "failed to set dual control: %d\n", ret);
		q6voice_session_release(mvm);
		return ERR_PTR(ret);
	}

	return mvm;
}
EXPORT_SYMBOL_GPL(q6mvm_session_create);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state)
{
	struct vss_imvm_cmd_attach_vocproc_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = state ? VSS_IMVM_CMD_ATTACH_VOCPROC : VSS_IMVM_CMD_DETACH_VOCPROC;

	cmd.handle = cvp->handle;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_attach);

int q6mvm_start(struct q6voice_session *mvm, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IMVM_CMD_START_VOICE : VSS_IMVM_CMD_STOP_VOICE;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_start);

#define VSS_IMVM_CMD_ATTACH_STREAM			0x0001123C
#define VSS_IMVM_CMD_DETACH_STREAM			0x0001123D

int q6mvm_attach_stream(struct q6voice_session *mvm,
			struct q6voice_session *cvs, bool state)
{
	struct vss_imvm_cmd_attach_vocproc_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = state ? VSS_IMVM_CMD_ATTACH_STREAM : VSS_IMVM_CMD_DETACH_STREAM;
	cmd.handle = cvs->handle;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_attach_stream);

#define VSS_IMVM_CMD_SET_CAL_NETWORK			0x0001137A
#define VSS_IMVM_CMD_SET_CAL_MEDIA_TYPE			0x0001137B
#define VSS_ICOMMON_CMD_SET_NETWORK			0x0001119C
#define VSS_ICOMMON_CMD_SET_VOICE_TIMING		0x000111E0
#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

struct q6mvm_u32_cmd {
	struct apr_hdr hdr;

	u32 value;
} __packed;

static int q6mvm_send_u32(struct q6voice_session *mvm, u32 opcode, u32 value)
{
	struct q6mvm_u32_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = opcode;
	cmd.value = value;

	return q6voice_common_send(mvm, &cmd.hdr);
}

struct vss_icommon_cmd_set_voice_timing_cmd {
	struct apr_hdr hdr;

	u16 mode;
	u16 enc_offset;
	u16 dec_req_offset;
	u16 dec_offset;
} __packed;

/*
 * Sets up the network and the timing of a call the AP feeds: the DSP then
 * asks for and hands over one packet each 20ms
 */
int q6mvm_set_network(struct q6voice_session *mvm, u32 media_type,
		      u32 network_id)
{
	struct vss_icommon_cmd_set_voice_timing_cmd timing;
	int ret;

	ret = q6mvm_send_u32(mvm, VSS_IMVM_CMD_SET_CAL_NETWORK,
			     VSS_ICOMMON_CAL_NETWORK_ID_NONE);
	if (ret)
		return ret;

	ret = q6mvm_send_u32(mvm, VSS_IMVM_CMD_SET_CAL_MEDIA_TYPE, media_type);
	if (ret)
		return ret;

	ret = q6mvm_send_u32(mvm, VSS_ICOMMON_CMD_SET_NETWORK, network_id);
	if (ret)
		return ret;

	/* The offsets in microseconds of the vendor, in the 20ms of a packet */
	timing.hdr.pkt_size = sizeof(timing);
	timing.hdr.opcode = VSS_ICOMMON_CMD_SET_VOICE_TIMING;
	timing.mode = 0;
	timing.enc_offset = 8000;
	timing.dec_req_offset = 3300;
	timing.dec_offset = 8300;

	return q6voice_common_send(mvm, &timing.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_set_network);

struct vss_imemory_cmd_map_physical_cmd {
	struct apr_hdr hdr;

	/* Table of the memory blocks */
	u64 table_address;
	u32 table_size;

	bool is_cached;
	u16 cache_line_size;
	u32 access_mask;
	u32 page_align;
	u8 min_data_width;
	u8 max_data_width;
} __packed;

struct vss_imemory_cmd_unmap_cmd {
	struct apr_hdr hdr;

	u32 mem_handle;
} __packed;

/*
 * Maps the memory blocks the table at @table lists, for the calibration of
 * the voice processing, and gives back the handle the DSP knows them by
 */
int q6mvm_map_memory(struct q6voice_session *mvm, dma_addr_t table,
		     u32 table_size, u32 *mem_handle)
{
	struct vss_imemory_cmd_map_physical_cmd cmd = { };
	int ret;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMEMORY_CMD_MAP_PHYSICAL;

	cmd.table_address = table;
	cmd.table_size = table_size;
	cmd.is_cached = true;
	cmd.cache_line_size = 128;
	cmd.access_mask = 3;
	cmd.page_align = 4096;
	cmd.min_data_width = 8;
	cmd.max_data_width = 64;

	mvm->mem_handle = 0;
	ret = q6voice_common_send(mvm, &cmd.hdr);
	if (ret)
		return ret;
	if (!mvm->mem_handle)
		return -EIO;

	*mem_handle = mvm->mem_handle;
	return 0;
}
EXPORT_SYMBOL_GPL(q6mvm_map_memory);

int q6mvm_unmap_memory(struct q6voice_session *mvm, u32 mem_handle)
{
	struct vss_imemory_cmd_unmap_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMEMORY_CMD_UNMAP;
	cmd.mem_handle = mem_handle;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_unmap_memory);

static int q6mvm_probe(struct apr_device *adev)
{
	int ret;

	ret = q6voice_common_probe(adev, Q6VOICE_SERVICE_MVM);
	if (ret)
		return ret;

	return of_platform_populate(adev->dev.of_node, NULL, NULL, &adev->dev);
}

static void q6mvm_remove(struct apr_device *adev)
{
	of_platform_depopulate(&adev->dev);
	q6voice_common_remove(adev);
}

static const struct of_device_id q6mvm_device_id[]  = {
	{ .compatible = "qcom,q6mvm" },
	{},
};
MODULE_DEVICE_TABLE(of, q6mvm_device_id);

static struct apr_driver qcom_q6mvm_driver = {
	.probe = q6mvm_probe,
	.remove = q6mvm_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6mvm",
		.of_match_table = of_match_ptr(q6mvm_device_id),
	},
};

module_apr_driver(qcom_q6mvm_driver);
MODULE_DESCRIPTION("Q6 Multimode Voice Manager");
MODULE_LICENSE("GPL v2");
