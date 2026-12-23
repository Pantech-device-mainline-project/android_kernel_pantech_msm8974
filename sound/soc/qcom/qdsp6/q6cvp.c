// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/string.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvp.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF

#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B

#define VSS_IVOLUME_DIRECTION_TX			0
#define VSS_IVOLUME_MUTE_RAMP_MS			20

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology, u32 rx_topology)
{
	/* Zeroed: the optional session name stays empty */
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;

	/* Without a calibration, the topologies run with their defaults */
	cmd.tx_topology_id = tx_topology ?: VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
	cmd.rx_topology_id = rx_topology ?: VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;
	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

/* Mutes or unmutes the microphone of the call */
int q6cvp_set_tx_mute(struct q6voice_session *cvp, bool mute)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = VSS_IVOLUME_DIRECTION_TX;
	cmd.mute_flag = mute;
	cmd.ramp_duration_ms = VSS_IVOLUME_MUTE_RAMP_MS;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_tx_mute);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

#define VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG		0x00011371
#define VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG	0x00011372
#define VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011373
#define VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA	0x00011276
#define VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA	0x00011374
#define VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA	0x00011375

struct vss_ivocproc_cmd_register_device_config_cmd {
	struct apr_hdr hdr;

	u32 mem_handle;
	u64 mem_address;
	u32 mem_size;
} __packed;

struct vss_ivocproc_cmd_register_calibration_data_cmd {
	struct apr_hdr hdr;

	u32 cal_mem_handle;
	u64 cal_mem_address;
	u32 cal_mem_size;
	/* Columns the calibration table is looked up by */
	u8 column_info[Q6CVP_MAX_COLUMN_INFO];
} __packed;

/*
 * Registers a table of the calibration of the vocproc, or of its volume
 * steps, in memory the MVM mapped
 */
int q6cvp_register_cal(struct q6voice_session *cvp, enum q6cvp_cal_type type,
		       u32 mem_handle, dma_addr_t addr, u32 size,
		       const void *column_info, size_t column_size)
{
	struct vss_ivocproc_cmd_register_calibration_data_cmd cmd = { };
	struct vss_ivocproc_cmd_register_device_config_cmd *dev_cmd = (void *)&cmd;

	if (type == Q6CVP_CAL_DEVICE_CONFIG) {
		dev_cmd->hdr.pkt_size = sizeof(*dev_cmd);
		dev_cmd->hdr.opcode = VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG;
		dev_cmd->mem_handle = mem_handle;
		dev_cmd->mem_address = addr;
		dev_cmd->mem_size = size;
		return q6voice_common_send(cvp, &dev_cmd->hdr);
	}

	if (column_size > sizeof(cmd.column_info))
		return -EINVAL;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = type == Q6CVP_CAL_VOLUME ?
			 VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA :
			 VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2;
	cmd.cal_mem_handle = mem_handle;
	cmd.cal_mem_address = addr;
	cmd.cal_mem_size = size;
	memcpy(cmd.column_info, column_info, column_size);

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_register_cal);

int q6cvp_deregister_cal(struct q6voice_session *cvp, enum q6cvp_cal_type type)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	switch (type) {
	case Q6CVP_CAL_DEVICE_CONFIG:
		cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG;
		break;
	case Q6CVP_CAL_VOLUME:
		cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA;
		break;
	default:
		cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA;
		break;
	}

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_deregister_cal);

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL v2");
