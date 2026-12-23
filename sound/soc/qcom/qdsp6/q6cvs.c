// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/string.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_FULL_CONTROL_SESSION	0x000110F7
#define VSS_ISTREAM_CMD_SET_MEDIA_TYPE			0x00011186
#define VSS_ISTREAM_CMD_SET_PACKET_EXCHANGE_MODE	0x0001136A
#define VSS_ISTREAM_CMD_SET_OOB_PACKET_EXCHANGE_CONFIG	0x0001136B

#define VSS_ISTREAM_DIRECTION_RX_TX			2
#define VSS_ISTREAM_PACKET_EXCHANGE_MODE_OUT_OF_BAND	1

struct vss_istream_cmd_create_full_control_session_cmd {
	struct apr_hdr hdr;

	u16 direction;
	u32 enc_media_type;
	u32 dec_media_type;
	u32 network_id;
	char name[20];
} __packed;

/*
 * Creates a stream the AP feeds itself, instead of the one of the modem:
 * the packets go through memory both sides map
 */
struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path,
					     u32 media_type, u32 network_id)
{
	struct vss_istream_cmd_create_full_control_session_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_FULL_CONTROL_SESSION;
	cmd.direction = VSS_ISTREAM_DIRECTION_RX_TX;
	cmd.enc_media_type = media_type;
	cmd.dec_media_type = media_type;
	cmd.network_id = network_id;
	strscpy(cmd.name, "default q6 voice", sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

struct vss_istream_cmd_set_media_type_cmd {
	struct apr_hdr hdr;

	u32 rx_media_id;
	u32 tx_media_id;
} __packed;

int q6cvs_set_media_type(struct q6voice_session *cvs, u32 media_type)
{
	struct vss_istream_cmd_set_media_type_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_SET_MEDIA_TYPE;
	cmd.rx_media_id = media_type;
	cmd.tx_media_id = media_type;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_media_type);

struct vss_istream_cmd_set_packet_exchange_mode_cmd {
	struct apr_hdr hdr;

	u32 mode;
} __packed;

struct vss_istream_cmd_set_oob_packet_exchange_config_cmd {
	struct apr_hdr hdr;

	u32 mem_handle;
	u64 enc_buf_addr;
	u32 enc_buf_size;
	u64 dec_buf_addr;
	u32 dec_buf_size;
} __packed;

/* Has the packets go through the buffers at @enc and @dec */
int q6cvs_set_oob_exchange(struct q6voice_session *cvs, u32 mem_handle,
			   dma_addr_t enc, dma_addr_t dec, u32 size)
{
	struct vss_istream_cmd_set_packet_exchange_mode_cmd mode;
	struct vss_istream_cmd_set_oob_packet_exchange_config_cmd cmd;
	int ret;

	mode.hdr.pkt_size = sizeof(mode);
	mode.hdr.opcode = VSS_ISTREAM_CMD_SET_PACKET_EXCHANGE_MODE;
	mode.mode = VSS_ISTREAM_PACKET_EXCHANGE_MODE_OUT_OF_BAND;

	ret = q6voice_common_send(cvs, &mode.hdr);
	if (ret)
		return ret;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_SET_OOB_PACKET_EXCHANGE_CONFIG;
	cmd.mem_handle = mem_handle;
	cmd.enc_buf_addr = enc;
	cmd.enc_buf_size = size;
	cmd.dec_buf_addr = dec;
	cmd.dec_buf_size = size;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_oob_exchange);

/* Tells the DSP the AP took the packet it encoded, or wrote one to decode */
int q6cvs_notify(struct q6voice_session *cvs, u32 opcode)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = opcode;

	return q6voice_common_send_nowait(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_notify);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL v2");
