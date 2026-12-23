// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

/*
 * Calibration of the vendor for a pair of devices, as its ACDB gives it:
 * acdb/voice_<rx acdb id>_<tx acdb id>.bin starts with this header, the
 * offsets of the sections count from the start of the file
 */
struct q6voice_cal_section {
	__le32 offset;
	__le32 size;
};

struct q6voice_cal_hdr {
	__le32 tx_topology;
	__le32 rx_topology;
	struct q6voice_cal_section dev_cfg;
	struct q6voice_cal_section vocproc;
	struct q6voice_cal_section vocproc_col;
	struct q6voice_cal_section volume;
	struct q6voice_cal_section volume_col;
} __packed;

/* The DSP finds the blocks through a table: no next table, one block */
struct q6voice_cal_table {
	u64 next_table_address;
	u32 next_table_size;
	u64 block_address;
	u32 block_size;
} __packed;

#define Q6VOICE_CAL_PAGE	SZ_4K

struct q6voice_cal {
	struct device *dev;
	void *buf;
	dma_addr_t phys;
	size_t size;
	u32 mem_handle;

	u32 tx_topology, rx_topology;
	/* Device config, vocproc and volume tables, as placed in buf */
	u32 offset[3], length[3];
	u8 column_info[2][Q6CVP_MAX_COLUMN_INFO];
	size_t column_size[2];
	/* Tables the CVP took */
	unsigned long registered;
};

/*
 * Memory the packets of a call of the AP go through: a page with the table
 * of the DSP, then a page for the packets to decode and one for the encoded
 */
#define Q6VOICE_OOB_SIZE	SZ_4K

struct q6voice_oob {
	void *buf;
	dma_addr_t phys;
	u32 mem_handle;
};

/* A packet in the memory of the exchange */
struct q6voice_oob_pkt {
	__le32 timestamp;
	__le32 media_type;
	__le32 size;
	u8 data[];
} __packed;

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	struct q6voice_cal *cal;
	struct q6voice_oob oob;
	/* The stream sends the call to the pseudo port, see q6voice_set_record() */
	bool recording;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
	/* Microphone of the calls muted, for the running and the next ones */
	bool tx_mute;
	/* Calls recorded, the running and the next ones */
	bool record;
	/* ACDB ids of the devices of the calls, 0 when without calibration */
	unsigned int acdb_id[2];
	/* Restarts the running calls with the ids, once both came */
	struct delayed_work acdb_work;

	/* Takes and gives the PCM of the calls of the AP */
	const struct q6voice_voip_ops *voip_ops;
	void *voip_priv;
	/* Media and network of the calls of the AP: narrow or wide band */
	u32 voip_media, voip_network;
};

static void q6voice_acdb_work(struct work_struct *work);

static bool q6voice_cal_section_valid(const struct firmware *fw,
				      const struct q6voice_cal_section *s,
				      size_t max)
{
	u32 offset = le32_to_cpu(s->offset), size = le32_to_cpu(s->size);

	return size && size <= max && offset <= fw->size &&
	       size <= fw->size - offset;
}

static void q6voice_cal_free(struct q6voice_cal *cal)
{
	dma_free_coherent(cal->dev, cal->size, cal->buf, cal->phys);
	kfree(cal);
}

/*
 * Loads the calibration of the devices of the call, and maps it to the DSP
 * through the MVM. Gives NULL when there is none: the call then runs with
 * the default topologies.
 */
static struct q6voice_cal *q6voice_cal_load(struct q6voice_path *p,
					    struct q6voice_session *mvm)
{
	struct device *dev = p->v->dev;
	unsigned int rx_id = READ_ONCE(p->v->acdb_id[0]);
	unsigned int tx_id = READ_ONCE(p->v->acdb_id[1]);
	const struct q6voice_cal_section *data[3], *cols[2];
	const struct q6voice_cal_hdr *hdr;
	const struct firmware *fw;
	struct q6voice_cal_table *table;
	struct q6voice_cal *cal;
	char name[32];
	size_t size;
	int i, ret;

	if (!rx_id || !tx_id)
		return NULL;

	snprintf(name, sizeof(name), "acdb/voice_%u_%u.bin", rx_id, tx_id);
	if (firmware_request_nowarn(&fw, name, dev)) {
		dev_info(dev, "No calibration in %s\n", name);
		return NULL;
	}

	hdr = (const void *)fw->data;
	if (fw->size < sizeof(*hdr))
		goto invalid;

	data[0] = &hdr->dev_cfg;
	data[1] = &hdr->vocproc;
	data[2] = &hdr->volume;
	cols[0] = &hdr->vocproc_col;
	cols[1] = &hdr->volume_col;

	size = Q6VOICE_CAL_PAGE;
	for (i = 0; i < ARRAY_SIZE(data); i++) {
		if (!q6voice_cal_section_valid(fw, data[i], SZ_1M))
			goto invalid;
		size += ALIGN(le32_to_cpu(data[i]->size), Q6VOICE_CAL_PAGE);
	}
	for (i = 0; i < ARRAY_SIZE(cols); i++)
		if (!q6voice_cal_section_valid(fw, cols[i], Q6CVP_MAX_COLUMN_INFO))
			goto invalid;

	cal = kzalloc(sizeof(*cal), GFP_KERNEL);
	if (!cal)
		goto err;

	/* The APR devices have no DMA of their own */
	cal->dev = dev;
	cal->size = size;
	cal->buf = dma_alloc_coherent(cal->dev, size, &cal->phys, GFP_KERNEL);
	if (!cal->buf) {
		kfree(cal);
		goto err;
	}

	cal->tx_topology = le32_to_cpu(hdr->tx_topology);
	cal->rx_topology = le32_to_cpu(hdr->rx_topology);

	/* The first page holds the table, the tables follow page by page */
	size = Q6VOICE_CAL_PAGE;
	for (i = 0; i < ARRAY_SIZE(data); i++) {
		cal->offset[i] = size;
		cal->length[i] = le32_to_cpu(data[i]->size);
		memcpy(cal->buf + size, fw->data + le32_to_cpu(data[i]->offset),
		       cal->length[i]);
		size += ALIGN(cal->length[i], Q6VOICE_CAL_PAGE);
	}
	for (i = 0; i < ARRAY_SIZE(cols); i++) {
		cal->column_size[i] = le32_to_cpu(cols[i]->size);
		memcpy(cal->column_info[i], fw->data + le32_to_cpu(cols[i]->offset),
		       cal->column_size[i]);
	}

	table = cal->buf;
	table->block_address = cal->phys + Q6VOICE_CAL_PAGE;
	table->block_size = cal->size - Q6VOICE_CAL_PAGE;

	ret = q6mvm_map_memory(mvm, cal->phys, sizeof(*table), &cal->mem_handle);
	if (ret) {
		dev_err(dev, "failed to map calibration: %d\n", ret);
		q6voice_cal_free(cal);
		goto err;
	}

	dev_dbg(dev, "calibration %s: topology tx %#x rx %#x\n", name,
		cal->tx_topology, cal->rx_topology);
	release_firmware(fw);
	return cal;

invalid:
	dev_err(dev, "invalid calibration in %s\n", name);
err:
	release_firmware(fw);
	return NULL;
}

static void q6voice_cal_register(struct q6voice_cal *cal,
				 struct q6voice_session *cvp)
{
	static const enum q6cvp_cal_type types[] = {
		Q6CVP_CAL_DEVICE_CONFIG, Q6CVP_CAL_VOCPROC, Q6CVP_CAL_VOLUME,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(types); i++) {
		ret = q6cvp_register_cal(cvp, types[i], cal->mem_handle,
					 cal->phys + cal->offset[i],
					 cal->length[i],
					 i ? cal->column_info[i - 1] : NULL,
					 i ? cal->column_size[i - 1] : 0);
		if (ret)
			dev_err(cvp->dev, "failed to register calibration %d: %d\n",
				types[i], ret);
		else
			__set_bit(i, &cal->registered);
	}

	dev_info(cvp->dev, "vocproc topology tx %#x rx %#x, calibration %#lx\n",
		 cal->tx_topology, cal->rx_topology, cal->registered);
}

/* Lets the DSP go of the calibration, and frees it */
static void q6voice_cal_release(struct q6voice_path_runtime *runtime)
{
	static const enum q6cvp_cal_type types[] = {
		Q6CVP_CAL_DEVICE_CONFIG, Q6CVP_CAL_VOCPROC, Q6CVP_CAL_VOLUME,
	};
	struct q6voice_session *cvp = runtime->sessions[Q6VOICE_SERVICE_CVP];
	struct q6voice_session *mvm = runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_cal *cal = runtime->cal;
	int i;

	if (!cal)
		return;

	for (i = ARRAY_SIZE(types) - 1; i >= 0; i--)
		if (cvp && test_bit(i, &cal->registered))
			q6cvp_deregister_cal(cvp, types[i]);

	if (q6mvm_unmap_memory(mvm, cal->mem_handle))
		dev_warn(mvm->dev, "failed to unmap calibration\n");

	q6voice_cal_free(cal);
	runtime->cal = NULL;
}

static void q6voice_voip_event(struct q6voice_session *cvs, u32 opcode,
			       void *priv)
{
	struct q6voice_path *p = priv;
	struct q6voice *v = p->v;
	struct q6voice_oob_pkt *pkt;
	void *buf = p->runtime->oob.buf;
	size_t max = Q6VOICE_OOB_SIZE - sizeof(*pkt);
	u32 size;

	switch (opcode) {
	case VSS_ISTREAM_EVT_OOB_NOTIFY_ENC_BUFFER_READY:
		pkt = buf + 2 * Q6VOICE_OOB_SIZE;
		size = le32_to_cpu(pkt->size);
		if (size <= max)
			v->voip_ops->capture(v->voip_priv, pkt->data, size);
		q6cvs_notify(cvs, VSS_ISTREAM_EVT_OOB_NOTIFY_ENC_BUFFER_CONSUMED);
		break;
	case VSS_ISTREAM_EVT_OOB_NOTIFY_DEC_BUFFER_REQUEST:
		pkt = buf + Q6VOICE_OOB_SIZE;
		pkt->timestamp = 0;
		pkt->media_type = cpu_to_le32(v->voip_media);
		size = v->voip_ops->playback(v->voip_priv, pkt->data, max);
		pkt->size = cpu_to_le32(size);
		q6cvs_notify(cvs, VSS_ISTREAM_EVT_OOB_NOTIFY_DEC_BUFFER_READY);
		break;
	}
}

/*
 * Sets up the stream of a call of the AP: the AP gives the PCM to send and
 * takes the PCM received, the DSP runs it through the vocproc
 */
static int q6voice_voip_setup(struct q6voice_path *p,
			      struct q6voice_session *mvm)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	struct q6voice_oob *oob = &runtime->oob;
	struct q6voice_cal_table *table;
	struct q6voice_session *cvs;
	struct device *dev = p->v->dev;
	int ret;

	if (!p->v->voip_ops)
		return -ENODEV;

	cvs = q6cvs_session_create(p->type, p->v->voip_media,
				   p->v->voip_network);
	if (IS_ERR(cvs))
		return PTR_ERR(cvs);
	runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;

	ret = q6mvm_attach_stream(mvm, cvs, true);
	if (ret) {
		dev_err(dev, "failed to attach stream: %d\n", ret);
		return ret;
	}

	oob->buf = dma_alloc_coherent(dev, 3 * Q6VOICE_OOB_SIZE, &oob->phys,
				      GFP_KERNEL);
	if (!oob->buf)
		return -ENOMEM;

	table = oob->buf;
	table->block_address = oob->phys + Q6VOICE_OOB_SIZE;
	table->block_size = 2 * Q6VOICE_OOB_SIZE;

	ret = q6mvm_map_memory(mvm, oob->phys, sizeof(*table), &oob->mem_handle);
	if (ret) {
		dev_err(dev, "failed to map packet memory: %d\n", ret);
		return ret;
	}

	ret = q6cvs_set_oob_exchange(cvs, oob->mem_handle,
				     oob->phys + 2 * Q6VOICE_OOB_SIZE,
				     oob->phys + Q6VOICE_OOB_SIZE,
				     Q6VOICE_OOB_SIZE);
	if (ret) {
		dev_err(dev, "failed to set up packet exchange: %d\n", ret);
		return ret;
	}

	cvs->event_priv = p;
	WRITE_ONCE(cvs->event, q6voice_voip_event);
	return 0;
}

static void q6voice_voip_teardown(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	struct q6voice_session *mvm = runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvs = runtime->sessions[Q6VOICE_SERVICE_CVS];
	struct q6voice_oob *oob = &runtime->oob;

	if (cvs) {
		WRITE_ONCE(cvs->event, NULL);
		if (mvm)
			q6mvm_attach_stream(mvm, cvs, false);
	}

	if (oob->mem_handle && mvm)
		q6mvm_unmap_memory(mvm, oob->mem_handle);
	oob->mem_handle = 0;

	if (cvs) {
		q6voice_session_release(cvs);
		runtime->sessions[Q6VOICE_SERVICE_CVS] = NULL;
	}

	if (oob->buf)
		dma_free_coherent(p->v->dev, 3 * Q6VOICE_OOB_SIZE, oob->buf,
				  oob->phys);
	oob->buf = NULL;
}

/*
 * Records the call of a running path or stops: the stream of the AP for its
 * own calls, a passive one on the stream of the modem for the others
 */
static int q6voice_path_record(struct q6voice_path *p, bool record)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	struct q6voice_session *cvs = runtime->sessions[Q6VOICE_SERVICE_CVS];
	int ret;

	if (record == runtime->recording)
		return 0;

	if (!cvs) {
		const char *name = q6mvm_get_session_name(p->type);

		if (!record)
			return 0;
		if (!name)
			return -EINVAL;

		cvs = q6cvs_passive_session_create(p->type, name);
		if (IS_ERR(cvs))
			return PTR_ERR(cvs);
		runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
	}

	ret = q6cvs_record(cvs, record);
	if (!ret)
		runtime->recording = record;

	return ret;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	if (p->type == Q6VOICE_PATH_VOIP &&
	    !p->runtime->sessions[Q6VOICE_SERVICE_CVS]) {
		ret = q6voice_voip_setup(p, mvm);
		if (ret) {
			dev_err(dev, "failed to set up the stream: %d\n", ret);
			q6voice_voip_teardown(p);
			return ret;
		}
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		struct q6voice_cal *cal = q6voice_cal_load(p, mvm);

		cvp = q6cvp_session_create(p->type,
					   q6afe_get_port_id(p->tx_port),
					   q6afe_get_port_id(p->rx_port),
					   cal ? cal->tx_topology : 0,
					   cal ? cal->rx_topology : 0);
		p->runtime->cal = cal;
		if (IS_ERR(cvp)) {
			q6voice_cal_release(p->runtime);
			return PTR_ERR(cvp);
		}
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;

		if (cal)
			q6voice_cal_register(cal, cvp);
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	if (p->type == Q6VOICE_PATH_VOIP) {
		ret = q6cvs_set_media_type(p->runtime->sessions[Q6VOICE_SERVICE_CVS],
					   p->v->voip_media);
		if (!ret)
			ret = q6mvm_set_network(mvm, p->v->voip_media,
						p->v->voip_network);
		if (ret) {
			dev_err(dev, "failed to set up the network: %d\n", ret);
			goto start_err;
		}
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	if (READ_ONCE(p->v->tx_mute) && q6cvp_set_tx_mute(cvp, true))
		dev_warn(dev, "failed to mute the microphone\n");

	if (READ_ONCE(p->v->record) && q6voice_path_record(p, true))
		dev_warn(dev, "failed to record the call\n");

	return ret;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	if (q6voice_path_record(p, false))
		dev_warn(dev, "failed to stop recording the call\n");
	p->runtime->recording = false;

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);

	/* The next start creates the vocproc for the devices of then */
	q6voice_cal_release(p->runtime);
	q6voice_session_release(cvp);
	p->runtime->sessions[Q6VOICE_SERVICE_CVP] = NULL;

	if (p->type == Q6VOICE_PATH_VOIP)
		q6voice_voip_teardown(p);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	q6voice_cal_release(runtime);
	if (p->type == Q6VOICE_PATH_VOIP)
		q6voice_voip_teardown(p);

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	cancel_delayed_work_sync(&v->acdb_work);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	INIT_DELAYED_WORK(&v->acdb_work, q6voice_acdb_work);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

/* Sets who takes and gives the PCM of the calls of the AP, once */
void q6voice_set_voip_ops(struct q6voice *v, const struct q6voice_voip_ops *ops,
			  void *priv)
{
	v->voip_priv = priv;
	v->voip_ops = ops;
}
EXPORT_SYMBOL_GPL(q6voice_set_voip_ops);

/*
 * Sets the rate of the PCM of the calls of the AP: 8 kHz for narrow band,
 * 16 kHz for wide band. Both directions share the session, so the rate
 * stays while one of them runs.
 */
int q6voice_set_voip_rate(struct q6voice *v, unsigned int rate)
{
	struct q6voice_path *p = &v->paths[Q6VOICE_PATH_VOIP];
	u32 media, network;
	int ret = 0;

	switch (rate) {
	case 8000:
		media = VSS_MEDIA_ID_PCM_NB;
		network = VSS_NETWORK_ID_VOIP_NB;
		break;
	case 16000:
		media = VSS_MEDIA_ID_PCM_WB;
		network = VSS_NETWORK_ID_VOIP_WB;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&p->lock);
	if (p->runtime && p->runtime->started) {
		if (media != v->voip_media)
			ret = -EBUSY;
	} else {
		v->voip_media = media;
		v->voip_network = network;
	}
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_voip_rate);

unsigned int q6voice_get_acdb_id(struct q6voice *v, bool capture)
{
	return READ_ONCE(v->acdb_id[capture]);
}
EXPORT_SYMBOL_GPL(q6voice_get_acdb_id);

/*
 * Sets the ACDB id of the device the calls take for capture or playback.
 * The calls that run move to the calibration of the new pair of devices.
 */
static void q6voice_acdb_work(struct work_struct *work)
{
	struct q6voice *v = container_of(to_delayed_work(work), struct q6voice,
					 acdb_work);
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			int err;

			q6voice_path_stop(p);
			err = q6voice_path_start(p);
			if (err)
				dev_err(v->dev, "failed to restart path %d: %d\n",
					path, err);
		}
		mutex_unlock(&p->lock);
	}
}

/*
 * The ids of both directions come one after the other: restart the running
 * calls on the calibration of the new pair once, a little later
 */
int q6voice_set_acdb_id(struct q6voice *v, bool capture, unsigned int id)
{
	WRITE_ONCE(v->acdb_id[capture], id);
	mod_delayed_work(system_wq, &v->acdb_work, msecs_to_jiffies(20));
	return 0;
}
EXPORT_SYMBOL_GPL(q6voice_set_acdb_id);

bool q6voice_get_tx_mute(struct q6voice *v)
{
	return READ_ONCE(v->tx_mute);
}
EXPORT_SYMBOL_GPL(q6voice_get_tx_mute);

int q6voice_set_tx_mute(struct q6voice *v, bool mute)
{
	enum q6voice_path_type path;
	int ret = 0;

	WRITE_ONCE(v->tx_mute, mute);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			int err = q6cvp_set_tx_mute(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
						    mute);
			if (err)
				ret = err;
		}
		mutex_unlock(&p->lock);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_tx_mute);

bool q6voice_get_record(struct q6voice *v)
{
	return READ_ONCE(v->record);
}
EXPORT_SYMBOL_GPL(q6voice_get_record);

/* Records the running calls and the next ones to the pseudo port, or stops */
int q6voice_set_record(struct q6voice *v, bool record)
{
	enum q6voice_path_type path;
	int ret = 0;

	WRITE_ONCE(v->record, record);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			int err = q6voice_path_record(p, record);

			if (err) {
				dev_err(v->dev, "failed to %s recording path %d: %d\n",
					record ? "start" : "stop", path, err);
				ret = err;
			}
		}
		mutex_unlock(&p->lock);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_record);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");
