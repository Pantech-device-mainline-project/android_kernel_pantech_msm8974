/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE		= 0,
	Q6VOICE_PATH_VOIP		= 1,
	Q6VOICE_PATH_VOLTE		= 2,
	Q6VOICE_PATH_VOICE2		= 3,
	Q6VOICE_PATH_QCHAT		= 4,
	Q6VOICE_PATH_VOWLAN		= 5,
	Q6VOICE_PATH_VOICEMMODE1	= 6,
	Q6VOICE_PATH_VOICEMMODE2	= 7,
	Q6VOICE_PATH_COUNT
};

struct q6voice;

/*
 * The DSP calls these each 20ms of a call of the AP, from the work of the
 * APR: capture takes a packet of the microphone, playback fills one to play
 * and gives its size, 0 when none is there
 */
struct q6voice_voip_ops {
	void (*capture)(void *priv, const void *data, size_t size);
	size_t (*playback)(void *priv, void *data, size_t max);
};

void q6voice_set_voip_ops(struct q6voice *v, const struct q6voice_voip_ops *ops,
			  void *priv);
int q6voice_set_voip_rate(struct q6voice *v, unsigned int rate);

struct q6voice *q6voice_create(struct device *dev);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);

unsigned int q6voice_get_acdb_id(struct q6voice *v, bool capture);
int q6voice_set_acdb_id(struct q6voice *v, bool capture, unsigned int id);

bool q6voice_get_record(struct q6voice *v);
int q6voice_set_record(struct q6voice *v, bool record);

bool q6voice_get_tx_mute(struct q6voice *v);
int q6voice_set_tx_mute(struct q6voice *v, bool mute);

#endif /*_Q6_VOICE_H */
