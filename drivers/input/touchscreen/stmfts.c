// SPDX-License-Identifier: GPL-2.0
// STMicroelectronics FTS Touchscreen device driver
//
// Copyright (c) 2017 Samsung Electronics Co., Ltd.
// Copyright (c) 2017 Andi Shyti <andi@etezian.org>

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>

/* I2C commands */
#define STMFTS_READ_INFO			0x80
#define STMFTS_READ_STATUS			0x84
#define STMFTS_READ_ONE_EVENT			0x85
#define STMFTS_READ_ALL_EVENT			0x86
#define STMFTS_LATEST_EVENT			0x87
#define STMFTS_SLEEP_IN				0x90
#define STMFTS_SLEEP_OUT			0x91
#define STMFTS_MS_MT_SENSE_OFF			0x92
#define STMFTS_MS_MT_SENSE_ON			0x93
#define STMFTS_SS_HOVER_SENSE_OFF		0x94
#define STMFTS_SS_HOVER_SENSE_ON		0x95
#define STMFTS_MS_KEY_SENSE_OFF			0x9a
#define STMFTS_MS_KEY_SENSE_ON			0x9b
#define STMFTS_SYSTEM_RESET			0xa0
#define STMFTS_CLEAR_EVENT_STACK		0xa1
#define STMFTS_FULL_FORCE_CALIBRATION		0xa2
#define STMFTS_MS_CX_TUNING			0xa3
#define STMFTS_SS_CX_TUNING			0xa4

/* events */
#define STMFTS_EV_NO_EVENT			0x00
#define STMFTS_EV_MULTI_TOUCH_DETECTED		0x02
#define STMFTS_EV_MULTI_TOUCH_ENTER		0x03
#define STMFTS_EV_MULTI_TOUCH_LEAVE		0x04
#define STMFTS_EV_MULTI_TOUCH_MOTION		0x05
#define STMFTS_EV_HOVER_ENTER			0x07
#define STMFTS_EV_HOVER_LEAVE			0x08
#define STMFTS_EV_HOVER_MOTION			0x09
#define STMFTS_EV_KEY_STATUS			0x0e
#define STMFTS_EV_ERROR				0x0f
#define STMFTS_EV_CONTROLLER_READY		0x10
#define STMFTS_EV_SLEEP_OUT_CONTROLLER_READY	0x11
#define STMFTS_EV_STATUS			0x16
#define STMFTS_EV_DEBUG				0xdb

/* multi touch related event masks */
#define STMFTS_MASK_EVENT_ID			0x0f
#define STMFTS_MASK_TOUCH_ID			0xf0
#define STMFTS_MASK_LEFT_EVENT			0x0f
#define STMFTS_MASK_X_MSB			0x0f
#define STMFTS_MASK_Y_LSB			0xf0

/* key related event masks */
#define STMFTS_MASK_KEY_NO_TOUCH		0x00
#define STMFTS_MASK_KEY_MENU			0x01
#define STMFTS_MASK_KEY_BACK			0x02

/* Register access of the older firmware, as on the Pantech ef63 */
#define STMFTS_LEGACY_REG_WRITE			0xb6
#define STMFTS_LEGACY_REG_INT			0x1c
#define STMFTS_LEGACY_REG_RESET			0x23
#define STMFTS_LEGACY_INT_ENABLE		0x41
#define STMFTS_LEGACY_INT_DISABLE		0x00

/*
 * The touch modes of the older firmware, as the Pantech driver set them:
 * glove (high sensitivity) is a command, the pen a few of the tuning
 * registers, written with sensing off.
 */
#define STMFTS_LEGACY_GLOVE_OFF			0x9e
#define STMFTS_LEGACY_GLOVE_ON			0x9f
#define STMFTS_LEGACY_TUNE_WRITE		0xb0
#define STMFTS_LEGACY_TUNE_STYLUS		0xa0
#define STMFTS_LEGACY_TUNE_FINGER_THRES		0x62
#define STMFTS_LEGACY_TUNE_MOTION_TOL_X		0x86
#define STMFTS_LEGACY_TUNE_MOTION_TOL_Y		0x97

enum stmfts_touch_mode {
	STMFTS_MODE_FINGER,
	STMFTS_MODE_GLOVE,
	STMFTS_MODE_PEN,
	STMFTS_MODE_MAX,
};

#define STMFTS_EVENT_SIZE	8
#define STMFTS_STACK_DEPTH	32
#define STMFTS_DATA_MAX_SIZE	(STMFTS_EVENT_SIZE * STMFTS_STACK_DEPTH)
#define STMFTS_MAX_FINGERS	10
#define STMFTS_DEV_NAME		"stmfts"

/* how long the older firmware may stay quiet before it is asked for events */
#define STMFTS_LEGACY_WATCHDOG_MS	2000

static const struct regulator_bulk_data stmfts_supplies[] = {
	{ .supply = "vdd" },
	{ .supply = "avdd" },
};

struct stmfts_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct led_classdev led_cdev;
	struct mutex mutex;

	struct touchscreen_properties prop;

	struct regulator_bulk_data *supplies;

	/*
	 * Presence of ledvdd will be used also to check
	 * whether the LED is supported.
	 */
	struct regulator *ledvdd;

	u16 chip_id;
	u8 chip_ver;
	u16 fw_ver;
	u8 config_id;
	u8 config_ver;

	u8 data[STMFTS_DATA_MAX_SIZE];

	struct completion cmd_done;

	bool use_key;
	bool legacy;
	bool led_status;
	bool hover_enabled;
	enum stmfts_touch_mode touch_mode;
	bool running;
	/* set up and powered, not on the way there */
	bool powered;

	/*
	 * The older firmware resets itself when its supply sags, on a weak
	 * battery, and comes back with its interrupt off and sensing off
	 */
	struct work_struct recover_work;
	struct delayed_work watchdog_work;
	unsigned long last_irq;

	/*
	 * Android keeps the touchscreen open with the screen off: follow the
	 * panel to turn the controller off with it, as the vendor driver did
	 */
	struct drm_panel_follower panel_follower;
	struct work_struct panel_on_work;
	bool follows_panel;
	bool panel_off;
};

static int stmfts_brightness_set(struct led_classdev *led_cdev,
				 enum led_brightness value)
{
	struct stmfts_data *sdata = container_of(led_cdev,
					struct stmfts_data, led_cdev);
	int err;

	if (value != sdata->led_status && sdata->ledvdd) {
		if (!value) {
			regulator_disable(sdata->ledvdd);
		} else {
			err = regulator_enable(sdata->ledvdd);
			if (err) {
				dev_warn(&sdata->client->dev,
					 "failed to enable ledvdd regulator: %d\n",
					 err);
				return err;
			}
		}
		sdata->led_status = value;
	}

	return 0;
}

static enum led_brightness stmfts_brightness_get(struct led_classdev *led_cdev)
{
	struct stmfts_data *sdata = container_of(led_cdev,
						struct stmfts_data, led_cdev);

	return !!regulator_is_enabled(sdata->ledvdd);
}

/*
 * We can't simply use i2c_smbus_read_i2c_block_data because we
 * need to read 256 bytes, which exceeds the 255-byte SMBus block limit.
 */
static int stmfts_read_events(struct stmfts_data *sdata)
{
	u8 cmd = STMFTS_READ_ALL_EVENT;
	struct i2c_msg msgs[2] = {
		{
			.addr	= sdata->client->addr,
			.len	= 1,
			.buf	= &cmd,
		},
		{
			.addr	= sdata->client->addr,
			.flags	= I2C_M_RD,
			.len	= STMFTS_DATA_MAX_SIZE,
			.buf	= sdata->data,
		},
	};
	int ret;

	ret = i2c_transfer(sdata->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static void stmfts_report_contact_event(struct stmfts_data *sdata,
					const u8 event[])
{
	u8 slot_id = (event[0] & STMFTS_MASK_TOUCH_ID) >> 4;
	u16 x = event[1] | ((event[2] & STMFTS_MASK_X_MSB) << 8);
	u16 y = (event[2] >> 4) | (event[3] << 4);
	u8 maj = event[4];
	u8 min = event[5];
	u8 orientation = event[6];
	u8 area = event[7];

	input_mt_slot(sdata->input, slot_id);

	input_mt_report_slot_state(sdata->input, MT_TOOL_FINGER, true);
	input_report_abs(sdata->input, ABS_MT_POSITION_X, x);
	input_report_abs(sdata->input, ABS_MT_POSITION_Y, y);
	input_report_abs(sdata->input, ABS_MT_TOUCH_MAJOR, maj);
	input_report_abs(sdata->input, ABS_MT_TOUCH_MINOR, min);
	input_report_abs(sdata->input, ABS_MT_PRESSURE, area);
	input_report_abs(sdata->input, ABS_MT_ORIENTATION, orientation);

	input_mt_sync_frame(sdata->input);
	input_sync(sdata->input);
}

static void stmfts_report_contact_release(struct stmfts_data *sdata,
					  const u8 event[])
{
	u8 slot_id = (event[0] & STMFTS_MASK_TOUCH_ID) >> 4;

	input_mt_slot(sdata->input, slot_id);
	input_mt_report_slot_inactive(sdata->input);

	input_mt_sync_frame(sdata->input);
	input_sync(sdata->input);
}

static void stmfts_report_hover_event(struct stmfts_data *sdata,
				      const u8 event[])
{
	u16 x = (event[2] << 4) | (event[4] >> 4);
	u16 y = (event[3] << 4) | (event[4] & STMFTS_MASK_Y_LSB);
	u8 z = event[5];

	input_report_abs(sdata->input, ABS_X, x);
	input_report_abs(sdata->input, ABS_Y, y);
	input_report_abs(sdata->input, ABS_DISTANCE, z);

	input_sync(sdata->input);
}

static void stmfts_report_key_event(struct stmfts_data *sdata, const u8 event[])
{
	switch (event[2]) {
	case 0:
		input_report_key(sdata->input, KEY_BACK, 0);
		input_report_key(sdata->input, KEY_MENU, 0);
		break;

	case STMFTS_MASK_KEY_BACK:
		input_report_key(sdata->input, KEY_BACK, 1);
		break;

	case STMFTS_MASK_KEY_MENU:
		input_report_key(sdata->input, KEY_MENU, 1);
		break;

	default:
		dev_warn(&sdata->client->dev,
			 "unknown key event: %#02x\n", event[2]);
		break;
	}

	input_sync(sdata->input);
}

static void stmfts_parse_events(struct stmfts_data *sdata)
{
	int i;

	for (i = 0; i < STMFTS_STACK_DEPTH; i++) {
		u8 *event = &sdata->data[i * STMFTS_EVENT_SIZE];

		switch (event[0]) {
		case STMFTS_EV_CONTROLLER_READY:
			/*
			 * Configuring the older firmware polls for this with
			 * the interrupt off: here the controller reset itself
			 */
			if (sdata->legacy && sdata->running && sdata->powered)
				schedule_work(&sdata->recover_work);
			fallthrough;
		case STMFTS_EV_SLEEP_OUT_CONTROLLER_READY:
		case STMFTS_EV_STATUS:
			complete(&sdata->cmd_done);
			fallthrough;

		case STMFTS_EV_NO_EVENT:
		case STMFTS_EV_DEBUG:
			return;
		}

		switch (event[0] & STMFTS_MASK_EVENT_ID) {
		case STMFTS_EV_MULTI_TOUCH_ENTER:
		case STMFTS_EV_MULTI_TOUCH_MOTION:
			stmfts_report_contact_event(sdata, event);
			break;

		case STMFTS_EV_MULTI_TOUCH_LEAVE:
			stmfts_report_contact_release(sdata, event);
			break;

		case STMFTS_EV_HOVER_ENTER:
		case STMFTS_EV_HOVER_LEAVE:
		case STMFTS_EV_HOVER_MOTION:
			stmfts_report_hover_event(sdata, event);
			break;

		case STMFTS_EV_KEY_STATUS:
			stmfts_report_key_event(sdata, event);
			break;

		case STMFTS_EV_ERROR:
			dev_warn(&sdata->client->dev,
				 "error code: 0x%x%x%x%x%x%x",
				 event[6], event[5], event[4],
				 event[3], event[2], event[1]);
			break;

		default:
			dev_err(&sdata->client->dev,
				"unknown event %#02x\n", event[0]);
		}
	}
}

static irqreturn_t stmfts_irq_handler(int irq, void *dev)
{
	struct stmfts_data *sdata = dev;
	int err;

	guard(mutex)(&sdata->mutex);

	sdata->last_irq = jiffies;

	err = stmfts_read_events(sdata);
	if (unlikely(err))
		dev_err(&sdata->client->dev,
			"failed to read events: %d\n", err);
	else
		stmfts_parse_events(sdata);

	return IRQ_HANDLED;
}

/*
 * The older firmware takes its baseline when told to calibrate: do it with
 * sensing on, as the vendor driver does, or the baseline is off and it
 * reports contacts that are not there and never leave.
 */
static int stmfts_legacy_calibrate(struct stmfts_data *sdata)
{
	int err;

	err = i2c_smbus_write_byte(sdata->client, STMFTS_FULL_FORCE_CALIBRATION);
	if (err)
		return err;

	msleep(20);

	return i2c_smbus_write_byte(sdata->client, STMFTS_CLEAR_EVENT_STACK);
}

static int stmfts_legacy_write_tune(struct stmfts_data *sdata, u8 reg, u8 val)
{
	u8 buf[] = { STMFTS_LEGACY_TUNE_WRITE, 0x00, reg, val };
	int ret;

	ret = i2c_master_send(sdata->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

/*
 * The pen takes the stylus detection, a lower finger threshold, 200 against
 * 340, and tighter motion tolerances. The Pantech driver wrote either set as
 * it woke the controller, so the values for the fingers are its own too.
 * The gloves take a threshold of 280 on top of the glove mode.
 */
static int stmfts_legacy_set_tuning(struct stmfts_data *sdata)
{
	static const u8 tuning[STMFTS_MODE_MAX][5][2] = {
		[STMFTS_MODE_FINGER] = {
			{ STMFTS_LEGACY_TUNE_STYLUS, 0x00 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES, 0x54 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES + 1, 0x01 },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_X, 0x0c },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_Y, 0x12 },
		},
		[STMFTS_MODE_GLOVE] = {
			{ STMFTS_LEGACY_TUNE_STYLUS, 0x00 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES, 0x18 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES + 1, 0x01 },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_X, 0x0c },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_Y, 0x12 },
		},
		[STMFTS_MODE_PEN] = {
			{ STMFTS_LEGACY_TUNE_STYLUS, 0x03 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES, 0xc8 },
			{ STMFTS_LEGACY_TUNE_FINGER_THRES + 1, 0x00 },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_X, 0x08 },
			{ STMFTS_LEGACY_TUNE_MOTION_TOL_Y, 0x08 },
		},
	};
	const u8 (*tune)[2] = tuning[sdata->touch_mode];
	int err, i;

	for (i = 0; i < ARRAY_SIZE(tuning[0]); i++) {
		err = stmfts_legacy_write_tune(sdata, tune[i][0], tune[i][1]);
		if (err)
			return err;
	}

	return 0;
}

/* Turn sensing on as the touchscreen is in use, with the mutex held */
static int stmfts_sense_on(struct stmfts_data *sdata)
{
	struct device *dev = &sdata->client->dev;
	int err;

	/* the registers want the controller asleep */
	if (sdata->legacy) {
		err = i2c_smbus_write_byte(sdata->client, STMFTS_SLEEP_IN);
		if (err)
			return err;

		msleep(10);

		if (stmfts_legacy_set_tuning(sdata))
			dev_warn(dev, "failed to tune for the touch mode\n");
	}

	err = i2c_smbus_write_byte(sdata->client, STMFTS_SLEEP_OUT);
	if (err)
		return err;

	err = i2c_smbus_write_byte(sdata->client, STMFTS_MS_MT_SENSE_ON);
	if (err)
		return err;

	if (sdata->hover_enabled &&
	    i2c_smbus_write_byte(sdata->client, STMFTS_SS_HOVER_SENSE_ON))
		dev_warn(dev, "failed to enable hover\n");

	if (sdata->use_key &&
	    i2c_smbus_write_byte(sdata->client, STMFTS_MS_KEY_SENSE_ON))
		dev_warn(dev, "failed to enable touchkey\n");

	if (!sdata->legacy)
		return 0;

	if (i2c_smbus_write_byte(sdata->client,
				 sdata->touch_mode == STMFTS_MODE_GLOVE ?
					STMFTS_LEGACY_GLOVE_ON :
					STMFTS_LEGACY_GLOVE_OFF))
		dev_warn(dev, "failed to set the glove mode\n");

	return stmfts_legacy_calibrate(sdata);
}

/*
 * A controller that was off or reset forgets its contacts: it will not say
 * that they left, and numbers them anew when it is back. Let go of what is
 * still down, or it stays down for good.
 */
static void stmfts_release_contacts(struct stmfts_data *sdata)
{
	int i;

	for (i = 0; i < STMFTS_MAX_FINGERS; i++) {
		input_mt_slot(sdata->input, i);
		input_mt_report_slot_inactive(sdata->input);
	}
	input_mt_sync_frame(sdata->input);
	if (sdata->use_key) {
		input_report_key(sdata->input, KEY_BACK, 0);
		input_report_key(sdata->input, KEY_MENU, 0);
	}
	input_sync(sdata->input);
}

static int stmfts_configure(struct stmfts_data *sdata);
static int stmfts_power_on(struct stmfts_data *sdata);

static void stmfts_recover_work(struct work_struct *work)
{
	struct stmfts_data *sdata =
		container_of(work, struct stmfts_data, recover_work);
	struct device *dev = &sdata->client->dev;
	int err;

	if (!sdata->powered) {
		/* setting it up on a resume failed */
		dev_warn(dev, "controller is off, powering it on again\n");
		err = stmfts_power_on(sdata);
	} else {
		dev_warn(dev, "controller reset itself, setting it up again\n");

		scoped_guard(mutex, &sdata->mutex)
			stmfts_release_contacts(sdata);

		/* disables the interrupt, whose handler takes the mutex */
		err = stmfts_configure(sdata);
	}
	if (err) {
		dev_err(dev, "failed to set the controller up: %d\n", err);
		return;
	}

	guard(mutex)(&sdata->mutex);

	sdata->last_irq = jiffies;
	if (sdata->running) {
		err = stmfts_sense_on(sdata);
		if (err)
			dev_err(dev, "failed to sense again: %d\n", err);
	}
}

/*
 * The supply may sag too far for the controller to raise its interrupt at
 * all after resetting itself: when it has been quiet for a while, read an
 * event and look for the one it gives when it is up again.
 */
static void stmfts_watchdog_work(struct work_struct *work)
{
	struct stmfts_data *sdata = container_of(to_delayed_work(work),
						 struct stmfts_data,
						 watchdog_work);
	unsigned long quiet = msecs_to_jiffies(STMFTS_LEGACY_WATCHDOG_MS);
	u8 *event = sdata->data;
	int ret;

	scoped_guard(mutex, &sdata->mutex) {
		if (!sdata->running)
			return;

		if (!sdata->powered) {
			if (!sdata->panel_off)
				schedule_work(&sdata->recover_work);
		}
		else if (time_after(jiffies, sdata->last_irq + quiet)) {
			ret = i2c_smbus_read_i2c_block_data(sdata->client,
							    STMFTS_READ_ONE_EVENT,
							    STMFTS_EVENT_SIZE,
							    event);
			if (ret == STMFTS_EVENT_SIZE &&
			    event[0] != STMFTS_EV_NO_EVENT) {
				/* the rest of the stack is no event */
				memset(event + STMFTS_EVENT_SIZE, 0,
				       sizeof(sdata->data) - STMFTS_EVENT_SIZE);
				stmfts_parse_events(sdata);
			}
		}
	}

	schedule_delayed_work(&sdata->watchdog_work, quiet);
}

static void stmfts_watchdog_start(struct stmfts_data *sdata)
{
	if (!sdata->legacy || sdata->panel_off)
		return;

	sdata->last_irq = jiffies;
	schedule_delayed_work(&sdata->watchdog_work,
			      msecs_to_jiffies(STMFTS_LEGACY_WATCHDOG_MS));
}

static void stmfts_watchdog_stop(struct stmfts_data *sdata)
{
	if (!sdata->legacy)
		return;

	cancel_delayed_work_sync(&sdata->watchdog_work);
	cancel_work_sync(&sdata->recover_work);
}

static int stmfts_command(struct stmfts_data *sdata, const u8 cmd)
{
	int err;

	reinit_completion(&sdata->cmd_done);

	err = i2c_smbus_write_byte(sdata->client, cmd);
	if (err)
		return err;

	if (!wait_for_completion_timeout(&sdata->cmd_done,
					 msecs_to_jiffies(1000)))
		return -ETIMEDOUT;

	return 0;
}

static int stmfts_input_open(struct input_dev *dev)
{
	struct stmfts_data *sdata = input_get_drvdata(dev);
	int err;

	err = pm_runtime_resume_and_get(&sdata->client->dev);
	if (err)
		return err;

	/* the controller is off with the panel: sense when it comes on */
	if (!sdata->powered) {
		scoped_guard(mutex, &sdata->mutex)
			sdata->running = true;
		return 0;
	}

	/* with its touch mode, as it comes on */
	if (sdata->legacy) {
		scoped_guard(mutex, &sdata->mutex) {
			err = stmfts_sense_on(sdata);
			if (!err)
				sdata->running = true;
		}
		if (err) {
			pm_runtime_put_sync(&sdata->client->dev);
			return err;
		}

		stmfts_watchdog_start(sdata);
		return 0;
	}

	err = i2c_smbus_write_byte(sdata->client, STMFTS_MS_MT_SENSE_ON);
	if (err) {
		pm_runtime_put_sync(&sdata->client->dev);
		return err;
	}

	scoped_guard(mutex, &sdata->mutex) {
		sdata->running = true;

		if (sdata->hover_enabled) {
			err = i2c_smbus_write_byte(sdata->client,
						   STMFTS_SS_HOVER_SENSE_ON);
			if (err)
				dev_warn(&sdata->client->dev,
					 "failed to enable hover\n");
		}

		if (sdata->legacy && stmfts_legacy_calibrate(sdata))
			dev_warn(&sdata->client->dev, "failed to calibrate\n");
	}

	if (sdata->use_key) {
		err = i2c_smbus_write_byte(sdata->client,
					   STMFTS_MS_KEY_SENSE_ON);
		if (err)
			/* I can still use only the touch screen */
			dev_warn(&sdata->client->dev,
				 "failed to enable touchkey\n");
	}

	stmfts_watchdog_start(sdata);

	return 0;
}

static void stmfts_input_close(struct input_dev *dev)
{
	struct stmfts_data *sdata = input_get_drvdata(dev);
	int err;

	if (!sdata->powered) {
		scoped_guard(mutex, &sdata->mutex)
			sdata->running = false;
		stmfts_watchdog_stop(sdata);
		pm_runtime_put_sync(&sdata->client->dev);
		return;
	}

	err = i2c_smbus_write_byte(sdata->client, STMFTS_MS_MT_SENSE_OFF);
	if (err)
		dev_warn(&sdata->client->dev,
			 "failed to disable touchscreen: %d\n", err);

	scoped_guard(mutex, &sdata->mutex) {
		sdata->running = false;

		if (sdata->hover_enabled) {
			err = i2c_smbus_write_byte(sdata->client,
						   STMFTS_SS_HOVER_SENSE_OFF);
			if (err)
				dev_warn(&sdata->client->dev,
					 "failed to disable hover: %d\n", err);
		}
	}

	stmfts_watchdog_stop(sdata);

	if (sdata->use_key) {
		err = i2c_smbus_write_byte(sdata->client,
					   STMFTS_MS_KEY_SENSE_OFF);
		if (err)
			dev_warn(&sdata->client->dev,
				 "failed to disable touchkey: %d\n", err);
	}

	pm_runtime_put_sync(&sdata->client->dev);
}

static ssize_t stmfts_sysfs_chip_id(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", sdata->chip_id);
}

static ssize_t stmfts_sysfs_chip_version(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->chip_ver);
}

static ssize_t stmfts_sysfs_fw_ver(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->fw_ver);
}

static ssize_t stmfts_sysfs_config_id(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", sdata->config_id);
}

static ssize_t stmfts_sysfs_config_version(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->config_ver);
}

static ssize_t stmfts_sysfs_read_status(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);
	u8 status[4];
	int err;

	err = i2c_smbus_read_i2c_block_data(sdata->client, STMFTS_READ_STATUS,
					    sizeof(status), status);
	if (err < 0)
		return err;

	if (err != sizeof(status))
		return -EIO;

	return sysfs_emit(buf, "%#02x\n", status[0]);
}

static ssize_t stmfts_sysfs_hover_enable_read(struct device *dev,
					      struct device_attribute *attr,
					      char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->hover_enabled);
}

static ssize_t stmfts_sysfs_hover_enable_write(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t len)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);
	unsigned long value;
	bool hover;
	int err;

	if (kstrtoul(buf, 0, &value))
		return -EINVAL;

	hover = !!value;

	guard(mutex)(&sdata->mutex);

	if (hover != sdata->hover_enabled) {
		if (sdata->running) {
			err = i2c_smbus_write_byte(sdata->client,
						   value ? STMFTS_SS_HOVER_SENSE_ON :
							   STMFTS_SS_HOVER_SENSE_OFF);
			if (err)
				return err;
		}

		sdata->hover_enabled = hover;
	}

	return len;
}

/* 0 fingers, 1 glove (high sensitivity), 2 pen, kept over power cycles */
static ssize_t touch_mode_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->touch_mode);
}

static ssize_t touch_mode_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t len)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);
	unsigned int mode;
	int err;

	err = kstrtouint(buf, 0, &mode);
	if (err)
		return err;
	if (mode >= STMFTS_MODE_MAX)
		return -EINVAL;

	guard(mutex)(&sdata->mutex);

	if (mode == sdata->touch_mode)
		return len;

	sdata->touch_mode = mode;

	/* else on the next wake */
	if (!sdata->running || !sdata->powered)
		return len;

	err = stmfts_sense_on(sdata);
	if (err)
		return err;

	dev_info(dev, "touch mode %u\n", mode);

	return len;
}
static DEVICE_ATTR_RW(touch_mode);

static DEVICE_ATTR(chip_id, 0444, stmfts_sysfs_chip_id, NULL);
static DEVICE_ATTR(chip_version, 0444, stmfts_sysfs_chip_version, NULL);
static DEVICE_ATTR(fw_ver, 0444, stmfts_sysfs_fw_ver, NULL);
static DEVICE_ATTR(config_id, 0444, stmfts_sysfs_config_id, NULL);
static DEVICE_ATTR(config_version, 0444, stmfts_sysfs_config_version, NULL);
static DEVICE_ATTR(status, 0444, stmfts_sysfs_read_status, NULL);
static DEVICE_ATTR(hover_enable, 0644, stmfts_sysfs_hover_enable_read,
					stmfts_sysfs_hover_enable_write);

static struct attribute *stmfts_sysfs_attrs[] = {
	&dev_attr_chip_id.attr,
	&dev_attr_chip_version.attr,
	&dev_attr_fw_ver.attr,
	&dev_attr_config_id.attr,
	&dev_attr_config_version.attr,
	&dev_attr_status.attr,
	&dev_attr_hover_enable.attr,
	&dev_attr_touch_mode.attr,
	NULL
};

static umode_t stmfts_sysfs_is_visible(struct kobject *kobj,
				       struct attribute *attr, int n)
{
	struct stmfts_data *sdata = dev_get_drvdata(kobj_to_dev(kobj));

	/* the touch modes are those of the older firmware */
	if (attr == &dev_attr_touch_mode.attr && !sdata->legacy)
		return 0;

	return attr->mode;
}

static const struct attribute_group stmfts_sysfs_group = {
	.attrs = stmfts_sysfs_attrs,
	.is_visible = stmfts_sysfs_is_visible,
};
__ATTRIBUTE_GROUPS(stmfts_sysfs);

static int stmfts_read_system_info(struct stmfts_data *sdata)
{
	int err;
	u8 reg[8];

	err = i2c_smbus_read_i2c_block_data(sdata->client, STMFTS_READ_INFO,
					    sizeof(reg), reg);
	if (err < 0)
		return err;
	if (err != sizeof(reg))
		return -EIO;

	sdata->chip_id = be16_to_cpup((__be16 *)&reg[6]);
	sdata->chip_ver = reg[0];
	sdata->fw_ver = be16_to_cpup((__be16 *)&reg[2]);
	sdata->config_id = reg[4];
	sdata->config_ver = reg[5];

	return 0;
}

static void stmfts_reset(struct stmfts_data *sdata)
{
	gpiod_set_value_cansleep(sdata->reset_gpio, 1);
	msleep(20);

	gpiod_set_value_cansleep(sdata->reset_gpio, 0);
	msleep(50);
}

static int stmfts_legacy_write_reg(struct stmfts_data *sdata, u8 reg, u8 val)
{
	u8 buf[] = { STMFTS_LEGACY_REG_WRITE, 0x00, reg, val };
	int ret;

	ret = i2c_master_send(sdata->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

/*
 * The older firmware has no reset command, keeps its interrupt off after a
 * reset until told otherwise, and answers the commands with no event:
 * reset it through its registers and poll for it to come up.
 */
static int stmfts_legacy_configure(struct stmfts_data *sdata)
{
	struct device *dev = &sdata->client->dev;
	u8 event[STMFTS_EVENT_SIZE];
	int err, i;

	/* Keep the interrupt handler off the events polled for here */
	disable_irq(sdata->client->irq);

	err = stmfts_legacy_write_reg(sdata, STMFTS_LEGACY_REG_RESET, 0x01);
	if (err)
		goto out;

	msleep(10);

	for (i = 0; i < 50; i++) {
		err = i2c_smbus_read_i2c_block_data(sdata->client,
						    STMFTS_READ_ONE_EVENT,
						    sizeof(event), event);
		if (err == sizeof(event) &&
		    event[0] == STMFTS_EV_CONTROLLER_READY)
			break;
		msleep(10);
	}
	if (i == 50) {
		dev_err(dev, "controller not ready after reset\n");
		err = -ETIMEDOUT;
		goto out;
	}

	err = i2c_smbus_write_byte(sdata->client, STMFTS_SLEEP_OUT);
	if (err)
		goto out;

	msleep(20);

	/* calibrated once sensing is on, see stmfts_legacy_calibrate() */
	err = i2c_smbus_write_byte(sdata->client, STMFTS_CLEAR_EVENT_STACK);
	if (err)
		goto out;

	err = stmfts_legacy_write_reg(sdata, STMFTS_LEGACY_REG_INT,
				      STMFTS_LEGACY_INT_ENABLE);
out:
	enable_irq(sdata->client->irq);
	return err;
}

static int stmfts_configure(struct stmfts_data *sdata)
{
	int err;

	if (sdata->legacy)
		return stmfts_legacy_configure(sdata);

	err = stmfts_command(sdata, STMFTS_SYSTEM_RESET);
	if (err)
		return err;

	err = stmfts_command(sdata, STMFTS_SLEEP_OUT);
	if (err)
		return err;

	/* optional tuning */
	err = stmfts_command(sdata, STMFTS_MS_CX_TUNING);
	if (err)
		dev_warn(&sdata->client->dev,
			 "failed to perform mutual auto tune: %d\n", err);

	/* optional tuning */
	err = stmfts_command(sdata, STMFTS_SS_CX_TUNING);
	if (err)
		dev_warn(&sdata->client->dev,
			 "failed to perform self auto tune: %d\n", err);

	err = stmfts_command(sdata, STMFTS_FULL_FORCE_CALIBRATION);
	if (err)
		return err;

	return 0;
}

static int stmfts_power_on(struct stmfts_data *sdata)
{
	int err;

	err = regulator_bulk_enable(ARRAY_SIZE(stmfts_supplies),
				    sdata->supplies);
	if (err)
		return err;

	/*
	 * The datasheet does not specify the power on time, but considering
	 * that the reset time is < 10ms, I sleep 20ms to be sure
	 */
	msleep(20);

	if (sdata->reset_gpio)
		stmfts_reset(sdata);

	err = stmfts_read_system_info(sdata);
	if (err)
		goto err_disable_regulators;

	enable_irq(sdata->client->irq);

	msleep(50);

	err = stmfts_configure(sdata);
	if (err)
		goto err_disable_irq;

	/*
	 * At this point no one is using the touchscreen
	 * and I don't really care about the return value
	 */
	(void)i2c_smbus_write_byte(sdata->client, STMFTS_SLEEP_IN);

	sdata->powered = true;

	return 0;

err_disable_irq:
	disable_irq(sdata->client->irq);
err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(stmfts_supplies), sdata->supplies);
	return err;
}

static void stmfts_power_off(void *data)
{
	struct stmfts_data *sdata = data;

	/* a failed power on left it off already */
	if (!sdata->powered)
		return;

	sdata->powered = false;

	disable_irq(sdata->client->irq);

	if (sdata->reset_gpio)
		gpiod_set_value_cansleep(sdata->reset_gpio, 1);

	regulator_bulk_disable(ARRAY_SIZE(stmfts_supplies), sdata->supplies);
}

static int stmfts_enable_led(struct stmfts_data *sdata)
{
	int err;

	/* get the regulator for powering the leds on */
	sdata->ledvdd = devm_regulator_get(&sdata->client->dev, "ledvdd");
	if (IS_ERR(sdata->ledvdd))
		return PTR_ERR(sdata->ledvdd);

	sdata->led_cdev.name = STMFTS_DEV_NAME;
	sdata->led_cdev.max_brightness = LED_ON;
	sdata->led_cdev.brightness = LED_OFF;
	sdata->led_cdev.brightness_set_blocking = stmfts_brightness_set;
	sdata->led_cdev.brightness_get = stmfts_brightness_get;

	err = devm_led_classdev_register(&sdata->client->dev, &sdata->led_cdev);
	if (err) {
		devm_regulator_put(sdata->ledvdd);
		return err;
	}

	return 0;
}

static void stmfts_stop(struct stmfts_data *sdata)
{
	stmfts_watchdog_stop(sdata);
	stmfts_power_off(sdata);
	stmfts_release_contacts(sdata);
}

static int stmfts_start(struct stmfts_data *sdata)
{
	int err = 0;

	if (!sdata->powered)
		err = stmfts_power_on(sdata);

	/*
	 * Powering on leaves the controller asleep with sensing off: wake it
	 * and sense again if the touchscreen is in use, as opening it did.
	 */
	scoped_guard(mutex, &sdata->mutex) {
		if (!sdata->running)
			return err;

		if (!err)
			err = stmfts_sense_on(sdata);
	}

	/* also tries again to power on what failed to */
	stmfts_watchdog_start(sdata);

	return err;
}

static void stmfts_panel_on_work(struct work_struct *work)
{
	struct stmfts_data *sdata =
		container_of(work, struct stmfts_data, panel_on_work);
	int err;

	err = stmfts_start(sdata);
	if (err)
		dev_err(&sdata->client->dev,
			"failed to start with the panel: %d\n", err);
}

static int stmfts_panel_prepared(struct drm_panel_follower *follower)
{
	struct stmfts_data *sdata =
		container_of(follower, struct stmfts_data, panel_follower);

	sdata->panel_off = false;

	/* setting the controller up is slow, do not hold the panel up */
	schedule_work(&sdata->panel_on_work);

	return 0;
}

static int stmfts_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct stmfts_data *sdata =
		container_of(follower, struct stmfts_data, panel_follower);

	cancel_work_sync(&sdata->panel_on_work);

	/* keeps the watchdog from powering it on again */
	sdata->panel_off = true;

	stmfts_stop(sdata);

	return 0;
}

static const struct drm_panel_follower_funcs stmfts_panel_follower_funcs = {
	.panel_prepared = stmfts_panel_prepared,
	.panel_unpreparing = stmfts_panel_unpreparing,
};

static int stmfts_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	int err;
	struct stmfts_data *sdata;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
						I2C_FUNC_SMBUS_BYTE_DATA |
						I2C_FUNC_SMBUS_I2C_BLOCK))
		return -ENODEV;

	sdata = devm_kzalloc_obj(dev, *sdata);
	if (!sdata)
		return -ENOMEM;

	i2c_set_clientdata(client, sdata);

	sdata->client = client;
	mutex_init(&sdata->mutex);
	init_completion(&sdata->cmd_done);
	INIT_WORK(&sdata->recover_work, stmfts_recover_work);
	INIT_DELAYED_WORK(&sdata->watchdog_work, stmfts_watchdog_work);
	INIT_WORK(&sdata->panel_on_work, stmfts_panel_on_work);

	err = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(stmfts_supplies),
					    stmfts_supplies,
					    &sdata->supplies);
	if (err)
		return err;

	sdata->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sdata->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sdata->reset_gpio),
				     "Failed to get GPIO 'reset'\n");

	sdata->input = devm_input_allocate_device(dev);
	if (!sdata->input)
		return -ENOMEM;

	sdata->input->name = STMFTS_DEV_NAME;
	sdata->input->id.bustype = BUS_I2C;
	sdata->input->open = stmfts_input_open;
	sdata->input->close = stmfts_input_close;

	input_set_capability(sdata->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(sdata->input, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(sdata->input, true, &sdata->prop);

	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_ORIENTATION, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_DISTANCE, 0, 255, 0, 0);

	sdata->use_key = device_property_read_bool(dev, "touch-key-connected");
	sdata->legacy = device_is_compatible(dev, "st,stmfts-legacy");
	if (sdata->use_key) {
		input_set_capability(sdata->input, EV_KEY, KEY_MENU);
		input_set_capability(sdata->input, EV_KEY, KEY_BACK);
	}

	err = input_mt_init_slots(sdata->input,
				  STMFTS_MAX_FINGERS, INPUT_MT_DIRECT);
	if (err)
		return err;

	input_set_drvdata(sdata->input, sdata);

	/*
	 * stmfts_power_on expects interrupt to be disabled, but
	 * at this point the device is still off and I do not trust
	 * the status of the irq line that can generate some spurious
	 * interrupts. To be on the safe side it's better to not enable
	 * the interrupts during their request.
	 */
	err = devm_request_threaded_irq(dev, client->irq,
					NULL, stmfts_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"stmfts_irq", sdata);
	if (err)
		return err;

	dev_dbg(dev, "initializing ST-Microelectronics FTS...\n");

	err = stmfts_power_on(sdata);
	if (err)
		return err;

	err = devm_add_action_or_reset(dev, stmfts_power_off, sdata);
	if (err)
		return err;

	err = input_register_device(sdata->input);
	if (err)
		return err;

	if (sdata->use_key) {
		err = stmfts_enable_led(sdata);
		if (err) {
			/*
			 * Even if the LEDs have failed to be initialized and
			 * used in the driver, I can still use the device even
			 * without LEDs. The ledvdd regulator pointer will be
			 * used as a flag.
			 */
			dev_warn(dev, "unable to use touchkey leds\n");
			sdata->ledvdd = NULL;
		}
	}

	pm_runtime_enable(dev);
	device_enable_async_suspend(dev);

	if (drm_is_panel_follower(dev)) {
		sdata->panel_follower.funcs = &stmfts_panel_follower_funcs;
		err = devm_drm_panel_add_follower(dev, &sdata->panel_follower);
		if (err)
			return err;
		sdata->follows_panel = true;
	}

	return 0;
}

static void stmfts_remove(struct i2c_client *client)
{
	struct stmfts_data *sdata = i2c_get_clientdata(client);

	cancel_work_sync(&sdata->panel_on_work);
	stmfts_watchdog_stop(sdata);
	pm_runtime_disable(&client->dev);
}

static int stmfts_runtime_suspend(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);
	int ret;

	if (!sdata->powered)
		return 0;

	ret = i2c_smbus_write_byte(sdata->client, STMFTS_SLEEP_IN);
	if (ret)
		dev_warn(dev, "failed to suspend device: %d\n", ret);

	return ret;
}

static int stmfts_runtime_resume(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);
	struct i2c_client *client = sdata->client;
	int ret;

	if (!sdata->powered)
		return 0;

	ret = i2c_smbus_write_byte(client, STMFTS_SLEEP_OUT);
	if (ret)
		dev_err(dev, "failed to resume device: %d\n", ret);

	return ret;
}

static int stmfts_suspend(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	/* the panel turns it off */
	if (sdata->follows_panel)
		return 0;

	stmfts_stop(sdata);

	return 0;
}

static int stmfts_resume(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	if (sdata->follows_panel)
		return 0;

	return stmfts_start(sdata);
}


static const struct dev_pm_ops stmfts_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(stmfts_suspend, stmfts_resume)
	RUNTIME_PM_OPS(stmfts_runtime_suspend, stmfts_runtime_resume, NULL)
};

#ifdef CONFIG_OF
static const struct of_device_id stmfts_of_match[] = {
	{ .compatible = "st,stmfts", },
	{ .compatible = "st,stmfts-legacy", },
	{ },
};
MODULE_DEVICE_TABLE(of, stmfts_of_match);
#endif

static const struct i2c_device_id stmfts_id[] = {
	{ .name = "stmfts" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, stmfts_id);

static struct i2c_driver stmfts_driver = {
	.driver = {
		.name = STMFTS_DEV_NAME,
		.dev_groups = stmfts_sysfs_groups,
		.of_match_table = of_match_ptr(stmfts_of_match),
		.pm = pm_ptr(&stmfts_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = stmfts_probe,
	.remove = stmfts_remove,
	.id_table = stmfts_id,
};

module_i2c_driver(stmfts_driver);

MODULE_AUTHOR("Andi Shyti <andi.shyti@samsung.com>");
MODULE_DESCRIPTION("STMicroelectronics FTS Touch Screen");
MODULE_LICENSE("GPL");
