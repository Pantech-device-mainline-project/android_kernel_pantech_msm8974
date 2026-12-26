// SPDX-License-Identifier: GPL-2.0-only
/*
 * Coreriver TouchCore TC370 capacitive touch key controller
 *
 * The TC370 senses up to four keys and drives their backlight. It raises
 * its interrupt line on a key change; register 0 then holds the key, 1 to
 * 4, and bit 3 set when the key is released. Writing a command to the same
 * register turns the backlight on or off, or the glove mode, a higher
 * sensitivity, on or off.
 *
 * Based on Pantech's cr_tk_300k driver for the VEGA Iron 2, which also stops
 * taking the keys while the screen is off.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_panel.h>

#define TC370_REG_KEY		0x00
#define TC370_REG_FW_VERSION	0x01
#define TC370_REG_MODULE_VER	0x02

#define TC370_KEY_MASK		GENMASK(2, 0)
#define TC370_KEY_RELEASED	BIT(3)

#define TC370_CMD_LED_ON	0x10
#define TC370_CMD_LED_OFF	0x20
#define TC370_CMD_GLOVE_ON	0x30
#define TC370_CMD_GLOVE_OFF	0x40

#define TC370_MAX_KEYS		4

struct tc370 {
	struct i2c_client *client;
	struct input_dev *input;
	struct led_classdev led;
	struct regulator_bulk_data supplies[2];
	u32 keycodes[TC370_MAX_KEYS];
	unsigned int num_keys;
	struct drm_panel_follower panel_follower;
	bool screen_off;
	bool glove;
};

static irqreturn_t tc370_irq(int irq, void *data)
{
	struct tc370 *tc = data;
	unsigned int key;
	int val;

	val = i2c_smbus_read_byte_data(tc->client, TC370_REG_KEY);
	if (val < 0) {
		dev_err_ratelimited(&tc->client->dev,
				    "failed to read the key: %d\n", val);
		return IRQ_HANDLED;
	}

	key = val & TC370_KEY_MASK;
	if (!key || key > tc->num_keys)
		return IRQ_HANDLED;

	input_report_key(tc->input, tc->keycodes[key - 1],
			 !(val & TC370_KEY_RELEASED));
	input_sync(tc->input);

	return IRQ_HANDLED;
}

static int tc370_led_set(struct led_classdev *led, enum led_brightness value)
{
	struct tc370 *tc = container_of(led, struct tc370, led);

	return i2c_smbus_write_byte_data(tc->client, TC370_REG_KEY,
					 value ? TC370_CMD_LED_ON :
						 TC370_CMD_LED_OFF);
}

/* Kept by the controller, which stays on with the screen off */
static ssize_t glove_mode_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct tc370 *tc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", tc->glove);
}

static ssize_t glove_mode_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t len)
{
	struct tc370 *tc = dev_get_drvdata(dev);
	bool glove;
	int ret;

	ret = kstrtobool(buf, &glove);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(tc->client, TC370_REG_KEY,
					glove ? TC370_CMD_GLOVE_ON :
						TC370_CMD_GLOVE_OFF);
	if (ret)
		return ret;

	tc->glove = glove;

	return len;
}
static DEVICE_ATTR_RW(glove_mode);

static struct attribute *tc370_attrs[] = {
	&dev_attr_glove_mode.attr,
	NULL
};
ATTRIBUTE_GROUPS(tc370);

static int tc370_power_on(struct tc370 *tc)
{
	int ret;

	/* The logic supply first, as the vendor driver had it */
	ret = regulator_enable(tc->supplies[0].consumer);
	if (ret)
		return ret;

	msleep(64);

	ret = regulator_enable(tc->supplies[1].consumer);
	if (ret) {
		regulator_disable(tc->supplies[0].consumer);
		return ret;
	}

	/* The firmware takes a while to start sensing */
	msleep(100);

	return 0;
}

static void tc370_power_off(void *data)
{
	struct tc370 *tc = data;

	regulator_bulk_disable(ARRAY_SIZE(tc->supplies), tc->supplies);
}

/* The keys sit under the screen: they are not keys with it off */
static int tc370_panel_prepared(struct drm_panel_follower *follower)
{
	struct tc370 *tc = container_of(follower, struct tc370, panel_follower);

	/* Also called at once when the panel is on as the driver follows it */
	if (tc->screen_off) {
		tc->screen_off = false;
		enable_irq(tc->client->irq);
	}

	return 0;
}

static int tc370_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct tc370 *tc = container_of(follower, struct tc370, panel_follower);
	unsigned int i;

	if (tc->screen_off)
		return 0;

	tc->screen_off = true;
	disable_irq(tc->client->irq);

	/* A key held as the screen goes off is never seen released */
	for (i = 0; i < tc->num_keys; i++)
		input_report_key(tc->input, tc->keycodes[i], 0);
	input_sync(tc->input);

	return 0;
}

static const struct drm_panel_follower_funcs tc370_panel_follower_funcs = {
	.panel_prepared = tc370_panel_prepared,
	.panel_unpreparing = tc370_panel_unpreparing,
};

static int tc370_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tc370 *tc;
	int fw, ret, i;

	tc = devm_kzalloc(dev, sizeof(*tc), GFP_KERNEL);
	if (!tc)
		return -ENOMEM;

	tc->client = client;
	i2c_set_clientdata(client, tc);

	ret = device_property_count_u32(dev, "linux,keycodes");
	if (ret <= 0 || ret > TC370_MAX_KEYS)
		return dev_err_probe(dev, -EINVAL, "invalid linux,keycodes\n");
	tc->num_keys = ret;

	ret = device_property_read_u32_array(dev, "linux,keycodes",
					     tc->keycodes, tc->num_keys);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read linux,keycodes\n");

	tc->supplies[0].supply = "vddio";
	tc->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(tc->supplies),
				      tc->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	ret = tc370_power_on(tc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = devm_add_action_or_reset(dev, tc370_power_off, tc);
	if (ret)
		return ret;

	fw = i2c_smbus_read_byte_data(client, TC370_REG_FW_VERSION);
	if (fw < 0)
		return dev_err_probe(dev, fw, "failed to read the firmware version\n");

	dev_info(dev, "firmware %#04x, module %#04x\n", fw,
		 i2c_smbus_read_byte_data(client, TC370_REG_MODULE_VER));

	tc->input = devm_input_allocate_device(dev);
	if (!tc->input)
		return -ENOMEM;

	/* The name the Android key layout goes by */
	tc->input->name = "cr-tk-300k";
	tc->input->id.bustype = BUS_I2C;
	tc->input->keycode = tc->keycodes;
	tc->input->keycodesize = sizeof(tc->keycodes[0]);
	tc->input->keycodemax = tc->num_keys;

	for (i = 0; i < tc->num_keys; i++)
		input_set_capability(tc->input, EV_KEY, tc->keycodes[i]);

	ret = input_register_device(tc->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the input\n");

	ret = devm_request_threaded_irq(dev, client->irq, NULL, tc370_irq,
					IRQF_ONESHOT, "tc370", tc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the irq\n");

	if (drm_is_panel_follower(dev)) {
		tc->panel_follower.funcs = &tc370_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &tc->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "failed to follow the panel\n");
	}

	tc->led.name = "button-backlight";
	tc->led.max_brightness = 1;
	tc->led.brightness_set_blocking = tc370_led_set;
	ret = devm_led_classdev_register(dev, &tc->led);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the LED\n");

	return 0;
}

static int tc370_suspend(struct device *dev)
{
	struct tc370 *tc = dev_get_drvdata(dev);

	disable_irq(tc->client->irq);

	return 0;
}

static int tc370_resume(struct device *dev)
{
	struct tc370 *tc = dev_get_drvdata(dev);

	enable_irq(tc->client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tc370_pm_ops, tc370_suspend, tc370_resume);

static const struct of_device_id tc370_of_match[] = {
	{ .compatible = "coreriver,tc370" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc370_of_match);

static const struct i2c_device_id tc370_id[] = {
	{ "tc370" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tc370_id);

static struct i2c_driver tc370_driver = {
	.driver = {
		.name = "coreriver-tc370",
		.of_match_table = tc370_of_match,
		.dev_groups = tc370_groups,
		.pm = pm_sleep_ptr(&tc370_pm_ops),
	},
	.probe = tc370_probe,
	.id_table = tc370_id,
};
module_i2c_driver(tc370_driver);

MODULE_DESCRIPTION("Coreriver TC370 touch key driver");
MODULE_LICENSE("GPL");
