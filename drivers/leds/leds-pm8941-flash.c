// SPDX-License-Identifier: GPL-2.0-only
/*
 * The flash LED driver of the PM8941: two outputs of up to 1 A for a flash,
 * which a timer ends, and a torch mode of both at a low current. The register
 * sequences are those of leds-qpnp.c of the downstream kernel.
 *
 * The brightness is the current in mA, as the camera stack gives it through
 * the LED triggers.
 */

#include <linux/delay.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define FLASH_PERPH_SUBTYPE	0x05
#define  FLASH_SUBTYPE_DUAL	0x01
#define FLASH_SAFETY_TIMER	0x40
#define  FLASH_SAFETY_TIMER_MASK 0x7f	/* (n + 1) * 10 ms */
#define FLASH_MAX_CURR		0x41
#define FLASH_LED_CURR(n)	(0x42 + (n))
#define FLASH_CLAMP_CURR	0x44
#define FLASH_ENABLE_CONTROL	0x46
#define  FLASH_ENABLE_MASK	0xe0
#define  FLASH_ENABLE_MODULE	BIT(7)
#define  FLASH_ENABLE_LED(n)	(BIT(6) >> (n))
#define FLASH_STROBE_CTRL	0x47
#define  FLASH_STROBE_MASK	0xc7
#define  FLASH_STROBE_LED(n)	(BIT(7) >> (n))
#define  FLASH_STROBE_ALL	0xc0
#define FLASH_TMR_CTRL		0x48
#define  FLASH_TMR_MASK		0x03
#define  FLASH_TMR_SAFETY	0x00
#define FLASH_HEADROOM		0x4a
#define  FLASH_HEADROOM_MASK	0x03
#define  FLASH_HEADROOM_500MV	0x03
#define FLASH_STARTUP_DELAY	0x4b
#define  FLASH_STARTUP_DLY_MASK	0x03
#define  FLASH_STARTUP_128US	0x03
#define FLASH_MASK_ENABLE	0x4c
#define  FLASH_MASK_REG_MASK	0xe0
#define  FLASH_MASK_1		0x20
#define FLASH_VREG_OK_FORCE	0x4f
#define  FLASH_VREG_MASK	0xc0
#define  FLASH_HW_VREG_OK	0x40
#define FLASH_FAULT_DETECT	0x51
#define  FLASH_SELFCHECK	BIT(7)
#define FLASH_CURRENT_RAMP	0x54
#define  FLASH_RAMP_27US	0xbf
#define FLASH_SEC_ACCESS	0xd0
#define  FLASH_SEC_UNLOCK	0xa5
#define FLASH_TORCH		0xe4
#define  FLASH_TORCH_MASK	0x03
#define  FLASH_TORCH_ENABLE	0x00
#define  FLASH_TORCH_DISABLE	0x03

#define FLASH_MAX_LEVEL		0x4f	/* 1 A */
#define FLASH_MAX_MA		1000
#define TORCH_MAX_LEVEL		0x0f
#define TORCH_MAX_MA		400

#define FLASH_RAMP_UP_US	1000
#define FLASH_RAMP_DOWN_US	2160

enum { FLASH_LED0, FLASH_LED1, FLASH_LED_TORCH, FLASH_NUM_LEDS };

enum flash_mode { FLASH_MODE_OFF, FLASH_MODE_FLASH, FLASH_MODE_TORCH };

struct pm8941_flash;

struct pm8941_flash_led {
	struct pm8941_flash *flash;
	struct led_classdev cdev;
	unsigned int ma;
};

struct pm8941_flash {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *boost;
	u32 base;
	struct mutex lock;	/* the registers and the state below */
	enum flash_mode mode;
	struct pm8941_flash_led leds[FLASH_NUM_LEDS];
};

static int flash_write(struct pm8941_flash *flash, u8 reg, u8 val)
{
	return regmap_write(flash->regmap, flash->base + reg, val);
}

static int flash_update(struct pm8941_flash *flash, u8 reg, u8 mask, u8 val)
{
	return regmap_update_bits(flash->regmap, flash->base + reg, mask, val);
}

static int flash_set_torch(struct pm8941_flash *flash, u8 val)
{
	int ret = flash_write(flash, FLASH_SEC_ACCESS, FLASH_SEC_UNLOCK);

	return ret ?: flash_update(flash, FLASH_TORCH, FLASH_TORCH_MASK, val);
}

/* Go on whatever fails: the LEDs have to be off in the end */
static int flash_off(struct pm8941_flash *flash)
{
	int ret, err = 0;

	if (flash->mode == FLASH_MODE_OFF)
		return 0;

	ret = flash_update(flash, FLASH_STROBE_CTRL, FLASH_STROBE_ALL, 0);
	err = err ?: ret;

	if (flash->mode == FLASH_MODE_TORCH) {
		ret = flash_set_torch(flash, FLASH_TORCH_DISABLE);
		err = err ?: ret;
	} else {
		usleep_range(FLASH_RAMP_DOWN_US, FLASH_RAMP_DOWN_US + 500);
	}

	ret = flash_update(flash, FLASH_ENABLE_CONTROL, FLASH_ENABLE_MASK, 0);
	err = err ?: ret;

	if (flash->mode == FLASH_MODE_FLASH) {
		ret = regulator_disable(flash->boost);
		err = err ?: ret;
	}

	flash->mode = FLASH_MODE_OFF;

	return err;
}

static int flash_torch_on(struct pm8941_flash *flash)
{
	u8 level = flash->leds[FLASH_LED_TORCH].ma * TORCH_MAX_LEVEL /
		   TORCH_MAX_MA;
	int ret;

	/* Runs without the boost, as downstream */
	flash->mode = FLASH_MODE_TORCH;

	ret = flash_set_torch(flash, FLASH_TORCH_ENABLE);
	ret = ret ?: flash_write(flash, FLASH_LED_CURR(0), level);
	ret = ret ?: flash_write(flash, FLASH_LED_CURR(1), level);
	ret = ret ?: flash_write(flash, FLASH_MAX_CURR, TORCH_MAX_LEVEL);
	ret = ret ?: flash_update(flash, FLASH_ENABLE_CONTROL,
				  FLASH_ENABLE_MASK, FLASH_ENABLE_MODULE);

	return ret ?: flash_update(flash, FLASH_STROBE_CTRL, FLASH_STROBE_ALL,
				   FLASH_STROBE_ALL);
}

static int flash_flash_on(struct pm8941_flash *flash)
{
	u8 enable = FLASH_ENABLE_MODULE, strobe = 0;
	int i, ret = 0;

	if (flash->mode != FLASH_MODE_FLASH) {
		ret = regulator_enable(flash->boost);
		if (ret)
			return ret;
		flash->mode = FLASH_MODE_FLASH;

		ret = flash_update(flash, FLASH_SAFETY_TIMER,
				   FLASH_SAFETY_TIMER_MASK,
				   FLASH_SAFETY_TIMER_MASK);
		ret = ret ?: flash_write(flash, FLASH_MAX_CURR,
					 FLASH_MAX_LEVEL);
		ret = ret ?: flash_write(flash, FLASH_CLAMP_CURR,
					 FLASH_MAX_LEVEL);
		ret = ret ?: flash_update(flash, FLASH_ENABLE_CONTROL,
					  FLASH_ENABLE_MASK,
					  FLASH_ENABLE_MODULE);
		if (ret)
			return ret;
		usleep_range(3000, 3500);
	}

	for (i = FLASH_LED0; i <= FLASH_LED1; i++) {
		unsigned int ma = flash->leds[i].ma;

		ret = ret ?: flash_write(flash, FLASH_LED_CURR(i),
					 ma * FLASH_MAX_LEVEL / FLASH_MAX_MA);
		if (ma) {
			enable |= FLASH_ENABLE_LED(i);
			strobe |= FLASH_STROBE_LED(i);
		}
	}
	ret = ret ?: flash_update(flash, FLASH_ENABLE_CONTROL,
				  FLASH_ENABLE_MASK, enable);
	if (ret)
		return ret;

	usleep_range(FLASH_RAMP_UP_US, FLASH_RAMP_UP_US + 200);

	return flash_update(flash, FLASH_STROBE_CTRL, FLASH_STROBE_ALL,
			    strobe);
}

/*
 * The triggers of the camera set the three LEDs one after another, each from
 * a work of its own: set the hardware from the state of them all, the flash
 * over the torch.
 */
static int pm8941_flash_set(struct led_classdev *cdev,
			    enum led_brightness brightness)
{
	struct pm8941_flash_led *led =
		container_of(cdev, struct pm8941_flash_led, cdev);
	struct pm8941_flash *flash = led->flash;
	enum flash_mode mode = FLASH_MODE_OFF;
	int ret = 0;

	mutex_lock(&flash->lock);
	led->ma = brightness;

	if (flash->leds[FLASH_LED0].ma || flash->leds[FLASH_LED1].ma)
		mode = FLASH_MODE_FLASH;
	else if (flash->leds[FLASH_LED_TORCH].ma)
		mode = FLASH_MODE_TORCH;

	if (mode != flash->mode)
		ret = flash_off(flash);

	if (!ret && mode == FLASH_MODE_FLASH)
		ret = flash_flash_on(flash);
	else if (!ret && mode == FLASH_MODE_TORCH)
		ret = flash_torch_on(flash);

	if (ret) {
		dev_err(flash->dev, "failed to set %s to %u mA: %d\n",
			cdev->name, brightness, ret);
		flash_off(flash);
	}
	mutex_unlock(&flash->lock);

	return ret;
}

static int pm8941_flash_init(struct pm8941_flash *flash)
{
	int ret;

	ret = flash_update(flash, FLASH_STROBE_CTRL, FLASH_STROBE_MASK, 0);
	ret = ret ?: flash_update(flash, FLASH_ENABLE_CONTROL,
				  FLASH_ENABLE_MASK, 0);
	ret = ret ?: flash_update(flash, FLASH_HEADROOM, FLASH_HEADROOM_MASK,
				  FLASH_HEADROOM_500MV);
	ret = ret ?: flash_update(flash, FLASH_STARTUP_DELAY,
				  FLASH_STARTUP_DLY_MASK, FLASH_STARTUP_128US);
	ret = ret ?: flash_update(flash, FLASH_TMR_CTRL, FLASH_TMR_MASK,
				  FLASH_TMR_SAFETY);
	ret = ret ?: flash_update(flash, FLASH_VREG_OK_FORCE, FLASH_VREG_MASK,
				  FLASH_HW_VREG_OK);
	ret = ret ?: flash_update(flash, FLASH_FAULT_DETECT, FLASH_SELFCHECK,
				  FLASH_SELFCHECK);
	ret = ret ?: flash_update(flash, FLASH_MASK_ENABLE,
				  FLASH_MASK_REG_MASK, FLASH_MASK_1);

	return ret ?: flash_update(flash, FLASH_CURRENT_RAMP, FLASH_RAMP_27US,
				   FLASH_RAMP_27US);
}

static int pm8941_flash_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "flash0", "flash1", "torch" };
	struct device *dev = &pdev->dev;
	struct pm8941_flash *flash;
	unsigned int subtype;
	int ret;

	flash = devm_kzalloc(dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	flash->dev = dev;
	flash->regmap = dev_get_regmap(dev->parent, NULL);
	if (!flash->regmap)
		return -ENODEV;

	ret = of_property_read_u32(dev->of_node, "reg", &flash->base);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &flash->lock);
	if (ret)
		return ret;

	flash->boost = devm_regulator_get(dev, "flash-boost");
	if (IS_ERR(flash->boost))
		return dev_err_probe(dev, PTR_ERR(flash->boost),
				     "failed to get the boost\n");

	ret = regmap_read(flash->regmap, flash->base + FLASH_PERPH_SUBTYPE,
			  &subtype);
	if (ret)
		return ret;
	if (subtype != FLASH_SUBTYPE_DUAL)
		return dev_err_probe(dev, -ENODEV, "unknown subtype %#x\n",
				     subtype);

	ret = pm8941_flash_init(flash);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, flash);

	for_each_available_child_of_node_scoped(dev->of_node, child) {
		struct pm8941_flash_led *led;
		u32 reg;

		ret = of_property_read_u32(child, "reg", &reg);
		if (ret || reg >= FLASH_NUM_LEDS)
			return dev_err_probe(dev, -EINVAL, "bad reg of %pOF\n",
					     child);

		led = &flash->leds[reg];
		if (led->flash)
			return dev_err_probe(dev, -EINVAL, "second LED %u\n",
					     reg);
		led->flash = flash;
		led->cdev.name = names[reg];
		led->cdev.max_brightness = reg == FLASH_LED_TORCH ?
					   TORCH_MAX_MA : FLASH_MAX_MA;
		led->cdev.brightness_set_blocking = pm8941_flash_set;
		of_property_read_string(child, "linux,default-trigger",
					&led->cdev.default_trigger);

		ret = devm_led_classdev_register(dev, &led->cdev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register %s\n",
					     led->cdev.name);
	}

	return 0;
}

static void pm8941_flash_shutdown(struct platform_device *pdev)
{
	struct pm8941_flash *flash = platform_get_drvdata(pdev);

	mutex_lock(&flash->lock);
	flash_off(flash);
	mutex_unlock(&flash->lock);
}

static const struct of_device_id pm8941_flash_of_match[] = {
	{ .compatible = "qcom,pm8941-flash-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm8941_flash_of_match);

static struct platform_driver pm8941_flash_driver = {
	.driver = {
		.name = "leds-pm8941-flash",
		.of_match_table = pm8941_flash_of_match,
	},
	.probe = pm8941_flash_probe,
	.shutdown = pm8941_flash_shutdown,
};
module_platform_driver(pm8941_flash_driver);

MODULE_DESCRIPTION("Flash LED driver of the PM8941");
MODULE_LICENSE("GPL");
