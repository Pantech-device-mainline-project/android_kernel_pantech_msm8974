// SPDX-License-Identifier: GPL-2.0-only
/*
 * The 5 V boost in the charger (SMBB) of the PM8941, which runs the charger
 * the other way round from the battery: the supply of the flash LEDs.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define BOOST_VSET		0x41
#define BOOST_ENABLE_CONTROL	0x46
#define  BOOST_PWR_EN		BIT(7)

#define BOOST_MIN_UV		4200000
#define BOOST_STEP_UV		50000
#define BOOST_MIN_SEL		16
#define BOOST_MAX_SEL		42	/* 5.5 V */

static const struct regulator_ops pm8941_chg_boost_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

static int pm8941_chg_boost_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { };
	struct regulator_desc *desc;
	struct regulator_dev *rdev;
	u32 base;
	int ret;

	config.regmap = dev_get_regmap(dev->parent, NULL);
	if (!config.regmap)
		return -ENODEV;

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret)
		return ret;

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;

	desc->name = "pm8941-chg-boost";
	desc->type = REGULATOR_VOLTAGE;
	desc->owner = THIS_MODULE;
	desc->ops = &pm8941_chg_boost_ops;
	desc->min_uV = BOOST_MIN_UV;
	desc->uV_step = BOOST_STEP_UV;
	desc->linear_min_sel = BOOST_MIN_SEL;
	desc->n_voltages = BOOST_MAX_SEL + 1;
	desc->vsel_reg = base + BOOST_VSET;
	desc->vsel_mask = 0xff;
	desc->enable_reg = base + BOOST_ENABLE_CONTROL;
	desc->enable_mask = BOOST_PWR_EN;

	config.dev = dev;
	config.of_node = dev->of_node;
	config.init_data = of_get_regulator_init_data(dev, dev->of_node, desc);

	rdev = devm_regulator_register(dev, desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register the regulator\n");

	return 0;
}

static const struct of_device_id pm8941_chg_boost_of_match[] = {
	{ .compatible = "qcom,pm8941-chg-boost" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm8941_chg_boost_of_match);

static struct platform_driver pm8941_chg_boost_driver = {
	.driver = {
		.name = "qcom-pm8941-chg-boost",
		.of_match_table = pm8941_chg_boost_of_match,
	},
	.probe = pm8941_chg_boost_probe,
};
module_platform_driver(pm8941_chg_boost_driver);

MODULE_DESCRIPTION("Boost regulator of the PM8941 charger");
MODULE_LICENSE("GPL");
