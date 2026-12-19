// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

static const unsigned int mt6369_ldo_voltages[] = {
	1200000, 1300000, 1500000, 1700000,
	1800000, 2000000, 2500000, 2600000,
	2700000, 2800000, 2900000, 3000000,
	3100000, 3300000, 3400000, 3500000,
};

static const struct regulator_ops mt6369_ldo_ops = {
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc mt6369_vtp_desc = {
	.name = "vtp",
	.of_match = "regulator-vtp",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &mt6369_ldo_ops,
	.n_voltages = ARRAY_SIZE(mt6369_ldo_voltages),
	.volt_table = mt6369_ldo_voltages,
	.enable_reg = 0x1c15,
	.enable_mask = BIT(0),
	.vsel_reg = 0x1da5,
	.vsel_mask = GENMASK(3, 0),
	.enable_time = 680,
};

static const struct regulator_desc mt6369_vusb_desc = {
	.name = "vusb",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &mt6369_ldo_ops,
	.n_voltages = ARRAY_SIZE(mt6369_ldo_voltages),
	.volt_table = mt6369_ldo_voltages,
	.enable_reg = 0x1c23,
	.enable_mask = BIT(0),
	.vsel_reg = 0x1d95,
	.vsel_mask = GENMASK(3, 0),
};

static int mt6369_ldo_probe(struct platform_device *pdev)
{
	const struct regulator_desc *desc = device_get_match_data(&pdev->dev);
	struct regulator_config config = {
		.dev = &pdev->dev,
		.of_node = pdev->dev.of_node,
		.regmap = dev_get_regmap(pdev->dev.parent, NULL),
	};
	struct regulator_dev *rdev;

	if (!config.regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "PMIC regmap unavailable\n");

	rdev = devm_regulator_register(&pdev->dev, desc, &config);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id mt6369_ldo_match[] = {
	{ .compatible = "mediatek,mt6369-vtp", .data = &mt6369_vtp_desc },
	{ .compatible = "mediatek,mt6369-vusb", .data = &mt6369_vusb_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6369_ldo_match);

static struct platform_driver mt6369_ldo_driver = {
	.probe = mt6369_ldo_probe,
	.driver = {
		.name = "mt6369-vusb",
		.of_match_table = mt6369_ldo_match,
	},
};
module_platform_driver(mt6369_ldo_driver);

MODULE_DESCRIPTION("MediaTek MT6369 VUSB and VTP regulators");
MODULE_LICENSE("GPL");
