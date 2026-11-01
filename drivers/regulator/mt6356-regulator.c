// SPDX-License-Identifier: GPL-2.0-only
/* MT6356 supplies; register/selector data from MT6763 downstream. */
#include <linux/mfd/mt6356/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

struct mt6356_regulator_info {
	struct regulator_desc desc;
	u32 status_reg;
};

static int mt6356_is_enabled(struct regulator_dev *rdev)
{
	const struct mt6356_regulator_info *info = rdev_get_drvdata(rdev);
	unsigned int value;
	int ret;

	ret = regmap_read(rdev->regmap, info->status_reg, &value);
	return ret ? ret : !!(value & BIT(15));
}

static const struct regulator_ops mt6356_ldo_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = mt6356_is_enabled,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

static const struct regulator_ops mt6356_fixed_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = mt6356_is_enabled,
	.list_voltage = regulator_list_voltage_linear,
};

/* Hardware selector values are sparse; do not compress the table indices. */
static const unsigned int vemc_voltages[] = {
	[10] = 2900000,
	[11] = 3000000,
	[13] = 3300000,
};

static const unsigned int vldo28_voltages[] = {
	[9] = 2800000,
	[11] = 3000000,
};

static const struct mt6356_regulator_info mt6356_regulators[] = {
	{
		.desc = {
			.name = "VLDO28",
			.of_match = "ldo-vldo28",
			.regulators_node = "regulators",
			.id = 2,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_ldo_ops,
			.n_voltages = ARRAY_SIZE(vldo28_voltages),
			.volt_table = vldo28_voltages,
			.vsel_reg = MT6356_VLDO28_ANA_CON0,
			.vsel_mask = GENMASK(11, 8),
			.enable_reg = MT6356_LDO_VLDO28_CON0,
			.enable_mask = BIT(0),
		},
		.status_reg = MT6356_LDO_VLDO28_CON1,
	},
	{
		.desc = {
			.name = "VEMC",
			.of_match = "ldo-vemc",
			.regulators_node = "regulators",
			.id = 0,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_ldo_ops,
			.n_voltages = ARRAY_SIZE(vemc_voltages),
			.volt_table = vemc_voltages,
			.vsel_reg = MT6356_VEMC_ANA_CON0,
			.vsel_mask = GENMASK(11, 8),
			.enable_reg = MT6356_LDO_VEMC_CON0,
			.enable_mask = BIT(0),
		},
		.status_reg = MT6356_LDO_VEMC_CON1,
	},
	{
		.desc = {
			.name = "VIO18",
			.of_match = "ldo-vio18",
			.regulators_node = "regulators",
			.id = 1,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_fixed_ops,
			.n_voltages = 1,
			.min_uV = 1800000,
			.enable_reg = MT6356_LDO_VIO18_CON0,
			.enable_mask = BIT(0),
		},
		.status_reg = MT6356_LDO_VIO18_CON1,
	},
};

static int mt6356_regulator_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = { .dev = &pdev->dev };
	struct regulator_dev *rdev;
	struct device_node *regulators, *np;
	int i;

	device_set_of_node_from_dev(&pdev->dev, pdev->dev.parent);
	config.regmap = chip->regmap;
	regulators = of_get_child_by_name(chip->dev->of_node, "regulators");
	for (i = 0; i < ARRAY_SIZE(mt6356_regulators); i++) {
		const struct mt6356_regulator_info *info = &mt6356_regulators[i];

		/* Leave rails without board constraints under firmware ownership. */
		np = of_get_available_child_by_name(regulators, info->desc.of_match);
		if (!np)
			continue;
		config.of_node = np;
		config.driver_data = (void *)info;
		rdev = devm_regulator_register(&pdev->dev, &info->desc, &config);
		of_node_put(np);
		if (IS_ERR(rdev)) {
			of_node_put(regulators);
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "failed to register %s\n", info->desc.name);
		}
	}
	of_node_put(regulators);
	return 0;
}

static const struct platform_device_id mt6356_regulator_ids[] = {
	{ "mt6356-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6356_regulator_ids);

static struct platform_driver mt6356_regulator_driver = {
	.probe = mt6356_regulator_probe,
	.driver.name = "mt6356-regulator",
	.id_table = mt6356_regulator_ids,
};
module_platform_driver(mt6356_regulator_driver);

MODULE_DESCRIPTION("MediaTek MT6356 regulator driver");
MODULE_LICENSE("GPL");
