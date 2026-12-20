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

/* The system power manager owns VCORE and switches its voltage at runtime. */
static const struct regulator_ops mt6356_vcore_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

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
static const unsigned int vcama_voltages[] = {
	[7] = 2500000,
	[10] = 2800000,
};

static const unsigned int vcamd_voltages[] = {
	[4] = 1000000,
	[5] = 1100000,
	[6] = 1200000,
	[7] = 1300000,
	[9] = 1500000,
	[12] = 1800000,
};

static const unsigned int vemc_voltages[] = {
	[10] = 2900000,
	[11] = 3000000,
	[13] = 3300000,
};

static const unsigned int vmc_voltages[] = {
	[4] = 1860000,
	[10] = 2900000,
	[11] = 3000000,
	[13] = 3300000,
};

static const unsigned int vldo28_voltages[] = {
	[9] = 2800000,
	[11] = 3000000,
};

#define MT6356_LDO(_id, _name, _match, _table)			\
{								\
	.desc = {						\
		.name = #_name,					\
		.of_match = _match,				\
		.regulators_node = "regulators",		\
		.id = _id,					\
		.type = REGULATOR_VOLTAGE,			\
		.owner = THIS_MODULE,				\
		.ops = &mt6356_ldo_ops,				\
		.n_voltages = ARRAY_SIZE(_table##_voltages),	\
		.volt_table = _table##_voltages,		\
		.vsel_reg = MT6356_##_name##_ANA_CON0,		\
		.vsel_mask = GENMASK(11, 8),			\
		.enable_reg = MT6356_LDO_##_name##_CON0,	\
		.enable_mask = BIT(0),				\
	},							\
	.status_reg = MT6356_LDO_##_name##_CON1,		\
}

static const struct mt6356_regulator_info mt6356_regulators[] = {
	{
		.desc = {
			.name = "VCORE",
			.of_match = "buck-vcore",
			.regulators_node = "regulators",
			.id = 5,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_vcore_ops,
			.n_voltages = 128,
			.min_uV = 500000,
			.uV_step = 6250,
			.vsel_reg = MT6356_BUCK_VCORE_DBG0,
			.vsel_mask = GENMASK(6, 0),
		},
	},
	MT6356_LDO(2, VLDO28, "ldo-vldo28", vldo28),
	MT6356_LDO(0, VEMC, "ldo-vemc", vemc),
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
	MT6356_LDO(3, VMC, "ldo-vmc", vmc),
	MT6356_LDO(4, VMCH, "ldo-vmch", vemc),
	MT6356_LDO(6, VCAMA, "ldo-vcama", vcama),
	MT6356_LDO(7, VCAMD, "ldo-vcamd", vcamd),
	{
		.desc = {
			.name = "VCAMIO",
			.of_match = "ldo-vcamio",
			.regulators_node = "regulators",
			.id = 8,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_fixed_ops,
			.n_voltages = 1,
			.min_uV = 1800000,
			.enable_reg = MT6356_LDO_VCAMIO_CON0,
			.enable_mask = BIT(0),
		},
		.status_reg = MT6356_LDO_VCAMIO_CON1,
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
