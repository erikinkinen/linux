// SPDX-License-Identifier: GPL-2.0-only
/* MT6356 supplies; register/selector data from MT6763 downstream. */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6356/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

#define MT6356_VIBR_OC		BIT(10)

struct mt6356_regulator_info {
	struct regulator_desc desc;
	u32 status_reg;
};

static int mt6356_is_enabled(struct regulator_dev *rdev)
{
	const struct mt6356_regulator_info *info = rdev_get_drvdata(rdev);
	unsigned int value;
	int ret;

	if (!info->status_reg)
		return regulator_is_enabled_regmap(rdev);

	ret = regmap_read(rdev->regmap, info->status_reg, &value);
	return ret ? ret : !!(value & BIT(15));
}

/* The system power manager owns VCORE and switches its voltage at runtime. */
static const struct regulator_ops mt6356_vcore_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

/* Report the applied state without taking over the modem supply. */
static const struct regulator_ops mt6356_vmodem_ops = {
	.is_enabled = regulator_is_enabled_regmap,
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

struct mt6356_vibr {
	struct regulator_dev *rdev;
	struct delayed_work retry;
	struct mutex lock; /* Serializes the cutoff worker with regulator operations. */
	int irq;
	bool armed;
	bool faulted;
};

static int mt6356_vibr_stop(struct regulator_dev *rdev)
{
	unsigned int value;
	int ret;

	/* The PMIC wrapper posts writes. Confirm both request and applied state. */
	ret = regulator_disable_regmap(rdev);
	if (ret)
		return ret;
	ret = regulator_is_enabled_regmap(rdev);
	if (ret)
		return ret < 0 ? ret : -EIO;
	ret = regmap_read(rdev->regmap, MT6356_LDO_VIBR_CON1, &value);
	if (ret)
		return ret;

	return value & BIT(15) ? -EIO : 0;
}

static int mt6356_vibr_cut_power(struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);
	int ret;

	ret = mt6356_vibr_stop(rdev);
	if (!ret)
		return 0;
	usleep_range(1000, 2000);
	ret = mt6356_vibr_stop(rdev);
	if (!ret)
		return 0;

	/*
	 * Failed startup has no consumer enable reference to drop. Keep
	 * trying independently and prevent a new enable racing the cutoff.
	 */
	WRITE_ONCE(vibr->faulted, true);
	if (READ_ONCE(vibr->irq))
		queue_delayed_work(system_highpri_wq, &vibr->retry, msecs_to_jiffies(100));
	dev_err_ratelimited(&rdev->dev, "motor power-off unconfirmed: %d\n", ret);
	return ret;
}

static int mt6356_vibr_disable_locked(struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);
	int ret;

	if (vibr->armed)
		disable_irq(vibr->irq);
	ret = mt6356_vibr_cut_power(rdev);
	if (ret && vibr->armed)
		enable_irq(vibr->irq);
	else
		vibr->armed = false;
	return ret;
}

static int mt6356_vibr_disable(struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);

	guard(mutex)(&vibr->lock);
	return mt6356_vibr_disable_locked(rdev);
}

static void mt6356_vibr_retry(struct work_struct *work)
{
	struct mt6356_vibr *vibr = container_of(to_delayed_work(work),
					       struct mt6356_vibr, retry);

	mt6356_vibr_disable(vibr->rdev);
}

static void mt6356_vibr_cleanup(void *data)
{
	struct mt6356_vibr *vibr = data;

	disable_delayed_work_sync(&vibr->retry);
	guard(mutex)(&vibr->lock);
	if (vibr->armed)
		disable_irq(vibr->irq);
	vibr->armed = false;
	WRITE_ONCE(vibr->irq, 0);
	mt6356_vibr_cut_power(vibr->rdev);
}

static int mt6356_vibr_is_enabled(struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);

	/* The core could otherwise adopt a stuck enable bit after rollback. */
	if (READ_ONCE(vibr->faulted))
		return -EIO;

	return regulator_is_enabled_regmap(rdev);
}

static int mt6356_vibr_enable(struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);
	unsigned int value;
	int ret;

	guard(mutex)(&vibr->lock);
	if (!vibr->irq)
		return -ENXIO;
	if (READ_ONCE(vibr->faulted))
		return -EIO;
	ret = regmap_read(rdev->regmap, MT6356_LDO_TOP_INT_MASK_CON1, &value);
	if (ret || (value & MT6356_VIBR_OC))
		return ret ?: -EIO;

	ret = regulator_enable_regmap(rdev);
	if (ret)
		goto rollback;

	/* Allow the motor startup current to settle before arming VIBR_OC. */
	usleep_range(3000, 3500);
	enable_irq(vibr->irq);
	vibr->armed = true;
	ret = regmap_read(rdev->regmap, MT6356_LDO_TOP_INT_CON1, &value);
	if (!ret && (value & MT6356_VIBR_OC))
		ret = regmap_read(rdev->regmap, MT6356_LDO_VIBR_CON1, &value);
	else
		ret = ret ?: -EIO;
	if (!ret && (value & BIT(15)) && !READ_ONCE(vibr->faulted))
		return 0;

rollback:
	mt6356_vibr_disable_locked(rdev);
	return ret ?: -EIO;
}

static irqreturn_t mt6356_vibr_oc(int irq, void *data)
{
	struct regulator_dev *rdev = data;
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);

	/* Cut power now. The consumer drops its enable reference on notification. */
	WRITE_ONCE(vibr->faulted, true);
	mt6356_vibr_cut_power(rdev);
	regulator_notifier_call_chain(rdev, REGULATOR_EVENT_OVER_CURRENT, NULL);
	return IRQ_HANDLED;
}

static const struct regulator_ops mt6356_vibr_ops = {
	.enable = mt6356_vibr_enable,
	.disable = mt6356_vibr_disable,
	.is_enabled = mt6356_vibr_is_enabled,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

/*
 * The two VCN33 enables vote on the same LDO. Read each request bit
 * independently. The BT supply owns the common voltage selector.
 */
static const struct regulator_ops mt6356_vcn33_wifi_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_table,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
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

static const unsigned int vcn33_voltages[] = {
	[13] = 3300000, 3400000, 3500000,
};

static const unsigned int vibr_voltages[] = {
	[0] = 1200000, 1300000, 1500000,
	[4] = 1800000,
	[9] = 2800000, 2900000, 3000000,
	[13] = 3300000,
};

#define MT6356_FIXED(_id, _name, _match, _uv)			\
{								\
	.desc = {						\
		.name = #_name,					\
		.of_match = _match,				\
		.regulators_node = "regulators",		\
		.id = _id,					\
		.type = REGULATOR_VOLTAGE,			\
		.owner = THIS_MODULE,				\
		.ops = &mt6356_fixed_ops,			\
		.n_voltages = 1,				\
		.min_uV = _uv,					\
		.enable_reg = MT6356_LDO_##_name##_CON0,	\
		.enable_mask = BIT(0),				\
	},							\
	.status_reg = MT6356_LDO_##_name##_CON1,		\
}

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
	{
		.desc = {
			.name = "VMODEM",
			.of_match = "buck-vmodem",
			.regulators_node = "regulators",
			.id = 13,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_vmodem_ops,
			.n_voltages = 128,
			.min_uV = 500000,
			.uV_step = 6250,
			.vsel_reg = MT6356_BUCK_VMODEM_DBG0,
			.vsel_mask = GENMASK(6, 0),
			.enable_reg = MT6356_BUCK_VMODEM_DBG1,
			.enable_mask = BIT(0),
		},
	},
	MT6356_LDO(2, VLDO28, "ldo-vldo28", vldo28),
	MT6356_LDO(0, VEMC, "ldo-vemc", vemc),
	MT6356_FIXED(1, VIO18, "ldo-vio18", 1800000),
	MT6356_LDO(3, VMC, "ldo-vmc", vmc),
	MT6356_LDO(4, VMCH, "ldo-vmch", vemc),
	MT6356_LDO(6, VCAMA, "ldo-vcama", vcama),
	MT6356_LDO(7, VCAMD, "ldo-vcamd", vcamd),
	MT6356_FIXED(8, VCAMIO, "ldo-vcamio", 1800000),
	MT6356_FIXED(9, VCN18, "ldo-vcn18", 1800000),
	MT6356_FIXED(10, VCN28, "ldo-vcn28", 2800000),
	{
		.desc = {
			.name = "VIBR",
			.of_match = "ldo-vibr",
			.regulators_node = "regulators",
			.id = 14,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_vibr_ops,
			.n_voltages = ARRAY_SIZE(vibr_voltages),
			.volt_table = vibr_voltages,
			.vsel_reg = MT6356_VIBR_ANA_CON0,
			.vsel_mask = GENMASK(11, 8),
			.enable_reg = MT6356_LDO_VIBR_CON0,
			.enable_mask = BIT(0),
		},
	},
	{
		.desc = {
			.name = "VCN33_BT",
			.of_match = "ldo-vcn33-bt",
			.regulators_node = "regulators",
			.id = 11,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_ldo_ops,
			.n_voltages = ARRAY_SIZE(vcn33_voltages),
			.volt_table = vcn33_voltages,
			.vsel_reg = MT6356_VCN33_ANA_CON0,
			.vsel_mask = GENMASK(11, 8),
			.enable_reg = MT6356_LDO_VCN33_CON0_0,
			.enable_mask = BIT(0),
		},
	},
	{
		.desc = {
			.name = "VCN33_WIFI",
			.of_match = "ldo-vcn33-wifi",
			.regulators_node = "regulators",
			.id = 12,
			.type = REGULATOR_VOLTAGE,
			.owner = THIS_MODULE,
			.ops = &mt6356_vcn33_wifi_ops,
			.n_voltages = ARRAY_SIZE(vcn33_voltages),
			.volt_table = vcn33_voltages,
			.vsel_reg = MT6356_VCN33_ANA_CON0,
			.vsel_mask = GENMASK(11, 8),
			.enable_reg = MT6356_LDO_VCN33_CON0_1,
			.enable_mask = BIT(0),
		},
	},
};

static int mt6356_vibr_request_irq(struct platform_device *pdev, struct regulator_dev *rdev)
{
	struct mt6356_vibr *vibr = rdev_get_drvdata(rdev);
	int irq, ret;

	irq = platform_get_irq_byname(pdev, "vibr-oc");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, mt6356_vibr_oc,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "vibr-oc", rdev);
	if (ret)
		return ret;

	vibr->rdev = rdev;
	INIT_DELAYED_WORK(&vibr->retry, mt6356_vibr_retry);
	ret = devm_add_action_or_reset(&pdev->dev, mt6356_vibr_cleanup, vibr);
	if (ret)
		return ret;

	/* Publish protection to the already registered regulator's enable path. */
	guard(mutex)(&vibr->lock);
	WRITE_ONCE(vibr->irq, irq);
	return 0;
}

static int mt6356_regulator_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = { .dev = &pdev->dev };
	struct regulator_dev *rdev;
	struct device_node *regulators, *np;
	int i, ret;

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
		if (info->desc.ops == &mt6356_vibr_ops) {
			struct mt6356_vibr *vibr;

			vibr = devm_kzalloc_obj(&pdev->dev, *vibr);
			if (!vibr) {
				of_node_put(np);
				of_node_put(regulators);
				return -ENOMEM;
			}
			mutex_init(&vibr->lock);
			config.driver_data = vibr;
		}
		rdev = devm_regulator_register(&pdev->dev, &info->desc, &config);
		of_node_put(np);
		if (IS_ERR(rdev)) {
			of_node_put(regulators);
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "failed to register %s\n", info->desc.name);
		}
		if (info->desc.ops == &mt6356_vibr_ops) {
			ret = mt6356_vibr_request_irq(pdev, rdev);
			if (ret) {
				of_node_put(regulators);
				return dev_err_probe(&pdev->dev, ret, "cannot request VIBR_OC\n");
			}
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
