// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6356 battery current monitor and coulomb counter. */

#include <linux/bits.h>
#include <linux/fixp-arith.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define MT6356_FGADC_CON0		0x0506
#define MT6356_FG_ON			BIT(0)
#define MT6356_FG_SON_SLP_EN		BIT(8)
#define MT6356_FGADC_CON1		0x0508
#define MT6356_FG_LATCH_CMD		GENMASK(3, 0)
#define MT6356_FG_READ			BIT(0)
#define MT6356_FG_CLEAR			BIT(3)
#define MT6356_FG_READY			BIT(15)
#define MT6356_FGADC_CUR_CON0		0x0514
#define MT6356_FGADC_CAR_CON0		0x051c
#define MT6356_FGADC_CAR_CON1		0x051e
#define MT6356_BATON_ANA_CON0		0x0606
#define MT6356_BATON_UNDET		BIT(1)

/* Scale factors for the nominal 10 milliohm shunt. */
#define MT6356_FG_SHUNT_UOHM		10000
#define MT6356_FG_CURRENT_NA		314331
#define MT6356_FG_CHARGE_NAH		89409

struct mt6356_ntc_point {
	int temp;
	int resistance;
};

struct mt6356_fg {
	struct power_supply_desc desc;
	struct regmap *regmap;
	struct mutex lock; /* Serializes access to the shared gauge latch */
	struct iio_channel *vbat;
	struct iio_channel *bat_temp;
	struct iio_channel *vbif;
	u32 shunt_uohm;
	u32 ground_uohm;
	u32 pullup_ohm;
	struct mt6356_ntc_point *ntc;
	int npoints;
};

static int mt6356_fg_latch(struct mt6356_fg *fg, bool enable)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(fg->regmap, MT6356_FGADC_CON1, MT6356_FG_LATCH_CMD,
				 enable ? MT6356_FG_READ : MT6356_FG_CLEAR);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(fg->regmap, MT6356_FGADC_CON1, val,
					!!(val & MT6356_FG_READY) == enable, 100, 20000);
}

/*
 * Current and the signed net charge counter use one's complement. A positive
 * value indicates charge flowing into the battery. CAR[31:11] counts units
 * of 89.409 uAh at 10 milliohms, independently of the initial state of charge.
 */
static int mt6356_fg_measure(struct mt6356_fg *fg, bool charge, int *result)
{
	unsigned int hi, lo, scale;
	int raw, ret, clear, idle;

	guard(mutex)(&fg->lock);
	ret = mt6356_fg_latch(fg, true);
	if (ret)
		goto release;

	if (charge) {
		ret = regmap_read(fg->regmap, MT6356_FGADC_CAR_CON1, &lo);
		if (ret)
			goto release;
		ret = regmap_read(fg->regmap, MT6356_FGADC_CAR_CON0, &hi);
		if (ret)
			goto release;

		raw = (hi << 5) | (lo >> 11);
		if (raw & BIT(20))
			raw -= GENMASK(20, 0);
		scale = MT6356_FG_CHARGE_NAH;
	} else {
		ret = regmap_read(fg->regmap, MT6356_FGADC_CUR_CON0, &lo);
		if (ret)
			goto release;

		raw = lo;
		if (raw & BIT(15))
			raw -= GENMASK(15, 0);
		scale = MT6356_FG_CURRENT_NA;
	}

	*result = div_s64((s64)raw * scale * MT6356_FG_SHUNT_UOHM,
			  fg->shunt_uohm * 1000);

release:
	clear = mt6356_fg_latch(fg, false);
	idle = regmap_update_bits(fg->regmap, MT6356_FGADC_CON1, MT6356_FG_LATCH_CMD, 0);
	return ret ?: clear ?: idle;
}

static int mt6356_fg_temperature(struct mt6356_fg *fg, int *temp)
{
	const struct mt6356_ntc_point *ntc = fg->ntc;
	int uv, ref_uv, ua, i, ret;
	s64 ohms;

	ret = iio_read_channel_processed_scale(fg->bat_temp, &uv, 1000);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed_scale(fg->vbif, &ref_uv, 1000);
	if (ret < 0)
		return ret;
	ret = mt6356_fg_measure(fg, false, &ua);
	if (ret)
		return ret;

	/*
	 * The thermistor returns to battery ground. Correct the voltage across
	 * it for the drop along the shunt and ground trace. This common offset
	 * cancels when calculating the voltage across the pull-up.
	 */
	ref_uv -= uv;
	uv -= div_s64((s64)ua * (fg->shunt_uohm + fg->ground_uohm), 1000000);
	if (ref_uv <= 0 || uv <= 0)
		return -ENODATA;

	ohms = div_s64((s64)uv * fg->pullup_ohm, ref_uv);
	if (ohms > ntc[0].resistance || ohms < ntc[fg->npoints - 1].resistance)
		return -ENODATA;

	for (i = 1; i < fg->npoints; i++) {
		if (ohms >= ntc[i].resistance) {
			*temp = fixp_linear_interpolate(ntc[i - 1].resistance, ntc[i - 1].temp,
							ntc[i].resistance, ntc[i].temp, ohms);
			return 0;
		}
	}

	return -ENODATA;
}

static const enum power_supply_property mt6356_fg_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_TEMP,
	/* Keep last. Only available with a pack-specific OCV curve. */
	POWER_SUPPLY_PROP_CAPACITY,
};

/*
 * CAR counts charge since an arbitrary starting point. Use the pack's
 * open-circuit voltage curve for an absolute estimate, compensating the
 * measured terminal voltage for both the cell and the ground path.
 */
static int mt6356_fg_capacity(struct power_supply *psy, int *capacity)
{
	struct power_supply_battery_info *info = psy->battery_info;
	struct mt6356_fg *fg = power_supply_get_drvdata(psy);
	int ret, uv, ua, temp, resistance;
	s64 ocv;

	if (!info || !info->ocv_table[0])
		return -ENODATA;

	ret = mt6356_fg_temperature(fg, &temp);
	if (ret)
		return ret;
	ret = iio_read_channel_processed_scale(fg->vbat, &uv, 1000);
	if (ret < 0)
		return ret;
	ret = mt6356_fg_measure(fg, false, &ua);
	if (ret)
		return ret;

	resistance = power_supply_vbat2ri(info, uv, ua > 0);
	if (resistance <= 0)
		return -ENODATA;

	ocv = uv - div_s64((s64)ua * (resistance + fg->shunt_uohm + fg->ground_uohm),
			   1000000);
	if (ocv <= 0 || ocv > INT_MAX)
		return -ENODATA;

	ret = power_supply_batinfo_ocv2cap(info, ocv, DIV_ROUND_CLOSEST(temp, 10));
	if (ret < 0)
		return ret;

	*capacity = ret;
	return 0;
}

static int mt6356_fg_get_property(struct power_supply *psy, enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct mt6356_fg *fg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret, ua;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(fg->regmap, MT6356_BATON_ANA_CON0, &reg);
		if (ret)
			return ret;
		val->intval = !(reg & MT6356_BATON_UNDET);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		ret = mt6356_fg_measure(fg, false, &ua);
		if (ret)
			return ret;
		if (ua > 0)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (ua < 0)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return mt6356_fg_capacity(psy, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return iio_read_channel_processed_scale(fg->vbat, &val->intval, 1000);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6356_fg_measure(fg, false, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return mt6356_fg_measure(fg, true, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return mt6356_fg_temperature(fg, &val->intval);
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc mt6356_fg_desc = {
	.name = "mt6356-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6356_fg_properties,
	.num_properties = ARRAY_SIZE(mt6356_fg_properties),
	.get_property = mt6356_fg_get_property,
	.external_power_changed = power_supply_changed,
};

static int mt6356_fg_read_properties(struct device *dev, struct mt6356_fg *fg)
{
	const char *table = "mediatek,ntc-resistance-table";
	int count, i, ret;

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms", &fg->shunt_uohm);
	if (ret || fg->shunt_uohm < 1000 || fg->shunt_uohm > 100000)
		return -EINVAL;
	ret = device_property_read_u32(dev, "mediatek,ground-resistance-micro-ohms",
				       &fg->ground_uohm);
	if (ret || fg->ground_uohm > 100000)
		return -EINVAL;
	ret = device_property_read_u32(dev, "mediatek,ntc-pullup-ohms", &fg->pullup_ohm);
	if (ret || !fg->pullup_ohm || fg->pullup_ohm > 1000000)
		return -EINVAL;

	count = device_property_count_u32(dev, table);
	if (count < 4 || count % 2)
		return -EINVAL;

	fg->npoints = count / 2;
	fg->ntc = devm_kzalloc_objs(dev, *fg->ntc, fg->npoints);
	if (!fg->ntc)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, table, (u32 *)fg->ntc, count);
	if (ret)
		return ret;
	for (i = 0; i < fg->npoints; i++) {
		struct mt6356_ntc_point *p = &fg->ntc[i];

		if (p->temp < -50000 || p->temp > 150000 ||
		    p->resistance < 1 || p->resistance > 1000000)
			return -EINVAL;
		/* power_supply reports temperature in tenths of a degree. */
		p->temp /= 100;
		if (i && (p->resistance >= p[-1].resistance || p->temp <= p[-1].temp))
			return -EINVAL;
	}

	return 0;
}

static int mt6356_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct power_supply_config cfg = { .fwnode = dev_fwnode(dev) };
	struct fwnode_handle *battery;
	struct power_supply *psy;
	struct mt6356_fg *fg;
	int ret;

	if (!dev_fwnode(dev))
		return -ENODEV;

	fg = devm_kzalloc_obj(dev, *fg);
	if (!fg)
		return -ENOMEM;
	fg->regmap = chip->regmap;
	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	ret = mt6356_fg_read_properties(dev, fg);
	if (ret)
		return dev_err_probe(dev, ret, "invalid battery sensing parameters\n");

	battery = fwnode_find_reference(dev_fwnode(dev), "monitored-battery", 0);
	if (IS_ERR(battery))
		return dev_err_probe(dev, PTR_ERR(battery), "missing monitored battery\n");

	fg->desc = mt6356_fg_desc;
	if (!fwnode_property_present(battery, "ocv-capacity-table-0"))
		fg->desc.num_properties--;
	fwnode_handle_put(battery);

	fg->vbat = devm_iio_channel_get(dev, "batadc");
	if (IS_ERR(fg->vbat))
		return dev_err_probe(dev, PTR_ERR(fg->vbat), "failed to get battery ADC\n");
	fg->bat_temp = devm_iio_channel_get(dev, "bat-temp");
	if (IS_ERR(fg->bat_temp))
		return dev_err_probe(dev, PTR_ERR(fg->bat_temp), "failed to get thermistor ADC\n");
	fg->vbif = devm_iio_channel_get(dev, "vbif");
	if (IS_ERR(fg->vbif))
		return dev_err_probe(dev, PTR_ERR(fg->vbif), "failed to get reference ADC\n");

	/* Keep counting during system sleep without resetting the accumulator. */
	ret = regmap_update_bits(fg->regmap, MT6356_FGADC_CON0,
				 MT6356_FG_ON | MT6356_FG_SON_SLP_EN, MT6356_FG_ON);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable fuel gauge\n");

	cfg.drv_data = fg;
	psy = devm_power_supply_register(dev, &fg->desc, &cfg);
	return PTR_ERR_OR_ZERO(psy);
}

static const struct of_device_id mt6356_fg_of_match[] = {
	{ .compatible = "mediatek,mt6356-fg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6356_fg_of_match);

static struct platform_driver mt6356_fg_driver = {
	.probe = mt6356_fg_probe,
	.driver = {
		.name = "mt6356-fg",
		.of_match_table = mt6356_fg_of_match,
	},
};
module_platform_driver(mt6356_fg_driver);

MODULE_DESCRIPTION("MediaTek MT6356 battery fuel gauge");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
