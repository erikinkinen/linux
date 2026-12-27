// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiaEn Wu <chiaen_wu@richtek.com>
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/suspend.h>
#include <linux/usb/tcpci.h>
#include <linux/workqueue.h>

#define MT6370_REG_MT_STATUS		0x097
#define MT6370_REG_HIDDENPASCODE1	0x107
#define MT6370_REG_CHG_CTRL1		0x111
#define MT6370_REG_CHG_CTRL2		0x112
#define MT6370_REG_CHG_CTRL3		0x113
#define MT6370_REG_CHG_CTRL4		0x114
#define MT6370_REG_CHG_CTRL5		0x115
#define MT6370_REG_CHG_CTRL6		0x116
#define MT6370_REG_CHG_CTRL7		0x117
#define MT6370_REG_CHG_CTRL8		0x118
#define MT6370_REG_CHG_CTRL9		0x119
#define MT6370_REG_CHG_CTRL10		0x11A
#define MT6370_REG_CHG_CTRL12		0x11C
#define MT6370_REG_CHG_CTRL13		0x11D
#define MT6370_REG_DEVICE_TYPE		0x122
#define MT6370_REG_USB_STATUS1		0x127
#define MT6370_REG_CHGHIDDENCTRL1	0x131
#define MT6370_REG_LG_CONTROL		0x133
#define MT6370_REG_CHGHIDDENCTRL6	0x135
#define MT6370_REG_CHG_STAT		0x14A
#define MT6370_REG_FLED_EN		0x17E
#define MT6370_REG_CHG_STAT1		0x1D0
#define MT6370_REG_CHG_STAT2		0x1D1
#define MT6370_REG_CHG_STAT4		0x1D3
#define MT6370_REG_OVPCTRL_STAT		0x1D8

#define MT6370_VOBST_MASK		GENMASK(7, 2)
#define MT6370_OTG_PIN_EN_MASK		BIT(1)
#define MT6370_OPA_MODE_MASK		BIT(0)
#define MT6370_OTG_OC_MASK		GENMASK(2, 0)
#define MT6370_WDT_EN			BIT(7)
#define MT6370_VBUS_80			BIT(1)
#define MT6370_DISCHARGE		BIT(2)

#define MT6370_MIVR_IBUS_TH_100_mA	100000
#define MT6370_ADC_CHAN_VBUSDIV5	0
#define MT6370_VSAFE0V_MV		800
#define MT6370_ADC_CHAN_IBUS		5
#define MT6370_ADC_CHAN_MAX		9
#define MT6370_USB_DEFAULT_UA		500000U
#define MT6370_INPUT_POLL_MS		5000

enum mt6370_chg_reg_field {
	/* MT6370_REG_CHG_CTRL2 */
	F_TE_EN,
	F_IINLMTSEL, F_CFO_EN, F_CHG_EN,
	/* MT6370_REG_CHG_CTRL3 */
	F_IAICR, F_AICR_EN, F_ILIM_EN,
	/* MT6370_REG_CHG_CTRL4 */
	F_VOREG,
	/* MT6370_REG_CHG_CTRL6 */
	F_VMIVR,
	/* MT6370_REG_CHG_CTRL7 */
	F_ICHG,
	/* MT6370_REG_CHG_CTRL8 */
	F_IPREC,
	/* MT6370_REG_CHG_CTRL9 */
	F_IEOC,
	/* MT6370_REG_CHG_CTRL12 */
	F_TMR_EN,
	/* MT6370_REG_DEVICE_TYPE */
	F_USBCHGEN,
	/* MT6370_REG_USB_STATUS1 */
	F_USB_STAT, F_CHGDET,
	/* MT6370_REG_CHG_STAT */
	F_CHG_STAT, F_BOOST_STAT, F_VBAT_LVL,
	/* MT6370_REG_FLED_EN */
	F_FL_STROBE,
	/* MT6370_REG_CHG_STAT1 */
	F_CHG_MIVR_STAT,
	/* MT6370_REG_CHG_STAT2 */
	F_CHG_VBUSOV_STAT,
	/* MT6370_REG_CHG_STAT4 */
	F_CHG_TMR_STAT,
	/* MT6370_REG_OVPCTRL_STAT */
	F_UVP_D_STAT,
	F_MAX
};

enum mt6370_irq {
	MT6370_IRQ_ATTACH_I = 0,
	MT6370_IRQ_UVP_D_EVT,
	MT6370_IRQ_MIVR,
	MT6370_IRQ_CHG_TMR,
	MT6370_IRQ_CHG_VBUSOV,
	MT6370_IRQ_WDTMR,
	MT6370_IRQ_BST_BATUV,
	MT6370_IRQ_BST_MIDOV,
	MT6370_IRQ_BST_OLP,
	MT6370_IRQ_MAX
};

struct mt6370_priv {
	struct device *dev;
	struct iio_channel *iio_adcs;
	struct mutex attach_lock;
	struct power_supply *psy;
	struct regmap *regmap;
	struct regmap_field *rmap_fields[F_MAX];
	struct regulator_dev *rdev;
	struct gpio_desc *wired_enable;
	struct gpio_desc *wireless_present;
	struct workqueue_struct *wq;
	struct work_struct bc12_work;
	struct delayed_work mivr_dwork;
	struct delayed_work input_work;
	struct delayed_work otg_work;
	struct alarm input_alarm;
	unsigned int irq_nums[MT6370_IRQ_MAX];
	int attach;
	int psy_usb_type;
	u32 otg_oc;
	u32 max_input_ua;
	u32 user_input_ua;
	u32 typec_ua;
	unsigned long input_ready;
	bool pd;
	bool charging;
	bool timer_expired;
	bool suspended;
	bool input_blocked;
	bool sourcing;
	bool wireless_level;
	bool otg_fault;
	bool boost_tripped;
	bool stopping;
};

enum mt6370_usb_status {
	MT6370_USB_STAT_NO_VBUS = 0,
	MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING,
	MT6370_USB_STAT_SDP,
	MT6370_USB_STAT_SDP_NSTD,
	MT6370_USB_STAT_DCP,
	MT6370_USB_STAT_CDP,
	MT6370_USB_STAT_MAX
};

struct mt6370_chg_field {
	const char *name;
	const struct linear_range *range;
	struct reg_field field;
};

enum {
	MT6370_RANGE_F_IAICR = 0,
	MT6370_RANGE_F_VOREG,
	MT6370_RANGE_F_VMIVR,
	MT6370_RANGE_F_ICHG,
	MT6370_RANGE_F_IPREC,
	MT6370_RANGE_F_IEOC,
	MT6370_RANGE_F_MAX
};

static const struct linear_range mt6370_chg_ranges[MT6370_RANGE_F_MAX] = {
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IAICR, 100000, 0x0, 0x3F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VOREG, 3900000, 0x0, 0x51, 10000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VMIVR, 3900000, 0x0, 0x5F, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_ICHG, 900000, 0x08, 0x31, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IPREC, 100000, 0x0, 0x0F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IEOC, 100000, 0x0, 0x0F, 50000),
};

#define MT6370_CHG_FIELD(_fd, _reg, _lsb, _msb)				\
[_fd] = {								\
	.name = #_fd,							\
	.range = NULL,							\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

#define MT6370_CHG_FIELD_RANGE(_fd, _reg, _lsb, _msb)			\
[_fd] = {								\
	.name = #_fd,							\
	.range = &mt6370_chg_ranges[MT6370_RANGE_##_fd],		\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

static const struct mt6370_chg_field mt6370_chg_fields[F_MAX] = {
	MT6370_CHG_FIELD(F_TE_EN, MT6370_REG_CHG_CTRL2, 4, 4),
	MT6370_CHG_FIELD(F_IINLMTSEL, MT6370_REG_CHG_CTRL2, 2, 3),
	MT6370_CHG_FIELD(F_CFO_EN, MT6370_REG_CHG_CTRL2, 1, 1),
	MT6370_CHG_FIELD(F_CHG_EN, MT6370_REG_CHG_CTRL2, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_IAICR, MT6370_REG_CHG_CTRL3, 2, 7),
	MT6370_CHG_FIELD(F_AICR_EN, MT6370_REG_CHG_CTRL3, 1, 1),
	MT6370_CHG_FIELD(F_ILIM_EN, MT6370_REG_CHG_CTRL3, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_VOREG, MT6370_REG_CHG_CTRL4, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_VMIVR, MT6370_REG_CHG_CTRL6, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_ICHG, MT6370_REG_CHG_CTRL7, 2, 7),
	MT6370_CHG_FIELD_RANGE(F_IPREC, MT6370_REG_CHG_CTRL8, 0, 3),
	MT6370_CHG_FIELD_RANGE(F_IEOC, MT6370_REG_CHG_CTRL9, 4, 7),
	MT6370_CHG_FIELD(F_TMR_EN, MT6370_REG_CHG_CTRL12, 1, 1),
	MT6370_CHG_FIELD(F_USBCHGEN, MT6370_REG_DEVICE_TYPE, 7, 7),
	MT6370_CHG_FIELD(F_USB_STAT, MT6370_REG_USB_STATUS1, 4, 6),
	MT6370_CHG_FIELD(F_CHGDET, MT6370_REG_USB_STATUS1, 3, 3),
	MT6370_CHG_FIELD(F_CHG_STAT, MT6370_REG_CHG_STAT, 6, 7),
	MT6370_CHG_FIELD(F_BOOST_STAT, MT6370_REG_CHG_STAT, 3, 3),
	MT6370_CHG_FIELD(F_VBAT_LVL, MT6370_REG_CHG_STAT, 5, 5),
	MT6370_CHG_FIELD(F_FL_STROBE, MT6370_REG_FLED_EN, 2, 2),
	MT6370_CHG_FIELD(F_CHG_MIVR_STAT, MT6370_REG_CHG_STAT1, 6, 6),
	MT6370_CHG_FIELD(F_CHG_VBUSOV_STAT, MT6370_REG_CHG_STAT2, 7, 7),
	MT6370_CHG_FIELD(F_CHG_TMR_STAT, MT6370_REG_CHG_STAT4, 3, 3),
	MT6370_CHG_FIELD(F_UVP_D_STAT, MT6370_REG_OVPCTRL_STAT, 4, 4),
};

static inline int mt6370_chg_field_get(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int *val)
{
	int ret;
	unsigned int reg_val;

	ret = regmap_field_read(priv->rmap_fields[fd], &reg_val);
	if (ret)
		return ret;

	if (mt6370_chg_fields[fd].range)
		return linear_range_get_value(mt6370_chg_fields[fd].range,
					       reg_val, val);

	*val = reg_val;
	return 0;
}

static inline int mt6370_chg_field_set(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int val)
{
	int ret;
	bool f;
	const struct linear_range *r;

	if (mt6370_chg_fields[fd].range) {
		r = mt6370_chg_fields[fd].range;

		if (fd == F_VMIVR) {
			ret = linear_range_get_selector_high(r, val, &val, &f);
			if (ret)
				val = r->max_sel;
		} else {
			linear_range_get_selector_within(r, val, &val);
		}
	}

	return regmap_field_write(priv->rmap_fields[fd], val);
}

enum {
	MT6370_CHG_STAT_READY = 0,
	MT6370_CHG_STAT_CHARGE_IN_PROGRESS,
	MT6370_CHG_STAT_DONE,
	MT6370_CHG_STAT_FAULT,
	MT6370_CHG_STAT_MAX
};

enum {
	MT6370_ATTACH_STAT_DETACH = 0,
	MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12,
	MT6370_ATTACH_STAT_ATTACH_BC12_DONE,
	MT6370_ATTACH_STAT_ATTACH_MAX
};

static int mt6370_chg_otg_of_parse_cb(struct device_node *of,
				      const struct regulator_desc *rdesc,
				      struct regulator_config *rcfg)
{
	struct mt6370_priv *priv = rcfg->driver_data;

	rcfg->ena_gpiod = fwnode_gpiod_get_index(of_fwnode_handle(of),
						 "enable", 0, GPIOD_OUT_LOW |
						 GPIOD_FLAGS_BIT_NONEXCLUSIVE,
						 rdesc->name);
	if (IS_ERR(rcfg->ena_gpiod)) {
		rcfg->ena_gpiod = NULL;
		return 0;
	}

	return regmap_update_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
				  MT6370_OTG_PIN_EN_MASK,
				  MT6370_OTG_PIN_EN_MASK);
}

/*
 * TCPM reports the partner's PD capabilities in USB_TYPE, even when the
 * contract is fixed. ONLINE distinguishes a fixed supply from active PPS
 * and AVS. Only consume fixed 5 V offers on this input path.
 */
static u32 mt6370_typec_current(struct mt6370_priv *priv)
{
	struct power_supply *psy = priv->psy;
	union power_supply_propval val;

	lockdep_assert_held(&priv->attach_lock);

	/* Preserve the last PD classification if the supplier read fails. */
	if (power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_USB_TYPE, &val))
		return 0;
	switch (val.intval) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
	case POWER_SUPPLY_USB_TYPE_PD_SPR_AVS:
	case POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS:
		priv->pd = true;
		break;
	default:
		priv->pd = false;
		if (val.intval != POWER_SUPPLY_USB_TYPE_C)
			return 0;
	}

	if (power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_ONLINE, &val) ||
	    val.intval != 1)
		return 0;
	if (power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val) ||
	    val.intval != 5000000)
		return 0;
	if (power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		return 0;

	if (priv->pd)
		return val.intval >= 100000 && val.intval <= 5000000 ? val.intval : 0;

	/* Default Rp may read zero. BC1.2 alone cannot raise the limit. */
	return val.intval == 1500000 || val.intval == 3000000 ? val.intval : 0;
}

/* Find the pack supplied by this charger without a reverse probe dependency. */
static int mt6370_battery_ready(struct power_supply *psy, void *data)
{
	struct mt6370_priv *priv = data;
	union power_supply_propval val;
	int low, high;

	if (psy == priv->psy)
		return 0;

	/* The class iterator pins the device but not its driver's data. */
	scoped_guard(rwsem_read, &psy->epc_sem) {
		const struct power_supply_battery_info *info = psy->battery_info;

		if (psy->removing || psy->desc->type != POWER_SUPPLY_TYPE_BATTERY ||
		    !psy->supplied_from ||
		    match_string(psy->supplied_from, psy->num_supplies, priv->psy->desc->name) < 0)
			return 0;
		if (!info || info->temp_min == INT_MIN || info->temp_max == INT_MAX ||
		    info->temp_alert_min < info->temp_min ||
		    info->temp_alert_max > info->temp_max ||
		    info->temp_alert_min >= info->temp_alert_max)
			return -EINVAL;

		/* Use the narrower restart window before going to sleep too. */
		if (priv->charging && !priv->suspended) {
			low = info->temp_min;
			high = info->temp_max;
		} else {
			low = info->temp_alert_min;
			high = info->temp_alert_max;
		}
	}

	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_PRESENT, &val) || !val.intval ||
	    power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
		return -ENODATA;

	/* The gauge reports tenths of a degree. */
	return val.intval >= low * 10LL && val.intval < high * 10LL ? 1 : -ERANGE;
}

static bool mt6370_chg_safe(struct mt6370_priv *priv)
{
	unsigned int val;

	if (priv->timer_expired || mt6370_chg_field_get(priv, F_CHG_TMR_STAT, &val))
		return false;
	if (val) {
		priv->timer_expired = true;
		return false;
	}

	if (mt6370_chg_field_get(priv, F_AICR_EN, &val) || !val ||
	    mt6370_chg_field_get(priv, F_IINLMTSEL, &val) || val != 2 ||
	    mt6370_chg_field_get(priv, F_TE_EN, &val) || !val ||
	    mt6370_chg_field_get(priv, F_TMR_EN, &val) || !val ||
	    mt6370_chg_field_get(priv, F_CHG_VBUSOV_STAT, &val) || val ||
	    mt6370_chg_field_get(priv, F_CHG_STAT, &val) || val == MT6370_CHG_STAT_FAULT)
		return false;

	return power_supply_for_each_psy(priv, mt6370_battery_ready) == 1;
}

static int mt6370_chg_apply_input(struct mt6370_priv *priv, u32 typec_ua, bool enable)
{
	u32 limit = min(priv->user_input_ua, typec_ua ?: MT6370_USB_DEFAULT_UA);
	int ret;

	lockdep_assert_held(&priv->attach_lock);

	/* A missing or invalid PD limit cannot authorize even USB default current. */
	if (priv->pd && !typec_ua) {
		enable = false;
		limit = mt6370_chg_ranges[MT6370_RANGE_F_IAICR].min;
	}

	ret = mt6370_chg_field_set(priv, F_IAICR, limit);
	if (!ret)
		ret = mt6370_chg_field_set(priv, F_CHG_EN, enable);
	if (ret) {
		/* Avoid leaving a previous source's higher limit in effect. */
		mt6370_chg_field_set(priv, F_CHG_EN, 0);
		limit = min(limit, MT6370_USB_DEFAULT_UA);
		mt6370_chg_field_set(priv, F_IAICR, limit);
		dev_err_ratelimited(priv->dev, "Failed to set input limit: %d\n", ret);
	}

	priv->typec_ua = ret ? 0 : typec_ua;
	priv->charging = !ret && enable;
	return ret;
}

static int mt6370_chg_vbus_present(struct mt6370_priv *priv)
{
	unsigned int val;
	int ret;

	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &val);
	if (ret || val)
		return ret ?: -EBUSY;

	ret = mt6370_chg_field_get(priv, F_UVP_D_STAT, &val);
	if (ret)
		return ret;

	return !val;
}

static void mt6370_chg_update_attach(struct mt6370_priv *priv, bool online)
{
	lockdep_assert_held(&priv->attach_lock);

	if (priv->stopping || online == !!priv->attach)
		return;

	priv->attach = online;
	if (priv->wired_enable)
		gpiod_set_value_cansleep(priv->wired_enable, online || priv->sourcing);
	priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	priv->input_ready = jiffies + msecs_to_jiffies(300);
	queue_work(priv->wq, &priv->bc12_work);
}

static int mt6370_chg_usb_type(struct mt6370_priv *priv)
{
	lockdep_assert_held(&priv->attach_lock);

	if (!priv->typec_ua)
		return priv->psy_usb_type;
	return priv->pd ? POWER_SUPPLY_USB_TYPE_PD : POWER_SUPPLY_USB_TYPE_C;
}

static void mt6370_chg_input_work(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(to_delayed_work(work), struct mt6370_priv,
					       input_work);
	unsigned long delay = msecs_to_jiffies(MT6370_INPUT_POLL_MS);
	unsigned int old_ua, typec_ua = 0;
	bool changed, was_charging, enable = false;
	int present, old_type, ret;

	mutex_lock(&priv->attach_lock);
	if (priv->suspended || priv->sourcing || priv->otg_fault) {
		mutex_unlock(&priv->attach_lock);
		return;
	}

	old_ua = priv->typec_ua;
	old_type = mt6370_chg_usb_type(priv);
	was_charging = priv->charging;
	present = mt6370_chg_vbus_present(priv);
	if (!present) {
		priv->pd = false;
		priv->timer_expired = false;
		priv->input_blocked = false;
	}
	if (present >= 0)
		mt6370_chg_update_attach(priv, present && !priv->input_blocked);

	if (present > 0 && priv->attach && mt6370_chg_safe(priv)) {
		enable = true;
		typec_ua = mt6370_typec_current(priv);
		/* A confirmed input session ends an earlier OTG fault lockout. */
		if (priv->boost_tripped) {
			union power_supply_propval online;

			if (!power_supply_get_property_from_supplier(priv->psy,
					POWER_SUPPLY_PROP_ONLINE, &online) && online.intval == 1)
				priv->boost_tripped = false;
		}
		/* Apply a lower PD limit immediately, debounce any increase. */
		if (time_before(jiffies, priv->input_ready)) {
			typec_ua = min(typec_ua, MT6370_USB_DEFAULT_UA);
			delay = msecs_to_jiffies(100);
		}
	}

	ret = mt6370_chg_apply_input(priv, typec_ua, enable);
	if (ret || present < 0)
		delay = HZ;
	if (present || ret)
		queue_delayed_work(priv->wq, &priv->input_work, delay);
	changed = old_ua != priv->typec_ua || was_charging != priv->charging ||
		  old_type != mt6370_chg_usb_type(priv);
	mutex_unlock(&priv->attach_lock);

	if (changed)
		power_supply_changed(priv->psy);
}

static void mt6370_chg_external_power_changed(struct power_supply *psy)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);

	guard(mutex)(&priv->attach_lock);
	if (priv->max_input_ua && !priv->suspended)
		mod_delayed_work(priv->wq, &priv->input_work, 0);
}

static void mt6370_chg_bc12_work_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						bc12_work);
	int ret;
	bool rpt_psy = false;
	unsigned int attach, usb_stat;

	mutex_lock(&priv->attach_lock);
	attach = priv->attach;

	switch (attach) {
	case MT6370_ATTACH_STAT_DETACH:
		usb_stat = 0;
		break;
	case MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12:
		ret = mt6370_chg_field_set(priv, F_USBCHGEN, attach);
		if (ret)
			dev_err(priv->dev, "Failed to enable USB CHG EN\n");
		goto bc12_work_func_out;
	case MT6370_ATTACH_STAT_ATTACH_BC12_DONE:
		ret = mt6370_chg_field_get(priv, F_USB_STAT, &usb_stat);
		if (ret) {
			dev_err(priv->dev, "Failed to get USB status\n");
			goto bc12_work_func_out;
		}
		break;
	default:
		dev_err(priv->dev, "Invalid attach state\n");
		goto bc12_work_func_out;
	}

	rpt_psy = true;

	switch (usb_stat) {
	case MT6370_USB_STAT_SDP:
	case MT6370_USB_STAT_SDP_NSTD:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6370_USB_STAT_DCP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6370_USB_STAT_CDP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case MT6370_USB_STAT_NO_VBUS:
	case MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING:
	default:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}

bc12_work_func_out:
	mutex_unlock(&priv->attach_lock);

	if (rpt_psy)
		power_supply_changed(priv->psy);
}

static int mt6370_chg_toggle_cfo(struct mt6370_priv *priv)
{
	int ret;
	unsigned int fl_strobe;

	/* check if flash led in strobe mode */
	ret = mt6370_chg_field_get(priv, F_FL_STROBE, &fl_strobe);
	if (ret) {
		dev_err(priv->dev, "Failed to get FL_STROBE_EN\n");
		return ret;
	}

	if (fl_strobe) {
		dev_err(priv->dev, "Flash led is still in strobe mode\n");
		return -EINVAL;
	}

	/* cfo off */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable CFO_EN\n");
		return ret;
	}

	/* cfo on */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 1);
	if (ret)
		dev_err(priv->dev, "Failed to enable CFO_EN\n");

	return ret;
}

static int mt6370_chg_read_adc_chan(struct mt6370_priv *priv, unsigned int chan,
				    int *val)
{
	int ret;

	if (chan >= MT6370_ADC_CHAN_MAX)
		return -EINVAL;

	ret = iio_read_channel_processed(&priv->iio_adcs[chan], val);
	if (ret)
		dev_err(priv->dev, "Failed to read ADC\n");

	return ret;
}

static void mt6370_chg_mivr_dwork_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						mivr_dwork.work);
	int ret;
	unsigned int mivr_stat, ibus;

	ret = mt6370_chg_field_get(priv, F_CHG_MIVR_STAT, &mivr_stat);
	if (ret) {
		dev_err(priv->dev, "Failed to get mivr state\n");
		goto mivr_handler_out;
	}

	if (!mivr_stat)
		goto mivr_handler_out;

	ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_IBUS, &ibus);
	if (ret) {
		dev_err(priv->dev, "Failed to get ibus\n");
		goto mivr_handler_out;
	}

	if (ibus < MT6370_MIVR_IBUS_TH_100_mA) {
		guard(mutex)(&priv->attach_lock);
		if (priv->sourcing || priv->otg_fault || priv->stopping || priv->suspended)
			goto mivr_handler_out;
		ret = mt6370_chg_toggle_cfo(priv);
		if (ret)
			dev_err(priv->dev, "Failed to toggle cfo\n");
	}

mivr_handler_out:
	enable_irq(priv->irq_nums[MT6370_IRQ_MIVR]);
	pm_relax(priv->dev);
}

static void mt6370_chg_pwr_rdy_check(struct mt6370_priv *priv)
{
	int present;

	guard(mutex)(&priv->attach_lock);
	if (priv->max_input_ua) {
		if (!priv->suspended && !priv->sourcing && !priv->otg_fault) {
			priv->input_ready = jiffies + msecs_to_jiffies(300);
			mt6370_chg_apply_input(priv, 0, false);
			mod_delayed_work(priv->wq, &priv->input_work, 0);
		}
		return;
	}

	present = mt6370_chg_vbus_present(priv);
	if (present >= 0)
		mt6370_chg_update_attach(priv, present);
	else if (present != -EBUSY)
		dev_err(priv->dev, "Failed to get VBUS state: %d\n", present);
}

static int mt6370_chg_get_online(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	mutex_lock(&priv->attach_lock);
	val->intval = !!priv->attach;
	mutex_unlock(&priv->attach_lock);

	return 0;
}

static int mt6370_chg_get_status(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	int ret;
	unsigned int chg_stat;
	union power_supply_propval online;

	ret = mt6370_chg_get_online(priv, &online);
	if (ret) {
		dev_err(priv->dev, "Failed to get online status\n");
		return ret;
	}

	if (!online.intval) {
		val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;

	switch (chg_stat) {
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_FAULT:
		val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return ret;
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		val->intval = POWER_SUPPLY_STATUS_CHARGING;
		return ret;
	case MT6370_CHG_STAT_DONE:
		val->intval = POWER_SUPPLY_STATUS_FULL;
		return ret;
	default:
		val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		return ret;
	}
}

static int mt6370_chg_get_charge_type(struct mt6370_priv *priv,
				      union power_supply_propval *val)
{
	int type, ret;
	unsigned int chg_stat, vbat_lvl;

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;

	ret = mt6370_chg_field_get(priv, F_VBAT_LVL, &vbat_lvl);
	if (ret)
		return ret;

	switch (chg_stat) {
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		if (vbat_lvl)
			type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_DONE:
	case MT6370_CHG_STAT_FAULT:
	default:
		type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	val->intval = type;

	return 0;
}

static int mt6370_chg_set_online(struct mt6370_priv *priv,
				 const union power_supply_propval *val)
{
	guard(mutex)(&priv->attach_lock);
	if (priv->suspended)
		return -EBUSY;

	if (!priv->max_input_ua) {
		mt6370_chg_update_attach(priv, !!val->intval);
		return 0;
	}

	priv->input_blocked = !val->intval;
	mod_delayed_work(priv->wq, &priv->input_work, 0);
	return 0;
}

static int mt6370_chg_set_input_limit(struct mt6370_priv *priv, int ua)
{
	int ret;

	if (!priv->max_input_ua)
		return mt6370_chg_field_set(priv, F_IAICR, ua);

	if (ua < 100000 || ua > priv->max_input_ua)
		return -EINVAL;

	guard(mutex)(&priv->attach_lock);
	if (priv->suspended)
		return -EBUSY;

	/* Apply a lower cap now. Revalidate the source before raising it. */
	if (ua > priv->user_input_ua) {
		priv->user_input_ua = ua;
		mod_delayed_work(priv->wq, &priv->input_work, 0);
		return 0;
	}

	priv->user_input_ua = ua;
	ret = mt6370_chg_apply_input(priv, priv->typec_ua, priv->charging);
	if (ret)
		mod_delayed_work(priv->wq, &priv->input_work, HZ);

	return ret;
}

static int mt6370_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_get_online(priv, val);
	case POWER_SUPPLY_PROP_STATUS:
		return mt6370_chg_get_status(priv, val);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return mt6370_chg_get_charge_type(priv, val);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_ICHG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_ICHG]);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6370_chg_field_get(priv, F_VOREG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_VOREG]);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_field_get(priv, F_IAICR, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_get(priv, F_VMIVR, &val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_IPREC, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_get(priv, F_IEOC, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		mutex_lock(&priv->attach_lock);
		val->intval = mt6370_chg_usb_type(priv);
		mutex_unlock(&priv->attach_lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static int mt6370_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_set_online(priv, val);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6370_chg_field_set(priv, F_ICHG, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6370_chg_field_set(priv, F_VOREG, val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_set_input_limit(priv, val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_set(priv, F_VMIVR, val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_set(priv, F_IPREC, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_set(priv, F_IEOC, val->intval);
	default:
		return -EINVAL;
	}
}

static int mt6370_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property mt6370_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc mt6370_chg_psy_desc = {
	.name = "mt6370-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = mt6370_chg_properties,
	.num_properties = ARRAY_SIZE(mt6370_chg_properties),
	.get_property = mt6370_chg_get_property,
	.set_property = mt6370_chg_set_property,
	.property_is_writeable = mt6370_chg_property_is_writeable,
	.external_power_changed = mt6370_chg_external_power_changed,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
};

/*
 * The wireless receiver shares the wired rail. Its DC indication can
 * remain high even with VBUS at zero and the receiver unpowered. Check
 * the rail itself on both sides of wired path selection, and abort on
 * any change of the DC indication. TCPCI VBUS-present alone has a much
 * higher threshold than vSafe0V.
 */
static int mt6370_otg_check_bus(struct mt6370_priv *priv)
{
	unsigned int val;
	int ret, mv;

	ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_VBUSDIV5, &mv);
	if (ret)
		return ret;
	if (mv < 0 || mv >= MT6370_VSAFE0V_MV)
		return -EBUSY;
	ret = gpiod_get_value_cansleep(priv->wireless_present);
	if (ret != priv->wireless_level)
		return ret < 0 ? ret : -EBUSY;

	ret = mt6370_chg_vbus_present(priv);
	if (ret)
		return ret < 0 ? ret : -EBUSY;
	ret = regmap_read(priv->regmap, TCPC_POWER_STATUS, &val);
	if (ret || val & TCPC_POWER_STATUS_VBUS_PRES)
		return ret ?: -EBUSY;
	ret = regmap_read(priv->regmap, MT6370_REG_MT_STATUS, &val);
	if (ret || !(val & MT6370_VBUS_80))
		return ret ?: -EBUSY;

	return 0;
}

/* The MT6370 gate slew and discharge controls share a protected bank. */
static int mt6370_otg_unlock(struct mt6370_priv *priv)
{
	static const u8 sequence[] = { 0x96, 0x69, 0xc3, 0x3c };

	lockdep_assert_held(&priv->attach_lock);
	return regmap_bulk_write(priv->regmap, MT6370_REG_HIDDENPASCODE1,
				 sequence, sizeof(sequence));
}

static int mt6370_otg_lock(struct mt6370_priv *priv)
{
	int ret;

	ret = regmap_write(priv->regmap, MT6370_REG_HIDDENPASCODE1, 0);
	if (ret)
		regmap_write(priv->regmap, MT6370_REG_HIDDENPASCODE1, 0);
	return ret;
}

static int mt6370_otg_discharge(struct mt6370_priv *priv, bool pulse)
{
	struct regmap *map = priv->regmap;
	unsigned int val;
	int i, err, ret = 0;

	if (pulse) {
		ret = regmap_set_bits(map, MT6370_REG_CHGHIDDENCTRL1, MT6370_DISCHARGE);
		msleep(50);
	}

	/* A failed write may have reached the hardware. Always clear and verify. */
	for (i = 0; i < 3; i++) {
		err = regmap_clear_bits(map, MT6370_REG_CHGHIDDENCTRL1, MT6370_DISCHARGE);
		if (!err)
			err = regmap_read(map, MT6370_REG_CHGHIDDENCTRL1, &val);
		if (!err && !(val & MT6370_DISCHARGE))
			return ret;
	}

	return err ?: -EIO;
}

static int mt6370_otg_stop(struct mt6370_priv *priv)
{
	struct regmap *map = priv->regmap;
	bool unlocked;
	int ret, err, enabled;

	ret = mt6370_otg_unlock(priv);
	unlocked = !ret;
	err = regulator_set_current_limit_regmap(priv->rdev, 500000, 500000);
	ret = ret ?: err;
	if (unlocked) {
		err = regmap_write(map, MT6370_REG_LG_CONTROL, 0x73);
		ret = ret ?: err;
	}

	/* Always remove drive, even if the workaround registers failed. */
	err = regulator_disable_regmap(priv->rdev);
	if (err)
		err = regulator_disable_regmap(priv->rdev);
	ret = ret ?: err;
	msleep(20);
	enabled = regulator_is_enabled_regmap(priv->rdev);
	if (enabled) {
		ret = ret ?: (enabled < 0 ? enabled : -EIO);
		goto out;
	}

	if (unlocked) {
		bool pulse = priv->sourcing && !priv->otg_fault && !priv->boost_tripped;

		err = regmap_write(map, MT6370_REG_CHGHIDDENCTRL6, 0x0f);
		ret = ret ?: err;
		/* Never bleed a connected external supply during error recovery. */
		if (pulse)
			pulse = gpiod_get_value_cansleep(priv->wireless_present) ==
				priv->wireless_level;
		err = mt6370_otg_discharge(priv, pulse);
		ret = ret ?: err;
	}
	/* Drive is off. A delayed cleanup retry must not pulse discharge again. */
	priv->sourcing = false;
	err = regmap_clear_bits(map, MT6370_REG_CHG_CTRL13, MT6370_WDT_EN);
	ret = ret ?: err;
out:
	err = mt6370_otg_lock(priv);
	ret = ret ?: err;
	if (!ret) {
		ret = gpiod_set_value_cansleep(priv->wired_enable, 0);
		if (ret)
			ret = gpiod_set_value_cansleep(priv->wired_enable, 0);
	}
	if (!ret) {
		priv->otg_fault = false;
		if (!priv->stopping)
			mod_delayed_work(priv->wq, &priv->input_work, 0);
	} else {
		priv->otg_fault = true;
		dev_err_ratelimited(priv->dev, "Failed to shut down OTG: %d\n", ret);
		if (!priv->stopping)
			mod_delayed_work(priv->wq, &priv->otg_work, msecs_to_jiffies(100));
	}
	return ret;
}

static int mt6370_otg_enable(struct regulator_dev *rdev)
{
	struct mt6370_priv *priv = rdev_get_drvdata(rdev);
	struct regmap *map = priv->regmap;
	int ret, err;

	if (!priv->wired_enable)
		return regulator_enable_regmap(rdev);

	guard(mutex)(&priv->attach_lock);
	if (priv->stopping || priv->suspended || priv->otg_fault ||
	    priv->sourcing || priv->boost_tripped)
		return -EBUSY;
	ret = gpiod_get_value_cansleep(priv->wireless_present);
	if (ret < 0)
		return ret;
	priv->wireless_level = ret;
	ret = mt6370_otg_check_bus(priv);
	if (ret)
		return ret;
	ret = mt6370_chg_apply_input(priv, 0, false);
	if (ret)
		return ret;
	if (!mt6370_chg_safe(priv))
		return -EPERM;
	ret = mt6370_chg_field_set(priv, F_USBCHGEN, 0);
	if (ret)
		return ret;

	mt6370_chg_update_attach(priv, false);
	ret = gpiod_set_value_cansleep(priv->wired_enable, 1);
	if (ret) {
		gpiod_set_value_cansleep(priv->wired_enable, 0);
		return ret;
	}
	ret = mt6370_otg_unlock(priv);
	if (ret)
		goto out;
	ret = mt6370_otg_discharge(priv, false);
	if (ret)
		goto out;
	ret = regulator_set_current_limit_regmap(rdev, 500000, 500000);
	if (ret)
		goto out;
	ret = regmap_write(map, MT6370_REG_LG_CONTROL, 0x7c);
	if (ret)
		goto out;
	ret = regmap_set_bits(map, MT6370_REG_CHG_CTRL13, MT6370_WDT_EN);
	if (ret)
		goto out;
	ret = mt6370_otg_check_bus(priv);
	if (ret)
		goto out;

	priv->sourcing = true;
	ret = regulator_enable_regmap(rdev);
	if (ret)
		goto out;
	msleep(20);
	ret = regulator_is_enabled_regmap(rdev);
	if (ret <= 0) {
		ret = ret ?: -EIO;
		goto out;
	}
	ret = regmap_write(map, MT6370_REG_CHGHIDDENCTRL6, 0);
	if (!ret)
		ret = regulator_set_current_limit_regmap(rdev, priv->otg_oc, priv->otg_oc);
out:
	err = mt6370_otg_lock(priv);
	ret = ret ?: err;
	if (ret) {
		if (priv->sourcing)
			priv->boost_tripped = true;
		mt6370_otg_stop(priv);
	} else {
		mod_delayed_work(priv->wq, &priv->otg_work, HZ);
	}
	return ret;
}

static int mt6370_otg_is_enabled(struct regulator_dev *rdev)
{
	struct mt6370_priv *priv = rdev_get_drvdata(rdev);
	int ret;

	if (!priv->wired_enable)
		return regulator_is_enabled_regmap(rdev);

	guard(mutex)(&priv->attach_lock);
	ret = regulator_is_enabled_regmap(rdev);
	/* Do not let the regulator core adopt an unverified running boost. */
	if (ret > 0 && (!priv->sourcing || priv->otg_fault || priv->boost_tripped))
		return -EIO;
	return ret;
}

static int mt6370_otg_disable(struct regulator_dev *rdev)
{
	struct mt6370_priv *priv = rdev_get_drvdata(rdev);

	if (!priv->wired_enable)
		return regulator_disable_regmap(rdev);

	guard(mutex)(&priv->attach_lock);
	if (!priv->sourcing && !priv->otg_fault)
		return regulator_disable_regmap(rdev);
	return mt6370_otg_stop(priv);
}

static int mt6370_set_boost_limit(struct regulator_dev *rdev, int min_ua, int max_ua)
{
	struct mt6370_priv *priv = rdev_get_drvdata(rdev);
	int ret;

	guard(mutex)(&priv->attach_lock);
	ret = regulator_set_current_limit_regmap(rdev, min_ua, max_ua);
	if (ret || !priv->wired_enable)
		return ret;

	/* Remember the operating limit across the 500 mA soft start. */
	ret = regulator_get_current_limit_regmap(rdev);
	if (ret < 0)
		return ret;
	priv->otg_oc = ret;
	return 0;
}

static void mt6370_boost_work(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(to_delayed_work(work), struct mt6370_priv,
					       otg_work);

	guard(mutex)(&priv->attach_lock);
	if (priv->stopping)
		return;
	if (priv->otg_fault) {
		mt6370_otg_stop(priv);
		return;
	}
	if (!priv->sourcing)
		return;

	/* Reading CHG_STAT during the pack check also services the watchdog. */
	if (gpiod_get_value_cansleep(priv->wireless_present) != priv->wireless_level ||
	    regulator_is_enabled_regmap(priv->rdev) != 1 || !mt6370_chg_safe(priv)) {
		dev_err_ratelimited(priv->dev, "OTG power check failed, disabling boost\n");
		priv->boost_tripped = true;
		mt6370_otg_stop(priv);
		return;
	}

	queue_delayed_work(priv->wq, &priv->otg_work, msecs_to_jiffies(MT6370_INPUT_POLL_MS));
}

static irqreturn_t mt6370_boost_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	unsigned int val;

	guard(mutex)(&priv->attach_lock);
	if (!priv->sourcing || priv->stopping)
		return IRQ_HANDLED;

	if (irq == priv->irq_nums[MT6370_IRQ_WDTMR] &&
	    !regmap_read(priv->regmap, MT6370_REG_CHG_STAT, &val))
		return IRQ_HANDLED;

	dev_err_ratelimited(priv->dev, "OTG fault IRQ %d, disabling boost\n", irq);
	priv->boost_tripped = true;
	mt6370_otg_stop(priv);
	return IRQ_HANDLED;
}

static const struct regulator_ops mt6370_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = mt6370_otg_enable,
	.disable = mt6370_otg_disable,
	.is_enabled = mt6370_otg_is_enabled,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = mt6370_set_boost_limit,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const u32 mt6370_chg_otg_oc_ma[] = {
	500000, 700000, 1100000, 1300000, 1800000, 2100000, 2400000,
};

static const struct regulator_desc mt6370_chg_otg_rdesc = {
	.of_match = "usb-otg-vbus-regulator",
	.of_parse_cb = mt6370_chg_otg_of_parse_cb,
	.name = "mt6370-usb-otg-vbus",
	.ops = &mt6370_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4425000,
	.uV_step = 25000,
	.n_voltages = 57,
	.vsel_reg = MT6370_REG_CHG_CTRL5,
	.vsel_mask = MT6370_VOBST_MASK,
	.enable_reg = MT6370_REG_CHG_CTRL1,
	.enable_mask = MT6370_OPA_MODE_MASK,
	.curr_table = mt6370_chg_otg_oc_ma,
	.n_current_limits = ARRAY_SIZE(mt6370_chg_otg_oc_ma),
	.csel_reg = MT6370_REG_CHG_CTRL10,
	.csel_mask = MT6370_OTG_OC_MASK,
};

static int mt6370_chg_init_rmap_fields(struct mt6370_priv *priv)
{
	int i;
	const struct mt6370_chg_field *fds = mt6370_chg_fields;

	for (i = 0; i < F_MAX; i++) {
		priv->rmap_fields[i] = devm_regmap_field_alloc(priv->dev,
							       priv->regmap,
							       fds[i].field);
		if (IS_ERR(priv->rmap_fields[i]))
			return dev_err_probe(priv->dev,
					PTR_ERR(priv->rmap_fields[i]),
					"Failed to allocate regmapfield[%s]\n",
					fds[i].name);
	}

	return 0;
}

static int mt6370_chg_init_setting(struct mt6370_priv *priv)
{
	int ret;

	if (priv->max_input_ua) {
		guard(mutex)(&priv->attach_lock);
		ret = mt6370_chg_apply_input(priv, 0, false);
		if (ret)
			return ret;
		ret = mt6370_chg_field_set(priv, F_AICR_EN, 1);
		if (ret)
			return ret;
	}

	/* Disable usb_chg_en */
	ret = mt6370_chg_field_set(priv, F_USBCHGEN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable usb_chg_en\n");
		return ret;
	}

	/* Disable input current limit */
	ret = mt6370_chg_field_set(priv, F_ILIM_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable input current limit\n");
		return ret;
	}

	/* ICHG/IEOC Workaround, ICHG can not be set less than 900mA */
	ret = mt6370_chg_field_set(priv, F_ICHG, 900000);
	if (ret) {
		dev_err(priv->dev, "Failed to set ICHG to 900mA");
		return ret;
	}

	/* Change input current limit selection to using IAICR results */
	ret = mt6370_chg_field_set(priv, F_IINLMTSEL, 2);
	if (ret) {
		dev_err(priv->dev, "Failed to set IINLMTSEL\n");
		return ret;
	}

	/* Keep the programmed termination current. Wait for a pack sample. */
	if (priv->max_input_ua)
		return mt6370_chg_field_set(priv, F_TE_EN, 1);

	ret = mt6370_chg_field_set(priv, F_CHG_EN, 1);
	if (ret)
		dev_err(priv->dev, "Failed to enable charging\n");

	return ret;
}

#define MT6370_CHG_DT_PROP_DECL(_name, _type, _field)	\
{							\
	.name = "mediatek,chg-" #_name,			\
	.type = MT6370_PARSE_TYPE_##_type,		\
	.fd = _field,					\
}

static int mt6370_chg_init_otg_regulator(struct mt6370_priv *priv)
{
	struct regulator_config rcfg = {
		.dev = priv->dev,
		.regmap = priv->regmap,
		.driver_data = priv,
	};

	priv->rdev = devm_regulator_register(priv->dev, &mt6370_chg_otg_rdesc,
					     &rcfg);

	return PTR_ERR_OR_ZERO(priv->rdev);
}

static int mt6370_chg_init_psy(struct mt6370_priv *priv)
{
	struct power_supply_config cfg = {
		.drv_data = priv,
		.fwnode = dev_fwnode(priv->dev),
	};

	priv->psy = devm_power_supply_register(priv->dev, &mt6370_chg_psy_desc,
					       &cfg);

	return PTR_ERR_OR_ZERO(priv->psy);
}

static irqreturn_t mt6370_attach_i_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	unsigned int otg_en;
	int ret;

	/* Check in OTG mode or not */
	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &otg_en);
	if (ret) {
		dev_err(priv->dev, "Failed to get OTG state\n");
		return IRQ_NONE;
	}

	if (otg_en)
		return IRQ_HANDLED;

	mutex_lock(&priv->attach_lock);
	if (priv->attach && !priv->stopping) {
		priv->attach = MT6370_ATTACH_STAT_ATTACH_BC12_DONE;
		queue_work(priv->wq, &priv->bc12_work);
	}
	mutex_unlock(&priv->attach_lock);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_uvp_d_evt_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	mt6370_chg_pwr_rdy_check(priv);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_mivr_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	pm_stay_awake(priv->dev);
	disable_irq_nosync(priv->irq_nums[MT6370_IRQ_MIVR]);
	schedule_delayed_work(&priv->mivr_dwork, msecs_to_jiffies(200));

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_chg_fault_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	bool timer = irq == priv->irq_nums[MT6370_IRQ_CHG_TMR];
	unsigned int active;
	int ret;

	scoped_guard(mutex, &priv->attach_lock) {
		if (priv->stopping || priv->suspended)
			return IRQ_HANDLED;

		/* Only a confirmed timeout needs an unplug before restart. */
		ret = mt6370_chg_field_get(priv, timer ? F_CHG_TMR_STAT :
					   F_CHG_VBUSOV_STAT, &active);
		if (ret || active) {
			if (timer && !ret)
				priv->timer_expired = true;
			if (priv->sourcing) {
				priv->boost_tripped = true;
				mt6370_otg_stop(priv);
			}
			mt6370_chg_apply_input(priv, 0, false);
		}

		/* Recheck the cable, fault status and pack before restarting. */
		mod_delayed_work(priv->wq, &priv->input_work, 0);
	}

	power_supply_changed(priv->psy);
	return IRQ_HANDLED;
}

#define MT6370_CHG_IRQ(_name)						\
{									\
	.name = #_name,							\
	.handler = mt6370_##_name##_handler,				\
}

static int mt6370_chg_init_irq(struct mt6370_priv *priv)
{
	int i, ret;
	const struct {
		char *name;
		irq_handler_t handler;
	} mt6370_chg_irqs[] = {
		MT6370_CHG_IRQ(attach_i),
		MT6370_CHG_IRQ(uvp_d_evt),
		MT6370_CHG_IRQ(mivr),
		[MT6370_IRQ_CHG_TMR] = { "chg_tmr", mt6370_chg_fault_handler },
		[MT6370_IRQ_CHG_VBUSOV] = { "chg_vbusov", mt6370_chg_fault_handler },
		[MT6370_IRQ_WDTMR] = { "wdtmr", mt6370_boost_handler },
		[MT6370_IRQ_BST_BATUV] = { "bst_batuv", mt6370_boost_handler },
		[MT6370_IRQ_BST_MIDOV] = { "bst_midov", mt6370_boost_handler },
		[MT6370_IRQ_BST_OLP] = { "bst_olp", mt6370_boost_handler },
	};

	for (i = 0; i < ARRAY_SIZE(mt6370_chg_irqs); i++) {
		if (i >= MT6370_IRQ_WDTMR) {
			if (!priv->wired_enable)
				continue;
		} else if (i >= MT6370_IRQ_CHG_TMR &&
		    (!priv->max_input_ua ||
		     device_property_match_string(priv->dev, "interrupt-names",
						  mt6370_chg_irqs[i].name) < 0))
			continue;

		ret = platform_get_irq_byname(to_platform_device(priv->dev),
					      mt6370_chg_irqs[i].name);
		if (ret < 0)
			return ret;

		priv->irq_nums[i] = ret;
		ret = devm_request_threaded_irq(priv->dev, ret, NULL,
						mt6370_chg_irqs[i].handler,
						IRQF_TRIGGER_FALLING,
						dev_name(priv->dev), priv);
		if (ret)
			return ret;
	}

	return 0;
}

static void mt6370_chg_wake(struct alarm *alarm, ktime_t now)
{
	pm_system_wakeup();
}

static int mt6370_chg_prepare(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);
	u32 typec_ua = 0;
	bool keep;
	int ret;

	if (!priv->max_input_ua)
		return 0;

	/*
	 * Arm the temperature check before alarmtimer programs the RTC in
	 * its suspend callback. A cable change while asleep must never
	 * inherit a raised input limit.
	 */
	guard(mutex)(&priv->attach_lock);
	if (priv->sourcing || priv->otg_fault)
		return -EBUSY;

	/* A lower PD limit may still be queued on input_work. */
	if (priv->charging)
		typec_ua = min(mt6370_typec_current(priv), MT6370_USB_DEFAULT_UA);
	priv->suspended = true;
	keep = pm_suspend_in_progress() && alarmtimer_has_rtcdev() &&
	       priv->charging && priv->attach && !priv->input_blocked &&
	       (!priv->pd || typec_ua) &&
	       mt6370_chg_vbus_present(priv) > 0 && mt6370_chg_safe(priv) &&
	       alarm_start_timer(&priv->input_alarm, ktime_set(10, 0), true);
	ret = mt6370_chg_apply_input(priv, typec_ua, keep);
	if (ret) {
		alarm_cancel(&priv->input_alarm);
		priv->suspended = false;
		mod_delayed_work(priv->wq, &priv->input_work, 0);
		return ret;
	}
	cancel_delayed_work(&priv->input_work);
	return 0;
}

static void mt6370_chg_complete(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);

	if (priv->max_input_ua) {
		guard(mutex)(&priv->attach_lock);
		alarm_cancel(&priv->input_alarm);
		priv->suspended = false;
		priv->input_ready = jiffies + msecs_to_jiffies(300);
		mod_delayed_work(priv->wq, &priv->input_work, 0);
	}
}

static const struct dev_pm_ops mt6370_chg_pm_ops = {
	.prepare = mt6370_chg_prepare,
	.complete = mt6370_chg_complete,
};

static void mt6370_chg_stop(void *data)
{
	struct mt6370_priv *priv = data;

	mutex_lock(&priv->attach_lock);
	priv->suspended = true;
	priv->stopping = true;
	if (priv->sourcing || priv->otg_fault)
		mt6370_otg_stop(priv);
	if (priv->max_input_ua) {
		alarm_cancel(&priv->input_alarm);
		mt6370_chg_apply_input(priv, 0, false);
	}
	mutex_unlock(&priv->attach_lock);

	cancel_delayed_work_sync(&priv->input_work);
	cancel_delayed_work_sync(&priv->otg_work);
	cancel_work_sync(&priv->bc12_work);
}

static void mt6370_chg_shutdown(struct platform_device *pdev)
{
	mt6370_chg_stop(platform_get_drvdata(pdev));
}

static int mt6370_chg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6370_priv *priv;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;

	priv->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	ret = mt6370_chg_init_rmap_fields(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init regmap fields\n");

	platform_set_drvdata(pdev, priv);

	priv->iio_adcs = devm_iio_channel_get_all(priv->dev);
	if (IS_ERR(priv->iio_adcs))
		return dev_err_probe(dev, PTR_ERR(priv->iio_adcs),
				     "Failed to get iio adc\n");

	ret = devm_mutex_init(dev, &priv->attach_lock);
	if (ret)
		return ret;

	priv->attach = MT6370_ATTACH_STAT_DETACH;
	priv->suspended = true;
	if (device_property_present(dev, "input-current-limit-microamp")) {
		ret = device_property_read_u32(dev, "input-current-limit-microamp",
					       &priv->max_input_ua);
		if (ret || priv->max_input_ua < 100000 || priv->max_input_ua > 3250000 ||
		    !device_property_present(dev, "power-supplies"))
			return dev_err_probe(dev, -EINVAL, "Invalid USB input configuration\n");
		priv->user_input_ua = priv->max_input_ua;
		alarm_init(&priv->input_alarm, ALARM_BOOTTIME, mt6370_chg_wake);
	}

	priv->wq = devm_alloc_ordered_workqueue(dev, "%s", 0, dev_name(priv->dev));
	if (!priv->wq)
		return -ENOMEM;

	INIT_WORK(&priv->bc12_work, mt6370_chg_bc12_work_func);
	INIT_DELAYED_WORK(&priv->input_work, mt6370_chg_input_work);
	INIT_DELAYED_WORK(&priv->otg_work, mt6370_boost_work);

	ret = devm_delayed_work_autocancel(dev, &priv->mivr_dwork, mt6370_chg_mivr_dwork_func);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init mivr delayed work\n");

	ret = mt6370_chg_init_setting(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init mt6370 charger setting\n");

	ret = mt6370_chg_init_psy(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init psy\n");

	priv->wired_enable = devm_gpiod_get_optional(dev, "wired-enable", GPIOD_OUT_LOW);
	if (IS_ERR(priv->wired_enable))
		return dev_err_probe(dev, PTR_ERR(priv->wired_enable), "Missing wired path\n");
	if (priv->wired_enable) {
		if (!priv->max_input_ua)
			return dev_err_probe(dev, -EINVAL, "Missing input policy\n");
		priv->wireless_present = devm_gpiod_get(dev, "wireless-present", GPIOD_IN);
		if (IS_ERR(priv->wireless_present))
			return dev_err_probe(dev, PTR_ERR(priv->wireless_present),
					     "Missing wireless detection\n");
		ret = regmap_clear_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
					MT6370_OTG_PIN_EN_MASK | MT6370_OPA_MODE_MASK);
		if (ret)
			return ret;
	}

	ret = mt6370_chg_init_otg_regulator(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init OTG regulator\n");

	ret = devm_add_action_or_reset(dev, mt6370_chg_stop, priv);
	if (ret)
		return ret;

	ret = mt6370_chg_init_irq(priv);
	if (ret)
		return ret;

	if (priv->wired_enable) {
		int irq = gpiod_to_irq(priv->wireless_present);

		if (irq < 0)
			return irq;
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6370_boost_handler,
						IRQF_ONESHOT | IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING,
						"mt6370-wireless-present", priv);
		if (ret)
			return dev_err_probe(dev, ret, "Missing wireless IRQ\n");
	}

	scoped_guard(mutex, &priv->attach_lock)
		priv->suspended = false;

	mt6370_chg_pwr_rdy_check(priv);

	return 0;
}

static const struct of_device_id mt6370_chg_of_match[] = {
	{ .compatible = "mediatek,mt6370-charger", },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_chg_of_match);

static struct platform_driver mt6370_chg_driver = {
	.probe = mt6370_chg_probe,
	.shutdown = mt6370_chg_shutdown,
	.driver = {
		.name = "mt6370-charger",
		.pm = pm_sleep_ptr(&mt6370_chg_pm_ops),
		.of_match_table = mt6370_chg_of_match,
	},
};
module_platform_driver(mt6370_chg_driver);

MODULE_AUTHOR("ChiaEn Wu <chiaen_wu@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6370 Charger Driver");
MODULE_LICENSE("GPL v2");
MODULE_IMPORT_NS("IIO_CONSUMER");
