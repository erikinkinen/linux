// SPDX-License-Identifier: GPL-2.0-only
/*
* Copyright (c) 2014-2015 MediaTek Inc.
* Author: Tianping.Fang <tianping.fang@mediatek.com>
*/

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6356/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6358/registers.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/reboot.h>
#include <linux/rtc.h>
#include <linux/mfd/mt6397/rtc.h>

#define MT6356_RTC_PROT_UNLOCK1		0x586a
#define MT6356_RTC_PROT_UNLOCK2		0x9136

#define MT6356_SRCLKEN_IN0_HW_MODE	BIT(1)
#define MT6356_SRCLKEN_IN1_HW_MODE	BIT(3)
#define MT6356_EOSC_CALI_TD		GENMASK(7, 5)
#define MT6356_EOSC_CALI_8S		6
#define MT6356_RTC_BBPU_AUTO		BIT(3)
#define MT6356_RTC_AL_SEC_AUTO_PDN_SEL	BIT(6)
#define MT6356_RTC_AL_SEC_2SEC_EN	BIT(8)
#define MT6356_RTC_AL_YEA_K_EOSC	GENMASK(10, 8)
#define MT6356_RTC_OSC32CON_UNLOCK1	0x1a57
#define MT6356_RTC_OSC32CON_UNLOCK2	0x2b68
#define MT6356_RTC_EMBCK_SEL		GENMASK(7, 6)
#define MT6356_RTC_EMBCK_SEL_EOSC	BIT(6)
#define MT6356_RTC_EMBCK_SRC_SEL	BIT(8)

#define MTK_RTC_PDN1_GPIO_USERS		GENMASK(12, 8)
#define MTK_RTC_CON_F32KOB		BIT(5)
#define MTK_RTC_BBPU_PWREN		BIT(0)
#define MTK_RTC_BBPU_RELOAD		BIT(5)
#define MTK_RTC_EOSC32_CK_PDN		BIT(2)
#define MTK_XO_EN32K_MAN		BIT(0)
#define MTK_PWRHOLD			BIT(0)

#define MT6358_RTC_BBPU_CLR		BIT(1)
#define MT6358_SDN_DLY_ENB		BIT(10)
#define MT6358_TMA_KEY			0x9ca7

static int mtk_rtc_wait_idle(struct mt6397_rtc *rtc)
{
	u32 data;

	return regmap_read_poll_timeout(rtc->regmap, rtc->addr_base + RTC_BBPU,
					data, !(data & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
}

static int mtk_rtc_write_trigger(struct mt6397_rtc *rtc)
{
	int ret;

	ret = regmap_write(rtc->regmap, rtc->addr_base + rtc->data->wrtgr, 1);
	if (ret)
		return ret;

	ret = mtk_rtc_wait_idle(rtc);
	if (ret < 0)
		dev_err(rtc->rtc_dev->dev.parent,
			"failed to write WRTGR: %d\n", ret);

	return ret;
}

static int mt6356_rtc_unlock(struct mt6397_rtc *rtc)
{
	static const u16 keys[] = { MT6356_RTC_PROT_UNLOCK1, MT6356_RTC_PROT_UNLOCK2 };
	int i, ret;

	/* Each key needs a separate transfer to the battery-backed domain. */
	for (i = 0; i < ARRAY_SIZE(keys); i++) {
		ret = regmap_write(rtc->regmap, MT6356_RTC_PROT, keys[i]);
		if (ret)
			return ret;
		ret = mtk_rtc_write_trigger(rtc);
		if (ret)
			return ret;
	}

	return 0;
}

static int mtk_rtc_reload(struct mt6397_rtc *rtc)
{
	unsigned int bbpu;
	int ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_BBPU, &bbpu);
	if (ret)
		return ret;
	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_BBPU,
			   bbpu | RTC_BBPU_KEY | MTK_RTC_BBPU_RELOAD);
	if (ret)
		return ret;

	return mtk_rtc_write_trigger(rtc);
}

static int mtk_rtc_disable_unused_32k(struct mt6397_rtc *rtc,
				      unsigned int pdn1, unsigned int con)
{
	unsigned int users;
	int ret;

	ret = regmap_read(rtc->regmap, pdn1, &users);
	if (ret || (users & MTK_RTC_PDN1_GPIO_USERS))
		return ret;

	ret = regmap_set_bits(rtc->regmap, con, MTK_RTC_CON_F32KOB);
	if (ret)
		return ret;

	return mtk_rtc_write_trigger(rtc);
}

static int mt6356_rtc_select_eosc(struct mt6397_rtc *rtc)
{
	u16 seq[] = { MT6356_RTC_OSC32CON_UNLOCK1, MT6356_RTC_OSC32CON_UNLOCK2, 0 };
	unsigned int osc;
	int i, ret;

	ret = regmap_read(rtc->regmap, MT6356_RTC_OSC32CON, &osc);
	if (ret)
		return ret;
	seq[2] = (osc & ~MT6356_RTC_EMBCK_SEL) | MT6356_RTC_EMBCK_SEL_EOSC |
		 MT6356_RTC_EMBCK_SRC_SEL;

	/* OSC32CON keys and data take effect directly, without WRTGR. */
	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = regmap_write(rtc->regmap, MT6356_RTC_OSC32CON, seq[i]);
		if (ret)
			return ret;
		ret = mtk_rtc_wait_idle(rtc);
		if (ret)
			return ret;
	}

	return mtk_rtc_reload(rtc);
}

static int mt6356_rtc_prepare_eosc(struct mt6397_rtc *rtc)
{
	struct regmap *map = rtc->regmap;
	int ret;

	/* Keep oscillator calibration running when the application processor stops. */
	ret = regmap_write(map, MT6356_SCK_TOP_CKPDN_CON0_CLR, MTK_RTC_EOSC32_CK_PDN);
	if (ret)
		return ret;
	ret = regmap_set_bits(map, MT6356_TOP_CON,
			      MT6356_SRCLKEN_IN0_HW_MODE | MT6356_SRCLKEN_IN1_HW_MODE);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MT6356_EOSC_CALI_CON0, MT6356_EOSC_CALI_TD,
				 FIELD_PREP(MT6356_EOSC_CALI_TD, MT6356_EOSC_CALI_8S));
	if (ret)
		return ret;
	ret = regmap_clear_bits(map, MT6356_DCXO_CW02, MTK_XO_EN32K_MAN);
	if (ret)
		return ret;
	ret = mtk_rtc_reload(rtc);
	if (ret)
		return ret;

	/* The calibration mode shares the upper bits of the alarm year. */
	ret = regmap_update_bits(map, MT6356_RTC_AL_YEA, MT6356_RTC_AL_YEA_K_EOSC,
				 FIELD_PREP(MT6356_RTC_AL_YEA_K_EOSC, 5));
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	return mt6356_rtc_select_eosc(rtc);
}

static int mt6356_rtc_power_off(struct mt6397_rtc *rtc)
{
	int ret;

	lockdep_assert_held(&rtc->lock);

	ret = regmap_clear_bits(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
				MT6356_RTC_AL_SEC_2SEC_EN | MT6356_RTC_AL_SEC_AUTO_PDN_SEL);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;
	ret = mt6356_rtc_prepare_eosc(rtc);
	if (ret)
		return ret;
	ret = mtk_rtc_disable_unused_32k(rtc, MT6356_RTC_PDN1, MT6356_RTC_CON);
	if (ret)
		return ret;

	/* Arm automatic power-down before releasing the PMIC power hold. */
	ret = regmap_write(rtc->regmap, MT6356_RTC_BBPU,
			   RTC_BBPU_KEY | MT6356_RTC_BBPU_AUTO | MTK_RTC_BBPU_PWREN);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	return regmap_clear_bits(rtc->regmap, MT6356_PPCCTL0, MTK_PWRHOLD);
}

static int mt6358_rtc_enable_sdn_delay(struct mt6397_rtc *rtc)
{
	int ret, lock_ret;

	ret = regmap_write(rtc->regmap, MT6358_TOP_TMA_KEY, MT6358_TMA_KEY);
	if (ret)
		return ret;

	ret = regmap_update_bits(rtc->regmap, MT6358_PSEQ_ELR11,
				 MT6358_SDN_DLY_ENB, 0);
	lock_ret = regmap_write(rtc->regmap, MT6358_TOP_TMA_KEY, 0);

	return ret ?: lock_ret;
}

static int mt6358_rtc_power_off(struct mt6397_rtc *rtc)
{
	unsigned int val;
	int ret;

	lockdep_assert_held(&rtc->lock);

	ret = regmap_write(rtc->regmap, MT6358_SCK_TOP_CKPDN_CON0_CLR,
			   MTK_RTC_EOSC32_CK_PDN);
	if (ret)
		return ret;

	/* Keep the existing oscillator calibration window, and use RTC mode. */
	ret = regmap_clear_bits(rtc->regmap, MT6358_DCXO_CW02, MTK_XO_EN32K_MAN);
	if (ret)
		return ret;

	ret = mtk_rtc_disable_unused_32k(rtc, MT6358_RTC_PDN1, MT6358_RTC_CON);
	if (ret)
		return ret;

	ret = regmap_write(rtc->regmap, MT6358_RTC_BBPU,
			   RTC_BBPU_KEY | MT6358_RTC_BBPU_CLR | MTK_RTC_BBPU_PWREN);
	if (ret)
		return ret;
	ret = regmap_write(rtc->regmap, MT6358_RTC_AL_MASK, RTC_AL_MASK_DOW);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(rtc->regmap, MT6358_RTC_BBPU, val,
				       !(val & MT6358_RTC_BBPU_CLR),
				       MTK_RTC_POLL_DELAY_US, 500000);
	if (ret)
		return ret;

	ret = mt6358_rtc_enable_sdn_delay(rtc);
	if (ret)
		return ret;

	ret = mtk_rtc_reload(rtc);
	if (ret)
		return ret;

	return regmap_clear_bits(rtc->regmap, MT6358_RG_PPCCTL0, MTK_PWRHOLD);
}

static int mtk_rtc_power_off_prepare(struct sys_off_data *data)
{
	struct mt6397_rtc *rtc = data->cb_data;
	int ret;

	/* Share the alarm/nvmem transaction lock, including every WRTGR commit. */
	mutex_lock(&rtc->lock);
	ret = rtc->power_off(rtc);
	mutex_unlock(&rtc->lock);
	if (ret)
		dev_err(rtc->rtc_dev->dev.parent, "failed to power off PMIC: %d\n", ret);

	return NOTIFY_DONE;
}

static int mtk_rtc_register_power_off(struct platform_device *pdev,
				      struct mt6397_rtc *rtc, unsigned int chip_id)
{
	int ret;

	if (!IS_ENABLED(CONFIG_POWER_RESET_MT6358) ||
	    !device_property_read_bool(&pdev->dev, "system-power-controller"))
		return 0;

	switch (chip_id) {
	case MT6356_CHIP_ID:
		rtc->power_off = mt6356_rtc_power_off;
		break;
	case MT6358_CHIP_ID:
		rtc->power_off = mt6358_rtc_power_off;
		break;
	default:
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "unsupported PMIC power-off sequence\n");
	}

	/* A final non-sleeping system-off handler must remain available. */
	if (!kernel_can_power_off())
		return -EPROBE_DEFER;

	ret = devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF_PREPARE,
					    SYS_OFF_PRIO_DEFAULT,
					    mtk_rtc_power_off_prepare, rtc);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register power-off preparation\n");

	return 0;
}

static int mtk_rtc_set_alarm_irq(struct mt6397_rtc *rtc, bool enabled)
{
	int ret;

	lockdep_assert_held(&rtc->lock);

	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 RTC_IRQ_EN_ONESHOT_AL, enabled ? RTC_IRQ_EN_ONESHOT_AL : 0);
	if (ret)
		return ret;

	return mtk_rtc_write_trigger(rtc);
}

static int mtk_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	guard(mutex)(&rtc->lock);
	return mtk_rtc_set_alarm_irq(rtc, enabled);
}

static irqreturn_t mtk_rtc_irq_handler_thread(int irq, void *data)
{
	struct mt6397_rtc *rtc = data;
	u32 irqsta;
	int ret;

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_STA, &irqsta);
	if (ret || !(irqsta & RTC_IRQ_STA_AL)) {
		mutex_unlock(&rtc->lock);
		return IRQ_NONE;
	}
	ret = mtk_rtc_set_alarm_irq(rtc, false);
	mutex_unlock(&rtc->lock);
	if (ret)
		dev_err(rtc->rtc_dev->dev.parent, "failed to disable alarm: %d\n", ret);

	rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static int __mtk_rtc_read_time(struct mt6397_rtc *rtc,
			       struct rtc_time *tm, int *sec)
{
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	tm->tm_sec = data[RTC_OFFSET_SEC];
	tm->tm_min = data[RTC_OFFSET_MIN];
	tm->tm_hour = data[RTC_OFFSET_HOUR];
	tm->tm_mday = data[RTC_OFFSET_DOM];
	tm->tm_wday = data[RTC_OFFSET_DOW];
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_TC_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR] + rtc->data->year_offset;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC, sec);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int sec, ret;

	do {
		ret = __mtk_rtc_read_time(rtc, tm, &sec);
		if (ret < 0)
			goto exit;
	} while (sec < tm->tm_sec);

	/* HW register start mon/wday from one, but tm_mon/tm_wday start from zero. */
	tm->tm_mon--;
	tm->tm_wday--;

exit:
	return ret;
}

static int mtk_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_mon++;
	tm->tm_wday++;

	data[RTC_OFFSET_SEC] = tm->tm_sec;
	data[RTC_OFFSET_MIN] = tm->tm_min;
	data[RTC_OFFSET_HOUR] = tm->tm_hour;
	data[RTC_OFFSET_DOM] = tm->tm_mday;
	data[RTC_OFFSET_DOW] = tm->tm_wday;
	data[RTC_OFFSET_MTH] = tm->tm_mon;
	data[RTC_OFFSET_YEAR] = tm->tm_year - rtc->data->year_offset;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_write(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
				data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	/* Time register write to hardware after call trigger function */
	ret = mtk_rtc_write_trigger(rtc);

exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	u32 irqen, pdn2;
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_EN, &irqen);
	if (ret < 0)
		goto err_exit;
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	if (ret < 0)
		goto err_exit;

	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto err_exit;

	alm->enabled = !!(irqen & RTC_IRQ_EN_AL);
	alm->pending = !!(pdn2 & RTC_PDN2_PWRON_ALARM);
	mutex_unlock(&rtc->lock);

	tm->tm_sec = data[RTC_OFFSET_SEC] & RTC_AL_SEC_MASK;
	tm->tm_min = data[RTC_OFFSET_MIN] & RTC_AL_MIN_MASK;
	tm->tm_hour = data[RTC_OFFSET_HOUR] & RTC_AL_HOU_MASK;
	tm->tm_mday = data[RTC_OFFSET_DOM] & RTC_AL_DOM_MASK;
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_AL_MTH_MASK;
	tm->tm_year = (data[RTC_OFFSET_YEAR] & RTC_AL_YEA_MASK) + rtc->data->year_offset;

	tm->tm_mon--;

	return 0;
err_exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_mon++;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	data[RTC_OFFSET_SEC] = ((data[RTC_OFFSET_SEC] & ~(RTC_AL_SEC_MASK)) |
				(tm->tm_sec & RTC_AL_SEC_MASK));
	data[RTC_OFFSET_MIN] = ((data[RTC_OFFSET_MIN] & ~(RTC_AL_MIN_MASK)) |
				(tm->tm_min & RTC_AL_MIN_MASK));
	data[RTC_OFFSET_HOUR] = ((data[RTC_OFFSET_HOUR] & ~(RTC_AL_HOU_MASK)) |
				(tm->tm_hour & RTC_AL_HOU_MASK));
	data[RTC_OFFSET_DOM] = ((data[RTC_OFFSET_DOM] & ~(RTC_AL_DOM_MASK)) |
				(tm->tm_mday & RTC_AL_DOM_MASK));
	data[RTC_OFFSET_MTH] = ((data[RTC_OFFSET_MTH] & ~(RTC_AL_MTH_MASK)) |
				(tm->tm_mon & RTC_AL_MTH_MASK));
	data[RTC_OFFSET_YEAR] = (data[RTC_OFFSET_YEAR] & ~RTC_AL_YEA_MASK) |
				((tm->tm_year - rtc->data->year_offset) & RTC_AL_YEA_MASK);

	if (alm->enabled) {
		ret = regmap_bulk_write(rtc->regmap,
					rtc->addr_base + RTC_AL_SEC,
					data, RTC_OFFSET_COUNT);
		if (ret < 0)
			goto exit;
		ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_AL_MASK,
				   RTC_AL_MASK_DOW);
		if (ret < 0)
			goto exit;
	}

	/* Commit the alarm time and interrupt enable together. */
	ret = mtk_rtc_set_alarm_irq(rtc, alm->enabled);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static const struct rtc_class_ops mtk_rtc_ops = {
	.read_time  = mtk_rtc_read_time,
	.set_time   = mtk_rtc_set_time,
	.read_alarm = mtk_rtc_read_alarm,
	.set_alarm  = mtk_rtc_set_alarm,
	.alarm_irq_enable = mtk_rtc_alarm_irq_enable,
};

/*
 * The spare byte of each of these registers, in the order a board addresses
 * them as RTC_NEW_SPARE0 to RTC_NEW_SPARE3.
 */
static const u32 mtk_rtc_spare_reg[] = {
	RTC_AL_HOU, RTC_AL_DOM, RTC_AL_DOW, RTC_AL_MTH,
};

static int mtk_rtc_nvram_read(void *priv, unsigned int offset, void *val,
			      size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	u8 *buf = val;
	u32 data;
	int ret = 0;

	if (offset >= ARRAY_SIZE(mtk_rtc_spare_reg) ||
	    bytes > ARRAY_SIZE(mtk_rtc_spare_reg) - offset)
		return -EINVAL;

	mutex_lock(&rtc->lock);

	while (bytes--) {
		ret = regmap_read(rtc->regmap,
				  rtc->addr_base + mtk_rtc_spare_reg[offset++],
				  &data);
		if (ret)
			break;

		*buf++ = FIELD_GET(RTC_SPARE_MASK, data);
	}

	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_nvram_write(void *priv, unsigned int offset, void *val,
			       size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	u8 *buf = val;
	int ret = 0;

	if (offset >= ARRAY_SIZE(mtk_rtc_spare_reg) ||
	    bytes > ARRAY_SIZE(mtk_rtc_spare_reg) - offset)
		return -EINVAL;

	mutex_lock(&rtc->lock);

	while (bytes--) {
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + mtk_rtc_spare_reg[offset++],
					 RTC_SPARE_MASK,
					 FIELD_PREP(RTC_SPARE_MASK, *buf++));
		if (ret)
			goto out;
	}

	/*
	 * None of it reaches the always-on domain until the write trigger,
	 * which commits every pending alarm register at once -- so this runs
	 * under the same lock the alarm paths take, rather than landing in
	 * the middle of one of them.
	 */
	ret = mtk_rtc_write_trigger(rtc);
out:
	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct mt6397_chip *mt6397_chip = dev_get_drvdata(pdev->dev.parent);
	struct nvmem_config nvmem_cfg = {
		.name = "mt6397_rtc_spare",
		.word_size = 1,
		.stride = 1,
		.size = ARRAY_SIZE(mtk_rtc_spare_reg),
		.type = NVMEM_TYPE_BATTERY_BACKED,
		.reg_read = mtk_rtc_nvram_read,
		.reg_write = mtk_rtc_nvram_write,
	};
	struct mt6397_rtc *rtc;
	int ret;

	rtc = devm_kzalloc_obj(&pdev->dev, struct mt6397_rtc);
	if (!rtc)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	rtc->addr_base = res->start;

	rtc->data = of_device_get_match_data(&pdev->dev);

	rtc->irq = platform_get_irq(pdev, 0);
	if (rtc->irq < 0)
		return rtc->irq;

	rtc->regmap = mt6397_chip->regmap;
	mutex_init(&rtc->lock);

	platform_set_drvdata(pdev, rtc);

	rtc->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	if (mt6397_chip->chip_id == MT6356_CHIP_ID) {
		ret = mt6356_rtc_unlock(rtc);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "failed to unlock RTC\n");
	}

	ret = devm_request_threaded_irq(&pdev->dev, rtc->irq, NULL,
					mtk_rtc_irq_handler_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
					"mt6397-rtc", rtc);

	if (ret) {
		dev_err(&pdev->dev, "Failed to request alarm IRQ: %d: %d\n",
			rtc->irq, ret);
		return ret;
	}

	device_init_wakeup(&pdev->dev, true);

	rtc->rtc_dev->ops = &mtk_rtc_ops;
	if (rtc->data->year_offset) {
		unsigned int start = 1900 + rtc->data->year_offset;

		rtc->rtc_dev->range_min = mktime64(start, 1, 1, 0, 0, 0);
		rtc->rtc_dev->range_max = mktime64(start + RTC_AL_YEA_MASK, 12, 31,
						   23, 59, 59);
	} else {
		rtc->rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_1900;
		rtc->rtc_dev->range_max = mktime64(2027, 12, 31, 23, 59, 59);
		rtc->rtc_dev->start_secs = mktime64(1968, 1, 2, 0, 0, 0);
		rtc->rtc_dev->set_start_time = true;
	}

	ret = devm_rtc_register_device(rtc->rtc_dev);
	if (ret)
		return ret;

	nvmem_cfg.priv = rtc;

	ret = devm_rtc_nvmem_register(rtc->rtc_dev, &nvmem_cfg);
	if (ret)
		return ret;

	return mtk_rtc_register_power_off(pdev, rtc, mt6397_chip->chip_id);
}

#ifdef CONFIG_PM_SLEEP
static int mt6397_rtc_suspend(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(rtc->irq);

	return 0;
}

static int mt6397_rtc_resume(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(rtc->irq);

	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(mt6397_pm_ops, mt6397_rtc_suspend,
			mt6397_rtc_resume);

static const struct mtk_rtc_data mt6356_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
	/* MT6356 firmware stores years since 1968 in both calendars. */
	.year_offset = 1968 - 1900,
};

static const struct mtk_rtc_data mt6358_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
};

static const struct mtk_rtc_data mt6397_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
};

static const struct of_device_id mt6397_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6323-rtc", .data = &mt6397_rtc_data },
	{ .compatible = "mediatek,mt6356-rtc", .data = &mt6356_rtc_data },
	{ .compatible = "mediatek,mt6357-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6358-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6397-rtc", .data = &mt6397_rtc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_rtc_of_match);

static struct platform_driver mtk_rtc_driver = {
	.driver = {
		.name = "mt6397-rtc",
		.of_match_table = mt6397_rtc_of_match,
		.pm = &mt6397_pm_ops,
	},
	.probe	= mtk_rtc_probe,
};

module_platform_driver(mtk_rtc_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Tianping Fang <tianping.fang@mediatek.com>");
MODULE_DESCRIPTION("RTC Driver for MediaTek MT6397 PMIC");
