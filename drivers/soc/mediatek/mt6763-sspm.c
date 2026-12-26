// SPDX-License-Identifier: GPL-2.0-only
/* Boot-firmware SSPM handoff and firmware-specific suspend support. */
#include <clocksource/arm_arch_timer.h>

#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/cpu_pm.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mt6763-sspm.h>
#include <linux/string.h>
#include <linux/suspend.h>

#include "mt6763-sspm-protocol.h"

struct mt6763_sleep_abi {
	u32 suspend_args;
	u32 firmware_status;
	u32 irq0_handler;
	u32 spm_args;
	bool lpddr3;
};

static const struct mt6763_sleep_abi mt6763_sleep_v1 = {
	.suspend_args = 0xc200021a,
	.firmware_status = 0xc200021b,
	.irq0_handler = 0xc200021c,
	.spm_args = 0xc2000228,
};

static const struct mt6763_sleep_abi mt6763_sleep_v2 = {
	.suspend_args = 0xc2000220,
	.firmware_status = 0xc2000221,
	.irq0_handler = 0xc2000222,
	.spm_args = 0xc200022a,
	.lpddr3 = true,
};

struct mt6763_sspm {
	struct device *dev;
	const struct mt6763_sleep_abi *sleep_abi;
	struct mt6763_sspm_suspend mailbox;
	struct notifier_block pm_notifier;
	bool prepared;
	struct regmap *spm;
	struct dentry *wake_debug;
};

static int mt6763_sspm_pm_command(struct mt6763_sspm *sspm, u32 command)
{
	u32 message[MT6763_SSPM_SUSPEND_WORDS];
	s32 ack;
	int ret;

	mt6763_sspm_build_message(message, command, sched_clock(), arch_timer_read_counter());
	ret = mt6763_sspm_suspend_xfer(&sspm->mailbox, message, &ack);
	if (!ret && ack < 0)
		ret = ack;
	if (ret)
		dev_err(sspm->dev, "SSPM command %u failed: %d\n", command, ret);
	else
		dev_dbg(sspm->dev, "SSPM command %u acknowledged: %d\n", command, ack);
	return ret;
}

static int mt6763_sspm_pm_event(struct notifier_block *notifier,
				unsigned long event, void *unused)
{
	struct mt6763_sspm *sspm = container_of(notifier, struct mt6763_sspm,
					      pm_notifier);
	int ret;

	switch (event) {
	case PM_SUSPEND_PREPARE:
		if (sspm->prepared)
			return notifier_from_errno(-EBUSY);
		ret = mt6763_sspm_pm_command(sspm, MT6763_SSPM_PREPARE);
		if (ret)
			return notifier_from_errno(ret);
		sspm->prepared = true;
		break;
	case PM_POST_SUSPEND:
		if (!sspm->prepared)
			break;
		ret = mt6763_sspm_pm_command(sspm, MT6763_SSPM_POST);
		if (ret)
			return notifier_from_errno(ret);
		sspm->prepared = false;
		break;
	}
	return NOTIFY_OK;
}

static void mt6763_sspm_unregister_notifier(void *data)
{
	struct mt6763_sspm *sspm = data;

	unregister_pm_notifier(&sspm->pm_notifier);
}

#ifdef CONFIG_MTK_MT6763_SLEEP
#define MT6763_SPM_ARGS_FW_INDEX	0
#define MT6763_SPM_ARGS_PCM_WDT	7
#define MT6763_SPM_FW_LP4X_2CH	0
#define MT6763_SPM_FW_LP3_1CH	2
#define MT6763_SUSPEND_FLAGS	(BIT(3) | BIT(4) | BIT(7) | BIT(8) | BIT(19))
#define MT6763_CPU_SUSPEND_STATE	0x01010005
#define MT6763_PCM_REG_DATA_INI	0x028
#define MT6763_SPM_IRQ_STA	0x158
#define MT6763_SPM_WAKEUP_STA	0x15c
#define MT6763_SPM_BSI_D0_SR	0x41c
#define MT6763_SPM_BSI_D1_SR	0x420
#define MT6763_SPM_BSI_D2_SR	0x424
#define MT6763_SPM_SW_RSV_0	0x608
#define MT6763_SLEEP_TIMER_HZ	32768U
/* Reserve the firmware watchdog's additional 30 seconds in the 32-bit counter. */
#define MT6763_SLEEP_TIMER_MAX	(U32_MAX - 30 * MT6763_SLEEP_TIMER_HZ)

static struct mt6763_sspm *sleep_sspm;

#define MT6763_SIP_VCOREFS		0xc2000220
#define MT6763_DRAM_WORKAROUND		BIT(8)
#define MT6763_RUN_COMMON_SCENARIO	BIT(10)
#define MT6763_PCM_REG15		0x13c
#define MT6763_VCORE_HIGH		47	/* MT6356, 793750 uV */
#define MT6763_VCORE_LOW		36	/* MT6356, 725000 uV */

int mt6763_sspm_init_vcore(struct device *supplier, unsigned int opp, bool resume)
{
	struct mt6763_sspm *sspm = dev_get_drvdata(supplier);
	struct arm_smccc_res res;
	u32 status;
	s32 ack;
	int ret;

	/* The same SiP ID selects system suspend on the second firmware ABI. */
	if (!sspm || sspm != sleep_sspm || sspm->sleep_abi != &mt6763_sleep_v1 ||
	    device_property_present(supplier, "external-buck-supply"))
		return -ENODEV;

	if (resume) {
		/* A retained PCM is already running the common power scenario. */
		ret = regmap_read(sspm->spm, MT6763_PCM_REG15, &status);
		if (ret || status)
			return ret;
	} else {
		/* DRAM erratum on this revision requires high VCORE at OPP1 too. */
		const u32 msg[MT6763_SSPM_SUSPEND_WORDS] = {
			MT6763_SSPM_VCORE_PWRAP,
			MT6763_VCORE_HIGH, MT6763_VCORE_HIGH,
			MT6763_VCORE_LOW, MT6763_VCORE_LOW,
		};

		if (sspm->prepared)
			return -EBUSY;
		ret = mt6763_sspm_suspend_xfer(&sspm->mailbox, msg, &ack);
		if (ret || ack < 0)
			return ret ?: -EIO;
	}

	arm_smccc_smc(MT6763_SIP_VCOREFS, 0, opp, MT6763_DRAM_WORKAROUND,
		      0, 0, 0, 0, &res);
	if (res.a0)
		return -EIO;
	arm_smccc_smc(MT6763_SIP_VCOREFS, 1, MT6763_RUN_COMMON_SCENARIO,
		      0, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int mt6763_sleep_get_config(struct device *dev,
				   const struct mt6763_sleep_abi *abi,
				 u32 *fw_index, u32 *external_buck)
{
	struct device_node *emi;
	struct regulator *buck;
	const char *dram_type;
	u32 channels;
	int ret;

	emi = of_parse_phandle(dev->of_node, "mediatek,emi", 0);
	if (!emi)
		return dev_err_probe(dev, -EINVAL, "missing EMI topology provider\n");
	if (!of_device_is_compatible(emi, "mediatek,mt6763-emi") ||
	    !of_device_is_available(emi)) {
		ret = -ENODEV;
		goto put_emi;
	}
	ret = of_property_read_string(emi, "mediatek,dram-type", &dram_type);
	if (ret)
		goto put_emi;
	ret = of_property_read_u32(emi, "mediatek,dram-channels", &channels);
	if (ret)
		goto put_emi;
	if (!strcmp(dram_type, "lpddr4x") && channels == 2) {
		*fw_index = MT6763_SPM_FW_LP4X_2CH;
	} else if (abi->lpddr3 && !strcmp(dram_type, "lpddr3") && channels == 1) {
		*fw_index = MT6763_SPM_FW_LP3_1CH;
	} else {
		ret = -EINVAL;
		goto put_emi;
	}
put_emi:
	of_node_put(emi);
	if (ret)
		return dev_err_probe(dev, ret, "unsupported or missing DRAM topology\n");

	*external_buck = 0;
	if (!device_property_present(dev, "external-buck-supply"))
		return 0;
	buck = devm_regulator_get_optional(dev, "external-buck");
	if (IS_ERR(buck))
		return dev_err_probe(dev, PTR_ERR(buck), "external buck provider unavailable\n");
	*external_buck = 1;
	return 0;
}

struct mt6763_wake_sample {
	int error;
	u32 bits;
};

struct mt6763_sleep_record {
	u64 seq;
	const char *phase;
	int resume;
	int watchdog;
	struct mt6763_wake_sample before;
	struct mt6763_wake_sample returned;
	int saved;
	u32 r12;
	u32 timer;
	u32 misc;
};

/* The PM core serializes begin through end for this single platform. */
static struct mt6763_sleep_record sleep_record;
static struct mt6763_sleep_record last_sleep;
static DEFINE_SPINLOCK(sleep_lock);

/*
 * MT6763 state 5 firmware saves the PCM result in scratch registers.
 * Read them before SSPM RESUME can reuse them. The program counter on
 * assertion and the special event patterns invalidate the whole sample.
 */
static int mt6763_sleep_saved(struct regmap *spm)
{
	unsigned int assertion, event, r12, misc, timer;
	int ret;

	ret = regmap_read(spm, MT6763_PCM_REG_DATA_INI, &assertion);
	if (ret)
		return ret;
	if (assertion)
		return -EIO;
	ret = regmap_read(spm, MT6763_SPM_BSI_D2_SR, &event);
	if (ret)
		return ret;
	if (event == 0x10000 || event == 0xf0000)
		return -ECANCELED;
	ret = regmap_read(spm, MT6763_SPM_SW_RSV_0, &r12);
	if (ret)
		return ret;
	ret = regmap_read(spm, MT6763_SPM_BSI_D0_SR, &misc);
	if (ret)
		return ret;
	ret = regmap_read(spm, MT6763_SPM_BSI_D1_SR, &timer);
	if (ret)
		return ret;

	sleep_record.r12 = r12;
	sleep_record.misc = misc;
	sleep_record.timer = timer;
	return 0;
}

static int mt6763_wake_show(struct seq_file *s, void *unused)
{
	struct mt6763_sleep_record r;

	scoped_guard(spinlock, &sleep_lock)
		r = last_sleep;
	if (!r.seq)
		return 0;

	seq_printf(s, "state5 sample seq=%llu phase=%s resume=%d watchdog=%d ",
		   r.seq, r.phase, r.resume, r.watchdog);
	seq_printf(s, "before=%d/%08x raw=%d/%08x ",
		   r.before.error, r.before.bits, r.returned.error, r.returned.bits);
	seq_printf(s, "saved=%d r12=%08x timer=%u misc=%08x\n",
		   r.saved, r.r12, r.timer, r.misc);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6763_wake);

/* Reuse the diagnostic reads. SPM_WAKEUP_STA is not the saved PCM R12. */
static void mt6763_sleep_snapshot(struct mt6763_sspm *sspm, const char *stage,
				  struct mt6763_wake_sample *sample)
{
	static const unsigned int offsets[] = {
		0x1c, 0x30, 0x34, 0x154, 0x158, MT6763_SPM_WAKEUP_STA,
	};
	unsigned int value, i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = regmap_read(sspm->spm, offsets[i], &value);
		if (sample && offsets[i] == MT6763_SPM_WAKEUP_STA) {
			sample->error = ret;
			if (!ret)
				sample->bits = value;
		}
		if (ret)
			dev_warn(sspm->dev, "%s SPM[%03x] read failed: %d\n",
				 stage, offsets[i], ret);
		else
			dev_dbg(sspm->dev, "%s SPM[%03x]=%08x\n",
				stage, offsets[i], value);
	}
}

static irqreturn_t mt6763_sleep_irq(int irq, void *data)
{
	struct mt6763_sspm *sspm = data;
	struct arm_smccc_res result;
	u32 status;

	if (regmap_read(sspm->spm, MT6763_SPM_IRQ_STA, &status))
		return IRQ_NONE;
	if (!status)
		return IRQ_NONE;
	arm_smccc_smc(sspm->sleep_abi->irq0_handler, status, 0, 0, 0, 0, 0, 0, &result);
	return IRQ_HANDLED;
}

static int mt6763_sleep_begin(suspend_state_t state)
{
	sleep_record = (typeof(sleep_record)) {
		.seq = sleep_record.seq + 1,
		.phase = "skipped",
		.resume = -ENODATA,
		.watchdog = -ENODATA,
		.before.error = -ENODATA,
		.returned.error = -ENODATA,
		.saved = -ENODATA,
	};
	pm_set_suspend_via_firmware();
	return 0;
}

static void mt6763_sleep_end(void)
{
	struct mt6763_sspm *sspm = sleep_sspm;

	if (!sspm || sspm->sleep_abi != &mt6763_sleep_v1)
		return;

	/* Publish only complete samples, including aborted attempts. */
	guard(spinlock)(&sleep_lock);
	last_sleep = sleep_record;
}

static int mt6763_sleep_enter(suspend_state_t state)
{
	struct mt6763_sspm *sspm = sleep_sspm;
	struct arm_smccc_res result;
	unsigned int pcm_con1;
	int ret, cleanup, wdt_ret;

	sleep_record.phase = "aborted";
	if (!sspm || !sspm->prepared || sspm->mailbox.poisoned)
		return -EIO;
	mt6763_sleep_snapshot(sspm, "before", &sleep_record.before);
	/* Downstream refuses sleep when the SPM firmware is not loaded. */
	arm_smccc_smc(sspm->sleep_abi->firmware_status, 0, 0, 0, 0, 0, 0, 0, &result);
	if ((long)result.a0 <= 0) {
		dev_err(sspm->dev, "SPM firmware not ready: %ld\n", (long)result.a0);
		return -ENODEV;
	}
	ret = mt6763_sspm_pm_command(sspm, MT6763_SSPM_SUSPEND);
	if (ret)
		return ret;
	/* Downstream uses the maximum counter value when periodic wake is unused. */
	arm_smccc_smc(sspm->sleep_abi->suspend_args, MT6763_SUSPEND_FLAGS, 0,
		      MT6763_SLEEP_TIMER_MAX, 0, 0, 0, 0, &result);
	ret = result.a0 ? -EIO : 0;
	if (!ret) {
		ret = cpu_pm_enter();
		if (!ret) {
			dev_dbg(sspm->dev, "entering state5 sleep\n");
			ret = psci_cpu_suspend_enter(MT6763_CPU_SUSPEND_STATE);
			if (!ret)
				pm_set_resume_via_firmware();
			dev_dbg(sspm->dev, "state5 sleep returned: %d\n", ret);
			cpu_pm_exit();
			sleep_record.phase = ret ? "psci-error" : "returned";
			if (!ret && sspm->sleep_abi == &mt6763_sleep_v1)
				sleep_record.saved = mt6763_sleep_saved(sspm->spm);
			mt6763_sleep_snapshot(sspm, "returned",
					      ret ? NULL : &sleep_record.returned);
		}
	}
	cleanup = mt6763_sspm_pm_command(sspm, MT6763_SSPM_RESUME);
	mt6763_sleep_snapshot(sspm, "resumed", NULL);
	/*
	 * State5 arms the independent PCM watchdog. Downstream completes every
	 * sleep attempt with this command; SSPM RESUME alone does not stop it.
	 * The normal TOPRGU watchdog remains owned by its watchdog driver.
	 */
	arm_smccc_smc(sspm->sleep_abi->spm_args, MT6763_SPM_ARGS_PCM_WDT,
		      0, 0, 0, 0, 0, 0, &result);
	wdt_ret = regmap_read(sspm->spm, 0x1c, &pcm_con1);
	if (!wdt_ret && (pcm_con1 & BIT(8)))
		wdt_ret = -EIO;
	if (wdt_ret)
		dev_err(sspm->dev, "PCM watchdog completion failed: %d\n", wdt_ret);
	mt6763_sleep_snapshot(sspm, "completed", NULL);
	sleep_record.resume = cleanup;
	sleep_record.watchdog = wdt_ret;
	return ret ?: cleanup ?: wdt_ret;
}

static const struct platform_suspend_ops mt6763_sleep_ops = {
	.valid = suspend_valid_only_mem,
	.begin = mt6763_sleep_begin,
	.enter = mt6763_sleep_enter,
	.end = mt6763_sleep_end,
};

static void mt6763_sleep_unregister(void *data)
{
	struct mt6763_sspm *sspm = data;

	suspend_set_ops(NULL);
	sleep_sspm = NULL;
	debugfs_remove(sspm->wake_debug);
}

static int mt6763_sleep_register(struct platform_device *pdev,
				 struct mt6763_sspm *sspm)
{
	struct arm_smccc_res result;
	struct clk *dvfsrc_clk;
	u32 fw_index, external_buck;
	int irq, ret;

	if (sleep_sspm)
		return -EBUSY;
	ret = mt6763_sleep_get_config(&pdev->dev, sspm->sleep_abi,
				      &fw_index, &external_buck);
	if (ret)
		return ret;
	sspm->spm = syscon_regmap_lookup_by_phandle(pdev->dev.of_node, "mediatek,spm");
	if (IS_ERR(sspm->spm))
		return PTR_ERR(sspm->spm);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	/* Firmware uses this clock during suspend even without a devfreq client. */
	dvfsrc_clk = devm_clk_get_enabled(&pdev->dev, "dvfsrc");
	if (IS_ERR(dvfsrc_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(dvfsrc_clk),
				     "cannot enable firmware DVFSRC clock\n");
	dev_dbg(sspm->dev, "DVFSRC clock acquired and enabled\n");
	ret = devm_request_irq(&pdev->dev, irq, mt6763_sleep_irq, IRQF_NO_SUSPEND,
			       "mt6763-spm-sleep", sspm);
	if (ret)
		return ret;

	arm_smccc_smc(sspm->sleep_abi->firmware_status, 0, 0, 0, 0, 0, 0, 0, &result);
	dev_info(sspm->dev, "SPM firmware status: %ld\n", (long)result.a0);
	if ((long)result.a0 <= 0)
		return -ENODEV;
	arm_smccc_smc(sspm->sleep_abi->spm_args, MT6763_SPM_ARGS_FW_INDEX,
		      fw_index, external_buck, 0, 0, 0, 0, &result);
	if (result.a0)
		return dev_err_probe(sspm->dev, -EIO, "SPM firmware selection failed\n");
	dev_dbg(sspm->dev, "SPM firmware index=%u, external buck=%u\n",
		fw_index, external_buck);
	mt6763_sleep_snapshot(sspm, "probe", NULL);
	if (sspm->sleep_abi == &mt6763_sleep_v1)
		sspm->wake_debug = debugfs_create_file("mt6763-sspm-wake", 0400,
						      NULL, NULL, &mt6763_wake_fops);
	sleep_sspm = sspm;
	suspend_set_ops(&mt6763_sleep_ops);
	dev_info(sspm->dev, "state5 suspend enabled\n");
	return devm_add_action_or_reset(&pdev->dev, mt6763_sleep_unregister, sspm);
}
#else
static int mt6763_sleep_register(struct platform_device *pdev,
				 struct mt6763_sspm *sspm)
{
	return 0;
}
#endif

static int mt6763_sspm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_sspm *sspm;
	void __iomem *data, *control;
	struct resource *res;
	int ret;

	sspm = devm_kzalloc(dev, sizeof(*sspm), GFP_KERNEL);
	if (!sspm)
		return -ENOMEM;
	sspm->dev = dev;
	sspm->sleep_abi = of_device_get_match_data(dev);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mbox1-data");
	if (!res || resource_size(res) != 0x80)
		return dev_err_probe(dev, -EINVAL, "invalid mailbox data resource\n");
	data = devm_ioremap_resource(dev, res);
	if (IS_ERR(data))
		return PTR_ERR(data);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mbox1-control");
	if (!res || resource_size(res) != 8)
		return dev_err_probe(dev, -EINVAL, "invalid mailbox control resource\n");
	control = devm_ioremap_resource(dev, res);
	if (IS_ERR(control))
		return PTR_ERR(control);

	ret = mt6763_sspm_suspend_init(&sspm->mailbox, data, control);
	if (ret)
		return dev_err_probe(dev, ret, "SSPM boot mailbox handoff failed\n");
	platform_set_drvdata(pdev, sspm);
	dev_dbg(dev, "SSPM suspend mailbox validated\n");
	/* Mailbox tags and the machine compatible do not identify the SMC ABI. */
	if (!sspm->sleep_abi)
		return 0;

	sspm->pm_notifier.notifier_call = mt6763_sspm_pm_event;
	ret = register_pm_notifier(&sspm->pm_notifier);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6763_sspm_unregister_notifier, sspm);
	if (ret)
		return ret;
	return mt6763_sleep_register(pdev, sspm);
}

static const struct of_device_id mt6763_sspm_match[] = {
	{ .compatible = "mediatek,mt6763-sspm-suspend-v1", .data = &mt6763_sleep_v1 },
	{ .compatible = "mediatek,mt6763-sspm-suspend-v2", .data = &mt6763_sleep_v2 },
	{ .compatible = "mediatek,mt6763-sspm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_sspm_match);

static struct platform_driver mt6763_sspm_driver = {
	.probe = mt6763_sspm_probe,
	.driver = {
		.name = "mt6763-sspm",
		.of_match_table = mt6763_sspm_match,
	},
};
module_platform_driver(mt6763_sspm_driver);

MODULE_DESCRIPTION("MediaTek MT6763 boot-firmware SSPM handoff");
MODULE_LICENSE("GPL");
