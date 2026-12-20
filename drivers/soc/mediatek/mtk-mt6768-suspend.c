// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6768 system suspend via the SPM SiP interface and PSCI. */
#include <linux/arm-smccc.h>
#include <linux/cpu_pm.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

#define SPM_PCM_CON1			0x01c
#define SPM_PCM_WDT_EN			BIT(8)
#define SPM_IRQ_STA			0x158

#define SPM_FW_RUNNING			2
#define SPM_ARGS_PCM_WDT		8
#define SPM_WDT_SECONDS			30
/* The PCM adds the watchdog period to the 32 kHz suspend timer. */
#define SPM_TIMER_MAX			(U32_MAX - SPM_WDT_SECONDS * 32768U)
#define SPM_DIS_VCORE_DVS		BIT(3)
#define SPM_DIS_VCORE_DFS		BIT(4)
#define SPM_DIS_ATF_ABORT		BIT(7)
#define SPM_SUSPEND_OPTION		BIT(19)
#define MT6768_PSCI_SUSPEND		0x01010005

static struct regmap *mt6768_spm;

static irqreturn_t mt6768_spm_irq(int irq, void *data)
{
	struct arm_smccc_res res;
	u32 status;

	if (regmap_read(data, SPM_IRQ_STA, &status) || !status)
		return IRQ_NONE;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_IRQ0, status, 0, 0, 0, 0, 0, 0, &res);
	return IRQ_HANDLED;
}

static int mt6768_suspend_begin(suspend_state_t state)
{
	pm_set_suspend_via_firmware();
	return 0;
}

static int mt6768_suspend_enter(suspend_state_t state)
{
	struct arm_smccc_res res;
	u32 con1, flags;
	int ret;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS, 0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0 != SPM_FW_RUNNING)
		return -ENODEV;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_PCM_WDT, 1, SPM_WDT_SECONDS,
		      0, 0, 0, 0, &res);
	ret = -EIO;
	if ((int)res.a0 < 0)
		goto disarm;

	flags = SPM_DIS_VCORE_DVS | SPM_DIS_VCORE_DFS | SPM_DIS_ATF_ABORT |
		SPM_SUSPEND_OPTION;
	arm_smccc_smc(MTK_SIP_KERNEL_SPM_SUSPEND_ARGS, flags, 0, SPM_TIMER_MAX,
		      0, 0, 0, 0, &res);
	if ((int)res.a0 < 0)
		goto disarm;

	ret = cpu_pm_enter();
	if (!ret) {
		pm_set_resume_via_firmware();
		ret = psci_cpu_suspend_enter(MT6768_PSCI_SUSPEND);
		cpu_pm_exit();
	}

disarm:
	/* Firmware leaves the PCM watchdog armed even on an aborted entry. */
	arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_PCM_WDT, 0, 0, 0, 0, 0, 0, &res);
	if ((int)res.a0 < 0 || regmap_read(mt6768_spm, SPM_PCM_CON1, &con1) ||
	    (con1 & SPM_PCM_WDT_EN)) {
		pr_err("mt6768: failed to disarm the PCM watchdog\n");
		return -EIO;
	}

	return ret;
}

static const struct platform_suspend_ops mt6768_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.begin = mt6768_suspend_begin,
	.enter = mt6768_suspend_enter,
};

static int mt6768_suspend_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap *map;
	int irq, ret;

	if (mt6768_spm)
		return -EBUSY;

	map = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "Cannot find SPM registers\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, mt6768_spm_irq, 0, dev_name(dev), map);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot request SPM interrupt\n");

	mt6768_spm = map;
	suspend_set_ops(&mt6768_suspend_ops);
	return 0;
}

static const struct of_device_id mt6768_suspend_match[] = {
	{ .compatible = "mediatek,mt6768-suspend-v1" },
	{ }
};

static struct platform_driver mt6768_suspend_driver = {
	.probe = mt6768_suspend_probe,
	.driver = {
		.name = "mt6768-suspend",
		.of_match_table = mt6768_suspend_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6768_suspend_driver);
