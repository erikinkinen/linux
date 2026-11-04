// SPDX-License-Identifier: GPL-2.0-only
/* MT6789 LPM v1 initialization and PC-mode idle states. */
#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/psci.h>
#include <linux/suspend.h>

#include <asm/cpuidle.h>

#include "cpuidle-mt6789-protocol.h"
#include "cpuidle.h"

#define MT6789_SUSPEND_STATE 0x01011f01
#define MT6789_SRAM_SIZE 0x500
#define MT6789_SRAM_INFO_OFFSET 0x8

struct mt6789_idle_state {
	const char *name;
	u32 little;
	u32 big;
	unsigned int latency;
	unsigned int little_residency;
	unsigned int big_residency;
};

static const struct mt6789_idle_state mt6789_states[] = {
	{ "CPU off", 0x00010001, 0x00010002, 150, 1600, 1400 },
	{ "Cluster off", 0x01010101, 0x01010102, 350, 2100, 1900 },
	{ "MCUSYS off", 0x01010701, 0x01010701, 1050, 4000, 4000 },
	{ "System memory", 0x01010f01, 0x01010f01, 1550, 4000, 4000 },
	{ "System PLL", 0x01010f02, 0x01010f02, 1750, 4000, 4000 },
	{ "System bus", 0x01010f03, 0x01010f03, 4100, 4000, 4000 },
	{ "s2idle", MT6789_SUSPEND_STATE, MT6789_SUSPEND_STATE, 20000, UINT_MAX, UINT_MAX },
};

struct mt6789_lpm;

struct mt6789_idle_cpu {
	struct cpuidle_driver driver;
	struct mt6789_lpm *controller;
	u32 states[ARRAY_SIZE(mt6789_states) + 1];
};

struct mt6789_lpm {
	struct mt6789_idle_cpu **cpus;
	struct notifier_block notifier;
	bool suspending;
};

/* A partially completed firmware transaction must not be retried blindly. */
static atomic_t mt6789_lpm_attempted = ATOMIC_INIT(0);

static int mt6789_lpm_smc(void *data, u32 uid, u32 arg2, u32 arg3, u32 arg4)
{
	struct device *dev = data;
	struct arm_smccc_res result;

	arm_smccc_smc(MT6789_LPM_SMC, uid, arg2, arg3, arg4, 0, 0, 0, &result);
	if (result.a0) {
		dev_err(dev, "LPM request %#x rejected: %ld\n", uid, (long)result.a0);
		return -EIO;
	}
	return 0;
}

static __cpuidle int mt6789_idle_enter(struct cpuidle_device *dev,
				       struct cpuidle_driver *drv, int index)
{
	struct mt6789_idle_cpu *cpu = container_of(drv, struct mt6789_idle_cpu, driver);

	/* A state selected before the gate closed must use the runtime vote. */
	if (index == drv->state_count - 1 && !READ_ONCE(cpu->controller->suspending))
		index--;
	return CPU_PM_CPU_IDLE_ENTER_PARAM_RCU(psci_cpu_suspend_enter, index,
					       cpu->states[index]);
}

static __cpuidle int mt6789_idle_suspend(struct cpuidle_device *dev,
					 struct cpuidle_driver *drv, int index)
{
	return CPU_PM_CPU_IDLE_ENTER_PARAM_RCU(psci_cpu_suspend_enter, index,
					       MT6789_SUSPEND_STATE);
}

static irqreturn_t mt6789_lpm_irq(int irq, void *data)
{
	/* Firmware owns SPM interrupt acknowledgment. */
	return IRQ_HANDLED;
}

static void mt6789_idle_unregister(void *data)
{
	cpuidle_unregister(data);
}

static int mt6789_lpm_pm_event(struct notifier_block *notifier,
			       unsigned long event, void *data)
{
	struct mt6789_lpm *lpm = container_of(notifier, struct mt6789_lpm, notifier);
	unsigned int i;
	bool enable;

	/* The suspend target is not published until after prepare notifiers. */
	if (event == PM_SUSPEND_PREPARE)
		enable = true;
	else if (event == PM_POST_SUSPEND)
		enable = false;
	else
		return NOTIFY_DONE;

	WRITE_ONCE(lpm->suspending, enable);
	for_each_possible_cpu(i) {
		struct cpuidle_driver *drv = &lpm->cpus[i]->driver;

		cpuidle_driver_state_disabled(drv, drv->state_count - 1, !enable);
	}
	return NOTIFY_OK;
}

static void mt6789_lpm_unregister_notifier(void *data)
{
	struct mt6789_lpm *lpm = data;

	unregister_pm_notifier(&lpm->notifier);
}

static void mt6789_lpm_clear_wake_irq(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

static void mt6789_lpm_init_sram(void __iomem *sram)
{
	/* Preserve the firmware-owned header before clearing the information area. */
	memset_io(sram + MT6789_SRAM_INFO_OFFSET, 0,
		  MT6789_SRAM_SIZE - MT6789_SRAM_INFO_OFFSET);
	/* Order SRAM initialization before the secure firmware handoff. */
	wmb();
}

static int mt6789_idle_cpu_init(struct device *dev, unsigned int id,
				struct mt6789_idle_cpu *cpu)
{
	struct cpuidle_driver *drv = &cpu->driver;
	struct device_node *node;
	bool big;
	unsigned int i;

	node = of_cpu_device_node_get(id);
	if (!node)
		return -ENODEV;
	big = of_device_is_compatible(node, "arm,cortex-a76");
	if ((!big && !of_device_is_compatible(node, "arm,cortex-a55")) ||
	    of_find_property(node, "cpu-idle-states", NULL)) {
		of_node_put(node);
		return dev_err_probe(dev, -EINVAL, "Unsupported CPU idle description\n");
	}
	of_node_put(node);

	drv->name = "mt6789_idle";
	drv->owner = THIS_MODULE;
	drv->cpumask = (struct cpumask *)cpumask_of(id);
	drv->state_count = ARRAY_SIZE(mt6789_states) + 1;
	drv->states[0].enter = mt6789_idle_enter;
	drv->states[0].exit_latency = 1;
	drv->states[0].target_residency = 1;
	drv->states[0].power_usage = UINT_MAX;
	strscpy(drv->states[0].name, "WFI");
	strscpy(drv->states[0].desc, "ARM WFI");
	for (i = 0; i < ARRAY_SIZE(mt6789_states); i++) {
		const struct mt6789_idle_state *hardware = &mt6789_states[i];
		struct cpuidle_state *state = &drv->states[i + 1];

		cpu->states[i + 1] = big ? hardware->big : hardware->little;
		if (!psci_power_state_is_valid(cpu->states[i + 1]))
			return -EINVAL;
		state->enter = mt6789_idle_enter;
		state->flags = CPUIDLE_FLAG_TIMER_STOP | CPUIDLE_FLAG_RCU_IDLE;
		state->exit_latency = hardware->latency;
		state->target_residency = big ? hardware->big_residency :
					      hardware->little_residency;
		strscpy(state->name, hardware->name);
		strscpy(state->desc, hardware->name);
	}
	/* Keep the system-sleep vote driver-disabled outside suspend. */
	drv->states[drv->state_count - 1].flags |= CPUIDLE_FLAG_UNUSABLE;
	drv->states[drv->state_count - 1].enter_s2idle = mt6789_idle_suspend;
	return 0;
}

static int mt6789_lpm_probe(struct platform_device *pdev)
{
	static const char * const names[] = {
		"usb", "btif-rx", "btif-tx", "modem", "keypad",
	};
	struct device *dev = &pdev->dev;
	struct mt6789_lpm_irq irqs[MT6789_LPM_RETAINED_IRQS] = {};
	struct mt6789_idle_cpu **cpus;
	struct mt6789_lpm *lpm;
	struct irq_data *irq_data;
	struct resource *resource;
	void __iomem *sram;
	unsigned int i;
	u32 spm_hwirq;
	int spm_irq, irq, ret;

	if (cpuidle_disabled() || !psci_ops.cpu_suspend ||
	    !psci_power_state_is_valid(MT6789_SUSPEND_STATE))
		return -EOPNOTSUPP;
	BUILD_BUG_ON(ARRAY_SIZE(names) != MT6789_LPM_RETAINED_IRQS);
	lpm = devm_kzalloc(dev, sizeof(*lpm), GFP_KERNEL);
	if (!lpm)
		return -ENOMEM;
	cpus = devm_kcalloc(dev, nr_cpu_ids, sizeof(*cpus), GFP_KERNEL);
	if (!cpus)
		return -ENOMEM;
	for_each_possible_cpu(i) {
		cpus[i] = devm_kzalloc(dev, sizeof(*cpus[i]), GFP_KERNEL);
		if (!cpus[i])
			return -ENOMEM;
		cpus[i]->controller = lpm;
		ret = mt6789_idle_cpu_init(dev, i, cpus[i]);
		if (ret)
			return ret;
	}

	sram = devm_platform_get_and_ioremap_resource(pdev, 0, &resource);
	if (IS_ERR(sram))
		return PTR_ERR(sram);
	if (resource_size(resource) != MT6789_SRAM_SIZE)
		return dev_err_probe(dev, -EINVAL, "Invalid CPU-PM SRAM size\n");

	spm_irq = platform_get_irq_byname(pdev, "spm");
	if (spm_irq < 0)
		return spm_irq;
	irq_data = irq_get_irq_data(spm_irq);
	if (!irq_data)
		return -EINVAL;
	spm_hwirq = irqd_to_hwirq(irq_data);
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		irq = platform_get_irq_byname(pdev, names[i]);
		if (irq < 0)
			return irq;
		irq_data = irq_get_irq_data(irq);
		if (!irq_data)
			return -EINVAL;
		irqs[i].hwirq = irqd_to_hwirq(irq_data);
	}
	irqs[3].category = BIT(31);
	irqs[3].source = BIT(25);
	irqs[4].source = BIT(2);
	ret = devm_request_irq(dev, spm_irq, mt6789_lpm_irq, 0, "mt6789-lpm", dev);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, spm_irq);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, mt6789_lpm_clear_wake_irq, dev);
	if (ret)
		return ret;
	if (atomic_cmpxchg(&mt6789_lpm_attempted, 0, 1))
		return dev_err_probe(dev, -EBUSY, "LPM initialization already attempted\n");
	mt6789_lpm_init_sram(sram);
	ret = mt6789_lpm_configure(mt6789_lpm_smc, dev, irqs, spm_hwirq);
	if (ret)
		return dev_err_probe(dev, ret, "LPM firmware setup failed\n");

	for_each_possible_cpu(i) {
		ret = cpuidle_register(&cpus[i]->driver, NULL);
		if (ret)
			return dev_err_probe(dev, ret, "CPU%u idle registration failed\n", i);
		ret = devm_add_action_or_reset(dev, mt6789_idle_unregister, &cpus[i]->driver);
		if (ret)
			return ret;
	}
	lpm->cpus = cpus;
	lpm->notifier.notifier_call = mt6789_lpm_pm_event;
	ret = register_pm_notifier(&lpm->notifier);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, mt6789_lpm_unregister_notifier, lpm);
}

static const struct of_device_id mt6789_lpm_of_match[] = {
	{ .compatible = "mediatek,mt6789-lpm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6789_lpm_of_match);

static struct platform_driver mt6789_lpm_driver = {
	.probe = mt6789_lpm_probe,
	.driver = {
		.name = "mt6789-lpm",
		.of_match_table = mt6789_lpm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6789_lpm_driver);

MODULE_DESCRIPTION("MediaTek MT6789 LPM v1 CPU idle controller");
MODULE_LICENSE("GPL");
