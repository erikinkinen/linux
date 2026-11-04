// SPDX-License-Identifier: GPL-2.0-only
/* MT6789 LPM v1 firmware initialization protocol. */
#include <linux/errno.h>
#include <linux/kernel.h>

#include "cpuidle-mt6789-protocol.h"

#define LPM_CPU_PM		0xda000000
#define LPM_SPM_DEBUG		0xda010000
#define LPM_SPM			0xda020000
#define LPM_CPU_PM_LP		0xda030000
#define LPM_SET			1
#define LPM_PUSH			8
#define LPM_SUBMIT		32

#define CPU_PM_IRQ_ALLOC		2
#define CPU_PM_IRQ_ADD		3
#define CPU_PM_IRQ_SUBMIT	4
#define CPU_PM_VALIDATE		5
#define CPU_PM_LP_IRQ_ALLOC	1
#define CPU_PM_LP_CONTROL	2
#define CPU_PM_LP_IRQ		3
#define CPU_PM_LP_CATEGORY	4
#define CPU_PM_LP_SOURCE		5
#define SPM_DEBUG_RESOURCE	17
#define SPM_DEBUG_CONSTRAINT	18
#define SPM_PENDING_IRQ		5

static bool mt6789_lpm_valid_irq(u32 hwirq)
{
	/* These firmware-retained inputs are wired to GIC SPIs. */
	return hwirq >= 32 && hwirq < 1020;
}

int mt6789_lpm_configure(mt6789_lpm_call_t call, void *data,
			 const struct mt6789_lpm_irq *irqs, u32 spm_hwirq)
{
	unsigned int i, j;
	int ret;

	if (!call || !irqs || !mt6789_lpm_valid_irq(spm_hwirq))
		return -EINVAL;
	/* Reject the complete input before changing any firmware state. */
	for (i = 0; i < MT6789_LPM_RETAINED_IRQS; i++) {
		if (!mt6789_lpm_valid_irq(irqs[i].hwirq) ||
		    irqs[i].hwirq == spm_hwirq)
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (irqs[i].hwirq == irqs[j].hwirq)
				return -EINVAL;
	}

	/* Legacy CPU-PM arguments do not include an action word. */
	ret = call(data, LPM_CPU_PM | CPU_PM_IRQ_ALLOC,
		   MT6789_LPM_RETAINED_IRQS, 0, 0);
	if (ret)
		return ret;
	ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_IRQ_ALLOC,
		   LPM_SET, MT6789_LPM_RETAINED_IRQS, 0);
	if (ret)
		return ret;
	for (i = 0; i < MT6789_LPM_RETAINED_IRQS; i++) {
		ret = call(data, LPM_CPU_PM | CPU_PM_IRQ_ADD, irqs[i].hwirq,
			   irqs[i].category, irqs[i].source);
		if (ret)
			return ret;
		ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_IRQ,
			   LPM_SET, irqs[i].hwirq, 0);
		if (ret)
			return ret;
		ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_CATEGORY,
			   LPM_SET, irqs[i].category, 0);
		if (ret)
			return ret;
		ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_SOURCE,
			   LPM_SET, irqs[i].source, 0);
		if (ret)
			return ret;
		ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_CONTROL,
			   LPM_PUSH, 0, 0);
		if (ret)
			return ret;
	}
	ret = call(data, LPM_CPU_PM | CPU_PM_IRQ_SUBMIT, 0, 0, 0);
	if (ret)
		return ret;
	ret = call(data, LPM_CPU_PM_LP | CPU_PM_LP_CONTROL, LPM_SUBMIT, 0, 0);
	if (ret)
		return ret;

	/* Release the five software resource requests, then arm constraints. */
	for (i = 0; i < 5; i++) {
		ret = call(data, LPM_SPM_DEBUG | SPM_DEBUG_RESOURCE, LPM_SET, i, 0);
		if (ret)
			return ret;
	}
	for (i = 0; i < 4; i++) {
		ret = call(data, LPM_SPM_DEBUG | SPM_DEBUG_CONSTRAINT, LPM_SET, i, 0);
		if (ret)
			return ret;
	}
	ret = call(data, LPM_SPM | SPM_PENDING_IRQ, LPM_SET, spm_hwirq, 0);
	if (ret)
		return ret;

	/* Publish valid power states only after every prerequisite succeeded. */
	return call(data, LPM_CPU_PM | CPU_PM_VALIDATE, LPM_SET, 0, 0);
}
