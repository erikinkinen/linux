/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CPUIDLE_MT6789_PROTOCOL_H
#define __CPUIDLE_MT6789_PROTOCOL_H

#include <linux/types.h>

#define MT6789_LPM_SMC 0xc2000507
#define MT6789_LPM_RETAINED_IRQS 5

struct mt6789_lpm_irq {
	u32 hwirq;
	u32 category;
	u32 source;
};

/* The transport returns zero on success or a negative Linux error code. */
typedef int (*mt6789_lpm_call_t)(void *data, u32 uid, u32 arg2,
			       u32 arg3, u32 arg4);

int mt6789_lpm_configure(mt6789_lpm_call_t call, void *data,
			 const struct mt6789_lpm_irq *irqs, u32 spm_hwirq);

#endif
