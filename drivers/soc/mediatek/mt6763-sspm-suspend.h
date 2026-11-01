/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_SSPM_SUSPEND_H
#define __MT6763_SSPM_SUSPEND_H

#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#define MT6763_SSPM_SUSPEND_WORDS 8

/* Zero-initialize once; the owner must exclude MCDI users for its lifetime. */
struct mt6763_sspm_suspend {
	void __iomem *data;
	void __iomem *control;
	raw_spinlock_t lock;
	bool poisoned;
	bool ready;
};

int mt6763_sspm_suspend_init(struct mt6763_sspm_suspend *sspm,
			     void __iomem *data, void __iomem *control);
int mt6763_sspm_suspend_xfer(struct mt6763_sspm_suspend *sspm,
			     const u32 message[MT6763_SSPM_SUSPEND_WORDS],
			   s32 *ack);

#endif
