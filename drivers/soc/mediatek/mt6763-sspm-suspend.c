// SPDX-License-Identifier: GPL-2.0-only
/* MT6763 boot-firmware SSPM suspend endpoint, mailbox 1 slots 2..9. */
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/iopoll.h>

#include "mt6763-sspm-suspend.h"

#define SSPM_IN_IRQ	0x0
#define SSPM_OUT_IRQ	0x4
#define SSPM_SUSPEND_IRQ	BIT(1)
#define SSPM_SUSPEND_SLOT	2
#define SSPM_MCDI_TAG	0x4d010502
#define SSPM_SUSPEND_TAG	0x4d010608
#define SSPM_ACK_TIMEOUT_US	100000

/* Read-only validation. This endpoint requires untouched boot-time tags. */
int mt6763_sspm_suspend_init(struct mt6763_sspm_suspend *sspm,
			     void __iomem *data, void __iomem *control)
{
	unsigned int slot;

	if (sspm->poisoned)
		return -EIO;
	if (sspm->ready)
		return -EBUSY;
	if (!data || !control)
		return -EINVAL;
	if (readl(control + SSPM_IN_IRQ) || readl(control + SSPM_OUT_IRQ))
		return -EBUSY;
	for (slot = 0; slot < SSPM_SUSPEND_SLOT; slot++)
		if (readl(data + slot * sizeof(u32)) != SSPM_MCDI_TAG)
			return -ENODEV;
	for (; slot < SSPM_SUSPEND_SLOT + MT6763_SSPM_SUSPEND_WORDS; slot++)
		if (readl(data + slot * sizeof(u32)) != SSPM_SUSPEND_TAG)
			return -ENODEV;

	sspm->data = data;
	sspm->control = control;
	sspm->poisoned = false;
	raw_spin_lock_init(&sspm->lock);
	sspm->ready = true;
	return 0;
}

/*
 * For a single lifetime owner, including noirq suspend context. No remote
 * command is implicit in this transport: the caller supplies all eight words.
 * A timeout cannot cancel firmware execution, so never reuse the endpoint
 * afterwards. Reinitializing it in place is not a timeout recovery strategy.
 */
int mt6763_sspm_suspend_xfer(struct mt6763_sspm_suspend *sspm,
			     const u32 message[MT6763_SSPM_SUSPEND_WORDS],
			   s32 *ack)
{
	unsigned long flags;
	unsigned int word;
	u32 status;
	int ret = 0;

	if (!message || !ack)
		return -EINVAL;
	if (!sspm->ready)
		return -ENODEV;
	raw_spin_lock_irqsave(&sspm->lock, flags);
	if (sspm->poisoned) {
		ret = -EIO;
		goto unlock;
	}
	/* Do not steal a pending MCDI transaction or acknowledge stale replies. */
	if (readl(sspm->control + SSPM_IN_IRQ) ||
	    readl(sspm->control + SSPM_OUT_IRQ)) {
		ret = -EBUSY;
		goto unlock;
	}
	for (word = 0; word < MT6763_SSPM_SUSPEND_WORDS; word++)
		writel(message[word], sspm->data +
		       (SSPM_SUSPEND_SLOT + word) * sizeof(u32));
	writel(SSPM_SUSPEND_IRQ, sspm->control + SSPM_IN_IRQ);
	ret = readl_poll_timeout_atomic(sspm->control + SSPM_OUT_IRQ, status,
					status & SSPM_SUSPEND_IRQ, 1,
				       SSPM_ACK_TIMEOUT_US);
	if (ret) {
		sspm->poisoned = true;
		goto unlock;
	}
	*ack = (s32)readl(sspm->data + SSPM_SUSPEND_SLOT * sizeof(u32));
	writel(SSPM_SUSPEND_IRQ, sspm->control + SSPM_OUT_IRQ);
unlock:
	raw_spin_unlock_irqrestore(&sspm->lock, flags);
	return ret;
}
