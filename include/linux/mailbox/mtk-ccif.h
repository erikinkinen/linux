/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MAILBOX_MTK_CCIF_H
#define _LINUX_MAILBOX_MTK_CCIF_H

#include <linux/types.h>

struct mbox_chan;

int mtk_ccif_set_wake(struct mbox_chan *chan, bool enable);

#endif
