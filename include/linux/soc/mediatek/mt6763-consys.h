/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6763_CONSYS_H
#define __LINUX_SOC_MEDIATEK_MT6763_CONSYS_H

#include <linux/types.h>

struct mt6763_btif;

/* All operations and the receive callback run in sleepable context. */
struct mt6763_bt_transport {
	struct mt6763_btif *btif;
	int (*open)(struct mt6763_btif *btif, void *ctx,
		    void (*receive)(void *ctx, const u8 *data, size_t len));
	void (*close)(struct mt6763_btif *btif);
	int (*send)(struct mt6763_btif *btif, const u8 *data, size_t len);
};

#endif
