/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CONSYS_H
#define __MT6763_CONSYS_H

#include <linux/types.h>

struct device;
struct platform_driver;
struct mt6763_btif;

struct mt6763_wmt_id {
	u16 chip;
	u16 hw;
	u16 fw;
};

extern struct platform_driver mt6763_btif_driver;

struct mt6763_btif *mt6763_btif_get(struct device *dev);
struct platform_device *mt6763_btif_register_bt(struct device *dev, struct mt6763_btif *btif);
int mt6763_btif_load(struct mt6763_btif *btif, struct device *dev);
void mt6763_btif_stop(struct mt6763_btif *btif);
int mt6763_wmt_calibrate(struct mt6763_btif *btif);
int mt6763_btif_identify(struct mt6763_btif *btif, struct mt6763_wmt_id *id);

#endif
