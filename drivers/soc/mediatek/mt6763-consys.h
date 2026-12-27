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
int mt6763_vcn28_get(struct device *dev);
int mt6763_vcn28_put(struct device *dev);
int mt6763_btif_register_ports(struct mt6763_btif *btif);
void mt6763_btif_unregister_ports(struct mt6763_btif *btif);
int mt6763_btif_load(struct mt6763_btif *btif, struct device *dev);
void mt6763_btif_stop(struct mt6763_btif *btif);
bool mt6763_btif_idle(struct mt6763_btif *btif);
bool mt6763_btif_failed(struct mt6763_btif *btif);
void mt6763_btif_invalidate(struct mt6763_btif *btif);
int mt6763_wmt_calibrate(struct mt6763_btif *btif);
int mt6763_btif_identify(struct mt6763_btif *btif, struct mt6763_wmt_id *id);

#endif
