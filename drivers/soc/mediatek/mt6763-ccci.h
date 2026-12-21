/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_H
#define __MT6763_CCCI_H

#include <linux/types.h>

struct device;

/* AP physical and modem bus addresses are deliberately kept separate. */
struct mt6763_ccci_layout {
	phys_addr_t shared;
	phys_addr_t ccb;
	u32 shared_size;
	u32 ccb_size;
	u32 shared_md_addr;
	u32 ccb_md_addr;
	u32 image_size;
	u32 lock_request;
	u32 lock_readback;
	bool ap_checked;
	bool ap_empty;
	bool ap_protected;
	bool ap_locked;
};

int mt6763_ccci_snapshot(struct device *dev, struct mt6763_ccci_layout *layout);

#endif
