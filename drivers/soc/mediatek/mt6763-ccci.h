/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_H
#define __MT6763_CCCI_H

#include <linux/types.h>

struct device;

struct mt6763_ccci_policy {
	u32 clients;
	u32 violation;
	u32 groups;
	bool attempted;
};

struct mt6763_ccci_locks {
	u32 applied;
	u32 denied;
	u32 failed;
};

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
	/* One bit per EMI region. An incomplete audit cannot authorize MD1. */
	u32 emi_active;
	u32 emi_invalid;
	u32 emi_grants;
	u32 emi_overlaps;
	bool emi_checked;
	u32 lk_size;
	bool consumed;
};

int mt6763_ccci_snapshot(struct device *dev, struct mt6763_ccci_layout *layout);

int mt6763_ccci_consume(struct device *dev, struct mt6763_ccci_layout *layout);

int mt6763_ccci_lock_md1(struct device *dev, struct mt6763_ccci_locks *locks);

int mt6763_ccci_confirm_a9(struct device *dev, struct mt6763_ccci_policy *policy, u32 *confirmed);
int mt6763_ccci_ack_boot_fault(struct device *dev);
int mt6763_ccci_ap_policy(struct device *dev, struct mt6763_ccci_policy *policy, bool install);

#endif
