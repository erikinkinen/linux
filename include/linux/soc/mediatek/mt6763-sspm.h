/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6763_SSPM_H
#define __LINUX_SOC_MEDIATEK_MT6763_SSPM_H

#include <linux/types.h>

struct device;

int mt6763_sspm_init_vcore(struct device *supplier, unsigned int opp, bool resume);

#endif
