/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_EMI_H
#define __MT6763_EMI_H

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define EMI_MPU_LOCK			BIT(31)
#define MT6763_SIP_EMIMPU_READ		MTK_SIP_SMC_CMD(0x208)
#define MT6763_SIP_EMIMPU_SET		MTK_SIP_SMC_CMD(0x209)
#define MT6763_SIP_DENIED		(-4UL)
#define EMI_MPU_SA(n)			(0x100 + (n) * 4)
#define EMI_MPU_EA(n)			(0x200 + (n) * 4)
#define EMI_MPU_APC(n, group)		(0x300 + (n) * 4 + (group) * 0x100)

static inline u32 mt6763_emi_read(u32 offset)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MT6763_SIP_EMIMPU_READ, offset, 0, 0, 0, 0, 0, 0, &res);

	return res.a0;
}

#endif
