/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MFD_MT6356_CORE_H__
#define __MFD_MT6356_CORE_H__

/* Downstream MT6356 interrupt numbering, including reserved slots. */
enum mt6356_irq_numbers {
	MT6356_IRQ_PWRKEY = 0,
	MT6356_IRQ_HOMEKEY,
	MT6356_IRQ_PWRKEY_R,
	MT6356_IRQ_HOMEKEY_R,
	MT6356_IRQ_PSC_BASE = 0,
	MT6356_IRQ_BM_BASE = 16,
	MT6356_IRQ_RTC = 48,
	MT6356_IRQ_SCK_BASE = 48,
	MT6356_IRQ_HK_BASE = 64,
	MT6356_IRQ_XPP_BASE = 96,
	MT6356_IRQ_BUCK_BASE = 112,
	MT6356_IRQ_LDO_BASE = 128,
	MT6356_IRQ_VIBR_OC = 154,
	MT6356_IRQ_AUD_BASE = 160,
	MT6356_IRQ_MISC_BASE = 176,
	MT6356_IRQ_NR = 192,
};

#define MT6356_TOP_GEN(name, banks, bit) { \
	.hwirq_base = MT6356_IRQ_##name##_BASE, \
	.num_int_regs = banks, \
	.en_reg = MT6356_##name##_TOP_INT_CON0, \
	.en_reg_shift = 6, \
	.sta_reg = MT6356_##name##_TOP_INT_STATUS0, \
	.sta_reg_shift = 2, \
	.top_offset = bit, \
}

#endif
