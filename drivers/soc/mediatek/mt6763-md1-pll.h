/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_PLL_H
#define __MT6763_MD1_PLL_H

/* MT6763 modem preparation. No instruction here starts the processor. */
#define MD1_SRC_CLK_ENA		0xf0c
#define MD1_SRC_MASK		GENMASK(7, 0)
#define MD1_SRC_ON		0x21
#define MD1_AP_DUMMY		0x370
#define MD1_BUS_SET		0x2a8
#define MD1_BUS_ACK		0x258
#define MD1_OUTBOUND		BIT(6)
#define MD1_CLKSQ_FILTER		BIT(1)
#define MD1_WDT_DISABLE		0x55000030
#define MD1_PLL_READY		BIT(15)
#define MD1_PLL_ENABLE		0x100010
#define MD1_PLL_DONE		0x62930000

struct md1_hw {
	struct regmap *top;
	struct regmap *infra;
	struct regmap *mixed;
	void __iomem *pll;
	void __iomem *mux;
	void __iomem *wdt;
	const void __iomem *boot;
	u32 version, switch_status, wdt_before, wdt_after;
	u32 boot_before, boot_after;
	unsigned int stage;
};

static int md1_block_master(struct md1_hw *hw)
{
	u32 val;
	int ret;

	ret = regmap_clear_bits(hw->infra, MD1_AP_DUMMY, BIT(0));
	if (ret)
		return ret;
	ret = regmap_write(hw->infra, MD1_BUS_SET, MD1_OUTBOUND);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(hw->infra, MD1_BUS_ACK, val,
				       val & MD1_OUTBOUND, 10, 20000);
	if (ret)
		return ret;

	return regmap_update_bits(hw->infra, MD1_SRC_CLK_ENA, MD1_SRC_MASK, MD1_SRC_ON);
}

static int md1_prepare_pll(struct md1_hw *hw)
{
	static const u32 pll_words[] = {
		0x801713b1, 0x80171400, 0x80229e00, 0x80204e00, 0x80213c00,
	};
	void __iomem *pll = hw->pll;
	void __iomem *mux = hw->mux;
	int ret;
	u32 val;

	hw->stage = 4;
	ret = regmap_set_bits(hw->mixed, 0, MD1_CLKSQ_FILTER);
	if (ret)
		return ret;
	usleep_range(100, 150);

	/* 136 cycles of the 32 kHz clock for the source acknowledgment. */
	writel(0x02020e88, pll + 0x04);
	for (unsigned int i = 0; i < ARRAY_SIZE(pll_words); i++)
		writel(pll_words[i], pll + 0x60 - 8 * i);

	hw->stage = 5;
	ret = readl_poll_timeout(pll + 0xc00, val, !(val & BIT(14)), 10, 20000);
	if (ret)
		return ret;
	writel(readl(pll + 0x64) & ~BIT(7), pll + 0x64);
	writel(0x04c43100, pll + 0x104);

	/* The 6293 sequence retries the write after five 20 ms samples. */
	hw->stage = 6;
	for (unsigned int i = 0; i < 15; i++) {
		if (!(i % 5))
			writel(MD1_PLL_ENABLE, pll + 0x10);
		val = readl(pll + 0x10);
		msleep(20);
		if (val == MD1_PLL_ENABLE)
			break;
	}
	if (val != MD1_PLL_ENABLE)
		return -ETIMEDOUT;

	hw->stage = 7;
	ret = readl_poll_timeout(mux + 0x84, hw->switch_status,
				 hw->switch_status & MD1_PLL_READY, 20000, 300000);
	if (ret)
		return ret;

	/* Select the bus and PSMCU first, then the remaining consumers. */
	writel(readl(mux + 0x24) | 3, mux + 0x24);
	writel(readl(mux + 0x24) | 0x058103fc, mux + 0x24);
	writel(readl(mux + 0x28) | BIT(4), mux + 0x28);
	writel(1, mux + 0x20);
	writel(0xffff, pll + 0x314);
	writel(0xffff, pll + 0x318);

	hw->stage = 8;
	writel(MD1_PLL_DONE, pll + 0xf00);
	if (readl(pll + 0xf00) != MD1_PLL_DONE)
		return -EIO;
	hw->stage = 9;
	writel(MD1_WDT_DISABLE, hw->wdt);
	hw->wdt_after = readl(hw->wdt);
	if (hw->wdt_after & BIT(0))
		return -EIO;
	hw->stage = 10;
	return 0;
}

static int md1_preboot(struct md1_hw *hw, bool pll)
{
	int ret;

	hw->stage = 1;
	ret = md1_block_master(hw);
	if (ret)
		return ret;

	hw->stage = 2;
	ret = readl_poll_timeout(hw->pll, hw->version,
				 hw->version && hw->version != U32_MAX, 20000, 300000);
	if (ret)
		return ret;

	if (hw->version != 0x20160627)
		return -ENODEV;

	hw->stage = 3;
	hw->boot_before = readl(hw->boot);
	if (hw->boot_before)
		return -EBUSY;
	hw->wdt_before = readl(hw->wdt);
	if (hw->wdt_before == U32_MAX)
		return -EIO;
	if (pll)
		ret = md1_prepare_pll(hw);
	else
		hw->wdt_after = readl(hw->wdt);

	hw->boot_after = readl(hw->boot);
	return hw->boot_after ? -EIO : ret;
}

#endif
