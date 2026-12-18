// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6878 MIPI D-PHY PLL and lane calibration. */
#include <linux/bitfield.h>
#include <linux/math64.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MT6878_LANE_CON			0x004
#define MT6878_VOLTAGE_SEL		0x008
#define MT6878_PRESERVED		0x00c
#define MT6878_PLL_PWR			0x028
#define MT6878_PLL_PCW			0x02c
#define MT6878_PLL_CON1			0x030
#define MT6878_PLL_CON4			0x03c
#define MT6878_SW_CTRL_CON4		0x050
#define MT6878_PHY_SEL0			0x040
#define MT6878_CK_CKMODE_EN		0x320
#define MT6878_LANE_SW_CTL(n)		(0x15c + (n) * 0x100)
#define MT6878_LPTX_PRE_OE(n)		(0x160 + (n) * 0x100)
#define MT6878_LPTX_OE(n)		(0x164 + (n) * 0x100)
#define MT6878_LPTX_DP(n)		(0x168 + (n) * 0x100)
#define MT6878_LPTX_DN(n)		(0x16c + (n) * 0x100)
#define MT6878_LPTXC_PRE_OE(n)		(0x180 + (n) * 0x100)
#define MT6878_LPTXC_OE(n)		(0x184 + (n) * 0x100)
#define MT6878_DPHY_LANES		5
#define MT6878_PLL_EN			BIT(0)
#define MT6878_PLL_POSDIV		GENMASK(10, 8)
#define MT6878_PLL_FBSEL			BIT(13)
#define MT6878_PLL_DIV3_EN		BIT(28)
#define MT6878_PLL_PWR_ON		BIT(0)
#define MT6878_PLL_ISO_EN		BIT(1)
#define MT6878_PRD_REF_SEL		GENMASK(5, 0)
#define MT6878_CALIBRATION_LANES	6
#define MT6878_CALIBRATION_WORDS	4

static u32 mt6878_calibration_offset(unsigned int lane, unsigned int word)
{
	static const u16 offsets[] = { 0x100, 0x108, 0x1c4, 0x1c8 };

	/* The second clock lane follows the four data lanes and first clock. */
	if (lane == 5)
		lane = 6;

	return offsets[word] + lane * 0x100;
}

static int mt6878_mipi_tx_init(struct mtk_mipi_tx *tx)
{
	unsigned int lane, word;

	tx->calibration = devm_kcalloc(tx->dev,
				       MT6878_CALIBRATION_LANES * MT6878_CALIBRATION_WORDS,
				       sizeof(*tx->calibration), GFP_KERNEL);
	if (!tx->calibration)
		return -ENOMEM;

	for (lane = 0; lane < MT6878_CALIBRATION_LANES; lane++)
		for (word = 0; word < MT6878_CALIBRATION_WORDS; word++)
			tx->calibration[lane * MT6878_CALIBRATION_WORDS + word] =
				readl(tx->regs + mt6878_calibration_offset(lane, word));

	return 0;
}

/* Hold the four data lanes and clock in software control across PHY reset. */
static void mt6878_hold_lanes(struct mtk_mipi_tx *tx)
{
	unsigned int i;

	for (i = 0; i < MT6878_DPHY_LANES; i++) {
		mtk_phy_clear_bits(tx->regs + MT6878_LPTX_PRE_OE(i), BIT(0));
		mtk_phy_clear_bits(tx->regs + MT6878_LPTXC_PRE_OE(i), BIT(0));
		writel(0, tx->regs + MT6878_LPTX_OE(i));
		writel(0, tx->regs + MT6878_LPTXC_OE(i));
		writel(0, tx->regs + MT6878_LPTX_DP(i));
		writel(0, tx->regs + MT6878_LPTX_DN(i));
	}

	for (i = 0; i < MT6878_DPHY_LANES; i++)
		writel(BIT(8) | BIT(0), tx->regs + MT6878_LANE_SW_CTL(i));
}

static int mt6878_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	u32 rate = tx->data_rate;
	unsigned int div, shift;
	u64 pcw;

	if (readl(tx->regs + MT6878_PLL_CON1) & MT6878_PLL_EN) {
		mt6878_hold_lanes(tx);
		return 0;
	}

	if (rate >= 2000000000)
		shift = 0;
	else if (rate >= 1000000000)
		shift = 1;
	else if (rate >= 500000000)
		shift = 2;
	else if (rate >= 250000000)
		shift = 3;
	else if (rate >= 125000000)
		shift = 4;
	else
		return -EINVAL;

	div = BIT(shift);
	mtk_phy_update_field(tx->regs + MT6878_VOLTAGE_SEL,
			     MT6878_PRD_REF_SEL, rate < 2500000000U ? 0 : 4);
	writel(rate < 2500000000U ? 0xffff00f0 : 0xffff0030,
	       tx->regs + MT6878_PRESERVED);
	writel(0x00ff12e0, tx->regs + MT6878_PLL_CON4);
	writel(0x3fff0180, tx->regs + MT6878_LANE_CON);
	usleep_range(500, 600);
	writel(0x3fff00c0, tx->regs + MT6878_LANE_CON);

	mtk_phy_set_bits(tx->regs + MT6878_PLL_PWR, MT6878_PLL_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(tx->regs + MT6878_PLL_PWR, MT6878_PLL_ISO_EN);
	mtk_phy_clear_bits(tx->regs + MT6878_PLL_CON1,
			   MT6878_PLL_FBSEL | MT6878_PLL_DIV3_EN);
	pcw = div64_u64(((u64)rate * div) << 24, 52000000);
	writel(pcw, tx->regs + MT6878_PLL_PCW);
	mtk_phy_update_field(tx->regs + MT6878_PLL_CON1,
			     MT6878_PLL_POSDIV, shift);
	mtk_phy_set_bits(tx->regs + MT6878_PLL_CON1, MT6878_PLL_EN);
	usleep_range(50, 100);
	mt6878_hold_lanes(tx);

	return 0;
}

static void mt6878_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);

	mtk_phy_clear_bits(tx->regs + MT6878_PLL_CON1, MT6878_PLL_EN);
	mtk_phy_clear_bits(tx->regs + MT6878_SW_CTRL_CON4, BIT(0));
	mtk_phy_set_bits(tx->regs + MT6878_PLL_PWR, MT6878_PLL_ISO_EN);
	mtk_phy_clear_bits(tx->regs + MT6878_PLL_PWR, MT6878_PLL_PWR_ON);
	writel(0x3fff0180, tx->regs + MT6878_LANE_CON);
	writel(0x3fff0100, tx->regs + MT6878_LANE_CON);
}

static unsigned long mt6878_pll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	u32 con = readl(tx->regs + MT6878_PLL_CON1);
	u32 div = BIT(FIELD_GET(MT6878_PLL_POSDIV, con));

	if (!(con & MT6878_PLL_EN))
		return tx->data_rate;

	return div64_u64((u64)readl(tx->regs + MT6878_PLL_PCW) *
			  parent_rate * 2, (u64)div << 24);
}

static int mt6878_pll_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	unsigned long min_rate = max(req->min_rate, 125000000UL);
	unsigned long max_rate = min(req->max_rate, 2500000000UL);

	if (min_rate > max_rate)
		return -EINVAL;

	req->rate = clamp_val(req->rate, min_rate, max_rate);
	return 0;
}

static const struct clk_ops mt6878_pll_ops = {
	.prepare = mt6878_pll_prepare,
	.unprepare = mt6878_pll_unprepare,
	.determine_rate = mt6878_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mt6878_pll_recalc_rate,
};

static void mt6878_enable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *tx = phy_get_drvdata(phy);
	unsigned int lane, word;

	/* Select D-PHY and the default clock/data lane receiver mapping. */
	mtk_phy_update_field(tx->regs + MT6878_PHY_SEL0, BIT(0), 0);
	mtk_phy_update_field(tx->regs + MT6878_PHY_SEL0, GENMASK(6, 4), 0);
	mtk_phy_update_field(tx->regs + MT6878_PHY_SEL0, GENMASK(10, 8), 5);
	mtk_phy_set_bits(tx->regs + MT6878_CK_CKMODE_EN, BIT(0));

	for (lane = 0; lane < MT6878_CALIBRATION_LANES; lane++)
		for (word = 0; word < MT6878_CALIBRATION_WORDS; word++)
			writel(tx->calibration[lane * MT6878_CALIBRATION_WORDS + word],
			       tx->regs + mt6878_calibration_offset(lane, word));

	/* Hand the pads back together just before DSI starts sleep-out. */
	for (lane = 0; lane < MT6878_DPHY_LANES; lane++) {
		mtk_phy_set_bits(tx->regs + MT6878_LPTX_PRE_OE(lane), BIT(0));
		mtk_phy_set_bits(tx->regs + MT6878_LPTXC_PRE_OE(lane), BIT(0));
	}
	for (lane = 0; lane < MT6878_DPHY_LANES; lane++)
		writel(0, tx->regs + MT6878_LANE_SW_CTL(lane));
}

static void mt6878_disable_signal(struct phy *phy)
{
	mt6878_hold_lanes(phy_get_drvdata(phy));
}

const struct mtk_mipitx_data mt6878_mipitx_data = {
	.mipi_tx_init = mt6878_mipi_tx_init,
	.mipi_tx_clk_ops = &mt6878_pll_ops,
	.mipi_tx_enable_signal = mt6878_enable_signal,
	.mipi_tx_disable_signal = mt6878_disable_signal,
};
