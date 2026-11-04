// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6789 D-PHY PLL and analog power sequencing. */
#include <linux/bitfield.h>
#include <linux/math64.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MT6789_LANE_CON		0x00c
#define MT6789_PRESERVED		0x014
#define MT6789_PLL_PWR		0x028
#define MT6789_PLL_PCW		0x02c
#define MT6789_PLL_CON1		0x030
#define MT6789_PLL_CON4		0x03c
#define MT6789_SW_CTRL_CON4	0x060
#define MT6789_CK_CKMODE		0x328
#define MT6789_LANE_SW_CTL(n)	(0x144 + (n) * 0x100)
#define MT6789_PLL_EN		BIT(4)
#define MT6789_PLL_POSDIV		GENMASK(10, 8)
#define MT6789_PLL_PWR_ON		BIT(0)
#define MT6789_PLL_ISO_EN		BIT(1)
#define MT6789_CALIBRATION_LANES	5
#define MT6789_CALIBRATION_WORDS	12

static u32 mt6789_calibration_offset(unsigned int lane, unsigned int word)
{
	/* Five P codes, five N codes, then the two DEM registers per lane. */
	return lane * 0x100 + (word < 10 ? 0x100 + word * 4 :
			      0x1c8 + (word - 10) * 4);
}

static int mt6789_mipi_tx_init(struct mtk_mipi_tx *tx)
{
	unsigned int lane, word;

	tx->calibration = devm_kcalloc(tx->dev,
				       MT6789_CALIBRATION_LANES * MT6789_CALIBRATION_WORDS,
				       sizeof(*tx->calibration), GFP_KERNEL);
	if (!tx->calibration)
		return -ENOMEM;

	/* Preserve LK's board-specific values before the first controller reset. */
	for (lane = 0; lane < MT6789_CALIBRATION_LANES; lane++)
		for (word = 0; word < MT6789_CALIBRATION_WORDS; word++)
			tx->calibration[lane * MT6789_CALIBRATION_WORDS + word] =
				readl(tx->regs + mt6789_calibration_offset(lane, word));
	return 0;
}

static int mt6789_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	u32 rate = tx->data_rate;
	unsigned int div, i;
	u64 pcw;

	/* Firmware may still be driving the panel through this PLL. */
	if (readl(tx->regs + MT6789_PLL_CON1) & MT6789_PLL_EN)
		return 0;

	if (rate >= 2000000000)
		div = 0;
	else if (rate >= 1000000000)
		div = 1;
	else if (rate >= 500000000)
		div = 2;
	else if (rate > 250000000)
		div = 3;
	else if (rate >= 125000000)
		div = 4;
	else
		return -EINVAL;

	/* Dedicated D-PHY clock pads, with no board lane swapping. */
	mtk_phy_set_bits(tx->regs + MT6789_CK_CKMODE, BIT(0));
	/* MT6789 analog defaults, before releasing the bandgap tie-low. */
	writel(0, tx->regs + MT6789_PRESERVED);
	writel(0x00ff12e0, tx->regs + MT6789_PLL_CON4);
	writel(0x3fff0180, tx->regs + MT6789_LANE_CON);
	usleep_range(500, 600);
	writel(0x3fff0080, tx->regs + MT6789_LANE_CON);

	for (i = 0; i < 5; i++)
		mtk_phy_set_bits(tx->regs + MT6789_LANE_SW_CTL(i), BIT(0));

	mtk_phy_set_bits(tx->regs + MT6789_PLL_PWR, MT6789_PLL_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(tx->regs + MT6789_PLL_PWR, MT6789_PLL_ISO_EN);

	pcw = div_u64(((u64)rate << div) << 24, 26000000);
	writel(pcw, tx->regs + MT6789_PLL_PCW);
	mtk_phy_update_field(tx->regs + MT6789_PLL_CON1, MT6789_PLL_POSDIV, div);
	mtk_phy_set_bits(tx->regs + MT6789_PLL_CON1, MT6789_PLL_EN);
	usleep_range(50, 100);
	mtk_phy_set_bits(tx->regs + MT6789_SW_CTRL_CON4, BIT(0));

	return 0;
}

static void mt6789_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);

	mtk_phy_clear_bits(tx->regs + MT6789_PLL_CON1, MT6789_PLL_EN);
	mtk_phy_clear_bits(tx->regs + MT6789_SW_CTRL_CON4, BIT(0));
	mtk_phy_set_bits(tx->regs + MT6789_PLL_PWR, MT6789_PLL_ISO_EN);
	mtk_phy_clear_bits(tx->regs + MT6789_PLL_PWR, MT6789_PLL_PWR_ON);
	writel(0x3fff0180, tx->regs + MT6789_LANE_CON);
	writel(0x3fff0100, tx->regs + MT6789_LANE_CON);
}

static unsigned long mt6789_pll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	u32 con = readl(tx->regs + MT6789_PLL_CON1);
	u32 div = FIELD_GET(MT6789_PLL_POSDIV, con);

	if (!(con & MT6789_PLL_EN))
		return tx->data_rate;

	return ((u64)readl(tx->regs + MT6789_PLL_PCW) * parent_rate) >>
		(24 + div);
}

static int mt6789_pll_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	unsigned long min_rate = max(req->min_rate, 125000000UL);
	unsigned long max_rate = min(req->max_rate, 2000000000UL);
	unsigned long rate;

	if (min_rate > max_rate)
		return -EINVAL;

	if (readl(tx->regs + MT6789_PLL_CON1) & MT6789_PLL_EN) {
		rate = mt6789_pll_recalc_rate(hw, req->best_parent_rate);
		/* Do not silently underclock the requested video bandwidth. */
		if (rate < req->rate || rate < req->min_rate || rate > req->max_rate)
			return -EBUSY;
		req->rate = rate;
		return 0;
	}

	req->rate = clamp_val(req->rate, min_rate, max_rate);
	return 0;
}

static const struct clk_ops mt6789_pll_ops = {
	.prepare = mt6789_pll_prepare,
	.unprepare = mt6789_pll_unprepare,
	.determine_rate = mt6789_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mt6789_pll_recalc_rate,
};

static void mt6789_enable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *tx = phy_get_drvdata(phy);
	unsigned int i;

	/* Hand the lanes back to the DSI controller after analog startup. */
	for (i = 0; i < MT6789_CALIBRATION_LANES; i++) {
		unsigned int word;

		for (word = 0; word < MT6789_CALIBRATION_WORDS; word++)
			writel(tx->calibration[i * MT6789_CALIBRATION_WORDS + word],
			       tx->regs + mt6789_calibration_offset(i, word));
	}
	for (i = 0; i < 5; i++) {
		mtk_phy_set_bits(tx->regs + MT6789_LANE_SW_CTL(i) + 4, BIT(0));
		mtk_phy_set_bits(tx->regs + MT6789_LANE_SW_CTL(i) + 0x24, BIT(0));
		mtk_phy_clear_bits(tx->regs + MT6789_LANE_SW_CTL(i), BIT(0));
	}
}

static void mt6789_disable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *tx = phy_get_drvdata(phy);
	unsigned int i;

	for (i = 0; i < 5; i++) {
		mtk_phy_clear_bits(tx->regs + MT6789_LANE_SW_CTL(i) + 4, BIT(0));
		mtk_phy_clear_bits(tx->regs + MT6789_LANE_SW_CTL(i) + 0x24, BIT(0));
		mtk_phy_set_bits(tx->regs + MT6789_LANE_SW_CTL(i), BIT(0));
	}
}

const struct mtk_mipitx_data mt6789_mipitx_data = {
	.mipi_tx_init = mt6789_mipi_tx_init,
	.mipi_tx_clk_ops = &mt6789_pll_ops,
	.mipi_tx_enable_signal = mt6789_enable_signal,
	.mipi_tx_disable_signal = mt6789_disable_signal,
};
