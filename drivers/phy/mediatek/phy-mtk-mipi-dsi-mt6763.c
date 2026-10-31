// SPDX-License-Identifier: GPL-2.0-only
/* MT6763 MIPI TX PLL and D-PHY sequencing. */

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON		0x00c
#define MIPITX_PLL_PWR		0x028
#define MIPITX_PLL_CON0		0x02c
#define MIPITX_PLL_CON1		0x030
#define MIPITX_PLL_CON2		0x034
#define MIPITX_PLL_CON4		0x03c
#define MIPITX_RTCODE(lane, bit)	(0x100 * ((lane) + 1) + 4 * (bit))
#define MIPITX_SW_CTL_EN(lane)	(0x144 + 0x100 * (lane))
#define MIPITX_CKMODE_EN		0x328
#define PLL_PWR_ON		BIT(0)
#define PLL_ISO_EN		BIT(1)
#define PLL_EN			BIT(4)
#define PLL_POSDIV		GENMASK(10, 8)
#define PLL_SSC_EN		BIT(1)

static int mt6763_mipi_tx_init(struct mtk_mipi_tx *tx)
{
	int lane, bit;

	/* LK calibrates the five physical lanes; retain the exact codes. */
	for (lane = 0; lane < ARRAY_SIZE(tx->rt_code); lane++)
		for (bit = 0; bit < 10; bit++)
			tx->rt_code[lane] |=
				(readl(tx->regs + MIPITX_RTCODE(lane, bit)) & 1) << bit;
	return 0;
}

static int mt6763_mipi_tx_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = tx->regs;
	u32 div, posdiv;
	u64 pcw;
	int lane, bit;

	if (tx->data_rate < 125000000 || tx->data_rate > 2500000000U)
		return -EINVAL;

	if (tx->data_rate >= 2000000000) {
		div = 1;
		posdiv = 0;
	} else if (tx->data_rate >= 1000000000) {
		div = 2;
		posdiv = 1;
	} else if (tx->data_rate >= 500000000) {
		div = 4;
		posdiv = 2;
	} else if (tx->data_rate > 250000000) {
		div = 8;
		posdiv = 3;
	} else {
		div = 16;
		posdiv = 4;
	}

	for (lane = 0; lane < ARRAY_SIZE(tx->rt_code); lane++)
		for (bit = 0; bit < 10; bit++)
			mtk_phy_update_bits(base + MIPITX_RTCODE(lane, bit),
					    BIT(0), tx->rt_code[lane] >> bit);

	mtk_phy_set_bits(base + MIPITX_CKMODE_EN, BIT(0));
	/* Analog setup values from the MT6763 D-PHY initialization sequence. */
	writel(0x00ff12e0, base + MIPITX_PLL_CON4);
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	usleep_range(1000, 1100);
	writel(0x3fff0080, base + MIPITX_LANE_CON);
	for (lane = 0; lane < 5; lane++)
		mtk_phy_clear_bits(base + MIPITX_SW_CTL_EN(lane), BIT(0));

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, PLL_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, PLL_PWR_ON);
	usleep_range(1000, 1100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, PLL_ISO_EN);
	pcw = div_u64(((u64)tx->data_rate * div) << 24, 26000000);
	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, PLL_POSDIV, posdiv);
	/* No spread spectrum until its range is explicitly supported. */
	mtk_phy_clear_bits(base + MIPITX_PLL_CON2, PLL_SSC_EN);
	usleep_range(1000, 1100);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, PLL_EN);
	usleep_range(1000, 1100);

	return 0;
}

static void mt6763_mipi_tx_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = tx->regs;
	int lane;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, PLL_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, PLL_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, PLL_PWR_ON);
	for (lane = 0; lane < 5; lane++)
		mtk_phy_set_bits(base + MIPITX_SW_CTL_EN(lane), BIT(0));
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	writel(0x3fff0100, base + MIPITX_LANE_CON);
}

static int mt6763_mipi_tx_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, 125000000, 2500000000U);

	return 0;
}

static const struct clk_ops mt6763_mipi_tx_clk_ops = {
	.prepare = mt6763_mipi_tx_pll_prepare,
	.unprepare = mt6763_mipi_tx_pll_unprepare,
	.determine_rate = mt6763_mipi_tx_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

static void mt6763_mipi_tx_signal(struct phy *phy)
{
	/* Lane and PLL power must be sequenced together in the clock callbacks. */
}

const struct mtk_mipitx_data mt6763_mipitx_data = {
	.mipi_tx_init = mt6763_mipi_tx_init,
	.mipi_tx_clk_ops = &mt6763_mipi_tx_clk_ops,
	.mipi_tx_enable_signal = mt6763_mipi_tx_signal,
	.mipi_tx_disable_signal = mt6763_mipi_tx_signal,
};
