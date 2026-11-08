// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "clk-pll.h"
#include "clk-fhctl.h"

#define MT6878_PLL_PCW_CHANGE		0x04
#define MT6878_PLL_ENABLE		0x70
#define MT6878_PLL_ENABLE_SET		0x74
#define MT6878_PLL_ENABLE_CLEAR		0x78
#define MT6878_PLL_RESET_RELEASE		0x80
#define MT6878_HWV_ENABLE_SET		0x38
#define MT6878_HWV_ENABLE_CLEAR		0x3c
#define MT6878_HWV_ENABLE_DONE		0x1c1c
#define MT6878_HWV_RESET_SET		0x40
#define MT6878_HWV_RESET_CLEAR		0x44
#define MT6878_HWV_RESET_DONE		0x1c20
#define MT6878_PLL_VOTE_TIMEOUT_US	100000
#define MT6878_PLL_DONE_TIMEOUT_US	5000000

struct mt6878_pll_config {
	int fh_id;
	struct mtk_pll_data data;
	u32 reset_mask;
};

struct mt6878_pll {
	struct mtk_fh hopping;
	void __iomem *base;
	struct regmap *voter;
	const struct mt6878_pll_config *config;
};

static struct mt6878_pll *to_mt6878_pll(struct clk_hw *hw)
{
	return container_of(to_mtk_clk_pll(hw), struct mt6878_pll, hopping.clk_pll);
}

/* Shared PLLs must release only this AP's vote, not other processors' votes. */
static int mt6878_pll_vote(struct mt6878_pll *pll, bool reset, bool enable)
{
	u32 set = reset ? MT6878_HWV_RESET_SET : MT6878_HWV_ENABLE_SET;
	u32 clear = reset ? MT6878_HWV_RESET_CLEAR : MT6878_HWV_ENABLE_CLEAR;
	u32 done = reset ? MT6878_HWV_RESET_DONE : MT6878_HWV_ENABLE_DONE;
	u32 status = reset ? MT6878_PLL_RESET_RELEASE : MT6878_PLL_ENABLE;
	u32 mask = reset ? pll->config->reset_mask : BIT(pll->hopping.clk_pll.data->pll_en_bit);
	u32 value;
	int ret;

	ret = regmap_write(pll->voter, enable ? set : clear, mask);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(pll->voter, set, value,
				       !!(value & mask) == enable, 1,
				       MT6878_PLL_VOTE_TIMEOUT_US);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(pll->voter, done, value, value & mask,
				       1, MT6878_PLL_DONE_TIMEOUT_US);
	if (ret || !enable)
		return ret;

	return readl_poll_timeout(pll->base + status, value, value & mask,
				  1, MT6878_PLL_DONE_TIMEOUT_US);
}

static void mt6878_pll_tuner(struct mt6878_pll *pll, bool enable)
{
	struct mtk_clk_pll *common = &pll->hopping.clk_pll;
	u32 mask = BIT(common->data->tuner_en_bit);
	u32 value;

	if (!common->tuner_en_addr)
		return;

	value = readl(common->tuner_en_addr);
	value = enable ? value | mask : value & ~mask;
	writel(value, common->tuner_en_addr);
}

static int mt6878_pll_prepare(struct clk_hw *hw)
{
	struct mt6878_pll *pll = to_mt6878_pll(hw);
	u32 mask = BIT(pll->hopping.clk_pll.data->pll_en_bit);
	int ret, cleanup;

	if (!pll->config->reset_mask) {
		writel(mask, pll->base + MT6878_PLL_ENABLE_SET);
		mt6878_pll_tuner(pll, true);
		usleep_range(20, 30);
		return 0;
	}

	ret = mt6878_pll_vote(pll, false, true);
	if (!ret) {
		/* The PLL must settle before its output divider leaves reset. */
		usleep_range(20, 30);
		ret = mt6878_pll_vote(pll, true, true);
	}
	if (!ret)
		return 0;

	/* A failed acknowledgment can still leave a vote latched in hardware. */
	cleanup = mt6878_pll_vote(pll, true, false);
	if (!cleanup)
		cleanup = mt6878_pll_vote(pll, false, false);
	if (cleanup)
		dev_err(pll->hopping.clk_pll.dev, "failed to unwind %s votes: %d\n",
			pll->hopping.clk_pll.data->name, cleanup);
	return ret;
}

static void mt6878_pll_unprepare(struct clk_hw *hw)
{
	struct mt6878_pll *pll = to_mt6878_pll(hw);
	int ret;

	if (!pll->config->reset_mask) {
		mt6878_pll_tuner(pll, false);
		writel(BIT(pll->hopping.clk_pll.data->pll_en_bit),
		       pll->base + MT6878_PLL_ENABLE_CLEAR);
		return;
	}

	ret = mt6878_pll_vote(pll, true, false);
	if (!ret)
		ret = mt6878_pll_vote(pll, false, false);
	if (ret)
		dev_err(pll->hopping.clk_pll.dev, "failed to release %s votes: %d\n",
			pll->hopping.clk_pll.data->name, ret);
}

static int mt6878_pll_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct mt6878_pll *pll = to_mt6878_pll(hw);
	u32 pcw, postdiv;

	if (pll->config->fh_id < 0)
		return mtk_pll_set_rate(hw, rate, parent_rate);

	mtk_pll_calc_values(&pll->hopping.clk_pll, &pcw, &postdiv,
			    rate, parent_rate);
	return pll->hopping.ops->hopping(&pll->hopping, pcw, postdiv);
}

static const struct clk_ops mt6878_pll_ops = {
	.is_prepared = mtk_pll_is_prepared,
	.prepare = mt6878_pll_prepare,
	.unprepare = mt6878_pll_unprepare,
	.recalc_rate = mtk_pll_recalc_rate,
	.determine_rate = mtk_pll_determine_rate,
	.set_rate = mt6878_pll_set_rate,
};

#define MT6878_PLL(_id, _name, _con0, _con1, _bit, _flags, _pcw, _bits, \
		   _tuner, _ten, _tbit, _reset, _fh) { \
	.data = { \
		.id = _id, \
		.name = _name, \
		.reg = _con0, \
		.en_reg = MT6878_PLL_ENABLE, \
		.pll_en_bit = _bit, \
		.flags = _flags, \
		.pd_reg = _con1, \
		.pd_shift = 24, \
		.pcw_reg = _pcw, \
		.pcwbits = _bits, \
		.pcwibits = 8, \
		.pcw_chg_reg = MT6878_PLL_PCW_CHANGE, \
		.fmin = 1500000000UL, \
		.fmax = 3800000000UL, \
		.tuner_reg = _tuner, \
		.tuner_en_reg = _ten, \
		.tuner_en_bit = _tbit, \
	}, \
	.reset_mask = _reset, \
	.fh_id = _fh, \
}

static const struct mt6878_pll_config mt6878_plls[] = {
	MT6878_PLL(CLK_APMIXED_ARMPLL_LL, "armpll-ll", 0x204, 0x208, 9, PLL_AO,
		   0x208, 22, 0, 0, 0, 0, -1),
	MT6878_PLL(CLK_APMIXED_ARMPLL_BL, "armpll-bl", 0x214, 0x218, 8, PLL_AO,
		   0x218, 22, 0, 0, 0, 0, -1),
	MT6878_PLL(CLK_APMIXED_CCIPLL, "ccipll", 0x224, 0x228, 7, PLL_AO,
		   0x228, 22, 0, 0, 0, 0, -1),
	MT6878_PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x304, 0x308, 6, PLL_AO,
		   0x308, 22, 0, 0, 0, BIT(2), 6),
	MT6878_PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x314, 0x318, 5, 0,
		   0x318, 22, 0, 0, 0, BIT(1), -1),
	MT6878_PLL(CLK_APMIXED_MSDCPLL, "msdcpll", 0x35c, 0x360, 4, 0,
		   0x360, 22, 0, 0, 0, 0, 3),
	MT6878_PLL(CLK_APMIXED_MMPLL, "mmpll", 0x324, 0x328, 3, 0,
		   0x328, 22, 0, 0, 0, BIT(0), 5),
	MT6878_PLL(CLK_APMIXED_UFSPLL, "ufspll", 0x36c, 0x370, 2, 0,
		   0x370, 22, 0, 0, 0, 0, 4),
	MT6878_PLL(CLK_APMIXED_APLL1, "apll1", 0x334, 0x338, 1, 0,
		   0x33c, 32, 0x40, 0x0c, 0, 0, -1),
	MT6878_PLL(CLK_APMIXED_APLL2, "apll2", 0x348, 0x34c, 0, 0,
		   0x350, 32, 0x44, 0x0c, 1, 0, -1),
};

/* The AP-owned channels share common controls with MCUPM channels 0-2. */
#define MT6878_FH(_pll, _id, _offset) { \
	.data = { \
		.pll_id = _pll, \
		.fh_id = _id, \
		.fh_ver = FHCTL_PLLFH_V2_SETCLR, \
		.fhx_offset = _offset, \
		.dds_mask = GENMASK(21, 0), \
		.slope0_value = 0x6003c97, \
		.slope1_value = 0x6003c97, \
		.sfstrx_en = BIT(2), \
		.frddsx_en = BIT(1), \
		.fhctlx_en = BIT(0), \
		.tgl_org = BIT(31), \
		.dvfs_tri = BIT(31), \
		.pcwchg = BIT(31), \
		.dt_val = 0, \
		.df_val = 9, \
		.updnlmt_shft = 16, \
		.msk_frddsx_dys = GENMASK(23, 20), \
		.msk_frddsx_dts = GENMASK(19, 16), \
	}, \
}

static const struct mtk_pllfh_data mt6878_fh_data[] = {
	MT6878_FH(CLK_APMIXED_MSDCPLL, 3, 0x78),
	MT6878_FH(CLK_APMIXED_UFSPLL, 4, 0x8c),
	MT6878_FH(CLK_APMIXED_MMPLL, 5, 0xa0),
	MT6878_FH(CLK_APMIXED_MAINPLL, 6, 0xb4),
};

static void mt6878_pll_init_hopping(struct mt6878_pll *pll,
				    struct mtk_pllfh_data *data, spinlock_t *lock)
{
	const struct fhctl_offset *offset;
	struct mtk_fh *fh = &pll->hopping;
	struct fh_pll_regs *regs = &fh->regs;
	void __iomem *base = pll->base + 0xe00;
	void __iomem *channel = base + data->data.fhx_offset;

	data->state.base = base;
	fh->pllfh_data = data;
	fh->lock = lock;
	fh->ops = fhctl_get_ops();
	offset = fhctl_get_offset_table(FHCTL_PLLFH_V2_SETCLR);
	regs->reg_hp_en = base + offset->offset_hp_en;
	regs->reg_hp_en_set = base + offset->offset_hp_en_set;
	regs->reg_hp_en_clr = base + offset->offset_hp_en_clr;
	regs->reg_clk_con = base + offset->offset_clk_con;
	regs->reg_clk_con_set = base + offset->offset_clk_con_set;
	regs->reg_clk_con_clr = base + offset->offset_clk_con_clr;
	regs->reg_rst_con = base + offset->offset_rst_con;
	regs->reg_rst_con_set = base + offset->offset_rst_con_set;
	regs->reg_rst_con_clr = base + offset->offset_rst_con_clr;
	regs->reg_slope0 = base + offset->offset_slope0;
	regs->reg_slope1 = base + offset->offset_slope1;
	regs->reg_cfg = channel + offset->offset_cfg;
	regs->reg_updnlmt = channel + offset->offset_updnlmt;
	regs->reg_dds = channel + offset->offset_dds;
	regs->reg_dvfs = channel + offset->offset_dvfs;
	regs->reg_mon = channel + offset->offset_mon;
	fhctl_hw_init(fh);
}

static void mt6878_pll_unregister(void *data)
{
	struct mt6878_pll *pll = data;

	clk_hw_unregister(&pll->hopping.clk_pll.hw);
}

static int mt6878_apmixed_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clocks;
	struct mtk_pllfh_data *hopping;
	struct resource *res;
	spinlock_t *lock; /* Serializes all AP-owned FHCTL channels. */
	struct mt6878_pll *plls;
	struct regmap *voter;
	void __iomem *base;
	unsigned int i;
	int ret;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	/* FHCTL occupies the final 0x200 bytes of this register window. */
	if (resource_size(res) < 0x1000)
		return -EINVAL;

	hopping = devm_kmemdup(dev, mt6878_fh_data, sizeof(mt6878_fh_data), GFP_KERNEL);
	if (!hopping)
		return -ENOMEM;
	lock = devm_kmalloc(dev, sizeof(*lock), GFP_KERNEL);
	if (!lock)
		return -ENOMEM;
	spin_lock_init(lock);

	voter = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,hardware-voter");
	if (IS_ERR(voter))
		return dev_err_probe(dev, PTR_ERR(voter), "cannot acquire PLL hardware voter\n");

	clocks = devm_kzalloc(dev, struct_size(clocks, hws, CLK_APMIXED_NR_CLK), GFP_KERNEL);
	if (!clocks)
		return -ENOMEM;
	clocks->num = CLK_APMIXED_NR_CLK;
	for (i = 0; i < clocks->num; i++)
		clocks->hws[i] = ERR_PTR(-ENOENT);

	plls = devm_kcalloc(dev, ARRAY_SIZE(mt6878_plls), sizeof(*plls), GFP_KERNEL);
	if (!plls)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mt6878_plls); i++) {
		struct mt6878_pll *pll = &plls[i];
		struct clk_hw *hw;

		pll->base = base;
		pll->voter = voter;
		pll->config = &mt6878_plls[i];
		pll->hopping.clk_pll.dev = dev;
		if (pll->config->fh_id >= 0)
			mt6878_pll_init_hopping(pll, &hopping[pll->config->fh_id - 3], lock);
		hw = mtk_clk_register_pll_ops(&pll->hopping.clk_pll, &pll->config->data,
					      base, &mt6878_pll_ops);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		ret = devm_add_action_or_reset(dev, mt6878_pll_unregister, pll);
		if (ret)
			return ret;
		clocks->hws[pll->config->data.id] = hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clocks);
}

static const struct of_device_id mt6878_apmixed_match[] = {
	{ .compatible = "mediatek,mt6878-apmixedsys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_apmixed_match);

static struct platform_driver mt6878_apmixed_driver = {
	.probe = mt6878_apmixed_probe,
	.driver = {
		.name = "clk-mt6878-apmixedsys",
		.of_match_table = mt6878_apmixed_match,
	},
};
module_platform_driver(mt6878_apmixed_driver);

MODULE_DESCRIPTION("MediaTek MT6878 analog PLL controller");
MODULE_LICENSE("GPL");
