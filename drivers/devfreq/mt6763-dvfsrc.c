// SPDX-License-Identifier: GPL-2.0-only
/* MT6763 dual-channel LPDDR4X and VCORE resource requests. */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/devfreq.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regulator/driver.h>
#include <linux/soc/mediatek/mt6763-dvfsrc.h>
#include <linux/soc/mediatek/mt6763-sspm.h>

#define DVFSRC_CONTROL		0x00
#define DVFSRC_EMI_REQUEST	0x04
#define DVFSRC_EMI_HRT		0x0c
#define DVFSRC_EMI_MD0		0x10
#define DVFSRC_EMI_MD1		0x14
#define DVFSRC_VCORE_REQUEST	0x18
#define DVFSRC_VCORE_HRT	0x1c
#define DVFSRC_VCORE_MD0	0x20
#define DVFSRC_MD_CONTROL	0x2c
#define DVFSRC_TIMEOUT		0x4c
#define DVFSRC_LEVEL		0x50
#define DVFSRC_LABEL(n)		(0x60 + 4 * (n))
#define DVFSRC_FORCE		0x80
#define DVFSRC_RESERVED1	0x304

#define SW_REQUEST		GENMASK(21, 20)
#define LEVEL_BUSY		GENMASK(15, 0)
#define LEVEL_CURRENT		GENMASK(31, 16)
#define DVFS_TIMEOUT_US		10000

#define SHUFFLE_STRIDE		0x500
#define SHUFFLE_CLK		0xd18
#define SHUFFLE_PLL_PCW		0xd94
#define SHUFFLE_PLL_DIV		0xda0
#define NUM_RATES		3
#define HIGH_RATE		(NUM_RATES - 1)
#define AP_LEVEL_OPP0		3

/* Calibrated PMIC selectors 36 and 47 in the SSPM voltage table. */
static const unsigned int mt6763_voltages[] = { 725000, 793750 };

/* Two LPDDR4X level labels per register, even index in the low half. */
static const u32 mt6763_labels[] = {
	0x00100000, 0x00210020, 0x01000022, 0x01200110,
	0x01220121, 0x02100200, 0x02210220, 0x03220222,
};

struct mt6763_mem {
	void __iomem *base;
	struct device *sspm;
	struct devfreq_dev_profile profile;
	struct devfreq_passive_data passive;
	unsigned long rates[NUM_RATES];
	struct mutex lock; /* Serializes both votes and the hardware transition. */
	unsigned int dram_index;
	unsigned int vcore_sel;
};

/*
 * The one-hot index includes the modem vote. For example, levels 3, 8
 * and 13 all select OPP0 for the AP. Decode the EMI and VCORE nibbles
 * of the programmed label and reject uncalibrated VCORE requests.
 */
static int mt6763_ap_level(u32 val)
{
	u32 level = FIELD_GET(LEVEL_CURRENT, val);
	unsigned int index;
	u32 label;

	if (!is_power_of_2(level))
		return -EIO;

	index = __ffs(level);
	label = mt6763_labels[index / 2] >> (16 * (index % 2));
	switch (label & 0xff) {
	case 0x00:
		return 0;
	case 0x10:
		return 1;
	case 0x20:
		return 2;
	case 0x21:
		return AP_LEVEL_OPP0;
	default:
		return -EIO;
	}
}

static unsigned long mt6763_dram_rate(void __iomem *phy)
{
	u32 pcw = readl(phy + SHUFFLE_PLL_PCW) >> 24;
	u32 div = readl(phy + SHUFFLE_PLL_DIV);
	u32 ckdiv = readl(phy + SHUFFLE_CLK);
	u32 rate;

	/* Decode the trained DDR PHY bank, then map to nominal clock Hz. */
	rate = (52 >> FIELD_GET(GENMASK(19, 18), div)) * pcw;
	rate >>= FIELD_GET(GENMASK(2, 0), div) + FIELD_GET(BIT(27), ckdiv);
	switch (rate) {
	case 2990:
		return 1500000000;
	case 2392:
		return 1200000000;
	case 1599:
		return 800000000;
	default:
		return 0;
	}
}

static void mt6763_modem_votes(struct mt6763_mem *mem, bool suspend)
{
	writel(suspend ? 0 : 0x3e, mem->base + DVFSRC_EMI_MD0);
	writel(0x800080c0, mem->base + DVFSRC_EMI_MD1);
	writel(0x800080c0, mem->base + DVFSRC_VCORE_MD0);
}

static void mt6763_configure(struct mt6763_mem *mem)
{
	void __iomem *base = mem->base;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6763_labels); i++)
		writel(mt6763_labels[i], base + DVFSRC_LABEL(i));

	writel(0x1c14, base + DVFSRC_EMI_HRT);
	writel(0x1c1c, base + DVFSRC_VCORE_HRT);
	mt6763_modem_votes(mem, false);
	writel(4, base + DVFSRC_RESERVED1);
	writel(0x11, base + DVFSRC_TIMEOUT);

	/* Start at firmware OPP0, then release the forced level. */
	writel(0x290299, base + DVFSRC_EMI_REQUEST);
	writel(0x110000, base + DVFSRC_VCORE_REQUEST);
	writel(0x80000, base + DVFSRC_FORCE);
	writel(0x803b, base + DVFSRC_CONTROL);
	writel(0x023b, base + DVFSRC_CONTROL);

	/* Leave modem and bandwidth votes enabled alongside software requests. */
	writel(readl(base + DVFSRC_MD_CONTROL) & ~(BIT(0) | BIT(3) | BIT(5)),
	       base + DVFSRC_MD_CONTROL);
	writel(0x8000c0c0, base + DVFSRC_VCORE_MD0);
}

static int mt6763_get_freq(struct device *dev, unsigned long *freq)
{
	struct mt6763_mem *mem = dev_get_drvdata(dev);
	int level = mt6763_ap_level(readl(mem->base + DVFSRC_LEVEL));

	/* OPP0 and OPP1 both use the fastest DRAM shuffle. */
	if (level < 0)
		return level;
	*freq = mem->rates[min(level, HIGH_RATE)];
	return 0;
}

/*
 * OPP0 and OPP1 share the same nominal DRAM frequency. Modem startup
 * also needs the highest VCORE level, so check the hardware label.
 * The caller holds a minimum-frequency request and a supplier link.
 */
int mt6763_dvfsrc_wait_opp0(struct device *dev)
{
	struct mt6763_mem *mem = dev_get_drvdata(dev);
	u32 val;

	if (!mem || !of_device_is_compatible(dev->of_node, "mediatek,mt6763-dvfsrc"))
		return -ENODEV;

	return readl_poll_timeout(mem->base + DVFSRC_LEVEL, val,
				  !(val & LEVEL_BUSY) && mt6763_ap_level(val) == AP_LEVEL_OPP0,
				  10, 20000);
}
EXPORT_SYMBOL_GPL(mt6763_dvfsrc_wait_opp0);

static void mt6763_request(void __iomem *reg, unsigned int level)
{
	u32 val = readl(reg);

	writel((val & ~SW_REQUEST) | FIELD_PREP(SW_REQUEST, level), reg);
}

static int mt6763_request_level(struct mt6763_mem *mem, unsigned int i)
{
	void __iomem *base = mem->base;
	int ret, min_level;
	u32 val;

	lockdep_assert_held(&mem->lock);

	ret = readl_poll_timeout(base + DVFSRC_LEVEL, val, !(val & LEVEL_BUSY),
				 5, DVFS_TIMEOUT_US);
	if (ret)
		return ret;

	mt6763_request(base + DVFSRC_VCORE_REQUEST, i == HIGH_RATE);
	mt6763_request(base + DVFSRC_EMI_REQUEST, i);

	/* Other resource votes can hold the system above our requested floor. */
	min_level = i == HIGH_RATE ? AP_LEVEL_OPP0 : i;
	return readl_poll_timeout(base + DVFSRC_LEVEL, val,
				  !(val & LEVEL_BUSY) && mt6763_ap_level(val) >= min_level,
				  5, DVFS_TIMEOUT_US);
}

/*
 * OPP0 requires both software requests. Keep the two clients' votes
 * separate so a CPU frequency change cannot withdraw a voltage floor.
 * The regulator can be called from a PM QoS notifier, so it must not
 * issue a nested PM QoS request.
 */
static int mt6763_set_votes(struct mt6763_mem *mem, unsigned int dram,
			    unsigned int sel, struct regulator_dev *rdev)
{
	unsigned int level = sel ? HIGH_RATE : dram;
	int ret, uv;

	lockdep_assert_held(&mem->lock);
	ret = mt6763_request_level(mem, level);
	if (!ret && sel && rdev) {
		uv = rdev_get_supply_voltage(rdev);
		if (uv != mt6763_voltages[sel])
			ret = uv < 0 ? uv : -EIO;
	}
	if (ret) {
		if (mt6763_request_level(mem, mem->vcore_sel ? HIGH_RATE : mem->dram_index))
			dev_err_ratelimited(mem->sspm, "Failed to restore DVFSRC requests\n");
		return ret;
	}

	if (rdev)
		mem->vcore_sel = sel;
	else
		mem->dram_index = dram;
	return 0;
}

static int mt6763_set_voltage_sel(struct regulator_dev *rdev, unsigned int sel)
{
	struct mt6763_mem *mem = rdev_get_drvdata(rdev);

	if (!rdev->supply)
		return -ENODEV;
	if (sel >= ARRAY_SIZE(mt6763_voltages))
		return -EINVAL;

	guard(mutex)(&mem->lock);
	return mt6763_set_votes(mem, mem->dram_index, sel, rdev);
}

static int mt6763_get_voltage_sel(struct regulator_dev *rdev)
{
	struct mt6763_mem *mem = rdev_get_drvdata(rdev);

	/* Report this vote, even if a different client already holds OPP0. */
	return mem->vcore_sel;
}

static const struct regulator_ops mt6763_vcore_ops = {
	.list_voltage = regulator_list_voltage_table,
	.get_voltage_sel = mt6763_get_voltage_sel,
	.set_voltage_sel = mt6763_set_voltage_sel,
};

static const struct regulator_desc mt6763_vcore_desc = {
	.name = "dvfsrc-vcore",
	.of_match = "regulator",
	.supply_name = "vcore",
	.ops = &mt6763_vcore_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.volt_table = mt6763_voltages,
	.n_voltages = ARRAY_SIZE(mt6763_voltages),
};

static int mt6763_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct mt6763_mem *mem = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	unsigned int i;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	guard(mutex)(&mem->lock);
	for (i = 0; i < NUM_RATES; i++)
		if (*freq == mem->rates[i])
			return mt6763_set_votes(mem, i, mem->vcore_sel, NULL);

	return -EINVAL;
}

static int mt6763_mem_suspend(struct device *dev)
{
	struct mt6763_mem *mem = dev_get_drvdata(dev);

	mt6763_modem_votes(mem, true);
	return 0;
}

static int mt6763_mem_resume(struct device *dev)
{
	struct mt6763_mem *mem = dev_get_drvdata(dev);
	u32 val = readl(mem->base + DVFSRC_LEVEL);
	unsigned int index;

	mt6763_modem_votes(mem, false);
	if (mt6763_ap_level(val) < 0)
		return -EIO;

	/* Firmware reverses the four AP-only indices and keeps combined indices. */
	index = __ffs(FIELD_GET(LEVEL_CURRENT, val));
	if (index <= AP_LEVEL_OPP0)
		index = AP_LEVEL_OPP0 - index;
	return mt6763_sspm_init_vcore(mem->sspm, index, true);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6763_mem_pm, mt6763_mem_suspend, mt6763_mem_resume);

static int mt6763_mem_probe(struct platform_device *pdev)
{
	/* The middle rate is trained in bank 2, the lowest in bank 1. */
	static const unsigned int shuffle[] = { 1, 2, 0 };
	struct device *dev = &pdev->dev;
	struct regulator_config cfg = { .dev = dev };
	struct regulator_dev *rdev;
	struct platform_device *supplier;
	struct cpufreq_policy *policy;
	struct resource *res;
	struct device_node *np;
	struct mt6763_mem *mem;
	struct clk *clk;
	struct devfreq *df;
	void __iomem *phy;
	unsigned int i;
	u8 quirk;
	int ret;

	/* Avoid starting the firmware twice if CPUFreq has not probed yet. */
	for_each_possible_cpu(i) {
		policy = cpufreq_cpu_get(i);
		if (!policy)
			return -EPROBE_DEFER;
		cpufreq_cpu_put(policy);
	}

	ret = nvmem_cell_read_u8(dev, "dram-quirk", &quirk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read DRAM revision\n");
	if (!quirk)
		return dev_err_probe(dev, -ENODEV, "unsupported DRAM revision\n");

	mem = devm_kzalloc(dev, sizeof(*mem), GFP_KERNEL);
	if (!mem)
		return -ENOMEM;

	mutex_init(&mem->lock);
	mem->dram_index = HIGH_RATE;

	np = of_parse_phandle(dev->of_node, "mediatek,sspm", 0);
	if (!np)
		return -EINVAL;
	supplier = of_find_device_by_node(np);
	of_node_put(np);
	if (!supplier)
		return -EPROBE_DEFER;

	mem->sspm = &supplier->dev;
	ret = device_is_bound(mem->sspm) ? 0 : -EPROBE_DEFER;
	if (!ret && !device_link_add(dev, mem->sspm, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -ENOMEM;
	put_device(mem->sspm);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, mem);

	mem->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mem->base))
		return PTR_ERR(mem->base);
	if (resource_size(res) < DVFSRC_RESERVED1 + sizeof(u32))
		return -EINVAL;
	phy = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	if (resource_size(res) < 2 * SHUFFLE_STRIDE + SHUFFLE_PLL_DIV + sizeof(u32))
		return -EINVAL;
	clk = devm_clk_get_enabled(dev, "dvfsrc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable DVFSRC clock\n");
	clk = devm_clk_get_enabled(dev, "dramc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot enable DRAMC clock\n");

	for (i = 0; i < NUM_RATES; i++) {
		mem->rates[i] = mt6763_dram_rate(phy + shuffle[i] * SHUFFLE_STRIDE);
		if (!mem->rates[i] || (i && mem->rates[i] <= mem->rates[i - 1]))
			return dev_err_probe(dev, -EINVAL, "invalid DDR PHY table\n");
	}

	for (i = 0; i < NUM_RATES; i++) {
		ret = dev_pm_opp_add(dev, mem->rates[i], mt6763_voltages[i == HIGH_RATE]);
		if (ret)
			goto remove_opps;
	}

	ret = mt6763_sspm_init_vcore(mem->sspm, 0, false);
	if (ret) {
		dev_err(dev, "VCORE firmware setup failed: %d\n", ret);
		goto remove_opps;
	}
	mt6763_configure(mem);
	mem->profile.initial_freq = mem->rates[2];
	mem->profile.target = mt6763_target;
	mem->profile.get_cur_freq = mt6763_get_freq;
	mem->passive.parent_type = CPUFREQ_PARENT_DEV;
	df = devm_devfreq_add_device(dev, &mem->profile, DEVFREQ_GOV_PASSIVE,
				     &mem->passive);
	if (IS_ERR(df)) {
		ret = PTR_ERR(df);
		goto remove_opps;
	}

	np = of_get_child_by_name(dev->of_node, "regulator");
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return 0;
	}
	of_node_put(np);

	cfg.driver_data = mem;
	rdev = devm_regulator_register(dev, &mt6763_vcore_desc, &cfg);
	if (!IS_ERR(rdev))
		return 0;
	ret = dev_err_probe(dev, PTR_ERR(rdev), "cannot register VCORE request\n");
	devm_devfreq_remove_device(dev, df);
remove_opps:
	dev_pm_opp_remove_all_dynamic(dev);
	return ret;
}

static const struct of_device_id mt6763_mem_of_match[] = {
	{ .compatible = "mediatek,mt6763-dvfsrc" },
	{ }
};

static struct platform_driver mt6763_mem_driver = {
	.probe = mt6763_mem_probe,
	.driver = {
		.name = "mt6763-dvfsrc",
		.of_match_table = mt6763_mem_of_match,
		.pm = pm_sleep_ptr(&mt6763_mem_pm),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6763_mem_driver);

MODULE_DESCRIPTION("MediaTek MT6763 VCORE and LPDDR4X scaling");
MODULE_LICENSE("GPL");
