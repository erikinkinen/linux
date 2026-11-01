// SPDX-License-Identifier: GPL-2.0-only
/* MT6763 firmware supplements PSCI with explicit cluster/core power calls. */
#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <asm/smp_plat.h>

struct mt6763_smp_data {
	u32 cluster_down;
	u32 cluster_up;
	u32 core_down;
};

static const struct mt6763_smp_data mt6763_smp_v1 = {
	.cluster_down = 0xc2000215,
	.cluster_up = 0xc2000216,
	.core_down = 0xc2000218,
};

static const struct mt6763_smp_data mt6763_smp_v2 = {
	.cluster_down = 0xc2000210,
	.cluster_up = 0xc2000211,
	.core_down = 0xc2000212,
};

static const struct of_device_id mt6763_smp_match[] = {
	{ .compatible = "mediatek,mt6763-smp", .data = &mt6763_smp_v1 },
	{ .compatible = "mediatek,mt6763-smp-v2", .data = &mt6763_smp_v2 },
	{ }
};

#define AP_PLL_CON3 0x00c
#define AP_PLL_CON4 0x010
#define ARMPLL_CON0(cluster) (0x200 + (cluster) * 0x10)
#define ARMPLL_CON1(cluster) (0x204 + (cluster) * 0x10)
#define ARMPLL_PWR(cluster)  (0x20c + (cluster) * 0x10)

static void __iomem *apmixed;
static const struct mt6763_smp_data *smp_data;
static cpumask_t powered_cpus;
static const u32 pll_sw_con3[] = { GENMASK(22, 19), BIT(16) | BIT(12) | BIT(8) | BIT(4) };
static const u32 pll_sw_con4[] = { BIT(13), BIT(0) };

static int mt6763_cluster(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	if ((mpidr & ~0x103ULL) || (mpidr & 0xff) > 3)
		return -EINVAL;
	return (mpidr >> 8) & 1;
}

static void mt6763_pll_hw_control(unsigned int cluster, bool hardware)
{
	u32 value;

	value = readl(apmixed + AP_PLL_CON3);
	if (hardware)
		value &= ~pll_sw_con3[cluster];
	else
		value |= pll_sw_con3[cluster];
	writel(value, apmixed + AP_PLL_CON3);
	value = readl(apmixed + AP_PLL_CON4);
	if (hardware)
		value &= ~pll_sw_con4[cluster];
	else
		value |= pll_sw_con4[cluster];
	writel(value, apmixed + AP_PLL_CON4);
}

static void mt6763_pll_enable(unsigned int cluster)
{
	u32 value = readl(apmixed + ARMPLL_PWR(cluster));

	/* Preserve an already-running PLL rather than reprogramming its PCW. */
	if ((value & 3) == 1 && (readl(apmixed + ARMPLL_CON0(cluster)) & 1))
		return;
	writel(value | BIT(0), apmixed + ARMPLL_PWR(cluster));
	fsleep(100);
	writel(readl(apmixed + ARMPLL_PWR(cluster)) & ~BIT(1),
	       apmixed + ARMPLL_PWR(cluster));
	fsleep(10);
	writel(readl(apmixed + ARMPLL_CON1(cluster)) | BIT(31),
	       apmixed + ARMPLL_CON1(cluster));
	writel(readl(apmixed + ARMPLL_CON0(cluster)) | BIT(0),
	       apmixed + ARMPLL_CON0(cluster));
	fsleep(100);
}

static bool mt6763_cluster_online(unsigned int cluster)
{
	unsigned int cpu;

	for_each_online_cpu(cpu)
		if (mt6763_cluster(cpu) == cluster)
			return true;
	return false;
}

static int mt6763_sip_call(u32 command, unsigned int argument)
{
	struct arm_smccc_res res;

	arm_smccc_smc(command, argument, 0, 0, 0, 0, 0, 0, &res);
	if ((s32)res.a0 < 0) {
		pr_err("mt6763-smp: SiP %#x(%u) failed: %ld\n",
		       command, argument, (long)(s32)res.a0);
		return -EIO;
	}
	return 0;
}

static int mt6763_cpu_prepare(unsigned int cpu)
{
	int cluster = mt6763_cluster(cpu);

	if (cluster < 0)
		return cluster;
	if (mt6763_cluster_online(cluster))
		return 0;
	mt6763_pll_enable(cluster);
	mt6763_pll_hw_control(cluster, true);
	pr_info("mt6763-smp: powering cluster %d before CPU%u\n", cluster, cpu);
	return mt6763_sip_call(smp_data->cluster_up, cluster);
}

static int mt6763_cpu_online(unsigned int cpu)
{
	cpumask_set_cpu(cpu, &powered_cpus);
	return 0;
}

static int mt6763_cpu_dead(unsigned int cpu)
{
	int cluster = mt6763_cluster(cpu);
	int ret;

	/* Do not power down a core during rollback of an unsuccessful startup. */
	if (!cpumask_test_and_clear_cpu(cpu, &powered_cpus))
		return 0;
	if (cluster < 0)
		return cluster;
	ret = mt6763_sip_call(smp_data->core_down,
			      cluster * 4 + (cpu_logical_map(cpu) & 0xff));
	if (ret || mt6763_cluster_online(cluster))
		return ret;
	ret = mt6763_sip_call(smp_data->cluster_down, cluster);
	if (ret)
		return ret;
	mt6763_pll_hw_control(cluster, false);
	writel(readl(apmixed + ARMPLL_CON0(cluster)) & ~BIT(0),
	       apmixed + ARMPLL_CON0(cluster));
	writel(readl(apmixed + ARMPLL_PWR(cluster)) | BIT(1),
	       apmixed + ARMPLL_PWR(cluster));
	writel(readl(apmixed + ARMPLL_PWR(cluster)) & ~BIT(0),
	       apmixed + ARMPLL_PWR(cluster));
	return 0;
}

static int __init mt6763_smp_init(void)
{
	struct device_node *np, *clock_np;
	const struct of_device_id *match;
	int state, ret, cluster;

	np = of_find_matching_node_and_match(NULL, mt6763_smp_match, &match);
	if (!np)
		return 0;
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return 0;
	}
	smp_data = match->data;
	clock_np = of_parse_phandle(np, "mediatek,apmixedsys", 0);
	of_node_put(np);
	if (!clock_np)
		return -EINVAL;
	if (!of_device_is_available(clock_np) ||
	    !of_device_is_compatible(clock_np, "mediatek,mt6763-apmixedsys")) {
		of_node_put(clock_np);
		return -EINVAL;
	}
	apmixed = of_iomap(clock_np, 0);
	of_node_put(clock_np);
	if (!apmixed)
		return -ENOMEM;
	cluster = mt6763_cluster(smp_processor_id());
	if (cluster < 0) {
		ret = cluster;
		goto unmap;
	}
	mt6763_pll_hw_control(cluster, true);
	cpumask_copy(&powered_cpus, cpu_online_mask);
	state = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN, "soc/mt6763:online",
					  mt6763_cpu_online, NULL);
	if (state < 0) {
		ret = state;
		goto unmap;
	}
	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN, "soc/mt6763:prepare",
					mt6763_cpu_prepare, mt6763_cpu_dead);
	if (ret >= 0)
		return 0;
	cpuhp_remove_state_nocalls(state);
unmap:
	iounmap(apmixed);
	return ret;
}
early_initcall(mt6763_smp_init);
