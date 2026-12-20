// SPDX-License-Identifier: GPL-2.0-only
/* CPU and CCI DVFS through the MT6763 boot firmware. */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define DVFS_TAG		0x4d010104
#define DVFS_IPI		BIT(1)
#define MBOX_IN			0x0
#define MBOX_OUT		0x4
#define CMD_TABLE		0
#define CMD_INIT		1
#define CMD_CLUSTER		2

#define CSRAM_SIZE		0x1400
#define CSRAM_MAGIC		0x55aa55aa
#define CSRAM_TABLE(i)		(0x10 + 0x90 * (i))
#define CSRAM_DATA		0x2a0
#define CSRAM_NO_TURBO		0x2b8
#define CSRAM_NO_SCHED		0x2bc
#define CSRAM_LIMIT(i)		(0x320 + 4 * (i))
#define CSRAM_REQUEST(i)	(0x37c + 4 * (i))
#define NUM_CLUSTERS		2
#define NUM_OPPS		16

/*
 * Segment 1, internal MT6356 buck. One voltage selector (500 mV base,
 * 6.25 mV per step) serves all three PLLs. Firmware arbitrates the votes,
 * sequences VSRAM and selects the corresponding CCI operating point.
 */
struct mt6763_opp {
	u16 mhz[3];
	u8 vproc;
	u8 postdiv[3];
	u8 clkdiv[3];
};

static const struct mt6763_opp mt6763_opps[NUM_OPPS] = {
	{ { 1508, 2002, 910 }, 99, { 1, 1, 2 }, { 1, 1, 1 } },
	{ { 1482, 1976, 897 }, 95, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1430, 1937, 884 }, 91, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1404, 1911, 871 }, 87, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1365, 1859, 858 }, 82, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1300, 1807, 806 }, 77, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1235, 1742, 767 }, 72, { 2, 1, 2 }, { 1, 1, 1 } },
	{ { 1183, 1690, 728 }, 67, { 2, 1, 2 }, { 1, 1, 2 } },
	{ { 1105, 1586, 676 }, 61, { 2, 1, 2 }, { 1, 1, 2 } },
	{ { 1001, 1456, 611 }, 55, { 2, 1, 2 }, { 1, 1, 2 } },
	{ {  884, 1287, 559 }, 48, { 2, 2, 2 }, { 1, 1, 2 } },
	{ {  793, 1170, 507 }, 43, { 2, 2, 2 }, { 1, 1, 2 } },
	{ {  715, 1040, 442 }, 38, { 2, 2, 2 }, { 2, 1, 2 } },
	{ {  624,  910, 390 }, 33, { 2, 2, 2 }, { 2, 1, 2 } },
	{ {  481,  715, 299 }, 25, { 2, 2, 2 }, { 2, 1, 4 } },
	{ {  338,  520, 195 }, 16, { 2, 2, 2 }, { 4, 2, 4 } },
};

struct mt6763_dvfs {
	void __iomem *sram;
	void __iomem *data;
	void __iomem *control;
	/* Serialize cluster messages through the single DVFS command slot. */
	struct mutex lock;
	bool timed_out;
	struct cpufreq_frequency_table tables[NUM_CLUSTERS][NUM_OPPS + 1];
};

static int mt6763_cluster(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1);
}

static int mt6763_send(struct mt6763_dvfs *dvfs, u32 cmd, u32 cluster, bool on)
{
	u32 status;
	s32 ack;
	int ret;

	guard(mutex)(&dvfs->lock);
	if (dvfs->timed_out)
		return -EIO;
	if ((readl(dvfs->control + MBOX_IN) | readl(dvfs->control + MBOX_OUT)) & DVFS_IPI)
		return -EBUSY;

	writel(cmd, dvfs->data);
	writel(cluster, dvfs->data + 4);
	writel(on, dvfs->data + 8);
	writel(0, dvfs->data + 12);
	writel(DVFS_IPI, dvfs->control + MBOX_IN);
	ret = readl_poll_timeout(dvfs->control + MBOX_OUT, status, status & DVFS_IPI,
				 10, 100000);
	if (ret) {
		/* A late reply cannot be distinguished from the next one. */
		dvfs->timed_out = true;
		return ret;
	}

	ack = readl(dvfs->data);
	writel(DVFS_IPI, dvfs->control + MBOX_OUT);
	return ack < 0 ? -EIO : 0;
}

static int mt6763_init_sram(struct mt6763_dvfs *dvfs)
{
	void __iomem *base = dvfs->sram;
	unsigned int i, j;
	int ret;

	if ((readl(dvfs->control + MBOX_IN) | readl(dvfs->control + MBOX_OUT)) & DVFS_IPI)
		return -EBUSY;
	for (i = 0; i < 4; i++)
		if (readl(dvfs->data + i * 4) != DVFS_TAG)
			return -ENODEV;

	/* Four guard words, then four banks of 36 words. Bank 3 is unused. */
	memset_io(base, 0, CSRAM_SIZE);
	for (i = 0; i < 4; i++)
		writel(i & 1 ? ~CSRAM_MAGIC : CSRAM_MAGIC, base + i * 4);
	for (i = 0; i < 4; i++) {
		void __iomem *bank = base + CSRAM_TABLE(i);

		if (i < 3) {
			for (j = 0; j < NUM_OPPS; j++) {
				const struct mt6763_opp *opp = &mt6763_opps[j];

				writel(opp->vproc << 16 | opp->mhz[i], bank + 4 * j);
				writel(opp->clkdiv[i] << 16 | opp->postdiv[i],
				       bank + 4 * (j + NUM_OPPS));
			}
		}
		writel(U32_MAX, bank + 8 * NUM_OPPS);
	}
	writel(CSRAM_MAGIC, base + CSRAM_DATA);
	for (i = 0; i < NUM_CLUSTERS; i++) {
		writel(NUM_OPPS - 1, base + CSRAM_LIMIT(i));
		/* Start with the index nearest both boot CPU frequencies. */
		writel(10, base + CSRAM_REQUEST(i));
	}
	ret = mt6763_send(dvfs, CMD_TABLE, 0, false);
	if (ret)
		return ret;
	ret = mt6763_send(dvfs, CMD_INIT, 0, false);
	if (ret)
		return ret;

	writel(1, base + CSRAM_NO_TURBO);
	writel(1, base + CSRAM_NO_SCHED);
	return 0;
}

/*
 * The SSPM parks an idle cluster at its lowest frequency and reapplies
 * the requested OPP on wake. The instantaneous PLL index can therefore
 * stay at 15 indefinitely while the cluster sleeps. Track the persistent
 * firmware request for CPUFreq, including when a remote CPU changes it.
 */
static int mt6763_cpufreq_target(struct cpufreq_policy *policy, unsigned int index)
{
	struct mt6763_dvfs *dvfs = cpufreq_get_driver_data();
	unsigned int id = mt6763_cluster(policy->cpu);

	writel(index, dvfs->sram + CSRAM_REQUEST(id));
	return 0;
}

static unsigned int mt6763_get(unsigned int cpu)
{
	struct mt6763_dvfs *dvfs = cpufreq_get_driver_data();
	unsigned int id = mt6763_cluster(cpu);
	u32 index = readl(dvfs->sram + CSRAM_REQUEST(id));

	return index < NUM_OPPS ? dvfs->tables[id][index].frequency : 0;
}

static int mt6763_online(struct cpufreq_policy *policy)
{
	return mt6763_send(cpufreq_get_driver_data(), CMD_CLUSTER,
			   mt6763_cluster(policy->cpu), true);
}

static int mt6763_offline(struct cpufreq_policy *policy)
{
	return mt6763_send(cpufreq_get_driver_data(), CMD_CLUSTER,
			   mt6763_cluster(policy->cpu), false);
}

static int mt6763_init(struct cpufreq_policy *policy)
{
	struct mt6763_dvfs *dvfs = cpufreq_get_driver_data();
	unsigned int id = mt6763_cluster(policy->cpu);
	struct device *cpu_dev = get_cpu_device(policy->cpu);
	unsigned int i;
	int ret;

	if (id >= NUM_CLUSTERS)
		return -EINVAL;
	for_each_possible_cpu(i)
		if (mt6763_cluster(i) == id)
			cpumask_set_cpu(i, policy->cpus);

	policy->freq_table = dvfs->tables[id];
	policy->cpuinfo.transition_latency = CPUFREQ_DEFAULT_TRANSITION_LATENCY_NS;
	/* Publish the firmware OPPs for passive devfreq clients. */
	for (i = 0; i < NUM_OPPS; i++) {
		ret = dev_pm_opp_add(cpu_dev, policy->freq_table[i].frequency * 1000UL,
				     500000 + mt6763_opps[i].vproc * 6250);
		if (ret)
			goto remove_opps;
	}

	ret = dev_pm_opp_set_sharing_cpus(cpu_dev, policy->cpus);
	if (!ret)
		ret = mt6763_online(policy);
	if (!ret)
		return 0;

remove_opps:
	dev_pm_opp_remove_all_dynamic(cpu_dev);
	return ret;
}

static void mt6763_exit(struct cpufreq_policy *policy)
{
	dev_pm_opp_remove_all_dynamic(get_cpu_device(policy->cpu));
}

static struct cpufreq_driver mt6763_cpufreq = {
	.name = "mt6763-sspm",
	.flags = CPUFREQ_HAVE_GOVERNOR_PER_POLICY | CPUFREQ_IS_COOLING_DEV,
	.verify = cpufreq_generic_frequency_table_verify,
	.init = mt6763_init,
	.exit = mt6763_exit,
	.online = mt6763_online,
	.offline = mt6763_offline,
	.get = mt6763_get,
	.target_index = mt6763_cpufreq_target,
};

static void __iomem *mt6763_map(struct platform_device *pdev, const char *name,
				resource_size_t size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res || resource_size(res) < size)
		return IOMEM_ERR_PTR(-EINVAL);

	return devm_ioremap_resource(&pdev->dev, res);
}

static int mt6763_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_dvfs *dvfs;
	unsigned int i, j;
	u8 segment;
	int ret;

	ret = nvmem_cell_read_u8(dev, "segment", &segment);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read CPU segment\n");
	if (segment != 1)
		return dev_err_probe(dev, -ENODEV, "unsupported CPU segment %u\n", segment);

	dvfs = devm_kzalloc(dev, sizeof(*dvfs), GFP_KERNEL);
	if (!dvfs)
		return -ENOMEM;
	dvfs->sram = mt6763_map(pdev, "sram", CSRAM_SIZE);
	if (IS_ERR(dvfs->sram))
		return PTR_ERR(dvfs->sram);
	dvfs->data = mt6763_map(pdev, "mbox0-data", 16);
	if (IS_ERR(dvfs->data))
		return PTR_ERR(dvfs->data);
	dvfs->control = mt6763_map(pdev, "mbox0-control", 8);
	if (IS_ERR(dvfs->control))
		return PTR_ERR(dvfs->control);
	mutex_init(&dvfs->lock);

	for (i = 0; i < NUM_CLUSTERS; i++) {
		for (j = 0; j < NUM_OPPS; j++)
			dvfs->tables[i][j].frequency = mt6763_opps[j].mhz[i] * 1000;
		dvfs->tables[i][NUM_OPPS].frequency = CPUFREQ_TABLE_END;
	}
	ret = mt6763_init_sram(dvfs);
	if (ret)
		return dev_err_probe(dev, ret, "SSPM DVFS setup failed\n");

	mt6763_cpufreq.driver_data = dvfs;
	return cpufreq_register_driver(&mt6763_cpufreq);
}

static const struct of_device_id mt6763_cpufreq_match[] = {
	{ .compatible = "mediatek,mt6763-sspm-cpufreq" },
	{ }
};

static struct platform_driver mt6763_cpufreq_driver = {
	.probe = mt6763_cpufreq_probe,
	.driver = {
		.name = "mt6763-cpufreq",
		.of_match_table = mt6763_cpufreq_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6763_cpufreq_driver);

MODULE_DESCRIPTION("MediaTek MT6763 SSPM CPU frequency scaling");
MODULE_LICENSE("GPL");
