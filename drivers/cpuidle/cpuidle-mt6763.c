// SPDX-License-Identifier: GPL-2.0-only
/* CPU and cluster idle through the MT6763 SSPM mailbox and PSCI. */

#include <linux/atomic.h>
#include <linux/context_tracking.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/smp.h>
#include <linux/workqueue.h>

#include <asm/cpuidle.h>
#include <asm/smp_plat.h>

#define MCDI_CLUSTER_OFF(n)	(4 * (n))
#define MCDI_BUCK_OFF		0x08
#define MCDI_PAUSE		0x18
#define MCDI_AVAILABLE		0x1c
#define MCDI_ACTION		0x24
#define MCDI_WAIT_EVENT		2
#define MCDI_PAUSE_ACK		0x34

#define MT6763_CPU_OFF		0x00010001
#define MT6763_CLUSTER_OFF	0x01010001

/* One mailbox covers both four-core clusters. */
static void __iomem *mailbox;
static atomic_t entering = ATOMIC_INIT(0);
static atomic_t votes = ATOMIC_INIT(0);
static u32 available;
static bool started;
static bool ready;

static __cpuidle int mt6763_enter(struct cpuidle_device *dev,
				  struct cpuidle_driver *drv, int index)
{
	unsigned int cluster = dev->cpu / 4;
	u32 mask, old, bit = BIT(dev->cpu);
	int ret;

	if (!index)
		goto wfi;

	atomic_inc(&entering);
	/* Pair with the hotplug barrier before testing the entry gate. */
	smp_mb__after_atomic();
	/* Acquire the online mask published with the entry gate. */
	if (!smp_load_acquire(&ready) || cpu_pm_enter())
		goto leave;

	if (index == 2) {
		/* Only the last eligible CPU grants SSPM permission to stop the PLL. */
		mask = available & (0xf << (4 * cluster));
		old = atomic_fetch_or(bit, &votes);
		if (((old | bit) & mask) == mask)
			writel(1, mailbox + MCDI_CLUSTER_OFF(cluster));
		ret = psci_cpu_suspend_enter(MT6763_CLUSTER_OFF);
		atomic_fetch_andnot(bit, &votes);
	} else {
		ret = psci_cpu_suspend_enter(MT6763_CPU_OFF);
	}
	cpu_pm_exit();
	atomic_dec(&entering);
	return ret ? -1 : index;

leave:
	atomic_dec(&entering);
wfi:
	if (index)
		ct_cpuidle_enter();
	cpu_do_idle();
	if (index)
		ct_cpuidle_exit();
	return 0;
}

static int mt6763_pause(unsigned int cpu)
{
	int count, ret;

	WRITE_ONCE(ready, false);
	/* Prevent updates to the firmware mask while a CPU can still be idle. */
	smp_mb();
	wake_up_all_idle_cpus();
	ret = read_poll_timeout(atomic_read, count, !count, 10, 100000, false, &entering);
	if (ret) {
		/* Hotplug will abort, so publish the unchanged mask again. */
		smp_store_release(&ready, true);
	}
	return ret;
}

static int mt6763_publish(unsigned int cpu)
{
	if (!started)
		return 0;

	available = cpumask_bits(cpu_online_mask)[0];
	writel(available, mailbox + MCDI_AVAILABLE);
	/* New idle entries must observe the same mask as the firmware. */
	smp_store_release(&ready, true);
	return 0;
}

static struct cpuidle_driver mt6763_idle = {
	.name = "mt6763-mcdi",
	.owner = THIS_MODULE,
	.state_count = 3,
	.states = {
		{
			.name = "WFI",
			.desc = "ARM WFI",
			.exit_latency = 1,
			.target_residency = 1,
			.enter = mt6763_enter,
		}, {
			.name = "CPU_OFF",
			.desc = "CPU power down",
			.exit_latency = 300,
			.target_residency = 4500,
			.enter = mt6763_enter,
			.flags = CPUIDLE_FLAG_TIMER_STOP | CPUIDLE_FLAG_RCU_IDLE,
		}, {
			.name = "CLUSTER_OFF",
			.desc = "Cluster power down",
			.exit_latency = 600,
			.target_residency = 4500,
			.enter = mt6763_enter,
			.flags = CPUIDLE_FLAG_TIMER_STOP | CPUIDLE_FLAG_RCU_IDLE,
		},
	},
};

static void mt6763_start(struct work_struct *work)
{
	cpus_read_lock();
	started = true;
	mt6763_publish(0);
	cpus_read_unlock();
}

static DECLARE_DELAYED_WORK(start_work, mt6763_start);

static bool mt6763_mailbox_idle(void __iomem *base)
{
	return readl(base + MCDI_ACTION) == MCDI_WAIT_EVENT &&
	       !readl(base + MCDI_PAUSE) && !readl(base + MCDI_PAUSE_ACK) &&
	       !readl(base + MCDI_AVAILABLE) && !readl(base + MCDI_BUCK_OFF) &&
	       !readl(base + MCDI_CLUSTER_OFF(0)) && !readl(base + MCDI_CLUSTER_OFF(1));
}

static int mt6763_idle_probe(struct platform_device *pdev)
{
	struct platform_device *timer;
	struct device_node *np;
	struct resource *res;
	int prepare, online, ret;
	unsigned int cpu;
	void __iomem *base, *sram;
	bool idle;

	if (mailbox || nr_cpu_ids > 8 || !psci_ops.cpu_suspend ||
	    !psci_power_state_is_valid(MT6763_CPU_OFF) ||
	    !psci_power_state_is_valid(MT6763_CLUSTER_OFF))
		return -ENODEV;

	/* Mailbox bit numbers follow the hardware topology, not Linux numbering. */
	for_each_possible_cpu(cpu)
		if (cpu_logical_map(cpu) != ((cpu / 4) << 8 | (cpu % 4)))
			return -EINVAL;

	/* The architectural timer cannot wake a powered-down CPU. */
	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6765-timer");
	if (!np || !of_device_is_available(np)) {
		of_node_put(np);
		return -ENODEV;
	}
	timer = of_find_device_by_node(np);
	of_node_put(np);
	if (!timer)
		return -EPROBE_DEFER;
	ret = device_is_bound(&timer->dev) ? 0 : -EPROBE_DEFER;
	put_device(&timer->dev);
	if (ret)
		return ret;

	sram = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sram))
		return PTR_ERR(sram);
	if (resource_size(res) < 0x800)
		return -EINVAL;
	base = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);
	if (resource_size(res) < 0x40)
		return -EINVAL;
	/* SSPM can still be initializing the mailbox when the timer binds. */
	ret = read_poll_timeout(mt6763_mailbox_idle, idle, idle, 1000, 100000,
				false, base);
	if (ret)
		return dev_err_probe(&pdev->dev, -EBUSY, "MCDI mailbox not ready\n");

	prepare = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN, "cpuidle/mt6763:prepare",
					    mt6763_pause, mt6763_publish);
	if (prepare < 0)
		return prepare;
	online = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN, "cpuidle/mt6763:online",
					   mt6763_publish, mt6763_pause);
	if (online < 0) {
		ret = online;
		goto remove_prepare;
	}

	/* Preserve the two persistent firmware diagnostic words. */
	memset_io(sram + 8, 0, 0x800 - 8);
	mailbox = base;
	ret = cpuidle_register(&mt6763_idle, NULL);
	if (ret) {
		mailbox = NULL;
		cpuhp_remove_state_nocalls(online);
		goto remove_prepare;
	}

	/* The boot firmware excludes MCDI for the first ten seconds. */
	schedule_delayed_work(&start_work, 10 * HZ);
	return 0;

remove_prepare:
	cpuhp_remove_state_nocalls(prepare);
	return ret;
}

static const struct of_device_id mt6763_idle_match[] = {
	{ .compatible = "mediatek,mt6763-mcdi" },
	{ }
};

static struct platform_driver mt6763_idle_driver = {
	.probe = mt6763_idle_probe,
	.driver = {
		.name = "mt6763-mcdi",
		.of_match_table = mt6763_idle_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6763_idle_driver);

MODULE_DESCRIPTION("MediaTek MT6763 SSPM CPU idle driver");
MODULE_LICENSE("GPL");
