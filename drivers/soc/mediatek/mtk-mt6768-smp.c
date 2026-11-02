// SPDX-License-Identifier: GPL-2.0-only
/* Complete the MT6768 firmware core-power transition after PSCI CPU_OFF. */
#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/of.h>
#include <asm/smp_plat.h>

#define MT6768_SIP_CORE_DOWN	0xc2000212

static cpumask_t mt6768_powered_cpus;
static cpumask_t mt6768_failed_cpus;

static int mt6768_cpu_prepare(unsigned int cpu)
{
	/* Never retry CPU_ON with an incomplete firmware power transition. */
	return cpumask_test_cpu(cpu, &mt6768_failed_cpus) ? -EIO : 0;
}

static int mt6768_cpu_online(unsigned int cpu)
{
	cpumask_set_cpu(cpu, &mt6768_powered_cpus);
	return 0;
}

static int mt6768_cpu_dead(unsigned int cpu)
{
	struct arm_smccc_res res;
	u64 mpidr = cpu_logical_map(cpu);

	/* A failed CPU_ON rollback must not power off an unstarted CPU. */
	if (!cpumask_test_and_clear_cpu(cpu, &mt6768_powered_cpus))
		return 0;

	/*
	 * PSCI CPU_OFF removes the core's power acknowledgment but leaves its
	 * software power request asserted. Complete the firmware transition on
	 * a surviving CPU before a subsequent PSCI CPU_ON can request power.
	 */
	arm_smccc_smc(MT6768_SIP_CORE_DOWN, MPIDR_AFFINITY_LEVEL(mpidr, 1),
		      0, 0, 0, 0, 0, 0, &res);
	if ((s32)res.a0 < 0) {
		cpumask_set_cpu(cpu, &mt6768_failed_cpus);
		pr_err("mt6768-smp: CPU%u power-down completion failed: %ld\n",
		       cpu, (long)(s32)res.a0);
		/* The CPU is already dead; teardown cannot be rolled back here. */
	}
	return 0;
}

static int __init mt6768_smp_init(void)
{
	struct device_node *np;
	unsigned int cpu;
	int state, ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6768-smp-v1");
	if (!np)
		return 0;
	ret = of_device_is_available(np);
	of_node_put(np);
	if (!ret)
		return 0;

	/* This ABI numbers eight cores using MPIDR Aff1, with Aff0 zero. */
	for_each_possible_cpu(cpu)
		if (cpu_logical_map(cpu) & ~0x700ULL)
			return -EINVAL;

	cpumask_copy(&mt6768_powered_cpus, cpu_online_mask);
	state = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					  "soc/mt6768:online", mt6768_cpu_online, NULL);
	if (state < 0)
		return state;
	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
					"soc/mt6768:dead", mt6768_cpu_prepare,
					mt6768_cpu_dead);
	if (ret < 0)
		cpuhp_remove_state_nocalls(state);
	return ret < 0 ? ret : 0;
}
early_initcall(mt6768_smp_init);
