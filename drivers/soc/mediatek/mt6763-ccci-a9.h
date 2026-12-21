/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_A9_H
#define __MT6763_CCCI_A9_H

/* Yggdrasil's original four GiB A9 map. The monitor consumes physical pages. */
#define A9_EMI_MPUS	0x1f0
#define A9_AP_START	0x4000
#define A9_AP_END	0x13fff
#define A9_CLIENTS	(BIT(0) | BIT(1) | BIT(3) | BIT(23) | BIT(24))

static bool ccci_a9_match(u32 id, u32 start, u32 end, u32 apc0, u32 apc1)
{
	struct ccci_emi_region r;

	ccci_read_emi(id, &r);
	return r.start == start && r.end == end && r.apc0 == apc0 && r.apc1 == apc1;
}

static int ccci_a9_clients(struct mt6763_ccci_policy *policy)
{
	struct device_node *conn __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt6763-consys");
	struct device_node *mcu __free(device_node) = of_get_child_by_name(conn, "mcu");
	struct device_node *pool __free(device_node) = of_parse_phandle(mcu, "memory-region", 0);
	struct reserved_mem *rmem;
	u32 base;

	policy->clients = 0;
	if (!conn || !mcu || !pool || !of_device_is_available(conn) ||
	    !of_device_is_available(mcu) || !of_device_is_available(pool) ||
	    !of_property_read_bool(pool, "no-map") || of_property_read_bool(pool, "reusable"))
		return -ENODEV;

	rmem = of_reserved_mem_lookup(pool);
	if (!rmem || rmem->size != SZ_2M || !IS_ALIGNED(rmem->base, SZ_2M) ||
	    rmem->base < SZ_1G || rmem->base > 3ULL * SZ_1G - SZ_2M)
		return -ERANGE;

	/* Verify TEE, BL31 and SSPM, then both live connectivity reservations. */
	base = (rmem->base - SZ_1G) >> 16;
	if (ccci_a9_match(0, 0x3000, 0x33bf, 0x80b69b69, 0x00b6db6d))
		policy->clients |= BIT(0);
	if (ccci_a9_match(1, 0x1460, 0x1463, 0x80b6db69, 0x00b6db6d))
		policy->clients |= BIT(1);
	if (ccci_a9_match(3, 0x3ff0, 0x3ffb, 0x00b6db6d, 0x00b6db69))
		policy->clients |= BIT(3);
	if (ccci_a9_match(23, base, base + 7, 0x00b6da2d, 0x00b6db6d))
		policy->clients |= BIT(23);
	if (ccci_a9_match(24, base + 8, base + 31, 0x00b6da28, 0x00b6db6d))
		policy->clients |= BIT(24);

	return policy->clients == A9_CLIENTS ? 0 : -EACCES;
}

static int ccci_a9_audit(struct device *dev, struct mt6763_ccci_policy *policy,
			 void __iomem *emi, bool empty)
{
	struct mt6763_ccci_layout layout;
	u32 active = MD1_MPU_MASK | A9_CLIENTS;
	int ret;

	policy->clients = 0;
	policy->violation = readl(emi + A9_EMI_MPUS);
	if (policy->violation)
		return -EIO;

	ret = ccci_snapshot(dev, &layout);
	if (ret)
		return ret;
	if (!empty)
		active |= BIT(MD1_MPU_AP);
	if (!layout.emi_checked || layout.emi_invalid || layout.emi_grants ||
	    layout.emi_overlaps || layout.emi_active != active || !layout.ap_checked ||
	    (empty ? !layout.ap_empty : !layout.ap_protected))
		return -EACCES;

	return ccci_a9_clients(policy);
}

/*
 * Region 31 is the stock fallback below the existing carveouts. Use the
 * last inclusive page, not the page following RAM. Install group one
 * first. Only the final group zero call requests locking until reset.
 */
static int ccci_a9_install(struct mt6763_ccci_policy *policy, void __iomem *emi)
{
	struct arm_smccc_res res;

	if (!ccci_a9_match(MD1_MPU_AP, 0, 0, 0, 0))
		return -ESTALE;
	policy->violation = readl(emi + A9_EMI_MPUS);
	if (policy->violation)
		return -EIO;

	for (int group = 1; group >= 0; group--) {
		u32 apc = group ? MD1_MPU_APC1 : MD1_MPU_APC0 | EMI_MPU_LOCK;

		policy->attempted = true;
		arm_smccc_smc(MT6763_SIP_EMIMPU_SET, A9_AP_START | (MD1_MPU_AP << 24),
			      A9_AP_END | (group << 24), apc, 0, 0, 0, 0, &res);
		policy->violation = readl(emi + A9_EMI_MPUS);
		if (res.a0 || policy->violation ||
		    !ccci_a9_match(MD1_MPU_AP, 0, A9_AP_END - A9_AP_START,
				   group ? 0 : MD1_MPU_APC0, MD1_MPU_APC1))
			return -EUCLEAN;
		policy->groups |= BIT(group);
	}

	return 0;
}

static int ccci_a9_policy(struct device *dev, struct mt6763_ccci_policy *policy,
			  void __iomem *emi, bool install)
{
	int ret;

	if (install && policy->attempted)
		return -EALREADY;

	ret = ccci_a9_audit(dev, policy, emi, !policy->attempted);
	if (ret || !install)
		return ret;

	ret = ccci_a9_install(policy, emi);
	if (ret)
		return ret;
	if (ccci_a9_audit(dev, policy, emi, false))
		return -EUCLEAN;

	return 0;
}

int mt6763_ccci_ap_policy(struct device *dev, struct mt6763_ccci_policy *policy, bool install)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt6763-emi");
	struct device_node *ram __free(device_node) = of_find_node_by_type(NULL, "memory");
	struct device_node *sspm __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt6763-sspm-suspend-v1");
	struct resource bank, regs;
	void __iomem *emi;
	int ret;

	if (!of_machine_is_compatible("volla,yggdrasil") || !sspm ||
	    !of_device_is_available(sspm) || !np || !of_device_is_available(np) ||
	    of_address_to_resource(np, 0, &regs) || regs.start != 0x10219000 ||
	    resource_size(&regs) < A9_EMI_MPUS + sizeof(u32) ||
	    !ram || of_address_to_resource(ram, 0, &bank) || bank.start != SZ_1G ||
	    bank.end != SZ_1G + SZ_4G - 1)
		return -ENODEV;

	guard(device)(dev);
	emi = ioremap(regs.start, resource_size(&regs));
	if (!emi)
		return -ENOMEM;
	ret = ccci_a9_policy(dev, policy, emi, install);
	iounmap(emi);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6763_ccci_ap_policy);

#endif
