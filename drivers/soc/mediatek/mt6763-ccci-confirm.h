/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_CONFIRM_H
#define __MT6763_CCCI_CONFIRM_H

#define A9_MD_LOCKS	(GENMASK(11, 9) | GENMASK(16, 13) | BIT(20))
#define A9_LOG_SIZE	0x13f00

/*
 * This version check supplements the separate digest check of both A9
 * firmware slots. The boot console alone cannot attest to running code.
 * Only examine the written prefix. Fail closed if the banner has wrapped
 * out, another build is reported, or the cursor moves during the scan.
 */
static bool ccci_a9_banner(void __iomem *log)
{
	static const char version[] = "BL31: v1.3(debug):f1a58d20b0";
	const size_t prefix = sizeof("BL31: v") - 1;
	u32 cursor = readl(log + 8);
	bool found = false;
	size_t pos = 0;

	if (readl(log + 4) != A9_LOG_SIZE || !cursor || cursor > A9_LOG_SIZE)
		return false;

	for (u32 i = 0; i < cursor; i++) {
		u8 c = readb_relaxed(log + SZ_256 + i);

		if (pos == sizeof(version) - 1) {
			if (c && c != '\n' && c != '\r')
				return false;
			found = true;
			pos = 0;
		} else if (c == version[pos]) {
			pos++;
		} else {
			if (pos >= prefix)
				return false;

			pos = c == version[0];
		}
	}

	return found && pos < prefix && readl(log + 8) == cursor &&
	       readl(log + 4) == A9_LOG_SIZE;
}

static bool ccci_a9_build(void)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/reserved-memory/atf-log@6ffc0000");
	struct reserved_mem *rmem;
	void __iomem *log;
	bool match;

	if (!np || !of_device_is_available(np) || !of_property_read_bool(np, "no-map") ||
	    of_property_read_bool(np, "reusable"))
		return false;

	rmem = of_reserved_mem_lookup(np);
	if (!rmem || rmem->base != 0x6ffc0000 || rmem->size != SZ_256K)
		return false;

	log = ioremap(rmem->base, SZ_256 + A9_LOG_SIZE);
	if (!log)
		return false;
	match = ccci_a9_banner(log);
	iounmap(log);
	return match;
}

/* The banner belongs to this LK handoff. Recheck the live EMI policy separately. */
static bool ccci_a9_verified(struct device *dev)
{
	const struct ccci_handoff *saved;

	lockdep_assert_held(&dev->mutex);
	if (!device_is_bound(dev) || dev->driver != &mt6763_ccci_driver.driver ||
	    !of_machine_is_compatible("volla,yggdrasil"))
		return false;

	saved = dev_get_drvdata(dev);
	return saved && saved->a9_banner;
}

static bool ccci_a9_clean(struct mt6763_ccci_policy *policy, void __iomem *emi)
{
	policy->violation = readl(emi + A9_EMI_MPUS);
	if (policy->violation)
		return false;

	for (int i = 0; i < 16; i++)
		if (readl(emi + A9_EMI_ABORT(i)) || readl(emi + A9_EMI_RANGE(i)))
			return false;

	policy->violation = readl(emi + A9_EMI_MPUS);
	return !policy->violation && !readl(emi + A9_EMI_MPUT) &&
	       !readl(emi + A9_EMI_MPUT_HIGH);
}

/*
 * A9 rejects both groups with a full-width -4 when the private region
 * byte is set. Repeat only identical final group-zero requests. Even a
 * successful SET fails confirmation since it could have just set the lock.
 */
static int ccci_a9_confirm_regions(struct device *dev, struct mt6763_ccci_policy *policy,
				   void __iomem *emi)
{
	struct mt6763_ccci_locks locks = {};
	const struct ccci_handoff *saved;
	struct arm_smccc_res res;
	int ret;

	ret = ccci_a9_audit(dev, policy, emi, false);
	if (ret)
		return ret;

	saved = dev_get_drvdata(dev);
	if (saved->lock_request != A9_MD_LOCKS || saved->lock_readback ||
	    !ccci_a9_match(MD1_MPU_AP, 0, A9_AP_END - A9_AP_START, MD1_MPU_APC0, MD1_MPU_APC1) ||
	    !ccci_a9_clean(policy, emi))
		return -EACCES;

	for (int i = 0; i < MD1_MPU_COUNT; i++) {
		const struct ccci_mpu *mpu = &saved->policy[i];
		u32 id = le32_to_cpu(mpu->region);

		if (id >= 32)
			return -EUCLEAN;
		if (!(A9_MD_LOCKS & BIT(id)))
			continue;
		if (ccci_lock_region(mpu, &locks) || !(locks.denied & BIT(id)) ||
		    !ccci_a9_clean(policy, emi))
			return -EUCLEAN;
	}

	/* The last AP page is above 4 GiB and cannot use LK's 32-bit byte end. */
	if (locks.denied != A9_MD_LOCKS ||
	    !ccci_a9_match(MD1_MPU_AP, 0, A9_AP_END - A9_AP_START, MD1_MPU_APC0, MD1_MPU_APC1))
		return -EUCLEAN;

	arm_smccc_smc(MT6763_SIP_EMIMPU_SET, A9_AP_START | (MD1_MPU_AP << 24),
		      A9_AP_END, MD1_MPU_APC0 | EMI_MPU_LOCK, 0, 0, 0, 0, &res);
	if (!ccci_a9_match(MD1_MPU_AP, 0, A9_AP_END - A9_AP_START, MD1_MPU_APC0, MD1_MPU_APC1) ||
	    res.a0 != MT6763_SIP_DENIED || ccci_a9_audit(dev, policy, emi, false) ||
	    !ccci_a9_clean(policy, emi))
		return -EUCLEAN;

	return 0;
}

/* Explicit diagnostic with MD1 off and gated, serialized against sleep. */
int mt6763_ccci_confirm_a9(struct device *dev, struct mt6763_ccci_policy *policy, u32 *confirmed)
{
	void __iomem *emi;
	int ret;

	*confirmed = 0;
	guard(device)(dev);
	if (!ccci_a9_verified(dev))
		return -ENODEV;

	if (!policy->attempted || policy->groups != GENMASK(1, 0) ||
	    policy->clients != A9_CLIENTS || policy->violation)
		return -EACCES;

	emi = ccci_boot_emi();
	if (!emi)
		return -ENODEV;
	ret = ccci_a9_confirm_regions(dev, policy, emi);
	iounmap(emi);
	if (!ret)
		*confirmed = A9_MD_LOCKS | BIT(MD1_MPU_AP);

	return ret;
}
EXPORT_SYMBOL_GPL(mt6763_ccci_confirm_a9);

#endif
