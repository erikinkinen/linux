// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 connectivity subsystem power sequencing */

#include <linux/arm-smccc.h>
#include <linux/array_size.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

#include "mt6763-consys.h"
#include "mt6763-emi.h"

#define CONSYS_CHIP_ID			0x008
#define MT6763_CONSYS_ID		0x0690

#define CONSYS_MCU_ACR			0x110
#define CONSYS_MBIST			BIT(18)
#define WBG_AFE_01			0x010
#define WBG_PLL_03			0x038
#define WBG_PLL_05			0x040
#define WBG_WB_TX_01			0x088

#define INFRA_EMI_ADDR			GENMASK(12, 0)
#define INFRA_EMI_ENABLE		BIT(13)
#define INFRA_EMI_MASK			(INFRA_EMI_ADDR | INFRA_EMI_ENABLE)
#define CONSYS_CTRL_SIZE		(SZ_64K + SZ_32K)
#define CONSYS_APC0			0x00b6da28
#define CONSYS_APC1			0x00b6db6d
#define INFRA_CONN_EMI_REMAP		0x380
#define INFRA_PROTECT_STA1		0x228
#define INFRA_CONN_PROTECT		GENMASK(14, 13)
#define SPM_PWR_STATUS			0x180
#define SPM_PWR_STATUS_2ND		0x184
#define SPM_CONN_PWR			BIT(1)
#define WLAN_MPU_REGION			23
#define WLAN_APC0			0x00b6da2d
#define CONSYS_MPU_REGION		24

struct mt6763_supply {
	const char *name;
	struct regulator *reg;
	bool pending;
};

struct mt6763_consys {
	void __iomem *mcu;
	void __iomem *afe;
	void __iomem *ctrl;
	struct regmap *infra;
	struct regmap *spm;
	struct mt6763_btif *btif;
	struct platform_device *wlan;
	/* Serialize the station power vote with suspend and firmware handoff. */
	struct mutex wlan_lock;
	int wlan_irq;
	bool wlan_enabled;
	bool wlan_retained;
	int wlan_resume_error;
	phys_addr_t emi;
	bool remapped;
	bool running;
	struct device *pd;
	struct clk *xo;
	struct reset_control *rst;
	struct mt6763_supply vcn18;
	struct mt6763_supply vcn33_bt;
	struct mt6763_supply vcn33_wifi;
	struct mt6763_supply vcn28;
};

static int mt6763_consys_get_memory(struct device *dev, struct device_node *mcu)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(mcu, "memory-region", 0);
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	struct reserved_mem *rmem;

	if (!np || !of_property_read_bool(np, "no-map") || of_property_read_bool(np, "reusable"))
		return -EINVAL;

	rmem = of_reserved_mem_lookup(np);
	if (!rmem || rmem->size != SZ_2M || !IS_ALIGNED(rmem->base, SZ_2M) ||
	    rmem->base < SZ_1G || (rmem->base >> 21) > INFRA_EMI_ADDR)
		return -EINVAL;

	conn->emi = rmem->base;
	conn->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(conn->infra))
		return PTR_ERR(conn->infra);

	return 0;
}

/*
 * Firmware reports 64 KiB indices relative to DRAM, but takes physical
 * indices in the SET request. Bit 31 requests locking in the final SMC.
 * Firmware need not echo the request bit in the access permissions.
 */
static int mt6763_consys_check_emi(u32 region, phys_addr_t start, size_t size, u32 apc,
				   bool setup)
{
	const u32 first = start >> 16;
	const u32 last = (start + size - 1) >> 16;
	const u32 base = SZ_1G >> 16;
	struct arm_smccc_res res;
	u32 sa, ea, apc0, apc1;
	int group;

	for (int attempt = 0; attempt < 2; attempt++) {
		sa = mt6763_emi_read(EMI_MPU_SA(region));
		ea = mt6763_emi_read(EMI_MPU_EA(region));
		apc0 = mt6763_emi_read(EMI_MPU_APC(region, 0));
		apc1 = mt6763_emi_read(EMI_MPU_APC(region, 1));
		if (sa == first - base && ea == last - base &&
		    (apc0 & ~EMI_MPU_LOCK) == (apc & ~EMI_MPU_LOCK) && apc1 == CONSYS_APC1)
			return 0;

		/* Never replace a live slot or retry a partial programming. */
		if (!setup || attempt || sa || ea || apc0 || apc1)
			return -EACCES;

		for (group = 1; group >= 0; group--) {
			u32 perms = group ? CONSYS_APC1 : apc;

			arm_smccc_smc(MT6763_SIP_EMIMPU_SET,
				      first | (region << 24),
				      last | (group << 24), perms, 0, 0, 0, 0, &res);
			if (res.a0)
				return -EIO;
		}
	}

	return -EACCES;
}

static int mt6763_consys_protect_emi(u32 region, phys_addr_t start, size_t size, u32 apc)
{
	return mt6763_consys_check_emi(region, start, size, apc, true);
}

/*
 * These MT6356 LDOs have no upstream supply or coupling. A hardware
 * disable error leaves the last enable reference on the same handle.
 * Runtime PM serializes boot and teardown with the active clients. While
 * powered, wlan_lock protects the WiFi vote and the BTIF session protects
 * the shared FM/GNSS vote. Keep pending releases independent per handle.
 */
static int mt6763_supply_retry(struct device *dev, struct mt6763_supply *supply)
{
	int ret;

	if (!supply->pending)
		return 0;

	ret = regulator_disable(supply->reg);
	if (ret)
		dev_err_ratelimited(dev, "%s release still pending: %d\n", supply->name, ret);
	else
		supply->pending = false;
	return ret;
}

static int mt6763_supply_enable(struct device *dev, struct mt6763_supply *supply)
{
	int ret;

	ret = mt6763_supply_retry(dev, supply);
	if (ret)
		return ret;

	return regulator_enable(supply->reg);
}

static int mt6763_supply_disable(struct device *dev, struct mt6763_supply *supply)
{
	if (!regulator_disable(supply->reg))
		return 0;

	supply->pending = true;
	usleep_range(1000, 2000);
	return mt6763_supply_retry(dev, supply);
}

int mt6763_vcn28_get(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);

	return mt6763_supply_enable(dev, &conn->vcn28);
}

int mt6763_vcn28_put(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);

	return mt6763_supply_disable(dev, &conn->vcn28);
}

/* With clients quiesced, give every stranded vote a chance to drain. */
static int mt6763_retry_supplies(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	struct mt6763_supply *supplies[] = {
		&conn->vcn33_wifi, &conn->vcn28, &conn->vcn33_bt, &conn->vcn18,
	};
	int ret = 0;

	for (size_t i = 0; i < ARRAY_SIZE(supplies); i++) {
		int err = mt6763_supply_retry(dev, supplies[i]);

		if (!ret)
			ret = err;
	}
	return ret;
}

/* Do not repair a lost mapping, reprogram an MPU slot or touch WLAN HIF. */
static int mt6763_consys_check_wlan(struct mt6763_consys *conn)
{
	unsigned int value;
	int ret;

	if (!conn->running || !conn->wlan_enabled || pm_runtime_status_suspended(conn->pd) ||
	    !dev_pm_genpd_is_on(conn->pd) || clk_get_rate(conn->xo) != 26000000 ||
	    regulator_is_enabled(conn->vcn18.reg) <= 0 ||
	    regulator_is_enabled(conn->vcn33_bt.reg) <= 0 ||
	    regulator_is_enabled(conn->vcn33_wifi.reg) <= 0)
		return -EHOSTDOWN;

	/* Active wake skips genpd power-on. Check the hardware acknowledgements
	 * before accessing the MCU even if genpd still reports the domain on.
	 */
	ret = regmap_read(conn->spm, SPM_PWR_STATUS, &value);
	if (ret)
		return ret;
	if (!(value & SPM_CONN_PWR))
		return -EHOSTDOWN;
	ret = regmap_read(conn->spm, SPM_PWR_STATUS_2ND, &value);
	if (ret)
		return ret;
	if (!(value & SPM_CONN_PWR))
		return -EHOSTDOWN;

	ret = regmap_read(conn->infra, INFRA_PROTECT_STA1, &value);
	if (ret)
		return ret;
	if (value & INFRA_CONN_PROTECT)
		return -EHOSTDOWN;

	ret = regmap_read(conn->infra, INFRA_CONN_EMI_REMAP, &value);
	if (ret)
		return ret;
	if ((value & INFRA_EMI_MASK) != (INFRA_EMI_ENABLE | (conn->emi >> 21)))
		return -ESTALE;

	ret = mt6763_consys_check_emi(WLAN_MPU_REGION, conn->emi, SZ_512K, WLAN_APC0, false);
	if (ret)
		return ret;
	ret = mt6763_consys_check_emi(CONSYS_MPU_REGION, conn->emi + SZ_512K,
				      SZ_2M - SZ_512K, CONSYS_APC0, false);
	if (ret)
		return ret;

	return readl(conn->mcu + CONSYS_CHIP_ID) == MT6763_CONSYS_ID ? 0 : -ENODEV;
}

int mt6763_consys_wlan_retain(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&conn->wlan_lock);
	if (conn->wlan_retained)
		return -EBUSY;
	if (!conn->wlan || !conn->wlan_enabled)
		return -EHOSTDOWN;

	/* A failed STP session needs a full shutdown. Healthy peers can
	 * still be waiting for their own suspend callbacks at this point.
	 */
	if (mt6763_btif_failed(conn->btif))
		return -EAGAIN;

	/* Retention must never bring up a user-disabled device. */
	ret = pm_runtime_get_if_in_use(dev);
	if (ret <= 0)
		return ret ?: -EHOSTDOWN;
	ret = mt6763_consys_check_wlan(conn);
	if (ret) {
		pm_runtime_put_noidle(dev);
		/* Only the pre-vote STP refusal permits ordinary HIF teardown. */
		return ret == -EAGAIN ? -EIO : ret;
	}

	conn->wlan_resume_error = 0;
	WRITE_ONCE(conn->wlan_retained, true);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6763_consys_wlan_retain);

static void mt6763_consys_drop_wlan_vote(struct device *dev, struct mt6763_consys *conn)
{
	WRITE_ONCE(conn->wlan_retained, false);
	/* The original WLAN enable vote still pins the rails and MCU. */
	pm_runtime_put_noidle(dev);
}

int mt6763_consys_wlan_release(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&conn->wlan_lock);
	if (!conn->wlan_retained)
		return -EINVAL;

	ret = conn->wlan_resume_error ?: mt6763_consys_check_wlan(conn);
	mt6763_consys_drop_wlan_vote(dev, conn);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6763_consys_wlan_release);

static int mt6763_wlan_enable(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&conn->wlan_lock);
	if (conn->wlan_enabled)
		return -EBUSY;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	/* The WLAN firmware owns the first 512 KiB. Deny access from the AP. */
	ret = mt6763_consys_protect_emi(WLAN_MPU_REGION, conn->emi, SZ_512K, WLAN_APC0);
	if (!ret)
		ret = mt6763_supply_enable(dev, &conn->vcn33_wifi);
	if (ret) {
		pm_runtime_put_sync_suspend(dev);
	} else {
		usleep_range(150, 200);
		conn->wlan_enabled = true;
	}

	return ret;
}

static void mt6763_wlan_disable(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);

	guard(mutex)(&conn->wlan_lock);
	if (!conn->wlan_enabled)
		return;
	if (conn->wlan_retained)
		mt6763_consys_drop_wlan_vote(dev, conn);
	conn->wlan_enabled = false;
	mt6763_supply_disable(dev, &conn->vcn33_wifi);
	pm_runtime_put_sync_suspend(dev);
}

static struct platform_device *mt6763_register_wlan(struct platform_device *pdev)
{
	struct mt6763_consys *conn = platform_get_drvdata(pdev);
	static const struct mt6763_wlan_power power = {
		.enable = mt6763_wlan_enable,
		.disable = mt6763_wlan_disable,
	};
	struct resource res[3], *mem;
	unsigned int count = 2;
	int irq;

	mem = platform_get_resource_byname(pdev, IORESOURCE_MEM, "wlan");
	if (!mem)
		return NULL;

	irq = platform_get_irq(pdev, 2);
	if (irq < 0)
		return ERR_PTR(irq);
	conn->wlan_irq = irq;

	res[0] = (struct resource)DEFINE_RES_MEM(mem->start, resource_size(mem));
	res[0].parent = mem;
	res[1] = (struct resource)DEFINE_RES_IRQ(irq);
	mem = platform_get_resource_byname(pdev, IORESOURCE_MEM, "wlan-dma");
	if (mem) {
		res[2] = (struct resource)DEFINE_RES_MEM(mem->start, resource_size(mem));
		res[2].parent = mem;
		count++;
	}
	return platform_device_register_resndata(&pdev->dev, "mt6763-wlan",
						 PLATFORM_DEVID_AUTO, res, count,
						 &power, sizeof(power));
}

static int mt6763_consys_map_emi(struct mt6763_consys *conn)
{
	u32 remap = INFRA_EMI_ENABLE | (conn->emi >> 21);
	unsigned int val;
	int ret;

	ret = regmap_read(conn->infra, INFRA_CONN_EMI_REMAP, &val);
	if (ret)
		return ret;

	val &= INFRA_EMI_MASK;
	if (val == remap)
		return 0;
	if (val)
		return -EBUSY;

	ret = regmap_update_bits(conn->infra, INFRA_CONN_EMI_REMAP,
				 INFRA_EMI_MASK, remap);
	if (ret)
		return ret;

	conn->remapped = true;
	ret = regmap_read(conn->infra, INFRA_CONN_EMI_REMAP, &val);
	if (ret)
		return ret;

	return (val & INFRA_EMI_MASK) == remap ? 0 : -EIO;
}

static int mt6763_consys_unmap_emi(struct mt6763_consys *conn)
{
	int ret;

	if (!conn->remapped)
		return 0;

	ret = regmap_update_bits(conn->infra, INFRA_CONN_EMI_REMAP, INFRA_EMI_MASK, 0);
	if (!ret)
		conn->remapped = false;

	return ret;
}

static int mt6763_consys_boot_rom(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	struct mt6763_wmt_id id;
	int ret, err;
	u32 acr;

	/*
	 * MD1 checks both connectivity reservations before it can start.
	 * Set up the WLAN window with the MCU in reset even when rfkill
	 * keeps the WLAN interface down throughout boot.
	 */
	ret = mt6763_consys_protect_emi(WLAN_MPU_REGION, conn->emi, SZ_512K, WLAN_APC0);
	if (ret)
		return dev_err_probe(dev, ret, "WLAN EMI protection failed\n");

	/* Only the AP and CONN share the remaining 1.5 MiB. */
	ret = mt6763_consys_protect_emi(CONSYS_MPU_REGION, conn->emi + SZ_512K,
					SZ_2M - SZ_512K, EMI_MPU_LOCK | CONSYS_APC0);
	if (ret)
		return dev_err_probe(dev, ret, "connectivity EMI protection failed\n");

	ret = mt6763_consys_map_emi(conn);
	if (ret)
		return ret;

	/* Clear only the CONN-owned control and dump area while in reset. */
	memset_io(conn->ctrl, 0, CONSYS_CTRL_SIZE);
	acr = readl(conn->mcu + CONSYS_MCU_ACR);
	writel(acr | CONSYS_MBIST, conn->mcu + CONSYS_MCU_ACR);

	/* MT6763 AFE calibration defaults for the shared 26 MHz crystal. */
	writel(0, conn->afe + WBG_AFE_01);
	writel(0x000c15f0, conn->afe + WBG_PLL_03);
	writel(0x07900020, conn->afe + WBG_PLL_05);
	writel(0x08440000, conn->afe + WBG_WB_TX_01);
	readl(conn->afe + WBG_WB_TX_01);

	ret = reset_control_deassert(conn->rst);
	if (ret)
		return ret;

	conn->running = true;
	msleep(20);
	ret = mt6763_btif_identify(conn->btif, &id);
	if (ret)
		return ret;

	/* RF calibration needs both independent votes on the shared VCN33. */
	ret = mt6763_supply_enable(dev, &conn->vcn33_wifi);
	if (ret)
		return ret == -ETIMEDOUT ? -EIO : ret;
	ret = mt6763_wmt_calibrate(conn->btif);
	err = mt6763_supply_disable(dev, &conn->vcn33_wifi);
	if (ret)
		return dev_err_probe(dev, ret, "WMT RF calibration failed\n");
	/* A PMIC timeout must not trigger the ROM command retry. */
	if (err)
		return err == -ETIMEDOUT ? -EIO : err;

	dev_dbg(dev, "WMT chip %#x hardware %#x firmware %#x\n", id.chip, id.hw, id.fw);
	return id.chip == MT6763_CONSYS_ID ? 0 : -ENODEV;
}

static int mt6763_consys_runtime_suspend(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	int ret;

	mt6763_retry_supplies(dev);
	mt6763_btif_stop(conn->btif);
	if (conn->running) {
		ret = reset_control_assert(conn->rst);
		if (ret)
			return ret;

		conn->running = false;
	}

	ret = mt6763_consys_unmap_emi(conn);
	if (ret)
		return ret;

	ret = pm_runtime_put_sync_suspend(conn->pd);
	if (ret < 0) {
		pm_runtime_get_noresume(conn->pd);
		return ret;
	}

	clk_disable_unprepare(conn->xo);
	/* Returning a late error would mark the powered-down MCU active. */
	mt6763_supply_disable(dev, &conn->vcn33_bt);
	mt6763_supply_disable(dev, &conn->vcn18);

	return 0;
}

static int mt6763_consys_power_on(struct device *dev, bool *retry)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	u32 id;
	int ret, err;

	/* The register interface is accessible with the processor in reset. */
	ret = reset_control_assert(conn->rst);
	if (ret)
		return ret;

	/* Drain every outstanding release before starting a new power cycle. */
	ret = mt6763_retry_supplies(dev);
	if (ret)
		return ret;

	ret = mt6763_supply_enable(dev, &conn->vcn18);
	if (ret)
		return ret;

	ret = mt6763_supply_enable(dev, &conn->vcn33_bt);
	if (ret)
		goto disable_vcn18;

	/* The two core rails must settle before the shared clock is enabled. */
	usleep_range(150, 200);
	ret = clk_prepare_enable(conn->xo);
	if (ret)
		goto disable_vcn33;

	/* VCN28 supplies the eFuse read during power up. */
	ret = mt6763_vcn28_get(dev);
	if (ret)
		goto disable_xo;

	ret = pm_runtime_resume_and_get(conn->pd);
	if (ret)
		goto disable_vcn28;

	usleep_range(10, 20);
	ret = readl_poll_timeout(conn->mcu + CONSYS_CHIP_ID, id,
				 id == MT6763_CONSYS_ID, 20000, 200000);
	if (ret) {
		dev_err(dev, "connectivity ID read timed out (%#x)\n", id);
		goto put_domain;
	}

	ret = mt6763_consys_boot_rom(dev);
	*retry = ret == -ETIMEDOUT;

put_domain:
	err = mt6763_vcn28_put(dev);
	if (!ret && !err)
		return 0;

	if (mt6763_consys_runtime_suspend(dev)) {
		*retry = false;
		return -EIO;
	}
	return ret ?: err;

disable_vcn28:
	mt6763_vcn28_put(dev);
disable_xo:
	clk_disable_unprepare(conn->xo);
disable_vcn33:
	mt6763_supply_disable(dev, &conn->vcn33_bt);
disable_vcn18:
	mt6763_supply_disable(dev, &conn->vcn18);

	return ret;
}

static int mt6763_consys_runtime_resume(struct device *dev)
{
	bool retry = false;
	int ret;

	ret = mt6763_consys_power_on(dev, &retry);
	if (retry) {
		/*
		 * A lost STP response makes it unsafe to replay the last
		 * command. Only retry after reset, EMI teardown and full
		 * domain shutdown, before either radio owns the transport.
		 */
		dev_warn(dev, "ROM timeout, restarting connectivity processor\n");
		msleep(50);
		retry = false;
		ret = mt6763_consys_power_on(dev, &retry);
	}
	if (ret)
		dev_err(dev, "connectivity startup failed: %d\n", ret);

	return ret;
}

static void mt6763_consys_remove_mcu(void *data)
{
	of_platform_device_destroy(data, NULL);
}

static void mt6763_consys_detach(void *data)
{
	dev_pm_domain_detach(data, true);
}

static int mt6763_consys_attach(struct device *dev, struct device_node *np)
{
	struct device_node *provider __free(device_node) = of_parse_phandle(np, "power-domains", 0);
	struct device_node *scpsys __free(device_node) = of_get_parent(provider);
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	struct platform_device *mcu;
	int ret;

	/* Use the same syscon as the MCU's power controller. */
	if (!scpsys || !of_device_is_compatible(scpsys, "mediatek,mt6763-scpsys"))
		return -ENODEV;
	conn->spm = syscon_node_to_regmap(scpsys);
	if (IS_ERR(conn->spm))
		return PTR_ERR(conn->spm);

	/*
	 * Attaching the sole power domain to the parent platform device would
	 * power it up before probe, ahead of the reset and supply sequence.
	 * Use an independently managed domain for the MCU instead.
	 */
	mcu = of_platform_device_create(np, NULL, dev);
	if (!mcu)
		return -ENODEV;

	ret = devm_add_action_or_reset(dev, mt6763_consys_remove_mcu, &mcu->dev);
	if (ret)
		return ret;

	conn->pd = dev_pm_domain_attach_by_name(&mcu->dev, "conn");
	if (IS_ERR_OR_NULL(conn->pd))
		return conn->pd ? PTR_ERR(conn->pd) : -ENODEV;

	return devm_add_action_or_reset(dev, mt6763_consys_detach, conn->pd);
}

static void mt6763_consys_shutdown(struct platform_device *pdev)
{
	struct mt6763_consys *conn = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;

	pm_runtime_disable(dev);
	if (conn->wlan_enabled) {
		dev_crit(dev, "WLAN still owns the HIF, refusing MCU reset\n");
		return;
	}
	if (!pm_runtime_status_suspended(dev)) {
		mt6763_consys_runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}
	mt6763_retry_supplies(dev);
}

static void mt6763_consys_remove(struct platform_device *pdev)
{
	struct mt6763_consys *conn = platform_get_drvdata(pdev);

	platform_device_unregister(conn->wlan);
	mt6763_btif_unregister_ports(conn->btif);
	mt6763_consys_shutdown(pdev);
}

static int mt6763_supply_init(struct device *dev, struct mt6763_supply *supply, const char *name)
{
	/* A missing supply must not be silently replaced by a dummy rail. */
	supply->name = name;
	supply->reg = devm_regulator_get_optional(dev, name);
	if (IS_ERR(supply->reg))
		return dev_err_probe(dev, PTR_ERR(supply->reg), "failed to get %s\n", name);

	return 0;
}

static int mt6763_consys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mcu __free(device_node) =
		of_get_child_by_name(dev->of_node, "mcu");
	struct mt6763_consys *conn;
	int ret;

	if (!of_device_is_available(mcu))
		return -ENODEV;

	conn = devm_kzalloc(dev, sizeof(*conn), GFP_KERNEL);
	if (!conn)
		return -ENOMEM;

	platform_set_drvdata(pdev, conn);
	mutex_init(&conn->wlan_lock);
	conn->mcu = devm_platform_ioremap_resource_byname(pdev, "mcu");
	if (IS_ERR(conn->mcu))
		return PTR_ERR(conn->mcu);

	conn->rst = devm_reset_control_get_exclusive(dev, "mcu");
	if (IS_ERR(conn->rst))
		return dev_err_probe(dev, PTR_ERR(conn->rst), "failed to get MCU reset\n");

	conn->xo = devm_clk_get(dev, "xo");
	if (IS_ERR(conn->xo))
		return dev_err_probe(dev, PTR_ERR(conn->xo), "failed to get XO clock\n");

	ret = mt6763_supply_init(dev, &conn->vcn18, "vcn18");
	if (ret)
		return ret;
	ret = mt6763_supply_init(dev, &conn->vcn33_bt, "vcn33-bt");
	if (ret)
		return ret;
	ret = mt6763_supply_init(dev, &conn->vcn33_wifi, "vcn33-wifi");
	if (ret)
		return ret;
	ret = mt6763_supply_init(dev, &conn->vcn28, "vcn28");
	if (ret)
		return ret;

	ret = mt6763_consys_get_memory(dev, mcu);
	if (ret)
		return dev_err_probe(dev, ret, "invalid connectivity memory window\n");

	conn->btif = mt6763_btif_get(dev);
	if (IS_ERR(conn->btif))
		return dev_err_probe(dev, PTR_ERR(conn->btif), "failed to get BTIF\n");
	ret = mt6763_btif_load(conn->btif, dev);
	if (ret)
		return ret;

	conn->afe = devm_platform_ioremap_resource_byname(pdev, "afe");
	if (IS_ERR(conn->afe))
		return PTR_ERR(conn->afe);
	conn->ctrl = devm_ioremap(dev, conn->emi + SZ_512K, CONSYS_CTRL_SIZE);
	if (!conn->ctrl)
		return -ENOMEM;

	ret = mt6763_consys_attach(dev, mcu);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach MCU power domain\n");

	ret = regulator_set_voltage(conn->vcn33_bt.reg, 3300000, 3300000);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set VCN33 BT voltage\n");

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto disable_pm;

	ret = pm_runtime_put_sync_suspend(dev);
	if (ret < 0)
		goto disable_pm;

	ret = mt6763_btif_register_ports(conn->btif);
	if (ret)
		goto disable_pm;

	conn->wlan = mt6763_register_wlan(pdev);
	if (IS_ERR(conn->wlan)) {
		ret = PTR_ERR(conn->wlan);
		mt6763_btif_unregister_ports(conn->btif);
		goto disable_pm;
	}

	dev_info(dev, "connectivity processor %#x initialized\n", MT6763_CONSYS_ID);
	return 0;

disable_pm:
	mt6763_consys_shutdown(pdev);
	return dev_err_probe(dev, ret, "failed to initialize connectivity subsystem\n");
}

static bool mt6763_consys_wake_ready(struct mt6763_consys *conn, bool noirq)
{
	struct irq_data *irq = irq_get_irq_data(conn->wlan_irq);

	return irq && device_may_wakeup(&conn->wlan->dev) && irqd_is_wakeup_set(irq) &&
		!irqd_irq_disabled(irq) && (!noirq || irqd_is_wakeup_armed(irq));
}

static int mt6763_consys_suspend(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&conn->wlan_lock);
	/* A child which could not quiesce its DMA channel still owns a vote. */
	if (conn->wlan_enabled && !conn->wlan_retained)
		return -EBUSY;
	if (!conn->wlan_retained) {
		ret = pm_runtime_force_suspend(dev);
		/* Runtime suspend is skipped when the device is already off. */
		if (!ret)
			mt6763_retry_supplies(dev);
		return ret;
	}
	if (!pm_suspend_in_progress() || !mt6763_btif_idle(conn->btif) ||
	    !mt6763_consys_wake_ready(conn, false))
		return -EBUSY;

	ret = mt6763_supply_retry(dev, &conn->vcn28);
	if (ret)
		return ret;

	ret = mt6763_consys_check_wlan(conn);
	if (ret)
		return ret;

	/*
	 * The virtual CONN domain device is outside the WLAN device hierarchy.
	 * Its awake path is cleared by the PM core on the next prepare.
	 */
	device_set_awake_path(conn->pd);
	return 0;
}

static int mt6763_consys_suspend_noirq(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);

	if (READ_ONCE(conn->wlan_retained) &&
	    (!device_awake_path(conn->pd) || device_out_band_wakeup(conn->pd) ||
	     !mt6763_consys_wake_ready(conn, true)))
		return -EAGAIN;
	return 0;
}

static int mt6763_consys_resume(struct device *dev)
{
	struct mt6763_consys *conn = dev_get_drvdata(dev);

	guard(mutex)(&conn->wlan_lock);
	if (!conn->wlan_retained)
		return pm_runtime_force_resume(dev);

	conn->wlan_resume_error = mt6763_consys_check_wlan(conn);
	if (conn->wlan_resume_error)
		mt6763_btif_invalidate(conn->btif);
	return conn->wlan_resume_error;
}

static const struct dev_pm_ops mt6763_consys_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(mt6763_consys_suspend, mt6763_consys_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(mt6763_consys_suspend_noirq, NULL)
	RUNTIME_PM_OPS(mt6763_consys_runtime_suspend, mt6763_consys_runtime_resume, NULL)
};

static const struct of_device_id mt6763_consys_of_match[] = {
	{ .compatible = "mediatek,mt6763-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_consys_of_match);

static struct platform_driver mt6763_consys_driver = {
	.probe = mt6763_consys_probe,
	.remove = mt6763_consys_remove,
	.shutdown = mt6763_consys_shutdown,
	.driver = {
		.name = "mt6763-consys",
		/* Do not unbind the parent around an active WLAN DMA pin. */
		.suppress_bind_attrs = true,
		.of_match_table = mt6763_consys_of_match,
		.pm = pm_ptr(&mt6763_consys_pm_ops),
	},
};

static struct platform_driver * const mt6763_consys_drivers[] = {
	&mt6763_btif_driver,
	&mt6763_consys_driver,
};

static int __init mt6763_consys_init(void)
{
	return platform_register_drivers(mt6763_consys_drivers, ARRAY_SIZE(mt6763_consys_drivers));
}
module_init(mt6763_consys_init);

static void __exit mt6763_consys_exit(void)
{
	platform_unregister_drivers(mt6763_consys_drivers, ARRAY_SIZE(mt6763_consys_drivers));
}
module_exit(mt6763_consys_exit);

MODULE_DESCRIPTION("MediaTek MT6763 connectivity subsystem power controller");
MODULE_LICENSE("GPL");
