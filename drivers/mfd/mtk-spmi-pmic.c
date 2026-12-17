// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <linux/bitmap.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#define MTK_PMIC_RCS_INT_DONE	0x41b
#define MTK_PMIC_MAX_IRQS	108

struct mtk_pmic_irq_group {
	u8 first;
	u8 num_regs;
	u8 top_bit;
	u16 enable_reg;
	u16 status_reg;
};

struct mtk_pmic_data {
	const struct mtk_pmic_irq_group *groups;
	u8 num_groups;
	u8 num_irqs;
	u16 top_status_reg;
};

struct mtk_pmic {
	struct device *dev;
	struct regmap *map;
	struct irq_domain *domain;
	const struct mtk_pmic_data *data;
	int irq;
	/* Serialize IRQ mask changes and updates to the PMIC registers. */
	struct mutex irq_lock;
	DECLARE_BITMAP(enabled, MTK_PMIC_MAX_IRQS);
	DECLARE_BITMAP(cached, MTK_PMIC_MAX_IRQS);
};

static const struct mtk_pmic_irq_group mt6363_groups[] = {
	{ 0, 2, 0, 0x1411, 0x141d },
	{ 16, 3, 1, 0x1b11, 0x1b29 },
	{ 48, 2, 2, 0x90f, 0x91b },
	{ 64, 2, 3, 0x37, 0x43 },
	{ 80, 2, 4, 0xf92, 0xf9e },
	{ 88, 3, 6, 0xc24, 0xc36 },
};

static const struct mtk_pmic_irq_group mt6369_groups[] = {
	{ 0, 1, 0, 0x1411, 0x1417 },
	{ 8, 3, 1, 0x1b10, 0x1b22 },
	{ 32, 2, 3, 0x3a, 0x46 },
	{ 48, 1, 4, 0xf92, 0xf9e },
	{ 56, 1, 7, 0x231d, 0x2323 },
};

static const struct mtk_pmic_data mt6363_data = {
	.groups = mt6363_groups,
	.num_groups = ARRAY_SIZE(mt6363_groups),
	.num_irqs = 108,
	.top_status_reg = 0x4e,
};

static const struct mtk_pmic_data mt6369_data = {
	.groups = mt6369_groups,
	.num_groups = ARRAY_SIZE(mt6369_groups),
	.num_irqs = 60,
	.top_status_reg = 0x51,
};

static const struct mtk_pmic_irq_group *mtk_pmic_group(struct mtk_pmic *pmic,
						       unsigned int hwirq)
{
	const struct mtk_pmic_irq_group *group, *found = NULL;
	int i;

	for (i = 0; i < pmic->data->num_groups; i++) {
		group = &pmic->data->groups[i];
		if (hwirq >= group->first && hwirq < group->first + group->num_regs * 8)
			found = group;
	}

	return found;
}

static void mtk_pmic_irq_mask(struct irq_data *data)
{
	struct mtk_pmic *pmic = irq_data_get_irq_chip_data(data);

	__clear_bit(irqd_to_hwirq(data), pmic->enabled);
}

static void mtk_pmic_irq_unmask(struct irq_data *data)
{
	struct mtk_pmic *pmic = irq_data_get_irq_chip_data(data);

	__set_bit(irqd_to_hwirq(data), pmic->enabled);
}

static void mtk_pmic_irq_bus_lock(struct irq_data *data)
{
	struct mtk_pmic *pmic = irq_data_get_irq_chip_data(data);

	mutex_lock(&pmic->irq_lock);
}

static void mtk_pmic_irq_bus_sync_unlock(struct irq_data *data)
{
	struct mtk_pmic *pmic = irq_data_get_irq_chip_data(data);
	const struct mtk_pmic_irq_group *group;
	unsigned int hwirq, offset, reg;

	for_each_set_bit(hwirq, pmic->enabled, pmic->data->num_irqs) {
		if (test_bit(hwirq, pmic->cached))
			continue;
		group = mtk_pmic_group(pmic, hwirq);
		if (!group)
			continue;
		offset = hwirq - group->first;
		reg = group->enable_reg + (offset / 8) * 3;
		regmap_update_bits(pmic->map, reg, BIT(offset % 8), BIT(offset % 8));
		__set_bit(hwirq, pmic->cached);
	}

	for_each_set_bit(hwirq, pmic->cached, pmic->data->num_irqs) {
		if (test_bit(hwirq, pmic->enabled))
			continue;
		group = mtk_pmic_group(pmic, hwirq);
		if (!group)
			continue;
		offset = hwirq - group->first;
		reg = group->enable_reg + (offset / 8) * 3;
		regmap_update_bits(pmic->map, reg, BIT(offset % 8), 0);
		__clear_bit(hwirq, pmic->cached);
	}

	mutex_unlock(&pmic->irq_lock);
}

static int mtk_pmic_irq_set_wake(struct irq_data *data, unsigned int on)
{
	struct mtk_pmic *pmic = irq_data_get_irq_chip_data(data);

	return irq_set_irq_wake(pmic->irq, on);
}

static struct irq_chip mtk_pmic_irq_chip = {
	.name = "mtk-spmi-pmic",
	.irq_mask = mtk_pmic_irq_mask,
	.irq_unmask = mtk_pmic_irq_unmask,
	.irq_set_wake = mtk_pmic_irq_set_wake,
	.irq_bus_lock = mtk_pmic_irq_bus_lock,
	.irq_bus_sync_unlock = mtk_pmic_irq_bus_sync_unlock,
};

static int mtk_pmic_irq_map(struct irq_domain *domain, unsigned int irq,
			    irq_hw_number_t hwirq)
{
	static struct lock_class_key irq_lock, irq_request;
	struct mtk_pmic *pmic = domain->host_data;

	/* Wake setup takes the PMIC, SPMI and EINT IRQ locks in that order. */
	irq_set_lockdep_class(irq, &irq_lock, &irq_request);
	irq_set_chip_data(irq, pmic);
	irq_set_chip_and_handler(irq, &mtk_pmic_irq_chip, handle_level_irq);
	irq_set_nested_thread(irq, true);
	irq_set_parent(irq, pmic->irq);
	irq_set_noprobe(irq);
	return 0;
}

static int mtk_pmic_irq_translate(struct irq_domain *domain,
				  struct irq_fwspec *fwspec,
				  unsigned long *hwirq,
				  unsigned int *type)
{
	struct mtk_pmic *pmic = domain->host_data;

	/* The regulator driver supplies SID, PMIC IRQ and flags. */
	if (fwspec->param_count != 3 || fwspec->param[1] >= pmic->data->num_irqs)
		return -EINVAL;

	*hwirq = fwspec->param[1];
	*type = fwspec->param[2] & IRQ_TYPE_SENSE_MASK;
	return 0;
}

static const struct irq_domain_ops mtk_pmic_irq_domain_ops = {
	.map = mtk_pmic_irq_map,
	.xlate = irq_domain_xlate_twocell,
	.translate = mtk_pmic_irq_translate,
};

static irqreturn_t mtk_pmic_irq_handler(int irq, void *data)
{
	struct mtk_pmic *pmic = data;
	unsigned int top, status, hwirq;
	const struct mtk_pmic_irq_group *group;
	int i, j, bit, ret;

	ret = regmap_read(pmic->map, pmic->data->top_status_reg, &top);
	if (ret)
		return IRQ_NONE;

	for (i = 0; i < pmic->data->num_groups; i++) {
		group = &pmic->data->groups[i];
		if (!(top & BIT(group->top_bit)))
			continue;

		for (j = 0; j < group->num_regs; j++) {
			ret = regmap_read(pmic->map, group->status_reg + j, &status);
			if (ret)
				continue;
			for (bit = 0; bit < 8; bit++) {
				unsigned int virq;

				if (!(status & BIT(bit)))
					continue;
				hwirq = group->first + j * 8 + bit;
				if (hwirq >= pmic->data->num_irqs)
					continue;
				virq = irq_find_mapping(pmic->domain, hwirq);
				if (virq)
					handle_nested_irq(virq);
			}
			regmap_write(pmic->map, group->status_reg + j, status);
		}
	}

	regmap_write(pmic->map, MTK_PMIC_RCS_INT_DONE, 1);
	return IRQ_HANDLED;
}

static const struct regmap_config mtk_pmic_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
};

static void mtk_pmic_remove_domain(void *data)
{
	irq_domain_remove(data);
}

static int mtk_pmic_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct mtk_pmic *pmic;
	unsigned int id;
	int ret, i, j;
	const struct mtk_pmic_irq_group *group;

	pmic = devm_kzalloc(dev, sizeof(*pmic), GFP_KERNEL);
	if (!pmic)
		return -ENOMEM;
	pmic->dev = dev;
	pmic->data = device_get_match_data(dev);
	if (!pmic->data)
		return -EINVAL;
	pmic->map = devm_regmap_init_spmi_ext(sdev, &mtk_pmic_regmap_config);
	if (IS_ERR(pmic->map))
		return PTR_ERR(pmic->map);

	ret = regmap_read(pmic->map, 0xb, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read PMIC ID\n");

	mutex_init(&pmic->irq_lock);
	for (i = 0; i < pmic->data->num_groups; i++) {
		group = &pmic->data->groups[i];
		for (j = 0; j < group->num_regs; j++) {
			ret = regmap_write(pmic->map, group->enable_reg + j * 3, 0);
			if (ret)
				return ret;
			regmap_write(pmic->map, group->status_reg + j, 0xff);
		}
	}
	regmap_write(pmic->map, MTK_PMIC_RCS_INT_DONE, 1);

	pmic->irq = of_irq_get(dev->of_node, 0);
	if (pmic->irq <= 0)
		return pmic->irq ? pmic->irq : -EINVAL;

	pmic->domain = irq_domain_create_linear(of_fwnode_handle(dev->of_node),
						pmic->data->num_irqs,
						&mtk_pmic_irq_domain_ops, pmic);
	if (!pmic->domain)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, mtk_pmic_remove_domain, pmic->domain);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, pmic->irq, NULL, mtk_pmic_irq_handler,
					IRQF_ONESHOT, dev_name(dev), pmic);
	if (ret)
		return ret;

	ret = devm_of_platform_populate(dev);
	if (ret)
		return ret;

	spmi_device_set_drvdata(sdev, pmic);
	dev_info(dev, "PMIC ID %#x\n", id);
	return 0;
}

static const struct of_device_id mtk_pmic_match[] = {
	{ .compatible = "mediatek,mt6363", .data = &mt6363_data },
	{ .compatible = "mediatek,mt6369", .data = &mt6369_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_pmic_match);

static struct spmi_driver mtk_pmic_driver = {
	.driver = {
		.name = "mtk-spmi-pmic",
		.of_match_table = mtk_pmic_match,
	},
	.probe = mtk_pmic_probe,
};
module_spmi_driver(mtk_pmic_driver);

MODULE_DESCRIPTION("MediaTek MT6363 and MT6369 SPMI PMIC core");
MODULE_LICENSE("GPL");
