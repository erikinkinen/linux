// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>

struct mt6363_key {
	struct input_dev *input;
	unsigned int code;
	int press_irq;
	bool wakeup;
};

struct mt6363_keys {
	struct mt6363_key key[2];
};

static irqreturn_t mt6363_key_irq(int irq, void *data)
{
	struct mt6363_key *key = data;
	struct device *dev = key->input->dev.parent;
	bool pressed = irq == key->press_irq;

	if (key->wakeup && pressed)
		pm_stay_awake(dev);

	input_report_key(key->input, key->code, pressed);
	input_sync(key->input);

	if (key->wakeup && !pressed)
		pm_relax(dev);

	return IRQ_HANDLED;
}

static int mt6363_keys_suspend(struct device *dev)
{
	struct mt6363_keys *keys = dev_get_drvdata(dev);
	int i, ret;

	if (!device_may_wakeup(dev))
		return 0;

	for (i = 0; i < ARRAY_SIZE(keys->key); i++) {
		if (!keys->key[i].wakeup)
			continue;

		ret = enable_irq_wake(keys->key[i].press_irq);
		if (ret)
			goto rollback;
	}

	return 0;

rollback:
	while (--i >= 0)
		if (keys->key[i].wakeup)
			disable_irq_wake(keys->key[i].press_irq);

	return ret;
}

static int mt6363_keys_resume(struct device *dev)
{
	struct mt6363_keys *keys = dev_get_drvdata(dev);
	int i;

	if (device_may_wakeup(dev)) {
		for (i = 0; i < ARRAY_SIZE(keys->key); i++)
			if (keys->key[i].wakeup)
				disable_irq_wake(keys->key[i].press_irq);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6363_keys_pm_ops, mt6363_keys_suspend,
				mt6363_keys_resume);

static int mt6363_keys_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "power", "home" };
	struct device *dev = &pdev->dev;
	struct mt6363_keys *keys;
	struct input_dev *input;
	bool wakeup = false;
	int i, irq, ret;

	keys = devm_kzalloc(dev, sizeof(*keys), GFP_KERNEL);
	if (!keys)
		return -ENOMEM;

	platform_set_drvdata(pdev, keys);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "MT6363 keys";
	input->phys = "mt6363-keys/input0";
	input->id.bustype = BUS_HOST;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct device_node *node __free(device_node) =
			of_get_child_by_name(dev->of_node, names[i]);
		struct mt6363_key *key = &keys->key[i];

		if (!node)
			return dev_err_probe(dev, -EINVAL, "missing %s key\n", names[i]);
		ret = of_property_read_u32(node, "linux,keycodes", &key->code);
		if (ret)
			return dev_err_probe(dev, ret, "missing %s keycode\n", names[i]);

		key->input = input;
		key->wakeup = of_property_read_bool(node, "wakeup-source");
		wakeup |= key->wakeup;
		input_set_capability(input, EV_KEY, key->code);

		key->press_irq = of_irq_get(node, 0);
		if (key->press_irq <= 0)
			return dev_err_probe(dev, key->press_irq ?: -EINVAL,
					     "missing %s press IRQ\n", names[i]);

		ret = devm_request_threaded_irq(dev, key->press_irq, NULL, mt6363_key_irq,
						IRQF_ONESHOT, dev_name(dev), key);
		if (ret)
			return dev_err_probe(dev, ret, "request %s press IRQ failed\n", names[i]);

		irq = of_irq_get(node, 1);
		if (irq <= 0)
			return dev_err_probe(dev, irq ?: -EINVAL,
					     "missing %s release IRQ\n", names[i]);

		ret = devm_request_threaded_irq(dev, irq, NULL, mt6363_key_irq,
						IRQF_ONESHOT, dev_name(dev), key);
		if (ret)
			return dev_err_probe(dev, ret, "request %s release IRQ failed\n", names[i]);
	}

	if (wakeup) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	return input_register_device(input);
}

static const struct of_device_id mt6363_keys_of_match[] = {
	{ .compatible = "mediatek,mt6363-keys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6363_keys_of_match);

static struct platform_driver mt6363_keys_driver = {
	.probe = mt6363_keys_probe,
	.driver = {
		.name = "mt6363-keys",
		.of_match_table = mt6363_keys_of_match,
		.pm = pm_sleep_ptr(&mt6363_keys_pm_ops),
	},
};
module_platform_driver(mt6363_keys_driver);

MODULE_DESCRIPTION("MediaTek MT6363 PMIC keys");
MODULE_LICENSE("GPL");
