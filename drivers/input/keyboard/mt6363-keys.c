// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>

struct mt6363_key_event {
	struct input_dev *input;
	unsigned int code;
	bool pressed;
};

struct mt6363_keys {
	struct mt6363_key_event event[2][2];
};

static irqreturn_t mt6363_key_irq(int irq, void *data)
{
	struct mt6363_key_event *key = data;

	input_report_key(key->input, key->code, key->pressed);
	input_sync(key->input);

	return IRQ_HANDLED;
}

static int mt6363_keys_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "power", "home" };
	struct device *dev = &pdev->dev;
	struct mt6363_keys *keys;
	struct input_dev *input;
	struct device_node *node;
	int i, irq, ret;

	keys = devm_kzalloc(dev, sizeof(*keys), GFP_KERNEL);
	if (!keys)
		return -ENOMEM;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "MT6363 keys";
	input->phys = "mt6363-keys/input0";
	input->id.bustype = BUS_HOST;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		unsigned int code;

		node = of_get_child_by_name(dev->of_node, names[i]);
		if (!node)
			return dev_err_probe(dev, -EINVAL, "missing %s key\n", names[i]);
		ret = of_property_read_u32(node, "linux,keycodes", &code);
		if (ret)
			goto put_node;

		keys->event[i][0].input = input;
		keys->event[i][0].code = code;
		keys->event[i][0].pressed = true;
		keys->event[i][1].input = input;
		keys->event[i][1].code = code;
		input_set_capability(input, EV_KEY, code);

		irq = of_irq_get(node, 0);
		if (irq < 0) {
			ret = irq;
			goto put_node;
		}
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6363_key_irq,
						IRQF_ONESHOT, dev_name(dev),
						&keys->event[i][0]);
		if (ret)
			goto put_node;

		irq = of_irq_get(node, 1);
		if (irq < 0) {
			ret = irq;
			goto put_node;
		}
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6363_key_irq,
						IRQF_ONESHOT, dev_name(dev),
						&keys->event[i][1]);
		of_node_put(node);
		if (ret)
			return dev_err_probe(dev, ret, "request %s IRQ failed\n", names[i]);
	}

	return input_register_device(input);

put_node:
	of_node_put(node);
	return dev_err_probe(dev, ret, "setup %s key failed\n", names[i]);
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
	},
};
module_platform_driver(mt6363_keys_driver);

MODULE_DESCRIPTION("MediaTek MT6363 PMIC keys");
MODULE_LICENSE("GPL");
