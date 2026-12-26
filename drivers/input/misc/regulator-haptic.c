// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regulator haptic driver
 *
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 * Author: Jaewon Kim <jaewon02.kim@samsung.com>
 * Author: Hyunhee Kim <hyunhee.kim@samsung.com>
 */

#include <linux/input.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

#define MAX_MAGNITUDE_SHIFT	16

struct regulator_haptic {
	struct device *dev;
	struct input_dev *input_dev;
	struct regulator *regulator;

	struct delayed_work work;
	struct notifier_block notifier;
	struct mutex mutex; /* serializes voltage updates and suspend/resume */

	bool active;
	bool suspended;
	bool timed_out;
	bool faulted;

	unsigned long min_on_time;
	unsigned long max_on_time;
	unsigned long started;
	unsigned int max_volt;
	unsigned int min_volt;
	unsigned int magnitude;
};

static int regulator_haptic_toggle(struct regulator_haptic *haptic, bool on)
{
	int error;

	if (haptic->active == on)
		return 0;

	if (on)
		haptic->started = jiffies;
	error = on ? regulator_enable(haptic->regulator) :
		     regulator_disable(haptic->regulator);

	if (error) {
		if (!on) {
			WRITE_ONCE(haptic->faulted, true);
			/* Retain the enable reference until the stop succeeds. */
			if (haptic->max_on_time)
				queue_delayed_work(system_highpri_wq, &haptic->work,
						   msecs_to_jiffies(100));
		}
		dev_err_ratelimited(haptic->dev, "failed to switch regulator %s: %d\n",
				    str_on_off(on), error);
		return error;
	}

	haptic->active = on;
	return 0;
}

static int regulator_haptic_set_voltage(struct regulator_haptic *haptic,
					unsigned int magnitude)
{
	u64 volt_mag_multi;
	unsigned int intensity;
	int error;

	volt_mag_multi = (u64)(haptic->max_volt - haptic->min_volt) * magnitude;
	intensity = (unsigned int)(volt_mag_multi >> MAX_MAGNITUDE_SHIFT);

	error = regulator_set_voltage(haptic->regulator,
				      intensity + haptic->min_volt,
				      haptic->max_volt);
	if (error) {
		dev_err(haptic->dev, "cannot set regulator voltage to %d: %d\n",
			intensity + haptic->min_volt, error);
		return error;
	}

	if (haptic->max_on_time) {
		int voltage = regulator_get_voltage(haptic->regulator);

		if (voltage < 0)
			return voltage;
		if (voltage < haptic->min_volt || voltage > haptic->max_volt)
			return -ERANGE;
	}

	return regulator_haptic_toggle(haptic, true);
}

static void regulator_haptic_work(struct work_struct *work)
{
	struct regulator_haptic *haptic = container_of(to_delayed_work(work),
						      struct regulator_haptic, work);
	unsigned long elapsed;
	unsigned int magnitude;

	guard(mutex)(&haptic->mutex);

	magnitude = READ_ONCE(haptic->magnitude);
	if (haptic->suspended || READ_ONCE(haptic->faulted))
		goto stop;
	elapsed = jiffies - haptic->started;
	if (!magnitude) {
		/* Allow the motor to spin up only on an ordinary effect stop. */
		if (haptic->active && elapsed < haptic->min_on_time) {
			queue_delayed_work(system_highpri_wq, &haptic->work,
					   haptic->min_on_time - elapsed);
			return;
		}
		goto stop;
	}
	if (haptic->timed_out)
		return;

	/* A gain change or overlapping effect must not extend an active pulse. */
	if (haptic->active && haptic->max_on_time && elapsed >= haptic->max_on_time)
		goto expired;
	if (regulator_haptic_set_voltage(haptic, magnitude))
		goto stop;
	if (!haptic->max_on_time)
		return;
	elapsed = jiffies - haptic->started;
	if (elapsed < haptic->max_on_time) {
		/* Preserve an immediate update queued while setting the voltage. */
		queue_delayed_work(system_highpri_wq, &haptic->work,
				   haptic->max_on_time - elapsed);
		return;
	}

expired:
	haptic->timed_out = true;
stop:
	regulator_haptic_toggle(haptic, false);
	if (!magnitude)
		haptic->timed_out = false;
}

static int regulator_haptic_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct regulator_haptic *haptic = container_of(nb, struct regulator_haptic, notifier);

	if (!(event & REGULATOR_EVENT_OVER_CURRENT))
		return NOTIFY_DONE;

	/* Latch the fault. The notifier may run under a regulator lock. */
	WRITE_ONCE(haptic->faulted, true);
	mod_delayed_work(system_highpri_wq, &haptic->work, 0);
	return NOTIFY_OK;
}

static int regulator_haptic_play_effect(struct input_dev *input, void *data,
					struct ff_effect *effect)
{
	struct regulator_haptic *haptic = input_get_drvdata(input);
	unsigned int magnitude = effect->u.rumble.strong_magnitude;

	WRITE_ONCE(haptic->magnitude, magnitude ?: effect->u.rumble.weak_magnitude);
	mod_delayed_work(system_highpri_wq, &haptic->work, 0);

	return 0;
}

static int regulator_haptic_stop(struct regulator_haptic *haptic, bool suspend)
{
	int error;

	cancel_delayed_work_sync(&haptic->work);
	guard(mutex)(&haptic->mutex);
	haptic->timed_out = false;
	error = regulator_haptic_toggle(haptic, false);
	if (!error && suspend)
		haptic->suspended = true;
	return error;
}

static void regulator_haptic_close(struct input_dev *input)
{
	struct regulator_haptic *haptic = input_get_drvdata(input);

	WRITE_ONCE(haptic->magnitude, 0);
	regulator_haptic_stop(haptic, false);
}

static void regulator_haptic_cleanup(void *data)
{
	struct regulator_haptic *haptic = data;

	disable_delayed_work_sync(&haptic->work);
	guard(mutex)(&haptic->mutex);
	regulator_haptic_toggle(haptic, false);
}

static int regulator_haptic_parse_dt(struct device *dev,
				     struct regulator_haptic *haptic)
{
	struct device_node *node;
	u32 min_ms, max_ms = 0;
	int error;

	node = dev->of_node;
	if (!node) {
		dev_err(dev, "Missing device tree data\n");
		return -EINVAL;
	}

	error = of_property_read_u32(node, "max-microvolt", &haptic->max_volt);
	if (error) {
		dev_err(dev, "cannot parse max-microvolt\n");
		return error;
	}

	error = of_property_read_u32(node, "min-microvolt", &haptic->min_volt);
	if (error) {
		dev_err(dev, "cannot parse min-microvolt\n");
		return error;
	}

	if (haptic->min_volt > haptic->max_volt)
		return -EINVAL;
	if (of_property_present(node, "max-on-time-ms")) {
		error = of_property_read_u32(node, "max-on-time-ms", &max_ms);
		if (error || !max_ms)
			return -EINVAL;
		haptic->max_on_time = msecs_to_jiffies(max_ms);
	}
	if (of_property_present(node, "min-on-time-ms")) {
		error = of_property_read_u32(node, "min-on-time-ms", &min_ms);
		if (error || !min_ms || min_ms > max_ms)
			return -EINVAL;
		haptic->min_on_time = msecs_to_jiffies(min_ms);
	}

	return 0;
}

static int regulator_haptic_probe(struct platform_device *pdev)
{
	struct regulator_haptic *haptic;
	struct input_dev *input_dev;
	int error;

	haptic = devm_kzalloc_obj(&pdev->dev, *haptic);
	if (!haptic)
		return -ENOMEM;

	platform_set_drvdata(pdev, haptic);
	haptic->dev = &pdev->dev;
	mutex_init(&haptic->mutex);

	error = regulator_haptic_parse_dt(&pdev->dev, haptic);
	if (error)
		return error;

	haptic->regulator = devm_regulator_get_exclusive(&pdev->dev, "haptic");
	if (IS_ERR(haptic->regulator))
		return dev_err_probe(&pdev->dev, PTR_ERR(haptic->regulator),
				     "failed to get regulator\n");

	INIT_DELAYED_WORK(&haptic->work, regulator_haptic_work);
	error = devm_add_action_or_reset(&pdev->dev, regulator_haptic_cleanup, haptic);
	if (error)
		return error;

	if (haptic->max_on_time) {
		/* An exclusive get takes over any existing enable reference. */
		error = regulator_is_enabled(haptic->regulator);
		if (error < 0)
			return error;
		haptic->active = error;
		error = regulator_haptic_toggle(haptic, false);
		if (error)
			return error;
	}

	haptic->notifier.notifier_call = regulator_haptic_notify;
	error = devm_regulator_register_notifier(haptic->regulator, &haptic->notifier);
	if (error)
		return error;

	input_dev = devm_input_allocate_device(&pdev->dev);
	if (!input_dev)
		return -ENOMEM;

	haptic->input_dev = input_dev;
	haptic->input_dev->name = "regulator-haptic";
	haptic->input_dev->close = regulator_haptic_close;
	input_set_drvdata(haptic->input_dev, haptic);
	input_set_capability(haptic->input_dev, EV_FF, FF_RUMBLE);

	error = input_ff_create_memless(input_dev, NULL,
					regulator_haptic_play_effect);
	if (error) {
		dev_err(&pdev->dev, "failed to create force-feedback\n");
		return error;
	}

	error = input_register_device(haptic->input_dev);
	if (error) {
		dev_err(&pdev->dev, "failed to register input device\n");
		return error;
	}

	return 0;
}

static int regulator_haptic_suspend(struct device *dev)
{
	struct regulator_haptic *haptic = dev_get_drvdata(dev);
	struct input_dev *input = haptic->input_dev;

	if (haptic->max_on_time) {
		/* Cancel delayed and repeated effects without deleting users' slots. */
		guard(spinlock_irqsave)(&input->event_lock);
		for (int i = 0; i < input->ff->max_effects; i++)
			input_ff_event(input, EV_FF, i, 0);
		WRITE_ONCE(haptic->magnitude, 0);
	}

	return regulator_haptic_stop(haptic, true);
}

static int regulator_haptic_resume(struct device *dev)
{
	struct regulator_haptic *haptic = dev_get_drvdata(dev);

	guard(mutex)(&haptic->mutex);

	haptic->suspended = false;
	if (!haptic->max_on_time && READ_ONCE(haptic->magnitude))
		mod_delayed_work(system_highpri_wq, &haptic->work, 0);

	return 0;
}

static void regulator_haptic_shutdown(struct platform_device *pdev)
{
	regulator_haptic_suspend(&pdev->dev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(regulator_haptic_pm_ops,
		regulator_haptic_suspend, regulator_haptic_resume);

static const struct of_device_id regulator_haptic_dt_match[] = {
	{ .compatible = "regulator-haptic" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, regulator_haptic_dt_match);

static struct platform_driver regulator_haptic_driver = {
	.probe		= regulator_haptic_probe,
	.shutdown	= regulator_haptic_shutdown,
	.driver		= {
		.name		= "regulator-haptic",
		.of_match_table = regulator_haptic_dt_match,
		.pm		= pm_sleep_ptr(&regulator_haptic_pm_ops),
	},
};
module_platform_driver(regulator_haptic_driver);

MODULE_AUTHOR("Jaewon Kim <jaewon02.kim@samsung.com>");
MODULE_AUTHOR("Hyunhee Kim <hyunhee.kim@samsung.com>");
MODULE_DESCRIPTION("Regulator haptic driver");
MODULE_LICENSE("GPL");
