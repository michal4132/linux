// SPDX-License-Identifier: GPL-2.0-only
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

enum filter_mode {
	FILTER_UNKNOWN,
	FILTER_DAY,
	FILTER_NIGHT,
	FILTER_FAULT,
};

struct ir_cut {
	struct gpio_descs *lines;
	struct delayed_work release;
	struct mutex lock;
	enum filter_mode position, target;
	u32 pulse_ms;
	bool stopping;
};

static const char * const mode_names[] = {
	[FILTER_UNKNOWN] = "unknown",
	[FILTER_DAY] = "day",
	[FILTER_NIGHT] = "night",
	[FILTER_FAULT] = "fault",
};

static int ir_cut_set_lines(struct ir_cut *filter, unsigned long bits)
{
	return gpiod_multi_set_value_cansleep(filter->lines, &bits);
}

static int ir_cut_off(struct ir_cut *filter)
{
	int ret = ir_cut_set_lines(filter, 0);

	for (unsigned int attempt = 0; ret && attempt < 3; attempt++) {
		int a = gpiod_set_value_cansleep(filter->lines->desc[0], 0);
		int b = gpiod_set_value_cansleep(filter->lines->desc[1], 0);

		ret = a ? a : b;
		if (ret)
			usleep_range(1000, 2000);
	}
	return ret;
}

static void ir_cut_release(struct work_struct *work)
{
	struct ir_cut *filter = container_of(to_delayed_work(work),
					     struct ir_cut, release);

	mutex_lock(&filter->lock);
	if (ir_cut_off(filter))
		filter->position = FILTER_FAULT;
	else
		filter->position = filter->target;
	filter->target = FILTER_UNKNOWN;
	mutex_unlock(&filter->lock);
}

static ssize_t mode_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct ir_cut *filter = dev_get_drvdata(dev);
	const char *mode;

	mutex_lock(&filter->lock);
	mode = filter->target ? "switching" : mode_names[filter->position];
	mutex_unlock(&filter->lock);

	return sysfs_emit(buf, "%s\n", mode);
}

static ssize_t mode_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ir_cut *filter = dev_get_drvdata(dev);
	enum filter_mode target;
	int ret = 0;

	if (sysfs_streq(buf, "day"))
		target = FILTER_DAY;
	else if (sysfs_streq(buf, "night"))
		target = FILTER_NIGHT;
	else
		return -EINVAL;

	mutex_lock(&filter->lock);
	if (filter->stopping) {
		ret = -ENODEV;
	} else if (filter->target) {
		ret = -EBUSY;
	} else if (target != filter->position) {
		ret = ir_cut_set_lines(filter, target == FILTER_DAY ? BIT(0) : BIT(1));
		if (ret) {
			ir_cut_off(filter);
			filter->position = FILTER_FAULT;
		} else {
			filter->target = target;
			schedule_delayed_work(&filter->release,
					      msecs_to_jiffies(filter->pulse_ms));
		}
	}
	mutex_unlock(&filter->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(mode);

static struct attribute *ir_cut_attrs[] = {
	&dev_attr_mode.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ir_cut);

static void ir_cut_stop(struct platform_device *pdev)
{
	struct ir_cut *filter = platform_get_drvdata(pdev);

	mutex_lock(&filter->lock);
	filter->stopping = true;
	mutex_unlock(&filter->lock);
	cancel_delayed_work_sync(&filter->release);
	if (ir_cut_off(filter))
		dev_err(&pdev->dev, "failed to release filter coil\n");
}

static int ir_cut_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ir_cut *filter;
	int ret;

	filter = devm_kzalloc(dev, sizeof(*filter), GFP_KERNEL);
	if (!filter)
		return -ENOMEM;
	ret = device_property_read_u32(dev, "pulse-duration-ms", &filter->pulse_ms);
	if (ret)
		return ret;
	if (!filter->pulse_ms || filter->pulse_ms > 1000)
		return -EINVAL;
	filter->lines = devm_gpiod_get_array(dev, "control", GPIOD_OUT_LOW);
	if (IS_ERR(filter->lines))
		return dev_err_probe(dev, PTR_ERR(filter->lines), "control GPIOs\n");
	if (filter->lines->ndescs != 2)
		return -EINVAL;

	mutex_init(&filter->lock);
	INIT_DELAYED_WORK(&filter->release, ir_cut_release);
	platform_set_drvdata(pdev, filter);
	return 0;
}

static const struct of_device_id ir_cut_match[] = {
	{ .compatible = "gpio-ir-cut" },
	{ }
};
MODULE_DEVICE_TABLE(of, ir_cut_match);

static struct platform_driver ir_cut_driver = {
	.probe = ir_cut_probe,
	.remove = ir_cut_stop,
	.shutdown = ir_cut_stop,
	.driver = {
		.name = "gpio-ir-cut",
		.of_match_table = ir_cut_match,
		.dev_groups = ir_cut_groups,
	},
};
module_platform_driver(ir_cut_driver);

MODULE_DESCRIPTION("GPIO-operated infrared-cut filter");
MODULE_LICENSE("GPL");
