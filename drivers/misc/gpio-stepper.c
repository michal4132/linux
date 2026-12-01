// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define STEPPER_JOG_RATE	100U
#define STEPPER_JOG_STEPS	50
#define STEPPER_JOG_TIMEOUT_MS	750
#define STEPPER_HOME_RATE	600U

static const u8 half_steps[] = { 9, 1, 3, 2, 6, 4, 12, 8 };

enum stepper_state {
	STEPPER_IDLE,
	STEPPER_MOVING,
	STEPPER_JOGGING,
	STEPPER_SEEKING,
	STEPPER_CENTERING,
	STEPPER_FAULT,
};

struct gpio_stepper {
	struct device *dev;
	struct gpio_descs *phases;
	struct hrtimer timer;
	struct work_struct notify;
	struct mutex commands;
	spinlock_t lock;
	u32 travel;
	u32 max_rate;
	u32 overdrive;
	u32 speed;
	u32 rate;
	u32 remaining;
	u32 completed;
	int direction;
	int position;
	unsigned int phase;
	enum stepper_state state;
	ktime_t deadline;
	ktime_t next_step;
	bool disabled;
};

static const char * const state_names[] = {
	[STEPPER_IDLE] = "idle",
	[STEPPER_MOVING] = "moving",
	[STEPPER_JOGGING] = "moving",
	[STEPPER_SEEKING] = "homing",
	[STEPPER_CENTERING] = "homing",
	[STEPPER_FAULT] = "fault",
};

static void stepper_notify(struct work_struct *work)
{
	struct gpio_stepper *s = container_of(work, struct gpio_stepper, notify);

	sysfs_notify(&s->dev->kobj, NULL, "state");
}

static void stepper_finish(struct gpio_stepper *s, bool fault)
{
	/* A failed line must not prevent the remaining coils from releasing. */
	for (unsigned int i = 0; i < s->phases->ndescs; i++) {
		struct gpio_desc *phase = s->phases->desc[i];

		if (gpiod_set_value(phase, 0)) {
			fault = true;
			if (gpiod_set_value(phase, 0))
				dev_err_ratelimited(s->dev, "failed to release phase %u\n", i);
		}
	}
	if (fault)
		s->position = -1;
	s->state = fault ? STEPPER_FAULT : STEPPER_IDLE;
	schedule_work(&s->notify);
}

static enum hrtimer_restart stepper_tick(struct hrtimer *timer)
{
	struct gpio_stepper *s = container_of(timer, struct gpio_stepper, timer);
	unsigned long coils;
	unsigned int rate;
	ktime_t now;

	guard(spinlock_irqsave)(&s->lock);
	now = ktime_get();
	if (now >= s->deadline) {
		stepper_finish(s, s->state != STEPPER_JOGGING);
		return HRTIMER_NORESTART;
	}

	if (s->state == STEPPER_JOGGING && now < s->next_step)
		goto rearm;

	if (!s->remaining) {
		if (s->state == STEPPER_SEEKING) {
			s->state = STEPPER_CENTERING;
			s->direction = 1;
			s->remaining = s->travel / 2;
			s->completed = 0;
		} else {
			if (s->state == STEPPER_CENTERING)
				s->position = s->travel / 2;
			stepper_finish(s, false);
			return HRTIMER_NORESTART;
		}
	}

	s->phase = (s->phase + s->direction) % ARRAY_SIZE(half_steps);
	coils = half_steps[s->phase];
	if (gpiod_set_array_value(s->phases->ndescs, s->phases->desc,
				  s->phases->info, &coils)) {
		stepper_finish(s, true);
		return HRTIMER_NORESTART;
	}

	s->remaining--;
	if (s->position >= 0)
		s->position += s->direction;
	rate = min(s->rate, STEPPER_JOG_RATE + 10 * min(s->completed, s->remaining));
	s->completed++;
	s->next_step = ktime_add_ns(ktime_get(), NSEC_PER_SEC / rate);
rearm:
	hrtimer_set_expires(timer, s->state == STEPPER_JOGGING ?
			    min(s->next_step, s->deadline) : s->next_step);
	return HRTIMER_RESTART;
}

static int stepper_ready(struct gpio_stepper *s)
{
	if (s->disabled)
		return -ESHUTDOWN;
	if (s->state == STEPPER_FAULT)
		return -EIO;
	return s->state == STEPPER_IDLE ? 0 : -EBUSY;
}

enum stepper_command {
	STEPPER_TARGET,
	STEPPER_RELATIVE,
	STEPPER_JOG,
	STEPPER_HOME,
};

static int stepper_start(struct gpio_stepper *s, enum stepper_command command, int n)
{
	u32 total;
	int ret;

	guard(mutex)(&s->commands);
	guard(spinlock_irqsave)(&s->lock);
	ret = stepper_ready(s);
	if (ret)
		return ret;

	if (command == STEPPER_HOME) {
		if (n != 1)
			return -EINVAL;
		n = -(int)((s->position < 0 ? s->travel : s->position) + s->overdrive);
		s->position = -1;
		s->state = STEPPER_SEEKING;
		s->rate = min(s->speed, STEPPER_HOME_RATE);
		total = -n + s->travel / 2;
	} else {
		if (command == STEPPER_JOG) {
			if (n != 1 && n != -1)
				return -EINVAL;
			if (s->position < 0)
				n *= STEPPER_JOG_STEPS;
			else
				n = n > 0 ? (int)s->travel - s->position : -s->position;
			if (!n)
				return -ERANGE;
		} else if (command == STEPPER_TARGET) {
			if (s->position < 0)
				return -ENODATA;
			if (n < 0 || n > (int)s->travel)
				return -EINVAL;
			n -= s->position;
		} else if (s->position < 0) {
			if (!n || n < -STEPPER_JOG_STEPS || n > STEPPER_JOG_STEPS)
				return -EINVAL;
		} else if (n < -s->position || n > (int)s->travel - s->position) {
			return -EINVAL;
		}
		if (!n)
			return 0;
		s->state = command == STEPPER_JOG ? STEPPER_JOGGING : STEPPER_MOVING;
		s->rate = s->position < 0 ? min(s->speed, STEPPER_JOG_RATE) : s->speed;
		total = abs(n);
	}

	s->remaining = abs(n);
	s->completed = 0;
	s->direction = n > 0 ? 1 : -1;
	s->next_step = ktime_get();
	s->deadline = ktime_add_ms(s->next_step, command == STEPPER_JOG ?
				   STEPPER_JOG_TIMEOUT_MS : 3000 + 2000 * total / s->rate);
	hrtimer_start(&s->timer, 0, HRTIMER_MODE_REL);
	schedule_work(&s->notify);
	return 0;
}

static ssize_t position_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&s->lock);
	return sysfs_emit(buf, "%d\n", s->position);
}
static DEVICE_ATTR_RO(position);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&s->lock);
	return sysfs_emit(buf, "%s\n", state_names[s->state]);
}
static DEVICE_ATTR_RO(state);

static ssize_t travel_steps_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", s->travel);
}
static DEVICE_ATTR_RO(travel_steps);

static ssize_t speed_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&s->lock);
	return sysfs_emit(buf, "%u\n", s->speed);
}

static ssize_t speed_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);
	unsigned int speed;
	int ret;

	if (kstrtouint(buf, 10, &speed) || !speed || speed > s->max_rate)
		return -EINVAL;

	guard(spinlock_irqsave)(&s->lock);
	ret = stepper_ready(s);
	if (ret)
		return ret;
	s->speed = speed;
	return count;
}
static DEVICE_ATTR_RW(speed);

static ssize_t stepper_write(struct device *dev, enum stepper_command command,
			     const char *buf, size_t count)
{
	int n, ret;

	if (kstrtoint(buf, 10, &n))
		return -EINVAL;
	ret = stepper_start(dev_get_drvdata(dev), command, n);
	return ret ? ret : count;
}

static ssize_t target_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	return stepper_write(dev, STEPPER_TARGET, buf, count);
}
static DEVICE_ATTR_WO(target);

static ssize_t relative_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	return stepper_write(dev, STEPPER_RELATIVE, buf, count);
}
static DEVICE_ATTR_WO(relative);

static ssize_t home_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	return stepper_write(dev, STEPPER_HOME, buf, count);
}
static DEVICE_ATTR_WO(home);

enum stepper_stop_mode {
	STEPPER_STOP_ALL,
	STEPPER_STOP_JOG,
	STEPPER_DISABLE,
};

static int stepper_stop(struct gpio_stepper *s, enum stepper_stop_mode mode)
{
	guard(mutex)(&s->commands);
	if (mode == STEPPER_STOP_JOG) {
		guard(spinlock_irqsave)(&s->lock);
		if (s->state != STEPPER_JOGGING)
			return 0;
	}
	hrtimer_cancel(&s->timer);
	guard(spinlock_irqsave)(&s->lock);
	/* A jog can finish or fault while its timer is being cancelled. */
	if (mode == STEPPER_STOP_JOG && s->state != STEPPER_JOGGING)
		return 0;
	if (mode == STEPPER_DISABLE) {
		s->disabled = true;
		s->position = -1;
	}
	stepper_finish(s, false);
	return s->state == STEPPER_FAULT ? -EIO : 0;
}

static ssize_t stop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	ret = stepper_stop(dev_get_drvdata(dev), STEPPER_STOP_ALL);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(stop);

static ssize_t jog_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	if (sysfs_streq(buf, "0")) {
		int ret = stepper_stop(dev_get_drvdata(dev), STEPPER_STOP_JOG);

		return ret ? ret : count;
	}
	return stepper_write(dev, STEPPER_JOG, buf, count);
}
static DEVICE_ATTR_WO(jog);

static ssize_t jog_keepalive_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);
	ktime_t now;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;

	guard(spinlock_irqsave)(&s->lock);
	now = ktime_get();
	if (s->state != STEPPER_JOGGING || !s->remaining || now >= s->deadline)
		return -ENOENT;
	s->deadline = ktime_add_ms(now, STEPPER_JOG_TIMEOUT_MS);
	if (s->position < 0)
		s->remaining = STEPPER_JOG_STEPS;
	return count;
}
static DEVICE_ATTR_WO(jog_keepalive);

static struct attribute *stepper_attrs[] = {
	&dev_attr_position.attr,
	&dev_attr_state.attr,
	&dev_attr_travel_steps.attr,
	&dev_attr_speed.attr,
	&dev_attr_target.attr,
	&dev_attr_relative.attr,
	&dev_attr_jog.attr,
	&dev_attr_jog_keepalive.attr,
	&dev_attr_home.attr,
	&dev_attr_stop.attr,
	NULL,
};
ATTRIBUTE_GROUPS(stepper);

static int gpio_stepper_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_stepper *s;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	if (device_property_read_u32(dev, "travel-steps", &s->travel) ||
	    s->travel < 2 || s->travel > 65535 ||
	    device_property_read_u32(dev, "max-step-rate-hz", &s->max_rate) ||
	    !s->max_rate || s->max_rate > 1000 ||
	    device_property_read_u32(dev, "home-overdrive-steps", &s->overdrive) ||
	    s->overdrive > 100)
		return dev_err_probe(dev, -EINVAL, "invalid mechanical limits\n");

	s->phases = devm_gpiod_get_array(dev, "phase", GPIOD_OUT_LOW);
	if (IS_ERR(s->phases))
		return dev_err_probe(dev, PTR_ERR(s->phases), "cannot acquire phase GPIOs\n");
	if (s->phases->ndescs != 4)
		return dev_err_probe(dev, -EINVAL, "four phase GPIOs required\n");
	for (unsigned int i = 0; i < s->phases->ndescs; i++)
		if (gpiod_cansleep(s->phases->desc[i]))
			return dev_err_probe(dev, -EINVAL, "phase GPIOs must be atomic\n");

	s->speed = min(s->max_rate, STEPPER_JOG_RATE);
	if (device_property_present(dev, "default-step-rate-hz") &&
	    (device_property_read_u32(dev, "default-step-rate-hz", &s->speed) ||
	     !s->speed || s->speed > s->max_rate))
		return dev_err_probe(dev, -EINVAL, "invalid default step rate\n");

	s->position = -1;
	mutex_init(&s->commands);
	spin_lock_init(&s->lock);
	INIT_WORK(&s->notify, stepper_notify);
	hrtimer_setup(&s->timer, stepper_tick, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	platform_set_drvdata(pdev, s);
	return 0;
}

static void gpio_stepper_shutdown(struct platform_device *pdev)
{
	struct gpio_stepper *s = platform_get_drvdata(pdev);

	stepper_stop(s, STEPPER_DISABLE);
	cancel_work_sync(&s->notify);
}

static int gpio_stepper_suspend(struct device *dev)
{
	return stepper_stop(dev_get_drvdata(dev), STEPPER_DISABLE);
}

static int gpio_stepper_resume(struct device *dev)
{
	struct gpio_stepper *s = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&s->lock);
	s->disabled = false;
	return 0;
}
static DEFINE_SIMPLE_DEV_PM_OPS(gpio_stepper_pm, gpio_stepper_suspend, gpio_stepper_resume);

static const struct of_device_id gpio_stepper_of_match[] = {
	{ .compatible = "gpio-stepper" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_stepper_of_match);

static struct platform_driver gpio_stepper_driver = {
	.probe = gpio_stepper_probe,
	.remove = gpio_stepper_shutdown,
	.shutdown = gpio_stepper_shutdown,
	.driver = {
		.name = "gpio-stepper",
		.of_match_table = gpio_stepper_of_match,
		.dev_groups = stepper_groups,
		.pm = pm_sleep_ptr(&gpio_stepper_pm),
	},
};
module_platform_driver(gpio_stepper_driver);

MODULE_DESCRIPTION("GPIO four-phase half-step motor driver");
MODULE_LICENSE("GPL");
