// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm CAMSS - frame-synchronised flash LED pulses (IR illuminator)
 *
 * While a stream runs, the flash LED named by the sensor's "flash-leds"
 * property is strobed for ON_FRAMES frame periods at the start of every
 * CYCLE_FRAMES frames, driven by the CSID start-of-frame interrupt. Every
 * pulse is armed with an explicit flash timeout, so the LED controller ends it
 * by itself even if this driver never gets to switch it off. Torch mode is
 * never used.
 */

#include <linux/device.h>
#include <linux/ktime.h>
#include <linux/led-class-flash.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "camss-flash.h"

#define CAMSS_FLASH_CYCLE_FRAMES	4
#define CAMSS_FLASH_ON_FRAMES		2
/* Slower than 5 fps means the event stream is stale: skip the pulse. */
#define CAMSS_FLASH_MAX_PERIOD_US	200000

#if IS_REACHABLE(CONFIG_LEDS_CLASS_FLASH)

struct camss_flash {
	struct device *dev;
	struct fwnode_handle *led_node;
	struct led_classdev_flash *fled;	/* held between start and stop */
	bool led_held;				/* fled came from led_get_by_fwnode() */
	struct work_struct work;
	struct mutex hw_lock;	/* serialises LED access and fled lifetime */
	spinlock_t lock;	/* protects the fields below, taken in hard IRQ */
	bool running;
	bool pulse;
	u32 seq;
	ktime_t last_sof;
	u32 period_us;
};

static void camss_flash_work(struct work_struct *work)
{
	struct camss_flash *flash = container_of(work, struct camss_flash, work);
	struct led_classdev_flash *fled;
	u32 timeout_us;
	bool pulse;
	int ret;

	mutex_lock(&flash->hw_lock);

	spin_lock_irq(&flash->lock);
	pulse = flash->running && flash->pulse;
	flash->pulse = false;
	timeout_us = CAMSS_FLASH_ON_FRAMES * flash->period_us;
	spin_unlock_irq(&flash->lock);

	fled = flash->fled;
	if (!pulse || !fled || (fled->led_cdev.flags & LED_SUSPENDED))
		goto unlock;

	/* Never strobe without a hardware bound on the pulse. */
	ret = led_set_flash_timeout(fled, timeout_us);
	if (ret) {
		dev_err_ratelimited(flash->dev, "flash timeout not set: %d\n", ret);
		goto unlock;
	}

	ret = led_set_flash_strobe(fled, true);
	if (ret) {
		dev_err_ratelimited(flash->dev, "flash strobe failed: %d\n", ret);
		led_set_flash_strobe(fled, false);
	}

unlock:
	mutex_unlock(&flash->hw_lock);
}

struct camss_flash *camss_flash_alloc(struct device *dev, struct fwnode_handle *sensor)
{
	struct camss_flash *flash;

	flash = devm_kzalloc(dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return ERR_PTR(-ENOMEM);

	flash->led_node = fwnode_find_reference(sensor, "flash-leds", 0);
	if (IS_ERR(flash->led_node)) {
		int ret = PTR_ERR(flash->led_node);

		devm_kfree(dev, flash);
		return ret == -ENOENT ? NULL : ERR_PTR(ret);
	}

	flash->dev = dev;
	INIT_WORK(&flash->work, camss_flash_work);
	mutex_init(&flash->hw_lock);
	spin_lock_init(&flash->lock);

	return flash;
}

static int camss_flash_arm(struct camss_flash *flash)
{
	int ret;

	mutex_lock(&flash->hw_lock);
	ret = led_set_flash_brightness(flash->fled, flash->fled->brightness.max);
	mutex_unlock(&flash->hw_lock);
	if (ret)
		return ret;

	spin_lock_irq(&flash->lock);
	flash->seq = 0;
	flash->last_sof = 0;
	flash->period_us = 0;
	flash->pulse = false;
	flash->running = true;
	spin_unlock_irq(&flash->lock);

	return 0;
}

int camss_flash_start(struct camss_flash *flash)
{
	struct led_classdev *led;
	int ret;

	if (flash->fled)
		return 0;

	led = led_get_by_fwnode(flash->led_node);
	if (IS_ERR(led))
		return PTR_ERR(led);

	if (!(led->flags & LED_DEV_CAP_FLASH)) {
		led_put(led);
		return -EINVAL;
	}

	flash->fled = lcdev_to_flcdev(led);
	flash->led_held = true;
	ret = camss_flash_arm(flash);
	if (ret) {
		flash->fled = NULL;
		flash->led_held = false;
		led_put(led);
	}

	return ret;
}

void camss_flash_stop(struct camss_flash *flash)
{
	struct led_classdev_flash *fled;
	int ret;

	spin_lock_irq(&flash->lock);
	flash->running = false;
	flash->pulse = false;
	spin_unlock_irq(&flash->lock);

	/* After this a late SOF cannot queue work and none is still running. */
	cancel_work_sync(&flash->work);

	mutex_lock(&flash->hw_lock);
	fled = flash->fled;
	flash->fled = NULL;
	if (fled) {
		ret = led_set_flash_strobe(fled, false);
		if (ret)
			ret = led_set_flash_strobe(fled, false);
		if (ret)
			dev_err(flash->dev,
				"flash not switched off (%d), pulse ends on its own timeout\n", ret);
		if (flash->led_held)
			led_put(&fled->led_cdev);
		flash->led_held = false;
	}
	mutex_unlock(&flash->hw_lock);
}

static void __camss_flash_sof(struct camss_flash *flash, ktime_t now)
{
	unsigned long flags;

	spin_lock_irqsave(&flash->lock, flags);
	if (!flash->running)
		goto unlock;

	if (flash->last_sof)
		flash->period_us = min_t(s64, ktime_to_us(ktime_sub(now, flash->last_sof)), U32_MAX);
	flash->last_sof = now;

	if (flash->seq++ % CAMSS_FLASH_CYCLE_FRAMES == 0 && flash->period_us &&
	    flash->period_us <= CAMSS_FLASH_MAX_PERIOD_US) {
		flash->pulse = true;
		schedule_work(&flash->work);
	}
unlock:
	spin_unlock_irqrestore(&flash->lock, flags);
}

void camss_flash_sof(struct camss_flash *flash)
{
	__camss_flash_sof(flash, ktime_get());
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_KUNIT_TEST)
#include "camss-flash-test.c"
#endif

#endif /* IS_REACHABLE(CONFIG_LEDS_CLASS_FLASH) */
