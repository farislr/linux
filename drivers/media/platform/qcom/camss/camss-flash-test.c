// SPDX-License-Identifier: GPL-2.0
/* KUnit tests for the CAMSS flash pulse scheduler, using a fake flash LED. */

#include <kunit/device.h>
#include <kunit/test.h>

#define FRAME_NS	(66 * NSEC_PER_MSEC)

struct fake_flash {
	struct led_classdev_flash fled;
	bool fail_timeout, fail_on, fail_off;
	int on, off;
	u32 timeout_us;		/* last value armed */
	u32 timeout_at_on;	/* value armed when the last strobe started */
};

static struct fake_flash *to_fake(struct led_classdev_flash *fled)
{
	return container_of(fled, struct fake_flash, fled);
}

static int fake_brightness_set(struct led_classdev_flash *fled, u32 b)
{
	return 0;
}

static int fake_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct fake_flash *f = to_fake(fled);

	if (f->fail_timeout)
		return -EIO;
	f->timeout_us = timeout;
	return 0;
}

static int fake_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct fake_flash *f = to_fake(fled);

	if (state) {
		if (f->fail_on)
			return -EIO;
		f->on++;
		f->timeout_at_on = f->timeout_us;
		return 0;
	}

	f->off++;
	return f->fail_off ? -EIO : 0;
}

static const struct led_flash_ops fake_ops = {
	.flash_brightness_set = fake_brightness_set,
	.timeout_set = fake_timeout_set,
	.strobe_set = fake_strobe_set,
};

struct fixture {
	struct camss_flash *flash;
	struct fake_flash *fake;
	ktime_t now;
};

static struct fixture *setup(struct kunit *test)
{
	struct fixture *fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	struct camss_flash *flash = kunit_kzalloc(test, sizeof(*flash), GFP_KERNEL);
	struct fake_flash *fake = kunit_kzalloc(test, sizeof(*fake), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fx);
	KUNIT_ASSERT_NOT_NULL(test, flash);
	KUNIT_ASSERT_NOT_NULL(test, fake);

	fake->fled.ops = &fake_ops;
	fake->fled.brightness.min = fake->fled.brightness.step = 12500;
	fake->fled.brightness.max = fake->fled.brightness.val = 500000;
	fake->fled.timeout.min = fake->fled.timeout.step = 10000;
	fake->fled.timeout.max = fake->fled.timeout.val = 200000;

	flash->dev = kunit_device_register(test, "camss-flash-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, flash->dev);
	INIT_WORK(&flash->work, camss_flash_work);
	mutex_init(&flash->hw_lock);
	spin_lock_init(&flash->lock);
	flash->fled = &fake->fled;

	fx->flash = flash;
	fx->fake = fake;
	fx->now = ktime_set(100, 0);
	KUNIT_ASSERT_EQ(test, camss_flash_arm(flash), 0);
	return fx;
}

static void sofs(struct fixture *fx, int n, s64 period_ns)
{
	while (n--) {
		fx->now = ktime_add_ns(fx->now, period_ns);
		__camss_flash_sof(fx->flash, fx->now);
		flush_work(&fx->flash->work);
	}
}

/* Lit for two frames, dark for two; the pulse is bounded by its own timeout. */
static void camss_flash_pulses_per_cycle(struct kunit *test)
{
	struct fixture *fx = setup(test);

	sofs(fx, 9, FRAME_NS);

	/* frame 0 has no period yet; pulses start on frames 4 and 8 */
	KUNIT_EXPECT_EQ(test, fx->fake->on, 2);
	KUNIT_EXPECT_GE(test, fx->fake->timeout_at_on, 120000u);
	KUNIT_EXPECT_LE(test, fx->fake->timeout_at_on, 2 * 66000u);
	KUNIT_EXPECT_EQ(test, fx->fake->off, 0);
}

static void camss_flash_stale_frames_do_not_pulse(struct kunit *test)
{
	struct fixture *fx = setup(test);

	sofs(fx, 9, 500 * NSEC_PER_MSEC);

	KUNIT_EXPECT_EQ(test, fx->fake->on, 0);
}

static void camss_flash_late_sof_after_stop_does_not_rearm(struct kunit *test)
{
	struct fixture *fx = setup(test);

	sofs(fx, 5, FRAME_NS);
	KUNIT_ASSERT_EQ(test, fx->fake->on, 1);

	camss_flash_stop(fx->flash);
	KUNIT_EXPECT_EQ(test, fx->fake->off, 1);
	KUNIT_EXPECT_NULL(test, fx->flash->fled);

	sofs(fx, 9, FRAME_NS);
	KUNIT_EXPECT_EQ(test, fx->fake->on, 1);
}

static void camss_flash_restart_waits_for_new_period(struct kunit *test)
{
	struct fixture *fx = setup(test);

	sofs(fx, 5, FRAME_NS);
	camss_flash_stop(fx->flash);

	fx->flash->fled = &fx->fake->fled;
	KUNIT_ASSERT_EQ(test, camss_flash_arm(fx->flash), 0);
	sofs(fx, 1, FRAME_NS);
	KUNIT_EXPECT_EQ(test, fx->fake->on, 1);	/* no pulse from the first frame */
	sofs(fx, 4, FRAME_NS);
	KUNIT_EXPECT_EQ(test, fx->fake->on, 2);
}

static void camss_flash_timeout_failure_never_strobes(struct kunit *test)
{
	struct fixture *fx = setup(test);

	fx->fake->fail_timeout = true;
	sofs(fx, 9, FRAME_NS);

	KUNIT_EXPECT_EQ(test, fx->fake->on, 0);
}

static void camss_flash_strobe_failure_switches_off(struct kunit *test)
{
	struct fixture *fx = setup(test);

	fx->fake->fail_on = true;
	sofs(fx, 5, FRAME_NS);

	KUNIT_EXPECT_EQ(test, fx->fake->on, 0);
	KUNIT_EXPECT_EQ(test, fx->fake->off, 1);
}

static void camss_flash_off_failure_is_retried_and_released(struct kunit *test)
{
	struct fixture *fx = setup(test);

	fx->fake->fail_off = true;
	camss_flash_stop(fx->flash);

	KUNIT_EXPECT_EQ(test, fx->fake->off, 2);
	KUNIT_EXPECT_NULL(test, fx->flash->fled);
}

static struct kunit_case camss_flash_test_cases[] = {
	KUNIT_CASE(camss_flash_pulses_per_cycle),
	KUNIT_CASE(camss_flash_stale_frames_do_not_pulse),
	KUNIT_CASE(camss_flash_late_sof_after_stop_does_not_rearm),
	KUNIT_CASE(camss_flash_restart_waits_for_new_period),
	KUNIT_CASE(camss_flash_timeout_failure_never_strobes),
	KUNIT_CASE(camss_flash_strobe_failure_switches_off),
	KUNIT_CASE(camss_flash_off_failure_is_retried_and_released),
	{}
};

static struct kunit_suite camss_flash_test_suite = {
	.name = "camss-flash",
	.test_cases = camss_flash_test_cases,
};
kunit_test_suite(camss_flash_test_suite);
