// SPDX-License-Identifier: GPL-2.0
/* KUnit tests for the flash LED safety timer encoding. */

#include <kunit/test.h>

static void flash_timer_encoding(struct kunit *test)
{
	/* The timer runs (value + 1) * 10 ms. */
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(10), 0x80);
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(70), 0x86);
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(1270), 0xfe);
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(1280), 0xff);
}

static void flash_timer_edges(struct kunit *test)
{
	/* A zero timeout disables the timer, as torch mode needs. */
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(0), 0x00);
	/* Below one step must still arm the shortest timer, never disable it. */
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(5), 0x80);
	/* Above the maximum saturates instead of wrapping. */
	KUNIT_EXPECT_EQ(test, flash_timeout_to_timer(5000), 0xff);
}

static struct kunit_case qcom_flash_test_cases[] = {
	KUNIT_CASE(flash_timer_encoding),
	KUNIT_CASE(flash_timer_edges),
	{}
};

static struct kunit_suite qcom_flash_test_suite = {
	.name = "leds-qcom-flash",
	.test_cases = qcom_flash_test_cases,
};
kunit_test_suite(qcom_flash_test_suite);
