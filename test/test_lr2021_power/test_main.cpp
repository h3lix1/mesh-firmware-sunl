// SPDX-License-Identifier: GPL-3.0-only
// Covers lr2021power::WakeWindow in src/power/LR2021Power.h. CPU-offloaded receive must
// never cut off connected BLE or USB, but a routine radio wake must not pay a fresh
// min_wake_secs. A wrapped pairing timeout must not leave a mobile node awake for days.
// A shorter idle cap would add watchdog-only wakes between healthy five-minute battery checks.
#include "TestUtil.h"
#include "power/LR2021Power.h"
#include <cstdlib>
#include <unity.h>

using lr2021power::WakeWindow;

void setUp() {}
void tearDown() {}

void test_power_saving_and_external_power_veto()
{
    WakeWindow w;
    TEST_ASSERT_FALSE(w.wantSleep(0, false, false, false));
    TEST_ASSERT_FALSE(w.wantSleep(0, true, true, false));
    TEST_ASSERT_FALSE(w.wantSleep(0, true, false, true));
    TEST_ASSERT_TRUE(w.wantSleep(1, true, false, false));
}

void test_button_reopens_window_and_connected_peer_outlives_it()
{
    WakeWindow w;
    w.open(5000, 10000);
    TEST_ASSERT_FALSE(w.wantSleep(14999, true, false, false));
    TEST_ASSERT_TRUE(w.wantSleep(15000, true, false, false));
    w.open(15001, 10000);
    TEST_ASSERT_FALSE(w.wantSleep(25000, true, false, false));
    TEST_ASSERT_FALSE(w.wantSleep(25001, true, false, true));
    TEST_ASSERT_TRUE(w.wantSleep(25002, true, false, false));
}

void test_powered_window_expires_before_unplug_and_radio_does_not_extend()
{
    WakeWindow w;
    w.open(0, 10000);
    TEST_ASSERT_FALSE(w.wantSleep(60000, true, true, false));
    TEST_ASSERT_TRUE(w.wantSleep(60001, true, false, false));
    TEST_ASSERT_TRUE(w.wantSleep(60002, true, false, false));
}

void test_deadline_at_zero_and_no_rearm_after_rollover()
{
    WakeWindow w;
    w.open(UINT32_MAX - 9, 10);
    TEST_ASSERT_FALSE(w.wantSleep(UINT32_MAX, true, false, false));
    TEST_ASSERT_TRUE(w.wantSleep(0, true, false, false));
    TEST_ASSERT_TRUE(w.wantSleep(UINT32_MAX - 3, true, false, false));
}

void test_idle_uses_the_deadline_and_watchdog_margin()
{
    TEST_ASSERT_EQUAL_UINT32(0u, lr2021power::cappedIdleMs(0));
    TEST_ASSERT_EQUAL_UINT32(17u, lr2021power::cappedIdleMs(17));
    TEST_ASSERT_EQUAL_UINT32(20000u, lr2021power::cappedIdleMs(20000));
    TEST_ASSERT_EQUAL_UINT32(299999u, lr2021power::cappedIdleMs(299999));
    TEST_ASSERT_EQUAL_UINT32(300000u, lr2021power::cappedIdleMs(300000));
    TEST_ASSERT_EQUAL_UINT32(300000u, lr2021power::cappedIdleMs(300001));
    TEST_ASSERT_EQUAL_UINT32(300000u, lr2021power::cappedIdleMs(INT32_MAX));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_idle_uses_the_deadline_and_watchdog_margin);
    RUN_TEST(test_power_saving_and_external_power_veto);
    RUN_TEST(test_button_reopens_window_and_connected_peer_outlives_it);
    RUN_TEST(test_powered_window_expires_before_unplug_and_radio_does_not_extend);
    RUN_TEST(test_deadline_at_zero_and_no_rearm_after_rollover);
    exit(UNITY_END());
}
void loop() {}
