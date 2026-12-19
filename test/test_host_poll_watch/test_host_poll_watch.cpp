// What the watchdog's "3 s without a poll" measures.
//
// The case this file exists for: the flag that starts the measurement was never
// set, so the board always answered "polled just now" and a host that went quiet
// left its lamps, unbounded flashers and hold windings on. Found with the board
// simulator (sim/tests, TestWatchdogCutsOutputsWhenTheHostGoesQuiet).

#include <unity.h>

#include <initializer_list>

#include "EventDispatcher/HostPollWatch.h"

using namespace ppuc::v2;

void setUp(void) {}
void tearDown(void) {}

void test_a_board_outside_a_session_is_never_stale(void) {
  HostPollWatch watch;
  TEST_ASSERT_FALSE(watch.isWatching());
  // Power-on, then a bus that stays quiet for minutes: ppuc-pinmame is closed.
  for (uint32_t now : {0u, 2999u, 3001u, 600000u}) {
    TEST_ASSERT_EQUAL_UINT32(now, watch.lastPoll(now));
    TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(now), now));
  }
  // Polls before setup do not start the clock either.
  watch.notePoll(10);
  TEST_ASSERT_EQUAL_UINT32(20000, watch.lastPoll(20000));
}

void test_a_session_goes_stale_three_seconds_after_the_last_poll(void) {
  HostPollWatch watch;
  watch.startSession(1000);
  TEST_ASSERT_TRUE(watch.isWatching());
  TEST_ASSERT_EQUAL_UINT32(1000, watch.lastPoll(1500));
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(4000), 4000));
  TEST_ASSERT_TRUE(IsHostPollStale(watch.lastPoll(4001), 4001));
}

void test_polls_keep_a_session_fresh(void) {
  HostPollWatch watch;
  watch.startSession(0);
  for (uint32_t now = 10; now < 60000; now += 10) {
    watch.notePoll(now);
    TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(now + 5), now + 5));
  }
  watch.notePoll(60000);
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(63000), 63000));
  TEST_ASSERT_TRUE(IsHostPollStale(watch.lastPoll(63001), 63001));
}

void test_a_resync_restarts_the_clock(void) {
  HostPollWatch watch;
  watch.startSession(0);
  // A setup frame long after the last output frame, before the watchdog ticked.
  watch.startSession(2900);
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(5000), 5000));
}

void test_restart_or_reset_ends_the_watch(void) {
  HostPollWatch watch;
  watch.startSession(0);
  watch.notePoll(100);
  TEST_ASSERT_TRUE(IsHostPollStale(watch.lastPoll(5000), 5000));
  watch.endSession();
  TEST_ASSERT_FALSE(watch.isWatching());
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(5000), 5000));
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(900000), 900000));
  // The next session starts from its own setup frame, not the old poll.
  watch.startSession(900000);
  TEST_ASSERT_FALSE(IsHostPollStale(watch.lastPoll(901000), 901000));
}

void test_staleness_survives_the_millis_wrap(void) {
  const uint32_t beforeWrap = 0xFFFFFF00u;
  TEST_ASSERT_FALSE(IsHostPollStale(beforeWrap, beforeWrap + 1000u));
  TEST_ASSERT_FALSE(IsHostPollStale(beforeWrap, beforeWrap + 3000u));
  TEST_ASSERT_TRUE(IsHostPollStale(beforeWrap, beforeWrap + 3001u));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_a_board_outside_a_session_is_never_stale);
  RUN_TEST(test_a_session_goes_stale_three_seconds_after_the_last_poll);
  RUN_TEST(test_polls_keep_a_session_fresh);
  RUN_TEST(test_a_resync_restarts_the_clock);
  RUN_TEST(test_restart_or_reset_ends_the_watch);
  RUN_TEST(test_staleness_survives_the_millis_wrap);
  return UNITY_END();
}
