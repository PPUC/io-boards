// Tests for the bound of a flasher bulb on a PWM output.
//
// A bulb held on cooks itself and its socket. The watchdogs cut it only when
// the host stops polling; a host that keeps polling and leaves the flasher on
// did not. A flasher takes its maxPulseTime like a coil now, and without one
// FLASHER_MAX_PULSE_FALLBACK_MS (1 s).

#include <unity.h>

#include "Arduino.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventDispatcher.h"
#include "HardwareStubs.h"
#include "IODevices/PwmDevices.h"

namespace {

constexpr byte kPort = 19;
constexpr byte kNumber = 51;
constexpr byte kPower = 200;

EventDispatcher* g_dispatcher = nullptr;
PwmDevices* g_pwm = nullptr;

void PowerOn() {
  Event runEvent(EVENT_RUN, 1, 1);
  g_pwm->handleEvent(&runEvent);
}

void SendFlasher(uint8_t value) {
  Event event(EVENT_SOURCE_SOLENOID, kNumber, value);
  g_pwm->handleEvent(&event);
}

void Tick(uint32_t ms) {
  stubs::AdvanceMillis(ms);
  g_pwm->update();
}

bool FlasherIsOn() { return stubs::AnalogValue(kPort) > 0; }

}  // namespace

void setUp(void) {
  stubs::Reset();
  stubs::SetMillis(100'000);
  g_dispatcher = new EventDispatcher();
  g_pwm = new PwmDevices(g_dispatcher);
}

void tearDown(void) {
  delete g_pwm;
  delete g_dispatcher;
  g_pwm = nullptr;
  g_dispatcher = nullptr;
}

void test_a_flasher_follows_the_host_within_its_bound(void) {
  g_pwm->registerFlasher(kPort, kNumber, kPower, 300);
  PowerOn();
  SendFlasher(1);
  TEST_ASSERT_EQUAL_INT(kPower, stubs::AnalogValue(kPort));
  Tick(50);
  SendFlasher(0);
  TEST_ASSERT_FALSE(FlasherIsOn());
}

void test_a_flasher_left_on_is_cut_at_its_max_pulse_time(void) {
  g_pwm->registerFlasher(kPort, kNumber, kPower, 300);
  PowerOn();
  SendFlasher(1);
  Tick(250);
  TEST_ASSERT_TRUE(FlasherIsOn());
  Tick(60);
  TEST_ASSERT_FALSE_MESSAGE(FlasherIsOn(), "a flasher left on must be cut");
}

void test_without_a_max_pulse_time_the_fallback_cuts_it_after_a_second(void) {
  g_pwm->registerFlasher(kPort, kNumber, kPower);
  PowerOn();
  SendFlasher(1);
  Tick(950);
  TEST_ASSERT_TRUE(FlasherIsOn());
  Tick(60);
  TEST_ASSERT_FALSE_MESSAGE(FlasherIsOn(), "the 1 s fallback must cut it");
}

void test_a_cut_flasher_lights_again_on_the_next_request(void) {
  g_pwm->registerFlasher(kPort, kNumber, kPower, 300);
  PowerOn();
  SendFlasher(1);
  Tick(310);
  TEST_ASSERT_FALSE(FlasherIsOn());
  SendFlasher(0);
  SendFlasher(1);
  TEST_ASSERT_TRUE_MESSAGE(FlasherIsOn(), "an off and an on light it again");
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_a_flasher_follows_the_host_within_its_bound);
  RUN_TEST(test_a_flasher_left_on_is_cut_at_its_max_pulse_time);
  RUN_TEST(test_without_a_max_pulse_time_the_fallback_cuts_it_after_a_second);
  RUN_TEST(test_a_cut_flasher_lights_again_on_the_next_request);
  return UNITY_END();
}
