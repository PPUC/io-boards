// Tests for the cool-down of a solenoid or motor (CONFIG_TOPIC_COOL_DOWN_TIME).
//
// maxPulseTime bounds one pulse. Nothing bounded how soon the next one came: a
// ROM or rules that fire a coil again and again - Road Show's eyes, whose ROM
// keeps a heat counter of its own - could cook it. With a cool-down the board
// keeps the coil off for that long after every activation, whatever the host
// does. A host request in that time waits for its end and goes on then if it
// still stands; a fast-flip switch closing in it is ignored until it reopens.

#include <unity.h>

#include "Arduino.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventDispatcher.h"
#include "HardwareStubs.h"
#include "IODevices/PwmDevices.h"

namespace {

constexpr byte kPort = 19;
constexpr byte kCoilNumber = 7;
constexpr byte kPower = 255;
constexpr uint16_t kSwitch = 33;
constexpr uint16_t kCoolDown = 500;

EventDispatcher* g_dispatcher = nullptr;
PwmDevices* g_pwm = nullptr;

void PowerOn() {
  Event runEvent(EVENT_RUN, 1, 1);
  g_pwm->handleEvent(&runEvent);
}

void SendSolenoid(uint8_t value) {
  Event event(EVENT_SOURCE_SOLENOID, kCoilNumber, value);
  g_pwm->handleEvent(&event);
}

void SendSwitch(uint16_t number, uint8_t value) {
  stubs::SetSwitchState(number, value != 0);
  Event event(EVENT_SOURCE_SWITCH, number, value);
  g_pwm->handleEvent(&event);
}

void Tick(uint32_t ms) {
  stubs::AdvanceMillis(ms);
  g_pwm->update();
}

bool CoilIsOn() { return stubs::AnalogValue(kPort) > 0; }

// A coil the host drives: at most 1 s on, then kCoolDown off.
void RegisterHostCoil(uint16_t coolDown = kCoolDown) {
  g_pwm->registerSolenoid(kPort, kCoilNumber, kPower, 0, /*maxPT*/ 1000, 0, 0,
                          0, 0, 0, PWM_TYPE_SOLENOID, false, false, coolDown);
}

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

void test_without_a_cool_down_the_coil_fires_again_at_once(void) {
  RegisterHostCoil(0);
  PowerOn();
  SendSolenoid(1);
  Tick(20);
  SendSolenoid(0);
  Tick(1);
  SendSolenoid(1);
  TEST_ASSERT_TRUE(CoilIsOn());
}

void test_a_request_in_the_cool_down_waits_for_its_end(void) {
  RegisterHostCoil();
  PowerOn();
  SendSolenoid(1);
  Tick(20);
  SendSolenoid(0);
  TEST_ASSERT_FALSE(CoilIsOn());

  Tick(100);
  SendSolenoid(1);
  TEST_ASSERT_FALSE_MESSAGE(CoilIsOn(), "fired again inside the cool-down");

  Tick(300);  // 400 ms after the end
  TEST_ASSERT_FALSE(CoilIsOn());
  Tick(110);  // 510 ms: over
  TEST_ASSERT_TRUE_MESSAGE(CoilIsOn(),
                           "the request still stood and must go on now");
}

void test_an_off_in_the_cool_down_cancels_the_request(void) {
  RegisterHostCoil();
  PowerOn();
  SendSolenoid(1);
  Tick(20);
  SendSolenoid(0);
  Tick(100);
  SendSolenoid(1);
  Tick(50);
  SendSolenoid(0);
  Tick(600);
  TEST_ASSERT_FALSE_MESSAGE(CoilIsOn(), "fired a request taken back");
}

void test_the_cool_down_starts_at_a_max_pulse_cutoff(void) {
  // The host never lets go: the board cuts it at maxPulseTime. A quick off and
  // on from the host must still wait for the cool-down.
  RegisterHostCoil();
  PowerOn();
  SendSolenoid(1);
  Tick(1010);
  TEST_ASSERT_FALSE(CoilIsOn());
  SendSolenoid(0);
  SendSolenoid(1);
  TEST_ASSERT_FALSE_MESSAGE(CoilIsOn(), "fired again right after the cutoff");
  Tick(510);
  TEST_ASSERT_TRUE(CoilIsOn());
}

void test_a_request_after_the_cool_down_fires_at_once(void) {
  RegisterHostCoil();
  PowerOn();
  SendSolenoid(1);
  Tick(20);
  SendSolenoid(0);
  Tick(kCoolDown + 1);
  SendSolenoid(1);
  TEST_ASSERT_TRUE(CoilIsOn());
}

void test_a_fast_switch_in_the_cool_down_waits_for_a_release(void) {
  g_pwm->registerSolenoid(kPort, kCoilNumber, kPower, 0, /*maxPT*/ 100, 0, 0,
                          kSwitch, 0, 0, PWM_TYPE_SOLENOID, false, false,
                          kCoolDown);
  PowerOn();
  SendSwitch(kSwitch, 1);
  TEST_ASSERT_TRUE(CoilIsOn());
  SendSwitch(kSwitch, 0);
  Tick(150);
  TEST_ASSERT_FALSE(CoilIsOn());

  SendSwitch(kSwitch, 1);
  TEST_ASSERT_FALSE_MESSAGE(CoilIsOn(), "the switch fired it in the cool-down");
  Tick(500);
  TEST_ASSERT_FALSE_MESSAGE(CoilIsOn(),
                            "a switch closed in the cool-down fired it later");
  SendSwitch(kSwitch, 0);
  Tick(10);
  SendSwitch(kSwitch, 1);
  TEST_ASSERT_TRUE_MESSAGE(CoilIsOn(), "a fresh press after it must fire");
}

void test_the_cool_down_survives_power_dropping(void) {
  // Off for every output - the coin door, high power - is no reason to skip
  // it: the power can come back at once.
  RegisterHostCoil();
  PowerOn();
  SendSolenoid(1);
  Tick(20);
  g_pwm->off();
  SendSolenoid(0);
  Tick(50);
  SendSolenoid(1);
  TEST_ASSERT_FALSE(CoilIsOn());
  Tick(500);
  TEST_ASSERT_TRUE(CoilIsOn());
}

// A sling: fired by its switch, a 30 ms kick (the board's default length).
void RegisterSling(uint16_t coolDown) {
  g_pwm->registerSolenoid(kPort, kCoilNumber, kPower, 0, /*maxPT*/ 100, 0, 0,
                          kSwitch, 0, 0, PWM_TYPE_SOLENOID, false, false,
                          coolDown);
}

// Hits the sling, lets the kick end and the leaf open, and waits `gap` ms
// after the kick before the next hit. Whether that hit fires.
bool SecondHitFires(uint32_t gap) {
  SendSwitch(kSwitch, 1);
  Tick(30);  // the kick ends
  SendSwitch(kSwitch, 0);
  Tick(gap);
  SendSwitch(kSwitch, 1);
  return CoilIsOn();
}

void test_a_sling_without_a_cool_down_keeps_the_100_ms_fallback(void) {
  RegisterSling(0);
  PowerOn();
  TEST_ASSERT_FALSE_MESSAGE(SecondHitFires(90),
                            "the fallback lockout must hold for 100 ms");
}

void test_a_sling_fires_again_after_the_fallback(void) {
  RegisterSling(0);
  PowerOn();
  TEST_ASSERT_TRUE(SecondHitFires(110));
}

void test_a_shorter_cool_down_replaces_the_fallback(void) {
  // 80 ms configured: the board takes it, below its own 100 ms fallback.
  RegisterSling(80);
  PowerOn();
  TEST_ASSERT_TRUE_MESSAGE(SecondHitFires(90),
                           "a configured 80 ms must replace the 100 ms");
}

void test_a_shorter_cool_down_still_holds_for_its_length(void) {
  RegisterSling(80);
  PowerOn();
  TEST_ASSERT_FALSE(SecondHitFires(60));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_without_a_cool_down_the_coil_fires_again_at_once);
  RUN_TEST(test_a_request_in_the_cool_down_waits_for_its_end);
  RUN_TEST(test_an_off_in_the_cool_down_cancels_the_request);
  RUN_TEST(test_the_cool_down_starts_at_a_max_pulse_cutoff);
  RUN_TEST(test_a_request_after_the_cool_down_fires_at_once);
  RUN_TEST(test_a_fast_switch_in_the_cool_down_waits_for_a_release);
  RUN_TEST(test_the_cool_down_survives_power_dropping);
  RUN_TEST(test_a_sling_without_a_cool_down_keeps_the_100_ms_fallback);
  RUN_TEST(test_a_sling_fires_again_after_the_fallback);
  RUN_TEST(test_a_shorter_cool_down_replaces_the_fallback);
  RUN_TEST(test_a_shorter_cool_down_still_holds_for_its_length);
  return UNITY_END();
}
