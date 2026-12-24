// A lamp on a PWM output follows the host, and only the host and the gates.
//
// It used to go on and stay on: switching it off was conditional on the time
// a coil notes when it fires, which a lamp never sets. A lamp must not get
// one either. Everything that bounds a coil - pulse times, hold power, stop
// switches, the cool-down - starts from it.

#include <unity.h>

#include "Arduino.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventDispatcher.h"
#include "HardwareStubs.h"
#include "IODevices/PwmDevices.h"

namespace {

constexpr byte kLampPort = 20;
constexpr byte kLampNumber = 40;
constexpr byte kPower = 128;
constexpr byte kGameOn = 31;
constexpr uint16_t kCoinDoor = 22;
constexpr byte kStopSwitch = 23;

EventDispatcher* g_dispatcher = nullptr;
PwmDevices* g_pwm = nullptr;

void Configure(byte topic, uint16_t number) {
  ConfigEvent event(/*boardId*/ 1, topic, /*index*/ 0, CONFIG_TOPIC_NUMBER,
                    number);
  g_pwm->handleEvent(&event);
}

void Send(byte source, uint16_t number, bool value) {
  Event event(source, number, value ? 1 : 0);
  g_pwm->handleEvent(&event);
  g_pwm->update();
}

void Switch(uint16_t number, bool closed) {
  stubs::SetSwitchState(number, closed);
  Send(EVENT_SOURCE_SWITCH, number, closed);
}

void Lamp(bool on) { Send(EVENT_SOURCE_LIGHT, kLampNumber, on); }

void GameOn(bool on) { Send(EVENT_SOURCE_SOLENOID, kGameOn, on); }

int Value() { return stubs::AnalogValue(kLampPort); }

void Play() {
  Send(EVENT_RUN, 1, true);
  Switch(kCoinDoor, true);
  GameOn(true);
}

}  // namespace

void setUp(void) {
  stubs::Reset();
  stubs::SetMillis(100'000);
  g_dispatcher = new EventDispatcher();
  g_pwm = new PwmDevices(g_dispatcher);
  Configure(CONFIG_TOPIC_GAME_ON_SOLENOID, kGameOn);
  Configure(CONFIG_TOPIC_COIN_DOOR_CLOSED_SWITCH, kCoinDoor);
}

void tearDown(void) {
  delete g_pwm;
  delete g_dispatcher;
}

void test_the_lamp_goes_on_and_off(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  for (int i = 0; i < 2; i++) {
    Lamp(true);
    TEST_ASSERT_EQUAL_INT(kPower, Value());
    Lamp(false);
    TEST_ASSERT_EQUAL_INT(0, Value());
  }
}

void test_a_coil_of_the_same_number_does_not_switch_the_lamp(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  Send(EVENT_SOURCE_SOLENOID, kLampNumber, false);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
}

void test_nothing_that_bounds_a_coil_bounds_the_lamp(void) {
  // The coil an earlier configuration had in this slot, with every limit.
  g_pwm->registerSolenoid(kLampPort, 7, 255, 20, 40, 30, 10, 0, kStopSwitch, 0,
                          PWM_TYPE_SOLENOID, false, false, 200);
  g_pwm->reset();
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  Switch(kStopSwitch, true);
  for (int i = 0; i < 600; i++) {
    stubs::AdvanceMillis(100);
    g_pwm->update();
    TEST_ASSERT_EQUAL_INT(kPower, Value());
  }
  Lamp(false);
  TEST_ASSERT_EQUAL_INT(0, Value());
  // No cool-down either.
  Lamp(true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
}

void test_the_coin_door_cuts_it_and_brings_it_back(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  Switch(kCoinDoor, false);
  TEST_ASSERT_EQUAL_INT(0, Value());
  Switch(kCoinDoor, true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
  // The host can still switch off a lamp the door brought back.
  Lamp(false);
  TEST_ASSERT_EQUAL_INT(0, Value());
}

void test_a_lamp_cleared_behind_the_open_door_stays_off(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  Switch(kCoinDoor, false);
  Lamp(false);
  Switch(kCoinDoor, true);
  TEST_ASSERT_EQUAL_INT(0, Value());
}

void test_it_works_while_no_game_runs(void) {
  // The start button blinks in attract mode.
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Send(EVENT_RUN, 1, true);
  Switch(kCoinDoor, true);
  for (int i = 0; i < 2; i++) {
    Lamp(true);
    TEST_ASSERT_EQUAL_INT(kPower, Value());
    Lamp(false);
    TEST_ASSERT_EQUAL_INT(0, Value());
  }
}

void test_game_on_does_not_touch_it(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  GameOn(false);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
  GameOn(true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
  GameOn(false);
  Lamp(false);
  TEST_ASSERT_EQUAL_INT(0, Value());
}

void test_the_coin_door_gates_it_while_no_game_runs(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Send(EVENT_RUN, 1, true);
  // Asked for before the door switch has reported.
  Lamp(true);
  TEST_ASSERT_EQUAL_INT(0, Value());
  Switch(kCoinDoor, true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
  Switch(kCoinDoor, false);
  TEST_ASSERT_EQUAL_INT(0, Value());
  Switch(kCoinDoor, true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
}

void test_a_coil_still_waits_for_game_on(void) {
  g_pwm->registerSolenoid(kLampPort + 1, 7, 255, 0, 0, 0, 0, 0, 0, 0,
                          PWM_TYPE_SOLENOID, false, false, 0);
  Send(EVENT_RUN, 1, true);
  Switch(kCoinDoor, true);
  Send(EVENT_SOURCE_SOLENOID, 7, true);
  TEST_ASSERT_EQUAL_INT(0, stubs::AnalogValue(kLampPort + 1));
  // Nor does a lamp of the coil's number fire it.
  Send(EVENT_SOURCE_LIGHT, 7, true);
  TEST_ASSERT_EQUAL_INT(0, stubs::AnalogValue(kLampPort + 1));
}

void test_stopping_the_board_and_off_cut_it(void) {
  g_pwm->registerLamp(kLampPort, kLampNumber, kPower);
  Play();
  Lamp(true);
  g_pwm->off();
  TEST_ASSERT_EQUAL_INT(0, Value());
  Lamp(true);
  TEST_ASSERT_EQUAL_INT(kPower, Value());
  Send(EVENT_RUN, 1, false);
  TEST_ASSERT_EQUAL_INT(0, Value());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_lamp_goes_on_and_off);
  RUN_TEST(test_a_coil_of_the_same_number_does_not_switch_the_lamp);
  RUN_TEST(test_nothing_that_bounds_a_coil_bounds_the_lamp);
  RUN_TEST(test_the_coin_door_cuts_it_and_brings_it_back);
  RUN_TEST(test_a_lamp_cleared_behind_the_open_door_stays_off);
  RUN_TEST(test_it_works_while_no_game_runs);
  RUN_TEST(test_game_on_does_not_touch_it);
  RUN_TEST(test_the_coin_door_gates_it_while_no_game_runs);
  RUN_TEST(test_a_coil_still_waits_for_game_on);
  RUN_TEST(test_stopping_the_board_and_off_cut_it);
  return UNITY_END();
}
