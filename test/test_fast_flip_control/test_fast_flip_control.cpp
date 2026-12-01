// The host switching one output's fast-flip off and on at runtime
// (EVENT_SOURCE_FAST_FLIP).
//
// Tilt takes every fast-flip output at once. Modes need single ones: the pop
// bumpers dead while nothing they hit counts (Trinity's Collect the Bounty),
// the flippers swapped between the buttons or delayed by the host, the
// buttons only inputs in a video mode with both flippers down. What matters:
//
//   * with its fast-flip off, an output's switch does not fire it, a kick
//     already running is cut, and the other outputs do not notice;
//   * the host drives it then like any coil - its commands are not taken for
//     the ROM's copy of a switch pulse - and a stop switch still cuts it;
//   * a board flipper with its fast-flip off is the host's: the button does
//     nothing, the host's commands do, its EOS still cuts the power winding;
//   * turned on again, the output drops whatever the host left on and a switch
//     still closed has to open first;
//   * the host's once-a-second repeat changes nothing;
//   * tilt still applies, and a reset turns every output's fast-flip on.

#include <unity.h>

#include "Arduino.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventDispatcher.h"
#include "HardwareStubs.h"
#include "IODevices/PwmDevices.h"

namespace {

constexpr byte kPower = 255;

// A board flipper: power winding with EOS, hold winding, both on the button.
constexpr byte kFlipperPowerPort = 19;
constexpr byte kFlipperPower = 47;
constexpr byte kFlipperHoldPort = 20;
constexpr byte kFlipperHold = 48;
constexpr uint16_t kFlipperButton = 114;
constexpr uint16_t kFlipperEos = 113;

constexpr byte kSlingPort = 22;
constexpr byte kSlingCoil = 9;
constexpr uint16_t kSlingSwitch = 61;

constexpr byte kJetPort = 21;
constexpr byte kJetCoil = 11;
constexpr uint16_t kJetSwitch = 63;

constexpr byte kOutholePort = 23;
constexpr byte kOutholeCoil = 1;

constexpr byte kGameOn = 31;
constexpr uint16_t kCoinDoor = 22;
constexpr uint16_t kTiltSwitch = 250;

EventDispatcher* g_dispatcher = nullptr;
PwmDevices* g_pwm = nullptr;

void Configure(byte topic, uint16_t number) {
  ConfigEvent event(/*boardId*/ 1, topic, /*index*/ 0, CONFIG_TOPIC_NUMBER,
                    number);
  g_pwm->handleEvent(&event);
}

// An event, then a pass of the main loop.
void Send(byte source, uint16_t number, uint8_t value) {
  Event event(source, number, value);
  g_pwm->handleEvent(&event);
  g_pwm->update();
}

void Switch(uint16_t number, bool closed) {
  stubs::SetSwitchState(number, closed);
  Send(EVENT_SOURCE_SWITCH, number, closed ? 1 : 0);
}

void FastFlip(byte coil, bool on) {
  Send(EVENT_SOURCE_FAST_FLIP, coil, on ? 1 : 0);
}
void Solenoid(byte coil, bool on) {
  Send(EVENT_SOURCE_SOLENOID, coil, on ? 1 : 0);
}

void Tick(uint32_t ms) {
  for (uint32_t t = 0; t < ms; t++) {
    stubs::AdvanceMillis(1);
    g_pwm->update();
  }
}

bool On(byte port) { return stubs::AnalogValue(port) > 0; }
bool JetOn() { return On(kJetPort); }
bool SlingOn() { return On(kSlingPort); }

// Board flippers, a sling and a jet, a host-driven outhole kicker; a game is
// running: game-on, door closed, flippers enabled.
void Machine() {
  g_pwm->registerSolenoid(kFlipperPowerPort, kFlipperPower, kPower, 0, 40, 0, 0,
                          kFlipperButton, kFlipperEos, 0, PWM_TYPE_SOLENOID,
                          false, /*boardFl*/ true);
  g_pwm->registerSolenoid(kFlipperHoldPort, kFlipperHold, kPower, 0, 0, 0, 0,
                          kFlipperButton, 0, 0, PWM_TYPE_SOLENOID, false,
                          /*boardFl*/ true);
  g_pwm->registerSolenoid(kSlingPort, kSlingCoil, kPower, 30, 150, 0, 0,
                          kSlingSwitch);
  g_pwm->registerSolenoid(kJetPort, kJetCoil, kPower, 30, 150, 0, 0,
                          kJetSwitch);
  g_pwm->registerSolenoid(kOutholePort, kOutholeCoil, kPower, 0, 150, 0, 0, 0);
  Send(EVENT_RUN, 1, 1);
  Switch(kCoinDoor, true);
  Solenoid(kGameOn, true);
  Send(EVENT_SOURCE_FLIPPER_ENABLE, 0, 1);
  Tick(5);
}

// A whole hit: closes, the kick runs out, opens, the lockout passes. True if
// the coil fired.
bool Hit(uint16_t sw, bool (*isOn)()) {
  Switch(sw, true);
  const bool fired = isOn();
  Tick(40);
  Switch(sw, false);
  Tick(200);
  return fired;
}

}  // namespace

void setUp(void) {
  stubs::Reset();
  stubs::SetMillis(100'000);
  g_dispatcher = new EventDispatcher();
  g_pwm = new PwmDevices(g_dispatcher);
  Configure(CONFIG_TOPIC_GAME_ON_SOLENOID, kGameOn);
  Configure(CONFIG_TOPIC_COIN_DOOR_CLOSED_SWITCH, kCoinDoor);
  Configure(CONFIG_TOPIC_TILT_SWITCH, kTiltSwitch);
}

void tearDown(void) {
  delete g_pwm;
  delete g_dispatcher;
  g_pwm = nullptr;
  g_dispatcher = nullptr;
}

void test_every_fast_flip_is_on_by_default(void) {
  Machine();
  TEST_ASSERT_TRUE(Hit(kJetSwitch, JetOn));
  TEST_ASSERT_TRUE(Hit(kSlingSwitch, SlingOn));
}

void test_a_jet_with_its_fast_flip_off_stays_dead_and_nothing_else_notices(
    void) {
  Machine();
  FastFlip(kJetCoil, false);

  TEST_ASSERT_FALSE_MESSAGE(Hit(kJetSwitch, JetOn),
                            "the jet's switch must not fire it");
  TEST_ASSERT_TRUE_MESSAGE(Hit(kSlingSwitch, SlingOn), "a sling still kicks");
  Switch(kFlipperButton, true);
  TEST_ASSERT_TRUE_MESSAGE(On(kFlipperHoldPort), "a flipper still flips");
}

void test_switching_it_off_cuts_a_running_kick(void) {
  Machine();
  Switch(kJetSwitch, true);
  TEST_ASSERT_TRUE(JetOn());
  FastFlip(kJetCoil, false);
  TEST_ASSERT_FALSE(JetOn());
}

void test_on_again_a_switch_still_closed_needs_a_fresh_hit(void) {
  Machine();
  FastFlip(kJetCoil, false);
  Switch(kJetSwitch, true);
  Tick(20);
  FastFlip(kJetCoil, true);
  Tick(50);
  TEST_ASSERT_FALSE_MESSAGE(JetOn(),
                            "a ball resting on the skirt must not fire it");
  Switch(kJetSwitch, false);
  Tick(5);
  Switch(kJetSwitch, true);
  TEST_ASSERT_TRUE(JetOn());
}

void test_the_host_drives_an_output_whose_fast_flip_is_off(void) {
  // Not mistaken for the ROM's copy of the switch's pulse, though the
  // switch closed a moment ago: a host delaying the jet on purpose.
  Machine();
  Switch(kJetSwitch, true);  // fired by the board, closing noted
  Tick(10);
  FastFlip(kJetCoil, false);
  Tick(50);  // well inside the ROM-copy window
  Solenoid(kJetCoil, true);
  TEST_ASSERT_TRUE(JetOn());
  Solenoid(kJetCoil, false);
  Tick(40);
  TEST_ASSERT_FALSE(JetOn());
}

void test_the_repeat_changes_nothing(void) {
  // The host says it again about once a second; a coil it holds stays on.
  Machine();
  FastFlip(kFlipperHold, false);
  Solenoid(kFlipperHold, true);
  TEST_ASSERT_TRUE(On(kFlipperHoldPort));
  FastFlip(kFlipperHold, false);
  TEST_ASSERT_TRUE_MESSAGE(On(kFlipperHoldPort), "a repeat must not drop it");
}

void test_a_board_flipper_with_its_fast_flip_off_is_the_hosts(void) {
  // A video mode: the buttons are inputs, the flippers stay down. Or swapped
  // flippers: the host fires this one from the other button.
  Machine();
  FastFlip(kFlipperPower, false);
  FastFlip(kFlipperHold, false);

  Switch(kFlipperButton, true);
  Tick(5);
  TEST_ASSERT_FALSE_MESSAGE(On(kFlipperPowerPort),
                            "the button must do nothing");
  TEST_ASSERT_FALSE(On(kFlipperHoldPort));

  Solenoid(kFlipperPower, true);
  Solenoid(kFlipperHold, true);
  TEST_ASSERT_TRUE_MESSAGE(On(kFlipperPowerPort), "the host fires it");
  TEST_ASSERT_TRUE(On(kFlipperHoldPort));
  Switch(kFlipperEos, true);
  TEST_ASSERT_FALSE_MESSAGE(On(kFlipperPowerPort),
                            "its EOS still cuts the power winding");
  TEST_ASSERT_TRUE(On(kFlipperHoldPort));
  Tick(500);
  TEST_ASSERT_TRUE_MESSAGE(On(kFlipperHoldPort), "the host holds it up");
}

void test_a_board_flipper_given_back_drops_what_the_host_held(void) {
  Machine();
  FastFlip(kFlipperHold, false);
  Solenoid(kFlipperHold, true);
  Switch(kFlipperButton, true);
  TEST_ASSERT_TRUE(On(kFlipperHoldPort));

  FastFlip(kFlipperHold, true);
  Tick(5);
  TEST_ASSERT_FALSE_MESSAGE(
      On(kFlipperHoldPort),
      "given back with the button held: down until a fresh press");
  Solenoid(kFlipperHold, true);
  TEST_ASSERT_FALSE_MESSAGE(On(kFlipperHoldPort),
                            "a board flipper takes no host commands again");
  Switch(kFlipperButton, false);
  Tick(5);
  Switch(kFlipperButton, true);
  TEST_ASSERT_TRUE(On(kFlipperHoldPort));
}

void test_tilt_still_applies(void) {
  Machine();
  FastFlip(kJetCoil, false);
  FastFlip(kJetCoil, true);
  Switch(kTiltSwitch, true);
  Tick(5);
  TEST_ASSERT_FALSE(Hit(kJetSwitch, JetOn));
  // And the ball-recovery coil is the host's as ever.
  Solenoid(kOutholeCoil, true);
  TEST_ASSERT_TRUE(On(kOutholePort));
}

void test_an_output_without_a_fast_flip_switch_is_left_alone(void) {
  Machine();
  FastFlip(kOutholeCoil, false);
  Solenoid(kOutholeCoil, true);
  TEST_ASSERT_TRUE(On(kOutholePort));
  FastFlip(kOutholeCoil, true);
  TEST_ASSERT_TRUE_MESSAGE(On(kOutholePort),
                           "not the board's to switch, so not dropped either");
}

void test_a_reset_turns_every_fast_flip_on(void) {
  Machine();
  FastFlip(kJetCoil, false);
  g_pwm->reset();
  Machine();
  TEST_ASSERT_TRUE(Hit(kJetSwitch, JetOn));
}

int main(int, char**) {
  UNITY_BEGIN();

  RUN_TEST(test_every_fast_flip_is_on_by_default);
  RUN_TEST(
      test_a_jet_with_its_fast_flip_off_stays_dead_and_nothing_else_notices);
  RUN_TEST(test_switching_it_off_cuts_a_running_kick);
  RUN_TEST(test_on_again_a_switch_still_closed_needs_a_fresh_hit);
  RUN_TEST(test_the_host_drives_an_output_whose_fast_flip_is_off);
  RUN_TEST(test_the_repeat_changes_nothing);
  RUN_TEST(test_a_board_flipper_with_its_fast_flip_off_is_the_hosts);
  RUN_TEST(test_a_board_flipper_given_back_drops_what_the_host_held);
  RUN_TEST(test_tilt_still_applies);
  RUN_TEST(test_an_output_without_a_fast_flip_switch_is_left_alone);
  RUN_TEST(test_a_reset_turns_every_fast_flip_on);

  return UNITY_END();
}
