// Per-output inhibit switch tests for PwmDevices.
//
// The tilt switch inhibits every fast-flip output on every board. A game mode
// that wants only the jets dead - Trinity's Collect the Bounty, where nothing
// but two shots may count - needs a second, narrower lever: a host-owned switch
// configured on the jets alone (CONFIG_TOPIC_INHIBIT_SWITCH). The flippers and
// slings must not notice it.
//
// What matters, and is asserted here:
//
//   * while the inhibit switch is closed, the jet's own switch does not fire
//     it, and a kick already running is cut;
//   * a flipper and a sling without that inhibit switch keep working;
//   * once it opens again, a switch still held closed - a ball resting on the
//     jet's skirt - does not fire it; a fresh closing does;
//   * a missed edge does not matter: the board reconciles against the switch
//     bitmap, as it does for the fast-flip switch itself;
//   * tilt still applies to an output that has an inhibit switch;
//   * the host can still drive the coil (a ball search), as during a tilt.

#include <unity.h>

#include "Arduino.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventDispatcher.h"
#include "HardwareStubs.h"
#include "IODevices/PwmDevices.h"

namespace {

constexpr byte kPower = 255;

constexpr byte kFlipperPort = 19;
constexpr byte kFlipperCoil = 45;
constexpr uint16_t kFlipperButton = 33;

constexpr byte kSlingPort = 20;
constexpr byte kSlingCoil = 9;
constexpr uint16_t kSlingSwitch = 61;

constexpr byte kJetPort = 21;
constexpr byte kJetCoil = 11;
constexpr uint16_t kJetSwitch = 63;

constexpr uint16_t kTiltSwitch = 250;
constexpr uint16_t kJetsOff = 251;

EventDispatcher* g_dispatcher = nullptr;
PwmDevices* g_pwm = nullptr;

void ConfigureTiltSwitch(uint16_t number) {
  ConfigEvent event(/*boardId*/ 1, CONFIG_TOPIC_TILT_SWITCH, /*index*/ 0,
                    CONFIG_TOPIC_NUMBER, number);
  g_pwm->handleEvent(&event);
}

void PowerOn() {
  Event runEvent(EVENT_RUN, 1, 1);
  g_pwm->handleEvent(&runEvent);
}

void SendSwitch(uint16_t number, uint8_t value) {
  stubs::SetSwitchState(number, value != 0);
  Event event(EVENT_SOURCE_SWITCH, number, value);
  g_pwm->handleEvent(&event);
}

void SendSolenoid(byte coil, uint8_t value) {
  Event event(EVENT_SOURCE_SOLENOID, coil, value);
  g_pwm->handleEvent(&event);
}

void Tick(uint32_t ms) {
  stubs::AdvanceMillis(ms);
  g_pwm->update();
}

bool FlipperIsOn() { return stubs::AnalogValue(kFlipperPort) > 0; }
bool SlingIsOn() { return stubs::AnalogValue(kSlingPort) > 0; }
bool JetIsOn() { return stubs::AnalogValue(kJetPort) > 0; }

// Trinity's playfield in small: a flipper, a sling and a jet on fast-flip
// switches, and only the jet on the "Jets off" switch.
void RegisterMachine(byte jetInhibitSwitch = kJetsOff) {
  g_pwm->registerSolenoid(kFlipperPort, kFlipperCoil, kPower, 0, 0, 0, 0,
                          kFlipperButton);
  g_pwm->registerSolenoid(kSlingPort, kSlingCoil, kPower, /*minPT*/ 30,
                          /*maxPT*/ 150, 0, 0, kSlingSwitch);
  g_pwm->registerSolenoid(kJetPort, kJetCoil, kPower, /*minPT*/ 30,
                          /*maxPT*/ 150, 0, 0, kJetSwitch, 0, 0,
                          PWM_TYPE_SOLENOID, /*ignoreGO*/ false,
                          /*boardFl*/ false, jetInhibitSwitch);
}

// A whole hit: the switch closes, the kick runs out, the switch opens and the
// re-fire lockout passes. True if the coil fired.
bool Hit(uint16_t sw, bool (*isOn)()) {
  SendSwitch(sw, 1);
  const bool fired = isOn();
  Tick(40);
  SendSwitch(sw, 0);
  Tick(200);
  return fired;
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

void test_the_jet_fires_while_its_inhibit_switch_is_open(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  Tick(5);

  TEST_ASSERT_TRUE(Hit(kJetSwitch, JetIsOn));
}

void test_a_closed_inhibit_switch_keeps_the_jet_dead(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  TEST_ASSERT_FALSE_MESSAGE(
      Hit(kJetSwitch, JetIsOn),
      "the jet must not fire while its inhibit switch is closed");
  for (int i = 0; i < 10; ++i) {
    Tick(5);
    TEST_ASSERT_FALSE(JetIsOn());
  }
}

void test_flippers_and_slings_ignore_the_jets_inhibit_switch(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  TEST_ASSERT_TRUE_MESSAGE(Hit(kSlingSwitch, SlingIsOn),
                           "a sling must still kick while the jets are off");
  SendSwitch(kFlipperButton, 1);
  TEST_ASSERT_TRUE_MESSAGE(FlipperIsOn(),
                           "a flipper must still flip while the jets are off");
  Tick(500);
  TEST_ASSERT_TRUE_MESSAGE(FlipperIsOn(), "a held flipper must stay up");
}

void test_closing_the_inhibit_switch_cuts_a_running_kick(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  Tick(5);

  SendSwitch(kJetSwitch, 1);
  TEST_ASSERT_TRUE(JetIsOn());
  SendSwitch(kJetsOff, 1);
  TEST_ASSERT_FALSE_MESSAGE(JetIsOn(), "the inhibit must cut a kick at once");
}

void test_a_switch_still_closed_when_the_inhibit_opens_needs_a_fresh_hit(void) {
  // A ball resting against the jet's skirt as the mode ends must not set it
  // off: the jet waits for its switch to open and close again.
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  SendSwitch(kJetSwitch, 1);
  Tick(20);
  SendSwitch(kJetsOff, 0);
  for (int i = 0; i < 10; ++i) {
    Tick(5);
    TEST_ASSERT_FALSE_MESSAGE(
        JetIsOn(), "a switch held closed through the inhibit must not fire it");
  }

  SendSwitch(kJetSwitch, 0);
  Tick(5);
  SendSwitch(kJetSwitch, 1);
  TEST_ASSERT_TRUE_MESSAGE(JetIsOn(),
                           "a fresh hit after the inhibit must fire");
}

void test_the_inhibit_is_reconciled_against_the_switch_bitmap(void) {
  // Neither edge arrives as an event: the board must find both in the bitmap.
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  Tick(5);

  stubs::SetSwitchState(kJetsOff, true);
  Tick(5);
  TEST_ASSERT_FALSE_MESSAGE(Hit(kJetSwitch, JetIsOn),
                            "a closed inhibit found in the bitmap must hold");

  stubs::SetSwitchState(kJetsOff, false);
  Tick(5);
  TEST_ASSERT_TRUE_MESSAGE(Hit(kJetSwitch, JetIsOn),
                           "an open inhibit found in the bitmap must release");
}

void test_tilt_still_applies_to_an_output_with_an_inhibit_switch(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kTiltSwitch, 1);
  Tick(5);

  TEST_ASSERT_FALSE(Hit(kJetSwitch, JetIsOn));
}

void test_the_host_can_still_drive_an_inhibited_coil(void) {
  // Only the switch's firing is inhibited, as during a tilt: a ball search
  // has to be able to kick a ball off a dead jet.
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(500);

  SendSolenoid(kJetCoil, 1);
  TEST_ASSERT_TRUE(JetIsOn());
  SendSolenoid(kJetCoil, 0);
  Tick(40);
  TEST_ASSERT_FALSE(JetIsOn());
}

void test_an_output_without_an_inhibit_switch_ignores_that_number(void) {
  // No inhibit configured: 251 is an ordinary switch to the jet.
  RegisterMachine(/*jetInhibitSwitch*/ 0);
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  TEST_ASSERT_TRUE(Hit(kJetSwitch, JetIsOn));
}

void test_an_inhibit_switch_without_a_fast_flip_switch_is_dropped(void) {
  // Nothing to inhibit: a host-driven coil configured with one is not gated.
  g_pwm->registerSolenoid(kJetPort, kJetCoil, kPower, 0, /*maxPT*/ 150, 0, 0,
                          /*fS*/ 0, 0, 0, PWM_TYPE_SOLENOID, false, false,
                          kJetsOff);
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  SendSolenoid(kJetCoil, 1);
  TEST_ASSERT_TRUE(JetIsOn());
}

void test_a_reset_forgets_the_inhibit_switch(void) {
  RegisterMachine();
  ConfigureTiltSwitch(kTiltSwitch);
  PowerOn();
  SendSwitch(kJetsOff, 1);
  Tick(5);

  g_pwm->reset();
  RegisterMachine(/*jetInhibitSwitch*/ 0);
  PowerOn();
  Tick(5);
  TEST_ASSERT_TRUE(Hit(kJetSwitch, JetIsOn));
}

int main(int, char**) {
  UNITY_BEGIN();

  RUN_TEST(test_the_jet_fires_while_its_inhibit_switch_is_open);
  RUN_TEST(test_a_closed_inhibit_switch_keeps_the_jet_dead);
  RUN_TEST(test_flippers_and_slings_ignore_the_jets_inhibit_switch);
  RUN_TEST(test_closing_the_inhibit_switch_cuts_a_running_kick);
  RUN_TEST(test_a_switch_still_closed_when_the_inhibit_opens_needs_a_fresh_hit);
  RUN_TEST(test_the_inhibit_is_reconciled_against_the_switch_bitmap);
  RUN_TEST(test_tilt_still_applies_to_an_output_with_an_inhibit_switch);
  RUN_TEST(test_the_host_can_still_drive_an_inhibited_coil);
  RUN_TEST(test_an_output_without_an_inhibit_switch_ignores_that_number);
  RUN_TEST(test_an_inhibit_switch_without_a_fast_flip_switch_is_dropped);
  RUN_TEST(test_a_reset_forgets_the_inhibit_switch);

  return UNITY_END();
}
