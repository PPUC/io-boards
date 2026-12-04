/*
  PwmDevices.h
  Created by Markus Kalkbrenner, 2022.

  Play more pinball!
*/
#ifndef OUTPUT_PwmDevices_h
#define OUTPUT_PwmDevices_h

#include <Arduino.h>

#include "../HighPowerOffAware.h"

#ifndef MAX_PWM_OUTPUTS
#define MAX_PWM_OUTPUTS 16
#endif

// Switches that stop an output, per output.
//
// Two is what the hardware asks for: a flipper has one end-of-stroke contact,
// and a motor-driven assembly has one switch at each end of its travel. Raise
// it if something turns up with more.
#ifndef MAX_STOP_SWITCHES_PER_OUTPUT
#define MAX_STOP_SWITCHES_PER_OUTPUT 2
#endif

// The maximum pulse time a coil with a stop switch gets when it was configured
// with none.
//
// A coil that a switch has to stop is a flipper power winding, driven at full
// power by a button a player can hold for minutes. Its end-of-stroke contact
// can be unplugged or misadjusted, and then nothing else ends it. WPC never let
// that winding run longer than 40 ms whatever the contact did, so neither does
// the board, whatever the host sent.
#ifndef STOP_SWITCHED_MAX_PULSE_MS
#define STOP_SWITCHED_MAX_PULSE_MS 40
#endif

// How often a switch-driven output fires again by itself during one press.
//
// When a stop switch opens while the button is still held - a ball has pushed
// the flipper finger down - the board fires the power winding again. Each of
// those is bounded by the maximum pulse time, but their number was not: a
// chattering or misadjusted end-of-stroke contact would keep a full-power
// winding going for as long as the button is held. After this many, the
// output waits for the button to be released, and the hold winding keeps
// doing its job meanwhile.
#ifndef MAX_STOP_REDRIVES_PER_PRESS
#define MAX_STOP_REDRIVES_PER_PRESS 5
#endif

// How late the ROM's own copy of a fast-flip pulse may arrive and still be
// taken for one.
//
// A fast-flip output fires the moment its switch closes. The ROM sees the same
// switch a little later -- over the bus, through the host, through an emulated
// frame -- and fires the same coil itself. That copy is not a second request:
// obeyed, it fires a sling or a jet a second time, and its "off" drops a
// flipper the player is still holding. Within this long after the switch
// closed, a ROM "on" for the output is taken for that copy and ignored. It is
// an upper bound for the copy's delay, not a timing anything relies on: a ROM
// that fires the coil on its own -- a ball search, the coil test -- does so
// with no switch closing in front of it.
#ifndef FAST_SWITCH_ROM_COPY_WINDOW_MS
#define FAST_SWITCH_ROM_COPY_WINDOW_MS 300
#endif

// How long a sling or a jet ignores its switch after the board's kick ended.
//
// A sling's leaf chatters through the kick, and the kick itself shakes it
// closed again. Without a pause each of those closings fired the coil anew,
// and one hit became a burst of twenty. A ball cannot come back to the same
// sling this fast. Only for an output its switch fires, never for a flipper,
// which a player may press again at once.
//
// The fallback only: an output with a cool-down (CONFIG_TOPIC_COOL_DOWN_TIME)
// uses that instead, also a shorter one. The config tool proposes 100 ms for
// every sling and jet and warns without one; this holds when somebody ignores
// the warning or edits the files by hand.
#ifndef FAST_SWITCH_REFIRE_LOCKOUT_MS
#define FAST_SWITCH_REFIRE_LOCKOUT_MS 100
#endif

// How long a flasher bulb on a PWM output stays on at most when its
// configuration gives no maxPulseTime.
//
// A bulb held on cooks itself and its socket. The watchdogs only cut it when
// the host stops polling; a host that keeps polling and leaves the flasher on -
// a stuck ROM, a rules bug - did not. A flasher's maxPulseTime bounds it like a
// coil's; this is the fallback for a configuration that has none. A flasher on
// a WS2812 is an LED role, never a PWM output, and is not affected.
#ifndef FLASHER_MAX_PULSE_FALLBACK_MS
#define FLASHER_MAX_PULSE_FALLBACK_MS 1000
#endif

// How long board flippers stay on without hearing from the host.
//
// The host turns them on at game start and repeats that about once a second,
// and again after every session resync. Without a timeout they stayed live
// for as long as the board was powered once the host was gone: the Pi browning
// out or crashing, ppuc ending on a board that lost its configuration, the bus
// wire coming loose. Nothing the ROM does reaches a board flipper, so nothing
// else would ever have turned them off. Three repeats missed in a row is
// longer than any resync takes.
#ifndef FLIPPER_ENABLE_TIMEOUT_MS
#define FLIPPER_ENABLE_TIMEOUT_MS 3000
#endif

// How long a sling or a jet kicks when its minimum pulse time is 0.
//
// An output its switch only fires - not a flipper winding - kicks for a fixed
// time from the moment the switch closes: its minimum pulse time, or this,
// and never longer than its maximum. It used to run for as long as the switch
// read closed. A leaf that chatters through the kick never stayed open for a
// whole debounce window, so it kicked for the full maximum pulse time, 150 ms
// at full power; a glancing hit ended the kick after a few milliseconds.
#ifndef FAST_SWITCH_KICK_DEFAULT_MS
#define FAST_SWITCH_KICK_DEFAULT_MS 30
#endif

// FastSwitchOutputHolds() is in Event.h, shared with the host.

class PwmDevices : public HighPowerOffAware {
 public:
  // Constructor
  PwmDevices(EventDispatcher *eventDispatcher)
      : HighPowerOffAware(eventDispatcher), _eventDispatcher(eventDispatcher) {
    eventDispatcher->addListener(this, EVENT_SOURCE_LIGHT);
    eventDispatcher->addListener(this, EVENT_SOURCE_POWER_SCALE);
    eventDispatcher->addListener(this, EVENT_SOURCE_FLIPPER_ENABLE);
    eventDispatcher->addListener(this, EVENT_SOURCE_FAST_FLIP);
    // Listening to solenoids and switches is added in HighPowerOffAware().
  }

  void registerSolenoid(byte p, byte n, byte pow, uint16_t minPT,
                        uint16_t maxPT, byte hP, uint16_t hPAT, byte fS,
                        byte sS1 = 0, byte sS2 = 0,
                        byte outputType = PWM_TYPE_SOLENOID,
                        bool ignoreGO = false, bool boardFl = false,
                        uint16_t coolDown = 0);
  void registerFlasher(byte p, byte n, byte pow, uint16_t maxPT = 0);
  void registerLamp(byte p, byte n, byte pow);

  void update();
  void off();
  void reset();

  // Overriding only the Event* overload would hide the ConfigEvent* one for
  // anyone holding a PwmDevices* directly. Virtual dispatch through
  // EventListener* still found it, so this was invisible in production and only
  // bit callers -- including tests -- that use the concrete type.
  using HighPowerOffAware::handleEvent;
  void handleEvent(Event *event);

 private:
  int findRegisteredOutput(byte outputType, byte p, byte n) const;
  byte scaledPower(byte i) const;
  void handlePowerScaleEvent(uint16_t motorNumber, byte scale);
  void handleFlipperEnableEvent(bool enabled);
  void noteRomRequest(const Event *event);
  void restoreRomOutputs();
  // Whether output i may run at all, and whether its switch may fire it.
  // A board flipper answers to the flipper enable instead of game-on.
  bool outputGateOpen(byte i) const;
  bool fastSwitchAllowedFor(byte i) const;
  // A board flipper whose fast-flip the host has not switched off: it follows
  // its button and nothing else. With its fast-flip off it is the host's.
  bool boardControlled(byte i) const;
  void handleFastFlipEvent(uint16_t coilNumber, bool enabled);

  uint32_t _ms;

  byte port[MAX_PWM_OUTPUTS] = {0};
  byte number[MAX_PWM_OUTPUTS] = {0};
  byte power[MAX_PWM_OUTPUTS] = {0};
  uint16_t minPulseTime[MAX_PWM_OUTPUTS] = {0};
  uint16_t maxPulseTime[MAX_PWM_OUTPUTS] = {0};
  byte holdPower[MAX_PWM_OUTPUTS] = {0};
  uint16_t holdPowerActivationTime[MAX_PWM_OUTPUTS] = {0};
  // How long a solenoid or motor stays off after it was on, whatever asks for
  // it, see CONFIG_TOPIC_COOL_DOWN_TIME. 0 means no cool-down.
  uint16_t coolDownTime[MAX_PWM_OUTPUTS] = {0};
  // When it last went off, for the cool-down. 0 means not since registration.
  uint32_t deactivatedAt[MAX_PWM_OUTPUTS] = {0};
  // The ROM asked for it during the cool-down: it goes on when the cool-down
  // is over, if the ROM still wants it then.
  bool coolDownPending[MAX_PWM_OUTPUTS] = {0};
  byte fastSwitch[MAX_PWM_OUTPUTS] = {0};
  // Switches that cut this output the moment they close. A flipper's EOS, or
  // the switch at the end of a motor's travel. 0 means unused.
  byte stopSwitch[MAX_PWM_OUTPUTS][MAX_STOP_SWITCHES_PER_OUTPUT] = {{0}};
  byte type[MAX_PWM_OUTPUTS] = {0};
  // Driven whether or not the game-on solenoid is asserted.
  bool ignoreGameOn[MAX_PWM_OUTPUTS] = {0};
  // A flipper winding the board controls alone, see CONFIG_TOPIC_BOARD_FLIPPER.
  bool boardFlipper[MAX_PWM_OUTPUTS] = {0};
  // The host switched this output's fast-flip off, see EVENT_SOURCE_FAST_FLIP.
  bool fastFlipOff[MAX_PWM_OUTPUTS] = {0};
  // The host turned the board flippers on: a game is running.
  bool flippersEnabled = false;
  // When the host last said so. See FLIPPER_ENABLE_TIMEOUT_MS.
  uint32_t flippersEnabledAt = 0;
  // What the ROM last asked of each output, whether or not a gate let it
  // through. See restoreRomOutputs().
  bool romOn[MAX_PWM_OUTPUTS] = {0};
  // How much of its power a motor runs at, set by the host. 255 is all of it.
  byte powerScale[MAX_PWM_OUTPUTS] = {0};
  uint32_t activated[MAX_PWM_OUTPUTS] = {0};
  byte currentPower[MAX_PWM_OUTPUTS] = {0};
  bool scheduled[MAX_PWM_OUTPUTS] = {0};
  bool fastSwitchClosed[MAX_PWM_OUTPUTS] = {0};
  bool fastSwitchManagedActive[MAX_PWM_OUTPUTS] = {0};
  bool fastSwitchWaitForRelease[MAX_PWM_OUTPUTS] = {0};
  // When the fast-flip switch last closed, for telling the ROM's copy of a
  // pulse from a request of its own. 0 means not since registration.
  uint32_t fastSwitchClosedAt[MAX_PWM_OUTPUTS] = {0};
  // When the board's own kick of a sling or a jet last ended, for the re-fire
  // lockout. 0 means not since registration.
  uint32_t fastSwitchPulseEndedAt[MAX_PWM_OUTPUTS] = {0};
  // Last seen state of each stop switch, for spotting the moment it closes.
  bool stopSwitchClosed[MAX_PWM_OUTPUTS][MAX_STOP_SWITCHES_PER_OUTPUT] = {{0}};
  // A stop switch closed while this output was on, and it stays off until every
  // stop switch is open again.
  bool stopEngaged[MAX_PWM_OUTPUTS] = {0};
  // How often the output fired again by itself since the button was pressed.
  byte stopRedrives[MAX_PWM_OUTPUTS] = {0};
  byte last = 0;
  EventDispatcher *_eventDispatcher = nullptr;

  void updateSolenoidOrFlasher(bool targetState, byte i);
  bool isRomCopyOfFastSwitchPulse(bool targetState, byte i) const;
  bool fastSwitchHoldsAnOutput(byte i) const;
  bool inRefireLockout(byte i) const;
  // Whether output i is still cooling down from its last activation, see
  // CONFIG_TOPIC_COOL_DOWN_TIME.
  bool inCoolDown(byte i) const;
  // Fires a request that waited for the cool-down, if the ROM still wants it.
  void firePendingAfterCoolDown(byte i);
  bool isKickOutput(byte i) const;
  uint16_t kickLengthMs(byte i) const;
  void noteFastSwitchState(bool switchClosed, byte i);
  void handleFastSwitchEvent(bool switchClosed, byte i);
  void handleStopSwitchEvent(byte switchNumber, bool switchClosed, byte i);
  void refreshStopSwitches(byte i);
  bool anyStopSwitchClosed(byte i) const;
  bool hasStopSwitch(byte i) const;
  void deactivateOutput(byte i);
  void dropFastSwitchOutput(byte i);
};

#endif
