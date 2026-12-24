/*
  Event.h
  Created by Markus Kalkbrenner, 2021-2023.
*/

#ifndef EVENT_h
#define EVENT_h

#include <inttypes.h>
#include <stddef.h>

// microseconds
#define RS485_MODE_SWITCH_DELAY 50

#define EVENT_SOURCE_ANY 42     // "*"
// Scales a running motor's power, 0-255 of what it is configured with. The host
// measures it from the ROM: a ROM sets a motor's speed by pulsing its driver,
// which the on/off coil state cannot carry.
#define EVENT_SOURCE_POWER_SCALE 65  // "A"
#define EVENT_SOURCE_DEBUG 66   // "B" Debug
// Turns the board-controlled flippers on (value 1) or off (0). The host sends
// it as a kFrameTrigger when a game starts and when it ends, and repeats it
// about once a second. See CONFIG_TOPIC_BOARD_FLIPPER.
#define EVENT_SOURCE_FLIPPER_ENABLE 75  // "K"
// Switches the board's fast-flip of one output off (value 0) or on again (1);
// the number is the output's coil number. Sent by the host as a kFrameTrigger
// when the rules change it, again after every session resync and about once a
// second while any is off. While it is off the output's own switch does not
// fire it and the host drives it like any other coil - a board flipper too,
// which then takes the host's commands instead of following its button. For
// modes: the pop bumpers dead for a while, the flippers swapped between the
// buttons or delayed by the host, the buttons only inputs in a video mode.
// Every output is on after a reset. Tilt applies regardless.
#define EVENT_SOURCE_FAST_FLIP 74  // "J"
#define EVENT_CONFIGURATION 67  // "C" Configure I/O
#define EVENT_SOURCE_DMD 68     // "D" VPX/DOF/PUP
#define EVENT_SOURCE_EVENT \
  69  // "E" VPX/DOF/PUP common event from different system, like
#define EVENT_SOURCE_EFFECT 70  // "F" custom event from running Effect
#define EVENT_SOURCE_GI 71      // "G" GI
#define EVENT_SOURCE_LIGHT \
  76                   // "L" VPX/DOF/PUP lights, mainly playfield inserts
#define EVENT_NULL 78  // "N" NULL event
#define EVENT_SOURCE_SOUND 79  // "O" sound command
#define EVENT_POLL_EVENTS 80   // "P" Poll events command, mainly read switches
#define EVENT_READ_SWITCHES \
  82  // "R" Read current state of all switches on i/o boards
#define EVENT_REFRESH_SWITCHES \
  94  // refresh direct dedicated switch inputs for a resend
#define EVENT_SOURCE_SOLENOID 83  // "S" VPX/DOF/PUP includes flashers
#define EVENT_SOURCE_SWITCH 87    // "W" VPX/DOF/PUP
#define EVENT_PING 88             // "X"
#define EVENT_PONG 89             // "Y"
#define EVENT_RESET 90            // "Z"
#define EVENT_RUN 91              // RUN
#define EVENT_RESTART 92          // soft restart without reboot
#define EVENT_NO_ERROR 98         // NO ERROR
#define EVENT_ERROR 99            // ERROR
// A firmware image is being staged. Raised so the built-in LED can say so:
// a transfer takes tens of seconds during which the board answers the bus
// normally and otherwise looks idle, which is indistinguishable from a board
// that is simply not being played.
#define EVENT_FIRMWARE_UPDATE 100  // FIRMWARE UPDATE IN PROGRESS

#define CONFIG_TOPIC_PLATFORM 102                 // "f"
#define CONFIG_TOPIC_LED_STRING 103               // "g"
#define CONFIG_TOPIC_LED_SEGMENT 104              // "h"
#define CONFIG_TOPIC_LED_EFFECT 105               // "i"
#define CONFIG_TOPIC_PWM_EFFECT 106               // "j"
// A strobed lamp matrix of high-side columns by low-side rows. Configured like
// the switch matrix: CONFIG_TOPIC_NUM_ROWS first, then a CONFIG_TOPIC_PORT /
// CONFIG_TOPIC_NUMBER pair per lamp, where the port is the zero-based position
// column * rows + row.
#define CONFIG_TOPIC_LAMP_MATRIX 107              // "k"
#define CONFIG_TOPIC_LAMPS 108                    // "l"
#define CONFIG_TOPIC_MECHS 109                    // "m"
#define CONFIG_TOPIC_PWM 112                      // "p"
#define CONFIG_TOPIC_COIN_DOOR_CLOSED_SWITCH 113  // "q"
#define CONFIG_TOPIC_GAME_ON_SOLENOID 114         // "r"
#define CONFIG_TOPIC_SWITCHES 115                 // "s"
#define CONFIG_TOPIC_TRIGGER 116                  // "t"
// A switch the host owns and asserts while the machine is tilted. While it is
// closed, fast-flip outputs are inhibited board-locally. This is the only lever
// the host has over a flipper the player is holding: fastFlipSwitch and
// stopSwitches are both config-time, and de-asserting the game-on solenoid kills
// the ball-recovery coils too.
#define CONFIG_TOPIC_TILT_SWITCH 117              // "u"
// Board-internal, never in a kFrameConfig from the host: carries a
// kAdminGiProgram from core 0, which reads the bus, to core 1, which drives the
// LEDs. Index is the GI string, key one of GI_PROGRAM_KEY_*.
#define CONFIG_TOPIC_GI_PROGRAM 118               // "v"
// Board-internal like CONFIG_TOPIC_GI_PROGRAM: carries a kAdminLampColor to
// core 1. Index is the lamp number, key one of LAMP_COLOR_KEY_*, value the
// color 0x00RRGGBB.
#define CONFIG_TOPIC_LAMP_COLOR 119               // "w"
#define CONFIG_TOPIC_SWITCH_MATRIX 120            // "x"
#define CONFIG_TOPIC_SWITCH_CHAIN 121             // "y"

#define CONFIG_TOPIC_HOLD_POWER_ACTIVATION_TIME 65  // "A"
#define CONFIG_TOPIC_DURATION 65                    // "A"
#define CONFIG_TOPIC_VALUE 65                       // "A"
#define CONFIG_TOPIC_BRIGHTNESS 66                  // "B"
#define CONFIG_TOPIC_REVERSE 66                     // "B"
#define CONFIG_TOPIC_COLOR 67                       // "C"
#define CONFIG_TOPIC_FAST_SWITCH 70                 // "F"
// Switches that cut an output the moment they close: a flipper's end-of-stroke
// contact, or the switch at the end of a motor-driven assembly's travel. The
// opposite polarity to a fast switch, which runs an output while it is closed.
#define CONFIG_TOPIC_STOP_SWITCH 68                 // "D"
#define CONFIG_TOPIC_STOP_SWITCH_2 69               // "E"
#define CONFIG_TOPIC_FREQUENCY 70                   // "F"
#define CONFIG_TOPIC_AFTER_GLOW 71                  // "G"
#define CONFIG_TOPIC_HOLD_POWER 72                  // "H"
#define CONFIG_TOPIC_LED_NUMBER 76                  // "L"
#define CONFIG_TOPIC_MIN_PULSE_TIME 77              // "M"
#define CONFIG_TOPIC_FROM 77                        // "M"
#define CONFIG_TOPIC_MIN_INTENSITY 77               // "M"
#define CONFIG_TOPIC_DEBOUNCE_TIME 77               // "M"
#define CONFIG_TOPIC_NUMBER 78                      // "N"
#define CONFIG_TOPIC_AMOUNT_LEDS 79                 // "O"
#define CONFIG_TOPIC_NUM_ROWS 79                    // "O"
#define CONFIG_TOPIC_PORT 80                        // "P"
#define CONFIG_TOPIC_SPEED 83                       // "S"
#define CONFIG_TOPIC_SOURCE 83                      // "S"
#define CONFIG_TOPIC_MAX_PULSE_TIME 84              // "T"
#define CONFIG_TOPIC_TO 84                          // "T"
#define CONFIG_TOPIC_MAX_INTENSITY 84               // "T"
#define CONFIG_TOPIC_LIGHT_UP 85                    // "U"
#define CONFIG_TOPIC_ACTIVE_LOW 86                  // "V"
#define CONFIG_TOPIC_POWER 87                       // "W"
#define CONFIG_TOPIC_NEXT_BOARD 88                  // "X"
#define CONFIG_TOPIC_TYPE 89                        // "Y"
#define CONFIG_TOPIC_EFFECT 89                      // "Y"
#define CONFIG_TOPIC_MODE 90                        // "Z"
#define CONFIG_TOPIC_PRIORITY 91                    //
#define CONFIG_TOPIC_REPEAT 92                      //
#define CONFIG_TOPIC_SWITCH_REPLY_DELAY_US 93       //
#define CONFIG_TOPIC_OPTIONS 94                     //
#define CONFIG_TOPIC_COLOR_2 95                     //
#define CONFIG_TOPIC_COLOR_3 96                     //
// A ROM-driven output that has to work with no game running: the game-on
// solenoid does not gate it. The coin door still does. Dirty Harry searches for
// its gun at boot and waits for the result, long before any game starts.
#define CONFIG_TOPIC_IGNORE_GAME_ON 97              //
// Under CONFIG_TOPIC_SWITCH_CHAIN: how many polls in a row a board answers
// "no change" before it re-reads its switches and volunteers its full state.
// 0 turns that off. A board that never receives it keeps 100.
#define CONFIG_TOPIC_SWITCH_IDLE_REFRESH 98         //
#define CONFIG_TOPIC_NULL 99                        // NULL
// Under CONFIG_TOPIC_PWM, sent before CONFIG_TOPIC_TYPE: this flipper winding
// is the board's alone. It follows its fast-flip switch whenever the host has
// turned the flippers on with EVENT_SOURCE_FLIPPER_ENABLE, and ignores the
// ROM and the game-on solenoid entirely. The coin door, tilt and stopping the
// board still cut it.
#define CONFIG_TOPIC_BOARD_FLIPPER 100              //
// Under CONFIG_TOPIC_PWM, sent before CONFIG_TOPIC_TYPE: how many milliseconds
// a solenoid or motor stays off after it was on, whoever asks for it. A ROM or
// rules request in that time waits for its end and goes on then if it still
// stands; a fast-flip switch closing in it is ignored until it opens again. A
// coil the game re-fires again and again (the eyes on Road Show) cannot
// overheat, whatever the host does. 0, or a firmware that does not know the
// key (before 0.5.12), means no cool-down.
#define CONFIG_TOPIC_COOL_DOWN_TIME 101             //
// Under CONFIG_TOPIC_SWITCH_MATRIX, IO_16_8_1's four-column matrix: how many
// microseconds each column is strobed, and how many after its strobe began the
// rows are read (IODevices/SwitchMatrixTiming.h, which also has the ranges). A
// value out of range is refused. A board that never receives them uses 250 us
// and 100 us; firmware before 0.5.13 ignores them and strobes for 160 ns.
#define CONFIG_TOPIC_STROBE_TIME 61                 //
#define CONFIG_TOPIC_READ_DELAY 62                  //

// Whether a fast-flip output stays on for as long as its switch is closed - a
// flipper - rather than firing a pulse - a sling, a jet. A flipper's power
// winding is cut by its end-of-stroke switch, a single winding drops to hold
// power, and a separate hold winding has no maximum pulse time. The host uses
// the same rule to pick the windings CONFIG_TOPIC_BOARD_FLIPPER applies to.
inline bool FastSwitchOutputHolds(uint16_t maxPulseTime,
                                  uint16_t holdPowerActivationTime,
                                  uint8_t stopSwitch1, uint8_t stopSwitch2) {
  return maxPulseTime == 0 || holdPowerActivationTime > 0 || stopSwitch1 > 0 ||
         stopSwitch2 > 0;
}

#define PWM_TYPE_SOLENOID 1  // Coil
#define PWM_TYPE_FLASHER 2   // Flasher
#define PWM_TYPE_LAMP 3      // Lamp
#define PWM_TYPE_MOTOR 4     // Motor
#define PWM_TYPE_SHAKER 5    // Shaker

// Keys under CONFIG_TOPIC_GI_PROGRAM. The colors come first; APPLY carries
// effect, color count and period (GiProgramPackHeader) and makes the program
// take effect.
#define GI_PROGRAM_KEY_APPLY 0
#define GI_PROGRAM_KEY_COLOR_1 1

// Keys under CONFIG_TOPIC_LAMP_COLOR.
#define LAMP_COLOR_KEY_SET 0         // the lamp's LEDs show the value
#define LAMP_COLOR_KEY_CONFIGURED 1  // back to their configured color

inline uint32_t GiProgramPackHeader(uint8_t effect, uint8_t colorCount,
                                    uint16_t periodMs) {
  return static_cast<uint32_t>(effect) |
         (static_cast<uint32_t>(colorCount) << 8) |
         (static_cast<uint32_t>(periodMs) << 16);
}

#define LED_TYPE_GI 1       // GI
#define LED_TYPE_FLASHER 2  // Flasher
#define LED_TYPE_LAMP 3     // Lamp
// An LED that follows three lamps, one each for its red, green and blue (an RGB
// insert of a Stern SAM), since 0.5.16. Under CONFIG_TOPIC_LAMPS like the other
// types, but CONFIG_TOPIC_NUMBER carries the three numbers (RgbLampsPack) and
// CONFIG_TOPIC_COLOR what each channel shows while its lamp is on, usually
// 0xFFFFFF. Older firmware ignores the type: the LED stays dark.
#define LED_TYPE_RGB_LAMPS 4

inline uint32_t RgbLampsPack(uint8_t red, uint8_t green, uint8_t blue) {
  return static_cast<uint32_t>(red) | (static_cast<uint32_t>(green) << 8) |
         (static_cast<uint32_t>(blue) << 16);
}

// The lamp of one channel: 0 red, 1 green, 2 blue.
inline uint8_t RgbLampsNumber(uint32_t packed, uint8_t channel) {
  return static_cast<uint8_t>(packed >> (8 * channel));
}

#define PWM_EFFECT_SINE 1
#define PWM_EFFECT_RAMP_DOWN_STOP 2
#define PWM_EFFECT_IMPULSE 3

#define SWITCH_DEBOUNCE_STANDARD 0
#define SWITCH_DEBOUNCE_FAST_FLIP 1

inline uint16_t HashNamedTriggerId(const char* name) {
  if (!name) {
    return 0;
  }

  uint32_t hash = 2166136261u;
  while (*name != '\0') {
    hash ^= static_cast<uint8_t>(*name++);
    hash *= 16777619u;
  }

  hash ^= (hash >> 16);
  const uint16_t reduced = static_cast<uint16_t>(hash & 0xFFFFu);
  return reduced == 0 ? 1 : reduced;
}

struct Event {
  uint8_t sourceId;
  uint16_t eventId;
  uint8_t value;
  // The listeners of this core get the event at once in dispatch(), not when
  // the queue is processed. Holds for this core only, see
  // MultiCoreCrossLink::popEvent().
  bool localFast;
  // A switch event a board synthesized from another board's switch frame,
  // rather than read from its own inputs. Board-internal: it never goes on
  // the wire, and the cross-core link does not carry it.
  bool fromOtherBoard = false;
  Event(uint8_t sId) {
    sourceId = sId;
    eventId = 1;
    value = 1;
    localFast = false;
  }

  Event(uint8_t sId, uint16_t eId) {
    sourceId = sId;
    eventId = eId;
    value = 1;
    localFast = false;
  }

  Event(uint8_t sId, uint16_t eId, uint8_t v) {
    sourceId = sId;
    eventId = eId;
    value = v;
    localFast = false;
  }

  Event(uint8_t sId, uint16_t eId, uint8_t v, bool lf) {
    sourceId = sId;
    eventId = eId;
    value = v;
    localFast = lf;
  }

  // Clone the event.
  Event(const Event* other) {
    sourceId = other->sourceId;
    eventId = other->eventId;
    value = other->value;
    localFast = other->localFast;
    fromOtherBoard = other->fromOtherBoard;
  }

  bool operator==(const Event& other) const {
    return this->sourceId == other.sourceId && this->eventId == other.eventId &&
           this->value == other.value;
  }

  bool operator!=(const Event& other) const { return !(*this == other); }
};

struct ConfigEvent {
  uint8_t sourceId;  // EVENT_CONFIGURATION
  uint8_t boardId;   //
  uint8_t topic;     // lamps
  uint8_t index;     // 0, index of assignment
  uint8_t key;       // ledType, assignment/brightness
  uint32_t value;    // FFFF00FF

  ConfigEvent(uint8_t b) {
    sourceId = EVENT_CONFIGURATION;
    boardId = b;
    topic = CONFIG_TOPIC_NULL;
    index = 1;
    key = 1;
    value = 1;
  }

  ConfigEvent(uint8_t b, uint8_t t, uint8_t i, uint8_t k, uint32_t v) {
    sourceId = EVENT_CONFIGURATION;
    boardId = b;
    topic = t;
    index = i;
    key = k;
    value = v;
  }

  // Clone the event.
  ConfigEvent(const ConfigEvent* other) {
    boardId = other->boardId;
    topic = other->topic;
    index = other->index;
    key = other->key;
    value = other->value;
  }
};

#endif
