# IO Board Simulator

Status: **design, not built yet.** Stage 1 of three. Stage 2 builds the
simulator and its tests, stage 3 the "virtual machine" view in config-tool-qt.

## Why

Three things already run a PPUC game without a machine, and none of them
exercises the boards:

- **VPX with the PPUC plugin** plays the game and its attract mode, but its
  outputs go to the table, not through libppuc and the bus.
- **`sim.lua`** runs the Lua rules against scripted switches.
- **libppuc's virtual boards** synthesize switch replies for a board that did
  not answer. They drive nothing and check nothing.

What none of them covers is the path between libppuc and the firmware:

- the configuration upload, and whether a board accepts it
- the protocol and its throughput
- the pulse envelopes the board enforces (`minPulseTime`, `maxPulseTime`,
  cool-down, kicks)
- PWM hold power
- fast flip, stop switches, board flippers, game-on and coin-door gates
- debounce
- LED strings and their WS2812FX effects
- the pin mapping

Today this path is only tested in a cabinet. The simulator runs it on a desk
and in CI. With the playfield positions that the VPX import now provides, it
also gives config-tool-qt a live picture of the machine: attract mode without
a table or hardware, clickable switches, coil pulses, and findings about the
configuration before anything is wired.

## Decisions

### 1. The real firmware, built for the host

The simulator compiles io-boards' own sources for macOS and Linux. Only the
hardware layer is replaced by stubs. It does **not** re-implement board
behaviour, because a second implementation would drift from the first.

Compiled unchanged:

- `main.cpp`, with `setup()`, `loop()`, `setup1()`, `loop1()` and the
  `watchdog()` callback
- `IOBoardController` (config topics, board identity)
- `EventDispatcher` (v2 parser and emitter, mapping, token chain, epoch,
  admin frames, diagnostics), `MappingProgress`, `SessionGate`
- `IODevices/Switches`, `SwitchMatrix`, `StrobedSwitchMatrix`, `LampMatrix`,
  with their debounce and decoding logic
- `IODevices/PwmDevices`, which holds every pulse, hold, fast-flip and gate
  rule
- `EffectsController`, `EffectDevices/*`, `Effects/*`, and the pinned
  WS2812FX and WavePWM libraries

Replaced by the HAL in `sim/hal/`, which grows out of `test/stubs/` (that
folder is moved, not copied):

| Hardware | Stub |
|---|---|
| `millis()`, `micros()`, `delay()` | the simulator's clock (see Clock below) |
| `analogRead(28)` (address ladder) | the ADC value that decodes to the configured DIP address |
| `analogWrite`, `digitalWrite`, `gpio_put` | recorded per pin and reported as output state |
| `Serial1` (`HardwareSerial`) | the board's end of the simulated bus |
| `uart0` BUSY flag, RS485 DE pin | idle once the board's bytes are on the simulated bus |
| PIO (`pio_sm_get`, FIFOs, IRQ) | the simulator pushes the words the PIO programs would push, and calls the reader's interrupt handler |
| `Adafruit_NeoPixel` | a pixel buffer per string; `show()` publishes it |
| `pico/multicore.h`, `pico/util/queue.h` | two threads, a locked queue |
| `add_repeating_timer_us` | a timer thread that calls `watchdog()` |
| `watchdog_reboot`, `watchdog_enable`, scratch registers | the board process exits with its reset cause, and the simulator starts it again with that cause |
| `PicoOTA`, `LittleFS` | firmware update accepted and discarded (see Boundaries) |

The PIO stubs sit at the FIFO, not at the switch level. The reader's
interrupt handler, `closedFromRaw()`, and the whole debounce path in
`Switches::handleSwitchChanges()` run as on the board. The same holds for the
matrix readers: the simulator builds the words with the inverse of
`StrobedSwitchMatrixLogic.h` and the 4-column decoder. The PIO programs
themselves are not emulated. `tools/simulate-switch-readers.py` already covers
them.

### 2. One process per board, one simulator per game

The firmware is written for one board per chip. It has globals
(`ioBoardController`, `effectsController`, `g_diagnostics`,
`g_outputsForcedOff`) and static instances (`Switches::instance`,
`SwitchMatrix::instance`, `EffectsController::effectsControllerInstance`).
The board type is a compile-time constant (`PPUC_BOARD_TYPE`,
`ppuc::board::self()`). Two boards cannot share an address space without
changing that code.

So the simulator runs **one child process per board**. Each child is a host
build of one board type: `ppuc-io-sim-board-IO_16_8_1`, `-IO_16x8_matrix`,
`-Out_8x10`, `-Opto_16`. One parent process, `ppuc-io-sim`, is what the user
starts:

- It reads the game's `io-boards.yaml`, `boards:` section only: which boards
  exist, their `type`, and their address.
- It starts one child per board, with that address on the ADC stub.
- It is the bus. Every byte the host sends goes to every child, and every
  byte a child sends goes to the host and to the other children, as on RS485.
  Bus order is whatever the token chain makes of it, the same as in a cabinet.
- It is the state API for config-tool-qt and the tests.

`--boards 0,2` starts only some of them. The others stay absent, so libppuc's
virtual-board path gets exercised too. `--absent 1` does the same from the
other direction.

This also mirrors reality: a board that crashes or reboots takes only itself
down. A watchdog reboot or a `kFrameReset` ends the child, and the parent
starts it again. Restart and reset recovery, the top open transport problem,
can then be tested at the logic level.

Why the parent reads only `boards:` from the YAML: the boards learn
everything else from libppuc's config frames. That upload is part of what is
under test, so the simulator must not know the configuration any other way.
The output state does carry the meaning the board was configured with (see
State API), taken from the config frames the board received.

### 3. Transport: a socket in libppuc, because a pty does not work

The preferred transport was a pseudo-terminal that libppuc opens like the
USB-RS485 adapter. **This does not work on macOS**, checked on 2026-12-19:

- `IOSSIOSPEED`, which libserialport uses for the non-standard 250000 baud,
  fails on a pty with `ENOTTY`.
- `TIOCMGET`, which `sp_open()` calls to read the modem lines, fails on a pty
  too. Linux pty slaves refuse it as well, so the port does not even open.

libppuc therefore gets a minimal second transport. Everything else stays as
it is:

- `RS485Comm` talks to the bus through a small `BusTransport` interface with
  the operations it uses today: open, blocking read with timeout, blocking
  write, bytes waiting, drain, flush input, close.
- `SerialTransport` is today's libserialport code moved behind it, unchanged.
- `SocketTransport` connects to a Unix domain socket.
- A serial port named `sim:<path>` selects it, for example
  `sim:/tmp/ppuc-io-sim.sock`. It works through `serialPort` in
  `io-boards.yaml` and through `--serial`.

ppuc-pinmame does not change at all. It only needs a libppuc with this
transport, so this needs a `LIBPPUC_SHA` bump (see Pin chain).

**Wire pacing.** The simulator delivers bytes at `ppuc::v2::kBaudRate`
(250000 baud, 40 µs per byte), in both directions. That way the output-frame
cadence, the switch-reply windows and libppuc's timeouts behave as on a real
bus. "Speed" in PPUC means RS485 throughput, so the simulator reports it:
bytes per second, output frames per second, and switch-chain time per cycle.
`--no-pacing` turns pacing off for fast tests. Two boards sending at the same
time garble each other's bytes on the simulated bus too. That is reported as a
collision, which on a real bus only shows as a CRC error.

### 4. Clock

- **Real time** is the default, needed whenever a real host (libppuc,
  ppuc-pinmame) is on the bus.
- **Stepped time** is for io-boards' own tests: the test advances the clock,
  and every child follows. Pulse lengths can then be checked exactly, as the
  existing `test/` suites already do for `PwmDevices` alone.

### 5. State API

The parent listens on a second Unix domain socket (`<bus socket>.state`).
The protocol is one JSON object per line, in both directions. It is small
enough for config-tool-qt's `QLocalSocket` and for a Python or C++ test.

From the simulator, after `{"cmd":"subscribe"}`:

```json
{"t":1234.567,"ev":"board","board":0,"type":"IO_16_8_1","state":"running","fw":"0.5.12","lastStart":"power-on"}
{"t":1234.570,"ev":"pin","board":0,"pin":19,"level":255,"role":"solenoid","number":12}
{"t":1234.600,"ev":"pin","board":0,"pin":19,"level":0,"role":"solenoid","number":12,"onMs":30}
{"t":1234.610,"ev":"leds","board":1,"pin":29,"pixels":{"4":"ff8000","5":"ff8000"}}
{"t":1234.620,"ev":"lamp","board":3,"number":27,"on":true}
{"t":1234.700,"ev":"config","board":0,"topic":"pwm","index":3,"key":"maxPulseTime","value":40}
{"t":1235.000,"ev":"bus","bytesPerSec":21800,"outputFramesPerSec":249,"chainUs":1450,"collisions":0}
{"t":1235.000,"ev":"finding","board":0,"kind":"outputStaysOn","pin":20,"number":7,"ms":2000}
```

- `pin`: every change of an output pin, with its PWM level (0-255). It
  carries the role and logical number the board was configured with, and
  `onMs`, the measured pulse length, when the output goes off.
- `leds`: the changed pixels of a WS2812 string, at most 50 times a second.
  A snapshot of the whole string follows a subscribe.
- `lamp`: matrix lamps of an `Out_8x10`, decoded from the column words.
- `config`: what each board received and acknowledged, so the tool can
  compare it with the project.
- `bus`: throughput once a second.
- `finding`: what the simulator itself can see, for example a pin that stays
  energised longer than any configured bound would allow, a config frame the
  board refused, or a bus collision.

To the simulator:

```json
{"cmd":"switch","board":0,"number":23,"closed":true}
{"cmd":"switch","board":0,"number":23,"pulseMs":80}
{"cmd":"snapshot"}
{"cmd":"reset","board":2}
{"cmd":"power","board":2,"on":false}
```

A switch is addressed by its logical number. The parent turns it into the
pin level or matrix position from the board's received configuration, so a
switch that no board was told about is reported as a finding and not silently
dropped. `"pin"` instead of `"number"` drives an input that nothing
configured. `reset` and `power` simulate a reboot or a board that is not
there.

A shared-library API was considered and rejected: the boards are separate
processes anyway, and a socket keeps config-tool-qt free of any io-boards
build dependency.

### 6. Build

The simulator is built with PlatformIO, like the firmware, so the library
pins in `platformio.ini` stay the only ones:

- `[env:sim_IO_16_8_1]` and so on, `platform = native`, build the board
  children from `src/` plus `sim/hal/`. `lib_ignore` drops the RP2040-only
  `Adafruit_NeoPixel`, whose API `sim/hal/` provides.
- `[env:sim]` builds the parent `ppuc-io-sim` from `sim/host/`.
- `[env:native]` keeps running the existing unit tests, against `sim/hal/`.

`ppuc`'s `build.sh` already builds the firmware of the pinned io-boards when
`pio` is installed. It builds the simulator the same way and packages it into
`ppuc/sim/`, next to `ppuc/firmware/`. config-tool-qt finds `ppuc-io-sim`
beside ppuc-pinmame, as it already finds `ppuc-scoreboard-preview` and
`ppuc-video-play`.

### 7. Tests

- **io-boards CI**, no ROM and no libppuc: `sim/tests/` starts the simulator
  in stepped time and drives it with a small host written against
  `PPUCProtocolV2.h`: restart, config frames, setup, mapping, output frames,
  token chain. It checks config acks, pulse envelopes, fast flip across
  boards, debounce, an LED effect, the watchdog safe-off, a board reboot in
  the middle of a session, and the throughput figures.
- **libppuc CI**: `PPUC::Connect()` against the simulator of the pinned
  io-boards, with fixture YAMLs. It checks that the uploaded configuration
  produces the expected outputs and switches, including a virtual board.
- **Smoke test in ppuc**: ppuc-pinmame with a Lua (script engine) game from a
  game repository, no ROM, against the simulator. It starts the game, presses
  the start button and a playfield switch, and expects a coil pulse and lit
  lamps.

The task as given asked for "upload a config through libppuc" in io-boards
CI. That would make io-boards CI fetch libppuc, a layer above it. STACK.md
keeps libppuc's CI from fetching anything for the same reason, so the
libppuc-based tests are placed in libppuc. **This needs the user's
confirmation.**

## The virtual machine in config-tool-qt (stage 3, outline)

- The playfield page draws the simulated state on the playfield picture at
  the positions it already has: lamps, LEDs and GI light in their colours,
  coils and flashers flash for their pulse length.
- Clicking a switch marker pulses it. Shift-click or right-click holds it.
- **Run** gets a third connection besides "Boards" and "Bench": "Virtual
  machine". It starts `ppuc-io-sim` for the variant's `io-boards.yaml`, then
  ppuc-pinmame with `--serial sim:<socket>`. A ROM variant runs the ROM's
  attract mode, with the ROM from the variant's resolved ROM asset. A Lua
  variant runs without one.
- Runtime findings go to the Issues list:
  - an output that no board serves
  - a coil without `maxPulseTime` that stays on
  - a switch the game expects that is not wired
  - a fast-flip configuration on the wrong board
- A virtual bench test runs the same switch and coil tests as on the
  machine (`--switch-test`, `--coil-test`) against the simulator.

The handbook (en/de), CHANGELOG, translations and tests follow
config-tool-qt's AGENTS.md.

## Boundaries

The simulator models what the board's code does. It does **not** model:

- electrical effects: EMI, voltage drop, cable length, coil inductance,
  ground bounce
- real bus timing under load. Pacing gives the byte time at 250000 baud,
  not the ADM3483's turnaround, the USB adapter's latency, or the delay of a
  Raspberry Pi UART (see ppuc `docs/RS485_HOST_ADAPTERS.md`,
  `docs/BUS_MEASUREMENT.md`)
- the PIO programs and their pin timing (`tools/simulate-switch-readers.py`
  does that), the WS2812 wire timing, and the RP2040's PWM slices
- the two cores' real concurrency and their timing: core 0 and core 1 are two
  threads on a fast machine, so a board that is too slow on the chip is not
  too slow here. The longest main-loop pass is reported, but it is not the
  chip's figure.
- the 512-byte UART receive FIFO overflowing
- a ball. Coils move nothing and no switch closes by itself. ppuc's
  `--bench` ball model could later answer the simulator's coils.
- firmware updates over the bus: accepted, acknowledged, and discarded

A passing simulator test is therefore necessary, not sufficient. Timing
changes still need a measurement on hardware, as AGENTS.md demands.

## Pin chain

The parts land in this order, and each step needs the pin bump below it:

1. **io-boards**: `sim/`, the HAL, the PlatformIO envs, `sim/tests/`, CI.
2. **libppuc**: `BusTransport` with `SocketTransport` (`sim:` ports), tests
   against the simulator. They need `IO_BOARDS_SHA` → the io-boards commit of
   step 1.
3. **ppuc**: package `ppuc/sim/`, the Lua smoke test. Needs `LIBPPUC_SHA` →
   the libppuc commit of step 2.
4. **config-tool-qt**: the virtual machine. It needs a ppuc package that
   contains `ppuc-io-sim` and a libppuc with the `sim:` transport.

Pins are bumped only on request; the commits name the bump they would need.
