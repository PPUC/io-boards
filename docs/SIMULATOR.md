# IO Board Simulator

The firmware in `src/`, built for macOS, Linux and Windows, one process per board,
with a simulated RS485 bus between the boards and the host. libppuc and
ppuc-pinmame talk to it as to real boards, through a serial port named
`sim:<socket>`.

```shell
pio run -e IO_16_8_1          # once: generates the *.pio.h headers
sim/build.sh                  # ppuc-io-sim and its board programs in sim/bin/
sim/bin/ppuc-io-sim --config <game>/io-boards.yaml --socket /tmp/ppuc-io-sim.sock
ppuc-pinmame --game <game> --serial sim:/tmp/ppuc-io-sim.sock
```

Status: stages 1 (this design) and 2 (simulator and tests) are built. Stage 3
is the "virtual machine" view in config-tool-qt.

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

Until now this path was tested only in a cabinet. The simulator runs it on a
desk and in CI. With the playfield positions that the VPX import provides, it
also gives config-tool-qt a live picture of the machine: attract mode without
a table or hardware, clickable switches, coil pulses, and findings about the
configuration before anything is wired.

It found a defect on its first day, and four more in `IO_16_8_1`'s matrix
since; all are fixed: see Known firmware defects below.

## Decisions

### 1. The real firmware, built for the host

The simulator compiles io-boards' own sources. Only the hardware layer is
replaced, by the HAL in `sim/hal/`. It does **not** re-implement board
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

Not compiled: `FirmwareUpdater.cpp`. `sim/board/FirmwareUpdaterSim.cpp`
takes a transfer in order and discards it. A commit is answered with an
`UpdateResult` and reboots the board, as on the chip three seconds later,
with the reset cause of a firmware update, into the same firmware: the
version does not change.

The HAL (`sim/hal/SimHal.cpp`):

| Hardware | In the simulator |
|---|---|
| `millis()`, `micros()` | the host's steady clock since the board process started |
| `delay()` | a sleep; `delayMicroseconds()` and `busy_wait_us()` up to 2 ms spin, as on the chip |
| `analogRead(28)` (address ladder) | the ADC value that `decodeBoardSelectorValue()` turns into the board's address |
| `analogWrite`, `digitalWrite`, `gpio_put` | reported as output state |
| `Serial1` | the board's end of the bus; a lock-free receive FIFO of the size the firmware asks for (512), so an overflow loses bytes as on the chip |
| `uart0` BUSY flag, RS485 DE pin | idle at once: a written frame has left the board |
| PIO | modelled by role, see below |
| `Adafruit_NeoPixel` | `sim/hal/Adafruit_NeoPixel.cpp`, the library's buffer and colour arithmetic; `show()` publishes the buffer |
| `pico/multicore.h`, `pico/util/queue.h` | two threads ("cores") and a real inter-core queue |
| `save_and_disable_interrupts()` | one recursive lock, which the threads running PIO handlers and timers take too |
| `add_repeating_timer_us` | a thread per timer |
| `watchdog_reboot`, `watchdog_enable`, scratch and reset registers | the board process announces the reboot and exits; the simulator starts it again with the scratch register and reset reason it left |

`test/stubs/` stays separate: the unit tests stub `EventDispatcher` itself,
which the simulator runs for real.

**PIO: two modes.** Per run or per board (`--pio all` or `--pio 1,3`):

- **FIFO mode** (default), fast, for config-tool-qt and whole games. The
  programs are not executed. The HAL recognises what a state machine is for
  from the program loaded into it (the generated `*.pio.h` of `src/`, compared
  instruction by instruction) and does that job:
  - a dedicated switch reader pushes the levels of its input pins when they
    differ from the baseline the firmware last put, raises IRQ 1 and waits for
    the next baseline, as `SwitchesPIO/*.pio` do
  - the 4-column matrix's row reader pushes the raw word `SwitchMatrix.cpp`
    decodes, on every change
  - the strobed matrix pushes one sample per strobe per millisecond, strobe
    pattern and returns as `StrobedSwitchMatrixLogic::decode()` reads them
  - the lamp matrix program takes a column word every 266 us (252 on, 14 off)
    and puts it on its pins
- **PIO mode**, slower, for testing the reader and matrix programs. The state
  machines run the real programs on a cycle-stepped PIO interpreter
  (`sim/pio/PioEngine.*`): two blocks of four state machines, 32 instruction
  slots each with jumps relocated as `pio_add_program()` does, FIFOs with
  joining, the eight IRQ flags, side-set, delays, autopush and autopull, clock
  dividers, and the pads. All nine instructions are decoded; an encoding the
  RP2040 reserves throws, and the board ends with a message saying so instead
  of passing it by. The state machines run in order of their next cycle on a
  virtual clock, delays skipped in one step; their interrupts reach the
  firmware's handlers between slices of one virtual microsecond, and a handler
  clears its flag through the `irq` register as on the chip.

In both modes the firmware's interrupt handlers, FIFO handling, debounce and
decoding run as on the chip, and both use one pin model
(`sim/pio/BoardPins.h`):

- dedicated inputs at their idle level until a switch closes
- the matrices: a selected column (driven low on an active-low 4-column
  matrix, a strobe driven high on the strobed one) reaches every row through
  a closed switch at their crossing. Without diodes (`--no-diodes all`, or
  `{"cmd":"diodes","board":1,"on":false}`) it reaches every row connected
  through closed switches at all, which is a ghost: three corners of a
  rectangle closed read the fourth as closed too
- the lamp matrix: a lamp is lit while its column and its row are both on,
  from the column words in FIFO mode and from the pads in PIO mode, reported
  the same way

The same inputs give the same switch events in either mode; a test holds them
to that.

### 2. One process per board, one simulator per game

The firmware is written for one board per chip. It has globals
(`ioBoardController`, `effectsController`, `g_diagnostics`,
`g_outputsForcedOff`), static instances (`Switches::instance`,
`SwitchMatrix::instance`, `EffectsController::effectsControllerInstance`),
and the board type is a compile-time constant (`PPUC_BOARD_TYPE`,
`ppuc::board::self()`). Two boards cannot share an address space without
changing that code.

So each board is its own process, a host build of its board type:
`ppuc-io-sim-board-IO_16_8_1`, `-IO_16x8_matrix`, `-Out_8x10`, `-Opto_16`
(`sim/board/SimBoard.cpp`). `ppuc-io-sim` (`sim/host/main.cpp`) is what the
user starts:

- It reads the `boards:` section of `io-boards.yaml`, or `--boards
  0:IO_16_8_1,1:Opto_16`: which boards exist, their address and type.
- It starts one board process per board.
- It is the bus.
- It is the state API.

Nothing outlives the one who started it:

- `ppuc-io-sim` ends, and stops its boards, when the process that started it
  is gone: a test that crashed, a tool that was killed. It looks once per
  pass of its loop (at most every 200 ms); on Linux the kernel also sends it
  SIGTERM (`PR_SET_PDEATHSIG`). `--stay` keeps it running, for a simulator
  started from a shell that goes away.
- A board process ends when its bus and control sockets close, so a
  `ppuc-io-sim` killed outright takes its boards along. Its ends of the socket
  pairs are close-on-exec: a board used to inherit the earlier boards' ends,
  kept them open, and no board ever saw EOF. A board also checks its parent
  every 100 ms.

### Windows

`sim/common/SimPlatform.h` holds what differs; the bus, the boards and the
state API are the same code. On Windows (built with MSYS2's UCRT64 GCC, the
programs end in `.exe`):

- the bus and the state API listen on AF_UNIX sockets, which Windows has
  since Windows 10 1803, so `sim:<path>` names the same thing everywhere.
  The default socket is `ppuc-io-sim.sock` in the temp folder.
- a board's socket pairs are two TCP sockets on 127.0.0.1 with Nagle off:
  Windows' AF_UNIX has no `socketpair`.
- a board is started with `CreateProcess` and inherits exactly its two
  sockets (a handle list), whose values it gets as `--bus-fd` and
  `--ctl-fd`.
- the boards run in a job object that ends them when `ppuc-io-sim` ends,
  however it ends. The parent is watched through its process handle.
- the timer resolution is raised to 1 ms: at Windows' default 15.6 ms every
  short wait of the paced bus and of a board's 1 ms tick came a frame late.
- the programs link the GCC runtime statically: ppuc ships them in `sim/`,
  below its own DLLs.

The board programs call the system only through `sim/board/SimBoardIo.cpp`,
because `windows.h` and `Arduino.h` define `INPUT`, `OUTPUT` and `boolean`
differently.

The tests in `sim/tests/` still need POSIX (fork, pipes). On Windows the
simulator is built and cross-checked, not yet run by CI; pacing there is
coarser than on macOS and Linux, since waits are a millisecond at best.
- `sim_tests` checks both: an orphaned simulator ends with its boards, and
  boards end when their bus process is killed.

`--absent 2` leaves a board of the configuration out, so libppuc's handling of
a missing board can be exercised. As on a machine, libppuc then stops the
startup unless that board is skipped (`--skip-boards`).

A board that crashes or reboots takes only itself down. A watchdog reboot or
a `kFrameReset` ends its process, and the simulator starts it again with the
reset cause the firmware recorded. Restart and reset recovery, the top open
transport problem, can be tested at the logic level.

The boards learn their configuration only from libppuc's config frames, as on
a machine; that upload is part of what is under test. Each board process
mirrors what it was told (the same config events `IOBoardController`
receives) to report its outputs with the meaning the host gave them.

### 3. Transport: a socket in libppuc, because a pty does not work

The preferred transport was a pseudo-terminal that libppuc opens like the
USB-RS485 adapter. **This does not work**, checked on macOS on 2026-12-19:

- `IOSSIOSPEED`, which libserialport uses for the non-standard 250000 baud,
  fails on a pty with `ENOTTY`.
- `TIOCMGET`, which `sp_open()` calls to read the modem lines, fails on a pty
  too. Linux pty slaves refuse it as well, so the port does not even open.

libppuc therefore has a minimal second transport (`libppuc/src/BusTransport.*`):
`RS485Comm` talks to the bus through `BusTransport`; `SerialTransport` is the
libserialport code as before, and `SocketTransport` connects to the
simulator's Unix domain socket for a port named `sim:<path>`. It works through
`serialPort` in `io-boards.yaml` and through `--serial`. ppuc-pinmame does not
change; it needs a libppuc with this transport.

**Pacing.** The simulator puts what a sender writes in one go - in practice
one frame - on the wire for its length at `ppuc::v2::kBaudRate` (40 us per
byte), and everyone else receives it when its last byte would have arrived.
The output-frame cadence, the switch chain and libppuc's timeouts behave as on
a real bus. Delivering byte by byte would be more literal, but the firmware
gives a frame only its wire time and a small slack once it has seen the
header, and a host that wakes a little late (a container, a loaded CI machine)
broke frames the real bus delivers whole. For the same reason the simulator
spins through the last 1.5 ms before a frame is due instead of sleeping; while
the bus is busy that costs about a third of a CPU core.

"Speed" in PPUC means RS485 throughput, so the simulator reports it once a
second: bytes per second from the host and from the boards, wire load, output
frames per second, and the switch chain's time. A sender that starts while
another is on the wire garbles both frames, as on RS485, and is counted as a
collision. `--no-pacing` delivers at once, for quick experiments.

### 4. Clock

The firmware runs in real time: a real host on the bus needs it, and the unit
tests in `test/` already check pulse lengths exactly. The simulator's tests
check them within a tolerance.

The PIO interpreter has a virtual clock of its own. In the simulator it gets
about a millisecond of it per real millisecond, but at most 40000 state
machine cycles; a program that would need more (an undivided reader at
200 MHz) runs slower than real time, which none of them notices, since they
poll. The PIO tests (`sim/tests/pio_tests.cpp`) drive the interpreter
directly, cycle by cycle, without any real time.

### 5. State API

`ppuc-io-sim` listens on `<socket>.state`. The protocol is one JSON object
per line in both directions, small enough for config-tool-qt's
`QLocalSocket` and for a test.

To the simulator:

| Command | |
|---|---|
| `{"cmd":"subscribe"}` | receive events; every board sends a snapshot of its state |
| `{"cmd":"snapshot"}` | the snapshot again |
| `{"cmd":"switch","number":23,"closed":true}` | close or open a switch by its logical number |
| `{"cmd":"switch","number":23,"pulseMs":80}` | close it for that long |
| `{"cmd":"pin","board":0,"pin":5,"high":false}` | drive an input that nothing configured |
| `{"cmd":"diodes","board":1,"on":false}` | the board's switch matrix without diodes |
| `{"cmd":"reset","board":2}` | the board's RUN pin |
| `{"cmd":"power","board":2,"on":false}` | switch a board off or on |
| `{"cmd":"frames","on":true}` | also receive every frame on the wire (`frame` events, below); `false` ends it |
| `{"cmd":"quit"}` | end the simulator and its boards |

A switch is routed to the board that was told about it. A switch no board
serves is reported (`switchNotWired`), not dropped.

From the simulator, every event with `seq` (its place in the order the
simulator saw them, to link a switch to the outputs that followed), `t`
(seconds since start, microseconds resolution) and, where it belongs to one,
`board`:

| Event | |
|---|---|
| `boardState` | `type`, `state` (`running`, `off`, `crashed`), `lastStart` (`power-on`, `run-pin`, `watchdog`) |
| `board` | a board process started: address, type, firmware version, `pio` (`fifo` or `interpreter`), `diodes` |
| `wiring` | what the board was configured with: its switch numbers, its outputs (`pin`, `number`, `role`, `power`, `minPulseTime`, `maxPulseTime`, `holdPower`, `fastSwitch`), its lamps |
| `config` | every config tuple it accepted for itself (`topic`, `index`, `key`, `value`) |
| `switch` | a switch the simulator was told to close or open, before the board sees it: `number`, `closed`, and its input `pin` or matrix `position` |
| `pin` | an output changed: `pin`, `value` of `range`, and `role` and `number` when configured; `onMs`, the measured pulse length, when it goes off |
| `leds` | a WS2812 string changed: `pin`, `count`, `pixels` as `{"index":"rrggbb"}` (8 digits with white); at most 50 times a second, the whole string after a subscribe |
| `lamp` | a lamp of an `Out_8x10` lamp matrix, `number` and `on`. The number is the board's: for a lamp above 255 the one libppuc gave it on the bus |
| `bus` | once a second: `hostBytesPerSec`, `boardBytesPerSec`, `wireLoad`, `outputFramesPerSec`, `chainUs`, `chainUsMax`, `collisions` |
| `host` | the host connected to the bus or left it |
| `frame` | only after `{"cmd":"frames","on":true}`: a frame crossed the wire, see below |
| `framesDropped` | `count`: frame events this reader missed because it was behind, told before the next one it gets |
| `finding` | see below |

Frames on the wire, as a logic analyser's RS485 decoder shows them. The
simulator cuts what each sender put on the wire into frames by
`PPUCProtocolV2.h`'s framing. Output and switch frames are as long as the
host's last setup frame says, as on the boards. Each `frame` event has:

- `board`: the sender; absent for the host.
- `start`: when its first byte started on the wire, in seconds like `t`.
- `us`: how long it took on the wire, 40 µs a byte at 250000 baud.
- `len` and `hex`: its bytes.
- `type`: `output`, `switches`, `noChange`, `heartbeat`, `error`, `setup`,
  `mapping`, `reset`, `config`, `configAck`, `restart`, `trigger`,
  `refresh` or `admin`.
  - `collision`: a chunk garbled by two senders at once. Nobody can frame it.
  - `noise`: bytes that are no frame, or a frame cut short by a pause.
- `crc`: whether its CRC is right; `collision` true for a garbled chunk.
- For a whole frame, its header: `next` (the board the switch token goes to,
  -1 for none), `fseq` (its sequence number), `epoch` and `flags`.
- `info`, when the CRC is right: what it says in a few words, such as the set
  coil and lamp bits and GI levels of an output frame (bit positions, not
  device numbers: the mapping frames say which number a bit is), the closed
  switch bits of a switch frame, a config tuple or an admin command.

About 1500 frames a second at the 4 ms cadence with a few boards: ask for them
only when they are shown.

**The bus never waits for a reader.** Events go out through a buffer per
client, written when the client can take them. A client more than 256 KiB
behind gets no frame events until it has caught up, then a `framesDropped`
event with how many it missed. Before, a slow reader (a busy GUI) stalled the
simulator while it wrote a frame event, and with it the bus: board replies came
late, libppuc's switch chain timed out, and the bench measured output frames
1.5 ms to seconds apart instead of its steady cadence. A client 16 MiB behind on
ordinary events is disconnected.

Findings the simulator can see by itself:

- `configRefused`: a board refused a configuration, with the tuple it
  refused (a coil on a pin the board does not have, two outputs on one PWM
  channel, ...)
- `frameDamaged`: a board received a frame with a bad CRC (`crcFailures`, its
  count since the board started). The firmware raises `EVENT_ERROR` for it as
  for a refused setting; on the shared bus every board hears the same damaged
  frame, so all of them report it at once. In the simulator that is a
  collision (`collisions` in the `bus` line): a sender started while another
  was still on the wire, for example a board answering late on a busy computer
- `outputStaysOn`: a coil, motor or flasher still at full power after a
  second. That is either nothing bounding it or the host holding it; a hold
  winding or a held flipper is fine, which the reader has to decide from the
  configuration
- `switchNotWired`: a switch was pressed that no board serves
- `boardError`: a running board raised `EVENT_ERROR`, a resource it could not
  claim, such as PIO program space for a reader (with the last config tuple,
  for orientation only)
- `uartOverflow`: bytes lost in a board's full receive FIFO
- `boardCrashed`: a board process ended without a reboot

A shared-library API was considered and rejected: the boards are separate
processes anyway, and a socket keeps config-tool-qt free of any io-boards
build dependency.

### 6. Build

PlatformIO, like the firmware, so the library pins in `platformio.ini` stay
the only ones:

- `[env:sim_IO_16_8_1]` and the other three build the board programs from
  `src/` plus `sim/hal/` and `sim/board/`. `lib_ignore` drops the RP2040-only
  `Adafruit NeoPixel`.
- `[env:sim]` builds `ppuc-io-sim` from `sim/host/`.
- `[env:sim_tests]` builds the simulator's tests (`sim/tests/sim_tests.cpp`),
  `[env:pio_tests]` the PIO tests (`sim/tests/pio_tests.cpp`).
- `sim/pioasm.py` generates missing `*.pio.h` headers with the RP2040
  toolchain's pioasm when it is installed; otherwise one firmware build has to
  run first.
- `sim/build.sh [dir]` builds all five programs into `sim/bin/` (or `dir`).

ppuc's `build.sh`, which already builds the firmware of the pinned io-boards
into `ppuc/firmware/`, is to build the simulator the same way into
`ppuc/sim/`; config-tool-qt then finds `ppuc-io-sim` beside ppuc-pinmame, as it
finds `ppuc-scoreboard-preview`.

### 7. Tests

- **io-boards** (`sim/tests/sim_tests.cpp`, in CI after the `IO_16_8_1`
  build): a small host written against `PPUCProtocolV2.h` drives simulated
  boards. No libppuc, no ROM. It checks the config acks and a refused pin,
  the decoded frames on the wire (a config frame, its ack, a damaged frame,
  an output frame), a switch reaching the host, debounce swallowing a glitch, `maxPulseTime`
  ending a held coil, `minPulseTime` outlasting a short request, a sling's
  kick and cool-down, a lamp on a single output going on and off, the watchdog, a reset frame rebooting a board, two
  boards sharing the switch chain at 250 output frames a second; and the
  strobed matrix in both modes - every position arriving as itself exactly
  once, with `activeLow` set or not, a ghost without diodes, FIFO and PIO mode hearing the
  same events for the same presses; and `IO_16_8_1`'s four-column matrix the
  same way, with 8 and 4 rows, active-low and active-high. CI runs the whole suite a second time
  with every board in PIO mode (`PPUC_SIM_ARGS="--pio all"`).
- **io-boards PIO tests** (`sim/tests/pio_tests.cpp`, in CI after the
  `IO_16_8_1` build): every program on the interpreter, configured as the
  firmware configures it, on a virtual clock. The dedicated readers report
  each change once and nothing while the inputs are still; `IO_16_8_1`'s
  reader pulses GPIO 15-18 low 2, high 6, low 2 cycles before every read,
  reads 3 cycles after releasing them, and resets at least every 5 us;
  `Opto_16`'s never drives a pin. The strobed matrix strobes GPIO 19-24 and
  26-27 in that order, one at a time, every sample tagged, and every position
  decoded by `StrobedSwitchMatrixLogic` as itself; three
  corners without diodes read the fourth. `IO_16_8_1`'s matrix programs fit
  one block together, strobe GPIO 15-18 in turn, one at a time, and report
  every position once at its place, with 4 and 8 rows in both polarities,
  ghost included; the 4- and 8-input readers beside it report each change
  once with the rows above them pulled up. The lamp matrix lights only the
  crossings of lit lamps, 252 us of every 266 us slot, with everything off
  between columns and when unfed. These replaced
  `tools/simulate-switch-readers.py`: its checks are there, cycle for cycle,
  and its pin model held the pins above a reader's inputs low, which hid the
  second defect below.
- **libppuc** (`tests/test_simulator.cpp`, run when `PPUC_IO_SIM` names a
  folder with the simulator): `PPUC::Connect()` with a two-board YAML, the
  coil bound, a sling fired from a switch on the other board, a switch
  reaching `GetNextSwitchState()`, an unwired switch reported, a missing board
  stopping the startup and becoming virtual when skipped.
- **ppuc**: ppuc-pinmame with a Lua (script engine) game, no ROM, against the
  simulator.

The tests that start the simulator live in the layer that drives it. io-boards
CI does not fetch libppuc: a layer above it, and STACK.md keeps libppuc's own
CI from fetching anything for the same reason.

## Known firmware defects

Found with the simulator. None is open.

Fixed:

- **A lamp on a single output never went off** (found and fixed 2026-12-24),
  on `IO_16_8_1` and `IO_16x8_matrix`. `PwmDevices` switched it off only if it
  had noted when the lamp went on, which it does for coils alone. The lamp
  stayed on until game-on dropped or the coin door opened. It also stayed dark
  while game-on was off, so a start button had no light in attract mode; since
  0.5.18 only the coin door and stopping the board gate a lamp.
- **IO_16x8_matrix went blind after the watchdog** (found and fixed
  2026-12-23). The watchdog drives the strobes low as plain GPIO, and the scan
  did not take them back: every switch read open until the next refresh, or for
  good with the refresh off.
- **A held matrix switch restarted its effect every 0.4 s** (found and fixed
  2026-12-23), on `IO_16x8_matrix` and `IO_16_8_1`. The refresh raised an event
  for every matrix switch, changed or not.
- **IO_16_8_1's four-column matrix never reported** (found 2026-12-19, fixed
  2026-12-20). Four defects stood behind one another; `IO_16_8_1` has not run
  a matrix on hardware yet.
  - The columns and the rows program must share one PIO block, which has 32
    instruction slots, and needed 36 (active-low) or 33 (active-high). The
    claim failed and `startReader()` raised `EVENT_ERROR`. The columns program
    now strobes with `set pins` (5 instructions), the rows programs read and
    compare in 21: 26 in all.
  - The columns program drove no column: `startReader()` set only `in_pins`,
    so `out pins, 4` wrote OUT_BASE 0. It now sets the SET pins to GPIO 15-18
    and releases them before they become outputs.
  - The active-high rows programs waited for a column to go *low*
    (`wait 0 pin`), which in active-high is every column but the strobed one.
    They wait for `1` now.
  - The 4-input reader beside an 8-row matrix read eight pins (`in pins, 8`)
    against a baseline masked to four. With the matrix rows above its inputs
    pulled up no read matched: an interrupt per sample. It reads four.

  The rows were read 16 cycles (80 ns) into a 32-cycle strobe at the 200 MHz
  system clock. Measured on a real board after the fix, the 160 ns strobe was
  far too short; since 0.5.13 both state machines run divided down to a 250 us
  strobe read after 100 us, or what the board's `strobeTime` and `readDelay`
  say (`SwitchMatrixTiming.h`), and `pio_tests` checks both in cycles. `pio_tests` checks every
  position, both polarities, both row counts, the strobe order and ghosting;
  `sim_tests` every position on the whole board in both modes, and that the
  two modes agree.
- **The watchdog's "3 s without a poll" never fired** (found and fixed
  2026-12-19). `EventDispatcher::running` was never set, so `getLastPoll()`
  always returned `millis()`. Only a stalled main loop cut the outputs; a host
  that stopped polling while it left a lamp, a flasher without `maxPulseTime`
  or a hold winding on kept them on. The measurement now lives in
  `src/EventDispatcher/HostPollWatch.h`: it starts with an accepted setup
  frame, every output or switch refresh frame of the session counts as a poll
  whether or not it hands the board the token, and a restart or reset frame
  ends it. `TestWatchdogCutsOutputsWhenTheHostGoesQuiet` requires the cut, and
  `test/test_host_poll_watch` covers the rules.

## Boundaries

The simulator models what the board's code does. It does **not** model:

- electrical effects: EMI, voltage drop, cable length, coil inductance,
  ground bounce
- real bus timing under load. Pacing gives the byte time at 250000 baud,
  not the ADM3483's turnaround, the USB adapter's latency, or the delay of a
  Raspberry Pi UART (see ppuc `docs/RS485_HOST_ADAPTERS.md`,
  `docs/BUS_MEASUREMENT.md`)
- in PIO mode, electrical effects at the pins: line settling, the time a
  return takes after a strobe, the latching of `IO_16_8_1`'s inputs 13-16.
  A line is driven or pulled, a switch closed or open. In FIFO mode the PIO
  programs do not run at all
- the WS2812 wire timing and the RP2040's PWM slices
- the two cores' real speed: they are two threads on a fast machine, so a
  board that is too slow on the chip is not too slow here
- a ball. Coils move nothing and no switch closes by itself. ppuc's
  `--bench` ball model could later answer the simulator's coils.
- firmware updates over the bus: taken and discarded

A passing simulator test is therefore necessary, not sufficient. Timing
changes still need a measurement on hardware, as AGENTS.md demands.

## Pin chain

1. **io-boards**: `sim/`, the HAL, the PlatformIO environments, the tests,
   CI.
2. **libppuc**: `BusTransport` with `SocketTransport` (`sim:` ports) and the
   tests against the simulator. Its tests need the simulator of an io-boards
   that has it; `IO_BOARDS_SHA` → the io-boards commit of step 1.
3. **ppuc**: package `ppuc/sim/`, the Lua smoke test. Needs `LIBPPUC_SHA` →
   the libppuc commit of step 2.
4. **config-tool-qt**: the virtual machine. It needs a ppuc package that
   contains `ppuc-io-sim` and a libppuc with the `sim:` transport.

Pins are bumped only on request; the commits name the bump they would need.
