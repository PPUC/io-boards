// The PIO programs of src/IODevices, as pioasm assembled them, on the PIO
// interpreter of the board simulator (sim/pio/, docs/SIMULATOR.md), with a
// virtual clock: deterministic, cycle by cycle, no real time.
//
//   pio run -e IO_16_8_1                 # generates the *.pio.h headers
//   pio run -e pio_tests && .pio/build/pio_tests/program
//
// Each state machine is configured the way the firmware configures it (the
// startReader() of Switches and StrobedSwitchMatrix, LampMatrix's start),
// and the CPU's side is modelled as those classes behave. The firmware path
// beyond the FIFO - interrupt handler, decoding, debounce, the switch event -
// runs in the simulator's own tests in PIO mode (sim/tests/sim_tests.cpp).
//
// This replaces tools/simulate-switch-readers.py: the dedicated readers'
// checks are here, cycle for cycle the same.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "BoardPins.h"
#include "IODevices/LampMatrixLogic.h"
#include "IODevices/LampMatrixPIO/LampMatrix.pio.h"
#include "IODevices/StrobedSwitchMatrixLogic.h"
#include "IODevices/SwitchMatrixPIO/ActiveHigh4Columns.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveHigh4Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveHigh8Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveLow4Columns.pio.h"
#include "IODevices/SwitchMatrixTiming.h"
#include "IODevices/SwitchMatrixPIO/ActiveLow4Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveLow8Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/StrobedMatrix8x16.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow16Switches.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow4Switches.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow8Switches.pio.h"
#include "IODevices/SwitchesPIO/Plain16Switches.pio.h"
#include "PPUCBoardTypes.h"
#include "PioEngine.h"
#include "hardware/pio.h"

namespace {

int g_failures = 0;
int g_checks = 0;

void Check(bool ok, const std::string& message) {
  g_checks++;
  printf("  %s %s\n", ok ? "ok  " : "FAIL", message.c_str());
  if (!ok) g_failures++;
}

constexpr double kSysHz = 200e6;  // SYS_CLK_MHZ in main.cpp
constexpr double kMs = kSysHz / 1000;
constexpr uint8_t kSwitchesBase = 3;  // SWITCHES_BASE_PIN
constexpr double kCpuLatency = 400;   // cycles from a push to the CPU's reply

std::string Hex(uint32_t v) {
  char b[16];
  snprintf(b, sizeof(b), "0x%x", v);
  return b;
}

std::string HexList(const std::vector<uint32_t>& v) {
  std::string s = "[";
  for (size_t i = 0; i < v.size(); i++) s += (i ? " " : "") + Hex(v[i]);
  return s + "]";
}

// --- dedicated switch readers
// ---------------------------------------------------

struct Step {
  double at;        // system clock cycle
  uint32_t closed;  // closed inputs from SWITCHES_BASE_PIN up
};

struct ReaderRun {
  std::vector<uint32_t> reports;  // closed masks, as pushed
  std::vector<double> reads;
  std::vector<double> releases;  // GPIO 15-18 back to input
  struct Pulse {
    double driven, high, low, released;
  };
  std::vector<Pulse> pulses;
  bool drovePins = false;
};

// Runs a reader the way Switches::startReader() sets it up, against inputs
// that change at the given cycles, with the CPU answering each report as
// Switches::handleSwitchChanges() does: the word back, masked to the reader.
ReaderRun RunReader(const ppuc::board::Profile& profile,
                    const pio_program& program, pio_sm_config (*defaults)(uint),
                    uint8_t inputs, bool resetStateful,
                    const std::vector<Step>& steps, double cycles,
                    bool upperPinsLow = false) {
  ReaderRun run;
  pio::Chip chip;
  pio::BoardPins pins(profile);
  chip.model = &pins;
  for (uint8_t i = 0; i < 16; i++)
    chip.block[0].pinsOwned |= 1u << (kSwitchesBase + i);
  chip.block[0].Load(program.instructions, program.length, 0);
  pio_sm_config c = defaults(0);
  sm_config_set_in_pins(&c, kSwitchesBase);
  if (resetStateful) sm_config_set_set_pins(&c, 15, 4);
  sm_config_set_in_shift(&c, false, false, 0);
  chip.block[0].Init(0, 0, c);
  chip.block[0].SetEnabled(0, true);

  const uint32_t stateful = 0xFu << 15;
  ReaderRun::Pulse pulse = {-1, -1, -1, -1};
  bool wasDriven = false, wasHigh = false;
  chip.onOutputs = [&](uint32_t values, uint32_t driven) {
    if (driven) run.drovePins = true;
    const bool d = (driven & stateful) == stateful;
    const bool h = (values & stateful) == stateful;
    if (d && !wasDriven) pulse = {chip.now, -1, -1, -1};
    if (d && h && !wasHigh) pulse.high = chip.now;
    if (d && !h && wasHigh) pulse.low = chip.now;
    if (!d && wasDriven) {
      pulse.released = chip.now;
      run.releases.push_back(chip.now);
      run.pulses.push_back(pulse);
    }
    wasDriven = d;
    wasHigh = h;
  };
  chip.onPinRead = [&](double at) { run.reads.push_back(at); };

  const uint32_t mask = (1u << inputs) - 1u;
  size_t next = 0;
  double replyAt = -1;
  pio::StateMachine& sm = chip.block[0].sm[0];
  while (chip.now < cycles) {
    while (next < steps.size() && steps[next].at <= chip.now) {
      for (uint8_t i = 0; i < 16; i++) {
        const bool closed = (steps[next].closed >> i) & 1u;
        bool level = profile.inputsActiveHigh ? closed : !closed;
        if (upperPinsLow && i >= inputs) level = false;
        pins.SetInput(kSwitchesBase + i, level);
      }
      next++;
    }
    if (!sm.rx.empty() && replyAt < 0) replyAt = chip.now + kCpuLatency;
    if (replyAt >= 0 && chip.now >= replyAt) {
      const uint32_t raw = sm.rx.front();
      sm.rx.pop_front();
      run.reports.push_back((profile.inputsActiveHigh ? raw : ~raw) & mask);
      sm.tx.push_back(raw & mask);
      replyAt = -1;
    }
    chip.Run(10);
  }
  return run;
}

void CheckReportsOnce(const ReaderRun& run, const std::vector<Step>& steps,
                      uint32_t mask) {
  std::vector<uint32_t> expected;
  for (const auto& s : steps) expected.push_back(s.closed & mask);
  Check(run.reports == expected, "reports each change once: expected " +
                                     HexList(expected) + ", got " +
                                     HexList(run.reports));
}

void TestIo16_8_1Reader() {
  printf("IO_16_8_1, 16 inputs (active_low_16_switches_pio)\n");
  const auto profile = ppuc::board::profileFor(ppuc::v2::kBoardTypeIo16_8_1);
  // Input 1 closes, then input 14 (GPIO 16, one of the stateful four) closes
  // and opens again, then input 16 (GPIO 18) closes.
  const std::vector<Step> steps = {{0, 0x0000},
                                   {kMs / 4, 0x0001},
                                   {kMs / 2, 0x2001},
                                   {3 * kMs / 4, 0x0001},
                                   {kMs, 0x8001}};
  const auto run =
      RunReader(profile, active_low_16_switches_pio_program,
                active_low_16_switches_pio_program_get_default_config, 16, true,
                steps, 5 * kMs / 4);
  CheckReportsOnce(run, steps, 0xFFFF);
  // The pulse IO_16_8_1 works with: low 2 cycles, high 6, low 2 (counting
  // from the cycle the pins turn to outputs: low for three, then high).
  bool shape = !run.pulses.empty();
  for (const auto& p : run.pulses)
    shape = shape && p.high - p.driven == 3 && p.low - p.high == 6 &&
            p.released - p.low == 2;
  Check(shape, "GPIO 15-18 pulse is low 2, high 6, low 2 in all " +
                   std::to_string(run.pulses.size()) + " resets");
  bool readAfter = !run.releases.empty();
  for (double rel : run.releases) {
    double first = -1;
    for (double r : run.reads)
      if (r > rel) {
        first = r;
        break;
      }
    readAfter = readAfter && (first < 0 || first - rel == 3);
  }
  Check(readAfter,
        "every reset is followed by a read 3 cycles after the release");
  bool stale = false;
  for (double r : run.reads) {
    bool near = false;
    for (double rel : run.releases)
      if (r - rel > 0 && r - rel <= 64) near = true;
    stale = stale || !near;
  }
  Check(!stale, "no read happens long after the last reset");
  double longest = 0;
  for (size_t i = 1; i < run.releases.size(); i++)
    longest = std::max(longest, run.releases[i] - run.releases[i - 1]);
  Check(!run.releases.empty() && longest / 200.0 <= 5.0,
        "resets at least every 5 us (longest gap " +
            std::to_string(longest / 200.0) + " us)");
}

void TestOpto16Reader() {
  printf("Opto_16, 16 inputs, active-high (plain_16_switches_pio)\n");
  const auto profile = ppuc::board::profileFor(ppuc::v2::kBoardTypeOpto16);
  const std::vector<Step> steps = {
      {0, 0x0000}, {kMs / 4, 0x0001}, {kMs / 2, 0x4001}, {3 * kMs / 4, 0x0000}};
  const auto run = RunReader(profile, plain_16_switches_pio_program,
                             plain_16_switches_pio_program_get_default_config,
                             16, false, steps, kMs);
  CheckReportsOnce(run, steps, 0xFFFF);
  Check(!run.drovePins, "never drives a pin");
}

void TestNarrowReaders() {
  const auto profile = ppuc::board::profileFor(ppuc::v2::kBoardTypeIo16_8_1);
  struct Reader {
    uint8_t inputs;
    const pio_program& program;
    pio_sm_config (*defaults)(uint);
  } readers[] = {
      {8, active_low_8_switches_pio_program,
       active_low_8_switches_pio_program_get_default_config},
      {4, active_low_4_switches_pio_program,
       active_low_4_switches_pio_program_get_default_config},
  };
  const std::vector<Step> steps = {{0, 0x0}, {kMs / 4, 0x1}, {kMs / 2, 0x0}};
  for (const auto& r : readers) {
    printf("%u inputs, beside a switch matrix\n", r.inputs);
    // As tools/simulate-switch-readers.py modelled it: the pins above the
    // reader's inputs read low.
    const auto run = RunReader(profile, r.program, r.defaults, r.inputs, false,
                               steps, kMs, true);
    CheckReportsOnce(run, steps, (1u << r.inputs) - 1u);
    Check(!run.drovePins, "never drives a pin");
    // As the board has them: those pins are the matrix rows, pulled up. The
    // 4-input reader used to read eight pins here and report without end.
    const auto real =
        RunReader(profile, r.program, r.defaults, r.inputs, false, steps, kMs);
    printf("  with the pins above its inputs high (matrix rows, pulled up):\n");
    CheckReportsOnce(real, steps, (1u << r.inputs) - 1u);
  }
}

// --- the strobed matrix (IO_16x8_matrix)
// --------------------------------------------

struct StrobedRig {
  ppuc::board::Profile profile =
      ppuc::board::profileFor(ppuc::v2::kBoardTypeIo16x8Matrix);
  pio::Chip chip;
  pio::BoardPins pins{profile};

  // As StrobedSwitchMatrix::startReader() sets it up.
  explicit StrobedRig(uint8_t rows, bool activeLow) {
    const auto& p = profile.strobedMatrix;
    pins.SetMatrixGeometry(rows, activeLow);
    chip.model = &pins;
    chip.block[0].Load(strobed_matrix_8x16_pio_program.instructions,
                       strobed_matrix_8x16_pio_program.length, 0);
    pio_sm_config c = strobed_matrix_8x16_pio_program_get_default_config(0);
    sm_config_set_out_pins(&c, p.strobeBasePin, p.strobeSpan);
    sm_config_set_in_pins(&c, p.returnsBasePin);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_in_shift(&c, false, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, (float)(kSysHz / 400000.0));  // kScanClockHz
    uint32_t driven = 0;
    for (uint8_t i = 0; i < p.strobes; i++) {
      chip.block[0].pinsOwned |= 1u << p.strobePins[i];
      driven |= 1u << p.strobePins[i];
    }
    for (uint8_t i = 0; i < p.maxReturns; i++)
      chip.block[0].pinsOwned |= 1u << (p.returnsBasePin + i);
    chip.SetPadOutputs(0, driven);
    chip.block[0].Init(0, 0, c);
    chip.block[0].SetEnabled(0, true);
  }
};

void TestStrobeOrder() {
  printf("IO_16x8_matrix scan (strobed_matrix_8x16_pio)\n");
  StrobedRig rig(4, false);
  const auto& p = rig.profile.strobedMatrix;
  std::vector<uint8_t> order;
  bool oneHot = true;
  uint32_t strobeMask = 0;
  for (uint8_t i = 0; i < p.strobes; i++) strobeMask |= 1u << p.strobePins[i];
  uint32_t last = 0;
  rig.chip.onOutputs = [&](uint32_t values, uint32_t driven) {
    const uint32_t high = values & driven & strobeMask;
    if (high & (high - 1)) oneHot = false;
    if (high && high != last) {
      for (uint8_t pin = 0; pin < 32; pin++)
        if ((high >> pin) & 1u) order.push_back(pin);
    }
    last = high;
  };
  // One scan: nine slots at 400 kHz, each about 40 scan clocks.
  rig.chip.Run(kMs * 2);
  Check(oneHot, "never drives two strobes at once");
  std::vector<uint8_t> expected = {19, 20, 21, 22, 23, 24, 26, 27};
  std::vector<uint8_t> firstScan(
      order.begin(), order.begin() + std::min<size_t>(8, order.size()));
  std::string got;
  for (uint8_t pin : firstScan) got += std::to_string(pin) + " ";
  Check(firstScan == expected,
        "strobes GPIO 19-24 and 26-27 in that order, skipping the LED's 25 "
        "(got " +
            got + ")");
  // Every sample is tagged with the strobe that produced it.
  bool tagged = !rig.chip.block[0].sm[0].rx.empty();
  for (uint32_t w : rig.chip.block[0].sm[0].rx) {
    const uint32_t pattern = w & ((1u << p.strobeSpan) - 1u);
    tagged = tagged && pattern && !(pattern & (pattern - 1));
  }
  Check(tagged, "every sample carries a one-hot strobe pattern");
}

// Each position, closed and opened, decoded by the firmware's own logic.
void TestStrobedPositions(bool activeLow) {
  printf("IO_16x8_matrix positions, %s\n",
         activeLow ? "active-low" : "active-high");
  const uint8_t rows = 4;
  StrobedRig rig(rows, activeLow);
  StrobedSwitchMatrixLogic logic;
  logic.configure(rig.profile.strobedMatrix);
  logic.setActiveLow(activeLow);
  logic.setNumRows(rows);
  const uint8_t positions = (uint8_t)(rig.profile.strobedMatrix.strobes * rows);
  for (uint8_t pos = 0; pos < positions; pos++)
    logic.registerSwitch(pos, (uint8_t)(100 + pos));

  std::vector<std::pair<int, int>> edges;
  auto drain = [&](double ms) {
    const double end = rig.chip.now + ms * kMs;
    while (rig.chip.now < end) {
      rig.chip.Run(kMs / 10);
      auto& rx = rig.chip.block[0].sm[0].rx;
      while (!rx.empty()) {
        StrobedSwitchMatrixLogic::Edge e[16];
        const uint8_t n =
            logic.decode(rx.front(), (uint64_t)(rig.chip.now / 200), e, 16);
        rx.pop_front();
        for (uint8_t i = 0; i < n; i++)
          edges.push_back({e[i].number, e[i].state});
      }
    }
  };
  drain(5);
  bool allRight = edges.empty();
  std::string wrong;
  for (uint8_t pos = 0; pos < positions; pos++) {
    edges.clear();
    rig.pins.SetMatrixClosed(pos, true);
    drain(4);
    rig.pins.SetMatrixClosed(pos, false);
    drain(4);
    const std::vector<std::pair<int, int>> expected = {{100 + pos, 1},
                                                       {100 + pos, 0}};
    if (edges != expected) {
      allRight = false;
      wrong += " " + std::to_string(pos);
    }
  }
  Check(allRight,
        "every position arrives at its row and column, each change once" +
            (wrong.empty() ? std::string() : " (wrong at" + wrong + ")"));
}

void TestStrobedGhosting() {
  printf("IO_16x8_matrix without diodes\n");
  StrobedRig rig(4, false);
  rig.pins.SetDiodes(false);
  StrobedSwitchMatrixLogic logic;
  logic.configure(rig.profile.strobedMatrix);
  logic.setNumRows(4);
  for (uint8_t pos = 0; pos < 32; pos++)
    logic.registerSwitch(pos, (uint8_t)(100 + pos));
  // Columns 0 and 1, rows 0 and 1: three corners closed.
  rig.pins.SetMatrixClosed(0 * 4 + 0, true);
  rig.pins.SetMatrixClosed(0 * 4 + 1, true);
  rig.pins.SetMatrixClosed(1 * 4 + 0, true);
  std::vector<int> closed;
  for (double t = 0; t < 10 * kMs; t += kMs / 10) {
    rig.chip.Run(kMs / 10);
    auto& rx = rig.chip.block[0].sm[0].rx;
    while (!rx.empty()) {
      StrobedSwitchMatrixLogic::Edge e[16];
      const uint8_t n =
          logic.decode(rx.front(), (uint64_t)(rig.chip.now / 200), e, 16);
      rx.pop_front();
      for (uint8_t i = 0; i < n; i++)
        if (e[i].state) closed.push_back(e[i].number);
    }
  }
  std::sort(closed.begin(), closed.end());
  Check(closed == std::vector<int>({100, 101, 104, 105}),
        "three corners closed read the fourth (105) as a ghost");
}

// --- IO_16_8_1's four-column matrix
// ------------------------------------------------

// The columns and the rows program on one block, as SwitchMatrix::startReader()
// loads and configures them, with the CPU's side reduced to reading the FIFO.
struct FourColumnRig {
  ppuc::board::Profile profile =
      ppuc::board::profileFor(ppuc::v2::kBoardTypeIo16_8_1);
  pio::Chip chip;
  pio::BoardPins pins{profile};
  uint8_t rows;
  bool activeLow;
  uint32_t columnsMask = 0;
  uint8_t slotsUsed = 0;

  FourColumnRig(uint8_t r, bool low,
                uint32_t strobeUs = switch_matrix_timing::kDefaultStrobeUs,
                uint32_t readDelayUs = switch_matrix_timing::kDefaultReadDelayUs)
      : rows(r), activeLow(low) {
    const auto& m = profile.matrix;
    pins.SetMatrixGeometry(rows, activeLow);
    chip.model = &pins;
    const pio_program& columns =
        low ? active_low_4_columns_pio_program : active_high_4_columns_pio_program;
    const pio_program& rowsProgram =
        low ? (rows == 4 ? active_low_4_rows_pio_program
                         : active_low_8_rows_pio_program)
            : (rows == 4 ? active_high_4_rows_pio_program
                         : active_high_8_rows_pio_program);
    slotsUsed = (uint8_t)(columns.length + rowsProgram.length);
    if (slotsUsed > 32) return;
    chip.block[0].Load(columns.instructions, columns.length, 0);
    chip.block[0].Load(rowsProgram.instructions, rowsProgram.length,
                       columns.length);
    pio_sm_config cc =
        low ? active_low_4_columns_pio_program_get_default_config(0)
            : active_high_4_columns_pio_program_get_default_config(0);
    sm_config_set_set_pins(&cc, m.columnsBasePin, m.columns);
    pio_sm_config rc =
        low ? (rows == 4 ? active_low_4_rows_pio_program_get_default_config(
                               columns.length)
                         : active_low_8_rows_pio_program_get_default_config(
                               columns.length))
            : (rows == 4 ? active_high_4_rows_pio_program_get_default_config(
                               columns.length)
                         : active_high_8_rows_pio_program_get_default_config(
                               columns.length));
    const uint8_t rowsBase = (uint8_t)(m.columnsBasePin - rows);
    sm_config_set_in_pins(&rc, rowsBase);
    sm_config_set_in_shift(&rc, false, false, 0);
    // The dividers SwitchMatrix::startReader() sets.
    sm_config_set_clkdiv(&cc, switch_matrix_timing::columnsClkdiv(
                                  (uint32_t)kSysHz, strobeUs));
    sm_config_set_clkdiv(&rc, switch_matrix_timing::rowsClkdiv(
                                  (uint32_t)kSysHz, readDelayUs));
    columnsMask = ((1u << m.columns) - 1u) << m.columnsBasePin;
    chip.block[0].pinsOwned =
        columnsMask | (((1u << rows) - 1u) << rowsBase);
    chip.SetPadOutputs(low ? columnsMask : 0u, columnsMask);
    chip.block[0].Init(0, 0, cc);
    chip.block[0].Init(1, columns.length, rc);
    chip.block[0].SetEnabled(0, true);
    chip.block[0].SetEnabled(1, true);
  }

  bool loaded() const { return slotsUsed <= 32; }

  // Positions closed, from a pushed word, as SwitchMatrix::handleRowChanges()
  // reads it.
  std::vector<int> Closed(uint32_t raw) const {
    std::vector<int> closed;
    for (int column = 0; column < 4; column++)
      for (int row = 0; row < rows; row++) {
        const bool bit = (raw >> ((3 - column) * rows + row)) & 1u;
        if (bit != activeLow) closed.push_back(column * rows + row);
      }
    return closed;
  }

  // Runs for `ms` and returns the closed positions of every report.
  std::vector<std::vector<int>> Drain(double ms) {
    std::vector<std::vector<int>> reports;
    const double end = chip.now + ms * kMs;
    while (chip.now < end) {
      chip.Run(kMs / 20);
      auto& rx = chip.block[0].sm[1].rx;
      while (!rx.empty()) {
        reports.push_back(Closed(rx.front()));
        rx.pop_front();
        chip.block[0].irqFlags &= (uint8_t)~1u;  // the CPU's IRQ0 clear
      }
    }
    return reports;
  }
};

// How long a column is strobed and when the rows are read, in system clock
// cycles: the dividers SwitchMatrixTiming.h computes for the defaults and for a
// configured value.
void TestFourColumnTiming(uint32_t strobeUs, uint32_t readDelayUs) {
  printf("IO_16_8_1 matrix timing, %u us strobe, read after %u us\n", strobeUs,
         readDelayUs);
  FourColumnRig rig(8, true, strobeUs, readDelayUs);
  std::vector<double> starts;  // when a column became active
  std::vector<double> reads;   // when the rows program read the rows
  uint32_t last = 0;
  rig.chip.onOutputs = [&](uint32_t values, uint32_t driven) {
    const uint32_t active = ~values & driven & rig.columnsMask;
    if (active && active != last) starts.push_back(rig.chip.now);
    last = active;
  };
  rig.chip.onPinRead = [&](double at) { reads.push_back(at); };
  // Three scans of four columns and the release slot.
  rig.Drain(3 * 5 * strobeUs / 1000.0 + 1);
  rig.chip.onOutputs = nullptr;
  rig.chip.onPinRead = nullptr;
  const double strobe = strobeUs * kSysHz / 1e6;  // cycles
  const double read = readDelayUs * kSysHz / 1e6;
  const double rowsCycle = switch_matrix_timing::rowsClkdiv((uint32_t)kSysHz,
                                                            readDelayUs);
  // Columns 1 to 4 follow each other; the release slot after column 4 is as
  // long as a strobe, so every start is one strobe after the last but the
  // first of a scan, which is two.
  bool held = starts.size() >= 8;
  for (size_t i = 1; i < starts.size(); i++) {
    const double gap = starts[i] - starts[i - 1];
    const bool one = std::abs(gap - strobe) <= 2;
    const bool two = std::abs(gap - 2 * strobe) <= 2;
    held = held && (i % 4 == 0 ? two : one);
  }
  Check(held, "every column is strobed " + std::to_string(strobeUs) + " us (" +
                  std::to_string((long)strobe) + " cycles)");
  // Each read: the read delay after the column began, give or take one cycle
  // of the rows machine waiting for the edge. Not the first scan's: the rows
  // machine starts three instructions after the columns machine.
  bool onTime = reads.size() >= 8;
  std::string offsets;
  for (size_t i = 4; i < reads.size(); i++) {
    const double at = reads[i];
    double begun = -1;
    for (double s : starts)
      if (s <= at) begun = s;
    const double offset = at - begun;
    onTime = onTime && begun >= 0 && offset >= read - 2 &&
             offset <= read + rowsCycle + 2 && offset < strobe;
    if (offsets.size() < 40) offsets += " " + std::to_string((long)offset);
  }
  Check(onTime, "the rows are read " + std::to_string(readDelayUs) +
                    " us into the strobe (" + std::to_string((long)read) +
                    " cycles; measured" + offsets + ")");
}

void TestFourColumnMatrix(uint8_t rows, bool activeLow) {
  printf("IO_16_8_1 matrix, %u rows, %s\n", rows,
         activeLow ? "active-low" : "active-high");
  FourColumnRig rig(rows, activeLow);
  Check(rig.loaded(), "columns and rows program fit one block (" +
                          std::to_string(rig.slotsUsed) + " of 32 slots)");
  if (!rig.loaded()) return;

  // Strobe order and polarity: one column active at a time, GPIO 15 to 18.
  std::vector<uint8_t> order;
  bool oneActive = true;
  uint32_t last = 0;
  rig.chip.onOutputs = [&](uint32_t values, uint32_t driven) {
    const uint32_t lv = activeLow ? ~values : values;
    const uint32_t active = lv & driven & rig.columnsMask;
    if (active & (active - 1)) oneActive = false;
    if (active && active != last)
      for (uint8_t pin = 0; pin < 32; pin++)
        if ((active >> pin) & 1u) order.push_back(pin);
    last = active;
  };
  const auto idle = rig.Drain(4);
  rig.chip.onOutputs = nullptr;
  Check(oneActive, std::string("never strobes two columns at once"));
  const std::vector<uint8_t> expected = {15, 16, 17, 18, 15, 16, 17, 18};
  Check(order.size() >= 8 &&
            std::vector<uint8_t>(order.begin(), order.begin() + 8) == expected,
        std::string("strobes GPIO 15, 16, 17, 18 in turn, ") +
            (activeLow ? "low" : "high"));
  Check(idle.empty(), "nothing closed: no report");

  // Every position, closed and opened: one report each, at its own place.
  const int positions = 4 * rows;
  std::string wrong;
  for (int pos = 0; pos < positions; pos++) {
    rig.pins.SetMatrixClosed((uint8_t)pos, true);
    const auto closed = rig.Drain(4);
    rig.pins.SetMatrixClosed((uint8_t)pos, false);
    const auto opened = rig.Drain(4);
    if (!(closed.size() == 1 && closed[0] == std::vector<int>{pos} &&
          opened.size() == 1 && opened[0].empty()))
      wrong += " " + std::to_string(pos);
  }
  Check(wrong.empty(),
        "every position arrives at its row and column, each change once" +
            (wrong.empty() ? std::string() : " (wrong at" + wrong + ")"));

  // Without diodes three corners of a rectangle read the fourth.
  rig.pins.SetDiodes(false);
  rig.pins.SetMatrixClosed(0 * rows + 0, true);
  rig.pins.SetMatrixClosed(0 * rows + 1, true);
  rig.pins.SetMatrixClosed(1 * rows + 0, true);
  const auto ghost = rig.Drain(4);
  const std::vector<int> fourCorners = {0, 1, rows, rows + 1};
  Check(!ghost.empty() && ghost.back() == fourCorners,
        "without diodes, three corners closed read the fourth as a ghost");
}

// --- the lamp matrix (Out_8x10)
// ------------------------------------------------------

void TestLampMatrix() {
  printf("Out_8x10 lamp matrix (lamp_matrix_pio)\n");
  const auto profile = ppuc::board::profileFor(ppuc::v2::kBoardTypeOut8x10);
  pio::Chip chip;
  pio::BoardPins pins(profile);
  chip.model = &pins;
  uint8_t base = 32, top = 0;
  for (uint8_t pin = 0; pin < 32; pin++)
    if ((profile.lampPins >> pin) & 1u)
      base = std::min(base, pin), top = std::max(top, pin);
  // As LampMatrix sets it up.
  chip.block[0].Load(lamp_matrix_pio_program.instructions,
                     lamp_matrix_pio_program.length, 0);
  pio_sm_config c = lamp_matrix_pio_program_get_default_config(0);
  sm_config_set_out_pins(&c, base, (uint)(top - base + 1));
  sm_config_set_out_shift(&c, true, false, 32);
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  sm_config_set_clkdiv(&c, (float)(kSysHz / 500000.0));  // kStrobeClockHz
  chip.block[0].pinsOwned = profile.lampPins;
  chip.SetPadOutputs(0, profile.lampPins);
  chip.block[0].Init(0, 0, c);

  // Lamp 7 at column 0 row 0 and lamp 20 at column 2 row 3, words built by the
  // firmware's own LampMatrixLogic.
  LampMatrixLogic logic;
  logic.configure(profile.lampMatrix, profile.lampPins, base);
  logic.setNumRows(10);
  logic.registerLamp(0 * 10 + 0, 7);
  logic.registerLamp(2 * 10 + 3, 20);
  logic.setLamp(7, true);
  logic.setLamp(20, true);

  struct Change {
    double at;
    uint32_t high;
  };
  std::vector<Change> changes;
  chip.onOutputs = [&](uint32_t values, uint32_t driven) {
    changes.push_back({chip.now, values & driven});
  };
  auto& sm = chip.block[0].sm[0];
  for (uint8_t col = 0; col < 8; col++) sm.tx.push_back(logic.columnWord(col));
  chip.block[0].SetEnabled(0, true);
  chip.Run(8 * 270e-6 * kSysHz);

  const auto& lm = profile.lampMatrix;
  auto lit = [&](uint32_t high, uint8_t col, uint8_t row) {
    return ((high >> lm.columnPins[col]) & 1u) &&
           ((high >> lm.rowPins[row]) & 1u);
  };
  bool saw7 = false, saw20 = false, ghost = false, gapsOk = true;
  std::vector<double> onTimes;
  for (size_t i = 0; i < changes.size(); i++) {
    const uint32_t high = changes[i].high;
    if (high && i + 1 < changes.size())
      onTimes.push_back(changes[i + 1].at - changes[i].at);
    saw7 = saw7 || lit(high, 0, 0);
    saw20 = saw20 || lit(high, 2, 3);
    // Only the lit lamps' crossings: no other column with a lit row.
    for (uint8_t col = 0; col < 8; col++)
      for (uint8_t row = 0; row < 10; row++)
        if (lit(high, col, row) &&
            !((col == 0 && row == 0) || (col == 2 && row == 3)))
          ghost = true;
    // Between two columns every output goes off.
    if (i > 0 && high && changes[i - 1].high) gapsOk = false;
  }
  Check(saw7 && saw20, "lamps 7 and 20 are lit in their column's slot");
  Check(!ghost, "no other crossing is ever lit");
  Check(gapsOk, "every output is off between two columns");
  bool onTime = !onTimes.empty();
  std::string times;
  for (double t : onTimes) {
    onTime = onTime && t / 200.0 >= 250 && t / 200.0 <= 254;
    times += std::to_string((int)(t / 200.0)) + " ";
  }
  Check(onTime, "a lit column is on for about 252 us of its 266 us slot (" +
                    times + "us)");
  Check(changes.empty() || changes.back().high == 0,
        "an unfed program drives everything off");
}

}  // namespace

int main() {
  try {
    TestIo16_8_1Reader();
    TestOpto16Reader();
    TestNarrowReaders();
    TestStrobeOrder();
    TestStrobedPositions(false);
    TestStrobedPositions(true);
    TestStrobedGhosting();
    TestFourColumnMatrix(8, true);
    TestFourColumnMatrix(4, true);
    TestFourColumnMatrix(4, false);
    TestFourColumnMatrix(8, false);
    TestFourColumnTiming(switch_matrix_timing::kDefaultStrobeUs,
                         switch_matrix_timing::kDefaultReadDelayUs);
    TestFourColumnTiming(1000, 300);
    TestLampMatrix();
  } catch (const pio::PioUnsupported& e) {
    printf("unsupported instruction, extend sim/pio/PioEngine.cpp: %s\n",
           e.what());
    return 1;
  }
  printf("%d checks, %d failed\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
