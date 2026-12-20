// The timing of IO_16_8_1's switch matrix: how long each column is strobed and
// when in that strobe the rows are read.
//
// The columns program holds every column for kStrobeCycles of its state
// machine's clock (`set pins ... [31]`), the rows program reads kReadCycles
// after it saw the column go active (`wait ... [15]`). Their clocks are the
// system clock divided down, so the two times are set by the dividers alone,
// without touching the programs or their 26 of 32 instruction slots:
//
//   strobe = kStrobeCycles * columnsClkdiv / sysHz
//   read   = kReadCycles   * rowsClkdiv    / sysHz
//
// Without a divider (before 0.5.13) both machines ran at the 200 MHz system
// clock: a 160 ns strobe, read after 80 ns. Measured on a real IO_16_8_1 that
// is far too short for a cabinet's matrix wiring and its pull-ups to settle.
//
// Pure arithmetic, shared by the firmware, the simulator's PIO tests and the
// native unit tests.

#ifndef SwitchMatrixTiming_h
#define SwitchMatrixTiming_h

#include <stdint.h>

namespace switch_matrix_timing {

constexpr uint32_t kStrobeCycles = 32;
constexpr uint32_t kReadCycles = 16;

// 250 us a column: a scan of four columns and the release slot is 1.25 ms, and
// a change is reported after two equal scans, 2.5 ms. A WPC machine strobes a
// column for about 1 ms; a quarter of that leaves the rows the 100 us read
// delay to settle and still reports a switch well within a ball's roll over
// it.
constexpr uint32_t kDefaultStrobeUs = 250;
constexpr uint32_t kDefaultReadDelayUs = 100;

// A column's strobe, in microseconds. Above 5 ms a scan takes 50 ms and a quick
// switch is missed; below 20 us no real matrix settles. The divider's limit
// (65536) would allow 10.4 ms.
constexpr uint32_t kMinStrobeUs = 20;
constexpr uint32_t kMaxStrobeUs = 5000;
constexpr uint32_t kMinReadDelayUs = 5;

// The rows have to be read well inside the strobe: by three quarters of it at
// the latest, so the read and the rows program's compare after the last
// column end before the next scan begins.
constexpr bool validStrobe(uint32_t strobeUs) {
  return strobeUs >= kMinStrobeUs && strobeUs <= kMaxStrobeUs;
}
constexpr bool validReadDelay(uint32_t readDelayUs, uint32_t strobeUs) {
  return readDelayUs >= kMinReadDelayUs && readDelayUs * 4 <= strobeUs * 3;
}

// The state machines' clock dividers for a system clock.
inline float columnsClkdiv(uint32_t sysHz, uint32_t strobeUs) {
  return static_cast<float>(static_cast<double>(sysHz) * strobeUs / 1e6 /
                            kStrobeCycles);
}
inline float rowsClkdiv(uint32_t sysHz, uint32_t readDelayUs) {
  return static_cast<float>(static_cast<double>(sysHz) * readDelayUs / 1e6 /
                            kReadCycles);
}

}  // namespace switch_matrix_timing

#endif
