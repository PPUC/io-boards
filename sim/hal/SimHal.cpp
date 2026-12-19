// The RP2040 and Arduino-Pico core underneath the simulated board.
//
// See docs/SIMULATOR.md. The firmware in src/ is compiled unchanged against
// the headers in this folder; this file is what those headers declare.

#include "SimHal.h"

#include <Arduino.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "BoardPins.h"
#include "PPUC.h"
#include "PPUCBoardTypes.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/time.h"
#include "pico/util/queue.h"

// The programs the firmware loads, to recognise what a state machine is for.
#include "IODevices/LampMatrixPIO/LampMatrix.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveHigh4Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveHigh8Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveLow4Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/ActiveLow8Rows.pio.h"
#include "IODevices/SwitchMatrixPIO/StrobedMatrix8x16.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow16Switches.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow4Switches.pio.h"
#include "IODevices/SwitchesPIO/ActiveLow8Switches.pio.h"
#include "IODevices/SwitchesPIO/Plain16Switches.pio.h"

namespace {

constexpr ppuc::board::Profile kProfile = ppuc::board::self();

sim::Hooks g_hooks;
const auto g_start = std::chrono::steady_clock::now();
thread_local unsigned int t_core = 0;

// Interrupts: the threads that run PIO handlers and timers take this, and so
// does save_and_disable_interrupts(). PIO state is guarded by it too.
std::recursive_mutex g_irq;

uint8_t g_address = 0;
uint32_t g_analogRange = 255;

// --- Inputs and the PIO mode ------------------------------------------------
// What the pads read (sim/pio/BoardPins.h), in both modes.
pio::BoardPins g_pins(kProfile);
// PIO mode: the state machines run the real programs on the interpreter
// (sim/pio/PioEngine.h) instead of being modelled by their role.
bool g_pioMode = false;
pio::Chip g_chip;
uint64_t g_lastPioTickUs = 0;
// State machine cycles the interpreter may run per tick of about 1 ms. A
// program that would need more runs slower than real time, which none of them
// notices: they poll.
constexpr double kPioBudgetCycles = 40000;
constexpr double kSysMhz = 200;

// --- Serial1 ----------------------------------------------------------------
// The receive FIFO is a lock-free single-producer, single-consumer ring like
// the UART's own: the firmware's readBytes() busy-waits on available(), and a
// lock there starves the thread delivering the rest of the frame.
constexpr size_t kRxRing = 8192;
uint8_t g_rxRing[kRxRing];
std::atomic<size_t> g_rxHead{0};       // written by the bus thread
std::atomic<size_t> g_rxTail{0};       // written by the firmware
std::atomic<size_t> g_rxCapacity{32};  // the core's default until setFIFOSize()
std::atomic<bool> g_rxOpen{false};
std::atomic<uint32_t> g_rxDropped{0};
std::atomic<uint64_t> g_rxArrivals{0};
std::mutex g_rxWakeMutex;
std::condition_variable g_rxCv;

size_t RxLevel() {
  return g_rxHead.load(std::memory_order_acquire) -
         g_rxTail.load(std::memory_order_acquire);
}

// --- PIO --------------------------------------------------------------------
enum class Role {
  kNone,
  kSwitches4,
  kSwitches8,
  kSwitches16,
  kMatrixRows,
  kStrobedMatrix,
  kLampMatrix,
};

struct StateMachine {
  bool claimed = false;
  bool enabled = false;
  Role role = Role::kNone;
  pio_sm_config config;
  std::deque<uint32_t> rx;
  std::deque<uint32_t> tx;
  uint32_t baseline = 0;  // last word the firmware put (switch readers)
  bool haveBaseline = false;
  uint32_t lastPushed = 0;
  bool havePushed = false;
  uint64_t nextWordUs = 0;  // lamp matrix: when the next slot starts
};

struct PioBlock {
  StateMachine sm[NUM_PIO_STATE_MACHINES];
  uint32_t used = 0;  // instruction slots, as a bitmask
  std::map<uint, Role> programAt;
  bool irqSource[2][12] = {{false}};
};

PioBlock g_blocks[NUM_PIOS];
std::map<int, irq_handler_t> g_irqHandlers;
std::map<int, bool> g_irqEnabled;

bool SameProgram(const pio_program_t* a, const pio_program_t& b) {
  return a->length == b.length && memcmp(a->instructions, b.instructions,
                                         a->length * sizeof(uint16_t)) == 0;
}

Role RoleOf(const pio_program_t* p) {
  if (SameProgram(p, active_low_4_switches_pio_program))
    return Role::kSwitches4;
  if (SameProgram(p, active_low_8_switches_pio_program))
    return Role::kSwitches8;
  if (SameProgram(p, active_low_16_switches_pio_program) ||
      SameProgram(p, plain_16_switches_pio_program))
    return Role::kSwitches16;
  if (SameProgram(p, active_low_4_rows_pio_program) ||
      SameProgram(p, active_low_8_rows_pio_program) ||
      SameProgram(p, active_high_4_rows_pio_program) ||
      SameProgram(p, active_high_8_rows_pio_program))
    return Role::kMatrixRows;
  if (SameProgram(p, strobed_matrix_8x16_pio_program))
    return Role::kStrobedMatrix;
  if (SameProgram(p, lamp_matrix_pio_program)) return Role::kLampMatrix;
  return Role::kNone;
}

size_t RxCapacity(const StateMachine& s) { return s.config.joinRx ? 8 : 4; }
size_t TxCapacity(const StateMachine& s) { return s.config.joinTx ? 8 : 4; }

// Pushes into a state machine's RX FIFO and raises its interrupt, the way
// `push` + `irq` or the FIFO-level interrupt would. Caller holds g_irq.
void PushAndInterrupt(uint8_t block, uint8_t smIndex, uint32_t word,
                      int irqIndex) {
  StateMachine& s = g_blocks[block].sm[smIndex];
  if (s.rx.size() >= RxCapacity(s)) {
    return;  // a full FIFO stalls the program; the sample is not taken
  }
  s.rx.push_back(word);
  s.lastPushed = word;
  s.havePushed = true;
  const int num = 7 + block * 2 + irqIndex;
  const auto handler = g_irqHandlers.find(num);
  if (handler != g_irqHandlers.end() && g_irqEnabled[num] && handler->second) {
    handler->second();
  }
}

uint32_t Levels() { return g_pins.Levels(0, 0); }

// The word the 4-column matrix's row reader pushes: bit
// (columns - 1 - column) * rows + row, raw polarity (SwitchMatrix.cpp).
uint32_t MatrixRowsWord() {
  const uint8_t columns = kProfile.matrix.columns;
  const uint8_t rows = g_pins.rows();
  const bool activeLow = g_pins.activeLow();
  uint32_t word = 0;
  for (uint8_t column = 0; column < columns; column++) {
    const uint32_t seen = g_pins.RowsSeenFromColumn(column);
    for (uint8_t row = 0; row < rows; row++) {
      const bool connected = (seen >> row) & 1u;
      if (connected != activeLow)
        word |= 1u << ((columns - 1 - column) * rows + row);
    }
  }
  return word;
}

// One sample of the strobed matrix: the strobe pattern in the low strobeSpan
// bits, the sixteen returns above (StrobedSwitchMatrixLogic::decode()).
uint32_t StrobedWord(uint8_t column) {
  const auto& p = kProfile.strobedMatrix;
  const uint8_t rows = g_pins.rows();
  uint32_t returns = g_pins.RowsSeenFromColumn(column) &
                     (rows >= 16 ? 0xFFFFu : ((1u << rows) - 1u));
  if (g_pins.activeLow()) returns = ~returns & 0xFFFFu;
  const uint32_t pattern = 1u << (p.strobePins[column] - p.strobeBasePin);
  return pattern | (returns << p.strobeSpan);
}

uint32_t SwitchReaderMask(Role role) {
  switch (role) {
    case Role::kSwitches4:
      return 0xFu;
    case Role::kSwitches8:
      return 0xFFu;
    default:
      return 0xFFFFu;
  }
}

// --- Timers -----------------------------------------------------------------
std::mutex g_timerMutex;
int g_nextTimerId = 1;
std::map<int, std::shared_ptr<std::atomic<bool>>> g_timerStops;

// --- Hardware watchdog
// --------------------------------------------------------
std::atomic<bool> g_hwWatchdogEnabled{false};
std::atomic<uint32_t> g_hwWatchdogDelayMs{0};
std::atomic<uint64_t> g_hwWatchdogFedUs{0};
bool g_watchdogCaused = false;

// --- Queues
// -------------------------------------------------------------------
struct QueueImpl {
  std::mutex mutex;
  std::condition_variable cv;
  uint32_t elementSize;
  uint32_t capacity;
  std::deque<std::vector<uint8_t>> items;
};

}  // namespace

// ============================================================================
// sim:: harness interface
// ============================================================================

// PIO mode: raises the interrupts the state machines assert, and lets a
// handler clear its flag through the `irq` register, as on the chip.
void DeliverPioInterrupts() {
  for (uint8_t b = 0; b < NUM_PIOS; b++) {
    pio::Block& block = g_chip.block[b];
    for (uint8_t line = 0; line < 2; line++) {
      const int num = 7 + b * 2 + line;
      for (int round = 0; round < 8; round++) {
        bool asserted = false;
        for (uint8_t source = 0; source < 12; source++) {
          if (!g_blocks[b].irqSource[line][source]) continue;
          if (source >= 8) {
            asserted |= (block.irqFlags >> (source - 8)) & 1u;
          } else if (source < 4) {
            asserted |= !block.sm[source].rx.empty();
          } else {
            const pio::StateMachine& sm = block.sm[source - 4];
            asserted |= sm.tx.size() < sm.txCapacity();
          }
        }
        const auto handler = g_irqHandlers.find(num);
        if (!asserted || handler == g_irqHandlers.end() || !handler->second ||
            !g_irqEnabled[num]) {
          break;
        }
        handler->second();
        if (g_simPio[b].irq) {
          block.irqFlags &= (uint8_t)~g_simPio[b].irq;
          g_simPio[b].irq = 0;
        }
      }
    }
  }
}

// PIO mode: the interpreter's share of one tick, in slices of a microsecond of
// its virtual clock with the interrupts delivered between them.
void RunPio(uint64_t minUs = 0) {
  const uint64_t now = sim::NowUs();
  uint64_t elapsed = g_lastPioTickUs ? now - g_lastPioTickUs : 1000;
  g_lastPioTickUs = now;
  if (elapsed > 3000) elapsed = 3000;
  if (elapsed < minUs) elapsed = minUs;
  double rate = 0;  // state machine cycles per microsecond
  for (const auto& b : g_chip.block)
    for (const auto& sm : b.sm)
      if (sm.enabled) rate += kSysMhz / sm.cfg.clkdiv;
  if (rate == 0) return;
  const double virtualUs =
      std::min<double>((double)elapsed, kPioBudgetCycles / rate);
  try {
    for (double t = 0; t < virtualUs; t += 1.0) {
      g_chip.Run(kSysMhz);
      DeliverPioInterrupts();
    }
  } catch (const pio::PioUnsupported& e) {
    fprintf(
        stderr,
        "PIO mode: unsupported instruction, extend sim/pio/PioEngine.cpp: %s\n",
        e.what());
    _exit(4);
  }
}

namespace sim {

void Install(const Hooks& hooks) { g_hooks = hooks; }
Hooks& HooksForNeoPixel() { return g_hooks; }
void SetBoardAddress(uint8_t address) { g_address = address; }
void SetResetState(bool watchdogCaused, uint32_t scratch3, uint32_t chipReset) {
  g_watchdogCaused = watchdogCaused;
  g_simWatchdogHw.scratch[3] = scratch3;
  g_simChipResetHw.chip_reset = chipReset;
}
void SetCore(unsigned int core) { t_core = core; }

uint64_t NowUs() {
  return (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now() - g_start)
      .count();
}

void BusReceive(const uint8_t* data, size_t size) {
  for (size_t i = 0; i < size; i++) {
    const size_t head = g_rxHead.load(std::memory_order_relaxed);
    // A closed UART hears nothing (a board still booting); that is no
    // overflow. A full FIFO loses the byte, as on the chip.
    if (!g_rxOpen) continue;
    if (RxLevel() >= g_rxCapacity) {
      g_rxDropped++;
      continue;
    }
    g_rxRing[head % kRxRing] = data[i];
    g_rxHead.store(head + 1, std::memory_order_release);
  }
  {
    std::lock_guard<std::mutex> lock(g_rxWakeMutex);
    g_rxArrivals++;
  }
  g_rxCv.notify_all();
}

// Waits for bytes the firmware has not been woken for yet; returning at once
// while a partial frame sits in the FIFO would spin the main loop.
bool WaitForBusBytes(uint32_t us) {
  static uint64_t seen = 0;
  std::unique_lock<std::mutex> lock(g_rxWakeMutex);
  if (g_rxArrivals == seen) {
    g_rxCv.wait_for(lock, std::chrono::microseconds(us),
                    [] { return g_rxArrivals != seen; });
  }
  seen = g_rxArrivals;
  return RxLevel() > 0;
}

uint32_t BusRxDropped() { return g_rxDropped; }

// An input that changes is sampled at once, as the PIO would within
// microseconds, rather than on the next tick: a tick that comes late on a busy
// host would otherwise stretch a glitch past a debounce window.
static void SampleNow() {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  if (g_pioMode) {
    RunPio(20);
  } else {
    PioTick();
  }
}

void SetInputLevel(uint8_t pin, bool high) {
  g_pins.SetInput(pin, high);
  SampleNow();
}

bool InputLevel(uint8_t pin) {
  if (g_pioMode) {
    std::lock_guard<std::recursive_mutex> irq(g_irq);
    return (g_chip.Levels() >> pin) & 1u;
  }
  return (Levels() >> pin) & 1u;
}

void SetMatrixGeometry(uint8_t rows, bool activeLow) {
  g_pins.SetMatrixGeometry(rows, activeLow);
}
void SetMatrixClosed(uint8_t position, bool closed) {
  g_pins.SetMatrixClosed(position, closed);
  SampleNow();
}
void SetDiodes(bool fitted) { g_pins.SetDiodes(fitted); }

void SetPioMode(bool on) {
  g_pioMode = on;
  g_chip.model = &g_pins;
  if (kProfile.has(ppuc::board::kCapLampMatrix)) {
    // The lamp matrix's pads, as its program drives them, go where the FIFO
    // mode's column words go.
    g_chip.onOutputs = [](uint32_t values, uint32_t driven) {
      if (g_hooks.lampWord)
        g_hooks.lampWord(values & driven & kProfile.lampPins);
    };
  }
}

bool PioMode() { return g_pioMode; }

void PioTick() {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  if (g_pioMode) {
    RunPio();
    return;
  }
  const uint64_t now = NowUs();
  for (uint8_t b = 0; b < NUM_PIOS; b++) {
    for (uint8_t i = 0; i < NUM_PIO_STATE_MACHINES; i++) {
      StateMachine& s = g_blocks[b].sm[i];
      if (!s.enabled) continue;
      switch (s.role) {
        case Role::kSwitches4:
        case Role::kSwitches8:
        case Role::kSwitches16: {
          // The reader compares its pins with the last word the firmware put
          // (all ones before the first) and, when they differ, pushes them,
          // raises IRQ 1 and blocks on `pull` until the firmware puts the new
          // baseline (SwitchesPIO/*.pio).
          const uint32_t mask = SwitchReaderMask(s.role);
          const uint32_t raw = (Levels() >> s.config.inBase) & mask;
          if (!s.rx.empty() || s.havePushed) break;
          if (s.haveBaseline && raw == s.baseline) break;
          PushAndInterrupt(b, i, raw, 1);
          break;
        }
        case Role::kMatrixRows: {
          const uint32_t word = MatrixRowsWord();
          if (s.havePushed && word == s.lastPushed) break;
          PushAndInterrupt(b, i, word, 0);
          break;
        }
        case Role::kStrobedMatrix: {
          // One scan of every strobe per tick; the decoder wants two scans of
          // a column to agree.
          for (uint8_t column = 0; column < kProfile.strobedMatrix.strobes;
               column++) {
            PushAndInterrupt(b, i, StrobedWord(column), 0);
          }
          break;
        }
        case Role::kLampMatrix: {
          // One column slot is 252 us on and 14 us off (LampMatrix.pio).
          constexpr uint64_t kSlotUs = 266;
          if (s.nextWordUs == 0) s.nextWordUs = now;
          while (!s.tx.empty() && s.nextWordUs <= now) {
            const uint32_t word = s.tx.front();
            s.tx.pop_front();
            if (g_hooks.lampWord) g_hooks.lampWord(word << s.config.outBase);
            s.nextWordUs += kSlotUs;
          }
          if (s.tx.empty() && s.nextWordUs < now) {
            // Unfed, the program drives everything low by itself.
            if (g_hooks.lampWord) g_hooks.lampWord(0);
            s.nextWordUs = now;
          }
          break;
        }
        default:
          break;
      }
    }
  }
}

}  // namespace sim

// ============================================================================
// Arduino core
// ============================================================================

HardwareSerial Serial(0);
HardwareSerial Serial1(1);
RP2040Sim rp2040;
uart_inst_t g_simUart0 = {{0}};
watchdog_hw_t g_simWatchdogHw = {};
vreg_and_chip_reset_hw_t g_simChipResetHw = {};
pio_hw_t g_simPio[NUM_PIOS] = {{0, 0}, {0, 1}};

uint32_t millis() { return (uint32_t)(sim::NowUs() / 1000u); }
uint32_t micros() { return (uint32_t)sim::NowUs(); }
void delay(uint32_t ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
// Short waits spin, as they do on the chip: the firmware times its RS485
// turnaround with them, and a sleep of a few hundred microseconds can take a
// millisecond or more on a busy host.
static void WaitUs(uint64_t us) {
  if (us > 2000) {
    std::this_thread::sleep_for(std::chrono::microseconds(us));
    return;
  }
  const uint64_t end = sim::NowUs() + us;
  while (sim::NowUs() < end) {
  }
}

void delayMicroseconds(uint32_t us) { WaitUs(us); }
void yield() { std::this_thread::yield(); }

long random(long max) { return max <= 0 ? 0 : rand() % max; }
long random(long min, long max) {
  return max <= min ? min : min + rand() % (max - min);
}
void randomSeed(unsigned long seed) { srand((unsigned)seed); }

unsigned int get_core_num() { return t_core; }

void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t value) {
  if (g_hooks.pinChanged) g_hooks.pinChanged(pin, value ? 1 : 0, 1);
}

int digitalRead(uint8_t pin) { return sim::InputLevel(pin) ? HIGH : LOW; }

void analogWrite(uint8_t pin, int value) {
  if (g_hooks.pinChanged)
    g_hooks.pinChanged(pin, (uint32_t)std::max(0, value), g_analogRange);
}

// The address ladder on GPIO 28: the value IOBoardController's
// decodeBoardSelectorValue() turns into the configured address.
int analogRead(uint8_t pin) {
  if (pin == 28) return (int)((16 - g_address) * 58.46 + 0.5);
  return 0;
}

void analogWriteFreq(uint32_t) {}
void analogWriteRange(uint32_t range) { g_analogRange = range; }
void analogWriteResolution(int bits) { g_analogRange = (1u << bits) - 1u; }

void HardwareSerial::begin(unsigned long) {
  if (m_id == 1) g_rxOpen = true;
}

void HardwareSerial::end() {
  if (m_id != 1) return;
  g_rxOpen = false;
  g_rxTail.store(g_rxHead.load(std::memory_order_acquire),
                 std::memory_order_release);
}

int HardwareSerial::available() { return m_id == 1 ? (int)RxLevel() : 0; }

int HardwareSerial::read() {
  if (m_id != 1 || RxLevel() == 0) return -1;
  const size_t tail = g_rxTail.load(std::memory_order_relaxed);
  const uint8_t b = g_rxRing[tail % kRxRing];
  g_rxTail.store(tail + 1, std::memory_order_release);
  return b;
}

int HardwareSerial::peek() {
  if (m_id != 1 || RxLevel() == 0) return -1;
  return g_rxRing[g_rxTail.load(std::memory_order_relaxed) % kRxRing];
}

void HardwareSerial::flush() {}

size_t HardwareSerial::write(uint8_t b) { return write(&b, 1); }

size_t HardwareSerial::write(const uint8_t* buffer, size_t size) {
  if (m_id == 1) {
    if (g_hooks.busTx) g_hooks.busTx(buffer, size);
  } else {
    fwrite(buffer, 1, size, stderr);
  }
  return size;
}

bool HardwareSerial::setFIFOSize(size_t size) {
  if (m_id == 1) g_rxCapacity = size < kRxRing ? size : kRxRing;
  return true;
}

extern void setup1();
extern void loop1();

void RP2040Sim::restartCore1() {
  std::thread([] {
    sim::SetCore(1);
    setup1();
    for (;;) {
      loop1();
      // Core 1 only animates; a pass every half millisecond is more than the
      // effects need and keeps a dozen simulated boards off the host's CPU.
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }).detach();
}

void RP2040Sim::reboot() {
  if (g_hooks.reboot)
    g_hooks.reboot(g_simWatchdogHw.scratch[3], true, "rp2040.reboot");
  _exit(3);
}

// ============================================================================
// Pico SDK
// ============================================================================

absolute_time_t get_absolute_time() { return sim::NowUs(); }
void sleep_us(uint64_t us) {
  std::this_thread::sleep_for(std::chrono::microseconds(us));
}
void sleep_ms(uint32_t ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
void busy_wait_us(uint64_t us) { WaitUs(us); }

bool add_repeating_timer_us(int64_t delay_us,
                            repeating_timer_callback_t callback,
                            void* user_data, struct repeating_timer* out) {
  auto stop = std::make_shared<std::atomic<bool>>(false);
  int id;
  {
    std::lock_guard<std::mutex> lock(g_timerMutex);
    id = g_nextTimerId++;
    g_timerStops[id] = stop;
  }
  out->delay_us = delay_us;
  out->user_data = user_data;
  out->callback = callback;
  out->simId = id;
  const uint64_t period = (uint64_t)(delay_us < 0 ? -delay_us : delay_us);
  std::thread([stop, out, period] {
    uint64_t next = sim::NowUs() + period;
    while (!*stop) {
      const uint64_t now = sim::NowUs();
      if (now < next)
        std::this_thread::sleep_for(std::chrono::microseconds(next - now));
      std::lock_guard<std::recursive_mutex> irq(g_irq);
      if (*stop) break;
      if (!out->callback(out)) break;
      next += period;
      if (next < sim::NowUs()) next = sim::NowUs() + period;
    }
  }).detach();
  return true;
}

bool cancel_repeating_timer(struct repeating_timer* timer) {
  std::lock_guard<std::mutex> lock(g_timerMutex);
  const auto it = g_timerStops.find(timer->simId);
  if (it == g_timerStops.end()) return false;
  *it->second = true;
  g_timerStops.erase(it);
  return true;
}

uint32_t save_and_disable_interrupts() {
  g_irq.lock();
  return 1;
}

void restore_interrupts(uint32_t) { g_irq.unlock(); }

void irq_set_exclusive_handler(unsigned int num, irq_handler_t handler) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_irqHandlers[(int)num] = handler;
}

void irq_remove_handler(unsigned int num, irq_handler_t handler) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  const auto it = g_irqHandlers.find((int)num);
  if (it != g_irqHandlers.end() && it->second == handler)
    g_irqHandlers.erase(it);
}

void irq_set_enabled(unsigned int num, bool enabled) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_irqEnabled[(int)num] = enabled;
}

void watchdog_reboot(uint32_t, uint32_t, uint32_t) {
  if (g_hooks.reboot)
    g_hooks.reboot(g_simWatchdogHw.scratch[3], true, "watchdog_reboot");
  _exit(3);
}

void watchdog_enable(uint32_t delayMs, bool) {
  g_hwWatchdogDelayMs = delayMs;
  g_hwWatchdogFedUs = sim::NowUs();
  if (g_hwWatchdogEnabled.exchange(true)) return;
  std::thread([] {
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      if (sim::NowUs() - g_hwWatchdogFedUs >
          (uint64_t)g_hwWatchdogDelayMs * 1000u) {
        if (g_hooks.reboot)
          g_hooks.reboot(g_simWatchdogHw.scratch[3], true, "hardware watchdog");
        _exit(3);
      }
    }
  }).detach();
}

void watchdog_update() { g_hwWatchdogFedUs = sim::NowUs(); }
bool watchdog_caused_reboot() { return g_watchdogCaused; }
bool watchdog_enable_caused_reboot() { return g_watchdogCaused; }

void gpio_init(uint) {}
void gpio_put(uint gpio, bool value) {
  if (g_hooks.pinChanged) g_hooks.pinChanged((uint8_t)gpio, value ? 1 : 0, 1);
}
bool gpio_get(uint gpio) { return sim::InputLevel((uint8_t)gpio); }
void gpio_set_dir(uint, bool) {}
void gpio_set_function(uint gpio, enum gpio_function fn) {
  // A pad taken from the PIO (the watchdog's forced low) no longer carries
  // what a state machine drives.
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  const uint32_t bit = 1u << gpio;
  g_chip.block[0].pinsOwned &= ~bit;
  g_chip.block[1].pinsOwned &= ~bit;
  if (fn == GPIO_FUNC_PIO0) g_chip.block[0].pinsOwned |= bit;
  if (fn == GPIO_FUNC_PIO1) g_chip.block[1].pinsOwned |= bit;
}
void gpio_pull_up(uint) {}
void gpio_pull_down(uint) {}
void gpio_disable_pulls(uint) {}

// --- PIO --------------------------------------------------------------------

PIO pio_get_instance(uint instance) { return &g_simPio[instance]; }

// Both modes keep the instruction memory's bookkeeping and the role of every
// state machine; the PIO mode also hands everything to the interpreter, whose
// FIFOs are then the ones the firmware talks to.

static uint32_t ProgramMask(uint offset, uint8_t length) {
  const uint32_t bits = length >= 32 ? 0xFFFFFFFFu : ((1u << length) - 1u);
  return bits << offset;
}

bool pio_can_add_program(PIO pio, const pio_program_t* program) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  const PioBlock& block = g_blocks[pio->index];
  for (uint offset = 0; offset + program->length <= PIO_INSTRUCTION_COUNT;
       offset++) {
    if ((block.used & ProgramMask(offset, program->length)) == 0) return true;
  }
  return false;
}

uint pio_add_program(PIO pio, const pio_program_t* program) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  PioBlock& block = g_blocks[pio->index];
  // The SDK fills instruction memory from the top.
  for (int offset = PIO_INSTRUCTION_COUNT - program->length; offset >= 0;
       offset--) {
    const uint32_t mask = ProgramMask((uint)offset, program->length);
    if ((block.used & mask) == 0) {
      block.used |= mask;
      block.programAt[(uint)offset] = RoleOf(program);
      g_chip.block[pio->index].Load(program->instructions, program->length,
                                    (uint8_t)offset);
      return (uint)offset;
    }
  }
  return 0;
}

void pio_remove_program(PIO pio, const pio_program_t* program, uint offset) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  PioBlock& block = g_blocks[pio->index];
  block.used &= ~ProgramMask(offset, program->length);
  block.programAt.erase(offset);
}

int pio_claim_unused_sm(PIO pio, bool) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  for (int i = 0; i < NUM_PIO_STATE_MACHINES; i++) {
    StateMachine& s = g_blocks[pio->index].sm[i];
    if (!s.claimed) {
      s = StateMachine();
      s.claimed = true;
      return i;
    }
  }
  return -1;
}

void pio_sm_claim(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_blocks[pio->index].sm[sm].claimed = true;
}

void pio_sm_unclaim(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_blocks[pio->index].sm[sm] = StateMachine();
  g_chip.block[pio->index].SetEnabled((uint8_t)sm, false);
}

void pio_remove_program_and_unclaim_sm(const pio_program_t* program, PIO pio,
                                       uint sm, uint offset) {
  pio_remove_program(pio, program, offset);
  pio_sm_unclaim(pio, sm);
}

int pio_sm_init(PIO pio, uint sm, uint initialPc, const pio_sm_config* config) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  PioBlock& block = g_blocks[pio->index];
  StateMachine& s = block.sm[sm];
  s.enabled = false;
  s.config = *config;
  s.rx.clear();
  s.tx.clear();
  s.baseline = 0xFFFFFFFFu;  // the program starts with osr = ~0
  s.haveBaseline = true;
  s.havePushed = false;
  s.nextWordUs = 0;
  s.role = Role::kNone;
  // The program the state machine starts in is the one loaded at the highest
  // offset not above its initial PC.
  for (const auto& entry : block.programAt) {
    if (entry.first <= initialPc) s.role = entry.second;
  }
  g_chip.block[pio->index].SetEnabled((uint8_t)sm, false);
  g_chip.block[pio->index].Init((uint8_t)sm, (uint8_t)initialPc, *config);
  return 0;
}

void pio_sm_set_enabled(PIO pio, uint sm, bool enabled) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_blocks[pio->index].sm[sm].enabled = enabled;
  if (g_pioMode) g_chip.block[pio->index].SetEnabled((uint8_t)sm, enabled);
}

void pio_gpio_init(PIO pio, uint pin) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  const uint32_t bit = 1u << pin;
  g_chip.block[pio->index].pinsOwned |= bit;
  g_chip.block[pio->index ^ 1].pinsOwned &= ~bit;
}

void pio_sm_set_consecutive_pindirs(PIO, uint, uint pinBase, uint pinCount,
                                    bool isOut) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  uint32_t driven = g_chip.driven;
  for (uint i = 0; i < pinCount; i++) {
    const uint32_t bit = 1u << ((pinBase + i) & 31);
    driven = isOut ? (driven | bit) : (driven & ~bit);
  }
  g_chip.SetPadOutputs(g_chip.values, driven);
}

void pio_sm_set_pindirs_with_mask(PIO, uint, uint32_t pinDirs,
                                  uint32_t pinMask) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_chip.SetPadOutputs(g_chip.values,
                       (g_chip.driven & ~pinMask) | (pinDirs & pinMask));
}

void pio_sm_set_pins_with_mask(PIO pio, uint sm, uint32_t pinValues,
                               uint32_t pinMask) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  if (g_pioMode) {
    g_chip.SetPadOutputs((g_chip.values & ~pinMask) | (pinValues & pinMask),
                         g_chip.driven);
    return;
  }
  if (g_blocks[pio->index].sm[sm].role == Role::kLampMatrix &&
      g_hooks.lampWord) {
    g_hooks.lampWord(pinValues & pinMask);
  }
}

void pio_sm_set_pins(PIO pio, uint sm, uint32_t pinValues) {
  pio_sm_set_pins_with_mask(pio, sm, pinValues, 0xFFFFFFFFu);
}

void pio_sm_clear_fifos(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  StateMachine& s = g_blocks[pio->index].sm[sm];
  s.rx.clear();
  s.tx.clear();
  g_chip.block[pio->index].ClearFifos((uint8_t)sm);
}

void pio_sm_restart(PIO, uint) {}

void pio_sm_exec(PIO pio, uint sm, uint instr) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  if (!g_pioMode) return;
  pio::StateMachine& s = g_chip.block[pio->index].sm[sm];
  s.execPending = true;
  s.execInstr = (uint16_t)instr;
}

namespace {

// The FIFOs the firmware sees: the interpreter's in PIO mode.
std::deque<uint32_t>& RxOf(PIO pio, uint sm) {
  return g_pioMode ? g_chip.block[pio->index].sm[sm].rx
                   : g_blocks[pio->index].sm[sm].rx;
}
std::deque<uint32_t>& TxOf(PIO pio, uint sm) {
  return g_pioMode ? g_chip.block[pio->index].sm[sm].tx
                   : g_blocks[pio->index].sm[sm].tx;
}
size_t RxCapacityOf(PIO pio, uint sm) {
  return g_pioMode ? g_chip.block[pio->index].sm[sm].rxCapacity()
                   : RxCapacity(g_blocks[pio->index].sm[sm]);
}
size_t TxCapacityOf(PIO pio, uint sm) {
  return g_pioMode ? g_chip.block[pio->index].sm[sm].txCapacity()
                   : TxCapacity(g_blocks[pio->index].sm[sm]);
}

}  // namespace

bool pio_sm_is_rx_fifo_empty(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return RxOf(pio, sm).empty();
}

bool pio_sm_is_rx_fifo_full(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return RxOf(pio, sm).size() >= RxCapacityOf(pio, sm);
}

bool pio_sm_is_tx_fifo_full(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return TxOf(pio, sm).size() >= TxCapacityOf(pio, sm);
}

bool pio_sm_is_tx_fifo_empty(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return TxOf(pio, sm).empty();
}

uint pio_sm_get_rx_fifo_level(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return (uint)RxOf(pio, sm).size();
}

uint pio_sm_get_tx_fifo_level(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  return (uint)TxOf(pio, sm).size();
}

uint32_t pio_sm_get(PIO pio, uint sm) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  std::deque<uint32_t>& rx = RxOf(pio, sm);
  if (rx.empty()) return 0;
  const uint32_t word = rx.front();
  rx.pop_front();
  return word;
}

uint32_t pio_sm_get_blocking(PIO pio, uint sm) {
  for (;;) {
    {
      std::lock_guard<std::recursive_mutex> irq(g_irq);
      std::deque<uint32_t>& rx = RxOf(pio, sm);
      if (!rx.empty()) {
        const uint32_t word = rx.front();
        rx.pop_front();
        return word;
      }
      // Called from an interrupt handler, the interpreter is waiting on the
      // same lock: advance it here.
      if (g_pioMode) {
        g_chip.Run(kSysMhz);
        continue;
      }
    }
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
}

void pio_sm_put(PIO pio, uint sm, uint32_t data) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  if (g_pioMode) {
    std::deque<uint32_t>& tx = TxOf(pio, sm);
    if (tx.size() < TxCapacityOf(pio, sm)) tx.push_back(data);
    return;
  }
  StateMachine& s = g_blocks[pio->index].sm[sm];
  switch (s.role) {
    case Role::kSwitches4:
    case Role::kSwitches8:
    case Role::kSwitches16:
      // The new baseline the reader compares its pins with.
      s.baseline = data;
      s.haveBaseline = true;
      s.havePushed = false;
      break;
    default:
      if (s.tx.size() < TxCapacity(s)) s.tx.push_back(data);
      break;
  }
}

void pio_sm_put_blocking(PIO pio, uint sm, uint32_t data) {
  for (;;) {
    {
      std::lock_guard<std::recursive_mutex> irq(g_irq);
      const bool counted =
          g_pioMode || g_blocks[pio->index].sm[sm].role == Role::kLampMatrix;
      if (!counted || TxOf(pio, sm).size() < TxCapacityOf(pio, sm)) {
        pio_sm_put(pio, sm, data);
        return;
      }
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
}

void pio_set_irq0_source_enabled(PIO pio, pio_interrupt_source_t source,
                                 bool enabled) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_blocks[pio->index].irqSource[0][source] = enabled;
}

void pio_set_irq1_source_enabled(PIO pio, pio_interrupt_source_t source,
                                 bool enabled) {
  std::lock_guard<std::recursive_mutex> irq(g_irq);
  g_blocks[pio->index].irqSource[1][source] = enabled;
}

// --- Queues
// -------------------------------------------------------------------

void queue_init(queue_t* q, uint32_t element_size, uint32_t element_count) {
  auto* impl = new QueueImpl();
  impl->elementSize = element_size;
  impl->capacity = element_count;
  q->impl = impl;
}

uint32_t queue_get_level(queue_t* q) {
  auto* impl = static_cast<QueueImpl*>(q->impl);
  std::lock_guard<std::mutex> lock(impl->mutex);
  return (uint32_t)impl->items.size();
}

bool queue_try_add(queue_t* q, const void* data) {
  auto* impl = static_cast<QueueImpl*>(q->impl);
  {
    std::lock_guard<std::mutex> lock(impl->mutex);
    if (impl->items.size() >= impl->capacity) return false;
    const auto* bytes = static_cast<const uint8_t*>(data);
    impl->items.emplace_back(bytes, bytes + impl->elementSize);
  }
  impl->cv.notify_all();
  return true;
}

bool queue_try_remove(queue_t* q, void* data) {
  auto* impl = static_cast<QueueImpl*>(q->impl);
  std::lock_guard<std::mutex> lock(impl->mutex);
  if (impl->items.empty()) return false;
  memcpy(data, impl->items.front().data(), impl->elementSize);
  impl->items.pop_front();
  impl->cv.notify_all();
  return true;
}

void queue_add_blocking(queue_t* q, const void* data) {
  auto* impl = static_cast<QueueImpl*>(q->impl);
  std::unique_lock<std::mutex> lock(impl->mutex);
  impl->cv.wait(lock, [impl] { return impl->items.size() < impl->capacity; });
  const auto* bytes = static_cast<const uint8_t*>(data);
  impl->items.emplace_back(bytes, bytes + impl->elementSize);
  impl->cv.notify_all();
}

void queue_remove_blocking(queue_t* q, void* data) {
  auto* impl = static_cast<QueueImpl*>(q->impl);
  std::unique_lock<std::mutex> lock(impl->mutex);
  impl->cv.wait(lock, [impl] { return !impl->items.empty(); });
  memcpy(data, impl->items.front().data(), impl->elementSize);
  impl->items.pop_front();
  impl->cv.notify_all();
}
