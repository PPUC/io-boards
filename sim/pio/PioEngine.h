#pragma once

// A cycle-stepped interpreter for the RP2040's PIO (docs/SIMULATOR.md, "PIO
// mode"). It runs the instruction words pioasm made of src/IODevices/*/*.pio
// on a virtual clock: two blocks of four state machines, 32 instruction slots
// each, FIFOs, the eight IRQ flags, side-set, delays, autopush and autopull,
// and the pads they drive. All nine instructions are decoded; an encoding the
// RP2040 reserves throws PioUnsupported, so a program that outgrows this model
// fails loudly instead of passing unchecked.
//
// No Arduino, no pico-sdk: the board simulator's HAL and the PIO tests
// (sim/tests/pio_tests.cpp) both drive it.

#include <stdint.h>

#include <deque>
#include <functional>
#include <stdexcept>
#include <string>

namespace pio {

class PioUnsupported : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// What sm_config_* set, with the pico-sdk's defaults.
struct SmConfig {
  double clkdiv = 1.0;
  uint8_t wrapTarget = 0;
  uint8_t wrap = 31;
  uint8_t inBase = 0;
  uint8_t outBase = 0;
  uint8_t outCount = 32;
  uint8_t setBase = 0;
  uint8_t setCount = 5;
  uint8_t sidesetBase = 0;
  uint8_t sidesetBits = 0;  // including the enable bit when optional
  bool sidesetOptional = false;
  bool sidesetPindirs = false;
  uint8_t jmpPin = 0;
  bool inShiftRight = true;
  bool autopush = false;
  uint8_t pushThreshold = 32;
  bool outShiftRight = true;
  bool autopull = false;
  uint8_t pullThreshold = 32;
  bool joinRx = false;
  bool joinTx = false;
  bool movStatusRx = false;  // false: TX level, true: RX level
  uint8_t movStatusN = 0;
};

// The electrical side: given what the PIO blocks drive, the level of every
// pad as an input reads it.
class PinModel {
 public:
  virtual ~PinModel() = default;
  // `driven`: pads with an output enabled, `values`: their levels.
  virtual uint32_t Levels(uint32_t values, uint32_t driven) = 0;
};

struct StateMachine {
  bool enabled = false;
  SmConfig cfg;
  uint8_t pc = 0;
  uint32_t x = 0, y = 0, isr = 0, osr = 0;
  uint8_t isrCount = 0;
  uint8_t osrCount = 32;  // empty: the first autopull refills it
  uint32_t delayLeft = 0;
  bool execPending = false;
  uint16_t execInstr = 0;
  bool irqWaiting = false;  // an `irq wait` that has set its flag
  std::deque<uint32_t> rx, tx;
  double nextAt = 0;  // system clock cycle of its next cycle
  uint64_t cycles = 0;
  size_t rxCapacity() const { return cfg.joinRx ? 8 : (cfg.joinTx ? 0 : 4); }
  size_t txCapacity() const { return cfg.joinTx ? 8 : (cfg.joinRx ? 0 : 4); }
};

class Chip;

class Block {
 public:
  explicit Block(Chip& chip, uint8_t index) : m_chip(chip), m_index(index) {}

  uint16_t instr[32] = {0};
  uint8_t irqFlags = 0;
  StateMachine sm[4];
  uint32_t pinsOwned = 0;  // pads whose function is this block

  // Copies a program in at `offset`, relocating its jumps as pio_add_program()
  // does.
  void Load(const uint16_t* words, uint8_t length, uint8_t offset);
  void Init(uint8_t smIndex, uint8_t pc, const SmConfig& cfg);
  void SetEnabled(uint8_t smIndex, bool enabled);
  void ClearFifos(uint8_t smIndex);
  // One cycle of one state machine.
  void Execute(uint8_t smIndex);
  uint8_t index() const { return m_index; }

 private:
  void Exec(uint8_t smIndex, StateMachine& s, uint16_t w);
  bool ExecInstr(uint8_t smIndex, StateMachine& s, uint16_t w, bool& jumped);
  uint8_t IrqIndex(uint8_t smIndex, uint8_t field) const;
  void WritePins(uint8_t base, uint8_t count, uint32_t data, bool dirs);
  uint32_t ReadPins(uint8_t base) const;
  Chip& m_chip;
  uint8_t m_index;
};

class Chip {
 public:
  Chip();
  Block block[2];
  PinModel* model = nullptr;
  // Called when what the pads drive changes: (values, driven).
  std::function<void(uint32_t, uint32_t)> onOutputs;
  // Called for every `in pins`, with the system clock cycle (for the tests).
  std::function<void(double)> onPinRead;

  uint32_t values = 0;  // pad output levels written by PIO
  uint32_t driven = 0;  // pad output enables
  double now = 0;       // system clock cycles

  uint32_t Levels() {
    return model ? model->Levels(values, driven & Owned()) : ~0u;
  }
  uint32_t Owned() const { return block[0].pinsOwned | block[1].pinsOwned; }
  void SetPadOutputs(uint32_t newValues, uint32_t newDriven);

  // Runs every enabled state machine up to `now + sysCycles`, each at its
  // clock divider, in order of their next cycle.
  void Run(double sysCycles);
  // State machine cycles run, for budgeting.
  uint64_t TotalCycles() const;
};

}  // namespace pio
