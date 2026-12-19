#include "PioEngine.h"

#include <algorithm>
#include <cstdio>

namespace pio {

namespace {

uint32_t Mask(uint8_t bits) {
  return bits >= 32 ? 0xFFFFFFFFu : ((1u << bits) - 1u);
}

uint32_t Rotr(uint32_t v, uint8_t n) {
  n &= 31;
  return n == 0 ? v : (v >> n) | (v << (32 - n));
}

uint32_t Reverse(uint32_t v) {
  uint32_t r = 0;
  for (int i = 0; i < 32; i++) {
    r = (r << 1) | (v & 1u);
    v >>= 1;
  }
  return r;
}

std::string Hex(uint16_t w) {
  char b[8];
  snprintf(b, sizeof(b), "0x%04x", w);
  return b;
}

}  // namespace

Chip::Chip() : block{Block(*this, 0), Block(*this, 1)} {}

void Chip::SetPadOutputs(uint32_t newValues, uint32_t newDriven) {
  if (newValues == values && newDriven == driven) return;
  values = newValues;
  driven = newDriven;
  if (onOutputs) onOutputs(values & Owned(), driven & Owned());
}

uint64_t Chip::TotalCycles() const {
  uint64_t total = 0;
  for (const auto& b : block)
    for (const auto& s : b.sm) total += s.cycles;
  return total;
}

void Chip::Run(double sysCycles) {
  const double end = now + sysCycles;
  for (auto& b : block)
    for (auto& s : b.sm)
      if (s.enabled && s.nextAt < now) s.nextAt = now;
  for (;;) {
    Block* nextBlock = nullptr;
    uint8_t nextSm = 0;
    double at = end;
    for (auto& b : block) {
      for (uint8_t i = 0; i < 4; i++) {
        const StateMachine& s = b.sm[i];
        if (s.enabled && s.nextAt < at) {
          at = s.nextAt;
          nextBlock = &b;
          nextSm = i;
        }
      }
    }
    if (!nextBlock) break;
    StateMachine& s = nextBlock->sm[nextSm];
    // A delay reads and writes nothing, so it is skipped in one go.
    if (s.delayLeft > 0) {
      s.nextAt += s.cfg.clkdiv * s.delayLeft;
      s.cycles += s.delayLeft;
      s.delayLeft = 0;
      continue;
    }
    now = at;
    nextBlock->Execute(nextSm);
    s.cycles++;
    s.nextAt += s.cfg.clkdiv;
  }
  now = end;
}

void Block::Load(const uint16_t* words, uint8_t length, uint8_t offset) {
  for (uint8_t i = 0; i < length; i++) {
    uint16_t w = words[i];
    if ((w >> 13) == 0)
      w = (uint16_t)((w & ~0x1Fu) | ((w + offset) & 0x1Fu));  // JMP
    instr[(offset + i) & 31] = w;
  }
}

void Block::Init(uint8_t i, uint8_t pc, const SmConfig& cfg) {
  StateMachine& s = sm[i];
  const bool enabled = s.enabled;
  s = StateMachine();
  s.enabled = enabled;
  s.cfg = cfg;
  s.pc = pc;
  s.nextAt = m_chip.now;
}

void Block::SetEnabled(uint8_t i, bool enabled) {
  if (enabled && !sm[i].enabled) sm[i].nextAt = m_chip.now;
  sm[i].enabled = enabled;
}

void Block::ClearFifos(uint8_t i) {
  sm[i].rx.clear();
  sm[i].tx.clear();
}

uint8_t Block::IrqIndex(uint8_t smIndex, uint8_t field) const {
  // REL: the low two bits are added to the state machine's number, modulo 4.
  if (field & 0x10)
    return (uint8_t)((field & 0x04) | (((field & 0x03) + smIndex) & 0x03));
  return field & 0x07;
}

void Block::WritePins(uint8_t base, uint8_t count, uint32_t data, bool dirs) {
  uint32_t values = m_chip.values;
  uint32_t driven = m_chip.driven;
  for (uint8_t i = 0; i < count; i++) {
    const uint32_t bit = 1u << ((base + i) & 31);
    const bool on = (data >> i) & 1u;
    if (dirs)
      driven = on ? (driven | bit) : (driven & ~bit);
    else
      values = on ? (values | bit) : (values & ~bit);
  }
  m_chip.SetPadOutputs(values, driven);
}

uint32_t Block::ReadPins(uint8_t base) const {
  return Rotr(m_chip.Levels(), base);
}

void Block::Execute(uint8_t i) {
  StateMachine& s = sm[i];
  uint16_t w;
  if (s.execPending) {
    w = s.execInstr;
    s.execPending = false;
  } else {
    w = instr[s.pc];
  }
  Exec(i, s, w);
}

void Block::Exec(uint8_t i, StateMachine& s, uint16_t w) {
  // Delay and side-set share bits 8-12.
  const uint8_t field = (w >> 8) & 0x1F;
  const uint8_t ssBits = s.cfg.sidesetBits;
  const uint8_t delayBits = (uint8_t)(5 - ssBits);
  const uint8_t delay = field & Mask(delayBits);
  if (ssBits) {
    const uint8_t side = field >> delayBits;
    if (!s.cfg.sidesetOptional) {
      WritePins(s.cfg.sidesetBase, ssBits, side, s.cfg.sidesetPindirs);
    } else if (side >> (ssBits - 1)) {
      WritePins(s.cfg.sidesetBase, ssBits - 1, side & Mask(ssBits - 1),
                s.cfg.sidesetPindirs);
    }
  }
  bool jumped = false;
  const bool stall = ExecInstr(i, s, w, jumped);
  if (stall) return;
  if (!jumped && !s.execPending) {
    s.pc = (s.pc == s.cfg.wrap) ? s.cfg.wrapTarget : (uint8_t)((s.pc + 1) & 31);
  }
  s.delayLeft = delay;
}

// Returns true when the instruction stalls.
bool Block::ExecInstr(uint8_t i, StateMachine& s, uint16_t w, bool& jumped) {
  const uint8_t op = w >> 13;
  switch (op) {
    case 0: {  // JMP
      const uint8_t cond = (w >> 5) & 7;
      bool take = false;
      switch (cond) {
        case 0:
          take = true;
          break;
        case 1:
          take = s.x == 0;
          break;
        case 2:
          take = s.x != 0;
          s.x--;
          break;
        case 3:
          take = s.y == 0;
          break;
        case 4:
          take = s.y != 0;
          s.y--;
          break;
        case 5:
          take = s.x != s.y;
          break;
        case 6:
          take = (m_chip.Levels() >> s.cfg.jmpPin) & 1u;
          break;
        case 7:
          take = s.osrCount < s.cfg.pullThreshold;
          break;
      }
      if (take) {
        s.pc = w & 0x1F;
        jumped = true;
      }
      return false;
    }
    case 1: {  // WAIT
      const uint8_t pol = (w >> 7) & 1;
      const uint8_t source = (w >> 5) & 3;
      const uint8_t index = w & 0x1F;
      bool level;
      switch (source) {
        case 0:
          level = (m_chip.Levels() >> index) & 1u;
          break;
        case 1:
          level = (m_chip.Levels() >> ((s.cfg.inBase + index) & 31)) & 1u;
          break;
        case 2: {
          const uint8_t flag = IrqIndex(i, index);
          level = (irqFlags >> flag) & 1u;
          if (level == (pol != 0) && pol) irqFlags &= (uint8_t)~(1u << flag);
          return level != (pol != 0);
        }
        default:
          throw PioUnsupported("wait with the reserved source 3 (" + Hex(w) +
                               ")");
      }
      return level != (pol != 0);
    }
    case 2: {  // IN
      const uint8_t source = (w >> 5) & 7;
      const uint8_t count = (w & 0x1F) ? (w & 0x1F) : 32;
      uint32_t data;
      switch (source) {
        case 0:
          data = ReadPins(s.cfg.inBase);
          if (m_chip.onPinRead) m_chip.onPinRead(m_chip.now);
          break;
        case 1:
          data = s.x;
          break;
        case 2:
          data = s.y;
          break;
        case 3:
          data = 0;
          break;
        case 6:
          data = s.isr;
          break;
        case 7:
          data = s.osr;
          break;
        default:
          throw PioUnsupported("in from the reserved source " +
                               std::to_string(source) + " (" + Hex(w) + ")");
      }
      if (s.cfg.autopush && s.isrCount + count >= s.cfg.pushThreshold &&
          s.rx.size() >= s.rxCapacity()) {
        return true;  // would push into a full FIFO
      }
      data &= Mask(count);
      if (s.cfg.inShiftRight) {
        s.isr = count == 32 ? data : (s.isr >> count) | (data << (32 - count));
      } else {
        s.isr = count == 32 ? data : (s.isr << count) | data;
      }
      s.isrCount = (uint8_t)std::min<int>(32, s.isrCount + count);
      if (s.cfg.autopush && s.isrCount >= s.cfg.pushThreshold) {
        s.rx.push_back(s.isr);
        s.isr = 0;
        s.isrCount = 0;
      }
      return false;
    }
    case 3: {  // OUT
      const uint8_t dest = (w >> 5) & 7;
      const uint8_t count = (w & 0x1F) ? (w & 0x1F) : 32;
      if (s.cfg.autopull && s.osrCount >= s.cfg.pullThreshold) {
        if (s.tx.empty()) return true;
        s.osr = s.tx.front();
        s.tx.pop_front();
        s.osrCount = 0;
      }
      uint32_t data;
      if (s.cfg.outShiftRight) {
        data = s.osr & Mask(count);
        s.osr = count == 32 ? 0 : s.osr >> count;
      } else {
        data = count == 32 ? s.osr : s.osr >> (32 - count);
        s.osr = count == 32 ? 0 : s.osr << count;
      }
      s.osrCount = (uint8_t)std::min<int>(32, s.osrCount + count);
      switch (dest) {
        case 0:
          WritePins(s.cfg.outBase, s.cfg.outCount, data, false);
          break;
        case 1:
          s.x = data;
          break;
        case 2:
          s.y = data;
          break;
        case 3:
          break;
        case 4:
          WritePins(s.cfg.outBase, s.cfg.outCount, data, true);
          break;
        case 5:
          s.pc = data & 0x1F;
          jumped = true;
          break;
        case 6:
          s.isr = data;
          s.isrCount = count;
          break;
        case 7:
          s.execPending = true;
          s.execInstr = (uint16_t)data;
          break;
      }
      return false;
    }
    case 4: {
      const bool pull = (w >> 7) & 1;
      const bool ifFlag = (w >> 6) & 1;
      const bool block = (w >> 5) & 1;
      if (w & 0x1F)
        throw PioUnsupported("push/pull with reserved bits set (" + Hex(w) +
                             ")");
      if (!pull) {  // PUSH
        if (ifFlag && s.isrCount < s.cfg.pushThreshold) return false;
        if (s.rx.size() >= s.rxCapacity()) {
          if (block) return true;
          // noblock into a full FIFO: the data is lost, the ISR still cleared.
        } else {
          s.rx.push_back(s.isr);
        }
        s.isr = 0;
        s.isrCount = 0;
        return false;
      }
      // PULL
      if (ifFlag && s.osrCount < s.cfg.pullThreshold) return false;
      if (s.tx.empty()) {
        if (block) return true;
        s.osr = s.x;  // noblock from an empty FIFO copies X
      } else {
        s.osr = s.tx.front();
        s.tx.pop_front();
      }
      s.osrCount = 0;
      return false;
    }
    case 5: {  // MOV
      const uint8_t dest = (w >> 5) & 7;
      const uint8_t oper = (w >> 3) & 3;
      const uint8_t source = w & 7;
      uint32_t v;
      switch (source) {
        case 0:
          v = ReadPins(s.cfg.inBase);
          break;
        case 1:
          v = s.x;
          break;
        case 2:
          v = s.y;
          break;
        case 3:
          v = 0;
          break;
        case 5: {
          const size_t level = s.cfg.movStatusRx ? s.rx.size() : s.tx.size();
          v = level < s.cfg.movStatusN ? 0xFFFFFFFFu : 0;
          break;
        }
        case 6:
          v = s.isr;
          break;
        case 7:
          v = s.osr;
          break;
        default:
          throw PioUnsupported("mov from the reserved source 4 (" + Hex(w) +
                               ")");
      }
      if (oper == 1)
        v = ~v;
      else if (oper == 2)
        v = Reverse(v);
      else if (oper == 3)
        throw PioUnsupported("mov with the reserved operation 3 (" + Hex(w) +
                             ")");
      switch (dest) {
        case 0:
          WritePins(s.cfg.outBase, s.cfg.outCount, v, false);
          break;
        case 1:
          s.x = v;
          break;
        case 2:
          s.y = v;
          break;
        case 4:
          s.execPending = true;
          s.execInstr = (uint16_t)v;
          break;
        case 5:
          s.pc = v & 0x1F;
          jumped = true;
          break;
        case 6:
          s.isr = v;
          s.isrCount = 0;
          break;
        case 7:
          s.osr = v;
          s.osrCount = 0;
          break;
        default:
          throw PioUnsupported("mov to the reserved destination 3 (" + Hex(w) +
                               ")");
      }
      return false;
    }
    case 6: {  // IRQ
      if (w & 0x80)
        throw PioUnsupported("irq with reserved bit 7 set (" + Hex(w) + ")");
      const bool clear = (w >> 6) & 1;
      const bool wait = (w >> 5) & 1;
      const uint8_t flag = IrqIndex(i, w & 0x1F);
      if (clear) {
        irqFlags &= (uint8_t)~(1u << flag);
        return false;
      }
      if (!wait) {
        irqFlags |= (uint8_t)(1u << flag);
        return false;
      }
      if (!s.irqWaiting) {
        irqFlags |= (uint8_t)(1u << flag);
        s.irqWaiting = true;
      }
      if ((irqFlags >> flag) & 1u) return true;
      s.irqWaiting = false;
      return false;
    }
    case 7: {  // SET
      const uint8_t dest = (w >> 5) & 7;
      const uint8_t data = w & 0x1F;
      switch (dest) {
        case 0:
          WritePins(s.cfg.setBase, s.cfg.setCount, data, false);
          break;
        case 1:
          s.x = data;
          break;
        case 2:
          s.y = data;
          break;
        case 4:
          WritePins(s.cfg.setBase, s.cfg.setCount, data, true);
          break;
        default:
          throw PioUnsupported("set to the reserved destination " +
                               std::to_string(dest) + " (" + Hex(w) + ")");
      }
      return false;
    }
  }
  return false;
}

}  // namespace pio
