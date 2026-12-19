#pragma once

// The pads of a simulated board as its inputs read them (docs/SIMULATOR.md).
//
// Logical states only: a switch is closed or open, a line is driven or pulled.
// Line settling, the latching of IO_16_8_1's inputs 13-16 and other electrical
// effects are out of scope.
//
// Used in both modes: in PIO mode the interpreter asks for pad levels given
// what its state machines drive; in FIFO mode the HAL builds the words the
// matrix programs would push from RowsSeenFromColumn(), so both see the same
// switches, ghosts included.

#include <stdint.h>

#include <mutex>

#include "PPUCBoardTypes.h"
#include "PioEngine.h"

namespace pio {

class BoardPins : public PinModel {
 public:
  explicit BoardPins(const ppuc::board::Profile& profile) : m_profile(profile) {
    // Every switch starts open.
    m_inputs = profile.inputsActiveHigh ? 0u : 0xFFFFFFFFu;
  }

  // A dedicated input's level.
  void SetInput(uint8_t pin, bool high) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_inputs = high ? (m_inputs | (1u << pin)) : (m_inputs & ~(1u << pin));
  }
  bool Input(uint8_t pin) {
    std::lock_guard<std::mutex> lock(m_mutex);
    return (m_inputs >> pin) & 1u;
  }

  void SetMatrixGeometry(uint8_t rows, bool activeLow) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_rows = rows;
    m_activeLow = activeLow;
  }
  void SetMatrixClosed(uint8_t position, bool closed) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_closed[position] = closed;
  }
  // Without diodes a current finds every path through closed switches, which
  // is what makes a ghost: three corners of a rectangle closed light the
  // fourth.
  void SetDiodes(bool fitted) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_diodes = fitted;
  }
  uint8_t rows() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_rows;
  }
  bool activeLow() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_activeLow;
  }

  // The rows a selected column sees: one bit per row, 1 = connected to it.
  uint32_t RowsSeenFromColumn(uint8_t column) {
    std::lock_guard<std::mutex> lock(m_mutex);
    return RowsSeen(1u << column);
  }

  uint32_t Levels(uint32_t values, uint32_t driven) override {
    std::lock_guard<std::mutex> lock(m_mutex);
    uint32_t levels = m_inputs;
    const auto& m = m_profile.matrix;
    const auto& st = m_profile.strobedMatrix;
    if (m.columns && m_rows) {
      // IO_16_8_1: the columns sit directly above the rows. Active-low: the
      // selected column is driven low and a row it reaches is pulled low;
      // active-high the other way round.
      uint32_t selected = 0;
      for (uint8_t c = 0; c < m.columns; c++) {
        const uint8_t pin = (uint8_t)(m.columnsBasePin + c);
        const bool isDriven = (driven >> pin) & 1u;
        const bool high = (values >> pin) & 1u;
        if (isDriven && high != m_activeLow) selected |= 1u << c;
      }
      const uint32_t reached = RowsSeen(selected);
      const uint8_t rowsBase = (uint8_t)(m.columnsBasePin - m_rows);
      for (uint8_t r = 0; r < m_rows; r++) {
        const uint32_t bit = 1u << (rowsBase + r);
        const bool connected = (reached >> r) & 1u;
        // Pulled to the idle level, pulled the other way by a reached row.
        const bool level = m_activeLow ? !connected : connected;
        levels = level ? (levels | bit) : (levels & ~bit);
      }
    } else if (st.strobes && m_rows) {
      // IO_16x8_matrix: a strobe is driven high; a return reaches the
      // comparator as high, or low with activeLow.
      uint32_t selected = 0;
      for (uint8_t c = 0; c < st.strobes; c++) {
        const uint8_t pin = st.strobePins[c];
        if (((driven >> pin) & 1u) && ((values >> pin) & 1u))
          selected |= 1u << c;
      }
      const uint32_t reached = RowsSeen(selected);
      for (uint8_t r = 0; r < st.maxReturns; r++) {
        const uint32_t bit = 1u << (st.returnsBasePin + r);
        const bool connected = r < m_rows && ((reached >> r) & 1u);
        const bool level = m_activeLow ? !connected : connected;
        levels = level ? (levels | bit) : (levels & ~bit);
      }
    }
    // A pad that is driven reads what it drives.
    return (levels & ~driven) | (values & driven);
  }

 private:
  uint8_t columns() const {
    return m_profile.matrix.columns ? m_profile.matrix.columns
                                    : m_profile.strobedMatrix.strobes;
  }

  // Rows connected to any of the selected columns. Caller holds m_mutex.
  uint32_t RowsSeen(uint32_t selectedColumns) const {
    const uint8_t cols = columns();
    if (!m_rows || !cols) return 0;
    if (m_diodes) {
      uint32_t rows = 0;
      for (uint8_t c = 0; c < cols; c++) {
        if (!((selectedColumns >> c) & 1u)) continue;
        for (uint8_t r = 0; r < m_rows; r++)
          if (m_closed[c * m_rows + r]) rows |= 1u << r;
      }
      return rows;
    }
    // Spread from the selected columns through closed switches until nothing
    // new is reached.
    uint32_t colsReached = selectedColumns;
    uint32_t rowsReached = 0;
    for (bool grew = true; grew;) {
      grew = false;
      for (uint8_t c = 0; c < cols; c++) {
        for (uint8_t r = 0; r < m_rows; r++) {
          if (!m_closed[c * m_rows + r]) continue;
          const bool cIn = (colsReached >> c) & 1u;
          const bool rIn = (rowsReached >> r) & 1u;
          if (cIn && !rIn) rowsReached |= 1u << r, grew = true;
          if (rIn && !cIn) colsReached |= 1u << c, grew = true;
        }
      }
    }
    return rowsReached;
  }

  const ppuc::board::Profile m_profile;
  std::mutex m_mutex;
  uint32_t m_inputs;
  uint8_t m_rows = 0;
  bool m_activeLow = false;
  bool m_diodes = true;
  bool m_closed[256] = {false};
};

}  // namespace pio
