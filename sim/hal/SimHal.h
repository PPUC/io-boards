#pragma once

// What the simulated board's harness (sim/board/SimBoard.cpp) sees of the
// HAL: the hooks through which the firmware's outputs leave the "chip", and
// the calls through which the simulator moves its inputs.

#include <stddef.h>
#include <stdint.h>

#include <functional>

namespace sim {

struct Hooks {
  // Bytes the board puts on the RS485 bus.
  std::function<void(const uint8_t* data, size_t size)> busTx;
  // An output pin changed: analogWrite (value 0..range), digitalWrite or
  // gpio_put (value 0/1, range 1).
  std::function<void(uint8_t pin, uint32_t value, uint32_t range)> pinChanged;
  // A WS2812 string was shown: its buffer as the strip stores it.
  std::function<void(int16_t pin, const uint8_t* pixels, uint16_t numBytes,
                     uint8_t rOffset, uint8_t gOffset, uint8_t bOffset,
                     uint8_t wOffset)>
      ledShow;
  // The lamp matrix program put one column word on its pins.
  std::function<void(uint32_t pinsHigh)> lampWord;
  // The board reboots: the harness reports it and ends the process.
  std::function<void(uint32_t scratch3, bool byWatchdog, const char* why)>
      reboot;
};

void Install(const Hooks& hooks);
// For the Adafruit_NeoPixel stand-in.
Hooks& HooksForNeoPixel();

// Before setup(): the ADC value of the address ladder, and what the reset
// registers say about the last start.
void SetBoardAddress(uint8_t address);
void SetResetState(bool watchdogCaused, uint32_t scratch3, uint32_t chipReset);

// Which "core" the calling thread is.
void SetCore(unsigned int core);

// Bytes arriving from the bus into Serial1's receive FIFO. Bytes beyond the
// FIFO size the firmware asked for are lost, as on the chip.
void BusReceive(const uint8_t* data, size_t size);
// Waits up to `us` for received bytes; true when there are some.
bool WaitForBusBytes(uint32_t us);
uint32_t BusRxDropped();

// Dedicated inputs: the level on a GPIO.
void SetInputLevel(uint8_t pin, bool high);
bool InputLevel(uint8_t pin);
// A matrix position (column * rows + row) closed or open, and the geometry
// the board was configured with. Used by the 4-column and the strobed matrix.
void SetMatrixGeometry(uint8_t rows, bool activeLow);
void SetMatrixClosed(uint8_t position, bool closed);
// Diodes at the matrix switches; without them, ghosts.
void SetDiodes(bool fitted);

// PIO mode: the state machines run the real programs on the interpreter in
// sim/pio/ (docs/SIMULATOR.md). Set before setup().
void SetPioMode(bool on);
bool PioMode();

// Runs the PIO state machines' share of the world once: switch readers
// report a changed input, the strobed matrix scans, the lamp matrix program
// takes the words due. Called about every millisecond.
void PioTick();

uint64_t NowUs();

}  // namespace sim
