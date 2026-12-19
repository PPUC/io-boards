#pragma once

// Arduino core for the board simulator (docs/SIMULATOR.md).
//
// The firmware is compiled unchanged against this; everything here is the
// part of the Arduino-Pico core that src/ and the pinned WS2812FX and WavePWM
// libraries use, backed by SimHal.cpp instead of an RP2040.

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <cstddef>
#include <type_traits>

#include "pico/time.h"

using byte = uint8_t;
using word = uint16_t;
using boolean = bool;
using uint = unsigned int;

inline uint16_t makeWord(uint16_t w) { return w; }
inline uint16_t makeWord(uint8_t h, uint8_t l) {
  return (uint16_t)((h << 8) | l);
}
#define word(...) makeWord(__VA_ARGS__)

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define LED_BUILTIN 25
#define DEC 10
#define HEX 16
#define OCT 8
#define BIN 2
inline void tight_loop_contents() {}

#define PROGMEM
#define PGM_P const char*
#define F(s) (s)
#define pgm_read_byte(addr) (*(const uint8_t*)(addr))
#define pgm_read_word(addr) (*(const uint16_t*)(addr))
#define pgm_read_dword(addr) (*(const uint32_t*)(addr))
#define pgm_read_ptr(addr) (*(void* const*)(addr))
#define __not_in_flash_func(f) f
#define __not_in_flash(x)
#define __time_critical_func(f) f
#define __FlashStringHelper char
#define FPSTR(p) (p)

#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886

// Function templates, not macros: a min/max macro breaks libstdc++ (see
// test/stubs/Arduino.h).
template <typename T, typename U>
constexpr typename std::common_type<T, U>::type min(T a, U b) {
  return a < b ? a : b;
}
template <typename T, typename U>
constexpr typename std::common_type<T, U>::type max(T a, U b) {
  return a > b ? a : b;
}
template <typename T, typename L, typename H>
constexpr T constrain(T x, L lo, H hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
inline long map(long x, long inMin, long inMax, long outMin, long outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

long random(long max);
long random(long min, long max);
void randomSeed(unsigned long seed);

// --- Time -------------------------------------------------------------------
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void yield();

// --- GPIO -------------------------------------------------------------------
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
void analogWrite(uint8_t pin, int value);
int analogRead(uint8_t pin);
void analogWriteFreq(uint32_t freq);
void analogWriteRange(uint32_t range);
void analogWriteResolution(int bits);

unsigned int get_core_num();

// --- Serial -----------------------------------------------------------------
class Print {
 public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t b) = 0;
  virtual size_t write(const uint8_t* buffer, size_t size) {
    size_t n = 0;
    while (size--) n += write(*buffer++);
    return n;
  }
  size_t print(const char* s) { return write((const uint8_t*)s, strlen(s)); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(long v, int base = 10) { return printNumber(v, base); }
  size_t print(unsigned long v, int base = 10) {
    return printUnsigned(v, base);
  }
  size_t print(int v, int base = 10) { return printNumber(v, base); }
  size_t print(unsigned int v, int base = 10) { return printUnsigned(v, base); }
  size_t print(double v, int digits = 2) {
    char b[48];
    snprintf(b, sizeof(b), "%.*f", digits, v);
    return print(b);
  }
  size_t println() { return print("\n"); }
  template <typename T>
  size_t println(T v) {
    return print(v) + println();
  }
  template <typename T>
  size_t println(T v, int base) {
    return print(v, base) + println();
  }

 private:
  size_t printNumber(long v, int base) {
    char b[40];
    if (base == 16)
      snprintf(b, sizeof(b), "%lx", v);
    else
      snprintf(b, sizeof(b), "%ld", v);
    return print(b);
  }
  size_t printUnsigned(unsigned long v, int base) {
    char b[40];
    if (base == 16)
      snprintf(b, sizeof(b), "%lx", v);
    else if (base == 2) {
      int i = 0;
      char t[40];
      do {
        t[i++] = '0' + (v & 1);
        v >>= 1;
      } while (v && i < 39);
      for (int j = 0; j < i; j++) b[j] = t[i - 1 - j];
      b[i] = 0;
    } else
      snprintf(b, sizeof(b), "%lu", v);
    return print(b);
  }
};

// Serial1 is the board's end of the simulated RS485 bus (SimHal.cpp); Serial
// is USB, which only a PPUC_USB_DEBUG build uses, and goes to stderr.
class HardwareSerial : public Print {
 public:
  explicit HardwareSerial(int id) : m_id(id) {}
  void begin(unsigned long baud);
  void end();
  int available();
  int read();
  int peek();
  void flush();
  size_t write(uint8_t b) override;
  size_t write(const uint8_t* buffer, size_t size) override;
  using Print::write;
  bool setTX(uint8_t) { return true; }
  bool setRX(uint8_t) { return true; }
  bool setFIFOSize(size_t size);
  explicit operator bool() const { return true; }

 private:
  int m_id;
};

extern HardwareSerial Serial;
extern HardwareSerial Serial1;

// The core's handle on the two cores.
class RP2040Sim {
 public:
  void restartCore1();
  void idleOtherCore() {}
  void resumeOtherCore() {}
  void reboot();
};
extern RP2040Sim rp2040;
