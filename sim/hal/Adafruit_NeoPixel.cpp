// Adafruit_NeoPixel for the board simulator: see Adafruit_NeoPixel.h.
//
// The pixel buffer handling, the brightness arithmetic, ColorHSV() and
// gamma32() follow Adafruit_NeoPixel 1.15.5 (the PPUC fork pinned in
// platformio.ini, commit b1dc07a), Copyright Adafruit Industries, written by
// Phil "Paint Your Dragon" Burgess with contributions by PJRC, Michael Miller
// and others, licensed under the GNU Lesser General Public License, version 3
// or later (THIRD-PARTY-NOTICES.md). show() hands the buffer to the simulator
// instead of an RP2040 PIO program, and the gamma and sine tables are computed
// the way Adafruit generated theirs.

#include <Adafruit_NeoPixel.h>
#include <math.h>

#include "SimHal.h"

namespace {
uint8_t g_gamma[256];
uint8_t g_sine[256];
struct TableInit {
  TableInit() {
    for (int i = 0; i < 256; i++) {
      g_gamma[i] = (uint8_t)(pow(i / 255.0, 2.6) * 255.0 + 0.5);
      g_sine[i] = (uint8_t)(sin(i * 2.0 * M_PI / 256.0) * 127.5 + 128.0 - 0.5);
    }
  }
} g_tableInit;

}  // namespace

Adafruit_NeoPixel::Adafruit_NeoPixel(uint16_t n, int16_t p, neoPixelType t) {
  updateType(t);
  updateLength(n);
  setPin(p);
}

Adafruit_NeoPixel::Adafruit_NeoPixel() {}

Adafruit_NeoPixel::~Adafruit_NeoPixel() { free(pixels); }

void Adafruit_NeoPixel::begin() { begun = true; }

void Adafruit_NeoPixel::show() {
  if (!pixels) return;
  if (sim::HooksForNeoPixel().ledShow)
    sim::HooksForNeoPixel().ledShow(pin, pixels, numBytes, rOffset, gOffset,
                                    bOffset, wOffset);
  endTime = micros();
}

void Adafruit_NeoPixel::updateLength(uint16_t n) {
  free(pixels);
  numBytes = n * ((wOffset == rOffset) ? 3 : 4);
  if ((pixels = (uint8_t*)malloc(numBytes))) {
    memset(pixels, 0, numBytes);
    numLEDs = n;
  } else {
    numLEDs = numBytes = 0;
  }
}

void Adafruit_NeoPixel::updateType(neoPixelType t) {
  const bool oldThreeBytesPerPixel = (wOffset == rOffset);
  wOffset = (t >> 6) & 0b11;
  rOffset = (t >> 4) & 0b11;
  gOffset = (t >> 2) & 0b11;
  bOffset = t & 0b11;
  is800KHz = (t < 256);
  if (pixels) {
    const bool newThreeBytesPerPixel = (wOffset == rOffset);
    if (newThreeBytesPerPixel != oldThreeBytesPerPixel) updateLength(numLEDs);
  }
}

void Adafruit_NeoPixel::setPixelColor(uint16_t n, uint8_t r, uint8_t g,
                                      uint8_t b) {
  if (n >= numLEDs) return;
  if (brightness) {
    r = (r * brightness) >> 8;
    g = (g * brightness) >> 8;
    b = (b * brightness) >> 8;
  }
  uint8_t* p;
  if (wOffset == rOffset) {
    p = &pixels[n * 3];
  } else {
    p = &pixels[n * 4];
    p[wOffset] = 0;
  }
  p[rOffset] = r;
  p[gOffset] = g;
  p[bOffset] = b;
}

void Adafruit_NeoPixel::setPixelColor(uint16_t n, uint8_t r, uint8_t g,
                                      uint8_t b, uint8_t w) {
  if (n >= numLEDs) return;
  if (brightness) {
    r = (r * brightness) >> 8;
    g = (g * brightness) >> 8;
    b = (b * brightness) >> 8;
    w = (w * brightness) >> 8;
  }
  uint8_t* p;
  if (wOffset == rOffset) {
    p = &pixels[n * 3];
  } else {
    p = &pixels[n * 4];
    p[wOffset] = w;
  }
  p[rOffset] = r;
  p[gOffset] = g;
  p[bOffset] = b;
}

void Adafruit_NeoPixel::setPixelColor(uint16_t n, uint32_t c) {
  setPixelColor(n, (uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c,
                (uint8_t)(c >> 24));
}

void Adafruit_NeoPixel::fill(uint32_t c, uint16_t first, uint16_t count) {
  if (first >= numLEDs) return;
  uint16_t end;
  if (count == 0) {
    end = numLEDs;
  } else {
    end = first + count;
    if (end > numLEDs) end = numLEDs;
  }
  for (uint16_t i = first; i < end; i++) setPixelColor(i, c);
}

void Adafruit_NeoPixel::setBrightness(uint8_t b) {
  const uint8_t newBrightness = b + 1;
  if (newBrightness == brightness) return;
  const uint8_t oldBrightness = brightness - 1;
  uint16_t scale;
  if (oldBrightness == 0)
    scale = 0;
  else if (b == 255)
    scale = 65535 / oldBrightness;
  else
    scale = (((uint16_t)newBrightness << 8) - 1) / oldBrightness;
  for (uint16_t i = 0; i < numBytes; i++) pixels[i] = (pixels[i] * scale) >> 8;
  brightness = newBrightness;
}

uint32_t Adafruit_NeoPixel::getPixelColor(uint16_t n) const {
  if (n >= numLEDs) return 0;
  const uint8_t* p;
  if (wOffset == rOffset) {
    p = &pixels[n * 3];
    if (brightness) {
      return (((uint32_t)(p[rOffset] << 8) / brightness) << 16) |
             (((uint32_t)(p[gOffset] << 8) / brightness) << 8) |
             ((uint32_t)(p[bOffset] << 8) / brightness);
    }
    return ((uint32_t)p[rOffset] << 16) | ((uint32_t)p[gOffset] << 8) |
           p[bOffset];
  }
  p = &pixels[n * 4];
  if (brightness) {
    return (((uint32_t)(p[wOffset] << 8) / brightness) << 24) |
           (((uint32_t)(p[rOffset] << 8) / brightness) << 16) |
           (((uint32_t)(p[gOffset] << 8) / brightness) << 8) |
           ((uint32_t)(p[bOffset] << 8) / brightness);
  }
  return ((uint32_t)p[wOffset] << 24) | ((uint32_t)p[rOffset] << 16) |
         ((uint32_t)p[gOffset] << 8) | p[bOffset];
}

uint8_t Adafruit_NeoPixel::sine8(uint8_t x) { return g_sine[x]; }
uint8_t Adafruit_NeoPixel::gamma8(uint8_t x) { return g_gamma[x]; }

uint32_t Adafruit_NeoPixel::ColorHSV(uint16_t hue, uint8_t sat, uint8_t val) {
  uint8_t r, g, b;
  hue = (hue * 1530L + 32768) / 65536;
  if (hue < 510) {
    b = 0;
    if (hue < 255) {
      r = 255;
      g = hue;
    } else {
      r = 510 - hue;
      g = 255;
    }
  } else if (hue < 1020) {
    r = 0;
    if (hue < 765) {
      g = 255;
      b = hue - 510;
    } else {
      g = 1020 - hue;
      b = 255;
    }
  } else if (hue < 1530) {
    g = 0;
    if (hue < 1275) {
      r = hue - 1020;
      b = 255;
    } else {
      r = 255;
      b = 1530 - hue;
    }
  } else {
    r = 255;
    g = b = 0;
  }
  const uint32_t v1 = 1 + val;
  const uint16_t s1 = 1 + sat;
  const uint8_t s2 = 255 - sat;
  return ((((((r * s1) >> 8) + s2) * v1) & 0xff00) << 8) |
         (((((g * s1) >> 8) + s2) * v1) & 0xff00) |
         (((((b * s1) >> 8) + s2) * v1) >> 8);
}

uint32_t Adafruit_NeoPixel::gamma32(uint32_t x) {
  uint8_t* y = (uint8_t*)&x;
  for (uint8_t i = 0; i < 4; i++) y[i] = gamma8(y[i]);
  return x;
}

void Adafruit_NeoPixel::rainbow(uint16_t first_hue, int8_t reps,
                                uint8_t saturation, uint8_t bright,
                                bool gammify) {
  for (uint16_t i = 0; i < numLEDs; i++) {
    const uint16_t hue = first_hue + (i * reps * 65536) / numLEDs;
    uint32_t color = ColorHSV(hue, saturation, bright);
    if (gammify) color = gamma32(color);
    setPixelColor(i, color);
  }
}
