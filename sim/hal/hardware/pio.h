#pragma once

// The RP2040's PIO, as far as the simulated board needs it.
//
// The PIO programs are not executed. What a state machine does for the
// firmware is modelled by its role, which SimHal.cpp recognises from the
// program loaded into it (the generated *.pio.h of src/): a switch reader
// pushes the levels of its input pins, a matrix scanner pushes rows or
// strobe samples, and the lamp matrix program consumes column words at the
// pace of its slot. The firmware's interrupt handlers, FIFO handling,
// debounce and decoding all run as on the chip.

#include <stdint.h>

#include "PioEngine.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

#ifndef PICO_PIO_VERSION
#define PICO_PIO_VERSION 0
#endif
#define NUM_PIOS 2
#define NUM_PIO_STATE_MACHINES 4
#define PIO_INSTRUCTION_COUNT 32

struct pio_program {
  const uint16_t* instructions;
  uint8_t length;
  int8_t origin;
  uint8_t pio_version;
};
typedef struct pio_program pio_program_t;

struct pio_hw_t {
  volatile uint32_t irq;
  uint8_t index;
};
typedef pio_hw_t* PIO;

extern pio_hw_t g_simPio[NUM_PIOS];
#define pio0 (&g_simPio[0])
#define pio1 (&g_simPio[1])

// The whole configuration, with the pico-sdk's defaults: the PIO mode's
// interpreter (sim/pio/PioEngine.h) runs from it, the FIFO mode reads the
// pins it names.
typedef pio::SmConfig pio_sm_config;

enum pio_fifo_join {
  PIO_FIFO_JOIN_NONE = 0,
  PIO_FIFO_JOIN_TX = 1,
  PIO_FIFO_JOIN_RX = 2
};
enum pio_mov_status_type { STATUS_TX_LESSTHAN = 0, STATUS_RX_LESSTHAN = 1 };

typedef enum pio_interrupt_source {
  pis_interrupt0 = 8,
  pis_interrupt1 = 9,
  pis_interrupt2 = 10,
  pis_interrupt3 = 11,
  pis_sm0_tx_fifo_not_full = 4,
  pis_sm1_tx_fifo_not_full = 5,
  pis_sm2_tx_fifo_not_full = 6,
  pis_sm3_tx_fifo_not_full = 7,
  pis_sm0_rx_fifo_not_empty = 0,
  pis_sm1_rx_fifo_not_empty = 1,
  pis_sm2_rx_fifo_not_empty = 2,
  pis_sm3_rx_fifo_not_empty = 3,
} pio_interrupt_source_t;

inline pio_sm_config pio_get_default_sm_config() { return pio_sm_config(); }
inline void sm_config_set_wrap(pio_sm_config* c, uint wrapTarget, uint wrap) {
  c->wrapTarget = (uint8_t)wrapTarget;
  c->wrap = (uint8_t)wrap;
}
inline void sm_config_set_in_pins(pio_sm_config* c, uint base) {
  c->inBase = (uint8_t)base;
}
inline void sm_config_set_out_pins(pio_sm_config* c, uint base, uint count) {
  c->outBase = (uint8_t)base;
  c->outCount = (uint8_t)count;
}
inline void sm_config_set_set_pins(pio_sm_config* c, uint base, uint count) {
  c->setBase = (uint8_t)base;
  c->setCount = (uint8_t)count;
}
inline void sm_config_set_sideset_pins(pio_sm_config* c, uint base) {
  c->sidesetBase = (uint8_t)base;
}
inline void sm_config_set_sideset(pio_sm_config* c, uint bitCount,
                                  bool optional, bool pindirs) {
  c->sidesetBits = (uint8_t)bitCount;
  c->sidesetOptional = optional;
  c->sidesetPindirs = pindirs;
}
inline void sm_config_set_in_shift(pio_sm_config* c, bool shiftRight,
                                   bool autopush, uint threshold) {
  c->inShiftRight = shiftRight;
  c->autopush = autopush;
  c->pushThreshold = (uint8_t)(threshold ? threshold : 32);
}
inline void sm_config_set_out_shift(pio_sm_config* c, bool shiftRight,
                                    bool autopull, uint threshold) {
  c->outShiftRight = shiftRight;
  c->autopull = autopull;
  c->pullThreshold = (uint8_t)(threshold ? threshold : 32);
}
inline void sm_config_set_clkdiv(pio_sm_config* c, float div) {
  c->clkdiv = div < 1 ? 1 : div;
}
inline void sm_config_set_clkdiv_int_frac(pio_sm_config* c, uint16_t i,
                                          uint8_t f) {
  c->clkdiv = (i ? i : 65536) + f / 256.0;
}
inline void sm_config_set_jmp_pin(pio_sm_config* c, uint pin) {
  c->jmpPin = (uint8_t)pin;
}
inline void sm_config_set_mov_status(pio_sm_config* c,
                                     enum pio_mov_status_type type, uint n) {
  c->movStatusRx = type == STATUS_RX_LESSTHAN;
  c->movStatusN = (uint8_t)n;
}
inline void sm_config_set_fifo_join(pio_sm_config* c, enum pio_fifo_join join) {
  c->joinRx = join == PIO_FIFO_JOIN_RX;
  c->joinTx = join == PIO_FIFO_JOIN_TX;
}

PIO pio_get_instance(uint instance);
inline uint pio_get_index(PIO pio) { return pio->index; }
bool pio_can_add_program(PIO pio, const pio_program_t* program);
uint pio_add_program(PIO pio, const pio_program_t* program);
void pio_remove_program(PIO pio, const pio_program_t* program, uint offset);
int pio_claim_unused_sm(PIO pio, bool required);
void pio_sm_claim(PIO pio, uint sm);
void pio_sm_unclaim(PIO pio, uint sm);
void pio_remove_program_and_unclaim_sm(const pio_program_t* program, PIO pio,
                                       uint sm, uint offset);
int pio_sm_init(PIO pio, uint sm, uint initialPc, const pio_sm_config* config);
void pio_sm_set_enabled(PIO pio, uint sm, bool enabled);
void pio_gpio_init(PIO pio, uint pin);
void pio_sm_set_consecutive_pindirs(PIO pio, uint sm, uint pinBase,
                                    uint pinCount, bool isOut);
void pio_sm_set_pindirs_with_mask(PIO pio, uint sm, uint32_t pinDirs,
                                  uint32_t pinMask);
void pio_sm_set_pins_with_mask(PIO pio, uint sm, uint32_t pinValues,
                               uint32_t pinMask);
void pio_sm_set_pins(PIO pio, uint sm, uint32_t pinValues);
void pio_sm_clear_fifos(PIO pio, uint sm);
void pio_sm_restart(PIO pio, uint sm);
void pio_sm_exec(PIO pio, uint sm, uint instr);
bool pio_sm_is_rx_fifo_empty(PIO pio, uint sm);
bool pio_sm_is_rx_fifo_full(PIO pio, uint sm);
bool pio_sm_is_tx_fifo_full(PIO pio, uint sm);
bool pio_sm_is_tx_fifo_empty(PIO pio, uint sm);
uint pio_sm_get_rx_fifo_level(PIO pio, uint sm);
uint pio_sm_get_tx_fifo_level(PIO pio, uint sm);
uint32_t pio_sm_get(PIO pio, uint sm);
uint32_t pio_sm_get_blocking(PIO pio, uint sm);
void pio_sm_put(PIO pio, uint sm, uint32_t data);
void pio_sm_put_blocking(PIO pio, uint sm, uint32_t data);
inline int pio_get_irq_num(PIO pio, uint irqIndex) {
  return 7 + (int)pio->index * 2 + (int)irqIndex;
}
void pio_set_irq0_source_enabled(PIO pio, pio_interrupt_source_t source,
                                 bool enabled);
void pio_set_irq1_source_enabled(PIO pio, pio_interrupt_source_t source,
                                 bool enabled);
inline void pio_set_irqn_source_enabled(PIO pio, uint irqIndex,
                                        pio_interrupt_source_t source,
                                        bool enabled) {
  if (irqIndex == 0)
    pio_set_irq0_source_enabled(pio, source, enabled);
  else
    pio_set_irq1_source_enabled(pio, source, enabled);
}
inline void pio_interrupt_clear(PIO pio, uint n) { pio->irq = 1u << n; }
