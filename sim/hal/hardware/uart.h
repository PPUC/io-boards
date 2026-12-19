#pragma once
#include <stdint.h>

// EventDispatcher::ReleaseBusAfterTx() polls uart0's BUSY flag. On the
// simulated bus a frame has left the board the moment it is written.
struct uart_hw_t {
  volatile uint32_t fr;
};
struct uart_inst_t {
  uart_hw_t hw;
};
#define UART_UARTFR_BUSY_BITS 0x00000008u
extern uart_inst_t g_simUart0;
#define uart0 (&g_simUart0)
inline uart_hw_t* uart_get_hw(uart_inst_t* uart) { return &uart->hw; }
