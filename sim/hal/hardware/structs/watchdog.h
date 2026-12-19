#pragma once
#include <stdint.h>

struct watchdog_hw_t {
  volatile uint32_t ctrl;
  volatile uint32_t load;
  volatile uint32_t reason;
  volatile uint32_t scratch[8];
  volatile uint32_t tick;
};
extern watchdog_hw_t g_simWatchdogHw;
#define watchdog_hw (&g_simWatchdogHw)
