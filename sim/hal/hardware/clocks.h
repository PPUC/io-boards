#pragma once
#include <stdint.h>

enum clock_index {
  clk_gpout0 = 0,
  clk_ref,
  clk_sys,
  clk_peri,
  clk_usb,
  clk_adc,
  clk_rtc
};
inline uint32_t clock_get_hz(enum clock_index) { return 200000000u; }
inline bool set_sys_clock_khz(uint32_t, bool) { return true; }
#ifndef SYS_CLK_KHZ
#define SYS_CLK_KHZ 200000
#endif
