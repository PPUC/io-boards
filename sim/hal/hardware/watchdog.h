#pragma once
#include <stdint.h>

void watchdog_reboot(uint32_t pc, uint32_t sp, uint32_t delayMs);
void watchdog_enable(uint32_t delayMs, bool pauseOnDebug);
void watchdog_update();
bool watchdog_caused_reboot();
bool watchdog_enable_caused_reboot();
