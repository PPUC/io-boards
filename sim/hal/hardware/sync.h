#pragma once
#include <stdint.h>

// "Interrupts" on the simulated board are the threads that deliver PIO
// interrupts and run timers. Disabling them takes one recursive lock that
// those threads take too.
uint32_t save_and_disable_interrupts();
void restore_interrupts(uint32_t status);
inline void __dmb() {}
