#pragma once
#include <stdint.h>

typedef void (*irq_handler_t)(void);
void irq_set_exclusive_handler(unsigned int num, irq_handler_t handler);
void irq_remove_handler(unsigned int num, irq_handler_t handler);
void irq_set_enabled(unsigned int num, bool enabled);
#define PIO0_IRQ_0 7
#define PIO0_IRQ_1 8
#define PIO1_IRQ_0 9
#define PIO1_IRQ_1 10
