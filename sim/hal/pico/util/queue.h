#pragma once

// The Pico SDK's inter-core queue, for real: MultiCoreCrossLink carries every
// event between the two "cores", which are two threads here.

#include <stdint.h>

struct queue_t {
  void* impl = nullptr;
};

void queue_init(queue_t* q, uint32_t element_size, uint32_t element_count);
uint32_t queue_get_level(queue_t* q);
bool queue_try_add(queue_t* q, const void* data);
bool queue_try_remove(queue_t* q, void* data);
void queue_add_blocking(queue_t* q, const void* data);
void queue_remove_blocking(queue_t* q, void* data);
