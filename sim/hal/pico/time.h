#pragma once
#include <stdint.h>

typedef uint64_t absolute_time_t;
absolute_time_t get_absolute_time();
inline uint64_t to_us_since_boot(absolute_time_t t) { return t; }
inline uint32_t to_ms_since_boot(absolute_time_t t) {
  return (uint32_t)(t / 1000u);
}
inline int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to) {
  return (int64_t)(to - from);
}
inline absolute_time_t make_timeout_time_us(uint64_t us) {
  return get_absolute_time() + us;
}
inline absolute_time_t make_timeout_time_ms(uint32_t ms) {
  return get_absolute_time() + ms * 1000ull;
}
inline bool time_reached(absolute_time_t t) { return get_absolute_time() >= t; }
void sleep_us(uint64_t us);
void sleep_ms(uint32_t ms);
void busy_wait_us(uint64_t us);
inline void busy_wait_us_32(uint32_t us) { busy_wait_us(us); }
inline void busy_wait_ms(uint32_t ms) { busy_wait_us(ms * 1000ull); }

struct repeating_timer;
typedef bool (*repeating_timer_callback_t)(struct repeating_timer* t);
struct repeating_timer {
  int64_t delay_us;
  void* user_data;
  repeating_timer_callback_t callback;
  int simId;
};
bool add_repeating_timer_us(int64_t delay_us,
                            repeating_timer_callback_t callback,
                            void* user_data, struct repeating_timer* out);
inline bool add_repeating_timer_ms(int32_t delay_ms,
                                   repeating_timer_callback_t callback,
                                   void* user_data,
                                   struct repeating_timer* out) {
  return add_repeating_timer_us((int64_t)delay_ms * 1000, callback, user_data,
                                out);
}
bool cancel_repeating_timer(struct repeating_timer* timer);
inline uint64_t time_us_64() { return get_absolute_time(); }
inline uint32_t time_us_32() { return (uint32_t)get_absolute_time(); }
