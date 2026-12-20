// Tests for IO_16_8_1's switch matrix timing (IODevices/SwitchMatrixTiming.h):
// the dividers that make a column's strobe and the rows' read point, and the
// ranges CONFIG_TOPIC_STROBE_TIME and CONFIG_TOPIC_READ_DELAY accept.
//
// Before 0.5.13 both state machines ran at the 200 MHz system clock: a 160 ns
// strobe, read after 80 ns, measured on a real board as far too short.

#include <unity.h>

#include "IODevices/SwitchMatrixTiming.h"

namespace t = switch_matrix_timing;

namespace {

constexpr uint32_t kSysHz = 200000000;

void test_defaults_give_a_250_us_strobe_read_after_100_us() {
  // 32 cycles of 1562.5 system clocks: 250 us; 16 of 1250: 100 us.
  TEST_ASSERT_EQUAL_FLOAT(1562.5f,
                          t::columnsClkdiv(kSysHz, t::kDefaultStrobeUs));
  TEST_ASSERT_EQUAL_FLOAT(1250.0f,
                          t::rowsClkdiv(kSysHz, t::kDefaultReadDelayUs));
  TEST_ASSERT_TRUE(t::validStrobe(t::kDefaultStrobeUs));
  TEST_ASSERT_TRUE(
      t::validReadDelay(t::kDefaultReadDelayUs, t::kDefaultStrobeUs));
}

void test_the_dividers_stay_within_the_pio_limit() {
  // The divider's integer part is 16 bits: at most 65536.
  TEST_ASSERT_TRUE(t::columnsClkdiv(kSysHz, t::kMaxStrobeUs) <= 65536.0f);
  TEST_ASSERT_TRUE(t::rowsClkdiv(kSysHz, t::kMaxStrobeUs * 3 / 4) <= 65536.0f);
  TEST_ASSERT_TRUE(t::columnsClkdiv(kSysHz, t::kMinStrobeUs) >= 1.0f);
  TEST_ASSERT_TRUE(t::rowsClkdiv(kSysHz, t::kMinReadDelayUs) >= 1.0f);
}

void test_out_of_range_values_are_refused() {
  TEST_ASSERT_FALSE(t::validStrobe(t::kMinStrobeUs - 1));
  TEST_ASSERT_FALSE(t::validStrobe(t::kMaxStrobeUs + 1));
  TEST_ASSERT_FALSE(t::validReadDelay(t::kMinReadDelayUs - 1, 250));
  // Read by three quarters of the strobe at the latest.
  TEST_ASSERT_TRUE(t::validReadDelay(187, 250));
  TEST_ASSERT_FALSE(t::validReadDelay(188, 250));
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_defaults_give_a_250_us_strobe_read_after_100_us);
  RUN_TEST(test_the_dividers_stay_within_the_pio_limit);
  RUN_TEST(test_out_of_range_values_are_refused);
  return UNITY_END();
}
