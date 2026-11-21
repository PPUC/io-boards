// What a GI color program shows over time, as the board renders it.
//
// A custom game colors the GI with the running modes. The host sends a program
// once (kAdminGiProgram) and the board works out the color on every pass of the
// effects loop, so the arithmetic here is what the playfield shows.

#include <unity.h>

#include <initializer_list>

#include "EventDispatcher/Event.h"
#include "PPUCProtocolV2.h"

using namespace ppuc::v2;

void setUp(void) {}
void tearDown(void) {}

namespace {
GiProgram Make(uint8_t effect, uint16_t periodMs,
               std::initializer_list<uint32_t> colors) {
  GiProgram program;
  program.string = 1;
  program.effect = effect;
  program.periodMs = periodMs;
  for (uint32_t color : colors) {
    program.colors[program.colorCount++] = color;
  }
  return program;
}
}  // namespace

void test_static_shows_its_color_whenever(void) {
  const GiProgram p = Make(kGiEffectStatic, 0, {0xFF3000});
  TEST_ASSERT_EQUAL_HEX32(0xFF3000, GiProgramColorAt(p, 0));
  TEST_ASSERT_EQUAL_HEX32(0xFF3000, GiProgramColorAt(p, 123456));
  TEST_ASSERT_FALSE(GiProgramIsAnimated(p));
}

void test_cycle_switches_hard_every_period(void) {
  const GiProgram p = Make(kGiEffectCycle, 500, {0xFF0000, 0x00FF00, 0x0000FF});
  TEST_ASSERT_EQUAL_HEX32(0xFF0000, GiProgramColorAt(p, 0));
  TEST_ASSERT_EQUAL_HEX32(0xFF0000, GiProgramColorAt(p, 499));
  TEST_ASSERT_EQUAL_HEX32(0x00FF00, GiProgramColorAt(p, 500));
  TEST_ASSERT_EQUAL_HEX32(0x0000FF, GiProgramColorAt(p, 1000));
  // and round again
  TEST_ASSERT_EQUAL_HEX32(0xFF0000, GiProgramColorAt(p, 1500));
  TEST_ASSERT_TRUE(GiProgramIsAnimated(p));
}

void test_fade_crosses_over_one_period_per_color(void) {
  const GiProgram p = Make(kGiEffectFade, 1000, {0xFF0000, 0x0000FF});
  TEST_ASSERT_EQUAL_HEX32(0xFF0000, GiProgramColorAt(p, 0));
  // Halfway from red to blue.
  TEST_ASSERT_EQUAL_HEX32(0x7F007F, GiProgramColorAt(p, 500));
  TEST_ASSERT_EQUAL_HEX32(0x0000FF, GiProgramColorAt(p, 1000));
  // Back from blue to red over the next period: the last color fades into
  // the first, so a cycle of fades has no jump.
  TEST_ASSERT_EQUAL_HEX32(0x7F007F, GiProgramColorAt(p, 1500));
  TEST_ASSERT_EQUAL_HEX32(0xFF0000, GiProgramColorAt(p, 2000));
}

void test_fade_mixes_every_channel_on_its_own(void) {
  const GiProgram p = Make(kGiEffectFade, 4, {0x102030, 0x50A0F0});
  // A quarter of the way: (from * 3 + to) / 4 per channel.
  TEST_ASSERT_EQUAL_HEX32(0x204060, GiProgramColorAt(p, 1));
  TEST_ASSERT_EQUAL_HEX32(0x4080C0, GiProgramColorAt(p, 3));
}

void test_one_color_or_no_period_is_static(void) {
  TEST_ASSERT_EQUAL_HEX32(
      0x123456, GiProgramColorAt(Make(kGiEffectFade, 1000, {0x123456}), 777));
  const GiProgram noPeriod = Make(kGiEffectCycle, 0, {0x111111, 0x222222});
  TEST_ASSERT_EQUAL_HEX32(0x111111, GiProgramColorAt(noPeriod, 777));
  TEST_ASSERT_FALSE(GiProgramIsAnimated(noPeriod));
  TEST_ASSERT_FALSE(GiProgramIsAnimated(Make(kGiEffectFade, 1000, {0x123456})));
}

void test_a_repeated_program_is_the_same_program(void) {
  // The board compares with == to decide whether to restart; colors past the
  // count are not part of the program.
  GiProgram a = Make(kGiEffectFade, 2000, {0xFF3000, 0x00FF00});
  GiProgram b = a;
  b.colors[3] = 0xABCDEF;
  TEST_ASSERT_TRUE(a == b);
  b.periodMs = 2001;
  TEST_ASSERT_TRUE(a != b);
}

// Core 0 hands a program to core 1 as config events; the header packs effect,
// count and period into the 32-bit value.
void test_core_handover_header_packs_all_three(void) {
  const uint32_t packed = GiProgramPackHeader(kGiEffectFade, 4, 10000);
  TEST_ASSERT_EQUAL(kGiEffectFade, packed & 0xFF);
  TEST_ASSERT_EQUAL(4, (packed >> 8) & 0xFF);
  TEST_ASSERT_EQUAL(10000, packed >> 16);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_static_shows_its_color_whenever);
  RUN_TEST(test_cycle_switches_hard_every_period);
  RUN_TEST(test_fade_crosses_over_one_period_per_color);
  RUN_TEST(test_fade_mixes_every_channel_on_its_own);
  RUN_TEST(test_one_color_or_no_period_is_static);
  RUN_TEST(test_a_repeated_program_is_the_same_program);
  RUN_TEST(test_core_handover_header_packs_all_three);
  return UNITY_END();
}
