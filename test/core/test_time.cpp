/**
 * @file test_time.cpp
 * @brief 检查时间戳相减、单位换算和指定范围内的回绕。 /
 * Tests timestamp subtraction, unit conversion and configured wraparound.
 */

#include <cstdint>

#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "test.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"

void test_time()
{
  struct WrapGuard
  {
    uint64_t old_us = LibXR::Detail::TimebaseMaxValidUs();
    uint32_t old_ms = LibXR::Detail::TimebaseMaxValidMs();
    ~WrapGuard() { LibXR::Detail::ConfigureTimebaseWrapRange(old_us, old_ms); }
  } guard;

  const auto us = LibXR::MicrosecondTimestamp(1250) - LibXR::MicrosecondTimestamp(1000);
  TEST_ASSERT(static_cast<uint64_t>(us) == 250 && us.ToMicrosecond() == 250 &&
              us.ToMillisecond() == 0 && Equal(us.ToSecond(), 0.00025) &&
              Equal(us.ToSecondf(), 0.00025f));

  LibXR::Detail::ConfigureTimebaseWrapRange(999, 999);
  const auto us_w = LibXR::MicrosecondTimestamp(3) - LibXR::MicrosecondTimestamp(998);
  TEST_ASSERT(static_cast<uint64_t>(us_w) == 5 && us_w.ToMicrosecond() == 5);

  LibXR::Detail::ConfigureTimebaseWrapRange(UINT64_MAX, UINT32_MAX);
  const auto ms = LibXR::MillisecondTimestamp(2500) - LibXR::MillisecondTimestamp(1000);
  TEST_ASSERT(static_cast<uint32_t>(ms) == 1500 && ms.ToMillisecond() == 1500 &&
              ms.ToMicrosecond() == 1500000 && Equal(ms.ToSecond(), 1.5) &&
              Equal(ms.ToSecondf(), 1.5f));

  LibXR::Detail::ConfigureTimebaseWrapRange(UINT64_MAX, 99);
  const auto ms_w = LibXR::MillisecondTimestamp(2) - LibXR::MillisecondTimestamp(98);
  TEST_ASSERT(static_cast<uint32_t>(ms_w) == 4 && ms_w.ToMillisecond() == 4 &&
              ms_w.ToMicrosecond() == 4000);
}
