/**
 * @file test_timebase.cpp
 * @brief Timebase elapsed-time and wraparound tests.
 */

#include <chrono>

#include "libxr_def.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "timebase.hpp"

namespace
{
using ReferenceClock = std::chrono::steady_clock;

bool DurationWithinBounds(double measured_us, ReferenceClock::time_point start_before,
                          ReferenceClock::time_point start_after,
                          ReferenceClock::time_point end_before,
                          ReferenceClock::time_point end_after, double quantum_us)
{
  const double lower_us =
      std::chrono::duration<double, std::micro>(end_before - start_after).count();
  const double upper_us =
      std::chrono::duration<double, std::micro>(end_after - start_before).count();
  return measured_us >= lower_us - quantum_us && measured_us <= upper_us + quantum_us;
}

struct TimebaseWrapProbe : LibXR::Timebase
{
  static void Set(uint64_t us, uint32_t ms) { ConfigureWrapRange(us, ms); }
  static uint64_t GetUs() { return GetConfiguredWrapRangeUs(); }
  static uint32_t GetMs() { return GetConfiguredWrapRangeMs(); }
};
}  // namespace

void test_timebase()
{
  LibXR::MillisecondTimestamp start_ms(1000), end_ms(2005);
  LibXR::MicrosecondTimestamp start_us(1000), end_us(2005);
  const uint64_t old_us = TimebaseWrapProbe::GetUs();
  const uint32_t old_ms = TimebaseWrapProbe::GetMs();

  const auto ms_sb = ReferenceClock::now();
  start_ms = LibXR::Timebase::GetMilliseconds();
  const auto ms_sa = ReferenceClock::now(), us_sb = ReferenceClock::now();
  start_us = LibXR::Timebase::GetMicroseconds();
  const auto us_sa = ReferenceClock::now();
  LibXR::Thread::Sleep(100);
  const auto us_eb = ReferenceClock::now();
  end_us = LibXR::Timebase::GetMicroseconds();
  const auto us_ea = ReferenceClock::now(), ms_eb = ReferenceClock::now();
  end_ms = LibXR::Timebase::GetMilliseconds();
  const auto ms_ea = ReferenceClock::now();

  TEST_ASSERT(DurationWithinBounds((end_ms - start_ms).ToMillisecond() * 1000.0, ms_sb,
                                   ms_sa, ms_eb, ms_ea, 1001.0) &&
              DurationWithinBounds((end_us - start_us).ToMicrosecond(), us_sb, us_sa,
                                   us_eb, us_ea, 2.0));

  TimebaseWrapProbe::Set(old_us, 999u);
  TEST_ASSERT((LibXR::MillisecondTimestamp(3u) - LibXR::MillisecondTimestamp(998u))
                  .ToMillisecond() == 5u);
  TimebaseWrapProbe::Set(999999u, 999u);
  TEST_ASSERT((LibXR::MicrosecondTimestamp(7u) - LibXR::MicrosecondTimestamp(999995u))
                  .ToMicrosecond() == 12u);

  TimebaseWrapProbe::Set(old_us, old_ms);
}
