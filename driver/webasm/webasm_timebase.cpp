#include "webasm_timebase.hpp"

#include <chrono>

namespace LibXR
{
namespace
{
std::chrono::steady_clock::time_point start_time;
}  // namespace

WebAsmTimebase::WebAsmTimebase()
{
  start_time = std::chrono::steady_clock::now();
  ConfigureWrapRange(UINT64_MAX, UINT32_MAX);
  SetReady();
}

MicrosecondTimestamp Timebase::GetMicroseconds()
{
  const auto now = std::chrono::steady_clock::now();
  const auto us =
      std::chrono::duration_cast<std::chrono::microseconds>(now - start_time).count();
  return MicrosecondTimestamp(us > 0 ? static_cast<uint64_t>(us) : 0ULL);
}

MillisecondTimestamp Timebase::GetMilliseconds()
{
  const auto now = std::chrono::steady_clock::now();
  const auto ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
  return MillisecondTimestamp(ms > 0 ? static_cast<uint32_t>(ms) : 0U);
}
}  // namespace LibXR
