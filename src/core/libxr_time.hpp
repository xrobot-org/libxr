#pragma once

#include <cstdint>

#include "libxr_assert.hpp"

namespace LibXR
{
namespace Detail
{

[[nodiscard]] inline uint64_t& TimebaseMaxValidUsStorage() noexcept
{
  static uint64_t value = UINT64_MAX;
  return value;
}

[[nodiscard]] inline uint32_t& TimebaseMaxValidMsStorage() noexcept
{
  static uint32_t value = UINT32_MAX;
  return value;
}

[[nodiscard]] inline uint64_t TimebaseMaxValidUs() noexcept
{
  return TimebaseMaxValidUsStorage();
}

[[nodiscard]] inline uint32_t TimebaseMaxValidMs() noexcept
{
  return TimebaseMaxValidMsStorage();
}

inline void ConfigureTimebaseWrapRange(uint64_t max_valid_us,
                                       uint32_t max_valid_ms) noexcept
{
  TimebaseMaxValidUsStorage() = max_valid_us;
  TimebaseMaxValidMsStorage() = max_valid_ms;
}

// 从 32 位 MillisecondTimestamp 重建 64 位 SleepUntil 截止时间，选取距 `now_ms`
// 最近且小于 2^32 ms 的过去同余相位（含等于 `now_ms`）；`previous_ms`
// （`last_wakeup_time`）须为过去唤醒时间戳，未来时间戳超出 32 位回绕契约。
// Reconstruct a 64-bit SleepUntil deadline from a 32-bit MillisecondTimestamp by
// selecting the nearest congruent past phase `< 2^32 ms` before (or equal to)
// `now_ms`; `previous_ms` (`last_wakeup_time`) must be a past wakeup timestamp
// (future timestamps are outside the 32-bit wrap-around contract).
constexpr uint64_t ResolveSleepUntilDeadline(uint64_t now_ms, uint32_t previous_ms,
                                             uint32_t interval_ms) noexcept
{
  if (now_ms <= UINT32_MAX && previous_ms > now_ms)
  {
    return static_cast<uint64_t>(previous_ms) + interval_ms;
  }
  const uint32_t age_ms = static_cast<uint32_t>(now_ms) - previous_ms;
  return now_ms - age_ms + interval_ms;
}

}  // namespace Detail

/// @brief 微秒时间戳 / Microsecond timestamp
class MicrosecondTimestamp
{
 public:
  /// @brief 默认构造为零 / Default-construct to zero
  MicrosecondTimestamp() = default;

  /// @brief 从微秒计数构造 / Construct from microsecond ticks
  MicrosecondTimestamp(uint64_t microsecond) : microsecond_(microsecond) {}

  /// @brief 转换为微秒计数 / Convert to raw microsecond ticks
  operator uint64_t() const { return microsecond_; }

  /// @brief 微秒时长 / Duration in microseconds
  class Duration
  {
   public:
    /// @brief 从微秒差值构造 / Construct from microsecond delta
    Duration(uint64_t diff) : diff_(diff) {}

    /// @brief 转换为微秒差值 / Convert to raw microsecond delta
    operator uint64_t() const { return diff_; }

    /// @brief 转换为秒 / Convert to seconds
    [[nodiscard]] double ToSecond() const
    {
      return static_cast<double>(diff_) / 1000000.0;
    }

    /// @brief 转换为单精度秒 / Convert to seconds (float)
    [[nodiscard]] float ToSecondf() const
    {
      return static_cast<float>(diff_) / 1000000.0f;
    }

    /// @brief 转换为微秒 / Convert to microseconds
    [[nodiscard]] uint64_t ToMicrosecond() const { return diff_; }

    /// @brief 转换为毫秒 / Convert to milliseconds
    [[nodiscard]] uint32_t ToMillisecond() const { return diff_ / 1000u; }

   private:
    uint64_t diff_ = 0;
  };

  /**
   * @brief 计算时间差（按已配置的微秒时间基准上界处理单次回绕） / Compute elapsed
   *        duration (handles single wraparound per configured microsecond limit)
   */
  [[nodiscard]] Duration operator-(const MicrosecondTimestamp& old_timestamp) const
  {
    uint64_t elapsed = 0;
    const uint64_t max_valid = Detail::TimebaseMaxValidUs();

    if (microsecond_ >= old_timestamp.microsecond_)
    {
      elapsed = microsecond_ - old_timestamp.microsecond_;
    }
    else
    {
      elapsed = microsecond_ + (max_valid - old_timestamp.microsecond_) + 1ULL;
    }

    ASSERT(elapsed <= max_valid);

    return Duration(elapsed);
  }

  /// @brief 拷贝赋值 / Copy assignment
  MicrosecondTimestamp& operator=(const MicrosecondTimestamp& other) = default;

 private:
  uint64_t microsecond_ = 0;
};

/// @brief 毫秒时间戳 / Millisecond timestamp
class MillisecondTimestamp
{
 public:
  /// @brief 默认构造为零 / Default-construct to zero
  MillisecondTimestamp() = default;

  /// @brief 从毫秒计数构造 / Construct from millisecond ticks
  MillisecondTimestamp(uint32_t millisecond) : millisecond_(millisecond) {}

  /// @brief 转换为毫秒计数 / Convert to raw millisecond ticks
  operator uint32_t() const { return millisecond_; }

  /// @brief 毫秒时长 / Duration in milliseconds
  class Duration
  {
   public:
    /// @brief 从毫秒差值构造 / Construct from millisecond delta
    Duration(uint32_t diff) : diff_(diff) {}

    /// @brief 转换为毫秒差值 / Convert to raw millisecond delta
    operator uint32_t() const { return diff_; }

    /// @brief 转换为秒 / Convert to seconds
    [[nodiscard]] double ToSecond() const { return static_cast<double>(diff_) / 1000.0; }

    /// @brief 转换为单精度秒 / Convert to seconds (float)
    [[nodiscard]] float ToSecondf() const { return static_cast<float>(diff_) / 1000.0f; }

    /// @brief 转换为毫秒 / Convert to milliseconds
    [[nodiscard]] uint32_t ToMillisecond() const { return diff_; }

    /// @brief 转换为微秒 / Convert to microseconds
    [[nodiscard]] uint64_t ToMicrosecond() const
    {
      return static_cast<uint64_t>(diff_) * 1000u;
    }

   private:
    uint32_t diff_ = 0;
  };

  /**
   * @brief 计算时间差（按已配置的毫秒时间基准上界处理单次回绕） / Compute elapsed
   *        duration (handles single wraparound per configured millisecond limit)
   */
  [[nodiscard]] Duration operator-(const MillisecondTimestamp& old_timestamp) const
  {
    uint32_t elapsed = 0;
    const uint32_t max_valid = Detail::TimebaseMaxValidMs();

    if (millisecond_ >= old_timestamp.millisecond_)
    {
      elapsed = millisecond_ - old_timestamp.millisecond_;
    }
    else
    {
      elapsed = millisecond_ + (max_valid - old_timestamp.millisecond_) + 1U;
    }

    ASSERT(elapsed <= max_valid);

    return Duration(elapsed);
  }

 private:
  uint32_t millisecond_ = 0;
};

}  // namespace LibXR
