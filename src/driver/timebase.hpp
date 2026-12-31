#pragma once

#include <atomic>
#include <cstdint>

#include "libxr_def.hpp"
#include "libxr_time.hpp"

namespace LibXR
{

/**
 * @brief 时间基类，用于提供高精度时间戳。
 *        Timebase class for providing high-precision timestamps.
 *
 * 该类提供了微秒和毫秒级的时间戳获取接口。
 * This class provides interfaces for obtaining timestamps in microseconds and
 * milliseconds.
 */
class Timebase
{
 public:
  Timebase() = default;

  Timebase(const Timebase&) = delete;

  Timebase& operator=(const Timebase&) = delete;

  /// 当前微秒时间戳 / Current timestamp in microseconds.
  static MicrosecondTimestamp GetMicroseconds();

  /// 当前毫秒时间戳 / Current timestamp in milliseconds.
  static MillisecondTimestamp GetMilliseconds();

  /// 时间基是否已初始化 / Whether the timebase backend is initialized.
  [[nodiscard]] static bool IsReady() noexcept { return ready_; }

  /**
   * @brief 微秒级延时 / Delay in microseconds
   * @param us 延时长度（us）/ Delay length (us)
   */
  static inline void DelayMicroseconds(uint32_t us)
  {
    if (us == 0u)
    {
      return;
    }

    const uint64_t start = static_cast<uint64_t>(Timebase::GetMicroseconds());
    while ((static_cast<uint64_t>(Timebase::GetMicroseconds()) - start) < us)
    {
      // busy-wait
    }
  }

  /**
   * @brief 忙等 loops 次循环，用于比 1 us 更短的延时
   *        Busy-wait for loops iterations, for delays shorter than 1 us
   *
   * 每次循环耗时由平台和编译结果决定，需自行标定；平台时基类可定义同名静态函数替换，
   * 通过 `TimebaseType::BusyLoop()` 调用。
   * Time per iteration depends on platform and codegen; calibrate it. A platform
   * timebase class may replace it with a same-name static function, reached via
   * `TimebaseType::BusyLoop()`.
   *
   * @param loops 循环次数，必须 >= 1 / Iteration count, must be >= 1.
   */
  LIBXR_ALWAYS_INLINE static void BusyLoop(uint32_t loops)
  {
    DEV_ASSERT(loops >= 1u);
    // atomic_signal_fence 只约束编译器、不产生指令，防止空循环被优化掉。
    // atomic_signal_fence constrains only the compiler and emits no instruction, so the
    // empty loop is not optimised away.
    while (loops--)
    {
      std::atomic_signal_fence(std::memory_order_seq_cst);
    }
  }

 protected:
  /**
   * @brief 设置时间基就绪状态。
   *        Set the timebase ready flag.
   * @param ready 是否就绪 / Whether the backend is ready.
   */
  static void SetReady(bool ready = true) noexcept { ready_ = ready; }

  /**
   * @brief 配置时间戳回绕上界。
   *        Configure the timestamp wraparound limits.
   * @param max_valid_us 微秒时间戳的有效上界。
   *                     Maximum valid microsecond timestamp value.
   * @param max_valid_ms 毫秒时间戳的有效上界。
   *                     Maximum valid millisecond timestamp value.
   */
  static void ConfigureWrapRange(uint64_t max_valid_us, uint32_t max_valid_ms) noexcept
  {
    Detail::ConfigureTimebaseWrapRange(max_valid_us, max_valid_ms);
  }

  /**
   * @brief 读取当前配置的微秒回绕上界。
   *        Read the configured microsecond wraparound limit.
   */
  [[nodiscard]] static uint64_t GetConfiguredWrapRangeUs() noexcept
  {
    return Detail::TimebaseMaxValidUs();
  }

  /**
   * @brief 读取当前配置的毫秒回绕上界。
   *        Read the configured millisecond wraparound limit.
   */
  [[nodiscard]] static uint32_t GetConfiguredWrapRangeMs() noexcept
  {
    return Detail::TimebaseMaxValidMs();
  }

 private:
  /**
   * @brief 时间基是否已完成初始化。
   *        Whether the timebase backend has been initialized.
   */
  static inline bool ready_ = false;
};

}  // namespace LibXR
