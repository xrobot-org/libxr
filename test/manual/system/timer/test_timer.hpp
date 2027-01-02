/**
 * @file test_timer.hpp
 * @brief 实际系统的 Timer 调度测试 / Timer scheduling test on the target system.
 */
#pragma once

#include <atomic>

#include "semaphore.hpp"
#include "test_assert.hpp"
#include "timer.hpp"

namespace LibXR::Test
{
/** @brief 长期保留的定时器测试对象 / Caller-retained Timer test object. */
class TimerTest
{
 public:
  TimerTest() = default;
  TimerTest(const TimerTest&) = delete;
  TimerTest& operator=(const TimerTest&) = delete;

  /**
   * @brief 检查真实调度与回调内停止 / Check real scheduling and stopping from callback.
   * @param cycle_ms 定时器周期 / Timer period (ms).
   * @param timeout_ms 每次回调等待上限 / Deadline (ms).
   * @param callbacks 回调次数 / Number of callbacks.
   */
  void Run(uint32_t cycle_ms = 10, uint32_t timeout_ms = 1000, uint32_t callbacks = 1000)
  {
    TEST_ASSERT(handle_ == nullptr && callbacks > 0 && cycle_ms > 0 &&
                cycle_ms <= timeout_ms / 8U);
    target_calls_ = callbacks;
    auto cb = [](TimerTest* self)
    {
      if (self->calls_.fetch_add(1, std::memory_order_relaxed) + 1 >= self->target_calls_)
        Timer::Stop(self->handle_);
      self->completed_.Post();
    };
    handle_ = Timer::CreateTask<TimerTest*>(cb, this, cycle_ms);
    Timer::Start(handle_);
    Timer::Add(handle_);
    for (uint32_t received = 0; received < callbacks; ++received)
    {
      TEST_ASSERT(completed_.Wait(timeout_ms) == ErrorCode::OK);
      const uint32_t count = calls_.load(std::memory_order_relaxed);
      TEST_ASSERT(count >= received + 1U && count <= callbacks);
    }
    TEST_ASSERT(calls_.load(std::memory_order_relaxed) == callbacks &&
                completed_.Wait(cycle_ms * 4U) == ErrorCode::TIMEOUT &&
                calls_.load(std::memory_order_relaxed) == callbacks);
  }

 private:
  Timer::TimerHandle handle_ = nullptr;
  Semaphore completed_;
  std::atomic<uint32_t> calls_{0};
  uint32_t target_calls_ = 0;
};
}  // namespace LibXR::Test
