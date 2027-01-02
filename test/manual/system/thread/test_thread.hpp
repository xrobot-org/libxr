/**
 * @file test_thread.hpp
 * @brief 在实际系统上检查 Thread 的延时 / Check Thread delays on the target system.
 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

#if !defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
namespace LibXR::Test
{
/**
 * @brief 检查延时和周期等待 / Check delays and periodic waits.
 * @param tick_ms 调度 tick 毫秒数 / Scheduler tick duration (ms).
 * @param stack_depth 辅助线程栈大小（字节）/ Helper thread stack size in bytes.
 * @param priority 辅助线程优先级 / Helper thread priority.
 * @param timeout_ms 等待上限 / Deadline in milliseconds.
 * @param iterations 重复轮数 / Number of rounds.
 */
inline void TestThread(uint32_t tick_ms, size_t stack_depth,
                       Thread::Priority priority = Thread::Priority::MEDIUM,
                       uint32_t timeout_ms = 1000, uint32_t iterations = 100)
{
  TEST_ASSERT(stack_depth > 0U && iterations > 0 && tick_ms > 0 &&
              tick_ms <= timeout_ms / 16U);
  struct Context
  {
    uint32_t tick_ms, timeout_ms, iterations;
    Semaphore progressed{0};
    std::atomic<uint32_t> done{0};
  } ctx{tick_ms, timeout_ms, iterations, {0}, 0};

  Thread worker;
  auto fn = [](Context* s)
  {
    MillisecondTimestamp wakeup = Thread::GetTime();
    for (uint32_t r = 0; r < s->iterations; ++r)
    {
      const uint32_t delay = (4U + r % 4U) * s->tick_ms, t0 = Thread::GetTime();
      Thread::Sleep(delay);
      const uint32_t elapsed = Thread::GetTime() - t0;
      TEST_ASSERT(elapsed < s->timeout_ms && elapsed + s->tick_ms + 1U >= delay);
      s->progressed.Post();
      for (unsigned step = 0; step < 2; ++step)
      {
        const uint32_t target = static_cast<uint32_t>(wakeup) + delay,
                       w0 = Thread::GetTime();
        Thread::SleepUntil(wakeup, delay);
        const uint32_t now = Thread::GetTime();
        TEST_ASSERT(static_cast<uint32_t>(wakeup) == target && now - w0 < s->timeout_ms &&
                    (now - target < UINT32_MAX / 2U || target - now <= s->tick_ms + 1U));
        s->progressed.Post();
      }
    }
    s->done.store(1U, std::memory_order_release);
#if !defined(LIBXR_SYSTEM_POSIX_HOST)
    for (;;) Thread::Sleep(UINT32_MAX);
#endif
  };
  worker.Create<Context*>(&ctx, fn, "xr_test_thread", stack_depth, priority);

  for (uint32_t r = 0; r < iterations; ++r)
    for (unsigned step = 0; step < 3; ++step)
      TEST_ASSERT(ctx.progressed.Wait(timeout_ms) == ErrorCode::OK);
  for (const uint32_t t0 = Thread::GetTime();
       ctx.done.load(std::memory_order_acquire) == 0U; Thread::Sleep(1))
    TEST_ASSERT(Thread::GetTime() - t0 < timeout_ms);
  TEST_ASSERT(ctx.progressed.Wait(0) == ErrorCode::TIMEOUT);
}
}  // namespace LibXR::Test
#endif
