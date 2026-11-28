/**
 * @file test_thread.hpp
 * @brief 在实际系统上检查 Thread 的延时 / Check Thread delays on the target system.
 *
 * 在辅助线程中检查 Sleep、SleepUntil 及计划唤醒时间。
 * Check Sleep, SleepUntil and scheduled wake times in a helper thread.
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
 * @param tick_ms 调度 tick 的毫秒数，向上取整 / Scheduler tick duration rounded up to
 * milliseconds.
 * @param stack_depth 辅助线程栈大小（字节，按平台指定，如 Cortex-M 2048、
 *        ESP32/Linux 4096）/ Helper thread stack size in bytes (choose per target).
 * @param priority 辅助线程优先级 / Helper thread priority.
 * @param timeout_ms 每次进度等待的上限 / Deadline for each progress wait.
 * @param iterations 重复轮数 / Number of rounds.
 */
inline void TestThread(uint32_t tick_ms, size_t stack_depth,
                       Thread::Priority priority = Thread::Priority::MEDIUM,
                       uint32_t timeout_ms = 1000, uint32_t iterations = 100)
{
  TEST_ASSERT(stack_depth > 0U);
  TEST_ASSERT(iterations > 0);
  TEST_ASSERT(tick_ms > 0 && tick_ms <= timeout_ms / 16U);
  struct Context
  {
    uint32_t tick_ms;
    uint32_t timeout_ms;
    uint32_t iterations;
    Semaphore progressed;
    std::atomic<uint32_t> done{0};
  } context{tick_ms, timeout_ms, iterations, {0}, 0};

  Thread worker;
  worker.Create<Context*>(
      &context,
      [](Context* self)
      {
        const uint32_t total_rounds = self->iterations;
        const uint32_t tick = self->tick_ms;
        const uint32_t deadline_ms = self->timeout_ms;
        MillisecondTimestamp wakeup = Thread::GetTime();
        for (uint32_t round = 0; round < total_rounds; ++round)
        {
          const uint32_t delay = (4U + round % 4U) * tick;
          const uint32_t start = Thread::GetTime();
          Thread::Sleep(delay);
          const uint32_t elapsed = Thread::GetTime() - start;
          TEST_ASSERT(elapsed < deadline_ms);
          TEST_ASSERT(elapsed + tick + 1U >= delay);
          self->progressed.Post();

          // 沿用上一轮的计划时间，兼顾已过期的等待和下一次真正阻塞的等待。
          // Keep the schedule across rounds, exercising both overdue and future waits.
          for (unsigned step = 0; step < 2; ++step)
          {
            const uint32_t target = static_cast<uint32_t>(wakeup) + delay;
            const uint32_t wait_start = Thread::GetTime();
            Thread::SleepUntil(wakeup, delay);
            const uint32_t now = Thread::GetTime();
            TEST_ASSERT(static_cast<uint32_t>(wakeup) == target);
            TEST_ASSERT(now - wait_start < deadline_ms);
            // 允许一个 tick 的边界误差和不足 1ms 的取整误差，不要求准点唤醒。
            // Allow one tick plus millisecond truncation; do not require exact wakeup
            // time.
            TEST_ASSERT(now - target < UINT32_MAX / 2U || target - now <= tick + 1U);
            self->progressed.Post();
          }
        }
        // 所有信号量 Post 均已返回，以单条 release 原子写结束对栈上下文的最后访问。
        // All Semaphore::Post calls have returned; publish completion with one final
        // atomic store so caller teardown cannot race with Post() epilogues.
        self->done.store(1U, std::memory_order_release);
#if !defined(LIBXR_SYSTEM_POSIX_HOST)
        for (;;)
        {
          Thread::Sleep(UINT32_MAX);
        }
#endif
      },
      "xr_test_thread", stack_depth, priority);

  for (uint32_t round = 0; round < iterations; ++round)
  {
    for (unsigned step = 0; step < 3; ++step)
    {
      TEST_ASSERT(context.progressed.Wait(timeout_ms) == ErrorCode::OK);
    }
  }
  const uint32_t done_start = Thread::GetTime();
  while (context.done.load(std::memory_order_acquire) == 0U)
  {
    TEST_ASSERT(Thread::GetTime() - done_start < timeout_ms);
    Thread::Sleep(1);
  }
  TEST_ASSERT(context.progressed.Wait(0) == ErrorCode::TIMEOUT);
}
}  // namespace LibXR::Test
#endif
