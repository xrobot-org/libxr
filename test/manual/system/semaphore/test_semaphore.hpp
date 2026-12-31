/**
 * @file test_semaphore.hpp
 * @brief 实际系统的信号量测试 / Semaphore tests on the target system.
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
 * @brief 检查信号量计数与任务间通知 / Check counting and task-to-task notification.
 * @param tick_ms 调度 tick 毫秒数 / Scheduler tick duration (ms).
 * @param stack_depth 辅助线程栈大小（字节）/ Helper thread stack size in bytes.
 * @param priority 辅助线程优先级 / Helper thread priority.
 * @param timeout_ms 等待上限 / Deadline in milliseconds.
 * @param iterations 通知批次数 / Number of notification batches.
 */
inline void TestSemaphore(uint32_t tick_ms, size_t stack_depth,
                          Thread::Priority priority = Thread::Priority::MEDIUM,
                          uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
{
  TEST_ASSERT(stack_depth > 0U && iterations > 0 && tick_ms > 0 &&
              tick_ms <= timeout_ms / 16U);
  Semaphore count(0);
  TEST_ASSERT(count.Value() == 0 && count.Wait(0) == ErrorCode::TIMEOUT);
  count.PostFromCallback(false);
  TEST_ASSERT(count.Wait(0) == ErrorCode::OK);

  const uint32_t wait_ms = tick_ms * 4U, start = Thread::GetTime();
  TEST_ASSERT(count.Wait(wait_ms) == ErrorCode::TIMEOUT);
  const uint32_t elapsed = Thread::GetTime() - start;
  TEST_ASSERT(elapsed < timeout_ms && elapsed + tick_ms + 1U >= wait_ms);

  struct Context
  {
    Semaphore release{0}, notified{0}, batch_ready{0};
    std::atomic<uint32_t> done{0};
    uint32_t timeout_ms, iterations;
  } ctx{{0}, {0}, {0}, 0, timeout_ms, iterations};

  Thread worker;
  auto fn = [](Context* s)
  {
    for (uint32_t r = 0; r < s->iterations; ++r)
    {
      TEST_ASSERT(s->release.Wait(s->timeout_ms) == ErrorCode::OK);
      for (uint32_t i = 0, batch = 1U + r % 8U; i < batch; ++i)
      {
        (i % 2U == 0) ? s->notified.Post() : s->notified.PostFromCallback(false);
        Thread::Yield();
      }
      s->batch_ready.Post();
    }
    s->done.store(1U, std::memory_order_release);
#if !defined(LIBXR_SYSTEM_POSIX_HOST)
    for (;;) Thread::Sleep(UINT32_MAX);
#endif
  };
  worker.Create<Context*>(&ctx, fn, "xr_test_sem", stack_depth, priority);

  for (uint32_t r = 0; r < iterations; ++r)
  {
    const uint32_t batch = 1U + r % 8U;
    TEST_ASSERT(ctx.notified.Wait(0) == ErrorCode::TIMEOUT);
    ctx.release.Post();
    if (r % 2U == 0)
      TEST_ASSERT(ctx.batch_ready.Wait(timeout_ms) == ErrorCode::OK &&
                  ctx.notified.Value() == batch);
    for (uint32_t i = 0; i < batch; ++i)
      TEST_ASSERT(ctx.notified.Wait(timeout_ms) == ErrorCode::OK);
    TEST_ASSERT((r % 2U == 0 || ctx.batch_ready.Wait(timeout_ms) == ErrorCode::OK) &&
                ctx.notified.Wait(0) == ErrorCode::TIMEOUT);
  }
  for (const uint32_t t0 = Thread::GetTime();
       ctx.done.load(std::memory_order_acquire) == 0U; Thread::Sleep(1))
    TEST_ASSERT(Thread::GetTime() - t0 < timeout_ms);
  TEST_ASSERT(ctx.batch_ready.Wait(0) == ErrorCode::TIMEOUT);
}
}  // namespace LibXR::Test
#endif
