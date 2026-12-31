/**
 * @file test_mutex.hpp
 * @brief 实际系统的互斥锁测试 / Mutex tests on the target system.
 */
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mutex.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

#if !defined(LIBXR_NOT_SUPPORT_MUTI_THREAD)
namespace LibXR::Test
{
/**
 * @brief 检查互斥与解锁后的任务进展 / Check exclusion and progress after unlock.
 * @param stack_depth 辅助线程栈大小（字节）/ Helper thread stack size in bytes.
 * @param priority 辅助线程优先级 / Helper thread priority.
 * @param timeout_ms 等待上限 / Deadline in milliseconds.
 * @param iterations 争用轮数 / Contention rounds.
 */
inline void TestMutex(size_t stack_depth,
                      Thread::Priority priority = Thread::Priority::MEDIUM,
                      uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
{
  TEST_ASSERT(stack_depth > 0U && iterations > 0 && iterations <= UINT32_MAX / 2U);
  struct Context
  {
    Mutex mutex;
    Semaphore release{0}, tried{0}, finished{0};
    std::atomic<uint32_t> done{0}, inside{0}, writes{0};
    uint32_t timeout_ms, iterations;
  } ctx{{}, {0}, {0}, {0}, 0, 0, 0, timeout_ms, iterations};

  Thread worker;
  auto fn = [](Context* s)
  {
    for (uint32_t r = 0; r < s->iterations; ++r)
    {
      TEST_ASSERT(s->release.Wait(s->timeout_ms) == ErrorCode::OK &&
                  s->mutex.TryLock() == ErrorCode::BUSY);
      s->tried.Post();
      TEST_ASSERT(s->mutex.Lock() == ErrorCode::OK &&
                  s->inside.fetch_add(1, std::memory_order_relaxed) == 0);
      const uint32_t v = s->writes.load(std::memory_order_relaxed);
      Thread::Yield();
      s->writes.store(v + 1U, std::memory_order_relaxed);
      TEST_ASSERT(s->inside.fetch_sub(1, std::memory_order_relaxed) == 1);
      s->mutex.Unlock();
      s->finished.Post();
    }
    s->done.store(1U, std::memory_order_release);
#if !defined(LIBXR_SYSTEM_POSIX_HOST)
    for (;;) Thread::Sleep(UINT32_MAX);
#endif
  };
  worker.Create<Context*>(&ctx, fn, "xr_test_mutex", stack_depth, priority);

  for (uint32_t r = 0; r < iterations; ++r)
  {
    TEST_ASSERT(ctx.mutex.TryLock() == ErrorCode::OK &&
                ctx.inside.fetch_add(1, std::memory_order_relaxed) == 0);
    ctx.writes.store(ctx.writes.load(std::memory_order_relaxed) + 1U,
                     std::memory_order_relaxed);
    ctx.release.Post();
    TEST_ASSERT(ctx.tried.Wait(timeout_ms) == ErrorCode::OK &&
                ctx.writes.load(std::memory_order_relaxed) == 2U * r + 1U &&
                ctx.inside.fetch_sub(1, std::memory_order_relaxed) == 1);
    ctx.mutex.Unlock();
    TEST_ASSERT(ctx.finished.Wait(timeout_ms) == ErrorCode::OK &&
                ctx.writes.load(std::memory_order_relaxed) == 2U * (r + 1U));
  }
  for (const uint32_t t0 = Thread::GetTime();
       ctx.done.load(std::memory_order_acquire) == 0U; Thread::Sleep(1))
    TEST_ASSERT(Thread::GetTime() - t0 < timeout_ms);
  TEST_ASSERT(ctx.inside.load(std::memory_order_relaxed) == 0 &&
              ctx.mutex.TryLock() == ErrorCode::OK);
  ctx.mutex.Unlock();
}
}  // namespace LibXR::Test
#endif
