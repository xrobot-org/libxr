/**
 * @file test_none_semaphore.cpp
 * @brief 裸机后端 Semaphore 原子计数与空闲定时刷新测试 /
 *        Bare-metal Semaphore atomic count and idle-timer refresh tests.
 */
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "semaphore.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"
#include "timer.hpp"

namespace
{
std::atomic<uint32_t> now_ms{UINT32_MAX - 2U};
std::atomic<uint32_t> auto_step_enabled{0U};
std::atomic<uint32_t> auto_step_skip{0U};

struct TimerContext
{
  LibXR::Semaphore* sem;
  uint32_t target_tick = 0U;
  uint32_t ticks = 0U;
};

void SyncRefreshBaseline(TimerContext& ctx)
{
  ctx.target_tick = 0U;
  uint32_t prev = 0U;
  do
  {
    prev = ctx.ticks;
    LibXR::Timer::RefreshTimerInIdle();
  } while (ctx.ticks != prev);
}

void TestBasicCounting(LibXR::Semaphore& sem)
{
  using namespace LibXR;

  TEST_ASSERT(sem.Value() == 0U);
  TEST_ASSERT(sem.Wait(0U) == ErrorCode::TIMEOUT);

  sem.Post();
  sem.PostFromCallback(true);
  TEST_ASSERT(sem.Value() == 2U);
  TEST_ASSERT(sem.Wait(0U) == ErrorCode::OK);
  TEST_ASSERT(sem.Value() == 1U);
  TEST_ASSERT(sem.Wait(0U) == ErrorCode::OK);
  TEST_ASSERT(sem.Value() == 0U);
  TEST_ASSERT(sem.Wait(0U) == ErrorCode::TIMEOUT);
}

void TestTimedWaitAndBoundary(LibXR::Semaphore& sem)
{
  using namespace LibXR;

  // 建立 RefreshTimerInIdle() 静态基准（UINT32_MAX - 2U）。
  Timer::RefreshTimerInIdle();

  TimerContext ctx{&sem, 4U, 0U};
  auto handle = Timer::CreateTask(
      +[](TimerContext* state)
      {
        ++state->ticks;
        if (state->target_tick != 0U && state->ticks == state->target_tick)
        {
          state->sem->PostFromCallback(true);
        }
      },
      &ctx, 1U);
  Timer::Add(handle);
  Timer::Start(handle);

  // 1. 跨 UINT32_MAX 回绕的定时唤醒。
  auto_step_skip.store(1U, std::memory_order_relaxed);
  auto_step_enabled.store(1U, std::memory_order_release);
  TEST_ASSERT(sem.Wait(10U) == ErrorCode::OK);
  auto_step_enabled.store(0U, std::memory_order_release);
  TEST_ASSERT(ctx.ticks >= 4U);
  TEST_ASSERT(static_cast<uint32_t>(Timebase::GetMilliseconds()) < 16U);

  // 2. 确定性超时到期。
  ctx.target_tick = 0U;
  const uint32_t before_timeout = Timebase::GetMilliseconds();
  auto_step_skip.store(1U, std::memory_order_relaxed);
  auto_step_enabled.store(1U, std::memory_order_release);
  TEST_ASSERT(sem.Wait(5U) == ErrorCode::TIMEOUT);
  auto_step_enabled.store(0U, std::memory_order_release);
  const uint32_t after_timeout = Timebase::GetMilliseconds();
  TEST_ASSERT(static_cast<uint32_t>(after_timeout - before_timeout) >= 5U);
  TEST_ASSERT(sem.Value() == 0U);

  // 3. 非回绕常规区间定时唤醒。
  ctx.ticks = 0U;
  ctx.target_tick = 3U;
  auto_step_skip.store(1U, std::memory_order_relaxed);
  auto_step_enabled.store(1U, std::memory_order_release);
  TEST_ASSERT(sem.Wait(20U) == ErrorCode::OK);
  auto_step_enabled.store(0U, std::memory_order_release);
  TEST_ASSERT(ctx.ticks >= 3U);

  // 4. 超时边界精确到点唤醒：最后一次 RefreshTimerInIdle() 触发 Post 后不得漏消费。
  SyncRefreshBaseline(ctx);
  ctx.ticks = 0U;
  ctx.target_tick = 1U;
  auto_step_skip.store(1U, std::memory_order_relaxed);
  auto_step_enabled.store(1U, std::memory_order_release);
  TEST_ASSERT(sem.Wait(1U) == ErrorCode::OK);
  auto_step_enabled.store(0U, std::memory_order_release);
  Timer::Stop(handle);
  TEST_ASSERT(ctx.ticks == 1U);
  TEST_ASSERT(sem.Value() == 0U);
}

void TestConcurrentPostAndWait()
{
  using namespace LibXR;

  constexpr uint32_t TOTAL_POSTS = 20000U;
  Semaphore stress_sem(0U);
  uint32_t published_value = 0U;

  std::thread producer(
      [&]
      {
        for (uint32_t i = 1U; i <= TOTAL_POSTS; ++i)
        {
          if (i == 1U)
          {
            published_value = 0x5A5AU;
          }
          stress_sem.PostFromCallback((i & 1U) != 0U);
        }
      });

  uint32_t consumed = 0U;
  while (consumed < TOTAL_POSTS)
  {
    if (stress_sem.Wait(0U) == ErrorCode::OK)
    {
      if (consumed == 0U)
      {
        TEST_ASSERT(published_value == 0x5A5AU);
      }
      ++consumed;
    }
    else
    {
      std::this_thread::yield();
    }
  }
  producer.join();
  TEST_ASSERT(stress_sem.Value() == 0U);
  TEST_ASSERT(stress_sem.Wait(0U) == ErrorCode::TIMEOUT);
}
}  // namespace

LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  const uint32_t cur = now_ms.load(std::memory_order_acquire);
  if (auto_step_enabled.load(std::memory_order_acquire) != 0U)
  {
    const uint32_t skip = auto_step_skip.load(std::memory_order_relaxed);
    if (skip > 0U)
    {
      auto_step_skip.store(skip - 1U, std::memory_order_relaxed);
    }
    else
    {
      now_ms.store(cur + 1U, std::memory_order_release);
    }
  }
  return cur;
}

LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds()
{
  return static_cast<uint64_t>(now_ms.load(std::memory_order_acquire)) * 1000U;
}

extern "C" void libxr_fatal_error(const char* file, uint32_t line, bool)
{
  std::fprintf(stderr, "%s:%u: product assertion failed\n", file ? file : "(no location)",
               line);
  std::abort();
}

extern "C" void libxr_fatal_error_and_print(const char* file, uint32_t line, bool in_isr)
{
  libxr_fatal_error(file, line, in_isr);
}

int main()
{
  LibXR::Semaphore sem(0U);
  TestBasicCounting(sem);
  TestTimedWaitAndBoundary(sem);
  TestConcurrentPostAndWait();
  std::puts("none semaphore: atomic_ref Post/Wait(0)/wraparound/timed-wait/Value passed");
  return 0;
}
