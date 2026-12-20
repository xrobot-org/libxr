/**
 * @file test_thread.cpp
 * @brief Thread 在 Linux 上的测试 / Thread tests on Linux.
 *
 * 检查线程创建、通知和 Join，以及 Sleep、SleepUntil 后经过的时间。
 * Check thread creation, notification, Join, and elapsed time after Sleep and SleepUntil.
 */

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
void TestSleepUntilDeadline()
{
  constexpr uint64_t WRAP = uint64_t{1} << 32;
  constexpr uint32_t HALF_WRAP = uint32_t{1} << 31;
  using LibXR::Detail::ResolveSleepUntilDeadline;

  TEST_ASSERT(ResolveSleepUntilDeadline(1000, 995, 10) == 1005);
  TEST_ASSERT(ResolveSleepUntilDeadline(1000, 980, 10) == 990);
  TEST_ASSERT(ResolveSleepUntilDeadline(1000, 990, 10) == 1000);
  TEST_ASSERT(ResolveSleepUntilDeadline(1000, 990, 0) == 990);
  TEST_ASSERT(ResolveSleepUntilDeadline(WRAP - 2, UINT32_MAX - 1, 3) == WRAP + 1);
  TEST_ASSERT(ResolveSleepUntilDeadline(WRAP + 2, UINT32_MAX, 5) == WRAP + 4);
  TEST_ASSERT(ResolveSleepUntilDeadline(WRAP + 10, 10, 1) == WRAP + 11);
  TEST_ASSERT(ResolveSleepUntilDeadline(WRAP + 10, 10, UINT32_MAX) == 2 * WRAP + 9);
  TEST_ASSERT(ResolveSleepUntilDeadline(WRAP + 100, HALF_WRAP + 93, HALF_WRAP + 8) ==
              WRAP + 101);
  TEST_ASSERT(ResolveSleepUntilDeadline(2 * WRAP - 1, UINT32_MAX, 1) == 2 * WRAP);
  TEST_ASSERT(ResolveSleepUntilDeadline(2 * WRAP + 2, 0, 1) == 2 * WRAP + 1);
  TEST_ASSERT(ResolveSleepUntilDeadline(3 * WRAP + 10, 10, 1) == 3 * WRAP + 11);
  TEST_ASSERT(ResolveSleepUntilDeadline(100, 150, 20) == 170);
  TEST_ASSERT(ResolveSleepUntilDeadline(100, UINT32_MAX - 1, 3) == WRAP + 1);
  TEST_ASSERT(ResolveSleepUntilDeadline(UINT32_MAX - 5, UINT32_MAX, 10) == WRAP + 9);
}
}  // namespace

void test_thread()
{
  TestSleepUntilDeadline();
  LibXR::Thread thread;
  LibXR::Semaphore sem(0);

  TEST_ASSERT(sem.Wait(0) == LibXR::ErrorCode::TIMEOUT);

  thread.Create<LibXR::Semaphore*>(
      &sem,
      [](LibXR::Semaphore* sem)
      {
        sem->Post();
        return;
      },
      "test_task", 512, LibXR::Thread::Priority::REALTIME);

  TEST_ASSERT(sem.Wait(200) == LibXR::ErrorCode::OK);
  TEST_ASSERT(thread.Join() == LibXR::ErrorCode::OK);

  const uint32_t sleep_start_ms = LibXR::Thread::GetTime();
  LibXR::Thread::Sleep(20);
  const uint32_t sleep_elapsed_ms = LibXR::Thread::GetTime() - sleep_start_ms;
  TEST_ASSERT(sleep_elapsed_ms >= 15);

  LibXR::MillisecondTimestamp wakeup = LibXR::Thread::GetTime();
  const uint32_t periodic_start_ms = wakeup;
  LibXR::Thread::SleepUntil(wakeup, 10);
  const uint32_t first_wakeup_ms = LibXR::Thread::GetTime();
  LibXR::Thread::SleepUntil(wakeup, 10);
  const uint32_t second_wakeup_ms = LibXR::Thread::GetTime();
  TEST_ASSERT(first_wakeup_ms - periodic_start_ms >= 8);
  TEST_ASSERT(second_wakeup_ms - periodic_start_ms >= 18);
  TEST_ASSERT(second_wakeup_ms >= first_wakeup_ms);
}
