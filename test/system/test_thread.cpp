/**
 * @file test_thread.cpp
 * @brief Thread 在 Linux 上的测试 / Thread tests on Linux.
 */

#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

void test_thread()
{
  constexpr uint64_t WRAP = uint64_t{1} << 32;
  constexpr uint32_t HALF_WRAP = uint32_t{1} << 31;
  struct DeadlineCase
  {
    uint64_t prev;
    uint32_t now, period;
    uint64_t expect;
  };
  for (const auto& c : {
           DeadlineCase{1000, 995, 10, 1005},
           DeadlineCase{1000, 980, 10, 990},
           DeadlineCase{1000, 990, 10, 1000},
           DeadlineCase{1000, 990, 0, 990},
           DeadlineCase{WRAP - 2, UINT32_MAX - 1, 3, WRAP + 1},
           DeadlineCase{WRAP + 2, UINT32_MAX, 5, WRAP + 4},
           DeadlineCase{WRAP + 10, 10, 1, WRAP + 11},
           DeadlineCase{WRAP + 10, 10, UINT32_MAX, 2 * WRAP + 9},
           DeadlineCase{WRAP + 100, HALF_WRAP + 93, HALF_WRAP + 8, WRAP + 101},
           DeadlineCase{2 * WRAP - 1, UINT32_MAX, 1, 2 * WRAP},
           DeadlineCase{2 * WRAP + 2, 0, 1, 2 * WRAP + 1},
           DeadlineCase{3 * WRAP + 10, 10, 1, 3 * WRAP + 11},
           DeadlineCase{100, 150, 20, 170},
           DeadlineCase{100, UINT32_MAX - 1, 3, WRAP + 1},
           DeadlineCase{UINT32_MAX - 5, UINT32_MAX, 10, WRAP + 9},
       })
  {
    TEST_ASSERT(LibXR::Detail::ResolveSleepUntilDeadline(c.prev, c.now, c.period) ==
                c.expect);
  }

  LibXR::Thread thread;
  LibXR::Semaphore sem(0);
  thread.Create<LibXR::Semaphore*>(
      &sem, [](LibXR::Semaphore* s) { s->Post(); }, "test_task", 512,
      LibXR::Thread::Priority::REALTIME);
  TEST_ASSERT(sem.Wait(200) == LibXR::ErrorCode::OK &&
              thread.Join() == LibXR::ErrorCode::OK);

  const uint32_t t0 = LibXR::Thread::GetTime();
  LibXR::Thread::Sleep(20);
  TEST_ASSERT(LibXR::Thread::GetTime() - t0 >= 15);

  LibXR::MillisecondTimestamp wakeup = LibXR::Thread::GetTime();
  const uint32_t p0 = wakeup;
  LibXR::Thread::SleepUntil(wakeup, 10);
  const uint32_t t1 = LibXR::Thread::GetTime();
  LibXR::Thread::SleepUntil(wakeup, 10);
  const uint32_t t2 = LibXR::Thread::GetTime();
  TEST_ASSERT(t1 - p0 >= 8 && t2 - p0 >= 18 && t2 >= t1);
}
