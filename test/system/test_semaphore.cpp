/**
 * @file test_semaphore.cpp
 * @brief Semaphore 计数与唤醒测试 / Semaphore counting and wakeup tests.
 */

#include "libxr_def.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

void test_semaphore()
{
  LibXR::Semaphore sem(0);
  LibXR::Thread thread;
  TEST_ASSERT(sem.Wait(0) == LibXR::ErrorCode::TIMEOUT);
  sem.Post();
  sem.Post();
  TEST_ASSERT(sem.Wait(0) == LibXR::ErrorCode::OK &&
              sem.Wait(0) == LibXR::ErrorCode::OK &&
              sem.Wait(0) == LibXR::ErrorCode::TIMEOUT);
  thread.Create<LibXR::Semaphore*>(
      &sem,
      [](LibXR::Semaphore* s)
      {
        LibXR::Thread::Sleep(50);
        s->Post();
      },
      "semaphore_thread", 512, LibXR::Thread::Priority::REALTIME);
  TEST_ASSERT(sem.Wait(200) == LibXR::ErrorCode::OK &&
              thread.Join() == LibXR::ErrorCode::OK);
}
