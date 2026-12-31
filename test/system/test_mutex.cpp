/**
 * @file test_mutex.cpp
 * @brief Mutex 加锁与竞争测试 / Mutex locking and contention tests.
 */

#include <atomic>

#include "libxr_def.hpp"
#include "mutex.hpp"
#include "semaphore.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

void test_mutex()
{
  struct Ctx
  {
    LibXR::Mutex* m;
    std::atomic<bool>* acquired;
    LibXR::Semaphore* done;
  };
  LibXR::Mutex mutex;
  LibXR::Semaphore done(0);
  std::atomic<bool> acquired(false);
  LibXR::Thread waiter;
  TEST_ASSERT(mutex.Lock() == LibXR::ErrorCode::OK &&
              mutex.TryLock() == LibXR::ErrorCode::BUSY);
  Ctx ctx{&mutex, &acquired, &done};
  waiter.Create<Ctx*>(
      &ctx,
      [](Ctx* c)
      {
        TEST_ASSERT(c->m->Lock() == LibXR::ErrorCode::OK);
        c->acquired->store(true, std::memory_order_release);
        c->m->Unlock();
        c->done->Post();
      },
      "mutex_waiter", 1024, LibXR::Thread::Priority::MEDIUM);
  LibXR::Thread::Sleep(20);
  TEST_ASSERT(!acquired.load(std::memory_order_acquire));
  mutex.Unlock();
  TEST_ASSERT(done.Wait(500) == LibXR::ErrorCode::OK &&
              waiter.Join() == LibXR::ErrorCode::OK &&
              acquired.load(std::memory_order_acquire) &&
              mutex.TryLock() == LibXR::ErrorCode::OK);
  mutex.Unlock();
}
