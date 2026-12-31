/**
 * @file test_timer.cpp
 * @brief Timer 周期与调度测试 / Timer period and scheduling tests.
 */

#include <atomic>
#include <cstdio>
#include <thread>

#include "semaphore.hpp"
#include "test_assert.hpp"
#include "timer.hpp"

void test_timer_semantics()
{
  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) ==
                  &LibXR::Timer::tail_sentinel_ &&
              LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);
  LibXR::Timer::Refresh();
  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) ==
                  &LibXR::Timer::tail_sentinel_ &&
              LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);

  LibXR::Timer::thread_started_.store(1U, std::memory_order_relaxed);
  unsigned callbacks = 0, disabled_callbacks = 0;
  auto inc = [](unsigned* c) { ++*c; };
  auto handle = LibXR::Timer::CreateTask<unsigned*>(inc, &callbacks, 3);
  auto disabled_handle = LibXR::Timer::CreateTask<unsigned*>(inc, &disabled_callbacks, 1);
  LibXR::Timer::Add(handle);
  LibXR::Timer::Add(disabled_handle);
  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) == disabled_handle &&
              disabled_handle->next_.load(std::memory_order_acquire) == handle &&
              handle->next_.load(std::memory_order_acquire) ==
                  &LibXR::Timer::tail_sentinel_);

  auto step = [&](unsigned ticks, unsigned expect_cb)
  {
    for (unsigned t = 0; t < ticks; ++t) LibXR::Timer::Refresh();
    TEST_ASSERT(callbacks == expect_cb);
  };
  step(6, 0);
  LibXR::Timer::Start(handle);
  step(2, 0);
  LibXR::Timer::Stop(handle);
  step(5, 0);
  LibXR::Timer::Start(handle);
  step(1, 1);
  step(2, 1);
  step(1, 2);
  LibXR::Timer::SetCycle(handle, 5);
  step(4, 2);
  LibXR::Timer::SetCycle(handle, 2);
  step(1, 3);
  step(1, 3);
  step(1, 4);
  LibXR::Timer::Stop(handle);
  step(6, 4);
  TEST_ASSERT(disabled_callbacks == 0);
  std::fprintf(stderr, "timer_semantics passed; callbacks=%u\n", callbacks);
}

void test_timer_scheduler()
{
  constexpr unsigned WORKERS = 4U;
  struct Shared
  {
    std::atomic<unsigned> ready{0U}, active{0U}, finished{0U};
    std::atomic<bool> go{false}, reentered{false};
    LibXR::Semaphore done;
  };
  struct Worker
  {
    Shared* s = nullptr;
    LibXR::Timer::TimerHandle h = nullptr;
    std::atomic<unsigned> cbs{0U};
    bool done = false;
  };

  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) ==
                  &LibXR::Timer::tail_sentinel_ &&
              LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);
  auto* shared = new Shared;
  auto* states = new Worker[WORKERS];
  std::thread workers[WORKERS];
  for (unsigned i = 0U; i < WORKERS; ++i)
  {
    states[i].s = shared;
    states[i].h = LibXR::Timer::CreateTask<Worker*>(
        [](Worker* w)
        {
          if (w->s->active.fetch_add(1U, std::memory_order_acq_rel) != 0U)
            w->s->reentered.store(true, std::memory_order_release);
          if (w->cbs.fetch_add(1U, std::memory_order_relaxed) + 1U == 3U && !w->done)
          {
            w->done = true;
            LibXR::Timer::Stop(w->h);
            if (w->s->finished.fetch_add(1U, std::memory_order_acq_rel) + 1U == WORKERS)
              w->s->done.Post();
          }
          w->s->active.fetch_sub(1U, std::memory_order_release);
        },
        &states[i], 2U);
    LibXR::Timer::Start(states[i].h);
    workers[i] = std::thread(
        [shared, h = states[i].h]()
        {
          shared->ready.fetch_add(1U, std::memory_order_acq_rel);
          while (!shared->go.load(std::memory_order_acquire))
          {
          }
          LibXR::Timer::Add(h);
        });
  }
  while (shared->ready.load(std::memory_order_acquire) < WORKERS)
  {
  }
  shared->go.store(true, std::memory_order_release);
  for (auto& w : workers) w.join();

  TEST_ASSERT(shared->done.Wait(2000) == LibXR::ErrorCode::OK &&
              LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 1U &&
              !shared->reentered.load(std::memory_order_acquire));
  unsigned nodes = 0U, mask = 0U;
  for (auto* p = LibXR::Timer::head_.load(std::memory_order_acquire);
       p != &LibXR::Timer::tail_sentinel_; p = p->next_.load(std::memory_order_acquire))
  {
    ++nodes;
    for (unsigned i = 0U; i < WORKERS; ++i) mask |= (p == states[i].h) ? (1U << i) : 0U;
  }
  TEST_ASSERT(nodes == WORKERS && mask == ((1U << WORKERS) - 1U));
  for (unsigned i = 0U; i < WORKERS; ++i)
    TEST_ASSERT(states[i].cbs.load(std::memory_order_acquire) == 3U);
  std::fprintf(stderr, "timer_scheduler passed\n");
}
