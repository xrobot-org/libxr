/**
 * @file test_timer.cpp
 * @brief Timer 周期与调度测试 / Timer period and scheduling tests.
 *
 * 手动 Refresh 检查停止、恢复和周期修改；另一个进程检查真实调度线程的回调。
 * Use manual Refresh for stop/resume and period changes; a separate process checks real
 * scheduling.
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
              &LibXR::Timer::tail_sentinel_);
  TEST_ASSERT(LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);
  // 第一次 Add 之前的 Refresh 不创建任务列表和调度线程。
  // A Refresh before the first Add creates neither the task list nor a scheduler thread.
  LibXR::Timer::Refresh();
  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) ==
              &LibXR::Timer::tail_sentinel_);
  TEST_ASSERT(LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);
  // 预先置位线程启动标记，让 Add 不创建调度线程；后面的 Refresh 全由本测试逐步调用。
  // Mark the thread as already started so Add does not launch a scheduler; this test
  // drives every Refresh.
  LibXR::Timer::thread_started_.store(1U, std::memory_order_relaxed);
  unsigned callbacks = 0;
  auto handle = LibXR::Timer::CreateTask<unsigned*>([](unsigned* count) { ++*count; },
                                                    &callbacks, 3);
  LibXR::Timer::Add(handle);

  // 头插一个保持未启用的节点，覆盖 Refresh 遍历头部 continue 后仍正常推进到尾节点。
  // Prepend a disabled head node so Refresh exercises the !enable_ continue path while
  // advancing to the enabled tail node.
  unsigned disabled_callbacks = 0;
  auto disabled_handle = LibXR::Timer::CreateTask<unsigned*>(
      [](unsigned* count) { ++*count; }, &disabled_callbacks, 1);
  LibXR::Timer::Add(disabled_handle);
  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) == disabled_handle);
  TEST_ASSERT(disabled_handle->next_.load(std::memory_order_acquire) == handle);
  TEST_ASSERT(handle->next_.load(std::memory_order_acquire) ==
              &LibXR::Timer::tail_sentinel_);

  auto advance = [](unsigned ticks)
  {
    for (unsigned tick = 0; tick < ticks; ++tick)
    {
      LibXR::Timer::Refresh();
    }
  };

  // 未启动时不会累计到期；下面的步数都是 Refresh 次数，不是墙钟时间。
  // A disabled timer does not advance toward firing; these steps count Refresh calls, not
  // wall time.
  advance(6);
  TEST_ASSERT(callbacks == 0);
  LibXR::Timer::Start(handle);
  advance(2);
  TEST_ASSERT(callbacks == 0);
  // 已经走过两步，停止期间保留进度；恢复后再走一步就满三步。
  // Two steps have elapsed. Stop preserves that progress, so one step after restart
  // completes the period.
  LibXR::Timer::Stop(handle);
  advance(5);
  TEST_ASSERT(callbacks == 0);
  LibXR::Timer::Start(handle);
  advance(1);
  TEST_ASSERT(callbacks == 1);
  advance(2);
  TEST_ASSERT(callbacks == 1);
  advance(1);
  TEST_ASSERT(callbacks == 2);

  LibXR::Timer::SetCycle(handle, 5);
  advance(4);
  TEST_ASSERT(callbacks == 2);
  // 当前已累计四步；缩短周期不清零计数，因此下一次 Refresh 就会触发。
  // Four steps are already counted; shortening the period keeps that count, so the next
  // Refresh fires.
  LibXR::Timer::SetCycle(handle, 2);
  advance(1);
  TEST_ASSERT(callbacks == 3);
  advance(1);
  TEST_ASSERT(callbacks == 3);
  advance(1);
  TEST_ASSERT(callbacks == 4);
  LibXR::Timer::Stop(handle);
  advance(6);
  TEST_ASSERT(callbacks == 4);
  TEST_ASSERT(disabled_callbacks == 0);
  std::fprintf(stderr,
               "timer_semantics: disabled, exact cycles, stop/resume phase, SetCycle "
               "passed; callbacks=%u\n",
               callbacks);
}

void test_timer_scheduler()
{
  constexpr unsigned kWorkers = 4U;

  struct SharedState
  {
    std::atomic<unsigned> ready{0U};
    std::atomic<bool> go{false};
    std::atomic<unsigned> active_callbacks{0U};
    std::atomic<bool> reentered{false};
    std::atomic<unsigned> finished_workers{0U};
    LibXR::Semaphore all_completed;
  };

  struct WorkerState
  {
    SharedState* shared = nullptr;
    LibXR::Timer::TimerHandle handle = nullptr;
    std::atomic<unsigned> callbacks{0U};
    bool counted_done = false;
  };

  TEST_ASSERT(LibXR::Timer::head_.load(std::memory_order_acquire) ==
              &LibXR::Timer::tail_sentinel_);
  TEST_ASSERT(LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 0U);
  // 调度线程常驻；上下文保留到隔离进程退出，不能在回调可能使用它时释放。
  // The scheduler persists; keep its context until the isolated process exits.
  auto* shared = new SharedState;
  auto* states = new WorkerState[kWorkers];
  for (unsigned i = 0U; i < kWorkers; ++i)
  {
    states[i].shared = shared;
    states[i].handle = LibXR::Timer::CreateTask<WorkerState*>(
        [](WorkerState* worker)
        {
          if (worker->shared->active_callbacks.fetch_add(1U, std::memory_order_acq_rel) !=
              0U)
          {
            worker->shared->reentered.store(true, std::memory_order_release);
          }

          if (worker->callbacks.fetch_add(1U, std::memory_order_relaxed) + 1U == 3U &&
              !worker->counted_done)
          {
            worker->counted_done = true;
            LibXR::Timer::Stop(worker->handle);
            if (worker->shared->finished_workers.fetch_add(1U,
                                                           std::memory_order_acq_rel) +
                    1U ==
                kWorkers)
            {
              worker->shared->all_completed.Post();
            }
          }

          worker->shared->active_callbacks.fetch_sub(1U, std::memory_order_release);
        },
        &states[i], 2U);
    // 先启用再并发 Add，避免调度线程首轮刷新时漏掉或提前计数。
    // Enable before concurrent Add so the scheduler sees enabled handles immediately.
    LibXR::Timer::Start(states[i].handle);
  }

  std::thread workers[kWorkers];
  for (unsigned i = 0U; i < kWorkers; ++i)
  {
    workers[i] = std::thread(
        [shared, handle = states[i].handle]()
        {
          shared->ready.fetch_add(1U, std::memory_order_acq_rel);
          while (!shared->go.load(std::memory_order_acquire))
          {
          }
          LibXR::Timer::Add(handle);
        });
  }

  while (shared->ready.load(std::memory_order_acquire) < kWorkers)
  {
  }
  shared->go.store(true, std::memory_order_release);
  for (unsigned i = 0U; i < kWorkers; ++i)
  {
    workers[i].join();
  }

  TEST_ASSERT(shared->all_completed.Wait(2000) == LibXR::ErrorCode::OK);
  TEST_ASSERT(LibXR::Timer::thread_started_.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(!shared->reentered.load(std::memory_order_acquire));

  unsigned list_nodes = 0U;
  unsigned seen_mask = 0U;
  for (auto* pos = LibXR::Timer::head_.load(std::memory_order_acquire);
       pos != &LibXR::Timer::tail_sentinel_;
       pos = pos->next_.load(std::memory_order_acquire))
  {
    ++list_nodes;
    for (unsigned i = 0U; i < kWorkers; ++i)
    {
      if (pos == states[i].handle)
      {
        seen_mask |= (1U << i);
      }
    }
  }
  TEST_ASSERT(list_nodes == kWorkers);
  TEST_ASSERT(seen_mask == ((1U << kWorkers) - 1U));

  for (unsigned i = 0U; i < kWorkers; ++i)
  {
    TEST_ASSERT(states[i].callbacks.load(std::memory_order_acquire) == 3U);
  }

  std::fprintf(
      stderr,
      "timer_scheduler: 4-thread concurrent Add launched 1 scheduler with 3 callbacks "
      "each and zero reentry\n");
}
