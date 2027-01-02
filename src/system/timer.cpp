#include "timer.hpp"

#include <type_traits>

using namespace LibXR;

static_assert(sizeof(void*) != 8 || sizeof(Timer::ControlBlock) == 32U);
static_assert(sizeof(void*) != 4 || sizeof(Timer::ControlBlock) == 20U);
static_assert(std::is_trivially_destructible_v<Timer::ControlBlock>);
static_assert(std::is_trivially_destructible_v<decltype(Timer::tail_sentinel_)>);
static_assert(std::is_trivially_destructible_v<decltype(Timer::head_)>);

void Timer::Start(TimerHandle handle)
{
  ASSERT(handle != nullptr);
  handle->enable_ = true;
}

void Timer::Stop(TimerHandle handle)
{
  ASSERT(handle != nullptr);
  handle->enable_ = false;
}

void Timer::SetCycle(TimerHandle handle, uint32_t cycle)
{
  ASSERT(handle != nullptr);
  ASSERT(cycle > 0);
  handle->cycle_ = cycle;
}

void Timer::RefreshThreadFunction(void*)
{
  MillisecondTimestamp time = Thread::GetTime();
  while (true)
  {
    Timer::Refresh();
    Thread::SleepUntil(time, 1);
  }
}

void Timer::Add(TimerHandle handle)
{
  ASSERT(handle != nullptr);
  ASSERT(handle->fun_ != nullptr);
  ASSERT(handle->cycle_ > 0U);
#ifdef LIBXR_DEBUG_BUILD
  ASSERT(handle != &tail_sentinel_);
  ASSERT(handle->next_.load(std::memory_order_relaxed) == nullptr);
#endif

  ControlBlock* current_head = head_.load(std::memory_order_acquire);
  do
  {
#ifdef LIBXR_DEBUG_BUILD
    for (ControlBlock* pos = current_head; pos != &tail_sentinel_;
         pos = pos->next_.load(std::memory_order_acquire))
    {
      ASSERT(pos != handle);
    }
#endif
    handle->next_.store(current_head, std::memory_order_relaxed);
  } while (!head_.compare_exchange_weak(current_head, handle, std::memory_order_release,
                                        std::memory_order_acquire));

#ifndef LIBXR_NOT_SUPPORT_MUTI_THREAD
  uint32_t expected = 0U;
  if (thread_started_.compare_exchange_strong(expected, 1U, std::memory_order_acq_rel,
                                              std::memory_order_acquire))
  {
    thread_handle_.Create<void*>(nullptr, RefreshThreadFunction, "libxr_timer_task",
                                 stack_depth_, priority_);
  }
#endif
}

void Timer::Refresh()
{
  for (ControlBlock* pos = head_.load(std::memory_order_acquire); pos != &tail_sentinel_;
       pos = pos->next_.load(std::memory_order_acquire))
  {
    if (!pos->enable_)
    {
      continue;
    }

    pos->count_++;

    if (pos->count_ >= pos->cycle_)
    {
      pos->count_ = 0;
      pos->Run();
    }
  }
}
