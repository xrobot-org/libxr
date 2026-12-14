#include "semaphore.hpp"

#include <atomic>

#include "libxr_def.hpp"
#include "timebase.hpp"
#include "timer.hpp"

using namespace LibXR;

static_assert(alignof(libxr_semaphore_handle) >=
              std::atomic_ref<uint32_t>::required_alignment);

namespace
{
bool TryAcquire(std::atomic_ref<uint32_t> count)
{
  uint32_t observed = count.load(std::memory_order_relaxed);
  while (observed > 0U)
  {
    if (count.compare_exchange_weak(observed, observed - 1U, std::memory_order_acquire,
                                    std::memory_order_relaxed))
    {
      return true;
    }
  }
  return false;
}
}  // namespace

Semaphore::Semaphore(uint32_t init_count) : semaphore_handle_(init_count) {}

Semaphore::~Semaphore() {}

void Semaphore::Post()
{
  std::atomic_ref<uint32_t> count(semaphore_handle_);
  count.fetch_add(1U, std::memory_order_release);
}

/*
 * 裸机后端说明 / Bare-metal backend note:
 * `Wait()` 在空转期间调用 `Timer::RefreshTimerInIdle()` 推进单线程协作式定时器调度，
 * 该调度通过重入保护确保同一时刻只在一个 `Timer::Refresh()` 循环内执行。
 * 因此，若在某个 `Timer` 回调内部调用 `Semaphore::Wait(timeout)` 等待仅由另一个
 * `Timer` 回调触发的 `Post()`，`Timer::Refresh()` 不会重入推进，调用将持续等到
 * `timeout` 到期并返回 `ErrorCode::TIMEOUT`（除非中断服务程序调用
 * `PostFromCallback()`）。
 *
 * `Wait()` polls `Timer::RefreshTimerInIdle()` to advance the single cooperative
 * timer scheduler, which guards against reentering `Timer::Refresh()`.
 * Therefore, waiting inside a `Timer` callback on a `Semaphore` that is only posted
 * by another `Timer` callback cannot advance `Timer::Refresh()` and will wait until
 * `timeout` expires and return `ErrorCode::TIMEOUT` (unless an ISR posts it).
 */
ErrorCode Semaphore::Wait(uint32_t timeout)
{
  std::atomic_ref<uint32_t> count(semaphore_handle_);
  if (TryAcquire(count))
  {
    return ErrorCode::OK;
  }
  if (timeout == 0U)
  {
    return ErrorCode::TIMEOUT;
  }

  const uint32_t now = Timebase::GetMilliseconds();

  while (uint32_t(Timebase::GetMilliseconds()) - now < timeout)
  {
    if (TryAcquire(count))
    {
      return ErrorCode::OK;
    }
    Timer::RefreshTimerInIdle();
  }
  return TryAcquire(count) ? ErrorCode::OK : ErrorCode::TIMEOUT;
}

void Semaphore::PostFromCallback(bool in_isr)
{
  UNUSED(in_isr);
  Post();
}

size_t Semaphore::Value()
{
  std::atomic_ref<uint32_t> count(semaphore_handle_);
  return count.load(std::memory_order_acquire);
}
