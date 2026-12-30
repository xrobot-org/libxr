#include "usb_detach_timer.hpp"

#include "libxr_assert.hpp"
#ifdef LIBXR_DEBUG_BUILD
#include "timebase.hpp"
#endif

namespace LibXR::USB
{

namespace
{
/// defer 失败后重试的间隔（毫秒）/ Retry interval after a failed defer (ms)
constexpr uint32_t DEFER_RETRY_MS = 1U;
#ifdef LIBXR_DEBUG_BUILD
/// 没有节拍的检测：Timebase 过了 detach_ms 的这么多倍而节拍没动 / Missing-tick check:
/// this many times detach_ms passed on Timebase while the tick did not move
constexpr uint32_t NO_TICK_FACTOR = 3U;

uint32_t NowMs() { return static_cast<uint32_t>(Timebase::GetMilliseconds()); }
#endif
}  // namespace

DetachTimer::DetachTimer(DeviceService& service, uint32_t detach_ms)
    : DetachTimer(service, detach_ms, nullptr, nullptr)
{
}

DetachTimer::DetachTimer(DeviceService& service, uint32_t detach_ms, DeferFun defer,
                         void* arg)
    : service_(service),
      detach_ms_(detach_ms),
      defer_(defer),
      defer_arg_(arg),
      condition_(Check, Done, this)
{
  ASSERT(detach_ms > 0U && detach_ms <= DriverAsyncCondition::MAX_WAIT_MS);
  // 没有节拍源时断开永远不结束：在构造时就失败，而不是之后悄悄断开。
  // Without a tick source a detach never ends: fail at construction rather than stay
  // detached silently later.
  REQUIRE(DriverAsyncCondition::HasTickSource());
}

void DetachTimer::Arm()
{
  if (elapsed_.load(std::memory_order_acquire) == 0U)
  {
    // 连续断开不重新计时：总线从第一次断开起一直保持断开。
    // Do not extend or restart an active detach count.
    return;
  }
#ifdef LIBXR_DEBUG_BUILD
  tick_at_halt_ = DriverAsyncCondition::TickCount();
  ms_at_halt_ = NowMs();
#endif
  elapsed_.store(0U, std::memory_order_release);
  const ErrorCode started = condition_.Start(detach_ms_, detach_ms_);
  ASSERT(started == ErrorCode::OK);
  UNUSED(started);
}

bool DetachTimer::Elapsed() const
{
  if (elapsed_.load(std::memory_order_acquire) != 0U)
  {
    return true;
  }
#ifdef LIBXR_DEBUG_BUILD
  const uint32_t elapsed = NowMs() - ms_at_halt_;
  ASSERT(elapsed < NO_TICK_FACTOR * detach_ms_ ||
         DriverAsyncCondition::TickCount() != tick_at_halt_);
  UNUSED(elapsed);
#endif
  return false;
}

void DetachTimer::CompleteDeferred()
{
  elapsed_.store(1U, std::memory_order_release);
  service_.Request(DeviceService::LIFECYCLE_EVENT, false);
}

bool DetachTimer::Check(void* arg)
{
  UNUSED(arg);
  return true;
}

void DetachTimer::Done(void* arg, ErrorCode result)
{
  UNUSED(result);
  auto* self = static_cast<DetachTimer*>(arg);
  if (self->defer_ == nullptr)
  {
    self->elapsed_.store(1U, std::memory_order_release);
    self->service_.Request(DeviceService::LIFECYCLE_EVENT, true);
    return;
  }
  if (!self->defer_(self->defer_arg_))
  {
    // 保持 elapsed_ == false 直到任务接管并调用 CompleteDeferred()，避免队满重试与
    // 后续 Arm() 重叠产生 ABA。
    // Keep elapsed_ false until the deferred task runs CompleteDeferred().
    (void)self->condition_.Start(DEFER_RETRY_MS, DEFER_RETRY_MS);
  }
}

}  // namespace LibXR::USB
