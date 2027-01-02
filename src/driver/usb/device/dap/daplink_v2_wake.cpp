#include "daplink_v2_wake.hpp"

#include "timebase.hpp"

namespace LibXR::USB::Detail
{

void DapLinkV2Wake::Notify(bool in_isr)
{
  if (step_wait_.exchange(0u, std::memory_order_acq_rel) != 0u)
  {
    cmd_sem_.PostFromCallback(in_isr);
  }
}

void DapLinkV2Wake::WakeExternal(bool in_isr)
{
  wake_pending_.store(1u, std::memory_order_release);
  std::atomic_thread_fence(std::memory_order_seq_cst);
  Notify(in_isr);
}

void DapLinkV2Wake::NotifyRespSlotFreed(bool in_isr)
{
  resp_seq_.fetch_add(1u, std::memory_order_release);
  std::atomic_thread_fence(std::memory_order_seq_cst);
  Notify(in_isr);
}

uint32_t DapLinkV2Wake::StartTimestampMs(uint32_t timeout_ms)
{
  if (timeout_ms == 0u || timeout_ms == UINT32_MAX)
  {
    return 0u;
  }
  return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
}

uint32_t DapLinkV2Wake::RemainingTimeoutMs(uint32_t start_ms, uint32_t timeout_ms)
{
  if (timeout_ms == 0u || timeout_ms == UINT32_MAX)
  {
    return timeout_ms;
  }
  const uint32_t elapsed =
      static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) - start_ms;
  return (elapsed >= timeout_ms) ? 0u : (timeout_ms - elapsed);
}

void DapLinkV2Wake::DisarmWait()
{
  if (step_wait_.exchange(0u, std::memory_order_acq_rel) == 0u)
  {
    (void)cmd_sem_.Wait(0U);
  }
}

ErrorCode DapLinkV2Wake::WaitUntil(uint32_t start_ms, uint32_t timeout_ms,
                                   bool allow_ext_on_zero, PollFun poll, void* ctx)
{
  bool allow_ext = (timeout_ms != 0u) || allow_ext_on_zero;
  while (true)
  {
    const PollResult st = poll(ctx, allow_ext);
    if (st != PollResult::SLEEP)
    {
      return (st == PollResult::READY_OK) ? ErrorCode::OK : ErrorCode::TIMEOUT;
    }
    if (timeout_ms == 0u)
    {
      return ErrorCode::TIMEOUT;
    }
    const uint32_t rem = RemainingTimeoutMs(start_ms, timeout_ms);
    if (rem == 0u)
    {
      return ErrorCode::TIMEOUT;
    }
    // 挂起前在 step_wait_ == 0 下排空滞后令牌，避免 Notify 分两步导致的残留积累
    // Drain any deferred token from a prior split Notify() while step_wait_ == 0
    while (cmd_sem_.Wait(0U) == ErrorCode::OK)
    {
    }
    step_wait_.store(1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    const PollResult st2 = poll(ctx, true);
    if (st2 != PollResult::SLEEP)
    {
      DisarmWait();
      return (st2 == PollResult::READY_OK) ? ErrorCode::OK : ErrorCode::TIMEOUT;
    }
    if (cmd_sem_.Wait(rem) != ErrorCode::OK)
    {
      DisarmWait();
      const PollResult st3 = poll(ctx, true);
      return (st3 == PollResult::READY_OK) ? ErrorCode::OK : ErrorCode::TIMEOUT;
    }
    DisarmWait();
    allow_ext = true;
  }
}

}  // namespace LibXR::USB::Detail
