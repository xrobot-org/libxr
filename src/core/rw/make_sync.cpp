#include "make_sync.hpp"

#include "timebase.hpp"

using namespace LibXR;
using namespace LibXR::Detail;

namespace
{
// 仅在正有限超时且时基就绪时采样起点，避免零预算或无限等待产生额外读取。
// Sample start time only for positive finite timeouts when Timebase is ready.
uint32_t CaptureSubmitMs(uint32_t timeout_ms) noexcept
{
  return (timeout_ms != UINT32_MAX && timeout_ms != 0U && Timebase::IsReady())
             ? static_cast<uint32_t>(Timebase::GetMilliseconds())
             : 0U;
}

// 扣减提交到阻塞前的已耗时，用无符号减法处理 32 位毫秒回绕。
// Deduct submit-to-park elapsed time using wrap-safe 32-bit unsigned subtraction.
uint32_t RemainingTimeoutMs(uint32_t timeout_ms, uint32_t begin_ms) noexcept
{
  if (timeout_ms != 0U && Timebase::IsReady())
  {
    const uint32_t elapsed =
        static_cast<uint32_t>(Timebase::GetMilliseconds()) - begin_ms;
    return elapsed < timeout_ms ? timeout_ms - elapsed : 0U;
  }
  return timeout_ms;
}
}  // namespace

uint32_t SyncCoreBase::BeginSubmit(uint32_t timeout_ms) noexcept
{
  phase_.store(static_cast<uint32_t>(Phase::SUBMITTING), std::memory_order_relaxed);
  return CaptureSubmitMs(timeout_ms);
}

ErrorCode SyncCoreBase::FinishSubmit(AsyncRequest req, uint32_t timeout_ms,
                                     uint32_t begin_ms) noexcept
{
  if (!req.Ok())
  {
    return req.SubmitResult();
  }

  uint32_t expected = static_cast<uint32_t>(Phase::SUBMITTING);
  if (phase_.compare_exchange_strong(expected, static_cast<uint32_t>(Phase::WAITING),
                                     std::memory_order_acq_rel,
                                     std::memory_order_acquire))
  {
    if (timeout_ms == UINT32_MAX)
    {
      Detail::WaitClaimedNotification(sem_);
    }
    else
    {
      const uint32_t remaining_ms = RemainingTimeoutMs(timeout_ms, begin_ms);
      const ErrorCode ec = sem_.Wait(remaining_ms);
      if (ec == ErrorCode::TIMEOUT)
      {
        req.Cancel(CancelReason::TIMEOUT, false);
        Detail::WaitClaimedNotification(sem_);
      }
      else
      {
        REQUIRE(ec == ErrorCode::OK);
      }
    }
  }

  return result_;
}

void SyncCoreBase::NotifyComplete(bool in_isr, ErrorCode result) noexcept
{
  result_ = result;
  if (phase_.exchange(static_cast<uint32_t>(Phase::COMPLETED),
                      std::memory_order_acq_rel) == static_cast<uint32_t>(Phase::WAITING))
  {
    sem_.PostFromCallback(in_isr);
  }
}

SyncCore::SyncCore() noexcept : CallbackBlockHeader<ErrorCode>{&CompleteThunk} {}

void SyncCore::CompleteThunk(void* raw_block, bool in_isr, ErrorCode result) noexcept
{
  auto* header = static_cast<CallbackBlockHeader<ErrorCode>*>(raw_block);
  static_cast<SyncCore*>(header)->NotifyComplete(in_isr, result);
}

SyncOrderedCore::SyncOrderedCore() noexcept
    : CallbackBlockHeader<ErrorCode>{&CompleteThunk}
{
}

bool SyncOrderedCore::TryPrepareSubmit(uint32_t timeout_ms,
                                       uint32_t& out_begin_ms) noexcept
{
  if ((state_.load(std::memory_order_acquire) >> 1U) >= (UINT32_MAX >> 1U))
  {
    out_begin_ms = 0U;
    return false;
  }
  [[maybe_unused]] const uint32_t prev = state_.fetch_add(2U, std::memory_order_acq_rel);
  REQUIRE((prev >> 1U) < (UINT32_MAX >> 1U));
  out_begin_ms = CaptureSubmitMs(timeout_ms);
  return true;
}

void SyncOrderedCore::RollbackSubmit() noexcept
{
  [[maybe_unused]] const uint32_t prev = state_.fetch_sub(2U, std::memory_order_acq_rel);
  REQUIRE((prev >> 1U) != 0U);
}

ErrorCode SyncOrderedCore::FinishSubmit(ErrorCode admission, uint32_t timeout_ms,
                                        uint32_t begin_ms) noexcept
{
  if (admission != ErrorCode::OK)
  {
    RollbackSubmit();
    return admission;
  }

  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    const uint32_t pending = observed >> 1U;
    if (pending == 0U)
    {
      return result_;
    }
    DEV_ASSERT((observed & 1U) == 0U);
    if (state_.compare_exchange_weak(observed, observed | 1U, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      break;
    }
  }

  if (timeout_ms == UINT32_MAX)
  {
    Detail::WaitClaimedNotification(sem_);
    return result_;
  }

  const uint32_t remaining_ms = RemainingTimeoutMs(timeout_ms, begin_ms);
  const ErrorCode ec = sem_.Wait(remaining_ms);
  if (ec == ErrorCode::OK)
  {
    return result_;
  }
  REQUIRE(ec == ErrorCode::TIMEOUT);

  observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    if ((observed & 1U) == 0U)
    {
      // 完成回调已清零 waiting_bit 并释放 sem_，此处排空该许可并返回真实结果。
      // Completion already cleared waiting_bit and posted sem_; drain and return result_.
      Detail::WaitClaimedNotification(sem_);
      return result_;
    }
    if (state_.compare_exchange_weak(observed, observed & ~1U, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return ErrorCode::TIMEOUT;
    }
  }
}

void SyncOrderedCore::CompleteThunk(void* raw_block, bool in_isr,
                                    ErrorCode result) noexcept
{
  auto* self = static_cast<SyncOrderedCore*>(
      static_cast<CallbackBlockHeader<ErrorCode>*>(raw_block));
  uint32_t observed = self->state_.load(std::memory_order_acquire);
  for (;;)
  {
    const uint32_t pending = observed >> 1U;
    REQUIRE_FROM_CALLBACK(pending != 0U, in_isr);
    const bool waiting = (observed & 1U) != 0U;

    if (pending == 1U)
    {
      self->result_ = result;
      if (self->state_.compare_exchange_weak(observed, 0U, std::memory_order_acq_rel,
                                             std::memory_order_acquire))
      {
        if (waiting)
        {
          self->sem_.PostFromCallback(in_isr);
        }
        return;
      }
      continue;
    }

    const uint32_t next_pending = pending - 1U;
    const uint32_t desired = (next_pending << 1U) | (waiting ? 1U : 0U);
    if (self->state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                           std::memory_order_acquire))
    {
      return;
    }
  }
}
