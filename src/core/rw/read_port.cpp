#include "read_port.hpp"

#include "libxr_assert.hpp"

using namespace LibXR;

ReadPort::ReadPort(size_t buffer_size)
    : queue_data_(buffer_size != 0U ? new SPSCQueue<uint8_t>(buffer_size) : nullptr)
{
}

ReadPort::ReadQueue ReadPort::GetReadQueue(bool in_isr)
{
  ASSERT_FROM_CALLBACK(queue_data_ != nullptr, in_isr);
  return ReadQueue(*this, in_isr);
}

ReadPort::ReadQueue::~ReadQueue() { ASSERT_FROM_CALLBACK(finished_, in_isr_); }

ErrorCode ReadPort::ReadQueue::PushBatch(const uint8_t* data, size_t size)
{
  ASSERT_FROM_CALLBACK(!finished_, in_isr_);
  if (size != 0U)
  {
    ASSERT_FROM_CALLBACK(data != nullptr, in_isr_);
  }

  const ErrorCode result = port_.queue_data_->PushBatch(data, size);
  if (result == ErrorCode::OK && size != 0U)
  {
    dirty_ = true;
  }
  return result;
}

size_t ReadPort::ReadQueue::EmptySize() const { return port_.queue_data_->EmptySize(); }

size_t ReadPort::ReadQueue::Capacity() const { return port_.queue_data_->MaxSize(); }

void ReadPort::ReadQueue::Publish()
{
  ASSERT_FROM_CALLBACK(!finished_, in_isr_);
  finished_ = true;
  if (dirty_)
  {
    port_.PublishProduced(in_isr_);
  }
}

size_t ReadPort::EmptySize() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->EmptySize();
}

size_t ReadPort::Size() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->Size();
}

size_t ReadPort::Capacity() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->MaxSize();
}

bool ReadPort::Readable() const { return queue_data_ != nullptr; }

bool ReadPort::TryClaimIdle(uint32_t& out_prev_gen)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    if (GetPhase(observed) != Phase::IDLE)
    {
      return false;
    }

    const uint32_t prev_gen = GetGen(observed);
    // 准备期间保持 gen == 0，防止旧代次 CancelByGen 误命中；
    // 未进入 PENDING 的快速路径不消耗 28 位票据。
    // Keep gen == 0 during setup so stale CancelByGen cannot match and
    // non-PENDING fast paths consume zero tickets.
    const uint32_t desired = MakeState(0U, Phase::CLAIMED, false);
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      out_prev_gen = prev_gen;
      return true;
    }
  }
}

bool ReadPort::HasEnough(size_t available, size_t requested) const
{
  return requested == 0U ? available != 0U : available >= requested;
}

void ReadPort::ReleaseClaimed([[maybe_unused]] bool in_isr)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    DEV_ASSERT_FROM_CALLBACK(IsClaimedPhase(GetPhase(observed)), in_isr);
    const uint32_t desired = MakeState(GetGen(observed), Phase::IDLE, HasEvent(observed));
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

void ReadPort::ReleaseClaimedWithGen(uint32_t gen_to_keep, [[maybe_unused]] bool in_isr)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    DEV_ASSERT_FROM_CALLBACK(GetPhase(observed) == Phase::CLAIMED, in_isr);
    const uint32_t desired = MakeState(gen_to_keep, Phase::IDLE, HasEvent(observed));
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

void ReadPort::PublishProduced(bool in_isr)
{
  state_.fetch_or(EVENT_BIT, std::memory_order_acq_rel);
  ProcessPendingReads(in_isr);
}

void ReadPort::NotifyDataAvailable(bool in_isr)
{
  state_.fetch_or(EVENT_BIT, std::memory_order_acq_rel);
  ProcessPendingReads(in_isr);
}

AsyncRequest ReadPort::operator()(RawData data, Callback<ErrorCode> done, bool in_isr)
{
  if (!Readable())
  {
    return AsyncRequest(ErrorCode::NOT_SUPPORT);
  }

  uint32_t prev_gen = 0U;
  if (!TryClaimIdle(prev_gen))
  {
    return AsyncRequest(ErrorCode::BUSY);
  }

  if (data.size_ != 0U)
  {
    ASSERT_FROM_CALLBACK(data.addr_ != nullptr, in_isr);
    if (data.size_ > Capacity())
    {
      ReleaseClaimedWithGen(prev_gen, in_isr);
      return AsyncRequest(ErrorCode::SIZE_ERR);
    }
  }

  if (HasEnough(queue_data_->Size(), data.size_))
  {
    if (data.size_ != 0U)
    {
      [[maybe_unused]] const auto pop_result =
          queue_data_->PopBatch(reinterpret_cast<uint8_t*>(data.addr_), data.size_);
      DEV_ASSERT_FROM_CALLBACK(pop_result == ErrorCode::OK, in_isr);
    }

    ReleaseClaimedWithGen(prev_gen, in_isr);
    if (data.size_ != 0U)
    {
      OnReadQueueSpaceAvailable(in_isr);
    }
    if (!done.Empty())
    {
      done.Run(in_isr, ErrorCode::OK);
    }
    return AsyncRequest(ErrorCode::OK);
  }

  info_ = Request{data, done};

  for (;;)
  {
    uint32_t observed = state_.load(std::memory_order_acquire);
    DEV_ASSERT_FROM_CALLBACK(
        GetPhase(observed) == Phase::CLAIMED && GetGen(observed) == 0U, in_isr);

    if (HasEvent(observed))
    {
      const uint32_t cleared = MakeState(0U, Phase::CLAIMED, false);
      if (!state_.compare_exchange_weak(observed, cleared, std::memory_order_acq_rel,
                                        std::memory_order_acquire))
      {
        continue;
      }

      if (HasEnough(queue_data_->Size(), data.size_))
      {
        if (data.size_ != 0U)
        {
          [[maybe_unused]] const auto pop_result =
              queue_data_->PopBatch(reinterpret_cast<uint8_t*>(data.addr_), data.size_);
          DEV_ASSERT_FROM_CALLBACK(pop_result == ErrorCode::OK, in_isr);
        }
        ReleaseClaimedWithGen(prev_gen, in_isr);
        if (data.size_ != 0U)
        {
          OnReadQueueSpaceAvailable(in_isr);
        }
        if (!done.Empty())
        {
          done.Run(in_isr, ErrorCode::OK);
        }
        return AsyncRequest(ErrorCode::OK);
      }
      continue;
    }

    // 仅在真正挂起进入 PENDING 时发放新的 28 位代次号。
    // Issue a 28-bit generation ticket ONLY when actually parking into PENDING.
    const uint32_t live_gen = NextGen(prev_gen);
    const uint32_t desired = MakeState(live_gen, Phase::PENDING, false);
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return AsyncRequest(this, AsyncRequest::Kind::READ_PORT, live_gen);
    }
  }
}

void ReadPort::ProcessPendingReads(bool in_isr)
{
  for (;;)
  {
    uint32_t observed = state_.load(std::memory_order_acquire);
    if (GetPhase(observed) != Phase::PENDING)
    {
      return;
    }

    const uint32_t gen = GetGen(observed);
    if (!state_.compare_exchange_weak(observed, MakeState(gen, Phase::CLAIMED, false),
                                      std::memory_order_acq_rel,
                                      std::memory_order_acquire))
    {
      continue;
    }

    if (!HasEnough(queue_data_->Size(), info_.data.size_))
    {
      for (;;)
      {
        uint32_t current = state_.load(std::memory_order_acquire);
        const Phase current_phase = GetPhase(current);
        DEV_ASSERT_FROM_CALLBACK(IsClaimedPhase(current_phase), in_isr);

        if (current_phase == Phase::CLAIMED_ABORT ||
            current_phase == Phase::CLAIMED_TIMEOUT)
        {
          Callback<ErrorCode> done = info_.done;
          const uint32_t desired =
              MakeState(GetGen(current), Phase::IDLE, HasEvent(current));
          if (state_.compare_exchange_weak(current, desired, std::memory_order_acq_rel,
                                           std::memory_order_acquire))
          {
            if (!done.Empty())
            {
              done.Run(in_isr, CancelError(current_phase));
            }
            return;
          }
          continue;
        }

        const uint32_t desired =
            MakeState(GetGen(current), Phase::PENDING, HasEvent(current));
        if (state_.compare_exchange_weak(current, desired, std::memory_order_acq_rel,
                                         std::memory_order_acquire))
        {
          if (HasEvent(desired))
          {
            break;
          }
          return;
        }
      }
      continue;
    }

    CompleteClaimedRead(in_isr);
    return;
  }
}

void ReadPort::CompleteClaimedRead(bool in_isr)
{
  Request completed = info_;

  if (completed.data.size_ != 0U)
  {
    [[maybe_unused]] const auto pop_result = queue_data_->PopBatch(
        reinterpret_cast<uint8_t*>(completed.data.addr_), completed.data.size_);
    DEV_ASSERT_FROM_CALLBACK(pop_result == ErrorCode::OK, in_isr);
  }

  ReleaseClaimed(in_isr);
  if (completed.data.size_ != 0U)
  {
    OnReadQueueSpaceAvailable(in_isr);
  }
  if (!completed.done.Empty())
  {
    completed.done.Run(in_isr, ErrorCode::OK);
  }
}

void ReadPort::CancelByGen(uint32_t target_gen, CancelReason reason, bool in_isr) noexcept
{
  if (target_gen == 0U)
  {
    return;
  }

  const Phase cancel_phase = CancelPhase(reason);
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    const Phase phase = GetPhase(observed);
    if (GetGen(observed) != target_gen || phase == Phase::IDLE ||
        phase == Phase::CLAIMED_ABORT || phase == Phase::CLAIMED_TIMEOUT)
    {
      return;
    }

    if (phase == Phase::PENDING)
    {
      const uint32_t desired = MakeState(target_gen, Phase::CLAIMED, HasEvent(observed));
      if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                       std::memory_order_acquire))
      {
        Callback<ErrorCode> done = info_.done;
        ReleaseClaimed(in_isr);
        if (!done.Empty())
        {
          done.Run(in_isr, CancelError(cancel_phase));
        }
        return;
      }
      continue;
    }

    DEV_ASSERT_FROM_CALLBACK(phase == Phase::CLAIMED, in_isr);
    const uint32_t desired = MakeState(target_gen, cancel_phase, HasEvent(observed));
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

ErrorCode ReadPort::ClearQueuedData(bool in_isr)
{
  if (!Readable())
  {
    return ErrorCode::NOT_SUPPORT;
  }

  uint32_t prev_gen = 0U;
  if (!TryClaimIdle(prev_gen))
  {
    return ErrorCode::BUSY;
  }

  queue_data_->Reset();
  ReleaseClaimedWithGen(prev_gen, in_isr);
  OnReadQueueSpaceAvailable(in_isr);
  return ErrorCode::OK;
}

void ReadPort::BindQueue(SPSCQueue<uint8_t>* queue)
{
  DEV_ASSERT(queue != nullptr);
  DEV_ASSERT(queue_data_ == nullptr);
  queue_data_ = queue;
}
