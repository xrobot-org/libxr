#include "write_port.hpp"

using namespace LibXR;

WritePort::WritePort(size_t queue_size, size_t buffer_size)
    : queue_requests_((ValidateQueueSize(queue_size) != 0U && buffer_size != 0U)
                          ? new SPSCQueue<Request>(queue_size)
                          : nullptr),
      queue_data_(buffer_size != 0U ? new SPSCQueue<uint8_t>(buffer_size) : nullptr)
{
}

size_t WritePort::EmptySize() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->EmptySize();
}

size_t WritePort::Size() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->Size();
}

size_t WritePort::Capacity() const
{
  return queue_data_ == nullptr ? 0U : queue_data_->MaxSize();
}

bool WritePort::Writable() const
{
  return queue_data_ != nullptr && write_fun_ != nullptr;
}

WritePort& WritePort::operator=(WriteFun fun)
{
  write_fun_ = fun;
  return *this;
}

bool WritePort::TryClaimProducer()
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    if (GetPhase(observed) != Phase::IDLE)
    {
      return false;
    }

    const uint32_t desired = WithPhase(observed, Phase::LOCKED);
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return true;
    }
  }
}

void WritePort::ReleaseProducer(Phase next, [[maybe_unused]] bool in_isr)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    DEV_ASSERT_FROM_CALLBACK(GetPhase(observed) == Phase::LOCKED, in_isr);
    const uint32_t desired = WithPhase(observed, next);
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

void WritePort::PublishQueuedRequest([[maybe_unused]] bool in_isr)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    DEV_ASSERT_FROM_CALLBACK(GetPhase(observed) == Phase::LOCKED, in_isr);
    const uint32_t released = GetReleasedCount(observed);
    DEV_ASSERT_FROM_CALLBACK(released < MAX_RELEASED_REQUESTS, in_isr);
    const uint32_t desired = MakeState(Phase::IDLE, released + 1U);
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

void WritePort::DecrementReleasedRequest([[maybe_unused]] bool in_isr)
{
  uint32_t observed = state_.load(std::memory_order_acquire);
  for (;;)
  {
    DEV_ASSERT_FROM_CALLBACK(GetReleasedCount(observed) != 0U, in_isr);
    const uint32_t desired = observed - RELEASED_INCREMENT;
    if (state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
    {
      return;
    }
  }
}

void WritePort::NotifyBackend(bool in_isr)
{
  if (write_fun_ != nullptr)
  {
    write_fun_(*this, in_isr);
  }
}

WritePort::WriteQueue WritePort::GetWriteQueue(bool in_isr)
{
  ASSERT_FROM_CALLBACK(queue_requests_ != nullptr || queue_data_ == nullptr, in_isr);

  if (GetReleasedCount(state_.load(std::memory_order_acquire)) == 0U)
  {
    DEV_ASSERT_FROM_CALLBACK(front_remaining_ == 0U, in_isr);
    return WriteQueue(*this, in_isr, 0U, false);
  }

  Request request{};
  [[maybe_unused]] const auto peek_result = queue_requests_->Peek(request);
  DEV_ASSERT_FROM_CALLBACK(peek_result == ErrorCode::OK, in_isr);
  const bool partial = (front_remaining_ != 0U && front_remaining_ < request.size);
  if (front_remaining_ == 0U)
  {
    DEV_ASSERT_FROM_CALLBACK(request.size != 0U, in_isr);
    front_remaining_ = request.size;
  }
  else
  {
    DEV_ASSERT_FROM_CALLBACK(front_remaining_ <= request.size, in_isr);
  }

  return WriteQueue(*this, in_isr, front_remaining_, partial);
}

void WritePort::WriteQueue::PopAll(uint8_t* destination)
{
  BeginAction();
  const size_t remaining = AvailableSize();
  DEV_ASSERT_FROM_CALLBACK(remaining != 0U, in_isr_);
  DEV_ASSERT_FROM_CALLBACK(destination != nullptr, in_isr_);

  [[maybe_unused]] const auto pop_result =
      port_.queue_data_->PopBatch(destination, remaining);
  DEV_ASSERT_FROM_CALLBACK(pop_result == ErrorCode::OK, in_isr_);
  popped_size_ += remaining;
}

void WritePort::WriteQueue::FailFront(ErrorCode reason)
{
  BeginAction();
  ASSERT_FROM_CALLBACK(reason != ErrorCode::OK, in_isr_);
  DEV_ASSERT_FROM_CALLBACK(front_size_ != 0U, in_isr_);

  const size_t remaining = AvailableSize();
  DEV_ASSERT_FROM_CALLBACK(remaining != 0U, in_isr_);
  const size_t accepted = port_.queue_data_->ConsumeWithReader(
      remaining,
      [](const uint8_t* first, size_t first_size, const uint8_t* second,
         size_t second_size) -> size_t
      {
        UNUSED(first);
        UNUSED(second);
        return first_size + second_size;
      });
  DEV_ASSERT_FROM_CALLBACK(accepted == remaining, in_isr_);
  popped_size_ += accepted;
  settlement_result_ = reason;
}

WritePort::WriteQueue::~WriteQueue() noexcept
{
  port_.SettleWriteQueue(popped_size_, settlement_result_, in_isr_);
}

void WritePort::SettleWriteQueue(size_t accepted, ErrorCode result, bool in_isr) noexcept
{
  if (accepted == 0U)
  {
    return;
  }

  DEV_ASSERT_FROM_CALLBACK(queue_requests_ != nullptr, in_isr);
  DEV_ASSERT_FROM_CALLBACK(accepted <= front_remaining_, in_isr);
  front_remaining_ -= accepted;
  if (front_remaining_ != 0U)
  {
    return;
  }

  Request completed{};
  [[maybe_unused]] const auto pop_result = queue_requests_->Pop(completed);
  DEV_ASSERT_FROM_CALLBACK(pop_result == ErrorCode::OK, in_isr);
  DecrementReleasedRequest(in_isr);
  const auto completed_done = Detail::CallbackAccess::FromRawHeader(completed.done_block);
  if (!completed_done.Empty())
  {
    completed_done.Run(in_isr, result);
  }
}

ErrorCode WritePort::CommitQueued(size_t size, Callback<ErrorCode> done, bool in_isr)
{
  DEV_ASSERT_FROM_CALLBACK(queue_requests_ != nullptr, in_isr);
  DEV_ASSERT_FROM_CALLBACK(queue_data_ != nullptr, in_isr);
  DEV_ASSERT_FROM_CALLBACK(size != 0U, in_isr);

  Request request{size, Detail::CallbackAccess::ToRawHeader(done)};
  [[maybe_unused]] const auto push_result = queue_requests_->Push(request);
  DEV_ASSERT_FROM_CALLBACK(push_result == ErrorCode::OK, in_isr);

  PublishQueuedRequest(in_isr);
  NotifyBackend(in_isr);
  return ErrorCode::OK;
}

ErrorCode WritePort::CommitAdmission([[maybe_unused]] size_t size,
                                     Callback<ErrorCode> done, bool in_isr)
{
  DEV_ASSERT_FROM_CALLBACK(IsAdmissionMode(), in_isr);
  DEV_ASSERT_FROM_CALLBACK(size != 0U, in_isr);

  NotifyBackend(in_isr);
  ReleaseProducer(Phase::IDLE, in_isr);
  if (!done.Empty())
  {
    done.Run(in_isr, ErrorCode::OK);
  }
  return ErrorCode::OK;
}

ErrorCode WritePort::operator()(ConstRawData data, Callback<ErrorCode> done, bool in_isr)
{
  if (!Writable())
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (data.size_ == 0U)
  {
    if (!done.Empty())
    {
      done.Run(in_isr, ErrorCode::OK);
    }
    return ErrorCode::OK;
  }

  if (!TryClaimProducer())
  {
    return ErrorCode::BUSY;
  }

  ASSERT_FROM_CALLBACK(data.addr_ != nullptr, in_isr);

  if (queue_data_->EmptySize() < data.size_ ||
      (!IsAdmissionMode() && queue_requests_->EmptySize() < 1U))
  {
    ReleaseProducer(Phase::IDLE, in_isr);
    return ErrorCode::FULL;
  }

  [[maybe_unused]] const auto push_batch_result =
      queue_data_->PushBatch(reinterpret_cast<const uint8_t*>(data.addr_), data.size_);
  DEV_ASSERT_FROM_CALLBACK(push_batch_result == ErrorCode::OK, in_isr);

  return IsAdmissionMode() ? CommitAdmission(data.size_, done, in_isr)
                           : CommitQueued(data.size_, done, in_isr);
}

WritePort::Stream::Stream(WritePort* port, Callback<ErrorCode> done, bool auto_acquire)
    : port_(port), done_(done)
{
  if (auto_acquire)
  {
    UNUSED(Acquire());
  }
}

WritePort::Stream::Stream(WritePort& port, Callback<ErrorCode> done, bool auto_acquire)
    : port_(&port), done_(done)
{
  if (auto_acquire)
  {
    UNUSED(Acquire());
  }
}

WritePort::Stream::~Stream()
{
  if (!owns_port_)
  {
    return;
  }

  if (buffered_size_ != 0U)
  {
    UNUSED(SubmitBuffered());
    return;
  }

  Release();
  CompleteEmpty();
}

ErrorCode WritePort::Stream::Acquire()
{
  if (owns_port_)
  {
    return ErrorCode::OK;
  }
  if (port_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }
  if (!port_->Writable())
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (!port_->TryClaimProducer())
  {
    return ErrorCode::BUSY;
  }

  if (!port_->IsAdmissionMode() && port_->queue_requests_->EmptySize() < 1U)
  {
    port_->ReleaseProducer(WritePort::Phase::IDLE, false);
    return ErrorCode::FULL;
  }

  owns_port_ = true;
  return ErrorCode::OK;
}

ErrorCode WritePort::Stream::Write(ConstRawData data)
{
  if (port_ == nullptr || !port_->Writable())
  {
    return ErrorCode::NOT_SUPPORT;
  }

  if (data.size_ == 0U)
  {
    return ErrorCode::OK;
  }

  const ErrorCode acquire_result = Acquire();
  if (acquire_result != ErrorCode::OK)
  {
    return acquire_result;
  }

  ASSERT(data.addr_ != nullptr);

  if (port_->queue_data_->EmptySize() < data.size_)
  {
    return ErrorCode::FULL;
  }

  [[maybe_unused]] const ErrorCode result = port_->queue_data_->PushBatch(
      reinterpret_cast<const uint8_t*>(data.addr_), data.size_);
  DEV_ASSERT(result == ErrorCode::OK);
  buffered_size_ += data.size_;
  return ErrorCode::OK;
}

ErrorCode WritePort::Stream::SubmitBuffered()
{
  DEV_ASSERT(owns_port_);
  DEV_ASSERT(buffered_size_ != 0U);

  const size_t size = buffered_size_;
  buffered_size_ = 0U;
  owns_port_ = false;
  DEV_ASSERT(port_->IsAdmissionMode() || port_->queue_requests_->EmptySize() >= 1U);
  return port_->IsAdmissionMode() ? port_->CommitAdmission(size, done_, false)
                                  : port_->CommitQueued(size, done_, false);
}

void WritePort::Stream::Release()
{
  if (!owns_port_)
  {
    return;
  }
  DEV_ASSERT(buffered_size_ == 0U);
  owns_port_ = false;
  port_->ReleaseProducer(WritePort::Phase::IDLE, false);
}

void WritePort::Stream::CompleteEmpty()
{
  if (!done_.Empty())
  {
    done_.Run(false, ErrorCode::OK);
  }
}

WritePort::Stream& WritePort::Stream::operator<<(const ConstRawData& data)
{
  UNUSED(Write(data));
  return *this;
}

ErrorCode WritePort::Stream::Commit()
{
  if (!owns_port_)
  {
    return ErrorCode::OK;
  }
  if (buffered_size_ != 0U)
  {
    return SubmitBuffered();
  }

  Release();
  CompleteEmpty();
  return ErrorCode::OK;
}

size_t WritePort::Stream::EmptySize() const
{
  return owns_port_ ? port_->queue_data_->EmptySize() : 0U;
}
