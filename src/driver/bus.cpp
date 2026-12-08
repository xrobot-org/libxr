#include "bus.hpp"

namespace LibXR
{
Bus::Bus() : completion_(Callback<ErrorCode>::Create(BackendComplete, this)) {}

void Bus::Register(Detail::BusNode& node)
{
  if (tail_ == nullptr)
  {
    node.next_ = &node;
  }
  else
  {
    node.next_ = tail_->next_;
    tail_->next_ = &node;
  }
  tail_ = &node;
}

bool Bus::Claim(Detail::BusNode& node)
{
  uintptr_t expected = 0U;
  return node.state_.compare_exchange_strong(
      expected, PREPARING, std::memory_order_acquire, std::memory_order_relaxed);
}

bool Bus::Owns(const Detail::BusNode& node, const BusLock* lock) const
{
  return lock == &lock_ &&
         lock_state_.load(std::memory_order_acquire) == LockState::HELD &&
         anchor_.load(std::memory_order_acquire) == &node;
}

ErrorCode Bus::Acquire(Detail::BusNode& node, Callback<BusLock&> callback,
                       Detail::BusWait* waiter, bool in_isr)
{
  if (Owns(node, &lock_) || !Claim(node))
  {
    return ErrorCode::BUSY;
  }
  // A grant can release this slot between the first ownership check and Claim.
  // Do not let a second waiter consume the first caller's permanent semaphore Post.
  if (Owns(node, &lock_))
  {
    node.state_.store(0U, std::memory_order_release);
    return ErrorCode::BUSY;
  }
  node.request_ = {};
  node.request_.kind_ = Detail::BusRequest::Kind::LOCK;
  node.request_.lock_callback_ = callback;
  node.request_.waiter_ = waiter;
  node.state_.store(waiter != nullptr ? reinterpret_cast<uintptr_t>(waiter)
                                      : reinterpret_cast<uintptr_t>(&node.request_),
                    std::memory_order_release);
  Kick(in_isr);
  return ErrorCode::OK;
}

ErrorCode Bus::Wait(Detail::BusNode& node, Detail::BusWait& waiter, uint32_t timeout,
                    MillisecondTimestamp begin, bool permitted)
{
  if (timeout != UINT32_MAX)
  {
    const uint32_t elapsed = Timebase::GetMilliseconds() - begin;
    timeout = elapsed < timeout ? timeout - elapsed : 0U;
  }
  auto result = waiter.sem_->Wait(timeout);
  if (result == ErrorCode::OK)
  {
    return waiter.result_;
  }
  REQUIRE(result == ErrorCode::TIMEOUT);

  // Compare the unique waiting-call identity, not merely PENDING. The node may have
  // completed and been reused before this timed-out thread is scheduled again.
  uintptr_t expected =
      reinterpret_cast<uintptr_t>(&waiter) | (permitted ? PERMISSION : 0U);
  if (node.state_.compare_exchange_strong(expected, 0U, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
  {
    Kick(false);
    return ErrorCode::TIMEOUT;
  }
  // Claim/completion won. The published request and this stack remain alive until Post.
  do
  {
    result = waiter.sem_->Wait(UINT32_MAX);
  } while (result == ErrorCode::TIMEOUT);
  REQUIRE(result == ErrorCode::OK);
  return waiter.result_;
}

void Bus::Kick(bool in_isr)
{
  service_.Invoke(1U, in_isr, [this](uint32_t, bool context) { Service(context); });
}

void Bus::BackendComplete(bool in_isr, Bus* bus, ErrorCode result)
{
  bus->completion_result_ = result;
  bus->completion_ready_.store(1U, std::memory_order_release);
  bus->Kick(in_isr);
}

void Bus::Complete(Detail::BusNode& node, ErrorCode result, bool in_isr)
{
  if (node.finish_ != nullptr)
  {
    node.finish_(node);
  }
  auto request = node.request_;
  if (request.waiter_ != nullptr)
  {
    request.waiter_->result_ = result;
  }
  active_.store(nullptr, std::memory_order_release);
  node.state_.store(0U, std::memory_order_release);
  if (request.waiter_ != nullptr)
  {
    request.waiter_->sem_->PostFromCallback(in_isr);
  }
  else
  {
    request.op_.UpdateStatus(in_isr, result);
  }
  // The callback may reuse the node, migrate or release ownership. No old metadata
  // or permission is accessed after notification.
}

void Bus::Service(bool in_isr)
{
  for (;;)
  {
    auto* active = active_.load(std::memory_order_acquire);
    if (active != nullptr)
    {
      if (completion_ready_.exchange(0U, std::memory_order_acq_rel) == 0U)
      {
        return;
      }
      const auto result = completion_result_;
      Complete(*active, result, in_isr);
    }
    // Use one snapshot for release processing and the scheduling decision. Unlock
    // after this load is carried by Kick; it must not bypass the migrated cursor.
    auto lock_state = lock_state_.load(std::memory_order_acquire);
    if (lock_state == LockState::RELEASING)
    {
      cursor_ = anchor_.load(std::memory_order_acquire);
      anchor_.store(nullptr, std::memory_order_relaxed);
      lock_state_.store(LockState::FREE, std::memory_order_release);
      lock_state = LockState::FREE;
    }
    if (tail_ == nullptr)
    {
      return;
    }

    const bool locked = lock_state == LockState::HELD;
    auto* first = locked ? anchor_.load(std::memory_order_acquire)
                         : (cursor_ != nullptr ? cursor_->next_ : tail_->next_);
    auto* node = first;
    bool claimed = false;
    do
    {
      uintptr_t ticket = node->state_.load(std::memory_order_acquire);
      if (ticket > ACTIVE && (!locked || (ticket & PERMISSION) != 0U))
      {
        // Only inspect request metadata after claiming. Cancellation may concurrently
        // release/reuse the node while its ticket is merely being observed.
        if (node->state_.compare_exchange_strong(
                ticket, ACTIVE, std::memory_order_acq_rel, std::memory_order_acquire))
        {
          claimed = true;
          break;
        }
      }
      if (locked)
      {
        break;
      }
      node = node->next_;
    } while (node != first);
    if (!claimed)
    {
      return;
    }
    cursor_ = node;

    if (node->request_.kind_ == Detail::BusRequest::Kind::LOCK)
    {
      const auto request = node->request_;
      anchor_.store(node, std::memory_order_relaxed);
      lock_state_.store(LockState::HELD, std::memory_order_release);
      if (request.waiter_ != nullptr)
      {
        request.waiter_->result_ = ErrorCode::OK;
      }
      node->state_.store(0U, std::memory_order_release);
      if (request.waiter_ != nullptr)
      {
        request.waiter_->sem_->PostFromCallback(in_isr);
      }
      else
      {
        request.lock_callback_.Run(in_isr, lock_);
      }
      continue;
    }
    active_.store(node, std::memory_order_release);
    const auto result = node->start_(*node, completion_, in_isr);
    if (result != ErrorCode::OK)
    {
      // Rejection promises no backend callback and no further buffer access.
      Complete(*node, result, in_isr);
    }
    // Accepted inline completion is consumed here, never recursively in BackendComplete.
  }
}

void BusLock::Unlock(bool in_isr)
{
  auto expected = Bus::LockState::HELD;
  if (bus_.lock_state_.compare_exchange_strong(expected, Bus::LockState::RELEASING,
                                               std::memory_order_acq_rel,
                                               std::memory_order_acquire))
  {
    bus_.Kick(in_isr);
  }
}

ErrorCode BusLock::Migrate(const BusDevice& target)
{
  if (&target.node_->bus_ != &bus_ ||
      bus_.lock_state_.load(std::memory_order_acquire) != Bus::LockState::HELD)
  {
    return ErrorCode::ARG_ERR;
  }
  const uintptr_t source_state = bus_.anchor_.load(std::memory_order_acquire)
                                     ->state_.load(std::memory_order_acquire);
  if (bus_.active_.load(std::memory_order_acquire) != nullptr ||
      source_state == Bus::ACTIVE ||
      (source_state > Bus::ACTIVE && (source_state & Bus::PERMISSION) != 0U) ||
      target.node_->state_.load(std::memory_order_acquire) != 0U)
  {
    return ErrorCode::BUSY;
  }
  // The permission holder serializes migration with its own submissions. A concurrent
  // ordinary submission after the idle observation remains ordinary pending work.
  bus_.anchor_.store(target.node_, std::memory_order_release);
  return ErrorCode::OK;
}

BusLockGuard BusDevice::Lock(uint32_t timeout)
{
  Detail::BusWait waiter{&node_->lock_wait_sem_};
  const auto begin = Timebase::GetMilliseconds();
  auto result = node_->bus_.Acquire(*node_, {}, &waiter, false);
  if (result == ErrorCode::OK)
  {
    result = node_->bus_.Wait(*node_, waiter, timeout, begin);
  }
  return BusLockGuard(result == ErrorCode::OK ? &node_->bus_.lock_ : nullptr, result);
}

ErrorCode BusDevice::Lock(Callback<BusLock&> callback, bool in_isr)
{
  if (callback.Empty())
  {
    return ErrorCode::ARG_ERR;
  }
  return node_->bus_.Acquire(*node_, callback, nullptr, in_isr);
}
}  // namespace LibXR
