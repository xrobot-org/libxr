#include "bus.hpp"

namespace LibXR
{
BusLockGuard Detail::SyncLockCore::InvalidTimeoutResult() noexcept
{
  return BusLockGuard(nullptr, ErrorCode::ARG_ERR);
}

Detail::SyncLockCore::SyncLockCore() noexcept
    : CallbackBlockHeader<ErrorCode, BusLock*>{&CompleteThunk}
{
}

uint32_t Detail::SyncLockCore::BeginSubmit(uint32_t timeout_ms) noexcept
{
  lock_ = nullptr;
  return SyncCoreBase::BeginSubmit(timeout_ms);
}

BusLockGuard Detail::SyncLockCore::FinishCustomSubmit(AsyncRequest req,
                                                      uint32_t timeout_ms,
                                                      uint32_t begin_ms) noexcept
{
  const ErrorCode ec = FinishSubmit(req, timeout_ms, begin_ms);
  return BusLockGuard(ec == ErrorCode::OK ? lock_ : nullptr, ec);
}

void Detail::SyncLockCore::CompleteThunk(void* raw_block, bool in_isr, ErrorCode result,
                                         BusLock* lock) noexcept
{
  auto* self = static_cast<SyncLockCore*>(
      static_cast<CallbackBlockHeader<ErrorCode, BusLock*>*>(raw_block));
  self->lock_ = lock;
  self->NotifyComplete(in_isr, result);
}

AsyncRequest Detail::BusLockOp::operator()(Callback<ErrorCode, BusLock*> callback,
                                           bool in_isr) const noexcept
{
  if (callback.Empty() || node_ == nullptr)
  {
    return AsyncRequest(ErrorCode::ARG_ERR);
  }
  return node_->bus_.Acquire(*node_, callback, in_isr);
}

Bus::Bus() : completion_(Callback<ErrorCode>::Create(BackendComplete, this))
{
  AsyncRequest::RegisterExternalCancel(&Bus::CancelNodeThunk);
}

void Bus::Register(Detail::BusNode& node) { nodes_.Add(node); }

void Bus::CancelNodeThunk(void* target, uint32_t gen, CancelReason reason,
                          bool in_isr) noexcept
{
  CancelNodeByGen(*static_cast<Detail::BusNode*>(target), gen, reason, in_isr);
}

bool Bus::Claim(Detail::BusNode& node, uint32_t& out_gen)
{
  uint32_t observed = node.state_.load(std::memory_order_acquire);
  for (;;)
  {
    if (GetPhase(observed) != NodePhase::IDLE)
    {
      return false;
    }
    const uint32_t next_gen = NextGen(GetGen(observed));
    const uint32_t desired = MakeState(next_gen, NodePhase::PREPARING, false);
    if (node.state_.compare_exchange_weak(observed, desired, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      out_gen = next_gen;
      return true;
    }
  }
}

bool Bus::Owns(const Detail::BusNode& node, const BusLock* lock) const
{
  return lock == &lock_ &&
         lock_state_.load(std::memory_order_acquire) == LockState::HELD &&
         anchor_.load(std::memory_order_acquire) == &node;
}

ErrorCode Bus::CheckOwnedIdle(const Detail::BusNode& node, const BusLock* lock) const
{
  if (lock == nullptr || !Owns(node, lock))
  {
    return ErrorCode::ARG_ERR;
  }
  const uint32_t state = node.state_.load(std::memory_order_acquire);
  const NodePhase phase = GetPhase(state);
  if (active_.load(std::memory_order_acquire) != nullptr ||
      phase == NodePhase::PREPARING || phase == NodePhase::ACTIVE ||
      (phase == NodePhase::PENDING && HasPermission(state)))
  {
    return ErrorCode::BUSY;
  }
  return ErrorCode::OK;
}

AsyncRequest Bus::Acquire(Detail::BusNode& node, Callback<ErrorCode, BusLock*> callback,
                          bool in_isr)
{
  if (Owns(node, &lock_))
  {
    return AsyncRequest(ErrorCode::BUSY);
  }
  uint32_t gen = 0U;
  if (!Claim(node, gen))
  {
    return AsyncRequest(ErrorCode::BUSY);
  }
  // A grant can release this slot between the first ownership check and Claim.
  if (Owns(node, &lock_))
  {
    node.state_.store(MakeState(gen, NodePhase::IDLE, false), std::memory_order_release);
    return AsyncRequest(ErrorCode::BUSY);
  }
  node.request_ = Detail::BusRequest(callback);
  node.state_.store(MakeState(gen, NodePhase::PENDING, false), std::memory_order_release);
  Kick(in_isr);
  return AsyncRequest(&node, AsyncRequest::Kind::EXTERNAL, gen);
}

void Bus::CancelNodeByGen(Detail::BusNode& node, uint32_t target_gen, CancelReason reason,
                          bool in_isr) noexcept
{
  if (target_gen == 0U)
  {
    return;
  }

  const ErrorCode cancel_ec =
      reason == CancelReason::TIMEOUT ? ErrorCode::TIMEOUT : ErrorCode::ABORTED;
  uint32_t observed = node.state_.load(std::memory_order_acquire);
  for (;;)
  {
    if (GetGen(observed) != target_gen || GetPhase(observed) != NodePhase::PENDING)
    {
      // Generation mismatch, or IDLE/PREPARING/ACTIVE: original path owns completion.
      return;
    }
    const uint32_t preparing = MakeState(target_gen, NodePhase::PREPARING, false);
    if (node.state_.compare_exchange_weak(observed, preparing, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      const auto req = node.request_;
      node.state_.store(MakeState(target_gen, NodePhase::IDLE, false),
                        std::memory_order_release);
      node.bus_.Kick(in_isr);
      if (req.kind_ == Detail::BusRequest::Kind::LOCK)
      {
        if (!req.lock_cb_.Empty())
        {
          req.lock_cb_.Run(in_isr, cancel_ec, nullptr);
        }
      }
      else
      {
        if (!req.transfer_cb_.Empty())
        {
          req.transfer_cb_.Run(in_isr, cancel_ec);
        }
      }
      return;
    }
  }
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
  const auto req = node.request_;
  const uint32_t gen = GetGen(node.state_.load(std::memory_order_acquire));
  active_.store(nullptr, std::memory_order_release);
  node.state_.store(MakeState(gen, NodePhase::IDLE, false), std::memory_order_release);
  if (!req.transfer_cb_.Empty())
  {
    req.transfer_cb_.Run(in_isr, result);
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

    Detail::BusNode* node = nullptr;
    auto try_claim = [&](Detail::BusNode& candidate, bool require_permission) -> bool
    {
      uint32_t ticket = candidate.state_.load(std::memory_order_acquire);
      if (GetPhase(ticket) == NodePhase::PENDING &&
          (!require_permission || HasPermission(ticket)))
      {
        const uint32_t desired = MakeState(GetGen(ticket), NodePhase::ACTIVE, false);
        if (candidate.state_.compare_exchange_strong(
                ticket, desired, std::memory_order_acq_rel, std::memory_order_acquire))
        {
          node = &candidate;
          return true;
        }
      }
      return false;
    };

    // Use one snapshot for release processing and the scheduling decision. Unlock
    // after this load is carried by Kick; it must not bypass the migrated cursor.
    auto lock_state = lock_state_.load(std::memory_order_acquire);
    if (lock_state == LockState::RELEASING)
    {
      auto* held = anchor_.load(std::memory_order_acquire);
      if (held == nullptr || !try_claim(*held, true))
      {
        if (held != nullptr && held->manual_hold_ && held->release_lock_ != nullptr)
        {
          held->release_lock_(*held);
        }
        cursor_ = held;
        anchor_.store(nullptr, std::memory_order_relaxed);
        lock_state_.store(LockState::FREE, std::memory_order_release);
        lock_state = LockState::FREE;
      }
    }

    if (lock_state == LockState::HELD)
    {
      if (auto* anchor = anchor_.load(std::memory_order_acquire))
      {
        try_claim(*anchor, true);
      }
    }
    else if (lock_state == LockState::FREE)
    {
      auto* cursor = cursor_;
      if (cursor != nullptr)
      {
        bool passed_cursor = false;
        nodes_.ForeachNode(
            [&](LockFreeList::BaseNode& raw)
            {
              auto& candidate = static_cast<Detail::BusNode&>(raw);
              if (!passed_cursor)
              {
                if (&candidate == cursor)
                {
                  passed_cursor = true;
                }
                return ErrorCode::OK;
              }
              return try_claim(candidate, false) ? ErrorCode::BUSY : ErrorCode::OK;
            });
      }
      if (node == nullptr)
      {
        nodes_.ForeachNode(
            [&](LockFreeList::BaseNode& raw)
            {
              auto& candidate = static_cast<Detail::BusNode&>(raw);
              if (try_claim(candidate, false))
              {
                return ErrorCode::BUSY;
              }
              return (&candidate == cursor) ? ErrorCode::BUSY : ErrorCode::OK;
            });
      }
    }

    if (node == nullptr)
    {
      return;
    }
    cursor_ = node;

    if (node->request_.kind_ == Detail::BusRequest::Kind::LOCK)
    {
      const auto req = node->request_;
      const uint32_t gen = GetGen(node->state_.load(std::memory_order_acquire));
      anchor_.store(node, std::memory_order_relaxed);
      lock_state_.store(LockState::HELD, std::memory_order_release);
      // Release the node back to IDLE before invoking the lock callback so it can
      // immediately submit a permitted transfer or release ownership.
      node->state_.store(MakeState(gen, NodePhase::IDLE, false),
                         std::memory_order_release);
      if (!req.lock_cb_.Empty())
      {
        req.lock_cb_.Run(in_isr, ErrorCode::OK, &lock_);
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
  if (&target.GetNode()->bus_ != &bus_ ||
      bus_.lock_state_.load(std::memory_order_acquire) != Bus::LockState::HELD)
  {
    return ErrorCode::ARG_ERR;
  }
  auto* source = bus_.anchor_.load(std::memory_order_acquire);
  const uint32_t source_state = source->state_.load(std::memory_order_acquire);
  const Bus::NodePhase source_phase = Bus::GetPhase(source_state);
  const uint32_t target_state = target.GetNode()->state_.load(std::memory_order_acquire);
  if (bus_.active_.load(std::memory_order_acquire) != nullptr || source->manual_hold_ ||
      source_phase == Bus::NodePhase::ACTIVE ||
      (source_phase == Bus::NodePhase::PENDING && Bus::HasPermission(source_state)) ||
      Bus::GetPhase(target_state) != Bus::NodePhase::IDLE)
  {
    return ErrorCode::BUSY;
  }
  // The permission holder serializes migration with its own submissions. A concurrent
  // ordinary submission after the idle observation remains ordinary pending work.
  bus_.anchor_.store(target.GetNode(), std::memory_order_release);
  return ErrorCode::OK;
}
}  // namespace LibXR
