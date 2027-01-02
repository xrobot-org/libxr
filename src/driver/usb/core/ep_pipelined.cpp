#include "ep.hpp"
#include "usb_service.hpp"

namespace LibXR::USB
{

void PipelinedEndpoint::SetMaxRequests(uint8_t max_requests)
{
  max_requests_ = max_requests;
}

void PipelinedEndpoint::OnHardwareComplete(bool in_isr, size_t actual, ErrorCode result)
{
  ASSERT_FROM_CALLBACK(IsReportResult(result), in_isr);
  // 报告 TIMEOUT 之后再报告是后端违约，丢弃。
  // A report after TIMEOUT breaks the backend contract and is dropped.
  ASSERT_FROM_CALLBACK(stop_ != Stop::FAILED, in_isr);
  if (stop_ == Stop::FAILED)
  {
    return;
  }
  if (stop_ == Stop::PENDING)
  {
    if (result == ErrorCode::TIMEOUT)
    {
      // 停止失败：被停的槽和推迟的动作都留给控制器复位之后的 CloseAfterReset。
      // The stop failed: the stopped slot and the deferred steps are left to
      // CloseAfterReset after the controller reset.
      stop_ = Stop::FAILED;
      pool_->StopFailed();
      return;
    }
    // 请求已在停止时回调过；这里只放仍留着的槽。被停时硬件上有几个请求，后端就按先后
    // 报告几次，最后一次才是停止结束，那时再执行推迟的动作。
    // The requests were called back at the stop; only a slot still held is freed here.
    // The backend reports once for each request that was on the hardware at the stop, in
    // order, and only the last report ends the stop and runs the deferred steps.
    if (inflight_ != NO_REQUEST)
    {
      const uint8_t index = inflight_;
      inflight_ = PopAhead();
      slot_states_.FinishFree(index);
    }
    ASSERT_FROM_CALLBACK(stop_reports_ != 0U, in_isr);
    if (--stop_reports_ != 0U)
    {
      return;
    }
    stop_ = Stop::NONE;
    closing_ = Closing::NONE;
    ApplyDeferred(in_isr);
    pool_->StopEnded();
    return;
  }
  if (inflight_ == NO_REQUEST || inflight_failed_)
  {
    return;
  }
  ASSERT_FROM_CALLBACK(result != ErrorCode::TIMEOUT, in_isr);
  if (in_backend_)
  {
    ASSERT_FROM_CALLBACK(!held_, in_isr);
    held_ = true;
    held_actual_ = actual;
    held_result_ = result;
    return;
  }
  HandleReport(in_isr, result, actual);
}

void PipelinedEndpoint::StartNext(bool in_isr)
{
  while (GetState() == State::IDLE && stop_ == Stop::NONE &&
         pool_->CanStart(number_ == EPNumber::EP0))
  {
    if (inflight_ != NO_REQUEST)
    {
      if (closing_ == Closing::DUE)
      {
        closing_ = Closing::ON_WIRE;
        StartInflight(in_isr, 0U);
        continue;
      }
      // 硬件还挂得下，而且硬件上的请求都不欠结尾零长度包（零长度包要紧跟它的数据）、
      // 也没有没能进硬件的：把下一个排队的请求提前交下去。
      // The hardware can hold another request, none of those on it owes a closing
      // zero-length packet (that packet has to follow its data) and none failed to
      // reach it: the next queued request is handed down ahead.
      if (ahead_count_ + 1U >= max_requests_ || closing_ != Closing::NONE ||
          ahead_failed_)
      {
        return;
      }
      if (ahead_count_ != 0U && AheadAt(static_cast<uint8_t>(ahead_count_ - 1U)).owed)
      {
        return;
      }
      const EndpointSlots::Queued queued = slot_states_.TakeNext();
      if (queued.index == EndpointSlots::NO_SLOT)
      {
        return;
      }
      ASSERT_FROM_CALLBACK(ahead_count_ < sizeof(ahead_), in_isr);
      ahead_[ahead_count_++] = queued.index;
      StartAhead(in_isr);
      continue;
    }
    const EndpointSlots::Queued next = slot_states_.TakeNext();
    if (next.index == EndpointSlots::NO_SLOT)
    {
      return;
    }
    const size_t length = next.request.length;
    inflight_ = next.index;
    data_length_ = length;
    const bool owed = next.request.zlp && length != 0U && length % MaxPacketSize() == 0U;
    closing_ = owed ? Closing::OWED : Closing::NONE;
    StartInflight(in_isr, length);
  }
}

void PipelinedEndpoint::StartInflight(bool in_isr, size_t length)
{
  const HwRequest request{static_cast<uint8_t*>(SlotData(inflight_, length).addr_),
                          length};
  in_backend_ = true;
  const ErrorCode result = StartHardware(request, in_isr);
  in_backend_ = false;
  if (result != ErrorCode::OK)
  {
    ASSERT_FROM_CALLBACK(!held_, in_isr);
    FinishInflight(in_isr, ErrorCode::FAILED,
                   closing_ == Closing::ON_WIRE ? data_length_ : 0U);
    return;
  }
  if (held_)
  {
    held_ = false;
    HandleReport(in_isr, held_result_, held_actual_);
  }
}

void PipelinedEndpoint::HandleReport(bool in_isr, ErrorCode result, size_t actual)
{
  if (closing_ == Closing::OWED && result == ErrorCode::OK)
  {
    // 结尾零长度包留给端点阶段启动，这里不启动任何东西。
    // The closing packet is left to the endpoint step; nothing starts here.
    closing_ = Closing::DUE;
  }
  else
  {
    FinishInflight(in_isr, result, closing_ == Closing::ON_WIRE ? data_length_ : actual);
  }
  NotifyOwner(in_isr);
}

PipelinedEndpoint::Ahead PipelinedEndpoint::AheadAt(uint8_t position) const
{
  ASSERT(position < ahead_count_);
  const uint8_t index = ahead_[position];
  const EndpointSlots::Request request = slot_states_.RequestOf(index);
  const size_t length = request.length;
  const bool owed = request.zlp && length != 0U && length % MaxPacketSize() == 0U;
  return {index, length, owed, ahead_failed_ && position + 1U == ahead_count_};
}

uint8_t PipelinedEndpoint::PopAhead()
{
  if (ahead_count_ == 0U)
  {
    return NO_REQUEST;
  }
  const uint8_t index = ahead_[0];
  --ahead_count_;
  for (uint8_t i = 0U; i < ahead_count_; ++i)
  {
    ahead_[i] = ahead_[i + 1U];
  }
  if (ahead_count_ == 0U)
  {
    ahead_failed_ = false;
  }
  return index;
}

void PipelinedEndpoint::FreeAhead(bool keep_started)
{
  if (keep_started)
  {
    if (ahead_failed_)
    {
      slot_states_.FinishFree(ahead_[--ahead_count_]);
      ahead_failed_ = false;
    }
    return;
  }
  for (uint8_t i = 0U; i < ahead_count_; ++i)
  {
    slot_states_.FinishFree(ahead_[i]);
  }
  ahead_count_ = 0U;
  ahead_failed_ = false;
}

void PipelinedEndpoint::StartAhead(bool in_isr)
{
  const Ahead ahead = AheadAt(static_cast<uint8_t>(ahead_count_ - 1U));
  const HwRequest request{
      static_cast<uint8_t*>(SlotData(ahead.index, ahead.length).addr_), ahead.length};
  in_backend_ = true;
  const ErrorCode result = StartHardware(request, in_isr);
  in_backend_ = false;
  if (result != ErrorCode::OK)
  {
    // 没有进硬件。它的 FAILED 回调排在更早的请求的回调之后，见 FinishInflight。
    // It did not reach the hardware. Its FAILED callback comes after the callbacks of
    // the earlier requests, see FinishInflight.
    ahead_failed_ = true;
  }
  // 硬件上有更早的请求时后端不在 StartHardware 之内报告；留存到的只能是更早那个请求
  // 的完成。
  // With an earlier request on the hardware the backend does not report from inside
  // StartHardware; a report held here can only be the earlier request's completion.
  ASSERT_FROM_CALLBACK(!held_, in_isr);
  if (held_)
  {
    held_ = false;
    HandleReport(in_isr, held_result_, held_actual_);
  }
}

void PipelinedEndpoint::FinishInflight(bool in_isr, ErrorCode result, size_t actual)
{
  const uint8_t index = inflight_;
  // 提前交下去的请求里最早的那个顶上来成为在途请求；先改好状态再回调。
  // The earliest of the requests handed down ahead moves up and becomes the one in
  // flight; the state is settled before the callback.
  const Ahead next =
      ahead_count_ != 0U ? AheadAt(0U) : Ahead{EndpointSlots::NO_SLOT, 0U, false, false};
  (void)PopAhead();
  inflight_ = next.index;
  data_length_ = next.length;
  closing_ = next.owed ? Closing::OWED : Closing::NONE;
  inflight_failed_ = next.failed;
  const bool out = config_.direction == Direction::OUT;
  if (!out || result != ErrorCode::OK)
  {
    slot_states_.FinishFree(index);
    Deliver(in_isr, result, actual, Slot{});
  }
  else
  {
    Slot slot;
    slot.stamp_ = slot_states_.FinishLent(index);
    slot.index_ = index;
    slot.data = SlotData(index, actual);
    Deliver(in_isr, result, actual, slot);
  }
  // 顶上来的请求当初没能进硬件：现在以 FAILED 结束，排在上面那次回调之后。上面的回调
  // 可能已经用 Close、Flush 或 Stall 结束了它，所以重新看状态。
  // The request that moved up never reached the hardware: it ends with FAILED now,
  // after the callback above. That callback may already have ended it with Close, Flush
  // or Stall, so the state is read again.
  if (inflight_failed_ && inflight_ != NO_REQUEST && stop_ == Stop::NONE)
  {
    const uint8_t failed = inflight_;
    inflight_ = NO_REQUEST;
    inflight_failed_ = false;
    closing_ = Closing::NONE;
    slot_states_.FinishFree(failed);
    Deliver(in_isr, ErrorCode::FAILED, 0U, Slot{});
  }
}

void PipelinedEndpoint::EndRequests(bool in_isr, Ending ending)
{
  // 先做完端点自己的事（移出队列、停止、硬件操作或记下推迟），最后才回调：回调可以调用
  // 本端点的生命周期函数，看到的总是已收尾的状态。
  // The endpoint's own work (dequeue, stop, hardware step or recording it as deferred)
  // comes first and the callbacks last: a callback may call this endpoint's lifecycle
  // functions and always sees the finished state.
  const bool closing = (ending == Ending::CLOSE || ending == Ending::CLOSE_AFTER_RESET);
  const uint8_t dropped = closing ? slot_states_.Disable() : slot_states_.DropQueued();
  if (closing)
  {
    deferred_ &= static_cast<uint8_t>(~DEFER_CLEAR_STALL);
  }
  else if (ending == Ending::STALL)
  {
    SetState(State::STALLED);
  }

  // 已有停止未结束时在途的槽属于那个停止，不再停。
  // With a stop already pending the in-flight slot belongs to it and is not stopped
  // again.
  const bool stopping = inflight_ != NO_REQUEST && stop_ == Stop::NONE;
  // 提前交下去的请求，和在途请求一起结束。
  // The requests handed down ahead end together with the one in flight.
  Ahead aheads[MAX_SLOTS - 1U];
  StopOutcome stopped_ahead[MAX_SLOTS - 1U];
  const uint8_t ahead_count = stopping ? ahead_count_ : uint8_t{0U};
  for (uint8_t i = 0U; i < ahead_count; ++i)
  {
    aheads[i] = AheadAt(i);
    stopped_ahead[i] = {ErrorCode::ABORTED, 0U};
  }
  StopOutcome stopped{ErrorCode::ABORTED, 0U};
  bool pending = false;
  if (stopping)
  {
    if (inflight_failed_)
    {
      // 没能进硬件的请求：硬件上没有东西。 / A request that never reached the
      // hardware: nothing is on the hardware.
      stopped = {ErrorCode::FAILED, 0U};
    }
    else if (closing_ == Closing::DUE)
    {
      // 数据部分已完成、零长度包未启动：硬件上没有东西。
      // Data part done, closing packet not started: nothing is on the hardware.
      stopped = {ErrorCode::ABORTED, data_length_};
    }
    else
    {
      stopped = StopHardware(in_isr);
      ASSERT_FROM_CALLBACK(IsStopOutcome(stopped.result), in_isr);
      pending = stopped.result == ErrorCode::PENDING;
    }
    for (uint8_t i = 0U; i < ahead_count; ++i)
    {
      if (aheads[i].failed)
      {
        stopped_ahead[i] = {ErrorCode::FAILED, 0U};
      }
      else if (!pending)
      {
        // 第一次调用已经停掉了硬件上的全部请求，之后每次只取下一个的结果。
        // The first call stopped every request on the hardware; each further one only
        // fetches the outcome of the next.
        stopped_ahead[i] = StopHardware(in_isr);
        ASSERT_FROM_CALLBACK(IsStopOutcome(stopped_ahead[i].result) &&
                                 stopped_ahead[i].result != ErrorCode::PENDING,
                             in_isr);
      }
    }
  }
  if (pending)
  {
    stop_ = (ending == Ending::CLOSE_AFTER_RESET) ? Stop::FAILED : Stop::PENDING;
    // 后端为硬件上的每个请求报告一次；没能进硬件的那个不算。
    // The backend reports once for each request on the hardware; the one that did not
    // reach it does not count.
    const bool last_failed = ahead_count != 0U && aheads[ahead_count - 1U].failed;
    stop_reports_ = static_cast<uint8_t>(1U + ahead_count - (last_failed ? 1U : 0U));
    const bool direct = HardwareLimits(config_.direction, config_.type).direct_memory;
    if (!direct)
    {
      // 硬件不直接访问槽：后端从此不再读写它们，当场放回。
      // The hardware never accesses the slots itself: the backend no longer touches
      // them, so they are given back at once.
      const uint8_t index = inflight_;
      inflight_ = NO_REQUEST;
      slot_states_.FinishFree(index);
    }
    FreeAhead(direct);
  }
  if (stop_ == Stop::NONE)
  {
    if (closing)
    {
      CloseHardware(in_isr);
    }
    else if (ending == Ending::STALL)
    {
      (void)StallHardware(in_isr);
    }
    if (stopping)
    {
      const uint8_t index = inflight_;
      inflight_ = NO_REQUEST;
      slot_states_.FinishFree(index);
      FreeAhead(false);
    }
  }
  else if (ending == Ending::CLOSE)
  {
    deferred_ |= DEFER_CLOSE;
  }

  const Callback<const Completion&> on_complete = OnComplete();
  if (stopping)
  {
    // 被停的 OUT 和还欠结尾零长度包的 IN 即使硬件报 OK 也没有完成。
    // A stopped OUT, and an IN still owing its closing packet, is not complete even
    // when the hardware says OK.
    const bool out = config_.direction == Direction::OUT;
    const bool incomplete = out || closing_ == Closing::OWED || closing_ == Closing::DUE;
    ErrorCode result = pending ? ErrorCode::ABORTED : stopped.result;
    if (result == ErrorCode::OK && incomplete)
    {
      result = ErrorCode::ABORTED;
    }
    const bool data_done = closing_ == Closing::ON_WIRE || closing_ == Closing::DUE;
    const size_t actual = data_done ? data_length_ : (pending ? 0U : stopped.actual);
    closing_ = Closing::NONE;
    inflight_failed_ = false;
    Deliver(on_complete, in_isr, result, actual, Slot{});
    for (uint8_t i = 0U; i < ahead_count; ++i)
    {
      // 它的数据做完了而结尾零长度包还没发，同样算没有完成。
      // With its data done and its closing packet not sent it is not complete either.
      const Ahead& ahead = aheads[i];
      const bool ahead_pending = pending && !ahead.failed;
      ErrorCode ahead_result =
          ahead_pending ? ErrorCode::ABORTED : stopped_ahead[i].result;
      size_t ahead_actual = ahead_pending ? 0U : stopped_ahead[i].actual;
      if (ahead_result == ErrorCode::OK && (out || ahead.owed))
      {
        ahead_result = ErrorCode::ABORTED;
        ahead_actual = out ? ahead_actual : ahead.length;
      }
      Deliver(on_complete, in_isr, ahead_result, ahead_actual, Slot{});
    }
  }
  for (uint8_t i = 0U; i < dropped; ++i)
  {
    Deliver(on_complete, in_isr, ErrorCode::ABORTED, 0U, Slot{});
  }
}

void PipelinedEndpoint::CloseAfterReset(bool in_isr)
{
  if (stop_ != Stop::NONE)
  {
    // 复位之后这次停止通常立即返回；若仍未停稳，维持 FAILED 并钉住直达 DMA 槽。
    // After the reset this stop normally returns at once; if still pending, keep
    // Stop::FAILED and pin direct DMA slots until a later reset returns ABORTED.
    const StopOutcome outcome = StopHardware(in_isr);
    ASSERT_FROM_CALLBACK(
        outcome.result == ErrorCode::ABORTED || outcome.result == ErrorCode::PENDING,
        in_isr);
    if (outcome.result == ErrorCode::PENDING)
    {
      stop_ = Stop::FAILED;
      closing_ = Closing::NONE;
      deferred_ &= static_cast<uint8_t>(~DEFER_CLEAR_STALL);
      if (GetState() != State::DISABLED)
      {
        const Callback<const Completion&> on_complete = OnComplete();
        SetState(State::DISABLED);
        const uint8_t dropped = slot_states_.Disable();
        for (uint8_t i = 0U; i < dropped; ++i)
        {
          Deliver(on_complete, in_isr, ErrorCode::ABORTED, 0U, Slot{});
        }
      }
      return;
    }
    if (inflight_ != NO_REQUEST)
    {
      const uint8_t index = inflight_;
      inflight_ = NO_REQUEST;
      slot_states_.FinishFree(index);
    }
    FreeAhead(false);
    stop_ = Stop::NONE;
    stop_reports_ = 0U;
    deferred_ = 0U;
    closing_ = Closing::NONE;
    if (GetState() == State::DISABLED)
    {
      CloseHardware(in_isr);
      return;
    }
  }
  if (GetState() == State::DISABLED)
  {
    return;
  }
  SetState(State::DISABLED);
  EndRequests(in_isr, Ending::CLOSE_AFTER_RESET);
}

}  // namespace LibXR::USB
