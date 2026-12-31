#include "ep.hpp"
#include "usb_service.hpp"

namespace LibXR::USB
{

void SingleEndpoint::SetMaxRequests(uint8_t max_requests)
{
  ASSERT(max_requests == 1U);
  UNUSED(max_requests);
}

void SingleEndpoint::OnHardwareComplete(bool in_isr, size_t actual, ErrorCode result)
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
    if (inflight_ != NO_REQUEST)
    {
      const uint8_t index = inflight_;
      inflight_ = NO_REQUEST;
      slot_states_.FinishFree(index);
    }
    stop_ = Stop::NONE;
    closing_ = Closing::NONE;
    ApplyDeferred(in_isr);
    pool_->StopEnded();
    return;
  }
  if (inflight_ == NO_REQUEST)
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

void SingleEndpoint::StartNext(bool in_isr)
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
      return;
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

void SingleEndpoint::StartInflight(bool in_isr, size_t length)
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

void SingleEndpoint::HandleReport(bool in_isr, ErrorCode result, size_t actual)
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

void SingleEndpoint::FinishInflight(bool in_isr, ErrorCode result, size_t actual)
{
  const uint8_t index = inflight_;
  inflight_ = NO_REQUEST;
  closing_ = Closing::NONE;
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
}

void SingleEndpoint::EndRequests(bool in_isr, Ending ending)
{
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

  const bool stopping = inflight_ != NO_REQUEST && stop_ == Stop::NONE;
  StopOutcome stopped{ErrorCode::ABORTED, 0U};
  bool pending = false;
  if (stopping)
  {
    if (closing_ == Closing::DUE)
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
  }
  if (pending)
  {
    stop_ = (ending == Ending::CLOSE_AFTER_RESET) ? Stop::FAILED : Stop::PENDING;
    if (!HardwareLimits(config_.direction, config_.type).direct_memory)
    {
      // 硬件不直接访问槽：后端从此不再读写它们，当场放回。
      // The hardware never accesses the slots itself: the backend no longer touches
      // them, so they are given back at once.
      const uint8_t index = inflight_;
      inflight_ = NO_REQUEST;
      slot_states_.FinishFree(index);
    }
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
    }
  }
  else if (ending == Ending::CLOSE)
  {
    deferred_ |= DEFER_CLOSE;
  }

  const Callback<const Completion&> on_complete = OnComplete();
  if (stopping)
  {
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
    Deliver(on_complete, in_isr, result, actual, Slot{});
  }
  for (uint8_t i = 0U; i < dropped; ++i)
  {
    Deliver(on_complete, in_isr, ErrorCode::ABORTED, 0U, Slot{});
  }
}

void SingleEndpoint::CloseAfterReset(bool in_isr)
{
  if (stop_ != Stop::NONE)
  {
    const StopOutcome outcome = StopHardware(in_isr);
    ASSERT_FROM_CALLBACK(
        outcome.result == ErrorCode::ABORTED || outcome.result == ErrorCode::PENDING,
        in_isr);
    if (outcome.result == ErrorCode::PENDING)
    {
      // 控制器复位未能停稳此端点：维持 Stop::FAILED 并继续钉住直达 DMA 槽，禁止重绑。
      // The reset did not quiesce this endpoint: keep Stop::FAILED and pin its direct
      // DMA slot until a later reset returns ABORTED.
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
    stop_ = Stop::NONE;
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
