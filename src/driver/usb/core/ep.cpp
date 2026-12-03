#include "ep.hpp"

#include <algorithm>

#include "usb_service.hpp"

namespace LibXR::USB
{

namespace
{

/// packet_ 中标记控制类型的位，包长在低 16 位 / Bit of packet_ marking the control type;
/// the packet size is in the low 16 bits
constexpr uint32_t CONTROL_TYPE_BIT = 1U << 16U;

/// 构造参数给出的槽数 / Slot count resolved from the constructor argument
uint8_t SlotCount(Endpoint::EPNumber number, uint8_t slot_count)
{
  if (slot_count != 0U)
  {
    return slot_count;
  }
  return number == Endpoint::EPNumber::EP0 ? 1U : 2U;
}

/// 每个槽的字节数 / Bytes per slot
size_t SlotSize(size_t memory_size, uint8_t slot_count)
{
  return memory_size / slot_count;
}

/// 配置的方向是否可用 / Whether the configured direction is available
bool DirectionFits(Endpoint::Direction avail, Endpoint::Direction direction)
{
  return direction != Endpoint::Direction::BOTH &&
         (avail == Endpoint::Direction::BOTH || avail == direction);
}

/**
 * @brief 类型在速度下的最大包长 / Largest packet of a type at a speed
 * @note 0 表示该速度下不能使用该类型（USB 2.0 5.5.3、5.6.3、5.7.3、5.8.3）。
 *       0 when the type cannot be used at that speed (USB 2.0 5.5.3, 5.6.3, 5.7.3,
 *       5.8.3).
 */
size_t SpeedLimit(Endpoint::Type type, Speed speed)
{
  const bool low = speed == Speed::LOW;
  const bool full = speed == Speed::FULL;
  const bool high = speed == Speed::HIGH;
  switch (type)
  {
    case Endpoint::Type::CONTROL:
      return low ? 8U : ((full || high) ? 64U : 0U);
    case Endpoint::Type::BULK:
      return full ? 64U : (high ? 512U : 0U);
    case Endpoint::Type::ISOCHRONOUS:
      return full ? 1023U : (high ? 1024U : 0U);
    case Endpoint::Type::INTR:
      return low ? 8U : (full ? 64U : (high ? 1024U : 0U));
  }
  return 0U;
}

/// 不超过 room 的最大合法包长，0 表示没有 / Largest legal size up to room, 0 if none
size_t LargestLegal(Endpoint::Type type, Speed speed, size_t room)
{
  const size_t limit = SpeedLimit(type, speed);
  const size_t packet = std::min(room, limit);
  if (packet == 0U)
  {
    return 0U;
  }
  if (type == Endpoint::Type::CONTROL || type == Endpoint::Type::BULK)
  {
    // 控制和批量只有固定几个值：全速 8、16、32、64，其余速度只有上限本身。
    // Control and bulk allow a few values only: 8, 16, 32 or 64 at full speed, the
    // limit itself at the other speeds.
    if (packet == limit)
    {
      return limit;
    }
    if (speed != Speed::FULL || packet < 8U)
    {
      return 0U;
    }
    return packet >= 32U ? 32U : (packet >= 16U ? 16U : 8U);
  }
  return packet;
}

/**
 * @brief 某个速度下一个服务区间最多几个包 / Most packets in one service interval at a
 *        speed
 * @note 只有高速的等时和中断端点可以多于一个（USB 2.0 5.9）。这里不按类型区分：高速的
 *       批量和控制端点包长是 512 和 64，达不到 SmallestPacketFor 对两个包要求的 513。
 *       Only high-speed isochronous and interrupt endpoints may have more than one (USB
 *       2.0 5.9). The type is not looked at here: high-speed bulk and control endpoints
 *       have packets of 512 and 64 bytes, below the 513 SmallestPacketFor asks for two
 *       packets.
 */
size_t IntervalLimit(Speed speed) { return speed == Speed::HIGH ? 3U : 1U; }

/// 一个服务区间 packets 个包时允许的最小包长（USB 2.0 表 9-14）/ Smallest packet size
/// allowed with packets packets in one service interval (USB 2.0 Table 9-14)
size_t SmallestPacketFor(size_t packets)
{
  return packets >= 3U ? 683U : (packets == 2U ? 513U : 1U);
}

/// 不超过 room 的最大合法包数；room 为 0 时得 0 / Largest legal count up to room; 0
/// when room is 0
uint8_t LargestInterval(Speed speed, size_t packet, size_t room)
{
  size_t packets = std::min(room, IntervalLimit(speed));
  while (packets > 1U && packet < SmallestPacketFor(packets))
  {
    --packets;
  }
  return static_cast<uint8_t>(packets);
}

/// 后端一次请求最多的字节数 / Bytes the backend takes in one request
size_t RequestLimit(size_t max_packets, size_t max_bytes, size_t packet)
{
  const size_t by_packets =
      (max_packets > SIZE_MAX / packet) ? SIZE_MAX : max_packets * packet;
  return std::min(by_packets, max_bytes);
}

}  // namespace

Endpoint::Endpoint(EPNumber number, Direction avail, RawData slots, uint8_t slot_count)
    : number_(number),
      avail_direction_(avail),
      memory_(slots),
      slot_size_(SlotSize(slots.size_, SlotCount(number, slot_count))),
      slot_states_(SlotCount(number, slot_count))
{
  ASSERT(number < EPNumber::EP_MAX_NUM);
  ASSERT(slot_count <= MAX_SLOTS);
  ASSERT(slots.addr_ != nullptr);
  REQUIRE(slot_size_ != 0U);
}

ErrorCode Endpoint::AcquireSlot(Slot& slot)
{
  EndpointSlots::Lend lend;
  const ErrorCode result = slot_states_.LendForSending(lend);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  slot.data = SlotData(lend.index, capacity_.load(std::memory_order_relaxed));
  slot.index_ = lend.index;
  slot.stamp_ = lend.stamp;
  return ErrorCode::OK;
}

ErrorCode Endpoint::Submit(const Slot& slot, size_t length, bool zlp, bool in_isr)
{
  const ErrorCode result = slot_states_.Queue({slot.index_, slot.stamp_}, {length, zlp},
                                              true, MaxTransferSize());
  if (result == ErrorCode::OK)
  {
    NotifyOwner(in_isr);
  }
  return result;
}

ErrorCode Endpoint::ReleaseSlot(const Slot& slot)
{
  return slot_states_.Release({slot.index_, slot.stamp_});
}

ErrorCode Endpoint::Receive(size_t bytes, bool in_isr)
{
  EndpointSlots::Lend lend;
  ErrorCode result = slot_states_.ClaimForReceiving(lend);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  // 认领成功之后才读随绑定变化的量；之后被停用则 Queue 返回 ABORTED。
  // What changes with the binding is read only after the claim succeeded; a later
  // disable makes Queue return ABORTED.
  const uint32_t word = packet_.load(std::memory_order_relaxed);
  const size_t packet = static_cast<uint16_t>(word);
  const bool control = (word & CONTROL_TYPE_BIT) != 0U;
  const bool legal = bytes <= capacity_.load(std::memory_order_relaxed) &&
                     (bytes == 0U ? control : (packet != 0U && bytes % packet == 0U));
  if (!legal)
  {
    bool was_stale = false;
    (void)slot_states_.Release(lend, &was_stale);
    // 若释放时槽已因 Close 作废，优先返回 STATE_ERR，与 Queue()->ABORTED 一致。
    // If Close made the slot stale before Release completed, prefer STATE_ERR to match
    // Queue()->ABORTED.
    return was_stale ? ErrorCode::STATE_ERR : ErrorCode::SIZE_ERR;
  }
  result = slot_states_.Queue(lend, {bytes, false}, false);
  if (result == ErrorCode::ABORTED)
  {
    // 认领之后端点被关闭，槽已空闲。
    // The endpoint was closed after the claim; the slot is free again.
    return ErrorCode::STATE_ERR;
  }
  if (result == ErrorCode::OK)
  {
    NotifyOwner(in_isr);
  }
  return result;
}

ErrorCode Endpoint::Configure(const Config& cfg, bool in_isr)
{
  UNUSED(in_isr);
  ASSERT_FROM_CALLBACK(pool_ != nullptr, in_isr);
  // 停止失败的端点等控制器复位，之前不能再绑定。
  // An endpoint whose stop failed waits for the controller reset and cannot bind
  // before it.
  if (GetState() != State::DISABLED || stop_ == Stop::FAILED)
  {
    return ErrorCode::STATE_ERR;
  }
  const Speed speed = pool_->GetSpeed();
  if (!DirectionFits(avail_direction_, cfg.direction) ||
      cfg.max_packets_per_interval == 0U ||
      LargestLegal(cfg.type, speed, cfg.max_packet_size) == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  const HwLimits hw = HardwareLimits(cfg.direction, cfg.type);
  const uint16_t packet = PacketSizeWith(cfg, speed, hw);
  if (packet == 0U)
  {
    return ErrorCode::NO_BUFF;
  }
  const uint8_t interval = PacketsPerIntervalWith(cfg, speed, packet, hw);

  Config chosen = cfg;
  chosen.max_packet_size = packet;
  chosen.max_packets_per_interval = interval;
  // 能否配置在这里全部判定完；之后的 ConfigureHardware 不会失败，推迟到停止结束再做也
  // 不影响返回值。
  // Whether the configuration is possible is decided in full here; the later
  // ConfigureHardware cannot fail, so deferring it to the end of a stop leaves the
  // return value final.
  const ErrorCode check = CheckHardware(chosen);
  if (check != ErrorCode::OK)
  {
    return check;
  }
  if (stop_ == Stop::NONE)
  {
    ConfigureHardware(chosen);
    hw_config_ = chosen;
  }
  else
  {
    // 上一次 Close 的停止未结束：CloseHardware 和 ConfigureHardware 在停止结束时依次
    // 调用。
    // The stop of the last Close has not ended: CloseHardware and ConfigureHardware run
    // in this order when it ends.
    ASSERT_FROM_CALLBACK((deferred_ & DEFER_CLOSE) != 0U, in_isr);
  }

  const size_t limit = RequestLimit(hw.max_packets, hw.max_bytes, packet);
  const bool control = cfg.type == Type::CONTROL;
  ASSERT_FROM_CALLBACK(hw.max_requests >= 1U, in_isr);
  SetMaxRequests(control ? uint8_t{1U} : hw.max_requests);
  // 等时类型的一个请求是一个服务区间；包数选定时已保证它放得进槽和后端的上限。
  // One request of the isochronous type is one service interval; the choice of the count
  // made sure that it fits the slot and the backend limit.
  size_t capacity = std::min(slot_size_, limit) / packet * packet;
  if (control)
  {
    capacity = packet;
  }
  else if (cfg.type == Type::ISOCHRONOUS)
  {
    capacity = static_cast<size_t>(interval) * packet;
  }
  config_ = chosen;
  capacity_.store(static_cast<uint32_t>(capacity), std::memory_order_relaxed);
  packet_.store(packet | (control ? CONTROL_TYPE_BIT : 0U) |
                    (static_cast<uint32_t>(interval) << INTERVAL_PACKETS_SHIFT),
                std::memory_order_relaxed);
  // 启用记账的比较交换以 release 发布上面两个值；借出或认领成功之后再读它们。
  // The compare-and-swap that enables the bookkeeping publishes both values with
  // release; they are read after a lend or claim succeeded.
  slot_states_.Enable(cfg.direction == Direction::IN);
  SetState(State::IDLE);
  return ErrorCode::OK;
}

void Endpoint::Close(bool in_isr)
{
  if (GetState() == State::DISABLED)
  {
    return;
  }
  SetState(State::DISABLED);
  EndRequests(in_isr, Ending::CLOSE);
}

void Endpoint::Flush(bool in_isr)
{
  if (GetState() == State::DISABLED)
  {
    return;
  }
  EndRequests(in_isr, Ending::FLUSH);
}

ErrorCode Endpoint::Stall(bool in_isr)
{
  const State state = GetState();
  if (state == State::DISABLED)
  {
    return ErrorCode::STATE_ERR;
  }
  if (state == State::STALLED)
  {
    return ErrorCode::OK;
  }
  EndRequests(in_isr, Ending::STALL);
  return ErrorCode::OK;
}

ErrorCode Endpoint::ClearStall(bool in_isr)
{
  if (GetState() == State::DISABLED)
  {
    return ErrorCode::STATE_ERR;
  }
  if (stop_ != Stop::NONE)
  {
    // 停止未结束：状态当场回到 IDLE，ClearStallHardware 推迟到停止结束。
    // A stop is pending: the state is IDLE at once and ClearStallHardware waits for the
    // end of the stop.
    deferred_ |= DEFER_CLEAR_STALL;
    SetState(State::IDLE);
    return ErrorCode::OK;
  }
  const ErrorCode result = ClearStallHardware(in_isr);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  SetState(State::IDLE);
  NotifyOwner(in_isr);
  return ErrorCode::OK;
}

void Endpoint::ApplyDeferred(bool in_isr)
{
  // 先清零再动作：动作和其后的回调看到的都是 deferred_ 为 0。
  // Cleared before acting: the steps and any later callback see deferred_ as 0.
  const uint8_t deferred = deferred_;
  deferred_ = 0U;
  if ((deferred & DEFER_CLOSE) != 0U)
  {
    CloseHardware(in_isr);
    if (GetState() != State::DISABLED)
    {
      ConfigureHardware(config_);
      hw_config_ = config_;
    }
  }
  const State state = GetState();
  if (state == State::STALLED)
  {
    (void)StallHardware(in_isr);
  }
  else if (state == State::IDLE && (deferred & DEFER_CLEAR_STALL) != 0U)
  {
    (void)ClearStallHardware(in_isr);
  }
  NotifyOwner(in_isr);
}

void Endpoint::Deliver(bool in_isr, ErrorCode result, size_t actual, const Slot& slot)
{
  on_complete_.Run(in_isr, Completion{result, actual, slot});
}

uint16_t Endpoint::PacketSizeWith(const Config& cfg, Speed speed,
                                  const HwLimits& hw) const
{
  ASSERT(hw.max_packets >= 1U && hw.max_bytes >= hw.max_packet_size);
  // 硬件直接读写槽时，被停的槽留到停止结束：非控制端点只有一个槽就会无槽可用。
  // Where the hardware accesses the slot directly the stopped slot is kept until the
  // stop ends, so a non-control endpoint with one slot would have none left.
  const bool one_slot = slot_size_ == memory_.size_;
  if (hw.direct_memory && one_slot && cfg.type != Type::CONTROL)
  {
    return 0U;
  }
  const size_t room = std::min(
      {static_cast<size_t>(cfg.max_packet_size), slot_size_, hw.max_packet_size});
  return static_cast<uint16_t>(LargestLegal(cfg.type, speed, room));
}

uint16_t Endpoint::PacketSizeFor(const Config& cfg, Speed speed) const
{
  if (!DirectionFits(avail_direction_, cfg.direction))
  {
    return 0U;
  }
  return PacketSizeWith(cfg, speed, HardwareLimits(cfg.direction, cfg.type));
}

uint8_t Endpoint::PacketsPerIntervalWith(const Config& cfg, Speed speed, size_t packet,
                                         const HwLimits& hw) const
{
  ASSERT(hw.max_packets_per_interval >= 1U);
  // 包数上限为 0 时 room 为 0，结果也是 0。
  // A count bound of 0 makes room 0, and the result 0 as well.
  size_t room =
      std::min<size_t>(cfg.max_packets_per_interval, hw.max_packets_per_interval);
  if (cfg.type == Type::ISOCHRONOUS)
  {
    // 等时类型的一个请求是一个服务区间：整个区间放进一个槽，且不超过后端一次请求的上限。
    // One request of the isochronous type is one service interval: the whole interval
    // fits one slot and stays within the backend's limit for one request.
    room = std::min({room, slot_size_ / packet, hw.max_packets, hw.max_bytes / packet});
  }
  return LargestInterval(speed, packet, room);
}

uint8_t Endpoint::PacketsPerIntervalFor(const Config& cfg, Speed speed) const
{
  if (!DirectionFits(avail_direction_, cfg.direction))
  {
    return 0U;
  }
  const HwLimits hw = HardwareLimits(cfg.direction, cfg.type);
  const size_t packet = PacketSizeWith(cfg, speed, hw);
  return (packet == 0U) ? 0U : PacketsPerIntervalWith(cfg, speed, packet, hw);
}

void Endpoint::NotifyOwner(bool in_isr) { pool_->RequestEndpoint(pending_bit_, in_isr); }

RawData Endpoint::SlotData(uint8_t index, size_t size) const
{
  return {static_cast<uint8_t*>(memory_.addr_) + index * slot_size_, size};
}

}  // namespace LibXR::USB
