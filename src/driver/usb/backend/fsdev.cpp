#include "fsdev.hpp"

#include <cstring>

#include "timebase.hpp"

namespace LibXR::USB
{

namespace
{

/// EP_TYPE 编码：CONTROL=01、BULK=00、INT=11 / non-ISO EP_TYPE encoding
constexpr uint32_t TypeBits(Endpoint::Type type)
{
  switch (type)
  {
    case Endpoint::Type::CONTROL:
      return 0x0200U;
    case Endpoint::Type::INTR:
      return 0x0600U;
    case Endpoint::Type::BULK:
    default:
      return 0x0000U;
  }
}

/// 换掉 EPnR 写入值里的类型字段 / Replace the type field of an EPnR value to be written
constexpr uint32_t WithType(uint32_t value, Endpoint::Type type)
{
  return (value & ~FSDEV_EP_TYPE) | TypeBits(type);
}

/// EP0 上有未处理的 SETUP：CTR_RX 与 SETUP 同时置位 / EP0 has an unhandled SETUP:
/// CTR_RX and SETUP both set
bool SetupPending(uint32_t epr)
{
  return (epr & (FSDEV_EP_CTR_RX | FSDEV_EP_SETUP)) == (FSDEV_EP_CTR_RX | FSDEV_EP_SETUP);
}

/**
 * @brief COUNT_RX 的块编码 / Block encoding of COUNT_RX
 * @note 不超过 62 字节按 2 字节块，否则按 32 字节块（BL_SIZE = 1）。
 *       2-byte blocks up to 62 bytes, 32-byte blocks above (BL_SIZE = 1).
 */
uint16_t EncodeRxSize(uint16_t mps)
{
  if (mps == 0U)
  {
    return 0x8000U;
  }
  if (mps <= 62U)
  {
    return static_cast<uint16_t>(((mps + 1U) / 2U) << 10U);
  }
  return static_cast<uint16_t>(0x8000U | ((((mps + 31U) / 32U) - 1U) << 10U));
}

/// 等时：缓冲 b 在 BTABLE 里的计数字段（0 发送位置，1 接收位置）/ Isochronous: the count
/// field of buffer b in the BTABLE (0 the transmit location, 1 the receive location)
constexpr unsigned IsoCountField(uint8_t buffer) { return buffer == 0U ? 1U : 3U; }

FSDevEndpointCore* CreateSingleEndpoint(FSDevDevice& device, Endpoint::EPNumber number,
                                        Endpoint::Direction direction, RawData buffer,
                                        uint16_t pma_addr, size_t pma_size,
                                        uint8_t slot_count)
{
  return &(new FSDevEndpoint(device, number, direction, buffer, pma_addr, pma_size,
                             slot_count))
              ->Core();
}

}  // namespace

// ---------------------------------------------------------------------------
// 共享端点核心（非等时与公共寄存器操作）/ Shared endpoint core
// ---------------------------------------------------------------------------

bool FSDevEndpointCore::SetStat(uint32_t target)
{
  const uint8_t num = Num();
  const bool in = IsIn();
  const uint32_t stat_mask = in ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
  const uint32_t ctr = in ? FSDEV_EP_CTR_TX : FSDEV_EP_CTR_RX;
  const uint32_t nak = in ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK;
  bool arming = target == (in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID);
  // STAT 写 1 翻转：按读到的值算增量。读与写之间硬件可能自己结束一次事务（STAT 回
  // NAK、锁存 CTR），所以写后读回，不对就按新值重算（有界）。CTR 和错误位总写 1，窗口
  // 里锁存的不会被抹掉。装填时本方向 CTR 已锁存说明这次装填已被消耗，不能重试，否则
  // 同一份 PMA 数据再发一次或多收一包；完成由 CTR 处理。EP0 有未处理的 SETUP 时硬件已把
  // 两方向置 NAK，装填会撤掉它，所以改写 NAK。
  // STAT toggles on a written 1: the delta is computed from the value read. The
  // hardware may end a transaction between the read and the write (STAT back to NAK,
  // CTR latched), so the value is read back and recomputed from the new one (bounded).
  // CTR and the error bits are always written 1, so one latched in the window survives.
  // When arming, a latched CTR of this direction means the arm was consumed and must
  // not be retried, or the same PMA data would go out again or one packet more would
  // be taken; the CTR handling goes on. With an unhandled SETUP on EP0 the hardware has
  // set both directions to NAK and arming would undo it, so NAK is written instead.
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | device_.ep_err_rx_ | device_.ep_err_tx_;
  const uint32_t valid = in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID;
  const uint32_t stall = in ? FSDEV_STAT_TX_STALL : FSDEV_STAT_RX_STALL;
  for (unsigned attempt = 0U; attempt < 3U; ++attempt)
  {
    uint32_t cur = device_.ReadEp(num);
    if (arming && (cur & ctr) != 0U)
    {
      return true;
    }
    if (arming && num == 0U && SetupPending(cur))
    {
      arming = false;
      target = nak;
    }
    // 把一个 VALID 的数据端点改成别的状态时，先把它的地址字段换成没有端点使用的号，
    // 写完再换回来。读与写之间硬件可能结束一个事务、自己回了 NAK，下面的翻转就会把这
    // 个 NAK 翻回 VALID；改回去之前主机的下一个令牌若被接受，IN 会把同一包再发一遍，
    // OUT 会多收一包（数字见 FSDevEndpointCore 说明）。地址不匹配时控制器不理会令牌，
    // 主机当作一次传输错误重试。EP0 不这样做：它要一直能收 SETUP。
    // Before a VALID data endpoint is written to another state, its address field is
    // set to a number no endpoint uses, and set back afterwards. The hardware may end a
    // transaction between the read and the write and set NAK itself, and the toggle
    // below then turns that NAK back into VALID; if the host's next token is accepted
    // before the correction, an IN sends the same packet again and an OUT takes one
    // packet more. With an address that does not match the controller ignores the token
    // and the host retries it as a transfer error. Not done on EP0, which must take a
    // SETUP at any time.
    const bool parked = !arming && num != 0U && (cur & stat_mask) == valid;
    if (parked)
    {
      device_.WriteEp(num, (cur & device_.ep_keep_mask_ & ~FSDEV_EP_ADDR) |
                               FSDEV_EP_PARK_ADDR | no_clear);
      cur = device_.ReadEp(num);
    }
    // BULK 闸（见 EnableEp0BulkGate）：控制写的数据包按 BULK 装填；其余装填和 STALL 在
    // 同一次写里把 EP0 的类型写回 CONTROL。
    // BULK gate (see EnableEp0BulkGate): a data packet of a control write is armed typed
    // BULK; any other arm and a STALL type EP0 CONTROL again in the same write.
    const bool gate = num == 0U && device_.ep0_bulk_gate_ && (arming || target == stall);
    const bool bulk = gate && arming && !in && device_.ep0_out_data_;
    const bool control = gate && !bulk;
    uint32_t keep = cur & device_.ep_keep_mask_;
    if (gate)
    {
      keep = WithType(keep, bulk ? Endpoint::Type::BULK : Endpoint::Type::CONTROL);
    }
    device_.WriteEp(num, keep | ((cur ^ target) & stat_mask) | no_clear);
    uint32_t after = device_.ReadEp(num);
    if (!arming && (after & stat_mask) != target)
    {
      uint32_t again = after & device_.ep_keep_mask_;
      if (control)
      {
        again = WithType(again, Endpoint::Type::CONTROL);
      }
      device_.WriteEp(num, again | ((after ^ target) & stat_mask) | no_clear);
      after = device_.ReadEp(num);
    }
    if (parked)
    {
      device_.WriteEp(num,
                      (after & device_.ep_keep_mask_ & ~FSDEV_EP_ADDR) | num | no_clear);
      after = device_.ReadEp(num);
    }
    if (arming && num == 0U && SetupPending(after))
    {
      arming = false;
      target = nak;
      continue;
    }
    if ((after & stat_mask) == target || (arming && (after & ctr) != 0U))
    {
      return true;
    }
  }
  return false;
}

void FSDevEndpointCore::WriteType(uint32_t bits)
{
  const uint8_t num = Num();
  const uint32_t cur = device_.ReadEp(num);
  // 类型、KIND、地址在保持掩码内：先抹掉旧值再写；CTR 和错误位写 1 保持。
  // Type, KIND and address are inside the keep mask: clear the old value, then write;
  // CTR and the error bits keep on a written 1.
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | device_.ep_err_rx_ | device_.ep_err_tx_;
  device_.WriteEp(num, (cur & device_.ep_keep_mask_ &
                        ~(FSDEV_EP_TYPE | FSDEV_EP_KIND | FSDEV_EP_ADDR)) |
                           bits | num | no_clear);
}

void FSDevEndpointCore::ClearDataToggle()
{
  const uint8_t num = Num();
  const uint32_t dtog = IsIn() ? FSDEV_EP_DTOG_TX : FSDEV_EP_DTOG_RX;
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | device_.ep_err_rx_ | device_.ep_err_tx_;
  const uint32_t cur = device_.ReadEp(num);
  if ((cur & dtog) != 0U)
  {
    device_.WriteEp(num, (cur & device_.ep_keep_mask_) | dtog | no_clear);
  }
}

bool FSDevEndpointCore::Arm()
{
  const uint8_t num = Num();
  const uint16_t mps = ep_.GetConfig().max_packet_size;
  if (IsIn())
  {
    const size_t bytes = LibXR::min(length_ - progress_, size_t{mps});
    if (bytes != 0U)
    {
      device_.PmaWrite(pma_addr_, data_ + progress_, bytes);
    }
    device_.SetTxCount(num, static_cast<uint16_t>(bytes));
    return SetStat(FSDEV_STAT_TX_VALID);
  }
  if (!EarlyOut())
  {
    device_.SetRxCountEncoded(num, mps);
  }
  return SetStat(FSDEV_STAT_RX_VALID);
}

bool FSDevEndpointCore::Completed(uint32_t epr) const
{
  if (IsIn())
  {
    return (epr & FSDEV_EP_CTR_TX) != 0U;
  }
  return (epr & FSDEV_EP_CTR_RX) != 0U && !(Num() == 0U && SetupPending(epr));
}

bool FSDevEndpointCore::TakePacket(ErrorCode& result)
{
  const uint8_t num = Num();
  const size_t packet = ep_.GetConfig().max_packet_size;
  result = ErrorCode::OK;
  if (IsIn())
  {
    progress_ += LibXR::min(packet, length_ - progress_);
    device_.ClearCtrTx(num);
    return progress_ >= length_;
  }
  const size_t bytes = device_.TakeRxCount(num);
  const size_t room = length_ - progress_;
  const size_t take = LibXR::min(bytes, room);
  if (take != 0U)
  {
    device_.PmaRead(data_ + progress_, pma_addr_, take);
  }
  progress_ += take;
  device_.ClearCtrRx(num);
  if (bytes > room)
  {
    result = ErrorCode::OUT_OF_RANGE;
    return true;
  }
  return bytes < packet || progress_ >= length_;
}

void FSDevEndpointCore::OnPacket(bool in_isr)
{
  ErrorCode result = ErrorCode::OK;
  if (TakePacket(result))
  {
    busy_ = false;
    device_.CompleteEndpoint(*this, in_isr, progress_, result);
    return;
  }
  if (!Arm() && !HeldInReset())
  {
    busy_ = false;
    device_.CompleteEndpoint(*this, in_isr, progress_, ErrorCode::FAILED);
  }
}

bool FSDevEndpointCore::EarlyOut() const
{
  return device_.ep0_early_out_ && Num() == 0U && !IsIn();
}

bool FSDevEndpointCore::HeldInReset() const { return device_.ReadEp(Num()) == 0U; }

void FSDevEndpointCore::OnShadowPacket(bool in_isr, const uint8_t* data, size_t bytes)
{
  if (stopping_ && !stop_failed_)
  {
    AdvanceStop(in_isr, 0U, true);
    return;
  }
  if (!busy_)
  {
    return;
  }
  const size_t packet = ep_.GetConfig().max_packet_size;
  const size_t room = length_ - progress_;
  const size_t take = LibXR::min(bytes, room);
  if (take != 0U)
  {
    std::memcpy(data_ + progress_, data, take);
  }
  progress_ += take;
  if (bytes > room || bytes < packet || progress_ >= length_)
  {
    busy_ = false;
    device_.CompleteEndpoint(*this, in_isr, progress_,
                             bytes > room ? ErrorCode::OUT_OF_RANGE : ErrorCode::OK);
    return;
  }
  if (!Arm() && !HeldInReset())
  {
    busy_ = false;
    device_.CompleteEndpoint(*this, in_isr, progress_, ErrorCode::FAILED);
  }
}

size_t FSDevEndpointCore::NonIsoPacketLimit(Endpoint::Direction direction,
                                            Endpoint::Type type) const
{
  if (type == Endpoint::Type::ISOCHRONOUS)
  {
    return 0U;
  }
  size_t size = pma_size_;
  if (direction == Endpoint::Direction::OUT && size > 62U)
  {
    size = size / 32U * 32U;
  }
  size = LibXR::min(size, size_t{1023U});
  if (type == Endpoint::Type::CONTROL)
  {
    size = LibXR::min(size, size_t{64U});
  }
  return size;
}

ErrorCode FSDevEndpointCore::CheckHardwareBase(const Endpoint::Config& cfg) const
{
  const FSDevEndpointCore* other = Partner();
  const bool other_enabled =
      other != nullptr && other->ep_.GetState() != Endpoint::State::DISABLED;
  const bool other_hw_active = other != nullptr && (other->busy_ || other->stopping_ ||
                                                    other->stop_failed_ || other->iso_);
  const bool other_busy = other_enabled || other_hw_active;
  if ((cfg.type == Endpoint::Type::ISOCHRONOUS && other_busy) || PartnerIsochronous() ||
      (other_enabled && other->ep_.GetType() == Endpoint::Type::ISOCHRONOUS))
  {
    return ErrorCode::STATE_ERR;
  }
  if ((other_enabled && other->ep_.GetType() != cfg.type) ||
      (other_hw_active && other->ep_.GetConfig().type != cfg.type))
  {
    return ErrorCode::FAILED;
  }
  return ErrorCode::OK;
}

void FSDevEndpointCore::ConfigureHardwareNonIso(const Endpoint::Config& cfg)
{
  if (device_.IsHardwareHeld())
  {
    return;
  }
  const uint8_t num = Num();
  WriteType(TypeBits(cfg.type));
  if (IsIn())
  {
    device_.SetTxBuf(num, pma_addr_);
  }
  else
  {
    device_.SetRxBuf(num, pma_addr_);
    device_.SetRxCountEncoded(num, cfg.max_packet_size);
  }
  if (num != 0U)
  {
    ClearDataToggle();
  }
  const bool written = SetStat(IsIn() ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK);
  DEV_ASSERT(written || HeldInReset());
  UNUSED(written);
}

void FSDevEndpointCore::CloseHardwareNonIso()
{
  const uint8_t num = Num();
  if (num > 0U && num < FSDevDevice::MAX_EPS)
  {
    device_.latched_ = static_cast<uint16_t>(
        device_.latched_ & ~(IsIn() ? (0x0100U << num) : (0x0001U << num)));
    if (!IsIn())
    {
      device_.rx_counts_valid_ =
          static_cast<uint16_t>(device_.rx_counts_valid_ & ~(1U << num));
    }
  }
  if (device_.IsHardwareHeld() || num == 0U || iso_)
  {
    return;
  }
  (void)SetStat(IsIn() ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK);
}

ErrorCode FSDevEndpointCore::StartHardwareNonIso(uint8_t* data, size_t length)
{
  if (device_.IsHardwareHeld())
  {
    return ErrorCode::FAILED;
  }
  data_ = data;
  length_ = length;
  progress_ = 0U;
  status_held_ = device_.ep0_late_status_ && Num() == 0U && !IsIn() && length == 0U;
  if (Completed(device_.ReadEp(Num())))
  {
    if (EarlyOut())
    {
      busy_ = true;
      return ErrorCode::OK;
    }
    if (IsIn())
    {
      device_.ClearCtrTx(Num());
    }
    else
    {
      device_.ClearCtrRx(Num());
    }
  }
  if (!status_held_ && !Arm() && !HeldInReset())
  {
    return ErrorCode::FAILED;
  }
  busy_ = true;
  return ErrorCode::OK;
}

ErrorCode FSDevEndpointCore::StopHardwareNonIso(size_t& actual)
{
  if (device_.IsHardwareHeld())
  {
    busy_ = false;
    stopping_ = false;
    stop_failed_ = false;
    status_held_ = false;
    actual = 0U;
    return ErrorCode::ABORTED;
  }
  const uint8_t num = Num();
  const bool in = IsIn();
  const uint32_t valid = in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID;
  const uint32_t nak = in ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK;
  const uint32_t stat_mask = in ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
  ErrorCode result = ErrorCode::ABORTED;
  bool ended = false;

  const uint16_t latch_bit =
      (num > 0U && num < FSDevDevice::MAX_EPS)
          ? static_cast<uint16_t>(in ? (0x0100U << num) : (0x0001U << num))
          : 0U;
  const bool was_latched = (device_.latched_ & latch_bit) != 0U;
  device_.latched_ = static_cast<uint16_t>(device_.latched_ & ~latch_bit);
  uint32_t epr = device_.ReadEp(num);
  if (busy_ && (Completed(epr) || was_latched) && !EarlyOut())
  {
    ended = TakePacket(result);
    epr = device_.ReadEp(num);
  }
  busy_ = false;
  if (latch_bit != 0U && !in && !Completed(epr))
  {
    device_.rx_counts_valid_ =
        static_cast<uint16_t>(device_.rx_counts_valid_ & ~(1U << num));
  }

  if ((epr & stat_mask) != valid)
  {
    actual = progress_;
    return ended ? result : ErrorCode::ABORTED;
  }

  const bool written = SetStat(nak);
  epr = device_.ReadEp(num);
  if (Completed(epr))
  {
    ended = TakePacket(result);
    actual = progress_;
    return ended ? result : ErrorCode::ABORTED;
  }
  if (written && ((num == 0U && SetupPending(epr)) || device_.suspended_))
  {
    actual = progress_;
    return ErrorCode::ABORTED;
  }

  stopping_ = true;
  nak_written_ = written;
  stop_failed_ = false;
  stop_frame_ = device_.FrameNumber();
  ++device_.pending_stops_;
  actual = 0U;
  return ErrorCode::PENDING;
}

void FSDevEndpointCore::DropPacket()
{
  if (IsIn())
  {
    device_.ClearCtrTx(Num());
  }
  else
  {
    device_.ClearCtrRx(Num());
  }
}

void FSDevEndpointCore::AdvanceStop(bool in_isr, uint16_t frame, bool force)
{
  if (!stopping_ || stop_failed_)
  {
    return;
  }
  const bool in = IsIn();
  if (!nak_written_)
  {
    const uint32_t valid = in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID;
    const uint32_t stat_mask = in ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
    if ((device_.ReadEp(Num()) & stat_mask) == valid)
    {
      if (!SetStat(in ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK))
      {
        stop_failed_ = true;
        device_.CompleteEndpoint(*this, in_isr, 0U, ErrorCode::TIMEOUT);
        return;
      }
      nak_written_ = true;
      stop_frame_ = device_.FrameNumber();
      if (!force)
      {
        return;
      }
    }
    nak_written_ = true;
  }
  if (!force && frame == stop_frame_)
  {
    return;
  }
  if (Completed(device_.ReadEp(Num())))
  {
    DropPacket();
  }
  else if (!IsIn())
  {
    device_.rx_counts_valid_ =
        static_cast<uint16_t>(device_.rx_counts_valid_ & ~(1U << Num()));
  }
  stopping_ = false;
  --device_.pending_stops_;
  device_.CompleteEndpoint(*this, in_isr, progress_, ErrorCode::ABORTED);
}

ErrorCode FSDevEndpointCore::StallHardwareNonIso()
{
  if (device_.IsHardwareHeld())
  {
    return ErrorCode::FAILED;
  }
  if (Num() == 0U)
  {
    device_.ep0_out_data_ = false;
  }
  return SetStat(IsIn() ? FSDEV_STAT_TX_STALL : FSDEV_STAT_RX_STALL) ? ErrorCode::OK
                                                                     : ErrorCode::FAILED;
}

ErrorCode FSDevEndpointCore::ClearStallHardwareNonIso()
{
  if (device_.IsHardwareHeld())
  {
    return ErrorCode::FAILED;
  }
  if (Num() == 0U)
  {
    return ErrorCode::OK;
  }
  const uint8_t num = Num();
  const bool in = IsIn();
  const uint32_t stat_mask = in ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
  const uint32_t valid = in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID;
  const uint32_t dtog = in ? FSDEV_EP_DTOG_TX : FSDEV_EP_DTOG_RX;
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | device_.ep_err_rx_ | device_.ep_err_tx_;
  const uint32_t keep = device_.ep_keep_mask_ & ~FSDEV_EP_ADDR;
  uint32_t cur = device_.ReadEp(num);
  if ((cur & stat_mask) != valid)
  {
    ClearDataToggle();
    return SetStat(in ? FSDEV_STAT_TX_NAK : FSDEV_STAT_RX_NAK) ? ErrorCode::OK
                                                               : ErrorCode::FAILED;
  }
  device_.WriteEp(num, (cur & keep) | FSDEV_EP_PARK_ADDR | no_clear);
  bool data0 = false;
  for (unsigned attempt = 0U; attempt < 3U; ++attempt)
  {
    cur = device_.ReadEp(num);
    if ((cur & dtog) == 0U)
    {
      data0 = true;
      break;
    }
    device_.WriteEp(num, (cur & keep) | FSDEV_EP_PARK_ADDR | dtog | no_clear);
  }
  device_.WriteEp(num, (cur & keep) | num | no_clear);
  return data0 ? ErrorCode::OK : ErrorCode::FAILED;
}

FSDevEndpointCore* FSDevEndpointCore::Partner() const
{
  const uint8_t num = Num();
  return IsIn() ? device_.out_[num] : device_.in_[num];
}

bool FSDevEndpointCore::PartnerIsochronous() const
{
  const FSDevEndpointCore* other = Partner();
  return other != nullptr && other->iso_;
}

// ---------------------------------------------------------------------------
// 非等时端点 / Non-isochronous endpoint (SingleEndpoint)
// ---------------------------------------------------------------------------

FSDevEndpoint::FSDevEndpoint(FSDevDevice& device, EPNumber number, Direction direction,
                             RawData buffer, uint16_t pma_addr, size_t pma_size,
                             uint8_t slot_count)
    : SingleEndpoint(number, direction, buffer, slot_count),
      hw_(*this, device, pma_addr, pma_size)
{
  ASSERT(direction == Direction::IN || direction == Direction::OUT);
  ASSERT(EPNumberToInt8(number) < FSDevPool::MAX_EPS);
}

void FSDevEndpoint::CompleteFromCore(FSDevEndpointCore& core, bool in_isr, size_t actual,
                                     ErrorCode result)
{
  static_cast<FSDevEndpoint&>(core.ep_).OnHardwareComplete(in_isr, actual, result);
}

Endpoint::HwLimits FSDevEndpoint::HardwareLimits(Direction direction, Type type) const
{
  HwLimits limits;
  limits.max_packet_size = hw_.NonIsoPacketLimit(direction, type);
  limits.direct_memory = false;
  return limits;
}

ErrorCode FSDevEndpoint::CheckHardware(const Config& cfg) const
{
  return hw_.CheckHardwareBase(cfg);
}

void FSDevEndpoint::ConfigureHardware(const Config& cfg)
{
  hw_.ConfigureHardwareNonIso(cfg);
}

void FSDevEndpoint::CloseHardware(bool in_isr)
{
  UNUSED(in_isr);
  hw_.CloseHardwareNonIso();
}

ErrorCode FSDevEndpoint::StartHardware(const HwRequest& request, bool in_isr)
{
  UNUSED(in_isr);
  return hw_.StartHardwareNonIso(request.data, request.length);
}

Endpoint::StopOutcome FSDevEndpoint::StopHardware(bool in_isr)
{
  UNUSED(in_isr);
  size_t actual = 0U;
  const ErrorCode code = hw_.StopHardwareNonIso(actual);
  return {code, actual};
}

ErrorCode FSDevEndpoint::StallHardware(bool in_isr)
{
  UNUSED(in_isr);
  return hw_.StallHardwareNonIso();
}

ErrorCode FSDevEndpoint::ClearStallHardware(bool in_isr)
{
  UNUSED(in_isr);
  return hw_.ClearStallHardwareNonIso();
}

// ---------------------------------------------------------------------------
// 端点池 / Endpoint pool
// ---------------------------------------------------------------------------

const FSDevPool::EndpointOps& FSDevPool::SingleOps()
{
  static const EndpointOps OPS = {
      &CreateSingleEndpoint,
      &FSDevEndpoint::CompleteFromCore,
      nullptr,
      nullptr,
  };
  return OPS;
}

FSDevPool::FSDevPool(FSDevDevice& device, const MemoryMap& memory_map,
                     const std::initializer_list<EPConfig>& rx_ep_cfgs,
                     const std::initializer_list<EPConfig>& tx_ep_cfgs, size_t pma_limit,
                     uint8_t slot_count, const EndpointOps& ops)
    : ops_(ops)
{
  REQUIRE(rx_ep_cfgs.size() > 0U && rx_ep_cfgs.size() <= MAX_EPS);
  REQUIRE(tx_ep_cfgs.size() > 0U && tx_ep_cfgs.size() <= MAX_EPS);
  REQUIRE(memory_map.alignment != 0U);
  REQUIRE(pma_limit <= memory_map.packet_memory_size);
  const size_t limit = pma_limit != 0U ? pma_limit : memory_map.packet_memory_size;
  REQUIRE(limit <= UINT16_MAX);
  endpoint_count_ = static_cast<uint8_t>(
      rx_ep_cfgs.size() > tx_ep_cfgs.size() ? rx_ep_cfgs.size() : tx_ep_cfgs.size());

  // 缓冲起点必须落在对齐边界上：地址字段按对齐截断，否则缓冲静默重叠。
  // Every buffer must start on an aligned boundary: the address field is truncated to
  // the alignment, or buffers would overlap silently.
  size_t offset = static_cast<size_t>(endpoint_count_) * 8U;
  REQUIRE((offset % memory_map.alignment) == 0U);
  REQUIRE(offset <= limit);
  for (size_t pass = 0U; pass < 2U; ++pass)
  {
    const bool in = pass == 1U;
    const std::initializer_list<EPConfig>& cfgs = in ? tx_ep_cfgs : rx_ep_cfgs;
    for (size_t i = 0U; i < cfgs.size() && i < MAX_EPS; ++i)
    {
      const EPConfig& cfg = cfgs.begin()[i];
      if (i != 0U && cfg.buffer.addr_ == nullptr && cfg.buffer.size_ == 0U &&
          cfg.pma_size == 0U)
      {
        continue;
      }
      REQUIRE(cfg.buffer.addr_ != nullptr && cfg.buffer.size_ != 0U &&
              cfg.pma_size != 0U);
      REQUIRE((cfg.pma_size % memory_map.alignment) == 0U);
      REQUIRE(cfg.pma_size <= limit - offset);
      auto* core =
          ops_.create(device, static_cast<Endpoint::EPNumber>(i),
                      in ? Endpoint::Direction::IN : Endpoint::Direction::OUT, cfg.buffer,
                      static_cast<uint16_t>(offset), cfg.pma_size, slot_count);
      offset += cfg.pma_size;
      (in ? in_ : out_)[i] = core;
      if (i != 0U)
      {
        const ErrorCode put_result = Put(&core->ep_);
        REQUIRE(put_result == ErrorCode::OK);
      }
    }
  }
  SetEndpoint0(&in_[0]->ep_, &out_[0]->ep_);
}

// ---------------------------------------------------------------------------
// 设备 / Device
// ---------------------------------------------------------------------------

FSDevDevice::FSDevDevice(
    const MemoryMap& memory_map, const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
    const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count)
    : FSDevDevice(memory_map, rx_ep_cfgs, tx_ep_cfgs, packet_size, vid, pid, bcd,
                  languages, configs, uid, pma_limit, slot_count, SingleOps())
{
}

FSDevDevice::FSDevDevice(
    const MemoryMap& memory_map, const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
    const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count, const EndpointOps& ops)
    : FSDevPool(*this, memory_map, rx_ep_cfgs, tx_ep_cfgs, pma_limit, slot_count, ops),
      DeviceCore(*this, *this, USBSpec::USB_2_1, Speed::FULL, packet_size, vid, pid, bcd,
                 languages, configs, uid),
      memory_map_(memory_map)
{
  // 一个程序只有一个 FSDEV 设备对象：self_ 是 Dispatch 的静态入口。
  // One FSDEV device object per program: self_ is the static entry of Dispatch.
  REQUIRE(self_ == nullptr);
  self_ = this;
  for (FSDevEndpointCore* const* table : {in_, out_})
  {
    for (uint8_t i = 0U; i < MAX_EPS; ++i)
    {
      if (table[i] != nullptr)
      {
        const ErrorCode reg_result = Register(table[i]->ep_);
        REQUIRE(reg_result == ErrorCode::OK);
      }
    }
  }
}

void FSDevDevice::CompleteEndpoint(FSDevEndpointCore& core, bool in_isr, size_t actual,
                                   ErrorCode result)
{
  ops_.complete(core, in_isr, actual, result);
}

FSDevDevice::~FSDevDevice()
{
  if (self_ == this)
  {
    self_ = nullptr;
  }
}

void FSDevDevice::InitController()
{
  // 早到的包没有请求来取时靠快速确认清掉。 / An early packet that no request takes is
  // cleared by the fast acknowledgement.
  ASSERT(!ep0_early_out_ || ep0_fast_ack_);
  ASSERT(!ep0_bulk_gate_ || ep0_fast_ack_);
  InitRegs();
  for (uint8_t i = 0U; i < MAX_EPS; ++i)
  {
    if (out_[i] != nullptr)
    {
      SetRxBuf(i, out_[i]->pma_addr_);
    }
    if (in_[i] != nullptr)
    {
      SetTxBuf(i, in_[i]->pma_addr_);
    }
  }
  // 中断源保持关闭，Start 才打开；上拉在 Start 最后接通。
  // The interrupt sources stay off until Start; the pull-up comes on last in Start.
  WriteCntr(static_cast<uint16_t>(ReadCntr() & ~(FSDEV_CNTR_RUN_MASK | FSDEV_CNTR_SOFM)));
  uint32_t state = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    const uint32_t next = (state & ~DISP_ATTACHED) | DISP_READY;
    if (disp_state_.compare_exchange_weak(state, next, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      break;
    }
  }
}

void FSDevDevice::StartController(bool in_isr, bool in_owner)
{
  // 已完成接上且未处于断开保持时幂等返回，不在线程侧无屏蔽改写 CNTR。 / Return
  // immediately when already attached and unheld without touching CNTR unlocked.
  constexpr uint32_t IDLE_ATTACHED_MASK =
      DISP_ATTACHED | DISP_HOLD_PENDING | DISP_HOLDING | DISP_DETACH_HELD;
  uint32_t init_state = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    if ((init_state & IDLE_ATTACHED_MASK) == DISP_ATTACHED && !detach_.Detached())
    {
      return;
    }
    if ((init_state & (DISP_HOLDING | DISP_HOLD_PENDING)) != 0U)
    {
      if (disp_state_.compare_exchange_weak(init_state, init_state | DISP_ATTACH_WANTED,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire))
      {
        if ((init_state & DISP_HOLD_PENDING) != 0U &&
            (init_state & DISP_ACTIVE_MASK) == 0U)
        {
          TryCompleteHold(in_isr);
        }
        return;
      }
      continue;
    }
    break;
  }
  // 断开时间未到时只记下"要接上"，到点后 Dispatch 接上；中断线一直是使能的。
  // While the detach time has not passed only "attach wanted" is recorded and Dispatch
  // attaches once it has; the line has been enabled all along.
  if (detach_.WantAttach())
  {
    uint32_t cur = disp_state_.load(std::memory_order_acquire);
    for (;;)
    {
      if ((cur & IDLE_ATTACHED_MASK) == DISP_ATTACHED)
      {
        return;
      }
      if ((cur & (DISP_HOLDING | DISP_HOLD_PENDING)) != 0U)
      {
        if (disp_state_.compare_exchange_weak(cur, cur | DISP_ATTACH_WANTED,
                                              std::memory_order_acq_rel,
                                              std::memory_order_acquire))
        {
          if ((cur & DISP_HOLD_PENDING) != 0U && (cur & DISP_ACTIVE_MASK) == 0U)
          {
            TryCompleteHold(in_isr);
          }
          return;
        }
        continue;
      }
      break;
    }
    if (in_owner || shared_irq_ || (cur & DISP_ACTIVE_MASK) != 0U)
    {
      // in_owner（SettleStopBusy 处于 Serve 已开线的 device_handler_.Run 内）、共享中断线
      // 或尚有活跃 pre-owner 帧时不直接接通，统一交由下一轮受屏蔽的 ServiceHardware()
      // 经 BeginAttach()/AttachAgain(true)/EndAttach() 完成。
      // Inside device_handler_.Run() (in_owner, where Serve() already unmasked
      // HARDWARE_EVENT), on shared IRQ lines, or with active pre-owner frames, delegate
      // attach to the next masked ServiceHardware() pass via BeginAttach() /
      // AttachAgain(true) / EndAttach().
      if (detach_.MarkAttachDue())
      {
        detach_.WakeAttachDue(in_isr);
      }
      return;
    }
    AttachAgain(false);
  }
}

void FSDevDevice::AttachAgain(bool in_owner)
{
  // 断开要保持到主机看得见，否则主机不复位总线：全速下只断开几十微秒，主机多半看不见
  // （CH32V208、STM32H723 实测），5 ms 以上都看得见。到这里时 detach_ 已计够 DETACH_MS。
  // The detach has to last until the host sees it, or the host does not reset the bus:
  // at full speed a detach of some tens of microseconds mostly goes unseen (measured on
  // a CH32V208 and an STM32H723), and 5 ms or more was always seen. detach_ has counted
  // DETACH_MS by the time this runs.
  ASSERT(in_owner || !shared_irq_);
  const bool was_held = IsDetachHeld();
  const bool mask_self = !in_owner;
  if (mask_self)
  {
    MaskInterrupt();
  }
  if (was_held)
  {
    // 独立中断线且不在 owner 中时已先屏蔽再开时钟重初始化；owner 内由外层屏蔽保护。
    // Dedicated lines outside the owner mask across clock enable and re-init; inside the
    // owner OnControllerInterrupt holds the mask.
    ReleaseDetached();
    InitController();
  }
  REQUIRE((disp_state_.load(std::memory_order_acquire) & DISP_READY) != 0U);
  WriteCntr(static_cast<uint16_t>(ReadCntr() | FSDEV_CNTR_RUN_MASK | FSDEV_CNTR_SOFM));
  Connect(true);
  const uint32_t clear_bits =
      (was_held ? (DISP_DETACH_HELD | DISP_HOLD_PENDING) : DISP_HOLD_PENDING) |
      DISP_SERVICE_MISSED;
  uint32_t prev = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    const uint32_t next = (prev & ~clear_bits) | DISP_ATTACHED;
    if (disp_state_.compare_exchange_weak(prev, next, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      break;
    }
  }
  if (mask_self)
  {
    UnmaskInterrupt();
  }
  if (!in_owner && (prev & DISP_SERVICE_MISSED) != 0U)
  {
    (void)PendInterrupt();
  }
}

void FSDevDevice::TryCompleteHold(bool in_isr)
{
  uint32_t cur = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    if ((cur & DISP_HOLD_PENDING) == 0U || (cur & DISP_ACTIVE_MASK) != 0U)
    {
      return;
    }
    const uint32_t next = (cur & ~DISP_HOLD_PENDING) | DISP_HOLDING;
    if (disp_state_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      break;
    }
  }
  setup_shadow_pending_ = false;
  ep0_shadow_pending_ = false;
  status_window_ = false;
  window_sofs_ = 0U;
  sof_latched_ = false;
  latched_ = 0U;
  rx_counts_valid_ = 0U;
  // 在所有 pre-owner Dispatch 退出后再复位 EPnR 并清零缓存状态，避免被抢占的 LP
  // 写回旧值；HoldDetached() 真正完成后才推进 DetachTimer 开始计 DETACH_MS。
  // Reset EPnR and clear latched counts only once all pre-owner Dispatch frames exited so
  // a preempted LP handler cannot overwrite post-halt state, then start DetachTimer
  // only after HoldDetached() finishes.
  InitController();
  const bool held = HoldDetached();
  const bool initial_wanted =
      (disp_state_.fetch_and(~DISP_ATTACH_WANTED, std::memory_order_acq_rel) &
       DISP_ATTACH_WANTED) != 0U;
  const DetachTimer::HaltResult res = detach_.OnHalted(initial_wanted);
  bool wake_attach = (res == DetachTimer::HaltResult::ATTACH_NOW);
  if (wake_attach)
  {
    (void)detach_.MarkAttachDue();
  }
  bool service_missed = false;
  bool defer_masked = false;
  cur = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    if ((cur & DISP_ATTACH_WANTED) != 0U)
    {
      if (disp_state_.compare_exchange_weak(cur, cur & ~DISP_ATTACH_WANTED,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire))
      {
        if (detach_.WantAttach() || detach_.AttachDue())
        {
          (void)detach_.MarkAttachDue();
          wake_attach = true;
        }
        cur = disp_state_.load(std::memory_order_acquire);
      }
      continue;
    }
    if (detach_.AttachDue())
    {
      wake_attach = true;
    }
    service_missed = (cur & DISP_SERVICE_MISSED) != 0U;
    defer_masked = (cur & DISP_DEFER_MASKED) != 0U;
    uint32_t next = cur & ~(DISP_HOLDING | DISP_DEFER_MASKED);
    if (held)
    {
      next |= DISP_DETACH_HELD;
    }
    else
    {
      next &= ~DISP_SERVICE_MISSED;
    }
    if (disp_state_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      break;
    }
  }
  if (defer_masked && (!held || shared_irq_))
  {
    UnmaskInterrupt();
  }
  if (wake_attach)
  {
    detach_.WakeAttachDue(in_isr);
  }
  else if (!held && service_missed)
  {
    (void)PendInterrupt();
  }
}

bool FSDevDevice::WakeHeld(void* arg)
{
  auto* self = static_cast<FSDevDevice*>(arg);
  // 拉住期间 Dispatch 按需屏蔽了中断线：先打开再挂起，Dispatch 随即接上。不碰 USB
  // 寄存器。 Dispatch masked the line while held when unshared: open it, then pend, and
  // Dispatch attaches. No USB register is touched.
  if (!self->shared_irq_)
  {
    self->UnmaskInterrupt();
  }
  return self->PendInterrupt();
}

void FSDevDevice::HaltController(bool attach_wanted, bool in_isr)
{
  for (FSDevEndpointCore* const* table : {in_, out_})
  {
    for (uint8_t i = 0U; i < MAX_EPS; ++i)
    {
      if (table[i] != nullptr)
      {
        table[i]->busy_ = false;
        table[i]->stopping_ = false;
        table[i]->stop_failed_ = false;
        table[i]->status_held_ = false;
        if (ops_.halt_iso != nullptr)
        {
          ops_.halt_iso(*table[i]);
        }
      }
    }
  }
  pending_stops_ = 0U;
  suspended_ = false;
  ep0_out_data_ = false;
  uint32_t cur = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    if ((cur & DISP_DETACH_HELD) != 0U)
    {
      // 时钟已关闭（或保持中），推进断开计时状态并按需清除挂起接上标记。
      // Already held: update detach timer, clear DISP_ATTACHED (and DISP_ATTACH_WANTED
      // unless attaching immediately), then wake owner if ATTACH_NOW.
      const DetachTimer::HaltResult res = detach_.OnHalted(attach_wanted);
      const uint32_t clear_bits = (res != DetachTimer::HaltResult::ATTACH_NOW)
                                      ? (DISP_ATTACHED | DISP_ATTACH_WANTED)
                                      : DISP_ATTACHED;
      disp_state_.fetch_and(~clear_bits, std::memory_order_acq_rel);
      if (res == DetachTimer::HaltResult::ATTACH_NOW && detach_.MarkAttachDue())
      {
        detach_.WakeAttachDue(in_isr);
      }
      return;
    }
    if ((cur & (DISP_HOLD_PENDING | DISP_HOLDING)) != 0U)
    {
      const uint32_t next = attach_wanted ? ((cur & ~DISP_ATTACHED) | DISP_ATTACH_WANTED)
                                          : (cur & ~(DISP_ATTACHED | DISP_ATTACH_WANTED));
      if (disp_state_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                            std::memory_order_acquire))
      {
        return;
      }
      continue;
    }
    break;
  }
  Connect(false);
  cur = disp_state_.load(std::memory_order_acquire);
  for (;;)
  {
    // 先置 DISP_HOLD_PENDING 并原子清掉 DISP_ATTACHED，消除无保护空窗；等
    // TryCompleteHold() 完成 HoldDetached() 后再推进 DetachTimer。
    // Atomically clear DISP_ATTACHED and set DISP_HOLD_PENDING before inspecting active
    // pre-owner Dispatch count; DetachTimer advances inside TryCompleteHold() once
    // HoldDetached() completes.
    const uint32_t next = (cur & ~(DISP_ATTACHED | DISP_ATTACH_WANTED)) |
                          DISP_HOLD_PENDING | (attach_wanted ? DISP_ATTACH_WANTED : 0U);
    if (disp_state_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                          std::memory_order_acquire))
    {
      break;
    }
  }
  TryCompleteHold(in_isr);
}

void FSDevDevice::StopController(bool in_isr) { HaltController(false, in_isr); }

void FSDevDevice::SetAddress(uint8_t address, AddressStage stage)
{
  // 经典型在状态 IN 完成后写 DADDR（RM0008 §23.4.5）。
  // The classic controller writes DADDR after the status IN completed (RM0008 §23.4.5).
  if (stage == AddressStage::STATUS_COMPLETE)
  {
    WriteDaddr(static_cast<uint16_t>(0x0080U | address));
  }
}

void FSDevDevice::ResetController(bool in_isr) { HaltController(true, in_isr); }

void FSDevDevice::Dispatch()
{
  FSDevDevice* device = self_;
  if (device == nullptr)
  {
    return;
  }
  uint32_t state = device->disp_state_.load(std::memory_order_acquire);
  if ((state & DISP_READY) == 0U)
  {
    return;
  }
  bool claimed_pre_owner = false;
  for (;;)
  {
    if ((state & DISP_DETACH_HELD) != 0U)
    {
      // 时钟已关闭：到点则进 owner 接上；否则不碰寄存器，非共享线屏蔽，无论是否共享均
      // 记下 DISP_SERVICE_MISSED，按 Dekker 双查避免 Start/WakeHeld 丢唤醒。
      // Clock gated: enter owner if attach is due; else mask dedicated lines and record
      // DISP_SERVICE_MISSED on both dedicated and shared lines, using Dekker re-check to
      // avoid missed wakes.
      if (device->detach_.AttachDue())
      {
        device->OnControllerInterrupt();
        return;
      }
      if (!device->shared_irq_)
      {
        device->MaskInterrupt();
      }
      device->disp_state_.fetch_or(DISP_SERVICE_MISSED, std::memory_order_acq_rel);
      const uint32_t after = device->disp_state_.load(std::memory_order_acquire);
      if ((after & DISP_DETACH_HELD) == 0U || device->detach_.AttachDue())
      {
        device->OnControllerInterrupt();
      }
      return;
    }
    if ((state & (DISP_HOLDING | DISP_HOLD_PENDING)) != 0U)
    {
      if ((state & (DISP_HOLDING | DISP_PRE_OWNER)) == 0U && device->detach_.AttachDue())
      {
        device->OnControllerInterrupt();
        return;
      }
      // HoldDetached/DISP_HOLD_PENDING 期间先屏蔽并记 DISP_SERVICE_MISSED 与
      // DISP_DEFER_MASKED，避免高优持久 USB 中断在清 ISTR 前反复重入；再按 Dekker 双查。
      // Mask first across hold-pending/holding windows so a higher-priority persistent
      // IRQ cannot spin before InitController() clears ISTR, then apply a Dekker
      // re-check.
      device->MaskInterrupt();
      const uint32_t mark =
          device->detach_.AttachDue()
              ? (DISP_SERVICE_MISSED | DISP_DEFER_MASKED | DISP_ATTACH_WANTED)
              : (DISP_SERVICE_MISSED | DISP_DEFER_MASKED);
      device->disp_state_.fetch_or(mark, std::memory_order_acq_rel);
      const uint32_t after = device->disp_state_.load(std::memory_order_acquire);
      if ((after & (DISP_HOLDING | DISP_HOLD_PENDING)) == 0U)
      {
        if ((after & DISP_DETACH_HELD) == 0U || device->detach_.AttachDue())
        {
          device->disp_state_.fetch_and(~DISP_DEFER_MASKED, std::memory_order_acq_rel);
          device->OnControllerInterrupt();
          return;
        }
        if ((device->disp_state_.fetch_and(~DISP_DEFER_MASKED,
                                           std::memory_order_acq_rel) &
             DISP_DEFER_MASKED) != 0U &&
            device->shared_irq_)
        {
          device->UnmaskInterrupt();
        }
      }
      return;
    }
    if ((state & DISP_PRE_OWNER) != 0U)
    {
      break;
    }
    if (device->disp_state_.compare_exchange_weak(state, (state + 1U) | DISP_PRE_OWNER,
                                                  std::memory_order_acq_rel,
                                                  std::memory_order_acquire))
    {
      claimed_pre_owner = true;
      break;
    }
  }
  if (!claimed_pre_owner)
  {
    device->OnControllerInterrupt();
    return;
  }
  if (device->ep0_bulk_gate_)
  {
    device->CaptureSetup();
  }
  if (device->ep0_fast_ack_)
  {
    device->FastAckEp0();
  }
  // EnableRxCountSweep：EP0 的入口处理之后扫一遍 OUT 计数。 / EnableRxCountSweep: the
  // OUT counts are swept after the EP0 entry steps.
  device->LatchRxCounts();
  const bool stay_in_window = device->status_window_ && device->HoldStatusWindow();
  const uint32_t prev =
      device->disp_state_.fetch_sub(DISP_PRE_OWNER | 1U, std::memory_order_acq_rel);
  if ((prev & DISP_HOLD_PENDING) != 0U)
  {
    if ((prev & DISP_ACTIVE_MASK) == 1U)
    {
      device->TryCompleteHold(true);
    }
    return;
  }
  if (stay_in_window && (prev & (DISP_SERVICE_MISSED | DISP_DEFER_MASKED)) == 0U)
  {
    return;
  }
  if ((prev & (DISP_SERVICE_MISSED | DISP_DEFER_MASKED)) != 0U)
  {
    device->disp_state_.fetch_and(~(DISP_SERVICE_MISSED | DISP_DEFER_MASKED),
                                  std::memory_order_acq_rel);
  }
  device->OnControllerInterrupt();
  if (device->ep0_late_status_)
  {
    uint32_t post = device->disp_state_.load(std::memory_order_acquire);
    for (;;)
    {
      if ((post & (DISP_DETACH_HELD | DISP_HOLDING | DISP_HOLD_PENDING |
                   DISP_PRE_OWNER)) != 0U ||
          (post & DISP_READY) == 0U)
      {
        return;
      }
      if (device->disp_state_.compare_exchange_weak(
              post, post + 1U, std::memory_order_acq_rel, std::memory_order_acquire))
      {
        break;
      }
    }
    device->ReleaseEp0Status();
    const uint32_t post_prev =
        device->disp_state_.fetch_sub(1U, std::memory_order_acq_rel);
    if ((post_prev & DISP_ACTIVE_MASK) == 1U && (post_prev & DISP_HOLD_PENDING) != 0U)
    {
      device->TryCompleteHold(true);
    }
  }
}

void FSDevDevice::ReleaseEp0Status()
{
  FSDevEndpointCore* out = out_[0];
  const FSDevEndpointCore* in = in_[0];
  if (!out->status_held_)
  {
    return;
  }
  // EP0 IN 上还有包在途（数据阶段没结束）：继续留住。
  // A packet is still in flight on EP0 IN (the data stage is not over): keep holding.
  if (in->busy_)
  {
    return;
  }
  // 留住之后请求已被停掉（新的 SETUP、总线复位、Stop）：没有东西要放行。
  // The request was stopped after it was held (a new SETUP, a bus reset, Stop): nothing
  // is left to release.
  if (!out->busy_)
  {
    out->status_held_ = false;
    return;
  }
  // 有未处理的 SETUP 时 SetStat 写回 NAK，算已放行，由随后的 SETUP 处理结束请求。VALID
  // 没写进（包括总线复位的 SE0 期间）时继续留住，下一次中断再写。
  // With an unhandled SETUP SetStat writes NAK back; that counts as released, and the
  // SETUP handling that follows ends the request. If VALID does not take (the SE0 of a
  // bus reset included) the hold stays and the next interrupt writes again.
  const bool armed = out->Arm();
  out->status_held_ = !armed;
  if (armed)
  {
    status_window_ = true;
    window_sofs_ = 0U;
  }
}

bool FSDevDevice::HoldStatusWindow()
{
  // 状态包已被快速确认收下，或入口已捕获 SETUP：等待结束。 / The fast
  // acknowledgement took the status packet, or a SETUP was captured at entry: the
  // wait is over.
  if (ep0_shadow_pending_ || setup_shadow_pending_)
  {
    status_window_ = false;
    return false;
  }
  // 有界：每个端点方向至多一个完成（之后硬件回 NAK），外加帧起始。
  // Bounded: at most one completion per endpoint and direction (the hardware answers
  // NAK afterwards), plus the starts of frame.
  for (unsigned i = 0U; i < 2U * MAX_EPS + STATUS_WINDOW_SOFS; ++i)
  {
    const uint16_t istr = ReadIstr();
    if ((istr & (FSDEV_ISTR_RESET | FSDEV_ISTR_SUSP | FSDEV_ISTR_WKUP)) != 0U)
    {
      status_window_ = false;
      return false;
    }
    if ((istr & FSDEV_ISTR_SOF) != 0U)
    {
      ClearIstr(FSDEV_ISTR_SOF);
      sof_latched_ = true;
      if (++window_sofs_ >= STATUS_WINDOW_SOFS)
      {
        status_window_ = false;
        return false;
      }
      continue;
    }
    if ((istr & FSDEV_ISTR_CTR) == 0U)
    {
      return true;
    }
    const uint8_t num = static_cast<uint8_t>(istr & FSDEV_ISTR_EP_ID);
    if (num >= MAX_EPS)
    {
      status_window_ = false;
      return false;
    }
    if (num == 0U)
    {
      // EP0 上有事件：SETUP，或快速确认之后才到的包（再确认一次，不让它等 owner）。
      // An event on EP0: a SETUP, or a packet that arrived after the fast
      // acknowledgement (acknowledged once more so that it does not wait for the owner).
      if (ep0_bulk_gate_)
      {
        CaptureSetup();
      }
      if (ep0_fast_ack_)
      {
        FastAckEp0();
      }
      status_window_ = false;
      return false;
    }
    // 等时端点没有 NAK，双缓冲只容得下一帧的延迟：结束等待，owner 进来处理。
    // An isochronous endpoint has no NAK and its double buffer tolerates one frame of
    // delay only: the wait ends and the owner comes in.
    if (num < MAX_EPS && ((in_[num] != nullptr && in_[num]->iso_) ||
                          (out_[num] != nullptr && out_[num]->iso_)))
    {
      status_window_ = false;
      return false;
    }
    // 其他端点的完成：清 CTR、记下。硬件已把这个方向置 NAK，PMA 里的数据留着。
    // A completion of another endpoint: clear its CTR and latch it. The hardware has set
    // this direction to NAK and the data in the PMA stay.
    const uint32_t epr = ReadEp(num);
    // OUT 的计数在清 IN/OUT 完成前锁存，并在清 CTR_RX 时保住供 ServiceLatched 读取。
    // Latch OUT count before clearing IN/OUT completions, and keep it valid across
    // ClearCtrRx for ServiceLatched.
    LatchRxCount(num, epr);
    if ((epr & FSDEV_EP_CTR_TX) != 0U)
    {
      ClearCtrTx(num);
      latched_ = static_cast<uint16_t>(latched_ | (0x0100U << num));
    }
    if ((epr & FSDEV_EP_CTR_RX) != 0U)
    {
      ClearCtrRx(num, true);
      latched_ = static_cast<uint16_t>(latched_ | (0x0001U << num));
    }
  }
  return true;
}

void FSDevDevice::ServiceLatched(bool in_isr)
{
  for (uint8_t num = 1U; num < MAX_EPS; ++num)
  {
    const uint16_t tx_bit = static_cast<uint16_t>(0x0100U << num);
    if ((latched_ & tx_bit) != 0U)
    {
      latched_ = static_cast<uint16_t>(latched_ & ~tx_bit);
      HandleCtrTx(in_isr, num);
    }
    const uint16_t rx_bit = static_cast<uint16_t>(0x0001U << num);
    if ((latched_ & rx_bit) != 0U)
    {
      latched_ = static_cast<uint16_t>(latched_ & ~rx_bit);
      HandleCtrRx(in_isr, num);
    }
  }
}

void FSDevDevice::FastAckEp0()
{
  if (ep0_shadow_pending_)
  {
    return;
  }
  const uint32_t epr = ReadEp(0U);
  if ((epr & FSDEV_EP_CTR_RX) == 0U || (epr & FSDEV_EP_SETUP) != 0U)
  {
    return;
  }
  // 先读 PMA 再清 CTR_RX：清掉之后硬件就可以把下一个 SETUP 写进同一块接收区。
  // Read the PMA before clearing CTR_RX: once it is clear the hardware may write the
  // next SETUP into the same receive area.
  const uint16_t count = GetRxCount(0U);
  const size_t take = LibXR::min(size_t{count}, sizeof(ep0_shadow_));
  if (take != 0U)
  {
    PmaRead(ep0_shadow_, out_[0]->pma_addr_, take);
  }
  ep0_shadow_count_ = count;
  ep0_shadow_pending_ = true;
  ClearCtrRx(0U);
}

void FSDevDevice::CaptureSetup()
{
  if (setup_shadow_pending_)
  {
    return;
  }
  const uint32_t epr = ReadEp(0U);
  if (!SetupPending(epr))
  {
    return;
  }
  // 先读 PMA 再清 CTR_RX，同一次写把类型按控制传输的方向写好（见 ClearCtrRx）。
  // The PMA is read before CTR_RX is cleared; the same write types EP0 for the direction
  // of the control transfer (see ClearCtrRx).
  PmaRead(setup_shadow_, out_[0]->pma_addr_, sizeof(setup_shadow_));
  const bool has_data = (setup_shadow_[6] | setup_shadow_[7]) != 0U;
  ep0_out_data_ = has_data && (setup_shadow_[0] & 0x80U) == 0U;
  setup_shadow_pending_ = true;
  ClearCtrRx(0U);
  // 再读一遍：控制器边收边写 PMA，正在收的数据包（之后可能被 NAK）会在两次读之间改写
  // SETUP 的字节，COUNT 却要等包收完才变。 / Read again: the controller writes the PMA
  // while it receives, so a data packet on the wire (possibly NAKed later) changes the
  // SETUP's bytes between the two reads, while COUNT changes only once the packet is in.
  uint8_t again[sizeof(setup_shadow_)];
  PmaRead(again, out_[0]->pma_addr_, sizeof(again));
  if (GetRxCount(0U) != sizeof(setup_shadow_) ||
      std::memcmp(again, setup_shadow_, sizeof(again)) != 0)
  {
    // COUNT 不是 8：类型为 CONTROL 时控制器照收数据包，一个数据包在 SETUP 读走之前覆盖
    // 了它（读到的是数据），或在读 SETUP 与清 CTR_RX 之间到达、它的 CTR_RX 被这次清掉
    // （主机以为送到，设备没有它）。两种情形都不交付 SETUP，主机的这次控制传输以超时
    // 结束，而不是把数据当 SETUP、或把少了第一包的数据当完整的。类型写回 CONTROL，等
    // 主机的下一个 SETUP。
    // COUNT is not 8: typed CONTROL the controller takes data packets, and a data packet
    // either overwrote the SETUP before it was read (what was read is data) or came
    // between reading the SETUP and clearing CTR_RX, whose clear wiped its CTR_RX (the
    // host believes it delivered, the device does not have it). Either way the SETUP is
    // not handed over and the host's control transfer ends with a timeout, rather than
    // data taken for a SETUP or data without its first packet taken as complete. EP0 is
    // typed CONTROL again for the host's next SETUP.
    setup_shadow_pending_ = false;
    ep0_out_data_ = false;
    ClearCtrRx(0U);
  }
}

void FSDevDevice::ServiceSetupShadow(bool in_isr)
{
  // 与 HandleEp 的 SETUP 分支相同：同时锁存的 EP0 IN 完成先交付，控制端点上未结束的停止
  // 在交付 SETUP 之前结束。
  // As in the SETUP branch of HandleEp: an EP0 IN completion latched as well is handed
  // over first, and pending stops on the control endpoint end before the SETUP is.
  if ((ReadEp(0U) & FSDEV_EP_CTR_TX) != 0U)
  {
    HandleCtrTx(in_isr, 0U);
  }
  SetupPacket setup;
  std::memcpy(&setup, setup_shadow_, sizeof(setup));
  setup_shadow_pending_ = false;
  in_[0]->AdvanceStop(in_isr, 0U, true);
  out_[0]->AdvanceStop(in_isr, 0U, true);
  OnSetup(in_isr, setup);
}

void FSDevDevice::ServiceEp0Shadow(bool in_isr)
{
  // 这个包之前完成的 EP0 IN 先交付（它的 CTR_TX 还锁存着）。
  // An EP0 IN that completed before this packet is delivered first (its CTR_TX is still
  // latched).
  if ((ReadEp(0U) & FSDEV_EP_CTR_TX) != 0U)
  {
    HandleCtrTx(in_isr, 0U);
  }
  const size_t bytes = LibXR::min(size_t{ep0_shadow_count_}, sizeof(ep0_shadow_));
  uint8_t packet[sizeof(ep0_shadow_)];
  if (bytes != 0U)
  {
    std::memcpy(packet, ep0_shadow_, bytes);
  }
  ep0_shadow_pending_ = false;
  out_[0]->OnShadowPacket(in_isr, packet, bytes);
}

void FSDevDevice::ClearCtrTx(uint8_t num)
{
  const uint32_t self = FSDEV_EP_CTR_TX | ep_err_tx_;
  const uint32_t other = FSDEV_EP_CTR_RX | ep_err_rx_;
  const uint32_t cur = ReadEp(num);
  WriteEp(num, (cur & ep_keep_mask_ & ~self) | other);
}

void FSDevDevice::ClearCtrRx(uint8_t num, bool keep_rx_count)
{
  const uint32_t self = FSDEV_EP_CTR_RX | ep_err_rx_;
  const uint32_t other = FSDEV_EP_CTR_TX | ep_err_tx_;
  const uint32_t cur = ReadEp(num);
  uint32_t keep = cur & ep_keep_mask_ & ~self;
  // BULK 闸：控制写期间 EP0 OUT 的 CTR_RX 在写 BULK 的同一次写里清（SETUP 的和每个数据
  // 包的），清掉之后硬件按 STAT_RX 回 NAK，直到装填把类型写回 CONTROL。别的 EP0 包（例如
  // 控制读的状态包，它可能在写 BULK 之前就被收下、不经装填）清的同时写回 CONTROL：传输
  // 到此结束，接下来是 SETUP。
  // BULK gate: during a control write the CTR_RX of EP0 OUT is cleared in the same write
  // that types it BULK (the SETUP's and each data packet's), so the hardware answers NAK
  // by STAT_RX from then on until an arm types it CONTROL again. Any other EP0 packet
  // (the status packet of a control read, say, which may be taken before BULK is
  // written and without an arm) is cleared in a write that types EP0 CONTROL again: the
  // transfer ends there and a SETUP comes next.
  if (num == 0U && ep0_bulk_gate_)
  {
    keep = WithType(keep, ep0_out_data_ ? Endpoint::Type::BULK : Endpoint::Type::CONTROL);
  }
  WriteEp(num, keep | other, keep_rx_count);
}

void FSDevDevice::ServiceHardware(bool in_isr)
{
  defer_unmask_ = false;
  const uint32_t cur = disp_state_.load(std::memory_order_acquire);
  if ((cur & (DISP_PRE_OWNER | DISP_HOLDING | DISP_HOLD_PENDING)) != 0U)
  {
    const uint32_t mark =
        ((cur & (DISP_HOLDING | DISP_HOLD_PENDING)) != 0U && detach_.AttachDue())
            ? (DISP_SERVICE_MISSED | DISP_DEFER_MASKED | DISP_ATTACH_WANTED)
            : (DISP_SERVICE_MISSED | DISP_DEFER_MASKED);
    disp_state_.fetch_or(mark, std::memory_order_acq_rel);
    const uint32_t after = disp_state_.load(std::memory_order_acquire);
    if ((after & (DISP_PRE_OWNER | DISP_HOLDING | DISP_HOLD_PENDING)) != 0U)
    {
      defer_unmask_ = true;
      return;
    }
    disp_state_.fetch_and(~DISP_DEFER_MASKED, std::memory_order_acq_rel);
    if ((after & DISP_DETACH_HELD) != 0U && !detach_.AttachDue())
    {
      defer_unmask_ = !shared_irq_;
      return;
    }
  }
  if (detach_.BeginAttach())
  {
    AttachAgain(true);
    detach_.EndAttach();
  }
  if (IsHardwareHeld())
  {
    return;
  }
  // 噪声位按进入时的快照清：掩码里混进有处理分支的标志时，快照之后锁存的那次事件会被
  // 直接清掉。
  // The noise flags are cleared from the snapshot taken on entry: a handled flag inside
  // the mask would wipe an event latched after the snapshot.
  static_assert((FSDEV_ISTR_NOISE & (FSDEV_ISTR_CTR | FSDEV_ISTR_RESET | FSDEV_ISTR_SOF |
                                     FSDEV_ISTR_SUSP | FSDEV_ISTR_WKUP)) == 0U,
                "ISTR_NOISE overlaps an interrupt flag that has a handler");
  const uint16_t istr = ReadIstr();
  if ((istr & FSDEV_ISTR_RESET) != 0U)
  {
    // 复位时硬件已清地址和全部 EPnR（RM0008 p.640），之前锁存的 CTR 随之消失；设备核心
    // 在 OnBusReset 里关闭各端点（StopHardware 不等待）并重新配置 EP0。
    // The reset has cleared the address and every EPnR (RM0008 p.640) with any CTR
    // latched before it; in OnBusReset the device core closes the endpoints
    // (StopHardware does not wait) and configures EP0 again.
    ClearIstr(FSDEV_ISTR_RESET);
    WriteDaddr(0x0080U);
    WriteCntr(static_cast<uint16_t>(ReadCntr() | FSDEV_CNTR_SOFM));
    suspended_ = false;
    // 复位之前收下的 EP0 包作废。 / An EP0 packet taken before the reset is void.
    ep0_shadow_pending_ = false;
    setup_shadow_pending_ = false;
    ep0_out_data_ = false;
    rx_counts_valid_ = 0U;
    latched_ = 0U;
    // 未结束的停止在报告复位之前结束。 / Pending stops end before the reset is
    // reported.
    AdvanceStops(in_isr, true);
    OnBusReset(in_isr, Speed::FULL);
  }
  if (latched_ != 0U)
  {
    // 等状态包期间记下的完成早于结束状态窗的影子包或新 SETUP，先处理。总线复位之后
    // latched_ 已清零，不会再走到这里。
    // Completions latched while the status packet was awaited precede any shadow packet
    // or SETUP that ends the wait and are handled first. After a bus reset latched_ is
    // already cleared.
    ServiceLatched(in_isr);
  }
  if (ep0_shadow_pending_)
  {
    // 快速确认收下的 EP0 包早于现在还锁存着的 SETUP，先处理。
    // The EP0 packet the fast acknowledgement took precedes any SETUP still latched
    // and is handled first.
    ServiceEp0Shadow(in_isr);
  }
  if (setup_shadow_pending_)
  {
    // 入口读走的 SETUP（BULK 闸）。 / The SETUP read at the entry (BULK gate).
    ServiceSetupShadow(in_isr);
  }
  if ((istr & FSDEV_ISTR_CTR) != 0U)
  {
    HandleCtr(in_isr);
  }
  AdvanceStops(in_isr, false);
  if ((istr & FSDEV_ISTR_SOF) != 0U || sof_latched_)
  {
    // 等状态包期间清掉的帧起始在这里报告一次。 / Starts of frame cleared while the
    // status packet was awaited are reported once here.
    sof_latched_ = false;
    if ((istr & FSDEV_ISTR_SOF) != 0U)
    {
      ClearIstr(FSDEV_ISTR_SOF);
    }
    OnStartOfFrame(in_isr, static_cast<uint16_t>(ReadRegister(FSDEV_REG_FNR) & 0x07FFU));
  }
  if ((istr & FSDEV_ISTR_SUSP) != 0U)
  {
    // 先进挂起再清标志，最后接时钟门控（DRD 要求的顺序）；经典型 SuspendClocked 为空。
    // Enter suspend, clear the flag, then gate the clocks (the order DRD requires);
    // SuspendClocked is empty on classic.
    WriteCntr(static_cast<uint16_t>(ReadCntr() & ~FSDEV_CNTR_SOFM));
    SuspendRegs();
    ClearIstr(FSDEV_ISTR_SUSP);
    SuspendClocked();
    // 总线已空闲 3 ms：线上没有事务，未结束的停止就此结束；SOF 中断已关，之后的停止
    // 当场完成。
    // The bus has been idle for 3 ms: no transaction is on the wire and pending stops
    // end here; the SOF interrupt is off, and later stops complete at once.
    suspended_ = true;
    noise_wakeups_ = 0U;
    AdvanceStops(in_isr, true);
    OnSuspend(in_isr);
  }
  if ((istr & FSDEV_ISTR_WKUP) != 0U)
  {
    ResumeRegs();
    // 手册的恢复步骤（RM0365 p.1024，表 176）：清 FSUSP 之后看 FNR 的 RXDP、RXDM。恢复
    // 信号是 "01"，复位是 "00"；RXDP 为 1（空闲电平 "10" 或不允许的 "11"）是线上的噪声，
    // 回到挂起。STM32F302 实测：主机还有批量请求在途时挂起端口，35-62% 的挂起之后
    // 60 us 来一次线路为 "10" 的唤醒，真正的恢复在约 124 ms 之后。
    // 中断来得比恢复信号（至少 20 ms）还晚时，读到的已是恢复之后的空闲电平，这之后总线
    // 上的每个包都会再触发一次唤醒：一次挂起里第 MAX_NOISE_WAKEUPS + 1 次这样的唤醒按
    // 真的恢复处理，设备不会停在挂起里。
    // The manual's resume procedure (RM0365 p.1024, table 176): after clearing FSUSP,
    // look at RXDP and RXDM of FNR. Resume signalling is "01" and a reset "00"; RXDP at
    // 1 (the idle level "10" or the illegal "11") is noise on the line and goes back to
    // suspend. Measured on an STM32F302: when a port is suspended with bulk requests in
    // flight, 35-62 % of the suspends are followed 60 us later by a wake-up with the
    // line at "10", and the real resume comes about 124 ms later.
    // If the interrupt comes later than the resume signalling lasts (at least 20 ms),
    // what is read is already the idle level after it, and every packet on the bus then
    // raises another wake-up: the (MAX_NOISE_WAKEUPS + 1)-th such wake-up of one suspend
    // is handled as a real resume, so the device cannot stay in suspend.
    if (suspended_ && noise_wakeups_ < MAX_NOISE_WAKEUPS &&
        (ReadRegister(FSDEV_REG_FNR) & FSDEV_FNR_RXDP) != 0U)
    {
      ++noise_wakeups_;
      SuspendRegs();
      ClearIstr(FSDEV_ISTR_WKUP);
      SuspendClocked();
    }
    else
    {
      WriteCntr(static_cast<uint16_t>(ReadCntr() | FSDEV_CNTR_SOFM));
      ClearIstr(FSDEV_ISTR_WKUP);
      suspended_ = false;
      OnResume(in_isr);
    }
  }
  if ((istr & FSDEV_ISTR_NOISE) != 0U)
  {
    ClearIstr(FSDEV_ISTR_NOISE);
  }
}

void FSDevDevice::AdvanceStops(bool in_isr, bool force)
{
  if (pending_stops_ == 0U)
  {
    return;
  }
  const uint16_t frame = FrameNumber();
  for (FSDevEndpointCore* const* table : {in_, out_})
  {
    for (uint8_t i = 0U; i < MAX_EPS; ++i)
    {
      if (table[i] != nullptr)
      {
        table[i]->AdvanceStop(in_isr, frame, force);
      }
    }
  }
}

void FSDevDevice::HandleCtr(bool in_isr)
{
  // ISTR.CTR 只读，是各端点 CTR 的或（RM0008 p.640）；每轮按 EP_ID 处理一个端点。剩余
  // 的事件在开线后由仍为高的 ISTR.CTR 再次触发中断。
  // ISTR.CTR is read-only and the OR of the endpoints' CTRs (RM0008 p.640); each pass
  // handles the endpoint EP_ID names. Remaining events raise the interrupt again after
  // the unmask, since ISTR.CTR stays high.
  for (unsigned pass = 0U; pass < 8U; ++pass)
  {
    // EnableRxCountSweep：每轮先扫一遍，EP_ID 只给出一个端点。 / EnableRxCountSweep: a
    // sweep in every pass, since EP_ID names one endpoint only.
    LatchRxCounts();
    const uint16_t istr = ReadIstr();
    if ((istr & FSDEV_ISTR_CTR) == 0U)
    {
      return;
    }
    HandleEp(in_isr, static_cast<uint8_t>(istr & FSDEV_ISTR_EP_ID));
  }
}

void FSDevDevice::LatchRxCounts()
{
  if (!rx_count_sweep_)
  {
    return;
  }
  for (uint8_t num = 1U; num < MAX_EPS; ++num)
  {
    if (out_[num] != nullptr && !out_[num]->iso_)
    {
      LatchRxCount(num, ReadEp(num));
    }
  }
}

void FSDevDevice::LatchRxCount(uint8_t num, uint32_t epr)
{
  const uint16_t bit = static_cast<uint16_t>(1U << num);
  if (!rx_count_latch_ || num == 0U || (epr & FSDEV_EP_CTR_RX) == 0U ||
      (rx_counts_valid_ & bit) != 0U || out_[num] == nullptr || out_[num]->iso_)
  {
    return;
  }
  rx_counts_[num] = GetRxCount(num);
  rx_counts_valid_ = static_cast<uint16_t>(rx_counts_valid_ | bit);
}

uint16_t FSDevDevice::TakeRxCount(uint8_t num)
{
  const uint16_t bit = static_cast<uint16_t>(1U << num);
  if ((rx_counts_valid_ & bit) != 0U)
  {
    rx_counts_valid_ = static_cast<uint16_t>(rx_counts_valid_ & ~bit);
    return rx_counts_[num];
  }
  return GetRxCount(num);
}

void FSDevDevice::HandleCtrTx(bool in_isr, uint8_t num)
{
  FSDevEndpointCore* in = num < MAX_EPS ? in_[num] : nullptr;
  if (in != nullptr && in->iso_)
  {
    ops_.iso_on_packet(*in, in_isr);
  }
  else if (in != nullptr && in->stopping_ && !in->stop_failed_)
  {
    // 被停请求的事务完成了：停止结束。 / The stopped request's transaction completed:
    // the stop ends.
    in->AdvanceStop(in_isr, 0U, true);
  }
  else if (in != nullptr && in->busy_)
  {
    in->OnPacket(in_isr);
  }
  else
  {
    ClearCtrTx(num);
  }
}

void FSDevDevice::HandleEp(bool in_isr, uint8_t num)
{
  // 一次读取，先 TX 后 RX：同一次读到的 EP0 IN 完成先于 SETUP 交付。SETUP 之后硬件
  // 已把 STAT_TX 置 NAK（RM0008 p.630），读取之后不会再有属于旧传输的 IN 完成。
  // One read, TX before RX: an EP0 IN completion read together with a SETUP is
  // delivered first. After a SETUP the hardware has set STAT_TX to NAK (RM0008 p.630),
  // so no IN completion of the old transfer can follow the read.
  const uint32_t epr = ReadEp(num);
  // OUT 的计数在 IN 完成的处理之前锁存（EnableRxCountLatch）。 / The OUT count is
  // latched before the IN completion is handled (EnableRxCountLatch).
  LatchRxCount(num, epr);
  if ((epr & FSDEV_EP_CTR_TX) != 0U)
  {
    HandleCtrTx(in_isr, num);
  }
  if ((epr & FSDEV_EP_CTR_RX) == 0U)
  {
    return;
  }
  if (num == 0U && (epr & FSDEV_EP_SETUP) != 0U)
  {
    // 先读 8 字节再清 CTR_RX：CTR_RX 置位期间硬件不收新 SETUP。
    // Read the 8 bytes before clearing CTR_RX: no new SETUP is taken while it is set.
    uint8_t raw[8];
    PmaRead(raw, out_[0]->pma_addr_, sizeof(raw));
    // 方向是 bmRequestType 的位 7，wLength 在字节 6、7。 / The direction is bit 7 of
    // bmRequestType, wLength sits in bytes 6 and 7.
    const bool has_data = (raw[6] | raw[7]) != 0U;
    ep0_out_data_ = has_data && (raw[0] & 0x80U) == 0U;
    ClearCtrRx(0U);
    SetupPacket setup;
    std::memcpy(&setup, raw, sizeof(setup));
    // SETUP 已把 EP0 两方向置 NAK：控制端点上未结束的停止在交付 SETUP 之前结束。
    // The SETUP has set both EP0 directions to NAK: pending stops on the control
    // endpoint end before the SETUP is handed over.
    in_[0]->AdvanceStop(in_isr, 0U, true);
    out_[0]->AdvanceStop(in_isr, 0U, true);
    OnSetup(in_isr, setup);
    return;
  }
  HandleCtrRx(in_isr, num);
}

void FSDevDevice::HandleCtrRx(bool in_isr, uint8_t num)
{
  FSDevEndpointCore* out = num < MAX_EPS ? out_[num] : nullptr;
  if (out != nullptr && out->iso_)
  {
    ops_.iso_on_packet(*out, in_isr);
  }
  else if (out != nullptr && out->stopping_ && !out->stop_failed_)
  {
    out->AdvanceStop(in_isr, 0U, true);
  }
  else if (out != nullptr && out->busy_)
  {
    out->OnPacket(in_isr);
  }
  else if (num == 0U && ep0_early_out_)
  {
    // 早到的包：接收请求要到 owner 这一轮稍后才启动。留着不清：请求启动时把它算作
    // 第一包；一直没有请求时，下一次中断入口的快速确认把它拷走，随后被丢弃。EP_ID 这一
    // 轮会一直指着 EP0，其余端点的完成由仍为高的 ISTR.CTR 触发的下一次中断处理。
    // An early packet: the receive request starts only later in this owner pass. It
    // stays latched: the request counts it as its first packet when it starts; if none
    // starts, the fast acknowledgement at the next interrupt entry copies it out and it
    // is dropped then. EP_ID keeps naming EP0 for the rest of this pass; the other
    // endpoints' completions are handled in the next interrupt, which ISTR.CTR, still
    // high, raises.
  }
  else
  {
    // 没有请求时到达的包，读掉丢弃。 / A packet with no request is dropped.
    ClearCtrRx(num);
  }
}

// ---------------------------------------------------------------------------
// 经典型寄存器、BTABLE 与 PMA / Classic registers, BTABLE and PMA
// ---------------------------------------------------------------------------

uint32_t FSDevDevice::ReadRegister(uint32_t offset)
{
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return *reinterpret_cast<volatile uint16_t*>(memory_map_.registers + offset);
}

void FSDevDevice::WriteRegister(uint32_t offset, uint32_t value)
{
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  *reinterpret_cast<volatile uint16_t*>(memory_map_.registers + offset) =
      static_cast<uint16_t>(value);
}

volatile uint16_t* FSDevDevice::BtField(uint8_t num, unsigned field) const
{
  // BTABLE = 0：字段 m 是第 8n+2m 字节处的 16 位字，地址再乘 word_stride。
  // BTABLE = 0: field m is the 16-bit word at byte 8n+2m, times word_stride.
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  return reinterpret_cast<volatile uint16_t*>(
      memory_map_.packet_memory +
      (static_cast<uintptr_t>(num) * 8U + 2U * field) * memory_map_.word_stride);
}

void FSDevDevice::SetTxBuf(uint8_t num, uint16_t addr)
{
  *BtField(num, 0U) = static_cast<uint16_t>(addr & 0xFFFEU);
}

void FSDevDevice::SetTxCount(uint8_t num, uint16_t bytes) { *BtField(num, 1U) = bytes; }

void FSDevDevice::SetRxBuf(uint8_t num, uint16_t addr)
{
  *BtField(num, 2U) = static_cast<uint16_t>(addr & 0xFFFEU);
}

void FSDevDevice::SetRxCountEncoded(uint8_t num, uint16_t mps)
{
  *BtField(num, 3U) = EncodeRxSize(mps);
}

uint16_t FSDevDevice::GetRxCount(uint8_t num)
{
  return static_cast<uint16_t>(*BtField(num, 3U) & 0x03FFU);
}

void FSDevDevice::SetIsoTxCount(uint8_t num, uint8_t buffer, uint16_t bytes)
{
  // COUNTn_TX_1 的位 15..10 不用，写 0（RM0008 p.649）。 / Bits 15..10 of COUNTn_TX_1
  // are unused and written 0 (RM0008 p.649).
  *BtField(num, IsoCountField(buffer)) = static_cast<uint16_t>(bytes & 0x03FFU);
}

void FSDevDevice::SetIsoRxSize(uint8_t num, uint8_t buffer, uint16_t mps)
{
  *BtField(num, IsoCountField(buffer)) = EncodeRxSize(mps);
}

uint16_t FSDevDevice::GetIsoRxCount(uint8_t num, uint8_t buffer)
{
  return static_cast<uint16_t>(*BtField(num, IsoCountField(buffer)) & 0x03FFU);
}

void FSDevDevice::PmaWrite(uint16_t addr, const uint8_t* src, size_t len)
{
  const size_t stride = memory_map_.word_stride;
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  volatile uint16_t* p = reinterpret_cast<volatile uint16_t*>(
      memory_map_.packet_memory + static_cast<uintptr_t>(addr) * stride);
  for (size_t i = 0U; i < len; i += 2U)
  {
    uint16_t word = src[i];
    if (i + 1U < len)
    {
      word |= static_cast<uint16_t>(src[i + 1U]) << 8U;
    }
    *p = word;
    p += stride;
  }
}

void FSDevDevice::PmaRead(uint8_t* dst, uint16_t addr, size_t len)
{
  const size_t stride = memory_map_.word_stride;
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  const volatile uint16_t* p = reinterpret_cast<const volatile uint16_t*>(
      memory_map_.packet_memory + static_cast<uintptr_t>(addr) * stride);
  for (size_t i = 0U; i < len; i += 2U)
  {
    const uint16_t word = *p;
    p += stride;
    dst[i] = static_cast<uint8_t>(word & 0xFFU);
    if (i + 1U < len)
    {
      dst[i + 1U] = static_cast<uint8_t>(word >> 8U);
    }
  }
}

void FSDevDevice::InitRegs()
{
  WriteCntr(FSDEV_CNTR_FRES);  // 强制复位，顺带清 PDWN / Force reset, clears PDWN too
  WriteCntr(0U);
  // 直接写 0 清全部标志；ClearIstr(0) 写的是全 1（保持）。
  // Write 0 to clear every flag; ClearIstr(0) writes all ones (keep).
  WriteRegister(FSDEV_REG_ISTR, 0U);
  WriteRegister(FSDEV_REG_BTABLE, 0U);
}

void FSDevDevice::SuspendRegs()
{
  WriteCntr(static_cast<uint16_t>(ReadCntr() | FSDEV_CNTR_FSUSP));
}

void FSDevDevice::SuspendClocked() {}

void FSDevDevice::ResumeRegs()
{
  WriteCntr(static_cast<uint16_t>(ReadCntr() & ~(FSDEV_CNTR_LPMODE | FSDEV_CNTR_FSUSP)));
}

}  // namespace LibXR::USB
