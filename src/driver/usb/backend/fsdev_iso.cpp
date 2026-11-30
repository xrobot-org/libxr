#include "fsdev.hpp"
#include "timebase.hpp"

namespace LibXR::USB
{

namespace
{

constexpr uint32_t FSDEV_EP_TYPE_ISO = 0x0400U;

FSDevEndpointCore* CreateIsoEndpoint(FSDevDevice& device, Endpoint::EPNumber number,
                                     Endpoint::Direction direction, RawData buffer,
                                     uint16_t pma_addr, size_t pma_size,
                                     uint8_t slot_count)
{
  auto* ep = new FSDevIsoEndpoint(device, number, direction, buffer, pma_addr, pma_size,
                                  slot_count);
  return &ep->Core();
}

}  // namespace

FSDevIsoEndpoint::FSDevIsoEndpoint(FSDevDevice& device, EPNumber number,
                                   Direction direction, RawData buffer, uint16_t pma_addr,
                                   size_t pma_size, uint8_t slot_count)
    : PipelinedEndpoint(number, direction, buffer, slot_count),
      hw_(*this, device, pma_addr, pma_size)
{
  ASSERT(direction == Direction::IN || direction == Direction::OUT);
  ASSERT(EPNumberToInt8(number) < FSDevPool::MAX_EPS);
}

void FSDevIsoEndpoint::CompleteFromCore(FSDevEndpointCore& core, bool in_isr,
                                        size_t actual, ErrorCode result)
{
  static_cast<FSDevIsoEndpoint&>(core.ep_).OnHardwareComplete(in_isr, actual, result);
}

void FSDevIsoEndpoint::HaltIsoFromCore(FSDevEndpointCore& core)
{
  auto& ep = static_cast<FSDevIsoEndpoint&>(core.ep_);
  ep.iso_head_ = 0U;
  ep.iso_count_ = 0U;
}

void FSDevIsoEndpoint::IsoOnPacketFromCore(FSDevEndpointCore& core, bool in_isr)
{
  static_cast<FSDevIsoEndpoint&>(core.ep_).IsoOnPacket(in_isr);
}

Endpoint::HwLimits FSDevIsoEndpoint::HardwareLimits(Direction direction, Type type) const
{
  HwLimits limits;
  if (type != Type::ISOCHRONOUS)
  {
    limits.max_packet_size = hw_.NonIsoPacketLimit(direction, type);
    limits.direct_memory = false;
    return limits;
  }
  size_t size = hw_.NonIsoPacketLimit(direction, Type::BULK);
  // 缓冲 1 借同号另一方向的 PMA，两块必须一样大；不一样（或没有）时包长上限报 0，
  // Configure 和写描述符都当场拒绝。一个请求一包，一块缓冲一个请求。
  // Buffer 1 borrows the PMA of the other direction of the number and both must be the
  // same size; otherwise (or without one) a packet limit of 0 makes Configure and the
  // descriptor writing refuse at once. One packet per request, one request per buffer.
  const FSDevEndpointCore* other = hw_.Partner();
  if (other == nullptr || other->pma_size_ != hw_.pma_size_)
  {
    size = 0U;
  }
  limits.max_packet_size = size;
  limits.max_packets = 1U;
  limits.max_bytes = limits.max_packet_size;
  limits.max_requests = ISO_REQUESTS;
  // CPU 在槽和 PMA 之间拷贝，硬件不访问槽。
  // The CPU copies between the slot and the PMA; the hardware never accesses the slot.
  limits.direct_memory = false;
  return limits;
}

ErrorCode FSDevIsoEndpoint::CheckHardware(const Config& cfg) const
{
  return hw_.CheckHardwareBase(cfg);
}

void FSDevIsoEndpoint::ConfigureHardware(const Config& cfg)
{
  if (cfg.type != Type::ISOCHRONOUS)
  {
    if (hw_.iso_ && !hw_.device_.detach_held_)
    {
      IsoWriteStat(hw_.IsIn() ? FSDEV_STAT_TX_DIS : FSDEV_STAT_RX_DIS);
      hw_.iso_ = false;
      iso_head_ = 0U;
      iso_count_ = 0U;
    }
    hw_.ConfigureHardwareNonIso(cfg);
    return;
  }
  hw_.max_packet_size_ = cfg.max_packet_size;
  hw_.hw_type_ = cfg.type;
  if (hw_.device_.detach_held_)
  {
    return;
  }
  const uint8_t num = hw_.Num();
  // 等时端点的两个方向都只有 00 和 11：另一方向关闭时回 NAK（见 CloseHardware），在写类型
  // 之前把它改成 00。 / Both directions of an isochronous endpoint have 00 and 11 only:
  // the other direction answers NAK while closed (see CloseHardware) and is set to 00
  // before the type is written.
  FSDevEndpointCore* other = hw_.Partner();
  (void)other->SetStat(other->IsIn() ? FSDEV_STAT_TX_DIS : FSDEV_STAT_RX_DIS);
  hw_.WriteType(FSDEV_EP_TYPE_ISO);
  // 缓冲 0 在发送位置，用自己的 PMA；缓冲 1 在接收位置，用另一方向的 PMA（RM0008
  // p.634 表 171）。两块清空，DTOG 指向缓冲 0，STAT 置 11 后一直有效。
  // Buffer 0 at the transmit location with this endpoint's PMA, buffer 1 at the receive
  // location with the other direction's (RM0008 p.634, table 171). Both are emptied, DTOG
  // points at buffer 0, and STAT is set to 11 and stays so.
  hw_.device_.SetTxBuf(num, hw_.pma_addr_);
  hw_.device_.SetRxBuf(num, other->pma_addr_);
  for (uint8_t buffer = 0U; buffer < ISO_REQUESTS; ++buffer)
  {
    if (hw_.IsIn())
    {
      hw_.device_.SetIsoTxCount(num, buffer, 0U);
    }
    else
    {
      hw_.device_.SetIsoRxSize(num, buffer, cfg.max_packet_size);
    }
  }
  hw_.iso_ = true;
  iso_head_ = 0U;
  iso_count_ = 0U;
  hw_.ClearDataToggle();
  IsoWriteStat(hw_.IsIn() ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID);
}

void FSDevIsoEndpoint::CloseHardware(bool in_isr)
{
  UNUSED(in_isr);
  hw_.CloseHardwareNonIso();
  if (hw_.device_.detach_held_ || hw_.Num() == 0U || !hw_.iso_)
  {
    return;
  }
  IsoWriteStat(hw_.IsIn() ? FSDEV_STAT_TX_DIS : FSDEV_STAT_RX_DIS);
  hw_.iso_ = false;
  iso_head_ = 0U;
  iso_count_ = 0U;
}

ErrorCode FSDevIsoEndpoint::StartHardware(const HwRequest& request, bool in_isr)
{
  UNUSED(in_isr);
  if (!hw_.iso_)
  {
    return hw_.StartHardwareNonIso(request.data, request.length);
  }
  if (hw_.device_.detach_held_)
  {
    return ErrorCode::FAILED;
  }
  // 排在已有的请求之后；IN 有空出的缓冲就拷进去。 / Queued behind the requests already
  // there; an IN is copied into a free buffer if there is one.
  ASSERT(iso_count_ < ISO_REQUESTS);
  IsoRequest& slot = iso_req_[(iso_head_ + iso_count_) % ISO_REQUESTS];
  slot.data = request.data;
  slot.length = request.length;
  slot.buffer = -1;
  ++iso_count_;
  if (hw_.IsIn())
  {
    IsoLoad();
  }
  return ErrorCode::OK;
}

Endpoint::StopOutcome FSDevIsoEndpoint::StopHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (!hw_.iso_)
  {
    size_t actual = 0U;
    const ErrorCode code = hw_.StopHardwareNonIso(actual);
    return {code, actual};
  }
  if (hw_.device_.detach_held_)
  {
    hw_.busy_ = false;
    hw_.stopping_ = false;
    hw_.stop_failed_ = false;
    hw_.status_held_ = false;
    if (iso_count_ != 0U)
    {
      iso_req_[iso_head_].buffer = -1;
      iso_head_ = static_cast<uint8_t>((iso_head_ + 1U) % ISO_REQUESTS);
      --iso_count_;
    }
    return {ErrorCode::ABORTED, 0U};
  }
  return IsoStop();
}

ErrorCode FSDevIsoEndpoint::StallHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (!hw_.iso_)
  {
    return hw_.StallHardwareNonIso();
  }
  if (hw_.device_.detach_held_)
  {
    return ErrorCode::FAILED;
  }
  // 等时没有 STALL：禁用，主机的令牌得不到应答。 / Isochronous has no STALL: disabled,
  // the host's tokens get no answer.
  IsoWriteStat(hw_.IsIn() ? FSDEV_STAT_TX_DIS : FSDEV_STAT_RX_DIS);
  return ErrorCode::OK;
}

ErrorCode FSDevIsoEndpoint::ClearStallHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (!hw_.iso_)
  {
    return hw_.ClearStallHardwareNonIso();
  }
  if (hw_.device_.detach_held_)
  {
    return ErrorCode::FAILED;
  }
  const uint8_t num = hw_.Num();
  const bool in = hw_.IsIn();
  const uint32_t stat_mask = in ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
  // 只从 00（Stall 之后）恢复：两块清空、DTOG 回到缓冲 0、写 11。已是 11 时不动：等时
  // 没有数据翻转，DTOG 只选缓冲，改它会打乱硬件上两个请求的顺序。
  // Only from 00 (after a Stall): both buffers emptied, DTOG back to buffer 0, 11
  // written. At 11 nothing changes: isochronous has no data toggle, DTOG only selects
  // the buffer, and changing it would reorder the two requests on the hardware.
  if ((hw_.device_.ReadEp(num) & stat_mask) == 0U)
  {
    IsoEmpty(0U);
    IsoEmpty(1U);
    hw_.ClearDataToggle();
    IsoWriteStat(in ? FSDEV_STAT_TX_VALID : FSDEV_STAT_RX_VALID);
  }
  return ErrorCode::OK;
}

void FSDevIsoEndpoint::IsoWriteStat(uint32_t target)
{
  const uint8_t num = hw_.Num();
  const uint32_t stat_mask = hw_.IsIn() ? FSDEV_EP_STAT_TX : FSDEV_EP_STAT_RX;
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | hw_.device_.ep_err_rx_ | hw_.device_.ep_err_tx_;
  const uint32_t cur = hw_.device_.ReadEp(num);
  hw_.device_.WriteEp(
      num, (cur & hw_.device_.ep_keep_mask_) | ((cur ^ target) & stat_mask) | no_clear);
}

void FSDevIsoEndpoint::IsoEmpty(uint8_t buffer)
{
  if (hw_.IsIn())
  {
    hw_.device_.SetIsoTxCount(hw_.Num(), buffer, 0U);
  }
  else
  {
    hw_.device_.SetIsoRxSize(hw_.Num(), buffer, hw_.max_packet_size_);
  }
}

void FSDevIsoEndpoint::IsoLoad()
{
  const uint8_t num = hw_.Num();
  for (uint8_t round = 0U; round < ISO_REQUESTS; ++round)
  {
    // 第一个还没进缓冲的请求，以及最后一个已进缓冲的请求所在的那块。 / The first
    // request not yet in a buffer, and the buffer of the last one already in one.
    IsoRequest* waiting = nullptr;
    int8_t last = -1;
    bool occupied[ISO_REQUESTS] = {};
    for (uint8_t k = 0U; k < iso_count_; ++k)
    {
      IsoRequest& request = iso_req_[(iso_head_ + k) % ISO_REQUESTS];
      if (request.buffer >= 0)
      {
        last = request.buffer;
        occupied[request.buffer] = true;
      }
      else if (waiting == nullptr)
      {
        waiting = &request;
      }
    }
    if (waiting == nullptr)
    {
      return;
    }
    const uint32_t epr = hw_.device_.ReadEp(num);
    const uint8_t hardware = (epr & FSDEV_EP_DTOG_TX) != 0U ? 1U : 0U;
    uint8_t buffer = 0U;
    if ((epr & FSDEV_EP_CTR_TX) != 0U)
    {
      // 这一帧的事务已经结束、CTR 还没处理：刚用过的那块（DTOG 的另一块）要先由
      // IsoOnPacket 判定，不能装；下一次事务要到下一帧，它用的那块空着就装进去，否则等。
      // This frame's transaction is over and its CTR not yet handled: the buffer just
      // used (the one DTOG does not point at) has to be judged by IsoOnPacket first and
      // is not loaded; the next transaction comes only in the next frame, so the buffer
      // it uses is loaded if empty, otherwise the request waits.
      if (occupied[hardware])
      {
        return;
      }
      buffer = hardware;
    }
    else
    {
      // 按顺序：紧跟最后一个已装请求的那块；都没装时是硬件下一次不用的那块。硬件下一次
      // 要发的那块不装：它的令牌可能就在眼前。
      // In order: the buffer after the last loaded request's; with none loaded, the one
      // the next transaction does not use. The buffer the next transaction sends is not
      // loaded: its token may be imminent.
      buffer = last >= 0 ? static_cast<uint8_t>(last ^ 1)
                         : static_cast<uint8_t>(hardware ^ 1U);
      if (buffer == hardware || occupied[buffer])
      {
        return;
      }
    }
    const uint16_t addr = buffer == 0U ? hw_.pma_addr_ : hw_.Partner()->pma_addr_;
    if (waiting->length != 0U)
    {
      hw_.device_.PmaWrite(addr, waiting->data, waiting->length);
    }
    hw_.device_.SetIsoTxCount(num, buffer, static_cast<uint16_t>(waiting->length));
    waiting->buffer = static_cast<int8_t>(buffer);
  }
}

void FSDevIsoEndpoint::IsoOnPacket(bool in_isr)
{
  const uint8_t num = hw_.Num();
  const uint32_t epr = hw_.device_.ReadEp(num);
  if (hw_.IsIn())
  {
    // 刚用过的那块 = DTOG_TX 的另一块。 / The buffer just used is the one DTOG_TX does
    // not point at.
    const uint8_t used = (epr & FSDEV_EP_DTOG_TX) != 0U ? 0U : 1U;
    hw_.device_.ClearCtrTx(num);
    if (iso_count_ != 0U && iso_req_[iso_head_].buffer == static_cast<int8_t>(used))
    {
      IsoRequest& head = iso_req_[iso_head_];
      const size_t length = head.length;
      head.buffer = -1;
      iso_head_ = static_cast<uint8_t>((iso_head_ + 1U) % ISO_REQUESTS);
      --iso_count_;
      // 写回零长度，不再发旧数据。 / Back to zero length, never stale data.
      hw_.device_.SetIsoTxCount(num, used, 0U);
      IsoLoad();
      OnHardwareComplete(in_isr, length, ErrorCode::OK);
      return;
    }
    // 发出的是零长度包。 / A zero-length packet went out.
    IsoLoad();
    return;
  }
  const uint8_t used = (epr & FSDEV_EP_DTOG_RX) != 0U ? 0U : 1U;
  if (iso_count_ == 0U)
  {
    // 没有请求时的包丢弃。 / A packet without a request is dropped.
    hw_.device_.ClearCtrRx(num);
    return;
  }
  // CRC 错的包手册算作正确事务（RM0008 p.635），照常交付。 / A packet with a CRC error
  // is a correct transaction in the manual (RM0008 p.635) and is delivered as usual.
  IsoRequest& head = iso_req_[iso_head_];
  const size_t bytes = hw_.device_.GetIsoRxCount(num, used);
  const size_t take = LibXR::min(bytes, head.length);
  if (take != 0U)
  {
    hw_.device_.PmaRead(head.data, used == 0U ? hw_.pma_addr_ : hw_.Partner()->pma_addr_,
                        take);
  }
  hw_.device_.ClearCtrRx(num);
  iso_head_ = static_cast<uint8_t>((iso_head_ + 1U) % ISO_REQUESTS);
  --iso_count_;
  OnHardwareComplete(in_isr, take,
                     bytes > take ? ErrorCode::OUT_OF_RANGE : ErrorCode::OK);
}

Endpoint::StopOutcome FSDevIsoEndpoint::IsoStop()
{
  if (iso_count_ == 0U)
  {
    return {ErrorCode::ABORTED, 0U};
  }
  IsoRequest& head = iso_req_[iso_head_];
  if (head.buffer == ISO_STOPPED)
  {
    // 核心随后的调用：同一次停止里的其余请求。 / The core's following calls: the other
    // requests of the same stop.
    head.buffer = -1;
    iso_head_ = static_cast<uint8_t>((iso_head_ + 1U) % ISO_REQUESTS);
    --iso_count_;
    return {ErrorCode::ABORTED, 0U};
  }
  const uint8_t num = hw_.Num();
  const bool in = hw_.IsIn();
  const uint32_t ctr = in ? FSDEV_EP_CTR_TX : FSDEV_EP_CTR_RX;
  const uint32_t dtog = in ? FSDEV_EP_DTOG_TX : FSDEV_EP_DTOG_RX;
  const uint32_t no_clear =
      FSDEV_EP_CTR_RX | FSDEV_EP_CTR_TX | hw_.device_.ep_err_rx_ | hw_.device_.ep_err_tx_;
  const uint32_t keep = hw_.device_.ep_keep_mask_ & ~FSDEV_EP_ADDR;
  // 停车：此后的令牌没有应答（主机少一帧）；只有停车时已在线上的事务还能结束。不等。
  // Park: later tokens get no answer (the host misses one frame); only a transaction
  // already on the wire at the park can still end. No wait.
  uint32_t cur = hw_.device_.ReadEp(num);
  hw_.device_.WriteEp(num, (cur & keep) | FSDEV_EP_PARK_ADDR | no_clear);
  const uint32_t epr = hw_.device_.ReadEp(num);
  StopOutcome outcome{ErrorCode::ABORTED, 0U};
  if ((epr & ctr) != 0U)
  {
    // 有一个事务结束了：刚用过的那块 = DTOG 的另一块。IN 那块装着最早的请求就是它发完了；
    // OUT 的包交给最早的请求。
    // A transaction has ended: the buffer just used is the one DTOG does not point at.
    // An IN whose earliest request sits in it has gone out; an OUT packet goes to the
    // earliest request.
    const uint8_t used = (epr & dtog) != 0U ? 0U : 1U;
    if (in)
    {
      if (head.buffer == static_cast<int8_t>(used))
      {
        outcome = {ErrorCode::OK, head.length};
      }
      hw_.device_.ClearCtrTx(num);
    }
    else
    {
      const size_t bytes = hw_.device_.GetIsoRxCount(num, used);
      const size_t take = LibXR::min(bytes, head.length);
      if (take != 0U)
      {
        hw_.device_.PmaRead(head.data,
                            used == 0U ? hw_.pma_addr_ : hw_.Partner()->pma_addr_, take);
      }
      outcome = {bytes > take ? ErrorCode::OUT_OF_RANGE : ErrorCode::OK, take};
      hw_.device_.ClearCtrRx(num);
    }
  }
  if (in)
  {
    IsoEmpty(0U);
    IsoEmpty(1U);
  }
  head.buffer = -1;
  iso_head_ = static_cast<uint8_t>((iso_head_ + 1U) % ISO_REQUESTS);
  --iso_count_;
  for (uint8_t k = 0U; k < iso_count_; ++k)
  {
    iso_req_[(iso_head_ + k) % ISO_REQUESTS].buffer = ISO_STOPPED;
  }
  cur = hw_.device_.ReadEp(num);
  hw_.device_.WriteEp(num, (cur & keep) | num | no_clear);
  return outcome;
}

const FSDevPool::EndpointOps& FSDevPool::IsoOps()
{
  static const EndpointOps OPS = {
      &CreateIsoEndpoint,
      &FSDevIsoEndpoint::CompleteFromCore,
      &FSDevIsoEndpoint::HaltIsoFromCore,
      &FSDevIsoEndpoint::IsoOnPacketFromCore,
  };
  return OPS;
}

FSDevDevice::FSDevDevice(
    FSDevIso, const MemoryMap& memory_map,
    const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
    const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count)
    : FSDevDevice(memory_map, rx_ep_cfgs, tx_ep_cfgs, packet_size, vid, pid, bcd,
                  languages, configs, uid, pma_limit, slot_count, IsoOps())
{
}

}  // namespace LibXR::USB
