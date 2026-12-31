// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include <cstdint>
#include <cstring>

#include "ch32_usb_endpoint.hpp"
#include "timebase.hpp"

using namespace LibXR;

#if defined(USBFSD)

namespace
{

using Endpoint = USB::Endpoint;

volatile uint8_t* TxCtrl(Endpoint::EPNumber ep)
{
  return &USBFSD->UEP0_TX_CTRL + 4 * Endpoint::EPNumberToInt8(ep);
}

volatile uint8_t* RxCtrl(Endpoint::EPNumber ep)
{
  return &USBFSD->UEP0_RX_CTRL + 4 * Endpoint::EPNumberToInt8(ep);
}

void SetTxLen(Endpoint::EPNumber ep, size_t length)
{
  *(&USBFSD->UEP0_TX_LEN + 2 * Endpoint::EPNumberToInt8(ep)) =
      static_cast<uint16_t>(length);
}

volatile uint32_t* Dma(Endpoint::EPNumber ep)
{
  return &USBFSD->UEP0_DMA + Endpoint::EPNumberToInt8(ep);
}

// UEPn mode register and bits
struct ModeBits
{
  volatile uint8_t* reg;
  uint8_t tx_en;
  uint8_t rx_en;
  uint8_t buf_mod;
};

ModeBits Mode(Endpoint::EPNumber ep)
{
  switch (ep)
  {
    case Endpoint::EPNumber::EP1:
      return {&USBFSD->UEP4_1_MOD, USBFS_UEP1_TX_EN, USBFS_UEP1_RX_EN,
              USBFS_UEP1_BUF_MOD};
    case Endpoint::EPNumber::EP2:
      return {&USBFSD->UEP2_3_MOD, USBFS_UEP2_TX_EN, USBFS_UEP2_RX_EN,
              USBFS_UEP2_BUF_MOD};
    case Endpoint::EPNumber::EP3:
      return {&USBFSD->UEP2_3_MOD, USBFS_UEP3_TX_EN, USBFS_UEP3_RX_EN,
              USBFS_UEP3_BUF_MOD};
    case Endpoint::EPNumber::EP4:
      return {&USBFSD->UEP4_1_MOD, USBFS_UEP4_TX_EN, USBFS_UEP4_RX_EN,
              USBFS_UEP4_BUF_MOD};
    case Endpoint::EPNumber::EP5:
      return {&USBFSD->UEP5_6_MOD, USBFS_UEP5_TX_EN, USBFS_UEP5_RX_EN,
              USBFS_UEP5_BUF_MOD};
    case Endpoint::EPNumber::EP6:
      return {&USBFSD->UEP5_6_MOD, USBFS_UEP6_TX_EN, USBFS_UEP6_RX_EN,
              USBFS_UEP6_BUF_MOD};
    case Endpoint::EPNumber::EP7:
      return {&USBFSD->UEP7_MOD, USBFS_UEP7_TX_EN, USBFS_UEP7_RX_EN, USBFS_UEP7_BUF_MOD};
    default:
      return {nullptr, 0U, 0U, 0U};
  }
}

// Set DMA address without hardware double-buffering
void SetDma(Endpoint::EPNumber ep, const void* value)
{
  *Dma(ep) = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(value));
  const ModeBits mode = Mode(ep);
  if (mode.reg != nullptr)
  {
    *mode.reg &= static_cast<uint8_t>(~mode.buf_mod);
  }
}

// EP0 has no enable bits (always enabled)
void Enable(Endpoint::EPNumber ep, bool tx, bool on)
{
  const ModeBits mode = Mode(ep);
  if (mode.reg == nullptr)
  {
    return;
  }
  const uint8_t bit = tx ? mode.tx_en : mode.rx_en;
  *mode.reg = static_cast<uint8_t>(on ? (*mode.reg | bit) : (*mode.reg & ~bit));
}

// SIE_FREE stays 0 during bus reset, so BUS_RESET also counts as quiescent.
bool SieQuiet()
{
  return (USBFSD->MIS_ST & (USBFS_UMS_SIE_FREE | USBFS_UMS_BUS_RESET)) != 0U;
}

}  // namespace

CH32EndpointOtgFs::CH32EndpointOtgFs(EPNumber ep_num, Direction dir, RawData buffer,
                                     uint8_t* shared_block)
    : SingleEndpoint(ep_num, dir, buffer,
                     (shared_block == nullptr && ep_num != EPNumber::EP0) ? 2U : 1U),
      block_dma_base_(shared_block != nullptr ? shared_block
                                              : static_cast<uint8_t*>(buffer.addr_)),
      single_direction_(shared_block == nullptr && ep_num != EPNumber::EP0)
{
  const size_t slots = single_direction_ ? 2U : 1U;
  REQUIRE(reinterpret_cast<uintptr_t>(block_dma_base_) % 4U == 0U);
  REQUIRE((buffer.size_ / slots) % 4U == 0U);
  map_[EPNumberToInt8(ep_num)][static_cast<uint8_t>(dir)] = this;
}

void CH32EndpointOtgFs::InitHardware()
{
  for (uint8_t i = 0U; i < EP_OTG_FS_MAX_SIZE; ++i)
  {
    const auto ep_num = static_cast<EPNumber>(i);
    for (uint8_t d = 0U; d < 2U; ++d)
    {
      CH32EndpointOtgFs* ep = map_[i][d];
      if (ep == nullptr)
      {
        continue;
      }
      // Both directions of a shared block point UEPn_DMA at the block base.
      SetDma(ep_num, ep->block_dma_base_);
      if (static_cast<Direction>(d) == Direction::IN)
      {
        SetTxLen(ep_num, 0U);
        *TxCtrl(ep_num) = USBFS_UEP_T_RES_NAK;
      }
      else
      {
        *RxCtrl(ep_num) = USBFS_UEP_R_RES_NAK;
      }
    }
  }
}

void CH32EndpointOtgFs::SetResponse(uint8_t res)
{
  if (GetDirection() == Direction::IN)
  {
    volatile uint8_t* ctrl = TxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>((*ctrl & ~USBFS_UEP_T_RES_MASK) | res);
  }
  else
  {
    volatile uint8_t* ctrl = RxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>((*ctrl & ~USBFS_UEP_R_RES_MASK) | res);
  }
}

void CH32EndpointOtgFs::ConfigureHardware(const Config& cfg)
{
  const EPNumber ep = GetNumber();
  if (!single_direction_ && ep != EPNumber::EP0)
  {
    // Shared block keeps both enables on; NAK gates each direction.
    Enable(ep, true, true);
    Enable(ep, false, true);
  }
  if (cfg.direction == Direction::IN)
  {
    SetTxLen(ep, 0U);
    // DATA0, hardware auto-toggle off.
    *TxCtrl(ep) = USBFS_UEP_T_RES_NAK;
    Enable(ep, true, true);
    if (single_direction_)
    {
      Enable(ep, false, false);
    }
  }
  else
  {
    *RxCtrl(ep) = USBFS_UEP_R_RES_NAK;
    Enable(ep, false, true);
    if (single_direction_)
    {
      Enable(ep, true, false);
    }
  }
  SetDma(ep, block_dma_base_);
  transfer_active_ = false;
  transfer_armed_ = 0U;
  transfer_requested_ = 0U;
  transfer_accumulated_ = 0U;
  transfer_cursor_ = nullptr;
  transfer_remaining_ = 0U;
}

void CH32EndpointOtgFs::CloseHardware(bool in_isr)
{
  UNUSED(in_isr);
  const bool is_in = GetDirection() == Direction::IN;
  if (is_in)
  {
    *TxCtrl(GetNumber()) = USBFS_UEP_T_RES_NAK;
  }
  else
  {
    *RxCtrl(GetNumber()) = USBFS_UEP_R_RES_NAK;
  }
  if (single_direction_)
  {
    Enable(GetNumber(), is_in, false);
  }
  transfer_active_ = false;
  transfer_armed_ = 0U;
}

ErrorCode CH32EndpointOtgFs::StartHardware(const HwRequest& request, bool in_isr)
{
  UNUSED(in_isr);
  const EPNumber ep = GetNumber();
  const bool is_ep0 = ep == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;
  const bool shared = !single_direction_ && !is_ep0;
  const size_t mps = GetConfig().max_packet_size;

  if (!shared && request.length > mps && (mps & 3U) != 0U)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  transfer_requested_ = request.length;
  transfer_accumulated_ = 0U;
  transfer_cursor_ = request.data;
  transfer_remaining_ = 0U;
  transfer_armed_ = 0U;
  transfer_active_ = true;

  // Keep UEPn_DMA fixed at base for shared blocks (IN is at base+64); CPU copies packets.
  if (!shared)
  {
    SetDma(ep, request.data);
  }

  if (GetDirection() == Direction::IN)
  {
    const size_t chunk = request.length > mps ? mps : request.length;
    if (shared && chunk != 0U)
    {
      std::memcpy(block_dma_base_ + SHARED_BLOCK_HALF, request.data, chunk);
    }
    transfer_armed_ = static_cast<uint16_t>(chunk);
    transfer_remaining_ = request.length - chunk;
    transfer_cursor_ += chunk;
    SetTxLen(ep, chunk);
    volatile uint8_t* ctrl = TxCtrl(ep);
    if (!is_ep0)
    {
      *ctrl = static_cast<uint8_t>((iso ? USBFS_UEP_T_RES_NONE : USBFS_UEP_T_RES_ACK) |
                                   (*ctrl & ~USBFS_UEP_T_RES_MASK));
    }
    else
    {
      // EP0 IN flips software toggle on every start.
      *ctrl = static_cast<uint8_t>(USBFS_UEP_T_RES_ACK | (tog_ ? USBFS_UEP_T_TOG : 0U));
      tog_ = !tog_;
    }
    return ErrorCode::OK;
  }

  volatile uint8_t* ctrl = RxCtrl(ep);
  if (!is_ep0)
  {
    *ctrl = static_cast<uint8_t>((iso ? USBFS_UEP_R_RES_NONE : USBFS_UEP_R_RES_ACK) |
                                 (*ctrl & ~USBFS_UEP_R_RES_MASK));
  }
  else
  {
    // EP0 OUT: data stage alternates per tog_ (DATA1 after SETUP); status stage is DATA1.
    const bool data1 = request.length == 0U || tog_;
    *ctrl = static_cast<uint8_t>(USBFS_UEP_R_RES_ACK | (data1 ? USBFS_UEP_R_TOG : 0U));
  }
  return ErrorCode::OK;
}

Endpoint::StopOutcome CH32EndpointOtgFs::StopHardware(bool in_isr)
{
  UNUSED(in_isr);
  // Request already retired after failed stop or controller reset.
  if (!transfer_active_)
  {
    return {ErrorCode::ABORTED, 0U};
  }
  const EPNumber ep = GetNumber();
  const bool is_in = GetDirection() == Direction::IN;
  const bool is_ep0 = ep == EPNumber::EP0;

  // 1) NAK applies from the next transaction; one on the wire completes.
  if (!stopping_)
  {
    SetResponse(is_in ? USBFS_UEP_T_RES_NAK : USBFS_UEP_R_RES_NAK);
  }

  // 2) Do not spin on wire traffic; EP0 during SETUP_ACT already NAKs all tokens.
  if (!(is_ep0 && setup_held_) && !SieQuiet())
  {
    BeginPending();
    return {ErrorCode::PENDING, 0U};
  }

  // 3) Collect latched completion for this endpoint; pend IRQ if it belongs to another.
  bool mine = false;
  uint8_t int_st = 0U;
  uint16_t rx_len = 0U;
  if (!transfer_held_ && (USBFSD->INT_FG & USBFS_UIF_TRANSFER) != 0U)
  {
    int_st = USBFSD->INT_ST;
    const uint8_t token = is_in ? USBFS_UIS_TOKEN_IN : USBFS_UIS_TOKEN_OUT;
    if ((int_st & USBFS_UIS_ENDP_MASK) == EPNumberToInt8(ep) &&
        (int_st & USBFS_UIS_TOKEN_MASK) == token)
    {
      mine = (int_st & USBFS_UIS_IS_NAK) == 0U;
      rx_len = USBFSD->RX_LEN;
      USBFSD->INT_FG = USBFS_UIF_TRANSFER;
      // Bypassed event loop: advance toggle for ACKed packet here.
      if (mine && (is_in || (int_st & USBFS_UIS_TOG_OK) != 0U))
      {
        AdvanceToggle();
      }
    }
    else
    {
      NVIC_SetPendingIRQ(USBFS_IRQn);
    }
  }
  const StopOutcome outcome =
      SettleStop({mine, rx_len, (int_st & USBFS_UIS_TOG_OK) != 0U});
  EndPending();
  transfer_active_ = false;
  return outcome;
}

Endpoint::StopOutcome CH32EndpointOtgFs::SettleStop(const StopEvent& event)
{
  const bool mine = event.mine;
  const size_t size = event.size;
  const bool tog_ok = event.tog_ok;
  const bool is_ep0 = GetNumber() == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;
  if (GetDirection() == Direction::IN)
  {
    const size_t confirmed = transfer_requested_ - transfer_remaining_ -
                             (mine ? 0U : static_cast<size_t>(transfer_armed_));
    return {(mine && transfer_remaining_ == 0U) ? ErrorCode::OK : ErrorCode::ABORTED,
            confirmed};
  }

  // OUT completion is a whole ACKed packet; stopped OUT returns ABORTED without lending
  // slot.
  bool done = false;
  if (mine && (iso || tog_ok))
  {
    if (is_ep0)
    {
      tog_ = !tog_;
    }
    const size_t mps = GetConfig().max_packet_size;
    const size_t room = transfer_requested_ - transfer_accumulated_;
    const size_t taken = size > room ? room : size;
    transfer_accumulated_ += taken;
    done = transfer_accumulated_ >= transfer_requested_ || size < mps ||
           !single_direction_ || is_ep0 || iso;
  }
  return {done ? ErrorCode::OK : ErrorCode::ABORTED, transfer_accumulated_};
}

void CH32EndpointOtgFs::BeginPending()
{
  if (stopping_)
  {
    return;
  }
  stopping_ = true;
  // Any SOF already latched precedes the NAK and must be skipped once.
  sof_before_stop_ = (USBFSD->INT_FG & USBFS_UIF_HST_SOF) != 0U;
  ++pending_stops_;
}

void CH32EndpointOtgFs::EndPending()
{
  if (!stopping_)
  {
    return;
  }
  stopping_ = false;
  --pending_stops_;
}

void CH32EndpointOtgFs::FinishStop(bool in_isr, const StopEvent& event)
{
  const StopOutcome outcome = SettleStop(event);
  EndPending();
  transfer_active_ = false;
  OnHardwareComplete(in_isr, outcome.actual, outcome.result);
}

void CH32EndpointOtgFs::FinishQuietStops(bool in_isr, bool force, bool only_ep0)
{
  if (pending_stops_ == 0U)
  {
    return;
  }
  // Wait if a transfer event is pending (it may be this endpoint's completion).
  if (!force && (!SieQuiet() || (USBFSD->INT_FG & USBFS_UIF_TRANSFER) != 0U))
  {
    return;
  }
  for (uint8_t n = 0U; n < (only_ep0 ? 1U : EP_OTG_FS_MAX_SIZE); ++n)
  {
    for (CH32EndpointOtgFs* ep : map_[n])
    {
      if (ep != nullptr && ep->stopping_)
      {
        ep->FinishStop(in_isr, {});
      }
    }
  }
}

void CH32EndpointOtgFs::FinishStopsAtSof(bool in_isr)
{
  for (auto& pair : map_)
  {
    for (CH32EndpointOtgFs* ep : pair)
    {
      if (ep == nullptr || !ep->stopping_)
      {
        continue;
      }
      if (ep->sof_before_stop_)
      {
        ep->sof_before_stop_ = false;
        continue;
      }
      ep->FinishStop(in_isr, {});
    }
  }
}

ErrorCode CH32EndpointOtgFs::StallHardware(bool in_isr)
{
  UNUSED(in_isr);
  SetResponse(GetDirection() == Direction::IN ? USBFS_UEP_T_RES_STALL
                                              : USBFS_UEP_R_RES_STALL);
  return ErrorCode::OK;
}

ErrorCode CH32EndpointOtgFs::ClearStallHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (GetNumber() == EPNumber::EP0)
  {
    // Next SETUP already reset EP0 to NAK/DATA1.
    return ErrorCode::OK;
  }
  // Reset toggle to DATA0 (USB 2.0 9.4.5); only clear RES to NAK if currently STALL.
  if (GetDirection() == Direction::IN)
  {
    volatile uint8_t* ctrl = TxCtrl(GetNumber());
    uint8_t res = *ctrl & USBFS_UEP_T_RES_MASK;
    if (res == USBFS_UEP_T_RES_STALL)
    {
      res = USBFS_UEP_T_RES_NAK;
    }
    *ctrl =
        static_cast<uint8_t>((*ctrl & ~(USBFS_UEP_T_RES_MASK | USBFS_UEP_T_TOG)) | res);
  }
  else
  {
    volatile uint8_t* ctrl = RxCtrl(GetNumber());
    uint8_t res = *ctrl & USBFS_UEP_R_RES_MASK;
    if (res == USBFS_UEP_R_RES_STALL)
    {
      res = USBFS_UEP_R_RES_NAK;
    }
    *ctrl =
        static_cast<uint8_t>((*ctrl & ~(USBFS_UEP_R_RES_MASK | USBFS_UEP_R_TOG)) | res);
  }
  return ErrorCode::OK;
}

Endpoint::HwLimits CH32EndpointOtgFs::HardwareLimits(Direction direction, Type type) const
{
  // Manual table 23-4 (p.359): only single-dir iso EP3 exceeds 64 B (1023 B); EP0 is 64 B
  // (p.355).
  const bool direct = single_direction_ || GetNumber() == EPNumber::EP0;
  if (type == Type::CONTROL)
  {
    return {64U, 1U, SIZE_MAX, direct};
  }
  if (type == Type::ISOCHRONOUS)
  {
    const bool big = GetNumber() == EPNumber::EP3 && single_direction_;
    return {big ? 1023U : 64U, 1U, SIZE_MAX, direct};
  }
  if (!single_direction_ && direction == Direction::OUT)
  {
    return {64U, 1U, SIZE_MAX, direct};
  }
  return {64U, SIZE_MAX, SIZE_MAX, direct};
}

void CH32EndpointOtgFs::AdvanceToggle()
{
  // Isochronous stays DATA0; EP0 phase is written whole on every StartHardware.
  if (GetConfig().type == Type::ISOCHRONOUS)
  {
    return;
  }
  if (GetDirection() == Direction::IN)
  {
    volatile uint8_t* ctrl = TxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>(*ctrl ^ USBFS_UEP_T_TOG);
  }
  else
  {
    volatile uint8_t* ctrl = RxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>(*ctrl ^ USBFS_UEP_R_TOG);
  }
}

void CH32EndpointOtgFs::TransferComplete(bool in_isr, size_t size, bool tog_ok)
{
  // Advance toggle on ACKed IN or TOG_OK OUT even with no request in flight; ignore
  // TOG_OK=0 resend.
  if (GetDirection() == Direction::IN || tog_ok)
  {
    AdvanceToggle();
  }
  if (!transfer_active_)
  {
    return;
  }
  if (stopping_)
  {
    // Completion while stop is pending ends the stop.
    FinishStop(in_isr, {true, size, tog_ok});
    return;
  }
  const EPNumber ep = GetNumber();
  const bool is_ep0 = ep == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;

  if (GetDirection() == Direction::IN)
  {
    if (transfer_remaining_ > 0U)
    {
      const size_t mps = GetConfig().max_packet_size;
      const size_t chunk = transfer_remaining_ > mps ? mps : transfer_remaining_;
      if (single_direction_ || is_ep0)
      {
        SetDma(ep, transfer_cursor_);
      }
      else
      {
        // Shared block IN area is fixed at base+64; move next packet there.
        std::memmove(block_dma_base_ + SHARED_BLOCK_HALF, transfer_cursor_, chunk);
      }
      SetTxLen(ep, chunk);
      transfer_armed_ = static_cast<uint16_t>(chunk);
      transfer_cursor_ += chunk;
      transfer_remaining_ -= chunk;
      SetResponse(iso ? USBFS_UEP_T_RES_NONE : USBFS_UEP_T_RES_ACK);
      return;
    }
    SetResponse(USBFS_UEP_T_RES_NAK);
    transfer_active_ = false;
    transfer_armed_ = 0U;
    OnHardwareComplete(in_isr, transfer_requested_);
    return;
  }

  if (!iso && !tog_ok)
  {
    // Toggle mismatch (host resend): drop and re-arm.
    SetResponse(USBFS_UEP_R_RES_ACK);
    return;
  }

  if (!is_ep0 && single_direction_ && !iso)
  {
    // Single direction: DMA advances per packet; complete once when full or short.
    transfer_accumulated_ += size;
    if (transfer_accumulated_ < transfer_requested_ &&
        size == GetConfig().max_packet_size)
    {
      transfer_cursor_ += size;
      *Dma(ep) = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(transfer_cursor_));
      return;
    }
    SetResponse(USBFS_UEP_R_RES_NAK);
    transfer_active_ = false;
    OnHardwareComplete(in_isr, transfer_accumulated_);
    return;
  }

  // Shared/EP0/iso: complete per packet and return to NAK so next RX waits for core.
  SetResponse(USBFS_UEP_R_RES_NAK);
  if (!single_direction_ && !is_ep0)
  {
    // Shared endpoint: copy packet from backend buffer into slot.
    size = size > transfer_requested_ ? transfer_requested_ : size;
    if (size != 0U)
    {
      std::memcpy(transfer_cursor_, block_dma_base_, size);
    }
  }
  transfer_accumulated_ = size;
  transfer_active_ = false;
  if (is_ep0)
  {
    // 数据阶段的包 DATA1/DATA0 交替，完成一次翻一次；状态阶段由 StartHardware 定 DATA1。
    // Data-stage packets alternate DATA1/DATA0, one flip per completion; StartHardware
    // forces DATA1 for the status stage.
    tog_ = !tog_;
  }
  OnHardwareComplete(in_isr, size);
}

#endif  // defined(USBFSD)

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
