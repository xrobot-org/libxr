// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include <atomic>
#include <cstdint>
#include <cstring>

#include "ch32_usb_endpoint.hpp"
#include "timebase.hpp"

using namespace LibXR;

#if LIBXR_CH32_HAS_USBHS

namespace
{

using Endpoint = USB::Endpoint;

constexpr uint8_t IN_IDX = static_cast<uint8_t>(Endpoint::Direction::IN);
constexpr uint8_t OUT_IDX = static_cast<uint8_t>(Endpoint::Direction::OUT);

// Age out non-iso pending stops after STOP_AGE_US (> max FS 1023 B packet ~0.8 ms).
constexpr uint32_t STOP_AGE_US = 1000U;
// Isochronous IN cannot be NAKed; bound waiting for host take (us) before TIMEOUT.
constexpr uint32_t ISO_STOP_TIMEOUT_US = 20000U;

static_assert(static_cast<uint32_t>(USBHS_UEP15_T_EN) ==
                  (static_cast<uint32_t>(USBHS_UEP0_T_EN) << 15U),
              "T_EN bits are 1 << n");
static_assert(static_cast<uint32_t>(USBHS_UEP15_R_EN) ==
                  (static_cast<uint32_t>(USBHS_UEP0_R_EN) << 15U),
              "R_EN bits are 1 << n");
static_assert(offsetof(USBHSD_TypeDef, UEP1_MAX_LEN) -
                      offsetof(USBHSD_TypeDef, UEP0_MAX_LEN) ==
                  4U,
              "UEPn_MAX_LEN stride");

volatile uint8_t* TxCtrl(Endpoint::EPNumber ep)
{
  return &USBHSD->UEP0_TX_CTRL + 4 * Endpoint::EPNumberToInt8(ep);
}

volatile uint8_t* RxCtrl(Endpoint::EPNumber ep)
{
  return &USBHSD->UEP0_RX_CTRL + 4 * Endpoint::EPNumberToInt8(ep);
}

void SetTxLen(Endpoint::EPNumber ep, size_t length)
{
  *(&USBHSD->UEP0_TX_LEN + 2 * Endpoint::EPNumberToInt8(ep)) =
      static_cast<uint16_t>(length);
}

void SetRxMaxLen(Endpoint::EPNumber ep, uint16_t length)
{
  *(&USBHSD->UEP0_MAX_LEN + 2 * Endpoint::EPNumberToInt8(ep)) = length;
}

volatile uint32_t* TxDma(Endpoint::EPNumber ep)
{
  return ep == Endpoint::EPNumber::EP0
             ? &USBHSD->UEP0_DMA
             : &USBHSD->UEP1_TX_DMA + (Endpoint::EPNumberToInt8(ep) - 1);
}

volatile uint32_t* RxDma(Endpoint::EPNumber ep)
{
  return ep == Endpoint::EPNumber::EP0
             ? &USBHSD->UEP0_DMA
             : &USBHSD->UEP1_RX_DMA + (Endpoint::EPNumberToInt8(ep) - 1);
}

uint32_t Address(const void* pointer)
{
  return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pointer));
}

// Set DMA address; BUF_MODE is cleared once in InitHardware.
void SetDma(volatile uint32_t* dma, const void* buffer) { *dma = Address(buffer); }

void Enable(Endpoint::EPNumber ep, uint32_t base_bit, bool on)
{
  const uint32_t bit = base_bit << Endpoint::EPNumberToInt8(ep);
  USBHSD->ENDP_CONFIG = on ? (USBHSD->ENDP_CONFIG | bit) : (USBHSD->ENDP_CONFIG & ~bit);
}

// SIE_FREE stays 0 during bus reset, so BUS_RESET also counts as quiescent.
bool SieQuiet()
{
  return (USBHSD->MIS_ST & (USBHS_UMS_SIE_FREE | USBHS_UMS_BUS_RESET)) != 0U;
}

}  // namespace

CH32EndpointOtgHs::CH32EndpointOtgHs(EPNumber ep_num, Direction dir, RawData buffer)
    : SingleEndpoint(ep_num, dir, buffer), dma_base_(buffer.addr_)
{
  const size_t slots = (ep_num == EPNumber::EP0) ? 1U : 2U;
  REQUIRE(reinterpret_cast<uintptr_t>(buffer.addr_) % 4U == 0U);
  REQUIRE((buffer.size_ / slots) % 4U == 0U);
  map_[EPNumberToInt8(ep_num)][static_cast<uint8_t>(dir)] = this;
}

void CH32EndpointOtgHs::InitHardware()
{
  USBHSD->BUF_MODE = 0U;
  ep0_active_buf_ = 0U;
  ep0_setup_corrupted_ = false;
  ep0_switched_ = false;
  for (uint8_t i = 0U; i < EP_OTG_HS_MAX_SIZE; ++i)
  {
    const auto ep_num = static_cast<EPNumber>(i);
    for (uint8_t d = 0U; d < 2U; ++d)
    {
      CH32EndpointOtgHs* ep = map_[i][d];
      if (ep == nullptr)
      {
        continue;
      }
      const void* const dma_buf = (ep_num == EPNumber::EP0)
                                      ? static_cast<const void*>(ep0_dma_[0])
                                      : ep->dma_base_;
      if (static_cast<Direction>(d) == Direction::IN)
      {
        SetDma(TxDma(ep_num), dma_buf);
        SetTxLen(ep_num, 0U);
        *TxCtrl(ep_num) = USBHS_UEP_T_RES_NAK;
      }
      else
      {
        SetDma(RxDma(ep_num), dma_buf);
        *RxCtrl(ep_num) = USBHS_UEP_R_RES_NAK;
      }
    }
  }
}

void CH32EndpointOtgHs::SetResponse(uint8_t res)
{
  if (GetDirection() == Direction::IN)
  {
    volatile uint8_t* ctrl = TxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>((*ctrl & ~USBHS_UEP_T_RES_MASK) | res);
  }
  else
  {
    volatile uint8_t* ctrl = RxCtrl(GetNumber());
    *ctrl = static_cast<uint8_t>((*ctrl & ~USBHS_UEP_R_RES_MASK) | res);
  }
}

void CH32EndpointOtgHs::ConfigureHardware(const Config& cfg)
{
  const EPNumber ep = GetNumber();
  const uint8_t n = EPNumberToInt8(ep);
  if (ep == EPNumber::EP0)
  {
    ASSERT(cfg.max_packet_size <= sizeof(ep0_dma_[0]));
  }
  const bool iso = cfg.type == Type::ISOCHRONOUS;
  const bool auto_tog = !iso && ep != EPNumber::EP0;

  if (cfg.direction == Direction::IN)
  {
    *TxCtrl(ep) = USBHS_UEP_T_RES_NAK | (auto_tog ? USBHS_UEP_T_TOG_AUTO : 0U);
    SetTxLen(ep, 0U);
    USBHSD->ENDP_TYPE = iso ? (USBHSD->ENDP_TYPE | (USBHS_UEP0_T_TYPE << n))
                            : (USBHSD->ENDP_TYPE & ~(USBHS_UEP0_T_TYPE << n));
    iso_in_ = iso;
    iso_free_pass_ = 0U;
    if (iso)
    {
      IdleIsoIn();
    }
    // Keep TX enabled while configured; toggling ENDP_CONFIG during iso IN stalls SIE.
    Enable(ep, USBHS_UEP0_T_EN, true);
    if (map_[n][OUT_IDX] == nullptr)
    {
      Enable(ep, USBHS_UEP0_R_EN, false);
    }
    SetDma(TxDma(ep), ep == EPNumber::EP0
                          ? static_cast<const void*>(ep0_dma_[ep0_active_buf_])
                          : SlotMemory().addr_);
  }
  else
  {
    // Keep R_TOG_AUTO off (SOFs flip RX toggle on matching EP); toggle in software on
    // TOG_OK.
    *RxCtrl(ep) = USBHS_UEP_R_RES_NAK;
    SetRxMaxLen(ep, cfg.max_packet_size);
    USBHSD->ENDP_TYPE = iso ? (USBHSD->ENDP_TYPE | (USBHS_UEP0_R_TYPE << n))
                            : (USBHSD->ENDP_TYPE & ~(USBHS_UEP0_R_TYPE << n));
    Enable(ep, USBHS_UEP0_R_EN, true);
    if (map_[n][IN_IDX] == nullptr)
    {
      Enable(ep, USBHS_UEP0_T_EN, false);
    }
    SetDma(RxDma(ep), ep == EPNumber::EP0
                          ? static_cast<const void*>(ep0_dma_[ep0_active_buf_])
                          : SlotMemory().addr_);
  }

  transfer_active_ = false;
  stop_failed_ = false;
  transfer_armed_ = 0U;
  transfer_requested_ = 0U;
  transfer_accumulated_ = 0U;
  transfer_cursor_ = nullptr;
  transfer_remaining_ = 0U;
  tx_tog_armed_ = 0U;
  tog_window_ = 0U;
}

void CH32EndpointOtgHs::CloseHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (GetDirection() == Direction::IN)
  {
    *TxCtrl(GetNumber()) = USBHS_UEP_T_RES_NAK;
    Enable(GetNumber(), USBHS_UEP0_T_EN, false);
    iso_in_ = false;
    iso_loaded_ = false;
  }
  else
  {
    *RxCtrl(GetNumber()) = USBHS_UEP_R_RES_NAK;
    Enable(GetNumber(), USBHS_UEP0_R_EN, false);
  }
  transfer_active_ = false;
  stop_failed_ = false;
  transfer_armed_ = 0U;
}

ErrorCode CH32EndpointOtgHs::StartHardware(const HwRequest& request, bool in_isr)
{
  UNUSED(in_isr);
  const EPNumber ep = GetNumber();
  const bool is_in = GetDirection() == Direction::IN;
  const bool is_ep0 = ep == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;
  const size_t mps = GetConfig().max_packet_size;

  if (request.length > mps && (mps & 3U) != 0U)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (is_ep0 && !is_in && request.length > mps)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  if (is_ep0 && !setup_held_ && (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
  {
    return ErrorCode::FAILED;
  }
  if (stop_failed_)
  {
    return ErrorCode::FAILED;
  }

  // UEPn_TX_LEN, TX_CTRL and RX_CTRL share one 32-bit word: arming OUT can drop a
  // concurrent IN auto-toggle. Snapshot IN toggle before the write if UIF_TRANSFER is
  // clear.
  CH32EndpointOtgHs* other = nullptr;
  uint8_t other_tog = 0U;
  if (!is_ep0 && !is_in && !iso)
  {
    other = map_[EPNumberToInt8(ep)][IN_IDX];
    if (other != nullptr && other->GetState() != State::DISABLED &&
        other->GetConfig().type != Type::ISOCHRONOUS)
    {
      other_tog = *TxCtrl(ep) & USBHS_UEP_T_TOG_MASK;
    }
    else
    {
      other = nullptr;
    }
  }
  const bool idle = (USBHSD->INT_FG & USBHS_UIF_TRANSFER) == 0U;

  transfer_requested_ = request.length;
  transfer_accumulated_ = 0U;
  transfer_cursor_ = request.data;
  transfer_remaining_ = 0U;
  transfer_armed_ = 0U;
  transfer_active_ = true;

  if (is_in && iso)
  {
    // Isochronous IN regs are written only right after a packet went out (see
    // OnIsoInSent).
    iso_loaded_ = false;
    if (iso_free_pass_ == pass_ && !IsoInSent())
    {
      LoadIsoIn();
    }
    return ErrorCode::OK;
  }

  if (is_in)
  {
    // Non-EP0 uses direct DMA; EP0 stages via ping-pong ep0_dma_[2] to avoid SETUP
    // overwrite.
    const size_t chunk = request.length > mps ? mps : request.length;
    if (!is_ep0)
    {
      SetDma(TxDma(ep), request.data);
    }
    else if (chunk != 0U)
    {
      if (!StageEp0InChunk(request.data, chunk))
      {
        transfer_active_ = false;
        transfer_armed_ = 0U;
        transfer_remaining_ = 0U;
        return ErrorCode::FAILED;
      }
    }
    transfer_armed_ = static_cast<uint16_t>(chunk);
    transfer_remaining_ = request.length - chunk;
    transfer_cursor_ += chunk;
    SetTxLen(ep, chunk);
    volatile uint8_t* ctrl = TxCtrl(ep);
    if (!is_ep0)
    {
      *ctrl = static_cast<uint8_t>((*ctrl & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK);
      tx_tog_armed_ = *ctrl & USBHS_UEP_T_TOG_MASK;
    }
    else
    {
      // EP0 IN flips software toggle on every start.
      *ctrl =
          static_cast<uint8_t>(USBHS_UEP_T_RES_ACK |
                               (*ctrl & ~(USBHS_UEP_T_RES_MASK | USBHS_UEP_T_TOG_MDATA)) |
                               (tog0_ ? USBHS_UEP_T_TOG_DATA1 : 0U));
      tog0_ = !tog0_;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      if (!setup_held_ && (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
      {
        *ctrl =
            static_cast<uint8_t>((*ctrl & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_NAK);
        SetTxLen(ep, 0U);
        tog0_ = !tog0_;
        transfer_active_ = false;
        transfer_armed_ = 0U;
        transfer_remaining_ = 0U;
        if (chunk != 0U)
        {
          ep0_setup_corrupted_ = true;
        }
        return ErrorCode::FAILED;
      }
    }
  }
  else
  {
    if (!is_ep0)
    {
      SetDma(RxDma(ep), request.data);
    }
    volatile uint8_t* ctrl = RxCtrl(ep);
    if (iso)
    {
      *ctrl =
          static_cast<uint8_t>(USBHS_UEP_R_RES_ACK |
                               (*ctrl & ~(USBHS_UEP_R_RES_MASK | USBHS_UEP_R_TOG_MDATA)));
    }
    else if (is_ep0 && request.length == 0U)
    {
      // Control status OUT always starts with DATA1.
      tog0_ = true;
      *ctrl =
          static_cast<uint8_t>(USBHS_UEP_R_RES_ACK |
                               (*ctrl & ~(USBHS_UEP_R_RES_MASK | USBHS_UEP_R_TOG_MDATA)) |
                               USBHS_UEP_R_TOG_DATA1);
    }
    else
    {
      // Re-arm ACK; EP0 data/bulk/interrupt toggles advance in completion path.
      *ctrl = static_cast<uint8_t>((*ctrl & ~USBHS_UEP_R_RES_MASK) | USBHS_UEP_R_RES_ACK);
    }
    if (is_ep0)
    {
      std::atomic_signal_fence(std::memory_order_seq_cst);
      if (!setup_held_ && (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
      {
        *ctrl =
            static_cast<uint8_t>((*ctrl & ~USBHS_UEP_R_RES_MASK) | USBHS_UEP_R_RES_NAK);
        transfer_active_ = false;
        return ErrorCode::FAILED;
      }
    }
  }

  if (other != nullptr && idle && (USBHSD->INT_FG & USBHS_UIF_TRANSFER) != 0U)
  {
    other->tog_window_ = static_cast<uint8_t>(TOG_WINDOW | other_tog);
  }
  return ErrorCode::OK;
}

void CH32EndpointOtgHs::RepairLostToggle()
{
  // Compare against recorded window or armed toggle; repair if hardware auto-toggle
  // dropped.
  const uint8_t before =
      tog_window_ != 0U ? static_cast<uint8_t>(tog_window_ & ~TOG_WINDOW) : tx_tog_armed_;
  tog_window_ = 0U;
  // Toggle must have moved after a good packet; flip if it stayed unchanged.
  volatile uint8_t* ctrl = TxCtrl(GetNumber());
  if ((*ctrl & USBHS_UEP_T_TOG_MASK) == before)
  {
    *ctrl = static_cast<uint8_t>(*ctrl ^ USBHS_UEP_T_TOG_DATA1);
  }
}

void CH32EndpointOtgHs::SnapshotEp0Head(uint8_t buf)
{
  const volatile uint8_t* p = ep0_dma_[buf];
  for (size_t i = 0U; i < sizeof(ep0_prev_head_); ++i)
  {
    ep0_prev_head_[i] = p[i];
  }
}

bool CH32EndpointOtgHs::Ep0HeadChanged(uint8_t buf)
{
  const volatile uint8_t* p = ep0_dma_[buf];
  for (size_t i = 0U; i < sizeof(ep0_prev_head_); ++i)
  {
    if (p[i] != ep0_prev_head_[i])
    {
      return true;
    }
  }
  return false;
}

bool CH32EndpointOtgHs::StageEp0InChunk(const void* data, size_t chunk)
{
  if (chunk == 0U)
  {
    return setup_held_ || (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) == 0U;
  }
  const uint8_t prev_buf = ep0_active_buf_;
  const uint8_t next_buf = static_cast<uint8_t>(prev_buf ^ 1U);
  // Check if a prior switch suffered a pre-EOP SETUP write into next_buf before mutating
  // it.
  if (ep0_switched_ && Ep0HeadChanged(next_buf))
  {
    ep0_setup_corrupted_ = true;
    ep0_switched_ = false;
    return false;
  }
  ep0_switched_ = false;
  // Snapshot prev_buf head before switching UEP0_DMA to catch pre-EOP SETUP DMA writes.
  SnapshotEp0Head(prev_buf);
  std::memcpy(ep0_dma_[next_buf], data, chunk);
  std::atomic_signal_fence(std::memory_order_seq_cst);
  if ((!setup_held_ && (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U) ||
      Ep0HeadChanged(prev_buf))
  {
    // UEP0_DMA still points to prev_buf, so the new SETUP remains intact there.
    return false;
  }
  USBHSD->UEP0_DMA = Address(ep0_dma_[next_buf]);
  ep0_active_buf_ = next_buf;
  ep0_switched_ = true;
  std::atomic_signal_fence(std::memory_order_seq_cst);
  if ((!setup_held_ && (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U) ||
      Ep0HeadChanged(prev_buf))
  {
    ep0_setup_corrupted_ = true;
    ep0_switched_ = false;
    return false;
  }
  return true;
}

ErrorCode CH32EndpointOtgHs::CopyEp0OutPayload(bool rx_len_suspect, uint16_t& rx_len)
{
  if (transfer_requested_ == 0U)
  {
    if (rx_len == 0U || rx_len_suspect || (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
    {
      rx_len = 0U;
      return ErrorCode::OK;
    }
    return ErrorCode::OUT_OF_RANGE;
  }
  if (rx_len_suspect || (USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
  {
    return ErrorCode::FAILED;
  }
  if (rx_len > transfer_requested_ || rx_len > SlotMemory().size_ ||
      rx_len > sizeof(ep0_dma_[0]))
  {
    return ErrorCode::OUT_OF_RANGE;
  }
  if (rx_len > 0U)
  {
    std::memcpy(SlotMemory().addr_, ep0_dma_[ep0_active_buf_], rx_len);
  }
  std::atomic_signal_fence(std::memory_order_seq_cst);
  if ((USBHSD->INT_FG & USBHS_UIF_SETUP_ACT) != 0U)
  {
    return ErrorCode::FAILED;
  }
  return ErrorCode::OK;
}

Endpoint::StopOutcome CH32EndpointOtgHs::StopHardware(bool in_isr)
{
  UNUSED(in_isr);
  // Request already retired after controller reset.
  if (!transfer_active_)
  {
    return {ErrorCode::ABORTED, 0U};
  }
  const EPNumber ep = GetNumber();
  const uint8_t n = EPNumberToInt8(ep);
  const bool is_in = GetDirection() == Direction::IN;

  if (iso_in_)
  {
    // Iso IN: hold if timed out; abort if unloaded; return OK if sent; retract if SIE
    // idle.
    if (stop_failed_)
    {
      return {ErrorCode::PENDING, 0U};
    }
    if (!iso_loaded_)
    {
      transfer_active_ = false;
      return {ErrorCode::ABORTED, 0U};
    }
    if (IsoInSent())
    {
      IdleIsoIn();
      transfer_active_ = false;
      return {ErrorCode::OK, transfer_requested_};
    }
    if (SieQuiet())
    {
      SetTxLen(ep, 0U);
      // Clear iso_loaded_ as soon as TX_LEN is zeroed so a trailing ZLP toggle is not
      // misread.
      iso_loaded_ = false;
      if (SieQuiet() && !IsoInSent())
      {
        IdleIsoIn();
        transfer_active_ = false;
        return {ErrorCode::ABORTED, 0U};
      }
    }
    BeginPending();
    return {ErrorCode::PENDING, 0U};
  }

  // 1) NAK applies from the next transaction; one on the wire completes.
  if (!stopping_)
  {
    const bool idle = (USBHSD->INT_FG & USBHS_UIF_TRANSFER) == 0U;
    SetResponse(is_in ? USBHS_UEP_T_RES_NAK : USBHS_UEP_R_RES_NAK);
    // Writing NAK can drop an IN auto-toggle if ACKed concurrently; redo if UIF_TRANSFER
    // rose across the write for this endpoint and its toggle did not move.
    if (is_in && idle && (USBHSD->INT_FG & USBHS_UIF_TRANSFER) != 0U &&
        (USBHSD->INT_ST & (USBHS_UIS_TOKEN_MASK | USBHS_UIS_ENDP_MASK)) ==
            (USBHS_UIS_TOKEN_IN | n) &&
        ep != EPNumber::EP0 && GetConfig().type != Type::ISOCHRONOUS && !InPacketAcked())
    {
      volatile uint8_t* ctrl = TxCtrl(ep);
      *ctrl = static_cast<uint8_t>(*ctrl ^ USBHS_UEP_T_TOG_DATA1);
    }
  }

  // 2) Do not spin on wire traffic; EP0 during SETUP_ACT already busy-NAKs all tokens.
  const bool at_setup = ep == EPNumber::EP0 && setup_held_;
  if (!at_setup && !SieQuiet())
  {
    BeginPending();
    return {ErrorCode::PENDING, 0U};
  }

  // 3) Collect latched completion for this endpoint; pend IRQ if it belongs to another.
  bool mine = false;
  bool setup_in_fg = false;
  bool rx_len_suspect = false;
  uint8_t int_st = 0U;
  uint16_t rx_len = 0U;
  if (!at_setup && !transfer_held_ && (USBHSD->INT_FG & USBHS_UIF_TRANSFER) != 0U)
  {
    const uint16_t fgst = *reinterpret_cast<volatile uint16_t*>(
        reinterpret_cast<uintptr_t>(&USBHSD->INT_FG));
    const uint8_t fg_before = static_cast<uint8_t>(fgst & 0x00FFU);
    int_st = static_cast<uint8_t>(fgst >> 8U);
    const uint8_t token = is_in ? USBHS_UIS_TOKEN_IN : USBHS_UIS_TOKEN_OUT;
    if ((int_st & USBHS_UIS_ENDP_MASK) == n && (int_st & USBHS_UIS_TOKEN_MASK) == token)
    {
      mine = true;
      rx_len = USBHSD->RX_LEN;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      setup_in_fg = (fg_before & USBHS_UIF_SETUP_ACT) != 0U;
      rx_len_suspect = ((fg_before | USBHSD->INT_FG) & USBHS_UIF_SETUP_ACT) != 0U;
      const bool iso_type = GetConfig().type == Type::ISOCHRONOUS;
      const bool is_dup = !setup_in_fg && !iso_type &&
                          (int_st & (USBHS_UIS_TOG_OK | USBHS_UIS_IS_NAK)) == 0U;
      if (ep != EPNumber::EP0 && !is_in && rx_len_suspect)
      {
        // Concurrent SETUP may overwrite shared RX_LEN; keep toggle valid and drop
        // length.
        if (!iso_type && !is_dup)
        {
          *RxCtrl(ep) = static_cast<uint8_t>(*RxCtrl(ep) ^ USBHS_UEP_R_TOG_DATA1);
        }
        mine = false;
      }
      USBHSD->INT_FG = USBHS_UIF_TRANSFER;
    }
    else
    {
      NVIC_SetPendingIRQ(USBHS_IRQn);
    }
  }
  bool ep0_out_of_range = false;
  if (ep == EPNumber::EP0 && !is_in && mine)
  {
    const ErrorCode copy_ec = CopyEp0OutPayload(rx_len_suspect, rx_len);
    if (copy_ec == ErrorCode::OUT_OF_RANGE)
    {
      mine = false;
      ep0_out_of_range = true;
    }
    else if (copy_ec != ErrorCode::OK)
    {
      mine = false;
    }
  }
  // Keep duplicate-resend classification from initial fgst snapshot.
  const StopOutcome outcome =
      ep0_out_of_range
          ? StopOutcome{ErrorCode::OUT_OF_RANGE, 0U}
          : SettleStop(
                {mine, (int_st & USBHS_UIS_IS_NAK) == 0U,
                 setup_in_fg || (int_st & (USBHS_UIS_TOG_OK | USBHS_UIS_IS_NAK)) != 0U,
                 rx_len},
                true);
  EndPending();
  transfer_active_ = false;
  return outcome;
}

Endpoint::StopOutcome CH32EndpointOtgHs::SettleStop(const StopEvent& event, bool flip_out)
{
  const bool mine = event.mine;
  const bool in_acked = event.in_acked;
  const bool out_tog_ok = event.out_tog_ok;
  const size_t rx_len = event.rx_len;
  const EPNumber ep = GetNumber();
  const bool is_ep0 = ep == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;
  if (iso_in_)
  {
    // Loaded iso IN sent: OnIsoInSent updates regs; unsent: retract (SIE is free).
    const bool sent = iso_loaded_ && IsoInSent();
    IdleIsoIn();
    return {sent ? ErrorCode::OK : ErrorCode::ABORTED, sent ? transfer_requested_ : 0U};
  }
  if (GetDirection() == Direction::IN)
  {
    const bool auto_tog = !is_ep0 && !iso;
    const bool acked = (mine && in_acked) || (auto_tog && InPacketAcked());
    if (auto_tog && acked)
    {
      RepairLostToggle();
    }
    const size_t confirmed = transfer_requested_ - transfer_remaining_ -
                             (acked ? 0U : static_cast<size_t>(transfer_armed_));
    return {(acked && transfer_remaining_ == 0U) ? ErrorCode::OK : ErrorCode::ABORTED,
            confirmed};
  }

  // OUT completion is a whole packet already written to the slot.
  bool done = false;
  if (mine)
  {
    bool tog_ok = true;
    if (is_ep0)
    {
      if (rx_len > 0U)
      {
        *RxCtrl(ep) = static_cast<uint8_t>(*RxCtrl(ep) ^ USBHS_UEP_R_TOG_DATA1);
      }
    }
    else if (!iso)
    {
      tog_ok = out_tog_ok;
      if (tog_ok && flip_out)
      {
        *RxCtrl(ep) = static_cast<uint8_t>(*RxCtrl(ep) ^ USBHS_UEP_R_TOG_DATA1);
      }
    }
    if (tog_ok)
    {
      const size_t mps = GetConfig().max_packet_size;
      transfer_accumulated_ += rx_len;
      done = transfer_accumulated_ >= transfer_requested_ || rx_len < mps || iso;
    }
  }
  return {done ? ErrorCode::OK : ErrorCode::ABORTED, transfer_accumulated_};
}

void CH32EndpointOtgHs::BeginPending()
{
  if (stopping_)
  {
    return;
  }
  stopping_ = true;
  stop_us_ = static_cast<uint32_t>(Timebase::GetMicroseconds());
  ++pending_stops_;
  // 等待已在运行时返回 BUSY：它结束后的那一轮也会查到这个停止。
  // BUSY while the wait already runs: the pass after it ends checks this stop as well.
  (void)tick_->Start(1U, 1U);
}

void CH32EndpointOtgHs::EndPending()
{
  if (!stopping_)
  {
    return;
  }
  stopping_ = false;
  --pending_stops_;
}

void CH32EndpointOtgHs::FinishStop(bool in_isr, const StopOutcome& outcome)
{
  EndPending();
  transfer_active_ = false;
  OnHardwareComplete(in_isr, outcome.actual, outcome.result);
}

void CH32EndpointOtgHs::FinishQuietStops(bool in_isr, bool force, bool only_ep0)
{
  if (pending_stops_ == 0U)
  {
    return;
  }
  // Wait if a transfer event is pending; read SIE before INT_FG so new flags are caught.
  if (!force && (!SieQuiet() || (USBHSD->INT_FG & USBHS_UIF_TRANSFER) != 0U))
  {
    return;
  }
  for (uint8_t n = 0U; n < (only_ep0 ? 1U : EP_OTG_HS_MAX_SIZE); ++n)
  {
    for (CH32EndpointOtgHs* ep : map_[n])
    {
      if (ep != nullptr && ep->stopping_)
      {
        if (!force && ep->iso_in_)
        {
          if (ep->IsoInSent())
          {
            ep->OnIsoInSent(in_isr);
            continue;
          }
          if (ep->iso_loaded_)
          {
            SetTxLen(ep->GetNumber(), 0U);
            ep->iso_loaded_ = false;
            if (!SieQuiet() || ep->IsoInSent())
            {
              continue;
            }
          }
        }
        ep->FinishStop(in_isr, ep->SettleStop({}, false));
      }
    }
  }
}

void CH32EndpointOtgHs::AgeStops(bool in_isr)
{
  if (pending_stops_ == 0U)
  {
    return;
  }
  const uint32_t now = static_cast<uint32_t>(Timebase::GetMicroseconds());
  for (auto& pair : map_)
  {
    for (CH32EndpointOtgHs* ep : pair)
    {
      if (ep == nullptr || !ep->stopping_)
      {
        continue;
      }
      const uint32_t timeout_us = ep->iso_in_ ? ISO_STOP_TIMEOUT_US : STOP_AGE_US;
      if (static_cast<uint32_t>(now - ep->stop_us_) < timeout_us)
      {
        continue;
      }
      if (ep->iso_in_)
      {
        if (ep->IsoInSent())
        {
          ep->OnIsoInSent(in_isr);
        }
        else
        {
          // Latch stop_failed_ and keep slot pinned until controller reset.
          ep->stop_failed_ = true;
          ep->EndPending();
          ep->OnHardwareComplete(in_isr, 0U, ErrorCode::TIMEOUT);
        }
      }
      else
      {
        ep->FinishStop(in_isr, ep->SettleStop({}, false));
      }
    }
  }
  if (pending_stops_ != 0U)
  {
    (void)tick_->Start(1U, 1U);
  }
}

ErrorCode CH32EndpointOtgHs::StallHardware(bool in_isr)
{
  UNUSED(in_isr);
  SetResponse(GetDirection() == Direction::IN ? USBHS_UEP_T_RES_STALL
                                              : USBHS_UEP_R_RES_STALL);
  return ErrorCode::OK;
}

ErrorCode CH32EndpointOtgHs::ClearStallHardware(bool in_isr)
{
  UNUSED(in_isr);
  if (GetNumber() == EPNumber::EP0)
  {
    // Next SETUP already reset EP0 to NAK/DATA1.
    return ErrorCode::OK;
  }
  // Reset toggle to DATA0; defer within event pass or if an ACKed IN awaits delivery.
  const bool in_acked = GetDirection() == Direction::IN && InPacketAcked();
  if (setup_held_ || transfer_held_ || in_acked)
  {
    clear_tog_pending_ |=
        1U << (2U * EPNumberToInt8(GetNumber()) + static_cast<uint8_t>(GetDirection()));
    return ErrorCode::OK;
  }
  ApplyClearToggle();
  return ErrorCode::OK;
}

void CH32EndpointOtgHs::ApplyClearToggle()
{
  if (GetDirection() == Direction::IN)
  {
    // Keep auto-toggle on; arm as DATA0 and void tog_window_.
    volatile uint8_t* ctrl = TxCtrl(GetNumber());
    uint8_t res = *ctrl & USBHS_UEP_T_RES_MASK;
    if (res == USBHS_UEP_T_RES_STALL)
    {
      res = USBHS_UEP_T_RES_NAK;
    }
    *ctrl = static_cast<uint8_t>(res | USBHS_UEP_T_TOG_AUTO | USBHS_UEP_T_TOG_DATA0);
    tx_tog_armed_ = USBHS_UEP_T_TOG_DATA0;
    tog_window_ = 0U;
  }
  else
  {
    volatile uint8_t* ctrl = RxCtrl(GetNumber());
    uint8_t res = *ctrl & USBHS_UEP_R_RES_MASK;
    if (res == USBHS_UEP_R_RES_STALL)
    {
      res = USBHS_UEP_R_RES_NAK;
    }
    *ctrl = static_cast<uint8_t>(
        (*ctrl & ~(USBHS_UEP_R_RES_MASK | USBHS_UEP_R_TOG_MASK)) | res);
  }
}

void CH32EndpointOtgHs::FinishClearToggles()
{
  if (clear_tog_pending_ == 0U)
  {
    return;
  }
  const uint32_t pending = clear_tog_pending_;
  clear_tog_pending_ = 0U;
  for (uint8_t n = 1U; n < EP_OTG_HS_MAX_SIZE; ++n)
  {
    for (uint8_t d = 0U; d < 2U; ++d)
    {
      CH32EndpointOtgHs* ep = map_[n][d];
      // Latched IN completions already settled above while SETUP_ACT/INT_BUSY held off
      // new traffic.
      if (ep != nullptr && (pending & (1U << (2U * n + d))) != 0U)
      {
        ep->ApplyClearToggle();
      }
    }
  }
}

Endpoint::HwLimits CH32EndpointOtgHs::HardwareLimits(Direction direction, Type type) const
{
  UNUSED(direction);
  // Manual 22.2.2 (p.340): EP0 max 64 B, others 1024 B (INT 64 / ISO 1023
  // board-verified).
  switch (type)
  {
    case Type::CONTROL:
      return {64U, 1U, SIZE_MAX};
    case Type::ISOCHRONOUS:
      return {1023U, 1U, SIZE_MAX};
    case Type::BULK:
      return {512U, SIZE_MAX, SIZE_MAX};
    case Type::INTR:
      return {64U, SIZE_MAX, SIZE_MAX};
  }
  return {};
}

bool CH32EndpointOtgHs::InPacketAcked() const
{
  if (!transfer_active_ || GetDirection() != Direction::IN ||
      GetNumber() == EPNumber::EP0 || iso_in_)
  {
    return false;
  }
  return (*TxCtrl(GetNumber()) & USBHS_UEP_T_TOG_MASK) != tx_tog_armed_;
}

bool CH32EndpointOtgHs::IsoInSent() const
{
  return (*TxCtrl(GetNumber()) & USBHS_UEP_T_TOG_MASK) != tx_tog_armed_;
}

void CH32EndpointOtgHs::IdleIsoIn()
{
  const EPNumber ep = GetNumber();
  SetTxLen(ep, 0U);
  *TxCtrl(ep) = USBHS_UEP_T_RES_ACK | USBHS_UEP_T_TOG_AUTO | USBHS_UEP_T_TOG_DATA0;
  tx_tog_armed_ = USBHS_UEP_T_TOG_DATA0;
  iso_loaded_ = false;
}

void CH32EndpointOtgHs::LoadIsoIn()
{
  const EPNumber ep = GetNumber();
  *TxDma(ep) = Address(transfer_cursor_);
  SetTxLen(ep, transfer_requested_);
  *TxCtrl(ep) = USBHS_UEP_T_RES_ACK | USBHS_UEP_T_TOG_AUTO | USBHS_UEP_T_TOG_DATA0;
  tx_tog_armed_ = USBHS_UEP_T_TOG_DATA0;
  iso_loaded_ = true;
}

void CH32EndpointOtgHs::OnIsoInSent(bool in_isr)
{
  const bool sent = iso_loaded_;
  iso_free_pass_ = pass_;
  // Reset regs to idle first; core may start next request inside OnHardwareComplete.
  IdleIsoIn();
  if (!transfer_active_)
  {
    return;
  }
  if (stopping_)
  {
    FinishStop(in_isr, {sent ? ErrorCode::OK : ErrorCode::ABORTED,
                        sent ? transfer_requested_ : 0U});
    return;
  }
  if (sent)
  {
    transfer_active_ = false;
    OnHardwareComplete(in_isr, transfer_requested_);
    return;
  }
  // Previous packet was a ZLP; load the waiting request now.
  LoadIsoIn();
}

void CH32EndpointOtgHs::ServiceIsoIn(bool in_isr)
{
  for (uint8_t i = 1U; i < EP_OTG_HS_MAX_SIZE; ++i)
  {
    CH32EndpointOtgHs* ep_in = map_[i][IN_IDX];
    if (ep_in != nullptr && ep_in->iso_in_ && !ep_in->stop_failed_ && ep_in->IsoInSent())
    {
      ep_in->OnIsoInSent(in_isr);
    }
  }
}

void CH32EndpointOtgHs::CompleteAckedInPackets(bool in_isr)
{
  // INT_ST only holds the latest transaction (a subsequent NAKed IN overwrites it), so
  // scan IN endpoint toggles on every UIF_TRANSFER.
  for (uint8_t i = 1U; i < EP_OTG_HS_MAX_SIZE; ++i)
  {
    CH32EndpointOtgHs* ep_in = map_[i][IN_IDX];
    if (ep_in != nullptr && ep_in->InPacketAcked())
    {
      ep_in->TransferComplete(in_isr, 0U, true);
    }
  }
}

void CH32EndpointOtgHs::FailOutOnSetupRace(bool in_isr)
{
  // Concurrent SETUP overwrote shared RX_LEN: keep toggle aligned and fail/abort.
  if (GetConfig().type != Type::ISOCHRONOUS)
  {
    const EPNumber ep = GetNumber();
    *RxCtrl(ep) = static_cast<uint8_t>(*RxCtrl(ep) ^ USBHS_UEP_R_TOG_DATA1);
  }
  if (!transfer_active_)
  {
    return;
  }
  SetResponse(USBHS_UEP_R_RES_NAK);
  const bool stopping = stopping_;
  EndPending();
  transfer_active_ = false;
  OnHardwareComplete(in_isr, transfer_accumulated_,
                     stopping ? ErrorCode::ABORTED : ErrorCode::FAILED);
}

void CH32EndpointOtgHs::TransferComplete(bool in_isr, size_t size, bool tog_ok)
{
  const EPNumber ep = GetNumber();
  const bool is_in = GetDirection() == Direction::IN;
  const bool is_ep0 = ep == EPNumber::EP0;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;

  // Flip software OUT toggle on TOG_OK even with no request in flight; ignore TOG_OK=0
  // resend.
  if (!is_in && !is_ep0 && !iso && tog_ok)
  {
    *RxCtrl(ep) = static_cast<uint8_t>(*RxCtrl(ep) ^ USBHS_UEP_R_TOG_DATA1);
  }
  if (!transfer_active_ || iso_in_)
  {
    return;
  }
  if (stopping_)
  {
    // Completion while stop is pending ends the stop (OUT toggle already flipped above).
    FinishStop(in_isr, SettleStop({true, true, tog_ok, size}, false));
    return;
  }

  if (is_in)
  {
    if (!is_ep0 && !iso)
    {
      RepairLostToggle();
    }
    const size_t mps = GetConfig().max_packet_size;
    if (transfer_remaining_ > 0U)
    {
      const size_t chunk = transfer_remaining_ > mps ? mps : transfer_remaining_;
      if (is_ep0)
      {
        if (!StageEp0InChunk(transfer_cursor_, chunk))
        {
          SetResponse(USBHS_UEP_T_RES_NAK);
          SetTxLen(ep, 0U);
          transfer_active_ = false;
          transfer_armed_ = 0U;
          OnHardwareComplete(in_isr, 0U, ErrorCode::FAILED);
          return;
        }
      }
      else
      {
        SetDma(TxDma(ep), transfer_cursor_);
      }
      SetTxLen(ep, chunk);
      transfer_armed_ = static_cast<uint16_t>(chunk);
      transfer_cursor_ += chunk;
      transfer_remaining_ -= chunk;
      SetResponse(USBHS_UEP_T_RES_ACK);
      tx_tog_armed_ = *TxCtrl(ep) & USBHS_UEP_T_TOG_MASK;
      return;
    }
    SetResponse(USBHS_UEP_T_RES_NAK);
    transfer_active_ = false;
    transfer_armed_ = 0U;
    OnHardwareComplete(in_isr, transfer_requested_);
    return;
  }

  if (is_ep0)
  {
    // 不把 EP0 OUT 留在 ACK：核心处理完这个包后才挂下一个。收到数据的包推进一次 toggle
    // （多包 OUT 数据阶段在这里推进）。
    // EP0 OUT is not left at ACK: the core arms the next packet after handling this
    // one. A packet with data advances the toggle once (the multi-packet OUT data stage
    // advances here).
    volatile uint8_t* ctrl = RxCtrl(ep);
    const uint8_t tog = size > 0U ? USBHS_UEP_R_TOG_DATA1 : 0U;
    *ctrl = static_cast<uint8_t>(((*ctrl ^ tog) & ~USBHS_UEP_R_RES_MASK) |
                                 USBHS_UEP_R_RES_NAK);
    transfer_active_ = false;
    OnHardwareComplete(in_isr, size);
    return;
  }

  if (!iso && !tog_ok)
  {
    // toggle 不符：主机重发了已收下的包（它没收到 ACK）。丢掉它，原样重新挂接收。
    // Toggle mismatch: the host resent a packet already taken (it missed the ACK). Drop
    // it and arm the receive again as it was.
    SetResponse(USBHS_UEP_R_RES_ACK);
    return;
  }

  if (!iso)
  {
    // 批量和中断：RX DMA 逐包推进，收满或短包时整个请求完成一次。
    // Bulk and interrupt: the RX DMA advances per packet and the request completes once
    // when full or on a short packet.
    transfer_accumulated_ += size;
    if (transfer_accumulated_ < transfer_requested_ &&
        size == GetConfig().max_packet_size)
    {
      transfer_cursor_ += size;
      *RxDma(ep) = Address(transfer_cursor_);
      return;
    }
  }
  else
  {
    transfer_accumulated_ = size;
  }
  SetResponse(USBHS_UEP_R_RES_NAK);
  transfer_active_ = false;
  OnHardwareComplete(in_isr, transfer_accumulated_);
}

#endif  // LIBXR_CH32_HAS_USBHS

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
