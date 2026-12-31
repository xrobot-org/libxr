// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include <atomic>
#include <cstring>

#include "ch32_interrupt_guard.h"
#include "ch32_usb_dev.hpp"
#include "ch32_usb_rcc.hpp"
#include "timebase.hpp"

using namespace LibXR;

#if LIBXR_CH32_HAS_USBHS

namespace
{

using Ep = CH32EndpointOtgHs;
using Endpoint = USB::Endpoint;

constexpr uint8_t OUT_IDX = static_cast<uint8_t>(Endpoint::Direction::OUT);
constexpr uint8_t IN_IDX = static_cast<uint8_t>(Endpoint::Direction::IN);

void ClearPendingOtgHsInterrupts()
{
  while (true)
  {
    const uint8_t flags = USBHSD->INT_FG;
    if (flags == 0U)
    {
      break;
    }
    USBHSD->INT_FG = flags;
  }
}

RawData At(const std::initializer_list<RawData>& list, size_t index)
{
  return index < list.size() ? list.begin()[index] : RawData{nullptr, 0U};
}

}  // namespace

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" LIBXR_CH32_WCH_FAST_ISR void USBHS_IRQHandler(void)
{
  CH32USBOtgHS* usb = CH32USBOtgHS::self_;
  if (usb == nullptr)
  {
    ClearPendingOtgHsInterrupts();
    return;
  }
  usb->OnControllerInterrupt();
}

CH32USBOtgHS::CH32USBOtgHS(const std::initializer_list<RawData>& rx_ep_cfgs,
                           const std::initializer_list<RawData>& tx_ep_cfgs, uint16_t vid,
                           uint16_t pid, uint16_t bcd, const Languages& languages,
                           const Configs& configs, ConstRawData uid,
                           std::optional<uint8_t> irq_priority)
    : USB::DeviceCore(*this, AddEndpoints(*this, rx_ep_cfgs, tx_ep_cfgs),
                      USB::USBSpec::USB_2_1, USB::Speed::HIGH,
                      USB::DeviceDescriptor::PacketSize0::SIZE_64, vid, pid, bcd,
                      languages, configs, uid),
      tick_(TickCheck, TickDone, this)
{
  Ep::tick_ = &tick_;
  // Establish clocks, detached quiet state, instance registration and NVIC enable at
  // construction so the first Start()/Init() can always wake the owner.
  CH32UsbRcc::ConfigureUsb48M();
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
  NVIC_DisableIRQ(USBHS_IRQn);
  USBHSD->CONTROL = USBHS_UC_CLR_ALL | USBHS_UC_RESET_SIE;
  USBHSD->CONTROL = 0U;
  USBHSD->INT_EN = 0U;
  ClearPendingOtgHsInterrupts();
  self_ = this;
  if (irq_priority.has_value())
  {
    NVIC_SetPriority(USBHS_IRQn, *irq_priority);
  }
  NVIC_EnableIRQ(USBHS_IRQn);
}

bool CH32USBOtgHS::TickCheck(void* arg)
{
  UNUSED(arg);
  return true;
}

void CH32USBOtgHS::TickDone(void* arg, ErrorCode result)
{
  UNUSED(result);
  // Pend USB IRQ only; AgeStops and ReportFrame run at the end of ServiceHardware.
  static_cast<CH32USBOtgHS*>(arg)->RequestPoll(true);
}

USB::EndpointPool& CH32USBOtgHS::AddEndpoints(CH32USBOtgHS& self,
                                              const std::initializer_list<RawData>& rx,
                                              const std::initializer_list<RawData>& tx)
{
  const size_t count = rx.size() > tx.size() ? rx.size() : tx.size();
  REQUIRE(count > 0U && count <= Ep::EP_OTG_HS_MAX_SIZE);

  // EP0 directions share UEP0_DMA and one 64 B block.
  const RawData rx0 = At(rx, 0U);
  const RawData tx0 = At(tx, 0U);
  REQUIRE(rx0.addr_ != nullptr && rx0.addr_ == tx0.addr_ && rx0.size_ >= 64U);
  USB::EndpointPool& pool = self;
  auto* out0 = new Ep(Endpoint::EPNumber::EP0, Endpoint::Direction::OUT, rx0);
  auto* in0 = new Ep(Endpoint::EPNumber::EP0, Endpoint::Direction::IN, rx0);
  pool.SetEndpoint0(in0, out0);
  const ErrorCode out0_result = self.Register(*out0);
  REQUIRE(out0_result == ErrorCode::OK);
  const ErrorCode in0_result = self.Register(*in0);
  REQUIRE(in0_result == ErrorCode::OK);

  Endpoint::EPNumber number = Endpoint::EPNumber::EP1;
  for (size_t i = 1U; i < count; ++i, number = Endpoint::NextEPNumber(number))
  {
    const RawData blocks[2] = {At(rx, i), At(tx, i)};
    const Endpoint::Direction dirs[2] = {Endpoint::Direction::OUT,
                                         Endpoint::Direction::IN};
    for (size_t d = 0U; d < 2U; ++d)
    {
      if (blocks[d].addr_ == nullptr)
      {
        continue;
      }
      REQUIRE(blocks[d].size_ >= 64U);
      auto* ep = new Ep(number, dirs[d], blocks[d]);
      const ErrorCode put_result = pool.Put(ep);
      REQUIRE(put_result == ErrorCode::OK);
      const ErrorCode reg_result = self.Register(*ep);
      REQUIRE(reg_result == ErrorCode::OK);
    }
  }
  return pool;
}

USB::Speed CH32USBOtgHS::ReadBusSpeed()
{
  return (USBHSD->SPEED_TYPE & USBHS_USB_SPEED_TYPE) == USBHS_USB_SPEED_HIGH
             ? USB::Speed::HIGH
             : USB::Speed::FULL;
}

void CH32USBOtgHS::ResetEp0(uint8_t rx_res)
{
  Ep::map_[0][OUT_IDX]->tog0_ = true;
  Ep::map_[0][IN_IDX]->tog0_ = true;
  USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_NAK;
  USBHSD->UEP0_RX_CTRL = static_cast<uint8_t>(USBHS_UEP_R_TOG_DATA1 | rx_res);
}

void CH32USBOtgHS::ServiceHardware(bool in_isr)
{
  ++Ep::pass_;
  while (true)
  {
    const uint16_t fgst = *reinterpret_cast<volatile uint16_t*>(
        reinterpret_cast<uintptr_t>(&USBHSD->INT_FG));
    const uint8_t flags = static_cast<uint8_t>(fgst & 0x00FFU);
    const uint8_t int_st = static_cast<uint8_t>(fgst >> 8U);
    const uint16_t rx_len = USBHSD->RX_LEN;
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const bool setup_in_flags = (flags & USBHS_UIF_SETUP_ACT) != 0U;
    const bool bus_rst = (flags & USBHS_UIF_BUS_RST) != 0U;
    const bool rx_len_suspect = ((flags | USBHSD->INT_FG) & USBHS_UIF_SETUP_ACT) != 0U;
    if (flags == 0U)
    {
      break;
    }
    USB::SetupPacket setup{};
    if (setup_in_flags)
    {
      if (Ep::ep0_switched_ &&
          Ep::Ep0HeadChanged(static_cast<uint8_t>(Ep::ep0_active_buf_ ^ 1U)))
      {
        Ep::ep0_setup_corrupted_ = true;
      }
      if (!Ep::ep0_setup_corrupted_)
      {
        // Copy SETUP out of ep0_dma_ first before subsequent EP0 completions run.
        std::memcpy(&setup, Ep::ep0_dma_[Ep::ep0_active_buf_], sizeof(setup));
      }
    }
    // Hold UIF_TRANSFER until end of round (INT_BUSY NAKs other traffic); ignore if
    // BUS_RST.
    const bool transfer = !bus_rst && (flags & USBHS_UIF_TRANSFER) != 0U;
    Ep::transfer_held_ = transfer;
    const uint8_t token = int_st & USBHS_UIS_TOKEN_MASK;
    const uint8_t ep_num = int_st & USBHS_UIS_ENDP_MASK;
    const bool ep0_event = transfer && ep_num == 0U &&
                           (token == USBHS_UIS_TOKEN_IN || token == USBHS_UIS_TOKEN_OUT);

    // 1) Bus reset: finish pending stops and reset core before ResetEp0.
    if (bus_rst)
    {
      USBHSD->DEV_AD = 0U;
      // No bus traffic during reset: finish pending stops before reporting reset.
      Ep::FinishQuietStops(in_isr, true, false);
      Ep::ep0_setup_corrupted_ = false;
      Ep::ep0_switched_ = false;
      OnBusReset(in_isr, ReadBusSpeed());
      ResetEp0(USBHS_UEP_R_RES_ACK);
      setup_since_reset_ = true;
      suspended_ = false;
    }

    // 2) Deliver EP0 completions before SETUP (ordering contract; avoids double toggle).
    if (ep0_event)
    {
      // UIF_TRANSFER only sets on completed transfers; IS_NAK may be set by a later NAKed
      // token.
      if (token == USBHS_UIS_TOKEN_OUT)
      {
        // Re-check UIF_SETUP_ACT around copying EP0 OUT payload; 0-byte status ignores
        // RX_LEN.
        Ep* out0 = Ep::map_[0][OUT_IDX];
        if (out0->transfer_active_)
        {
          uint16_t len = rx_len;
          const ErrorCode copy_ec = out0->CopyEp0OutPayload(rx_len_suspect, len);
          if (copy_ec == ErrorCode::OK)
          {
            out0->TransferComplete(in_isr, len, true);
          }
          else
          {
            const ErrorCode report_ec =
                (copy_ec == ErrorCode::OUT_OF_RANGE)
                    ? ErrorCode::OUT_OF_RANGE
                    : (out0->stopping_ ? ErrorCode::ABORTED : ErrorCode::FAILED);
            if (copy_ec == ErrorCode::OUT_OF_RANGE)
            {
              out0->SetResponse(USBHS_UEP_R_RES_NAK);
            }
            out0->EndPending();
            out0->transfer_active_ = false;
            out0->OnHardwareComplete(in_isr, 0U, report_ec);
          }
        }
      }
      else
      {
        Ep::map_[0][IN_IDX]->TransferComplete(in_isr, 0U, true);
      }
    }

    // 3) Settle data endpoint completions before SETUP.
    if (transfer && !ep0_event)
    {
      if (token == USBHS_UIS_TOKEN_OUT && Ep::map_[ep_num][OUT_IDX] != nullptr)
      {
        Ep* out_ep = Ep::map_[ep_num][OUT_IDX];
        // When SETUP_ACT was clear in fgst, int_st still identifies duplicate resends.
        const bool is_dup = !setup_in_flags &&
                            out_ep->GetConfig().type != Endpoint::Type::ISOCHRONOUS &&
                            (int_st & (USBHS_UIS_TOG_OK | USBHS_UIS_IS_NAK)) == 0U;
        if (is_dup)
        {
          out_ep->TransferComplete(in_isr, 0U, false);
        }
        else if (rx_len_suspect)
        {
          // Shared RX_LEN may be overwritten by a concurrent SETUP; fail rather than
          // guessing.
          out_ep->FailOutOnSetupRace(in_isr);
        }
        else
        {
          // With IS_NAK set (later token rewrote INT_ST), TOG_OK is untrusted; treat as
          // valid.
          out_ep->TransferComplete(
              in_isr, rx_len, (int_st & (USBHS_UIS_TOG_OK | USBHS_UIS_IS_NAK)) != 0U);
        }
      }
      else if (token == USBHS_UIS_TOKEN_IN && Ep::map_[ep_num][IN_IDX] != nullptr &&
               (int_st & USBHS_UIS_IS_NAK) == 0U)
      {
        // Isochronous IN is dispatched by toggle scan in ServiceIsoIn, not INT_ST.
        Ep::map_[ep_num][IN_IDX]->TransferComplete(in_isr, 0U, true);
      }
    }
    if (transfer)
    {
      Ep::CompleteAckedInPackets(in_isr);
      // Isochronous IN scans hardware toggle bits instead of INT_ST (which other traffic
      // overwrites).
      Ep::ServiceIsoIn(in_isr);
    }

    // 4) SETUP: update speed if needed, reset EP0 to NAK, and hand over.
    if (setup_in_flags)
    {
      if (setup_since_reset_)
      {
        setup_since_reset_ = false;
        const USB::Speed speed = ReadBusSpeed();
        if (speed != GetSpeed())
        {
          OnBusReset(in_isr, speed);
        }
      }
      if (Ep::ep0_setup_corrupted_)
      {
        // Concurrent SETUP hit UEP0_DMA switch: inject reserved SetupPacket to trigger
        // STALL.
        Ep::ep0_setup_corrupted_ = false;
        setup = USB::SetupPacket{0x60U, 0U, 0U, 0U, 0U};
      }
      Ep::ep0_switched_ = false;
      // Set NAK and hold setup_held_ until round end so controller busy-NAKs all tokens.
      ResetEp0(USBHS_UEP_R_RES_NAK);
      Ep::setup_held_ = true;
      Ep::FinishQuietStops(in_isr, true, true);
      OnSetup(in_isr, setup);
      Ep::setup_held_ = false;
    }

    // Apply deferred clear-halt toggle resets after this round's completions.
    Ep::FinishClearToggles();

    // 5) Write 1 to clear the flags seen in this round.
    USBHSD->INT_FG = flags;
    Ep::transfer_held_ = false;
  }
  // Report suspend/resume from current MIS_ST after clearing flags (after
  // completions/SETUP).
  const bool suspended = (USBHSD->MIS_ST & USBHS_UMS_SUSPEND) != 0U;
  if (IsRunning() && suspended != suspended_)
  {
    suspended_ = suspended;
    if (suspended)
    {
      // Bus is idle: finish pending stops before reporting suspend.
      Ep::FinishQuietStops(in_isr, true, false);
      OnSuspend(in_isr);
    }
    else
    {
      OnResume(in_isr);
    }
  }
  // Settle quiescent or aged pending stops.
  Ep::FinishQuietStops(in_isr, false, false);
  Ep::AgeStops(in_isr);
  if (IsRunning() && !suspended_)
  {
    ReportFrame(in_isr);
    // Lower bound 0 pends the IRQ on the next tick (~1 ms/pass).
    (void)tick_.Start(0U, 1U);
  }
}

void CH32USBOtgHS::ReportFrame(bool in_isr)
{
  const uint16_t raw = USBHSD->FRAME_NO & FRAME_NO_MASK;
  if (raw == last_frame_no_)
  {
    return;
  }
  last_frame_no_ = raw;
  // High 3 bits (microframe) are invalid at full speed.
  const bool high = GetSpeed() == USB::Speed::HIGH;
  OnStartOfFrame(in_isr, static_cast<uint16_t>(raw & 0x07FFU),
                 high ? static_cast<uint8_t>(raw >> 13U) : uint8_t{0xFFU});
}

void CH32USBOtgHS::MaskInterrupt() { NVIC_DisableIRQ(USBHS_IRQn); }

void CH32USBOtgHS::UnmaskInterrupt() { NVIC_EnableIRQ(USBHS_IRQn); }

bool CH32USBOtgHS::PendInterrupt()
{
  NVIC_SetPendingIRQ(USBHS_IRQn);
  return true;
}

void CH32USBOtgHS::SetAddress(uint8_t address, AddressStage stage)
{
  if (stage == AddressStage::STATUS_COMPLETE)
  {
    USBHSD->DEV_AD = address;
  }
}

void CH32USBOtgHS::OnControlReady() { USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_RES_ACK; }

void CH32USBOtgHS::SetUpController()
{
  USBHSD->CONTROL = USBHS_UC_CLR_ALL | USBHS_UC_RESET_SIE;
  USBHSD->CONTROL &= ~USBHS_UC_RESET_SIE;
  USBHSD->HOST_CTRL = USBHS_UH_PHY_SUSPENDM;
  USBHSD->CONTROL = USBHS_UC_DMA_EN | USBHS_UC_INT_BUSY | USBHS_UC_SPEED_HIGH;
  // Keep SOF IRQ off (it sets UIF_TRANSFER and overwrites INT_ST); report SOF via
  // FRAME_NO.
  USBHSD->INT_EN =
      USBHS_UIE_SETUP_ACT | USBHS_UIE_TRANSFER | USBHS_UIE_DETECT | USBHS_UIE_SUSPEND;
  USBHSD->DEV_AD = 0U;
  Ep::InitHardware();
  USBHSD->CONTROL |= USBHS_UC_DEV_PU_EN;
}

void CH32USBOtgHS::StartController(bool in_isr)
{
  UNUSED(in_isr);
  if ((USBHSD->CONTROL & USBHS_UC_DEV_PU_EN) == 0U)
  {
    SetUpController();
  }
}

USB::HaltResult CH32USBOtgHS::HaltController(bool in_isr)
{
  UNUSED(in_isr);
  // SIE reset halts all endpoint DMA; void active requests and pending stops.
  USBHSD->CONTROL = USBHS_UC_CLR_ALL | USBHS_UC_RESET_SIE;
  USBHSD->CONTROL = 0U;
  USBHSD->INT_EN = 0U;
  for (auto& pair : Ep::map_)
  {
    for (Ep* ep : pair)
    {
      if (ep != nullptr)
      {
        ep->transfer_active_ = false;
        ep->stopping_ = false;
        ep->stop_failed_ = false;
        ep->iso_loaded_ = false;
      }
    }
  }
  Ep::pending_stops_ = 0U;
  Ep::ep0_setup_corrupted_ = false;
  Ep::ep0_switched_ = false;
  suspended_ = false;
  last_frame_no_ = UINT32_MAX;
  setup_since_reset_ = false;
  detach_.Arm();
  return USB::HaltResult::QUIESCENT;
}

#endif  // LIBXR_CH32_HAS_USBHS

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
