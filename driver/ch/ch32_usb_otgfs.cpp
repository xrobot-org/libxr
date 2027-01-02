// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include <cstring>

#include "ch32_interrupt_guard.h"
#include "ch32_usb_dev.hpp"
#include "ch32_usb_rcc.hpp"
#include "timebase.hpp"

using namespace LibXR;

#if defined(USBFSD)

namespace
{

using Ep = CH32EndpointOtgFs;
using Endpoint = USB::Endpoint;

constexpr uint8_t OUT_IDX = static_cast<uint8_t>(Endpoint::Direction::OUT);
constexpr uint8_t IN_IDX = static_cast<uint8_t>(Endpoint::Direction::IN);

// Max merged isochronous completions delivered per round (both dirs of one EP).
constexpr uint8_t MERGED_EVENTS_MAX = 2U;

// Device-mode clearable interrupt flags (write 1 to clear).
constexpr uint8_t OTG_FS_CLEARABLE_MASK = USBFS_UIF_FIFO_OV | USBFS_UIF_HST_SOF |
                                          USBFS_UIF_SUSPEND | USBFS_UIF_TRANSFER |
                                          USBFS_UIF_DETECT | USBFS_UIF_BUS_RST;

constexpr size_t SHARED_SLOT_SIZE = 64U;

uint8_t* AllocateSlot(size_t size)
{
  constexpr uintptr_t ALIGN = 4U;
  auto* raw = new uint8_t[size + ALIGN - 1U]();
  return reinterpret_cast<uint8_t*>((reinterpret_cast<uintptr_t>(raw) + ALIGN - 1U) &
                                    ~(ALIGN - 1U));
}

void ClearPendingOtgFsInterrupts()
{
  while (true)
  {
    const uint8_t pending = USBFSD->INT_FG & OTG_FS_CLEARABLE_MASK;
    if (pending == 0U)
    {
      break;
    }
    USBFSD->INT_FG = pending;
  }
}

RawData At(const std::initializer_list<RawData>& list, size_t index)
{
  return index < list.size() ? list.begin()[index] : RawData{nullptr, 0U};
}

void AddEp(USB::EndpointPool& pool, CH32USBOtgFS& self, Ep* ep)
{
  const ErrorCode put_result = pool.Put(ep);
  REQUIRE(put_result == ErrorCode::OK);
  const ErrorCode reg_result = self.Register(*ep);
  REQUIRE(reg_result == ErrorCode::OK);
}

}  // namespace

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" LIBXR_CH32_WCH_FAST_ISR void USBFS_IRQHandler(void)
{
  CH32USBOtgFS* usb = CH32USBOtgFS::self_;
  if (usb == nullptr)
  {
    ClearPendingOtgFsInterrupts();
    return;
  }
  usb->OnControllerInterrupt();
}

CH32USBOtgFS::CH32USBOtgFS(const std::initializer_list<RawData>& rx_ep_cfgs,
                           const std::initializer_list<RawData>& tx_ep_cfgs,
                           USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid,
                           uint16_t pid, uint16_t bcd, const Languages& languages,
                           const Configs& configs, ConstRawData uid,
                           std::optional<uint8_t> irq_priority)
    : USB::DeviceCore(*this, AddEndpoints(*this, rx_ep_cfgs, tx_ep_cfgs),
                      USB::USBSpec::USB_2_1, USB::Speed::FULL, packet_size, vid, pid, bcd,
                      languages, configs, uid)
{
  // Establish clocks, detached quiet state, instance registration and NVIC enable at
  // construction so the first Start()/Init() can always wake the owner.
  CH32UsbRcc::ConfigureUsb48M();
#if defined(RCC_USBCLK48MCLKSource_USBPHY) && defined(RCC_AHBPeriph_USBHS)
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
#endif
#if defined(RCC_AHBPeriph_USBFS)
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBFS, ENABLE);
#elif defined(RCC_AHBPeriph_USBOTGFS)
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBOTGFS, ENABLE);
#else
#error "The SDK header of this part names no bus clock for the USBFS controller."
#endif
  NVIC_DisableIRQ(USBFS_IRQn);
  USBFSH->BASE_CTRL = USBFS_UC_RESET_SIE | USBFS_UC_CLR_ALL;
  USBFSD->BASE_CTRL = 0x00U;
  USBFSD->INT_EN = 0x00U;
  ClearPendingOtgFsInterrupts();
  self_ = this;
  if (irq_priority.has_value())
  {
    NVIC_SetPriority(USBFS_IRQn, *irq_priority);
  }
  NVIC_EnableIRQ(USBFS_IRQn);
}

USB::EndpointPool& CH32USBOtgFS::AddEndpoints(CH32USBOtgFS& self,
                                              const std::initializer_list<RawData>& rx,
                                              const std::initializer_list<RawData>& tx)
{
  const size_t count = rx.size() > tx.size() ? rx.size() : tx.size();
  REQUIRE(count > 0U && count <= Ep::EP_OTG_FS_MAX_SIZE);

  // EP0 shares one block for both directions (manual p.355).
  const RawData rx0 = At(rx, 0U);
  const RawData tx0 = At(tx, 0U);
  REQUIRE(rx0.addr_ != nullptr && rx0.addr_ == tx0.addr_ && rx0.size_ >= 64U);
  USB::EndpointPool& pool = self;
  auto* out0 = new Ep(Endpoint::EPNumber::EP0, Endpoint::Direction::OUT, rx0, nullptr);
  auto* in0 = new Ep(Endpoint::EPNumber::EP0, Endpoint::Direction::IN, rx0, nullptr);
  pool.SetEndpoint0(in0, out0);
  const ErrorCode out0_result = self.Register(*out0);
  REQUIRE(out0_result == ErrorCode::OK);
  const ErrorCode in0_result = self.Register(*in0);
  REQUIRE(in0_result == ErrorCode::OK);

  Endpoint::EPNumber number = Endpoint::EPNumber::EP1;
  for (size_t i = 1U; i < count; ++i, number = Endpoint::NextEPNumber(number))
  {
    const RawData rx_cfg = At(rx, i);
    const RawData tx_cfg = At(tx, i);
    const bool has_rx = rx_cfg.addr_ != nullptr;
    const bool has_tx = tx_cfg.addr_ != nullptr;
    if (has_rx && has_tx)
    {
      // Shared (single bank): RX at base (64 B), TX fixed at +64 (manual table 23-4
      // p.359). CPU copies per packet between each 64 B slot and the 128 B hardware
      // block.
      REQUIRE(tx_cfg.addr_ == static_cast<uint8_t*>(rx_cfg.addr_) + 64U);
      REQUIRE(rx_cfg.size_ >= 64U && tx_cfg.size_ >= 64U);
      auto* block = static_cast<uint8_t*>(rx_cfg.addr_);
      AddEp(pool, self,
            new Ep(number, Endpoint::Direction::OUT,
                   RawData(AllocateSlot(SHARED_SLOT_SIZE), SHARED_SLOT_SIZE), block));
      AddEp(pool, self,
            new Ep(number, Endpoint::Direction::IN,
                   RawData(AllocateSlot(SHARED_SLOT_SIZE), SHARED_SLOT_SIZE), block));
    }
    else if (has_rx || has_tx)
    {
      // Single direction: two slots of half the block each.
      const RawData block = has_rx ? rx_cfg : tx_cfg;
      REQUIRE(block.size_ >= 128U);
      AddEp(pool, self,
            new Ep(number, has_rx ? Endpoint::Direction::OUT : Endpoint::Direction::IN,
                   block, nullptr));
    }
  }
  return pool;
}

void CH32USBOtgFS::ResetEp0()
{
  Ep::map_[0][OUT_IDX]->tog_ = true;
  Ep::map_[0][IN_IDX]->tog_ = true;
  USBFSD->UEP0_TX_CTRL = USBFS_UEP_T_RES_NAK;
  USBFSD->UEP0_RX_CTRL = USBFS_UEP_R_RES_NAK;
}

void CH32USBOtgFS::ServiceHardware(bool in_isr)
{
  while (true)
  {
    const uint16_t fgst = *reinterpret_cast<volatile uint16_t*>(
        reinterpret_cast<uintptr_t>(&USBFSD->INT_FG));
    const uint8_t pending = static_cast<uint8_t>(fgst & OTG_FS_CLEARABLE_MASK);
    const uint8_t int_st = static_cast<uint8_t>(fgst >> 8U);
    if (pending == 0U)
    {
      break;
    }
    // Hold UIF_TRANSFER until end of round; FS controller latches one token per flag.
    const bool transfer = (pending & USBFS_UIF_TRANSFER) != 0U;
    Ep::transfer_held_ = transfer;

    if ((pending & USBFS_UIF_BUS_RST) != 0U)
    {
      USBFSD->DEV_ADDR = 0U;
      // No bus traffic during reset: finish pending stops before reporting reset.
      Ep::FinishQuietStops(in_isr, true, false);
      OnBusReset(in_isr, USB::Speed::FULL);
      ResetEp0();
      suspended_ = false;
    }

    if (transfer)
    {
      const uint8_t token = int_st & USBFS_UIS_TOKEN_MASK;
      const uint8_t ep_num = int_st & USBFS_UIS_ENDP_MASK;
      // Endpoint table covers EP0-EP7; ENDP field is 4 bits.
      Ep* const* eps = ep_num < Ep::EP_OTG_FS_MAX_SIZE ? Ep::map_[ep_num] : nullptr;
      switch (token)
      {
        case USBFS_UIS_TOKEN_SETUP:
        {
          // Copy 8-byte SETUP before Ep0/next SETUP overwrites the shared block.
          USB::SetupPacket setup{};
          std::memcpy(&setup, Ep::map_[0][OUT_IDX]->SlotMemory().addr_, sizeof(setup));
          // Set NAK and hold setup_held_ until round end so controller NAKs all tokens.
          ResetEp0();
          Ep::setup_held_ = true;
          Ep::FinishQuietStops(in_isr, true, true);
          OnSetup(in_isr, setup);
          Ep::setup_held_ = false;
          break;
        }
        case USBFS_UIS_TOKEN_OUT:
          if (eps != nullptr && eps[OUT_IDX] != nullptr)
          {
            eps[OUT_IDX]->TransferComplete(in_isr, USBFSD->RX_LEN,
                                           (int_st & USBFS_UIS_TOG_OK) != 0U);
          }
          break;
        case USBFS_UIS_TOKEN_IN:
          if (eps != nullptr && eps[IN_IDX] != nullptr)
          {
            eps[IN_IDX]->TransferComplete(in_isr, 0U, true);
          }
          break;
        default:
          break;
      }
    }

    // SOF does not overwrite unread INT_ST/RX_LEN; handle after transfer event.
    if ((pending & USBFS_UIF_HST_SOF) != 0U)
    {
      if (Ep::pending_stops_ != 0U)
      {
        Ep::FinishStopsAtSof(in_isr);
      }
      // UIF_HST_SOF still fires every ms during suspend; only report when awake.
      if ((USBFSD->MIS_ST & USBFS_UMS_SUSPEND) == 0U)
      {
        OnStartOfFrame(in_isr, 0xFFFFU);
      }
    }

    // INT_BUSY does not hold off isochronous transfers; check INT_ST before clearing
    // UIF_TRANSFER to deliver any merged isochronous completion.
    uint8_t handled = int_st;
    if (transfer)
    {
      for (uint8_t i = 0U; i < MERGED_EVENTS_MAX; ++i)
      {
        const uint8_t now = USBFSD->INT_ST;
        const uint16_t now_len = USBFSD->RX_LEN;
        const uint8_t now_token = now & USBFS_UIS_TOKEN_MASK;
        const uint8_t now_ep = now & USBFS_UIS_ENDP_MASK;
        const bool is_out = now_token == USBFS_UIS_TOKEN_OUT;
        if ((now & USBFS_UIS_IS_NAK) != 0U ||
            ((now ^ handled) & (USBFS_UIS_TOKEN_MASK | USBFS_UIS_ENDP_MASK)) == 0U ||
            !(is_out || now_token == USBFS_UIS_TOKEN_IN) || now_ep == 0U ||
            now_ep >= Ep::EP_OTG_FS_MAX_SIZE)
        {
          break;
        }
        Ep* ep = Ep::map_[now_ep][is_out ? OUT_IDX : IN_IDX];
        if (ep == nullptr || !ep->transfer_active_ ||
            ep->GetConfig().type != USB::Endpoint::Type::ISOCHRONOUS)
        {
          break;
        }
        ep->TransferComplete(in_isr, is_out ? now_len : 0U,
                             (now & USBFS_UIS_TOG_OK) != 0U);
        handled = now;
      }
    }

    USBFSD->INT_FG = pending;
    Ep::transfer_held_ = false;

    // After clearing UIF_TRANSFER, INT_ST endpoint & RX_LEN stay valid (token bits do
    // not): deliver if only one direction has an active isochronous request. Read INT_ST
    // before re-checking UIF_TRANSFER so later completions stay for the next round.
    if (transfer)
    {
      const uint8_t late = USBFSD->INT_ST;
      const uint16_t late_len = USBFSD->RX_LEN;
      const uint8_t late_ep = late & USBFS_UIS_ENDP_MASK;
      if ((USBFSD->INT_FG & USBFS_UIF_TRANSFER) == 0U &&
          (late & USBFS_UIS_IS_NAK) == 0U && late_ep != 0U &&
          late_ep < Ep::EP_OTG_FS_MAX_SIZE && late_ep != (handled & USBFS_UIS_ENDP_MASK))
      {
        Ep* out = Ep::map_[late_ep][OUT_IDX];
        Ep* in = Ep::map_[late_ep][IN_IDX];
        const bool out_waits = out != nullptr && out->transfer_active_ &&
                               out->GetConfig().type == USB::Endpoint::Type::ISOCHRONOUS;
        const bool in_waits = in != nullptr && in->transfer_active_ &&
                              in->GetConfig().type == USB::Endpoint::Type::ISOCHRONOUS;
        if (out_waits && !in_waits)
        {
          out->TransferComplete(in_isr, late_len, (late & USBFS_UIS_TOG_OK) != 0U);
        }
        else if (in_waits && !out_waits)
        {
          in->TransferComplete(in_isr, 0U, true);
        }
      }
    }
  }
  // Report suspend/resume from current MIS_ST after clearing flags (after
  // completions/SETUP).
  const bool suspended = (USBFSD->MIS_ST & USBFS_UMS_SUSPEND) != 0U;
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
  // No events left: if SIE is free, all pending stops are quiescent.
  Ep::FinishQuietStops(in_isr, false, false);
}

void CH32USBOtgFS::MaskInterrupt() { NVIC_DisableIRQ(USBFS_IRQn); }

void CH32USBOtgFS::UnmaskInterrupt() { NVIC_EnableIRQ(USBFS_IRQn); }

bool CH32USBOtgFS::PendInterrupt()
{
  NVIC_SetPendingIRQ(USBFS_IRQn);
  return true;
}

void CH32USBOtgFS::SetAddress(uint8_t address, AddressStage stage)
{
  if (stage == AddressStage::STATUS_COMPLETE)
  {
    USBFSD->DEV_ADDR =
        static_cast<uint8_t>((USBFSD->DEV_ADDR & USBFS_UDA_GP_BIT) | address);
    USBFSD->UEP0_TX_CTRL = USBFS_UEP_T_RES_NAK;
    USBFSD->UEP0_RX_CTRL = USBFS_UEP_R_RES_ACK;
  }
}

void CH32USBOtgFS::OnControlReady() { USBFSD->UEP0_RX_CTRL = USBFS_UEP_R_RES_ACK; }

void CH32USBOtgFS::SetUpController()
{
  USBFSH->BASE_CTRL = USBFS_UC_RESET_SIE | USBFS_UC_CLR_ALL;
  USBFSH->BASE_CTRL = 0x00U;
  // Keep SOF IRQ enabled to report SOF and bound pending stops.
  USBFSD->INT_EN =
      USBFS_UIE_SUSPEND | USBFS_UIE_BUS_RST | USBFS_UIE_TRANSFER | USBFS_UIE_HST_SOF;
  USBFSD->DEV_ADDR = 0U;
  Ep::InitHardware();
  USBFSD->BASE_CTRL = USBFS_UC_DEV_PU_EN | USBFS_UC_INT_BUSY | USBFS_UC_DMA_EN;
  USBFSD->UDEV_CTRL = USBFS_UD_PD_DIS | USBFS_UD_PORT_EN;
}

void CH32USBOtgFS::StartController(bool in_isr)
{
  UNUSED(in_isr);
  if ((USBFSD->BASE_CTRL & USBFS_UC_DEV_PU_EN) == 0U)
  {
    SetUpController();
  }
}

USB::HaltResult CH32USBOtgFS::HaltController(bool in_isr)
{
  UNUSED(in_isr);
  // SIE reset halts all endpoint DMA; void active requests and pending stops.
  USBFSH->BASE_CTRL = USBFS_UC_RESET_SIE | USBFS_UC_CLR_ALL;
  USBFSD->BASE_CTRL = 0x00U;
  USBFSD->INT_EN = 0x00U;
  for (auto& pair : Ep::map_)
  {
    for (Ep* ep : pair)
    {
      if (ep != nullptr)
      {
        ep->transfer_active_ = false;
        ep->stopping_ = false;
      }
    }
  }
  Ep::pending_stops_ = 0U;
  suspended_ = false;
  detach_.Arm();
  return USB::HaltResult::QUIESCENT;
}

#endif  // defined(USBFSD)

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
