#include "stm32_usb_otg.hpp"

#if defined(HAL_PCD_MODULE_ENABLED) && (defined(USB_OTG_FS) || defined(USB_OTG_HS) || \
                                        defined(USB1_OTG_HS) || defined(USB2_OTG_HS))

#include <cstring>

#include "stm32_dcache.hpp"
#include "stm32_usb_wrap.hpp"
#include "timebase.hpp"

using namespace LibXR;
using LibXR::USB::Endpoint;

namespace
{
constexpr uint8_t OTG_FS_INDEX = 0;
constexpr uint8_t OTG_HS_INDEX = 1;

#if defined(USB_OTG_FS)
#if defined(USB_OTG_FS_MAX_IN_ENDPOINTS)
constexpr uint8_t OTG_FS_ENDPOINTS = USB_OTG_FS_MAX_IN_ENDPOINTS;
#elif defined(STM32H7)
constexpr uint8_t OTG_FS_ENDPOINTS = 9;
#elif defined(STM32F1)
// F105/F107: EP0 plus 3 IN and 3 OUT endpoints (RM0008 "OTG_FS main features").
constexpr uint8_t OTG_FS_ENDPOINTS = 4;
#else
constexpr uint8_t OTG_FS_ENDPOINTS = 6;
#endif
#if defined(USB_OTG_FS_TOTAL_FIFO_SIZE)
constexpr size_t OTG_FS_FIFO = USB_OTG_FS_TOTAL_FIFO_SIZE;
#elif defined(STM32H7)
constexpr size_t OTG_FS_FIFO = 4096;
#else
constexpr size_t OTG_FS_FIFO = 1280;
#endif
#endif

#if defined(USB_OTG_HS)
#if defined(STM32WBA)
constexpr IRQn_Type OTG_HS_IRQ = USB_OTG_HS_IRQn;
#else
constexpr IRQn_Type OTG_HS_IRQ = OTG_HS_IRQn;
#endif
#if defined(USB_OTG_HS_MAX_IN_ENDPOINTS)
constexpr uint8_t OTG_HS_ENDPOINTS = USB_OTG_HS_MAX_IN_ENDPOINTS;
#else
constexpr uint8_t OTG_HS_ENDPOINTS = 9;
#endif
#if defined(USB_OTG_HS_TOTAL_FIFO_SIZE)
constexpr size_t OTG_HS_FIFO = USB_OTG_HS_TOTAL_FIFO_SIZE;
#else
constexpr size_t OTG_HS_FIFO = 4096;
#endif
#endif

#if !defined(USB_OTG_HS) && (defined(USB1_OTG_HS) || defined(USB2_OTG_HS))
#if defined(USB_OTG_FS)
#error "STM32 parts with both USB_OTG_FS and USB1/2_OTG_HS need a third device slot."
#endif
constexpr uint8_t OTG_HS1_INDEX = 0;
constexpr uint8_t OTG_HS2_INDEX = 1;
#if defined(USB_OTG_HS_MAX_IN_ENDPOINTS)
constexpr uint8_t OTG_HS1_ENDPOINTS = USB_OTG_HS_MAX_IN_ENDPOINTS;
constexpr uint8_t OTG_HS2_ENDPOINTS = USB_OTG_HS_MAX_IN_ENDPOINTS;
#else
constexpr uint8_t OTG_HS1_ENDPOINTS = 9;
constexpr uint8_t OTG_HS2_ENDPOINTS = 9;
#endif
#if defined(USB_OTG_HS_TOTAL_FIFO_SIZE)
constexpr size_t OTG_HS1_FIFO = USB_OTG_HS_TOTAL_FIFO_SIZE;
constexpr size_t OTG_HS2_FIFO = USB_OTG_HS_TOTAL_FIFO_SIZE;
#else
constexpr size_t OTG_HS1_FIFO = 4096;
constexpr size_t OTG_HS2_FIFO = 4096;
#endif
#endif

constexpr uint32_t PKTCNT_POS = 19U;
// DIEPTSIZ.MULCNT field (bits 30:29); device headers vary in naming.
constexpr uint32_t MULCNT_POS = 29U;
constexpr uint32_t SETUP_COUNT = 3U;
constexpr size_t SETUP_SIZE = 8U;
constexpr size_t EP0_DMA_SIZE = 64U;
// Request limits: 10-bit PKTCNT, 19-bit word-aligned XFRSIZ.
constexpr size_t MAX_PACKETS = 1023U;
constexpr size_t MAX_BYTES = 524284U;
// Every DIEPINT bit except INEPNE (managed by IN stop).
constexpr uint32_t DIEPINT_ALL_BUT_NAK_EFFECTIVE = 0xFB7FU & ~USB_OTG_DIEPINT_INEPNE;

// Clear write-1 action bits in RMW; writing EPENA=1 back corrupts IN TX FIFO state.
constexpr uint32_t DXEPCTL_KEEP =
    ~(USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SODDFRM |
      USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_SNAK | USB_OTG_DIEPCTL_CNAK);

static_assert(USB_OTG_DIEPCTL_EPENA == USB_OTG_DOEPCTL_EPENA &&
                  USB_OTG_DIEPCTL_EPDIS == USB_OTG_DOEPCTL_EPDIS &&
                  USB_OTG_DIEPCTL_SODDFRM == USB_OTG_DOEPCTL_SODDFRM &&
                  USB_OTG_DIEPCTL_SD0PID_SEVNFRM == USB_OTG_DOEPCTL_SD0PID_SEVNFRM &&
                  USB_OTG_DIEPCTL_SNAK == USB_OTG_DOEPCTL_SNAK &&
                  USB_OTG_DIEPCTL_CNAK == USB_OTG_DOEPCTL_CNAK &&
                  USB_OTG_DIEPCTL_STALL == USB_OTG_DOEPCTL_STALL,
              "DIEPCTL and DOEPCTL share control bit layout");

inline void UpdateEpCtl(volatile uint32_t& ctl, uint32_t set, uint32_t clear = 0U)
{
  ctl = ((ctl & DXEPCTL_KEEP) & ~clear) | set;
}

uint32_t Address(const void* pointer)
{
  return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pointer));
}

// DIEPCTL0 MPSIZ encoding: 64, 32, 16, 8 bytes.
uint32_t Ep0SizeCode(uint32_t packet)
{
  return packet >= 64U ? 0U : packet >= 32U ? 1U : packet >= 16U ? 2U : 3U;
}

uint32_t EndpointType(Endpoint::Type type) { return static_cast<uint32_t>(type) << 18U; }

bool OddFrame(USB_OTG_DeviceTypeDef* device)
{
  return (((device->DSTS & USB_OTG_DSTS_FNSOF) >> USB_OTG_DSTS_FNSOF_Pos) & 1U) != 0U;
}

// Poll bus-independent register handshake up to HANDSHAKE_SPINS times.
template <typename Done>
bool Spin(Done done)
{
  for (uint32_t i = 0; i < STM32OtgEndpoint::HANDSHAKE_SPINS; ++i)
  {
    if (done())
    {
      return true;
    }
  }
  return false;
}
}  // namespace

// ---------------------------------------------------------------------------
// Controller
// ---------------------------------------------------------------------------

STM32OtgController::STM32OtgController(
    USB_OTG_GlobalTypeDef* core, IRQn_Type irqn, uint8_t endpoint_count,
    size_t total_fifo, const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData>& rx_ep_cfgs,
    const std::initializer_list<EPInConfig>& tx_ep_cfgs)
    : core_(core), irqn_(irqn), endpoint_count_(endpoint_count), hw_(hw)
{
  REQUIRE(core != nullptr && endpoint_count <= 16U && rx_ep_cfgs.size() > 0 &&
          rx_ep_cfgs.size() <= endpoint_count && tx_ep_cfgs.size() > 0 &&
          tx_ep_cfgs.size() <= endpoint_count);
  REQUIRE(rx_fifo_size % 4U == 0U && 64U * rx_ep_cfgs.size() <= rx_fifo_size);
  // Reserve RX FIFO overhead for SETUPs, OUT transfer-complete entries, and global OUT
  // NAK (RM0090 "FIFO RAM allocation", device mode).
  const size_t rx_overhead = (5U + 8U + 1U + 2U * rx_ep_cfgs.size() + 1U) * 4U;
  REQUIRE(rx_fifo_size > rx_overhead);
  rx_packet_limit_ = rx_fifo_size - rx_overhead;
  REQUIRE(!hw.dma || (hw.ep0_dma_buffer.addr_ != nullptr &&
                      hw.ep0_dma_buffer.size_ >= EP0_DMA_SIZE &&
                      Address(hw.ep0_dma_buffer.addr_) % 32U == 0U));

  // Clocks, pins, and NVIC come from CubeMX HAL_PCD_MspInit.
  (void)Detail::STM32USBMspInit(*core_);
  STM32USBRequireWrap();

  // Initialize core directly without a PCD handle.
  core_->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
  USB_OTG_CfgTypeDef cfg = {};
  cfg.dev_endpoints = endpoint_count_;
#if defined(USBD_HS_SPEED)
  cfg.speed = hw.high_speed ? USBD_HS_SPEED : USBD_FS_SPEED;
#else
  REQUIRE(!hw.high_speed);
  cfg.speed = USBD_FS_SPEED;
#endif
  cfg.dma_enable = hw.dma ? 1U : 0U;
  switch (hw.phy)
  {
#if defined(USB_OTG_EMBEDDED_PHY)
    case Phy::EMBEDDED_FS:
      cfg.phy_itface = USB_OTG_EMBEDDED_PHY;
      break;
#endif
#if defined(USB_OTG_ULPI_PHY)
    case Phy::ULPI:
      cfg.phy_itface = USB_OTG_ULPI_PHY;
      break;
#endif
#if defined(USB_OTG_HS_EMBEDDED_PHY)
    case Phy::EMBEDDED_HS:
      cfg.phy_itface = USB_OTG_HS_EMBEDDED_PHY;
      break;
#endif
    default:
      REQUIRE(false);
      break;
  }
  cfg.vbus_sensing_enable = hw.vbus_sensing ? 1U : 0U;
  const HAL_StatusTypeDef core_init_result = USB_CoreInit(core_, cfg);
  REQUIRE(core_init_result == HAL_OK);
  // GSNPSID sits at CID + 0x04 (not named in CMSIS headers).
  core_id_ = *(reinterpret_cast<const volatile uint32_t*>(&core_->CID) + 1U);
  const HAL_StatusTypeDef mode_result = USB_SetCurrentMode(core_, USB_DEVICE_MODE);
  REQUIRE(mode_result == HAL_OK);
  const HAL_StatusTypeDef dev_init_result = USB_DevInit(core_, cfg);
  REQUIRE(dev_init_result == HAL_OK);
  (void)USB_DevDisconnect(core_);
  core_->GINTMSK = 0U;
  core_->GINTSTS = 0xBFFFFFFFU;

  size_t fifo_bytes = rx_fifo_size;
  for (const auto& tx : tx_ep_cfgs)
  {
    REQUIRE(tx.fifo_size >= 64U && tx.fifo_size % 4U == 0U);
    fifo_bytes += tx.fifo_size;
  }
  REQUIRE(fifo_bytes <= total_fifo);

  auto add_ep = [&](Endpoint::EPNumber num, Endpoint::Direction dir, size_t fifo,
                    RawData buf) -> STM32OtgEndpoint*
  {
    auto* ep = new STM32OtgEndpoint(*this, num, dir, fifo, buf);
    if (num != Endpoint::EPNumber::EP0)
    {
      const ErrorCode put_result = Put(ep);
      REQUIRE(put_result == ErrorCode::OK);
    }
    return ep;
  };
  auto rx = rx_ep_cfgs.begin();
  auto tx = tx_ep_cfgs.begin();
  auto* ep0_out = add_ep(Endpoint::EPNumber::EP0, Endpoint::Direction::OUT, 0U, *rx);
  auto* ep0_in =
      add_ep(Endpoint::EPNumber::EP0, Endpoint::Direction::IN, tx->fifo_size, tx->buffer);
  SetEndpoint0(ep0_in, ep0_out);
  auto number = Endpoint::EPNumber::EP1;
  for (++rx; rx != rx_ep_cfgs.end(); ++rx)
  {
    add_ep(number, Endpoint::Direction::OUT, 0U, *rx);
    number = Endpoint::NextEPNumber(number);
  }
  number = Endpoint::EPNumber::EP1;
  for (++tx; tx != tx_ep_cfgs.end(); ++tx)
  {
    add_ep(number, Endpoint::Direction::IN, tx->fifo_size, tx->buffer);
    number = Endpoint::NextEPNumber(number);
  }
  ProgramFifos(rx_fifo_size);
}

void STM32OtgController::ProgramFifos(size_t rx_fifo_size)
{
  // Layout: RX FIFO first, then TX0..TXn.
  const uint32_t rx_words = static_cast<uint32_t>(rx_fifo_size / 4U);
  core_->GRXFSIZ = rx_words;
  uint32_t offset = rx_words;
  for (uint8_t fifo = 0; fifo < endpoint_count_ && in_[fifo] != nullptr; ++fifo)
  {
    const uint32_t words = static_cast<uint32_t>(in_[fifo]->fifo_size_ / 4U);
    if (fifo == 0U)
    {
      core_->DIEPTXF0_HNPTXFSIZ = (words << 16U) | offset;
    }
    else
    {
      core_->DIEPTXF[fifo - 1U] = (words << 16U) | offset;
    }
    offset += words;
  }
}

USB_OTG_DeviceTypeDef* STM32OtgController::Device() const
{
  return reinterpret_cast<USB_OTG_DeviceTypeDef*>(reinterpret_cast<uintptr_t>(core_) +
                                                  USB_OTG_DEVICE_BASE);
}

USB_OTG_INEndpointTypeDef* STM32OtgController::InEp(uint8_t num) const
{
  return reinterpret_cast<USB_OTG_INEndpointTypeDef*>(reinterpret_cast<uintptr_t>(core_) +
                                                      USB_OTG_IN_ENDPOINT_BASE +
                                                      num * USB_OTG_EP_REG_SIZE);
}

USB_OTG_OUTEndpointTypeDef* STM32OtgController::OutEp(uint8_t num) const
{
  return reinterpret_cast<USB_OTG_OUTEndpointTypeDef*>(
      reinterpret_cast<uintptr_t>(core_) + USB_OTG_OUT_ENDPOINT_BASE +
      num * USB_OTG_EP_REG_SIZE);
}

volatile uint32_t& STM32OtgController::Fifo(uint8_t num) const
{
  return *reinterpret_cast<volatile uint32_t*>(
      reinterpret_cast<uintptr_t>(core_) + USB_OTG_FIFO_BASE + num * USB_OTG_FIFO_SIZE);
}

void STM32OtgController::ArmSetup()
{
  auto* out0 = OutEp(0);
  // Newer cores must not reprogram EP0 OUT while EPENA is set (as in HAL).
  if (core_id_ > USB_OTG_CORE_ID_300A && (out0->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0U)
  {
    return;
  }
  out0->DOEPTSIZ =
      USB_OTG_DOEPTSIZ_STUPCNT | (1U << PKTCNT_POS) | (SETUP_COUNT * SETUP_SIZE);
  if (hw_.dma)
  {
    out0->DOEPDMA = Address(hw_.ep0_dma_buffer.addr_);
    UpdateEpCtl(out0->DOEPCTL, USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_USBAEP);
  }
}

void STM32OtgController::DrainRxFifo()
{
  // Bounded to 16 entries per call; remaining entries stay for IRQ/next loop.
  for (unsigned i = 0; i < 16U && (core_->GINTSTS & USB_OTG_GINTSTS_RXFLVL) != 0U; ++i)
  {
    const uint32_t entry = core_->GRXSTSP;
    const uint8_t num = static_cast<uint8_t>(entry & USB_OTG_GRXSTSP_EPNUM);
    const size_t bytes = (entry & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
    const uint32_t kind = (entry & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos;
    if (kind == STS_DATA_UPDT && out_[num] != nullptr)
    {
      out_[num]->ReadFifo(bytes);
    }
    else
    {
      // Copy SETUP into rx_setup_; drop entries for unbound endpoints.
      if (kind == STS_SETUP_UPDT)
      {
        setup_pending_ = true;
      }
      for (size_t word = 0; word < (bytes + 3U) / 4U; ++word)
      {
        const uint32_t value = Fifo(0);
        if (kind == STS_SETUP_UPDT && word < SETUP_SIZE / 4U)
        {
          std::memcpy(rx_setup_ + word * 4U, &value, 4U);
        }
      }
    }
  }
}

void STM32OtgController::RequestGlobalOutNak()
{
  // Clear leftover GONAKEFF from a prior global OUT NAK before asserting SGONAK.
  auto* core = core_;
  if ((core->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U)
  {
    Device()->DCTL |= USB_OTG_DCTL_CGONAK;
    (void)Spin([core]() { return (core->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) == 0U; });
  }
  Device()->DCTL |= USB_OTG_DCTL_SGONAK;
}

bool STM32OtgController::SetupLatched() const
{
  // STUP sets only on the host's next token; check earlier STPKTRX and RX FIFO head too.
  if (setup_pending_ ||
      (OutEp(0)->DOEPINT & (USB_OTG_DOEPINT_STUP | USB_OTG_DOEPINT_STPKTRX)) != 0U)
  {
    return true;
  }
  if (hw_.dma || (core_->GINTSTS & USB_OTG_GINTSTS_RXFLVL) == 0U)
  {
    return false;
  }
  const uint32_t head = core_->GRXSTSR;
  const uint32_t kind = (head & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos;
  return (head & USB_OTG_GRXSTSP_EPNUM) == 0U && kind == STS_SETUP_UPDT;
}

void STM32OtgController::Connect()
{
  core_->GINTSTS = 0xBFFFFFFFU;
  uint32_t mask =
      USB_OTG_GINTMSK_USBRST | USB_OTG_GINTMSK_ENUMDNEM | USB_OTG_GINTMSK_USBSUSPM |
      USB_OTG_GINTMSK_WUIM | USB_OTG_GINTMSK_IEPINT | USB_OTG_GINTMSK_OEPINT |
      USB_OTG_GINTMSK_IISOIXFRM | USB_OTG_GINTMSK_PXFRM_IISOOXFRM | USB_OTG_GINTMSK_SOFM;
  if (!hw_.dma)
  {
    mask |= USB_OTG_GINTMSK_RXFLVLM;
  }
  if (hw_.vbus_sensing)
  {
    mask |= USB_OTG_GINTMSK_SRQIM | USB_OTG_GINTMSK_OTGINT;
  }
  core_->GINTMSK = mask;
  core_->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
  (void)USB_DevConnect(core_);
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

STM32USBOtgDevice::STM32USBOtgDevice(
    uint8_t index, USB_OTG_GlobalTypeDef* core, IRQn_Type irqn, uint8_t endpoint_count,
    size_t total_fifo, const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData>& rx_ep_cfgs,
    const std::initializer_list<EPInConfig>& tx_ep_cfgs,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& lang_list,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>& configs,
    ConstRawData uid)
    : STM32OtgController(core, irqn, endpoint_count, total_fifo, hw, rx_fifo_size,
                         rx_ep_cfgs, tx_ep_cfgs),
      USB::DeviceCore(*this, *this, USB::USBSpec::USB_2_1,
                      hw.high_speed ? USB::Speed::HIGH : USB::Speed::FULL, packet_size,
                      vid, pid, bcd, lang_list, configs, uid),
      index_(index)
{
  REQUIRE(index < MAX_DEVICES);
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    if (in_[i] != nullptr)
    {
      const ErrorCode reg_result = Register(*in_[i]);
      REQUIRE(reg_result == ErrorCode::OK);
    }
    if (out_[i] != nullptr)
    {
      const ErrorCode reg_result = Register(*out_[i]);
      REQUIRE(reg_result == ErrorCode::OK);
    }
  }
  devices_[index_] = this;
  UnmaskInterrupt();
}

void STM32USBOtgDevice::StartController(bool in_isr)
{
  UNUSED(in_isr);
  last_sof_position_ = NO_SOF_POSITION;
  Connect();
}

USB::HaltResult STM32USBOtgDevice::HaltController(bool in_isr)
{
  UNUSED(in_isr);
  if (!HaltHardware())
  {
    return USB::HaltResult::FAULT;
  }
  core_->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
  core_->GINTMSK &= ~USB_OTG_GINTMSK_SOFM;
  detach_.Arm();
  return USB::HaltResult::QUIESCENT;
}

void STM32USBOtgDevice::MaskInterrupt() { NVIC_DisableIRQ(irqn_); }

void STM32USBOtgDevice::UnmaskInterrupt() { NVIC_EnableIRQ(irqn_); }

bool STM32USBOtgDevice::PendInterrupt()
{
  NVIC_SetPendingIRQ(irqn_);
  return true;
}

void STM32USBOtgDevice::SetAddress(uint8_t address, AddressStage stage)
{
  // Core adopts the new address before status stage (RM0090 SetAddress command).
  if (stage == AddressStage::BEFORE_STATUS)
  {
    Device()->DCFG =
        (Device()->DCFG & ~USB_OTG_DCFG_DAD) |
        ((static_cast<uint32_t>(address) << USB_OTG_DCFG_DAD_Pos) & USB_OTG_DCFG_DAD);
  }
}

void STM32USBOtgDevice::OnControlReady() { ArmSetup(); }

bool STM32USBOtgDevice::HaltHardware()
{
  (void)USB_DevDisconnect(core_);
  bool all_quiescent = true;
  // Detached: complete chip-bounded NAK and disable handshakes (RM0468 p.2807,
  // p.2799-2800).
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    if (in_[i] == nullptr)
    {
      continue;
    }
    auto* in = InEp(i);
    if ((in->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0U)
    {
      in->DIEPINT = USB_OTG_DIEPINT_INEPNE;
      UpdateEpCtl(in->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
      if (!Spin(
              [in]()
              {
                return (in->DIEPINT & USB_OTG_DIEPINT_INEPNE) != 0U ||
                       (in->DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0U;
              }))
      {
        all_quiescent = false;
      }
    }
    if (!in_[i]->DisableIn())
    {
      all_quiescent = false;
    }
  }
  bool out_enabled = false;
  for (uint8_t i = 1; i < endpoint_count_; ++i)
  {
    out_enabled = out_enabled || (OutEp(i)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0U;
  }
  if (out_enabled)
  {
    // Pending OUT stops already requested global OUT NAK.
    if (out_stops_ == 0U)
    {
      RequestGlobalOutNak();
    }
    if (!Spin(
            [this]()
            {
              if (!hw_.dma)
              {
                DrainRxFifo();
              }
              return (core_->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U;
            }))
    {
      all_quiescent = false;
    }
    for (uint8_t i = 1; i < endpoint_count_; ++i)
    {
      if (out_[i] != nullptr && !out_[i]->DisableOut())
      {
        all_quiescent = false;
      }
    }
  }
  // EP0 OUT cannot be disabled (RM0468 p.2736); only set NAK.
  if ((OutEp(0)->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0U)
  {
    UpdateEpCtl(OutEp(0)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
  }
  if (all_quiescent)
  {
    if (USB_FlushTxFifo(core_, 0x10U) != HAL_OK || USB_FlushRxFifo(core_) != HAL_OK)
    {
      all_quiescent = false;
    }
  }
  if (!all_quiescent)
  {
    halt_failed_ = true;
  }
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    InEp(i)->DIEPINT = 0xFB7FU;
    OutEp(i)->DOEPINT = 0xFB7FU;
  }
  Device()->DIEPEMPMSK = 0U;
  last_sof_position_ = NO_SOF_POSITION;
  if (halt_failed_)
  {
    // Quiesce failed: silence controller IRQs and latch fault until hardware reset.
    core_->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    core_->GINTMSK = 0U;
  }
  // Void pending stops when quiescent; on failure keep active_ set to pin DMA slots.
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    for (STM32OtgEndpoint* ep : {in_[i], out_[i]})
    {
      if (ep != nullptr)
      {
        if (!halt_failed_)
        {
          ep->active_ = false;
        }
        ep->stopping_ = false;
        ep->self_stop_ = false;
        ep->stop_failed_ = false;
        ep->stop_sofs_ = 0U;
      }
    }
  }
  in_stops_ = 0U;
  out_stops_ = 0U;
  setup_pending_ = false;
  Device()->DIEPMSK &= ~USB_OTG_DIEPMSK_INEPNEM;
  core_->GINTMSK &= ~USB_OTG_GINTMSK_GONAKEFFM;
  Device()->DCTL |= USB_OTG_DCTL_CGONAK;
  return !halt_failed_;
}

void STM32USBOtgDevice::Dispatch(USB_OTG_GlobalTypeDef* core)
{
  uint8_t index = MAX_DEVICES;
#if defined(USB_OTG_FS)
#if defined(USB_OTG_FS_S) && defined(USB_OTG_FS_NS)
  if (core == USB_OTG_FS_S || core == USB_OTG_FS_NS)
#else
  if (core == USB_OTG_FS)
#endif
  {
    index = OTG_FS_INDEX;
  }
#endif
#if defined(USB_OTG_HS)
#if defined(USB_OTG_HS_S) && defined(USB_OTG_HS_NS)
  if (core == USB_OTG_HS_S || core == USB_OTG_HS_NS)
#else
  if (core == USB_OTG_HS)
#endif
  {
    index = OTG_HS_INDEX;
  }
#endif
#if !defined(USB_OTG_HS) && defined(USB1_OTG_HS)
#if defined(USB1_OTG_HS_S) && defined(USB1_OTG_HS_NS)
  if (core == USB1_OTG_HS_S || core == USB1_OTG_HS_NS)
#else
  if (core == USB1_OTG_HS)
#endif
  {
    index = OTG_HS1_INDEX;
  }
#endif
#if !defined(USB_OTG_HS) && defined(USB2_OTG_HS)
#if defined(USB2_OTG_HS_S) && defined(USB2_OTG_HS_NS)
  if (core == USB2_OTG_HS_S || core == USB2_OTG_HS_NS)
#else
  if (core == USB2_OTG_HS)
#endif
  {
    index = OTG_HS2_INDEX;
  }
#endif
  if (index >= MAX_DEVICES)
  {
    return;
  }
  STM32USBOtgDevice* device = devices_[index];
  if (device == nullptr)
  {
    // No device yet: silence GINT until driver owns the controller.
    core->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    return;
  }
  device->OnControllerInterrupt();
}

void STM32USBOtgDevice::ServiceHardware(bool in_isr)
{
  if (halt_failed_)
  {
    return;
  }
  // Single snapshot in fixed order: reset, enum done, RX FIFO, IN, OUT/SETUP, iso, SOF,
  // resume/suspend/disconnect.
  const uint32_t status = core_->GINTSTS & core_->GINTMSK;
  if ((status & USB_OTG_GINTSTS_USBRST) != 0U)
  {
    OnUsbReset(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_ENUMDNE) != 0U)
  {
    OnEnumerationDone(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_RXFLVL) != 0U)
  {
    DrainRxFifo();
  }
  if ((status & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U)
  {
    HandleGlobalOutNak(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_IEPINT) != 0U)
  {
    HandleInEndpoints(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_OEPINT) != 0U)
  {
    HandleOutEndpoints(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_IISOIXFR) != 0U)
  {
    HandleIsoIncomplete(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_PXFR_INCOMPISOOUT) != 0U)
  {
    // Incomplete iso OUT (RM0468 p.2803-2804): flip parity to next frame without
    // disabling (disabling requires global OUT NAK and drops other iso OUTs); must run
    // before SOF.
    const bool frame_odd = OddFrame(Device());
    core_->GINTSTS = USB_OTG_GINTSTS_PXFR_INCOMPISOOUT;
    for (uint8_t i = 1; i < endpoint_count_; ++i)
    {
      STM32OtgEndpoint* ep = out_[i];
      if (ep == nullptr || !ep->active_ || ep->stopping_ ||
          ep->GetConfig().type != Endpoint::Type::ISOCHRONOUS)
      {
        continue;
      }
      auto* regs = OutEp(i);
      const uint32_t control = regs->DOEPCTL;
      // EONUM is bit 16 in DOEPCTL as in DIEPCTL (device header names only DIEPCTL).
      const bool armed_odd = (control & USB_OTG_DIEPCTL_EONUM_DPID) != 0U;
      if ((control & USB_OTG_DOEPCTL_EPENA) == 0U || armed_odd != frame_odd)
      {
        continue;
      }
      UpdateEpCtl(regs->DOEPCTL,
                  frame_odd ? USB_OTG_DOEPCTL_SD0PID_SEVNFRM : USB_OTG_DOEPCTL_SODDFRM);
    }
  }
  if ((status & USB_OTG_GINTSTS_SOF) != 0U)
  {
    HandleSof(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_WKUINT) != 0U)
  {
    core_->GINTSTS = USB_OTG_GINTSTS_WKUINT;
    Device()->DCTL &= ~USB_OTG_DCTL_RWUSIG;
    core_->GINTMSK |= USB_OTG_GINTMSK_SOFM;
    OnResume(in_isr);
  }
  if ((status & USB_OTG_GINTSTS_USBSUSP) != 0U)
  {
    core_->GINTSTS = USB_OTG_GINTSTS_USBSUSP;
    if ((Device()->DSTS & USB_OTG_DSTS_SUSPSTS) != 0U)
    {
      core_->GINTMSK &= ~USB_OTG_GINTMSK_SOFM;
      FinishPendingStops(in_isr);
      OnSuspend(in_isr);
    }
  }
  if ((status & USB_OTG_GINTSTS_SRQINT) != 0U)
  {
    core_->GINTSTS = USB_OTG_GINTSTS_SRQINT;
  }
  if ((status & USB_OTG_GINTSTS_OTGINT) != 0U)
  {
    const uint32_t otg = core_->GOTGINT;
    core_->GOTGINT = otg;
    if ((otg & USB_OTG_GOTGINT_SEDET) != 0U)
    {
      core_->GINTMSK &= ~USB_OTG_GINTMSK_SOFM;
      FinishPendingStops(in_isr);
      OnDisconnect(in_isr);
    }
  }
}

void STM32USBOtgDevice::HandleGlobalOutNak(bool in_isr)
{
  // Global OUT NAK effective (RM0468 p.2799-2800): disable OUT EPs; mask level IRQ after
  // one pass.
  for (uint8_t i = 1; i < endpoint_count_; ++i)
  {
    STM32OtgEndpoint* ep = out_[i];
    if (ep != nullptr && ep->stopping_ && !ep->stop_failed_)
    {
      (void)ep->FinishStop(in_isr, true);
    }
  }
  if (out_stops_ != 0U)
  {
    core_->GINTMSK &= ~USB_OTG_GINTMSK_GONAKEFFM;
  }
}

void STM32USBOtgDevice::FinishPendingStops(bool in_isr)
{
  if (in_stops_ == 0U && out_stops_ == 0U)
  {
    return;
  }
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    STM32OtgEndpoint* ep = in_[i];
    if (ep != nullptr && ep->stopping_ && !ep->stop_failed_ &&
        !ep->FinishStop(in_isr, true))
    {
      ep->stop_failed_ = true;
      if (ep->self_stop_)
      {
        NotifyStopFailed();
      }
      else
      {
        ep->OnHardwareComplete(in_isr, 0U, ErrorCode::TIMEOUT);
      }
    }
  }
  if (out_stops_ == 0U)
  {
    return;
  }
  // Global OUT NAK already requested; FIFO mode pops RX FIFO entries first (RM0468
  // p.2798).
  const bool effective = Spin(
      [this]()
      {
        if (!hw_.dma)
        {
          DrainRxFifo();
        }
        return (core_->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U;
      });
  for (uint8_t i = 1; i < endpoint_count_; ++i)
  {
    STM32OtgEndpoint* ep = out_[i];
    if (ep != nullptr && ep->stopping_ && !ep->stop_failed_ &&
        !(effective && ep->FinishStop(in_isr, true)))
    {
      ep->stop_failed_ = true;
      if (ep->self_stop_)
      {
        NotifyStopFailed();
      }
      else
      {
        ep->OnHardwareComplete(in_isr, 0U, ErrorCode::TIMEOUT);
      }
    }
  }
}

void STM32USBOtgDevice::CountStopTimeouts(bool in_isr)
{
  // Global OUT NAK effective status can be lost when adjacent to a SETUP entry (RM0468
  // p.2798); withdraw and reissue if still unset after a frame.
  const uint32_t not_yet = hw_.dma
                               ? USB_OTG_GINTSTS_BOUTNAKEFF
                               : (USB_OTG_GINTSTS_BOUTNAKEFF | USB_OTG_GINTSTS_RXFLVL);
  if (out_stops_ != 0U && (core_->GINTSTS & not_yet) == 0U)
  {
    for (uint8_t i = 1; i < endpoint_count_; ++i)
    {
      const STM32OtgEndpoint* ep = out_[i];
      if (ep != nullptr && ep->stopping_ && !ep->stop_failed_ && ep->stop_sofs_ != 0U)
      {
        Device()->DCTL |= USB_OTG_DCTL_CGONAK;
        Device()->DCTL |= USB_OTG_DCTL_SGONAK;
        break;
      }
    }
  }
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    for (STM32OtgEndpoint* ep : {in_[i], out_[i]})
    {
      if (ep == nullptr || !ep->stopping_ || ep->stop_failed_)
      {
        continue;
      }
      if (++ep->stop_sofs_ < STM32OtgEndpoint::STOP_TIMEOUT_SOFS)
      {
        continue;
      }
      // Re-check at bound; latch fault via NotifyStopFailed on backend-issued stops.
      if (!ep->FinishStop(in_isr, false))
      {
        ep->stop_failed_ = true;
        if (ep->self_stop_)
        {
          NotifyStopFailed();
        }
        else
        {
          ep->OnHardwareComplete(in_isr, 0U, ErrorCode::TIMEOUT);
        }
      }
    }
  }
}

void STM32USBOtgDevice::OnUsbReset(bool in_isr)
{
  // RM0468 p.2793 "Endpoint initialization on USB reset": set SNAK, preserve XFRC/INEPNE
  // for stops.
  core_->GINTSTS = USB_OTG_GINTSTS_USBRST;
  last_sof_position_ = NO_SOF_POSITION;
  Device()->DCTL &= ~USB_OTG_DCTL_RWUSIG;
  for (uint8_t i = 0; i < endpoint_count_; ++i)
  {
    auto* in = InEp(i);
    auto* out = OutEp(i);
    in->DIEPINT = DIEPINT_ALL_BUT_NAK_EFFECTIVE & ~USB_OTG_DIEPINT_XFRC;
    UpdateEpCtl(in->DIEPCTL, USB_OTG_DIEPCTL_SNAK, USB_OTG_DIEPCTL_STALL);
    out->DOEPINT = 0xFB7FU & ~USB_OTG_DOEPINT_XFRC;
    UpdateEpCtl(out->DOEPCTL, USB_OTG_DOEPCTL_SNAK, USB_OTG_DOEPCTL_STALL);
  }
  // No wire traffic during reset: finish pending stops before ENUMDNE reports reset.
  FinishPendingStops(in_isr);
  setup_pending_ = false;
  Device()->DIEPEMPMSK = 0U;
  Device()->DAINTMSK = 0x10001U;
  Device()->DOEPMSK =
      USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM | USB_OTG_DOEPMSK_OTEPSPRM;
  Device()->DIEPMSK = USB_OTG_DIEPMSK_TOM | USB_OTG_DIEPMSK_XFRCM |
                      (in_stops_ != 0U ? USB_OTG_DIEPMSK_INEPNEM : 0U);
  Device()->DCFG &= ~USB_OTG_DCFG_DAD;
  ArmSetup();
}

void STM32USBOtgDevice::OnEnumerationDone(bool in_isr)
{
  core_->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
  (void)USB_ActivateSetup(core_);
  const uint8_t speed = USB_GetDevSpeed(core_);
  (void)USB_SetTurnaroundTime(core_, HAL_RCC_GetHCLKFreq(), speed);
  core_->GINTMSK |= USB_OTG_GINTMSK_SOFM;
#if defined(USBD_HS_SPEED)
  OnBusReset(in_isr, speed == USBD_HS_SPEED ? USB::Speed::HIGH : USB::Speed::FULL);
#else
  UNUSED(speed);
  OnBusReset(in_isr, USB::Speed::FULL);
#endif
}

void STM32USBOtgDevice::HandleInEndpoints(bool in_isr)
{
  uint32_t bits = Device()->DAINT & Device()->DAINTMSK & 0xFFFFU;
  while (bits != 0U)
  {
    const uint8_t num = static_cast<uint8_t>(__builtin_ctz(bits));
    bits &= bits - 1U;
    auto* regs = InEp(num);
    const uint32_t raw = regs->DIEPINT;
    const bool fill =
        ((Device()->DIEPEMPMSK >> num) & 1U) != 0U && (raw & USB_OTG_DIEPINT_TXFE) != 0U;
    STM32OtgEndpoint* ep = in_[num];
    if ((raw & USB_OTG_DIEPINT_XFRC) != 0U)
    {
      Device()->DIEPEMPMSK &= ~(1UL << num);
      regs->DIEPINT = USB_OTG_DIEPINT_XFRC;
      if (ep != nullptr)
      {
        ep->Complete(in_isr);
      }
    }
    if ((raw & USB_OTG_DIEPINT_TOC) != 0U)
    {
      regs->DIEPINT = USB_OTG_DIEPINT_TOC;
    }
    if ((raw & USB_OTG_DIEPINT_ITTXFE) != 0U)
    {
      regs->DIEPINT = USB_OTG_DIEPINT_ITTXFE;
    }
    if (ep != nullptr && ep->stopping_ && !ep->stop_failed_)
    {
      // Either NAK took effect or endpoint disabled; skip if XFRC already retired it.
      if (((raw & USB_OTG_DIEPINT_INEPNE) != 0U ||
           (regs->DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0U) &&
          !ep->FinishStop(in_isr, true))
      {
        // Disable handshake incomplete within bound: clear flag to avoid IRQ storm; SOF
        // retries.
        regs->DIEPINT = USB_OTG_DIEPINT_INEPNE;
      }
    }
    else if ((raw & USB_OTG_DIEPINT_INEPNE) != 0U &&
             (Device()->DIEPMSK & USB_OTG_DIEPMSK_INEPNEM) != 0U)
    {
      // Another endpoint holds INEPNEM open; clear spurious INEPNE on idle endpoint.
      regs->DIEPINT = USB_OTG_DIEPINT_INEPNE;
    }
    if (fill)
    {
      if (ep != nullptr)
      {
        ep->FillFifo();
      }
      else
      {
        Device()->DIEPEMPMSK &= ~(1UL << num);
      }
    }
  }
}

void STM32USBOtgDevice::HandleOutEndpoints(bool in_isr)
{
  uint32_t bits = (Device()->DAINT & Device()->DAINTMSK) >> 16U;
  while (bits != 0U)
  {
    const uint8_t num = static_cast<uint8_t>(__builtin_ctz(bits));
    bits &= bits - 1U;
    auto* regs = OutEp(num);
    const uint32_t events = regs->DOEPINT;
    regs->DOEPINT =
        events & (USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_STUP | USB_OTG_DOEPINT_EPDISD |
                  USB_OTG_DOEPINT_OTEPDIS | USB_OTG_DOEPINT_OTEPSPR |
                  USB_OTG_DOEPINT_STPKTRX | USB_OTG_DOEPINT_NAK);
    if (num == 0U)
    {
      // STPKTRX arrives before STUP (cleared above); track pending SETUP until handed
      // over.
      if ((events & USB_OTG_DOEPINT_STPKTRX) != 0U)
      {
        setup_pending_ = true;
      }
      HandleSetup(in_isr, regs, events);
    }
    else if ((events & USB_OTG_DOEPINT_XFRC) != 0U && out_[num] != nullptr)
    {
      out_[num]->Complete(in_isr);
    }
  }
}

void STM32USBOtgDevice::HandleSetup(bool in_isr, USB_OTG_OUTEndpointTypeDef* out0,
                                    uint32_t events)
{
  const bool setup = (events & USB_OTG_DOEPINT_STUP) != 0U;
  // Copy SETUP first before completions re-arm EP0 OUT or pop RX FIFO.
  USB::SetupPacket packet = {};
  if (setup)
  {
    if (hw_.dma)
    {
      // Latest SETUP sits just below the advanced DOEPDMA address.
      STM32_InvalidateDCacheByAddr(hw_.ep0_dma_buffer.addr_, EP0_DMA_SIZE);
      const uintptr_t start = reinterpret_cast<uintptr_t>(hw_.ep0_dma_buffer.addr_);
      uintptr_t at = static_cast<uintptr_t>(out0->DOEPDMA) - SETUP_SIZE;
      if (at < start || at + SETUP_SIZE > start + EP0_DMA_SIZE)
      {
        at = start;
      }
      std::memcpy(&packet, reinterpret_cast<const void*>(at), sizeof(packet));
    }
    else
    {
      std::memcpy(&packet, rx_setup_, sizeof(packet));
    }
  }
  STM32OtgEndpoint* ep = out_[0];
  if ((events & USB_OTG_DOEPINT_XFRC) != 0U)
  {
    // Filter out SETUP/status XFRC events per HAL and core_id_ rules.
    bool data = false;
    if (!hw_.dma)
    {
      data = !(core_id_ == USB_OTG_CORE_ID_310A && (events & USB_OTG_DOEPINT_STPKTRX));
    }
    else if (!setup)
    {
      data = (events & USB_OTG_DOEPINT_OTEPSPR) == 0U &&
             !(core_id_ > USB_OTG_CORE_ID_300A && (events & USB_OTG_DOEPINT_STPKTRX));
    }
    else
    {
      data = (out0->DOEPTSIZ & USB_OTG_DOEPTSIZ_PKTCNT) == 0U;
    }
    if (data && ep != nullptr)
    {
      ep->Complete(in_isr);
    }
    // DMA mode disables EP0 OUT on completion; re-arm to keep accepting SETUPs.
    if (hw_.dma && !setup)
    {
      ArmSetup();
    }
  }
  if (!setup)
  {
    return;
  }
  // Ordering contract: settle flagged EP0 completions before handing over SETUP.
  auto* in0 = InEp(0);
  if ((in0->DIEPINT & USB_OTG_DIEPINT_XFRC) != 0U)
  {
    Device()->DIEPEMPMSK &= ~1UL;
    in0->DIEPINT = USB_OTG_DIEPINT_XFRC;
    if (in_[0] != nullptr)
    {
      in_[0]->Complete(in_isr);
    }
  }
  // Core forces EP0 IN NAK on SETUP arrival (RM0468 p.2797); finish pending EP0 IN stop.
  if (in_[0] != nullptr && in_[0]->stopping_)
  {
    if (in_[0]->stop_failed_)
    {
      return;
    }
    if (!in_[0]->FinishStop(in_isr, true))
    {
      in_[0]->stop_failed_ = true;
      if (in_[0]->self_stop_)
      {
        NotifyStopFailed();
      }
      else
      {
        in_[0]->OnHardwareComplete(in_isr, 0U, ErrorCode::TIMEOUT);
      }
      return;
    }
  }
  setup_pending_ = false;
  OnSetup(in_isr, packet);
  if (hw_.dma && core_id_ > USB_OTG_CORE_ID_300A)
  {
    ArmSetup();
  }
}

void STM32USBOtgDevice::HandleIsoIncomplete(bool in_isr)
{
  // Incomplete iso IN: read frame parity before clearing flag, then stop matching active
  // EPs.
  const bool ended_odd = OddFrame(Device());
  core_->GINTSTS = USB_OTG_GINTSTS_IISOIXFR;
  for (uint8_t i = 1; i < endpoint_count_; ++i)
  {
    STM32OtgEndpoint* ep = in_[i];
    if (ep == nullptr || !ep->active_ ||
        ep->GetConfig().type != Endpoint::Type::ISOCHRONOUS)
    {
      continue;
    }
    const uint32_t control = InEp(i)->DIEPCTL;
    const bool armed_odd = (control & USB_OTG_DIEPCTL_EONUM_DPID) != 0U;
    if ((control & USB_OTG_DIEPCTL_EPENA) == 0U || armed_odd != ended_odd)
    {
      continue;
    }
    if (ep->stopping_)
    {
      continue;
    }
    const auto outcome = ep->StopIn();
    if (outcome.result == ErrorCode::PENDING)
    {
      // Backend-issued stop: report as plain completion with FAILED when done.
      ep->self_stop_ = true;
      ep->stop_report_ = ErrorCode::FAILED;
      continue;
    }
    ep->active_ = false;
    ep->OnHardwareComplete(
        in_isr, outcome.actual,
        outcome.result == ErrorCode::OK ? ErrorCode::OK : ErrorCode::FAILED);
  }
}

void STM32USBOtgDevice::HandleSof(bool in_isr)
{
  core_->GINTSTS = USB_OTG_GINTSTS_SOF;
  const uint32_t position =
      (Device()->DSTS & USB_OTG_DSTS_FNSOF) >> USB_OTG_DSTS_FNSOF_Pos;
  // Skip duplicate SOF interrupt for the same DSTS.FNSOF position.
  if (position == last_sof_position_)
  {
    return;
  }
  last_sof_position_ = position;
  if (in_stops_ != 0U || out_stops_ != 0U)
  {
    CountStopTimeouts(in_isr);
  }
  if (GetSpeed() == USB::Speed::HIGH)
  {
    OnStartOfFrame(in_isr, static_cast<uint16_t>(position >> 3U),
                   static_cast<uint8_t>(position & 7U));
  }
  else
  {
    OnStartOfFrame(in_isr, static_cast<uint16_t>(position & 0x7FFU));
  }
}

// ---------------------------------------------------------------------------
// Endpoint
// ---------------------------------------------------------------------------

STM32OtgEndpoint::STM32OtgEndpoint(STM32OtgController& controller, EPNumber number,
                                   Direction direction, size_t fifo_size, RawData buffer)
    : SingleEndpoint(number, direction, buffer),
      controller_(controller),
      fifo_size_(fifo_size)
{
  // EP0 OUT DMA uses controller ep0_dma_buffer; others DMA directly to slot memory.
  if (Dma() && !(number == EPNumber::EP0 && direction == Direction::OUT))
  {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    constexpr size_t DMA_ALIGN = HW_CACHE_LINE_SIZE;
#else
    constexpr size_t DMA_ALIGN = 4U;
#endif
    const size_t slots = (number == EPNumber::EP0) ? 1U : 2U;
    REQUIRE(reinterpret_cast<uintptr_t>(buffer.addr_) % DMA_ALIGN == 0U);
    REQUIRE((buffer.size_ / slots) % DMA_ALIGN == 0U);
  }
  const uint8_t num = EPNumberToInt8(number);
  REQUIRE(num < controller.endpoint_count_);
  if (direction == Direction::IN)
  {
    controller.in_[num] = this;
  }
  else
  {
    controller.out_[num] = this;
  }
}

Endpoint::HwLimits STM32OtgEndpoint::HardwareLimits(Direction direction, Type type) const
{
  const size_t room =
      direction == Direction::IN ? fifo_size_ : controller_.rx_packet_limit_;
  HwLimits limits;
  if (type == Type::CONTROL)
  {
    // DIEPTSIZ0: 7-bit XFRSIZ, 2-bit PKTCNT; DOEPTSIZ0: 1-bit PKTCNT (RM0468 p.2734,
    // p.2740).
    limits.max_packet_size = LibXR::min<size_t>(64U, room);
    limits.max_packets = 1U;
    limits.max_bytes = limits.max_packet_size;
    // EP0 OUT uses device buffer or RX FIFO copy; EP0 IN DMA reads slot directly.
    limits.direct_memory = direction == Direction::IN && Dma();
    return limits;
  }
  limits.direct_memory = Dma();
  limits.max_packet_size = room;
  if (type == Type::ISOCHRONOUS)
  {
    // MULCNT=1: one transaction per frame.
    limits.max_packets = 1U;
    limits.max_bytes = room;
    return limits;
  }
  limits.max_packets = MAX_PACKETS;
  limits.max_bytes = MAX_BYTES;
  return limits;
}

void STM32OtgEndpoint::ConfigureHardware(const Config& cfg)
{
  const uint8_t num = Num();
  const uint32_t packet = cfg.max_packet_size;
  auto* dev = controller_.Device();
  if (IsIn())
  {
    auto* regs = controller_.InEp(num);
    dev->DAINTMSK |= 1UL << num;
    if (num == 0U)
    {
      UpdateEpCtl(regs->DIEPCTL, Ep0SizeCode(packet), USB_OTG_DIEPCTL_MPSIZ);
      return;
    }
    UpdateEpCtl(regs->DIEPCTL,
                (packet & USB_OTG_DIEPCTL_MPSIZ) | EndpointType(cfg.type) |
                    (static_cast<uint32_t>(num) << USB_OTG_DIEPCTL_TXFNUM_Pos) |
                    USB_OTG_DIEPCTL_SD0PID_SEVNFRM | USB_OTG_DIEPCTL_USBAEP,
                USB_OTG_DIEPCTL_MPSIZ | USB_OTG_DIEPCTL_EPTYP | USB_OTG_DIEPCTL_TXFNUM);
    return;
  }
  dev->DAINTMSK |= (1UL << num) << 16U;
  // EP0 OUT 跟随 EP0 IN 的包大小。
  // EP0 OUT follows the EP0 IN packet size.
  if (num == 0U)
  {
    return;
  }
  auto* regs = controller_.OutEp(num);
  UpdateEpCtl(regs->DOEPCTL,
              (packet & USB_OTG_DOEPCTL_MPSIZ) | EndpointType(cfg.type) |
                  USB_OTG_DOEPCTL_SD0PID_SEVNFRM | USB_OTG_DOEPCTL_USBAEP,
              USB_OTG_DOEPCTL_MPSIZ | USB_OTG_DOEPCTL_EPTYP);
}

void STM32OtgEndpoint::CloseHardware(bool in_isr)
{
  UNUSED(in_isr);
  const uint8_t num = Num();
  if (num == 0U || controller_.halt_failed_)
  {
    return;
  }
  // Keep USBAEP set and assert SNAK on close; clearing USBAEP causes host pipe errors.
  auto* dev = controller_.Device();
  if (IsIn())
  {
    dev->DIEPEMPMSK &= ~(1UL << num);
    dev->DAINTMSK &= ~(1UL << num);
    UpdateEpCtl(controller_.InEp(num)->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
    return;
  }
  dev->DAINTMSK &= ~((1UL << num) << 16U);
  UpdateEpCtl(controller_.OutEp(num)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
}

ErrorCode STM32OtgEndpoint::StartHardware(const HwRequest& request, bool in_isr)
{
  UNUSED(in_isr);
  ASSERT_FROM_CALLBACK(!active_, in_isr);
  const uint8_t num = Num();
  const uint32_t packet = GetConfig().max_packet_size;
  const bool iso = GetConfig().type == Type::ISOCHRONOUS;
  // 核心按 HardwareLimits 保证长度。
  // The core keeps the length within HardwareLimits.
  ASSERT_FROM_CALLBACK(num == 0U || request.length <= MAX_BYTES, in_isr);
  const uint32_t length = static_cast<uint32_t>(request.length);
  const uint32_t packets = length == 0U ? 1U : (length + packet - 1U) / packet;
  hw_data_ = request.data;
  hw_length_ = request.length;
  hw_done_ = 0U;
  auto* dev = controller_.Device();

  if (IsIn())
  {
    auto* regs = controller_.InEp(num);
    // Bus reset clears USBAEP on non-EP0 endpoints (RM0468 p.2732).
    if (num != 0U && (regs->DIEPCTL & USB_OTG_DIEPCTL_USBAEP) == 0U)
    {
      return ErrorCode::STATE_ERR;
    }
    uint32_t size = (packets << PKTCNT_POS) | length;
    if (iso)
    {
      size |= 1UL << MULCNT_POS;
    }
    regs->DIEPTSIZ = size;
    if (Dma())
    {
      if (length != 0U)
      {
        STM32_CleanDCacheByAddr(hw_data_, length);
      }
      regs->DIEPDMA = Address(hw_data_);
    }
    uint32_t ctl_set = USB_OTG_DIEPCTL_CNAK | USB_OTG_DIEPCTL_EPENA;
    if (iso)
    {
      ctl_set |= OddFrame(dev) ? USB_OTG_DIEPCTL_SD0PID_SEVNFRM : USB_OTG_DIEPCTL_SODDFRM;
    }
    active_ = true;
    UpdateEpCtl(regs->DIEPCTL, ctl_set);
    if (!Dma() && length != 0U)
    {
      // 立即写入当前能放下的数据，而不是等待下一次 TXFE 中断。
      // Write what fits now instead of waiting for the next TXFE interrupt.
      FillFifo();
      if (hw_done_ < hw_length_)
      {
        dev->DIEPEMPMSK |= 1UL << num;
      }
    }
    if (num == 0U && controller_.SetupLatched())
    {
      // Retract if an undelivered SETUP arrived before CNAK took effect.
      dev->DIEPEMPMSK &= ~1UL;
      UpdateEpCtl(regs->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
      if (DisableIn())
      {
        active_ = false;
        return ErrorCode::FAILED;
      }
      // Packet on the wire: finish as backend-issued stop before SETUP hand-over.
      self_stop_ = true;
      stop_report_ = ErrorCode::ABORTED;
      BeginPending();
    }
    return ErrorCode::OK;
  }

  auto* regs = controller_.OutEp(num);
  uint32_t out_ctl_set = USB_OTG_DOEPCTL_CNAK | USB_OTG_DOEPCTL_EPENA;
  if (num == 0U)
  {
    // Do not overwrite DOEPDMA while an undelivered SETUP is latched.
    if (controller_.SetupLatched())
    {
      return ErrorCode::FAILED;
    }
    // 一次一个包，收进 EP0 缓冲（DMA）或由 CPU 拷进槽（FIFO）；EP0 持续接收 SETUP。
    // 长度 0（状态阶段）也编程一个满包，数据丢弃。
    // One packet at a time into the EP0 buffer (DMA) or copied into the slot by the CPU
    // (FIFO); EP0 keeps accepting SETUPs. Length 0 (status stage) also programs a full
    // packet and drops its data.
    hw_programmed_ = packet;
    regs->DOEPTSIZ = USB_OTG_DOEPTSIZ_STUPCNT | (1UL << PKTCNT_POS) | packet;
    if (Dma())
    {
      regs->DOEPDMA = Address(controller_.hw_.ep0_dma_buffer.addr_);
    }
  }
  else
  {
    if ((regs->DOEPCTL & USB_OTG_DOEPCTL_USBAEP) == 0U)
    {
      return ErrorCode::STATE_ERR;
    }
    // Length is a packet multiple; OUT sizes are word-aligned (RM0468 p.2801).
    ASSERT_FROM_CALLBACK(length != 0U, in_isr);
    const uint32_t size = (length + 3U) & ~3U;
    hw_programmed_ = size;
    regs->DOEPTSIZ = (packets << PKTCNT_POS) | size;
    if (Dma())
    {
      // Clean cache first so dirty-line eviction cannot overwrite DMA-received bytes.
      STM32_CleanDCacheByAddr(hw_data_, (size + HW_CACHE_LINE_SIZE - 1U) /
                                            HW_CACHE_LINE_SIZE * HW_CACHE_LINE_SIZE);
      regs->DOEPDMA = Address(hw_data_);
    }
    if (iso)
    {
      out_ctl_set |=
          OddFrame(dev) ? USB_OTG_DOEPCTL_SD0PID_SEVNFRM : USB_OTG_DOEPCTL_SODDFRM;
    }
  }
  active_ = true;
  UpdateEpCtl(regs->DOEPCTL, out_ctl_set);
  if (num == 0U && controller_.SetupLatched())
  {
    // EP0 OUT cannot be disabled; restore SNAK if a SETUP arrived after load.
    UpdateEpCtl(regs->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
    active_ = false;
    return ErrorCode::FAILED;
  }
  return ErrorCode::OK;
}

void STM32OtgEndpoint::FillFifo()
{
  const uint8_t num = Num();
  auto* dev = controller_.Device();
  if (!active_ || stopping_)
  {
    dev->DIEPEMPMSK &= ~(1UL << num);
    return;
  }
  auto* regs = controller_.InEp(num);
  volatile uint32_t& fifo = controller_.Fifo(num);
  // 受空闲 FIFO 空间限制；只写整包。
  // Bounded by the free FIFO space; whole packets only.
  while (hw_done_ < hw_length_)
  {
    const size_t length =
        LibXR::min(hw_length_ - hw_done_, size_t{GetConfig().max_packet_size});
    const uint32_t words = static_cast<uint32_t>((length + 3U) / 4U);
    if ((regs->DTXFSTS & USB_OTG_DTXFSTS_INEPTFSAV) < words)
    {
      break;
    }
    // 整字用常量长度拷贝（编译为一条非对齐读），末尾不足一个字的部分单独拷一次。
    // Whole words are copied with a constant length (one unaligned load each); the
    // part short of a word at the end is copied once.
    const uint8_t* source = hw_data_ + hw_done_;
    size_t offset = 0U;
    for (; offset + 4U <= length; offset += 4U)
    {
      uint32_t value = 0U;
      std::memcpy(&value, source + offset, 4U);
      fifo = value;
    }
    if (offset < length)
    {
      uint32_t value = 0U;
      std::memcpy(&value, source + offset, length - offset);
      fifo = value;
    }
    hw_done_ += length;
  }
  if (hw_done_ >= hw_length_)
  {
    dev->DIEPEMPMSK &= ~(1UL << num);
  }
}

void STM32OtgEndpoint::ReadFifo(size_t bytes)
{
  volatile uint32_t& fifo = controller_.Fifo(0);
  // Pop and discard data arriving after stop was issued.
  const size_t room =
      active_ && !stopping_ && hw_length_ > hw_done_ ? hw_length_ - hw_done_ : 0U;
  const size_t take = LibXR::min(bytes, room);
  uint8_t* target = hw_data_ + hw_done_;
  size_t offset = 0;
  for (; offset + 4U <= take; offset += 4U)
  {
    const uint32_t value = fifo;
    std::memcpy(target + offset, &value, 4U);
  }
  for (; offset < bytes; offset += 4U)
  {
    const uint32_t value = fifo;
    if (offset < take)
    {
      std::memcpy(target + offset, &value, take - offset);
    }
  }
  hw_done_ += take;
}

size_t STM32OtgEndpoint::OutBytes() const
{
  if (!Dma())
  {
    return hw_done_;
  }
  const size_t remaining = controller_.OutEp(Num())->DOEPTSIZ & USB_OTG_DOEPTSIZ_XFRSIZ;
  const size_t received = hw_programmed_ > remaining ? hw_programmed_ - remaining : 0U;
  const size_t actual = LibXR::min(received, hw_length_);
  if (Num() == 0U)
  {
    STM32_InvalidateDCacheByAddr(controller_.hw_.ep0_dma_buffer.addr_, EP0_DMA_SIZE);
    if (actual != 0U)
    {
      std::memcpy(hw_data_, controller_.hw_.ep0_dma_buffer.addr_, actual);
    }
  }
  else if (actual != 0U)
  {
    STM32_InvalidateDCacheByAddr(hw_data_, actual);
  }
  return actual;
}

size_t STM32OtgEndpoint::InBytesSent() const
{
  const size_t packet = GetConfig().max_packet_size;
  const size_t remaining =
      (controller_.InEp(Num())->DIEPTSIZ & USB_OTG_DIEPTSIZ_PKTCNT) >> PKTCNT_POS;
  const size_t total = hw_length_ == 0U ? 1U : (hw_length_ + packet - 1U) / packet;
  // PKTCNT decrements when leaving FIFO; last packet may still lack host ACK.
  size_t sent = total > remaining ? total - remaining : 0U;
  if (sent != 0U)
  {
    --sent;
  }
  return LibXR::min(sent * packet, hw_length_);
}

void STM32OtgEndpoint::Complete(bool in_isr)
{
  if (!active_ || stop_failed_)
  {
    return;
  }
  // Self-completion while stopping also retires the pending stop.
  const size_t actual =
      IsIn() ? hw_length_ : (stopping_ && !Dma() ? hw_done_ : OutBytes());
  EndPending();
  active_ = false;
  OnHardwareComplete(in_isr, actual, ErrorCode::OK);
}

Endpoint::StopOutcome STM32OtgEndpoint::StopHardware(bool in_isr)
{
  UNUSED(in_isr);
  // 控制器停止或复位之后，硬件上已没有这个请求。
  // After the controller was stopped or reset the request is no longer on the hardware.
  if (!active_)
  {
    return {ErrorCode::ABORTED, 0U};
  }
  if (controller_.halt_failed_)
  {
    return {ErrorCode::PENDING, 0U};
  }
  // Core stops supersede any pending backend-issued stop or prior TIMEOUT.
  self_stop_ = false;
  stop_failed_ = false;
  StopOutcome outcome;
  if (IsIn())
  {
    outcome = StopIn();
  }
  else if (Num() == 0U)
  {
    outcome = StopOutEp0();
  }
  else
  {
    outcome = StopOut();
  }
  if (outcome.result != ErrorCode::PENDING)
  {
    EndPending();
    active_ = false;
  }
  return outcome;
}

void STM32OtgEndpoint::BeginPending()
{
  if (stopping_)
  {
    return;
  }
  stopping_ = true;
  stop_sofs_ = 0U;
  if (IsIn())
  {
    if (controller_.in_stops_++ == 0U)
    {
      controller_.Device()->DIEPMSK |= USB_OTG_DIEPMSK_INEPNEM;
    }
  }
  else if (controller_.out_stops_++ == 0U)
  {
    controller_.core_->GINTMSK |= USB_OTG_GINTMSK_GONAKEFFM;
  }
}

void STM32OtgEndpoint::EndPending()
{
  self_stop_ = false;
  stop_failed_ = false;
  if (!stopping_)
  {
    return;
  }
  stopping_ = false;
  stop_sofs_ = 0U;
  if (IsIn())
  {
    if (--controller_.in_stops_ == 0U)
    {
      controller_.Device()->DIEPMSK &= ~USB_OTG_DIEPMSK_INEPNEM;
    }
  }
  else if (--controller_.out_stops_ == 0U)
  {
    controller_.core_->GINTMSK &= ~USB_OTG_GINTMSK_GONAKEFFM;
    controller_.Device()->DCTL |= USB_OTG_DCTL_CGONAK;
  }
}

bool STM32OtgEndpoint::FinishStop(bool in_isr, bool quiescent)
{
  ASSERT_FROM_CALLBACK(stopping_, in_isr);
  if (IsIn())
  {
    auto* regs = controller_.InEp(Num());
    const bool enabled = (regs->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0U;
    if (enabled && !quiescent && (regs->DIEPINT & USB_OTG_DIEPINT_INEPNE) == 0U)
    {
      return false;
    }
    if (!DisableIn())
    {
      return false;
    }
  }
  else
  {
    const bool enabled =
        (controller_.OutEp(Num())->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0U;
    const bool nak_effective =
        (controller_.core_->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U;
    if (enabled && !nak_effective)
    {
      return false;
    }
    if (!DisableOut())
    {
      return false;
    }
  }
  const StopOutcome outcome = DisabledOutcome();
  // 后端自己发起的停止没有核心在等：作为普通完成报告。
  // A stop the backend issued has no core waiting: it is reported as a plain completion.
  const ErrorCode result =
      (self_stop_ && outcome.result != ErrorCode::OK) ? stop_report_ : outcome.result;
  EndPending();
  active_ = false;
  OnHardwareComplete(in_isr, outcome.actual, result);
  return true;
}

Endpoint::StopOutcome STM32OtgEndpoint::StopIn()
{
  // RM0468 p.2807: SNAK -> INEPNE -> EPDIS|SNAK -> EPDISD -> TX FIFO flush.
  // If NAKSTS is already 1 (e.g. set by SETUP, p.2797), disable immediately;
  // otherwise wait for INEPNE without spinning on the bus.
  const uint8_t num = Num();
  auto* regs = controller_.InEp(num);
  controller_.Device()->DIEPEMPMSK &= ~(1UL << num);
  const uint32_t ctl = regs->DIEPCTL;
  if ((ctl & USB_OTG_DIEPCTL_EPENA) != 0U)
  {
    bool effective = !stopping_ && (ctl & USB_OTG_DIEPCTL_NAKSTS) != 0U;
    if (stopping_)
    {
      effective = (regs->DIEPINT & USB_OTG_DIEPINT_INEPNE) != 0U;
    }
    else if (!effective)
    {
      regs->DIEPINT = USB_OTG_DIEPINT_INEPNE;
      UpdateEpCtl(regs->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
      effective = (regs->DIEPINT & USB_OTG_DIEPINT_INEPNE) != 0U ||
                  (regs->DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0U;
    }
    if (!effective || !DisableIn())
    {
      BeginPending();
      return {ErrorCode::PENDING, 0U};
    }
  }
  return DisabledOutcome();
}

bool STM32OtgEndpoint::DisableIn()
{
  const uint8_t num = Num();
  auto* regs = controller_.InEp(num);
  auto* core = controller_.core_;
  if ((regs->DIEPCTL & USB_OTG_DIEPCTL_EPENA) != 0U)
  {
    regs->DIEPINT = USB_OTG_DIEPINT_EPDISD;
    UpdateEpCtl(regs->DIEPCTL, USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK);
    if (!Spin(
            [regs]()
            {
              return (regs->DIEPINT & USB_OTG_DIEPINT_EPDISD) != 0U ||
                     (regs->DIEPCTL & USB_OTG_DIEPCTL_EPENA) == 0U;
            }))
    {
      return false;
    }
  }
  regs->DIEPINT = USB_OTG_DIEPINT_INEPNE | USB_OTG_DIEPINT_EPDISD;
  // Flush TX FIFO after disable (RM0468 p.2807).
  if (!Spin([core]() { return (core->GRSTCTL & USB_OTG_GRSTCTL_AHBIDL) != 0U; }))
  {
    return false;
  }
  core->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (static_cast<uint32_t>(num) << 6U);
  return Spin([core]() { return (core->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) == 0U; });
}

Endpoint::StopOutcome STM32OtgEndpoint::DisabledOutcome()
{
  // 端点已不使能。XFRC 置位表示整个请求已完成；没有 XFRC（停住了，或控制器复位清掉了
  // 事件）时 IN 按 PKTCNT 算主机取走的字节，OUT 报已收到的字节。停止未结束期间 FIFO
  // 模式不再往槽里拷，OUT 的字节数取停止时已拷的。
  // The endpoint is disabled now. XFRC means the whole request completed; without it
  // (stopped, or a controller reset cleared the events) IN counts what the host took by
  // PKTCNT and OUT reports what was received. While a stop is pending FIFO mode copies
  // nothing more into the slot, so OUT takes the bytes copied when the stop was issued.
  if (IsIn())
  {
    auto* regs = controller_.InEp(Num());
    if ((regs->DIEPINT & USB_OTG_DIEPINT_XFRC) != 0U)
    {
      regs->DIEPINT = USB_OTG_DIEPINT_XFRC;
      return {ErrorCode::OK, hw_length_};
    }
    return {ErrorCode::ABORTED, InBytesSent()};
  }
  auto* regs = controller_.OutEp(Num());
  const size_t actual = (stopping_ && !Dma()) ? hw_done_ : OutBytes();
  if ((regs->DOEPINT & USB_OTG_DOEPINT_XFRC) != 0U)
  {
    regs->DOEPINT = USB_OTG_DOEPINT_XFRC;
    return {ErrorCode::OK, actual};
  }
  return {ErrorCode::ABORTED, actual};
}

Endpoint::StopOutcome STM32OtgEndpoint::StopOut()
{
  // RM0468 p.2799-2800: global OUT NAK -> EPDIS|SNAK -> EPDISD -> clear global OUT NAK.
  // Several OUT stops share one global OUT NAK; the last one clears it.
  auto* regs = controller_.OutEp(Num());
  auto* core = controller_.core_;
  if (!Dma() && !stopping_)
  {
    // 已在 RX FIFO 里的数据属于停止之前，先收下。
    // Data already in the RX FIFO predates the stop and is taken first.
    controller_.DrainRxFifo();
  }
  if ((regs->DOEPCTL & USB_OTG_DOEPCTL_EPENA) != 0U)
  {
    // 别的 OUT 端点的停止已经占着全局 OUT NAK 时共用，不再写 SGONAK。
    // When the stop of another OUT endpoint holds the global OUT NAK already it is
    // shared and SGONAK is not written again.
    if (controller_.out_stops_ == 0U)
    {
      controller_.RequestGlobalOutNak();
    }
    const bool effective = (core->GINTSTS & USB_OTG_GINTSTS_BOUTNAKEFF) != 0U;
    // Set stopping_ before DisableOut so data popped during handshake is dropped.
    BeginPending();
    if (!effective || !DisableOut())
    {
      return {ErrorCode::PENDING, 0U};
    }
  }
  return DisabledOutcome();
}

bool STM32OtgEndpoint::DisableOut()
{
  auto* regs = controller_.OutEp(Num());
  if ((regs->DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0U)
  {
    return true;
  }
  regs->DOEPINT = USB_OTG_DOEPINT_EPDISD;
  UpdateEpCtl(regs->DOEPCTL, USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK);
  const bool fifo = !Dma();
  STM32OtgController& controller = controller_;
  const bool disabled = Spin(
      [regs, fifo, &controller]()
      {
        if (fifo)
        {
          controller.DrainRxFifo();
        }
        return (regs->DOEPINT & USB_OTG_DOEPINT_EPDISD) != 0U ||
               (regs->DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0U;
      });
  if (disabled)
  {
    regs->DOEPINT = USB_OTG_DOEPINT_EPDISD;
  }
  return disabled;
}

Endpoint::StopOutcome STM32OtgEndpoint::StopOutEp0()
{
  // EP0 OUT cannot be disabled (RM0468 p.2736); SNAK suffices as hardware never writes
  // slot.
  auto* regs = controller_.OutEp(0);
  UpdateEpCtl(regs->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
  const uint32_t events = regs->DOEPINT;
  if ((events & USB_OTG_DOEPINT_XFRC) != 0U && (events & USB_OTG_DOEPINT_STUP) == 0U)
  {
    bool data = false;
    if (!Dma())
    {
      data = !(controller_.core_id_ == USB_OTG_CORE_ID_310A &&
               (events & USB_OTG_DOEPINT_STPKTRX) != 0U);
    }
    else
    {
      data = (events & USB_OTG_DOEPINT_OTEPSPR) == 0U &&
             !(controller_.core_id_ > USB_OTG_CORE_ID_300A &&
               (events & USB_OTG_DOEPINT_STPKTRX) != 0U);
    }
    regs->DOEPINT = USB_OTG_DOEPINT_XFRC;
    if (data)
    {
      return {ErrorCode::OK, OutBytes()};
    }
  }
  return {ErrorCode::ABORTED, Dma() ? 0U : hw_done_};
}

ErrorCode STM32OtgEndpoint::StallHardware(bool in_isr)
{
  UNUSED(in_isr);
  const uint8_t num = Num();
  if (IsIn())
  {
    UpdateEpCtl(controller_.InEp(num)->DIEPCTL, USB_OTG_DIEPCTL_STALL);
    return ErrorCode::OK;
  }
  UpdateEpCtl(controller_.OutEp(num)->DOEPCTL, USB_OTG_DOEPCTL_STALL);
  // DMA 时只有 EP0 OUT 使能 core 才存 SETUP；被 STALL 的请求没有状态阶段来重新使能它
  // （HAL_PCD_EP_SetStall 也这样做）。
  // With DMA a SETUP is stored only while EP0 OUT is enabled, and a stalled request has
  // no status stage to enable it again (as HAL_PCD_EP_SetStall does).
  if (num == 0U && Dma())
  {
    controller_.ArmSetup();
  }
  return ErrorCode::OK;
}

ErrorCode STM32OtgEndpoint::ClearStallHardware(bool in_isr)
{
  UNUSED(in_isr);
  const uint8_t num = Num();
  // 下一个 SETUP 会清除 EP0 STALL / The next SETUP clears an EP0 STALL.
  if (num == 0U)
  {
    return ErrorCode::OK;
  }
  // Single write: write 0 to EPENA/EPDIS/CNAK/SNAK/SD1PID to leave them unchanged.
  const uint32_t data0 =
      (GetConfig().type == Type::BULK || GetConfig().type == Type::INTR)
          ? USB_OTG_DIEPCTL_SD0PID_SEVNFRM
          : 0U;
  volatile uint32_t& ctl =
      IsIn() ? controller_.InEp(num)->DIEPCTL : controller_.OutEp(num)->DOEPCTL;
  UpdateEpCtl(ctl, data0, USB_OTG_DIEPCTL_STALL);
  return ErrorCode::OK;
}

// ---------------------------------------------------------------------------
// 实例与中断向量 / Instances and vectors
// ---------------------------------------------------------------------------

#if defined(USB_OTG_FS)
STM32USBDeviceOtgFS::STM32USBDeviceOtgFS(
    const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData> RX_EP_CFGS,
    const std::initializer_list<EPInConfig> TX_EP_CFGS,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
    ConstRawData uid)
    : STM32USBOtgDevice(OTG_FS_INDEX, USB_OTG_FS, OTG_FS_IRQn, OTG_FS_ENDPOINTS,
                        OTG_FS_FIFO, hw, rx_fifo_size, RX_EP_CFGS, TX_EP_CFGS,
                        packet_size, vid, pid, bcd, LANG_LIST, CONFIGS, uid)
{
}
#endif

#if defined(USB_OTG_HS)
STM32USBDeviceOtgHS::STM32USBDeviceOtgHS(
    const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData> RX_EP_CFGS,
    const std::initializer_list<EPInConfig> TX_EP_CFGS,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
    ConstRawData uid)
    : STM32USBOtgDevice(OTG_HS_INDEX, USB_OTG_HS, OTG_HS_IRQ, OTG_HS_ENDPOINTS,
                        OTG_HS_FIFO, hw, rx_fifo_size, RX_EP_CFGS, TX_EP_CFGS,
                        packet_size, vid, pid, bcd, LANG_LIST, CONFIGS, uid)
{
}
#endif

#if !defined(USB_OTG_HS) && defined(USB1_OTG_HS)
STM32USBDeviceOtgHS1::STM32USBDeviceOtgHS1(
    const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData> RX_EP_CFGS,
    const std::initializer_list<EPInConfig> TX_EP_CFGS,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
    ConstRawData uid)
    : STM32USBOtgDevice(OTG_HS1_INDEX, USB1_OTG_HS, USB1_OTG_HS_IRQn, OTG_HS1_ENDPOINTS,
                        OTG_HS1_FIFO, hw, rx_fifo_size, RX_EP_CFGS, TX_EP_CFGS,
                        packet_size, vid, pid, bcd, LANG_LIST, CONFIGS, uid)
{
}
#endif

#if !defined(USB_OTG_HS) && defined(USB2_OTG_HS)
STM32USBDeviceOtgHS2::STM32USBDeviceOtgHS2(
    const HardwareConfig& hw, size_t rx_fifo_size,
    const std::initializer_list<RawData> RX_EP_CFGS,
    const std::initializer_list<EPInConfig> TX_EP_CFGS,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
    ConstRawData uid)
    : STM32USBOtgDevice(OTG_HS2_INDEX, USB2_OTG_HS, USB2_OTG_HS_IRQn, OTG_HS2_ENDPOINTS,
                        OTG_HS2_FIFO, hw, rx_fifo_size, RX_EP_CFGS, TX_EP_CFGS,
                        packet_size, vid, pid, bcd, LANG_LIST, CONFIGS, uid)
{
}
#endif

// Entry from wrapped HAL_PCD_IRQHandler (stm32_usb_wrap.cpp); falls back to IPSR if
// Instance is null.
extern "C" void libxr_stm32_otg_dispatch(PCD_HandleTypeDef* hpcd)
{
  USB_OTG_GlobalTypeDef* core = hpcd != nullptr ? hpcd->Instance : nullptr;
  if (core == nullptr)
  {
    const int32_t irq = static_cast<int32_t>(__get_IPSR()) - 16;
#if defined(USB_OTG_FS)
    if (irq == OTG_FS_IRQn)
    {
      core = USB_OTG_FS;
    }
#endif
#if defined(USB_OTG_HS)
    if (irq == OTG_HS_IRQ)
    {
      core = USB_OTG_HS;
    }
#endif
#if !defined(USB_OTG_HS) && defined(USB1_OTG_HS)
    if (irq == USB1_OTG_HS_IRQn)
    {
      core = USB1_OTG_HS;
    }
#endif
#if !defined(USB_OTG_HS) && defined(USB2_OTG_HS)
    if (irq == USB2_OTG_HS_IRQn)
    {
      core = USB2_OTG_HS;
    }
#endif
    if (core == nullptr)
    {
      return;
    }
  }
  STM32USBOtgDevice::Dispatch(core);
}

#endif
