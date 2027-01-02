// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include "ch32_usb_fsdev.hpp"

#include "ch32_usb_rcc.hpp"
#include "ch32_usbcan_shared.hpp"

#if defined(RCC_APB1Periph_USB)

#if !defined(CAN1)
#error "The USBD low-priority vector is defined together with CAN1 in ch32_usbcan_shared."
#endif

namespace LibXR
{

namespace
{

using USB::FSDevDevice;

// Manual 21.3 (p.326): endpoint regs 0x40005C00, common regs 0x40005C40;
// shared 512 B PMA at 0x40006000 (manual p.322, 2-byte aligned p.336).
constexpr uintptr_t REGISTERS = 0x40005C00UL;
constexpr uintptr_t PACKET_MEMORY = 0x40006000UL;
constexpr size_t PACKET_MEMORY_SIZE = 512U;
constexpr uint8_t PMA_WORD_STRIDE = 2U;
constexpr uint8_t PMA_ALIGNMENT = 2U;

static_assert(PACKET_MEMORY_SIZE == CH32UsbCanShared::USBD_PMA_BYTES_SOLO,
              "the PMA size differs from the size shared with CAN");

void OnLowPriorityInterrupt() { FSDevDevice::Dispatch(); }

void OnHighPriorityInterrupt() { FSDevDevice::Dispatch(); }

void MatchHighPriority()
{
  NVIC->IPRIOR[static_cast<uint32_t>(USB_HP_CAN1_TX_IRQn)] =
      NVIC->IPRIOR[static_cast<uint32_t>(USB_LP_CAN1_RX0_IRQn)];
}

}  // namespace

USB::FSDevDevice::MemoryMap CH32USBDeviceFS::ControllerMemoryMap()
{
  return {REGISTERS, PACKET_MEMORY, PACKET_MEMORY_SIZE, PMA_WORD_STRIDE, PMA_ALIGNMENT};
}

size_t CH32USBDeviceFS::PmaLimit(size_t requested)
{
  const size_t available = CH32UsbCanShared::usb_pma_limit_bytes();
  REQUIRE(requested <= available);
  // Fix PMA layout; no CH32CAN may be constructed afterwards.
  CH32UsbCanShared::usb_pma_configured.store(1U, std::memory_order_release);
  return requested == 0U ? available : requested;
}

CH32USBDeviceFS::CH32USBDeviceFS(
    const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count,
    std::optional<uint8_t> irq_priority)
    : USB::FSDevDevice(ControllerMemoryMap(), rx_ep_cfgs, tx_ep_cfgs, packet_size, vid,
                       pid, bcd, languages, configs, uid, PmaLimit(pma_limit), slot_count)
{
  InitPlatform(irq_priority);
}

void CH32USBDeviceFS::InitPlatform(std::optional<uint8_t> irq_priority)
{
#if defined(RCC_APB2Periph_GPIOA) && defined(GPIOA) && defined(GPIO_Pin_11) && \
    defined(GPIO_Pin_12)
  // Manual p.321 21.2.2 1): drive PA11/PA12 low first when DP detach drive is enabled,
  // then switch to floating inputs for the transceiver.
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
  GPIO_InitTypeDef gpio{};
  gpio.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;
  gpio.GPIO_Speed = GPIO_Speed_50MHz;
#if LIBXR_CH32_USBD_DP_DETACH
  GPIO_ResetBits(GPIOA, GPIO_Pin_11 | GPIO_Pin_12);
  gpio.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOA, &gpio);
#endif
  gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOA, &gpio);
#endif

  // Manual p.321 21.2.2 2): configure 48 MHz clock before enabling USBD clock.
  CH32UsbRcc::ConfigureUsb48M();
#if defined(RCC_USBCLK48MCLKSource_USBPHY) && defined(RCC_AHBPeriph_USBHS)
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
#endif
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USB, ENABLE);

  // Select full speed (pull-up on D+).
  EXTEN->EXTEN_CTR &= ~EXTEN_USBD_LS;

  // Equal LP/HP priority prevents Dispatch re-entry; enable EP0 workarounds & RX count
  // latch.
  EnableEp0FastAck();
  EnableEp0LateStatus();
  EnableEp0EarlyOut();
  EnableEp0BulkGate();
  EnableRxCountLatch();

  // Register handlers and align priorities before enabling lines (IRQs start on Start).
  SetSharedIrq(CH32UsbCanShared::K_USB_CAN_IRQ_SHARE);
  CH32UsbCanShared::register_usb_lp_irq(&OnLowPriorityInterrupt);
  CH32UsbCanShared::register_usb_hp_irq(&OnHighPriorityInterrupt);
  if (irq_priority.has_value())
  {
    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, *irq_priority);
  }
  MatchHighPriority();
  DetachAtConstruction();
}

bool CH32USBDeviceFS::HoldDetached()
{
#if LIBXR_CH32_USBD_DP_DETACH
  // Power down transceiver and clear ISTR before gating USBD clock (registers/PMA kept).
  WriteCntr(static_cast<uint16_t>(USB::FSDEV_CNTR_FRES | USB::FSDEV_CNTR_PDWN));
  WriteRegister(USB::FSDEV_REG_ISTR, 0U);
  (void)ReadIstr();
#if defined(__riscv)
  __asm volatile("fence iorw, iorw" ::: "memory");
#elif defined(__ARM_ARCH)
  __asm volatile("dsb sy" ::: "memory");
#else
  __sync_synchronize();
#endif
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USB, DISABLE);
  // PA12 is CFGHR[19:16]; write 0 to latch before switching to 2 MHz push-pull output.
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
  dp_saved_[0] = GPIOA->CFGHR & (0xFUL << 16U);
  dp_saved_[1] = GPIOA->OUTDR & (1UL << 12U);
  GPIOA->BCR = 1UL << 12U;
  GPIOA->CFGHR =
      (GPIOA->CFGHR & ~(0xFUL << 16U)) | (0x2UL << 16U);  // 推挽 2 MHz / push-pull
  return true;
#else
  return false;
#endif
}

void CH32USBDeviceFS::ReleaseDetached()
{
#if LIBXR_CH32_USBD_DP_DETACH
  // Restore PA12 config before re-enabling USBD clock; ResetControllerBaseline clears
  // PDWN.
  GPIOA->CFGHR = (GPIOA->CFGHR & ~(0xFUL << 16U)) | dp_saved_[0];
  if (dp_saved_[1] != 0U)
  {
    GPIOA->BSHR = 1UL << 12U;
  }
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USB, ENABLE);
#endif
}

void CH32USBDeviceFS::Connect(bool on)
{
  if (on)
  {
    EXTEN->EXTEN_CTR |= EXTEN_USBD_PU_EN;
  }
  else
  {
    EXTEN->EXTEN_CTR &= ~EXTEN_USBD_PU_EN;
  }
}

void CH32USBDeviceFS::MaskInterrupt()
{
  NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
  NVIC_DisableIRQ(USB_HP_CAN1_TX_IRQn);
}

void CH32USBDeviceFS::UnmaskInterrupt()
{
  // Re-sync HP priority in case application modified LP priority.
  MatchHighPriority();
  NVIC_EnableIRQ(USB_HP_CAN1_TX_IRQn);
  NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
}

bool CH32USBDeviceFS::PendInterrupt()
{
  NVIC_SetPendingIRQ(USB_LP_CAN1_RX0_IRQn);
  WakeHeldOnPend();
  return true;
}

}  // namespace LibXR

#endif  // defined(RCC_APB1Periph_USB)

// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
