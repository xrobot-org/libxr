#include "ch32_usbcan_shared.hpp"

namespace LibXR::CH32UsbCanShared
{
void register_usb_lp_irq(IrqFn fn) { lp_rx0_irq_table.RegisterAt(USB_IRQ_SLOT, fn); }

void register_usb_hp_irq(IrqFn fn) { hp_tx_irq_table.RegisterAt(USB_IRQ_SLOT, fn); }

void register_can1_rx0(IrqFn fn)
{
  if constexpr (K_USB_CAN_IRQ_SHARE)
  {
    lp_rx0_irq_table.RegisterAt(CAN1_IRQ_SLOT, fn);
  }
  else
  {
    (void)fn;
  }
}

void register_can1_tx(IrqFn fn)
{
  if constexpr (K_USB_CAN_IRQ_SHARE)
  {
    hp_tx_irq_table.RegisterAt(CAN1_IRQ_SLOT, fn);
  }
  else
  {
    (void)fn;
  }
}
}  // namespace LibXR::CH32UsbCanShared

#if defined(RCC_APB1Periph_USB) && defined(CAN1)

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" __attribute__((interrupt("WCH-Interrupt-fast"))) void
USB_LP_CAN1_RX0_IRQHandler(void)
{
  LibXR::CH32UsbCanShared::lp_rx0_irq_table.Dispatch();
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" __attribute__((interrupt("WCH-Interrupt-fast"))) void
USB_HP_CAN1_TX_IRQHandler(void)
{
  LibXR::CH32UsbCanShared::hp_tx_irq_table.Dispatch();
}

#endif
