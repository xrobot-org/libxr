#include "stm32_usb_fsdev.hpp"

#if defined(HAL_PCD_MODULE_ENABLED) && (defined(USB_BASE) || defined(USB_DRD_FS))

namespace LibXR
{

STM32USBDeviceDevFs::STM32USBDeviceDevFs(
    USB::FSDevIso, const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count)
    : USB::FSDevDevice(USB::FSDevIso{}, ControllerMemoryMap(), rx_ep_cfgs, tx_ep_cfgs,
                       packet_size, vid, pid, bcd, languages, configs, uid, pma_limit,
                       slot_count)
{
  InitPlatform();
}

}  // namespace LibXR

#endif
