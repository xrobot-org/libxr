// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include "ch32_usb_fsdev.hpp"

#if defined(RCC_APB1Periph_USB)

namespace LibXR
{

CH32USBDeviceFS::CH32USBDeviceFS(
    USB::FSDevIso, const std::initializer_list<EPConfig>& rx_ep_cfgs,
    const std::initializer_list<EPConfig>& tx_ep_cfgs,
    USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
    uint16_t bcd,
    const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>& configs,
    ConstRawData uid, size_t pma_limit, uint8_t slot_count,
    std::optional<uint8_t> irq_priority)
    : USB::FSDevDevice(USB::FSDevIso{}, ControllerMemoryMap(), rx_ep_cfgs, tx_ep_cfgs,
                       packet_size, vid, pid, bcd, languages, configs, uid,
                       PmaLimit(pma_limit), slot_count),
      irq_priority_(irq_priority)
{
  InitPlatform();
}

}  // namespace LibXR

#endif  // defined(RCC_APB1Periph_USB)
// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
