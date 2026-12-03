// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include "ch32_hardware_id.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{

CH32HardwareID::CH32HardwareID() noexcept
{
#if defined(OB_BASE)
  constexpr uintptr_t OB_ADDR = static_cast<uintptr_t>(OB_BASE);
  constexpr uintptr_t ESIG_UID_ADDR =
      (OB_ADDR == 0x1FFFF300UL) ? 0x1FFFF3A8UL : 0x1FFFF7E8UL;
  uint32_t words[3]{};
  const auto* base = reinterpret_cast<volatile const uint32_t*>(ESIG_UID_ADDR);
  words[0] = base[0];
  words[1] = base[1];
  words[2] = base[2];
  if (words[0] != 0U || words[1] != 0U || words[2] != 0U)
  {
    Assign(words, sizeof(words));
  }
#endif
}

}  // namespace LibXR
// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
