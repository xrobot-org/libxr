#include "esp_hardware_id.hpp"

#include "esp_idf_version.h"
#if __has_include("esp_mac.h")
#include "esp_mac.h"
#else
#include "esp_system.h"
#endif

namespace LibXR
{

ESP32HardwareID::ESP32HardwareID() noexcept
{
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  uint8_t mac[6]{};
  if (esp_read_mac(mac, ESP_MAC_EFUSE_FACTORY) != ESP_OK)
  {
    return;
  }
#else
  // IDF < 5.1 开启 SOC_IEEE802154_SUPPORTED 时该接口写入 8 字节，预留 8 B
  // 防止栈越界后仅取前 6 B。 Reserve 8 bytes on older IDF where SOC_IEEE802154_SUPPORTED
  // writes 8 bytes, keeping 6 B.
  uint8_t mac[8]{};
  if (esp_efuse_mac_get_default(mac) != ESP_OK)
  {
    return;
  }
#endif

  bool any_nonzero = false;
  for (size_t i = 0U; i < 6U; ++i)
  {
    if (mac[i] != 0U)
    {
      any_nonzero = true;
      break;
    }
  }
  if (any_nonzero)
  {
    Assign(mac, 6U);
  }
}

}  // namespace LibXR
