#pragma once

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief 乐鑫 ESP32 系列硬件唯一 ID 实现 / Espressif ESP32 hardware unique ID
 * implementation
 *
 * @note  统一提取 6 字节出厂 eFuse MAC（`ESP_MAC_EFUSE_FACTORY`）。必须在 ESP-IDF eFuse
 *        与系统基础初始化完成后、非中断上下文中构造；构造后对象可只读且无锁使用。
 *        Reads the 6-byte factory eFuse MAC (`ESP_MAC_EFUSE_FACTORY`). Must be
 * constructed after ESP-IDF initialization in non-ISR context; safe to read afterward.
 */
class ESP32HardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取当前 ESP32 芯片出厂 MAC 作为硬件唯一 ID / Read factory MAC as hardware ID
   */
  ESP32HardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit ESP32HardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}
};

}  // namespace LibXR
