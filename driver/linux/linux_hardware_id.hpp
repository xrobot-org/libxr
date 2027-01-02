#pragma once

#include <cstddef>
#include <cstdint>

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief Linux 平台硬件/主机唯一 ID 实现 / Linux machine unique ID implementation
 *
 * @note  仅零堆读取 `/etc/machine-id`（缺失或无效时回退
 * `/var/lib/dbus/machine-id`），严格校 验 32 位十六进制字符串及合法结尾（EOF / `\n` /
 * `\r\n`）并解码为 16 字节二进制； 全零、`uninitialized`
 * 或读取失败时安全置为空标识（`Empty() == true`）。 Reads `/etc/machine-id` (or
 * `/var/lib/dbus/machine-id`) without heap allocation, validates exact 32-hex encoding
 * with valid line endings, and stores 16 bytes; resets to empty if absent, uninitialized,
 * malformed, or all-zero.
 */
class LinuxHardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取并解析 Linux machine-id / Read and parse Linux machine-id
   */
  LinuxHardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit LinuxHardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}

  /**
   * @brief 严格解析 32 位十六进制 machine-id 文本 / Strictly parse 32-char hex machine-id
   * text
   * @param text 输入文本缓冲区 / Input text buffer
   * @param len  输入文本长度（字节） / Input text length in bytes
   * @param out  输出 16 字节二进制缓冲区 / Output 16-byte buffer
   * @return true 表示格式合法且非全零 / true if valid 32-hex machine-id and non-zero
   */
  static bool ParseMachineIdHex(const char* text, size_t len, uint8_t out[16]) noexcept;
};

}  // namespace LibXR
