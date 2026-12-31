#pragma once

#include <cstdint>
#include <cstring>

#include "flash.hpp"
#include "interface.hpp"

namespace LibXR
{

/**
 * @brief 适用于最小写入单元受限 Flash 的键值数据库（底层读写擦失败触发 `REQUIRE`） /
 *        Key-value database for Flash with min write-unit constraints (`REQUIRE` on I/O
 *        error)
 * @tparam MinWriteSize 最小写入单元字节数 / Minimum write unit size in bytes
 */
template <size_t MinWriteSize>
class DatabaseRaw : public Database
{
  static constexpr uint32_t FLASH_HEADER =
      0x12345678 + LIBXR_DATABASE_VERSION;  ///< 块头魔数 / Block header magic
  static constexpr uint32_t CHECKSUM_BYTE = 0x9abcedf0;  ///< 块尾标记 / Trailing marker
  static constexpr size_t MAX_DATA_SIZE = 0x01FFFFFFU;   ///< 最大数据长 / Max payload

#include "layout.hpp"

  /**
   * @brief 失效键回收阈值（运行期仅在写满时立刻回收，超阈值回收留待下次 `Init()`；
   *        单 Bank 大扇区板卡需保证构造前看门狗窗口足够） / Tombstone recycle
   *        threshold (runtime recycles only when full; threshold compaction deferred
   *        to `Init()`)
   */
  size_t recycle_threshold_ = 0;

  Flash& flash_;                        ///< 绑定的 Flash 设备 / Bound Flash device
  size_t block_size_;                   ///< 主/备单块大小 / Main/backup block size
  uint8_t write_buffer_[MinWriteSize];  ///< 最小写入单元复用缓冲 / Min-write scratch

  // 底层 Flash 读写辅助 / Low-level Flash I/O helpers
#include "flash_io.hpp"

  // 块级语义 / Block-level semantics
#include "block_ops.hpp"

  // 键级语义 / Key-level semantics
#include "key_ops.hpp"

 public:
  /// @brief 最大键名长度（不含 `\0`） / Max key name length (excluding `\0`)
  static constexpr size_t MAX_KEY_NAME_LENGTH = 126U;

#include "lifecycle.hpp"
};

}  // namespace LibXR
