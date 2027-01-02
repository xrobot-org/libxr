#pragma once

#include "hardware_id.hpp"

namespace LibXR
{

/**
 * @brief TI MSPM0 系列硬件唯一 ID 实现 / TI MSPM0 hardware unique ID implementation
 *
 * @note  提取每颗芯片唯一的 4 字节（32-bit）`TRACEID`。在存在 `FLASH_ERR_01` 的系列
 *        （如 `MSPM0G151x/G351x/G352x`）上绝不隐式修改全局 `MCLK`：若 `.TrimTable`
 *        尚未缓存且当前运行于 `HSCLK` + `FLASHWAIT >= 2`，安全中止并返回空标识；请由
 *        早期板级初始化保证前提条件。
 *        Reads the per-die 4-byte `TRACEID`. Never mutates `MCLK` at runtime on
 *        `FLASH_ERR_01` devices: aborts cleanly returning empty if `.TrimTable` is not
 *        cached while running on `HSCLK` with `FLASHWAIT >= 2`.
 */
class MSPM0HardwareID : public HardwareID
{
 public:
  /**
   * @brief 读取当前 MSPM0 芯片 32-bit `TRACEID` / Read the MSPM0 32-bit per-die `TRACEID`
   */
  MSPM0HardwareID() noexcept;

  /**
   * @brief 使用自定义字节序列构造（测试或注入用） / Construct with custom bytes (for
   * testing/injection)
   * @param custom_id 自定义只读字节视图 / Custom raw data view
   */
  explicit MSPM0HardwareID(ConstRawData custom_id) noexcept : HardwareID(custom_id) {}
};

}  // namespace LibXR
