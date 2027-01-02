#pragma once

#include "power.hpp"
#include "ti_msp_dl_config.h"

namespace LibXR
{

/**
 * @brief MSPM0 电源管理实现 / MSPM0 power manager implementation
 */
class MSPM0PowerManager : public PowerManager
{
 public:
  /**
   * @brief 构造并释放 SHUTDOWN 锁存的 IO / Construct and release SHUTDOWN-latched IO
   * @note 退出 SHUTDOWN 唤醒后须先重新配置引脚再构造 `MSPM0PowerManager`，因为构造
   *       函数会释放 IO 锁存。 /
   *       Reconfigure pins before constructing `MSPM0PowerManager` after SHUTDOWN
   *       wakeup, because construction releases the IO latch.
   */
  explicit MSPM0PowerManager();

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address
   * @param app_addr 应用入口或向量表地址；为 `0` 表示未配置 /
   *                 Application entry or vector table address; `0` leaves it unset
   * @note 退出 SHUTDOWN 唤醒后须先重新配置引脚再构造 `MSPM0PowerManager`，因为构造
   *       函数会释放 IO 锁存。 /
   *       Reconfigure pins before constructing `MSPM0PowerManager` after SHUTDOWN
   *       wakeup, because construction releases the IO latch.
   */
  explicit MSPM0PowerManager(std::uintptr_t app_addr);

  void Reset() override;

  void Shutdown() override;

 protected:
  void EnterBootloader() override;

  bool HasPlatformBootloader() const override { return true; }
};

}  // namespace LibXR
