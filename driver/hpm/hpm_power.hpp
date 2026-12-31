#pragma once

#include "hpm_soc.h"
#include "power.hpp"

namespace LibXR
{

/**
 * @class HPMPowerManager
 * @brief HPM 电源管理实现 / HPM power manager implementation.
 */
class HPMPowerManager : public PowerManager
{
 public:
  /// 构造 HPM 电源管理器 / Construct the HPM power manager.
  explicit HPMPowerManager();

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address.
   * @param app_addr 应用入口地址（`0` 为未配置）/ App entry address (`0` if unset).
   */
  explicit HPMPowerManager(std::uintptr_t app_addr);

  /// PPOR 软件复位整机 / Reset the device via PPOR.
  void Reset() override;

  /**
   * @brief 进入 power down 模式 / Enter power-down mode.
   * @note 有 PDGO 的 SoC 仅设关断计数等待断电（不改 `WAKEUP_EN`，需自行预配唤醒源）；
   *       无 PDGO 退化为关中断后 WFI。
   *       PDGO SoCs wait for power down without touching `WAKEUP_EN` (caller configures
   *       wakeup beforehand); non-PDGO SoCs disable interrupts and WFI.
   */
  void Shutdown() override;

  /**
   * @brief 显式进入 ROM ISP / Explicitly enter the ROM ISP bootloader.
   * @note HPM5301/5361 `HasPlatformBootloader()` 暂为 `false`，直调回退 `Reset()`。
   *       `HasPlatformBootloader()` is `false` on HPM5301/5361; falls back to `Reset()`.
   */
  void EnterRomBootloader() { EnterBootloader(); }

 protected:
  /// 调用 ROM API 进入 ISP，返回时复位整机 / Enter ROM ISP; resets if it returns.
  void EnterBootloader() override;
};

}  // namespace LibXR
