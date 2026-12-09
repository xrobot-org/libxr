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
  /// @brief 构造 HPM 电源管理器 / Construct the HPM power manager.
  explicit HPMPowerManager();

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address.
   * @param app_addr 应用入口地址；为 `0` 表示未配置 /
   *                 Application entry address; `0` leaves it unset.
   */
  explicit HPMPowerManager(std::uintptr_t app_addr);

  /**
   * @brief PPOR 软件复位整机 / Reset the device via PPOR.
   *
   * 做法与 SDK 的 DFU 触发例程一致：使能软件复位源后按 24 个计数（约 1 微秒）触发复位。
   * Matches the SDK DFU trigger sample: enable the software reset source and
   * issue a reset after 24 counts (about 1 us).
   */
  void Reset() override;

  /**
   * @brief 进入 power down 模式 / Enter power-down mode.
   *
   * 有 PDGO 的 SoC（HPM5300 系列等）仅设置关断计数并等待断电，不修改
   * `PDGO DGO_CTR1.WAKEUP_EN`；当 `WAKEUP_EN` 未使能时通过 `RESETN` 或重新上电唤醒，
   * 若需 `WAKEUP` 引脚或定时唤醒须由调用方预先配置。没有 PDGO 的 SoC 退化为关中断后执行
   * WFI。 SoCs with PDGO (HPM5300 series, etc.) only set the turn-off counter and wait
   * for power down without modifying `PDGO DGO_CTR1.WAKEUP_EN`; when `WAKEUP_EN` is
   * not enabled, wakeup is via `RESETN` or power cycle, so callers needing `WAKEUP`
   * pin or timer wakeup must configure it beforehand. SoCs without PDGO disable
   * interrupts and WFI.
   */
  void Shutdown() override;

  /**
   * @brief 显式进入 ROM ISP / Explicitly enter the ROM ISP bootloader.
   *
   * HPM5301/5361 ROM USB ISP 未枚举、UART0 ISP 待实板验收，`HasPlatformBootloader()`
   * 暂为 `false`（无外部钩子时 `power bootloader` 返回 `-1`、`CheckBootloaderPin()`
   * 直接返回、直调 `JumpToBootloader()` 回退 `Reset()`）。
   * ROM USB ISP did not enumerate and UART0 ISP awaits hardware check, so
   * `HasPlatformBootloader()` stays `false` (`power bootloader` returns `-1`,
   * `CheckBootloaderPin()` returns early, and direct `JumpToBootloader()` falls back to
   * `Reset()`).
   */
  void EnterRomBootloader() { EnterBootloader(); }

 protected:
  /**
   * @brief 调用 ROM API 进入 ISP，正常不返回，返回时复位整机 /
   *        Enter the ROM ISP bootloader; resets the device if it returns.
   */
  void EnterBootloader() override;
};

}  // namespace LibXR
