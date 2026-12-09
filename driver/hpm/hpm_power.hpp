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
   * HPM5301/5361 ROM USB ISP 实测未枚举、UART0 ISP 待实板验收，因此
   * `HasPlatformBootloader()` 暂返回 `false`；若未注册外部 `libxr_jump_to_bootloader`
   * 钩子，三条路径均受门控拦截且不进入 ROM ISP：`power bootloader` 打印当前可用用法并
   * 返回 `-1`（不复位），`CheckBootloaderPin()` 在读取引脚前直接返回（不复位），直接
   * 调用 `JumpToBootloader()` 安全回退到 `Reset()`。显式进入 ROM ISP 仅通过
   * `EnterRomBootloader()`；使用 TinyUF2 等自定义 bootloader 的 BSP 可通过
   * `libxr_jump_to_bootloader` 接管并开启能力。
   * HPM5301/5361 ROM USB ISP did not enumerate and UART0 ISP awaits hardware checks, so
   * `HasPlatformBootloader()` defaults to `false`. When no external
   * `libxr_jump_to_bootloader` hook is linked, all three paths are gated without
   * entering unverified ROM ISP: `power bootloader` prints usage and returns `-1`
   * without resetting, `CheckBootloaderPin()` returns immediately before reading the pin
   * without resetting, and direct `JumpToBootloader()` calls fall back safely to
   * `Reset()`. Explicit ROM ISP entry is solely through `EnterRomBootloader()`; BSPs
   * using TinyUF2 or a custom bootloader can override and enable capability via
   * `libxr_jump_to_bootloader`.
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
