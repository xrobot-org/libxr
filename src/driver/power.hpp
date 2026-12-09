#pragma once

#include <cstdint>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "ramfs.hpp"

namespace LibXR
{

/**
 * @class PowerManager
 * @brief 电源管理器基类 / Abstract base class for Power Manager
 *
 * 该类定义了电源管理的基本接口，所有电源管理模块应继承此类并实现具体的 `Reset` 和
 * `Shutdown` 方法；跳转 bootloader 与跳转应用支持外部 `extern "C"` 钩子覆盖。
 * This class defines the basic interface for power management. Subclasses implement
 * `Reset` and `Shutdown`, while bootloader and application jumps support external
 * `extern "C"` hooks.
 *
 * 外部钩子契约（仅 ELF 链接目标，GCC/Clang）：
 * - `extern "C" void libxr_jump_to_bootloader(void)`：优先于平台内置 bootloader
 * 入口；必须定义在最终可执行目标直链的源文件中（若放入静态 `.a` 归档，须通过 `-Wl,-u`
 * 或 `--whole-archive` 强制提取），禁止抛出异常；若返回，基类会执行一次 `Reset()`。
 * - `extern "C" int libxr_jump_to_app(uintptr_t addr)`：由 BSP 自行完成外设反初始化、
 * 镜像校验、架构清场及跳转（如关闭 USB/DMA、设置栈与中断向量）；返回 `0` 表示成功，
 * 返回非 `0` 表示拒绝跳转（不复位）。
 * External hook contract (ELF GCC/Clang targets only):
 * - `extern "C" void libxr_jump_to_bootloader(void)`: takes priority over the platform
 * bootloader entry; must be defined in a source linked directly into the final firmware
 * target (if archived in `.a`, force extraction with `-Wl,-u` or `--whole-archive`),
 * must not throw exceptions, and triggers a single `Reset()` if it returns.
 * - `extern "C" int libxr_jump_to_app(uintptr_t addr)`: implemented by the BSP to stop
 * peripherals, verify the image, prepare CPU state, and jump; returns `0` on success
 * or non-zero to reject without resetting.
 *
 * 子类迁移说明：若需扩展平台自带的 bootloader / app 跳转实现，请覆写受保护虚函数
 * `EnterBootloader()` / `HasPlatformBootloader()` 与 `EnterApp()` /
 * `HasPlatformJumpToApp()`，而非 `JumpToBootloader()` / `JumpToApp()`。
 * Subclass migration: override protected `EnterBootloader()` / `HasPlatformBootloader()`
 * and `EnterApp()` / `HasPlatformJumpToApp()` rather than the public template methods.
 */
class PowerManager
{
 public:
  /**
   * @brief 默认构造函数（不配置应用入口地址） /
   *        Default constructor (no application entry configured)
   */
  PowerManager() = default;

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address
   * @param app_addr 应用入口或向量表地址；为 `0` 表示未配置 /
   *                 Application entry or vector table address; `0` leaves it unset
   */
  explicit PowerManager(std::uintptr_t app_addr) : app_addr_(app_addr) {}

  /**
   * @brief 默认析构函数 / Default destructor
   */
  virtual ~PowerManager() = default;

  /**
   * @brief 复位电源管理模块 / Resets the power management module
   *
   * 该方法应由子类实现，用于执行特定的复位操作，例如重启电源控制器或恢复默认设置。
   * This method should be implemented by subclasses to perform specific reset operations,
   * such as restarting the power controller or restoring default settings.
   */
  virtual void Reset() = 0;

  /**
   * @brief 关闭系统电源 / Shuts down the system power
   *
   * 该方法应由子类实现，用于执行系统关机操作，例如断开电源或进入低功耗模式。
   * This method should be implemented by subclasses to perform system shutdown
   * operations, such as cutting off power or entering a low-power mode.
   */
  virtual void Shutdown() = 0;

  /**
   * @brief 跳转到启动加载器 / Jumps to the bootloader
   *
   * 优先调用外部钩子 `libxr_jump_to_bootloader()`（若返回则执行一次 `Reset()`）；
   * 未定义外部钩子时调用受保护虚函数 `EnterBootloader()`（未实现的平台退化为
   * `Reset()`）。 Calls the external hook `libxr_jump_to_bootloader()` first (falling
   * back once to `Reset()` if it returns); otherwise delegates to `EnterBootloader()`
   * (which falls back to `Reset()` on platforms without a built-in bootloader).
   */
  void JumpToBootloader();

  /**
   * @brief 跳转到指定地址的应用程序 / Jumps to an application at the given address
   *
   * @param addr 目标应用入口或向量表地址，不可为 `0` /
   *             Target application entry or vector table address, must be non-zero
   * @return 地址为 `0` 返回 `ErrorCode::ARG_ERR`；已定义 `libxr_jump_to_app` 时返回其结果
   *         （`0` 映射为 `OK`，非 `0` 映射为 `FAILED`，不复位）；否则转交
   * `EnterApp(addr)` （默认返回 `NOT_SUPPORT`）。 Returns `ErrorCode::ARG_ERR` when
   * `addr` is `0`; calls `libxr_jump_to_app(addr)` when linked (`0` -> `OK`, non-zero ->
   * `FAILED` without reset); otherwise delegates to `EnterApp(addr)` (defaults to
   * `NOT_SUPPORT`).
   */
  ErrorCode JumpToApp(std::uintptr_t addr);

  /**
   * @brief 获取构造时配置的应用入口地址 /
   *        Returns the configured application entry address
   * @return 构造传入的应用地址；未配置时为 `0` /
   *         Configured application address, or `0` when unset
   */
  std::uintptr_t GetAppAddress() const { return app_addr_; }

  /**
   * @brief 查询是否具备进入 bootloader 的能力 /
   *        Checks whether jumping to a bootloader is supported
   * @return 存在外部 `libxr_jump_to_bootloader` 钩子或平台内置 bootloader 时返回 `true` /
   *         `true` when an external hook or platform bootloader is available
   */
  bool HasBootloader() const;

  /**
   * @brief 查询是否具备从 `power app` 跳转到应用的能力 /
   *        Checks whether jumping to the configured application is supported
   * @return 已配置非零 `app_addr` 且存在外部 `libxr_jump_to_app` 钩子或平台实现时返回
   *         `true` / `true` when `app_addr` is non-zero and a jump implementation exists
   */
  bool HasApp() const;

  /**
   * @brief 在 RamFS 根目录注册 power 命令 / Registers the power command in the RamFS root
   *
   * 终端中 `power reset` 与 `power shutdown` 始终可用；`power bootloader` 仅在
   * `HasBootloader()` 为真时开放；`power app` 仅在 `HasApp()` 为真时开放并固定使用
   * 构造期配置的地址。参数错误或子命令未启用时打印当前可用用法并返回 -1。命令文件在
   * 第一次注册时分配，之后不释放；同一个对象只应注册一次。
   * `power reset` and `power shutdown` are always enabled; `power bootloader` is enabled
   * only when `HasBootloader()` is `true`; `power app` is enabled only when `HasApp()` is
   * `true` and jumps to the constructor-configured address. Prints the enabled usage and
   * returns -1 on unknown or disabled subcommands. Allocates the command file once on
   * registration and never frees it; register one object only once.
   *
   * @param ramfs 终端使用的文件系统 / The file system the terminal uses
   */
  void RegisterCommand(RamFS& ramfs);

  /**
   * @brief 启动时按引脚电平进入启动加载器 / Pin-level bootloader entry at startup
   *
   * 当 `HasBootloader()` 为真且 `pin` 电平等于 `level` 时调用 `JumpToBootloader()`，
   * 否则直接返回，避免无 bootloader 的板子在按键保持时反复复位。在初始化早期调用一次，
   * 引脚的输入方向和上下拉由工程配置决定，这里不修改；悬空的引脚可能误触发。
   * Reads `pin` once and calls `JumpToBootloader()` when `HasBootloader()` is `true` and
   * `pin` reads `level`, otherwise returns immediately without resetting. Called once
   * early during initialization; pin direction and pull come from project configuration.
   *
   * @param pin 检测的引脚 / The pin to check
   * @param level 进入启动加载器的电平 / The level that enters the bootloader
   */
  void CheckBootloaderPin(GPIO& pin, bool level);

 protected:
  /**
   * @brief 平台内置 bootloader 入口（由子类按需覆写，默认 `Reset()`） /
   *        Platform built-in bootloader entry (overridden by subclasses, defaults to
   *        `Reset()`)
   */
  virtual void EnterBootloader() { Reset(); }

  /**
   * @brief 平台是否内置 bootloader 入口（不含外部钩子） /
   *        Whether the platform provides a built-in bootloader entry
   * @return 具备平台内置入口时返回 `true` /
   *         `true` when the platform has a built-in bootloader entry
   */
  virtual bool HasPlatformBootloader() const { return false; }

  /**
   * @brief 平台内置应用跳转实现（由子类按需覆写，默认 `ErrorCode::NOT_SUPPORT`） /
   *        Platform application jump implementation (defaults to
   * `ErrorCode::NOT_SUPPORT`)
   * @param addr 非零目标应用地址 / Non-zero target application address
   * @return 失败或不支持时返回错误码，成功提交跳转时不返回 /
   *         Error code on failure or lack of support; does not return on commit
   */
  virtual ErrorCode EnterApp(std::uintptr_t addr)
  {
    UNUSED(addr);
    return ErrorCode::NOT_SUPPORT;
  }

  /**
   * @brief 平台是否内置直接应用跳转实现（不含外部钩子） /
   *        Whether the platform implements direct application jumps
   * @return 具备平台实现时返回 `true` /
   *         `true` when the platform implements `EnterApp()`
   */
  virtual bool HasPlatformJumpToApp() const { return false; }

 private:
  static bool HasExternalBootloader();
  static bool HasExternalApp();

  std::uintptr_t app_addr_ = 0U;
};

}  // namespace LibXR
