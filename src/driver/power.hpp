#pragma once

#include <cstdint>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "ramfs.hpp"

extern "C"
{
  /**
   * @brief 可选强符号 bootloader 跳转钩子（ELF 目标由 BSP 定义，返回时触发 Reset） /
   *        Optional strong bootloader hook (defined in final target; falls back to
   *        Reset on return)
   */
  void libxr_jump_to_bootloader(void);

  /**
   * @brief 可选强符号应用跳转钩子（ELF 目标由 BSP 定义，禁止抛异常） /
   *        Optional strong app jump hook (defined in final target; noexcept)
   * @param addr 目标应用地址 / Target application address
   * @return 跳转后不返回；`0` 表示成功，非 `0` 拒绝且不复位 /
   *         Does not return on jump; `0` on success, non-zero to reject without reset
   */
  int libxr_jump_to_app(std::uintptr_t addr);
}

namespace LibXR
{

/**
 * @class PowerManager
 * @brief 电源管理器基类 / Abstract base class for Power Manager
 *
 * 外部钩子 `libxr_jump_to_bootloader` / `libxr_jump_to_app` 为 ELF 强定义覆盖（若放在
 * `.a` 中需 `-Wl,-u` 提取；共享库构建需导出符号）；升级变更基类布局与虚表时需全量重编
 * 子类。
 * External hooks override built-in jumps when strongly linked in the final ELF target
 * (`-Wl,-u` for `.a` archives; export symbols for shared builds). Rebuild subclasses when
 * upgrading across base layout/vtable changes.
 */
class PowerManager
{
 public:
  /// @brief 默认构造函数 / Default constructor
  PowerManager() = default;

  /**
   * @brief 构造并配置应用入口地址 / Construct with an application entry address
   * @param app_addr 应用入口地址；`0` 表示未配置 / App entry address; `0` when unset
   */
  explicit PowerManager(std::uintptr_t app_addr) : app_addr_(app_addr) {}

  /// @brief 默认析构函数 / Default destructor
  virtual ~PowerManager() = default;

  /// @brief 复位设备 / Resets the device
  virtual void Reset() = 0;

  /// @brief 关闭系统电源 / Shuts down the system power
  virtual void Shutdown() = 0;

  /**
   * @brief 跳转到启动加载器 / Jumps to the bootloader
   *
   * 优先调用 `libxr_jump_to_bootloader()`（返回则 `Reset()`）；否则仅当
   * `HasPlatformBootloader()` 为真时调用 `EnterBootloader()`，不然回退 `Reset()`。
   * Calls `libxr_jump_to_bootloader()` first (`Reset()` on return); otherwise calls
   * `EnterBootloader()` only if `HasPlatformBootloader()` is true, falling back to
   * `Reset()`.
   */
  virtual void JumpToBootloader() final;

  /**
   * @brief 跳转到指定地址的应用程序 / Jumps to an application at the given address
   * @param addr 目标应用地址，不可为 `0` / Target app address, must be non-zero
   * @return `0` 返回 `ARG_ERR`；有外部钩子则 `0->OK` / 非 `0->FAILED`；否则检查
   *         `HasPlatformJumpToApp()` 后调用 `EnterApp(addr)` 或返回 `NOT_SUPPORT` /
   *         `ARG_ERR` on 0; `0->OK` / non-zero->`FAILED` via hook; otherwise
   *         `EnterApp(addr)` if `HasPlatformJumpToApp()`, else `NOT_SUPPORT`.
   */
  ErrorCode JumpToApp(std::uintptr_t addr);

  /**
   * @brief 获取构造时配置的应用入口地址 / Returns the configured application address
   * @return 应用地址，未配置时为 `0` / Configured address, or `0` when unset
   */
  std::uintptr_t GetAppAddress() const { return app_addr_; }

  /**
   * @brief 是否支持进入 bootloader / Checks whether bootloader jump is supported
   * @return 存在外部钩子或平台内置能力时返回 `true` /
   *         `true` when an external hook or platform bootloader is available
   */
  bool HasBootloader() const;

  /**
   * @brief 是否支持通过 `power app` 跳转到应用 /
   *        Checks whether `power app` is supported
   * @return `app_addr` 非零且存在外部钩子或平台实现时返回 `true` /
   *         `true` when `app_addr` is non-zero and an implementation exists
   */
  bool HasApp() const;

  /**
   * @brief 在 RamFS 根目录注册 power 命令 / Registers the power command in RamFS root
   *
   * 按能力动态开放 `bootloader`/`app` 子命令；首次注册分配不释放，同一对象只应注册一次。
   * Dynamically enables `bootloader`/`app` by capability; allocates once and never frees;
   * register once per object.
   * @param ramfs 终端使用的文件系统 / The file system the terminal uses
   */
  void RegisterCommand(RamFS& ramfs);

  /**
   * @brief 启动时按引脚电平进入启动加载器 / Pin-level bootloader entry at startup
   *
   * 仅当 `HasBootloader()` 为真且 `pin` 电平匹配 `level` 时调用 `JumpToBootloader()`；
   * BSP 须自行处理跨复位防重入。
   * Calls `JumpToBootloader()` only when `HasBootloader()` is true and `pin` reads
   * `level`; BSP must prevent cross-reset re-entry.
   * @param pin 检测的引脚 / The pin to check
   * @param level 进入启动加载器的电平 / Active level for bootloader entry
   */
  void CheckBootloaderPin(GPIO& pin, bool level);

 protected:
  /// @brief 平台内置 bootloader 入口，默认 `Reset()` / Platform bootloader entry
  virtual void EnterBootloader() { Reset(); }

  /**
   * @brief 平台是否启用内置 bootloader（同时控制 CLI、启动引脚与直调分发） /
   *        Whether built-in bootloader capability is enabled (gates CLI, pin, direct
   *        calls)
   * @return 启用时返回 `true` / `true` when enabled
   */
  virtual bool HasPlatformBootloader() const { return false; }

  /**
   * @brief 平台内置应用跳转实现 / Platform application jump implementation
   * @param addr 非零目标应用地址 / Non-zero target application address
   * @return 默认返回 `ErrorCode::NOT_SUPPORT` / Defaults to `ErrorCode::NOT_SUPPORT`
   */
  virtual ErrorCode EnterApp(std::uintptr_t addr)
  {
    UNUSED(addr);
    return ErrorCode::NOT_SUPPORT;
  }

  /**
   * @brief 平台是否启用内置应用跳转（同时控制 CLI 与直调分发） /
   *        Whether built-in direct application jump is enabled (gates CLI and direct
   *        calls)
   * @return 启用时返回 `true` / `true` when enabled
   */
  virtual bool HasPlatformJumpToApp() const { return false; }

 private:
  static bool HasExternalBootloader();
  static bool HasExternalApp();

  std::uintptr_t app_addr_ = 0U;
};

}  // namespace LibXR
