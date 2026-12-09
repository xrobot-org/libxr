#pragma once

#include <cstdint>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "ramfs.hpp"

extern "C"
{
  /**
   * @brief 可选的 BSP bootloader 跳转钩子（强定义放在最终可执行目标中） /
   *        Optional BSP bootloader jump hook (define strongly in the final target)
   *
   * 存在外部定义时优先于平台内置入口；须同步完成跳转或复位，禁止抛出异常穿过 C ABI。
   * 若意外返回，基类 `JumpToBootloader()` 会兜底调用一次 `Reset()`。公开原型提供
   * `extern "C"` 链接约定；C++ 翻译单元包含 `power.hpp` 即可获编译器签名校验，纯 C
   * 文件可自行声明同签名原型。
   * When defined by the BSP, overrides the platform bootloader entry; must transfer
   * control or reset synchronously without throwing exceptions across the C ABI. If it
   * returns, `PowerManager::JumpToBootloader()` calls `Reset()` once. Declares `extern
   * "C"` linkage; C++ translation units get signature checking by including `power.hpp`,
   * while plain C files can declare matching `void libxr_jump_to_bootloader(void)` /
   * `int libxr_jump_to_app(uintptr_t addr)` prototypes.
   */
  void libxr_jump_to_bootloader(void);

  /**
   * @brief 可选的 BSP 应用跳转钩子（强定义放在最终可执行目标中） /
   *        Optional BSP application jump hook (define strongly in the final target)
   *
   * @param addr 本次 `JumpToApp(addr)` 传入的非零目标应用地址（终端命令 `power app`
   *             固定传入构造期配置地址） / Non-zero target application address passed to
   *             `JumpToApp(addr)` (`power app` always passes the constructor-configured
   * address)
   * @return 实际交接控制权后不会返回；`0` 表示成功（`ErrorCode::OK`），非 `0` 表示拒绝
   *         （`ErrorCode::FAILED`），返回非 `0` 前须保持或恢复调用方所需运行状态，且
   *         禁止抛出异常穿过 C ABI。C++ 翻译单元包含 `power.hpp` 即可获编译器签名校验。
   *         Does not return once control transfers; returning `0` reports `OK`, whereas
   *         returning non-zero rejects the jump (`FAILED`), must leave caller runtime
   *         state intact, and must not throw exceptions across the C ABI. Include
   *         `power.hpp` in C++ translation units for compiler signature checking.
   */
  int libxr_jump_to_app(std::uintptr_t addr);
}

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
 * - 包含本头文件即可让编译器核对上述 `extern "C"` 函数签名；弱引用属性只放在
 * `src/driver/power.cpp` 消费端，BSP 实现应保持普通强符号定义。
 * - 定义必须落在最终可执行目标直链的源文件中（若放入静态 `.a` 归档，须通过
 * `-Wl,-u,libxr_jump_to_bootloader` / `-Wl,-u,libxr_jump_to_app` 或 `--whole-archive`
 * 强制提取）。
 * - 若针对 `LIBXR_SHARED_BUILD` 共享库链接 `libxr`，最终可执行目标须保留默认符号可见性并
 * 导出这些钩子（例如 CMake `ENABLE_EXPORTS ON` / `-rdynamic`），否则共享库内的弱引用
 * 可能解析为空。
 * External hook contract (ELF GCC/Clang targets only):
 * - Including this header gives compile-time signature checking for the plain `extern
 * "C"` prototypes above; weak-symbol attributes stay solely inside `src/driver/power.cpp`
 * so BSP definitions remain strong.
 * - Definitions must live in sources linked directly into the final firmware executable
 * (if placed in a static `.a` archive, force extraction with `-Wl,-u,<symbol>` or
 * `--whole-archive`).
 * - When linking against shared `libxr` (`LIBXR_SHARED_BUILD`), the final executable must
 * keep default symbol visibility and export the hooks (e.g. CMake `ENABLE_EXPORTS ON` /
 * `-rdynamic`) so the shared library resolves them.
 *
 * 升级与子类迁移说明：新增成员、改用非虚 `JumpToBootloader()` 与扩展虚表会改变基类
 * 布局，升级库时派生类与预编译库须全量重编；扩展平台内置能力请覆写受保护虚函数
 * `EnterBootloader()` / `HasPlatformBootloader()` 与 `EnterApp()` /
 * `HasPlatformJumpToApp()`，而非 `JumpToBootloader()` / `JumpToApp()`。
 * Upgrade & subclass migration: adding members and changing `JumpToBootloader()` to
 * non-virtual changes the base layout and vtable, so derived classes and prebuilt
 * archives must be rebuilt; override protected `EnterBootloader()` /
 * `HasPlatformBootloader()` and `EnterApp()` / `HasPlatformJumpToApp()` instead of the
 * public methods.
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
   * 未定义外部钩子时，仅在 `HasPlatformBootloader()` 为真时调用受保护虚函数
   * `EnterBootloader()`，否则安全回退到 `Reset()`。
   * Calls the external hook `libxr_jump_to_bootloader()` first (falling back once to
   * `Reset()` if it returns); otherwise calls `EnterBootloader()` only when
   * `HasPlatformBootloader()` is `true`, and falls back to `Reset()` otherwise.
   */
  void JumpToBootloader();

  /**
   * @brief 跳转到指定地址的应用程序 / Jumps to an application at the given address
   *
   * @param addr 目标应用入口或向量表地址，不可为 `0` /
   *             Target application entry or vector table address, must be non-zero
   * @return 地址为 `0` 返回 `ErrorCode::ARG_ERR`；已定义 `libxr_jump_to_app` 时返回其结果
   *         （`0` 映射为 `OK`，非 `0` 映射为 `FAILED`，不复位）；否则仅在
   *         `HasPlatformJumpToApp()` 为真时转交 `EnterApp(addr)`，不然返回
   *         `ErrorCode::NOT_SUPPORT`。
   *         Returns `ErrorCode::ARG_ERR` when `addr` is `0`; calls
   *         `libxr_jump_to_app(addr)` when linked (`0` -> `OK`, non-zero -> `FAILED`
   *         without reset); otherwise calls `EnterApp(addr)` only when
   *         `HasPlatformJumpToApp()` is `true`, and returns `ErrorCode::NOT_SUPPORT`
   *         otherwise.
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
   * 否则直接返回，避免无 bootloader 的板子在按键保持时反复复位。无论外部钩子返回后由
   * 基类兜底 `Reset()`，还是 bootloader 接管后再次启动同一应用，只要引脚在重启后仍保持
   * 有效电平就会再次触发；相关 BSP 须自行做跨复位防重入。在初始化早期调用一次，
   * 引脚的输入方向和上下拉由工程配置决定，这里不修改；悬空的引脚可能误触发。
   * Reads `pin` once and calls `JumpToBootloader()` when `HasBootloader()` is `true` and
   * `pin` reads `level`, otherwise returns immediately without resetting. A retry loop
   * can occur across resets whenever the pin stays asserted—whether a hook returns and
   * triggers fallback `Reset()` or a bootloader takes over and boots back into the same
   * application—so the BSP must prevent cross-reset re-entry itself. Called once early
   * during initialization; pin direction and pull come from project configuration.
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
   * @brief 平台是否启用内置 bootloader 能力（不含外部钩子） /
   *        Whether built-in bootloader capability is enabled (excluding external hooks)
   *
   * 同时控制 `HasBootloader()`、终端命令 `power bootloader`、`CheckBootloaderPin()`
   * 以及无外部钩子时直接调用 `JumpToBootloader()` 是否分发到 `EnterBootloader()`（为
   * `false` 时直接调用安全回退到 `Reset()`）。
   * Gates `HasBootloader()`, the `power bootloader` CLI command,
   * `CheckBootloaderPin()`, and whether direct `JumpToBootloader()` calls dispatch to
   * `EnterBootloader()` when no external hook is linked (falling back to `Reset()` when
   * `false`).
   * @return 开放平台内置能力时返回 `true` /
   *         `true` when the platform enables built-in bootloader capability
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
   * @brief 平台是否启用内置应用跳转实现（不含外部钩子） /
   *        Whether built-in direct application jump is enabled (excluding external hooks)
   *
   * 同时控制 `HasApp()`、终端命令 `power app` 以及无外部钩子时直接调用
   * `JumpToApp()` 是否分发到 `EnterApp()`（为 `false` 时返回
   * `ErrorCode::NOT_SUPPORT`）。
   * Gates `HasApp()`, the `power app` CLI command, and whether direct `JumpToApp()`
   * calls dispatch to `EnterApp()` when no external hook is linked (returning
   * `ErrorCode::NOT_SUPPORT` when `false`).
   * @return 具备平台实现时返回 `true` /
   *         `true` when the platform enables `EnterApp()`
   */
  virtual bool HasPlatformJumpToApp() const { return false; }

 private:
  static bool HasExternalBootloader();
  static bool HasExternalApp();

  std::uintptr_t app_addr_ = 0U;
};

}  // namespace LibXR
