#pragma once

#include <atomic>
#include <cstdint>

#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief 驱动专用的非阻塞等待：在毫秒节拍上检查一个条件，成立或超时时通知驱动
 *        Driver-only non-blocking wait: a condition checked on the millisecond tick, with
 *        a notification when it holds or times out
 *
 * 代替驱动中"一边查标志一边看超时"的轮询。Start() 立即返回；min_ms 之前不检查，之后每个
 * 节拍调用一次 check，成立时 done(OK)，过了 max_ms 仍不成立时 done(TIMEOUT)。节拍的
 * 间隔固定为 T 毫秒；Start() 之后可能紧接着来一个节拍，所以检查不早于 min_ms、不晚于
 * min_ms 向上取整到 T 的整数倍再加 T 开始，超时同样不早于 max_ms、不晚于 max_ms 向上
 * 取整到 T 的整数倍再加 T。
 *
 * check 和 done 在节拍上下文执行，可能是高于 RTOS 系统调用上限的中断，所以两者都必须是
 * 有界的极短操作：几条寄存器读写，不阻塞、不循环等待、不调用 RTOS 接口。check 只读寄存器
 * 和 arg 中不变的内容。done 可以做一步短的硬件操作，再对下一个条件调用 Start()，
 * 把长流程拆成几段；链的最后一步唤醒驱动自己的上下文。驱动须保证链独占它操作的硬件和
 * 数据。
 *
 * 节拍由使用它的平台的时基驱动提供（见 OnTick()）。对象由驱动作为成员持有，
 * 构造时挂入全局链表，运行期不分配内存。
 *
 * Replaces the driver loops that poll a flag while watching a timeout. Start() returns at
 * once; check is not called before min_ms, then once per tick: done(OK) when it holds,
 * done(TIMEOUT) when it still does not after max_ms. Ticks come every T milliseconds, and
 * one may come right after Start(), so checking starts no earlier than min_ms and no
 * later than min_ms rounded up to a multiple of T plus T; the timeout likewise comes no
 * earlier than max_ms and no later than max_ms rounded up to a multiple of T plus T.
 *
 * check and done run in the tick context, which may be an interrupt above the RTOS system
 * call ceiling, so both must be short bounded operations: a few register accesses, no
 * blocking, no wait loops, no RTOS calls. check only reads registers and what arg holds
 * unchanged. done may take one short hardware step and Start() the next condition,
 * splitting a long procedure into stages; the last stage wakes the driver's own context.
 * The driver must keep the hardware and data of the chain to the chain.
 *
 * The timebase driver of a platform that uses it provides the tick (see OnTick()). The
 * driver holds the object as a member; the constructor links it into a global list and
 * nothing is allocated at run time.
 */
class DriverAsyncCondition
{
 public:
  /// 条件函数：成立时返回 true / Condition function: returns true when it holds.
  using CheckFun = bool (*)(void* arg);
  /// 结果函数：result 为 OK 或 TIMEOUT / Result function: result is OK or TIMEOUT.
  using DoneFun = void (*)(void* arg, ErrorCode result);

  /// Start() 接受的最大毫秒数 / Largest millisecond value Start() accepts.
  static constexpr uint32_t MAX_WAIT_MS = (1U << 29U) - 1U;

  /**
   * @brief 绑定条件函数和结果函数，并挂入全局链表
   *        Binds the condition and result functions and links into the global list
   * @param check 条件函数 / Condition function
   * @param done 结果函数 / Result function
   * @param arg 传给两个函数的参数 / Argument passed to both functions
   */
  DriverAsyncCondition(CheckFun check, DoneFun done, void* arg);

  /**
   * @brief 从全局链表摘下；只供主机测试
   *        Unlinks from the global list; for host tests only
   *
   * 驱动持有的对象不销毁。OnTick() 不加锁遍历链表，所以析构时不能有 OnTick() 在运行。
   * Objects held by drivers are never destroyed. OnTick() walks the list without a lock,
   * so no OnTick() may run during destruction.
   */
  ~DriverAsyncCondition();

  DriverAsyncCondition(const DriverAsyncCondition&) = delete;
  DriverAsyncCondition& operator=(const DriverAsyncCondition&) = delete;

  /**
   * @brief 开始一次等待；立即返回 / Starts one wait; returns at once
   * @param min_ms 开始检查前至少经过的毫秒数 / Milliseconds that pass at least before
   *               the first check
   * @param max_ms 超时的毫秒数，不小于 min_ms，不大于 MAX_WAIT_MS / Timeout in
   *               milliseconds, at least min_ms and at most MAX_WAIT_MS
   * @return OK；上一次等待未结束时 BUSY；参数超出上述范围时 ARG_ERR / OK; BUSY while
   *         the previous wait runs; ARG_ERR when the arguments are outside these ranges
   */
  ErrorCode Start(uint32_t min_ms, uint32_t max_ms);

  /**
   * @brief 节拍入口：时基驱动每过 elapsed_ms 毫秒调用一次
   *        Tick entry: the timebase driver calls it every elapsed_ms milliseconds
   * @param elapsed_ms 节拍间隔的毫秒数，每次调用都相同 / Tick interval in
   *                   milliseconds, the same on every call
   *
   * 不可重入；每个平台至多一个节拍源，没有使用者的平台不提供节拍。
   * Not reentrant; every platform has at most one tick source, and a platform without a
   * user provides none.
   *
   * @note 节拍源每个工程一个，由 LibXR 的系统层选（CMake 只编 system/${_xr_system}）：
   *       - FreeRTOS（STM32、CH32、HPM）：system/freertos 链接时包装 xTaskIncrementTick，
   *         包装调用 __real_xTaskIncrementTick() 后调用 OnTick(portTICK_PERIOD_MS)，
   *         原样返回前者的结果（它请求上下文切换）。
   *       - ESP-IDF：需配置 `CONFIG_FREERTOS_HZ == 1000`；`system/freertos` 在
   *         `ESP_PLATFORM` 下于 `PlatformInit()` 调用 `driver/esp/esp_tick.cpp` 注册
   *         CPU 0 的 `esp_register_freertos_tick_hook_for_cpu(..., 0)`（不做链接包装），
   *         并在闪存 cache 关闭期间跳过节拍（只会使等待略微变长）。
   *       - ThreadX：system/threadx 包装 _tx_timer_interrupt。
   *       - 裸机 STM32（system/none）：driver/st 包装 HAL_IncTick。
   *       - 裸机 CH32、HPM：板级工程每毫秒调用一次 OnTick()，并在此前调用一次
   *         RegisterTickSource()。
   *       - Linux、主机测试：没有节拍，测试自己调用。
   *       The tick source is one per project, chosen by LibXR's system layer (CMake
   *       builds only system/${_xr_system}):
   *       - FreeRTOS (STM32, CH32, HPM): system/freertos wraps xTaskIncrementTick at link
   *         time; the wrapper calls __real_xTaskIncrementTick(), then
   *         OnTick(portTICK_PERIOD_MS), and returns the former's result unchanged (it
   *         requests the context switch).
   *       - ESP-IDF: requires `CONFIG_FREERTOS_HZ == 1000`; under `ESP_PLATFORM`,
   *         `PlatformInit()` calls `driver/esp/esp_tick.cpp` to attach CPU 0 via
   *         `esp_register_freertos_tick_hook_for_cpu(..., 0)` (no link wrap) and skips
   *         ticks while flash cache is disabled (only making waits slightly longer).
   *       - ThreadX: system/threadx wraps _tx_timer_interrupt.
   *       - Bare-metal STM32 (system/none): driver/st wraps HAL_IncTick.
   *       - Bare-metal CH32 and HPM: the board project calls OnTick() every
   *         millisecond and calls RegisterTickSource() once before.
   *       - Linux and host tests: no tick; tests call it themselves.
   * @note `system/freertos` 强制要求 `configTICK_RATE_HZ == 1000`（`portTICK_PERIOD_MS ==
   * 1`， 见 `system/freertos/libxr_system.cpp` 静态断言）。通用节拍层仍支持整毫秒周期
   *       （`configTICK_RATE_HZ` 整除 1000 且不大于 1000）：节拍不是 1 kHz 时
   * `elapsed_ms` 为节拍周期，等待按整节拍计，只会变长，不会变短（例如 100 Hz 时 5 ms
   * 实际为 10~20 ms）。tickless idle 跳过的节拍不经 OnTick，唤醒后仅继续按实际传入的
   * `elapsed_ms` 推进，不会补回跳过期间的时间。
   *       `system/freertos` enforces `configTICK_RATE_HZ == 1000` (`portTICK_PERIOD_MS ==
   * 1`, static_assert in `system/freertos/libxr_system.cpp`). The generic tick layer
   *       supports whole-millisecond periods (`configTICK_RATE_HZ` divides 1000 and is at
   *       most 1000): at rates below 1 kHz `elapsed_ms` is the tick period and waits
   * count whole ticks (longer, never shorter; e.g. 10 to 20 ms for 5 ms at 100 Hz). Ticks
   * skipped by tickless idle do not pass OnTick; after wake-up, waits resume advancing
   * only by subsequent `elapsed_ms` deliveries without compensating skipped time.
   */
  static void OnTick(uint32_t elapsed_ms = 1);

  /**
   * @brief 节拍源登记自己 / The tick source registers itself
   * @note 每个工程一次（链接包装型节拍源由 `libxr_wrapped_tick_source_present` 弱符号直接
   *       探测并核验 `--wrap` 在链接中生效，不依赖 `.init_array`；ESP-IDF 在
   * `PlatformInit` 登记；裸机 CH32、HPM
   * 由板级工程调用）。已有任一节拍源时再次登记是致命错误
   *       （REQUIRE），防止两个节拍源同时计数，例如 HAL_IncTick 和 xTaskIncrementTick
   * 都被 接上。 Once per project (link-wrapped tick sources are weak-probed via
   *       `libxr_wrapped_tick_source_present`, which verifies `--wrap` is active in the
   *       link without `.init_array`; ESP-IDF registers in `PlatformInit`; bare-metal
   *       CH32 and HPM board projects call this). Registering when a tick source is
   *       already present is a fatal error (REQUIRE) so two sources never count at once.
   */
  static void RegisterTickSource();
  /**
   * @brief 已有节拍源登记 / A tick source has registered
   * @note 需要节拍的 USB 后端在构造时 REQUIRE 它。
   *       USB backends that need the tick REQUIRE it at construction.
   */
  static bool HasTickSource();
  /// OnTick 调用的次数，回绕；任何上下文 / Number of OnTick calls, wrapping; any
  /// context
  static uint32_t TickCount();

 private:
  /// 一次等待所处的阶段 / Phase of one wait.
  enum class Phase : uint32_t
  {
    IDLE = 0U,     ///< 可以开始新的等待 / Available for a new wait.
    SETUP = 1U,    ///< Start() 正在写上下限 / Start() is writing the limits.
    WAITING = 2U,  ///< 节拍正在计时和检查 / The tick is counting and checking.
  };

  /// 低两位存阶段，其余位存已计的毫秒数 / Low two bits: phase; rest: counted ms.
  static constexpr uint32_t PHASE_BITS = 2U;
  static constexpr uint32_t PHASE_MASK = (1U << PHASE_BITS) - 1U;
  /// 状态字可表示的最大毫秒数，计数到此为止 / Largest encodable count; counting
  /// saturates here.
  static constexpr uint32_t MAX_COUNT = UINT32_MAX >> PHASE_BITS;

  static_assert(static_cast<uint32_t>(Phase::WAITING) <= PHASE_MASK);
  // 超时判断用 max_ms 加一个节拍间隔，两者之和须在计数范围内。
  // The timeout compares against max_ms plus one tick interval; the sum must stay
  // countable.
  static_assert(MAX_WAIT_MS <= MAX_COUNT / 2U);

  /// 合并阶段与已计毫秒数 / Encode the phase and the counted milliseconds.
  static constexpr uint32_t MakeState(Phase phase, uint32_t count)
  {
    return (count << PHASE_BITS) | static_cast<uint32_t>(phase);
  }

  /// 提取阶段 / Extract the phase.
  static Phase GetPhase(uint32_t state) { return static_cast<Phase>(state & PHASE_MASK); }

  /// 提取已计毫秒数 / Extract the counted milliseconds.
  static uint32_t GetCount(uint32_t state) { return state >> PHASE_BITS; }

  /// 推进本对象的等待 / Advance the wait of this object.
  void Tick(uint32_t elapsed_ms);

  CheckFun check_;  ///< 条件函数 / Condition function.
  DoneFun done_;    ///< 结果函数 / Result function.
  void* arg_;       ///< 传给两个函数的参数 / Argument passed to both functions.
  /// Start() 在 SETUP 阶段写入，节拍在 WAITING 阶段读取 / Written by Start() in SETUP,
  /// read by the tick in WAITING.
  uint32_t min_ms_ = 0;
  uint32_t max_ms_ = 0;
  /// 阶段与从 Start() 起已计的毫秒数 / Phase and milliseconds counted since Start().
  std::atomic<uint32_t> state_{MakeState(Phase::IDLE, 0U)};
  /// 链表中的下一个对象，挂入后不变 / Next object in the list; fixed once linked.
  DriverAsyncCondition* next_ = nullptr;

  /// 全局链表头 / Head of the global list.
  static inline std::atomic<DriverAsyncCondition*> head_{nullptr};
};

}  // namespace LibXR
