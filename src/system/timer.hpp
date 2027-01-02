#pragma once

#include <atomic>

#include "libxr_def.hpp"
#include "thread.hpp"

namespace LibXR
{

/**
 * @brief 周期性任务调度定时器（基于 `Thread::SleepUntil`） / Periodic task
 *        scheduler (backed by `Thread::SleepUntil`)
 */
class Timer
{
 public:
  /// @brief 定时器任务控制块 / Timer task control block
  class ControlBlock
  {
   public:
    /// @brief 默认构造控制块 / Default-construct control block
    constexpr ControlBlock() noexcept = default;

    /// @brief 禁止拷贝构造 / Non-copyable
    ControlBlock(const ControlBlock&) = delete;

    /// @brief 禁止拷贝赋值 / Non-copy-assignable
    ControlBlock& operator=(const ControlBlock&) = delete;

    /// @brief 执行任务回调 / Run task callback
    void Run() { fun_(this); }

    std::atomic<ControlBlock*> next_{nullptr};  ///< 链表后继指针 / Next node pointer

    void (*fun_)(ControlBlock*) = nullptr;  ///< 任务执行函数 / Task function pointer
    uint32_t cycle_ = 0;                    ///< 任务周期 (ms) / Task period (ms)
    uint32_t count_ = 0;                    ///< 计数器 / Tick counter
    bool enable_ = false;                   ///< 是否启用 / Whether enabled
  };

  using TimerHandle = ControlBlock*;  ///< 定时器任务句柄 / Timer task handle

  /**
   * @brief 创建周期性定时任务（`cycle > 0`，`fun != nullptr`） / Create periodic
   *        timer task (`cycle > 0`, `fun != nullptr`)
   * @note 在 `none`/WebAsm 平台上追赶与重入受 `RefreshTimerInIdle()` 约束 / Idle
   *       catch-up and reentry on `none`/WebAsm follow `RefreshTimerInIdle()`
   */
  template <typename ArgType>
  [[nodiscard]] static TimerHandle CreateTask(void (*fun)(ArgType), ArgType arg,
                                              uint32_t cycle)
  {
    ASSERT(fun != nullptr);
    ASSERT(cycle > 0);

    struct Data : public ControlBlock
    {
      ArgType arg;
      void (*fun)(ArgType);
    };

    auto* data = new Data();
    data->fun = fun;
    data->arg = arg;
    data->fun_ = [](ControlBlock* ctrl)
    {
      auto* self = static_cast<Data*>(ctrl);
      self->fun(self->arg);
    };
    data->count_ = 0U;
    data->cycle_ = cycle;
    data->enable_ = false;

    return data;
  }

  /**
   * @brief 启动定时任务 / Start a periodic task
   * @pre 须在 `Add()` 首次发布前调用，或与 `Refresh()` 严格串行（写普通成员 `enable_`）
   *      / Configure before `Add()` publishes the task, or serialize with `Refresh()`
   */
  static void Start(TimerHandle handle);

  /**
   * @brief 停止定时任务 / Stop a periodic task
   * @pre 须与 `Refresh()` 严格串行（写普通成员 `enable_`） / Strictly serialize with
   *      `Refresh()` (writes plain `enable_`)
   */
  static void Stop(TimerHandle handle);

  /**
   * @brief 设置定时任务周期（毫秒） / Set task period (ms)
   * @pre 须在 `Add()` 首次发布前调用，或与 `Refresh()` 严格串行（写普通成员 `cycle_`） /
   *      Configure before `Add()` publishes the task, or serialize with `Refresh()`
   */
  static void SetCycle(TimerHandle handle, uint32_t cycle);

  /// @brief 定时器管理线程入口（周期性调用 `Refresh()`） / Timer management thread
  /// entry (periodically calls `Refresh()`)
  static void RefreshThreadFunction(void* unused);

  /**
   * @brief 添加定时任务 / Add a periodic task
   * @pre `handle` 非空、已配置有效 `fun_` 与非零 `cycle_`、未添加过、程序期内常驻，且
   *      于非 ISR 上下文调用。
   *      `handle` must be non-null with valid `fun_` and `cycle_ > 0`, never added
   *      before, alive for program lifetime, and called from non-ISR context.
   * @note 链表挂接无锁且零堆分配；多线程平台首次 `Add()` 会原子启动 `libxr_timer_task`。
   *       List insertion is lock-free and allocation-free; on multi-threaded targets,
   *       the first `Add()` atomically starts `libxr_timer_task`.
   */
  static void Add(TimerHandle handle);

  /**
   * @brief 刷新并执行到期任务 / Refresh and run due tasks
   * @pre 严格串行且不可重入（禁止在回调内递归调用，且在 `none` 上直接调用时回调内
   *      不得调 `Semaphore::Wait()`）；多线程平台首次 `Add()` 后仅由 `libxr_timer_task`
   *      独占调用。
   *      Strictly serialized and non-reentrant (no recursive call from callbacks, and on
   *      `none` avoid `Semaphore::Wait()` inside direct `Refresh()` callbacks); on
   *      multi-threaded targets after first `Add()`, called only by `libxr_timer_task`.
   */
  static void Refresh();

  /**
   * @brief 空闲时刷新定时器（仅 `none`/WebAsm 使用） / Refresh timer during idle (`none`
   *        and WebAsm only)
   * @note WebAsm 单次最多逐 tick 刷新 50 ms（超出部分累加进 `count_` 并饱和到
   * `cycle_-1`）； `none` 每次推进 1 个欠下 tick，且入口有 `in_timer` 重入保护（回调内
   * `Wait()` 在无计数且无 ISR 释放时会等到超时）。 WebAsm runs up to 50 trailing ticks
   * (excess clamped to `cycle_-1`); `none` advances 1 overdue tick per call with an
   * `in_timer` reentry guard
   *       (`Wait()` inside a callback waits until timeout unless already posted or
   *       posted by ISR).
   */
  static void RefreshTimerInIdle();

  static ControlBlock tail_sentinel_;  ///< 静态链表尾哨兵节点 / Static list tail sentinel

  static std::atomic<ControlBlock*>
      head_;  ///< 定时任务链表原子表头 / Atomic head of registered timer tasks

  static inline constinit std::atomic<uint32_t> thread_started_{
      0U};  ///< 管理线程单次启动标记 / Single-launch state for the management thread

  static inline constinit Thread
      thread_handle_;  ///< 定时器管理线程 / Timer management thread

  static inline LibXR::Thread::Priority priority_ =
      LibXR::Thread::Priority::MEDIUM;        ///< 线程优先级 / Thread priority
  static inline uint32_t stack_depth_ = 512;  ///< 线程栈深度 / Thread stack depth
};

inline constinit Timer::ControlBlock Timer::tail_sentinel_{};
inline constinit std::atomic<Timer::ControlBlock*> Timer::head_{&Timer::tail_sentinel_};

}  // namespace LibXR
