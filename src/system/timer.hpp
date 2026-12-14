#pragma once

#include <atomic>

#include "libxr_def.hpp"
#include "thread.hpp"

namespace LibXR
{

/**
 * @brief  定时器类，实现周期性任务调度
 *         Timer class for scheduling periodic tasks
 *
 * @details
 * 该定时器支持多任务调度，可用于执行周期性任务，如定时回调函数调用。
 * Timer 提供任务创建、启动、停止、删除及周期调整等功能，并使用 `Thread::SleepUntil`
 * 实现精确调度。
 *
 * This timer supports multi-task scheduling and can be used to execute periodic tasks,
 * such as invoking callback functions at regular intervals.
 * It provides task creation, start, stop, delete, and cycle adjustment functionalities,
 * utilizing `Thread::SleepUntil` for precise scheduling.
 */
class Timer
{
 public:
  /**
   * @brief  控制块类，存储任务信息
   *         Control block class for storing task information
   */
  class ControlBlock
  {
   public:
    /**
     * @brief  默认构造定时器控制块 / Default-constructs a timer control block
     */
    constexpr ControlBlock() noexcept = default;

    /**
     * @brief  禁止拷贝构造定时器控制块 / Copying a timer control block is disabled
     */
    ControlBlock(const ControlBlock&) = delete;

    /**
     * @brief  禁止拷贝赋值定时器控制块 / Copy assignment of a timer control block is
     *         disabled
     * @return 当前控制块引用 / Reference to this control block
     */
    ControlBlock& operator=(const ControlBlock&) = delete;

    /**
     * @brief  运行定时任务
     *         Runs the scheduled task
     */
    void Run() { fun_(this); }

    std::atomic<ControlBlock*> next_{
        nullptr};  ///< 链表后继指针 / Next node pointer in the timer list

    void (*fun_)(ControlBlock*) =
        nullptr;           ///< 任务执行函数 / Function pointer to the task
    uint32_t cycle_ = 0;   ///< 任务周期（单位：毫秒） / Task cycle (unit: milliseconds)
    uint32_t count_ = 0;   ///< 计数器 / Counter
    bool enable_ = false;  ///< 任务是否启用 / Flag indicating whether the task is enabled
  };

  using TimerHandle = ControlBlock*;  ///< 定时器任务句柄 / Timer task handle

  /**
   * @brief  创建定时任务
   *         Creates a periodic task
   * @tparam ArgType 任务参数类型 / Type of task argument
   * @param  fun 定时执行的任务函数 / Function to execute periodically
   * @param  arg 任务参数 / Argument for the function
   * @param  cycle 任务周期（毫秒） / Task execution cycle (milliseconds)
   * @return 任务句柄 / TimerHandle pointing to the created task
   *
   * @note 在 `none` 裸机平台上，所有定时器回调均在同一协作式 `Timer::Refresh()` 循环中
   *       串行执行（`RefreshTimerInIdle()` 具有重入保护）；因此禁止在定时器回调内部等待
   *       仅由其他定时器回调释放的信号量，否则 `Refresh()` 无法推进，调用将一直等到
   *       `timeout` 到期。
   *       On the `none` bare-metal target, all timer callbacks run sequentially inside
   *       one cooperative `Timer::Refresh()` loop (guarded against reentry in
   *       `RefreshTimerInIdle()`); waiting inside a timer callback on a `Semaphore`
   *       posted only by another timer callback cannot advance `Refresh()` and will
   *       wait until `timeout` expires.
   *
   * @details
   * 该方法创建一个新的周期性任务，任务将在 `cycle` 毫秒的周期内运行。
   * 若 `cycle` 小于等于 0，则会触发 `ASSERT` 断言。
   * 在 WebAsm 等需经由 `RefreshTimerInIdle()` 驱动的平台上，追赶与积压处理语义见
   * `RefreshTimerInIdle()` 说明。
   *
   * This method creates a new periodic task that runs in a cycle of `cycle` milliseconds.
   * If `cycle` is less than or equal to 0, it triggers an `ASSERT` assertion. On targets
   * driven via `RefreshTimerInIdle()` (such as WebAsm and `none`), idle catch-up
   * behavior follows `RefreshTimerInIdle()`.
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
   * @brief  启动定时任务
   *         Starts a periodic task
   * @param  handle 任务句柄 / Timer handle to start
   * @pre `Start()` 直接写入普通成员 `enable_`，调用方须在 `Add()` 首次发布前完成配置，
   *      或与 `Refresh()` 严格串行，避免跨线程数据竞争。
   *      `Start()` writes the plain `enable_` field; configure before `Add()` publishes
   *      the task or strictly serialize with `Refresh()` to avoid data races.
   */
  static void Start(TimerHandle handle);

  /**
   * @brief  停止定时任务
   *         Stops a periodic task
   * @param  handle 任务句柄 / Timer handle to stop
   * @pre `Stop()` 直接写入普通成员 `enable_`，须与 `Refresh()`
   * 严格串行，避免跨线程数据竞争。 `Stop()` writes the plain `enable_` field; strictly
   * serialize with `Refresh()` to avoid data races.
   */
  static void Stop(TimerHandle handle);

  /**
   * @brief  设置定时任务的周期
   *         Sets the cycle of a periodic task
   * @param  handle 任务句柄 / Timer handle to modify
   * @param  cycle 任务周期（毫秒） / New cycle time (milliseconds)
   * @pre `SetCycle()` 直接写入普通成员 `cycle_`，须在 `Add()` 首次发布前完成配置，
   *      或与 `Refresh()` 严格串行，避免跨线程数据竞争。
   *      `SetCycle()` writes the plain `cycle_` field; configure before `Add()` publishes
   *      the task or strictly serialize with `Refresh()` to avoid data races.
   */
  static void SetCycle(TimerHandle handle, uint32_t cycle);

  /**
   * @brief  定时器管理线程函数
   *         Timer management thread function
   * @param  unused 未使用参数 / Unused parameter
   *
   * @note 在 `none` 裸机平台上，所有定时器回调均在同一协作式 `Timer::Refresh()` 循环中
   *       串行执行（`RefreshTimerInIdle()` 具有重入保护）；因此禁止在定时器回调内部等待
   *       仅由其他定时器回调释放的信号量，否则 `Refresh()` 无法推进，调用将一直等到
   *       `timeout` 到期。
   *       On the `none` bare-metal target, all timer callbacks run sequentially inside
   *       one cooperative `Timer::Refresh()` loop (guarded against reentry in
   *       `RefreshTimerInIdle()`); waiting inside a timer callback on a `Semaphore`
   *       posted only by another timer callback cannot advance `Refresh()` and will
   *       wait until `timeout` expires.
   *
   * @details
   * 该线程持续运行，定期刷新任务列表，并确保任务按时执行。
   * `Thread::SleepUntil` 方式用于精确调度。
   *
   * This thread runs continuously, periodically refreshing the task list
   * and ensuring timely task execution.
   * `Thread::SleepUntil` is used for precise scheduling.
   */
  static void RefreshThreadFunction(void* unused);

  /**
   * @brief  添加定时任务
   *         Adds a periodic task
   * @param  handle 任务句柄 / Timer handle to add
   *
   * @pre `handle` 非空且已配置有效的 `fun_` 与非零 `cycle_`，此前从未调用过
   * `Add(handle)`， 且在程序生命周期内保持存活；须在非中断（非 ISR）普通执行上下文调用。
   *      `handle` must be non-null with a valid `fun_` and non-zero `cycle_`, must never
   *      have been added before, and must stay alive for the program lifetime; must be
   *      called from normal (non-ISR) context.
   * @note 链表挂接过程无锁且自身无堆分配、零 `.init_array`
   * 构造；在多线程平台上，系统首次调用 `Add()` 会通过 `thread_started_` 原子启动管理线程
   * `libxr_timer_task` 并经 `Thread::Create()` 分配线程资源（单线程平台零堆分配）。 List
   * insertion is lock-free, allocation-free itself, and has zero `.init_array`
   *       initialization; on multi-threaded platforms the very first `Add()` atomically
   *       starts `libxr_timer_task` via `thread_started_` and allocates thread resources
   *       through `Thread::Create()` (zero heap allocation on single-threaded targets).
   */
  static void Add(TimerHandle handle);

  /**
   * @brief  刷新定时任务状态
   *         Refreshes the state of periodic tasks
   *
   * @pre 调用必须严格串行且不可重入（禁止在定时器回调内部递归调用 `Refresh()`）；
   *      在启用自动调度的多线程平台上，首次 `Add()` 启动 `libxr_timer_task` 后必须由该
   *      管理线程独占调用。
   *      Calls must be strictly serialized and non-reentrant (do not invoke `Refresh()`
   *      recursively from timer callbacks); on multi-threaded platforms with active
   *      scheduling, once the first `Add()` starts `libxr_timer_task`, `Refresh()` must
   *      only be called exclusively by that management thread.
   *
   * @note 在 `none` 裸机平台上，所有定时器回调均在同一协作式 `Timer::Refresh()` 循环中
   *       串行执行（`RefreshTimerInIdle()` 具有重入保护）；因此禁止在定时器回调内部等待
   *       仅由其他定时器回调释放的信号量，否则 `Refresh()` 无法推进，调用将一直等到
   *       `timeout` 到期。
   *       On the `none` bare-metal target, all timer callbacks run sequentially inside
   *       one cooperative `Timer::Refresh()` loop (guarded against reentry in
   *       `RefreshTimerInIdle()`); waiting inside a timer callback on a `Semaphore`
   *       posted only by another timer callback cannot advance `Refresh()` and will
   *       wait until `timeout` expires.
   *
   * @details
   * 该方法以 acquire 语义遍历 `head_` 至 `tail_sentinel_`
   * 的任务链表，并检查任务是否应当运行。 若任务启用，并且 `count_` 达到
   * `cycle_`，则执行任务并重置计数器。 第一次 `Add()` 之前 `head_` 指向
   * `tail_sentinel_`，此时直接返回。
   *
   * This method traverses the task list from `head_` to `tail_sentinel_` with acquire
   * ordering and checks whether a task should run. If a task is enabled and its `count_`
   * reaches `cycle_`, the task is executed and the counter is reset. Before the first
   * `Add()`, `head_` points to `tail_sentinel_` and the method returns at once.
   */
  static void Refresh();
  /**
   * @brief  在空闲时刷新定时器 / Refreshes the timer during idle time
   *
   * @note 在 `none` 裸机平台上，所有定时器回调均在同一协作式 `Timer::Refresh()` 循环中
   *       串行执行（`RefreshTimerInIdle()` 具有重入保护）；因此禁止在定时器回调内部等待
   *       仅由其他定时器回调释放的信号量，否则 `Refresh()` 无法推进，调用将一直等到
   *       `timeout` 到期。
   *       On the `none` bare-metal target, all timer callbacks run sequentially inside
   *       one cooperative `Timer::Refresh()` loop (guarded against reentry in
   *       `RefreshTimerInIdle()`); waiting inside a timer callback on a `Semaphore`
   *       posted only by another timer callback cannot advance `Refresh()` and will
   *       wait until `timeout` expires.
   *
   * @details
   * 在 WebAsm 平台（`system/webasm/libxr_system.cpp`）上，单次调用最多执行 `50` 次
   * 逐 tick `Timer::Refresh()`；当流逝时间超过 `50` ms 时，超出的 `elapsed - 50` ms 会
   * 累加进各已启用任务的 `count_` 并饱和到 `cycle_ - 1`（未跨越到期点的任务准确保留
   * 已流逝进度；已超期任务在尾部首个 tick 仅补发一次并丢弃跨过到期点后的多余余量，
   * 不保证保留原始相位或历史多次逾期回调，以避免挂起恢复后回调风暴；`cycle_ <= 50`
   * 的任务可在尾部 `50` tick 内按周期继续触发）；在 `none` 平台
   * （`system/none/libxr_system.cpp`）上，每次调用仅推进 `1` 个欠下的 tick
   * 并保留其余积压由后续调用逐步追赶（内部有 `in_timer` 重入保护，定时器回调内调用
   * `Semaphore::Wait()` 不会重入推进其他定时器回调，将会一直等到 `timeout` 到期）。
   * On WebAsm (`system/webasm/libxr_system.cpp`), each call executes up to `50`
   * trailing per-tick `Timer::Refresh()` calls; when `elapsed > 50` ms, the skipped
   * `elapsed - 50` ms is added to each enabled task's `count_` saturated at `cycle_ - 1`
   * (preserving exact progress for tasks that have not yet reached expiry, while overdue
   * tasks fire once on the first trailing tick without preserving post-expiry remainder
   * phase or replaying multiple missed cycles to prevent callback storms; `cycle_ <= 50`
   * tasks run during the trailing `50` ticks); on `none`
   * (`system/none/libxr_system.cpp`), each call advances `1` overdue tick and retains
   * remaining backlog across subsequent calls (guarded by `in_timer` against reentry,
   * so `Semaphore::Wait()` inside a timer callback will not reenter `Refresh()` for
   * other timer callbacks and will wait until `timeout` expires).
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
