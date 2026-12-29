#pragma once

#include <atomic>
#include <concepts>
#include <cstdint>
#include <cstring>
#include <tuple>
#include <type_traits>
#include <utility>

#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief 可转换为精确回调函数指针的可调用对象
 *        Callable convertible to the exact callback function pointer
 */
template <typename CallableType, typename BoundArgType, typename... CallbackArgs>
concept CallbackFunctionCompatible = requires(CallableType callable) {
  static_cast<void (*)(bool, BoundArgType, CallbackArgs...)>(callable);
};

/**
 * @brief 回调块公共头，提供类型擦除后的调用函数指针
 *        / Common callback block header carrying the type-erased invocation pointer
 * @tparam Args 回调附加参数类型列表 / Additional callback argument types
 */
template <typename... Args>
struct CallbackBlockHeader
{
  using InvokeFunType =
      void (*)(void*, bool,
               Args...);  ///< 擦除调用入口函数指针类型 / Type-erased thunk pointer type.

  InvokeFunType run_fun_ =
      nullptr;  ///< 指向实际调用跳板函数的指针 / Pointer to the concrete invoke thunk.
};

/**
 * @brief 回调函数封装块，提供参数绑定与擦除调用入口 / Callback block with bound argument
 * and erased invoke entry
 *
 * @tparam ArgType 绑定的第一个参数类型 / Type of the first bound argument
 * @tparam Args 额外的参数类型列表 / Additional argument types
 */
template <typename ArgType, typename... Args>
class CallbackBlock : public CallbackBlockHeader<Args...>
{
 public:
  /**
   * @brief 回调函数类型定义 / Callback function type definition
   */
  using FunctionType = void (*)(bool, ArgType, Args...);

  /**
   * @brief 构造回调块，绑定回调函数与参数 / Construct a callback block with bound
   * function and argument
   *
   * @param fun 需要调用的回调函数 / Callback function to be invoked
   * @param arg 绑定的参数值 / Bound argument value
   */
  CallbackBlock(FunctionType fun, ArgType&& arg)
      : CallbackBlockHeader<Args...>{&InvokeThunk}, fun_(fun), arg_(std::move(arg))
  {
    ASSERT(fun_ != nullptr);
  }

  /**
   * @brief 禁用拷贝构造与拷贝赋值 / Copy construction and copy assignment are disabled
   */
  CallbackBlock(const CallbackBlock& other) = delete;
  CallbackBlock& operator=(const CallbackBlock& other) = delete;

  /**
   * @brief 类型擦除调用跳板，转调到具体 `CallbackBlock` 实例
   *        / Type-erased thunk that dispatches to a concrete `CallbackBlock` instance
   * @param cb_block 回调块指针 / Pointer to callback block
   * @param in_isr 当前是否在中断上下文 / Whether running in ISR context
   * @param args 回调参数 / Callback arguments
   */
  static void InvokeThunk(void* cb_block, bool in_isr, Args... args)
  {
    auto* header = static_cast<CallbackBlockHeader<Args...>*>(cb_block);
    auto* cb = static_cast<CallbackBlock<ArgType, Args...>*>(header);
    cb->Invoke(in_isr, std::forward<Args>(args)...);
  }

 protected:
  /**
   * @brief 调用绑定的回调函数并传入绑定参数与调用参数
   *        / Invoke the bound function with the bound argument and passed arguments
   * @param in_isr 当前是否在中断上下文 / Whether running in ISR context
   * @param args 回调参数 / Callback arguments
   */
  void Invoke(bool in_isr, Args... args)
  {
    fun_(in_isr, arg_, std::forward<Args>(args)...);
  }

  FunctionType fun_;  ///< 绑定的回调函数 / Bound callback function
  ArgType arg_;       ///< 绑定的参数 / Bound argument
};

/**
 * @brief 带重入与单链跨上下文保护的回调块，压平自递归并无丢失完成退出交接
 *        / Reentry- and single-chain cross-context-guarded callback block that flattens
 *        self-recursion and guarantees loss-free exit handoff
 * @tparam ArgType 绑定的第一个参数类型 / Type of the first bound argument
 * @tparam Args 额外的参数类型列表 / Additional argument types
 */
template <typename ArgType, typename... Args>
class GuardedCallbackBlock : public CallbackBlock<ArgType, Args...>
{
 public:
  /**
   * @brief 单链防重入与跨上下文交接回调块
   *        / Single-chain reentry- and cross-context-handoff callback block
   *
   * @note 面向严格单链场景：每次回调开始执行后至多发起一笔后继异步操作，且提交动作与该
   *       后继的完成回调之间存在同步关系。支持压平同栈自递归，并保证跨线程/中断退出
   *       交接不丢通知；同栈内连续多次同步重入时仅保留最新一组参数。重放回调在当前持有
   *       执行权的上下文运行，`in_isr` 反映实际执行上下文。不适用于多个未协调生产者并发
   *       独立投递的多生产者队列语义。
   *       Designed for single-chain callbacks where at most one successor asynchronous
   *       operation is armed per invocation after entry and submission synchronizes-with
   *       completion. Flattens same-stack recursion and guarantees loss-free
   *       cross-context (thread/ISR) exit handoff, while preserving latest-argument
   *       coalescing for multiple synchronous reentries on the same stack. Replayed
   *       invocations execute on the active owner context (`in_isr` reflects the actual
   *       executing context). Not a multi-producer queue for uncoordinated concurrent
   *       callers.
   */
  GuardedCallbackBlock(typename CallbackBlock<ArgType, Args...>::FunctionType fun,
                       ArgType&& arg)
      : CallbackBlock<ArgType, Args...>(fun, std::move(arg))
  {
    this->run_fun_ = &InvokeThunk;
  }

  /**
   * @brief 三态原子交接跳板函数：空闲时直接循环执行，运行中挂起后继并由退出方继续重放
   *        / 3-state atomic handoff thunk: executes in a loop when idle, or latches a
   *        successor while running so the exiting context replays it
   * @param cb_block 回调块指针 / Pointer to guarded callback block
   * @param in_isr 当前是否在中断上下文 / Whether running in ISR context
   * @param args 回调参数 / Callback arguments
   */
  static void InvokeThunk(void* cb_block, bool in_isr, Args... args)
  {
    auto* header = static_cast<CallbackBlockHeader<Args...>*>(cb_block);
    auto* cb = static_cast<GuardedCallbackBlock<ArgType, Args...>*>(header);

    if constexpr (sizeof...(Args) > 0U)
    {
      cb->pending_args_ = std::tuple<std::decay_t<Args>...>{std::forward<Args>(args)...};
    }
    // 同栈连续二次同步重入观察到 STATE_PENDING 时仅保留最新参数，不把状态推过 2。
    // On a second synchronous reentry on the same stack, keep the latest arguments
    // without advancing state_ past STATE_PENDING.
    if (cb->state_.load(std::memory_order_relaxed) == STATE_PENDING)
    {
      return;
    }
    if (cb->state_.fetch_add(1U, std::memory_order_acq_rel) != STATE_IDLE)
    {
      return;
    }
    do
    {
      if constexpr (sizeof...(Args) > 0U)
      {
        auto cur_args = std::move(cb->pending_args_);
        std::apply([&](auto&... a) { cb->Invoke(in_isr, a...); }, cur_args);
      }
      else
      {
        cb->Invoke(in_isr);
      }
    } while (cb->state_.fetch_sub(1U, std::memory_order_acq_rel) == STATE_PENDING);
  }

 private:
  static constexpr uint32_t STATE_IDLE = 0U;
  static constexpr uint32_t STATE_RUNNING = 1U;
  static constexpr uint32_t STATE_PENDING = 2U;

  std::atomic<uint32_t> state_{STATE_IDLE};
  [[no_unique_address]] std::tuple<std::decay_t<Args>...> pending_args_{};
};

namespace Detail
{
struct CallbackAccess;
}  // namespace Detail

/**
 * @brief 通用回调包装，支持动态参数传递 / Generic callback wrapper supporting dynamic
 * argument passing
 *
 * @tparam Args 额外的参数类型列表 / Additional argument types
 */
template <typename... Args>
class Callback
{
  static void FunctionDefault(void*, bool, Args...) {}
  inline static constinit CallbackBlockHeader<Args...> empty_cb_block_ = {
      &FunctionDefault};

 public:
  /**
   * @brief 创建回调对象并绑定回调函数与参数 / Create a callback instance with bound
   * function and argument
   *
   * @tparam BoundArgType 绑定参数类型 / Bound argument type
   * @tparam CallableType 回调可调用对象类型 / Callback callable type
   * @param fun 需要绑定的回调函数 / Callback function to bind
   * @param arg 绑定的参数值 / Bound argument value
   * @return Callback 实例 / Created Callback instance
   *
   * @note 预期用法是初始化阶段创建并长期持有；
   *       运行时高频创建/销毁不属于设计目标。
   *       Intended usage is initialization-time creation with long-lived
   *       retention; runtime churn-style create/destroy patterns are outside
   *       the intended model.
   */
  template <typename BoundArgType, typename CallableType>
    requires CallbackFunctionCompatible<CallableType, BoundArgType, Args...>
  [[nodiscard]] static Callback Create(CallableType fun, BoundArgType arg)
  {
    using FunctionType = typename CallbackBlock<BoundArgType, Args...>::FunctionType;
    auto cb_block = new CallbackBlock<BoundArgType, Args...>(
        static_cast<FunctionType>(fun), std::move(arg));
    return Callback(cb_block);
  }

  /**
   * @brief 创建带单链防重入与跨上下文退出交接保护的回调
   *        / Create a single-chain guarded callback with cross-context handoff
   *
   * @tparam BoundArgType 绑定参数类型 / Bound argument type
   * @tparam CallableType 回调可调用对象类型 / Callback callable type
   * @param fun 需要绑定的回调函数 / Callback function to bind
   * @param arg 绑定的参数值 / Bound argument value
   * @return Callback 实例 / Created Callback instance
   *
   * @note 预期用于单条逻辑回调链（每次执行至多发起一笔后继，且提交与后继完成之间存在
   *       同步关系），同时支持压平同栈自递归与跨线程/中断无丢失退出交接；重放运行在
   *       当前执行上下文（`in_isr` 反映实际上下文）。不适用于多个未协调生产者并发投递。
   *       参数按衰减后的值快照保存（`std::decay_t<Args>...`），要求可默认构造、移动赋值，
   *       并支持按当前调用方式复制或移动；引用不保留原对象身份，指针不延长所指对象寿命。
   *       Intended for a single logical callback chain (at most one successor armed per
   *       execution, with submission synchronizing-with completion), supporting both
   *       same-stack recursion flattening and loss-free cross-context exit handoff;
   *       replays run on the active owner context (`in_isr` reflects actual context).
   *       Not intended for uncoordinated multi-producer concurrent delivery. Arguments
   *       are stored as decayed value snapshots (`std::decay_t<Args>...`) that must be
   *       default-constructible, move-assignable, and copyable/movable as invoked;
   *       references do not preserve identity and pointers do not extend pointee
   *       lifetime.
   */
  template <typename BoundArgType, typename CallableType>
    requires CallbackFunctionCompatible<CallableType, BoundArgType, Args...>
  [[nodiscard]] static Callback CreateGuarded(CallableType fun, BoundArgType arg)
  {
    using FunctionType = typename CallbackBlock<BoundArgType, Args...>::FunctionType;
    auto cb_block = new GuardedCallbackBlock<BoundArgType, Args...>(
        static_cast<FunctionType>(fun), std::move(arg));
    return Callback(cb_block);
  }

  /**
   * @brief 默认构造函数，创建空回调对象 / Default constructor creating an empty callback
   */
  constexpr Callback() noexcept = default;

  /**
   * @brief 默认拷贝构造函数 / Default copy constructor
   */
  Callback(const Callback&) = default;

  /**
   * @brief 默认拷贝赋值运算符 / Default copy assignment operator
   * @return 当前对象引用 / Reference to this callback
   */
  Callback& operator=(const Callback&) = default;

  /**
   * @brief 移动构造函数，转移回调对象的所有权 / Move constructor transferring callback
   * ownership
   *
   * @param other 另一个 Callback 实例 / Another Callback instance
   */
  Callback(Callback&& other) noexcept
      : cb_block_(std::exchange(other.cb_block_, &empty_cb_block_))
  {
  }

  /**
   * @brief 移动赋值运算符，转移回调对象的所有权 / Move assignment operator transferring
   * callback ownership
   *
   * @param other 另一个 Callback 实例 / Another Callback instance
   * @return 当前对象引用 / Reference to the current object
   */
  Callback& operator=(Callback&& other) noexcept
  {
    if (this != &other)
    {
      cb_block_ = std::exchange(other.cb_block_, &empty_cb_block_);
    }
    return *this;
  }

  /**
   * @brief 触发回调执行 / Execute the underlying callback
   * @tparam PassArgs 传入参数类型列表 / Passed argument types
   * @param in_isr 当前是否在中断上下文 / Whether running in ISR context
   * @param args 传递给回调的参数 / Arguments forwarded to the callback
   */
  template <typename... PassArgs>
  void Run(bool in_isr, PassArgs&&... args) const
  {
    cb_block_->run_fun_(cb_block_, in_isr, std::forward<PassArgs>(args)...);
  }

  /**
   * @brief 检查回调是否为空 / Check whether the callback is empty
   *
   * @return true 回调为空 / Callback is empty
   * @return false 回调非空 / Callback is not empty
   */
  bool Empty() const { return cb_block_ == &empty_cb_block_; }

 private:
  friend struct Detail::CallbackAccess;

  /**
   * @brief 由内联回调头构造回调实例 / Construct a callback bound to an inline header.
   *
   * @param cb_block 内联回调头引用 / Reference to inline callback block header.
   */
  explicit constexpr Callback(CallbackBlockHeader<Args...>& cb_block) noexcept
      : cb_block_(&cb_block)
  {
  }

  /**
   * @brief 私有构造函数，仅用于内部创建回调实例 / Private constructor used internally to
   * create callback instances
   *
   * @param cb_block 回调块对象指针 / Pointer to the callback block
   */
  explicit constexpr Callback(CallbackBlockHeader<Args...>* cb_block) noexcept
      : cb_block_((cb_block != nullptr) ? cb_block : &empty_cb_block_)
  {
  }

  CallbackBlockHeader<Args...>* cb_block_ =
      &empty_cb_block_;  ///< 回调块指针 / Pointer to the callback block
};

namespace Detail
{
/**
 * @brief 内部无堆内联回调头绑定入口 / Internal zero-heap inline callback header binder.
 */
struct CallbackAccess
{
  /**
   * @brief 由非移动对象的内联回调头构造回调包装 / Bind a `Callback` to an inline
   *        header owned by a non-movable object.
   * @tparam Args 回调参数类型列表 / Callback argument types.
   * @param header 生命周期受控的内联回调头 / Inline callback block header.
   * @pre `header.run_fun_ != nullptr`，且 `header` 的生命周期须覆盖全部仍可能被调用的
   *      `Callback` 副本以及所有在飞调用 / `header.run_fun_ != nullptr`, and `header`
   *      must outlive every `Callback` copy that may still be invoked and all in-flight
   *      invocations.
   * @return 绑定到该头的 `Callback` 值包装 / `Callback` wrapper bound to `header`.
   */
  template <typename... Args>
  [[nodiscard]] static constexpr Callback<Args...> FromHeader(
      CallbackBlockHeader<Args...>& header) noexcept
  {
    return Callback<Args...>(header);
  }

  /**
   * @brief 提取回调内部块头原始指针（供内部平凡复制队列存储）
   *        Extract raw callback block header pointer for trivially copyable queues.
   */
  template <typename... Args>
  [[nodiscard]] static constexpr CallbackBlockHeader<Args...>* ToRawHeader(
      const Callback<Args...>& cb) noexcept
  {
    return cb.cb_block_;
  }

  /**
   * @brief 由内部块头原始指针还原回调值包装 / Reconstruct a `Callback` wrapper from a raw
   *        callback block header pointer.
   */
  template <typename... Args>
  [[nodiscard]] static constexpr Callback<Args...> FromRawHeader(
      CallbackBlockHeader<Args...>* header) noexcept
  {
    return Callback<Args...>(header);
  }
};
}  // namespace Detail

}  // namespace LibXR
