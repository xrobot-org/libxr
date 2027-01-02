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

/// @brief 可转换为精确回调函数指针的可调用对象 / Callable convertible to exact
/// callback function pointer
template <typename CallableType, typename BoundArgType, typename... CallbackArgs>
concept CallbackFunctionCompatible = requires(CallableType callable) {
  static_cast<void (*)(bool, BoundArgType, CallbackArgs...)>(callable);
};

/// @brief 回调块公共头（承载类型擦除调用入口） / Common callback block header (erased
/// invoke thunk)
template <typename... Args>
struct CallbackBlockHeader
{
  using InvokeFunType = void (*)(void*, bool, Args...);  ///< 擦除调用跳板 / Invoke thunk

  InvokeFunType run_fun_ = nullptr;  ///< 跳板函数指针 / Concrete invoke thunk pointer
};

/**
 * @brief 绑定参数与回调函数的封装块 / Callback block with bound argument and thunk
 * @tparam ArgType 绑定参数类型 / Bound argument type
 * @tparam Args 附加参数类型 / Additional argument types
 */
template <typename ArgType, typename... Args>
class CallbackBlock : public CallbackBlockHeader<Args...>
{
 public:
  /// @brief 回调函数指针类型 / Callback function pointer type
  using FunctionType = void (*)(bool, ArgType, Args...);

  /// @brief 构造回调块并绑定函数与参数 / Construct callback block with function and arg
  CallbackBlock(FunctionType fun, ArgType&& arg)
      : CallbackBlockHeader<Args...>{&InvokeThunk}, fun_(fun), arg_(std::move(arg))
  {
    ASSERT(fun_ != nullptr);
  }

  CallbackBlock(const CallbackBlock& other) = delete;
  CallbackBlock& operator=(const CallbackBlock& other) = delete;

  /// @brief 类型擦除调用跳板 / Type-erased invoke thunk
  static void InvokeThunk(void* cb_block, bool in_isr, Args... args)
  {
    auto* header = static_cast<CallbackBlockHeader<Args...>*>(cb_block);
    auto* cb = static_cast<CallbackBlock<ArgType, Args...>*>(header);
    cb->Invoke(in_isr, std::forward<Args>(args)...);
  }

 protected:
  /// @brief 调用绑定的回调函数 / Invoke bound callback function
  void Invoke(bool in_isr, Args... args)
  {
    fun_(in_isr, arg_, std::forward<Args>(args)...);
  }

  FunctionType fun_;  ///< 绑定的回调函数 / Bound callback function
  ArgType arg_;       ///< 绑定的参数 / Bound argument
};

/**
 * @brief 单链防重入与跨上下文交接回调块（压平自递归，无丢失退出交接） /
 *        Single-chain reentry- and cross-context-guarded callback block (flattens
 *        self-recursion, loss-free exit handoff)
 * @note 面向每次执行至多发起一笔后继异步操作的单链场景；重放运行在当前持有执行权的
 *       上下文，同栈多次同步重入仅保留最新参数；不适用于多生产者并发投递。
 *       For single-chain callbacks arming at most one successor per run; replays on
 *       active owner context, coalesces same-stack reentries to latest args; not for
 *       uncoordinated multi-producer delivery.
 */
template <typename ArgType, typename... Args>
class GuardedCallbackBlock : public CallbackBlock<ArgType, Args...>
{
 public:
  /// @brief 构造受保护回调块 / Construct guarded callback block
  GuardedCallbackBlock(typename CallbackBlock<ArgType, Args...>::FunctionType fun,
                       ArgType&& arg)
      : CallbackBlock<ArgType, Args...>(fun, std::move(arg))
  {
    this->run_fun_ = &InvokeThunk;
  }

  /// @brief 三态原子交接跳板（空闲循环执行，运行中锁存后继参数） / 3-state atomic
  /// handoff thunk (runs loop when idle, latches successor when busy)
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
 * @brief 通用回调包装 / Generic callback wrapper
 * @tparam Args 回调附加参数类型 / Additional callback argument types
 */
template <typename... Args>
class Callback
{
  static void FunctionDefault(void*, bool, Args...) {}
  inline static constinit CallbackBlockHeader<Args...> empty_cb_block_ = {
      &FunctionDefault};

 public:
  /**
   * @brief 创建并绑定回调（初始化期创建、长期持有；含动态分配） / Create and bind
   *        callback (init-time creation, long-lived; allocates dynamically)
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
   * @brief 创建单链防重入与跨上下文退出交接保护的回调 / Create single-chain guarded
   *        callback with cross-context handoff
   * @note 每次执行至多发起一笔后继，压平同栈自递归并无丢失跨上下文重放；参数按
   *       `std::decay_t<Args>...` 快照保存（须可默认构造、移动赋值），不适用于多生产者。
   *       For single-chain callbacks (<= 1 successor/run), flattening recursion and
   *       replaying cross-context; args are stored as `std::decay_t<Args>...` snapshots.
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

  /// @brief 构造空回调 / Construct empty callback
  constexpr Callback() noexcept = default;

  /// @brief 拷贝构造 / Copy constructor
  Callback(const Callback&) = default;

  /// @brief 拷贝赋值 / Copy assignment
  Callback& operator=(const Callback&) = default;

  /// @brief 移动构造（源置空） / Move constructor (empties source)
  Callback(Callback&& other) noexcept
      : cb_block_(std::exchange(other.cb_block_, &empty_cb_block_))
  {
  }

  /// @brief 移动赋值（源置空） / Move assignment (empties source)
  Callback& operator=(Callback&& other) noexcept
  {
    if (this != &other)
    {
      cb_block_ = std::exchange(other.cb_block_, &empty_cb_block_);
    }
    return *this;
  }

  /// @brief 执行回调 / Execute callback
  template <typename... PassArgs>
  void Run(bool in_isr, PassArgs&&... args) const
  {
    cb_block_->run_fun_(cb_block_, in_isr, std::forward<PassArgs>(args)...);
  }

  /// @brief 是否为空回调 / Whether callback is empty
  bool Empty() const { return cb_block_ == &empty_cb_block_; }

 private:
  friend struct Detail::CallbackAccess;

  explicit constexpr Callback(CallbackBlockHeader<Args...>& cb_block) noexcept
      : cb_block_(&cb_block)
  {
  }

  explicit constexpr Callback(CallbackBlockHeader<Args...>* cb_block) noexcept
      : cb_block_((cb_block != nullptr) ? cb_block : &empty_cb_block_)
  {
  }

  CallbackBlockHeader<Args...>* cb_block_ = &empty_cb_block_;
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
