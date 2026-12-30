#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "async_request.hpp"
#include "libxr_assert.hpp"
#include "libxr_cb.hpp"
#include "read_port.hpp"
#include "semaphore.hpp"
#include "write_port.hpp"

namespace LibXR
{
namespace Detail
{

/**
 * @brief UART/ReadPort 异步读操作句柄（ARM32 4 字节）
 *        / UART/ReadPort async read operation handle (4 bytes on ARM32).
 */
struct UARTReadOp
{
  using SyncArgs = OpInputs<RawData>;  ///< 同步调用必需参数 / Mandatory sync arguments.

  /// 由读端口指针构造读操作句柄 / Construct a read handle from a read port pointer.
  explicit constexpr UARTReadOp(ReadPort* port = nullptr) noexcept : port_(port) {}

  /// 获取底层读端口指针 / Return the underlying read port pointer.
  [[nodiscard]] ReadPort* Port() const noexcept { return port_; }
  /// 转发访问读端口成员 / Forward member access to the underlying read port.
  [[nodiscard]] ReadPort* operator->() const noexcept { return port_; }

  /**
   * @brief 提交异步读请求 / Submit an asynchronous read request.
   * @param data 接收缓冲区与字节数 / Destination buffer and byte count.
   * @param done 完成回调 / Completion callback.
   * @param in_isr 当前是否位于中断 / Whether called from an ISR.
   * @return 惰性回执或 post-PENDING 可取消句柄 / Inert receipt or live cancel handle.
   */
  AsyncRequest operator()(RawData data, Callback<ErrorCode> done = {},
                          bool in_isr = false) const
  {
    return port_ != nullptr ? (*port_)(data, done, in_isr)
                            : AsyncRequest(ErrorCode::NOT_SUPPORT);
  }

 private:
  ReadPort* port_ = nullptr;  ///< 绑定的读端口 / Bound read port.
};

/**
 * @brief UART/WritePort 异步写操作句柄（ARM32 4 字节，有序字节流）
 *        / UART/WritePort async write operation handle (4 bytes on ARM32, ordered
 * stream).
 */
struct UARTWriteOp
{
  static constexpr bool IS_ORDERED_WRITE =
      true;  ///< 有序 FIFO 写标记 / Ordered FIFO tag.
  using SyncArgs =
      OpInputs<ConstRawData>;  ///< 同步调用必需参数 / Mandatory sync arguments.

  /// 由写端口指针构造写操作句柄 / Construct a write handle from a write port pointer.
  explicit constexpr UARTWriteOp(WritePort* port = nullptr) noexcept : port_(port) {}

  /// 获取底层写端口指针 / Return the underlying write port pointer.
  [[nodiscard]] WritePort* Port() const noexcept { return port_; }
  /// 转发访问写端口成员 / Forward member access to the underlying write port.
  [[nodiscard]] WritePort* operator->() const noexcept { return port_; }

  /**
   * @brief 在同步写前处理不可写与零长度快路径 / Handle non-writable and zero-size fast
   * paths.
   * @param data 待发送数据 / Payload slice.
   * @param out_result 命中快路径时的返回值 / Result when handled inline.
   * @return 命中快路径返回 true，否则返回 false / True if handled inline, else false.
   */
  [[nodiscard]] bool TryFastSync(ConstRawData data, ErrorCode& out_result) const
  {
    if (port_ == nullptr || !port_->Writable())
    {
      out_result = ErrorCode::NOT_SUPPORT;
      return true;
    }
    if (data.size_ == 0U)
    {
      out_result = (*port_)(data, {}, false);
      return true;
    }
    return false;
  }

  /**
   * @brief 提交异步写请求 / Submit an asynchronous write request.
   * @param data 待复制的数据源与字节数 / Source payload and byte count.
   * @param done 完成回调 / Completion callback.
   * @param in_isr 当前是否位于中断 / Whether called from an ISR.
   * @return 入队准入结果 / Admission result.
   */
  ErrorCode operator()(ConstRawData data, Callback<ErrorCode> done = {},
                       bool in_isr = false) const
  {
    return port_ != nullptr ? (*port_)(data, done, in_isr) : ErrorCode::NOT_SUPPORT;
  }

 private:
  WritePort* port_ = nullptr;  ///< 绑定的写端口 / Bound write port.
};

/// 无限等待零尺寸策略 / Zero-size infinite wait policy.
struct InfiniteWait
{
};

/**
 * @brief 有限超时策略（4 字节）/ Finite timeout policy (4 bytes).
 *
 * 负数与 >= UINT32_MAX 在提交前返回 ARG_ERR。
 * Negative values and >= UINT32_MAX return ARG_ERR before submit.
 */
struct FiniteWait
{
  uint32_t ms =
      UINT32_MAX;  ///< 毫秒超时，UINT32_MAX 表示非法 / Timeout ms; UINT32_MAX invalid.

  /// 由 chrono 毫秒值构造超时策略 / Construct a timeout policy from milliseconds.
  explicit constexpr FiniteWait(std::chrono::milliseconds d) noexcept
      : ms((d.count() < 0 || d.count() >= static_cast<int64_t>(UINT32_MAX))
               ? UINT32_MAX
               : static_cast<uint32_t>(d.count()))
  {
  }

  /// 检查超时值是否有效（0ms 合法）/ True if timeout is valid (0ms is valid).
  [[nodiscard]] constexpr bool Valid() const noexcept { return ms != UINT32_MAX; }
};

static_assert(FiniteWait{std::chrono::milliseconds{0}}.Valid() &&
              FiniteWait{std::chrono::milliseconds{0}}.ms == 0U);
static_assert(FiniteWait{std::chrono::milliseconds{20}}.ms == 20U);
static_assert(!FiniteWait{std::chrono::milliseconds{-1}}.Valid());
static_assert(!FiniteWait{std::chrono::milliseconds{UINT32_MAX}}.Valid());

/**
 * @brief 非模板等待/完成/取消状态机基类（全库只编译一份）
 *        / Non-template sync handshake core base (compiled once globally).
 */
class SyncCoreBase
{
 public:
  SyncCoreBase() = default;
  SyncCoreBase(const SyncCoreBase&) = delete;
  SyncCoreBase& operator=(const SyncCoreBase&) = delete;
  SyncCoreBase(SyncCoreBase&&) = delete;
  SyncCoreBase& operator=(SyncCoreBase&&) = delete;

  /// 在提交前复位交接阶段并记录有限超时起点 / Reset phase and capture timeout origin.
  [[nodiscard]] uint32_t BeginSubmit(uint32_t timeout_ms) noexcept;

  /**
   * @brief 等待请求完成并在超时后按代次取消 / Wait for completion and cancel on timeout.
   * @param req 提交返回的回执或取消句柄 / Receipt or cancel handle from submission.
   * @param timeout_ms 毫秒超时；`UINT32_MAX` 表示无限等待。
   *        Timeout in milliseconds; `UINT32_MAX` means wait indefinitely.
   * @param begin_ms `BeginSubmit()` 返回的起始毫秒时间戳 / Start timestamp from
   * `BeginSubmit()`.
   * @return 最终错误码 / Final completion or submission error code.
   */
  [[nodiscard]] ErrorCode FinishSubmit(AsyncRequest req, uint32_t timeout_ms,
                                       uint32_t begin_ms) noexcept;

  /// 记录完成结果并唤醒等待方 / Record completion result and wake the waiter if parked.
  void NotifyComplete(bool in_isr, ErrorCode result) noexcept;

 private:
  /// 同步交接阶段 / Sync handshake phase.
  enum class Phase : uint32_t
  {
    SUBMITTING = 0U,  ///< 正在提交 / Submitting.
    WAITING = 1U,     ///< 调用方正在等待信号量 / Caller parked on semaphore.
    COMPLETED = 2U,   ///< 完成通知已到达 / Completion arrived.
  };

  Semaphore sem_{0};  ///< 等待信号量 / Wait semaphore.
  std::atomic<uint32_t> phase_{
      static_cast<uint32_t>(Phase::SUBMITTING)};  ///< 交接阶段 / Handshake phase.
  ErrorCode result_ = ErrorCode::OK;  ///< 完成结果 / Recorded completion result.
};

/// 通用无附加返回值同步核心（指针句柄信号量平台 ARM32 16 字节；ThreadX 等内嵌控制块平台随
/// Semaphore 增大）/ Generic sync core (16 B on ARM32 with pointer-sized Semaphore;
/// larger when Semaphore embeds an RTOS control block such as ThreadX).
class SyncCore final : public SyncCoreBase, private CallbackBlockHeader<ErrorCode>
{
 public:
  SyncCore() noexcept;

  /// 获取完成回调 / Return the bound completion callback.
  [[nodiscard]] Callback<ErrorCode> Done() noexcept
  {
    return CallbackAccess::FromHeader(
        static_cast<CallbackBlockHeader<ErrorCode>&>(*this));
  }

 private:
  static void CompleteThunk(void* raw_block, bool in_isr, ErrorCode result) noexcept;
};

/**
 * @brief FIFO 有序写超时脱离核心 / FIFO ordered detach-on-timeout core.
 *
 * 指针句柄信号量平台 ARM32 占 16 字节（ThreadX 等内嵌控制块平台随 Semaphore 增大），全库
 * 只编译一份。
 * 16 bytes on ARM32 with pointer-sized Semaphore (larger when Semaphore embeds an RTOS
 * control block such as ThreadX), compiled once globally.
 *
 * `state_` 高 31 位（bits 1..31）为 `pending_count`，表示已提交尚未完成的在飞写数量；
 * bit 0 为 `waiting_bit`，表示调用方正在等待最后一次提交的完成结果。
 * Bits 1..31 of `state_` hold `pending_count` (submitted but unfinished writes), and
 * bit 0 holds `waiting_bit` (caller parked waiting for the latest completion).
 *
 * @pre 完成回调须由单完成消费者（如 FIFO WritePort）串行触发，且调用方串行提交。
 *      Requires serialized single-consumer completions and serial caller submits.
 */
class SyncOrderedCore final : private CallbackBlockHeader<ErrorCode>
{
 public:
  SyncOrderedCore() noexcept;
  SyncOrderedCore(const SyncOrderedCore&) = delete;
  SyncOrderedCore& operator=(const SyncOrderedCore&) = delete;
  SyncOrderedCore(SyncOrderedCore&&) = delete;
  SyncOrderedCore& operator=(SyncOrderedCore&&) = delete;

  /// 获取完成回调 / Return the bound completion callback.
  [[nodiscard]] Callback<ErrorCode> Done() noexcept
  {
    return CallbackAccess::FromHeader(
        static_cast<CallbackBlockHeader<ErrorCode>&>(*this));
  }
  /// 提交前检查在飞上限、递增计数并记录有限超时起点；达上限时返回 false
  /// Check pending limit, bump count, and capture timeout origin; false when saturated.
  [[nodiscard]] bool TryPrepareSubmit(uint32_t timeout_ms,
                                      uint32_t& out_begin_ms) noexcept;
  /// 提交被拒时回滚在飞计数 / Roll back pending count when submission is rejected.
  void RollbackSubmit() noexcept;

  /**
   * @brief 根据准入结果等待或超时脱离 / Wait for completion or detach cleanly on timeout.
   * @param admission 异步写提交返回的准入结果 / Admission result from write submit.
   * @param timeout_ms 毫秒超时；`UINT32_MAX` 表示无限等待。
   *        Timeout in milliseconds; `UINT32_MAX` means wait indefinitely.
   * @param begin_ms `PrepareSubmit()` 返回的起始毫秒时间戳 / Start timestamp from
   * `PrepareSubmit()`.
   * @return 准入错误、完成结果或 `ErrorCode::TIMEOUT`。
   *         Admission error, completion result, or `ErrorCode::TIMEOUT`.
   */
  [[nodiscard]] ErrorCode FinishSubmit(ErrorCode admission, uint32_t timeout_ms,
                                       uint32_t begin_ms) noexcept;

 private:
  static void CompleteThunk(void* raw_block, bool in_isr, ErrorCode result) noexcept;

  Semaphore sem_{0};                  ///< 等待信号量 / Wait semaphore.
  std::atomic<uint32_t> state_{0U};   ///< 在飞计数与等待位 / Pending count + waiting bit.
  ErrorCode result_ = ErrorCode::OK;  ///< 末次完成结果 / Latest completion result.
};

/// 提取操作对象声明的同步可选参数白名单，默认空 / Extract optional sync arg allowlist.
template <class Op>
struct SyncOptsOf
{
  using Type = OpInputs<>;  ///< 同步可选参数类型列表 / Optional sync argument type list.
};

/// 提取操作对象显式声明的同步可选参数 / Extract Op::SyncOpts when declared.
template <class Op>
  requires requires { typename Op::SyncOpts; }
struct SyncOptsOf<Op>
{
  using Type = typename Op::SyncOpts;  ///< 同步可选参数类型列表 / Optional sync arg list.
};

/// 校验传入可选参数为白名单的精确前缀 / Check passed optional args match allowlist
/// prefix.
template <class Allowed, class... Passed>
inline constexpr bool SYNC_OPTS_MATCH = false;

template <class... Allowed>
inline constexpr bool SYNC_OPTS_MATCH<OpInputs<Allowed...>> = true;

template <class FirstAllowed, class... RestAllowed, class FirstPassed,
          class... RestPassed>
inline constexpr bool
    SYNC_OPTS_MATCH<OpInputs<FirstAllowed, RestAllowed...>, FirstPassed, RestPassed...> =
        std::is_convertible_v<FirstPassed, FirstAllowed> &&
        SYNC_OPTS_MATCH<OpInputs<RestAllowed...>, RestPassed...>;

/// 剥离 Fixed 包装以还原底层操作类型 / Unwrap Fixed<Op> to recover the underlying op
/// type.
template <class T>
struct UnwrapOp
{
  using Type = T;  ///< 底层操作对象类型 / Underlying operation type.
};

/// 剥离 Fixed<T> 包装特化 / Specialization unwrapping Fixed<T>.
template <class T>
struct UnwrapOp<Fixed<T>>
{
  using Type = T;  ///< 底层操作对象类型 / Underlying operation type.
};

template <class Op, class Policy, class Args = typename Op::SyncArgs>
class SyncWrapper;

/**
 * @brief 薄模板同步适配器 / Thin sync wrapper adapter.
 *
 * 无限等待策略占 0 字节，有限超时占 +4 字节。
 * 0 bytes for InfiniteWait, +4 bytes for FiniteWait.
 *
 * @pre 对象须为常驻或生命周期覆盖所有在飞调用及超时后延迟到达的完成通知；仅限任务上下
 *      文串行调用，不可在中断或并发线程中使用。有序写返回 `TIMEOUT` 后已入队请求仍会
 *      继续完成并由本核心在后台排空。
 *      Must outlive all in-flight calls and any detached completion arriving after
 *      `TIMEOUT`. Call serially from task context only (never from ISR). After
 *      `TIMEOUT` on an ordered write, the admitted request completes detached and is
 *      drained by this core.
 */
template <class Op, class Policy, class... A>
class SyncWrapper<Op, Policy, OpInputs<A...>> final
{
  static constexpr bool HAS_CUSTOM_CORE = requires { typename Op::CustomSyncCore; };
  static constexpr bool IS_ORDERED = requires { requires Op::IS_ORDERED_WRITE; };

  // 惰性萃取核心与返回类型，避免 std::conditional_t 提前实例化不存在的嵌套类型。
  // Lazily resolve core/return types so absent nested types are never instantiated.
  template <class O, bool Custom, bool Ordered>
  struct Traits
  {
    using CoreType = SyncCore;
    using ReturnType = ErrorCode;
  };

  template <class O, bool Ordered>
  struct Traits<O, true, Ordered>
  {
    using CoreType = typename O::CustomSyncCore;
    using ReturnType = typename CoreType::ReturnType;
  };

  template <class O>
  struct Traits<O, false, true>
  {
    using CoreType = SyncOrderedCore;
    using ReturnType = ErrorCode;
  };

  using ActiveTraits = Traits<Op, HAS_CUSTOM_CORE, IS_ORDERED>;
  using CoreType = typename ActiveTraits::CoreType;
  using ReturnType = typename ActiveTraits::ReturnType;

 public:
  /// 构造同步适配器 / Construct a sync wrapper binding the operation and wait policy.
  SyncWrapper(Op op, Policy policy) noexcept(std::is_nothrow_move_constructible_v<Op>)
      : op_(std::move(op)), policy_(policy)
  {
  }

  SyncWrapper(const SyncWrapper&) = delete;
  SyncWrapper& operator=(const SyncWrapper&) = delete;
  SyncWrapper(SyncWrapper&&) = delete;
  SyncWrapper& operator=(SyncWrapper&&) = delete;

  /// 使用构造时的默认超时策略执行同步调用（仅任务上下文，拒绝传入 in_isr）
  /// Invoke synchronously using the default timeout (task-only; rejects in_isr).
  template <class... Opt>
    requires(SYNC_OPTS_MATCH<typename SyncOptsOf<Op>::Type, Opt...>)
  [[nodiscard]] ReturnType operator()(A... a, Opt... opt)
  {
    if constexpr (std::is_same_v<Policy, InfiniteWait>)
    {
      return Invoke(UINT32_MAX, a..., opt...);
    }
    else
    {
      if (!policy_.Valid())
      {
        return InvalidTimeoutResult();
      }
      return Invoke(policy_.ms, a..., opt...);
    }
  }

  /// 仅针对本次调用覆盖超时预算（不修改默认策略，仅任务上下文）
  /// Override timeout for this single call only (task-only; rejects in_isr).
  template <class... Opt>
    requires(SYNC_OPTS_MATCH<typename SyncOptsOf<Op>::Type, Opt...>)
  [[nodiscard]] ReturnType WithTimeout(std::chrono::milliseconds ms, A... a, Opt... opt)
  {
    const FiniteWait override_policy{ms};
    if (!override_policy.Valid())
    {
      return InvalidTimeoutResult();
    }
    return Invoke(override_policy.ms, a..., opt...);
  }

 private:
  /// 返回非法超时对应的错误值 / Return the error value for an invalid timeout budget.
  [[nodiscard]] static ReturnType InvalidTimeoutResult() noexcept
  {
    if constexpr (HAS_CUSTOM_CORE)
    {
      return CoreType::InvalidTimeoutResult();
    }
    else
    {
      return ErrorCode::ARG_ERR;
    }
  }

  /// 按选定核心提交并等待结果 / Submit through the selected core and wait for completion.
  template <class... Opt>
  [[nodiscard]] ReturnType Invoke(uint32_t timeout_ms, A... a, Opt... opt)
  {
    if constexpr (HAS_CUSTOM_CORE)
    {
      const uint32_t begin_ms = core_.BeginSubmit(timeout_ms);
      const AsyncRequest req = op_(a..., core_.Done(), opt...);
      return core_.FinishCustomSubmit(req, timeout_ms, begin_ms);
    }
    else if constexpr (IS_ORDERED)
    {
      if constexpr (requires(ErrorCode& ec) { op_.TryFastSync(a..., ec); })
      {
        ErrorCode fast_ec = ErrorCode::OK;
        if (op_.TryFastSync(a..., fast_ec))
        {
          return fast_ec;
        }
      }
      uint32_t begin_ms = 0U;
      if (!core_.TryPrepareSubmit(timeout_ms, begin_ms))
      {
        return ErrorCode::FULL;
      }
      const ErrorCode admission = op_(a..., core_.Done(), opt...);
      return core_.FinishSubmit(admission, timeout_ms, begin_ms);
    }
    else
    {
      const uint32_t begin_ms = core_.BeginSubmit(timeout_ms);
      const AsyncRequest req = op_(a..., core_.Done(), opt...);
      return core_.FinishSubmit(req, timeout_ms, begin_ms);
    }
  }

  Op op_;                                ///< 绑定的底层操作 / Bound async operation.
  [[no_unique_address]] Policy policy_;  ///< 默认等待策略 / Default wait policy.
  CoreType core_{};                      ///< 同步交接核心 / Sync handshake core.
};

/// 提取类成员对象指针指向的成员类型 / Extract member object type from member pointer.
template <class M>
struct MemberValueType;

/// 类成员对象指针特化 / Specialization for pointer-to-data-member.
template <class C, class T>
struct MemberValueType<T C::*>
{
  using Type = T;  ///< 成员对象值类型 / Data member value type.
};

}  // namespace Detail

/**
 * @brief 绑定异步操作为常驻同步对象 / Bind async op as persistent sync callable.
 *
 * 默认无限等待，策略开销 0 字节。
 * Defaults to infinite wait with 0-byte policy overhead.
 *
 * @pre 返回对象须保持常驻并覆盖在飞调用与超时后的延迟完成；仅在任务上下文串行调用，
 *      不可从中断调用。有序写返回 `TIMEOUT` 后完成回调会延迟脱离并由核心排空。
 *      Returned wrapper must outlive in-flight calls and detached completions after
 *      `TIMEOUT`. Call serially from task context only (never from ISR). Ordered
 *      writes complete detached after `TIMEOUT`.
 */
template <class Op>
  requires(!std::is_same_v<std::remove_cvref_t<Op>, ReadPort> &&
           !std::is_same_v<std::remove_cvref_t<Op>, WritePort> &&
           requires { typename std::remove_cvref_t<Op>::SyncArgs; })
[[nodiscard]] auto MakeSync(Op op)
{
  using Unwrapped = typename Detail::UnwrapOp<std::remove_cvref_t<Op>>::Type;
  return Detail::SyncWrapper<Unwrapped, Detail::InfiniteWait>(
      static_cast<Unwrapped>(std::move(op)), Detail::InfiniteWait{});
}

/**
 * @brief 绑定异步操作与默认超时 / Bind async op with a default timeout.
 *
 * 仅接受 chrono duration，拒绝裸整数。
 * Accepts chrono durations only; rejects raw integers.
 */
template <class Op>
  requires(!std::is_same_v<std::remove_cvref_t<Op>, ReadPort> &&
           !std::is_same_v<std::remove_cvref_t<Op>, WritePort> &&
           requires { typename std::remove_cvref_t<Op>::SyncArgs; })
[[nodiscard]] auto MakeSync(Op op, std::chrono::milliseconds default_timeout)
{
  using Unwrapped = typename Detail::UnwrapOp<std::remove_cvref_t<Op>>::Type;
  return Detail::SyncWrapper<Unwrapped, Detail::FiniteWait>(
      static_cast<Unwrapped>(std::move(op)), Detail::FiniteWait{default_timeout});
}

/// 绑定 ReadPort（用于 Pipe::GetReadPort() 等场景）/ Bind ReadPort with infinite wait.
[[nodiscard]] inline auto MakeSync(ReadPort& port)
{
  return Detail::SyncWrapper<Detail::UARTReadOp, Detail::InfiniteWait>(
      Detail::UARTReadOp{&port}, Detail::InfiniteWait{});
}

/// 绑定 ReadPort 并设置默认超时 / Bind ReadPort with a default timeout.
[[nodiscard]] inline auto MakeSync(ReadPort& port,
                                   std::chrono::milliseconds default_timeout)
{
  return Detail::SyncWrapper<Detail::UARTReadOp, Detail::FiniteWait>(
      Detail::UARTReadOp{&port}, Detail::FiniteWait{default_timeout});
}

/// 绑定 WritePort（用于 Pipe::GetWritePort() 等场景）/ Bind WritePort with infinite wait.
[[nodiscard]] inline auto MakeSync(WritePort& port)
{
  return Detail::SyncWrapper<Detail::UARTWriteOp, Detail::InfiniteWait>(
      Detail::UARTWriteOp{&port}, Detail::InfiniteWait{});
}

/// 绑定 WritePort 并设置默认超时 / Bind WritePort with a default timeout.
[[nodiscard]] inline auto MakeSync(WritePort& port,
                                   std::chrono::milliseconds default_timeout)
{
  return Detail::SyncWrapper<Detail::UARTWriteOp, Detail::FiniteWait>(
      Detail::UARTWriteOp{&port}, Detail::FiniteWait{default_timeout});
}

/**
 * @brief 按异步操作或端口类型推导无限等待的常驻同步包装类型
 *        / Deduce infinite-wait persistent sync wrapper type from op or port type.
 */
template <class OpOrPort>
using SyncOf = decltype(MakeSync(std::declval<std::remove_cvref_t<OpOrPort>&>()));

/**
 * @brief 按异步操作或端口类型推导带默认超时的常驻同步包装类型
 *        / Deduce default-timeout persistent sync wrapper type from op or port type.
 */
template <class OpOrPort>
using SyncTimedOf = decltype(MakeSync(std::declval<std::remove_cvref_t<OpOrPort>&>(),
                                      std::chrono::milliseconds{0}));

/**
 * @brief 按类成员指针（如 `&SPIDevice::ReadAndWrite`）推导无限等待同步包装类型
 *        / Deduce infinite-wait sync wrapper type from member pointer (e.g.
 *        `&SPIDevice::ReadAndWrite`).
 */
template <auto MemberPtr>
  requires(std::is_member_object_pointer_v<decltype(MemberPtr)>)
using Sync = SyncOf<typename Detail::MemberValueType<decltype(MemberPtr)>::Type>;

/**
 * @brief 按类成员指针（如 `&I2CDevice::MemRead`）推导带默认超时的同步包装类型
 *        / Deduce default-timeout sync wrapper type from member pointer (e.g.
 *        `&I2CDevice::MemRead`).
 */
template <auto MemberPtr>
  requires(std::is_member_object_pointer_v<decltype(MemberPtr)>)
using SyncTimed =
    SyncTimedOf<typename Detail::MemberValueType<decltype(MemberPtr)>::Type>;

}  // namespace LibXR
