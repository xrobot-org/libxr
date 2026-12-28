#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "async_request.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "lockfree_list.hpp"
#include "make_sync.hpp"
#include "serialized_service.hpp"

namespace LibXR
{
class Bus;
class BusDevice;
class BusLockGuard;
namespace Detail
{
struct BusNode;
class SyncLockCore;
}  // namespace Detail

/**
 * @brief 总线独占权限，可跨回调传递 / Bus ownership permission, transferable between
 * callbacks.
 * @note 权限由 Bus 保存；仅在本次持锁期间有效，Unlock 后不得再使用旧指针。
 *       持有者须串行调用权限及手动片选操作。Bus owns this permission; a BusLock* is
 *       valid only for its active lock acquisition and must not be reused after Unlock.
 *       The holder serializes its permission and manual-select operations, and must
 *       complete any raw bus transfers before Unlock or Migrate.
 */
class BusLock
{
 public:
  BusLock(const BusLock&) = delete;
  BusLock& operator=(const BusLock&) = delete;
  /** @brief 释放权限，已接纳的持锁事务完成后交接 / Release after any admitted locked
   * transfer. */
  void Unlock(bool in_isr = false);
  /**
   * @brief 显式迁移到同总线空闲设备 / Explicitly migrate to an idle device on this bus.
   * @return 目标或当前传输忙则 BUSY，跨总线或无权限则 ARG_ERR /
   *         BUSY for occupied target/current transfer; ARG_ERR for invalid ownership.
   */
  ErrorCode Migrate(const BusDevice& target);

 private:
  friend class Bus;
  explicit BusLock(Bus& bus) : bus_(bus) {}
  Bus& bus_;
};

/**
 * @brief 同步锁的 RAII 包装 / RAII wrapper for a synchronously acquired bus lock.
 * @note 以 Error() == ErrorCode::OK 判断成功。析构只释放自己仍持有的权限。
 *       Test Error() == ErrorCode::OK. Destruction releases a still-owned permission.
 */
class BusLockGuard
{
 public:
  BusLockGuard(const BusLockGuard&) = delete;
  BusLockGuard& operator=(const BusLockGuard&) = delete;
  /** @brief 转移锁所有权 / Transfer lock ownership. */
  BusLockGuard(BusLockGuard&& other) noexcept
      : lock_(std::exchange(other.lock_, nullptr)), error_(other.error_)
  {
  }
  BusLockGuard& operator=(BusLockGuard&&) = delete;
  ~BusLockGuard() { Unlock(); }
  /** @brief 返回加锁结果错误码 / Return acquisition result error code. */
  ErrorCode Error() const { return error_; }
  /** @brief 借用权限；失败时为空 / Borrow permission; null on acquisition failure. */
  BusLock* GetLock() const { return lock_; }
  /** @brief 提前释放；之后析构不再释放 / Release early; disarm destruction. */
  void Unlock()
  {
    if (auto* lock = std::exchange(lock_, nullptr))
    {
      lock->Unlock();
    }
  }

 private:
  friend class Detail::SyncLockCore;
  BusLockGuard(BusLock* lock, ErrorCode error) : lock_(lock), error_(error) {}
  BusLock* lock_ = nullptr;
  ErrorCode error_ = ErrorCode::OK;
};

namespace Detail
{
/** @brief 挂在设备节点上的纯异步单槽请求 / Async-only single-slot request on a node. */
struct BusRequest
{
  /** @brief 请求种类 / Request kind. */
  enum class Kind : uint8_t
  {
    TRANSFER,  ///< 物理传输请求 / Physical transfer request.
    LOCK       ///< 异步锁获取请求 / Async lock acquisition request.
  };

  /** @brief 构造默认请求载荷 / Construct a default request payload. */
  BusRequest() : transfer_cb_() {}
  /** @brief 构造传输请求载荷 / Construct a transfer request payload. */
  explicit BusRequest(Callback<ErrorCode> cb) : kind_(Kind::TRANSFER), transfer_cb_(cb) {}
  /** @brief 构造加锁请求载荷 / Construct a lock request payload. */
  explicit BusRequest(Callback<ErrorCode, BusLock*> cb) : kind_(Kind::LOCK), lock_cb_(cb)
  {
  }
  /** @brief 复制请求载荷 / Copy a request payload. */
  BusRequest(const BusRequest&) = default;
  /** @brief 赋值请求载荷 / Assign a request payload. */
  BusRequest& operator=(const BusRequest&) = default;

  Kind kind_ = Kind::TRANSFER;  ///< 请求类型 / Request kind.
  union
  {
    Callback<ErrorCode> transfer_cb_;        ///< 传输完成回调 / Transfer callback.
    Callback<ErrorCode, BusLock*> lock_cb_;  ///< 授锁完成回调 / Lock-grant callback.
  };
};

static_assert(std::is_trivially_copy_constructible_v<Callback<ErrorCode>> &&
              std::is_trivially_copy_assignable_v<Callback<ErrorCode>> &&
              std::is_trivially_destructible_v<Callback<ErrorCode>> &&
              std::is_trivially_copy_constructible_v<Callback<ErrorCode, BusLock*>> &&
              std::is_trivially_copy_assignable_v<Callback<ErrorCode, BusLock*>> &&
              std::is_trivially_destructible_v<Callback<ErrorCode, BusLock*>>);

/**
 * @brief 总线调度中的永久设备节点 / Permanent device node in bus scheduling.
 *
 * `state_` 位布局（32 位原子）：bit 31 为 `PERMISSION` 正交权限位，bits 3..30 为
 * 28 位代次号（1..0x0FFFFFFF，回绕跳过 0），bits 0..2 为 `NodePhase`（IDLE/PREPARING/
 * PENDING/ACTIVE）。
 * `state_` bit layout (32-bit atomic): bit 31 is the orthogonal `PERMISSION` flag,
 * bits 3..30 hold the 28-bit generation counter (1..0x0FFFFFFF, wrapping past 0), and
 * bits 0..2 hold `NodePhase` (IDLE/PREPARING/PENDING/ACTIVE).
 */
struct BusNode : public LockFreeList::BaseNode
{
  /** @brief 启动物理事务回调类型 / Callback type to start a physical transfer. */
  using StartFun = ErrorCode (*)(BusNode&, Callback<ErrorCode>, bool);
  /** @brief 结束物理事务回调类型 / Callback type to finish a physical transfer. */
  using FinishFun = void (*)(BusNode&);
  /** @brief 释放独占锁收尾回调类型 / Callback type to release held state on unlock. */
  using ReleaseLockFun = void (*)(BusNode&);

  /** @brief 构造永久总线节点 / Construct a permanent bus node. */
  BusNode(Bus& bus, StartFun start, FinishFun finish = nullptr,
          ReleaseLockFun release_lock = nullptr)
      : bus_(bus), start_(start), finish_(finish), release_lock_(release_lock)
  {
  }

  Bus& bus_;                         ///< 所属物理总线 / Owning physical bus.
  std::atomic<uint32_t> state_{0U};  ///< 节点调度状态 / Node scheduling state.
  BusRequest request_;               ///< 单槽请求载荷 / Single-slot request payload.
  StartFun start_ = nullptr;         ///< 协议启动函数指针 / Protocol start function.
  FinishFun finish_ = nullptr;       ///< 协议收尾函数指针 / Protocol finish function.
  ReleaseLockFun release_lock_ =
      nullptr;                ///< 解锁收尾函数指针 / Unlock release function.
  bool manual_hold_ = false;  ///< 手动片选保持标志 / Manual hold active flag.
};

/** @brief BusLock 专用同步核心 / Dedicated synchronous handshake core for BusLock. */
class SyncLockCore final : public SyncCoreBase,
                           private CallbackBlockHeader<ErrorCode, BusLock*>
{
 public:
  /** @brief 同步调用返回值类型 / Return type of synchronous lock calls. */
  using ReturnType = BusLockGuard;
  /** @brief 返回无效超时预算对应的失败守卫 / Return guard for invalid timeout budget. */
  [[nodiscard]] static BusLockGuard InvalidTimeoutResult() noexcept;

  /** @brief 构造 BusLock 同步核心 / Construct a BusLock sync core. */
  SyncLockCore() noexcept;
  /** @brief 重置状态并记录提交起始时间 / Reset state and record submit start time. */
  [[nodiscard]] uint32_t BeginSubmit(uint32_t timeout_ms) noexcept;
  /** @brief 获取授锁完成回调 / Return the bound lock completion callback. */
  [[nodiscard]] Callback<ErrorCode, BusLock*> Done() noexcept
  {
    return CallbackAccess::FromHeader(
        static_cast<CallbackBlockHeader<ErrorCode, BusLock*>&>(*this));
  }
  /** @brief 等待并封装加锁结果守卫 / Wait and wrap the acquisition result in a guard. */
  [[nodiscard]] BusLockGuard FinishCustomSubmit(AsyncRequest req, uint32_t timeout_ms,
                                                uint32_t begin_ms) noexcept;

 private:
  static void CompleteThunk(void* raw_block, bool in_isr, ErrorCode result,
                            BusLock* lock) noexcept;
  BusLock* lock_ = nullptr;
};

/** @brief 设备锁异步操作句柄 / Async exclusive-lock operation handle. */
struct BusLockOp
{
  using CustomSyncCore = Detail::SyncLockCore;  ///< 自定义同步锁核心 / Custom sync core.
  using SyncArgs = OpInputs<>;  ///< 同步调用必选参数列表 / Required sync arg list.

  /** @brief 绑定节点构造锁操作句柄 / Construct lock handle bound to a bus node. */
  explicit constexpr BusLockOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 异步申请独占锁 / Request exclusive lock asynchronously. */
  AsyncRequest operator()(Callback<ErrorCode, BusLock*> callback,
                          bool in_isr = false) const noexcept;

 private:
  friend class LibXR::BusDevice;
  Detail::BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};
}  // namespace Detail

/**
 * @brief 永久设备链表的串行事务调度 / Serial transaction scheduling over permanent
 * devices.
 * @note 初始化注册，运行期不分配请求、不注销。每设备一槽，不同设备可并发提交。
 *       提交接口在写入 `PENDING` 状态后才返回 `AsyncRequest`，消除准备期取消竞态。
 *       Register at initialization; no request allocations or unregister. Each device
 *       has one slot. Distinct devices may submit concurrently. Submissions publish
 *       `PENDING` before returning `AsyncRequest`, eliminating preparing-window cancel
 *       races. Keep the bus and its backends alive until all calls and callbacks end.
 * @note 正常事务完成回调与异步授锁回调（`BusDevice::Lock(cb, ...)`）都在
 *       `Bus::Service()` 的串行执行上下文中运行；回调内可提交非阻塞操作，但绝不可对同一
 *       `Bus` 发起同步等待（`MakeSync` 包装调用等），否则同一上下文无法推进自身
 *       `Service()`，将触发自死锁或一直等到 `TIMEOUT`。`AsyncRequest::Cancel()` /
 *       `CancelNodeByGen()` 成功撤回 `PENDING` 请求时，会直接在取消方上下文调用被取消
 *       请求的回调（带 `ABORTED` 或 `TIMEOUT`），可能与 `Bus::Service()` 并发执行。
 *       Normal transfer completions and lock-grant callbacks (`BusDevice::Lock(cb, ...)`)
 *       execute inside `Bus::Service()`'s serialized owner context; callbacks may submit
 *       non-blocking operations, but must NOT perform synchronous waits (e.g. via
 *       `MakeSync`) on the same `Bus` (the active owner cannot advance `Service()`,
 *       causing self-deadlock or waiting until `TIMEOUT`). When `AsyncRequest::Cancel()`
 *       / `CancelNodeByGen()` withdraws a `PENDING` request, it invokes the cancelled
 *       request's callback directly in the canceller's context (with `ABORTED` or
 *       `TIMEOUT`), which may run concurrently with `Bus::Service()`.
 */
class Bus
{
 public:
  Bus();
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
  virtual ~Bus() = default;

  /**
   * @brief 按 28 位代次号撤回仍处于 PENDING 的请求 / Withdraw a request matching
   *        target_gen while still PENDING.
   * @note 若代次不匹配或节点已处于 IDLE/PREPARING/ACTIVE，则为空操作。
   *       成功撤回时直接在取消方上下文调用被取消请求的回调，可能与 `Bus::Service()`
   *       并发。No-op when the generation mismatches or the node is
   *       IDLE/PREPARING/ACTIVE. On withdrawal, invokes the cancelled request's callback
   *       directly in the canceller's context, which may run concurrently with
   *       `Bus::Service()`.
   */
  static void CancelNodeByGen(Detail::BusNode& node, uint32_t target_gen,
                              CancelReason reason, bool in_isr) noexcept;

 protected:
  /** @brief 初始化期追加永久节点 / Append a permanent node during initialization. */
  void Register(Detail::BusNode& node);

 private:
  friend class AsyncRequest;
  friend class BusDevice;
  friend class BusLock;
  friend struct Detail::BusLockOp;

  enum class NodePhase : uint32_t
  {
    IDLE = 0U,
    PREPARING = 1U,
    PENDING = 2U,
    ACTIVE = 3U,
  };

  static constexpr uint32_t PERMISSION_BIT = 1U << 31U;
  static constexpr uint32_t GEN_SHIFT = 3U;
  static constexpr uint32_t GEN_MASK = 0x0FFFFFFFU;
  static constexpr uint32_t PHASE_MASK = 0x7U;

  static constexpr NodePhase GetPhase(uint32_t state) noexcept
  {
    return static_cast<NodePhase>(state & PHASE_MASK);
  }
  static constexpr uint32_t GetGen(uint32_t state) noexcept
  {
    return (state >> GEN_SHIFT) & GEN_MASK;
  }
  static constexpr bool HasPermission(uint32_t state) noexcept
  {
    return (state & PERMISSION_BIT) != 0U;
  }
  static constexpr uint32_t MakeState(uint32_t gen, NodePhase phase,
                                      bool permission) noexcept
  {
    return (permission ? PERMISSION_BIT : 0U) | ((gen & GEN_MASK) << GEN_SHIFT) |
           static_cast<uint32_t>(phase);
  }
  static constexpr uint32_t NextGen(uint32_t gen) noexcept
  {
    const uint32_t next = (gen + 1U) & GEN_MASK;
    return next == 0U ? 1U : next;
  }

  enum class LockState : uint32_t
  {
    FREE,
    HELD,
    RELEASING
  };

  template <typename Prepare>
  AsyncRequest Submit(Detail::BusNode& node, Callback<ErrorCode> callback,
                      BusLock* permission, bool in_isr, Prepare&& prepare)
  {
    if (permission != nullptr && !Owns(node, permission))
    {
      return AsyncRequest(ErrorCode::ARG_ERR);
    }
    uint32_t gen = 0U;
    if (!Claim(node, gen))
    {
      return AsyncRequest(ErrorCode::BUSY);
    }
    node.request_ = Detail::BusRequest(callback);
    prepare();
    const uint32_t ticket = MakeState(gen, NodePhase::PENDING, permission != nullptr);
    node.state_.store(ticket, std::memory_order_release);
    Kick(in_isr);
    return AsyncRequest(&node, AsyncRequest::Kind::EXTERNAL, gen);
  }

  static void CancelNodeThunk(void* target, uint32_t gen, CancelReason reason,
                              bool in_isr) noexcept;
  bool Claim(Detail::BusNode& node, uint32_t& out_gen);
  bool Owns(const Detail::BusNode& node, const BusLock* lock) const;
  ErrorCode CheckOwnedIdle(const Detail::BusNode& node, const BusLock* lock) const;
  AsyncRequest Acquire(Detail::BusNode& node, Callback<ErrorCode, BusLock*> callback,
                       bool in_isr);
  void Kick(bool in_isr);
  void Service(bool in_isr);
  void Complete(Detail::BusNode& node, ErrorCode result, bool in_isr);
  static void BackendComplete(bool in_isr, Bus* bus, ErrorCode result);

  LockFreeList nodes_;
  Detail::BusNode* cursor_ = nullptr;
  std::atomic<Detail::BusNode*> active_{nullptr};
  std::atomic<Detail::BusNode*> anchor_{nullptr};
  std::atomic<LockState> lock_state_{LockState::FREE};
  BusLock lock_{*this};
  SerializedService service_;
  Callback<ErrorCode> completion_;
  ErrorCode completion_result_ = ErrorCode::OK;
  std::atomic<uint32_t> completion_ready_{0U};
};

/**
 * @brief 注册节点的轻量句柄 / Lightweight handle to a registered node.
 * @note 复制句柄仍共享同一个请求槽。无注销；句柄不拥有 Bus 生命周期。
 *       `Lock` 正常授锁回调在 `Bus::Service()` 串行上下文运行，不可在回调内对同一
 *       `Bus` 发起同步等待；经 `AsyncRequest::Cancel()` / `CancelNodeByGen()` 撤回时，
 *       取消回调直接在取消方上下文运行，可能与 `Bus::Service()` 并发。
 *       Copies share one request slot. No unregister; handles do not own the bus.
 *       Normal `Lock` grant callbacks run in `Bus::Service()`'s serialized context and
 *       must NOT perform synchronous waits on the same `Bus`; when withdrawn via
 *       `AsyncRequest::Cancel()` / `CancelNodeByGen()`, the cancel callback runs
 *       directly in the canceller's context and may run concurrently with
 *       `Bus::Service()`.
 */
class BusDevice
{
 public:
  /** @brief 异步申请独占锁成员 / Async exclusive lock member. */
  Fixed<Detail::BusLockOp> Lock;

  /** @brief 通过注册节点构造设备句柄 / Construct a device handle from its node. */
  explicit BusDevice(Detail::BusNode& node) : Lock(Detail::BusLockOp{&node}) {}
  /** @brief 复制设备句柄 / Copy device handle. */
  BusDevice(const BusDevice&) = default;
  BusDevice& operator=(const BusDevice&) = delete;

 protected:
  friend class BusLock;

  /** @brief 获取底层节点指针 / Access underlying bus node pointer. */
  Detail::BusNode* GetNode() const noexcept { return Lock.node_; }

  /** @brief 向共享总线提交事务请求 / Submit a transaction request to the shared bus. */
  template <typename Prepare>
  AsyncRequest Submit(Callback<ErrorCode> callback, BusLock* lock, bool in_isr,
                      Prepare&& prepare) const
  {
    return Lock.node_->bus_.Submit(*Lock.node_, callback, lock, in_isr,
                                   std::forward<Prepare>(prepare));
  }

  /** @brief 通过指定节点向所属总线提交事务 / Submit a transaction for a given node. */
  template <typename Prepare>
  static AsyncRequest SubmitNode(Detail::BusNode& node, Callback<ErrorCode> callback,
                                 BusLock* lock, bool in_isr, Prepare&& prepare)
  {
    return node.bus_.Submit(node, callback, lock, in_isr, std::forward<Prepare>(prepare));
  }

  /** @brief 校验调用者持锁且当前节点/总线空闲 / Verify lock ownership and idle state. */
  ErrorCode CheckOwnedIdle(const BusLock* lock) const
  {
    return Lock.node_->bus_.CheckOwnedIdle(*Lock.node_, lock);
  }
};

}  // namespace LibXR
