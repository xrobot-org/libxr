#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "lockfree_list.hpp"
#include "operation.hpp"
#include "serialized_service.hpp"
#include "timebase.hpp"

namespace LibXR
{
class Bus;
class BusDevice;
class BusLockGuard;
namespace Detail
{
struct BusNode;
}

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
  /** @brief 释放权限，活动事务完成后交接 / Release after any managed active transfer. */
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
  friend class BusDevice;
  BusLockGuard(BusLock* lock, ErrorCode error) : lock_(lock), error_(error) {}
  BusLock* lock_;
  ErrorCode error_;
};

namespace Detail
{
// BLOCK result belongs to the waiting call, not the reusable node. The address also
// identifies that exact pending request: cancellation cannot cancel a newer request.
/** @brief 阻塞等待节点 / Blocking wait state bound to one caller call. */
struct BusWait
{
  Semaphore* sem_;                    ///< 完成通知信号量 / Completion semaphore.
  ErrorCode result_ = ErrorCode::OK;  ///< 事务结果 / Transfer result.
};

/** @brief 挂在设备节点上的单槽请求 / Single-slot request queued on a bus node. */
struct BusRequest
{
  /** @brief 请求种类 / Request kind. */
  enum class Kind : uint8_t
  {
    TRANSFER,  ///< 物理传输请求 / Physical transfer request.
    LOCK       ///< 异步锁获取请求 / Async lock acquisition request.
  };
  /** @brief 构造默认请求载荷 / Construct a default request payload. */
  BusRequest() : op_() {}
  /** @brief 构造传输请求载荷 / Construct a transfer request payload. */
  explicit BusRequest(const Operation<ErrorCode>& op, BusWait* waiter = nullptr)
      : kind_(Kind::TRANSFER), op_(op), waiter_(waiter)
  {
  }
  /** @brief 构造加锁请求载荷 / Construct a lock request payload. */
  explicit BusRequest(const Callback<BusLock&>& lock_callback, BusWait* waiter = nullptr)
      : kind_(Kind::LOCK), lock_callback_(lock_callback), waiter_(waiter)
  {
  }
  /** @brief 复制请求载荷 / Copy a request payload. */
  BusRequest(const BusRequest&) = default;
  /** @brief 赋值请求载荷 / Assign a request payload. */
  BusRequest& operator=(const BusRequest&) = default;
  Kind kind_ = Kind::TRANSFER;  ///< 请求类型 / Request kind.
  union
  {
    Operation<ErrorCode> op_;           ///< 外部完成操作 / Caller completion operation.
    Callback<BusLock&> lock_callback_;  ///< 异步授锁回调 / Async lock-grant callback.
  };
  BusWait* waiter_ = nullptr;  ///< 阻塞等待状态指针 / Blocking wait pointer.
};

static_assert(alignof(BusWait) >= 4 && alignof(BusRequest) >= 4);
static_assert(std::is_trivially_copy_constructible_v<Operation<ErrorCode>> &&
              std::is_trivially_copy_assignable_v<Operation<ErrorCode>> &&
              std::is_trivially_destructible_v<Operation<ErrorCode>> &&
              std::is_trivially_copy_constructible_v<Callback<BusLock&>> &&
              std::is_trivially_copy_assignable_v<Callback<BusLock&>> &&
              std::is_trivially_destructible_v<Callback<BusLock&>>);

// Permanent registration and one request slot; protocol nodes append their metadata.
/** @brief 总线调度中的永久设备节点 / Permanent device node in bus scheduling. */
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
  Bus& bus_;                          ///< 所属物理总线 / Owning physical bus.
  std::atomic<uintptr_t> state_{0U};  ///< 节点调度状态 / Node scheduling state.
  BusRequest request_;                ///< 单槽请求载荷 / Single-slot request payload.
  // Synchronous Lock reuses one permanent waiter per registered node. Some embedded
  // FreeRTOS deployments use heap_1, where deleting a dynamically-created semaphore is
  // invalid; registration-time construction also keeps runtime admission allocation-free.
  Semaphore lock_wait_sem_{0U};  ///< 同步加锁等待信号量 / Sync-lock wait semaphore.
  StartFun start_;               ///< 协议启动函数指针 / Protocol start function.
  FinishFun finish_;             ///< 协议收尾函数指针 / Protocol finish function.
  ReleaseLockFun release_lock_;  ///< 解锁收尾函数指针 / Unlock release function.
  bool manual_hold_ = false;     ///< 手动片选保持标志 / Manual hold active flag.
};
}  // namespace Detail

/**
 * @brief 永久设备链表的串行事务调度 / Serial transaction scheduling over permanent
 * devices.
 * @note 初始化注册，运行期不分配请求、不注销。每设备一槽，不同设备可并发提交。
 *       Register at initialization; no request allocations or unregister. Each device
 *       has one slot. Distinct devices may submit concurrently. Keep the bus and its
 *       backends alive until all calls and callbacks have ended.
 * @note 异步授锁回调（`BusDevice::Lock(cb, ...)`）和事务完成回调都在 `Bus::Service()`
 *       的串行执行上下文中运行；回调内可提交非 `BLOCK` 操作，但绝不可对同一 `Bus` 发起
 *       `BLOCK` 事务或 `BusDevice::Lock(timeout)`（同一上下文无法推进自身 `Service()`，
 *       将触发自死锁或一直等到 `TIMEOUT`）。
 *       Async lock callbacks (`BusDevice::Lock(cb, ...)`) and transfer completion
 *       callbacks execute inside `Bus::Service()`'s serialized owner context; callbacks
 *       may submit non-`BLOCK` operations, but must NOT issue `BLOCK` transfers or
 *       `BusDevice::Lock(timeout)` on the same `Bus` (the active owner cannot advance
 *       `Service()`, causing self-deadlock or waiting until `TIMEOUT`).
 */
class Bus
{
 public:
  Bus();
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
  virtual ~Bus() = default;

 protected:
  /** @brief 初始化期追加永久节点 / Append a permanent node during initialization. */
  void Register(Detail::BusNode& node);

 private:
  friend class BusDevice;
  friend class BusLock;
  // Pending tickets are aligned request addresses, with permission in bit zero.
  // Eligibility and request identity must be claimed by the same atomic operation.
  static constexpr uintptr_t PREPARING = 2U;
  static constexpr uintptr_t ACTIVE = 3U;
  static constexpr uintptr_t PERMISSION = 1U;
  enum class LockState : uint32_t
  {
    FREE,
    HELD,
    RELEASING
  };

  template <typename Prepare>
  ErrorCode Submit(Detail::BusNode& node, Operation<ErrorCode>& op, BusLock* permission,
                   bool in_isr, Prepare&& prepare)
  {
    using OpType = Operation<ErrorCode>::OperationType;
    bool block = false;
    switch (op.type)
    {
      case OpType::BLOCK:
        if (in_isr || op.data.sem_info.sem == nullptr)
        {
          return ErrorCode::ARG_ERR;
        }
        block = true;
        break;
      case OpType::CALLBACK:
        if (op.data.callback == nullptr)
        {
          return ErrorCode::ARG_ERR;
        }
        break;
      case OpType::POLLING:
        if (op.data.status == nullptr)
        {
          return ErrorCode::ARG_ERR;
        }
        break;
      case OpType::NONE:
        break;
      default:
        return ErrorCode::ARG_ERR;
    }
    if (permission != nullptr && !Owns(node, permission))
    {
      return ErrorCode::ARG_ERR;
    }
    const auto begin = block ? Timebase::GetMilliseconds() : MillisecondTimestamp{};
    if (!Claim(node))
    {
      return ErrorCode::BUSY;
    }
    Detail::BusWait waiter{block ? op.data.sem_info.sem : nullptr};
    node.request_ = Detail::BusRequest(op, block ? &waiter : nullptr);
    prepare();
    op.MarkAsRunning();
    const uintptr_t ticket = (block ? reinterpret_cast<uintptr_t>(&waiter)
                                    : reinterpret_cast<uintptr_t>(&node.request_)) |
                             (permission ? PERMISSION : 0U);
    node.state_.store(ticket, std::memory_order_release);
    Kick(in_isr);
    return block ? Wait(node, waiter, op.data.sem_info.timeout, begin,
                        permission != nullptr)
                 : ErrorCode::OK;
  }

  bool Claim(Detail::BusNode& node);
  bool Owns(const Detail::BusNode& node, const BusLock* lock) const;
  ErrorCode CheckOwnedIdle(const Detail::BusNode& node, const BusLock* lock) const;
  ErrorCode Acquire(Detail::BusNode& node, Callback<BusLock&> callback,
                    Detail::BusWait* waiter, bool in_isr);
  ErrorCode Wait(Detail::BusNode& node, Detail::BusWait& waiter, uint32_t timeout,
                 MillisecondTimestamp begin, bool permitted = false);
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
 *       Copies share one request slot. No unregister; handles do not own the bus.
 */
class BusDevice
{
 public:
  /**
   * @brief 等待进入独占范围 / Wait to enter an exclusive scope.
   * @param timeout 仅等待授锁的毫秒上限 / Millisecond budget for acquisition only.
   * @note 仅任务上下文；同节点已占用立即 BUSY，不递归加锁。
   *       Task-only; an occupied node returns BUSY immediately. No nested locking.
   */
  BusLockGuard Lock(uint32_t timeout = UINT32_MAX);
  /**
   * @brief 通过回调进入独占范围 / Enter an exclusive scope via a callback.
   * @note 可在 ISR 提交，回调可能先于本函数返回。接纳后无超时；回调返回不解锁。
   *       `callback` 在 `Bus::Service()` 拥有者上下文中执行，因此回调内不可对同一 `Bus`
   *       发起 `BLOCK` 事务或 `Lock(timeout)`（否则自死锁或等到 `TIMEOUT`）。
   *       ISR submission and inline invocation are allowed. No timeout after admission;
   *       callback return does not unlock. Keep bound context alive until invocation.
   *       `callback` runs inside `Bus::Service()`'s owner context and must NOT issue
   *       `BLOCK` operations or `Lock(timeout)` on the same `Bus` (would self-deadlock
   *       or wait until `TIMEOUT`).
   */
  ErrorCode Lock(Callback<BusLock&> callback, bool in_isr = false);

 protected:
  friend class BusLock;
  /** @brief 通过注册节点构造设备句柄 / Construct a device handle from its node. */
  explicit BusDevice(Detail::BusNode& node) : node_(&node) {}
  /** @brief 向共享总线提交事务请求 / Submit a transaction request to the shared bus. */
  template <typename Prepare>
  ErrorCode Submit(Operation<ErrorCode>& op, BusLock* lock, bool in_isr,
                   Prepare&& prepare)
  {
    return node_->bus_.Submit(*node_, op, lock, in_isr, std::forward<Prepare>(prepare));
  }
  /** @brief 校验调用者持锁且当前节点/总线空闲 / Verify lock ownership and idle state. */
  ErrorCode CheckOwnedIdle(const BusLock* lock) const
  {
    return node_->bus_.CheckOwnedIdle(*node_, lock);
  }
  Detail::BusNode* node_;  ///< 关联总线节点 / Bound bus node.
};
}  // namespace LibXR
