#pragma once

#include <atomic>
#include <cstdint>

#include "libxr_def.hpp"
#include "semaphore.hpp"
#include "timebase.hpp"

namespace LibXR::USB::Detail
{

/**
 * @brief DAPLink v2 跨上下文合并唤醒器 / Coalesced cross-context waiter-notifier
 *        for DapLinkV2Class
 *
 * 使用 32 位原子标志和全序内存栅栏维护 Dekker 唤醒约定，把 USB 收发/暂存槽释放事件、
 * 会话变更和外部 WakeStep 合并到单一信号量上，避免重复投递计数并防止异步响应背压期间的
 * 忙等。
 * Maintains a Dekker wakeup contract with 32-bit atomics and sequential-consistency
 * fences, coalescing USB RX/staging-slot events, session changes and external WakeStep
 * onto one semaphore without double-posting or spinning under async response
 * backpressure.
 */
class DapLinkV2Wake
{
 public:
  /// @brief 仅在 step_wait_ 从 1 清零时唤醒等在 cmd_sem_ 上的线程 / Wake the waiter when
  ///        step_wait_ transitions from 1 to 0
  void Notify(bool in_isr)
  {
    if (step_wait_.exchange(0u, std::memory_order_acq_rel) != 0u)
    {
      cmd_sem_.PostFromCallback(in_isr);
    }
  }

  /// @brief 从任意线程或中断置外部唤醒并叫醒等待者 / Set external wake flag and wake
  ///        the waiting thread from any context
  void WakeExternal(bool in_isr)
  {
    wake_pending_.store(1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    Notify(in_isr);
  }

  /// @brief 暂存响应释放一个槽位后递增序号并唤醒等待响应槽的线程 / Advance response
  ///        sequence after freeing a staging slot and wake any response-slot waiter
  void NotifyRespSlotFreed(bool in_isr)
  {
    resp_seq_.fetch_add(1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    if (resp_slot_wait_.exchange(0u, std::memory_order_acq_rel) != 0u)
    {
      Notify(in_isr);
    }
  }

  /// @brief 挂好睡眠前等待标记 / Arm wait flag prior to checking work
  void ArmWait() { step_wait_.store(1u, std::memory_order_release); }

  /// @brief 解除等待标记并回收竞争提前投递的信号量计数 / Disarm wait flag and drain an
  ///        already-posted semaphore count if a notifier raced ahead
  void DisarmWait()
  {
    if (step_wait_.exchange(0u, std::memory_order_acq_rel) == 0u)
    {
      (void)cmd_sem_.Wait(0U);
    }
  }

  /// @brief 等在底层信号量上 / Block on underlying semaphore
  ErrorCode WaitSem(uint32_t timeout_ms) { return cmd_sem_.Wait(timeout_ms); }

  /// @brief 查询等待标记是否挂好（供白盒测试同步） / Return whether the wait flag is
  ///        armed (for deterministic white-box tests)
  bool IsArmed() const { return step_wait_.load(std::memory_order_acquire) != 0u; }

  /// @brief 消费外部 WakeStep 标记 / Consume external wake flag
  bool ConsumeExternalWake()
  {
    return wake_pending_.exchange(0u, std::memory_order_acq_rel) != 0u;
  }

  /// @brief 置位响应槽等待标志 / Set response-slot wait flag
  void SetRespSlotWait() { resp_slot_wait_.store(1u, std::memory_order_release); }

  /// @brief 清除响应槽等待标志 / Clear response-slot wait flag
  void ClearRespSlotWait() { resp_slot_wait_.store(0u, std::memory_order_release); }

  /// @brief 查询是否正在等待响应槽 / Return whether waiting for a response slot
  bool IsRespSlotWait() const
  {
    return resp_slot_wait_.load(std::memory_order_acquire) != 0u;
  }

  /// @brief 为异步提交挂起响应槽等待并返回顺序栅栏后的序号 / Arm response-slot wait
  ///        and return resp_seq_ observed after seq_cst fence
  uint32_t ArmRespSlotWaitAndReadSeq()
  {
    resp_slot_wait_.store(1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    return resp_seq_.load(std::memory_order_acquire);
  }

  /// @brief 记录异步提交背压状态及期望响应序号 / Record async backpressure wait with
  ///        expected response sequence
  void ArmAsyncRespWait(uint32_t seq)
  {
    async_resp_seq_ = seq;
    async_resp_waiting_ = 1u;
  }

  /// @brief 清除异步背压等待及响应槽等待标志 / Clear async backpressure and
  ///        response-slot wait flags
  void ClearAsyncRespWait()
  {
    resp_slot_wait_.store(0u, std::memory_order_release);
    async_resp_waiting_ = 0u;
  }

  /// @brief 仅清除异步背压等待标志 / Clear only the async backpressure wait flag
  void ClearAsyncRespFlagOnly() { async_resp_waiting_ = 0u; }

  /// @brief 计算剩余等待超时（保留 0 与 UINT32_MAX 语义） / Compute remaining wait
  ///        budget in milliseconds (preserving 0 and UINT32_MAX semantics)
  static uint32_t RemainingTimeoutMs(uint32_t start_ms, uint32_t timeout_ms)
  {
    if (timeout_ms == 0u || timeout_ms == UINT32_MAX)
    {
      return timeout_ms;
    }
    const uint32_t elapsed =
        static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) - start_ms;
    return (elapsed >= timeout_ms) ? 0u : (timeout_ms - elapsed);
  }

  /**
   * @brief 统一的等待原语（同步与异步消费共用同一套 Dekker 循环） / Unified wait
   *        loop shared by USB stepping and async forwarding
   *
   * @tparam HasUsbWork     无参可调用，返回是否有同步 USB 工作 / Callable checking
   *                        queued USB commands, held command readiness, or epoch change
   * @tparam HasEpochChange 无参可调用，返回是否有未落实的 epoch 变化 / Callable
   *                        checking pending session epoch change
   */
  template <typename HasUsbWork, typename HasEpochChange>
  ErrorCode Wait(uint32_t timeout_ms, bool consume_wake, HasUsbWork&& has_usb_work,
                 HasEpochChange&& has_epoch_change)
  {
    const uint32_t start_ms =
        (timeout_ms != 0u && timeout_ms != UINT32_MAX)
            ? static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds())
            : 0u;
    const bool allow_ext = (timeout_ms != 0u) || consume_wake;

    while (true)
    {
      const PollState st =
          CheckReady(consume_wake, allow_ext, has_usb_work, has_epoch_change);
      if (st == PollState::READY_OK)
      {
        return ErrorCode::OK;
      }
      if (st == PollState::TIMEOUT_DONE || timeout_ms == 0u)
      {
        return ErrorCode::TIMEOUT;
      }
      const uint32_t rem = RemainingTimeoutMs(start_ms, timeout_ms);
      if (rem == 0u)
      {
        return ErrorCode::TIMEOUT;
      }
      ArmWait();
      std::atomic_thread_fence(std::memory_order_seq_cst);
      const PollState st2 =
          CheckReady(consume_wake, true, has_usb_work, has_epoch_change);
      if (st2 != PollState::SLEEP)
      {
        DisarmWait();
        return (st2 == PollState::READY_OK) ? ErrorCode::OK : ErrorCode::TIMEOUT;
      }
      if (cmd_sem_.Wait(rem) != ErrorCode::OK)
      {
        DisarmWait();
        const PollState st3 =
            CheckReady(consume_wake, true, has_usb_work, has_epoch_change);
        return (st3 == PollState::READY_OK) ? ErrorCode::OK : ErrorCode::TIMEOUT;
      }
      DisarmWait();
    }
  }

 private:
  enum class PollState : uint8_t
  {
    READY_OK = 0u,
    TIMEOUT_DONE = 1u,
    SLEEP = 2u,
  };

  template <typename HasUsbWork, typename HasEpochChange>
  PollState CheckReady(bool consume_wake, bool allow_consume_ext,
                       HasUsbWork&& has_usb_work, HasEpochChange&& has_epoch_change)
  {
    if (consume_wake)
    {
      if (async_resp_waiting_ != 0u)
      {
        // 异步提交正在等暂存槽释放或会话变更时，不能仅因 cmd_queued_ != 0 提前返回 OK，
        // 否则转发器无法投递响应也无法继续取命令，会在 WaitForWork 里空转。
        // While blocked waiting for a staging slot or session change, do not return
        // early on queued commands alone; otherwise forwarders spin when IN slots are
        // full.
        if (has_epoch_change() ||
            resp_seq_.load(std::memory_order_acquire) != async_resp_seq_)
        {
          async_resp_waiting_ = 0u;
          return PollState::READY_OK;
        }
        return (allow_consume_ext && ConsumeExternalWake()) ? PollState::READY_OK
                                                            : PollState::SLEEP;
      }
      if ((allow_consume_ext && ConsumeExternalWake()) || has_usb_work())
      {
        return PollState::READY_OK;
      }
      return PollState::SLEEP;
    }

    if (has_usb_work())
    {
      return PollState::READY_OK;
    }
    if (allow_consume_ext && ConsumeExternalWake())
    {
      return PollState::TIMEOUT_DONE;
    }
    return PollState::SLEEP;
  }

  std::atomic<uint32_t> resp_slot_wait_{0u};
  std::atomic<uint32_t> resp_seq_{0u};
  std::atomic<uint32_t> step_wait_{0u};
  std::atomic<uint32_t> wake_pending_{0u};
  LibXR::Semaphore cmd_sem_{0};
  uint32_t async_resp_waiting_ = 0u;
  uint32_t async_resp_seq_ = 0u;
};

}  // namespace LibXR::USB::Detail
