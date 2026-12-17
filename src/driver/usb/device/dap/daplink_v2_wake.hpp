#pragma once

#include <atomic>
#include <cstdint>

#include "libxr_def.hpp"
#include "semaphore.hpp"

namespace LibXR::USB::Detail
{

/**
 * @brief DAPLink v2 跨上下文合并唤醒与有界等待原语 / Coalesced cross-context
 *        wakeup and bounded wait primitive for DapLinkV2Class
 *
 * 仅维护 3 个 32 位原子（step_wait_、wake_pending_、resp_seq_）和 1 个二值信号量；
 * 策略与状态机由调用方通过 PollFun 提供，不内置具体 DAP/异步转发策略。由于 Notify() 的
 * step_wait_.exchange(0) 与 cmd_sem_.PostFromCallback() 分两步非阻塞执行，可能在
 * DisarmWait() 之后才投递滞后信号量令牌，下一次 WaitUntil() 挂起前会排空全部积压令牌。
 * Maintains only three 32-bit atomics (step_wait_, wake_pending_, resp_seq_) plus one
 * semaphore; callers supply readiness policy via PollFun with no embedded DAP policy.
 * Because Notify() splits step_wait_.exchange(0) and PostFromCallback(), deferred tokens
 * may arrive after DisarmWait(); WaitUntil() drains all accumulated tokens before arming.
 */
class DapLinkV2Wake
{
 public:
  /// @brief 等待轮询状态 / Poll status returned by WaitUntil callback
  enum class PollResult : uint8_t
  {
    READY_OK = 0u,       ///< 工作已就绪，WaitUntil 返回 OK / Ready; return OK
    READY_TIMEOUT = 1u,  ///< 无需阻塞但返回 TIMEOUT / Non-sleeping timeout exit
    SLEEP = 2u,          ///< 尚无工作，进入等待 / No work yet; enter sleep
  };

  /// @brief 就绪轮询回调（allow_ext 为 true 时可消费 wake_pending_） /
  ///        Readiness poll callback (may consume wake_pending_ when allow_ext is true)
  using PollFun = PollResult (*)(void* ctx, bool allow_ext);

  /// @brief 仅在 step_wait_ 从 1 清零时唤醒等在 cmd_sem_ 上的线程 / Wake waiter when
  ///        step_wait_ transitions from 1 to 0
  void Notify(bool in_isr);

  /// @brief 从任意线程或中断置外部唤醒并叫醒等待者 / Set external wake flag and wake
  ///        waiter from any context
  void WakeExternal(bool in_isr);

  /// @brief 释放暂存响应槽后递增序号并唤醒等待者 / Advance response sequence after
  ///        releasing a staging slot and wake any sleeping waiter
  void NotifyRespSlotFreed(bool in_isr);

  /// @brief 以 acquire 语义读取当前响应释放序号 / Load response-slot release sequence
  uint32_t ReadRespSeq() const { return resp_seq_.load(std::memory_order_acquire); }

  /// @brief 原子消费外部 WakeStep 标记 / Atomically consume external wake flag
  bool ConsumeExternalWake()
  {
    return wake_pending_.exchange(0u, std::memory_order_acq_rel) != 0u;
  }

  /// @brief 查询等待标记是否挂好（供白盒测试同步） / Return whether the wait flag is
  ///        armed (for deterministic white-box tests)
  bool IsArmed() const { return step_wait_.load(std::memory_order_acquire) != 0u; }

  /// @brief 获取循环等待起始时间戳（0 与 UINT32_MAX 时返回 0）/ Capture wait start
  ///        timestamp in ms (returns 0 for 0 or UINT32_MAX timeouts)
  static uint32_t StartTimestampMs(uint32_t timeout_ms);

  /// @brief 计算剩余等待超时（保留 0 与 UINT32_MAX 语义） / Compute remaining wait
  ///        budget in milliseconds (preserving 0 and UINT32_MAX semantics)
  static uint32_t RemainingTimeoutMs(uint32_t start_ms, uint32_t timeout_ms);

  /**
   * @brief 统一的 Dekker 有界等待原语 / Unified Dekker bounded wait loop
   *
   * @param start_ms          由 StartTimestampMs() 获取的起始时间 / Start timestamp
   * @param timeout_ms        总等待预算（0 不阻塞，UINT32_MAX 无限） / Total budget
   * @param allow_ext_on_zero timeout_ms == 0 时首次检查是否允许消费 wake_pending_ /
   *                          Whether timeout_ms == 0 allows consuming wake_pending_
   * @param poll              就绪判断回调 / Readiness poll callback
   * @param ctx               回调上下文 / Poll callback context
   * @return ErrorCode::OK 或 ErrorCode::TIMEOUT
   */
  ErrorCode WaitUntil(uint32_t start_ms, uint32_t timeout_ms, bool allow_ext_on_zero,
                      PollFun poll, void* ctx);

 private:
  /// @brief 解除等待标记并回收竞争提前投递的信号量计数 / Disarm wait flag and drain an
  ///        already-posted semaphore token when a notifier raced ahead
  void DisarmWait();

  std::atomic<uint32_t> step_wait_{0u};
  std::atomic<uint32_t> wake_pending_{0u};
  std::atomic<uint32_t> resp_seq_{0u};
  LibXR::Semaphore cmd_sem_{0};
};

}  // namespace LibXR::USB::Detail
