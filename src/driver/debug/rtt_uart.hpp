// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "segger_rtt.hpp"
#include "serialized_service.hpp"
#include "uart.hpp"

namespace LibXR::Debug
{

class RttUart;

/**
 * @class RttReadPort
 * @brief SEGGER RTT 下行通道接收端口，在队列腾出空间时主动续搬主机数据。
 *        SEGGER RTT down-channel read port that triggers RX draining when queue space
 *        becomes available.
 *
 * @note 生命周期与所属 `RttUart` 绑定；由 `RttUart` 内部构造并经
 *       `LibXR::UART::read_port_` 暴露给调用方（如 `LibXR::STDIO` 或
 * `LibXR::Terminal`）。 Lifetime is tied to the owning `RttUart`, which exposes this port
 * through `LibXR::UART::read_port_` for consumers such as `LibXR::STDIO` and
 *       `LibXR::Terminal`.
 */
class RttReadPort : public LibXR::ReadPort
{
 public:
  /**
   * @brief 构造 RTT 接收端口 / Construct the RTT receive port.
   * @param buffer_size 接收字节队列容量（字节）；为 0 时端口保持不可读 /
   *        RX byte queue capacity in bytes; zero leaves the port unreadable.
   * @param owner 所属 `RttUart` 实例 / Owning `RttUart` instance.
   */
  explicit RttReadPort(size_t buffer_size, RttUart& owner);

  RttReadPort(const RttReadPort&) = delete;
  RttReadPort& operator=(const RttReadPort&) = delete;
  RttReadPort(RttReadPort&&) = delete;
  RttReadPort& operator=(RttReadPort&&) = delete;

 protected:
  /**
   * @brief 接收队列腾出空间后尝试从 RTT 下行缓冲继续搬运数据。
   *        Trigger RX progress to drain pending bytes from the RTT down-buffer after
   *        space opens in the read queue.
   * @param in_isr 当前调用是否位于中断上下文 / Whether called in an ISR context.
   * @note 通过 `RttUart` 内部的 `SerializedService` 串行化，不直接重入生产路径。
   *       Serialized through `RttUart`'s `SerializedService` without reentering RX
   *       production.
   */
  void OnReadQueueSpaceAvailable(bool in_isr) override;

 private:
  RttUart& owner_;  ///< 所属 RTT UART 适配器 / Owning RTT UART adapter.
};

/**
 * @class RttUart
 * @brief 基于 `LibXR::ReadPort`/`LibXR::WritePort` 与 `SerializedService` 的 SEGGER RTT
 *        `LibXR::UART` 适配器。
 *        SEGGER RTT adapter implementing `LibXR::UART` directly over `LibXR::ReadPort`,
 *        `LibXR::WritePort`, and `SerializedService`.
 *
 * 将一条 RTT 上行通道（Target -> Host）与一条下行通道（Host -> Target）封装为标准
 * `LibXR::UART` 接口，可直接绑定 `LibXR::STDIO`、`LibXR::Terminal` 或注册到 XRobot。
 * Wraps one RTT up-channel (Target -> Host) and one down-channel (Host -> Target) as a
 * standard `LibXR::UART`, ready for `LibXR::STDIO`, `LibXR::Terminal`, and XRobot
 * registration.
 *
 * @note 发送路径统一经 `LibXR::UART::Write` / `WritePort` 与
 *       `WritePort::WriteQueue::PopWithWriter` 零中转写入 RTT 上行环，接收路径经
 *       `ReadPort::ReadQueue::PushWithWriter` 零中转读取 RTT 下行环。由于调试探针通过
 *       SWD/JTAG 直接读写内存且不触发 MCU 中断，调用方需周期性调用 `Poll()`（或注册
 *       `PollTask`）驱动接收、延后发送和反压续传。
 *       TX drains directly from `WritePort` into the RTT up-buffer via `PopWithWriter`,
 *       and RX pulls directly from the RTT down-buffer into `ReadPort` via
 *       `PushWithWriter`. Because debug probes access memory without raising an MCU IRQ,
 *       callers must invoke `Poll()` periodically (or schedule `PollTask`) to advance RX
 *       and drain deferred or backpressured TX.
 * @note 裸机（system/none）无后台轮询线程：在主循环中调用 Poll()；或创建
 *       LibXR::Timer::CreateTask(RttUart::PollTask, &rtt_uart, period_ms)，在初始化时
 *       通过 LibXR::Timer::Start 与 LibXR::Timer::Add 启用并注册任务，再在主循环中
 *       持续调用 LibXR::Timer::RefreshTimerInIdle() 驱动定时轮询。
 *       Bare-metal (system/none) has no background polling thread. Call Poll() in the
 *       main loop, or create a task with
 *       LibXR::Timer::CreateTask(RttUart::PollTask, &rtt_uart, period_ms), enable and
 *       register it with LibXR::Timer::Start and LibXR::Timer::Add during initialization,
 *       then call LibXR::Timer::RefreshTimerInIdle() repeatedly from the main loop.
 * @note ISR 必须传 in_isr=true，禁止 BLOCK。裸机主循环和 FreeRTOS 普通任务仅在
 *       等待期间仍能推进 Timer 和 Poll 时可使用 BLOCK。裸机定时器回调和共享 Timer
 *       线程不得等待自身推进的操作，应使用 POLLING 或 CALLBACK。
 *       ISRs must pass in_isr=true and never use BLOCK. Bare-metal main loops and
 *       FreeRTOS tasks may block only if timers and polling can still progress.
 *       In bare-metal timer callbacks and shared timer threads, use POLLING or
 *       CALLBACK for operations that depend on the same execution context.
 * @pre 同一 RTT 上行或下行通道不得被多个并发实例同时操作。实例须在所有挂起读写请求、
 *      回调与 `PollTask` 调度结束前保持有效。
 *      Do not bind two active `RttUart` instances to the same RTT channel. Keep the
 *      instance alive while any port request, callback, or `PollTask` may access it.
 */
class RttUart : public LibXR::UART
{
 public:
  /**
   * @enum TxFullPolicy
   * @brief RTT 上行环形缓冲满时的发送处理策略。
   *        TX overflow handling policy when the RTT up-buffer lacks space.
   */
  enum class TxFullPolicy : uint8_t
  {
    /// 上行缓冲空间不足时按整条请求跳过并累加丢弃计数，立即结算请求，永不阻塞（默认） /
    /// Skip the whole front request when up-buffer space is insufficient, count dropped
    /// bytes/requests, and settle immediately without stalling (default).
    DROP_ON_FULL = 0,
    /// 上行缓冲空间不足时保留队头剩余字节，待主机消费后由 `Poll()` 续传；队列满时沿用
    /// `WritePort` 原生 `FULL`/`TIMEOUT` 契约 /
    /// Retain unaccepted front bytes for later `Poll()` resumption once the host drains
    /// the up-buffer; saturation surfaces native `WritePort` `FULL`/`TIMEOUT` semantics.
    BACKPRESSURE = 1,
  };

  /**
   * @brief 中断发送策略 / TX service policy for interrupts.
   */
  enum class IsrTxPolicy : uint8_t
  {
    IMMEDIATE,      ///< 中断可推进发送（默认） / Allow ISR TX progress (default).
    DEFER_TO_POLL,  ///< 中断只入队，任务推进发送 / Enqueue in ISR, drain in task context.
  };

  /**
   * @brief 构造 SEGGER RTT UART 适配器并幂等初始化 RTT 控制块。
   *        Construct the SEGGER RTT UART adapter and idempotently initialize
   * `_SEGGER_RTT`.
   * @param up_channel 上行通道索引（默认 0） / Up-buffer channel index (default 0).
   * @param down_channel 下行通道索引（默认 0） / Down-buffer channel index (default 0).
   * @param rx_buffer_size `ReadPort` 软件接收队列容量（字节，默认 128） /
   *        `ReadPort` RX byte queue capacity in bytes (default 128).
   * @param tx_buffer_size `WritePort` 软件发送队列容量（字节，默认 512） /
   *        `WritePort` TX byte queue capacity in bytes (default 512).
   * @param tx_queue_size `WritePort` 发送请求队列深度（启用发送时须大于 0，默认 8） /
   *        `WritePort` TX request slot count (must be positive when TX is enabled,
   *        default 8).
   * @param tx_full_policy 上行缓冲满策略（默认 `DROP_ON_FULL`） /
   *        Policy applied when the RTT up-buffer is full (default `DROP_ON_FULL`).
   * @pre `up_channel < SeggerRtt::MAX_NUM_UP_BUFFERS`、
   *      `down_channel < SeggerRtt::MAX_NUM_DOWN_BUFFERS`，且若 `tx_buffer_size > 0` 则
   *      `tx_queue_size > 0`。无默认缓冲区的通道（包括默认大小为 0 的通道 0）需先通过
   * `SeggerRtt::ConfigUpBuffer` / `ConfigDownBuffer` 配置外部缓冲区。 Channel indices
   * must be within bounds, and `tx_queue_size > 0` whenever `tx_buffer_size > 0`.
   * Channels without default storage, including channel 0 when its default size is zero,
   *      require prior buffer configuration
   *      via `SeggerRtt::ConfigUpBuffer` / `ConfigDownBuffer`.
   */
  explicit RttUart(uint32_t up_channel = 0u, uint32_t down_channel = 0u,
                   size_t rx_buffer_size = 128u, size_t tx_buffer_size = 512u,
                   size_t tx_queue_size = 8u,
                   TxFullPolicy tx_full_policy = TxFullPolicy::DROP_ON_FULL);

  /**
   * @brief 指定中断发送策略，其余参数与默认构造方式相同。
   *        Select ISR TX handling with the same channel and queue requirements.
   * @param up_channel 上行通道索引 / Up-channel index.
   * @param down_channel 下行通道索引 / Down-channel index.
   * @param rx_buffer_size 接收容量（字节） / RX capacity in bytes.
   * @param tx_buffer_size 发送容量（字节） / TX capacity in bytes.
   * @param tx_queue_size 发送请求槽数 / TX request slots.
   * @param tx_full_policy 上行满策略 / Up-buffer overflow policy.
   * @param isr_tx_policy 中断发送策略 / ISR TX service policy.
   * @note DEFER_TO_POLL 仍在中断中复制非空请求。两种满策略均需定期 Poll(false)；
   *       普通任务写入也可推进队列。完成回调使用实际执行上下文，零长写仍立即完成。
   *       DEFER_TO_POLL still copies nonempty writes in the ISR. Schedule Poll(false)
   *       for either overflow policy. Task writes may also drain the FIFO. Completion
   *       uses the service owner's context. Zero-length writes still complete inline.
   */
  RttUart(uint32_t up_channel, uint32_t down_channel, size_t rx_buffer_size,
          size_t tx_buffer_size, size_t tx_queue_size, TxFullPolicy tx_full_policy,
          IsrTxPolicy isr_tx_policy);

  RttUart(const RttUart&) = delete;
  RttUart& operator=(const RttUart&) = delete;
  RttUart(RttUart&&) = delete;
  RttUart& operator=(RttUart&&) = delete;

  /**
   * @brief 设置 UART 参数（RTT 无物理串口线参数，固定不支持）。
   *        Configure UART line parameters (unsupported for RTT).
   * @param config 目标 UART 配置（未使用） / Requested UART configuration (unused).
   * @param in_isr 调用者是否位于中断上下文（未使用） / Whether called in an ISR
   *        (unused).
   * @return 始终返回 `ErrorCode::NOT_SUPPORT`，且不产生硬件或状态副作用 /
   *         Always returns `ErrorCode::NOT_SUPPORT` with no side effects.
   */
  ErrorCode SetConfig(UART::Configuration config, bool in_isr = false) override;

  /**
   * @brief 驱动一次 RTT 发送续传与下行接收搬运。
   *        Advance pending RTT TX draining and pull available RX bytes from the
   *        down-buffer.
   * @param in_isr 当前调用是否位于中断上下文。完成通知使用实际执行服务的上下文。
   *        Whether called in an ISR. Completions use the service owner's context.
   * @note DEFER_TO_POLL 下 Poll(true) 仅推进接收。
   *       With DEFER_TO_POLL, Poll(true) only advances RX.
   * @note 已有执行者时仅合并通知，返回不代表服务已完成。
   *       A concurrent owner coalesces the event. Return does not imply completion.
   * @note 严格非阻塞，可安全在任务、定时器回调或中断中调用；与 `WriteFun` 和
   *       `OnReadQueueSpaceAvailable` 分别通过独立 `SerializedService` 串行化。
   *       Strictly non-blocking and safe from tasks, timer callbacks, or ISRs; serialized
   *       against `WriteFun` and `OnReadQueueSpaceAvailable` via independent
   *       `SerializedService` instances.
   */
  void Poll(bool in_isr = false);

  /**
   * @brief 供 `LibXR::Timer::CreateTask` 直接绑定的周期轮询入口。
   *        Periodic polling entry point compatible with `LibXR::Timer::CreateTask`.
   * @param self 目标 `RttUart` 实例指针；为空时直接返回 /
   *        Target `RttUart` pointer; no-op when null.
   */
  static void PollTask(RttUart* self);

  /**
   * @brief 获取 `DROP_ON_FULL` 策略下累计丢弃的发送字节数。
   *        Return cumulative TX payload bytes dropped under `DROP_ON_FULL`.
   * @return size_t 累计丢弃字节数 / Total dropped TX bytes.
   * @note 使用原子宽松读取，可在任意线程安全查询，不改变驱动状态。
   *       Uses a relaxed atomic load; safe to query from any context without side
   *       effects.
   * @note 计数按 2^32 回绕，返回时转换为 size_t。
   *       The counter wraps modulo 2^32 and is returned as size_t.
   */
  [[nodiscard]] size_t GetTxDroppedBytes() const noexcept;

  /**
   * @brief 获取 `DROP_ON_FULL` 策略下累计被跳过的发送请求次数。
   *        Return cumulative TX requests skipped under `DROP_ON_FULL`.
   * @return size_t 累计丢弃请求数 / Total dropped TX requests.
   * @note 使用原子宽松读取，可在任意线程安全查询，不改变驱动状态。
   *       Uses a relaxed atomic load; safe to query from any context without side
   *       effects.
   * @note 计数按 2^32 回绕，返回时转换为 size_t。
   *       The counter wraps modulo 2^32 and is returned as size_t.
   */
  [[nodiscard]] size_t GetTxDroppedRequests() const noexcept;

 private:
  friend class RttReadPort;

  static void WriteFun(WritePort& port, bool in_isr);

  void RequestTx(bool in_isr);
  void RequestRx(bool in_isr);
  void ServiceTx(bool in_isr);
  void ServiceRx(bool in_isr);

  const uint32_t up_channel_;          ///< RTT 上行通道索引 / RTT up-channel index.
  const uint32_t down_channel_;        ///< RTT 下行通道索引 / RTT down-channel index.
  const TxFullPolicy tx_full_policy_;  ///< 上行满处理策略 / Up-buffer full policy.
  const IsrTxPolicy isr_tx_policy_;    ///< 中断发送策略 / ISR TX policy.

  RttReadPort read_port_rtt_;        ///< RTT 接收端口 / RTT read port.
  LibXR::WritePort write_port_rtt_;  ///< RTT 发送端口 / RTT write port.

  LibXR::SerializedService tx_service_;  ///< 发送路径串行化服务 / TX serialization.
  LibXR::SerializedService rx_service_;  ///< 接收路径串行化服务 / RX serialization.

  std::atomic<uint32_t> tx_dropped_bytes_{
      0u};  ///< 累计丢弃发送字节数 / Dropped TX bytes.
  std::atomic<uint32_t> tx_dropped_requests_{
      0u};  ///< 累计跳过发送请求数 / Dropped TX requests.
};

/// \brief 命名空间级发送满策略别名 / Namespace-level alias for `RttUart::TxFullPolicy`.
using TxFullPolicy = RttUart::TxFullPolicy;

}  // namespace LibXR::Debug
