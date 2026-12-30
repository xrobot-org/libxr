#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "async_request.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "queue.hpp"

namespace LibXR
{

class Pipe;

/**
 * @brief 基于 SPSC 字节队列的纯异步读端口 / Async-only ReadPort backed by an SPSC byte
 * queue.
 *
 * 后端持续向队列写入数据并通知端口；端口最多保存一个尚未满足的读请求。
 * 同步等待与超时计时均由类外 `MakeSync` 承担；仅当请求进入 `Phase::PENDING`
 * 时才分配非零 28 位代次号并返回可取消的 `AsyncRequest` 句柄。
 * The backend feeds the queue and notifies the port, which retains at most one
 * pending read request. Synchronous waiting and timeouts live outside in `MakeSync`.
 * A nonzero 28-bit generation ticket and live `AsyncRequest` handle are issued only
 * when the request transitions into `Phase::PENDING`.
 *
 * @pre 后端负责串行化接收生产者。同一端口同时最多有一个活动读请求。
 *      The backend serializes RX production. At most one read request may be active.
 * @note 端口、所属后端和回调目标须在所有可能访问它们的调用与回调返回前保持有效。
 *       The port, its backend, and callback targets must outlive all calls and
 *       callbacks that may access them.
 */
class ReadPort
{
 private:
  /// 请求处理阶段 / Request processing phase.
  enum class Phase : uint32_t
  {
    IDLE = 0U,             ///< 可接纳请求 / Available for a request.
    CLAIMED = 1U,          ///< 独占请求处理或出队 / Exclusive request or dequeue access.
    PENDING = 2U,          ///< 请求等待数据 / Published request waiting for data.
    CLAIMED_ABORT = 3U,    ///< 已认领期间收到主动取消 / Aborted while claimed.
    CLAIMED_TIMEOUT = 4U,  ///< 已认领期间收到超时取消 / Timed out while claimed.
  };

  /// 数据发布通知，可与任一阶段共存；不计数字节 / Publication hint, not a byte count.
  static constexpr uint32_t EVENT_BIT = 1U << 31U;
  /// 代次号在状态字中的位偏移 / Bit shift of the 28-bit generation ticket.
  static constexpr uint32_t GEN_SHIFT = 3U;
  /// 28 位代次号掩码（1..0x0FFFFFFF，回绕跳过 0）/ 28-bit generation mask (skips 0).
  static constexpr uint32_t GEN_MASK = 0x0FFFFFFFU;
  /// 请求阶段掩码 / Bits containing the request phase.
  static constexpr uint32_t PHASE_MASK = 0x7U;

  /// 挂起读请求 / Pending read request.
  struct Request
  {
    RawData data{};            ///< 借用的接收缓冲区 / Borrowed destination buffer.
    Callback<ErrorCode> done;  ///< 完成回调 / Completion callback.
  };

  /// 提取请求阶段 / Extract the request phase.
  static constexpr Phase GetPhase(uint32_t state) noexcept
  {
    return static_cast<Phase>(state & PHASE_MASK);
  }
  /// 提取 28 位代次号 / Extract the 28-bit generation ticket.
  static constexpr uint32_t GetGen(uint32_t state) noexcept
  {
    return (state >> GEN_SHIFT) & GEN_MASK;
  }
  /// 检查是否有待处理的数据通知 / Check for a publication hint.
  static constexpr bool HasEvent(uint32_t state) noexcept
  {
    return (state & EVENT_BIT) != 0U;
  }
  /// 合并事件位、代次号与阶段 / Encode event bit, generation ticket, and phase.
  static constexpr uint32_t MakeState(uint32_t gen, Phase phase, bool event) noexcept
  {
    return (event ? EVENT_BIT : 0U) | ((gen & GEN_MASK) << GEN_SHIFT) |
           static_cast<uint32_t>(phase);
  }
  /// 计算下一个非零 28 位代次号 / Compute the next nonzero 28-bit generation ticket.
  static constexpr uint32_t NextGen(uint32_t gen) noexcept
  {
    const uint32_t next = (gen + 1U) & GEN_MASK;
    return next == 0U ? 1U : next;
  }
  /// 判断阶段是否处于独占认领态 / True when phase holds exclusive claim ownership.
  static constexpr bool IsClaimedPhase(Phase phase) noexcept
  {
    return phase == Phase::CLAIMED || phase == Phase::CLAIMED_ABORT ||
           phase == Phase::CLAIMED_TIMEOUT;
  }
  /// 将取消认领阶段映射为完成错误码 / Map a cancelled claimed phase to an ErrorCode.
  static constexpr ErrorCode CancelError(Phase phase) noexcept
  {
    return phase == Phase::CLAIMED_TIMEOUT ? ErrorCode::TIMEOUT : ErrorCode::ABORTED;
  }
  /// 将取消原因映射为认领阶段 / Map a CancelReason to its claimed phase.
  static constexpr Phase CancelPhase(CancelReason reason) noexcept
  {
    return reason == CancelReason::TIMEOUT ? Phase::CLAIMED_TIMEOUT
                                           : Phase::CLAIMED_ABORT;
  }

  /// 尝试独占空闲端口并暂存旧代次号 / Claim IDLE with gen=0 and save prior generation.
  [[nodiscard]] bool TryClaimIdle(uint32_t& out_prev_gen);
  /// 判断数据是否足够；零长度请求等待非空 / Test availability, or nonempty for zero size.
  [[nodiscard]] bool HasEnough(size_t available, size_t requested) const;
  /// 释放 CLAIMED 并保留当前代次与数据通知 / Release CLAIMED keeping gen and event bit.
  void ReleaseClaimed(bool in_isr);
  /// 释放未进入 PENDING 的认领态并恢复旧代次 / Release fast-path claim restoring prev
  /// gen.
  void ReleaseClaimedWithGen(uint32_t gen_to_keep, bool in_isr);
  /// 发布接收入队通知并处理挂起读 / Signal RX production and process a pending read.
  void PublishProduced(bool in_isr);
  /// 处理 Pipe 共享队列的数据通知 / Handle data notification from the shared Pipe queue.
  void NotifyDataAvailable(bool in_isr);
  /// 认领挂起请求，数据足够时完成 / Claim a pending request and complete it if possible.
  void ProcessPendingReads(bool in_isr);
  /// 复制数据，释放处理权，再调用完成回调 / Copy, release, then invoke completion
  /// callback.
  void CompleteClaimedRead(bool in_isr);
  /// 在 Pipe 构造时绑定借用队列 / Bind the borrowed queue during Pipe construction.
  void BindQueue(SPSCQueue<uint8_t>* queue);

  friend class Pipe;

 public:
  /**
   * @brief 接收队列的短期写入接口 / Short-lived producer interface for the RX queue.
   *
   * 一次使用可多次调用同一种入队方法，最后显式调用一次 Publish，包括未写入数据的情况。
   * 不可复制或移动；析构不会自动发布通知。
   * Use one production method repeatedly, then call Publish exactly once, even if no
   * bytes were written. This object is noncopyable and nonmovable. Destruction does
   * not publish notifications.
   *
   * @note 入队即通过 SPSC 发布字节；Publish 推进挂起读，可能同步执行完成回调。
   *       Enqueueing makes bytes visible through the SPSC; Publish drives pending reads
   *       and may invoke completion callbacks inline.
   */
  class ReadQueue
  {
   public:
    ReadQueue(const ReadQueue&) = delete;
    ReadQueue& operator=(const ReadQueue&) = delete;
    ReadQueue(ReadQueue&&) = delete;
    ReadQueue& operator=(ReadQueue&&) = delete;
    /// 开发期检查是否已 Publish / Check for Publish in development builds.
    ~ReadQueue();

    /**
     * @brief 批量复制字节到接收队列 / Copy a batch of bytes into the RX queue.
     * @param data 数据源；正长度时不可为空 / Source, non-null for a positive size.
     * @param size 字节数 / Number of bytes.
     * @return 全部入队返回 OK；空间不足返回 FULL，不部分写入。零长度返回 OK。
     *         OK if all bytes are queued; FULL without partial writes if space is
     *         insufficient. A zero size returns OK.
     * @pre 尚未调用 Publish / Publish has not been called.
     */
    [[nodiscard]] ErrorCode PushBatch(const uint8_t* data, size_t size);

    /**
     * @brief 通过回调直接写入接收队列 / Fill the RX queue through a writer callback.
     * @tparam Writer 写入器类型 / Writer callback type.
     * @param limit 最多提供的字节数 / Maximum number of bytes to offer.
     * @param writer 签名为 size_t(uint8_t*, size_t, uint8_t*, size_t)，接收按 FIFO
     *        顺序排列的最多两段空间，返回已写入的连续前缀长度。
     *        Callable as size_t(uint8_t*, size_t, uint8_t*, size_t); receives up to two
     *        FIFO-ordered spans and returns the length of the written prefix.
     * @return 实际入队字节数 / Number of bytes actually queued.
     * @pre 尚未 Publish；回调不可重入同一队列的生产操作，返回值不得超过提供的空间。
     *      Before Publish; the callback must not reenter production on this queue or
     *      return more bytes than offered.
     * @note 提供长度不超过 limit 和空闲空间。非空时只调用一次回调，指针仅在回调内有效。
     *       The offer is limited by limit and free space. The callback runs once for a
     *       nonempty offer; its pointers are valid only during that call.
     */
    template <typename Writer>
    [[nodiscard]] size_t PushWithWriter(size_t limit, Writer&& writer)
    {
      ASSERT_FROM_CALLBACK(!finished_, in_isr_);

      const size_t produced = port_.queue_data_->ProduceWithWriter(
          limit,
          [&](void* first, size_t first_size, void* second, size_t second_size) -> size_t
          {
            const size_t n = writer(static_cast<uint8_t*>(first), first_size,
                                    static_cast<uint8_t*>(second), second_size);
            ASSERT_FROM_CALLBACK(n <= first_size + second_size, in_isr_);
            return n;
          });
      dirty_ = dirty_ || (produced != 0U);
      return produced;
    }

    /**
     * @brief 获取接收队列当前空闲空间 / Get current RX queue free space.
     * @return 空闲字节数；查询不预留空间 / Free bytes; the query reserves no space.
     */
    [[nodiscard]] size_t EmptySize() const;

    /**
     * @brief 获取接收队列容量 / Get the RX queue capacity.
     * @return 队列总容量，单位为字节 / Total queue capacity in bytes.
     */
    [[nodiscard]] size_t Capacity() const;

    /**
     * @brief 结束本次写入并通知挂起读 / End production and notify a pending read.
     * @pre 每个 ReadQueue 仅调用一次，之后不再使用该写入接口。
     *      Call once per ReadQueue and do not use the producer interface afterward.
     * @note 未写入字节时只结束本次使用；有数据时使用获取接口时的 in_isr 上下文
     *       推进读请求，可能同步复制数据并调用完成回调。
     *       With no produced bytes, only ends this use. Otherwise drives reads using
     *       the captured in_isr context and may copy data and invoke callbacks inline.
     */
    void Publish();

   private:
    friend class ReadPort;

    ReadQueue(ReadPort& port, bool in_isr) : port_(port), in_isr_(in_isr) {}

    ReadPort& port_;         ///< 所属读端口 / Associated read port.
    const bool in_isr_;      ///< 本次生产的调用上下文 / Context of this production call.
    bool dirty_ = false;     ///< 是否成功写入过字节 / Whether any bytes were queued.
    bool finished_ = false;  ///< 是否已调用 Publish / Whether Publish was called.
  };

  /**
   * @brief 构造读端口并分配接收队列 / Construct a read port and allocate its RX queue.
   * @param buffer_size 队列容量，单位为字节；为零时不分配，端口保持未绑定。
   *        Queue capacity in bytes; zero leaves the port unbound without allocating.
   * @note Pipe 在构造时将未绑定的读端口绑定到共享队列。
   *       Pipe binds its initially unbound read port to the shared queue at construction.
   */
  explicit ReadPort(size_t buffer_size = 128U);

  /**
   * @brief 析构读端口 / Destroy the read port.
   * @pre 相关请求、调用和回调已结束 / All related requests, calls, and callbacks ended.
   * @note 不取消请求，也不释放队列存储 / Does not cancel requests or free queue storage.
   */
  virtual ~ReadPort() = default;

  /**
   * @brief 获取后端接收入队接口 / Obtain the backend RX producer interface.
   * @param in_isr 是否在中断中调用；该值用于本次 Publish 引起的通知。
   *        Whether called in an ISR; used for notifications caused by this Publish.
   * @return 本次接收入队接口 / Producer interface for this RX operation.
   * @pre 队列已绑定，由唯一接收生产者调用；Pipe 的借用读端口不可使用此接口。
   *      A bound queue and the sole RX producer are required; not for a Pipe's borrowed
   *      read endpoint.
   */
  [[nodiscard]] ReadQueue GetReadQueue(bool in_isr = false);

  /**
   * @brief 获取当前空闲空间 / Get current free space.
   * @return 空闲字节数，未绑定时为零；并发消费或生产可使结果变化。
   *         Free bytes, or zero when unbound; concurrent progress may change the value.
   */
  [[nodiscard]] size_t EmptySize() const;

  /**
   * @brief 获取当前排队的数据量 / Get the current queued data size.
   * @return 已排队字节数，未绑定时为零；查询不预留数据，并发进展可使结果变化。
   *         Queued bytes, or zero when unbound; the query reserves no data and concurrent
   *         progress may change the value.
   */
  [[nodiscard]] size_t Size() const;

  /**
   * @brief 获取接收队列容量 / Get the RX queue capacity.
   * @return 队列总字节数，未绑定时为零 / Total capacity in bytes, or zero when unbound.
   */
  [[nodiscard]] size_t Capacity() const;

  /**
   * @brief 检查端口是否支持读取 / Check whether the port supports reads.
   * @return 已绑定队列时为 true，不表示队列非空或端口空闲。
   *         True when a queue is bound; does not indicate available data or an idle port.
   */
  [[nodiscard]] bool Readable() const;

  /**
   * @brief 提交异步读请求 / Submit an asynchronous read request.
   * @param data 接收地址和字节数。正长度请求须有有效地址，数据足够时才一次性复制；
   *        零长度请求等待队列非空，不消费字节，地址可为空。
   *        Destination and byte count. Positive reads require a valid address and copy
   *        only when the full request is available. Zero size waits for a nonempty queue
   *        without consuming bytes and permits a null address.
   * @param done 完成回调；在请求完成或被取消前须保持有效。
   *        Completion callback; targets must remain valid until completion or
   * cancellation.
   * @param in_isr 当前调用是否位于中断 / Whether this call is in an ISR.
   * @return 拒绝或内联同步完成时返回惰性回执（`SubmitResult()` 为 `NOT_SUPPORT`、
   *         `BUSY`、`SIZE_ERR` 或 `OK`）；进入 `PENDING` 后返回可按代次取消的句柄。
   *         Returns an inert receipt on rejection or inline completion (`NOT_SUPPORT`,
   *         `BUSY`, `SIZE_ERR`, or `OK`), or a live generation-checked handle once
   *         parked in `PENDING`.
   * @note 拒绝接纳的请求不触发 `done`；回调在实际完成或取消的上下文执行，可能位于
   *       本次调用内。需要阻塞等待或超时语义时请使用 `MakeSync`。
   *       Rejected requests do not invoke `done`; callbacks run in the completing or
   *       cancelling context, possibly inline. Use `MakeSync` for blocking or timeouts.
   */
  AsyncRequest operator()(RawData data, Callback<ErrorCode> done = {},
                          bool in_isr = false);

  /**
   * @brief 按 28 位代次号请求软件取消 / Request software cancel matching the 28-bit gen.
   * @param target_gen 目标请求的非零代次号 / Target request's nonzero generation ticket.
   * @param reason 取消原因 / Cancellation reason.
   * @param in_isr 当前调用是否位于中断 / Whether this call is in an ISR.
   * @note 代次号为零或与当前挂起请求不匹配时为空操作。
   *       No-op when `target_gen` is zero or does not match the active request.
   */
  void CancelByGen(uint32_t target_gen, CancelReason reason = CancelReason::ABORTED,
                   bool in_isr = false) noexcept;

  /**
   * @brief 丢弃当前已排队的接收字节 / Discard currently queued RX bytes.
   * @param in_isr 当前调用是否位于中断 / Whether this call is in an ISR.
   * @return 成功返回 OK，未绑定返回 NOT_SUPPORT，存在活动请求或出队处理时返回 BUSY。
   *         OK on success, NOT_SUPPORT when unbound, BUSY during an active request or
   *         dequeue operation.
   * @note 只推进消费者位置，可与唯一生产者并发。不消耗代次号，不取消挂起请求；
   *       成功后释放处理权并通知队列空间可用。
   *       Advances only the consumer index and may overlap the sole producer. Consumes
   *       no generation ticket and does not cancel pending reads; releases request
   *       processing and notifies available space on success.
   */
  [[nodiscard]] ErrorCode ClearQueuedData(bool in_isr = false);

 protected:
  /**
   * @brief 接收队列空间可用通知 / RX queue space-available notification.
   *
   * 正长度出队后、完成通知前调用；ClearQueuedData 成功时也调用，包括空队列。
   * bool 参数表示本次调用是否在中断中；默认实现为空。
   * Called after positive dequeue and before completion notification, or after a
   * successful ClearQueuedData even for an empty queue. The bool argument indicates
   * ISR context; the default implementation does nothing.
   *
   * @note 派生实现负责恢复接收，或保留通知供当前生产者再次处理；需与其他接收入口串行化。
   *       Overrides resume RX or retain a hint for the producer to recheck,
   *       serialized with other RX entry points.
   */
  virtual void OnReadQueueSpaceAvailable(bool) {}

 private:
  /// 普通端口分配、Pipe 端口借用的字节队列 / Allocated RX queue, or borrowed Pipe queue.
  SPSCQueue<uint8_t>* queue_data_ = nullptr;
  /// 事件位 + 28 位代次号 + 请求阶段 / Event bit + 28-bit generation + request phase.
  std::atomic<uint32_t> state_{MakeState(0U, Phase::IDLE, false)};
  /// 通过请求阶段保护的唯一挂起请求 / Single pending request protected by the phase.
  Request info_{};
};

}  // namespace LibXR
