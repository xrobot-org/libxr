#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

#include "libxr_assert.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "queue.hpp"

namespace LibXR
{

class Pipe;

/**
 * @brief 基于 SPSC 字节队列的纯异步写端口 / Pure async WritePort backed by an SPSC queue.
 *
 * 普通后端按请求顺序取走数据，整个请求被后端接收后完成；Pipe 共用读写字节队列，
 * 写入队列后即可完成。调用者的数据会复制到队列，完成回调对象仍由调用者持有。
 * 同步等待与超时脱离由类外 `MakeSync` 承担。
 * Queued backends consume requests in FIFO order and complete each after accepting
 * all its bytes. Pipe shares the byte queue with its reader and completes writes on
 * admission. Payload is copied; callback targets remain caller-owned. Synchronous
 * waiting and detach-on-timeout are handled externally by `MakeSync`.
 *
 * @pre 后端负责串行化出队及完成通知。
 *      The backend serializes consumption and completion notifications.
 * @note 端口、所属后端和回调目标须在所有相关调用、回调及持有写入权的 Stream
 *       结束前保持有效。完成表示后端已接收数据，具体接收位置由后端约定。
 *       The port, backend, and callback targets must outlive related calls, callbacks,
 *       and owning Streams. Completion means acceptance at the backend storage boundary.
 */
class WritePort
{
 private:
  /// 生产者互斥阶段 / Producer admission phase.
  enum class Phase : uint32_t
  {
    IDLE = 0U,    ///< 可接纳新的写入 / Available for a new writer.
    LOCKED = 1U,  ///< 生产者正在准备请求 / Producer preparing a request.
  };

  /// 最低位存阶段，其余位存已发布请求数 / Low bit: phase; rest: released count.
  static constexpr uint32_t PHASE_BITS = 1U;
  static constexpr uint32_t PHASE_MASK = 1U;
  /// 发布一个请求的计数增量 / Encoded increment for one released request.
  static constexpr uint32_t RELEASED_INCREMENT = 1U << PHASE_BITS;
  /// 状态字可表示的最大已发布请求数 / Maximum encodable released-request count.
  static constexpr uint32_t MAX_RELEASED_REQUESTS = UINT32_MAX >> PHASE_BITS;

  /// 写请求的长度与完成回调头指针 / Write request length and completion callback header.
  struct Request
  {
    size_t size = 0U;  ///< 整个请求的字节数 / Original request size in bytes.
    CallbackBlockHeader<ErrorCode>* done_block =
        nullptr;  ///< 完成回调块头指针 / Completion callback block header pointer.
  };

  static_assert(std::is_trivially_copyable_v<Request>);

  /// 合并阶段与已发布请求数 / Encode the phase and released-request count.
  static constexpr uint32_t MakeState(Phase phase, uint32_t released) noexcept
  {
    return (released << PHASE_BITS) | static_cast<uint32_t>(phase);
  }
  /// 提取生产者阶段 / Extract the producer phase.
  static constexpr Phase GetPhase(uint32_t state) noexcept
  {
    return static_cast<Phase>(state & PHASE_MASK);
  }
  /// 提取后端可消费的 FIFO 前缀请求数 / Extract the consumable FIFO prefix count.
  static constexpr uint32_t GetReleasedCount(uint32_t state) noexcept
  {
    return state >> PHASE_BITS;
  }
  /// 替换阶段并保留已发布请求数 / Replace the phase while preserving the released count.
  static constexpr uint32_t WithPhase(uint32_t state, Phase phase) noexcept
  {
    return (state & ~PHASE_MASK) | static_cast<uint32_t>(phase);
  }
  /// 检查请求容量是否可由状态字表示 / Check that request capacity fits the state word.
  static size_t ValidateQueueSize(size_t queue_size)
  {
    ASSERT(queue_size <= MAX_RELEASED_REQUESTS);
    return queue_size;
  }

  /// 无请求队列时采用入队即完成模式 / No metadata queue means completion on admission.
  [[nodiscard]] bool IsAdmissionMode() const { return queue_requests_ == nullptr; }
  /// 尝试从 IDLE 取得生产者独占权 / Try to claim exclusive producer access from IDLE.
  [[nodiscard]] bool TryClaimProducer();
  /// 释放 LOCKED，保留已发布请求数 / Release LOCKED while preserving the released count.
  void ReleaseProducer(Phase next, bool in_isr);
  /// 一次 CAS 同时释放生产者并发布一个请求 / Release the producer and publish in one CAS.
  void PublishQueuedRequest(bool in_isr);
  /// 减少已发布请求数，保留阶段 / Decrement the released count, preserving the phase.
  void DecrementReleasedRequest(bool in_isr);
  /// 在当前调用上下文通知后端推进写入 / Notify backend progress in the current context.
  void NotifyBackend(bool in_isr);
  /// 发布请求并通知后端 / Publish queued request and notify backend.
  [[nodiscard]] ErrorCode CommitQueued(size_t size, Callback<ErrorCode> done,
                                       bool in_isr);
  /// 通知读端，释放写入权，再触发完成回调 / Notify reader, release, then invoke callback.
  [[nodiscard]] ErrorCode CommitAdmission(size_t size, Callback<ErrorCode> done,
                                          bool in_isr);
  /// 更新剩余量，队头结束时移除并触发回调 / Account progress; retire a finished front.
  void SettleWriteQueue(size_t accepted, ErrorCode result, bool in_isr) noexcept;

  friend class Pipe;

 public:
  /// 后端写入进度通知函数签名 / Backend write progress notification signature.
  using WriteFun = void (*)(WritePort&, bool);

  /**
   * @brief 已提交队头的出队接口 / Consumer interface for one released front.
   *
   * 每个对象只对应一个请求的剩余部分，最多调用一次 PopAll、PopWithWriter 或 FailFront。
   * 析构时记录本次进展；整个请求结束后才移除请求并触发完成回调。继续处理须重新获取接口。
   * Each object covers one request remainder and permits at most one PopAll,
   * PopWithWriter, or FailFront call. Destruction accounts progress and retires and
   * completes the request only when its entire remainder is consumed. Obtain a new
   * interface for further progress.
   *
   * @pre 后端须串行化从获取接口到析构及完成回调返回的全过程，不可嵌套出队。
   *      The backend serializes acquisition through destruction and completion
   *      callbacks; consumer scopes must not overlap or nest.
   */
  class WriteQueue
  {
   public:
    WriteQueue(const WriteQueue&) = delete;
    WriteQueue& operator=(const WriteQueue&) = delete;
    WriteQueue(WriteQueue&&) = delete;
    WriteQueue& operator=(WriteQueue&&) = delete;
    /// 结算出队，使用获取时的上下文 / Settle progress using the captured context.
    ~WriteQueue() noexcept;

    /**
     * @brief 获取当前队头的剩余长度 / Get the current front remainder.
     * @return 剩余字节数，不含后续请求 / Remaining bytes, excluding later requests.
     */
    [[nodiscard]] size_t AvailableSize() const
    {
      DEV_ASSERT_FROM_CALLBACK(popped_size_ <= front_size_, in_isr_);
      return front_size_ - popped_size_;
    }

    /**
     * @brief 检查本接口是否还有数据 / Check whether this interface has remaining data.
     * @return 当前剩余长度为零时返回 true，不代表整个端口队列为空。
     *         True for a zero remainder; does not describe the entire port queue.
     */
    [[nodiscard]] bool Empty() const { return AvailableSize() == 0U; }

    /**
     * @brief 复制并取走队头剩余数据 / Copy and consume the entire front remainder.
     * @param destination 后端接收地址，至少容纳 AvailableSize() 字节。
     *        Backend destination with room for at least AvailableSize() bytes.
     */
    void PopAll(uint8_t* destination);

    /**
     * @brief 通过回调取走队头前缀 / Consume a front prefix through a callback.
     * @tparam Writer 后端接收函数类型 / Backend writer callback type.
     * @param limit 本次最多提供的字节数 / Maximum number of bytes to offer.
     * @param writer 签名为 size_t(const uint8_t*, size_t, const uint8_t*, size_t)，
     *        接收按 FIFO 顺序排列的最多两段数据，返回已接收的连续前缀长度。
     *        Callable as size_t(const uint8_t*, size_t, const uint8_t*, size_t); receives
     *        up to two FIFO-ordered spans and returns the accepted prefix length.
     * @return 实际出队字节数；零表示本次无进展，保留原队头。
     *         Bytes actually consumed; zero leaves the front unchanged.
     */
    template <typename Writer>
    size_t PopWithWriter(size_t limit, Writer&& writer)
    {
      BeginAction();
      const size_t offered = std::min(limit, AvailableSize());
      if (offered == 0U)
      {
        return 0U;
      }

      const size_t accepted = port_.queue_data_->ConsumeWithReader(
          offered,
          [&](const uint8_t* first, size_t first_size, const uint8_t* second,
              size_t second_size) -> size_t
          {
            const size_t n = writer(first, first_size, second, second_size);
            ASSERT_FROM_CALLBACK(n <= first_size + second_size, in_isr_);
            return n;
          });
      popped_size_ += accepted;
      return accepted;
    }

    /**
     * @brief 检查当前队头是否已被部分消费且仍有剩余 / Check whether the front request
     *        is partially consumed with remaining bytes
     * @return 原队头已有字节出队且当前仍有剩余时返回 true，否则返回 false。
     *         True when part of the front request was consumed and bytes remain.
     */
    [[nodiscard]] bool IsPartiallyConsumed() const
    {
      return !Empty() && (partial_ || popped_size_ != 0U);
    }

    /**
     * @brief 丢弃剩余数据并结束队头 / Discard the remainder and fail the front.
     * @param reason 请求的完成错误，不可为 OK / Completion error, which must not be OK.
     */
    void FailFront(ErrorCode reason);

   private:
    friend class WritePort;

    /// 检查并记录本接口唯一一次出队操作 / Check and record the single permitted action.
    void BeginAction()
    {
      ASSERT_FROM_CALLBACK(!action_used_, in_isr_);
      action_used_ = true;
    }

    WriteQueue(WritePort& port, bool in_isr, size_t front_size, bool partial)
        : port_(port), in_isr_(in_isr), front_size_(front_size), partial_(partial)
    {
    }

    WritePort& port_;          ///< 所属写端口 / Associated write port.
    const bool in_isr_;        ///< 获取接口时的中断上下文 / Captured ISR context.
    const size_t front_size_;  ///< 获取时的队头剩余字节数 / Initial front remainder.
    /// 本次接收或丢弃的字节数 / Bytes accepted or discarded in this scope.
    size_t popped_size_ = 0U;
    ErrorCode settlement_result_ = ErrorCode::OK;  ///< 本次结束结果 / Settlement result.
    /// 进入作用域前当前队头是否已被部分消费 / Whether the front was already partial.
    const bool partial_;
    /// 是否已调用出队方法，包括零进展 / Whether an action was used, even if zero.
    bool action_used_ = false;
  };

  /**
   * @brief 合并多次写入的流接口 / Stream interface for batched writes.
   *
   * 实现置于 write_port.cpp。
   * Implemented out-of-line in write_port.cpp.
   *
   * 取得写入权后，各次 Write 直接复制到端口队列；Commit 或析构提交整个批次。
   * 普通后端在提交后才可消费本批次，Pipe 读端可在提交前读到已追加的字节。
   * Once acquired, each Write copies into the port queue. Commit or destruction
   * submits the batch. Queued backends consume it only after submission; Pipe readers
   * may consume appended bytes before submission.
   *
   * @pre 仅在线程中使用。同一 Stream 的成员调用及析构不得并发或重入。
   *      Task-only. Calls and destruction on one Stream must not overlap or reenter.
   * @note 提交后可再次 Acquire 或 Write 开始新批次；各批次沿用构造时的完成回调。持权空
   *       批次内联 `Commit()`（或析构）使用 `in_isr = false`；未持权时 `Commit()` 为空
   *       操作且不触发回调；已入队批次的完成回调沿用消费方 `GetWriteQueue(in_isr)` 的上
   *       下文。`Commit()` 仅返回准入结果，不阻塞等待完成。
   *       After submission, Acquire or Write starts a new batch reusing the callback.
   *       Owned empty-batch inline `Commit()` (or destruction) uses `in_isr = false`;
   *       unowned `Commit()` is a no-op without callback; queued batches run their
   *       callback in the consumer's `GetWriteQueue(in_isr)` context. `Commit()` returns
   *       admission status only and does not block for completion.
   */
  class Stream
  {
   public:
    /**
     * @brief 由端口指针构造流 / Construct a stream from a port pointer.
     * @param port 目标写端口 / Target write port.
     * @param done 每个批次使用的完成回调 / Completion callback reused for each batch.
     * @param auto_acquire 是否在构造时尝试取得写入权 / Whether to try acquiring on init.
     */
    explicit Stream(WritePort* port, Callback<ErrorCode> done = {},
                    bool auto_acquire = true);

    /**
     * @brief 由端口引用构造流 / Construct a stream from a port reference.
     * @param port 目标写端口 / Target write port.
     * @param done 每个批次使用的完成回调 / Completion callback reused for each batch.
     * @param auto_acquire 是否在构造时尝试取得写入权 / Whether to try acquiring on init.
     */
    explicit Stream(WritePort& port, Callback<ErrorCode> done = {},
                    bool auto_acquire = true);

    Stream(const Stream&) = delete;
    Stream& operator=(const Stream&) = delete;
    Stream(Stream&&) = delete;
    Stream& operator=(Stream&&) = delete;

    /// 提交剩余批次并结束流 / Submit any remaining batch and destroy the stream.
    ~Stream();

    /**
     * @brief 尝试取得端口写入权 / Try to acquire producer access.
     * @return 成功或已持有返回 OK；端口为空返回 PTR_NULL，不支持写入返回 NOT_SUPPORT，
     *         生产者状态被占用返回 BUSY，请求队列无空位时归还生产者并返回 FULL。
     *         OK when acquired or owned; PTR_NULL for null port, NOT_SUPPORT when
     *         unavailable, BUSY if occupied, FULL (releasing producer) if no slot.
     */
    [[nodiscard]] ErrorCode Acquire();

    /**
     * @brief 向当前批次追加数据 / Append data to the current batch.
     * @param data 数据源和字节数 / Source buffer and byte count.
     * @return 全部追加返回 OK；空间不足返回 FULL，保留已有批次。
     *         OK if fully appended; FULL leaves prior appends intact.
     */
    [[nodiscard]] ErrorCode Write(ConstRawData data);

    /**
     * @brief 向当前批次追加文本 / Append text to the current batch.
     * @param text 待复制的文本，不附加结束符 / Text to copy without an added terminator.
     * @return 同 Write(ConstRawData) / Same results as Write(ConstRawData).
     */
    [[nodiscard]] ErrorCode Write(std::string_view text)
    {
      return Write(ConstRawData{text.data(), text.size()});
    }

    /// 尝试追加数据并返回流引用 / Try to append data and return this stream.
    Stream& operator<<(const ConstRawData& data);

    /**
     * @brief 提交批次并释放写入权 / Submit the batch and release producer access.
     * @return 未持有写入权时为空操作，直接返回 OK 且不触发回调；持权非空批次仅返回准入
     *         结果（不阻塞等待完成）；持权空批次释放后同步触发 `done(OK)` 并返回 OK。
     *         No-op returning OK without invoking `done` when producer access is not
     *         owned; admission status only for owned nonempty batches (non-blocking);
     *         owned empty batches release and run `done(OK)` inline before returning OK.
     */
    [[nodiscard]] ErrorCode Commit();

    /// 获取当前批次可追加的空间 / Get current free space while owning the port.
    [[nodiscard]] size_t EmptySize() const;

   private:
    /// 释放未追加字节的写入权 / Release producer access when no bytes are buffered.
    void Release();
    /// 清空批次记账后提交 / Clear batch bookkeeping, then submit via the port.
    [[nodiscard]] ErrorCode SubmitBuffered();
    /// 完成空批次通知 / Complete an empty batch notification.
    void CompleteEmpty();

    WritePort* port_ = nullptr;  ///< 借用的写端口 / Borrowed write port.
    Callback<ErrorCode> done_;  ///< 每批次使用的完成回调 / Per-batch completion callback.
    size_t buffered_size_ = 0U;  ///< 本批次累计追加字节数 / Bytes appended in this batch.
    bool owns_port_ = false;     ///< 是否持有 LOCKED 写入权 / Whether holding LOCKED.
  };

  /**
   * @brief 构造写端口并分配队列 / Construct a write port and allocate its queues.
   * @param queue_size 请求队列容量；`buffer_size > 0`
   * 时正数采用后端逐请求完成模式，零采用 Pipe
   * 使用的入队即完成模式（不分配请求队列）。无论 `buffer_size` 是否为零，均须 不超过 2^31
   * - 1。 Request capacity; when `buffer_size > 0`, positive selects queued completion
   *        and zero selects Pipe admission completion (no metadata queue). Validated
   *        against the 2^31 - 1 maximum regardless of `buffer_size`.
   * @param buffer_size 字节队列容量；零表示禁用写端口，字节队列与请求队列均不分配。
   *        Byte queue capacity; zero disables the write port and allocates neither
   *        payload nor request storage.
   */
  WritePort(size_t queue_size = 3U, size_t buffer_size = 128U);
  ~WritePort() = default;

  /// 获取字节队列当前空闲空间 / Get current byte queue free space.
  [[nodiscard]] size_t EmptySize() const;
  /// 获取字节队列当前数据量 / Get current byte queue occupancy.
  [[nodiscard]] size_t Size() const;
  /// 获取字节队列总容量 / Get total byte queue capacity.
  [[nodiscard]] size_t Capacity() const;
  /// 检查端口是否支持写入 / Check whether the port supports writes.
  [[nodiscard]] bool Writable() const;
  /// 绑定写入进度通知函数 / Bind the write progress notification function.
  WritePort& operator=(WriteFun fun);
  /// 获取已提交队头的出队接口 / Obtain a consumer interface for the released front.
  [[nodiscard]] WriteQueue GetWriteQueue(bool in_isr = false);

  /**
   * @brief 提交异步写请求 / Submit an asynchronous write request.
   * @param data 数据源和字节数；接纳时在本次调用内完整复制到队列。
   *        Source and byte count; admitted bytes are fully copied during this call.
   * @param done 完成回调；零长度和 Pipe 模式在返回前同步触发。
   *        Completion callback; zero-size and Pipe writes complete inline.
   * @param in_isr 当前调用是否位于中断 / Whether this call is in an ISR.
   * @return 准入结果：OK、NOT_SUPPORT、BUSY 或 FULL。
   *         Admission result: OK, NOT_SUPPORT, BUSY, or FULL.
   */
  ErrorCode operator()(ConstRawData data, Callback<ErrorCode> done = {},
                       bool in_isr = false);

 private:
  /// 普通后端的请求队列；Pipe 入队即完成或零容量禁用时为空 / Metadata queue; null for
  /// Pipe admission or zero-capacity disabled ports.
  SPSCQueue<Request>* queue_requests_ = nullptr;
  /// 写端口分配、Pipe 读端借用的字节队列 / Allocated queue, borrowed by a Pipe reader.
  SPSCQueue<uint8_t>* queue_data_ = nullptr;
  /// 构造时绑定的后端进度通知 / Backend progress notification bound during construction.
  WriteFun write_fun_ = nullptr;
  /// 阶段与已发布 FIFO 前缀请求数 / Phase and released FIFO prefix count.
  std::atomic<uint32_t> state_{static_cast<uint32_t>(Phase::IDLE)};
  /// 唯一后端消费者维护的剩余量 / Remainder maintained by the sole backend consumer.
  size_t front_remaining_ = 0U;
};

}  // namespace LibXR
