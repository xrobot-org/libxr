#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>

#include "libxr_def.hpp"

namespace LibXR
{
/**
 * @class SPSCQueueBase
 * @brief 单生产者单消费者字节队列内核 / Single-producer single-consumer byte-queue core
 *
 * 这个内核只负责 SPSC ring 的索引推进、容量判断与原始字节存储，不包含多消费者
 * 抢占逻辑，也不暴露任何 CAS 路径。上层 `SPSCQueue<Data>` 只负责把具体类型
 * `Data` 映射到这些字节槽位。
 *
 * This core contains only the SPSC ring progression, capacity checks, and raw
 * byte storage. It does not include any multi-consumer claiming logic or expose
 * any CAS-based path. The upper `SPSCQueue<Data>` wrapper is responsible only
 * for mapping the concrete `Data` type onto these byte slots.
 */
class alignas(LibXR::CONCURRENCY_ALIGNMENT) SPSCQueueBase
{
 public:
  using IndexType = size_t;  ///< 环形缓冲区索引类型 / Ring-buffer index type.

  /**
   * @brief 构造 SPSC 字节队列内核 / Construct the SPSC byte-queue core
   * @param element_size 单个 payload 的字节数 / Byte size of one payload
   * @param capacity 队列容量 / Queue capacity
   */
  SPSCQueueBase(size_t element_size, size_t capacity);

  /**
   * @brief 构造 SPSC 字节队列内核并指定元素对齐 / Construct the SPSC byte-queue core
   *        with explicit element alignment
   * @param element_size 单个 payload 的字节数 / Byte size of one payload
   * @param element_align 单个 payload 的对齐要求（须为 2 的幂且不超过
   *        `alignof(std::max_align_t)`）/ Alignment requirement of one payload (must be a
   *        power of two and at most `alignof(std::max_align_t)`)
   * @param capacity 队列容量 / Queue capacity
   */
  SPSCQueueBase(size_t element_size, size_t element_align, size_t capacity);

  /**
   * @brief 析构 SPSC 字节队列内核 / Destroy the SPSC byte-queue core
   */
  ~SPSCQueueBase();

  /**
   * @brief 按字节入队一个 payload / Enqueue one payload by bytes
   * @param value 指向待入队 payload 的指针 / Pointer to the payload to enqueue
   * @return 成功返回 `ErrorCode::OK`；队列满返回 `ErrorCode::FULL`；空指针返回
   *         `ErrorCode::PTR_NULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::FULL` when
   *         the queue is full; returns `ErrorCode::PTR_NULL` when `value` is null
   */
  ErrorCode PushBytes(const void* value);

  /**
   * @brief 按字节出队一个 payload；传空指针时仅丢弃队头元素
   *        / Dequeue one payload by bytes; pass null to discard the front item only
   * @param value 用于接收 payload 的缓冲区；传 `nullptr` 时仅丢弃
   *        / Buffer that receives the payload; pass `nullptr` to discard only
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         the queue is empty
   */
  ErrorCode PopBytes(void* value = nullptr);

  /**
   * @brief 按字节查看一个队头 payload 但不出队 / Peek one front payload by bytes without
   *        dequeuing it
   * @param value 用于接收 payload 的缓冲区 / Buffer that receives the payload
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`；空指针返回
   *         `ErrorCode::PTR_NULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         the queue is empty; returns `ErrorCode::PTR_NULL` when `value` is null
   */
  ErrorCode PeekBytes(void* value);

  /**
   * @brief 按字节批量入队多个 payload / Enqueue multiple payloads by bytes
   * @param data 指向 payload 数组的字节指针 / Byte pointer to the payload array
   * @param count payload 个数 / Number of payloads
   * @return 成功返回 `ErrorCode::OK`；队列满返回 `ErrorCode::FULL`；
   *         `count` 不为 0 且 `data` 为空时返回 `ErrorCode::PTR_NULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::FULL` when the queue
   *         is full; returns `ErrorCode::PTR_NULL` when `data` is null and `count`
   *         is not 0
   */
  ErrorCode PushBatchBytes(const void* data, size_t count);

  /**
   * @brief 通过一次双 span 回调生产 payload 前缀 / Produce a payload prefix through one
   *        two-span writer callback.
   * @tparam Writer 写入器类型 / Writer callback type.
   * @param limit 最多提供的 payload 个数 / Maximum number of offered payloads.
   * @param writer 接收两段存储和元素数，返回已写入的前缀个数 /
   *        Receives two storage pointers and element counts; returns the written prefix
   *        count.
   * @return 实际发布到队列的 payload 个数 / Number of payloads published to the queue.
   * @pre 队列只有一个 producer；回调期间不得重入同侧操作或 Reset /
   *      The queue has one producer; no same-side operation or Reset during the callback.
   * @note 可提供数量为零时不调用回调；第二段为空时指针为 `nullptr`，所有指针只在回调期间
   *       有效 / The callback is skipped when the offered count is zero; an empty second
   *       span is `nullptr`, and all pointers are valid only during the callback.
   */
  template <typename Writer>
  size_t ProduceWithWriter(size_t limit, Writer&& writer)
  {
    if (limit == 0U)
    {
      return 0U;
    }

    const auto current_tail = tail_.load(std::memory_order_relaxed);
    const auto current_head = head_.load(std::memory_order_acquire);
    const size_t capacity = RingCapacity();
    const size_t free_space = (current_tail >= current_head)
                                  ? (capacity - (current_tail - current_head) - 1U)
                                  : (current_head - current_tail - 1U);
    const size_t offered = std::min(limit, free_space);
    if (offered == 0U)
    {
      return 0U;
    }

    const size_t first_count = std::min(offered, capacity - current_tail);
    const size_t second_count = offered - first_count;
    void* const second = second_count == 0U ? nullptr : PayloadPtr(0U);
    const size_t produced =
        writer(PayloadPtr(current_tail), first_count, second, second_count);
    ASSERT(produced <= offered);
    if (produced != 0U)
    {
      tail_.store((current_tail + produced) % capacity, std::memory_order_release);
    }
    return produced;
  }

  /**
   * @brief 按字节批量出队多个 payload / Dequeue multiple payloads by bytes
   * @param data 用于接收 payload 的字节缓冲区；传 `nullptr` 时仅丢弃
   *        / Byte buffer receiving payloads; pass `nullptr` to discard only
   * @param count payload 个数 / Number of payloads
   * @return 成功返回 `ErrorCode::OK`；元素不足返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         there are not enough payloads available
   */
  ErrorCode PopBatchBytes(void* data, size_t count);

  /**
   * @brief 通过一次双 span 回调消费 payload 前缀 / Consume a payload prefix through one
   *        two-span reader callback.
   * @tparam Reader 读取器类型 / Reader callback type.
   * @param limit 最多提供的 payload 个数 / Maximum number of offered payloads.
   * @param reader 接收两段数据和元素数，返回已接受的前缀个数 /
   *        Receives two data pointers and element counts; returns the accepted prefix
   *        count.
   * @return 实际从队列移除的 payload 个数 / Number of payloads removed from the queue.
   * @pre 队列只有一个 consumer；回调期间不得重入同侧操作或 Reset /
   *      The queue has one consumer; no same-side operation or Reset during the callback.
   * @note 可提供数量为零时不调用回调；返回值不得超过可提供数量；所有指针只在回调期间有效
   *       / The callback is skipped when the offered count is zero and must return no
   *       more than the offered count; all pointers are valid only during the callback.
   */
  template <typename Reader>
  size_t ConsumeWithReader(size_t limit, Reader&& reader)
  {
    if (limit == 0U)
    {
      return 0U;
    }

    const auto current_head = head_.load(std::memory_order_relaxed);
    const auto current_tail = tail_.load(std::memory_order_acquire);
    const size_t capacity = RingCapacity();
    const size_t available = (current_tail >= current_head)
                                 ? (current_tail - current_head)
                                 : (capacity - current_head + current_tail);
    const size_t offered = std::min(limit, available);
    if (offered == 0U)
    {
      return 0U;
    }

    const size_t first_count = std::min(offered, capacity - current_head);
    const size_t second_count = offered - first_count;
    const void* const second = second_count == 0U ? nullptr : PayloadPtr(0U);
    const size_t accepted =
        reader(PayloadPtr(current_head), first_count, second, second_count);
    ASSERT(accepted <= offered);
    if (accepted != 0U)
    {
      head_.store((current_head + accepted) % capacity, std::memory_order_release);
    }
    return accepted;
  }

  /**
   * @brief 按字节批量查看多个 payload 但不出队
   *        / Peek multiple payloads by bytes without dequeuing them
   * @param data 用于接收 payload 的字节缓冲区 / Byte buffer receiving payloads
   * @param count payload 个数 / Number of payloads
   * @return 成功返回 `ErrorCode::OK`；元素不足返回 `ErrorCode::EMPTY`；
   *         `count` 不为 0 且 `data` 为空时返回 `ErrorCode::PTR_NULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when there are
   *         not enough payloads available; returns `ErrorCode::PTR_NULL` when `data` is
   *         null and `count` is not 0
   */
  ErrorCode PeekBatchBytes(void* data, size_t count);

  /**
   * @brief 从 consumer 侧丢弃当前可见的全部 payload / Discard all currently available
   *        payloads from the consumer side
   *
   * 本方法读取 producer 已发布的 tail 快照，并将 consumer head 推进到该位置；不会
   * 写入 tail，因此单个 producer 可以继续运行。与该快照并发发布的 payload 可能被
   * 丢弃，也可能保留。
   *
   * This method snapshots the producer-published tail and advances the consumer
   * head to it. It never writes tail, so the single producer may continue.
   * Payloads published concurrently with the snapshot may be discarded or retained.
   */
  void Reset();

  /**
   * @brief 获取当前已用元素数 / Get the current element count
   * @return 当前元素个数 / Current number of stored payloads
   */
  [[nodiscard]] size_t Size() const;

  /**
   * @brief 获取剩余空槽数 / Get the current free-slot count
   * @return 当前空槽个数 / Current number of free slots
   */
  [[nodiscard]] size_t EmptySize() const;

  /**
   * @brief 获取队列最大容量 / Get the maximum queue capacity
   * @return 队列容量 / Queue capacity
   */
  [[nodiscard]] size_t MaxSize() const { return capacity_; }

 private:
  size_t ComputePayloadBytes() const;
  void InitStoragePlain();
  void InitStorageAligned();

  std::byte* PayloadPtr(IndexType index) { return payloads_ + index * payload_stride_; }

  const std::byte* PayloadPtr(IndexType index) const
  {
    return payloads_ + index * payload_stride_;
  }

  void CopyIntoRing(IndexType start, const std::byte* src, size_t count);
  void CopyFromRing(IndexType start, std::byte* dst, size_t count) const;

  size_t RingCapacity() const { return capacity_ + 1; }
  IndexType Increment(IndexType index) const { return (index + 1) % RingCapacity(); }

  SPSCQueueBase(const SPSCQueueBase&) = delete;
  SPSCQueueBase& operator=(const SPSCQueueBase&) = delete;
  SPSCQueueBase(SPSCQueueBase&&) = delete;
  SPSCQueueBase& operator=(SPSCQueueBase&&) = delete;

  const size_t element_size_;    ///< 单个 payload 的字节数 / Byte size of one payload.
  const size_t capacity_;        ///< 队列容量 / Queue capacity.
  const size_t payload_stride_;  ///< 相邻 payload 槽位之间的步长 / Byte stride between
                                 ///< adjacent payload slots.
  std::byte* payloads_;          ///< payload 字节缓冲区 / Byte buffer storing payloads.
  const bool aligned_payload_alloc_;  ///< 是否采用过对齐 payload 分配 / Whether
                                      ///< payloads_ uses over-aligned allocation.

  alignas(LibXR::CONCURRENCY_ALIGNMENT) std::atomic<
      IndexType> head_;  ///< 下一个待出队的环形下标 / Next ring index to dequeue.
  alignas(LibXR::CONCURRENCY_ALIGNMENT) std::atomic<
      IndexType> tail_;  ///< 下一个待入队的环形下标 / Next ring index to enqueue.
};

static_assert(alignof(SPSCQueueBase) <= sizeof(void*) ||
              alignof(SPSCQueueBase) > __STDCPP_DEFAULT_NEW_ALIGNMENT__);
}  // namespace LibXR
