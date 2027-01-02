#pragma once

#include <cstddef>
#include <type_traits>

#include "spsc_queue_base.hpp"

namespace LibXR
{
/**
 * @brief 单生产者单消费者无锁队列（按字节搬运 `Data`，不管理对象构造/析构） /
 *        SPSC lock-free queue (byte-moves `Data`, does not manage object lifetime)
 * @tparam Data 队列元素类型 / Queue element type
 */
template <typename Data>
class SPSCQueue final : public SPSCQueueBase
{
 public:
  static_assert(alignof(Data) <= alignof(std::max_align_t),
                "SPSCQueue does not support over-aligned payload types");

  using ValueType = Data;  ///< 队列元素类型 / Queue element type

  /// @brief 构造 SPSC 队列（含构造期动态分配） / Construct SPSC queue (allocates at
  /// construction)
  explicit SPSCQueue(size_t length)
      : SPSCQueue(length, std::bool_constant<(alignof(Data) > sizeof(void*))>{})
  {
    static_assert(alignof(SPSCQueue) == alignof(SPSCQueueBase));
  }

  /// @brief 析构 SPSC 队列 / Destroy SPSC queue
  ~SPSCQueue() = default;

  /// @brief 入队一个元素，返回 `OK`/`FULL` / Push one item, returns `OK`/`FULL`
  ErrorCode Push(const Data& item) { return SPSCQueueBase::PushBytes(&item); }

  /// @brief 出队一个元素，返回 `OK`/`EMPTY` / Pop one item, returns `OK`/`EMPTY`
  ErrorCode Pop(Data& item) { return SPSCQueueBase::PopBytes(&item); }

  /// @brief 丢弃队头元素，返回 `OK`/`EMPTY` / Discard front item, returns `OK`/`EMPTY`
  ErrorCode Pop() { return SPSCQueueBase::PopBytes(nullptr); }

  /// @brief 查看队头元素但不出队，返回 `OK`/`EMPTY` / Peek front item, returns
  /// `OK`/`EMPTY`
  ErrorCode Peek(Data& item) { return SPSCQueueBase::PeekBytes(&item); }

  /// @brief 批量入队多个元素，返回 `OK`/`FULL` / Batch-push items, returns `OK`/`FULL`
  ErrorCode PushBatch(const Data* data, size_t size)
  {
    return SPSCQueueBase::PushBatchBytes(data, size);
  }

  /**
   * @brief 通过一次双 span 回调生产 payload 前缀 / Produce a payload prefix through one
   *        two-span writer callback.
   * @tparam Writer 写入器类型 / Writer callback type.
   * @param limit 最多提供的 payload 个数 / Maximum number of offered payloads.
   * @param writer 签名为 `size_t(Data*, size_t, Data*, size_t)`，返回已写入的前缀个数 /
   *        Callback with signature `size_t(Data*, size_t, Data*, size_t)`; returns the
   *        written prefix count.
   * @return 实际发布到队列的 payload 个数 / Number of payloads published to the queue.
   * @pre 队列只有一个 producer；回调期间不得重入同侧操作或 Reset /
   *      The queue has one producer; no same-side operation or Reset during the callback.
   * @note 没有可用空间或 `limit == 0` 时不调用回调；回调指针只在调用期间有效 /
   *       The callback is skipped when no space is available or `limit == 0`; pointers
   *       are valid only during the callback.
   */
  template <typename Writer>
  size_t ProduceWithWriter(size_t limit, Writer&& writer)
  {
    static_assert(std::is_trivially_copyable_v<Data>);
    static_assert(std::is_trivially_destructible_v<Data>);
    return SPSCQueueBase::ProduceWithWriter(
        limit,
        [&](void* first, size_t first_size, void* second, size_t second_size) -> size_t
        {
          return writer(static_cast<Data*>(first), first_size, static_cast<Data*>(second),
                        second_size);
        });
  }

  /**
   * @brief 通过一次双 span 回调消费 payload 前缀 / Consume a payload prefix through one
   *        two-span reader callback.
   * @tparam Reader 读取器类型 / Reader callback type.
   * @param limit 最多提供的 payload 个数 / Maximum number of offered payloads.
   * @param reader 签名为 `size_t(const Data*, size_t, const Data*, size_t)`，返回已接受的
   *        前缀个数 / Callback with signature `size_t(const Data*, size_t, const Data*,
   *        size_t)`; returns the accepted prefix count.
   * @return 实际从队列移除的 payload 个数 / Number of payloads removed from the queue.
   * @pre 队列只有一个 consumer；回调期间不得重入同侧操作或 Reset /
   *      The queue has one consumer; no same-side operation or Reset during the callback.
   * @note 没有可用数据或 `limit == 0` 时不调用回调；回调指针只在调用期间有效 /
   *       The callback is skipped when no data is available or `limit == 0`; pointers are
   *       valid only during the callback.
   */
  template <typename Reader>
  size_t ConsumeWithReader(size_t limit, Reader&& reader)
  {
    static_assert(std::is_trivially_copyable_v<Data>);
    static_assert(std::is_trivially_destructible_v<Data>);
    return SPSCQueueBase::ConsumeWithReader(
        limit,
        [&](const void* first, size_t first_size, const void* second,
            size_t second_size) -> size_t
        {
          return reader(static_cast<const Data*>(first), first_size,
                        static_cast<const Data*>(second), second_size);
        });
  }

  /// @brief 批量出队多个元素，返回 `OK`/`EMPTY` / Batch-pop items, returns `OK`/`EMPTY`
  ErrorCode PopBatch(Data* data, size_t size)
  {
    return SPSCQueueBase::PopBatchBytes(data, size);
  }

  /// @brief 批量查看多个元素但不出队，返回 `OK`/`EMPTY` / Batch-peek items without
  /// popping, returns `OK`/`EMPTY`
  ErrorCode PeekBatch(Data* data, size_t size)
  {
    return SPSCQueueBase::PeekBatchBytes(data, size);
  }

  /// @brief 从 consumer 侧丢弃当前可见全部元素 / Discard available items from consumer
  /// side
  void Reset() { SPSCQueueBase::Reset(); }

 private:
  SPSCQueue(size_t length, std::false_type) : SPSCQueueBase(sizeof(Data), length) {}

  SPSCQueue(size_t length, std::true_type)
      : SPSCQueueBase(sizeof(Data), alignof(Data), length)
  {
  }
};
}  // namespace LibXR
