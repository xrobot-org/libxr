#pragma once

#include <cstddef>
#include <type_traits>

#include "spsc_queue_base.hpp"

namespace LibXR
{
/**
 * @class SPSCQueue
 * @brief 单生产者单消费者无锁队列 / Single-producer single-consumer lock-free queue.
 *
 * 模板壳只把 `Data` 映射为固定大小的字节 payload 并复用 `SPSCQueueBase`，
 * 不在队列内部管理 `Data` 对象生命周期。调用方必须保证 payload 可以按该
 * 项目的队列契约进行字节搬运。
 *
 * This template wrapper maps `Data` to a fixed-size byte payload and reuses
 * `SPSCQueueBase`. It does not manage `Data` object lifetime inside the queue.
 * The caller must ensure that the payload is valid for this project's
 * byte-moving queue contract.
 *
 * @tparam Data 队列存储的数据类型 / Queue element type.
 */
template <typename Data>
class SPSCQueue final : public SPSCQueueBase
{
 public:
  static_assert(alignof(Data) <= alignof(std::max_align_t),
                "SPSCQueue does not support over-aligned payload types");

  using ValueType = Data;  ///< 队列元素类型 / Queue element type.

  /**
   * @brief 构造一个 SPSC 队列 / Construct one SPSC queue.
   * @param length 队列容量 / Queue capacity.
   *
   * @note 包含动态内存分配 / Contains dynamic memory allocation.
   */
  explicit SPSCQueue(size_t length)
      : SPSCQueue(length, std::bool_constant<(alignof(Data) > sizeof(void*))>{})
  {
    static_assert(alignof(SPSCQueue) == alignof(SPSCQueueBase));
  }

  /**
   * @brief 析构一个 SPSC 队列 / Destroy one SPSC queue.
   */
  ~SPSCQueue() = default;

  /**
   * @brief 推入一个强类型元素 / Push one typed element.
   * @param item 待入队元素 / Element to enqueue.
   * @return 成功返回 `ErrorCode::OK`；队列满返回 `ErrorCode::FULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::FULL` when the
   *         queue is full
   */
  ErrorCode Push(const Data& item) { return SPSCQueueBase::PushBytes(&item); }

  /**
   * @brief 弹出一个强类型元素 / Pop one typed element.
   * @param item 用于接收出队元素的引用 / Reference receiving the dequeued element.
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when the
   *         queue is empty
   */
  ErrorCode Pop(Data& item) { return SPSCQueueBase::PopBytes(&item); }

  /**
   * @brief 丢弃一个队头元素 / Discard one front element.
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when the
   *         queue is empty
   */
  ErrorCode Pop() { return SPSCQueueBase::PopBytes(nullptr); }

  /**
   * @brief 查看一个队头 payload 但不出队 / Peek one front payload without dequeuing it.
   * @param item 用于接收 payload / Receives the peeked payload.
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         the queue is empty
   */
  ErrorCode Peek(Data& item) { return SPSCQueueBase::PeekBytes(&item); }

  /**
   * @brief 批量推入多个 payload / Push multiple payloads into the queue.
   * @param data payload 数组指针 / Pointer to the payload array.
   * @param size payload 个数 / Number of payloads.
   * @return 成功返回 `ErrorCode::OK`；队列满返回 `ErrorCode::FULL`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::FULL` when
   *         the queue is full
   */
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

  /**
   * @brief 批量弹出多个 payload / Pop multiple payloads from the queue.
   * @param data 用于接收 payload 的数组 / Array receiving dequeued payloads.
   * @param size payload 个数 / Number of payloads.
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         the queue does not contain enough payloads
   */
  ErrorCode PopBatch(Data* data, size_t size)
  {
    return SPSCQueueBase::PopBatchBytes(data, size);
  }

  /**
   * @brief 批量查看多个 payload 但不出队 / Peek multiple payloads without dequeuing them.
   * @param data 用于接收 payload 的数组 / Array receiving peeked payloads.
   * @param size payload 个数 / Number of payloads.
   * @return 成功返回 `ErrorCode::OK`；队列空返回 `ErrorCode::EMPTY`
   *         Returns `ErrorCode::OK` on success; returns `ErrorCode::EMPTY` when
   *         the queue does not contain enough payloads
   */
  ErrorCode PeekBatch(Data* data, size_t size)
  {
    return SPSCQueueBase::PeekBatchBytes(data, size);
  }

  /**
   * @brief 从 consumer 侧丢弃当前可见的全部 payload / Discard currently available
   *        payloads from the consumer side
   */
  void Reset() { SPSCQueueBase::Reset(); }

 private:
  SPSCQueue(size_t length, std::false_type) : SPSCQueueBase(sizeof(Data), length) {}

  SPSCQueue(size_t length, std::true_type)
      : SPSCQueueBase(sizeof(Data), alignof(Data), length)
  {
  }
};
}  // namespace LibXR
