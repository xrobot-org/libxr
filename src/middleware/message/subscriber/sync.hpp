#pragma once

#include "../topic.hpp"

namespace LibXR
{
/// @brief 同步订阅者挂在 topic 上的数据块 / Data block for one synchronous subscriber
struct Topic::SyncBlock : public SuberBlock
{
  /**
   * @brief 同步等待状态（`WAIT_CLAIMED` 保留超时边界的唤醒直到消费信号量） /
   *        Sync wait state (`WAIT_CLAIMED` reserves boundary wakeup until consumed)
   */
  enum WaitState : uint32_t
  {
    WAIT_IDLE = 0,    ///< 无挂起等待 / No pending wait
    WAITING = 1,      ///< 等待中 / Waiter pending
    WAIT_CLAIMED = 2  ///< 唤醒已归刚超时的等待者 / Reserved for timed-out waiter
  };

  /// @brief 构造同步订阅块 / Construct sync subscriber block
  SyncBlock(void* dst, void (*copy_fn)(void*, void*))
      : SuberBlock(SuberType::SYNC), buff_addr(dst), copy_payload(copy_fn), timestamp(0)
  {
  }

  void* buff_addr;  ///< 接收缓冲区地址 / Destination receive buffer
  void (*copy_payload)(void* dst,
                       void* payload_addr);  ///< 类型化拷贝适配函数 / Typed copy adapter
  MicrosecondTimestamp timestamp;            ///< 最近消息时间戳 / Latest timestamp
  std::atomic<uint32_t> wait_state = WAIT_IDLE;  ///< 等待状态 / Wait state
  Semaphore sem;                                 ///< 唤醒信号量 / Wakeup semaphore
};

/**
 * @brief 同步阻塞订阅者（直接写入调用方提供的 `data`） / Synchronous blocking
 *        subscriber (writes directly into caller-owned `data`)
 * @tparam Data 订阅数据类型 / Subscribed data type
 */
template <typename Data>
class Topic::SyncSubscriber
{
 public:
  /**
   * @brief 按主题名构造同步订阅者（初始化期动态分配，应长期存在） / Construct by
   *        topic name (init-time allocation; long-lived)
   * @pre `data` 须至少活到订阅者不再使用为止 / `data` must outlive subscriber use
   */
  SyncSubscriber(const char* name, Data& data, Domain* domain = nullptr)
      : SyncSubscriber(Topic(WaitTopic(name, UINT32_MAX, domain)), data)
  {
  }

  /**
   * @brief 按 `Topic` 构造同步订阅者（初始化期动态分配，应长期存在） / Construct from
   *        `Topic` (init-time allocation; long-lived)
   * @pre `data` 须至少活到订阅者不再使用为止 / `data` must outlive subscriber use
   */
  SyncSubscriber(Topic topic, Data& data)
  {
    Topic::CheckSubscriberType<Data>(topic);

    block_ = new SyncBlock(&data, &Topic::CopyPayload<Data>);
    topic.block_->subers.Add(*block_);
  }

  SyncSubscriber(const SyncSubscriber& other) = delete;
  SyncSubscriber& operator=(const SyncSubscriber& other) = delete;

  /// @brief 移动构造（只转移句柄，底层订阅块仍留在 topic 链表） / Move-construct
  /// (transfers handle only; block stays registered)
  SyncSubscriber(SyncSubscriber&& other) noexcept : block_(other.block_)
  {
    other.block_ = nullptr;
  }

  /// @brief 移动赋值（只改句柄指向，不注销旧块） / Move-assign (rebinds handle; does
  /// not unregister old block)
  SyncSubscriber& operator=(SyncSubscriber&& other) noexcept
  {
    if (this != &other)
    {
      block_ = other.block_;
      other.block_ = nullptr;
    }
    return *this;
  }

  /**
   * @brief 等待接收数据（单等待者，已有等待者时返回 `BUSY`） / Wait for data (single
   *        waiter; returns `BUSY` if already waiting)
   * @note 超时边界若发布方先抢占 `WAIT_CLAIMED`，则由本次 `Wait()` 消费并返回 `OK` /
   *       On a timeout boundary, if the publisher wins the `WAIT_CLAIMED` state race,
   *       this `Wait()` claims the message and returns `OK`
   */
  ErrorCode Wait(uint32_t timeout = UINT32_MAX)
  {
    ASSERT(block_ != nullptr);

    uint32_t expected = SyncBlock::WAIT_IDLE;
    if (!block_->wait_state.compare_exchange_strong(expected, SyncBlock::WAITING,
                                                    std::memory_order_acq_rel,
                                                    std::memory_order_acquire))
    {
      return ErrorCode::BUSY;
    }

    auto wait_ans = block_->sem.Wait(timeout);
    if (wait_ans == ErrorCode::OK)
    {
      block_->wait_state.store(SyncBlock::WAIT_IDLE, std::memory_order_release);
      return ErrorCode::OK;
    }

    expected = SyncBlock::WAITING;
    if (block_->wait_state.compare_exchange_strong(expected, SyncBlock::WAIT_IDLE,
                                                   std::memory_order_acq_rel,
                                                   std::memory_order_acquire))
    {
      return wait_ans;
    }

    DEV_ASSERT(block_->wait_state.load(std::memory_order_acquire) ==
               SyncBlock::WAIT_CLAIMED);

    Detail::WaitClaimedNotification(block_->sem);
    block_->wait_state.store(SyncBlock::WAIT_IDLE, std::memory_order_release);
    return ErrorCode::OK;
  }

  /// @brief 获取最近消息时间戳 / Get latest message timestamp
  MicrosecondTimestamp GetTimestamp() const { return block_->timestamp; }

  SyncBlock* block_ = nullptr;  ///< 订阅者数据块 / Subscriber data block.
};
}  // namespace LibXR
