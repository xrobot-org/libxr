#pragma once

#if defined(LIBXR_SYSTEM_POSIX_HOST)

#include <fcntl.h>
#include <linux/futex.h>
#include <pthread.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "message.hpp"

namespace LibXR
{
namespace Detail
{
inline std::atomic<uint64_t> g_linux_shm_fork_epoch{1ULL};

inline bool RegisterLinuxShmForkEpochHook()
{
  static std::once_flag once;
  static bool hook_registered = false;
  std::call_once(once,
                 []()
                 {
                   hook_registered =
                       (pthread_atfork(nullptr, nullptr,
                                       []()
                                       {
                                         g_linux_shm_fork_epoch.fetch_add(
                                             1ULL, std::memory_order_relaxed);
                                       }) == 0);
                 });
  return hook_registered;
}

inline uint64_t CurrentLinuxShmForkEpoch()
{
  return g_linux_shm_fork_epoch.load(std::memory_order_relaxed);
}
}  // namespace Detail

/**
 * @enum LinuxSharedSubscriberMode
 * @brief 订阅者接收模式 / Receive mode of a Linux shared subscriber.
 */
enum class LinuxSharedSubscriberMode : uint8_t
{
  BROADCAST_FULL = 0,      ///< 广播到该订阅者，满队列时报错 / Broadcast and fail on full.
  BROADCAST_DROP_OLD = 1,  ///< 广播到该订阅者，满队列时丢最旧 / Broadcast and drop oldest
                           ///< on full.
  BALANCE_RR = 2,          ///< 参与 RR 负载均衡组 / Participate in the RR balanced group.
};

/**
 * @struct LinuxSharedTopicConfig
 * @brief Linux 共享 Topic 的创建配置 / Creation config for Linux shared topics.
 */
struct LinuxSharedTopicConfig
{
  uint32_t slot_num = 64;       ///< 共享 payload 槽位数 / Number of shared payload slots.
  uint32_t subscriber_num = 8;  ///< 最大订阅者数量 / Maximum number of subscribers.
  uint32_t queue_num =
      64;  ///< 每订阅者描述符队列长度 / Descriptor queue length per subscriber.
};

/**
 * @class LinuxSharedTopic
 * @brief Linux 主机进程间共享 Topic / Linux-host shared-memory topic.
 *
 * 该类提供 Linux 主机上的固定大小进程间消息通道，使用共享内存保存 payload，
 * 使用原子变量和 futex 完成发布/接收同步。在 `Webots` 系统配置下仍复用这套实现：
 * 初始化阶段使用挂钟时间限期完成共享内存握手，数据接收等待的超时语义遵循 `Webots`
 * 系统时间。 This class provides a fixed-size host-side IPC topic. Payloads live in
 * shared memory, while publish/receive synchronization is handled with atomics and futex.
 * Under the `Webots` system configuration it still reuses this implementation:
 * initialization handshakes use wall-clock deadlines, while receive wait timeouts follow
 * the `Webots` system time model.
 *
 * @note 同一 `LinuxSharedTopic` 发布者实例上的 `CreateData()` 与 `Publish()`
 *       调用并非并发安全；调用方必须在同一发布者实例上串行执行发布操作。
 *       若发布者进程退出并由新发布者接管同名主题，已附着的旧订阅者与旧句柄仍绑定在
 *       旧映射实例上，不会自动重连到新建共享内存段。
 *       Concurrent `CreateData()` and `Publish()` calls on the same `LinuxSharedTopic`
 *       publisher instance are not thread-safe; callers must serialize publication on a
 *       given publisher instance. If a publisher exits and a new publisher recreates the
 *       same topic name, previously attached subscribers and handles remain bound to the
 *       old mapping and do not automatically reconnect to the new segment.
 *
 * @tparam TopicData 话题数据类型，必须为平凡可拷贝类型。
 * Topic data type, must be trivially copyable.
 */
template <typename TopicData>
class LinuxSharedTopic : public Topic
{
  static_assert(std::is_trivially_copyable<TopicData>::value,
                "LinuxSharedTopic requires trivially copyable data");
  static_assert(std::atomic<uint32_t>::is_always_lock_free,
                "LinuxSharedTopic requires lock-free 32-bit atomics");
  static_assert(std::atomic<uint64_t>::is_always_lock_free,
                "LinuxSharedTopic requires lock-free 64-bit atomics");

  enum class SharedDataState : uint8_t
  {
    EMPTY = 0,
    PUBLISHER = 1,
    SUBSCRIBER = 2,
  };

  enum InitState : uint32_t
  {
    INIT_UNSET = 0,
    INIT_CREATING = 1,
    INIT_READY = 2,
  };

  enum SlotOwnerState : uint32_t
  {
    SLOT_FREE = 0,
    SLOT_PUBLISHER = 1,
  };

  enum SubscriberState : uint32_t
  {
    SUB_FREE = 0,
    SUB_ATTACHING = 1,
    SUB_ACTIVE = 2,
    SUB_DETACHING = 3,
    SUB_RECLAIMING = 4,
  };

  enum DetachedState : uint32_t
  {
    DETACHED_FREE = 0,
    DETACHED_CLAIMING = 1,
    DETACHED_ACTIVE = 2,
  };

  enum class ProcessLiveness : uint8_t
  {
    ALIVE = 0,
    DEAD = 1,
    UNKNOWN = 2,
  };

  struct ProcessIdentity
  {
    uint32_t pid = 0;
    uint64_t starttime = 0;
  };

  struct MappingState;
  struct BorrowGroup;

  struct BorrowSlot
  {
    uint32_t detached_index = UINT32_MAX;
    uint32_t detached_gen = 0;
    uint32_t active_pos = UINT32_MAX;
  };

  struct BorrowGroup
  {
    std::mutex mutex;
    uint32_t subscriber_index = UINT32_MAX;
    uint32_t subscriber_gen = 0;
    uint64_t owner_fork_epoch = 0;
    ProcessIdentity owner_identity = {};
    std::vector<BorrowSlot> slots;
    std::vector<uint32_t> active_slots;
  };

 public:
  class SharedData;
  using Data = SharedData;
  static constexpr const char* DEFAULT_DOMAIN_NAME = "libxr_def_domain";

  /**
   * @class Subscriber
   * @brief 同步订阅者，用于从共享 Topic 中等待并读取消息。
   *        Synchronous subscriber for waiting on and reading messages from a shared
   *        topic.
   *
   * @note 单个 `Subscriber` 实例的 `Wait()` / `Release()` / `Reset()` 须由单消费线程
   *       调用；通过 `Wait(data)` 取得的 `SharedData` 可在按名创建的 `Subscriber` 销毁后
   *       继续存活并被安全移动或读取。基于外部 `LinuxSharedTopic&` 构造的 `Subscriber`
   *       要求外部 `topic` 在 `Subscriber` 存活期间保持有效。
   *       `Wait()` / `Release()` / `Reset()` on a `Subscriber` instance must be called
   *       by a single consumer thread. A `SharedData` obtained from `Wait(data)` may
   *       outlive a name-opened `Subscriber` and still be moved or read safely. A
   *       `Subscriber` bound to an external `LinuxSharedTopic&` requires that `topic` to
   *       outlive the `Subscriber`.
   */
  class Subscriber
  {
   public:
    using Data = SharedData;

    /**
     * @brief 默认构造函数，创建空订阅者。
     * Default constructor creating an empty subscriber.
     */
    Subscriber() = default;

    /**
     * @brief 通过主题名附着并创建订阅者 / Attach and create a subscriber by topic name.
     * @param name 主题名称 / Topic name.
     * @param mode 订阅模式 / Subscriber mode.
     *
     * @note 包含动态内存分配。
     *       Contains dynamic memory allocation.
     */
    explicit Subscriber(const char* name, LinuxSharedSubscriberMode mode =
                                              LinuxSharedSubscriberMode::BROADCAST_FULL)
        : owned_topic_(new LinuxSharedTopic(name))
    {
      if (Attach(*owned_topic_, mode) != ErrorCode::OK)
      {
        delete owned_topic_;
        owned_topic_ = nullptr;
      }
    }

    /**
     * @brief 通过主题名与域名附着并创建订阅者。
     *        Attach and create a subscriber by topic name and domain name.
     * @param name 主题名称 / Topic name.
     * @param domain_name 域名称 / Domain name.
     * @param mode 订阅模式 / Subscriber mode.
     */
    Subscriber(const char* name, const char* domain_name,
               LinuxSharedSubscriberMode mode = LinuxSharedSubscriberMode::BROADCAST_FULL)
        : owned_topic_(new LinuxSharedTopic(name, domain_name))
    {
      if (Attach(*owned_topic_, mode) != ErrorCode::OK)
      {
        delete owned_topic_;
        owned_topic_ = nullptr;
      }
    }

    /**
     * @brief 通过主题名与 Domain 对象附着并创建订阅者。
     *        Attach and create a subscriber by topic name and domain object.
     * @param name 主题名称 / Topic name.
     * @param domain 域对象 / Domain object.
     * @param mode 订阅模式 / Subscriber mode.
     */
    Subscriber(const char* name, Topic::Domain& domain,
               LinuxSharedSubscriberMode mode = LinuxSharedSubscriberMode::BROADCAST_FULL)
        : owned_topic_(new LinuxSharedTopic(name, domain))
    {
      if (Attach(*owned_topic_, mode) != ErrorCode::OK)
      {
        delete owned_topic_;
        owned_topic_ = nullptr;
      }
    }

    /**
     * @brief 基于现有共享 Topic 创建订阅者。
     * Create a subscriber from an existing shared topic.
     * @param topic 已打开的共享 Topic / Opened shared topic.
     * @param mode 订阅模式 / Subscriber mode.
     */
    explicit Subscriber(
        LinuxSharedTopic& topic,
        LinuxSharedSubscriberMode mode = LinuxSharedSubscriberMode::BROADCAST_FULL)
    {
      (void)Attach(topic, mode);
    }

    /**
     * @brief 析构函数，自动释放订阅者占用的状态 / Destructor releasing subscriber state.
     */
    ~Subscriber() { Reset(); }

    Subscriber(const Subscriber&) = delete;
    Subscriber& operator=(const Subscriber&) = delete;

    /**
     * @brief 移动构造函数，转移订阅者所有权。
     *        Move constructor transferring subscriber ownership.
     */
    Subscriber(Subscriber&& other) noexcept { *this = std::move(other); }

    /**
     * @brief 移动赋值运算符，转移订阅者所有权。
     *        Move assignment operator transferring subscriber ownership.
     */
    Subscriber& operator=(Subscriber&& other) noexcept
    {
      if (this == &other)
      {
        return *this;
      }

      Reset();

      topic_ = other.topic_;
      owned_topic_ = other.owned_topic_;
      borrow_group_ = std::move(other.borrow_group_);
      subscriber_index_ = other.subscriber_index_;
      current_slot_index_ = other.current_slot_index_;
      current_sequence_ = other.current_sequence_;
      current_timestamp_ = other.current_timestamp_;

      other.topic_ = nullptr;
      other.owned_topic_ = nullptr;
      other.subscriber_index_ = INVALID_INDEX;
      other.current_slot_index_ = INVALID_INDEX;
      other.current_sequence_ = 0;
      other.current_timestamp_ = MicrosecondTimestamp();
      return *this;
    }

    /**
     * @brief 检查订阅者是否有效 / Checks whether the subscriber is valid.
     * @return true 订阅者有效 / Subscriber is valid.
     * @return false 订阅者无效 / Subscriber is invalid.
     */
    bool Valid() const
    {
      return topic_ != nullptr && subscriber_index_ != INVALID_INDEX &&
             OwnedByCurrentProcess();
    }

    /**
     * @brief 等待一条消息，并把当前订阅者切到该 payload。
     *        Wait for one message and bind the subscriber to that payload.
     * @param timeout_ms 超时时间，默认无限等待。
     * Timeout in milliseconds, default is wait forever.
     * @return 错误码 / Error code indicating the wait result.
     *
     * @note 当 `timeout_ms == UINT32_MAX` 时，若发布者崩溃于队列尾提交与唤醒之间或
     *       永不再发布，等待可能不会返回；需要受发布者掉线约束的场景请使用有限超时。
     *       With `timeout_ms == UINT32_MAX`, waiting may block indefinitely if the
     *       publisher dies before waking or stops publishing; pass a finite timeout
     *       when bounded progress on publisher loss is required.
     */
    ErrorCode Wait(uint32_t timeout_ms = UINT32_MAX)
    {
      if (!Valid())
      {
        return ErrorCode::STATE_ERR;
      }

      const bool has_deadline = (timeout_ms != UINT32_MAX);
      const uint64_t deadline_ms = has_deadline ? (NowMonotonicMs() + timeout_ms) : 0ULL;

      Descriptor desc = {};
      while (true)
      {
        ErrorCode pop_ans =
            topic_->TryPopDescriptor(subscriber_index_, desc, has_deadline, deadline_ms);
        if (pop_ans == ErrorCode::OK)
        {
          Release();
          current_slot_index_ = desc.slot_index;
          current_sequence_ = desc.sequence;
          current_timestamp_ = topic_->mapping_->SlotTimestamp(desc.slot_index);
          return ErrorCode::OK;
        }
        if (pop_ans != ErrorCode::EMPTY)
        {
          return pop_ans;
        }

        uint32_t wait_ms = UINT32_MAX;
        if (has_deadline)
        {
          const uint64_t now_ms = NowMonotonicMs();
          if (now_ms >= deadline_ms)
          {
            return ErrorCode::TIMEOUT;
          }
          wait_ms = static_cast<uint32_t>(deadline_ms - now_ms);
        }

        const ErrorCode wait_ans =
            topic_->WaitReady(topic_->mapping_->subscribers[subscriber_index_], wait_ms);
        if (wait_ans == ErrorCode::OK)
        {
          continue;
        }
        return wait_ans;
      }
    }

    /**
     * @brief 等待一条消息，并通过句柄返回该 payload。
     *        Wait for one message and return the payload through a handle.
     * @param data 输出句柄 / Output data handle.
     * @param timeout_ms 超时时间，默认无限等待。
     * Timeout in milliseconds, default is wait forever.
     * @return 错误码 / Error code indicating the wait result.
     *
     * @note 无限等待语义同 `Wait(uint32_t)`；需要有限等待保障请传入有限超时。
     *       Infinite-wait semantics match `Wait(uint32_t)`; pass a finite timeout if
     *       bounded progress on publisher loss is required.
     */
    ErrorCode Wait(SharedData& data, uint32_t timeout_ms = UINT32_MAX)
    {
      data.Reset();

      if (!Valid())
      {
        return ErrorCode::STATE_ERR;
      }

      const bool has_deadline = (timeout_ms != UINT32_MAX);
      const uint64_t deadline_ms = has_deadline ? (NowMonotonicMs() + timeout_ms) : 0ULL;

      Descriptor desc = {};
      while (true)
      {
        ErrorCode pop_ans =
            topic_->TryPopDescriptor(subscriber_index_, desc, has_deadline, deadline_ms);
        if (pop_ans == ErrorCode::OK)
        {
          {
            std::lock_guard<std::mutex> lock(borrow_group_->mutex);
            BorrowSlot& bslot = borrow_group_->slots[desc.slot_index];
            bslot.detached_index = INVALID_INDEX;
            bslot.detached_gen = 0U;
            bslot.active_pos = static_cast<uint32_t>(borrow_group_->active_slots.size());
            borrow_group_->active_slots.push_back(desc.slot_index);
          }
          data.mapping_ = topic_->mapping_;
          data.borrow_group_ = borrow_group_;
          data.slot_index_ = desc.slot_index;
          data.sequence_ = desc.sequence;
          data.state_ = SharedDataState::SUBSCRIBER;
          return ErrorCode::OK;
        }
        if (pop_ans != ErrorCode::EMPTY)
        {
          return pop_ans;
        }

        uint32_t wait_ms = UINT32_MAX;
        if (has_deadline)
        {
          const uint64_t now_ms = NowMonotonicMs();
          if (now_ms >= deadline_ms)
          {
            return ErrorCode::TIMEOUT;
          }
          wait_ms = static_cast<uint32_t>(deadline_ms - now_ms);
        }

        const ErrorCode wait_ans =
            topic_->WaitReady(topic_->mapping_->subscribers[subscriber_index_], wait_ms);
        if (wait_ans == ErrorCode::OK)
        {
          continue;
        }
        return wait_ans;
      }
    }

    /**
     * @brief 获取当前持有的消息数据指针 / Get the pointer to the currently held payload.
     * @return 当前消息指针；若未持有消息则返回 nullptr。
     *         Pointer to current payload, or nullptr if none is held.
     *
     * @note 广播订阅者共享同一共享内存槽位，订阅端应只读访问返回数据；调用
     *       `Wait()`、`Release()`、`Reset()` 或析构后不得继续解引用该指针。
     *       Broadcast subscribers share the same payload slot, so treat the returned
     *       data as read-only; do not dereference it after `Wait()`, `Release()`,
     *       `Reset()`, or subscriber destruction.
     */
    TopicData* GetData() const
    {
      if (!Valid() || current_slot_index_ == INVALID_INDEX)
      {
        return nullptr;
      }

      return &topic_->mapping_->payloads[current_slot_index_];
    }

    /**
     * @brief 获取当前消息序号 / Get the sequence number of the current message.
     */
    uint64_t GetSequence() const { return current_sequence_; }

    /**
     * @brief 获取当前消息时间戳 / Get the timestamp of the current message.
     */
    MicrosecondTimestamp GetTimestamp() const { return current_timestamp_; }

    /**
     * @brief 获取当前待消费描述符数量 / Get the number of queued pending descriptors.
     */
    uint32_t GetPendingNum() const
    {
      if (!Valid())
      {
        return 0;
      }

      const SubscriberControl& control = topic_->mapping_->subscribers[subscriber_index_];
      const uint64_t raw_head = control.queue_head.load(std::memory_order_acquire);
      const uint64_t head = HeadIndex(raw_head);
      const uint64_t tail = control.queue_tail.load(std::memory_order_acquire);
      if (tail <= head)
      {
        return 0U;
      }
      const uint64_t pending = tail - head;
      const uint64_t max_pending = topic_->mapping_->queue_capacity - 1U;
      return static_cast<uint32_t>(std::min(pending, max_pending));
    }

    /**
     * @brief 获取该订阅者累计丢弃消息数。
     * Get the accumulated drop count of this subscriber.
     */
    uint64_t GetDropNum() const
    {
      if (!Valid())
      {
        return 0;
      }

      return topic_->mapping_->subscribers[subscriber_index_].dropped_messages.load(
          std::memory_order_acquire);
    }

    /**
     * @brief 释放当前持有的消息槽位 / Release the currently held payload slot.
     */
    void Release()
    {
      if (!Valid() || current_slot_index_ == INVALID_INDEX)
      {
        return;
      }

      topic_->mapping_->ClearSubscriberSlotBit(subscriber_index_, current_slot_index_);
      current_slot_index_ = INVALID_INDEX;
      current_sequence_ = 0;
      current_timestamp_ = MicrosecondTimestamp();
    }

    /**
     * @brief 注销订阅者并释放所有持有资源。
     * Unregister the subscriber and release owned resources.
     */
    void Reset()
    {
      if (topic_ == nullptr || subscriber_index_ == INVALID_INDEX)
      {
        return;
      }

      if (OwnedByCurrentProcess() &&
          borrow_group_->owner_identity.pid == static_cast<uint32_t>(getpid()))
      {
        std::shared_ptr<MappingState> mapping = topic_->mapping_;
        if (mapping != nullptr)
        {
          SubscriberControl& control = mapping->subscribers[subscriber_index_];
          uint64_t cur = control.lifecycle.load(std::memory_order_acquire);
          bool entered_detaching = false;
          while (SubStateOf(cur) == SUB_ACTIVE &&
                 SubGenOf(cur) == borrow_group_->subscriber_gen &&
                 SubPidOf(cur) == borrow_group_->owner_identity.pid)
          {
            const uint64_t next = PackLifecycle(SUB_DETACHING, true, SubGenOf(cur),
                                                SubInflightOf(cur), SubPidOf(cur));
            if (control.lifecycle.compare_exchange_weak(
                    cur, next, std::memory_order_acq_rel, std::memory_order_acquire))
            {
              entered_detaching = true;
              break;
            }
          }

          if (entered_detaching)
          {
            while (SubInflightOf(control.lifecycle.load(std::memory_order_acquire)) != 0U)
            {
              if (mapping->PublisherDead())
              {
                break;
              }
              MonotonicTime::BlockingWaitGuard wait_guard;
              (void)wait_guard;
              usleep(10);
            }

            topic_->UnregisterBalancedSubscriber(subscriber_index_);

            Descriptor desc = {};
            while (topic_->TryPopDescriptor(subscriber_index_, desc, false, 0ULL) ==
                   ErrorCode::OK)
            {
              mapping->ClearSubscriberSlotBit(subscriber_index_, desc.slot_index);
            }
            control.queue_head.store(0, std::memory_order_release);
            control.queue_tail.store(0, std::memory_order_release);

            if (current_slot_index_ != INVALID_INDEX)
            {
              mapping->ClearSubscriberSlotBit(subscriber_index_, current_slot_index_);
            }

            if (mapping->TransferBorrowGroupToDetached(borrow_group_,
                                                       borrow_group_->owner_identity))
            {
              control.mode.store(
                  static_cast<uint32_t>(LinuxSharedSubscriberMode::BROADCAST_FULL),
                  std::memory_order_release);
              uint64_t expected_detaching =
                  PackLifecycle(SUB_DETACHING, true, SubGenOf(cur), 0U, SubPidOf(cur));
              (void)control.lifecycle.compare_exchange_strong(
                  expected_detaching,
                  PackLifecycle(SUB_FREE, false, SubGenOf(cur), 0U, 0U),
                  std::memory_order_acq_rel, std::memory_order_relaxed);
            }
          }
        }
      }

      topic_ = nullptr;
      delete owned_topic_;
      owned_topic_ = nullptr;
      borrow_group_.reset();
      subscriber_index_ = INVALID_INDEX;
      current_slot_index_ = INVALID_INDEX;
      current_sequence_ = 0;
      current_timestamp_ = MicrosecondTimestamp();
    }

   private:
    bool OwnedByCurrentProcess() const
    {
      return borrow_group_ != nullptr &&
             borrow_group_->owner_fork_epoch == CurrentForkEpoch();
    }
    ErrorCode Attach(LinuxSharedTopic& topic, LinuxSharedSubscriberMode mode)
    {
      Reset();

      if (!topic.Valid() || topic.mapping_ == nullptr)
      {
        return ErrorCode::STATE_ERR;
      }

      if (!Detail::RegisterLinuxShmForkEpochHook())
      {
        return ErrorCode::INIT_ERR;
      }

      ProcessIdentity self_identity = {};
      if (!ResolveCurrentProcessIdentity(topic.self_identity_, self_identity))
      {
        return ErrorCode::STATE_ERR;
      }

      std::shared_ptr<MappingState> mapping = topic.mapping_;
      for (int pass = 0; pass < 2; ++pass)
      {
        for (uint32_t i = 0; i < mapping->subscriber_capacity; ++i)
        {
          SubscriberControl& control = mapping->subscribers[i];
          uint64_t expected = control.lifecycle.load(std::memory_order_acquire);
          if (SubStateOf(expected) != SUB_FREE)
          {
            continue;
          }

          const uint32_t next_gen = NextGeneration(SubGenOf(expected));
          const uint64_t attaching =
              PackLifecycle(SUB_ATTACHING, false, next_gen, 0U, self_identity.pid);
          if (!control.lifecycle.compare_exchange_strong(expected, attaching,
                                                         std::memory_order_acq_rel,
                                                         std::memory_order_relaxed))
          {
            continue;
          }

          control.owner_starttime.store(self_identity.starttime,
                                        std::memory_order_release);
          control.queue_head.store(0, std::memory_order_release);
          control.queue_tail.store(0, std::memory_order_release);
          control.ready_signal.store(0, std::memory_order_release);
          control.dropped_messages.store(0, std::memory_order_release);
          mapping->ZeroSubscriberSlotMask(i);
          control.mode.store(static_cast<uint32_t>(mode), std::memory_order_release);

          if (mode == LinuxSharedSubscriberMode::BALANCE_RR)
          {
            const ErrorCode join_ans = topic.RegisterBalancedSubscriber(i);
            if (join_ans != ErrorCode::OK)
            {
              control.mode.store(
                  static_cast<uint32_t>(LinuxSharedSubscriberMode::BROADCAST_FULL),
                  std::memory_order_release);
              uint64_t expected_attaching = attaching;
              (void)control.lifecycle.compare_exchange_strong(
                  expected_attaching, PackLifecycle(SUB_FREE, false, next_gen, 0U, 0U),
                  std::memory_order_acq_rel, std::memory_order_relaxed);
              return join_ans;
            }
          }

          std::shared_ptr<BorrowGroup> borrow_group = std::make_shared<BorrowGroup>();
          borrow_group->subscriber_index = i;
          borrow_group->subscriber_gen = next_gen;
          borrow_group->owner_fork_epoch = CurrentForkEpoch();
          borrow_group->owner_identity = self_identity;
          borrow_group->slots.resize(mapping->slot_count);
          borrow_group->active_slots.reserve(mapping->slot_count);

          uint64_t expected_attaching = attaching;
          const uint64_t active_val =
              PackLifecycle(SUB_ACTIVE, true, next_gen, 0U, self_identity.pid);
          if (!control.lifecycle.compare_exchange_strong(expected_attaching, active_val,
                                                         std::memory_order_acq_rel,
                                                         std::memory_order_relaxed))
          {
            if (mode == LinuxSharedSubscriberMode::BALANCE_RR)
            {
              topic.UnregisterBalancedSubscriber(i);
            }
            continue;
          }

          borrow_group_ = std::move(borrow_group);
          topic_ = &topic;
          subscriber_index_ = i;
          return ErrorCode::OK;
        }

        if (pass == 0)
        {
          topic.ScavengeDeadSubscribers();
        }
      }

      return ErrorCode::FULL;
    }

    LinuxSharedTopic* topic_ = nullptr;
    LinuxSharedTopic* owned_topic_ = nullptr;
    std::shared_ptr<BorrowGroup> borrow_group_;
    uint32_t subscriber_index_ = INVALID_INDEX;
    uint32_t current_slot_index_ = INVALID_INDEX;
    uint64_t current_sequence_ = 0;
    MicrosecondTimestamp current_timestamp_;
  };

  /**
   * @class SharedData
   * @brief 共享 Topic payload 句柄 / Payload handle for Linux shared topics.
   *
   * 该句柄可由发布者通过 `CreateData()` 获得，也可由订阅者通过 `Wait(data)` 获得。
   * 句柄持有对共享内存映射的引用计数，析构或 `Reset()` 时会自动回收对应槽位。
   * This handle can be acquired by publishers via `CreateData()` or by subscribers via
   * `Wait(data)`. It holds a refcounted mapping lifetime and releases its slot
   * automatically on destruction or `Reset()`.
   */
  class SharedData
  {
   public:
    /**
     * @brief 默认构造函数，创建空句柄 / Default constructor creating an empty handle.
     */
    SharedData() = default;

    /**
     * @brief 析构函数，自动回收句柄持有的槽位。
     * Destructor automatically releasing the held slot.
     */
    ~SharedData() { Reset(); }

    SharedData(const SharedData&) = delete;
    SharedData& operator=(const SharedData&) = delete;

    /**
     * @brief 移动构造函数，转移槽位所有权。
     *        Move constructor transferring slot ownership.
     */
    SharedData(SharedData&& other) noexcept { *this = std::move(other); }

    /**
     * @brief 移动赋值，转移槽位所有权 / Move assignment transferring slot ownership.
     */
    SharedData& operator=(SharedData&& other) noexcept
    {
      if (this == &other)
      {
        return *this;
      }

      Reset();

      mapping_ = std::move(other.mapping_);
      borrow_group_ = std::move(other.borrow_group_);
      slot_index_ = other.slot_index_;
      sequence_ = other.sequence_;
      state_ = other.state_;

      other.slot_index_ = INVALID_INDEX;
      other.sequence_ = 0;
      other.state_ = SharedDataState::EMPTY;
      return *this;
    }

    /**
     * @brief 检查句柄是否有效 / Checks whether the handle is valid.
     */
    bool Valid() const
    {
      return mapping_ != nullptr && slot_index_ != INVALID_INDEX &&
             OwnedByCurrentProcess();
    }

    /**
     * @brief 检查句柄是否为空 / Checks whether the handle is empty.
     */
    bool Empty() const { return !Valid(); }

    /**
     * @brief 获取消息序号 / Get the sequence number of the held message.
     */
    uint64_t GetSequence() const { return sequence_; }

    /**
     * @brief 获取消息时间戳 / Get the held message timestamp.
     */
    MicrosecondTimestamp GetTimestamp() const
    {
      if (!Valid() || state_ != SharedDataState::SUBSCRIBER)
      {
        return MicrosecondTimestamp();
      }
      return mapping_->SlotTimestamp(slot_index_);
    }

    /**
     * @brief 获取 payload 数据指针 / Get a pointer to the payload.
     * @return 数据指针；若句柄无效则返回 nullptr。
     *         Payload pointer, or nullptr if the handle is invalid.
     *
     * @note 发布者可通过 `CreateData()` 获得的句柄写入 payload；订阅端多个广播
     *       订阅者共享同一槽位，应只读访问，且在 `Publish()`、`Reset()` 或析构后
     *       不得继续使用该指针。
     *       Publishers write through handles from `CreateData()`; broadcast
     *       subscribers share the same slot and should treat the payload as read-only.
     *       Do not use the pointer after `Publish()`, `Reset()`, or destruction.
     */
    TopicData* GetData()
    {
      if (!Valid())
      {
        return nullptr;
      }
      return &mapping_->payloads[slot_index_];
    }

    /**
     * @brief 获取 payload 数据指针 / Get a pointer to the payload.
     * @return 数据指针；若句柄无效则返回 nullptr。
     *         Payload pointer, or nullptr if the handle is invalid.
     *
     * @note 在广播模式下多个订阅者共享同一共享内存槽位，订阅端应只读访问该指针（为
     *       兼容现有调用保留非常量返回类型）；调用 `Publish()`、`Reset()` 或析构后
     *       不得继续解引用该指针。
     *       Under broadcast mode multiple subscribers share the same payload slot, so
     *       subscribers should treat the returned payload as read-only (the non-const
     *       pointer type is kept for API compatibility); do not dereference the pointer
     *       after `Publish()`, `Reset()`, or destruction.
     */
    TopicData* GetData() const
    {
      if (!Valid())
      {
        return nullptr;
      }
      return &mapping_->payloads[slot_index_];
    }

    /**
     * @brief 释放句柄持有的槽位 / Release the slot held by this handle.
     */
    void Reset()
    {
      if (mapping_ == nullptr && borrow_group_ == nullptr &&
          slot_index_ == INVALID_INDEX && state_ == SharedDataState::EMPTY)
      {
        return;
      }

      if (mapping_ != nullptr && slot_index_ != INVALID_INDEX && OwnedByCurrentProcess())
      {
        if (state_ == SharedDataState::PUBLISHER)
        {
          if (mapping_->header != nullptr &&
              mapping_->header->publisher_pid.load(std::memory_order_acquire) ==
                  static_cast<uint32_t>(getpid()))
          {
            mapping_->slots[slot_index_].owner_state.store(SLOT_FREE,
                                                           std::memory_order_release);
          }
        }
        else if (state_ == SharedDataState::SUBSCRIBER && borrow_group_ != nullptr)
        {
          mapping_->ReleaseBorrowSlot(*borrow_group_, slot_index_);
        }
      }

      mapping_.reset();
      borrow_group_.reset();
      slot_index_ = INVALID_INDEX;
      sequence_ = 0;
      state_ = SharedDataState::EMPTY;
    }

   private:
    bool OwnedByCurrentProcess() const
    {
      if (state_ == SharedDataState::SUBSCRIBER)
      {
        return borrow_group_ != nullptr &&
               borrow_group_->owner_fork_epoch == CurrentForkEpoch();
      }
      if (state_ == SharedDataState::PUBLISHER)
      {
        return mapping_ != nullptr &&
               mapping_->publisher_fork_epoch == CurrentForkEpoch();
      }
      return false;
    }

    friend class LinuxSharedTopic<TopicData>;
    friend class Subscriber;

    std::shared_ptr<MappingState> mapping_;
    std::shared_ptr<BorrowGroup> borrow_group_;
    uint32_t slot_index_ = INVALID_INDEX;
    uint64_t sequence_ = 0;
    SharedDataState state_ = SharedDataState::EMPTY;
  };

  /**
   * @brief 以附着模式打开已有共享 Topic / Open an existing shared topic in attach mode.
   * @param topic_name 主题名称 / Topic name.
   */
  explicit LinuxSharedTopic(const char* topic_name)
      : LinuxSharedTopic(topic_name, DEFAULT_DOMAIN_NAME)
  {
  }

  /**
   * @brief 以附着模式在指定域名称下打开已有共享 Topic。
   *        Open an existing shared topic in attach mode under a domain name.
   * @param topic_name 主题名称 / Topic name.
   * @param domain_name 域名称 / Domain name.
   */
  LinuxSharedTopic(const char* topic_name, const char* domain_name)
      : publisher_(false),
        config_(),
        domain_crc32_(ResolveDomainKey(domain_name)),
        topic_name_(ResolveTopicName(topic_name)),
        name_key_(BuildNameKey(domain_crc32_, topic_name_)),
        shm_name_(BuildShmName(name_key_))
  {
    (void)ReadProcessIdentity(static_cast<uint32_t>(getpid()), self_identity_);
    Open();
  }

  /**
   * @brief 以附着模式在指定 Domain 下打开已有共享 Topic。
   *        Open an existing shared topic in attach mode under a Domain object.
   * @param topic_name 主题名称 / Topic name.
   * @param domain 域对象 / Domain object.
   */
  LinuxSharedTopic(const char* topic_name, Topic::Domain& domain)
      : publisher_(false),
        config_(),
        domain_crc32_(domain.node_ != nullptr ? domain.node_->key : 0),
        topic_name_(ResolveTopicName(topic_name)),
        name_key_(BuildNameKey(domain_crc32_, topic_name_)),
        shm_name_(BuildShmName(name_key_))
  {
    (void)ReadProcessIdentity(static_cast<uint32_t>(getpid()), self_identity_);
    Open();
  }

  /**
   * @brief 以发布者模式创建或接管共享 Topic。
   * Create or take over a shared topic as publisher.
   * @param topic_name 主题名称 / Topic name.
   * @param config 创建配置 / Creation config.
   */
  LinuxSharedTopic(const char* topic_name, const LinuxSharedTopicConfig& config)
      : LinuxSharedTopic(topic_name, DEFAULT_DOMAIN_NAME, config)
  {
  }

  /**
   * @brief 以发布者模式在指定域名称下创建或接管共享 Topic。
   *        Create or take over a shared topic as publisher under a domain name.
   * @param topic_name 主题名称 / Topic name.
   * @param domain_name 域名称 / Domain name.
   * @param config 创建配置 / Creation config.
   */
  LinuxSharedTopic(const char* topic_name, const char* domain_name,
                   const LinuxSharedTopicConfig& config)
      : publisher_(true),
        config_(config),
        domain_crc32_(ResolveDomainKey(domain_name)),
        topic_name_(ResolveTopicName(topic_name)),
        name_key_(BuildNameKey(domain_crc32_, topic_name_)),
        shm_name_(BuildShmName(name_key_))
  {
    (void)ReadProcessIdentity(static_cast<uint32_t>(getpid()), self_identity_);
    Open();
  }

  /**
   * @brief 以发布者模式在指定 Domain 下创建或接管共享 Topic。
   *        Create or take over a shared topic as publisher under a Domain object.
   * @param topic_name 主题名称 / Topic name.
   * @param domain 域对象 / Domain object.
   * @param config 创建配置 / Creation config.
   */
  LinuxSharedTopic(const char* topic_name, Topic::Domain& domain,
                   const LinuxSharedTopicConfig& config)
      : publisher_(true),
        config_(config),
        domain_crc32_(domain.node_ != nullptr ? domain.node_->key : 0),
        topic_name_(ResolveTopicName(topic_name)),
        name_key_(BuildNameKey(domain_crc32_, topic_name_)),
        shm_name_(BuildShmName(name_key_))
  {
    (void)ReadProcessIdentity(static_cast<uint32_t>(getpid()), self_identity_);
    Open();
  }

  /**
   * @typedef SyncSubscriber
   * @brief 同步订阅者别名 / Alias of the synchronous shared subscriber.
   */
  using SyncSubscriber = Subscriber;

  /**
   * @brief 析构函数，关闭共享 Topic / Destructor closing the shared topic.
   */
  ~LinuxSharedTopic() = default;

  LinuxSharedTopic(const LinuxSharedTopic&) = delete;
  LinuxSharedTopic& operator=(const LinuxSharedTopic&) = delete;

  LinuxSharedTopic(LinuxSharedTopic&&) = delete;
  LinuxSharedTopic& operator=(LinuxSharedTopic&&) = delete;

  /**
   * @brief 检查共享 Topic 是否已成功打开。
   * Checks whether the shared topic is opened successfully.
   */
  bool Valid() const { return open_ok_; }

  /**
   * @brief 获取打开阶段的错误码 / Get the error code from the open stage.
   */
  ErrorCode GetError() const { return open_status_; }

  /**
   * @brief 获取当前活跃订阅者数量 / Get the current number of active subscribers.
   */
  uint32_t GetSubscriberNum() const
  {
    if (!Valid() || mapping_ == nullptr)
    {
      return 0;
    }

    uint32_t count = 0;
    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      if (SubStateOf(mapping_->subscribers[i].lifecycle.load(
              std::memory_order_acquire)) == SUB_ACTIVE)
      {
        ++count;
      }
    }
    return count;
  }

  /**
   * @brief 为发布者申请一个可写 payload 槽位。
   * Acquire a writable payload slot for the publisher.
   * @param data 输出句柄 / Output payload handle.
   * @return 错误码 / Error code indicating the acquisition result.
   *
   * @note 调用方必须串行化同一发布者实例上的 `CreateData()` 与 `Publish()`。
   *       Callers must serialize `CreateData()` and `Publish()` on the same publisher.
   */
  ErrorCode CreateData(SharedData& data)
  {
    if (!Valid() || mapping_ == nullptr || !PublisherValid())
    {
      return ErrorCode::STATE_ERR;
    }

    data.Reset();

    uint32_t slot_index = INVALID_INDEX;
    ErrorCode pop_ans = AcquireFreeSlot(slot_index);
    if (pop_ans != ErrorCode::OK)
    {
      ScavengeDeadSubscribers();
      pop_ans = AcquireFreeSlot(slot_index);
      if (pop_ans != ErrorCode::OK)
      {
        return pop_ans;
      }
    }

    mapping_->slots[slot_index].timestamp_us = 0;

    data.mapping_ = mapping_;
    data.slot_index_ = slot_index;
    data.sequence_ = 0;
    data.state_ = SharedDataState::PUBLISHER;
    return ErrorCode::OK;
  }

  /**
   * @brief 复制一份数据并发布 / Copy one payload and publish it.
   * @param data 待发布的数据 / Payload to publish.
   * @return 错误码 / Error code indicating the publish result.
   *
   * @note 混合订阅模式下若后序 `BROADCAST_FULL` 或 `BALANCE_RR` 目标导致返回
   *       `FULL`，先扫描到的 `BROADCAST_DROP_OLD` 订阅者可能已丢弃一条最旧消息。
   *       调用方必须串行化同一发布者实例上的 `Publish()` 与 `CreateData()`。
   *       In mixed-mode topics, if a later `BROADCAST_FULL` or `BALANCE_RR` target
   *       causes `FULL`, an earlier `BROADCAST_DROP_OLD` subscriber may already have
   *       dropped one oldest descriptor. Callers must serialize `Publish()` and
   *       `CreateData()` on the same publisher.
   */
  ErrorCode Publish(const TopicData& data)
  {
    SharedData topic_data;
    const ErrorCode acquire_ans = CreateData(topic_data);
    if (acquire_ans != ErrorCode::OK)
    {
      return acquire_ans;
    }

    *topic_data.GetData() = data;
    return Publish(topic_data);
  }

  /**
   * @brief 复制一份带时间戳的数据并发布。
   *        Copy one payload with an explicit timestamp and publish it.
   * @param data 待发布的数据 / Payload to publish.
   * @param timestamp 消息时间戳 / Message timestamp.
   * @return 错误码 / Error code indicating the publish result.
   *
   * @note 语义与并发串行约束同 `Publish(const TopicData&)`。
   *       Semantics and serialization requirements match `Publish(const TopicData&)`.
   */
  ErrorCode Publish(const TopicData& data, MicrosecondTimestamp timestamp)
  {
    SharedData topic_data;
    const ErrorCode acquire_ans = CreateData(topic_data);
    if (acquire_ans != ErrorCode::OK)
    {
      return acquire_ans;
    }

    *topic_data.GetData() = data;
    return Publish(topic_data, timestamp);
  }

  /**
   * @brief 发布一个已申请好的 payload 句柄 / Publish a pre-acquired payload handle.
   * @note 除 `STATE_ERR` 外，每次返回（含 `FULL`）均交出或释放 `data`；调用方必须
   *       串行化同一发布者实例上的 `Publish()` 与 `CreateData()`。混合模式下返回
   *       `FULL` 时，先扫描到的 `BROADCAST_DROP_OLD` 订阅者可能已丢弃一条最旧消息。
   *       Except for `STATE_ERR`, `data` is consumed or released on every return
   *       (including `FULL`). Callers must serialize `Publish()` and `CreateData()` on
   *       the same publisher. Under mixed modes, an earlier `BROADCAST_DROP_OLD`
   *       subscriber may have dropped one descriptor before a `FULL` return.
   */
  ErrorCode Publish(SharedData&& data) { return PublishData<false>(data); }

  /**
   * @brief 发布一个已申请好的带时间戳 payload 句柄。
   *        Publish a pre-acquired payload handle with an explicit timestamp.
   * @note 句柄消费语义、混合模式 `FULL` 副作用及串行约束同 `Publish(SharedData&)`.
   *       Handle consumption, mixed-mode `FULL` behavior, and serialization match
   *       `Publish(SharedData&)`.
   */
  ErrorCode Publish(SharedData&& data, MicrosecondTimestamp timestamp)
  {
    return PublishData<true>(data, timestamp);
  }

  /**
   * @brief 发布一个已申请好的 payload 句柄 / Publish a pre-acquired payload handle.
   * @param data 由本 Topic 的 CreateData() 申请的句柄 / Handle acquired by CreateData()
   *        of this Topic.
   * @return OK：已发布（没有订阅者时直接丢弃）；FULL：广播订阅者队列已满或仍有活跃
   *         BALANCE_RR 成员但均无空闲队列空间；STATE_ERR：句柄无效或不属于本 Topic。
   *         OK: published (dropped when there is no subscriber); FULL: a subscriber
   *         queue is full or active BALANCE_RR members all lack queue space;
   *         STATE_ERR: the handle is invalid or belongs to another Topic.
   *
   * @note 除 STATE_ERR 外，每次返回时句柄都已交出或释放槽位，包括返回 FULL 时，此后
   *       `data.Valid()` 为 false。返回 FULL 后重试须重新调用 CreateData() 并重新填写
   *       数据；对同一句柄再次调用 Publish() 只会返回 STATE_ERR。
   *       在混合订阅模式下返回 FULL 时，先扫描到的 BROADCAST_DROP_OLD 订阅者可能已
   *       丢弃一条最旧描述符。调用方必须串行化同一发布者实例上的所有 `Publish()` 与
   *       `CreateData()` 调用。
   *       Except for STATE_ERR, the handle has handed over or released its slot on
   *       every return, FULL included, and `data.Valid()` is false afterwards. A retry
   *       after FULL calls CreateData() again and refills the payload; calling Publish()
   *       again on the same handle only returns STATE_ERR. In mixed-mode topics, an
   *       earlier BROADCAST_DROP_OLD subscriber may already have dropped one oldest
   *       descriptor before a FULL return. Callers must serialize all `Publish()` and
   *       `CreateData()` calls on the same publisher instance.
   */
  ErrorCode Publish(SharedData& data) { return PublishData<false>(data); }

  /**
   * @brief 发布一个已申请好的带时间戳 payload 句柄。
   *        Publish a pre-acquired payload handle with an explicit timestamp.
   * @note 句柄消费语义、混合模式 `FULL` 副作用及串行约束同 `Publish(SharedData&)`.
   *       Handle consumption, mixed-mode `FULL` behavior, and serialization match
   *       `Publish(SharedData&)`.
   */
  ErrorCode Publish(SharedData& data, MicrosecondTimestamp timestamp)
  {
    return PublishData<true>(data, timestamp);
  }

  /**
   * @brief 获取累计发布失败次数 / Get the accumulated publish failure count.
   */
  uint64_t GetPublishFailedNum() const
  {
    if (!Valid() || mapping_ == nullptr)
    {
      return 0;
    }
    return mapping_->header->publish_failures.load(std::memory_order_acquire);
  }

  /**
   * @brief 删除对应的共享内存对象 / Remove the backing shared-memory object.
   * @param topic_name 主题名称 / Topic name.
   * @return 错误码 / Error code indicating the removal result.
   *
   * @note 调用方需确保已无活跃创建或附着操作并发访问该共享内存名称。
   *       Callers must ensure no active open or attach operations race with removal.
   */
  static ErrorCode Remove(const char* topic_name)
  {
    return Remove(topic_name, DEFAULT_DOMAIN_NAME);
  }

  /**
   * @brief 按主题名与域名删除对应的共享内存对象。
   *        Remove the backing shared-memory object by topic name and domain name.
   * @param topic_name 主题名称 / Topic name.
   * @param domain_name 域名称 / Domain name.
   * @return 错误码 / Error code indicating the removal result.
   *
   * @note 调用方需确保已无活跃创建或附着操作并发访问该共享内存名称。
   *       Callers must ensure no active open or attach operations race with removal.
   */
  static ErrorCode Remove(const char* topic_name, const char* domain_name)
  {
    const std::string shm_name = BuildShmName(
        BuildNameKey(ResolveDomainKey(domain_name), ResolveTopicName(topic_name)));
    if (shm_unlink(shm_name.c_str()) == 0 || errno == ENOENT)
    {
      return ErrorCode::OK;
    }
    return ErrorCode::FAILED;
  }

  /**
   * @brief 按主题名与 Domain 对象删除对应的共享内存对象。
   *        Remove the backing shared-memory object by topic name and Domain object.
   * @param topic_name 主题名称 / Topic name.
   * @param domain 域对象 / Domain object.
   * @return 错误码 / Error code indicating the removal result.
   *
   * @note 调用方需确保已无活跃创建或附着操作并发访问该共享内存名称。
   *       Callers must ensure no active open or attach operations race with removal.
   */
  static ErrorCode Remove(const char* topic_name, Topic::Domain& domain)
  {
    const uint32_t domain_crc32 = (domain.node_ != nullptr) ? domain.node_->key : 0;
    const std::string shm_name =
        BuildShmName(BuildNameKey(domain_crc32, ResolveTopicName(topic_name)));
    if (shm_unlink(shm_name.c_str()) == 0 || errno == ENOENT)
    {
      return ErrorCode::OK;
    }
    return ErrorCode::FAILED;
  }

 private:
  struct alignas(LibXR::CONCURRENCY_ALIGNMENT) SharedHeader
  {
    uint64_t magic = 0;
    uint64_t name_key = 0;
    uint32_t domain_crc32 = 0;
    uint32_t version = 0;
    uint32_t data_size = 0;
    uint32_t slot_count = 0;
    uint32_t subscriber_capacity = 0;
    uint32_t queue_capacity = 0;
    uint32_t detached_capacity = 0;
    uint32_t topic_name_len = 0;
    std::atomic<uint32_t> init_state;
    std::atomic<uint32_t> publisher_pid;
    std::atomic<uint64_t> publisher_starttime;
    std::atomic<uint64_t> next_sequence;
    std::atomic<uint64_t> publish_failures;
    std::atomic<uint32_t> active_detached_count;
  };

  struct alignas(LibXR::CONCURRENCY_ALIGNMENT) SlotControl
  {
    std::atomic<uint32_t> owner_state;
    uint64_t timestamp_us;
  };

  struct Descriptor
  {
    uint32_t slot_index = INVALID_INDEX;
    uint32_t reserved = 0;
    uint64_t sequence = 0;
  };

  struct alignas(LibXR::CONCURRENCY_ALIGNMENT) SubscriberControl
  {
    std::atomic<uint64_t> lifecycle;
    std::atomic<uint32_t> mode;
    std::atomic<uint32_t>
        ready_signal;  ///< 唤醒提示，不表示队列长度 / Wake hint, not size.
    std::atomic<uint64_t> queue_head;
    std::atomic<uint64_t> queue_tail;
    std::atomic<uint64_t> dropped_messages;
    std::atomic<uint64_t> owner_starttime;
  };

  struct alignas(16) DetachedBorrow
  {
    std::atomic<uint64_t> claim;
    std::atomic<uint64_t> owner_starttime;
    std::atomic<uint32_t> slot_index;
    uint32_t reserved = 0;
  };

  static constexpr uint64_t MAGIC = 0x4c58524950435348ULL;
  static constexpr uint32_t VERSION = 4;
  static constexpr uint32_t INVALID_INDEX = UINT32_MAX;
  static constexpr uint32_t INIT_WAIT_TIMEOUT_MS = 200;
  static constexpr uint32_t INIT_POLL_US = 200;

  static constexpr uint64_t SUB_STATE_MASK = 0x7ULL;
  static constexpr uint64_t SUB_OWNER_READY_BIT = 0x8ULL;
  static constexpr uint32_t SUB_INFLIGHT_SHIFT = 4U;
  static constexpr uint64_t SUB_INFLIGHT_MASK = 0xFFFULL;
  static constexpr uint64_t SUB_INFLIGHT_ONE = (1ULL << SUB_INFLIGHT_SHIFT);
  static constexpr uint32_t SUB_GEN_SHIFT = 16U;
  static constexpr uint64_t SUB_GEN_MASK = 0xFFFFULL;
  static constexpr uint32_t SUB_PID_SHIFT = 32U;

  static constexpr uint64_t HEAD_CLAIMED_BIT = 1ULL;
  static constexpr uint32_t HEAD_INDEX_SHIFT = 1U;

  static constexpr uint64_t DETACHED_STATE_MASK = 0x3ULL;
  static constexpr uint64_t DETACHED_OWNER_READY_BIT = 0x4ULL;
  static constexpr uint32_t DETACHED_GEN_SHIFT = 3U;
  static constexpr uint64_t DETACHED_GEN_MASK = 0x1FFFFFFFULL;
  static constexpr uint32_t DETACHED_PID_SHIFT = 32U;

  static uint32_t SubStateOf(uint64_t val)
  {
    return static_cast<uint32_t>(val & SUB_STATE_MASK);
  }

  static bool SubOwnerReady(uint64_t val) { return (val & SUB_OWNER_READY_BIT) != 0ULL; }

  static uint32_t SubInflightOf(uint64_t val)
  {
    return static_cast<uint32_t>((val >> SUB_INFLIGHT_SHIFT) & SUB_INFLIGHT_MASK);
  }

  static uint32_t SubGenOf(uint64_t val)
  {
    return static_cast<uint32_t>((val >> SUB_GEN_SHIFT) & SUB_GEN_MASK);
  }

  static uint32_t SubPidOf(uint64_t val)
  {
    return static_cast<uint32_t>(val >> SUB_PID_SHIFT);
  }

  static uint64_t PackLifecycle(uint32_t state, bool owner_ready, uint32_t gen,
                                uint32_t inflight, uint32_t pid)
  {
    return (static_cast<uint64_t>(state) & SUB_STATE_MASK) |
           (owner_ready ? SUB_OWNER_READY_BIT : 0ULL) |
           ((static_cast<uint64_t>(inflight) & SUB_INFLIGHT_MASK) << SUB_INFLIGHT_SHIFT) |
           ((static_cast<uint64_t>(gen) & SUB_GEN_MASK) << SUB_GEN_SHIFT) |
           (static_cast<uint64_t>(pid) << SUB_PID_SHIFT);
  }

  static uint32_t NextGeneration(uint32_t gen)
  {
    const uint32_t next = static_cast<uint32_t>((gen + 1U) & SUB_GEN_MASK);
    return (next == 0U) ? 1U : next;
  }

  static uint64_t HeadIndex(uint64_t raw_head) { return raw_head >> HEAD_INDEX_SHIFT; }

  static bool HeadClaimed(uint64_t raw_head)
  {
    return (raw_head & HEAD_CLAIMED_BIT) != 0ULL;
  }

  static uint64_t PackHead(uint64_t index, bool claimed)
  {
    return (index << HEAD_INDEX_SHIFT) | (claimed ? HEAD_CLAIMED_BIT : 0ULL);
  }

  static uint32_t DetachedStateOf(uint64_t claim)
  {
    return static_cast<uint32_t>(claim & DETACHED_STATE_MASK);
  }

  static bool DetachedOwnerReady(uint64_t claim)
  {
    return (claim & DETACHED_OWNER_READY_BIT) != 0ULL;
  }

  static uint32_t DetachedGenOf(uint64_t claim)
  {
    return static_cast<uint32_t>((claim >> DETACHED_GEN_SHIFT) & DETACHED_GEN_MASK);
  }

  static uint32_t DetachedPidOf(uint64_t claim)
  {
    return static_cast<uint32_t>(claim >> DETACHED_PID_SHIFT);
  }

  static uint64_t PackDetached(uint32_t state, bool owner_ready, uint32_t gen,
                               uint32_t pid)
  {
    return (static_cast<uint64_t>(state) & DETACHED_STATE_MASK) |
           (owner_ready ? DETACHED_OWNER_READY_BIT : 0ULL) |
           ((static_cast<uint64_t>(gen) & DETACHED_GEN_MASK) << DETACHED_GEN_SHIFT) |
           (static_cast<uint64_t>(pid) << DETACHED_PID_SHIFT);
  }

  static uint32_t NextDetachedGeneration(uint32_t gen)
  {
    const uint32_t next = static_cast<uint32_t>((gen + 1U) & DETACHED_GEN_MASK);
    return (next == 0U) ? 1U : next;
  }

  struct MappingState
  {
    void* mapping = nullptr;
    size_t mapping_size = 0;

    SharedHeader* header = nullptr;
    char* topic_name_ptr = nullptr;
    SlotControl* slots = nullptr;
    SubscriberControl* subscribers = nullptr;
    std::atomic<uint32_t>* balanced_members = nullptr;
    std::atomic<uint64_t>* slot_masks = nullptr;
    DetachedBorrow* detached_borrows = nullptr;
    Descriptor* descriptors = nullptr;
    TopicData* payloads = nullptr;

    uint32_t slot_count = 0;
    uint32_t subscriber_capacity = 0;
    uint32_t queue_capacity = 0;
    uint32_t detached_capacity = 0;
    uint32_t held_word_count = 0;
    uint64_t publisher_fork_epoch = 0;

    ~MappingState()
    {
      if (mapping != nullptr)
      {
        munmap(mapping, mapping_size);
        mapping = nullptr;
      }
    }

    MicrosecondTimestamp SlotTimestamp(uint32_t slot_index) const
    {
      return FromSharedTimestamp(slots[slot_index].timestamp_us);
    }

    Descriptor* DescriptorRing(uint32_t subscriber_index) const
    {
      return descriptors + static_cast<size_t>(subscriber_index) * queue_capacity;
    }

    std::atomic<uint64_t>* SubMaskWords(uint32_t subscriber_index) const
    {
      return slot_masks + static_cast<size_t>(subscriber_index) * held_word_count;
    }

    void ZeroSubscriberSlotMask(uint32_t subscriber_index) const
    {
      std::atomic<uint64_t>* words = SubMaskWords(subscriber_index);
      for (uint32_t w = 0; w < held_word_count; ++w)
      {
        words[w].store(0, std::memory_order_release);
      }
    }

    void SetSubscriberSlotBit(uint32_t subscriber_index, uint32_t slot_index) const
    {
      const uint32_t word = slot_index >> 6U;
      const uint64_t bit = 1ULL << (slot_index & 63U);
      SubMaskWords(subscriber_index)[word].fetch_or(bit, std::memory_order_release);
    }

    void ClearSubscriberSlotBit(uint32_t subscriber_index, uint32_t slot_index) const
    {
      const uint32_t word = slot_index >> 6U;
      const uint64_t mask = ~(1ULL << (slot_index & 63U));
      SubMaskWords(subscriber_index)[word].fetch_and(mask, std::memory_order_acq_rel);
    }

    bool PublisherDead() const
    {
      const ProcessIdentity pub_id = {
          header->publisher_pid.load(std::memory_order_acquire),
          header->publisher_starttime.load(std::memory_order_acquire),
      };
      if (pub_id.pid == 0U || pub_id.starttime == 0U)
      {
        return false;
      }
      return ProbeProcessLiveness(pub_id) == ProcessLiveness::DEAD;
    }

    void ReclaimDeadDetachedBorrows() const
    {
      if (header->active_detached_count.load(std::memory_order_acquire) == 0U)
      {
        return;
      }

      for (uint32_t d = 0; d < detached_capacity; ++d)
      {
        uint64_t claim = detached_borrows[d].claim.load(std::memory_order_acquire);
        const uint32_t state = DetachedStateOf(claim);
        if (state == DETACHED_FREE)
        {
          continue;
        }

        const uint32_t gen = DetachedGenOf(claim);
        const uint32_t pid = DetachedPidOf(claim);
        ProcessLiveness live = ProcessLiveness::ALIVE;
        if (pid == 0U)
        {
          live = ProcessLiveness::DEAD;
        }
        else if (!DetachedOwnerReady(claim))
        {
          ProcessIdentity cur = {};
          live = ReadProcessIdentity(pid, cur);
        }
        else
        {
          const uint64_t starttime =
              detached_borrows[d].owner_starttime.load(std::memory_order_acquire);
          live = ProbeProcessLiveness({pid, starttime});
        }

        if (live != ProcessLiveness::DEAD)
        {
          continue;
        }

        const uint64_t freed =
            PackDetached(DETACHED_FREE, false, NextDetachedGeneration(gen), 0U);
        if (detached_borrows[d].claim.compare_exchange_strong(
                claim, freed, std::memory_order_acq_rel, std::memory_order_relaxed))
        {
          header->active_detached_count.fetch_sub(1U, std::memory_order_acq_rel);
        }
      }
    }

    bool TryClaimDetachedBorrow(uint32_t slot_index, const ProcessIdentity& self_identity,
                                uint32_t& out_index, uint32_t& out_gen) const
    {
      const uint64_t deadline_ms = NowWallMonotonicMs() + INIT_WAIT_TIMEOUT_MS;
      while (true)
      {
        for (uint32_t d = 0; d < detached_capacity; ++d)
        {
          uint64_t expected = detached_borrows[d].claim.load(std::memory_order_acquire);
          if (DetachedStateOf(expected) != DETACHED_FREE)
          {
            continue;
          }

          header->active_detached_count.fetch_add(1U, std::memory_order_acq_rel);
          const uint32_t next_gen = NextDetachedGeneration(DetachedGenOf(expected));
          const uint64_t claiming =
              PackDetached(DETACHED_CLAIMING, false, next_gen, self_identity.pid);
          if (!detached_borrows[d].claim.compare_exchange_strong(
                  expected, claiming, std::memory_order_acq_rel,
                  std::memory_order_relaxed))
          {
            header->active_detached_count.fetch_sub(1U, std::memory_order_acq_rel);
            continue;
          }

          detached_borrows[d].slot_index.store(slot_index, std::memory_order_release);
          detached_borrows[d].owner_starttime.store(self_identity.starttime,
                                                    std::memory_order_release);

          uint64_t expected_claiming = claiming;
          const uint64_t active =
              PackDetached(DETACHED_ACTIVE, true, next_gen, self_identity.pid);
          if (!detached_borrows[d].claim.compare_exchange_strong(
                  expected_claiming, active, std::memory_order_acq_rel,
                  std::memory_order_relaxed))
          {
            continue;
          }
          out_index = d;
          out_gen = next_gen;
          return true;
        }

        ReclaimDeadDetachedBorrows();
        if (NowWallMonotonicMs() >= deadline_ms)
        {
          return false;
        }
        MonotonicTime::BlockingWaitGuard wait_guard;
        (void)wait_guard;
        usleep(INIT_POLL_US);
      }
    }

    bool TransferBorrowGroupToDetached(const std::shared_ptr<BorrowGroup>& group,
                                       const ProcessIdentity& self_identity)
    {
      if (group == nullptr)
      {
        return true;
      }

      std::lock_guard<std::mutex> lock(group->mutex);
      size_t write_pos = 0U;
      for (size_t i = 0; i < group->active_slots.size(); ++i)
      {
        const uint32_t slot_idx = group->active_slots[i];
        BorrowSlot& bslot = group->slots[slot_idx];
        uint32_t detached_idx = INVALID_INDEX;
        uint32_t detached_gen = 0U;
        if (TryClaimDetachedBorrow(slot_idx, self_identity, detached_idx, detached_gen))
        {
          bslot.detached_index = detached_idx;
          bslot.detached_gen = detached_gen;
          bslot.active_pos = INVALID_INDEX;
          ClearSubscriberSlotBit(group->subscriber_index, slot_idx);
        }
        else
        {
          bslot.active_pos = static_cast<uint32_t>(write_pos);
          group->active_slots[write_pos++] = slot_idx;
        }
      }
      group->active_slots.resize(write_pos);
      return group->active_slots.empty();
    }

    void ReleaseBorrowSlot(BorrowGroup& group, uint32_t slot_index) const
    {
      if (slot_index >= slot_count)
      {
        return;
      }

      uint32_t detached_idx = INVALID_INDEX;
      uint32_t detached_gen = 0U;
      {
        std::lock_guard<std::mutex> lock(group.mutex);
        BorrowSlot& bslot = group.slots[slot_index];
        if (bslot.detached_index == INVALID_INDEX)
        {
          if (bslot.active_pos != INVALID_INDEX &&
              bslot.active_pos < group.active_slots.size() &&
              group.active_slots[bslot.active_pos] == slot_index)
          {
            const uint32_t remove_pos = bslot.active_pos;
            const uint32_t back_slot = group.active_slots.back();
            group.active_slots[remove_pos] = back_slot;
            group.slots[back_slot].active_pos = remove_pos;
            group.active_slots.pop_back();
            bslot.active_pos = INVALID_INDEX;
          }
          ClearSubscriberSlotBit(group.subscriber_index, slot_index);
          return;
        }

        detached_idx = bslot.detached_index;
        detached_gen = bslot.detached_gen;
        bslot.detached_index = INVALID_INDEX;
        bslot.detached_gen = 0U;
      }

      DetachedBorrow& borrow = detached_borrows[detached_idx];
      uint64_t expected = borrow.claim.load(std::memory_order_acquire);
      while (DetachedStateOf(expected) == DETACHED_ACTIVE &&
             DetachedGenOf(expected) == detached_gen)
      {
        const uint64_t freed = PackDetached(DETACHED_FREE, false, detached_gen, 0U);
        if (borrow.claim.compare_exchange_strong(
                expected, freed, std::memory_order_acq_rel, std::memory_order_acquire))
        {
          header->active_detached_count.fetch_sub(1U, std::memory_order_acq_rel);
          break;
        }
      }
    }
  };

  static uint32_t ResolveDomainKey(const char* domain_name)
  {
    const std::string resolved = (domain_name == nullptr || domain_name[0] == '\0')
                                     ? std::string(DEFAULT_DOMAIN_NAME)
                                     : std::string(domain_name);
    return CRC32::Calculate(resolved.data(), resolved.size());
  }

  static std::string ResolveTopicName(const char* topic_name)
  {
    return (topic_name != nullptr) ? std::string(topic_name) : std::string();
  }

  static uint64_t BuildNameKey(uint32_t domain_crc32, const std::string& topic_name)
  {
    const uint32_t topic_len = static_cast<uint32_t>(topic_name.size());
    std::string key_material;
    key_material.reserve(sizeof(domain_crc32) + sizeof(topic_len) + topic_len);
    key_material.append(reinterpret_cast<const char*>(&domain_crc32),
                        sizeof(domain_crc32));
    key_material.append(reinterpret_cast<const char*>(&topic_len), sizeof(topic_len));
    key_material.append(topic_name.data(), topic_name.size());
    return CRC64::Calculate(key_material.data(), key_material.size());
  }

  static std::string BuildShmName(uint64_t name_key)
  {
    char buffer[64] = {};
    std::snprintf(buffer, sizeof(buffer), "/libxr_ipc_%016" PRIx64, name_key);
    return std::string(buffer);
  }

  static bool CheckedAdd(size_t a, size_t b, size_t& out)
  {
    if (a > SIZE_MAX - b)
    {
      return false;
    }
    out = a + b;
    return true;
  }

  static bool CheckedMul(size_t a, size_t b, size_t& out)
  {
    if (a != 0U && b > SIZE_MAX / a)
    {
      return false;
    }
    out = a * b;
    return true;
  }

  static bool CheckedAlignUp(size_t value, size_t alignment, size_t& out)
  {
    if (value > SIZE_MAX - (alignment - 1U))
    {
      return false;
    }
    out = (value + alignment - 1U) & ~(alignment - 1U);
    return true;
  }

  static size_t AlignUp(size_t value, size_t alignment)
  {
    return (value + alignment - 1U) & ~(alignment - 1U);
  }

  static uint32_t ComputeHeldWordCount(uint32_t slot_count)
  {
    return ((slot_count - 1U) / 64U) + 1U;
  }

  static uint64_t NowMonotonicMs() { return MonotonicTime::NowMilliseconds(); }

  static uint64_t CurrentForkEpoch() { return Detail::CurrentLinuxShmForkEpoch(); }

  static uint64_t NowWallMonotonicMs()
  {
    struct timespec ts = {};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
      return 0ULL;
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000ULL +
           static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
  }

  static bool ResolveCurrentProcessIdentity(const ProcessIdentity& cached,
                                            ProcessIdentity& out)
  {
    const uint32_t cur_pid = static_cast<uint32_t>(getpid());
    if (cached.pid == cur_pid && cached.starttime != 0ULL)
    {
      out = cached;
      return true;
    }
    return ReadProcessIdentity(cur_pid, out) == ProcessLiveness::ALIVE &&
           out.starttime != 0ULL;
  }

  static MicrosecondTimestamp NowMessageTimestamp() { return Topic::NowTimestamp(); }

  static uint64_t ToSharedTimestamp(MicrosecondTimestamp timestamp)
  {
    return MonotonicTime::XrToSharedMicroseconds(static_cast<uint64_t>(timestamp));
  }

  static MicrosecondTimestamp FromSharedTimestamp(uint64_t timestamp_us)
  {
    return MicrosecondTimestamp(MonotonicTime::SharedToXrMicroseconds(timestamp_us));
  }

  static ProcessLiveness ReadProcessIdentity(uint32_t pid, ProcessIdentity& identity)
  {
    identity = {};
    if (pid == 0U)
    {
      return ProcessLiveness::DEAD;
    }

    char path[64] = {};
    std::snprintf(path, sizeof(path), "/proc/%u/stat", pid);

    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
    {
      if (errno == ENOENT || errno == ESRCH)
      {
        return ProcessLiveness::DEAD;
      }
      return ProcessLiveness::UNKNOWN;
    }

    char buf[512] = {};
    size_t total = 0U;
    while (total + 1U < sizeof(buf))
    {
      const ssize_t n = read(fd, buf + total, sizeof(buf) - 1U - total);
      if (n > 0)
      {
        total += static_cast<size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR)
      {
        continue;
      }
      break;
    }
    close(fd);

    if (total == 0U)
    {
      return ProcessLiveness::UNKNOWN;
    }
    buf[total] = '\0';

    const char* rparen = std::strrchr(buf, ')');
    if (rparen == nullptr || rparen[1] == '\0' || rparen[2] == '\0')
    {
      return ProcessLiveness::UNKNOWN;
    }

    const char* cursor = rparen + 2;
    bool leader_exited = false;
    for (int field = 3; field <= 22; ++field)
    {
      while (*cursor == ' ')
      {
        ++cursor;
      }
      if (*cursor == '\0')
      {
        return ProcessLiveness::UNKNOWN;
      }
      const char* token_start = cursor;
      while (*cursor != '\0' && *cursor != ' ' && *cursor != '\n')
      {
        ++cursor;
      }

      if (field == 3 && (*token_start == 'Z' || *token_start == 'X'))
      {
        leader_exited = true;
      }

      if (field == 20)
      {
        char* end_ptr = nullptr;
        const long num_threads = std::strtol(token_start, &end_ptr, 10);
        if (end_ptr == token_start)
        {
          return ProcessLiveness::UNKNOWN;
        }
        if (leader_exited && num_threads <= 1)
        {
          return ProcessLiveness::DEAD;
        }
      }

      if (field == 22)
      {
        char* end_ptr = nullptr;
        const unsigned long long start_val = std::strtoull(token_start, &end_ptr, 10);
        if (end_ptr == token_start || start_val == 0ULL)
        {
          return ProcessLiveness::UNKNOWN;
        }
        identity.pid = pid;
        identity.starttime = static_cast<uint64_t>(start_val);
        return ProcessLiveness::ALIVE;
      }
    }

    return ProcessLiveness::UNKNOWN;
  }

  static ProcessLiveness ProbeProcessLiveness(const ProcessIdentity& identity)
  {
    if (identity.pid == 0U || identity.starttime == 0ULL)
    {
      return ProcessLiveness::DEAD;
    }

    ProcessIdentity current = {};
    const ProcessLiveness status = ReadProcessIdentity(identity.pid, current);
    if (status != ProcessLiveness::ALIVE)
    {
      return status;
    }
    return (current.starttime == identity.starttime) ? ProcessLiveness::ALIVE
                                                     : ProcessLiveness::DEAD;
  }

  static int FutexWait(std::atomic<uint32_t>* word, uint32_t expected,
                       uint32_t timeout_ms)
  {
    struct timespec timeout = {};
    struct timespec* timeout_ptr = nullptr;
    if (timeout_ms != UINT32_MAX)
    {
      timeout.tv_sec = static_cast<time_t>(timeout_ms / 1000U);
      timeout.tv_nsec = static_cast<long>(timeout_ms % 1000U) * 1000000L;
      timeout_ptr = &timeout;
    }

    return static_cast<int>(syscall(SYS_futex, reinterpret_cast<uint32_t*>(word),
                                    FUTEX_WAIT, expected, timeout_ptr, nullptr, 0));
  }

  static int FutexWake(std::atomic<uint32_t>* word)
  {
    return static_cast<int>(syscall(SYS_futex, reinterpret_cast<uint32_t*>(word),
                                    FUTEX_WAKE, INT32_MAX, nullptr, nullptr, 0));
  }

  static bool CheckedComputeSharedBytes(uint32_t slot_count, uint32_t subscriber_capacity,
                                        uint32_t queue_capacity,
                                        uint32_t detached_capacity,
                                        uint32_t topic_name_len, size_t& out_bytes)
  {
    if (slot_count == 0U || subscriber_capacity == 0U || queue_capacity < 2U ||
        detached_capacity == 0U)
    {
      return false;
    }

    const size_t held_words = ComputeHeldWordCount(slot_count);
    size_t offset = sizeof(SharedHeader);
    size_t part = 0U;

    if (!CheckedAdd(offset, static_cast<size_t>(topic_name_len) + 1U, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(SlotControl), offset) ||
        !CheckedMul(sizeof(SlotControl), slot_count, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(SubscriberControl), offset) ||
        !CheckedMul(sizeof(SubscriberControl), subscriber_capacity, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(std::atomic<uint32_t>), offset) ||
        !CheckedMul(sizeof(std::atomic<uint32_t>), subscriber_capacity, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(std::atomic<uint64_t>), offset) ||
        !CheckedMul(subscriber_capacity, held_words, part) ||
        !CheckedMul(sizeof(std::atomic<uint64_t>), part, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(DetachedBorrow), offset) ||
        !CheckedMul(sizeof(DetachedBorrow), detached_capacity, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(Descriptor), offset) ||
        !CheckedMul(subscriber_capacity, queue_capacity, part) ||
        !CheckedMul(sizeof(Descriptor), part, part) || !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    if (!CheckedAlignUp(offset, alignof(TopicData), offset) ||
        !CheckedMul(sizeof(TopicData), slot_count, part) ||
        !CheckedAdd(offset, part, offset))
    {
      return false;
    }

    out_bytes = offset;
    return true;
  }

  static void SetupMappingPointers(MappingState& state, uint8_t* base)
  {
    size_t offset = 0U;

    state.header = reinterpret_cast<SharedHeader*>(base);
    offset += sizeof(SharedHeader);

    state.topic_name_ptr = reinterpret_cast<char*>(base + offset);
    offset += static_cast<size_t>(state.header->topic_name_len) + 1U;

    offset = AlignUp(offset, alignof(SlotControl));
    state.slots = reinterpret_cast<SlotControl*>(base + offset);
    offset += sizeof(SlotControl) * state.slot_count;

    offset = AlignUp(offset, alignof(SubscriberControl));
    state.subscribers = reinterpret_cast<SubscriberControl*>(base + offset);
    offset += sizeof(SubscriberControl) * state.subscriber_capacity;

    offset = AlignUp(offset, alignof(std::atomic<uint32_t>));
    state.balanced_members = reinterpret_cast<std::atomic<uint32_t>*>(base + offset);
    offset += sizeof(std::atomic<uint32_t>) * state.subscriber_capacity;

    offset = AlignUp(offset, alignof(std::atomic<uint64_t>));
    state.slot_masks = reinterpret_cast<std::atomic<uint64_t>*>(base + offset);
    offset += sizeof(std::atomic<uint64_t>) *
              static_cast<size_t>(state.subscriber_capacity) * state.held_word_count;

    offset = AlignUp(offset, alignof(DetachedBorrow));
    state.detached_borrows = reinterpret_cast<DetachedBorrow*>(base + offset);
    offset += sizeof(DetachedBorrow) * state.detached_capacity;

    offset = AlignUp(offset, alignof(Descriptor));
    state.descriptors = reinterpret_cast<Descriptor*>(base + offset);
    offset += sizeof(Descriptor) * static_cast<size_t>(state.subscriber_capacity) *
              state.queue_capacity;

    offset = AlignUp(offset, alignof(TopicData));
    state.payloads = reinterpret_cast<TopicData*>(base + offset);
  }

  bool HeaderMatchesIdentity(const SharedHeader* header, const char* mapped_topic_name,
                             size_t mapping_size) const
  {
    if (header->magic != MAGIC || header->version != VERSION ||
        header->name_key != name_key_ || header->domain_crc32 != domain_crc32_ ||
        header->topic_name_len != topic_name_.size())
    {
      return false;
    }

    const size_t name_offset = sizeof(SharedHeader);
    const size_t name_bytes = topic_name_.size() + 1U;
    if (name_offset > mapping_size || name_bytes > (mapping_size - name_offset))
    {
      return false;
    }

    return std::memcmp(mapped_topic_name, topic_name_.c_str(), name_bytes) == 0;
  }

  bool VerifyFdMatchesShmName(int fd) const
  {
    struct stat fd_st = {};
    if (fstat(fd, &fd_st) != 0)
    {
      return false;
    }

    const int verify_fd = shm_open(shm_name_.c_str(), O_RDONLY, 0600);
    if (verify_fd < 0)
    {
      return false;
    }

    struct stat cur_st = {};
    const bool matches = (fstat(verify_fd, &cur_st) == 0) &&
                         (fd_st.st_dev == cur_st.st_dev) &&
                         (fd_st.st_ino == cur_st.st_ino);
    close(verify_fd);
    return matches;
  }

  static bool UnlockFd(int fd)
  {
    while (flock(fd, LOCK_UN) != 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      return false;
    }
    return true;
  }

  static bool TryLockFdBounded(int fd, uint64_t deadline_ms)
  {
    while (flock(fd, LOCK_EX | LOCK_NB) != 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      if (errno != EWOULDBLOCK || NowWallMonotonicMs() >= deadline_ms)
      {
        return false;
      }
      MonotonicTime::BlockingWaitGuard wait_guard;
      (void)wait_guard;
      usleep(INIT_POLL_US);
    }
    return true;
  }

  ErrorCode ValidatePublisherConfig(uint32_t& detached_cap, size_t& required_bytes) const
  {
    detached_cap = 0U;
    required_bytes = 0U;

    size_t detached_cap_sz = 0U;
    if (!CheckedMul(config_.slot_num, config_.subscriber_num, detached_cap_sz) ||
        detached_cap_sz == 0U ||
        detached_cap_sz > static_cast<size_t>(std::numeric_limits<uint32_t>::max()))
    {
      return ErrorCode::ARG_ERR;
    }
    detached_cap = static_cast<uint32_t>(detached_cap_sz);

    size_t bytes = 0U;
    if (!CheckedComputeSharedBytes(config_.slot_num, config_.subscriber_num,
                                   config_.queue_num, detached_cap,
                                   static_cast<uint32_t>(topic_name_.size()), bytes) ||
        bytes > static_cast<size_t>(std::numeric_limits<off_t>::max()))
    {
      return ErrorCode::ARG_ERR;
    }

    required_bytes = bytes;
    return ErrorCode::OK;
  }

  ErrorCode InitializeLayout(uint32_t detached_cap, size_t bytes)
  {
    if (!Detail::RegisterLinuxShmForkEpochHook())
    {
      return ErrorCode::INIT_ERR;
    }
    if (ftruncate(fd_, static_cast<off_t>(bytes)) != 0 ||
        posix_fallocate(fd_, 0, static_cast<off_t>(bytes)) != 0)
    {
      return ErrorCode::INIT_ERR;
    }

    struct stat st = {};
    if (!GetStat(fd_, st) || st.st_size < static_cast<off_t>(bytes))
    {
      return ErrorCode::INIT_ERR;
    }

    const size_t map_bytes = static_cast<size_t>(st.st_size);
    void* raw_map = mmap(nullptr, map_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (raw_map == MAP_FAILED)
    {
      return ErrorCode::INIT_ERR;
    }

    std::shared_ptr<MappingState> state = std::make_shared<MappingState>();
    state->mapping = raw_map;
    state->mapping_size = map_bytes;
    state->slot_count = config_.slot_num;
    state->subscriber_capacity = config_.subscriber_num;
    state->queue_capacity = config_.queue_num;
    state->detached_capacity = detached_cap;
    state->held_word_count = ComputeHeldWordCount(state->slot_count);
    state->publisher_fork_epoch = CurrentForkEpoch();

    uint8_t* base = static_cast<uint8_t*>(raw_map);
    state->header = reinterpret_cast<SharedHeader*>(base);
    state->header->topic_name_len = static_cast<uint32_t>(topic_name_.size());
    SetupMappingPointers(*state, base);

    state->header->magic = MAGIC;
    state->header->name_key = name_key_;
    state->header->domain_crc32 = domain_crc32_;
    state->header->version = VERSION;
    state->header->data_size = sizeof(TopicData);
    state->header->slot_count = state->slot_count;
    state->header->subscriber_capacity = state->subscriber_capacity;
    state->header->queue_capacity = state->queue_capacity;
    state->header->detached_capacity = state->detached_capacity;
    std::memcpy(state->topic_name_ptr, topic_name_.c_str(), topic_name_.size() + 1U);
    state->header->publisher_pid.store(self_identity_.pid, std::memory_order_release);
    state->header->publisher_starttime.store(self_identity_.starttime,
                                             std::memory_order_release);
    state->header->init_state.store(INIT_CREATING, std::memory_order_release);

    state->header->next_sequence.store(0, std::memory_order_release);
    state->header->publish_failures.store(0, std::memory_order_release);
    state->header->active_detached_count.store(0, std::memory_order_release);

    for (uint32_t i = 0; i < state->slot_count; ++i)
    {
      state->slots[i].owner_state.store(SLOT_FREE, std::memory_order_release);
      state->slots[i].timestamp_us = 0;
      std::construct_at(&state->payloads[i], TopicData{});
    }

    for (uint32_t i = 0; i < state->subscriber_capacity; ++i)
    {
      state->subscribers[i].lifecycle.store(PackLifecycle(SUB_FREE, false, 0U, 0U, 0U),
                                            std::memory_order_release);
      state->subscribers[i].mode.store(
          static_cast<uint32_t>(LinuxSharedSubscriberMode::BROADCAST_FULL),
          std::memory_order_release);
      state->subscribers[i].ready_signal.store(0, std::memory_order_release);
      state->subscribers[i].queue_head.store(0, std::memory_order_release);
      state->subscribers[i].queue_tail.store(0, std::memory_order_release);
      state->subscribers[i].dropped_messages.store(0, std::memory_order_release);
      state->subscribers[i].owner_starttime.store(0, std::memory_order_release);
      state->ZeroSubscriberSlotMask(i);
      state->balanced_members[i].store(INVALID_INDEX, std::memory_order_release);
    }

    for (uint32_t d = 0; d < state->detached_capacity; ++d)
    {
      state->detached_borrows[d].claim.store(PackDetached(DETACHED_FREE, false, 0U, 0U),
                                             std::memory_order_release);
      state->detached_borrows[d].owner_starttime.store(0, std::memory_order_release);
      state->detached_borrows[d].slot_index.store(INVALID_INDEX,
                                                  std::memory_order_release);
      state->detached_borrows[d].reserved = 0U;
    }

    const size_t total_desc =
        static_cast<size_t>(state->subscriber_capacity) * state->queue_capacity;
    for (size_t i = 0; i < total_desc; ++i)
    {
      state->descriptors[i] = Descriptor{};
    }

    publish_targets_.assign(state->subscriber_capacity, INVALID_INDEX);
    occupied_words_.assign(state->held_word_count, 0ULL);
    free_probe_cursor_ = 0U;
    rr_cursor_ = 0U;

    state->header->init_state.store(INIT_READY, std::memory_order_release);
    mapping_ = std::move(state);
    return ErrorCode::OK;
  }

  ErrorCode AttachLayout()
  {
    const uint64_t deadline_ms = NowWallMonotonicMs() + INIT_WAIT_TIMEOUT_MS;
    uint32_t reopen_count = 0U;

    auto try_reopen_fresh_fd = [&](ErrorCode& out_err) -> bool
    {
      if (NowWallMonotonicMs() >= deadline_ms)
      {
        out_err = ErrorCode::NOT_FOUND;
        return false;
      }
      const int fresh_fd = shm_open(shm_name_.c_str(), O_RDWR, 0600);
      if (fresh_fd < 0)
      {
        out_err = (errno == ENOENT) ? ErrorCode::NOT_FOUND : ErrorCode::INIT_ERR;
        return false;
      }
      close(fd_);
      fd_ = fresh_fd;
      if (++reopen_count > 1U)
      {
        MonotonicTime::BlockingWaitGuard wait_guard;
        (void)wait_guard;
        usleep(INIT_POLL_US);
      }
      return true;
    };

    while (true)
    {
      struct stat st = {};
      if (!GetStat(fd_, st))
      {
        return ErrorCode::INIT_ERR;
      }
      while (st.st_size < static_cast<off_t>(sizeof(SharedHeader)))
      {
        if (!VerifyFdMatchesShmName(fd_))
        {
          ErrorCode reopen_err = ErrorCode::NOT_FOUND;
          if (!try_reopen_fresh_fd(reopen_err))
          {
            return reopen_err;
          }
          if (!GetStat(fd_, st))
          {
            return ErrorCode::INIT_ERR;
          }
          continue;
        }
        if (NowWallMonotonicMs() >= deadline_ms)
        {
          return ErrorCode::NOT_FOUND;
        }
        {
          MonotonicTime::BlockingWaitGuard wait_guard;
          (void)wait_guard;
          usleep(INIT_POLL_US);
        }
        if (!GetStat(fd_, st))
        {
          return ErrorCode::INIT_ERR;
        }
      }

      const size_t map_bytes = static_cast<size_t>(st.st_size);
      void* raw_map =
          mmap(nullptr, map_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
      if (raw_map == MAP_FAILED)
      {
        return ErrorCode::INIT_ERR;
      }

      std::shared_ptr<MappingState> state = std::make_shared<MappingState>();
      state->mapping = raw_map;
      state->mapping_size = map_bytes;

      uint8_t* base = static_cast<uint8_t*>(raw_map);
      SharedHeader* header = reinterpret_cast<SharedHeader*>(base);

      bool need_reopen = false;
      while (true)
      {
        const uint32_t init_state = header->init_state.load(std::memory_order_acquire);
        if (init_state == INIT_READY)
        {
          break;
        }
        if (init_state == INIT_CREATING)
        {
          const ProcessIdentity pub_id = {
              header->publisher_pid.load(std::memory_order_acquire),
              header->publisher_starttime.load(std::memory_order_acquire),
          };
          if (pub_id.pid != 0U && pub_id.starttime != 0U &&
              ProbeProcessLiveness(pub_id) == ProcessLiveness::DEAD)
          {
            if (!VerifyFdMatchesShmName(fd_))
            {
              need_reopen = true;
              break;
            }
            return ErrorCode::INIT_ERR;
          }
        }
        if (!VerifyFdMatchesShmName(fd_))
        {
          need_reopen = true;
          break;
        }
        if (NowWallMonotonicMs() >= deadline_ms)
        {
          return ErrorCode::TIMEOUT;
        }
        {
          MonotonicTime::BlockingWaitGuard wait_guard;
          (void)wait_guard;
          usleep(INIT_POLL_US);
        }
      }

      if (need_reopen || !VerifyFdMatchesShmName(fd_))
      {
        state.reset();
        ErrorCode reopen_err = ErrorCode::NOT_FOUND;
        if (!try_reopen_fresh_fd(reopen_err))
        {
          return reopen_err;
        }
        continue;
      }

      if (header->magic != MAGIC || header->version != VERSION ||
          header->data_size != sizeof(TopicData))
      {
        return ErrorCode::CHECK_ERR;
      }

      size_t required_bytes = 0;
      if (!CheckedComputeSharedBytes(header->slot_count, header->subscriber_capacity,
                                     header->queue_capacity, header->detached_capacity,
                                     header->topic_name_len, required_bytes) ||
          required_bytes > map_bytes)
      {
        return ErrorCode::CHECK_ERR;
      }

      state->slot_count = header->slot_count;
      state->subscriber_capacity = header->subscriber_capacity;
      state->queue_capacity = header->queue_capacity;
      state->detached_capacity = header->detached_capacity;
      state->held_word_count = ComputeHeldWordCount(state->slot_count);
      SetupMappingPointers(*state, base);

      if (!HeaderMatchesIdentity(state->header, state->topic_name_ptr, map_bytes))
      {
        return ErrorCode::CHECK_ERR;
      }

      mapping_ = std::move(state);
      return ErrorCode::OK;
    }
  }

  bool TryReclaimAndCreateLocked(bool& created_new_fd, uint64_t deadline_ms)
  {
    created_new_fd = false;
    const int stale_fd = shm_open(shm_name_.c_str(), O_RDWR, 0600);
    if (stale_fd < 0)
    {
      return errno == ENOENT;
    }

    while (flock(stale_fd, LOCK_EX | LOCK_NB) != 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      if (errno != EWOULDBLOCK)
      {
        close(stale_fd);
        return false;
      }
      if (!VerifyFdMatchesShmName(stale_fd))
      {
        close(stale_fd);
        return true;
      }
      if (NowWallMonotonicMs() >= deadline_ms)
      {
        close(stale_fd);
        return false;
      }
      MonotonicTime::BlockingWaitGuard wait_guard;
      (void)wait_guard;
      usleep(INIT_POLL_US);
    }

    if (!VerifyFdMatchesShmName(stale_fd))
    {
      (void)UnlockFd(stale_fd);
      close(stale_fd);
      return true;
    }

    struct stat st = {};
    if (!GetStat(stale_fd, st))
    {
      (void)UnlockFd(stale_fd);
      close(stale_fd);
      return false;
    }
    bool reclaim = false;
    if (st.st_size < static_cast<off_t>(sizeof(SharedHeader)))
    {
      reclaim = true;
    }
    else
    {
      const size_t map_bytes = static_cast<size_t>(st.st_size);
      void* raw_map =
          mmap(nullptr, map_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, stale_fd, 0);
      if (raw_map != MAP_FAILED)
      {
        uint8_t* base = static_cast<uint8_t*>(raw_map);
        auto* header = reinterpret_cast<SharedHeader*>(base);
        const char* mapped_topic =
            reinterpret_cast<const char*>(base + sizeof(SharedHeader));
        const uint32_t init_state = header->init_state.load(std::memory_order_acquire);

        if (init_state == INIT_UNSET)
        {
          reclaim = true;
        }
        else if (HeaderMatchesIdentity(header, mapped_topic, map_bytes))
        {
          const ProcessIdentity publisher_identity = {
              header->publisher_pid.load(std::memory_order_acquire),
              header->publisher_starttime.load(std::memory_order_acquire),
          };
          reclaim = (ProbeProcessLiveness(publisher_identity) == ProcessLiveness::DEAD);
        }

        munmap(raw_map, map_bytes);
      }
    }

    if (!reclaim)
    {
      (void)UnlockFd(stale_fd);
      close(stale_fd);
      return false;
    }

    if (shm_unlink(shm_name_.c_str()) != 0 && errno != ENOENT)
    {
      (void)UnlockFd(stale_fd);
      close(stale_fd);
      return false;
    }

    fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd_ >= 0)
    {
      if (!TryLockFdBounded(fd_, deadline_ms))
      {
        close(fd_);
        fd_ = -1;
      }
      else
      {
        created_new_fd = true;
      }
    }

    (void)UnlockFd(stale_fd);
    close(stale_fd);
    return true;
  }

  void Open()
  {
    open_status_ = ErrorCode::STATE_ERR;
    open_ok_ = false;

    if (topic_name_.size() >
        static_cast<size_t>(std::numeric_limits<uint32_t>::max() - 1U))
    {
      open_status_ = ErrorCode::ARG_ERR;
      return;
    }

    if (publisher_)
    {
      uint32_t detached_cap = 0U;
      size_t required_bytes = 0U;
      const ErrorCode cfg_err = ValidatePublisherConfig(detached_cap, required_bytes);
      if (cfg_err != ErrorCode::OK)
      {
        open_status_ = cfg_err;
        return;
      }

      if (self_identity_.starttime == 0U)
      {
        open_status_ = ErrorCode::INIT_ERR;
        return;
      }

      const uint64_t deadline_ms = NowWallMonotonicMs() + INIT_WAIT_TIMEOUT_MS;
      for (int attempt = 0; attempt < 8; ++attempt)
      {
        fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd_ >= 0)
        {
          if (!TryLockFdBounded(fd_, deadline_ms))
          {
            close(fd_);
            fd_ = -1;
            open_status_ = ErrorCode::BUSY;
            return;
          }
        }
        else
        {
          if (errno != EEXIST)
          {
            open_status_ = ErrorCode::INIT_ERR;
            return;
          }

          bool created_new_fd = false;
          if (!TryReclaimAndCreateLocked(created_new_fd, deadline_ms))
          {
            open_status_ = ErrorCode::BUSY;
            return;
          }
          if (!created_new_fd)
          {
            if (NowWallMonotonicMs() >= deadline_ms)
            {
              open_status_ = ErrorCode::BUSY;
              return;
            }
            continue;
          }
        }

        if (!VerifyFdMatchesShmName(fd_))
        {
          (void)UnlockFd(fd_);
          close(fd_);
          fd_ = -1;
          continue;
        }

        open_status_ = InitializeLayout(detached_cap, required_bytes);
        if (open_status_ != ErrorCode::OK && VerifyFdMatchesShmName(fd_))
        {
          (void)shm_unlink(shm_name_.c_str());
        }
        (void)UnlockFd(fd_);
        break;
      }

      if (fd_ < 0 && open_status_ == ErrorCode::STATE_ERR)
      {
        open_status_ = ErrorCode::BUSY;
      }
    }
    else
    {
      fd_ = shm_open(shm_name_.c_str(), O_RDWR, 0600);
      if (fd_ < 0)
      {
        open_status_ = (errno == ENOENT) ? ErrorCode::NOT_FOUND : ErrorCode::INIT_ERR;
        return;
      }

      open_status_ = AttachLayout();
    }

    if (fd_ >= 0)
    {
      close(fd_);
      fd_ = -1;
    }

    open_ok_ = (open_status_ == ErrorCode::OK);
  }

  static bool GetStat(int fd, struct stat& st)
  {
    st = {};
    return fstat(fd, &st) == 0;
  }

  bool PublisherValid() const
  {
    if (!publisher_ || mapping_ == nullptr || mapping_->header == nullptr)
    {
      return false;
    }

    const ProcessIdentity owner = {
        mapping_->header->publisher_pid.load(std::memory_order_acquire),
        mapping_->header->publisher_starttime.load(std::memory_order_acquire),
    };
    return mapping_->publisher_fork_epoch == CurrentForkEpoch() &&
           owner.pid == self_identity_.pid && owner.starttime == self_identity_.starttime;
  }

  ErrorCode RegisterBalancedSubscriber(uint32_t subscriber_index)
  {
    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      uint32_t expected = INVALID_INDEX;
      if (mapping_->balanced_members[i].compare_exchange_strong(
              expected, subscriber_index, std::memory_order_acq_rel,
              std::memory_order_relaxed))
      {
        return ErrorCode::OK;
      }
    }
    return ErrorCode::FULL;
  }

  void UnregisterBalancedSubscriber(uint32_t subscriber_index)
  {
    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      uint32_t expected = subscriber_index;
      (void)mapping_->balanced_members[i].compare_exchange_strong(
          expected, INVALID_INDEX, std::memory_order_acq_rel, std::memory_order_relaxed);
    }
  }

  bool TryPinActiveSubscriber(uint32_t subscriber_index, uint64_t& pinned_lifecycle)
  {
    SubscriberControl& control = mapping_->subscribers[subscriber_index];
    uint64_t cur = control.lifecycle.load(std::memory_order_acquire);
    while (SubStateOf(cur) == SUB_ACTIVE)
    {
      const uint64_t next = PackLifecycle(SUB_ACTIVE, true, SubGenOf(cur),
                                          SubInflightOf(cur) + 1U, SubPidOf(cur));
      if (control.lifecycle.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                                  std::memory_order_acquire))
      {
        pinned_lifecycle = next;
        return true;
      }
    }
    return false;
  }

  void UnpinSubscriber(uint32_t subscriber_index)
  {
    mapping_->subscribers[subscriber_index].lifecycle.fetch_sub(
        SUB_INFLIGHT_ONE, std::memory_order_release);
  }

  ProcessLiveness CheckSubscriberLiveness(uint32_t subscriber_index,
                                          uint64_t lifecycle_val) const
  {
    const uint32_t pid = SubPidOf(lifecycle_val);
    if (!SubOwnerReady(lifecycle_val))
    {
      ProcessIdentity cur = {};
      return ReadProcessIdentity(pid, cur);
    }
    const uint64_t starttime =
        mapping_->subscribers[subscriber_index].owner_starttime.load(
            std::memory_order_acquire);
    const uint64_t recheck =
        mapping_->subscribers[subscriber_index].lifecycle.load(std::memory_order_acquire);
    constexpr uint64_t NON_INFLIGHT_MASK = ~(SUB_INFLIGHT_MASK << SUB_INFLIGHT_SHIFT);
    if ((recheck & NON_INFLIGHT_MASK) != (lifecycle_val & NON_INFLIGHT_MASK))
    {
      return ProcessLiveness::UNKNOWN;
    }
    return ProbeProcessLiveness({pid, starttime});
  }

  bool SelectBalancedSubscriber(uint32_t& subscriber_index, bool& saw_live_member)
  {
    saw_live_member = false;
    const uint64_t base = rr_cursor_++;
    for (uint32_t offset = 0; offset < mapping_->subscriber_capacity; ++offset)
    {
      const uint32_t member_index =
          mapping_->balanced_members[(base + offset) % mapping_->subscriber_capacity]
              .load(std::memory_order_acquire);
      if (member_index == INVALID_INDEX)
      {
        continue;
      }

      uint64_t pinned_val = 0;
      if (!TryPinActiveSubscriber(member_index, pinned_val))
      {
        continue;
      }

      if (mapping_->subscribers[member_index].mode.load(std::memory_order_acquire) !=
          static_cast<uint32_t>(LinuxSharedSubscriberMode::BALANCE_RR))
      {
        UnpinSubscriber(member_index);
        continue;
      }

      if (CheckSubscriberLiveness(member_index, pinned_val) == ProcessLiveness::DEAD)
      {
        UnpinSubscriber(member_index);
        ReclaimSubscriber(member_index, pinned_val);
        continue;
      }

      if (!QueueHasSpace(member_index))
      {
        saw_live_member = true;
        UnpinSubscriber(member_index);
        continue;
      }

      subscriber_index = member_index;
      return true;
    }
    return false;
  }

  bool ReclaimSubscriber(uint32_t subscriber_index, uint64_t expected_lifecycle)
  {
    SubscriberControl& control = mapping_->subscribers[subscriber_index];
    const uint32_t reclaimer_pid = static_cast<uint32_t>(getpid());
    const uint32_t expected_gen = SubGenOf(expected_lifecycle);
    const uint64_t expected_base =
        expected_lifecycle & ~(SUB_INFLIGHT_MASK << SUB_INFLIGHT_SHIFT);
    uint64_t cur = control.lifecycle.load(std::memory_order_acquire);
    uint32_t reclaimed_gen = expected_gen;

    while (true)
    {
      const uint32_t state = SubStateOf(cur);
      if (state == SUB_FREE || SubGenOf(cur) != expected_gen || SubInflightOf(cur) != 0U)
      {
        return false;
      }
      if (CheckSubscriberLiveness(subscriber_index, cur) != ProcessLiveness::DEAD)
      {
        return false;
      }

      reclaimed_gen = NextGeneration(expected_gen);
      const uint64_t next =
          PackLifecycle(SUB_RECLAIMING, false, reclaimed_gen, 0U, reclaimer_pid);
      if (control.lifecycle.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                                  std::memory_order_acquire))
      {
        break;
      }
    }

    UnregisterBalancedSubscriber(subscriber_index);
    mapping_->ZeroSubscriberSlotMask(subscriber_index);
    control.queue_head.store(0, std::memory_order_release);
    control.queue_tail.store(0, std::memory_order_release);
    control.ready_signal.store(0, std::memory_order_release);
    control.dropped_messages.store(0, std::memory_order_release);
    control.mode.store(static_cast<uint32_t>(LinuxSharedSubscriberMode::BROADCAST_FULL),
                       std::memory_order_release);
    uint64_t expected_reclaiming =
        PackLifecycle(SUB_RECLAIMING, false, reclaimed_gen, 0U, reclaimer_pid);
    (void)control.lifecycle.compare_exchange_strong(
        expected_reclaiming, PackLifecycle(SUB_FREE, false, reclaimed_gen, 0U, 0U),
        std::memory_order_acq_rel, std::memory_order_relaxed);
    return true;
  }

  static void PostReady(SubscriberControl& control)
  {
    control.ready_signal.store(1, std::memory_order_release);
    FutexWake(&control.ready_signal);
  }

  static bool HasQueuedData(const SubscriberControl& control)
  {
    return HeadIndex(control.queue_head.load(std::memory_order_acquire)) !=
           control.queue_tail.load(std::memory_order_acquire);
  }

  static ErrorCode WaitReady(SubscriberControl& control, uint32_t timeout_ms)
  {
    if (HasQueuedData(control))
    {
      return ErrorCode::OK;
    }

    const bool infinite_wait = (timeout_ms == UINT32_MAX);
    const uint64_t deadline_ms = infinite_wait ? 0 : (NowMonotonicMs() + timeout_ms);

    while (true)
    {
      // 先清提示再检查队列，覆盖检查与进入 futex 等待之间的发布。
      // Clear the hint before checking the queue so a later publication prevents sleep.
      control.ready_signal.exchange(0, std::memory_order_acq_rel);
      if (HasQueuedData(control))
      {
        return ErrorCode::OK;
      }

      uint32_t wait_ms = UINT32_MAX;
      if (!infinite_wait)
      {
        wait_ms = MonotonicTime::RemainingMilliseconds(deadline_ms);
        if (wait_ms == 0)
        {
          return ErrorCode::TIMEOUT;
        }
      }

      wait_ms = MonotonicTime::WaitSliceMilliseconds(wait_ms);

      int futex_ans = 0;
      int futex_errno = 0;
      {
        MonotonicTime::BlockingWaitGuard wait_guard;
        (void)wait_guard;
        futex_ans = FutexWait(&control.ready_signal, 0, wait_ms);
        futex_errno = errno;
      }

      if (futex_ans == 0 || futex_errno == EAGAIN || futex_errno == EINTR)
      {
        continue;
      }

      if (futex_errno == ETIMEDOUT)
      {
        if (infinite_wait)
        {
          continue;
        }
        if (MonotonicTime::RemainingMilliseconds(deadline_ms) == 0 &&
            !HasQueuedData(control))
        {
          return ErrorCode::TIMEOUT;
        }
        continue;
      }

      return ErrorCode::FAILED;
    }
  }

  void ScavengeDeadSubscribers()
  {
    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      const uint64_t val =
          mapping_->subscribers[i].lifecycle.load(std::memory_order_acquire);
      if (SubStateOf(val) == SUB_FREE)
      {
        continue;
      }

      if (CheckSubscriberLiveness(i, val) == ProcessLiveness::DEAD)
      {
        ReclaimSubscriber(i, val);
      }
    }

    mapping_->ReclaimDeadDetachedBorrows();
  }

  bool QueueHasSpace(uint32_t subscriber_index) const
  {
    const SubscriberControl& control = mapping_->subscribers[subscriber_index];
    const uint64_t head = HeadIndex(control.queue_head.load(std::memory_order_acquire));
    const uint64_t tail = control.queue_tail.load(std::memory_order_acquire);
    return (tail - head) < (mapping_->queue_capacity - 1U);
  }

  void PushDescriptor(uint32_t subscriber_index, uint32_t slot_index, uint64_t sequence)
  {
    SubscriberControl& control = mapping_->subscribers[subscriber_index];
    Descriptor* ring = mapping_->DescriptorRing(subscriber_index);

    const uint64_t tail = control.queue_tail.load(std::memory_order_relaxed);
    Descriptor& cell = ring[tail % mapping_->queue_capacity];
    cell.slot_index = slot_index;
    cell.reserved = 0U;
    cell.sequence = sequence;
    control.queue_tail.store(tail + 1ULL, std::memory_order_release);
    PostReady(control);
  }

  ErrorCode TryPopDescriptor(uint32_t subscriber_index, Descriptor& descriptor,
                             bool has_deadline, uint64_t deadline_ms)
  {
    SubscriberControl& control = mapping_->subscribers[subscriber_index];
    Descriptor* ring = mapping_->DescriptorRing(subscriber_index);
    const uint32_t cap = mapping_->queue_capacity;
    uint32_t claim_spins = 0U;

    while (true)
    {
      const uint64_t raw_head = control.queue_head.load(std::memory_order_acquire);
      if (HeadClaimed(raw_head))
      {
        if (has_deadline && NowMonotonicMs() >= deadline_ms)
        {
          return ErrorCode::TIMEOUT;
        }
        if (++claim_spins >= 64U)
        {
          if (mapping_->PublisherDead())
          {
            return ErrorCode::STATE_ERR;
          }
          MonotonicTime::BlockingWaitGuard wait_guard;
          (void)wait_guard;
          usleep(10);
          claim_spins = 0U;
        }
        continue;
      }

      claim_spins = 0U;
      const uint64_t head = HeadIndex(raw_head);
      const uint64_t tail = control.queue_tail.load(std::memory_order_acquire);
      if (head >= tail)
      {
        return ErrorCode::EMPTY;
      }

      uint64_t expected = PackHead(head, false);
      if (control.queue_head.compare_exchange_weak(expected, PackHead(head, true),
                                                   std::memory_order_acq_rel,
                                                   std::memory_order_acquire))
      {
        descriptor = ring[head % cap];
        control.queue_head.store(PackHead(head + 1ULL, false), std::memory_order_release);
        return ErrorCode::OK;
      }

      if (has_deadline && NowMonotonicMs() >= deadline_ms)
      {
        return ErrorCode::TIMEOUT;
      }
    }
  }

  ErrorCode DropDescriptor(uint32_t subscriber_index, bool& subscriber_reclaimed)
  {
    subscriber_reclaimed = false;
    SubscriberControl& control = mapping_->subscribers[subscriber_index];
    Descriptor* ring = mapping_->DescriptorRing(subscriber_index);
    const uint32_t cap = mapping_->queue_capacity;
    uint32_t claim_spins = 0U;

    while (true)
    {
      const uint64_t raw_head = control.queue_head.load(std::memory_order_acquire);
      if (HeadClaimed(raw_head))
      {
        if (++claim_spins >= 64U)
        {
          const uint64_t lifecycle = control.lifecycle.load(std::memory_order_acquire);
          if (CheckSubscriberLiveness(subscriber_index, lifecycle) ==
              ProcessLiveness::DEAD)
          {
            UnpinSubscriber(subscriber_index);
            ReclaimSubscriber(subscriber_index, lifecycle);
            subscriber_reclaimed = true;
            return ErrorCode::EMPTY;
          }
          MonotonicTime::BlockingWaitGuard wait_guard;
          (void)wait_guard;
          usleep(10);
          claim_spins = 0U;
        }
        continue;
      }

      claim_spins = 0U;
      const uint64_t head = HeadIndex(raw_head);
      const uint64_t tail = control.queue_tail.load(std::memory_order_acquire);
      if (head >= tail || (tail - head) < (cap - 1U))
      {
        return ErrorCode::EMPTY;
      }

      uint64_t expected = PackHead(head, false);
      if (control.queue_head.compare_exchange_weak(expected, PackHead(head, true),
                                                   std::memory_order_acq_rel,
                                                   std::memory_order_acquire))
      {
        const uint32_t dropped_slot = ring[head % cap].slot_index;
        control.queue_head.store(PackHead(head + 1ULL, false), std::memory_order_release);
        control.dropped_messages.fetch_add(1, std::memory_order_relaxed);
        mapping_->ClearSubscriberSlotBit(subscriber_index, dropped_slot);
        return ErrorCode::OK;
      }
    }
  }

  ErrorCode AcquireFreeSlot(uint32_t& slot_index)
  {
    std::fill(occupied_words_.begin(), occupied_words_.end(), 0ULL);

    const uint32_t word_count = mapping_->held_word_count;
    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      if (SubStateOf(mapping_->subscribers[i].lifecycle.load(
              std::memory_order_acquire)) == SUB_FREE)
      {
        continue;
      }
      const std::atomic<uint64_t>* words = mapping_->SubMaskWords(i);
      for (uint32_t w = 0; w < word_count; ++w)
      {
        occupied_words_[w] |= words[w].load(std::memory_order_acquire);
      }
    }

    if (mapping_->header->active_detached_count.load(std::memory_order_acquire) != 0U)
    {
      for (uint32_t d = 0; d < mapping_->detached_capacity; ++d)
      {
        const uint32_t state = DetachedStateOf(
            mapping_->detached_borrows[d].claim.load(std::memory_order_acquire));
        if (state != DETACHED_ACTIVE)
        {
          continue;
        }
        const uint32_t borrowed_slot =
            mapping_->detached_borrows[d].slot_index.load(std::memory_order_acquire);
        if (borrowed_slot < mapping_->slot_count)
        {
          occupied_words_[borrowed_slot >> 6U] |= (1ULL << (borrowed_slot & 63U));
        }
      }
    }

    const uint32_t total_slots = mapping_->slot_count;
    for (uint32_t offset = 0; offset < total_slots; ++offset)
    {
      const uint32_t candidate = (free_probe_cursor_ + offset) % total_slots;
      const uint32_t word = candidate >> 6U;
      const uint64_t bit = 1ULL << (candidate & 63U);
      if ((occupied_words_[word] & bit) != 0ULL)
      {
        continue;
      }

      uint32_t expected = SLOT_FREE;
      if (mapping_->slots[candidate].owner_state.compare_exchange_strong(
              expected, SLOT_PUBLISHER, std::memory_order_acq_rel,
              std::memory_order_relaxed))
      {
        free_probe_cursor_ = (candidate + 1U) % total_slots;
        slot_index = candidate;
        return ErrorCode::OK;
      }
    }

    return ErrorCode::FULL;
  }

  template <bool HAS_TIMESTAMP>
  ErrorCode PublishData(SharedData& data,
                        MicrosecondTimestamp timestamp = MicrosecondTimestamp())
  {
    if (!data.Valid() || data.state_ != SharedDataState::PUBLISHER ||
        data.mapping_.get() != mapping_.get())
    {
      return ErrorCode::STATE_ERR;
    }

    uint32_t target_count = 0U;
    bool has_balanced_subscriber = false;

    auto fail_full = [&]() -> ErrorCode
    {
      for (uint32_t k = 0; k < target_count; ++k)
      {
        UnpinSubscriber(publish_targets_[k]);
      }
      mapping_->header->publish_failures.fetch_add(1, std::memory_order_relaxed);
      data.Reset();
      return ErrorCode::FULL;
    };

    for (uint32_t i = 0; i < mapping_->subscriber_capacity; ++i)
    {
      uint64_t pinned_val = 0U;
      if (!TryPinActiveSubscriber(i, pinned_val))
      {
        continue;
      }

      const LinuxSharedSubscriberMode mode = static_cast<LinuxSharedSubscriberMode>(
          mapping_->subscribers[i].mode.load(std::memory_order_acquire));
      if (mode == LinuxSharedSubscriberMode::BALANCE_RR)
      {
        UnpinSubscriber(i);
        has_balanced_subscriber = true;
        continue;
      }

      if (!QueueHasSpace(i))
      {
        if (CheckSubscriberLiveness(i, pinned_val) == ProcessLiveness::DEAD)
        {
          UnpinSubscriber(i);
          ReclaimSubscriber(i, pinned_val);
          continue;
        }

        if (mode == LinuxSharedSubscriberMode::BROADCAST_DROP_OLD)
        {
          bool reclaimed = false;
          const ErrorCode drop_ans = DropDescriptor(i, reclaimed);
          if (reclaimed)
          {
            continue;
          }
          if (!(drop_ans == ErrorCode::OK ||
                (drop_ans == ErrorCode::EMPTY && QueueHasSpace(i))))
          {
            UnpinSubscriber(i);
            return fail_full();
          }
        }
        else
        {
          mapping_->subscribers[i].dropped_messages.fetch_add(1,
                                                              std::memory_order_relaxed);
          UnpinSubscriber(i);
          return fail_full();
        }
      }

      publish_targets_[target_count++] = i;
    }

    if (has_balanced_subscriber)
    {
      uint32_t balanced_target = INVALID_INDEX;
      bool saw_live_member = false;
      if (!SelectBalancedSubscriber(balanced_target, saw_live_member))
      {
        if (saw_live_member)
        {
          ScavengeDeadSubscribers();
          if (!SelectBalancedSubscriber(balanced_target, saw_live_member) &&
              saw_live_member)
          {
            return fail_full();
          }
        }
        if (balanced_target == INVALID_INDEX)
        {
          has_balanced_subscriber = false;
        }
      }
      if (has_balanced_subscriber)
      {
        publish_targets_[target_count++] = balanced_target;
      }
    }

    if (target_count == 0U)
    {
      data.Reset();
      return ErrorCode::OK;
    }

    const uint64_t sequence =
        mapping_->header->next_sequence.fetch_add(1, std::memory_order_acq_rel) + 1ULL;
    if constexpr (!HAS_TIMESTAMP)
    {
      timestamp = NowMessageTimestamp();
    }
    mapping_->slots[data.slot_index_].timestamp_us = ToSharedTimestamp(timestamp);

    const uint32_t slot_index = data.slot_index_;
    for (uint32_t k = 0; k < target_count; ++k)
    {
      const uint32_t sub_idx = publish_targets_[k];
      mapping_->SetSubscriberSlotBit(sub_idx, slot_index);
      PushDescriptor(sub_idx, slot_index, sequence);
      UnpinSubscriber(sub_idx);
    }

    mapping_->slots[slot_index].owner_state.store(SLOT_FREE, std::memory_order_release);

    data.mapping_.reset();
    data.slot_index_ = INVALID_INDEX;
    data.sequence_ = 0;
    data.state_ = SharedDataState::EMPTY;
    return ErrorCode::OK;
  }

  bool publisher_ = false;
  LinuxSharedTopicConfig config_;
  uint32_t domain_crc32_ = 0;
  std::string topic_name_;
  uint64_t name_key_ = 0;
  std::string shm_name_;
  ProcessIdentity self_identity_ = {};

  int fd_ = -1;
  std::shared_ptr<MappingState> mapping_;
  std::vector<uint32_t> publish_targets_;
  std::vector<uint64_t> occupied_words_;
  uint32_t free_probe_cursor_ = 0;
  uint64_t rr_cursor_ = 0;

  bool open_ok_ = false;
  ErrorCode open_status_ = ErrorCode::STATE_ERR;
};

}  // namespace LibXR

#endif
