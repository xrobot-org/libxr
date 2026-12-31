#pragma once

#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "libxr_type.hpp"
#include "lockfree_list.hpp"
#include "queue.hpp"
#include "semaphore.hpp"
#include "thread.hpp"

namespace LibXR
{
class Mutex;
/// @brief topic 可承载 payload 的类型约束 / Type constraint for topic payloads
template <typename Data>
concept TopicPayload =
    !std::is_reference_v<Data> && !std::is_const_v<Data> && !std::is_volatile_v<Data> &&
    std::is_object_v<Data> && !std::is_polymorphic_v<Data> &&
    std::is_default_constructible_v<Data> && std::is_copy_assignable_v<Data> &&
    std::is_trivially_destructible_v<Data>;

/// @brief 在模板上下文断言 payload 满足 topic 契约 / Assert payload satisfies topic
/// contract
template <typename Data>
constexpr void CheckTopicPayload()
{
  static_assert(TopicPayload<Data>,
                "LibXR::Topic typed payload must be a non-cv/ref, non-polymorphic "
                "object type that is default-constructible, copy-assignable, and "
                "trivially destructible.");
}

/**
 * @brief 发布订阅主题 / Publish-subscribe topic
 *
 * 精确类型的消息通道，发布时同步通知挂接的订阅者，自身不缓存最新消息。
 * Exact-typed message channel: synchronously notifies attached subscribers on publish
 * without caching the latest value.
 *
 * @note `Topic` 与 `Topic::Domain` 仅按名称的 32 位 CRC32 键标识，不存原串也不做
 *       字符串比对；同域 topic 名与全局 domain 名的 CRC32 须互不碰撞（偶然碰撞视作
 *       同一对象，契约冲突在所有构建中触发致命错误）。
 *       `Topic` and `Topic::Domain` identify names solely by 32-bit CRC32 without
 *       storing or comparing strings; callers must avoid CRC32 collisions within a
 *       domain and across domains (collisions alias, raising fatal errors on contract
 *       mismatches in all builds).
 */
class Topic
{
  /// @brief topic 发布路径内部锁状态 / Internal publish-path lock state
  enum class LockState : uint32_t
  {
    UNLOCKED = 0,           ///< 未加锁 / Unlocked
    LOCKED = 1,             ///< 原子快路径加锁 / Locked via atomic fast path
    USE_MUTEX = UINT32_MAX  ///< 使用互斥量串行化 / Serialized via mutex
  };

 public:
  /// @brief topic 运行时状态块 / Runtime state block of one topic
  struct Block : public LockFreeList::BaseNode
  {
    /// @brief 构造 topic 运行时状态块 / Construct topic runtime state block
    Block(TypeID::ID type_id, uint32_t size, uint32_t alignment, uint32_t key_crc32,
          bool multi_publisher);

    Block(const Block&) = delete;
    Block& operator=(const Block&) = delete;

    LockFreeList subers;          ///< 订阅者链表 / Attached subscribers
    TypeID::ID payload_type_id;   ///< 精确 payload 类型标识 / Exact payload type ID
    Mutex* mutex;                 ///< 多发布者互斥量 / Multi-publisher mutex
    std::atomic<LockState> busy;  ///< 发布串行化状态 / Publish serialization state
    uint32_t payload_size;        ///< payload 固定字节数 / Fixed payload size
    uint32_t payload_alignment;   ///< payload 对齐要求 / Payload alignment
    uint32_t crc32;               ///< 主题名 CRC32 键 / Topic name CRC32 key
  };

#ifndef __DOXYGEN__
  struct PackedDataHeader;
  template <typename Data>
  class PackedData;
  static constexpr uint8_t PACKET_PREFIX = 0x5A;   ///< 包前缀 / Packet prefix
  static constexpr uint8_t PACKET_VERSION = 0x01;  ///< 协议版本 / Protocol version
  static constexpr size_t PACK_BASE_SIZE = 17;     ///< 16B 头 + 1B CRC8 / 16B hdr + CRC8
#endif

  using TopicHandle = Block*;  ///< topic 状态块句柄 / Topic state-block handle

  /**
   * @brief 带时间戳与非拥有 `Data*` payload 指针的消息视图（仅在同步回调期间有效） /
   *        Non-owning timestamped `Data*` message view (valid only during synchronous
   *        callback)
   */
  template <typename Data>
  struct MessageView
  {
    static_assert(TopicPayload<Data>);
    MicrosecondTimestamp timestamp;  ///< 消息时间戳 / Message timestamp
    Data* data;                      ///< 本次发布 payload 指针 / Payload pointer
  };

  /**
   * @brief 带时间戳与只读原始字节视图的消息（仅在当前回调期间有效，不拥有字节） /
   *        Timestamped raw byte message view (valid only during callback; non-owning)
   */
  struct RawMessageView
  {
    MicrosecondTimestamp timestamp;  ///< 消息时间戳 / Message timestamp
    ConstRawData payload;            ///< 只读 payload 字节视图 / Read-only payload view
  };

  /// @brief 带时间戳与 payload 副本的消息 / Timestamped message with copied payload
  template <typename Data>
  struct Message
  {
    static_assert(TopicPayload<Data>);
    MicrosecondTimestamp timestamp;  ///< 消息时间戳 / Message timestamp
    Data data;                       ///< payload 副本 / Copied payload
  };

  /// @brief 在普通上下文锁住发布路径 / Lock publish path in normal context
  static void Lock(TopicHandle topic);

  /// @brief 在普通上下文释放发布路径 / Unlock publish path in normal context
  static void Unlock(TopicHandle topic);

  /// @brief 在回调/ISR 上下文锁住发布路径 / Lock publish path from callback or ISR
  static void LockFromCallback(TopicHandle topic);

  /// @brief 在回调/ISR 上下文释放发布路径 / Unlock publish path from callback or ISR
  static void UnlockFromCallback(TopicHandle topic);

  /// @brief 全局域注册表中的侵入式域节点 / Intrusive domain node in global registry
  struct DomainNode
  {
    /// @brief 构造域节点 / Construct domain node
    explicit constexpr DomainNode(uint32_t domain_crc32) noexcept : key(domain_crc32) {}
    ~DomainNode() = default;

    std::atomic<DomainNode*> next_{nullptr};  ///< 下一域节点 / Next domain node
    uint32_t key = 0;                         ///< 域名 CRC32 键 / Domain CRC32 key
    std::atomic<LockFreeList::BaseNode*> topics_head_{
        nullptr};  ///< 域内 topic 链头 / Lock-free topic list head
  };

  /// @brief topic 命名域 / Naming domain grouping topics
  class Domain
  {
   public:
    /**
     * @brief 构造或复用域（仅按 CRC32 标识，只分配不释放） / Construct or reuse
     *        domain (CRC32-keyed, allocate-only)
     * @note 禁止多线程并发首次创建未注册同名域（触发 `REQUIRE(false)`）。无 OS 互斥量，
     *       ThreadX 下可用于静态构造、`tx_application_define` 与调度后。
     *       Concurrent first-time creation of an identical unregistered domain is
     *       forbidden (`REQUIRE(false)`). Mutex-free; safe in ThreadX static ctors,
     *       `tx_application_define`, and post-scheduler context.
     */
    Domain(const char* name);

    DomainNode* node_ = nullptr;  ///< 全局域表节点 / Node in global domain registry
  };

  /// @brief 订阅者类型标签 / Subscriber kind tag
  enum class SuberType : uint8_t
  {
    SYNC = 0,      ///< 同步等待订阅者 / Synchronous subscriber
    ASYNC = 1,     ///< 异步本地缓冲订阅者 / Asynchronous local-buffer subscriber
    CALLBACK = 3,  ///< 回调订阅者 / Callback subscriber
  };

  /// @brief 订阅块侵入式链表公共头 / Intrusive list base header for subscriber blocks
  struct SuberBlock : public LockFreeList::BaseNode
  {
    /// @brief 构造订阅块头 / Construct subscriber block header
    explicit constexpr SuberBlock(SuberType suber_type) noexcept : type(suber_type) {}

    SuberType type;  ///< 订阅块种类 / Concrete subscriber kind
  };

  struct SyncBlock;
  template <typename Data>
  class SyncSubscriber;
  enum class ASyncSubscriberState : uint32_t;
  struct ASyncBlock;
  template <typename Data>
  class ASyncSubscriber;
  class Callback;
  struct CallbackBlock;
  class Server;

  /// @brief 注册回调订阅者 / Register a callback subscriber
  void RegisterCallback(Callback& cb);

  /// @brief 读取当前时间戳 / Read current timestamp
  static MicrosecondTimestamp NowTimestamp();

  /// @brief 构造空 topic 视图 / Construct empty topic view
  constexpr Topic() noexcept = default;

  /**
   * @brief 按显式类型契约构造或查找 topic / Construct or look up topic with runtime
   *        type contract
   * @param name topic 名称 / Topic name
   * @param payload_type_id payload 类型标识 / Payload type ID
   * @param payload_size 固定 payload 字节数 / Fixed payload size
   * @param payload_alignment 对齐要求（非零 2 次幂） / Alignment (non-zero power of 2)
   * @param domain 可选主题域 / Optional domain
   * @param multi_publisher 是否允许多发布者 / Allow serialized multi-publisher use
   * @note 只分配不释放；禁止多线程并发首次创建未注册同名 topic（`REQUIRE(false)`）；
   *       类型或多发布者冲突在所有构建中致命。ThreadX 下 `multi_publisher=true` 需在
   *       `tx_application_define` 或调度启动后调用。
   *       Allocate-only; concurrent first-time creation of same unregistered name is
   *       forbidden (`REQUIRE(false)`); contract mismatches are fatal in all builds.
   *       On ThreadX, `multi_publisher=true` requires `tx_application_define` or later.
   */
  Topic(const char* name, TypeID::ID payload_type_id, size_t payload_size,
        size_t payload_alignment, Domain* domain = nullptr, bool multi_publisher = false);

  /**
   * @brief 按精确类型创建或查找 topic（契约同 `Topic(...)`） / Create or look up topic
   *        by exact payload type (inherits `Topic(...)` contract)
   */
  template <typename Data>
  static Topic CreateTopic(const char* name, Domain* domain = nullptr,
                           bool multi_publisher = false)
  {
    CheckTopicPayload<Data>();
    return Topic(name, TypeID::GetID<Data>(), sizeof(Data), alignof(Data), domain,
                 multi_publisher);
  }

  /// @brief 从已有句柄构造 topic 视图 / Construct topic view from existing handle
  Topic(TopicHandle topic);

  /// @brief 按名称查找已存在 topic（仅按 CRC32 匹配） / Find existing topic by name
  /// (CRC32-keyed)
  static TopicHandle Find(const char* name, Domain* domain = nullptr);

  /**
   * @brief 按精确类型查找或创建 topic（契约同 `Topic(...)`） / Find or create topic
   *        by exact payload type (inherits `Topic(...)` contract)
   */
  template <typename Data>
  static TopicHandle FindOrCreate(const char* name, Domain* domain = nullptr,
                                  bool multi_publisher = false)
  {
    CheckTopicPayload<Data>();
    return CreateTopic<Data>(name, domain, multi_publisher).block_;
  }

  /// @brief 获取固定 payload 字节数 / Get fixed payload size in bytes
  [[nodiscard]] size_t PayloadSize() const
  {
    ASSERT(block_ != nullptr);
    return block_->payload_size;
  }

  /// @brief 获取 payload 对齐要求 / Get payload alignment requirement
  [[nodiscard]] size_t PayloadAlignment() const
  {
    ASSERT(block_ != nullptr);
    return block_->payload_alignment;
  }

  /// @brief 普通上下文发布消息（自动打时间戳） / Publish in normal context (auto
  /// timestamp)
  template <typename Data>
  void Publish(Data& data)
  {
    PublishTyped(data, NowTimestamp(), false, false);
  }

  /// @brief 普通上下文按指定时间戳发布消息 / Publish in normal context with timestamp
  template <typename Data>
  void Publish(Data& data, MicrosecondTimestamp timestamp)
  {
    PublishTyped(data, timestamp, false, false);
  }

  /**
   * @brief 回调/ISR 上下文发布消息（自动打时间戳） / Publish from callback/ISR (auto
   *        timestamp)
   * @pre 仅适用于无互斥量（`multi_publisher = false`）topic，且该 topic
   *      的所有发布者须由上层串行化。
   *      Applies only to mutex-free (`multi_publisher = false`) topics; all publishers
   *      of that topic must be serialized by the caller.
   */
  template <typename Data>
  void PublishFromCallback(Data& data, bool in_isr)
  {
    PublishTyped(data, NowTimestamp(), true, in_isr);
  }

  /**
   * @brief 回调/ISR 上下文按指定时间戳发布消息 / Publish from callback/ISR with
   *        timestamp
   * @pre 仅适用于无互斥量（`multi_publisher = false`）topic，且该 topic
   *      的所有发布者须由上层串行化。
   *      Applies only to mutex-free (`multi_publisher = false`) topics; all publishers
   *      of that topic must be serialized by the caller.
   */
  template <typename Data>
  void PublishFromCallback(Data& data, MicrosecondTimestamp timestamp, bool in_isr)
  {
    PublishTyped(data, timestamp, true, in_isr);
  }

  /// @brief 供 server 路径按已对齐 payload 字节发布 / Publish aligned payload bytes from
  /// server path
  void PublishBytesFromServer(void* payload_addr, size_t payload_size,
                              MicrosecondTimestamp timestamp)
  {
    PublishServerBytes(payload_addr, payload_size, timestamp, false, false);
  }

  /// @brief 供回调/ISR 中的 server 路径按已对齐字节发布 / Publish aligned payload bytes
  /// from server callback/ISR
  void PublishBytesFromServerCallback(void* payload_addr, size_t payload_size,
                                      MicrosecondTimestamp timestamp, bool in_isr)
  {
    PublishServerBytes(payload_addr, payload_size, timestamp, true, in_isr);
  }

  /**
   * @brief 打包强类型消息为 packet（自动时间戳） / Pack typed message into packet (auto
   *        timestamp)
   * @pre wire payload 须为纯连续值字节存储，不含指针、句柄或构造函数建立的内部不变量，
   *      且收发端目标 ABI 与端序一致（无额外编译期或运行期校验）。
   *      Wire payloads must use pure contiguous value-byte storage with no pointers,
   *      handles, or constructor-established internal invariants, with matching target
   *      ABI and endianness across peers (no extra compile-time or runtime checks).
   */
  template <typename Data>
  ErrorCode PackData(const Data& data, PackedData<Data>& packet)
  {
    return PackData(data, packet, NowTimestamp());
  }

  /**
   * @brief 按指定时间戳打包强类型消息为 packet / Pack typed message with timestamp
   * @pre wire payload 须为纯连续值字节存储，不含指针、句柄或构造函数建立的内部不变量，
   *      且收发端目标 ABI 与端序一致（无额外编译期或运行期校验）。
   *      Wire payloads must use pure contiguous value-byte storage with no pointers,
   *      handles, or constructor-established internal invariants, with matching target
   *      ABI and endianness across peers (no extra compile-time or runtime checks).
   */
  template <typename Data>
  ErrorCode PackData(const Data& data, PackedData<Data>& packet,
                     MicrosecondTimestamp timestamp);

  /**
   * @brief 打包原始 payload 字节为 packet（自动时间戳） / Pack raw payload bytes (auto
   *        timestamp)
   * @pre wire payload 须为纯连续值字节存储，不含指针、句柄或构造函数建立的内部不变量，
   *      且收发端目标 ABI 与端序一致（无额外编译期或运行期校验）。
   *      Wire payloads must use pure contiguous value-byte storage with no pointers,
   *      handles, or constructor-established internal invariants, with matching target
   *      ABI and endianness across peers (no extra compile-time or runtime checks).
   */
  ErrorCode PackRaw(ConstRawData data, RawData packet)
  {
    return PackRaw(data, packet, NowTimestamp());
  }

  /**
   * @brief 按指定时间戳打包原始 payload 字节为 packet / Pack raw payload bytes with
   *        timestamp
   * @pre wire payload 须为纯连续值字节存储，不含指针、句柄或构造函数建立的内部不变量，
   *      且收发端目标 ABI 与端序一致（无额外编译期或运行期校验）。
   *      Wire payloads must use pure contiguous value-byte storage with no pointers,
   *      handles, or constructor-established internal invariants, with matching target
   *      ABI and endianness across peers (no extra compile-time or runtime checks).
   */
  ErrorCode PackRaw(ConstRawData data, RawData packet, MicrosecondTimestamp timestamp)
  {
    if (block_ == nullptr || data.addr_ == nullptr || packet.addr_ == nullptr)
    {
      return ErrorCode::PTR_NULL;
    }

    if (data.size_ != block_->payload_size)
    {
      return ErrorCode::SIZE_ERR;
    }

    if (packet.size_ < PACK_BASE_SIZE + data.size_)
    {
      return ErrorCode::NO_BUFF;
    }

    PackBytes(block_->crc32, packet, timestamp, data);
    return ErrorCode::OK;
  }

  /// @brief 等待指定名称的 topic 出现 / Wait until a topic with the given name exists
  static TopicHandle WaitTopic(const char* name, uint32_t timeout = UINT32_MAX,
                               Domain* domain = nullptr);

  /// @brief 转换为底层 topic 句柄 / Convert to underlying topic handle
  operator TopicHandle() { return block_; }

  /// @brief 读取 topic CRC32 键值 / Read topic CRC32 key
  uint32_t GetKey() const;

 private:
  TopicHandle block_ = nullptr;  ///< 绑定的状态块 / Bound runtime state block

  static void CheckServerPublishContract(TopicHandle topic, void* payload_addr,
                                         size_t payload_size)
  {
    ASSERT(topic != nullptr);
    ASSERT(payload_addr != nullptr);
    ASSERT(payload_size == topic->payload_size);
    ASSERT(topic->payload_alignment != 0);
    ASSERT(reinterpret_cast<uintptr_t>(payload_addr) % topic->payload_alignment == 0);
  }

  template <typename Data>
  static void CheckSubscriberType(Topic topic)
  {
    CheckTopicPayload<Data>();
    ASSERT(topic.block_ != nullptr);
    RequireTypeContract(topic.block_, TypeID::GetID<Data>(), sizeof(Data), alignof(Data));
  }

  static void RequireTypeContract(TopicHandle topic, TypeID::ID payload_type_id,
                                  size_t payload_size, size_t payload_alignment);

  static void RequireCallbackType(TopicHandle topic, TypeID::ID payload_type_id);

  static void RequireMultiPublisher(TopicHandle topic);

  template <typename Data>
  static void CopyPayload(void* dst, void* payload_addr)
  {
    CheckTopicPayload<Data>();
    DEV_ASSERT(dst != nullptr);
    DEV_ASSERT(payload_addr != nullptr);
    *reinterpret_cast<Data*>(dst) = *reinterpret_cast<Data*>(payload_addr);
  }

  template <typename Data>
  void PublishTyped(Data& data, MicrosecondTimestamp timestamp, bool from_callback,
                    bool in_isr)
  {
    CheckTopicPayload<Data>();

    if (from_callback)
    {
      LockFromCallback(block_);
    }
    else
    {
      Lock(block_);
    }

    CheckPublishContract(block_, TypeID::GetID<Data>(), sizeof(Data), alignof(Data));
    DispatchSubscribers(block_, timestamp, &data, from_callback, in_isr);

    if (from_callback)
    {
      UnlockFromCallback(block_);
    }
    else
    {
      Unlock(block_);
    }
  }

  static void CheckPublishContract(TopicHandle topic, TypeID::ID payload_type_id,
                                   size_t payload_size, size_t payload_alignment);

  static void PackBytes(uint32_t topic_name_crc32, RawData buffer,
                        MicrosecondTimestamp timestamp, ConstRawData data);

  static void DispatchSubscriber(SuberBlock& block, MicrosecondTimestamp timestamp,
                                 void* payload_addr, size_t payload_size,
                                 bool from_callback, bool in_isr);

  static void DispatchSubscribers(TopicHandle topic, MicrosecondTimestamp timestamp,
                                  void* payload_addr, bool from_callback, bool in_isr);

  void PublishServerBytes(void* payload_addr, size_t payload_size,
                          MicrosecondTimestamp timestamp, bool from_callback, bool in_isr)
  {
    CheckServerPublishContract(block_, payload_addr, payload_size);

    if (from_callback)
    {
      LockFromCallback(block_);
    }
    else
    {
      Lock(block_);
    }

    DispatchSubscribers(block_, timestamp, payload_addr, from_callback, in_isr);

    if (from_callback)
    {
      UnlockFromCallback(block_);
    }
    else
    {
      Unlock(block_);
    }
  }
};
}  // namespace LibXR
