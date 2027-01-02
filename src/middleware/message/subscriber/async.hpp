#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>
#include <type_traits>

#include "../topic.hpp"

namespace LibXR
{
/// @brief 异步订阅者本地缓冲区状态 / Async subscriber local-buffer state
enum class Topic::ASyncSubscriberState : uint32_t
{
  IDLE = 0,                ///< 未等待且无新数据 / Idle, no unread data
  WAITING = 1,             ///< 等待下一次发布填充 / Waiting for next publish
  DATA_READY = UINT32_MAX  ///< 本地已有待消费数据 / Unread data ready
};

/// @brief 异步订阅者挂在 topic 上的数据块 / Data block for one async subscriber
struct Topic::ASyncBlock : public Topic::SuberBlock
{
  /// @brief 构造异步订阅块 / Construct async subscriber block
  ASyncBlock(void* dst, void (*copy_fn)(void*, void*)) noexcept
      : SuberBlock(SuberType::ASYNC), buff_addr(dst), copy_payload(copy_fn), timestamp(0)
  {
  }

  void* buff_addr;  ///< 本地接收对象地址 / Local receive buffer
  void (*copy_payload)(void* dst,
                       void* payload_addr);  ///< 类型化拷贝适配函数 / Typed copy adapter
  MicrosecondTimestamp timestamp;            ///< 最近消息时间戳 / Latest timestamp
  std::atomic<ASyncSubscriberState> state =
      ASyncSubscriberState::IDLE;  ///< 当前状态 / Current state
};

/**
 * @brief 异步拉取型订阅者（先 `StartWaiting()` 再 `GetData()`） / Asynchronous
 *        pull-based subscriber (`StartWaiting()` then `GetData()`)
 * @tparam Data 订阅数据类型 / Subscribed data type
 */
template <typename Data>
class Topic::ASyncSubscriber
{
  static_assert(
      !requires { Data::operator new(sizeof(Data)); },
      "LibXR::Topic::ASyncSubscriber does not support Data with a class-specific "
      "operator new.");

 public:
  /// @brief 按主题名构造异步订阅者（初始化期动态分配，应长期存在） / Construct by
  /// topic name (init-time allocation; long-lived)
  ASyncSubscriber(const char* name, Domain* domain = nullptr)
      : ASyncSubscriber(Topic(WaitTopic(name, UINT32_MAX, domain)))
  {
  }

  /// @brief 按 `Topic` 构造异步订阅者（初始化期动态分配，应长期存在） / Construct from
  /// `Topic` (init-time allocation; long-lived)
  ASyncSubscriber(Topic topic)
  {
    Topic::CheckSubscriberType<Data>(topic);

    void* const raw = ::operator new(COMBINED_STORAGE_SIZE);
    const CombinedStorageLayout layout = PlaceCombinedStorage(raw, COMBINED_STORAGE_SIZE);

    Data* payload = ::new (layout.payload_addr) Data;

    static_assert(
        std::is_nothrow_constructible_v<ASyncBlock, void*, void (*)(void*, void*)>);
    block_ = ::new (layout.block_addr) ASyncBlock(payload, &Topic::CopyPayload<Data>);
    topic.block_->subers.Add(*block_);
  }

  ASyncSubscriber(const ASyncSubscriber& other) = delete;
  ASyncSubscriber& operator=(const ASyncSubscriber& other) = delete;

  /// @brief 移动构造（只转移句柄，底层订阅块仍留在 topic 链表） / Move-construct
  /// (transfers handle only; block stays registered)
  ASyncSubscriber(ASyncSubscriber&& other) noexcept : block_(other.block_)
  {
    other.block_ = nullptr;
  }

  /// @brief 移动赋值（只改句柄指向，不注销旧块） / Move-assign (rebinds handle; does
  /// not unregister old block)
  ASyncSubscriber& operator=(ASyncSubscriber&& other) noexcept
  {
    if (this != &other)
    {
      block_ = other.block_;
      other.block_ = nullptr;
    }
    return *this;
  }

  /// @brief 检查数据是否已就绪 / Check whether data is ready
  bool Available()
  {
    return block_->state.load(std::memory_order_acquire) ==
           ASyncSubscriberState::DATA_READY;
  }

  /**
   * @brief 获取数据引用（若处于 `DATA_READY` 则清回 `IDLE`，需重新 `StartWaiting()`） /
   *        Get data ref (clears `DATA_READY` to `IDLE`; call `StartWaiting()` again)
   */
  Data& GetData()
  {
    if (block_->state.load(std::memory_order_acquire) == ASyncSubscriberState::DATA_READY)
    {
      block_->state.store(ASyncSubscriberState::IDLE, std::memory_order_release);
    }
    return *static_cast<Data*>(block_->buff_addr);
  }

  /// @brief 获取最近消息时间戳 / Get latest message timestamp
  MicrosecondTimestamp GetTimestamp() const { return block_->timestamp; }

  /// @brief 开始等待下一次发布（仅 `WAITING` 状态接收，其余状态忽略新发布） / Start
  /// waiting for next publish (ignores publishes in `IDLE` or `DATA_READY`)
  void StartWaiting()
  {
    if (block_->state.load(std::memory_order_acquire) == ASyncSubscriberState::IDLE)
    {
      block_->state.store(ASyncSubscriberState::WAITING, std::memory_order_release);
    }
  }

  ASyncBlock* block_ = nullptr;  ///< 订阅者数据块 / Subscriber data block

 protected:
  /// @brief 合并分配布局 / Combined allocation layout
  struct CombinedStorageLayout
  {
    void* block_addr;    ///< 块地址 / Block address
    void* payload_addr;  ///< 载荷地址 / Payload address
  };

  /// @brief 合并分配最大对齐 / Combined allocation max alignment
  static constexpr size_t COMBINED_STORAGE_MAX_ALIGN = alignof(Data) > alignof(ASyncBlock)
                                                           ? alignof(Data)
                                                           : alignof(ASyncBlock);
  /// @brief 合并分配对齐填充预算 / Combined allocation padding budget
  static constexpr size_t COMBINED_STORAGE_PAD_BUDGET = COMBINED_STORAGE_MAX_ALIGN - 1U;

  static_assert(sizeof(ASyncBlock) <=
                    std::numeric_limits<size_t>::max() - COMBINED_STORAGE_PAD_BUDGET,
                "LibXR::Topic::ASyncSubscriber alignment padding overflows size_t.");
  static_assert(sizeof(Data) <= std::numeric_limits<size_t>::max() - sizeof(ASyncBlock) -
                                    COMBINED_STORAGE_PAD_BUDGET,
                "LibXR::Topic::ASyncSubscriber combined allocation overflows size_t.");

  /// @brief 合并分配总字节数 / Combined allocation total size
  static constexpr size_t COMBINED_STORAGE_SIZE =
      sizeof(ASyncBlock) + COMBINED_STORAGE_PAD_BUDGET + sizeof(Data);

  /// @brief 在原始内存中排布块与载荷 / Place block and payload in raw memory
  static CombinedStorageLayout PlaceCombinedStorage(void* raw, size_t total_size)
  {
    void* cursor = raw;
    size_t space = total_size;
    void* const block_addr =
        std::align(alignof(ASyncBlock), sizeof(ASyncBlock), cursor, space);
    REQUIRE(block_addr != nullptr);
    cursor = static_cast<unsigned char*>(block_addr) + sizeof(ASyncBlock);
    space -= sizeof(ASyncBlock);
    void* const payload_addr = std::align(alignof(Data), sizeof(Data), cursor, space);
    REQUIRE(payload_addr != nullptr);
    return {block_addr, payload_addr};
  }
};
}  // namespace LibXR
