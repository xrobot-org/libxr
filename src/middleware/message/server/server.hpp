#pragma once

#include "../topic.hpp"
#include "lockfree_list.hpp"
#include "queue.hpp"

namespace LibXR
{
/**
 * @brief 将字节流解析成 packet 并发布到已注册 topic 的状态机 / Byte-stream packet
 *        parser that publishes to registered topics
 * @note 依赖注册 topic 的 `payload_size`、`payload_alignment` 与 CRC32 键；wire
 *       payload 须为纯连续值字节存储（无指针、句柄或构造函数不变量），依赖收发端
 *       ABI 与端序一致（有意不强制 `std::is_trivially_copyable_v` 以直接支持固定大小
 *       数值 `Eigen` / `Transform` 类型）。双 CRC 任一失败仅丢弃队首 1 字节；双 CRC
 *       通过但版本/topic/长度不匹配时整包丢弃。
 *       Relies on `payload_size`, `payload_alignment`, and CRC32 key; wire payloads must
 *       use pure contiguous value-byte storage (no pointers, handles, or constructor
 *       invariants) with matching ABI and endianness (`std::is_trivially_copyable_v`
 *       not enforced so fixed-size numeric `Eigen` / `Transform` types work directly).
 *       Drops 1 byte on CRC failure; skips whole packet on version/topic/length mismatch.
 */
class Topic::Server
{
 public:
  /// @brief 构造 parser 并分配内部队列与暂存区（容量即最大可收包长） / Construct
  /// parser with internal queue and staging buffer (also max packet size)
  Server(size_t buffer_length);

  /**
   * @brief 注册接收 packet 的 topic（只分配不释放） / Register topic for packet
   *        delivery (allocate-only)
   * @pre `payload_size + PACK_BASE_SIZE <= buffer_length` 且 `payload_alignment <=
   *      CACHE_LINE_SIZE`。重复注册同句柄幂等；禁止并发首次注册同句柄或 CRC32 碰撞
   *      （`REQUIRE(false)`）。
   *      Requires `payload_size + PACK_BASE_SIZE <= buffer_length` and
   *      `payload_alignment <= CACHE_LINE_SIZE`. Duplicate same-handle register is
   *      idempotent; concurrent first-time or CRC32-colliding registration is fatal.
   */
  void Register(TopicHandle topic);

  /// @brief 获取已注册的唯一 topic 数量 / Get registered topic count
  [[nodiscard]] uint32_t RegisteredTopicCount() const noexcept
  {
    return topic_map_.Size();
  }

  /**
   * @brief 普通上下文喂入字节流，返回本次发布的包数 / Feed bytes in normal context;
   *        returns published packet count
   * @pre 同一 `Server` 实例的 `ParseData*` 须串行调用，不可并发或回调重入 / Calls on
   *      one `Server` must be serialized without concurrency or callback reentry
   */
  size_t ParseData(ConstRawData data);

  /**
   * @brief 回调/ISR 上下文喂入字节流，返回本次发布的包数（须串行无重入） / Feed
   *        bytes in callback/ISR; returns published count (must be serialized)
   */
  size_t ParseDataFromCallback(ConstRawData data, bool in_isr);

 private:
  enum class Step : uint8_t
  {
    NEED_MORE,  ///< 包未收全 / Incomplete packet
    DISCARDED,  ///< 丢弃假前缀或无效整包 / Dropped false prefix or invalid packet
    DELIVERED   ///< 已发布 / Published
  };

  size_t ParseDataRaw(ConstRawData data, bool from_callback, bool in_isr);
  size_t ParseQueued(bool from_callback, bool in_isr);
  bool SyncToPacketStart();
  Step HandleFrontPacket(bool from_callback, bool in_isr);

  LockFreeList topic_map_;  ///< CRC32 到 topic 句柄的无锁映射 / CRC32-to-topic map
  SPSCQueueBase queue_;     ///< 输入字节 FIFO / Input byte FIFO
  RawData parse_buff_;  ///< 当前包头和 payload 的暂存缓冲区 / Staging buffer holding the
                        ///< current header and payload.
};
}  // namespace LibXR
