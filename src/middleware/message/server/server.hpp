#pragma once

#include "../topic.hpp"
#include "lockfree_list.hpp"
#include "queue.hpp"

namespace LibXR
{
/**
 * @class Topic::Server
 * @brief 将字节流解析成 packet 并发布到已注册 topic 的状态机 / State machine that
 *        parses byte streams into packets and publishes them into registered topics
 *
 * @note 当前 `Server` 自己不维护 raw topic/cache 语义；它只依赖注册 topic 的：
 *       `payload_size`、`payload_alignment` 和名字 CRC 键。
 *       The current `Server` does not restore old raw topic/cache semantics by
 *       itself; it relies only on each registered topic's `payload_size`,
 *       `payload_alignment`, and name CRC key.
 * @note 严格长度校验：收到的 packet payload 长度必须严格等于目标已注册 topic 的
 *       `payload_size`；任何偏短或偏长的真包（在缓冲区容量内且通过双 CRC）都会整包丢弃
 *       （不发布，也不在其 payload 内部重新搜索前缀）。
 *       Strict payload length check: an incoming packet payload length must match the
 *       target registered topic's `payload_size` exactly; any shorter or longer real
 *       packet (within buffer capacity and passing both CRCs) is discarded whole without
 *       publishing or searching inside its payload.
 * @note 字节流载体前提：注册到 `Server` 并通过 `PackData`/`PackRaw` 跨字节流传递的
 *       topic 必须使用非多态（无虚表指针）、字节布局稳定且收发端 ABI/端序一致的
 *       payload 类型（不得包含进程内指针或依赖非平凡内存状态）。
 *       Wire payload precondition: topics registered with `Server` for byte-stream
 *       transport via `PackData`/`PackRaw` must use non-polymorphic (no vptr),
 *       byte-stable payload types with matching layout/endianness across peers (no
 *       process-local pointers or non-trivial in-memory state).
 * @note 重新同步规则：包头和整包两个 CRC 都通过之前，字节只看不取；任一 CRC 不对，说明
 *       队首的前缀只是数据里碰巧出现的 0x5A，只丢这一个字节再接着找。两个 CRC 都通过的包
 *       是真包，版本不对、topic 未注册或 payload 长度不匹配时整包跳过。所以噪声、未注册
 *       topic 或长度不匹配的包都不会连带丢掉后面的真包。
 *       Resync rule: bytes are only peeked until both the header CRC and the packet CRC
 *       pass; if either fails, the prefix at the front is a 0x5A that merely occurs in
 *       the data, and only that one byte is dropped before searching on. A packet that
 *       passes both CRCs is real and is skipped whole when its version differs, its
 *       topic is not registered, or its payload length mismatches. Noise, unregistered
 *       topics, and length-mismatched packets therefore never take a following real
 *       packet with them.
 */
class Topic::Server
{
 public:
  /**
   * @brief 构造 parser 并分配内部暂存队列 / Construct the parser and allocate its
   *        internal staging queue
   * @param buffer_length 内部字节队列和暂存缓冲区大小，也是能接收的最大包长 / Size of
   *        the internal byte queue and staging buffer, which is also the largest packet
   *        accepted
   */
  Server(size_t buffer_length);

  /**
   * @brief 注册一个可接收 packet 的 topic / Register one topic that may receive parsed
   *        packets
   * @param topic 目标 topic 句柄 / Target topic handle
   *
   * @note 注册时会断言该 topic 的 `payload_size + PACK_BASE_SIZE` 能放进本 server 的
   *       暂存缓冲区。
   *       Registration asserts that the topic's `payload_size + PACK_BASE_SIZE`
   *       fits in this server's staging buffer.
   * @note server 的内部暂存缓冲区在构造时固定按 `CACHE_LINE_SIZE` 对齐分配；注册时还会
   *       断言该 topic 的 `payload_alignment <= CACHE_LINE_SIZE`。
   *       The server's internal staging buffer is allocated once at
   *       `CACHE_LINE_SIZE` alignment during construction; registration also
   *       asserts that the topic's `payload_alignment <= CACHE_LINE_SIZE`.
   * @note 只分配不释放（永不调用 `delete`）；顺序（或首次注册完成后）重复注册同一
   *       `TopicHandle` 为幂等无操作。禁止多线程对同一未注册 `TopicHandle` 并发首次调用
   *       `Register()`（或注册另一个 wire CRC32 碰撞的不同 `TopicHandle`），违者在所有
   *       构建类型中触发 `REQUIRE(false)`。
   *       Allocate-only (never calls `delete`): sequential or post-registration
   *       re-registration of the identical `TopicHandle` is an idempotent no-op.
   *       Concurrent first-time `Register()` for the same unregistered `TopicHandle` (or
   *       registering a distinct `TopicHandle` with a colliding wire CRC32) raises a
   *       fatal `REQUIRE(false)` error in every build type.
   */
  void Register(TopicHandle topic);

  /**
   * @brief 获取已注册的唯一 topic 数量 / Get the number of distinct registered topics
   * @return 已注册 topic 数量 / Number of registered topics
   */
  [[nodiscard]] uint32_t RegisteredTopicCount() const noexcept
  {
    return topic_map_.Size();
  }

  /**
   * @brief 在普通上下文里喂入一批新字节 / Feed one new byte batch in normal context
   * @param data 新收到的原始字节，长度不限 / Newly received raw bytes, of any length
   * @return 成功解析并发布的包数量 / Number of packets parsed and published
   * @pre 调用方须串行调用同一 `Server` 实例的 `ParseData` / `ParseDataFromCallback`，
   *      不得并发或重入（含在已注册 topic 回调中递归喂入）。
   *      Callers must serialize `ParseData` / `ParseDataFromCallback` calls on the same
   *      `Server` instance without concurrency or reentrancy (including re-entering from
   *      a registered topic callback).
   */
  size_t ParseData(ConstRawData data);

  /**
   * @brief 在回调/ISR 路径里喂入一批新字节 / Feed one new byte batch in callback/ISR path
   * @param data 新收到的原始字节，长度不限 / Newly received raw bytes, of any length
   * @param in_isr 当前是否位于 ISR / Whether the current path is in ISR context
   * @return 成功解析并发布的包数量 / Number of packets parsed and published
   * @pre 调用方须串行调用同一 `Server` 实例的 `ParseData` / `ParseDataFromCallback`，
   *      不得并发或重入（含在已注册 topic 回调中递归喂入）。
   *      Callers must serialize `ParseData` / `ParseDataFromCallback` calls on the same
   *      `Server` instance without concurrency or reentrancy (including re-entering from
   *      a registered topic callback).
   */
  size_t ParseDataFromCallback(ConstRawData data, bool in_isr);

 private:
  /**
   * @enum Step
   * @brief 队首一次处理的结果 / Result of handling the queue front once
   */
  enum class Step : uint8_t
  {
    NEED_MORE,  ///< 队首的包还没收全 / The packet at the front is incomplete.
    DISCARDED,  ///< 丢掉了一个假前缀字节或一个不接收的完整包 / Dropped one false prefix
                ///< byte or one whole packet that is not accepted.
    DELIVERED   ///< 队首的包已发布 / The packet at the front was published.
  };

  /**
   * @brief `ParseData*()` 的共享实现 / Shared implementation behind `ParseData*()`
   * @param data 新收到的原始字节 / Newly received raw bytes
   * @param from_callback 是否来自回调路径 / Whether the current parse comes from
   *        callback path
   * @param in_isr 当前是否位于 ISR / Whether the current path is in ISR context
   * @return 成功解析并发布的包数量 / Number of packets parsed and published
   */
  size_t ParseDataRaw(ConstRawData data, bool from_callback, bool in_isr);

  /**
   * @brief 处理队列里已有的字节，直到需要更多输入 / Handle the queued bytes until more
   *        input is needed
   * @param from_callback 是否来自回调路径 / Whether the current parse comes from
   *        callback path
   * @param in_isr 当前是否位于 ISR / Whether the current path is in ISR context
   * @return 发布的包数量 / Number of packets published
   */
  size_t ParseQueued(bool from_callback, bool in_isr);

  /**
   * @brief 丢掉前缀之前的字节，让队首是前缀字节 / Drop the bytes before the next prefix
   *        so the queue starts with a prefix byte
   * @return 找到前缀返回 `true` / Returns `true` when a prefix byte is at the front
   */
  bool SyncToPacketStart();

  /**
   * @brief 处理队首以前缀开头的一个包：先只看不取，整包 CRC 都通过后才从队列取走。
   *        Handle one packet that starts at the queue front: peek first, and remove
   *        it from the queue only after both CRCs pass.
   * @param from_callback 是否来自回调路径 / Whether the current parse comes from
   *        callback path
   * @param in_isr 当前是否位于 ISR / Whether the current path is in ISR context
   * @return 这一次处理的结果 / Result of this step
   */
  Step HandleFrontPacket(bool from_callback, bool in_isr);

  LockFreeList topic_map_;  ///< 从 topic 名称 CRC32 到 topic 句柄的无锁映射 / Lock-free
                            ///< map from topic-name CRC32 to topic handle.
  SPSCQueueBase queue_;     ///< 输入字节 FIFO / Input byte FIFO.
  RawData parse_buff_;  ///< 当前包头和 payload 的暂存缓冲区 / Staging buffer holding the
                        ///< current header and payload.
};
}  // namespace LibXR
