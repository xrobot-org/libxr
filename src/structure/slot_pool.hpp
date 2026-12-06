#pragma once

/**
 * @file slot_pool.hpp
 * @brief 定长槽池：任务与中断共享的小容量消息槽 / Fixed-size slot pool for
 *        small task/interrupt shared message slots.
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

#include "libxr_def.hpp"
#include "libxr_mem.hpp"

namespace LibXR
{
/**
 * @class SlotPoolBase
 * @brief 槽池的无类型内核：槽状态机、发布序号与扫描逻辑。
 *        Typeless core of the slot pool: slot state machine, publish sequence
 *        and scan logic.
 *
 * 内核只管理每个槽的 32 位原子状态字（低 2 位 `[1:0]` 为槽状态，就绪态时
 * 高 30 位 `[31:2]` 为发布序号），以及按槽位下标访问的原始存储；
 * payload 类型语义由上层的 `SlotPool<T>` 负责。所有状态转换都用 CAS 完成，
 * 同一时刻一个槽只属于一个执行者。
 *
 * The core only manages the per-slot 32-bit atomic word (bits `[1:0]` hold
 * `SlotState` and, while `SLOT_READY`, bits `[31:2]` hold the 30-bit publish
 * sequence) and the raw per-index storage; payload type semantics live in
 * `SlotPool<T>` above it. Every state transition is a CAS, so at any moment a
 * slot belongs to exactly one execution context.
 */
class SlotPoolBase
{
 public:
  /**
   * @brief 构造槽池内核 / Construct the slot-pool core.
   * @param slot_size 单个槽的字节数 / Byte size of one slot
   * @param slot_align 槽存储的对齐要求 / Alignment requirement of the slot storage
   * @param slot_count 槽总数 / Total number of slots
   *
   * @note 仅构造时执行一次连续内存分配，运行期不再分配 / Allocates one contiguous
   *       backing block at construction; no allocation at run time.
   */
  SlotPoolBase(size_t slot_size, size_t slot_align, size_t slot_count);
  /**
   * @brief 析构槽池内核 / Destroy the slot-pool core.
   */
  ~SlotPoolBase();

  /**
   * @brief 认领一个空闲槽（空闲 → 写入中） / Claim one free slot (free -> writing).
   * @param index 成功时写入认领的槽位下标 / Receives the claimed slot index on success
   * @return 成功返回 `ErrorCode::OK`；扫描及必要重扫后未能认领空闲槽返回
   *         `ErrorCode::FULL` / Returns `ErrorCode::OK` on success;
   *         `ErrorCode::FULL` when the scan/rescan fails to claim a free slot
   *
   * 扫描全部槽位，跳过被其他上下文占用的槽（写入中、就绪、读取中）。
   * 一个被打断的操作只占住它自己的槽，不会挡住其他上下文认领剩余的空闲槽。
   * The full slot array is scanned and slots owned by other contexts (writing,
   * ready, reading) are skipped. An interrupted operation only occupies its own
   * slot and never blocks other contexts from claiming the remaining free slots.
   */
  ErrorCode Acquire(size_t& index);
  /**
   * @brief 发布已写好的槽（写入中 → 就绪），并取得发布序号
   *        / Publish a fully written slot (writing -> ready) and take a publish
   *        sequence number.
   * @param index 已通过 `Acquire` 认领的槽位下标 / Slot index claimed via `Acquire`
   *
   * 发布序号在 `Publish` 开始时由全局计数器 `fetch_add` 取得；`Take` 在已就绪
   * 的槽中按序号先后出队。调用方必须仍持有该槽（写入中），重复发布或发布未
   * 认领的槽是调用方错误。
   * The sequence number comes from a global `fetch_add` counter when `Publish`
   * begins; `Take` dequeues ready slots in sequence order. The caller must still
   * own the slot (writing);
   * double publishing or publishing an unclaimed slot is a caller error.
   */
  void Publish(size_t index);
  /**
   * @brief 认领序号最小的就绪槽（就绪 → 读取中）
   *        / Claim the oldest ready slot (ready -> reading).
   * @param index 成功时写入认领的槽位下标 / Receives the claimed slot index on success
   * @return 成功返回 `ErrorCode::OK`；本次扫描与重扫未发现就绪槽返回
   *         `ErrorCode::EMPTY` / Returns `ErrorCode::OK` on success;
   *         `ErrorCode::EMPTY` when the scan/rescan finds no ready slot
   *
   * 槽之间按 30 位发布序号挑选（带符号差值比较，允许回绕）：同一发布者内部
   * 按成功认领顺序严格保序；一个还没发布完的槽不会挡住其他就绪槽，因此不同
   * 发布者之间不保证先进先出。每轮扫描为 O(N)，并发争用下可能重试。要求从
   * `Publish()` 取号（含仍在 `SLOT_WRITING` 停顿期间）到 `Take()` 认领、消费者
   * 上次同步（或构造）到 `Take()` 读入计数，以及单次 `Take()` 挂起期间，累计
   * 发布次数均严格小于 2^29（536,870,912）；此外，在多核并发下，任何尚未与
   * 某旧条目认领/释放建立 happens-before 的消费者，其可观察到的该旧条目与复用
   * 同一槽的新发布之间，累计发布也须严格小于 2^30（1,073,741,824，防止 30 位
   * 状态字回绕撞号；单核抢占或消费者间认领/释放同步下由 2^29 自动满足）。
   * 并发下 `EMPTY` 只是逐槽扫描与重扫的结果（整池在调用期间未必曾同时全空）；
   * 更高优先级 ISR 仍可打断并插入新发布。
   * Slots are selected by 30-bit publish sequence (signed wraparound-safe
   * comparison): each publisher preserves order by successful claim order, and
   * an unpublished slot never hides other ready slots, so there is no FIFO
   * guarantee across publishers. Each scan pass is O(N) and may retry under
   * contention. Requires strictly fewer than 2^29 (536,870,912) publishes
   * across: `Publish()` taking a sequence (including stalls in `SLOT_WRITING`)
   * through `Take()` claiming it, a consumer's prior synchronization (or pool
   * construction) through `Take()` observing the counter, and any suspended
   * `Take()` pass; additionally under multi-core C++20 concurrency, fewer than
   * 2^30 (1,073,741,824) publishes may separate any historical ready ticket
   * still visible to an unsynchronized consumer (prior to synchronizing with
   * that ticket's `Take()`/`Release()`) and a later `Publish()` reusing that
   * same slot (avoiding modulo-2^30 state-word collision; single-core
   * coherence or claim/release synchronization already implies this under
   * 2^29). Under concurrency, `EMPTY` is a per-slot scan/rescan result (the
   * whole pool may never have been simultaneously empty), and a higher-priority
   * ISR may interleave new publications.
   */
  ErrorCode Take(size_t& index);
  /**
   * @brief 释放自己持有的槽（写入中或读取中 → 空闲）
   *        / Release an owned slot (writing or reading -> free).
   * @param index 自己持有的槽位下标 / Slot index owned by the caller
   *
   * 释放不会失败；放弃一个只 `Acquire` 未发布的槽同样是合法用法
   * （分配器模式）。释放其他执行者持有的槽是调用方错误。
   * Releasing cannot fail; abandoning a slot that was only acquired (allocator
   * usage) is also valid. Releasing a slot owned by another context is a caller
   * error.
   */
  void Release(size_t index);
  /**
   * @brief 获取槽总数 / Get the total number of slots.
   * @return 槽总数 / Total number of slots
   */
  [[nodiscard]] size_t Size() const { return slot_count_; }

 protected:
  /// @brief 获取指定槽位的存储地址 / Get the storage address of one slot.
  [[nodiscard]] void* SlotPtr(size_t index);
  /// @brief 获取指定槽位的存储地址（只读）/ Get the storage address of one slot (const).
  [[nodiscard]] const void* SlotPtr(size_t index) const;

  /// 无效槽位下标 / Sentinel for "no slot chosen".
  static constexpr size_t INVALID_INDEX = static_cast<size_t>(-1);

  /// @brief 槽状态 / Slot state.
  enum SlotState : uint32_t
  {
    SLOT_FREE = 0,     ///< 空闲，可被 `Acquire` 认领 / Free, claimable by `Acquire`
    SLOT_WRITING = 1,  ///< 写入中，已被生产者持有 / Writing, owned by a producer
    SLOT_READY = 2,    ///< 就绪，等待 `Take` / Ready, waiting for `Take`
    SLOT_READING = 3   ///< 读取中，已被消费者持有 / Reading, owned by a consumer
  };

  const size_t slot_size_;    ///< 单个槽的字节数 / Byte size of one slot.
  const size_t slot_count_;   ///< 槽总数 / Total number of slots.
  const size_t slot_stride_;  ///< 相邻槽位之间的步长 / Byte stride between slots.
  const size_t alloc_align_;  ///< 连续底盘存储的分配对齐 / Allocation alignment of the
                              ///< single contiguous backing block.
  /// 每槽 32 位原子状态字：低 2 位 `[1:0]` 为 `SlotState`，`SLOT_READY` 时高 30 位
  /// `[31:2]` 为发布序号 / Per-slot 32-bit atomic word: bits `[1:0]` hold
  /// `SlotState`, and while `SLOT_READY`, bits `[31:2]` hold the 30-bit publish
  /// sequence.
  std::atomic<uint32_t>* states_;
  std::byte* slots_;  ///< 槽存储缓冲区 / Byte buffer storing slots.

  /// 发布序号计数器，兼作 `Take` 重扫的发布计数 / Publish counter, also the
  /// change detector for the `Take` rescan.
  alignas(LibXR::CONCURRENCY_ALIGNMENT) std::atomic<uint32_t> publish_seq_;
  /// 释放计数，`Acquire` 重扫的变化检测 / Release counter, the change detector
  /// for the `Acquire` rescan.
  alignas(LibXR::CONCURRENCY_ALIGNMENT) std::atomic<uint32_t> release_count_;

 private:
  static constexpr uint32_t STATE_MASK = 0x3U;
  static constexpr uint32_t SEQ_SHIFT = 2U;
  static constexpr uint32_t SEQ_MASK = ~STATE_MASK;
  static constexpr uint32_t HALF_SEQ_RANGE = uint32_t{1} << (32U - SEQ_SHIFT - 1U);

  /// @brief 打包就绪态与 30 位发布序号 / Pack `SLOT_READY` with 30-bit publish sequence.
  static constexpr uint32_t PackReady(uint32_t seq)
  {
    return (seq << SEQ_SHIFT) | SLOT_READY;
  }

  /// @brief 判定已左移的 30 位序号 `a_shifted` 是否早于
  /// `b_shifted`（带符号差值，允许回绕）
  ///        / Whether shifted 30-bit sequence `a_shifted` is older than `b_shifted`
  ///        (signed delta, wraparound-safe).
  static bool SeqBefore(uint32_t a_shifted, uint32_t b_shifted)
  {
    return static_cast<int32_t>(a_shifted - b_shifted) < 0;
  }

  /// @brief 安全地向上对齐字节数 / Align one byte count upward safely.
  [[nodiscard]] static size_t AlignUp(size_t value, size_t align);

  SlotPoolBase(const SlotPoolBase&);
  SlotPoolBase& operator=(const SlotPoolBase&);
  SlotPoolBase(SlotPoolBase&&);
  SlotPoolBase& operator=(SlotPoolBase&&);
};

/**
 * @class SlotPool
 * @brief 面向任务与中断的小容量消息槽池。
 *        Small message slot pool shared between tasks and interrupts.
 *
 * 每个槽一个 32 位原子状态字（低 2 位 `[1:0]` 为空闲、写入中、就绪、读取中，
 * 就绪态时高 30 位 `[31:2]` 为发布序号），所有状态转换用 CAS 完成；`Publish`
 * 时取全局递增的发布序号，`Take` 选序号最小的就绪槽（带符号 30 位差值比较，
 * 要求从 `Publish()` 取号含 `SLOT_WRITING` 停顿到 `Take()` 认领、消费者上次
 * 同步或构造到 `Take()` 读入计数、以及单次 `Take()` 挂起期间，累计发布严格
 * 小于 2^29 次；多核下未同步旧条目的可见窗口至同槽复用之间严格小于 2^30 次）。
 * 适用于几到几十个槽的小容量场合（建议槽数上限不超过 `16–32`，大容量或纯线程间
 * 场景可改用 `SPSCQueue` 或其它常量时间队列），`Acquire`/`Take` 每轮是 O(N) 扫描，
 * 高争用下可能重试。扫描循环内存序放宽前，STM32F407 基线实测开销约为：
 * `Put = 183 + 14.9·N`、`Get = 196 + 26.0·N` cycles（作为对比，MPMC 队列恒定约
 * `157` cycles；放宽后扫描阶段使用 `relaxed` 读，仅在扫描结束栅栏、`Publish`、
 * `Release` 或 CAS 认领成功时同步）。一个被打断的操作只占住它自己的槽：任务停在
 * `Acquire`、写入、 `Publish`、`Take`、读取、`Release` 的任何中间点时，更高优先级中断里的
 * `Put`/`Get` 都不会被挡住（并发交错下 `FULL`/`EMPTY` 为逐槽扫描结果，整池
 * 未必在调用期间曾同时全满或全空）。多生产者多消费者均可用；请勿在 NMI 中
 * 使用。出队按发布序号成功认领，同一发布者内部保序；不保证跨发布者的全局
 * 先进先出。
 *
 * Each slot carries one 32-bit atomic word (bits `[1:0]` hold free, writing,
 * ready, or reading, and while `SLOT_READY`, bits `[31:2]` hold the 30-bit
 * publish sequence) and every state transition is a CAS; `Publish` takes a
 * globally increasing sequence and `Take` picks the ready slot with the
 * smallest sequence (signed 30-bit wraparound-safe comparison, requiring
 * strictly fewer than 2^29 publishes from `Publish()` taking a sequence,
 * including `SLOT_WRITING` stalls, to `Take()` claiming it, since a consumer's
 * prior synchronization or pool construction, and while a `Take()` call is
 * suspended, plus strictly fewer than 2^30 publishes between any ready ticket
 * visible to an unsynchronized consumer and same-slot reuse under multi-core
 * C++20). It targets small pools of a few to a few dozen slots (recommended
 * upper bound `<= 16–32` slots; for larger capacities or pure thread-to-thread
 * usage consider `SPSCQueue` or another O(1) queue); each `Acquire`/`Take`
 * pass is an O(N) scan and may retry under contention. Before relaxing the
 * scan-loop memory orders, measured STM32F407 baseline cost was `Put = 183 +
 * 14.9*N` and `Get = 196 + 26.0*N` cycles (compared with ~`157` cycles constant
 * for MPMC; scans now use `relaxed` loads and synchronize via a post-scan
 * acquire fence in `Take()`, `Publish()`/`Release()`, and claim CAS success). An
 * interrupted operation only occupies its own slot: while a task stops at any
 * intermediate point of `Acquire`, writing, `Publish`, `Take`, reading or
 * `Release`, a higher-priority interrupt's `Put`/`Get` is never blocked by it
 * (under concurrency `FULL`/`EMPTY` are per-slot scan results; the pool may
 * never have been simultaneously full or empty during the call). Any number
 * of producers and consumers may run concurrently; do not use it inside NMI.
 * Dequeue order follows successful claims by publish sequence, order inside
 * one publisher is preserved, and no global cross-publisher FIFO is
 * guaranteed.
 *
 * @tparam T 槽存储的数据类型 / Slot element type.
 */
template <typename T>
class SlotPool : public SlotPoolBase
{
 public:
  static_assert(std::is_trivially_copyable_v<T>,
                "SlotPool requires a trivially copyable type");

  /**
   * @brief 构造槽池 / Construct one slot pool.
   * @param slot_count 槽总数 / Total number of slots
   *
   * @note 包含构造期内存分配，运行期不再分配 / Allocates at construction only;
   *       no allocation at run time.
   */
  explicit SlotPool(size_t slot_count) : SlotPoolBase(sizeof(T), alignof(T), slot_count)
  {
  }

  /**
   * @brief 访问自己持有的槽（写入中或读取中）/ Access an owned slot (writing or
   *        reading).
   * @param index 自己持有的槽位下标 / Slot index owned by the caller
   * @return 槽内数据的引用 / Reference to the slot data
   * @note 槽存储仅分配原始字节；`SlotPool<T>` 要求 `T` 为平凡可拷贝且隐式生命周期
   *       的载荷类型，不调用构造或析构函数。
   *       Slot storage holds raw bytes only; `SlotPool<T>` requires a trivially
   *       copyable, implicit-lifetime payload `T` and never runs constructors or
   *       destructors.
   */
  T& At(size_t index) { return *std::launder(reinterpret_cast<T*>(SlotPtr(index))); }
  /// @brief 只读访问自己持有的槽 / Read-only access to an owned slot.
  const T& At(size_t index) const
  {
    return *std::launder(reinterpret_cast<const T*>(SlotPtr(index)));
  }

  /**
   * @brief 便捷入队：`Acquire` + 拷贝 + `Publish` / Convenient enqueue:
   *        `Acquire` + copy + `Publish`.
   * @param value 待入队的数据 / Data to enqueue
   * @return 成功返回 `ErrorCode::OK`；扫描及必要重扫后未能认领空闲槽返回
   *         `ErrorCode::FULL` / Returns `ErrorCode::OK` on success;
   *         `ErrorCode::FULL` when the scan/rescan fails to claim a free slot
   * @note 要求 `T` 平凡可拷贝 / Requires `T` to be trivially copyable.
   */
  ErrorCode Put(const T& value)
  {
    size_t index = INVALID_INDEX;
    const ErrorCode ec = Acquire(index);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    Memory::FastCopy(SlotPtr(index), &value, sizeof(T));
    Publish(index);
    return ErrorCode::OK;
  }

  /**
   * @brief 便捷出队：`Take` + 拷贝 + `Release` / Convenient dequeue:
   *        `Take` + copy + `Release`.
   * @param value 接收数据的缓冲区 / Buffer receiving the data
   * @return 成功返回 `ErrorCode::OK`；本次扫描与重扫未发现就绪槽返回
   *         `ErrorCode::EMPTY` / Returns `ErrorCode::OK` on success;
   *         `ErrorCode::EMPTY` when the scan/rescan finds no ready slot
   * @note 要求 `T` 平凡可拷贝 / Requires `T` to be trivially copyable.
   */
  ErrorCode Get(T& value)
  {
    size_t index = INVALID_INDEX;
    const ErrorCode ec = Take(index);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    Memory::FastCopy(&value, SlotPtr(index), sizeof(T));
    Release(index);
    return ErrorCode::OK;
  }
};
}  // namespace LibXR
