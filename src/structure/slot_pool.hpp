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
 * @brief 槽池无类型内核 / Typeless core of the slot pool
 *
 * 每槽使用 32 位原子字（`[1:0]` 为槽状态，`SLOT_READY` 时 `[31:2]` 为 30 位发布序号），
 * 所有状态转换由 CAS 完成，同一时刻一个槽只属于一个执行上下文。
 * Manages per-slot 32-bit atomic words (`[1:0]` state; `[31:2]` 30-bit publish seq
 * while `SLOT_READY`) and raw storage; CAS transitions keep each slot single-owner.
 */
class SlotPoolBase
{
 public:
  /**
   * @brief 构造槽池内核（仅构造时一次性分配连续存储） / Construct core (single
   *        construction-time contiguous allocation)
   * @param slot_size 单个槽字节数 / Byte size of one slot
   * @param slot_align 槽存储对齐 / Storage alignment
   * @param slot_count 槽总数 / Total slot count
   */
  SlotPoolBase(size_t slot_size, size_t slot_align, size_t slot_count);
  /// @brief 析构槽池内核 / Destroy the slot-pool core
  ~SlotPoolBase();

  /**
   * @brief 认领一个空闲槽（FREE -> WRITING） / Claim a free slot (FREE -> WRITING)
   * @param index 成功时写入槽位下标 / Receives claimed slot index on success
   * @return `OK` 或无可用槽时 `FULL` / `OK`, or `FULL` when scan/rescan finds none
   */
  ErrorCode Acquire(size_t& index);

  /**
   * @brief 发布已写好的槽（WRITING -> READY）并取发布序号 / Publish owned slot
   *        (WRITING -> READY) with a publish sequence
   * @param index 调用方持有的槽位下标 / Slot index owned by caller
   * @pre 调用方须持有该槽（WRITING）；重复或未认领发布属调用方错误 / Caller must own
   *      the slot (WRITING); double or unowned publish is a caller error
   */
  void Publish(size_t index);

  /**
   * @brief 认领序号最小的就绪槽（READY -> READING） / Claim oldest ready slot
   *        (READY -> READING)
   * @param index 成功时写入槽位下标 / Receives claimed slot index on success
   * @return `OK` 或无就绪槽时 `EMPTY` / `OK`, or `EMPTY` when scan/rescan finds none
   * @note 每轮 O(N) 扫描，按 30 位带符号回绕序号挑选（同发布者保序，跨发布者不保
   *       FIFO）。要求从 `Publish()` 取号到 `Take()` 认领、消费者上次同步到 `Take()`、
   *       及单次 `Take()` 挂起期间累计发布 `< 2^29`；多核未同步窗口至同槽复用 `< 2^30`。
   *       O(N) scan using 30-bit wraparound-safe sequence (per-producer order, no
   *       cross-producer FIFO). Requires `< 2^29` publishes across publish-to-take,
   *       prior-sync-to-take, and suspended `Take()` windows, and `< 2^30` before
   *       same-slot reuse for unsynchronized multi-core observers.
   */
  ErrorCode Take(size_t& index);

  /**
   * @brief 释放自己持有的槽（WRITING/READING -> FREE，不失败） / Release an owned
   *        slot (WRITING/READING -> FREE; cannot fail)
   * @param index 调用方持有的槽位下标 / Slot index owned by caller
   */
  void Release(size_t index);

  /// @brief 获取槽总数 / Get total slot count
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
 * @brief 面向任务与中断的小容量 MPMC 消息槽池 / Small task/ISR MPMC message slot pool
 * @tparam T 平凡可拷贝、隐式生命周期载荷类型 / Trivially copyable payload type
 * @note 建议槽数不超过 16–32（`Acquire`/`Take` 为 O(N) 扫描）。被打断的操作只占用自身槽，
 *       不阻塞高优先级中断；支持多任务/多中断并发，禁止在 NMI 中使用；不保证跨发布者
 * FIFO。 Recommended `<= 16-32` slots (`Acquire`/`Take` scan O(N)). An interrupted op
 *       only holds its own slot; safe for concurrent tasks/ISRs (not NMI); no
 *       cross-producer FIFO guarantee.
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
