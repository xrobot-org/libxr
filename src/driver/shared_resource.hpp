#pragma once

#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief 硬件资源占用模式 / Hardware resource ownership mode.
 */
enum class ResourceMode : uint8_t
{
  EXCLUSIVE = 0U,  ///< 独占资源，不允许其他使用方再次登记 / Exclusive ownership;
                   ///< conflicting claims fail fatally.
  SHARED = 1U,  ///< 可共享资源，仅允许与同为共享的登记共存 / Shared ownership; compatible
                ///< only with other SHARED claims.
};

/**
 * @brief 固定容量、原子并发安全的索引化硬件资源登记表 /
 *        Fixed-capacity, atomic thread-safe indexed hardware resource registry.
 *
 * 按连续下标 `[0, Capacity)` 为每项硬件资源维护独立的 32 位原子占用状态（未占用 / 独占 /
 * 共享）。`Claim()` 通过 `std::atomic<uint32_t>::compare_exchange_strong`
 * 执行 32 位原子抢占，不使用互斥锁或用户态自旋锁（避免单核抢占式 RTOS 持有锁被抢占导致的
 * 死锁；底层原子前进性保障取决于目标架构与工具链实现），可安全用于不同线程或任务并发
 * 构造共享外设或 DMA 实例的场景。任何独占冲突、模式混用或索引越界均触发 `REQUIRE`
 * 致命失败，且登记结果永久有效。
 * Tracks each resource index in `[0, Capacity)` using an independent 32-bit atomic state
 * word (`UNCLAIMED` / `EXCLUSIVE` / `SHARED`). `Claim()` performs 32-bit atomic CAS via
 * `std::atomic<uint32_t>::compare_exchange_strong` without mutexes or software spinlocks
 * (avoiding lock-holder preemption deadlocks on single-core preemptive RTOS targets;
 * forward-progress guarantees depend on the target architecture and toolchain), making
 * concurrent calls across constructors and tasks thread-safe. Any ownership conflict,
 * mode mismatch, or out-of-range index fails fatally via `REQUIRE`, and claims remain
 * active permanently.
 *
 * @tparam Capacity 最大连续资源索引数（1..UINT32_MAX） / Number of contiguous resource
 * indices (1..UINT32_MAX).
 */
template <size_t Capacity>
class IndexedResourceRegistry
{
  static_assert(Capacity > 0U && Capacity <= UINT32_MAX,
                "IndexedResourceRegistry capacity must be in [1, UINT32_MAX]");

 public:
  /**
   * @brief 默认构造，支持 constinit 零初始化 / Default constexpr constructor for
   * constinit globals.
   */
  constexpr IndexedResourceRegistry() = default;
  IndexedResourceRegistry(const IndexedResourceRegistry&) = delete;
  IndexedResourceRegistry& operator=(const IndexedResourceRegistry&) = delete;
  IndexedResourceRegistry(IndexedResourceRegistry&&) = delete;
  IndexedResourceRegistry& operator=(IndexedResourceRegistry&&) = delete;

  /**
   * @brief 原子地永久登记指定下标资源；冲突或越界时致命失败 /
   *        Atomically and permanently claim resource `index`; fails fatally on conflict
   * or out-of-range index.
   *
   * @param index 资源下标（`< Capacity`） / Resource index (`< Capacity`).
   * @param mode 占用模式（独占或共享） / Ownership mode (EXCLUSIVE or SHARED).
   */
  void Claim(uint32_t index, ResourceMode mode)
  {
    REQUIRE(index < static_cast<uint32_t>(Capacity));
    const uint32_t DESIRED =
        (mode == ResourceMode::EXCLUSIVE) ? STATE_EXCLUSIVE : STATE_SHARED;
    uint32_t expected = STATE_UNCLAIMED;
    if (states_[index].compare_exchange_strong(
            expected, DESIRED, std::memory_order_acq_rel, std::memory_order_acquire))
    {
      return;
    }

    REQUIRE(expected == STATE_SHARED && mode == ResourceMode::SHARED);
  }

  /**
   * @brief 查询指定下标资源是否已被登记 / Query whether resource `index` has been
   * claimed.
   *
   * @param index 资源下标 / Resource index.
   * @return bool 已登记返回 true；未登记或越界返回 false / true if claimed; false if
   * unclaimed or out of range.
   */
  bool IsClaimed(uint32_t index) const
  {
    return index < static_cast<uint32_t>(Capacity) &&
           states_[index].load(std::memory_order_acquire) != STATE_UNCLAIMED;
  }

  /**
   * @brief 返回当前已登记的资源下标数量 / Return the number of claimed resource indices.
   *
   * @return uint32_t 已登记数量 / Number of claimed indices.
   */
  uint32_t Count() const
  {
    uint32_t count = 0U;
    for (uint32_t i = 0U; i < static_cast<uint32_t>(Capacity); ++i)
    {
      if (states_[i].load(std::memory_order_acquire) != STATE_UNCLAIMED)
      {
        ++count;
      }
    }
    return count;
  }

 private:
  static constexpr uint32_t STATE_UNCLAIMED = 0U;
  static constexpr uint32_t STATE_EXCLUSIVE = 1U;
  static constexpr uint32_t STATE_SHARED = 2U;

  std::atomic<uint32_t> states_[Capacity]{};
};

/**
 * @brief 固定槽位共享中断分发表 / Fixed-slot shared-IRQ dispatch table.
 *
 * 用于硬件将多个外设映射到同一中断向量（软件广播 `Dispatch()`），或提供连续子源硬件下标
 * （$O(1)$ 直取 `DispatchAt()`）的场景。每槽位存储单一 `std::atomic<Handler>` 函数指针，
 * 并维护 32 位 `active_mask_` 掩码：
 * - `RegisterAt(slot, fn)` 通过 `compare_exchange_strong(nullptr -> fn, acq_rel,
 * acquire)` 与 `active_mask_.fetch_or(1U << slot, release)`
 * 完成并发发布，不使用互斥锁或软件
 *   自旋锁（底层前进性取决于目标架构与工具链实现）。无论不同槽位还是同一槽位的并发注册
 *   （例如多任务同端口构造 GPIO 引脚），均无数据竞争且严格幂等（不同函数触发
 * `REQUIRE`）；
 * - `Dispatch()` 按槽位升序 `[0, Capacity)` 仅遍历已置位槽位；
 * - `DispatchAt(slot)` 按硬件槽位下标执行 $O(1)$ 直取分发。
 * ISR 调用 `Dispatch()` 或 `DispatchAt()` 与并发 `RegisterAt()` 之间通过释放/获取语义
 * 保持同步安全。
 * Used both for single-vector broadcast IRQs (`Dispatch()`) and hardware sub-source
 * indexed IRQs ($O(1)$ `DispatchAt()`). Each slot stores a single `std::atomic<Handler>`
 * pointer alongside a 32-bit `active_mask_`:
 * - `RegisterAt(slot, fn)` claims the slot via `compare_exchange_strong(nullptr -> fn,
 *   acq_rel, acquire)` and publishes its bit via `active_mask_.fetch_or(1U << slot,
 *   release)` without mutexes or software spinlocks (forward-progress guarantees depend
 * on the target architecture and toolchain). Both disjoint-slot and same-slot concurrent
 *   registrations (such as multi-task construction on the same GPIO port) are data-race
 *   free and idempotent for identical `fn` (different handlers fail fatally via
 *   `REQUIRE`);
 * - `Dispatch()` iterates set bits only in strictly ascending slot order `[0, Capacity)`;
 * - `DispatchAt(slot)` dispatches directly by fixed slot index in $O(1)$ time.
 * Release/acquire ordering keeps concurrent `Dispatch()` / `DispatchAt()` from ISRs safe
 * with `RegisterAt()`.
 *
 * @tparam Capacity 最大固定槽位数（1..32） / Maximum number of fixed slots (1..32).
 */
template <size_t Capacity>
class SharedIrqTable
{
  static_assert(Capacity > 0U && Capacity <= 32U,
                "SharedIrqTable capacity must be in [1, 32]");

 public:
  /**
   * @brief 共享中断回调函数签名 / Shared-IRQ callback function pointer type.
   */
  using Handler = void (*)();

  /**
   * @brief 默认构造，支持 constinit / Default constexpr constructor for constinit
   * globals.
   */
  constexpr SharedIrqTable() = default;
  SharedIrqTable(const SharedIrqTable&) = delete;
  SharedIrqTable& operator=(const SharedIrqTable&) = delete;
  SharedIrqTable(SharedIrqTable&&) = delete;
  SharedIrqTable& operator=(SharedIrqTable&&) = delete;

  /**
   * @brief 在指定固定槽位永久注册共享中断回调 /
   *        Register a shared-IRQ handler permanently at a fixed slot index.
   *
   * 支持不同槽位与同一槽位的并发调用：相同 `fn` 幂等返回，冲突回调、空指针或越界槽位
   * 触发 `REQUIRE` 致命失败。
   * Concurrent calls on both disjoint and identical slots are thread-safe via single-word
   * atomic CAS plus `fetch_or`: identical `fn` returns idempotently, while conflicting
   * handlers, null pointers, or out-of-range slots fail fatally via `REQUIRE`.
   *
   * @param slot 固定槽位下标（`< Capacity`） / Fixed slot index (`< Capacity`).
   * @param fn 回调函数指针（不可为空） / Non-null callback function pointer.
   */
  void RegisterAt(uint32_t slot, Handler fn)
  {
    REQUIRE(fn != nullptr);
    REQUIRE(slot < static_cast<uint32_t>(Capacity));

    Handler expected = nullptr;
    if (handlers_[slot].compare_exchange_strong(expected, fn, std::memory_order_acq_rel,
                                                std::memory_order_acquire))
    {
      active_mask_.fetch_or(uint32_t{1U} << slot, std::memory_order_release);
      return;
    }

    REQUIRE(expected == fn);
    active_mask_.fetch_or(uint32_t{1U} << slot, std::memory_order_release);
  }

  /**
   * @brief 按槽位升序 `[0, Capacity)` 仅向已置位槽位分发回调 /
   *        Dispatch all active handlers strictly in ascending slot order `[0, Capacity)`.
   */
  void Dispatch() const
  {
    uint32_t mask = active_mask_.load(std::memory_order_acquire);
    while (mask != 0U)
    {
      const uint32_t SLOT = static_cast<uint32_t>(std::countr_zero(mask));
      mask &= (mask - 1U);
      const Handler FN = handlers_[SLOT].load(std::memory_order_acquire);
      if (FN != nullptr)
      {
        FN();
      }
    }
  }

  /**
   * @brief 按固定槽位下标 $O(1)$ 直接分发回调 /
   *        Dispatch directly by fixed slot index in $O(1)$ time.
   *
   * @param slot 固定槽位下标 / Fixed slot index.
   * @return bool 槽位有效且已注册回调时执行并返回 true，否则返回 false / true if `slot`
   * holds a registered handler and was invoked.
   */
  bool DispatchAt(uint32_t slot) const
  {
    if (slot >= static_cast<uint32_t>(Capacity))
    {
      return false;
    }

    if ((active_mask_.load(std::memory_order_acquire) & (uint32_t{1U} << slot)) == 0U)
    {
      return false;
    }

    const Handler FN = handlers_[slot].load(std::memory_order_acquire);
    if (FN == nullptr)
    {
      return false;
    }

    FN();
    return true;
  }

  /**
   * @brief 返回当前已注册并发布的槽位数量 / Return the number of published active
   * slots.
   *
   * @return uint32_t 已激活槽位数 / Number of active slots.
   */
  uint32_t Count() const
  {
    return static_cast<uint32_t>(
        std::popcount(active_mask_.load(std::memory_order_acquire)));
  }

 private:
  std::atomic<Handler> handlers_[Capacity]{};
  std::atomic<uint32_t> active_mask_{0U};
};

}  // namespace LibXR
