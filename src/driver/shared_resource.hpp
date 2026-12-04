#pragma once

#include <atomic>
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
 * @brief 固定容量、永久有效的硬件资源登记表 / Fixed-capacity permanent hardware resource
 * registry.
 *
 * 驱动在构造期向资源表登记固定资源（如 DMA
 * 通道或共享控制器）；任何独占冲突或表满都会在运行期触发 `REQUIRE`
 * 致命失败，且永不释放。本类面向初始化阶段的单一写入方设计；若从多个线程或上下文并发调用
 * `Claim()`、`IsClaimed()` 或 `Count()`，调用方必须提供外部串行化保护。
 * Drivers claim fixed resources during construction; any ownership conflict or table
 * overflow triggers `REQUIRE` fatally, and claims remain active permanently.
 * Designed for single-writer init-phase use; callers must externally serialize
 * concurrent calls to `Claim()`, `IsClaimed()`, or `Count()`.
 *
 * @tparam Key 资源键类型 / Resource key type.
 * @tparam Capacity 最大登记条目数 / Maximum number of tracked distinct resource keys.
 */
template <typename Key, size_t Capacity>
class ResourceRegistry
{
  static_assert(Capacity > 0U, "ResourceRegistry capacity must be non-zero");

 public:
  /**
   * @brief 默认构造，支持 constinit 零初始化 / Default constexpr constructor for
   * constinit globals.
   */
  constexpr ResourceRegistry() = default;
  ResourceRegistry(const ResourceRegistry&) = delete;
  ResourceRegistry& operator=(const ResourceRegistry&) = delete;
  ResourceRegistry(ResourceRegistry&&) = delete;
  ResourceRegistry& operator=(ResourceRegistry&&) = delete;

  /**
   * @brief 永久登记资源；独占冲突或超出容量时致命失败 / Claim a resource permanently;
   * fail fatally on conflict or overflow.
   *
   * @param key 资源标识 / Resource key.
   * @param mode 占用模式（独占或共享） / Ownership mode (EXCLUSIVE or SHARED).
   */
  void Claim(Key key, ResourceMode mode)
  {
    for (size_t i = 0; i < count_; ++i)
    {
      if (entries_[i].key == key)
      {
        REQUIRE(entries_[i].mode == ResourceMode::SHARED && mode == ResourceMode::SHARED);
        return;
      }
    }

    REQUIRE(count_ < Capacity);
    entries_[count_] = Entry{key, mode};
    ++count_;
  }

  /**
   * @brief 查询资源是否已被登记 / Query whether a resource key has already been claimed.
   *
   * @param key 资源标识 / Resource key.
   * @return bool 已登记返回 true / true if claimed.
   */
  bool IsClaimed(Key key) const
  {
    for (size_t i = 0; i < count_; ++i)
    {
      if (entries_[i].key == key)
      {
        return true;
      }
    }
    return false;
  }

  /**
   * @brief 返回当前已登记的不同资源数量 / Return the number of distinct claimed resource
   * keys.
   *
   * @return size_t 已登记数量 / Number of claimed keys.
   */
  size_t Count() const { return count_; }

 private:
  struct Entry
  {
    Key key{};
    ResourceMode mode{ResourceMode::EXCLUSIVE};
  };

  Entry entries_[Capacity]{};
  size_t count_{0U};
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
 * @brief 固定容量共享中断广播分发表 / Fixed-capacity broadcast shared-IRQ dispatch table.
 *
 * 用于硬件只提供单一中断向量且多个外设共用同一向量、各回调轮询自身外设标志位的场景。
 * 支持自动分配槽位的 `Register()` 与指定固定槽位的 `RegisterAt()`，并始终按槽位升序
 * `[0, Capacity)` 分发。其中 `Register()` 按全表查重（所有已激活槽位中相同 `(fn, ctx)`
 * 幂等），而 `RegisterAt(slot, fn, ctx)` 按指定 `slot` 判定幂等（向不同空闲槽位注册相同
 * `(fn, ctx)` 将各自占位并在分发时分别触发；重复幂等返回均不重新发布无关的调用方写入）。
 * `RegisterAt()` 不使用互斥锁或软件自旋锁，而是通过 32 位原子 `fetch_or(..., release)`
 * 发布槽位掩码，不同槽位之间的并发固定槽注册无数据竞争、不丢失位（底层前进性保障取决于
 * 目标架构与工具链实现）；同槽位并发注册与 `Register()` 仍需调用方串行化。`Dispatch()`
 * 可与发布后的注册在 ISR 中安全并发执行，且已注册的 `ctx` 必须在永久登记的整个生命周期内
 * 保持有效。
 * Used when multiple peripherals share a single IRQ vector without a hardware
 * vector-index decoder. Supports both auto-slotted `Register()` and fixed-slot
 * `RegisterAt()`, and always dispatches active handlers in ascending slot order `[0,
 * Capacity)`. `Register()` deduplicates `(fn, ctx)` across all active slots, whereas
 * `RegisterAt(slot, fn, ctx)` checks idempotency per `slot` (registering identical `(fn,
 * ctx)` into distinct empty slots occupies both slots and invokes both during dispatch;
 * idempotent returns do not re-publish unrelated caller writes). `RegisterAt()` publishes
 * slot bits via atomic 32-bit `fetch_or(..., release)` without mutexes or software
 * spinlocks so concurrent calls targeting disjoint slots are race-free (forward-progress
 * guarantees depend on the target architecture and toolchain); same-slot `RegisterAt()`
 * and `Register()` calls require external serialization. `Dispatch()` is safe
 * concurrently from ISR once published, and registered `ctx` pointers must remain valid
 * for the lifetime of the permanent registration.
 *
 * @tparam Capacity 最大共享回调数（1..32） / Maximum number of handlers (1..32).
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
  using Handler = void (*)(void*);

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
   * @brief 在指定固定槽位永久注册共享中断回调；确定分发优先级顺序 /
   *        Register a shared-IRQ handler permanently at a fixed slot index.
   *
   * 若槽位已被占用：仅当 `(fn, ctx)` 与已登记完全一致时幂等返回，否则触发 `REQUIRE`。
   * 不同槽位之间可通过 32 位原子 `fetch_or` 并发安全注册，无需互斥锁或软件自旋锁；
   * 针对同一槽位的并发调用须由调用方串行化。
   * If `slot` is already active, returns idempotently only when `(fn, ctx)` matches the
   * active entry; otherwise fails fatally via `REQUIRE`. Concurrent calls targeting
   * disjoint slots are race-free via atomic `fetch_or` without mutexes or software
   * spinlocks; concurrent calls to the same slot must be serialized externally.
   *
   * @param slot 固定槽位下标（`< Capacity`），决定分发先后顺序 / Fixed slot index (`<
   * Capacity`) controlling dispatch order.
   * @param fn 回调函数指针（不可为空） / Non-null callback function pointer.
   * @param ctx 透传上下文指针（须保持永久有效） / Opaque context pointer passed to `fn`
   * (must remain valid permanently).
   */
  void RegisterAt(uint32_t slot, Handler fn, void* ctx = nullptr)
  {
    REQUIRE(fn != nullptr);
    REQUIRE(slot < static_cast<uint32_t>(Capacity));
    const uint32_t BIT = uint32_t{1U} << slot;
    if ((active_mask_.load(std::memory_order_acquire) & BIT) != 0U)
    {
      REQUIRE(entries_[slot].fn == fn && entries_[slot].ctx == ctx);
      return;
    }

    entries_[slot] = Entry{fn, ctx};
    active_mask_.fetch_or(BIT, std::memory_order_release);
  }

  /**
   * @brief 永久注册共享中断回调；相同 `(fn, ctx)` 幂等，满表或空指针致命失败 /
   *        Register a shared-IRQ handler permanently (idempotent on identical `(fn,
   * ctx)`).
   *
   * 分配最低可用空闲槽位；仅单写入方/外部串行化初始化期调用安全。
   * Allocates the lowest unused slot index; requires single-writer or externally
   * serialized init-phase callers.
   *
   * @param fn 回调函数指针（不可为空） / Non-null callback function pointer.
   * @param ctx 透传上下文指针（须保持永久有效） / Opaque context pointer passed to `fn`
   * (must remain valid permanently).
   */
  void Register(Handler fn, void* ctx = nullptr)
  {
    REQUIRE(fn != nullptr);
    const uint32_t MASK = active_mask_.load(std::memory_order_relaxed);
    uint32_t free_slot = static_cast<uint32_t>(Capacity);
    for (uint32_t i = 0U; i < static_cast<uint32_t>(Capacity); ++i)
    {
      if ((MASK & (uint32_t{1U} << i)) != 0U)
      {
        if (entries_[i].fn == fn && entries_[i].ctx == ctx)
        {
          return;
        }
      }
      else if (free_slot == static_cast<uint32_t>(Capacity))
      {
        free_slot = i;
      }
    }

    REQUIRE(free_slot < static_cast<uint32_t>(Capacity));
    entries_[free_slot] = Entry{fn, ctx};
    active_mask_.store(MASK | (uint32_t{1U} << free_slot), std::memory_order_release);
  }

  /**
   * @brief 按槽位升序 `[0, Capacity)` 分发所有已注册回调 / Dispatch all active
   * handlers in ascending slot order `[0, Capacity)`.
   */
  void Dispatch() const
  {
    uint32_t mask = active_mask_.load(std::memory_order_acquire);
    for (uint32_t slot = 0U; mask != 0U; ++slot, mask >>= 1U)
    {
      if ((mask & 1U) != 0U)
      {
        entries_[slot].fn(entries_[slot].ctx);
      }
    }
  }

  /**
   * @brief 返回当前已注册回调数 / Return the number of registered handlers.
   *
   * @return uint32_t 已注册回调数量 / Number of handlers.
   */
  uint32_t Count() const
  {
    uint32_t mask = active_mask_.load(std::memory_order_acquire);
    uint32_t count = 0U;
    while (mask != 0U)
    {
      mask &= (mask - 1U);
      ++count;
    }
    return count;
  }

 private:
  struct Entry
  {
    Handler fn{nullptr};
    void* ctx{nullptr};
  };

  Entry entries_[Capacity]{};
  std::atomic<uint32_t> active_mask_{0U};
};

/**
 * @brief 按键值路由的固定容量共享中断分发表 / Keyed fixed-capacity shared-IRQ dispatch
 * table.
 *
 * 用于硬件或软件包装层能提供子源索引/句柄（如 IIDX 或外设实例指针）的共享中断分发。
 * 支持自动分配槽位的 `Register()` 与指定固定槽位的 `RegisterAt()`：
 * - `Register(key, fn, ctx)` 按全表查重 `key`（相同 `(key, fn, ctx)` 幂等，不同回调
 *   或满表触发 `REQUIRE`），须由单一写入方或外部串行化调用；
 * - `RegisterAt(slot, key, fn, ctx)` 按指定 `slot` 判定 `(key, fn, ctx)` 幂等，通过
 *   32 位原子 `fetch_or(..., release)` 发布活动掩码；每个固定 `slot` 应与唯一子源键
 *   `key` 一一对应。不同槽位之间的并发固定槽注册无数据竞争、不丢失位（不使用互斥锁或
 *   软件自旋锁，底层前进性保障取决于目标架构与工具链实现），同槽位并发调用须串行化。
 * 重复幂等返回均不重新发布无关的调用方写入；`Dispatch()` 可在发布后从 ISR 安全并发
 * 调用，`ctx` 须在永久登记期内保持有效。
 * Used when a shared IRQ source provides a sub-source key or handle (such as IIDX or
 * peripheral instance pointer). Supports auto-slotted `Register()` and fixed-slot
 * `RegisterAt()`:
 * - `Register(key, fn, ctx)` deduplicates `key` across active slots (idempotent on exact
 *   `(key, fn, ctx)`, fatal `REQUIRE` on collision/overflow) and requires single-writer
 * or externally serialized callers;
 * - `RegisterAt(slot, key, fn, ctx)` checks `(key, fn, ctx)` idempotency per `slot` and
 *   publishes via atomic 32-bit `fetch_or(..., release)` without mutexes or software
 *   spinlocks (each fixed `slot` should map 1:1 to a unique sub-source `key`). Concurrent
 *   calls targeting disjoint slots are race-free (forward-progress guarantees depend on
 *   the target architecture and toolchain), while same-slot calls must be serialized.
 * Idempotent returns do not re-publish unrelated caller writes; `Dispatch()` is safe
 * concurrently from ISR once published, and `ctx` must remain valid permanently.
 *
 * @tparam Key 键值类型 / Lookup key type.
 * @tparam Capacity 最大条目数（1..32） / Maximum number of keyed handlers (1..32).
 */
template <typename Key, size_t Capacity>
class KeyedSharedIrqTable
{
  static_assert(Capacity > 0U && Capacity <= 32U,
                "KeyedSharedIrqTable capacity must be in [1, 32]");

 public:
  /**
   * @brief 按键分发回调签名 / Keyed shared-IRQ callback function pointer type.
   */
  using Handler = void (*)(void*);

  /**
   * @brief 默认构造，支持 constinit / Default constexpr constructor for constinit
   * globals.
   */
  constexpr KeyedSharedIrqTable() = default;
  KeyedSharedIrqTable(const KeyedSharedIrqTable&) = delete;
  KeyedSharedIrqTable& operator=(const KeyedSharedIrqTable&) = delete;
  KeyedSharedIrqTable(KeyedSharedIrqTable&&) = delete;
  KeyedSharedIrqTable& operator=(KeyedSharedIrqTable&&) = delete;

  /**
   * @brief 在指定固定槽位永久注册键值对应的中断回调 /
   *        Register a keyed shared-IRQ handler permanently at a fixed slot index.
   *
   * 通过 32 位原子 `fetch_or(..., release)` 并发安全发布（不使用互斥锁或软件自旋锁，
   * 不同槽位之间无数据竞争；底层前进性取决于目标架构与工具链实现）。同一槽位的并发
   * 调用须由外部串行化，且每个槽位应对应唯一的 `key`。
   * Disjoint-slot concurrent calls are race-free via atomic 32-bit `fetch_or(...,
   * release)` without mutexes or software spinlocks (forward-progress guarantees depend
   * on the target architecture and toolchain); same-slot concurrent calls must be
   * serialized externally, and each slot should map to a unique `key`.
   *
   * @param slot 固定槽位下标（`< Capacity`） / Fixed slot index (`< Capacity`).
   * @param key 子源键或句柄 / Sub-source key or handle.
   * @param fn 回调函数指针（不可为空） / Non-null callback function pointer.
   * @param ctx 透传上下文指针（须保持永久有效） / Opaque context pointer passed to `fn`
   * (must remain valid permanently).
   */
  void RegisterAt(uint32_t slot, Key key, Handler fn, void* ctx = nullptr)
  {
    REQUIRE(fn != nullptr);
    REQUIRE(slot < static_cast<uint32_t>(Capacity));
    const uint32_t BIT = uint32_t{1U} << slot;
    if ((active_mask_.load(std::memory_order_acquire) & BIT) != 0U)
    {
      REQUIRE(entries_[slot].key == key && entries_[slot].fn == fn &&
              entries_[slot].ctx == ctx);
      return;
    }

    entries_[slot] = Entry{key, fn, ctx};
    active_mask_.fetch_or(BIT, std::memory_order_release);
  }

  /**
   * @brief 注册键值对应的中断回调 / Register a handler for `key`.
   *
   * 须由单一写入方或外部串行化调用。
   * Requires single-writer or externally serialized callers.
   *
   * @param key 子源键或句柄 / Sub-source key or handle.
   * @param fn 回调函数指针（不可为空） / Non-null callback function pointer.
   * @param ctx 透传上下文指针（须保持永久有效） / Opaque context pointer passed to `fn`
   * (must remain valid permanently).
   */
  void Register(Key key, Handler fn, void* ctx = nullptr)
  {
    REQUIRE(fn != nullptr);
    const uint32_t MASK = active_mask_.load(std::memory_order_acquire);
    uint32_t free_slot = static_cast<uint32_t>(Capacity);
    for (uint32_t i = 0U; i < static_cast<uint32_t>(Capacity); ++i)
    {
      if ((MASK & (uint32_t{1U} << i)) != 0U)
      {
        if (entries_[i].key == key)
        {
          REQUIRE(entries_[i].fn == fn && entries_[i].ctx == ctx);
          return;
        }
      }
      else if (free_slot == static_cast<uint32_t>(Capacity))
      {
        free_slot = i;
      }
    }

    REQUIRE(free_slot < static_cast<uint32_t>(Capacity));
    entries_[free_slot] = Entry{key, fn, ctx};
    active_mask_.fetch_or(uint32_t{1U} << free_slot, std::memory_order_release);
  }

  /**
   * @brief 按键值查找并调用已注册回调 / Dispatch the handler matching `key`.
   *
   * @param key 待查找的子源键或句柄 / Key to dispatch.
   * @return bool 命中并执行返回 true，否则返回 false / true if a matching handler was
   * invoked.
   */
  bool Dispatch(Key key) const
  {
    uint32_t mask = active_mask_.load(std::memory_order_acquire);
    for (uint32_t slot = 0U; mask != 0U; ++slot, mask >>= 1U)
    {
      if ((mask & 1U) != 0U && entries_[slot].key == key)
      {
        entries_[slot].fn(entries_[slot].ctx);
        return true;
      }
    }
    return false;
  }

  /**
   * @brief 返回当前已注册条目数 / Return the number of registered entries.
   *
   * @return uint32_t 已注册条目数 / Number of entries.
   */
  uint32_t Count() const
  {
    uint32_t mask = active_mask_.load(std::memory_order_acquire);
    uint32_t count = 0U;
    while (mask != 0U)
    {
      mask &= (mask - 1U);
      ++count;
    }
    return count;
  }

 private:
  struct Entry
  {
    Key key{};
    Handler fn{nullptr};
    void* ctx{nullptr};
  };

  Entry entries_[Capacity]{};
  std::atomic<uint32_t> active_mask_{0U};
};

}  // namespace LibXR
