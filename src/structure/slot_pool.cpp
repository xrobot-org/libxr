#include "slot_pool.hpp"

#include <algorithm>
#include <limits>

namespace LibXR
{
namespace
{
using Word = std::atomic<uint32_t>;
static_assert(std::is_trivially_destructible_v<Word>);

constexpr size_t WORD_ALIGN = (alignof(Word) > LibXR::CONCURRENCY_ALIGNMENT)
                                  ? alignof(Word)
                                  : LibXR::CONCURRENCY_ALIGNMENT;
static_assert(WORD_ALIGN > 0U && (WORD_ALIGN & (WORD_ALIGN - 1U)) == 0U);
static_assert(alignof(std::max_align_t) > 0U &&
              (alignof(std::max_align_t) & (alignof(std::max_align_t) - 1U)) == 0U);
}  // namespace

SlotPoolBase::SlotPoolBase(size_t slot_size, size_t slot_align, size_t slot_count)
    : slot_size_(slot_size),
      slot_count_(slot_count),
      slot_stride_(AlignUp(slot_size_, slot_align)),
      alloc_align_(std::max({alignof(std::max_align_t), slot_align, WORD_ALIGN})),
      states_(nullptr),
      slots_(nullptr),
      publish_seq_(0),
      release_count_(0)
{
  constexpr size_t MAX_SIZE = std::numeric_limits<size_t>::max();

  REQUIRE(slot_size_ > 0U);
  REQUIRE(slot_count_ > 0U);
  REQUIRE(slot_align > 0U);
  REQUIRE((slot_align & (slot_align - 1U)) == 0U);

  REQUIRE(slot_count_ <= MAX_SIZE / sizeof(Word));
  const size_t words_bytes = slot_count_ * sizeof(Word);

  const size_t slots_offset = AlignUp(words_bytes, std::max(slot_align, WORD_ALIGN));
  REQUIRE(slot_count_ <= MAX_SIZE / slot_stride_);
  const size_t slots_bytes = slot_stride_ * slot_count_;
  REQUIRE(slots_offset <= MAX_SIZE - slots_bytes);
  const size_t total = slots_offset + slots_bytes;

  REQUIRE(alloc_align_ <= MAX_SIZE - sizeof(void*));
  const size_t alloc_overhead = alloc_align_ + sizeof(void*);
  REQUIRE(total <= MAX_SIZE - alloc_overhead);

  void* const raw = ::operator new(total, std::align_val_t{alloc_align_});
  auto* const bytes = ::new (raw) std::byte[total];
  slots_ = ::new (bytes + slots_offset) std::byte[slots_bytes];
  states_ = ::new (raw) Word[slot_count_];

  for (size_t index = 0; index < slot_count_; ++index)
  {
    states_[index].store(SLOT_FREE, std::memory_order_relaxed);
  }
}

SlotPoolBase::~SlotPoolBase()
{
  ::operator delete(states_, std::align_val_t{alloc_align_});
}

ErrorCode SlotPoolBase::Acquire(size_t& index)
{
  // 释放计数作为重扫的变化检测：扫描期间有槽被释放时，FULL 才允许重扫一次。
  // The release counter detects changes across the scan: a FULL result may only
  // trigger one rescan when some slot was released meanwhile.
  uint32_t release_begin = release_count_.load(std::memory_order_acquire);
  bool rescanned = false;

  for (;;)
  {
    for (size_t i = 0; i < slot_count_; ++i)
    {
      if (states_[i].load(std::memory_order_relaxed) != SLOT_FREE)
      {
        continue;
      }

      uint32_t expected = SLOT_FREE;
      if (states_[i].compare_exchange_strong(expected, SLOT_WRITING,
                                             std::memory_order_acquire,
                                             std::memory_order_relaxed))
      {
        index = i;
        return ErrorCode::OK;
      }
      // 该槽刚被其他上下文认领：继续扫剩余槽位。
      // The slot was just claimed by another context: keep scanning the rest.
    }

    const uint32_t release_end = release_count_.load(std::memory_order_acquire);
    if (release_end == release_begin || rescanned)
    {
      return ErrorCode::FULL;
    }
    release_begin = release_end;
    rescanned = true;
  }
}

void SlotPoolBase::Publish(size_t index)
{
  ASSERT(index < slot_count_);

  // 先取序号再将 (seq << 2) | SLOT_READY 原子发布：重扫的发布计数变化先于就绪状态可见。
  // Take the sequence first, then atomically publish (seq << 2) | SLOT_READY:
  // the counter change that drives the rescan becomes visible before ready.
  const uint32_t seq = publish_seq_.fetch_add(1, std::memory_order_release);

  uint32_t expected = SLOT_WRITING;
  const bool ok = states_[index].compare_exchange_strong(
      expected, PackReady(seq), std::memory_order_release, std::memory_order_relaxed);
  ASSERT(ok);
}

ErrorCode SlotPoolBase::Take(size_t& index)
{
  bool rescanned = false;

  for (;;)
  {
    // 本轮开始时的发布计数：本轮开始前就绪的条目，序号都早于它。
    // Publish count at the start of this pass: every item that was ready before
    // the pass began has a sequence before it.
    const uint32_t pass_begin = publish_seq_.load(std::memory_order_acquire);
    const uint32_t pass_begin_shifted = pass_begin << SEQ_SHIFT;
    size_t best = INVALID_INDEX;
    uint32_t best_word = 0;
    uint32_t best_seq_shifted = 0;
    size_t fallback = INVALID_INDEX;
    uint32_t fallback_word = 0;

    for (size_t i = 0; i < slot_count_; ++i)
    {
      const uint32_t word = states_[i].load(std::memory_order_relaxed);
      if ((word & STATE_MASK) != SLOT_READY)
      {
        continue;
      }

      const uint32_t seq_shifted = word & SEQ_MASK;
      // 主候选仅保留严格早于 `pass_begin` 的条目，保证比较集合全部落在同一半圈全序
      // 区间内，避免把本轮之后新发布的票混入比较而破坏传递性。
      // Restrict primary candidates to tickets strictly before `pass_begin` so
      // `SeqBefore` acts as a transitive total order without post-pass wraps.
      if (SeqBefore(seq_shifted, pass_begin_shifted))
      {
        if (best == INVALID_INDEX || SeqBefore(seq_shifted, best_seq_shifted))
        {
          best = i;
          best_word = word;
          best_seq_shifted = seq_shifted;
        }
      }
      else if (fallback == INVALID_INDEX)
      {
        fallback = i;
        fallback_word = word;
      }
    }

    // 扫描过程使用 relaxed 读；若本轮观察到就绪槽，在读取 publish_end 前发一次 acquire
    // 栅栏，保证任何已看到的就绪票对应的 publish_seq_++ 对后续 publish_end 可见。
    // Scan loads are relaxed; if any ready slot was seen, one acquire fence
    // before loading `publish_end` ensures its prior `publish_seq_++` is visible.
    if (best != INVALID_INDEX || fallback != INVALID_INDEX)
    {
      std::atomic_thread_fence(std::memory_order_acquire);
    }

    const uint32_t publish_end = publish_seq_.load(std::memory_order_acquire);
    const uint32_t advance = publish_end - pass_begin;

    if (best != INVALID_INDEX)
    {
      // `advance >= HALF_SEQ_RANGE` 说明 `pass_begin` 相对于当前发布已落后超半圈
      // （捕获 C++20 首次 acquire 读到陈旧计数导致的假定序），强制重扫。
      // `advance >= HALF_SEQ_RANGE` catches a stale initial acquire load of
      // `publish_seq_` that lagged by >= half a 30-bit cycle: force a rescan.
      if (advance >= HALF_SEQ_RANGE)
      {
        continue;
      }

      uint32_t expected = best_word;
      if (states_[best].compare_exchange_strong(expected, SLOT_READING,
                                                std::memory_order_acquire,
                                                std::memory_order_relaxed))
      {
        index = best;
        return ErrorCode::OK;
      }
      // 该槽已被取走或复用：旧快照 CAS 原子失败，不破坏当前就绪态，直接重扫。
      // Slot was taken or reused: stale-word CAS fails atomically without
      // perturbing the ready state; rescan.
      continue;
    }

    if (fallback != INVALID_INDEX)
    {
      // 仅有不早于 `pass_begin` 的条目（本轮新发布或取号后停顿导致的老化票据）：
      // 只有扫描期间没有新发布（`advance == 0U`，由写-读一致性证明 `pass_begin`
      // 已包含该票且全局计数未推进）才允许直接认领；否则重扫。
      // Only post-`pass_begin` or aged tickets were seen: claim only when no
      // new publication occurred across the pass (`advance == 0U`); otherwise
      // rescan.
      if (advance != 0U)
      {
        continue;
      }

      uint32_t expected = fallback_word;
      if (states_[fallback].compare_exchange_strong(expected, SLOT_READING,
                                                    std::memory_order_acquire,
                                                    std::memory_order_relaxed))
      {
        index = fallback;
        return ErrorCode::OK;
      }
      continue;
    }

    if (publish_end == pass_begin || rescanned)
    {
      return ErrorCode::EMPTY;
    }
    rescanned = true;
  }
}

void SlotPoolBase::Release(size_t index)
{
  ASSERT(index < slot_count_);

  // 释放计数先于状态置回空闲：已经扫过该槽的上下文能通过计数变化发现它。
  // Bump the release counter before the state returns to free: a context that
  // already scanned past this slot can detect it through the counter change.
  release_count_.fetch_add(1, std::memory_order_release);

  uint32_t expected = states_[index].load(std::memory_order_relaxed);
  // 只有持有者（写入中或读取中）才能释放 / Only the holder (writing or reading)
  // may release.
  ASSERT(expected == SLOT_WRITING || expected == SLOT_READING);
  const bool ok = states_[index].compare_exchange_strong(
      expected, SLOT_FREE, std::memory_order_release, std::memory_order_relaxed);
  ASSERT(ok);
}

void* SlotPoolBase::SlotPtr(size_t index)
{
  ASSERT(index < slot_count_);
  return slots_ + index * slot_stride_;
}

const void* SlotPoolBase::SlotPtr(size_t index) const
{
  ASSERT(index < slot_count_);
  return slots_ + index * slot_stride_;
}

size_t SlotPoolBase::AlignUp(size_t value, size_t align)
{
  REQUIRE(align > 0U);
  REQUIRE((align & (align - 1U)) == 0U);
  REQUIRE(value <= std::numeric_limits<size_t>::max() - (align - 1U));
  return (value + (align - 1U)) & ~(align - 1U);
}
}  // namespace LibXR
