/**
 * @file test_slot_pool.cpp
 * @brief 检查槽池的状态转换、发布序、边界条件与多线程传输。 /
 * Tests slot-pool state transitions, publish order, boundaries and multithreaded
 * transfers.
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

#include "contract_test_common.hpp"
#include "libxr_def.hpp"
#include "slot_pool.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
using Pool = LibXR::SlotPool<uint32_t>;

class WrapPool : public LibXR::SlotPool<uint32_t>
{
 public:
  using LibXR::SlotPool<uint32_t>::SlotPool;
  void PrimePublishSeq(uint32_t value)
  {
    publish_seq_.store(value, std::memory_order_relaxed);
  }
  void CheckLayoutIsolation() const
  {
    const auto sa = reinterpret_cast<uintptr_t>(states_),
               la = reinterpret_cast<uintptr_t>(slots_);
    TEST_ASSERT(la > sa &&
                la - sa >= std::max(slot_count_ * sizeof(uint32_t),
                                    LibXR::CONCURRENCY_ALIGNMENT) &&
                la % LibXR::CONCURRENCY_ALIGNMENT == 0U);
  }
};

struct NoDefaultPayload
{
  explicit NoDefaultPayload(uint32_t v) : value(v) {}
  uint32_t value;
};
struct alignas(64) OverAlignedSlotShape
{
  uint64_t tag = 0U;
  uint8_t bytes[56]{};
};
struct OddByteSlotShape
{
  uint8_t bytes[3]{};
};

template <typename SlotType, size_t Count>
void CheckSlotShapeAlignmentAndIntegrity()
{
  static_assert(std::is_trivially_copyable_v<SlotType>);
  LibXR::SlotPool<SlotType> pool(Count);
  std::array<size_t, Count> claimed{};
  for (size_t i = 0; i < Count; ++i)
  {
    TEST_ASSERT(pool.Acquire(claimed[i]) == LibXR::ErrorCode::OK);
    auto* ptr = &pool.At(claimed[i]);
    TEST_ASSERT(reinterpret_cast<uintptr_t>(ptr) % alignof(SlotType) == 0U);
    std::memset(static_cast<void*>(ptr), static_cast<int>(0x20U + i), sizeof(SlotType));
  }
  size_t ov = 0;
  TEST_ASSERT(pool.Acquire(ov) == LibXR::ErrorCode::FULL);
  for (size_t i = 0; i < Count; ++i) pool.Publish(claimed[i]);
  for (size_t i = 0; i < Count; ++i)
  {
    size_t taken = 0;
    TEST_ASSERT(pool.Take(taken) == LibXR::ErrorCode::OK);
    const auto* bytes = reinterpret_cast<const uint8_t*>(&pool.At(taken));
    for (size_t b = 0; b < sizeof(SlotType); ++b)
      TEST_ASSERT(bytes[b] == static_cast<uint8_t>(0x20U + i));
    pool.Release(taken);
  }
  TEST_ASSERT(pool.Take(ov) == LibXR::ErrorCode::EMPTY);
}

struct ProducerArg
{
  size_t begin, count;
  Pool* pool;
  std::atomic<size_t>* done_count;
};
void ProducerTask(ProducerArg arg)
{
  for (size_t off = 0; off < arg.count; ++off)
  {
    TEST_ASSERT(arg.begin + off <= UINT32_MAX);
    while (arg.pool->Put(static_cast<uint32_t>(arg.begin + off)) != LibXR::ErrorCode::OK)
      LibXR::Thread::Yield();
  }
  arg.done_count->fetch_add(1, std::memory_order_release);
}

template <size_t PRODUCER_COUNT, size_t CONSUMER_COUNT, size_t ITEMS_PER_PRODUCER>
void RunStress(size_t pool_capacity)
{
  constexpr size_t TOTAL = PRODUCER_COUNT * ITEMS_PER_PRODUCER;
  Pool pool(pool_capacity);
  std::atomic<uint8_t> seen[TOTAL] = {};
  std::atomic<size_t> pd = 0, cd = 0, pops = 0;
  std::array<std::atomic<size_t>, PRODUCER_COUNT> max_claimed{};
  std::array<LibXR::Thread, PRODUCER_COUNT> producers;
  std::array<LibXR::Thread, CONSUMER_COUNT> consumers;
  struct CArg
  {
    Pool* pool;
    std::atomic<size_t>*pd, *cd, *pops, *max_claimed;
    std::atomic<uint8_t>* seen;
  };
  for (size_t i = 0; i < PRODUCER_COUNT; ++i)
    producers[i].template Create<ProducerArg>(
        ProducerArg{i * ITEMS_PER_PRODUCER, ITEMS_PER_PRODUCER, &pool, &pd}, ProducerTask,
        "slot_pool_prod", 1024, LibXR::Thread::Priority::REALTIME);
  for (size_t i = 0; i < CONSUMER_COUNT; ++i)
    consumers[i].template Create<CArg>(
        CArg{&pool, &pd, &cd, &pops, max_claimed.data(), seen},
        [](CArg arg)
        {
          while (true)
          {
            std::array<size_t, PRODUCER_COUNT> before{};
            for (size_t p = 0; p < PRODUCER_COUNT; ++p)
              before[p] = arg.max_claimed[p].load(std::memory_order_acquire);
            uint32_t value = 0;
            if (arg.pool->Get(value) == LibXR::ErrorCode::OK)
            {
              const size_t p = value / ITEMS_PER_PRODUCER,
                           seq = (value % ITEMS_PER_PRODUCER) + 1U;
              TEST_ASSERT(value < TOTAL && p < PRODUCER_COUNT && seq > before[p]);
              size_t exp = before[p];
              while (seq > exp &&
                     !arg.max_claimed[p].compare_exchange_weak(
                         exp, seq, std::memory_order_release, std::memory_order_relaxed))
              {
              }
              TEST_ASSERT(arg.seen[value].exchange(1, std::memory_order_relaxed) == 0 &&
                          arg.pops->fetch_add(1, std::memory_order_relaxed) + 1 <= TOTAL);
              continue;
            }
            if (arg.pd->load(std::memory_order_acquire) == PRODUCER_COUNT &&
                arg.pops->load(std::memory_order_acquire) == TOTAL)
              break;
            LibXR::Thread::Yield();
          }
          arg.cd->fetch_add(1, std::memory_order_release);
        },
        "slot_pool_cons", 1024, LibXR::Thread::Priority::REALTIME);

  const uint32_t t0 = LibXR::Thread::GetTime();
  while ((pd.load(std::memory_order_acquire) != PRODUCER_COUNT ||
          cd.load(std::memory_order_acquire) != CONSUMER_COUNT) &&
         (LibXR::Thread::GetTime() - t0) < 5000U)
    LibXR::Thread::Sleep(1);
  TEST_ASSERT(pd.load() == PRODUCER_COUNT && cd.load() == CONSUMER_COUNT);
  for (auto& p : producers) TEST_ASSERT(p.Join() == LibXR::ErrorCode::OK);
  for (auto& c : consumers) TEST_ASSERT(c.Join() == LibXR::ErrorCode::OK);
  uint32_t v = 0;
  TEST_ASSERT(pops.load() == TOTAL && pool.Get(v) == LibXR::ErrorCode::EMPTY);
  for (size_t i = 0; i < TOTAL; ++i) TEST_ASSERT(seen[i].load() == 1);
}
}  // namespace

static_assert(std::is_trivially_copyable_v<NoDefaultPayload>);

void test_slot_pool()
{
  auto take_check = [](Pool& pool, uint32_t exp)
  {
    size_t t = 0;
    TEST_ASSERT(pool.Take(t) == LibXR::ErrorCode::OK && pool.At(t) == exp);
    pool.Release(t);
  };
  {
    Pool pool(2);
    size_t a = 0, b = 0, t = 0;
    TEST_ASSERT(pool.Size() == 2 && pool.Acquire(a) == LibXR::ErrorCode::OK &&
                pool.Acquire(b) == LibXR::ErrorCode::OK && a != b);
    pool.At(a) = 100;
    pool.At(b) = 200;
    pool.Publish(a);
    pool.Publish(b);
    take_check(pool, 100);
    take_check(pool, 200);
    TEST_ASSERT(pool.Take(t) == LibXR::ErrorCode::EMPTY);
  }
  {
    Pool pool(2);
    size_t f = 0, s = 0, t = 0;
    TEST_ASSERT(pool.Acquire(f) == LibXR::ErrorCode::OK &&
                pool.Acquire(s) == LibXR::ErrorCode::OK);
    pool.At(f) = 1;
    pool.At(s) = 2;
    pool.Publish(s);
    pool.Publish(f);
    take_check(pool, 2);
    take_check(pool, 1);
    TEST_ASSERT(pool.Take(t) == LibXR::ErrorCode::EMPTY);
  }
  {
    Pool pool(3);
    uint32_t v = 0;
    TEST_ASSERT(
        pool.Put(1) == LibXR::ErrorCode::OK && pool.Put(2) == LibXR::ErrorCode::OK &&
        pool.Put(3) == LibXR::ErrorCode::OK && pool.Put(4) == LibXR::ErrorCode::FULL);
    for (uint32_t exp : {1U, 2U, 3U})
      TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::OK && v == exp);
    TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::EMPTY);
  }
  {
    Pool pool(1);
    size_t idx = 0;
    uint32_t v = 0;
    TEST_ASSERT(pool.Acquire(idx) == LibXR::ErrorCode::OK);
    pool.At(idx) = 77;
    pool.Release(idx);
    TEST_ASSERT(pool.Put(88) == LibXR::ErrorCode::OK &&
                pool.Get(v) == LibXR::ErrorCode::OK && v == 88 &&
                pool.Get(v) == LibXR::ErrorCode::EMPTY);
  }
  for (uint32_t adv : {0x20000000U, 0x20000001U, 0x40000000U})
  {
    WrapPool pool(2);
    size_t slot = 0U;
    uint32_t v = 0U;
    TEST_ASSERT(pool.Acquire(slot) == LibXR::ErrorCode::OK);
    pool.At(slot) = 111U;
    pool.PrimePublishSeq(0U);
    pool.Publish(slot);
    pool.PrimePublishSeq(adv);
    TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::OK && v == 111U &&
                pool.Get(v) == LibXR::ErrorCode::EMPTY);
  }
  struct WrapRange
  {
    uint32_t begin, end;
  };
  for (const auto& r : std::array<WrapRange, 3>{{{0x1FFFFFFCU, 0x20000002U},
                                                 {0x3FFFFFFCU, 0x40000002U},
                                                 {0xFFFFFFFCU, 0x00000002U}}})
  {
    for (uint32_t start = r.begin; start != r.end; ++start)
    {
      WrapPool pool(4);
      pool.PrimePublishSeq(start);
      std::array<size_t, 4> slots{};
      for (auto& s : slots) TEST_ASSERT(pool.Acquire(s) == LibXR::ErrorCode::OK);
      for (uint32_t ord = 0; ord < 4; ++ord)
      {
        const size_t s = slots[3U - ord];
        pool.At(s) = ord;
        pool.Publish(s);
      }
      uint32_t v = 0;
      for (uint32_t ord = 0; ord < 4; ++ord)
        TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::OK && v == ord);
      TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::EMPTY);
    }
  }
  {
    LibXR::SlotPool<NoDefaultPayload> pool(2);
    NoDefaultPayload pushed(77), popped(0);
    TEST_ASSERT(pool.Put(pushed) == LibXR::ErrorCode::OK &&
                pool.Get(popped) == LibXR::ErrorCode::OK && popped.value == 77 &&
                pool.Get(popped) == LibXR::ErrorCode::EMPTY);
  }
  {
    constexpr size_t PRODUCERS = 3, ITEMS = 50000, TOTAL = PRODUCERS * ITEMS;
    Pool pool(4);
    std::atomic<size_t> pd = 0;
    std::array<LibXR::Thread, PRODUCERS> producers;
    for (size_t i = 0; i < PRODUCERS; ++i)
      producers[i].template Create<ProducerArg>(ProducerArg{i * ITEMS, ITEMS, &pool, &pd},
                                                ProducerTask, "slot_pool_ord", 1024,
                                                LibXR::Thread::Priority::REALTIME);
    std::array<size_t, 4> last_off{};
    last_off.fill(SIZE_MAX);
    for (size_t rx = 0; rx < TOTAL;)
    {
      uint32_t v = 0;
      if (pool.Get(v) == LibXR::ErrorCode::OK)
      {
        const size_t p = v / ITEMS, off = v % ITEMS;
        TEST_ASSERT(p < PRODUCERS && off == last_off[p] + 1);
        last_off[p] = off;
        ++rx;
      }
      else
        LibXR::Thread::Yield();
    }
    for (auto& p : producers) TEST_ASSERT(p.Join() == LibXR::ErrorCode::OK);
    uint32_t v = 0;
    TEST_ASSERT(pool.Get(v) == LibXR::ErrorCode::EMPTY);
  }
  WrapPool(4).CheckLayoutIsolation();
  CheckSlotShapeAlignmentAndIntegrity<OverAlignedSlotShape, 3>();
  CheckSlotShapeAlignmentAndIntegrity<OddByteSlotShape, 5>();
  RunStress<1, 3, 20000>(2);
  RunStress<2, 2, 5000>(2);
  RunStress<4, 4, 2000>(64);
}

void test_slot_pool_contract()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  constexpr size_t MAX_SZ = std::numeric_limits<size_t>::max();
  constexpr size_t HIGH_BIT = size_t{1} << (sizeof(size_t) * 8U - 1U);
  struct BadCase
  {
    size_t sz, al, cnt;
  };
  for (const auto& c : std::array<BadCase, 7>{{{0U, 4U, 2U},
                                               {4U, 4U, 0U},
                                               {4U, 0U, 2U},
                                               {4U, 3U, 2U},
                                               {MAX_SZ, 8U, 1U},
                                               {64U, 64U, MAX_SZ / 64U},
                                               {1U, HIGH_BIT, 1U}}})
    LibXRTest::ExpectRequireFailure(
        [&]
        {
          LibXR::SlotPoolBase pool(c.sz, c.al, c.cnt);
          UNUSED(pool);
        });
#endif
}
