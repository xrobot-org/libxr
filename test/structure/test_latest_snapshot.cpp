/**
 * @file test_latest_snapshot.cpp
 * @brief 检查 LatestSnapshot 的发布、覆盖和单生产者单消费者并发边界。 /
 * Tests LatestSnapshot publication, overwrite and SPSC concurrency boundaries.
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>
#include <type_traits>

#include "latest_snapshot.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
template <typename Predicate>
bool WaitUntil(Predicate&& predicate)
{
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(2000U);
  while (!predicate())
  {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::yield();
  }
  return true;
}

struct Snapshot
{
  uint32_t sequence = 0U, inverse = ~0U;
  uint32_t payload[16]{};
};
struct NoDefaultSnapshot
{
  explicit NoDefaultSnapshot(uint32_t v) : value(v) {}
  uint32_t value;
};
struct ExplicitDefaultSnapshot
{
  explicit ExplicitDefaultSnapshot() = default;
  explicit ExplicitDefaultSnapshot(uint32_t v) : value(v) {}
  uint32_t value = 11U;
};
struct AggregateWithExplicitDefaultMember
{
  ExplicitDefaultSnapshot member;
};
struct ThrowingDefaultSnapshot
{
  ThrowingDefaultSnapshot() noexcept(false) : value(17U) {}
  explicit ThrowingDefaultSnapshot(uint32_t v) noexcept : value(v) {}
  uint32_t value;
};

static_assert(std::is_nothrow_default_constructible_v<LibXR::LatestSnapshot<Snapshot>>);
static_assert(std::is_nothrow_default_constructible_v<
              LibXR::LatestSnapshot<ExplicitDefaultSnapshot>>);
static_assert(std::is_nothrow_default_constructible_v<
              LibXR::LatestSnapshot<AggregateWithExplicitDefaultMember>>);
static_assert(
    std::is_default_constructible_v<LibXR::LatestSnapshot<ThrowingDefaultSnapshot>> &&
    !std::is_nothrow_default_constructible_v<
        LibXR::LatestSnapshot<ThrowingDefaultSnapshot>>);
static_assert(!std::is_default_constructible_v<LibXR::LatestSnapshot<NoDefaultSnapshot>>);

Snapshot MakeSnapshot(uint32_t seq)
{
  Snapshot v{seq, ~seq, {}};
  for (uint32_t& w : v.payload) w = seq;
  return v;
}

bool IsValid(const Snapshot& v)
{
  if (v.inverse != ~v.sequence) return false;
  for (uint32_t w : v.payload)
    if (w != v.sequence) return false;
  return true;
}

void TestInitialAndLatestOnlySemantics()
{
  LibXR::LatestSnapshot<Snapshot> def_snap;
  Snapshot out{99U, 99U, {}};
  TEST_ASSERT(!def_snap.LoadLatest(out) && IsValid(out) && out.sequence == 0U);
  def_snap.Store(MakeSnapshot(7U));
  TEST_ASSERT(def_snap.LoadLatest(out) && IsValid(out) && out.sequence == 7U);

  LibXR::LatestSnapshot<ExplicitDefaultSnapshot> exp_snap;
  ExplicitDefaultSnapshot exp_out(0U);
  TEST_ASSERT(!exp_snap.LoadLatest(exp_out) && exp_out.value == 11U);
  LibXR::LatestSnapshot<AggregateWithExplicitDefaultMember> agg_snap;
  AggregateWithExplicitDefaultMember agg_out{ExplicitDefaultSnapshot(0U)};
  TEST_ASSERT(!agg_snap.LoadLatest(agg_out) && agg_out.member.value == 11U);
  LibXR::LatestSnapshot<NoDefaultSnapshot> nd_snap(NoDefaultSnapshot(13U));
  NoDefaultSnapshot nd_out(0U);
  TEST_ASSERT(!nd_snap.LoadLatest(nd_out) && nd_out.value == 13U);

  LibXR::LatestSnapshot<Snapshot> snap(MakeSnapshot(0U));
  out = Snapshot{};
  TEST_ASSERT(!snap.LoadLatest(out) && IsValid(out) && out.sequence == 0U);
  snap.Store(MakeSnapshot(1U));
  snap.Store(MakeSnapshot(2U));
  snap.Store(MakeSnapshot(3U));
  TEST_ASSERT(snap.LoadLatest(out) && IsValid(out) && out.sequence == 3U &&
              !snap.LoadLatest(out) && out.sequence == 3U);
  snap.Store(MakeSnapshot(4U));
  TEST_ASSERT(snap.LoadLatest(out) && out.sequence == 4U);
}

struct BlockingSnapshot
{
  uint32_t sequence = 0U, inverse = ~0U;
  BlockingSnapshot() = default;
  explicit BlockingSnapshot(uint32_t v) : sequence(v), inverse(~v) {}
  BlockingSnapshot(const BlockingSnapshot&) = default;
  BlockingSnapshot& operator=(const BlockingSnapshot& o)
  {
    if (this == blocked_dst && block_enabled.load(std::memory_order_acquire) != 0U)
    {
      copy_entered.store(1U, std::memory_order_release);
      TEST_ASSERT(
          WaitUntil([] { return release_copy.load(std::memory_order_acquire) != 0U; }));
    }
    sequence = o.sequence;
    inverse = o.inverse;
    return *this;
  }
  inline static BlockingSnapshot* blocked_dst = nullptr;
  inline static std::atomic<uint32_t> block_enabled{0U}, copy_entered{0U},
      release_copy{0U};
};

void TestReaderSlotSurvivesTwoFurtherStores()
{
  LibXR::LatestSnapshot<BlockingSnapshot> snap(BlockingSnapshot(0U));
  BlockingSnapshot out{};
  BlockingSnapshot::blocked_dst = &out;
  BlockingSnapshot::copy_entered.store(0U, std::memory_order_relaxed);
  BlockingSnapshot::release_copy.store(0U, std::memory_order_relaxed);
  BlockingSnapshot::block_enabled.store(1U, std::memory_order_release);

  snap.Store(BlockingSnapshot(1U));
  std::thread reader([&] { TEST_ASSERT(snap.LoadLatest(out)); });
  TEST_ASSERT(WaitUntil(
      []
      { return BlockingSnapshot::copy_entered.load(std::memory_order_acquire) != 0U; }));
  snap.Store(BlockingSnapshot(2U));
  snap.Store(BlockingSnapshot(3U));
  BlockingSnapshot::release_copy.store(1U, std::memory_order_release);
  reader.join();
  BlockingSnapshot::block_enabled.store(0U, std::memory_order_release);

  TEST_ASSERT(out.sequence == 1U && out.inverse == ~1U && snap.LoadLatest(out) &&
              out.sequence == 3U && out.inverse == ~3U);
  BlockingSnapshot::blocked_dst = nullptr;
}

void TestConcurrentPublicationStress()
{
  constexpr uint32_t N = 100000U;
  LibXR::LatestSnapshot<Snapshot> snap(MakeSnapshot(0U));
  std::atomic<uint32_t> start{0U}, prod_done{0U}, failures{0U}, last_seen{0U};

  std::thread producer(
      [&]
      {
        TEST_ASSERT(
            WaitUntil([&] { return start.load(std::memory_order_acquire) != 0U; }));
        for (uint32_t s = 1U; s <= N; ++s) snap.Store(MakeSnapshot(s));
        prod_done.store(1U, std::memory_order_release);
      });
  std::thread consumer(
      [&]
      {
        Snapshot out{};
        uint32_t prev = 0U;
        start.store(1U, std::memory_order_release);
        if (!WaitUntil(
                [&]
                {
                  if (snap.LoadLatest(out))
                  {
                    if (!IsValid(out) || out.sequence < prev)
                      failures.fetch_add(1U, std::memory_order_relaxed);
                    prev = out.sequence;
                    last_seen.store(prev, std::memory_order_release);
                  }
                  return prod_done.load(std::memory_order_acquire) != 0U && prev == N;
                }))
        {
          failures.fetch_add(1U, std::memory_order_relaxed);
        }
      });
  producer.join();
  consumer.join();
  Snapshot fin{};
  TEST_ASSERT(failures.load() == 0U && last_seen.load() == N && !snap.LoadLatest(fin) &&
              IsValid(fin) && fin.sequence == N);
}
}  // namespace

void test_latest_snapshot()
{
  TestInitialAndLatestOnlySemantics();
  TestReaderSlotSurvivesTwoFurtherStores();
  TestConcurrentPublicationStress();
}
