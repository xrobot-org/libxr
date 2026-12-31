/**
 * @file test_object_pool.cpp
 * @brief 检查共享对象池的所有权、只读转换、外部存储和并发归还。 /
 * Tests shared ownership, const conversion, external slots and concurrent returns.
 */

#include <array>
#include <atomic>
#include <barrier>
#include <chrono>
#include <thread>
#include <type_traits>
#include <utility>

#include "libxr_def.hpp"
#include "object_pool.hpp"
#include "test_assert.hpp"

namespace
{
struct Payload
{
  int value = 0;
};

template <typename Pool>
void RunSharedHandleChecks()
{
  using H = typename Pool::Handle;
  using CH = typename Pool::ConstHandle;
  static_assert(!std::is_copy_constructible_v<H> && !std::is_copy_assignable_v<H> &&
                std::is_nothrow_move_constructible_v<H> &&
                std::is_nothrow_move_assignable_v<H>);
  static_assert(std::is_copy_constructible_v<CH> && std::is_copy_assignable_v<CH> &&
                std::is_constructible_v<CH, H&&> && std::is_assignable_v<CH&, H&&>);
  static_assert(!std::is_constructible_v<CH, H&> &&
                !std::is_constructible_v<CH, const H&> &&
                !std::is_assignable_v<CH&, H&> && !std::is_assignable_v<CH&, const H&>);
  static_assert(!std::is_constructible_v<H, CH> && !std::is_assignable_v<H&, const CH&> &&
                !std::is_assignable_v<H&, CH&&>);
  static_assert(!std::is_constructible_v<H, Pool*, typename Pool::IndexType> &&
                !std::is_constructible_v<CH, Pool*, typename Pool::IndexType> &&
                !std::is_copy_constructible_v<typename Pool::Slot> &&
                !std::is_move_constructible_v<typename Pool::Slot>);
  static_assert(
      std::is_same_v<decltype(std::declval<H&>().Get()), Payload&> &&
      std::is_same_v<decltype(std::declval<const H&>().Get()), const Payload&> &&
      std::is_same_v<decltype(std::declval<CH&>().Get()), const Payload&> &&
      std::is_same_v<decltype(std::declval<CH&>().operator->()), const Payload*>);

  Pool pool(2);
  H owner, other, exhausted;
  TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK);
  owner->value = 123;
  TEST_ASSERT((*owner).value == 123);
  const auto idx = owner.Index();
  const Payload* addr = &owner.Get();

  H moved_owner(std::move(owner));
  CH reader = std::move(moved_owner);
  TEST_ASSERT(!owner.Valid() && !moved_owner.Valid() && pool.EmptySize() == 1U &&
              reader.Index() == idx && &reader.Get() == addr && reader->value == 123);

  CH reader_copy(reader);
  reader.Reset();
  TEST_ASSERT(pool.Acquire(other) == LibXR::ErrorCode::OK && other.Index() != idx &&
              pool.Acquire(exhausted) == LibXR::ErrorCode::EMPTY && !exhausted.Valid());
  CH moved(std::move(reader_copy));
  TEST_ASSERT(!reader_copy.Valid() && moved.Valid() && pool.EmptySize() == 0U);
  moved.Reset();
  other.Reset();
  TEST_ASSERT(pool.EmptySize() == 2U);

  TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK);
  auto& os = owner;
  owner = std::move(os);
  reader = std::move(owner);
  CH alias = reader;
  reader = alias;
  alias = reader;
  auto& rs = reader;
  reader = rs;
  reader = std::move(rs);
  TEST_ASSERT(!owner.Valid() && reader.Valid());
  alias.Reset();
  TEST_ASSERT(pool.EmptySize() == 1U);
  reader.Reset();
  TEST_ASSERT(pool.EmptySize() == 2U);

  Pool p2(2);
  H o2;
  TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK &&
              p2.Acquire(o2) == LibXR::ErrorCode::OK);
  owner = std::move(o2);
  TEST_ASSERT(pool.EmptySize() == 2U && p2.EmptySize() == 1U);
  owner = H{};
  TEST_ASSERT(p2.EmptySize() == 2U && pool.Acquire(owner) == LibXR::ErrorCode::OK &&
              p2.Acquire(o2) == LibXR::ErrorCode::OK);
  reader = std::move(owner);
  CH r2 = std::move(o2);
  reader = r2;
  TEST_ASSERT(pool.EmptySize() == 2U && p2.EmptySize() == 1U);
  r2.Reset();
  TEST_ASSERT(p2.EmptySize() == 1U);
  reader = CH{};
  TEST_ASSERT(p2.EmptySize() == 2U);

  H empty_owner;
  CH empty_move(std::move(empty_owner));
  reader = std::move(empty_owner);
  TEST_ASSERT(!empty_move.Valid() && !reader.Valid());
}

struct LifetimePayload
{
  inline static int constructions = 0, destructions = 0;
  int value = 0;
  LifetimePayload() { ++constructions; }
  ~LifetimePayload() { ++destructions; }
};

struct alignas(64) InPlacePayload
{
  int value;
  int* destructions;
  InPlacePayload(int initial, int& d) : value(initial), destructions(&d) {}
  ~InPlacePayload() { ++*destructions; }
  InPlacePayload(const InPlacePayload&) = delete;
  InPlacePayload& operator=(const InPlacePayload&) = delete;
};

void RunResidentAndExternalChecks()
{
  {
    using Pool = LibXR::ObjectPool<Payload>;
    Pool::Slot slots[3] = {};
    Pool pool(3, slots);
    Pool::Handle h;
    TEST_ASSERT(pool.Acquire(h) == LibXR::ErrorCode::OK);
    h->value = 123;
    const auto a = reinterpret_cast<uintptr_t>(&h.Get()),
               sa = reinterpret_cast<uintptr_t>(&slots[h.Index()]);
    TEST_ASSERT(pool.UnsafeAt(h.Index()).value == 123 && a >= sa &&
                a < sa + sizeof(slots[0]));
  }
  LifetimePayload::constructions = LifetimePayload::destructions = 0;
  {
    LibXR::ObjectPool<LifetimePayload> pool(1);
    decltype(pool)::Handle owner;
    TEST_ASSERT(LifetimePayload::constructions == 1 &&
                pool.Acquire(owner) == LibXR::ErrorCode::OK);
    owner->value = 321;
    {
      decltype(pool)::ConstHandle reader = std::move(owner);
      auto second = reader;
      TEST_ASSERT(second->value == 321);
    }
    TEST_ASSERT(LifetimePayload::destructions == 0 &&
                pool.Acquire(owner) == LibXR::ErrorCode::OK && owner->value == 321);
    owner.Reset();
  }
  TEST_ASSERT(LifetimePayload::constructions == 1 && LifetimePayload::destructions == 1);

  using InPool = LibXR::ObjectPool<InPlacePayload>;
  static_assert(!std::is_default_constructible_v<InPool::Slot> &&
                !std::is_constructible_v<InPool, size_t> &&
                alignof(InPool::Slot) >= alignof(InPlacePayload));
  int destructions = 0;
  {
    InPool::Slot slots[] = {InPool::Slot(std::in_place, 17, destructions),
                            InPool::Slot(std::in_place, 29, destructions)};
    {
      InPool pool(2, slots);
      InPool::Handle owner;
      TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK && owner->value == 17 &&
                  reinterpret_cast<uintptr_t>(&owner.Get()) % 64U == 0U);
      InPool::ConstHandle reader = std::move(owner);
      reader.Reset();
      TEST_ASSERT(destructions == 0);
    }
    TEST_ASSERT(destructions == 0);
  }
  TEST_ASSERT(destructions == 2);
}

template <size_t WorkerCount>
void RunSameSlotReleaseChecks()
{
  using Pool = LibXR::ObjectPool<Payload>;
  constexpr size_t ROUNDS = 64;
  Pool pool(2);
  Pool::Handle held;
  TEST_ASSERT(pool.Acquire(held) == LibXR::ErrorCode::OK);
  std::array<Pool::ConstHandle, WorkerCount> readers;
  std::array<std::thread, WorkerCount> workers;
  std::barrier start(static_cast<std::ptrdiff_t>(WorkerCount + 1U)),
      done(static_cast<std::ptrdiff_t>(WorkerCount + 1U));
  for (size_t i = 0; i < WorkerCount; ++i)
  {
    workers[i] = std::thread(
        [&, i]()
        {
          for (size_t r = 0; r < ROUNDS; ++r)
          {
            start.arrive_and_wait();
            readers[i].Reset();
            done.arrive_and_wait();
          }
        });
  }
  for (size_t r = 0; r < ROUNDS; ++r)
  {
    Pool::Handle owner, returned, dup;
    TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK);
    const auto idx = owner.Index();
    TEST_ASSERT(idx != held.Index());
    owner->value = static_cast<int>(r);
    Pool::ConstHandle frame = std::move(owner);
    for (auto& rd : readers) rd = frame;
    frame.Reset();
    TEST_ASSERT(pool.EmptySize() == 0U);
    start.arrive_and_wait();
    done.arrive_and_wait();
    for (const auto& rd : readers) TEST_ASSERT(!rd.Valid());
    TEST_ASSERT(pool.EmptySize() == 1U &&
                pool.Acquire(returned) == LibXR::ErrorCode::OK &&
                returned.Index() == idx && returned->value == static_cast<int>(r) &&
                pool.Acquire(dup) == LibXR::ErrorCode::EMPTY && !dup.Valid());
    returned.Reset();
  }
  for (auto& w : workers) w.join();
  held.Reset();
  TEST_ASSERT(pool.EmptySize() == 2U);
}

void RunConcurrentReturnChecks()
{
  using Pool = LibXR::ObjectPool<Payload>;
  constexpr size_t COUNT = 8;
  Pool pool(COUNT);
  std::array<Pool::ConstHandle, COUNT> first, second;
  std::array<Pool::Handle, COUNT> reacquired;
  for (size_t i = 0; i < COUNT; ++i)
  {
    Pool::Handle owner;
    TEST_ASSERT(pool.Acquire(owner) == LibXR::ErrorCode::OK);
    owner->value = static_cast<int>(owner.Index());
    Pool::ConstHandle frame = std::move(owner);
    first[i] = frame;
    second[i] = std::move(frame);
  }
  std::barrier phase(2);
  auto reset_half = [&](std::array<Pool::ConstHandle, COUNT>& a, size_t s1, size_t s2)
  {
    for (size_t i = s1; i < COUNT; i += 2) a[i].Reset();
    phase.arrive_and_wait();
    for (size_t i = s2; i < COUNT; i += 2) a[i].Reset();
  };
  std::thread w1([&]() { reset_half(first, 1, 0); });
  std::thread w2([&]() { reset_half(second, 0, 1); });

  std::array<bool, COUNT> seen{};
  size_t acquired = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (acquired < COUNT && std::chrono::steady_clock::now() < deadline)
  {
    const auto res = pool.Acquire(reacquired[acquired]);
    if (res == LibXR::ErrorCode::EMPTY)
    {
      std::this_thread::yield();
      continue;
    }
    TEST_ASSERT(res == LibXR::ErrorCode::OK);
    const auto idx = reacquired[acquired].Index();
    TEST_ASSERT(idx < COUNT && !seen[idx] &&
                reacquired[acquired]->value == static_cast<int>(idx));
    seen[idx] = true;
    reacquired[acquired++]->value = static_cast<int>(idx + 1000U);
  }
  w1.join();
  w2.join();
  TEST_ASSERT(acquired == COUNT && pool.EmptySize() == 0U);
  for (auto& h : reacquired)
  {
    TEST_ASSERT(h->value == static_cast<int>(h.Index() + 1000U));
    h.Reset();
  }
  TEST_ASSERT(pool.EmptySize() == COUNT);
}

void RunAcquireReleaseStress()
{
  struct StressPayload
  {
    uint64_t sequence = 0;
    std::array<uint64_t, 15> words{};
  };
  using Pool = LibXR::ObjectPool<StressPayload>;
  constexpr size_t SLOTS = 3, WORKERS = 4, DEPTH = 4;
  constexpr uint64_t ROUNDS = 20000;
  struct Mail
  {
    Pool::ConstHandle frame;
    uint64_t seq = 0;
  };
  struct Mailbox
  {
    std::array<Mail, DEPTH> cells;
    std::atomic<size_t> head{0}, tail{0};
  };
  Pool pool(SLOTS);
  std::array<Mailbox, WORKERS> boxes;
  std::atomic<bool> stop{false};
  std::atomic<uint64_t> errs{0};
  std::array<std::thread, WORKERS> workers;
  auto check = [&](const Mail& m)
  {
    bool ok = m.frame->sequence == m.seq;
    for (uint64_t w : m.frame->words) ok = ok && w == m.seq;
    if (!ok) errs.fetch_add(1U, std::memory_order_relaxed);
  };
  for (size_t i = 0; i < WORKERS; ++i)
  {
    workers[i] = std::thread(
        [&, i]()
        {
          Mailbox& box = boxes[i];
          std::array<Mail, 2> held;
          size_t turn = i;
          for (;;)
          {
            const size_t head = box.head.load(std::memory_order_relaxed);
            if (head == box.tail.load(std::memory_order_acquire))
            {
              if (stop.load(std::memory_order_acquire) &&
                  head == box.tail.load(std::memory_order_acquire))
                break;
              for (auto& m : held)
                if (m.frame.Valid())
                {
                  check(m);
                  m.frame.Reset();
                }
              std::this_thread::yield();
              continue;
            }
            Mail mail = std::move(box.cells[head % DEPTH]);
            box.head.store(head + 1U, std::memory_order_release);
            check(mail);
            Mail& slot = held[turn++ % held.size()];
            if (slot.frame.Valid()) check(slot);
            slot = std::move(mail);
          }
          for (auto& m : held) m.frame.Reset();
        });
  }
  uint64_t seq = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (seq < ROUNDS && std::chrono::steady_clock::now() < deadline)
  {
    Pool::Handle writer;
    if (pool.Acquire(writer) != LibXR::ErrorCode::OK)
    {
      std::this_thread::yield();
      continue;
    }
    writer->sequence = ++seq;
    for (uint64_t& w : writer->words) w = seq;
    Pool::ConstHandle frame = std::move(writer);
    for (size_t i = 0; i < WORKERS; ++i)
    {
      if ((seq + i) % 2U != 0U) continue;
      Mailbox& box = boxes[i];
      const size_t tail = box.tail.load(std::memory_order_relaxed);
      if (tail - box.head.load(std::memory_order_acquire) == DEPTH) continue;
      box.cells[tail % DEPTH] = Mail{frame, seq};
      box.tail.store(tail + 1U, std::memory_order_release);
    }
  }
  stop.store(true, std::memory_order_release);
  for (auto& w : workers) w.join();
  TEST_ASSERT(seq == ROUNDS && errs.load() == 0U && pool.EmptySize() == SLOTS);
  std::array<Pool::Handle, SLOTS> all;
  std::array<bool, SLOTS> seen{};
  for (auto& h : all)
  {
    TEST_ASSERT(pool.Acquire(h) == LibXR::ErrorCode::OK && h.Index() < SLOTS &&
                !seen[h.Index()]);
    seen[h.Index()] = true;
  }
  Pool::Handle extra;
  TEST_ASSERT(pool.Acquire(extra) == LibXR::ErrorCode::EMPTY);
}
}  // namespace

void test_object_pool()
{
  RunSharedHandleChecks<LibXR::ObjectPool<Payload>>();
  RunResidentAndExternalChecks();
  RunSameSlotReleaseChecks<8>();
  RunSameSlotReleaseChecks<32>();
  RunConcurrentReturnChecks();
  RunAcquireReleaseStress();

  // Basic RAII destructor return & move-only handle.
  LibXR::ObjectPool<Payload> pool(2);
  {
    LibXR::ObjectPool<Payload>::Handle h;
    TEST_ASSERT(pool.Acquire(h) == LibXR::ErrorCode::OK && pool.EmptySize() == 1);
    auto m = std::move(h);
    m->value = 99;
    TEST_ASSERT(!h.Valid() && m.Valid() && pool.UnsafeAt(m.Index()).value == 99);
  }
  TEST_ASSERT(pool.EmptySize() == 2);
}
