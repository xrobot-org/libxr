/**
 * @file test_lockfree_list.cpp
 * @brief 检查头插遍历、constinit 构造、Find/FindOrAdd 唯一性与早停语义。 /
 * Tests head-insertion order, constinit initialization, Find/FindOrAdd uniqueness and
 * early traversal exit.
 */

#include <atomic>
#include <cstdint>
#include <cstdio>

#include "contract_test_common.hpp"
#include "libxr_def.hpp"
#include "lockfree_list.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
constinit LibXR::LockFreeList constinit_list{};

struct TaggedNode : public LibXR::LockFreeList::BaseNode
{
  TaggedNode(uint32_t t, uint32_t p) noexcept : tag(t), payload(p) {}
  uint32_t tag = 0, payload = 0;
};

struct KeyNode : public LibXR::LockFreeList::BaseNode
{
  explicit KeyNode(uint32_t k) noexcept : key(k) {}
  uint32_t key = 0;
};

void TestBasicTraversalAndFind()
{
  static_assert(noexcept(LibXR::LockFreeList{}) &&
                sizeof(LibXR::LockFreeList::BaseNode) == sizeof(void*));
  TEST_ASSERT(constinit_list.Size() == 0);

  LibXR::LockFreeList::Node<int> n1(10), n2(20), n3(30);
  LibXR::LockFreeList list;
  list.Add(n1);
  list.Add(n2);
  list.Add(n3);
  TEST_ASSERT(list.Size() == 3);

  const int expected[] = {30, 20, 10};
  uint32_t idx = 0;
  TEST_ASSERT(list.Foreach<int>(
                  [&](int& v)
                  {
                    TEST_ASSERT(idx < 3 && v == expected[idx++]);
                    return LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::OK &&
              idx == 3);

  idx = 0;
  TEST_ASSERT(list.Foreach<int>(
                  [&](int& v)
                  {
                    ++idx;
                    return v == 20 ? LibXR::ErrorCode::BUSY : LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::BUSY &&
              idx == 2);

  TaggedNode t1(1U, 100U), t2(2U, 200U);
  LibXR::LockFreeList tlist;
  tlist.Add(t1);
  tlist.Add(t2);
  uint32_t seen = 0U;
  TEST_ASSERT(tlist.ForeachNode(
                  [&](LibXR::LockFreeList::BaseNode& base)
                  {
                    ++seen;
                    return static_cast<TaggedNode&>(base).tag == 2U
                               ? LibXR::ErrorCode::EMPTY
                               : LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::EMPTY &&
              seen == 1U);
  TEST_ASSERT(tlist.Find<TaggedNode>([](const TaggedNode& n) { return n.tag == 1U; }) ==
                  &t1 &&
              tlist.Find<TaggedNode>([](const TaggedNode& n) { return n.tag == 99U; }) ==
                  nullptr);
}

void TestFindOrAddIdempotentAndConcurrent()
{
  constexpr uint32_t NUM_THREADS = 4U, KEYS_PER_THREAD = 8U,
                     TOTAL_KEYS = NUM_THREADS * KEYS_PER_THREAD;
  KeyNode* results[NUM_THREADS][KEYS_PER_THREAD]{};
  KeyNode* first = nullptr;
  {
    LibXR::LockFreeList list;
    uint32_t alloc_count = 0U;
    auto pred = [](const KeyNode& n) { return n.key == 7U; };
    auto make = [&]()
    {
      ++alloc_count;
      return new KeyNode(7U);
    };
    first = list.FindOrAdd<KeyNode>(pred, make);
    TEST_ASSERT(first != nullptr && list.FindOrAdd<KeyNode>(pred, make) == first &&
                alloc_count == 1U && list.Find<KeyNode>(pred) == first &&
                list.Size() == 1U);

    LibXR::LockFreeList race;
    std::atomic<uint32_t> ready{0U}, start{0U}, created{0U};
    struct Ctx
    {
      uint32_t tid;
      LibXR::LockFreeList* list;
      std::atomic<uint32_t>*ready, *start, *created;
      KeyNode** row;
    } ctxs[NUM_THREADS]{};
    LibXR::Thread threads[NUM_THREADS];
    for (uint32_t t = 0; t < NUM_THREADS; ++t)
    {
      ctxs[t] = Ctx{t, &race, &ready, &start, &created, results[t]};
      threads[t].Create<Ctx*>(
          &ctxs[t],
          [](Ctx* c)
          {
            c->ready->fetch_add(1U, std::memory_order_release);
            while (c->start->load(std::memory_order_acquire) == 0U)
              LibXR::Thread::Yield();
            for (uint32_t i = 0; i < KEYS_PER_THREAD; ++i)
            {
              const uint32_t k = c->tid * KEYS_PER_THREAD + i;
              c->row[i] = c->list->FindOrAdd<KeyNode>(
                  [k](const KeyNode& n) { return n.key == k; },
                  [c, k]()
                  {
                    c->created->fetch_add(1U, std::memory_order_relaxed);
                    return new KeyNode(k);
                  });
            }
          },
          "lf_race", 4096, LibXR::Thread::Priority::MEDIUM);
    }
    while (ready.load(std::memory_order_acquire) != NUM_THREADS) LibXR::Thread::Yield();
    start.store(1U, std::memory_order_release);
    for (auto& th : threads) TEST_ASSERT(th.Join() == LibXR::ErrorCode::OK);
    TEST_ASSERT(race.Size() == TOTAL_KEYS && created.load() == TOTAL_KEYS);
    for (uint32_t t = 0; t < NUM_THREADS; ++t)
      for (uint32_t i = 0; i < KEYS_PER_THREAD; ++i)
      {
        const uint32_t k = t * KEYS_PER_THREAD + i;
        TEST_ASSERT(results[t][i] != nullptr && results[t][i]->key == k &&
                    race.Find<KeyNode>([k](const KeyNode& n) { return n.key == k; }) ==
                        results[t][i]);
      }
  }
  delete first;
  for (auto& row : results)
    for (auto* p : row) delete p;
}
}  // namespace

void test_lockfree_list()
{
  TestBasicTraversalAndFind();
  TestFindOrAddIdempotentAndConcurrent();
  std::fprintf(stderr, "lockfree_list: traversal=3, early_stop=2, find_or_add=ok\n");
}

void test_lockfree_list_contract()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  LibXRTest::ExpectRequireFailure(
      []
      {
        LibXR::LockFreeList list;
        std::atomic<uint32_t> barrier{0U};
        KeyNode* winners[2]{};
        struct Ctx
        {
          LibXR::LockFreeList* list;
          std::atomic<uint32_t>* barrier;
          KeyNode** out;
        } c0{&list, &barrier, &winners[0]}, c1{&list, &barrier, &winners[1]};
        LibXR::Thread t0, t1;
        auto worker = [](Ctx* c)
        {
          *c->out = c->list->FindOrAdd<KeyNode>(
              [](const KeyNode& n) { return n.key == 99U; },
              [c]()
              {
                c->barrier->fetch_add(1U, std::memory_order_release);
                while (c->barrier->load(std::memory_order_acquire) != 2U)
                  LibXR::Thread::Yield();
                return new KeyNode(99U);
              });
        };
        t0.Create<Ctx*>(&c0, worker, "lf_col0", 4096, LibXR::Thread::Priority::MEDIUM);
        t1.Create<Ctx*>(&c1, worker, "lf_col1", 4096, LibXR::Thread::Priority::MEDIUM);
        (void)t0.Join();
        (void)t1.Join();
      });
#endif
}
