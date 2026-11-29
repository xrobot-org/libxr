/**
 * @file test_lockfree_list.cpp
 * @brief 检查头插遍历、constinit 构造、Find/FindOrAdd 唯一性与早停语义。 /
 * Tests head-insertion order, constinit initialization, Find/FindOrAdd uniqueness and
 * early traversal exit.
 */

#include <atomic>
#include <cstdint>
#include <vector>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
constinit LibXR::LockFreeList g_constinit_list{};

struct TaggedNode : public LibXR::LockFreeList::BaseNode
{
  TaggedNode(uint32_t tag_value, uint32_t payload_value) noexcept
      : tag(tag_value), payload(payload_value)
  {
  }

  uint32_t tag = 0;
  uint32_t payload = 0;
};

struct KeyNode : public LibXR::LockFreeList::BaseNode
{
  explicit KeyNode(uint32_t k, std::atomic<uint32_t>* owned_counter = nullptr) noexcept
      : key(k), owned_resource(owned_counter)
  {
  }

  uint32_t key = 0;
  std::atomic<uint32_t>* owned_resource = nullptr;
};

void TestBasicTraversalAndFind()
{
  static_assert(noexcept(LibXR::LockFreeList{}));
  static_assert(sizeof(LibXR::LockFreeList::BaseNode) == sizeof(void*));
  TEST_ASSERT(g_constinit_list.Size() == 0);

  LibXR::LockFreeList::Node<int> node1(10);
  LibXR::LockFreeList::Node<int> node2(20);
  LibXR::LockFreeList::Node<int> node3(30);
  LibXR::LockFreeList list;

  list.Add(node1);
  list.Add(node2);
  list.Add(node3);
  TEST_ASSERT(list.Size() == 3);

  // Add 从头部插入，因此遍历顺序与插入顺序相反。
  // Add inserts at the head, so traversal reverses insertion order.
  const int expected[] = {30, 20, 10};
  uint32_t index = 0;
  TEST_ASSERT(list.Foreach<int>(
                  [&](int& value)
                  {
                    TEST_ASSERT(index < 3);
                    TEST_ASSERT(value == expected[index]);
                    ++index;
                    return LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::OK);
  TEST_ASSERT(index == 3);

  index = 0;
  const auto stop_result = list.Foreach<int>(
      [&](int& value)
      {
        ++index;
        return value == 20 ? LibXR::ErrorCode::BUSY : LibXR::ErrorCode::OK;
      });
  TEST_ASSERT(stop_result == LibXR::ErrorCode::BUSY);
  TEST_ASSERT(index == 2);

  // 异构侵入节点经 ForeachNode 分发与提前终止。
  // Heterogeneous intrusive nodes dispatched through ForeachNode with early exit.
  TaggedNode tag1(1U, 100U);
  TaggedNode tag2(2U, 200U);
  LibXR::LockFreeList tag_list;
  tag_list.Add(tag1);
  tag_list.Add(tag2);
  uint32_t seen = 0U;
  TEST_ASSERT(tag_list.ForeachNode(
                  [&](LibXR::LockFreeList::BaseNode& base)
                  {
                    ++seen;
                    auto& typed = static_cast<TaggedNode&>(base);
                    return typed.tag == 2U ? LibXR::ErrorCode::EMPTY
                                           : LibXR::ErrorCode::OK;
                  }) == LibXR::ErrorCode::EMPTY);
  TEST_ASSERT(seen == 1U);
  TEST_ASSERT(tag_list.Find<TaggedNode>([](const TaggedNode& n)
                                        { return n.tag == 1U; }) == &tag1);
  TEST_ASSERT(tag_list.Find<TaggedNode>([](const TaggedNode& n)
                                        { return n.tag == 99U; }) == nullptr);
}

void TestFindOrAddIdempotentAndConcurrent()
{
  KeyNode* first = nullptr;
  constexpr uint32_t NUM_THREADS = 4U;
  constexpr uint32_t NUM_KEYS = 16U;
  KeyNode* results[NUM_THREADS][NUM_KEYS]{};

  {
    LibXR::LockFreeList list;
    uint32_t alloc_count = 0U;
    uint32_t delete_count = 0U;

    first = list.FindOrAdd<KeyNode>([](const KeyNode& n) { return n.key == 7U; },
                                    [&]()
                                    {
                                      ++alloc_count;
                                      return new KeyNode(7U);
                                    },
                                    [&](KeyNode* loser)
                                    {
                                      ++delete_count;
                                      delete loser;
                                    });
    auto* second = list.FindOrAdd<KeyNode>([](const KeyNode& n) { return n.key == 7U; },
                                           [&]()
                                           {
                                             ++alloc_count;
                                             return new KeyNode(7U);
                                           },
                                           [&](KeyNode* loser)
                                           {
                                             ++delete_count;
                                             delete loser;
                                           });
    TEST_ASSERT(first != nullptr && second == first);
    TEST_ASSERT(alloc_count == 1U && delete_count == 0U);
    TEST_ASSERT(list.Find<KeyNode>([](const KeyNode& n) { return n.key == 7U; }) ==
                first);
    TEST_ASSERT(list.Size() == 1U);

    // 并发竞争相同与不同键值，确认每键唯一胜出者及失败候选与附属资源完整销毁。
    // Race threads on identical and distinct keys, checking unique winners and full
    // cleanup of losing candidates plus owned resources.
    LibXR::LockFreeList race_list;
    std::atomic<uint32_t> ready{0U};
    std::atomic<uint32_t> start{0U};
    std::atomic<uint32_t> created{0U};
    std::atomic<uint32_t> destroyed{0U};

    struct WorkerCtx
    {
      uint32_t tid;
      LibXR::LockFreeList* list;
      std::atomic<uint32_t>* ready;
      std::atomic<uint32_t>* start;
      std::atomic<uint32_t>* created;
      std::atomic<uint32_t>* destroyed;
      KeyNode** row;
    };

    WorkerCtx ctxs[NUM_THREADS]{};
    LibXR::Thread threads[NUM_THREADS];
    for (uint32_t t = 0; t < NUM_THREADS; ++t)
    {
      ctxs[t] =
          WorkerCtx{t, &race_list, &ready, &start, &created, &destroyed, results[t]};
      threads[t].Create<WorkerCtx*>(
          &ctxs[t],
          [](WorkerCtx* ctx)
          {
            ctx->ready->fetch_add(1U, std::memory_order_release);
            while (ctx->start->load(std::memory_order_acquire) == 0U)
            {
              LibXR::Thread::Yield();
            }
            for (uint32_t i = 0; i < NUM_KEYS; ++i)
            {
              const uint32_t k = (i + ctx->tid) % NUM_KEYS;
              ctx->row[k] = ctx->list->FindOrAdd<KeyNode>(
                  [k](const KeyNode& node) { return node.key == k; },
                  [ctx, k]()
                  {
                    ctx->created->fetch_add(1U, std::memory_order_relaxed);
                    return new KeyNode(k, ctx->destroyed);
                  },
                  [](KeyNode* loser)
                  {
                    loser->owned_resource->fetch_add(1U, std::memory_order_relaxed);
                    delete loser;
                  });
            }
          },
          "lf_race", 4096, LibXR::Thread::Priority::MEDIUM);
    }

    while (ready.load(std::memory_order_acquire) != NUM_THREADS)
    {
      LibXR::Thread::Yield();
    }
    start.store(1U, std::memory_order_release);
    for (auto& th : threads)
    {
      TEST_ASSERT(th.Join() == LibXR::ErrorCode::OK);
    }

    TEST_ASSERT(race_list.Size() == NUM_KEYS);
    TEST_ASSERT(created.load(std::memory_order_relaxed) ==
                NUM_KEYS + destroyed.load(std::memory_order_relaxed));
    for (uint32_t k = 0; k < NUM_KEYS; ++k)
    {
      KeyNode* winner = results[0][k];
      TEST_ASSERT(winner != nullptr && winner->key == k);
      for (uint32_t t = 1; t < NUM_THREADS; ++t)
      {
        TEST_ASSERT(results[t][k] == winner);
      }
      TEST_ASSERT(race_list.Find<KeyNode>([k](const KeyNode& n) { return n.key == k; }) ==
                  winner);
    }
  }

  delete first;
  for (uint32_t k = 0; k < NUM_KEYS; ++k)
  {
    delete results[0][k];
  }
}

void TestDeterministicCollisionAndExceptionCleanup()
{
  // 强制两线程在构造同键候选后于屏障汇合再竞争 CAS，确保真正进入失败清理路径。
  // Force both threads to allocate candidates for the same key before racing CAS so
  // losing-candidate cleanup deterministically executes at least once.
  KeyNode* winners[2]{};
  std::atomic<uint32_t> made_barrier{0U};
  std::atomic<uint32_t> created{0U};
  std::atomic<uint32_t> destroyed{0U};
  {
    LibXR::LockFreeList collision_list;
    struct CollisionCtx
    {
      LibXR::LockFreeList* list;
      std::atomic<uint32_t>* barrier;
      std::atomic<uint32_t>* created;
      std::atomic<uint32_t>* destroyed;
      KeyNode** out;
    };
    CollisionCtx c0{&collision_list, &made_barrier, &created, &destroyed, &winners[0]};
    CollisionCtx c1{&collision_list, &made_barrier, &created, &destroyed, &winners[1]};
    LibXR::Thread t0;
    LibXR::Thread t1;
    auto worker = [](CollisionCtx* ctx)
    {
      *ctx->out = ctx->list->FindOrAdd<KeyNode>(
          [](const KeyNode& n) { return n.key == 99U; },
          [ctx]()
          {
            ctx->created->fetch_add(1U, std::memory_order_relaxed);
            ctx->barrier->fetch_add(1U, std::memory_order_release);
            while (ctx->barrier->load(std::memory_order_acquire) < 2U)
            {
              LibXR::Thread::Yield();
            }
            return new KeyNode(99U, ctx->destroyed);
          },
          [](KeyNode* loser)
          {
            loser->owned_resource->fetch_add(1U, std::memory_order_relaxed);
            delete loser;
          });
    };
    t0.Create<CollisionCtx*>(&c0, worker, "lf_col0", 4096,
                             LibXR::Thread::Priority::MEDIUM);
    t1.Create<CollisionCtx*>(&c1, worker, "lf_col1", 4096,
                             LibXR::Thread::Priority::MEDIUM);
    TEST_ASSERT(t0.Join() == LibXR::ErrorCode::OK);
    TEST_ASSERT(t1.Join() == LibXR::ErrorCode::OK);
    TEST_ASSERT(collision_list.Size() == 1U);
    TEST_ASSERT(winners[0] != nullptr && winners[0] == winners[1]);
    TEST_ASSERT(created.load(std::memory_order_relaxed) == 2U);
    TEST_ASSERT(destroyed.load(std::memory_order_relaxed) == 1U);
  }
  delete winners[0];

#if defined(__cpp_exceptions)
  // 若 CAS 失败后的前缀扫描阶段谓词抛异常，必须同步清理已构造的候选及附属资源。
  // If predicate throws during post-CAS-failure prefix scan, the allocated candidate and
  // its owned resource must still be reclaimed cleanly.
  std::atomic<uint32_t> exc_destroyed{0U};
  bool caught = false;
  {
    KeyNode blocker(123U);
    LibXR::LockFreeList exc_list;
    try
    {
      (void)exc_list.FindOrAdd<KeyNode>(
          [](const KeyNode& n)
          {
            if (n.key == 123U)
            {
              throw 99;
            }
            return n.key == 77U;
          },
          [&]()
          {
            auto* cand = new KeyNode(77U, &exc_destroyed);
            exc_list.Add(blocker);
            return cand;
          },
          [](KeyNode* loser)
          {
            loser->owned_resource->fetch_add(1U, std::memory_order_relaxed);
            delete loser;
          });
    }
    catch (int code)
    {
      caught = (code == 99);
    }
    TEST_ASSERT(caught);
    TEST_ASSERT(exc_destroyed.load(std::memory_order_relaxed) == 1U);
  }
#endif
}
}  // namespace

void test_lockfree_list()
{
  TestBasicTraversalAndFind();
  TestFindOrAddIdempotentAndConcurrent();
  TestDeterministicCollisionAndExceptionCleanup();
  std::fprintf(stderr, "lockfree_list: traversal=3, early_stop=2, find_or_add=ok\n");
}
