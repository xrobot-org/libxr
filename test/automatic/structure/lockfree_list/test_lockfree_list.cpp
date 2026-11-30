/**
 * @file test_lockfree_list.cpp
 * @brief 检查头插遍历、constinit 构造、Find/FindOrAdd 唯一性与早停语义。 /
 * Tests head-insertion order, constinit initialization, Find/FindOrAdd uniqueness and
 * early traversal exit.
 */

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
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
  explicit KeyNode(uint32_t k) noexcept : key(k) {}

  uint32_t key = 0;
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
  constexpr uint32_t KEYS_PER_THREAD = 8U;
  constexpr uint32_t TOTAL_KEYS = NUM_THREADS * KEYS_PER_THREAD;
  KeyNode* results[NUM_THREADS][KEYS_PER_THREAD]{};

  {
    LibXR::LockFreeList list;
    uint32_t alloc_count = 0U;

    first = list.FindOrAdd<KeyNode>([](const KeyNode& n) { return n.key == 7U; },
                                    [&]()
                                    {
                                      ++alloc_count;
                                      return new KeyNode(7U);
                                    });
    auto* second = list.FindOrAdd<KeyNode>([](const KeyNode& n) { return n.key == 7U; },
                                           [&]()
                                           {
                                             ++alloc_count;
                                             return new KeyNode(7U);
                                           });
    TEST_ASSERT(first != nullptr && second == first);
    TEST_ASSERT(alloc_count == 1U);
    TEST_ASSERT(list.Find<KeyNode>([](const KeyNode& n) { return n.key == 7U; }) ==
                first);
    TEST_ASSERT(list.Size() == 1U);

    // 多线程并发插入互异键，并在同步后校验所有键均可无锁查到。
    // Race threads on disjoint keys and verify all keys are visible via Find after join.
    LibXR::LockFreeList race_list;
    std::atomic<uint32_t> ready{0U};
    std::atomic<uint32_t> start{0U};
    std::atomic<uint32_t> created{0U};

    struct WorkerCtx
    {
      uint32_t tid;
      LibXR::LockFreeList* list;
      std::atomic<uint32_t>* ready;
      std::atomic<uint32_t>* start;
      std::atomic<uint32_t>* created;
      KeyNode** row;
    };

    WorkerCtx ctxs[NUM_THREADS]{};
    LibXR::Thread threads[NUM_THREADS];
    for (uint32_t t = 0; t < NUM_THREADS; ++t)
    {
      ctxs[t] = WorkerCtx{t, &race_list, &ready, &start, &created, results[t]};
      threads[t].Create<WorkerCtx*>(
          &ctxs[t],
          [](WorkerCtx* ctx)
          {
            ctx->ready->fetch_add(1U, std::memory_order_release);
            while (ctx->start->load(std::memory_order_acquire) == 0U)
            {
              LibXR::Thread::Yield();
            }
            for (uint32_t i = 0; i < KEYS_PER_THREAD; ++i)
            {
              const uint32_t k = ctx->tid * KEYS_PER_THREAD + i;
              ctx->row[i] = ctx->list->FindOrAdd<KeyNode>(
                  [k](const KeyNode& node) { return node.key == k; },
                  [ctx, k]()
                  {
                    ctx->created->fetch_add(1U, std::memory_order_relaxed);
                    return new KeyNode(k);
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

    TEST_ASSERT(race_list.Size() == TOTAL_KEYS);
    TEST_ASSERT(created.load(std::memory_order_relaxed) == TOTAL_KEYS);
    for (uint32_t t = 0; t < NUM_THREADS; ++t)
    {
      for (uint32_t i = 0; i < KEYS_PER_THREAD; ++i)
      {
        const uint32_t k = t * KEYS_PER_THREAD + i;
        KeyNode* node = results[t][i];
        TEST_ASSERT(node != nullptr && node->key == k);
        TEST_ASSERT(race_list.Find<KeyNode>([k](const KeyNode& n)
                                            { return n.key == k; }) == node);
      }
    }
  }

  delete first;
  for (uint32_t t = 0; t < NUM_THREADS; ++t)
  {
    for (uint32_t i = 0; i < KEYS_PER_THREAD; ++i)
    {
      delete results[t][i];
    }
  }
}

void TestDeterministicCollisionFatal()
{
  // 强制两线程同时首次创建同一未注册键并在 CAS 前屏障汇合，确认碰撞触发 REQUIRE(false)。
  // Force two threads to concurrently create the same unregistered key across a barrier
  // so losing CAS deterministically triggers REQUIRE(false) without calling delete.
  constexpr int COLLISION_FATAL_EXIT = 42;
  std::fflush(nullptr);
  pid_t child = fork();
  TEST_ASSERT(child >= 0);

  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, COLLISION_FATAL_EXIT);
    LibXR::Assert::RegisterFatalErrorCallback(cb);

    LibXR::LockFreeList collision_list;
    std::atomic<uint32_t> made_barrier{0U};
    KeyNode* winners[2]{};
    struct CollisionCtx
    {
      LibXR::LockFreeList* list;
      std::atomic<uint32_t>* barrier;
      KeyNode** out;
    };
    CollisionCtx c0{&collision_list, &made_barrier, &winners[0]};
    CollisionCtx c1{&collision_list, &made_barrier, &winners[1]};
    LibXR::Thread t0;
    LibXR::Thread t1;
    auto worker = [](CollisionCtx* ctx)
    {
      *ctx->out = ctx->list->FindOrAdd<KeyNode>(
          [](const KeyNode& n) { return n.key == 99U; },
          [ctx]()
          {
            ctx->barrier->fetch_add(1U, std::memory_order_release);
            while (ctx->barrier->load(std::memory_order_acquire) < 2U)
            {
              LibXR::Thread::Yield();
            }
            return new KeyNode(99U);
          });
    };
    t0.Create<CollisionCtx*>(&c0, worker, "lf_col0", 4096,
                             LibXR::Thread::Priority::MEDIUM);
    t1.Create<CollisionCtx*>(&c1, worker, "lf_col1", 4096,
                             LibXR::Thread::Priority::MEDIUM);
    (void)t0.Join();
    (void)t1.Join();
    _exit(0);
  }

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == COLLISION_FATAL_EXIT);
}
}  // namespace

void test_lockfree_list()
{
  TestBasicTraversalAndFind();
  TestFindOrAddIdempotentAndConcurrent();
  TestDeterministicCollisionFatal();
  std::fprintf(stderr, "lockfree_list: traversal=3, early_stop=2, find_or_add=ok\n");
}
