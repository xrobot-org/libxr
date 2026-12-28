/**
 * @file test_cb.cpp
 * @brief 检查空回调、参数传递和递归调用。 /
 * Tests empty callbacks, argument forwarding and recursive calls.
 *
 * 分别检查直接回调和 Guarded 回调的调用顺序、递归深度及 ISR 标记。
 * Checks call order, nesting depth and ISR flags for direct and guarded callbacks.
 */

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include "libxr.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
constinit LibXR::Callback<int> constinit_callback;
constinit LibXR::Thread constinit_thread;

struct DirectCallbackProbe
{
  LibXR::Callback<int> cb;
  bool runtime_in_isr = true;
  bool trigger_reentry = true;
  std::array<int, 4> seen = {};
  std::array<bool, 4> seen_in_isr = {};
  int seen_count = 0;
  int depth = 0;
  int max_depth = 0;

  DirectCallbackProbe() : cb(LibXR::Callback<int>::Create(OnCallback, this)) {}

  static void OnCallback(bool in_isr, DirectCallbackProbe* self, int value)
  {
    if (self->seen_count < static_cast<int>(self->seen.size()))
    {
      self->seen[static_cast<size_t>(self->seen_count++)] = value;
      self->seen_in_isr[static_cast<size_t>(self->seen_count - 1)] = in_isr;
    }

    self->depth++;
    if (self->depth > self->max_depth)
    {
      self->max_depth = self->depth;
    }

    if (self->trigger_reentry && value == 1)
    {
      self->trigger_reentry = false;
      self->cb.Run(self->runtime_in_isr, 2);
    }

    self->depth--;
  }
};

struct GuardedCreationProbe
{
  LibXR::Callback<int> cb;
  bool trigger_reentry = true;
  std::array<int, 4> seen = {};
  std::array<bool, 4> seen_in_isr = {};
  int seen_count = 0;
  int depth = 0;
  int max_depth = 0;

  GuardedCreationProbe() : cb(LibXR::Callback<int>::CreateGuarded(OnCallback, this)) {}

  static void OnCallback(bool in_isr, GuardedCreationProbe* self, int value)
  {
    if (self->seen_count < static_cast<int>(self->seen.size()))
    {
      self->seen[static_cast<size_t>(self->seen_count++)] = value;
      self->seen_in_isr[static_cast<size_t>(self->seen_count - 1)] = in_isr;
    }

    self->depth++;
    if (self->depth > self->max_depth)
    {
      self->max_depth = self->depth;
    }

    if (self->trigger_reentry && value == 1)
    {
      self->trigger_reentry = false;
      self->cb.Run(in_isr, 2);
    }

    self->depth--;
  }
};

struct LambdaCreationProbe
{
  LibXR::Callback<int> cb;
  int seen_value = 0;
  bool seen_in_isr = false;

  LambdaCreationProbe()
      : cb(LibXR::Callback<int>::Create(
            [](bool in_isr, LambdaCreationProbe* self, int value)
            {
              self->seen_value = value;
              self->seen_in_isr = in_isr;
            },
            this))
  {
  }
};

void TestEmptyAndDirectCallbacks()
{
  // 空回调不执行；直接递归调用的最大深度为二，并检查两次回调收到的 ISR 标记。
  // An empty callback does nothing; direct recursion reaches depth two. Check both
  // callback ISR flags.
  {
    LibXR::Callback<int> empty_cb;
    TEST_ASSERT(empty_cb.Empty());
    empty_cb.Run(false, 1);
  }

  {
    DirectCallbackProbe probe;
    probe.runtime_in_isr = true;
    probe.cb.Run(true, 1);
    TEST_ASSERT(probe.seen_count == 2);
    TEST_ASSERT(probe.seen[0] == 1);
    TEST_ASSERT(probe.seen[1] == 2);
    TEST_ASSERT(probe.seen_in_isr[0] == true);
    TEST_ASSERT(probe.seen_in_isr[1] == true);
    TEST_ASSERT(probe.max_depth == 2);
  }

  {
    DirectCallbackProbe probe;
    probe.runtime_in_isr = false;
    probe.cb.Run(false, 1);
    TEST_ASSERT(probe.seen_count == 2);
    TEST_ASSERT(probe.seen[0] == 1);
    TEST_ASSERT(probe.seen[1] == 2);
    TEST_ASSERT(probe.seen_in_isr[0] == false);
    TEST_ASSERT(probe.seen_in_isr[1] == false);
    TEST_ASSERT(probe.max_depth == 2);
  }
}

void TestGuardedAndLambdaCallbacks()
{
  // Guarded 回调把递归请求留到当前回调返回后处理，最大深度保持为一；再检查 lambda
  // 的参数传递。
  // Guarded callbacks defer recursive requests until return, keeping depth at one; also
  // check lambda arguments.
  {
    GuardedCreationProbe probe;
    probe.cb.Run(false, 1);
    TEST_ASSERT(probe.seen_count == 2);
    TEST_ASSERT(probe.seen[0] == 1);
    TEST_ASSERT(probe.seen[1] == 2);
    TEST_ASSERT(probe.seen_in_isr[0] == false);
    TEST_ASSERT(probe.seen_in_isr[1] == false);
    TEST_ASSERT(probe.max_depth == 1);
  }

  {
    LambdaCreationProbe probe;
    probe.cb.Run(true, 7);
    TEST_ASSERT(probe.seen_value == 7);
    TEST_ASSERT(probe.seen_in_isr == true);
  }
}

void TestGuardedMultiReentryAndZeroArg()
{
  // 同栈连续重入 2、3 只保留最新参数 3，退出后再独立触发 4：应交付 1, 3, 4 且最大深度 1。
  // Same-stack reentries 2 and 3 coalesce to latest value 3, then 4 after return:
  // delivers 1, 3, 4 with max depth 1.
  struct MultiReentryProbe
  {
    LibXR::Callback<int> cb;
    std::vector<int> seen;
    int depth = 0;
    int max_depth = 0;
    bool fired_reentry = false;

    MultiReentryProbe() : cb(LibXR::Callback<int>::CreateGuarded(OnCallback, this)) {}

    static void OnCallback(bool, MultiReentryProbe* self, int value)
    {
      self->seen.push_back(value);
      ++self->depth;
      if (self->depth > self->max_depth)
      {
        self->max_depth = self->depth;
      }
      if (!self->fired_reentry && value == 1)
      {
        self->fired_reentry = true;
        self->cb.Run(false, 2);
        self->cb.Run(false, 3);
      }
      --self->depth;
    }
  } multi;

  multi.cb.Run(false, 1);
  multi.cb.Run(false, 4);
  TEST_ASSERT(multi.max_depth == 1);
  TEST_ASSERT(multi.seen == (std::vector<int>{1, 3, 4}));

  // 无参数 Guarded 回调递归压平 / Zero-arg guarded callback recursion flattening.
  struct ZeroArgProbe
  {
    LibXR::Callback<> cb;
    int count = 0;
    int depth = 0;
    int max_depth = 0;

    ZeroArgProbe() : cb(LibXR::Callback<>::CreateGuarded(OnCallback, this)) {}

    static void OnCallback(bool in_isr, ZeroArgProbe* self)
    {
      ++self->depth;
      if (self->depth > self->max_depth)
      {
        self->max_depth = self->depth;
      }
      if (++self->count < 1000)
      {
        self->cb.Run(in_isr);
      }
      --self->depth;
    }
  } zero;

  zero.cb.Run(false);
  TEST_ASSERT(zero.count == 1000);
  TEST_ASSERT(zero.max_depth == 1);
}

void TestGuardedCrossContextSingleChain()
{
  // 严格单链跨线程交接：每次回调仅发布一笔后继给另一线程，允许对方在本轮退出前重入。
  // Strict single-chain cross-thread handoff: each invocation arms exactly one
  // successor on the peer thread, allowing overlap with the exiting invocation.
  static constexpr uint32_t TOTAL = 20000U;
  struct ChainProbe
  {
    LibXR::Callback<uint32_t> cb;
    std::atomic<uint32_t> next_for_worker{0U};
    std::atomic<uint32_t> next_for_main{0U};
    std::atomic<uint32_t> done{0U};
    std::atomic<uint32_t> active{0U};
    std::atomic<uint32_t> overlap{0U};
    std::atomic<uint32_t> count{0U};
    std::vector<uint32_t> seen;

    ChainProbe() : cb(LibXR::Callback<uint32_t>::CreateGuarded(OnCallback, this))
    {
      seen.reserve(TOTAL);
    }

    static void OnCallback(bool, ChainProbe* self, uint32_t seq)
    {
      if (self->active.fetch_add(1U, std::memory_order_acq_rel) != 0U)
      {
        self->overlap.store(1U, std::memory_order_release);
      }
      self->seen.push_back(seq);
      const uint32_t next = seq + 1U;
      if (next < TOTAL)
      {
        if ((next & 1U) != 0U)
        {
          self->next_for_worker.store(next, std::memory_order_release);
        }
        else
        {
          self->next_for_main.store(next, std::memory_order_release);
        }
      }
      else
      {
        self->done.store(1U, std::memory_order_release);
      }
      self->count.fetch_add(1U, std::memory_order_release);
      self->active.fetch_sub(1U, std::memory_order_acq_rel);
    }
  } probe;

  std::thread worker(
      [&]()
      {
        uint32_t expected = 1U;
        while (expected < TOTAL)
        {
          if (probe.next_for_worker.load(std::memory_order_acquire) == expected)
          {
            probe.cb.Run(true, expected);
            expected += 2U;
          }
          else
          {
            std::this_thread::yield();
          }
        }
      });

  probe.cb.Run(false, 0U);
  uint32_t expected = 2U;
  while (expected < TOTAL)
  {
    if (probe.next_for_main.load(std::memory_order_acquire) == expected)
    {
      probe.cb.Run(false, expected);
      expected += 2U;
    }
    else
    {
      std::this_thread::yield();
    }
  }

  worker.join();
  TEST_ASSERT(probe.done.load(std::memory_order_acquire) == 1U);
  TEST_ASSERT(probe.count.load(std::memory_order_acquire) == TOTAL);
  TEST_ASSERT(probe.overlap.load(std::memory_order_acquire) == 0U);
  TEST_ASSERT(probe.seen.size() == TOTAL);
  for (uint32_t i = 0U; i < TOTAL; ++i)
  {
    TEST_ASSERT(probe.seen[i] == i);
  }
}

void TestInlineCallbackHeaderAccess()
{
  struct InlineHeaderProbe : private LibXR::CallbackBlockHeader<int>
  {
    int seen_value = 0;
    bool seen_in_isr = false;
    int calls = 0;

    InlineHeaderProbe() noexcept : LibXR::CallbackBlockHeader<int>{&Thunk} {}

    LibXR::Callback<int> AsCallback() noexcept
    {
      return LibXR::Detail::CallbackAccess::FromHeader(
          static_cast<LibXR::CallbackBlockHeader<int>&>(*this));
    }

    static void Thunk(void* raw_block, bool in_isr, int value) noexcept
    {
      auto* self = static_cast<InlineHeaderProbe*>(
          static_cast<LibXR::CallbackBlockHeader<int>*>(raw_block));
      self->seen_in_isr = in_isr;
      self->seen_value = value;
      ++self->calls;
    }
  };

  InlineHeaderProbe probe;
  LibXR::Callback<int> cb = probe.AsCallback();
  TEST_ASSERT(!cb.Empty());
  cb.Run(true, 42);
  TEST_ASSERT(probe.calls == 1);
  TEST_ASSERT(probe.seen_in_isr == true);
  TEST_ASSERT(probe.seen_value == 42);
  cb.Run(false, -7);
  TEST_ASSERT(probe.calls == 2);
  TEST_ASSERT(probe.seen_in_isr == false);
  TEST_ASSERT(probe.seen_value == -7);
}

}  // namespace

void test_cb()
{
  TEST_ASSERT(constinit_callback.Empty());
  constinit_callback.Run(false, 42);
  UNUSED(constinit_thread);
  TestEmptyAndDirectCallbacks();
  TestGuardedAndLambdaCallbacks();
  TestGuardedMultiReentryAndZeroArg();
  TestGuardedCrossContextSingleChain();
  TestInlineCallbackHeaderAccess();
}
