/**
 * @file test_cb.cpp
 * @brief 检查空回调、参数传递和递归调用。 /
 * Tests empty callbacks, argument forwarding and recursive calls.
 */

#include <array>
#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "test_assert.hpp"
#include "thread.hpp"

namespace
{
constinit LibXR::Callback<int> constinit_callback;
constinit LibXR::Thread constinit_thread;

template <bool Guarded>
struct ReentryProbe
{
  LibXR::Callback<int> cb;
  bool runtime_in_isr = false, trigger_reentry = true;
  std::array<int, 4> seen{};
  std::array<bool, 4> seen_in_isr{};
  int seen_count = 0, depth = 0, max_depth = 0;

  ReentryProbe()
      : cb(Guarded ? LibXR::Callback<int>::CreateGuarded(OnCallback, this)
                   : LibXR::Callback<int>::Create(OnCallback, this))
  {
  }
  static void OnCallback(bool in_isr, ReentryProbe* self, int value)
  {
    if (self->seen_count < 4)
    {
      self->seen[static_cast<size_t>(self->seen_count)] = value;
      self->seen_in_isr[static_cast<size_t>(self->seen_count++)] = in_isr;
    }
    if (++self->depth > self->max_depth) self->max_depth = self->depth;
    if (self->trigger_reentry && value == 1)
    {
      self->trigger_reentry = false;
      self->cb.Run(Guarded ? in_isr : self->runtime_in_isr, 2);
    }
    --self->depth;
  }
};

void TestBasicAndReentry()
{
  LibXR::Callback<int> empty_cb;
  TEST_ASSERT(empty_cb.Empty());
  empty_cb.Run(false, 1);

  for (bool isr : {true, false})
  {
    ReentryProbe<false> p;
    p.runtime_in_isr = isr;
    p.cb.Run(isr, 1);
    TEST_ASSERT(p.seen_count == 2 && p.seen[0] == 1 && p.seen[1] == 2 &&
                p.seen_in_isr[0] == isr && p.seen_in_isr[1] == isr && p.max_depth == 2);
  }
  {
    ReentryProbe<true> p;
    p.cb.Run(false, 1);
    TEST_ASSERT(p.seen_count == 2 && p.seen[0] == 1 && p.seen[1] == 2 &&
                !p.seen_in_isr[0] && !p.seen_in_isr[1] && p.max_depth == 1);
  }
  struct LambdaProbe
  {
    int val = 0;
    bool isr = false;
    LibXR::Callback<int> cb = LibXR::Callback<int>::Create(
        [](bool in_isr, LambdaProbe* s, int v)
        {
          s->val = v;
          s->isr = in_isr;
        },
        this);
  } lp;
  lp.cb.Run(true, 7);
  TEST_ASSERT(lp.val == 7 && lp.isr);

  struct MultiReentry
  {
    LibXR::Callback<int> cb = LibXR::Callback<int>::CreateGuarded(OnCb, this);
    std::vector<int> seen;
    int depth = 0, max_depth = 0;
    bool fired = false;
    static void OnCb(bool, MultiReentry* s, int v)
    {
      s->seen.push_back(v);
      if (++s->depth > s->max_depth) s->max_depth = s->depth;
      if (!s->fired && v == 1)
      {
        s->fired = true;
        s->cb.Run(false, 2);
        s->cb.Run(false, 3);
      }
      --s->depth;
    }
  } mr;
  mr.cb.Run(false, 1);
  mr.cb.Run(false, 4);
  TEST_ASSERT(mr.max_depth == 1 && mr.seen == (std::vector<int>{1, 3, 4}));

  struct ZeroArg
  {
    LibXR::Callback<> cb = LibXR::Callback<>::CreateGuarded(OnCb, this);
    int count = 0, depth = 0, max_depth = 0;
    static void OnCb(bool in_isr, ZeroArg* s)
    {
      if (++s->depth > s->max_depth) s->max_depth = s->depth;
      if (++s->count < 1000) s->cb.Run(in_isr);
      --s->depth;
    }
  } za;
  za.cb.Run(false);
  TEST_ASSERT(za.count == 1000 && za.max_depth == 1);
}

void TestGuardedCrossContextSingleChain()
{
  static constexpr uint32_t TOTAL = 20000U;
  struct ChainProbe
  {
    LibXR::Callback<uint32_t> cb;
    std::atomic<uint32_t> next_w{0U}, next_m{0U}, done{0U}, active{0U}, overlap{0U},
        count{0U};
    std::vector<uint32_t> seen;
    ChainProbe() : cb(LibXR::Callback<uint32_t>::CreateGuarded(OnCallback, this))
    {
      seen.reserve(TOTAL);
    }
    static void OnCallback(bool, ChainProbe* s, uint32_t seq)
    {
      if (s->active.fetch_add(1U, std::memory_order_acq_rel) != 0U)
        s->overlap.store(1U, std::memory_order_release);
      s->seen.push_back(seq);
      const uint32_t next = seq + 1U;
      if (next < TOTAL)
        ((next & 1U) ? s->next_w : s->next_m).store(next, std::memory_order_release);
      else
        s->done.store(1U, std::memory_order_release);
      s->count.fetch_add(1U, std::memory_order_release);
      s->active.fetch_sub(1U, std::memory_order_acq_rel);
    }
  } probe;

  auto pump = [&](std::atomic<uint32_t>& slot, uint32_t start, bool isr)
  {
    for (uint32_t exp = start; exp < TOTAL;)
      if (slot.load(std::memory_order_acquire) == exp)
      {
        probe.cb.Run(isr, exp);
        exp += 2U;
      }
      else
        std::this_thread::yield();
  };
  std::thread worker([&]() { pump(probe.next_w, 1U, true); });
  probe.cb.Run(false, 0U);
  pump(probe.next_m, 2U, false);
  worker.join();
  TEST_ASSERT(probe.done.load() == 1U && probe.count.load() == TOTAL &&
              probe.overlap.load() == 0U && probe.seen.size() == TOTAL);
  for (uint32_t i = 0U; i < TOTAL; ++i) TEST_ASSERT(probe.seen[i] == i);
}

void TestInlineCallbackHeaderAccess()
{
  struct InlineProbe : private LibXR::CallbackBlockHeader<int>
  {
    int val = 0, calls = 0;
    bool isr = false;
    InlineProbe() noexcept : LibXR::CallbackBlockHeader<int>{&Thunk} {}
    LibXR::Callback<int> AsCallback() noexcept
    {
      return LibXR::Detail::CallbackAccess::FromHeader(
          static_cast<LibXR::CallbackBlockHeader<int>&>(*this));
    }
    static void Thunk(void* raw, bool in_isr, int value) noexcept
    {
      auto* s =
          static_cast<InlineProbe*>(static_cast<LibXR::CallbackBlockHeader<int>*>(raw));
      s->isr = in_isr;
      s->val = value;
      ++s->calls;
    }
  } probe;
  LibXR::Callback<int> cb = probe.AsCallback();
  TEST_ASSERT(!cb.Empty());
  cb.Run(true, 42);
  TEST_ASSERT(probe.calls == 1 && probe.isr && probe.val == 42);
  cb.Run(false, -7);
  TEST_ASSERT(probe.calls == 2 && !probe.isr && probe.val == -7);
}
}  // namespace

void test_cb()
{
  TEST_ASSERT(constinit_callback.Empty());
  constinit_callback.Run(false, 42);
  UNUSED(constinit_thread);
  TestBasicAndReentry();
  TestGuardedCrossContextSingleChain();
  TestInlineCallbackHeaderAccess();
}
