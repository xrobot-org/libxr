/**
 * @file test_event.cpp
 * @brief Event 分发与绑定测试 / Event dispatch and binding tests.
 *
 * 检查事件编号匹配、绑定转发，以及普通调用和回调调用传递的 ISR 标记。
 * Check event ID matching, bound-event forwarding and ISR flags from direct and callback
 * calls.
 */

#include <atomic>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
constinit LibXR::Event g_constinit_event{};
}

void test_event()
{
  static_assert(noexcept(LibXR::Event{}));
  static_assert(sizeof(LibXR::Event) == sizeof(void*));
  g_constinit_event.Active(0xDEADU);

  static int event_arg = 0;
  static bool last_in_isr = false;
  static int high_event_arg = 0;

  auto event_cb = LibXR::Event::Callback::Create(
      [](bool in_isr, int* arg, uint32_t event)
      {
        last_in_isr = in_isr;
        *arg = *arg + 1;
        TEST_ASSERT(event == 0x1234);
      },
      &event_arg);

  auto high_event_cb = LibXR::Event::Callback::Create(
      [](bool in_isr, int* arg, uint32_t event)
      {
        last_in_isr = in_isr;
        *arg = *arg + 1;
        TEST_ASSERT(event == 0xF0001234);
      },
      &high_event_arg);

  LibXR::Event event, event_bind;

  // Direct activation must report non-ISR context.
  event.Register(0x1234, event_cb);
  event.Active(0x1234);
  TEST_ASSERT(event_arg == 1);
  TEST_ASSERT(last_in_isr == false);

  for (int i = 0; i <= 0x1234; i++)
  {
    event.Active(i);
  }
  TEST_ASSERT(event_arg == 2);
  TEST_ASSERT(last_in_isr == false);

  // Callback-safe activation must preserve the explicit in_isr flag.
  event.ActiveFromCallback(event.GetList(0x1234), 0x1234, false);
  TEST_ASSERT(event_arg == 3);
  TEST_ASSERT(last_in_isr == false);

  event.ActiveFromCallback(event.GetList(0x1234), 0x1234, true);
  TEST_ASSERT(event_arg == 4);
  TEST_ASSERT(last_in_isr == true);

  // Default callback-safe behavior remains ISR=true for legacy callers.
  event.ActiveFromCallback(event.GetList(0x1234), 0x1234);
  TEST_ASSERT(event_arg == 5);
  TEST_ASSERT(last_in_isr == true);

  // Bound events must keep the source callback context unchanged.
  event.Bind(event_bind, 0x4321, 0x1234);
  event_bind.Active(0x4321);
  TEST_ASSERT(event_arg == 6);
  TEST_ASSERT(last_in_isr == false);

  event_bind.ActiveFromCallback(event_bind.GetList(0x4321), 0x4321, false);
  TEST_ASSERT(event_arg == 7);
  TEST_ASSERT(last_in_isr == false);

  event_bind.ActiveFromCallback(event_bind.GetList(0x4321), 0x4321, true);
  TEST_ASSERT(event_arg == 8);
  TEST_ASSERT(last_in_isr == true);

  // High-value event IDs must still compare and dispatch correctly.
  event.Register(0xF0001234, high_event_cb);
  event.Active(0xF0001234);
  TEST_ASSERT(high_event_arg == 1);
  TEST_ASSERT(last_in_isr == false);

  // 1) 多线程并发首次注册互异事件 ID，均可独立触发各自回调。
  // 1) Concurrent first-time registration on distinct event IDs activates independently.
  LibXR::Event race_event;
  constexpr uint32_t THREADS = 4U;
  std::atomic<uint32_t> ready_distinct{0U};
  std::atomic<uint32_t> start_distinct{0U};
  std::atomic<uint32_t> distinct_hits[THREADS]{};

  struct DistinctCtx
  {
    uint32_t idx;
    LibXR::Event* ev;
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    std::atomic<uint32_t>* hit;
  };

  DistinctCtx distinct_ctxs[THREADS]{};
  LibXR::Thread distinct_workers[THREADS];
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    distinct_ctxs[i] =
        DistinctCtx{i, &race_event, &ready_distinct, &start_distinct, &distinct_hits[i]};
    distinct_workers[i].Create<DistinctCtx*>(
        &distinct_ctxs[i],
        [](DistinctCtx* c)
        {
          const uint32_t expected_id = 0x70U + c->idx;
          auto cb = LibXR::Event::Callback::Create(
              [](bool, DistinctCtx* inner, uint32_t ev_id)
              {
                TEST_ASSERT(ev_id == 0x70U + inner->idx);
                inner->hit->fetch_add(1U, std::memory_order_relaxed);
              },
              c);
          c->ready->fetch_add(1U, std::memory_order_release);
          while (c->start->load(std::memory_order_acquire) == 0U)
          {
            LibXR::Thread::Yield();
          }
          c->ev->Register(expected_id, cb);
        },
        "ev_dist", 4096, LibXR::Thread::Priority::MEDIUM);
  }

  while (ready_distinct.load(std::memory_order_acquire) != THREADS)
  {
    LibXR::Thread::Yield();
  }
  start_distinct.store(1U, std::memory_order_release);
  for (auto& w : distinct_workers)
  {
    TEST_ASSERT(w.Join() == LibXR::ErrorCode::OK);
  }
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    race_event.Active(0x70U + i);
    TEST_ASSERT(distinct_hits[i].load(std::memory_order_relaxed) == 1U);
  }

  // 2) 主线程预创建事件 ID 后，多线程并发调用 GetList 与 Register 共享同一回调链表。
  // 2) Pre-create event ID, then share one stable callback list across concurrent
  // workers.
  LibXR::Event::CallbackList shared_list = race_event.GetList(0x77U);
  TEST_ASSERT(shared_list != nullptr);

  std::atomic<uint32_t> ready{0U};
  std::atomic<uint32_t> start{0U};
  std::atomic<uint32_t> hits{0U};
  LibXR::Event::CallbackList lists[THREADS]{};

  struct Ctx
  {
    LibXR::Event* ev;
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    std::atomic<uint32_t>* hits;
    LibXR::Event::CallbackList* out_list;
  };

  Ctx ctxs[THREADS]{};
  LibXR::Thread workers[THREADS];
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    ctxs[i] = Ctx{&race_event, &ready, &start, &hits, &lists[i]};
    workers[i].Create<Ctx*>(
        &ctxs[i],
        [](Ctx* c)
        {
          auto cb = LibXR::Event::Callback::Create(
              [](bool, std::atomic<uint32_t>* cnt, uint32_t ev_id)
              {
                TEST_ASSERT(ev_id == 0x77U);
                cnt->fetch_add(1U, std::memory_order_relaxed);
              },
              c->hits);
          c->ready->fetch_add(1U, std::memory_order_release);
          while (c->start->load(std::memory_order_acquire) == 0U)
          {
            LibXR::Thread::Yield();
          }
          *c->out_list = c->ev->GetList(0x77U);
          c->ev->Register(0x77U, cb);
        },
        "ev_reuse", 4096, LibXR::Thread::Priority::MEDIUM);
  }

  while (ready.load(std::memory_order_acquire) != THREADS)
  {
    LibXR::Thread::Yield();
  }
  start.store(1U, std::memory_order_release);
  for (auto& w : workers)
  {
    TEST_ASSERT(w.Join() == LibXR::ErrorCode::OK);
  }
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    TEST_ASSERT(lists[i] == shared_list);
  }
  race_event.Active(0x77U);
  TEST_ASSERT(hits.load(std::memory_order_relaxed) == THREADS);
}
