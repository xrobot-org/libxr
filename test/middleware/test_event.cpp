/**
 * @file test_event.cpp
 * @brief Event 分发与绑定测试 / Event dispatch and binding tests.
 */

#include <atomic>
#include <latch>
#include <thread>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
constinit LibXR::Event constinit_event{};

template <typename Fn>
void RunSyncWorkers(uint32_t n, Fn fn)
{
  std::latch gate(static_cast<std::ptrdiff_t>(n));
  std::thread workers[4];
  for (uint32_t i = 0; i < n; ++i)
  {
    workers[i] = std::thread(
        [&, i]()
        {
          gate.arrive_and_wait();
          fn(i);
        });
  }
  for (uint32_t i = 0; i < n; ++i)
  {
    workers[i].join();
  }
}
}  // namespace

void test_event()
{
  static_assert(noexcept(LibXR::Event{}) && sizeof(LibXR::Event) == sizeof(void*));
  constinit_event.Active(0xDEADU);

  static int event_arg = 0, high_event_arg = 0;
  static bool last_in_isr = false;
  auto event_cb = LibXR::Event::Callback::Create(
      [](bool isr, int* arg, uint32_t ev)
      {
        last_in_isr = isr;
        (*arg)++;
        TEST_ASSERT(ev == 0x1234);
      },
      &event_arg);
  auto high_cb = LibXR::Event::Callback::Create(
      [](bool isr, int* arg, uint32_t ev)
      {
        last_in_isr = isr;
        (*arg)++;
        TEST_ASSERT(ev == 0xF0001234);
      },
      &high_event_arg);

  LibXR::Event event, event_bind;
  event.Register(0x1234, event_cb);
  event.Active(0x1234);
  TEST_ASSERT(event_arg == 1 && !last_in_isr);
  for (int i = 0; i <= 0x1234; i++)
  {
    event.Active(i);
  }
  TEST_ASSERT(event_arg == 2 && !last_in_isr);

  event.Bind(event_bind, 0x4321, 0x1234);
  event.ActiveFromCallback(event.GetList(0x1234), 0x1234, false);
  TEST_ASSERT(event_arg == 3 && !last_in_isr);
  event.ActiveFromCallback(event.GetList(0x1234), 0x1234, true);
  TEST_ASSERT(event_arg == 4 && last_in_isr);
  event.ActiveFromCallback(event.GetList(0x1234), 0x1234);
  TEST_ASSERT(event_arg == 5 && last_in_isr);

  event_bind.Active(0x4321);
  TEST_ASSERT(event_arg == 6 && !last_in_isr);
  event_bind.ActiveFromCallback(event_bind.GetList(0x4321), 0x4321, false);
  TEST_ASSERT(event_arg == 7 && !last_in_isr);
  event_bind.ActiveFromCallback(event_bind.GetList(0x4321), 0x4321, true);
  TEST_ASSERT(event_arg == 8 && last_in_isr);

  event.Register(0xF0001234, high_cb);
  event.Active(0xF0001234);
  TEST_ASSERT(high_event_arg == 1 && !last_in_isr);

  LibXR::Event race_event;
  constexpr uint32_t THREADS = 4U;
  std::atomic<uint32_t> distinct_hits[THREADS]{}, hits{0U};
  RunSyncWorkers(THREADS,
                 [&](uint32_t i)
                 {
                   auto cb = LibXR::Event::Callback::Create(
                       [](bool, std::atomic<uint32_t>* h, uint32_t)
                       { h->fetch_add(1U, std::memory_order_relaxed); },
                       &distinct_hits[i]);
                   race_event.Register(0x70U + i, cb);
                 });
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    race_event.Active(0x70U + i);
    TEST_ASSERT(distinct_hits[i].load(std::memory_order_relaxed) == 1U);
  }

  LibXR::Event::CallbackList shared_list = race_event.GetList(0x77U);
  TEST_ASSERT(shared_list != nullptr);
  LibXR::Event::CallbackList lists[THREADS]{};
  RunSyncWorkers(THREADS,
                 [&](uint32_t i)
                 {
                   auto cb = LibXR::Event::Callback::Create(
                       [](bool, std::atomic<uint32_t>* c, uint32_t ev)
                       {
                         TEST_ASSERT(ev == 0x77U);
                         c->fetch_add(1U, std::memory_order_relaxed);
                       },
                       &hits);
                   lists[i] = race_event.GetList(0x77U);
                   race_event.Register(0x77U, cb);
                 });
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    TEST_ASSERT(lists[i] == shared_list);
  }
  race_event.Active(0x77U);
  TEST_ASSERT(hits.load(std::memory_order_relaxed) == THREADS);
}
