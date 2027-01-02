/**
 * @file test_driver_async_condition.cpp
 * @brief DriverAsyncCondition wait, tick-bound, chain, and race tests.
 */

#include <atomic>
#include <thread>
#include <vector>

#include "driver_async_condition.hpp"
#include "test_assert.hpp"
#include "watchdog.hpp"

namespace
{
using LibXR::DriverAsyncCondition;
using LibXR::ErrorCode;

struct Probe
{
  bool ready = false;
  int checks = 0;
  std::vector<ErrorCode> results;
  DriverAsyncCondition* next = nullptr;
};

bool Check(void* arg)
{
  auto* p = static_cast<Probe*>(arg);
  ++p->checks;
  return p->ready;
}

void Done(void* arg, ErrorCode result)
{
  auto* p = static_cast<Probe*>(arg);
  p->results.push_back(result);
  if (p->next != nullptr)
  {
    TEST_ASSERT(p->next->Start(2, 2) == ErrorCode::OK);
  }
}

void Ticks(int count, uint32_t elapsed_ms = 1)
{
  for (int i = 0; i < count; ++i)
  {
    DriverAsyncCondition::OnTick(elapsed_ms);
  }
}

void TestHoldingCheckLastsAtLeastMin()
{
  Probe probe{true};
  DriverAsyncCondition delay(Check, Done, &probe);
  TEST_ASSERT(delay.Start(25, 25) == ErrorCode::OK &&
              delay.Start(25, 25) == ErrorCode::BUSY);
  Ticks(25);
  TEST_ASSERT(probe.results.empty() && probe.checks == 0);
  Ticks(1);
  TEST_ASSERT(probe.results == std::vector<ErrorCode>{ErrorCode::OK});
  Ticks(10);
  TEST_ASSERT(probe.results.size() == 1 && probe.checks == 1);
}

void TestCheckStartsAfterMinAndTimesOutAtMax()
{
  Probe probe;
  DriverAsyncCondition cond(Check, Done, &probe);
  TEST_ASSERT(cond.Start(3, 6) == ErrorCode::OK);
  Ticks(3);
  TEST_ASSERT(probe.checks == 0);
  Ticks(1);
  TEST_ASSERT(probe.checks == 1 && probe.results.empty());
  Ticks(2);
  TEST_ASSERT(probe.checks == 3 && probe.results.empty());
  Ticks(1);
  TEST_ASSERT(probe.results == std::vector<ErrorCode>{ErrorCode::TIMEOUT});

  probe = Probe{};
  TEST_ASSERT(cond.Start(0, 100) == ErrorCode::OK);
  probe.ready = true;
  Ticks(1);
  TEST_ASSERT(probe.results == std::vector<ErrorCode>{ErrorCode::OK} &&
              probe.checks == 1 && cond.Start(5, 4) == ErrorCode::ARG_ERR &&
              cond.Start(0, DriverAsyncCondition::MAX_WAIT_MS + 1U) ==
                  ErrorCode::ARG_ERR &&
              cond.Start(1, DriverAsyncCondition::MAX_WAIT_MS) == ErrorCode::OK &&
              cond.Start(1, 5) == ErrorCode::BUSY);
}

void TestDoneChainsTheNextCondition()
{
  Probe second_probe{true}, first_probe{true};
  DriverAsyncCondition second(Check, Done, &second_probe);
  first_probe.next = &second;
  DriverAsyncCondition first(Check, Done, &first_probe);
  TEST_ASSERT(first.Start(1, 1) == ErrorCode::OK);
  Ticks(2);
  TEST_ASSERT(first_probe.results.size() == 1 && second.Start(0, 0) == ErrorCode::BUSY);
  Ticks(1);
  TEST_ASSERT(second_probe.results.empty());
  int extra = 1;
  while (second_probe.results.empty() && extra < 3)
  {
    Ticks(1);
    ++extra;
  }
  TEST_ASSERT(extra >= 2 && second_probe.results.size() == 1);
  Ticks(3);
  TEST_ASSERT(second_probe.results.size() == 1);

  Probe self_probe{true};
  DriverAsyncCondition self(Check, Done, &self_probe);
  self_probe.next = &self;
  TEST_ASSERT(self.Start(0, 0) == ErrorCode::OK);
  Ticks(1);
  TEST_ASSERT(self_probe.results.size() == 1 && self.Start(0, 0) == ErrorCode::BUSY);
  self_probe.next = nullptr;
  Ticks(3);
  TEST_ASSERT(self_probe.results.size() == 2);
  Ticks(3);
  TEST_ASSERT(self_probe.results.size() == 2);
}

void TestCoarseTickBounds()
{
  Probe probe;
  DriverAsyncCondition condition(Check, Done, &probe);
  for (auto [checks_at3, exp] :
       {std::pair{true, ErrorCode::OK}, std::pair{false, ErrorCode::TIMEOUT}})
  {
    probe = Probe{checks_at3};
    TEST_ASSERT(condition.Start(25, 25) == ErrorCode::OK);
    Ticks(3, 10);
    TEST_ASSERT(probe.checks == 0 && probe.results.empty());
    Ticks(1, 10);
    TEST_ASSERT(probe.results == std::vector<ErrorCode>{exp});
  }
  probe = Probe{};
  TEST_ASSERT(condition.Start(20, 40) == ErrorCode::OK);
  Ticks(2, 10);
  TEST_ASSERT(probe.checks == 0);
  Ticks(1, 10);
  TEST_ASSERT(probe.checks == 1 && probe.results.empty());
  Ticks(1, 10);
  TEST_ASSERT(probe.checks == 2 && probe.results.empty());
  Ticks(1, 10);
  TEST_ASSERT(probe.results == std::vector<ErrorCode>{ErrorCode::TIMEOUT});
}

struct RaceProbe
{
  std::atomic<uint32_t> finished{0}, timeouts{0};
};

bool NeverHolds(void*) { return false; }

void CountDone(void* arg, ErrorCode result)
{
  auto* probe = static_cast<RaceProbe*>(arg);
  if (result == ErrorCode::TIMEOUT)
  {
    probe->timeouts.fetch_add(1, std::memory_order_relaxed);
  }
  probe->finished.fetch_add(1, std::memory_order_release);
}

void TestStartRacesTheTick()
{
  constexpr uint32_t STARTS = 20000U;
  RaceProbe probe;
  DriverAsyncCondition condition(NeverHolds, CountDone, &probe);
  std::atomic<bool> stop{false};
  std::thread ticker(
      [&stop]()
      {
        while (!stop.load(std::memory_order_relaxed))
        {
          DriverAsyncCondition::OnTick(1);
        }
      });
  uint32_t busy = 0;
  for (uint32_t i = 0; i < STARTS; ++i)
  {
    while (condition.Start(i % 4U, i % 4U) == ErrorCode::BUSY)
    {
      ++busy;
    }
  }
  while (probe.finished.load(std::memory_order_acquire) != STARTS)
  {
    std::this_thread::yield();
  }
  stop.store(true, std::memory_order_relaxed);
  ticker.join();
  TEST_ASSERT(probe.timeouts.load() == STARTS && busy > 0U);
}
void TestWatchdogAutoFeedAtomic()
{
  struct ProbeWatchdog : public LibXR::Watchdog
  {
    uint32_t feeds = 0U;
    ErrorCode SetConfig(const Configuration&) override { return ErrorCode::OK; }
    ErrorCode Feed() override { return (++feeds, ErrorCode::OK); }
    ErrorCode Start() override { return ErrorCode::OK; }
    ErrorCode Stop() override { return ErrorCode::OK; }
  } wdg;
  static_assert(sizeof(wdg.auto_feed_) == 4U && sizeof(wdg.auto_feed_interval_ms) == 4U);
  LibXR::Watchdog::TaskFun(&wdg);
  wdg.auto_feed_.store(1U, std::memory_order_release);
  LibXR::Watchdog::TaskFun(&wdg);
  wdg.auto_feed_.store(0U, std::memory_order_release);
  LibXR::Watchdog::TaskFun(&wdg);
  TEST_ASSERT(wdg.feeds == 1U);
}
}  // namespace

void test_driver_async_condition()
{
  TestHoldingCheckLastsAtLeastMin();
  TestCheckStartsAfterMinAndTimesOutAtMax();
  TestDoneChainsTheNextCondition();
  TestCoarseTickBounds();
  TestStartRacesTheTick();
  TestWatchdogAutoFeedAtomic();
}
