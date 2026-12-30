/**
 * @file test_usb_detach_timer.cpp
 * @brief DetachTimer 与节拍源登记的测试 / Tests of DetachTimer and the tick source
 *        registration
 */

#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <thread>

#include "driver_async_condition.hpp"
#include "fatal_hook.hpp"
#include "libxr_assert.hpp"
#include "test_assert.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"

namespace
{
using LibXR::DriverAsyncCondition;
using LibXR::USB::DetachTimer;
using LibXR::USB::DeviceService;

constexpr uint32_t DETACH_MS = 5U;
constexpr int FATAL_EXIT = 77;

class FakeService final : public DeviceService
{
 public:
  explicit FakeService(bool can_pend) : can_pend_(can_pend)
  {
    SetDeviceHandler(LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, FakeService* self, uint32_t events)
        {
          ++self->handled;
          self->last_events = events;
          self->last_in_isr = in_isr;
        },
        this));
  }

  void Irq()
  {
    while (pended)
    {
      pended = false;
      OnControllerInterrupt();
    }
  }

  void Poll(bool in_isr) { RequestPoll(in_isr); }

  unsigned pends = 0;
  unsigned handled = 0;
  uint32_t last_events = 0U;
  unsigned passes = 0;
  bool pended = false;
  bool last_in_isr = true;

 protected:
  void ServiceHardware(bool in_isr) override
  {
    ++passes;
    last_in_isr = in_isr;
  }
  void MaskInterrupt() override {}
  void UnmaskInterrupt() override {}
  bool PendInterrupt() override
  {
    if (!can_pend_)
    {
      return false;
    }
    ++pends;
    pended = true;
    return true;
  }

 private:
  bool can_pend_;
};

void Ticks(int count)
{
  for (int i = 0; i < count; ++i)
  {
    DriverAsyncCondition::OnTick(1U);
  }
}

template <typename Func>
bool EndsFatally(Func&& func)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    LibXR::TestFatalHook::ArmExitOnFatal(FATAL_EXIT);
    func();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == 0 || WEXITSTATUS(status) == FATAL_EXIT);
  return WEXITSTATUS(status) == FATAL_EXIT;
}

/// 初始为 Elapsed() == true；Arm() 后须经过 DETACH_MS + 1 个节拍才满足并发布
/// LIFECYCLE_EVENT / Initially elapsed; Arm() requires DETACH_MS + 1 ticks
void TestArmAndExpiry()
{
  FakeService service(true);
  DetachTimer timer(service, DETACH_MS);
  TEST_ASSERT(timer.Elapsed());
  timer.Arm();
  TEST_ASSERT(!timer.Elapsed());
  // 第一个节拍可能紧跟在断开之后：DETACH_MS 个节拍还不够 / First tick may follow
  // immediately, so DETACH_MS ticks are not enough yet
  Ticks(static_cast<int>(DETACH_MS));
  TEST_ASSERT(!timer.Elapsed() && service.pends == 0U);
  Ticks(1);
  TEST_ASSERT(timer.Elapsed() && service.pends == 1U);
  service.Irq();
  TEST_ASSERT(service.handled == 1U &&
              (service.last_events & DeviceService::LIFECYCLE_EVENT) != 0U);
  // 额外节拍不重复触发 / Extra ticks do not re-fire
  Ticks(10);
  TEST_ASSERT(service.pends == 1U && timer.Elapsed());
}

/// 连续断开时重复 Arm() 不延长、不重开原计时 / Repeated Arm() keeps running count
void TestRepeatedArmKeepsCount()
{
  FakeService service(true);
  DetachTimer timer(service, DETACH_MS);
  timer.Arm();
  Ticks(4);
  TEST_ASSERT(!timer.Elapsed());
  timer.Arm();
  Ticks(2);
  TEST_ASSERT(timer.Elapsed() && service.pends == 1U);
}

/// 多次 Arm -> Expire 循环无 BUSY 断言 / Multiple cycles never hit BUSY
void TestRepeatedCycles()
{
  FakeService service(true);
  DetachTimer timer(service, DETACH_MS);
  for (int round = 0; round < 10; ++round)
  {
    timer.Arm();
    TEST_ASSERT(!timer.Elapsed());
    Ticks(static_cast<int>(DETACH_MS) + 1);
    TEST_ASSERT(timer.Elapsed());
    service.Irq();
  }
  TEST_ASSERT(service.pends == 10U && service.handled == 10U);
}

struct Deferred
{
  unsigned calls = 0;
  unsigned failures = 0;
};

bool Defer(void* arg)
{
  auto* d = static_cast<Deferred*>(arg);
  ++d->calls;
  if (d->failures > 0U)
  {
    --d->failures;
    return false;
  }
  return true;
}

/// ESP32 路径：defer 失败时 1 ms 后重试且 Elapsed() 保持 false；任务调用
/// CompleteDeferred() 后才置 Elapsed() == true 并请求 LIFECYCLE_EVENT（消除重试 ABA）
/// Defer path: keeps Elapsed() false across queue-full retries until task completes
void TestDeferAndQueueFullRetry()
{
  FakeService service(false);
  Deferred deferred;
  deferred.failures = 1U;
  DetachTimer timer(service, DETACH_MS, Defer, &deferred);
  timer.Arm();
  Ticks(static_cast<int>(DETACH_MS) + 1);
  TEST_ASSERT(deferred.calls == 1U && !timer.Elapsed());
  // 队满重试期间再次 Arm() 不重开 / Arm() during retry keeps counting without BUSY
  timer.Arm();
  Ticks(1);
  TEST_ASSERT(deferred.calls == 1U && !timer.Elapsed());
  Ticks(1);
  TEST_ASSERT(deferred.calls == 2U && !timer.Elapsed());
  // 在定时器任务执行 CompleteDeferred() 前仍不得接通 / Still not elapsed before task
  Ticks(5);
  TEST_ASSERT(deferred.calls == 2U && !timer.Elapsed());
  timer.CompleteDeferred();
  TEST_ASSERT(timer.Elapsed() && service.handled == 1U && !service.last_in_isr &&
              (service.last_events & DeviceService::LIFECYCLE_EVENT) != 0U);
}

void TestPollInIsrWithoutPendFatal()
{
#ifdef LIBXR_DEBUG_BUILD
  TEST_ASSERT(EndsFatally(
      []
      {
        FakeService no_pend(false);
        no_pend.Poll(true);
      }));
#endif
}

void TestSecondRegistrationFatal()
{
  TEST_ASSERT(DriverAsyncCondition::HasTickSource());
  TEST_ASSERT(EndsFatally([] { DriverAsyncCondition::RegisterTickSource(); }));
}

void TestMissingTickCheck()
{
#ifdef LIBXR_DEBUG_BUILD
  TEST_ASSERT(EndsFatally(
      []
      {
        FakeService service(true);
        DetachTimer timer(service, DETACH_MS);
        timer.Arm();
        std::this_thread::sleep_for(std::chrono::milliseconds(3U * DETACH_MS + 5U));
        (void)timer.Elapsed();
      }));
#endif
  TEST_ASSERT(!EndsFatally(
      []
      {
        FakeService service(true);
        DetachTimer timer(service, DETACH_MS);
        timer.Arm();
        Ticks(1);
        std::this_thread::sleep_for(std::chrono::milliseconds(3U * DETACH_MS + 5U));
        TEST_ASSERT(!timer.Elapsed());
      }));
  TEST_ASSERT(!EndsFatally(
      []
      {
        FakeService service(true);
        DetachTimer timer(service, DETACH_MS);
        timer.Arm();
        TEST_ASSERT(!timer.Elapsed());
      }));
}

void TestTickCount()
{
  const uint32_t before = DriverAsyncCondition::TickCount();
  Ticks(3);
  TEST_ASSERT(DriverAsyncCondition::TickCount() - before == 3U);
}

}  // namespace

void test_usb_detach_timer()
{
  TestArmAndExpiry();
  TestRepeatedArmKeepsCount();
  TestRepeatedCycles();
  TestDeferAndQueueFullRetry();
  TestTickCount();
}

void test_usb_detach_timer_fatal()
{
  TestSecondRegistrationFatal();
  TestMissingTickCheck();
  TestPollInIsrWithoutPendFatal();
}
