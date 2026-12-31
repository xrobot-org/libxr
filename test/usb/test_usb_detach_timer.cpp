/**
 * @file test_usb_detach_timer.cpp
 * @brief DetachTimer 与节拍源登记测试 / Tests of DetachTimer and tick-source registration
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

class FakeSvc final : public DeviceService
{
 public:
  using DeviceService::RequestPoll;
  explicit FakeSvc(bool pend) : pend_(pend)
  {
    SetDeviceHandler(LibXR::Callback<uint32_t>::Create(OnEv, this));
  }
  void Irq()
  {
    while (pended)
    {
      pended = false;
      OnControllerInterrupt();
    }
  }
  unsigned pends = 0U, handled = 0U;
  uint32_t events = 0U;
  bool pended = false, in_isr = true;

 protected:
  void ServiceHardware(bool isr) override { in_isr = isr; }
  void MaskInterrupt() override {}
  void UnmaskInterrupt() override {}
  bool PendInterrupt() override { return pend_ ? (++pends, pended = true, true) : false; }

 private:
  static void OnEv(bool isr, FakeSvc* s, uint32_t ev)
  {
    (++s->handled, s->events = ev, s->in_isr = isr);
  }
  bool pend_;
};

void Ticks(int n)
{
  for (int i = 0; i < n; ++i) DriverAsyncCondition::OnTick(1U);
}

bool FatalProbe(int mode)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    LibXR::TestFatalHook::ArmExitOnFatal(77);
    FakeSvc s(mode != 1);
    if (mode == 0)
      DriverAsyncCondition::RegisterTickSource();
    else if (mode == 1)
      s.RequestPoll(true);
    else
    {
      DetachTimer t(s, DETACH_MS);
      t.Arm();
      Ticks(mode == 3 ? 1 : 0);
      if (mode != 4) std::this_thread::sleep_for(std::chrono::milliseconds(20U));
      TEST_ASSERT(!t.Elapsed());
    }
    _exit(0);
  }
  int st = 0;
  TEST_ASSERT(waitpid(child, &st, 0) == child && WIFEXITED(st) &&
              (WEXITSTATUS(st) == 0 || WEXITSTATUS(st) == 77));
  return WEXITSTATUS(st) == 77;
}
bool DeferCb(void* a)
{
  auto* u = static_cast<unsigned*>(a);
  return (++u[0], u[1] > 0U ? (--u[1], false) : true);
}
}  // namespace

void test_usb_detach_timer()
{
  FakeSvc svc(true);
  DetachTimer t(svc, DETACH_MS);
  auto s = [&](bool arm, int n, bool e, unsigned p)
  {
    if (arm) t.Arm();
    Ticks(n);
    if (e) svc.Irq();
    return t.Elapsed() == e && svc.pends == p && svc.handled == p;
  };
  TEST_ASSERT(t.Elapsed() && s(true, 5, false, 0U) && s(false, 1, true, 1U) &&
              (svc.events & DeviceService::LIFECYCLE_EVENT) && s(false, 10, true, 1U) &&
              s(true, 4, false, 1U) && s(true, 2, true, 2U));
  for (int r = 0; r < 10; ++r) TEST_ASSERT(s(true, 6, true, unsigned(r + 3)));
  unsigned d[2] = {0U, 1U};
  FakeSvc np(false);
  DetachTimer dt(np, DETACH_MS, DeferCb, d);
  dt.Arm();
  Ticks(6);
  TEST_ASSERT(d[0] == 1U && !dt.Elapsed());
  dt.Arm();
  Ticks(1);
  TEST_ASSERT(d[0] == 1U && !dt.Elapsed());
  Ticks(1);
  TEST_ASSERT(d[0] == 2U && !dt.Elapsed());
  Ticks(5);
  TEST_ASSERT(d[0] == 2U && !dt.Elapsed());
  dt.CompleteDeferred();
  const uint32_t b = DriverAsyncCondition::TickCount();
  Ticks(3);
  TEST_ASSERT(dt.Elapsed() && np.handled == 1U && !np.in_isr &&
              (np.events & DeviceService::LIFECYCLE_EVENT) &&
              DriverAsyncCondition::TickCount() - b == 3U);
}

void test_usb_detach_timer_fatal()
{
  TEST_ASSERT(DriverAsyncCondition::HasTickSource() && FatalProbe(0));
#ifdef LIBXR_DEBUG_BUILD
  TEST_ASSERT(FatalProbe(1) && FatalProbe(2));
#endif
  TEST_ASSERT(!FatalProbe(3) && !FatalProbe(4));
}
