// USB 端点基类核心契约、单槽与流水线测试 / USB EndpointBase contracts, single-slot and
// pipelined tests

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "driver_async_condition.hpp"
#include "fatal_hook.hpp"
#include "libxr_assert.hpp"
#include "test_assert.hpp"
#include "usb/core/ep.hpp"
#include "usb/core/usb_service.hpp"

using namespace LibXR;
using namespace LibXR::USB;

namespace
{

using EC = ErrorCode;
using Dir = Endpoint::Direction;
using EP = Endpoint::EPNumber;
using T = Endpoint::Type;
using State = Endpoint::State;
using Slot = Endpoint::Slot;
using Completion = Endpoint::Completion;
using Config = Endpoint::Config;
using Gate = DeviceService::StartGate;

struct alignas(64) Memory
{
  uint8_t bytes[16384] = {};
};
enum class Hw : uint8_t
{
  CONFIGURE,
  CLOSE,
  START,
  STOP,
  STALL,
  CLEAR_STALL
};

struct HwCall
{
  Hw kind = Hw::CONFIGURE;
  Config cfg{};
  size_t len = 0;
  bool in_isr = false;
  Dir dir = Dir::OUT;
  const uint8_t* data = nullptr;
};

struct Seen
{
  EC result = EC::OK;
  size_t actual = 0;
  bool in_isr = false;
  Slot slot;
  size_t hw_calls = 0;
};

enum class Ender : uint8_t
{
  CLOSE,
  FLUSH,
  STALL
};

#if defined(LIBXR_SYSTEM_POSIX_HOST)
#define EP_FATAL_EXIT(expr) LibXR::TestFatalHook::ExpectHookFatal([&]() { (void)(expr); })
#else
#define EP_FATAL_EXIT(expr) ((void)0)
#endif

template <typename EndpointBase>
struct EndpointSuite
{
  class FakeEndpoint final : public EndpointBase
  {
   public:
    using HwLimits = typename EndpointBase::HwLimits;
    using HwRequest = typename EndpointBase::HwRequest;
    using StopOutcome = typename EndpointBase::StopOutcome;

    FakeEndpoint(EP n, Dir avail, RawData mem, uint8_t slots = 0)
        : EndpointBase(n, avail, mem, slots)
    {
    }

    HwLimits limits{};
    bool fail_cfg = false;
    bool fail_start = false;
    bool fail_clr_stall = false;
    uint32_t start_fails_left = 0;
    std::vector<EC> start_errs;
    std::vector<StopOutcome> stop_outcomes;
    bool hold_stop = false;
    std::function<StopOutcome(FakeEndpoint&)> stop_rule;
    struct LaterRec
    {
      size_t len = 0;
      EC err = EC::OK;
    };
    std::vector<LaterRec> later;
    bool defer_start = false;
    bool tick_stop = false;
    uint32_t quiet_after = 0;
    uint32_t tick_start = 0;
    uint32_t in_hw = 0;
    uint32_t stop_rem = 0;
    bool stop_pending = false;
    bool busy = false;
    bool stalled = false;
    bool nested = false;
    bool check_isr = false;
    bool expect_isr = false;
    std::function<uint32_t(uint32_t)> start_tick;
    uint32_t active_ops = 0;
    std::vector<HwCall> calls;
    std::function<void(FakeEndpoint&, const HwRequest&, bool)> on_start;
    std::function<void(FakeEndpoint&, bool)> on_stop;
    std::function<void()> on_stop_end;
    std::function<EC(const Config&)> check_cfg;
    std::function<void(FakeEndpoint&, Hw)> on_hw;

    void Begin()
    {
      if (active_ops != 0U) nested = true;
      ++active_ops;
    }
    void EndOp() { --active_ops; }
    void Report(bool in_isr, size_t actual, EC res = EC::OK)
    {
      if (stop_pending)
      {
        if (res == EC::TIMEOUT || stop_rem <= 1U)
        {
          stop_pending = false;
          stop_rem = 0U;
          if (on_stop_end) on_stop_end();
        }
        else
          --stop_rem;
      }
      else if (in_hw > 0U)
        --in_hw;
      if (in_hw == 0U && !stop_pending) busy = false;
      this->OnHardwareComplete(in_isr, actual, res);
    }
    const Config& HwCfg() const { return this->GetConfig(); }
    void Later(size_t len, EC res = EC::OK) { later.push_back({len, res}); }
    size_t LaterCount() const { return later.size(); }
    void FlushLater(bool in_isr)
    {
      if (later.empty()) return;
      auto q = std::move(later);
      later.clear();
      for (const auto& r : q) Report(in_isr, r.len, r.err);
    }
    bool CallsAre(std::initializer_list<Hw> exp) const
    {
      return calls.size() == exp.size() &&
             std::equal(calls.begin(), calls.end(), exp.begin(),
                        [](const HwCall& c, Hw k) { return c.kind == k; });
    }
    size_t Count(Hw k) const
    {
      return size_t(std::count_if(calls.begin(), calls.end(),
                                  [k](const HwCall& c) { return c.kind == k; }));
    }
    const HwCall& Start(size_t idx) const
    {
      size_t seen = 0;
      for (const auto& call : calls)
      {
        if (call.kind == Hw::START && seen++ == idx) return call;
      }
      TEST_ASSERT(false);
      return calls[0];
    }

   protected:
    void Rec(Hw k, bool isr, size_t len = 0, const uint8_t* d = nullptr, Config c = {})
    {
      Begin();
      calls.push_back({k, c, len, isr, this->GetConfig().direction, d});
    }
    EC CheckHardware(const Config& cfg) const override
    {
      return check_cfg ? check_cfg(cfg) : (fail_cfg ? EC::ARG_ERR : EC::OK);
    }
    void ConfigureHardware(const Config& cfg) override
    {
      TEST_ASSERT(!stop_pending);
      Rec(Hw::CONFIGURE, false, 0, nullptr, cfg);
      if (on_hw) on_hw(*this, Hw::CONFIGURE);
      EndOp();
    }
    void CloseHardware(bool in_isr) override
    {
      TEST_ASSERT(!stop_pending && (!check_isr || in_isr == expect_isr));
      Rec(Hw::CLOSE, in_isr);
      busy = false;
      stalled = false;
      if (on_hw) on_hw(*this, Hw::CLOSE);
      EndOp();
    }
    EC StartHardware(const HwRequest& req, bool in_isr) override
    {
      TEST_ASSERT(!stop_pending && (!check_isr || in_isr == expect_isr));
      Rec(Hw::START, in_isr, req.length, req.data);
      if (!start_errs.empty())
      {
        EC err = start_errs.front();
        start_errs.erase(start_errs.begin());
        if (err != EC::OK)
        {
          EndOp();
          return err;
        }
      }
      if (fail_start || start_fails_left > 0U)
      {
        if (start_fails_left > 0U) --start_fails_left;
        EndOp();
        return EC::FAILED;
      }
      busy = true;
      ++in_hw;
      if (on_start)
        on_start(*this, req, in_isr);
      else if (!defer_start)
        Report(in_isr, req.length, EC::OK);
      EndOp();
      return EC::OK;
    }
    StopOutcome StopHardware(bool in_isr) override
    {
      TEST_ASSERT(!check_isr || in_isr == expect_isr);
      Rec(Hw::STOP, in_isr);
      StopOutcome out{EC::ABORTED, 0U};
      if (stop_rule)
        out = stop_rule(*this);
      else if (!stop_outcomes.empty())
      {
        out = stop_outcomes.front();
        stop_outcomes.erase(stop_outcomes.begin());
      }
      else if (hold_stop)
        out = {EC::PENDING, 0U};
      stop_pending = (out.result == EC::PENDING);
      if (stop_pending)
      {
        stop_rem = in_hw;
        in_hw = 0U;
      }
      else
      {
        stop_rem = 0U;
        in_hw = 0U;
        busy = false;
      }
      if (!stop_pending && on_stop_end) on_stop_end();
      if (on_stop) on_stop(*this, in_isr);
      EndOp();
      return out;
    }
    EC StallHardware(bool in_isr) override
    {
      TEST_ASSERT(!stop_pending);
      Rec(Hw::STALL, in_isr);
      stalled = true;
      if (on_hw) on_hw(*this, Hw::STALL);
      EndOp();
      return EC::OK;
    }
    EC ClearStallHardware(bool in_isr) override
    {
      TEST_ASSERT(!stop_pending);
      Rec(Hw::CLEAR_STALL, in_isr);
      if (fail_clr_stall)
      {
        EndOp();
        return EC::FAILED;
      }
      stalled = false;
      if (on_hw) on_hw(*this, Hw::CLEAR_STALL);
      EndOp();
      return EC::OK;
    }
    HwLimits HardwareLimits(Dir dir, T type) const override
    {
      UNUSED(dir);
      UNUSED(type);
      return limits;
    }
  };

  using HwRequest = typename FakeEndpoint::HwRequest;
  using StopOutcome = typename FakeEndpoint::StopOutcome;

  struct Recorder
  {
    explicit Recorder(FakeEndpoint& ep_ref) : ep(ep_ref)
    {
      ep.SetOnComplete(Callback<const Completion&>::Create(
          [](bool in_isr, Recorder* self, const Completion& c)
          {
            self->seen.push_back(
                {c.result, c.actual, in_isr, c.slot, self->ep.calls.size()});
            if (self->release_out && c.slot.Valid())
            {
              TEST_ASSERT(self->ep.ReleaseSlot(c.slot) == EC::OK);
            }
            if (self->hook)
            {
              auto fn = self->hook;
              fn(c, in_isr);
            }
          },
          this));
    }
    FakeEndpoint& ep;
    std::vector<Seen> seen;
    bool release_out = true;
    std::function<void(const Completion&, bool)> hook;
    const Seen& At(size_t i) const { return seen.at(i); }
  };

  class FakeDevice final : public DeviceService
  {
   public:
    static constexpr uint32_t DEV_EVT = 1U << 0U;
    static constexpr uint32_t USER_BIT = 1U << 1U;
    bool can_pend = false;
    bool masked = false;
    uint32_t mask_calls = 0;
    uint32_t unmask_calls = 0;
    uint32_t hw_passes = 0;
    uint32_t stop_failures = 0;
    uint32_t stops_ended = 0;
    std::vector<uint32_t> dev_events;
    std::vector<std::string> order;
    std::function<void(bool)> on_hw_evt;
    std::function<void(uint32_t, bool)> on_dev_evt;
    std::function<void(bool)> job;
    std::vector<FakeEndpoint*> eps;

    explicit FakeDevice(bool pend = false) : can_pend(pend)
    {
      this->SetDeviceHandler(Callback<uint32_t>::Create(
          [](bool in_isr, FakeDevice* self, uint32_t evts)
          {
            self->order.push_back("dev");
            self->dev_events.push_back(evts);
            if ((evts & STOP_FAILED_EVENT) != 0U) ++self->stop_failures;
            if ((evts & STOPS_ENDED_EVENT) != 0U) ++self->stops_ended;
            if ((evts & USER_BIT) != 0U && self->job)
            {
              auto fn = std::move(self->job);
              self->job = nullptr;
              fn(in_isr);
            }
            if (self->on_dev_evt) self->on_dev_evt(evts, in_isr);
          },
          this));
    }
    EC RegisterEp(FakeEndpoint& ep)
    {
      eps.push_back(&ep);
      return this->Register(ep);
    }
    void Irq() { this->OnControllerInterrupt(); }
    void PollReq(bool isr) { this->RequestPoll(isr); }
    template <typename Fn>
    void RunInOwner(Fn&& fn)
    {
      job = std::forward<Fn>(fn);
      this->Request(USER_BIT, false);
      if (can_pend && job) Irq();
    }
    void ServiceHardware(bool in_isr) override
    {
      ++hw_passes;
      order.push_back("hw");
      if (on_hw_evt) on_hw_evt(in_isr);
      for (FakeEndpoint* ep : eps) ep->FlushLater(in_isr);
    }
    void MaskInterrupt() override
    {
      masked = true;
      ++mask_calls;
    }
    void UnmaskInterrupt() override
    {
      masked = false;
      ++unmask_calls;
    }
    bool PendInterrupt() override { return can_pend; }
  };

  struct Rig
  {
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep;
    Recorder rec;

    Rig(EP n = EP::EP1, Dir avail = Dir::IN, uint8_t slots = 0, bool defer = true,
        bool direct = true)
        : ep(n, avail, {mem.bytes, 1024U}, slots), rec(ep)
    {
      ep.defer_start = defer;
      ep.limits.direct_memory = direct;
      TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
      dev.RunInOwner(
          [&](bool isr)
          {
            dev.SetStartGate(Gate::ALL);
            TEST_ASSERT(ep.Configure({avail == Dir::BOTH ? Dir::IN : avail,
                                      n == EP::EP0 ? T::CONTROL : T::BULK, 64U},
                                     isr) == EC::OK);
          });
      ep.calls.clear();
    }
    Slot Borrow()
    {
      Slot s;
      TEST_ASSERT(ep.AcquireSlot(s) == EC::OK);
      return s;
    }
    void Send(size_t len, bool zlp = false, uint8_t fill = 0xA5U)
    {
      Slot s = Borrow();
      if (len > 0U) std::memset(s.data.addr_, fill, std::min(len, s.data.size_));
      TEST_ASSERT(ep.Submit(s, len, zlp, false) == EC::OK);
    }
    void Recv(size_t len) { TEST_ASSERT(ep.Receive(len, false) == EC::OK); }
    void Pend() { ep.stop_outcomes = {{EC::PENDING, 0U}}; }
    void Report(size_t actual, EC res = EC::OK)
    {
      dev.RunInOwner([&](bool isr) { ep.Report(isr, actual, res); });
    }
    void Report(EC res, size_t actual = 0) { Report(actual, res); }
    void ResetAll()
    {
      dev.RunInOwner([&](bool isr) { dev.CloseAllEndpoints(isr); });
    }
    void Clear()
    {
      ep.calls.clear();
      rec.seen.clear();
    }
    size_t FreeSlots()
    {
      std::vector<Slot> held;
      for (Slot s; ep.AcquireSlot(s) == EC::OK;) held.push_back(s);
      for (const Slot& s : held) TEST_ASSERT(ep.ReleaseSlot(s) == EC::OK);
      return held.size();
    }
  };

  static void SetGate(FakeDevice& d, Gate g)
  {
    d.RunInOwner([&](bool) { d.SetStartGate(g); });
  }
  static void SetBusSpeed(FakeDevice& d, Speed s)
  {
    d.RunInOwner([&](bool) { d.SetSpeed(s); });
  }
  static EC Configure(FakeDevice& d, FakeEndpoint& ep, Dir dir, T t, uint16_t mps,
                      uint8_t ppi = 1U)
  {
    EC r = EC::PENDING;
    d.RunInOwner([&](bool isr) { r = ep.Configure({dir, t, mps, ppi}, isr); });
    return r;
  }
  static void Close(FakeDevice& d, FakeEndpoint& ep)
  {
    d.RunInOwner([&](bool isr) { ep.Close(isr); });
  }
  static void Flush(FakeDevice& d, FakeEndpoint& ep)
  {
    d.RunInOwner([&](bool isr) { ep.Flush(isr); });
  }
  static EC Stall(FakeDevice& d, FakeEndpoint& ep)
  {
    EC r = EC::PENDING;
    d.RunInOwner([&](bool isr) { r = ep.Stall(isr); });
    return r;
  }
  static EC ClearStall(FakeDevice& d, FakeEndpoint& ep)
  {
    EC r = EC::PENDING;
    d.RunInOwner([&](bool isr) { r = ep.ClearStall(isr); });
    return r;
  }
  static EC End(FakeDevice& d, FakeEndpoint& ep, Ender how)
  {
    if (how == Ender::CLOSE)
    {
      Close(d, ep);
      return EC::OK;
    }
    if (how == Ender::FLUSH)
    {
      Flush(d, ep);
      return EC::OK;
    }
    return Stall(d, ep);
  }
  static bool SeenAre(const Recorder& rec, std::initializer_list<EC> exp)
  {
    return rec.seen.size() == exp.size() &&
           std::equal(rec.seen.begin(), rec.seen.end(), exp.begin(),
                      [](const Seen& s, EC r) { return s.result == r; });
  }

  static void CheckPacketSizes()
  {
    struct Row
    {
      Speed spd;
      T type;
      uint16_t hw, req, exp;
      EC res;
    };
    const Row rows[] = {
        {Speed::LOW, T::CONTROL, 64, 64, 8, EC::OK},
        {Speed::LOW, T::INTR, 64, 8, 8, EC::OK},
        {Speed::LOW, T::BULK, 64, 64, 0, EC::ARG_ERR},
        {Speed::LOW, T::ISOCHRONOUS, 64, 64, 0, EC::ARG_ERR},
        {Speed::FULL, T::CONTROL, 64, 64, 64, EC::OK},
        {Speed::FULL, T::CONTROL, 64, 24, 16, EC::OK},
        {Speed::FULL, T::CONTROL, 64, 40, 32, EC::OK},
        {Speed::FULL, T::CONTROL, 64, 7, 0, EC::ARG_ERR},
        {Speed::FULL, T::BULK, 64, 64, 64, EC::OK},
        {Speed::FULL, T::BULK, 32, 64, 32, EC::OK},
        {Speed::FULL, T::BULK, 12, 64, 8, EC::OK},
        {Speed::FULL, T::BULK, 64, 0, 0, EC::ARG_ERR},
        {Speed::FULL, T::ISOCHRONOUS, 1024, 1023, 1023, EC::OK},
        {Speed::FULL, T::INTR, 1024, 64, 64, EC::OK},
        {Speed::HIGH, T::CONTROL, 64, 64, 64, EC::OK},
        {Speed::HIGH, T::CONTROL, 64, 32, 0, EC::ARG_ERR},
        {Speed::HIGH, T::BULK, 512, 512, 512, EC::OK},
        {Speed::HIGH, T::BULK, 256, 512, 0, EC::NO_BUFF},
        {Speed::HIGH, T::ISOCHRONOUS, 1024, 1024, 1024, EC::OK},
        {Speed::HIGH, T::INTR, 1024, 1024, 1024, EC::OK},
        {Speed::HIGH, T::BULK, 4, 512, 0, EC::NO_BUFF},
    };
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 4096U});
    TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
    for (const Row& r : rows)
    {
      ep.limits.max_packet_size = r.hw;
      SetBusSpeed(dev, r.spd);
      TEST_ASSERT(Configure(dev, ep, Dir::IN, r.type, r.req) == r.res);
      if (r.res == EC::OK)
      {
        TEST_ASSERT(ep.MaxPacketSize() == r.exp && ep.HwCfg().max_packet_size == r.exp);
        Close(dev, ep);
      }
      else
        TEST_ASSERT(ep.GetState() == State::DISABLED);
    }
    TEST_ASSERT(Endpoint::EPNumberToInt8(EP::EP3) == 3U &&
                Endpoint::EPNumberToAddr(EP::EP3, Dir::IN) == 0x83U &&
                Endpoint::EPNumberToAddr(EP::EP3, Dir::OUT) == 0x03U &&
                Endpoint::NextEPNumber(EP::EP0) == EP::EP1 &&
                Endpoint::PacketSizeField(1024U, 3U) == (1024U | (2U << 11U)));
  }

  static void CheckSlotsAndLimits()
  {
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep0(EP::EP0, Dir::IN, {mem.bytes, 512U});
    FakeEndpoint ep1(EP::EP1, Dir::IN, {mem.bytes + 512U, 512U});
    FakeEndpoint ep3(EP::EP3, Dir::IN, {mem.bytes + 1024U, 1536U}, 3U);
    TEST_ASSERT(dev.RegisterEp(ep0) == EC::OK && dev.RegisterEp(ep1) == EC::OK &&
                dev.RegisterEp(ep3) == EC::OK);
    ep1.limits.max_packet_size = 64U;
    ep1.limits.max_packets = 2U;
    ep1.limits.max_bytes = 200U;
    TEST_ASSERT(Configure(dev, ep0, Dir::IN, T::CONTROL, 64U) == EC::OK &&
                Configure(dev, ep1, Dir::IN, T::BULK, 64U) == EC::OK &&
                Configure(dev, ep3, Dir::IN, T::BULK, 64U) == EC::OK);
    TEST_ASSERT(ep0.MaxTransferSize() == 64U && ep1.MaxTransferSize() == 128U &&
                ep3.MaxTransferSize() == 512U);
    auto cnt = [](FakeEndpoint& t)
    {
      std::vector<Slot> v;
      for (Slot s; t.AcquireSlot(s) == EC::OK;) v.push_back(s);
      for (const Slot& s : v) TEST_ASSERT(t.ReleaseSlot(s) == EC::OK);
      return v.size();
    };
    TEST_ASSERT(cnt(ep0) == 1U && cnt(ep1) == 2U && cnt(ep3) == 3U);

    FakeEndpoint ep_small(EP::EP2, Dir::IN, {mem.bytes + 4096U, 64U});
    FakeEndpoint ep_tiny(EP::EP4, Dir::IN, {mem.bytes + 4200U, 8U});
    TEST_ASSERT(dev.RegisterEp(ep_small) == EC::OK && dev.RegisterEp(ep_tiny) == EC::OK);
    TEST_ASSERT(Configure(dev, ep_small, Dir::IN, T::BULK, 64U) == EC::OK &&
                ep_small.MaxPacketSize() == 32U && ep_small.MaxTransferSize() == 32U);
    TEST_ASSERT(Configure(dev, ep_tiny, Dir::IN, T::BULK, 64U) == EC::NO_BUFF);

    SetBusSpeed(dev, Speed::HIGH);
    FakeEndpoint iso(EP::EP5, Dir::IN, {mem.bytes + 5000U, 8192U});
    TEST_ASSERT(dev.RegisterEp(iso) == EC::OK);
    iso.limits.max_packets_per_interval = 3U;
    iso.limits.max_packets = 2U;
    TEST_ASSERT(Configure(dev, iso, Dir::IN, T::ISOCHRONOUS, 1024U, 3U) == EC::OK &&
                iso.PacketsPerInterval() == 2U && iso.MaxTransferSize() == 2048U);
    Close(dev, iso);
    iso.limits.max_packet_size = 1024U;
    iso.limits.max_packets = SIZE_MAX;
    iso.limits.max_bytes = 1500U;
    TEST_ASSERT(Configure(dev, iso, Dir::IN, T::ISOCHRONOUS, 1024U, 3U) == EC::OK &&
                iso.PacketsPerInterval() == 1U && iso.MaxTransferSize() == 1024U);
  }

  static void CheckConfigureErrors()
  {
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
    TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
    TEST_ASSERT(Configure(dev, ep, Dir::OUT, T::BULK, 64U) == EC::ARG_ERR &&
                Configure(dev, ep, Dir::BOTH, T::BULK, 64U) == EC::ARG_ERR &&
                Configure(dev, ep, Dir::IN, T::BULK, 64U, 0U) == EC::ARG_ERR);
    ep.fail_cfg = true;
    TEST_ASSERT(Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::ARG_ERR);
    ep.fail_cfg = false;
    TEST_ASSERT(ep.GetState() == State::DISABLED && ep.GetDirection() == Dir::IN &&
                ep.GetAddress() == 1U);
    TEST_ASSERT(Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                ep.GetAddress() == 0x81U &&
                Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::STATE_ERR);
    FakeEndpoint both(EP::EP2, Dir::BOTH, {mem.bytes + 1024U, 1024U});
    TEST_ASSERT(dev.RegisterEp(both) == EC::OK && both.GetDirection() == Dir::BOTH &&
                both.GetAddress() == 2U &&
                Configure(dev, both, Dir::OUT, T::BULK, 64U) == EC::OK &&
                both.GetDirection() == Dir::OUT && both.GetAddress() == 2U);
  }

  static void CheckInAndReturnCodes()
  {
    Rig r(EP::EP1, Dir::IN, 0, false);
    r.Send(5U);
    TEST_ASSERT(r.ep.CallsAre({Hw::START}) && r.ep.Start(0).len == 5U &&
                SeenAre(r.rec, {EC::OK}) && r.rec.At(0).actual == 5U &&
                r.FreeSlots() == 2U);
    for (bool sync : {false, true})
    {
      Rig r2(EP::EP2, Dir::IN, 0, !sync);
      r2.Send(11U, false, 0x11U);
      r2.Send(22U, false, 0x22U);
      if (!sync)
      {
        TEST_ASSERT(r2.ep.CallsAre({Hw::START}) && r2.ep.Start(0).len == 11U);
        r2.Report(11U);
        TEST_ASSERT(r2.ep.CallsAre({Hw::START, Hw::START}) && r2.ep.Start(1).len == 22U);
        r2.Report(22U);
      }
      TEST_ASSERT(SeenAre(r2.rec, {EC::OK, EC::OK}) && r2.rec.At(0).actual == 11U &&
                  r2.rec.At(1).actual == 22U && r2.FreeSlots() == 2U);
    }
    r.Clear();
    r.Send(0U);
    TEST_ASSERT(r.ep.CallsAre({Hw::START}) && r.ep.Start(0).len == 0U &&
                SeenAre(r.rec, {EC::OK}) && r.rec.At(0).actual == 0U);

    Rig rc(EP::EP1, Dir::IN);
    Slot s1 = rc.Borrow(), s2 = rc.Borrow(), extra;
    TEST_ASSERT(
        rc.ep.AcquireSlot(extra) == EC::BUSY &&
        rc.ep.Submit(s1, rc.ep.MaxTransferSize() + 1U, false, false) == EC::SIZE_ERR &&
        rc.ep.ReleaseSlot(s1) == EC::OK && rc.ep.ReleaseSlot(s1) == EC::STATE_ERR &&
        rc.ep.Submit(s1, 10U, false, false) == EC::STATE_ERR &&
        rc.ep.Submit(Slot{}, 10U, false, false) == EC::STATE_ERR &&
        rc.ep.ReleaseSlot(Slot{}) == EC::STATE_ERR &&
        rc.ep.Submit(s2, 10U, false, false) == EC::OK &&
        rc.ep.Submit(s2, 10U, false, false) == EC::STATE_ERR &&
        rc.ep.ReleaseSlot(s2) == EC::STATE_ERR);
    Slot stale = rc.Borrow();
    Close(rc.dev, rc.ep);
    TEST_ASSERT(rc.ep.AcquireSlot(extra) == EC::STATE_ERR &&
                rc.ep.Submit(stale, 10U, false, false) == EC::ABORTED &&
                rc.ep.ReleaseSlot(stale) == EC::STATE_ERR &&
                Configure(rc.dev, rc.ep, Dir::IN, T::BULK, 64U) == EC::OK);
    Slot stale2 = rc.Borrow();
    Close(rc.dev, rc.ep);
    TEST_ASSERT(rc.ep.ReleaseSlot(stale2) == EC::OK &&
                rc.ep.ReleaseSlot(stale2) == EC::STATE_ERR);
    rc.Clear();
    TEST_ASSERT(Configure(rc.dev, rc.ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                Stall(rc.dev, rc.ep) == EC::OK);
    Slot s3 = rc.Borrow();
    TEST_ASSERT(rc.ep.Submit(s3, 8U, false, false) == EC::OK &&
                rc.ep.CallsAre({Hw::CONFIGURE, Hw::STALL}) && rc.rec.seen.empty());
    TEST_ASSERT(ClearStall(rc.dev, rc.ep) == EC::OK && rc.ep.Count(Hw::START) == 1U);
    rc.Report(8U);
    TEST_ASSERT(SeenAre(rc.rec, {EC::OK}));
  }

  static void CheckOutAndZlpPaths()
  {
    Rig r(EP::EP2, Dir::OUT);
    r.rec.release_out = false;
    Slot bad;
    TEST_ASSERT(r.ep.AcquireSlot(bad) == EC::STATE_ERR);
    r.Recv(128U);
    TEST_ASSERT(r.ep.CallsAre({Hw::START}) && r.ep.Start(0).len == 128U);
    r.Report(77U);
    TEST_ASSERT(SeenAre(r.rec, {EC::OK}) && r.rec.At(0).actual == 77U &&
                r.rec.At(0).slot.Valid() &&
                r.ep.Submit(r.rec.At(0).slot, 8U, false, false) == EC::STATE_ERR &&
                r.ep.Receive(64U, false) == EC::OK &&
                r.ep.Receive(64U, false) == EC::BUSY &&
                r.ep.ReleaseSlot(r.rec.At(0).slot) == EC::OK);
    Flush(r.dev, r.ep);
    TEST_ASSERT(r.ep.Receive(64U, false) == EC::OK &&
                r.ep.Receive(64U, false) == EC::OK &&
                r.ep.Receive(64U, false) == EC::BUSY);
    Flush(r.dev, r.ep);
    r.rec.release_out = true;
    TEST_ASSERT(r.ep.Receive(0U, false) == EC::SIZE_ERR &&
                r.ep.Receive(63U, false) == EC::SIZE_ERR &&
                r.ep.Receive(r.ep.MaxTransferSize() + 64U, false) == EC::SIZE_ERR);
    Rig r0(EP::EP0, Dir::OUT);
    TEST_ASSERT(r0.ep.Receive(0U, false) == EC::OK);
    r0.Report(0U);
    r.rec.release_out = false;
    r.Clear();
    r.Recv(64U);
    r.Report(32U);
    Slot held = r.rec.At(0).slot;
    Close(r.dev, r.ep);
    TEST_ASSERT(SeenAre(r0.rec, {EC::OK}) && r.ep.Receive(64U, false) == EC::STATE_ERR &&
                r.ep.ReleaseSlot(held) == EC::OK);

    for (bool sync : {false, true})
    {
      Rig rz(EP::EP1, Dir::IN, 0, !sync);
      rz.Send(128U, true);
      if (!sync)
      {
        rz.Report(128U);
        TEST_ASSERT(rz.ep.Start(1).len == 0U);
        rz.Report(0U);
      }
      TEST_ASSERT(SeenAre(rz.rec, {EC::OK}) && rz.rec.At(0).actual == 128U &&
                  rz.ep.Count(Hw::START) == 2U);
    }
    Rig rnz(EP::EP1, Dir::IN);
    rnz.Send(100U, true);
    rnz.Report(100U);
    TEST_ASSERT(rnz.ep.Count(Hw::START) == 1U && SeenAre(rnz.rec, {EC::OK}));
    rnz.Clear();
    rnz.Send(0U, true);
    rnz.Report(0U);
    TEST_ASSERT(rnz.ep.Count(Hw::START) == 1U && rnz.rec.At(0).actual == 0U);
    rnz.Clear();
    rnz.Send(128U, true);
    rnz.ep.stop_outcomes = {{EC::OK, 64U}};
    Flush(rnz.dev, rnz.ep);
    TEST_ASSERT(SeenAre(rnz.rec, {EC::ABORTED}) && rnz.rec.At(0).actual == 64U);
    for (Ender how : {Ender::CLOSE, Ender::FLUSH, Ender::STALL})
    {
      if (rnz.ep.GetState() != State::IDLE)
        TEST_ASSERT(Configure(rnz.dev, rnz.ep, Dir::IN, T::BULK, 64U) == EC::OK);
      rnz.Clear();
      rnz.Send(128U, true);
      rnz.Report(128U);
      End(rnz.dev, rnz.ep, how);
      TEST_ASSERT(SeenAre(rnz.rec, {EC::ABORTED}) && rnz.rec.At(0).actual == 128U);
      if (how == Ender::STALL) TEST_ASSERT(ClearStall(rnz.dev, rnz.ep) == EC::OK);
    }
    if (rnz.ep.GetState() != State::IDLE)
      TEST_ASSERT(Configure(rnz.dev, rnz.ep, Dir::IN, T::BULK, 64U) == EC::OK);
    for (EC out : {EC::ABORTED, EC::OK, EC::FAILED, EC::OUT_OF_RANGE})
    {
      rnz.Clear();
      rnz.Send(128U, true);
      rnz.Report(128U);
      rnz.ep.stop_outcomes = {{out, 0U}};
      Flush(rnz.dev, rnz.ep);
      TEST_ASSERT(SeenAre(rnz.rec, {out}) && rnz.rec.At(0).actual == 128U);
    }
    rnz.Clear();
    rnz.Send(128U, true);
    rnz.Report(64U, EC::FAILED);
    TEST_ASSERT(rnz.ep.Count(Hw::START) == 1U && SeenAre(rnz.rec, {EC::FAILED}) &&
                rnz.rec.At(0).actual == 64U);
    rnz.Clear();
    rnz.ep.start_errs = {EC::OK, EC::FAILED};
    rnz.Send(128U, true);
    rnz.Report(128U);
    TEST_ASSERT(rnz.ep.Count(Hw::START) == 2U && SeenAre(rnz.rec, {EC::FAILED}));
  }

  static void CheckCloseFlushStallAndStopFail()
  {
    Rig r(EP::EP1, Dir::IN);
    Close(r.dev, r.ep);
    TEST_ASSERT(r.ep.GetState() == State::DISABLED && r.ep.CallsAre({Hw::CLOSE}));
    Close(r.dev, r.ep);
    TEST_ASSERT(r.ep.CallsAre({Hw::CLOSE}));
    using P = std::pair<EC, size_t>;
    for (P p :
         {P{EC::ABORTED, 0U}, P{EC::OK, 32U}, P{EC::FAILED, 8U}, P{EC::OUT_OF_RANGE, 4U}})
    {
      Rig rf(EP::EP1, Dir::IN);
      rf.Send(32U);
      rf.Send(16U);
      rf.ep.stop_outcomes = {{p.first, p.second}};
      Close(rf.dev, rf.ep);
      TEST_ASSERT(rf.ep.CallsAre({Hw::START, Hw::STOP, Hw::CLOSE}) &&
                  rf.ep.GetState() == State::DISABLED &&
                  SeenAre(rf.rec, {p.first, EC::ABORTED}) &&
                  rf.rec.At(0).actual == p.second && rf.rec.At(1).actual == 0U);
    }
    Rig r2(EP::EP1, Dir::IN);
    Flush(r2.dev, r2.ep);
    TEST_ASSERT(r2.ep.calls.empty());
    r2.Send(16U);
    r2.Send(8U);
    Flush(r2.dev, r2.ep);
    TEST_ASSERT(r2.ep.CallsAre({Hw::START, Hw::STOP}) &&
                r2.ep.GetState() == State::IDLE &&
                SeenAre(r2.rec, {EC::ABORTED, EC::ABORTED}) && r2.FreeSlots() == 2U);
    TEST_ASSERT(Stall(r2.dev, r2.ep) == EC::OK && r2.ep.IsStalled() &&
                Stall(r2.dev, r2.ep) == EC::OK && r2.ep.Count(Hw::STALL) == 1U &&
                ClearStall(r2.dev, r2.ep) == EC::OK && !r2.ep.IsStalled() &&
                ClearStall(r2.dev, r2.ep) == EC::OK &&
                r2.ep.Count(Hw::CLEAR_STALL) == 2U);
    r2.Clear();
    r2.Send(12U);
    TEST_ASSERT(ClearStall(r2.dev, r2.ep) == EC::OK &&
                r2.ep.CallsAre({Hw::START, Hw::CLEAR_STALL}) && r2.rec.seen.empty());
    r2.Report(12U);
    TEST_ASSERT(SeenAre(r2.rec, {EC::OK}));
    r2.ep.fail_clr_stall = true;
    TEST_ASSERT(Stall(r2.dev, r2.ep) == EC::OK &&
                ClearStall(r2.dev, r2.ep) == EC::FAILED && r2.ep.IsStalled());
    r2.ep.fail_clr_stall = false;
    TEST_ASSERT(ClearStall(r2.dev, r2.ep) == EC::OK && !r2.ep.IsStalled());

    Rig rout(EP::EP2, Dir::OUT);
    rout.Recv(64U);
    rout.ep.hold_stop = true;
    Flush(rout.dev, rout.ep);
    TEST_ASSERT(rout.ep.CallsAre({Hw::START, Hw::STOP}) &&
                rout.ep.Receive(64U, false) == EC::OK);
    rout.Report(0U, EC::ABORTED);
    TEST_ASSERT(rout.ep.Count(Hw::START) == 2U);

    for (Ender how : {Ender::CLOSE, Ender::FLUSH, Ender::STALL})
      for (bool direct : {false, true})
      {
        Rig rt(EP::EP1, Dir::IN, 0, true, direct);
        rt.Send(16U);
        rt.Pend();
        End(rt.dev, rt.ep, how);
        rt.Report(EC::TIMEOUT);
        TEST_ASSERT(rt.dev.stop_failures == 1U &&
                    Configure(rt.dev, rt.ep, Dir::IN, T::BULK, 64U) == EC::STATE_ERR);
        if (how != Ender::CLOSE) TEST_ASSERT(rt.FreeSlots() == (direct ? 1U : 2U));
        rt.ResetAll();
        TEST_ASSERT(rt.ep.GetState() == State::DISABLED &&
                    Configure(rt.dev, rt.ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                    rt.FreeSlots() == 2U);
      }
  }

  static void CheckCallbacksAndErrors()
  {
    {
      Rig r(EP::EP1, Dir::IN);
      SetGate(r.dev, Gate::CLOSED);
      r.Send(10U);
      r.Send(20U);
      bool once = false;
      r.rec.hook = [&](const Completion&, bool isr)
      {
        if (!std::exchange(once, true)) r.ep.Close(isr);
      };
      TEST_ASSERT(Stall(r.dev, r.ep) == EC::OK && r.ep.GetState() == State::DISABLED &&
                  r.ep.CallsAre({Hw::STALL, Hw::CLOSE}) &&
                  SeenAre(r.rec, {EC::ABORTED, EC::ABORTED}));
    }
    for (bool inf : {false, true})
    {
      Rig r(EP::EP1, Dir::IN);
      if (!inf) SetGate(r.dev, Gate::CLOSED);
      r.Send(10U);
      r.Send(20U);
      EC inner = EC::PENDING;
      std::vector<Completion> reb;
      bool reb_once = false;
      r.rec.hook = [&](const Completion&, bool isr)
      {
        if (std::exchange(reb_once, true))
        {
          return;
        }
        inner = r.ep.Configure({Dir::IN, T::BULK, 64U}, isr);
        r.ep.SetOnComplete(Callback<const Completion&>::Create(
            [](bool, std::vector<Completion>* out, const Completion& c)
            { out->push_back(c); }, &reb));
      };
      Close(r.dev, r.ep);
      TEST_ASSERT(inner == EC::OK && r.ep.GetState() == State::IDLE &&
                  SeenAre(r.rec, {EC::ABORTED, EC::ABORTED}) && reb.empty());
      SetGate(r.dev, Gate::ALL);
      r.Send(5U);
      TEST_ASSERT(r.ep.Count(Hw::START) == (inf ? 2U : 1U));
      r.Report(5U);
      TEST_ASSERT(r.rec.seen.size() == 2U && reb.size() == 1U &&
                  reb[0].result == EC::OK && reb[0].actual == 5U);
    }
    for (Ender how : {Ender::CLOSE, Ender::FLUSH, Ender::STALL})
    {
      Rig r(EP::EP1, Dir::IN);
      r.Send(10U);
      r.Send(20U);
      r.rec.hook = [&](const Completion&, bool isr)
      {
        r.rec.hook = nullptr;
        if (how == Ender::CLOSE)
          r.ep.Close(isr);
        else if (how == Ender::FLUSH)
          r.ep.Flush(isr);
        else
          (void)r.ep.Stall(isr);
      };
      r.Report(10U);
      TEST_ASSERT(r.ep.Count(Hw::START) == 1U && SeenAre(r.rec, {EC::OK, EC::ABORTED}));
    }
    {
      Rig r(EP::EP1, Dir::IN);
      r.Send(10U);
      r.rec.hook = [&](const Completion&, bool isr) { (void)r.ep.Stall(isr); };
      Flush(r.dev, r.ep);
      TEST_ASSERT(r.ep.IsStalled() && r.ep.CallsAre({Hw::START, Hw::STOP, Hw::STALL}));
    }
    {
      Memory mem;
      FakeDevice dev;
      FakeEndpoint a(EP::EP1, Dir::IN, {mem.bytes, 1024U}),
          b(EP::EP2, Dir::IN, {mem.bytes + 1024U, 1024U});
      a.defer_start = true;
      b.defer_start = true;
      TEST_ASSERT(dev.RegisterEp(a) == EC::OK && dev.RegisterEp(b) == EC::OK);
      Recorder rec_a(a), rec_b(b);
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(Configure(dev, a, Dir::IN, T::BULK, 64U) == EC::OK &&
                  Configure(dev, b, Dir::IN, T::BULK, 64U) == EC::OK);
      Slot sa, sb;
      TEST_ASSERT(a.AcquireSlot(sa) == EC::OK &&
                  a.Submit(sa, 8U, false, false) == EC::OK);
      rec_a.hook = [&](const Completion&, bool isr)
      {
        rec_a.hook = nullptr;
        TEST_ASSERT(b.Configure({Dir::IN, T::BULK, 64U}, isr) == EC::STATE_ERR &&
                    b.Stall(isr) == EC::OK && b.ClearStall(isr) == EC::OK &&
                    b.AcquireSlot(sb) == EC::OK &&
                    b.Submit(sb, 8U, false, isr) == EC::OK);
        b.Close(isr);
      };
      dev.RunInOwner([&](bool isr) { a.Report(isr, 8U); });
      TEST_ASSERT(b.GetState() == State::DISABLED && SeenAre(rec_b, {EC::ABORTED}));
    }
    {
      Rig r(EP::EP1, Dir::IN);
      r.Send(32U);
      r.Report(12U, EC::FAILED);
      TEST_ASSERT(SeenAre(r.rec, {EC::FAILED}) && r.rec.At(0).actual == 12U);
      r.Clear();
      r.Send(32U);
      r.Report(32U, EC::OUT_OF_RANGE);
      TEST_ASSERT(SeenAre(r.rec, {EC::OUT_OF_RANGE}) && r.rec.At(0).actual == 32U);
      r.Clear();
      bool called = false;
      r.ep.on_start = [&](FakeEndpoint& self, const HwRequest& req, bool isr)
      {
        if (!called)
        {
          called = true;
          self.Report(isr, req.length, EC::OK);
          TEST_ASSERT(r.rec.seen.empty());
        }
      };
      r.Send(16U);
      r.Send(24U);
      TEST_ASSERT(SeenAre(r.rec, {EC::OK}) && r.ep.Count(Hw::START) == 2U);
      r.ep.on_start = nullptr;
      r.Report(24U);
      TEST_ASSERT(SeenAre(r.rec, {EC::OK, EC::OK}));
    }
    for (bool sync : {false, true})
    {
      Rig r(EP::EP1, Dir::IN, 0, !sync);
      int n = 0;
      r.rec.hook = [&](const Completion&, bool isr)
      {
        if (++n < 3) TEST_ASSERT(r.ep.Submit(r.Borrow(), 8U, false, isr) == EC::OK);
      };
      r.Send(8U);
      if (!sync)
      {
        r.Report(8U);
        r.Report(8U);
        r.Report(8U);
      }
      TEST_ASSERT(r.rec.seen.size() == 3U);
    }
    Rig r(EP::EP1, Dir::IN);
    r.Report(0U, EC::OK);
    TEST_ASSERT(r.rec.seen.empty());
    r.ep.fail_start = true;
    r.Send(8U);
    TEST_ASSERT(SeenAre(r.rec, {EC::FAILED}) && r.FreeSlots() == 2U);
  }

  static void CheckDeviceService()
  {
    Memory mem;
    {
      FakeDevice dev;
      FakeEndpoint ep0(EP::EP0, Dir::IN, {mem.bytes, 512U}),
          ep1(EP::EP1, Dir::IN, {mem.bytes + 512U, 1024U});
      ep0.defer_start = true;
      ep1.defer_start = true;
      TEST_ASSERT(dev.RegisterEp(ep0) == EC::OK && dev.RegisterEp(ep1) == EC::OK &&
                  Configure(dev, ep0, Dir::IN, T::CONTROL, 64U) == EC::OK &&
                  Configure(dev, ep1, Dir::IN, T::BULK, 64U) == EC::OK);
      Slot s0, s1;
      TEST_ASSERT(
          ep0.AcquireSlot(s0) == EC::OK && ep0.Submit(s0, 8U, false, false) == EC::OK &&
          ep1.AcquireSlot(s1) == EC::OK && ep1.Submit(s1, 8U, false, false) == EC::OK &&
          ep0.Count(Hw::START) == 0U && ep1.Count(Hw::START) == 0U);
      SetGate(dev, Gate::EP0);
      TEST_ASSERT(ep0.Count(Hw::START) == 1U && ep1.Count(Hw::START) == 0U);
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(ep1.Count(Hw::START) == 1U);
    }
    {
      FakeDevice dev;
      FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
      ep.defer_start = true;
      TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
      Recorder rec(ep);
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::OK);
      bool fired = false;
      ep.on_start = [&](FakeEndpoint&, const HwRequest&, bool isr)
      {
        TEST_ASSERT(!isr);
        if (!fired)
        {
          fired = true;
          dev.Irq();
          TEST_ASSERT(dev.masked && dev.hw_passes == 0U);
        }
      };
      Slot s;
      TEST_ASSERT(ep.AcquireSlot(s) == EC::OK &&
                  ep.Submit(s, 8U, false, false) == EC::OK && dev.hw_passes == 1U &&
                  !dev.masked && dev.unmask_calls == 1U);
      dev.RunInOwner([&](bool isr) { ep.Report(isr, 8U); });
    }
    for (bool pend : {false, true})
    {
      FakeDevice dev(pend);
      FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
      TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
      ep.check_isr = true;
      ep.expect_isr = pend;
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::OK);
      Slot s;
      TEST_ASSERT(ep.AcquireSlot(s) == EC::OK &&
                  ep.Submit(s, 8U, false, false) == EC::OK);
      if (pend)
      {
        TEST_ASSERT(ep.Count(Hw::START) == 0U);
        dev.Irq();
      }
      TEST_ASSERT(ep.Count(Hw::START) == 1U);
    }
    {
      FakeDevice dev;
      FakeEndpoint e1a(EP::EP1, Dir::IN, {mem.bytes, 512U}),
          e1b(EP::EP1, Dir::IN, {mem.bytes + 512U, 512U}),
          both(EP::EP2, Dir::BOTH, {mem.bytes + 1024U, 512U}),
          e2o(EP::EP2, Dir::OUT, {mem.bytes + 1536U, 512U});
      TEST_ASSERT(dev.RegisterEp(e1a) == EC::OK && dev.RegisterEp(e1a) == EC::FULL &&
                  dev.RegisterEp(e1b) == EC::FULL && dev.RegisterEp(both) == EC::OK &&
                  dev.RegisterEp(e2o) == EC::FULL);
      int fired = 0;
      dev.on_dev_evt = [&](uint32_t evts, bool)
      {
        if ((evts & FakeDevice::DEV_EVT) != 0U && fired++ == 0)
        {
          dev.Request(FakeDevice::DEV_EVT, false);
          dev.Request(FakeDevice::DEV_EVT, false);
        }
      };
      e1a.on_start = [&](FakeEndpoint&, const HwRequest&, bool)
      { dev.order.push_back("ep"); };
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(Configure(dev, e1a, Dir::IN, T::BULK, 64U) == EC::OK);
      dev.order.clear();
      dev.dev_events.clear();
      Slot s;
      TEST_ASSERT(e1a.AcquireSlot(s) == EC::OK &&
                  e1a.Submit(s, 8U, false, false) == EC::OK);
      dev.Request(FakeDevice::DEV_EVT, false);
      dev.Irq();
      TEST_ASSERT(fired == 2 && !dev.order.empty() && dev.order[0] == "ep");
      FakeDevice pdev(true);
      FakeEndpoint pep(EP::EP1, Dir::IN, {mem.bytes + 2048U, 1024U});
      TEST_ASSERT(pdev.RegisterEp(pep) == EC::OK);
      SetGate(pdev, Gate::ALL);
      TEST_ASSERT(Configure(pdev, pep, Dir::IN, T::BULK, 64U) == EC::OK);
      pep.on_start = [&](FakeEndpoint&, const HwRequest&, bool)
      { pdev.order.push_back("ep"); };
      pdev.order.clear();
      TEST_ASSERT(pep.AcquireSlot(s) == EC::OK &&
                  pep.Submit(s, 8U, false, false) == EC::OK);
      pdev.Request(FakeDevice::DEV_EVT, false);
      pdev.Irq();
      TEST_ASSERT((pdev.order == std::vector<std::string>{"hw", "dev", "ep"}));
    }
  }

  class OwnerThreadDev final : public DeviceService
  {
   public:
    std::atomic<bool> hw_line{false};
    std::atomic<bool> masked{false};
    explicit OwnerThreadDev(bool pend)
        : pend_(pend),
          tick_([](void*) { return false; }, [](void* a, EC)
                { static_cast<OwnerThreadDev*>(a)->RequestPoll(true); }, this)
    {
      this->SetDeviceHandler(Callback<uint32_t>::Create(
          [](bool isr, OwnerThreadDev* self, uint32_t evts)
          {
            if ((evts & USER_BIT) != 0U)
            {
              if (auto* j = self->job_.exchange(nullptr, std::memory_order_acq_rel))
              {
                (*j)(isr);
                self->done_.store(true, std::memory_order_release);
              }
            }
            if ((evts & STOP_FAILED_EVENT) != 0U) ++self->stop_failures;
          },
          this));
    }
    void Add(FakeEndpoint& ep)
    {
      eps_.push_back(&ep);
      TEST_ASSERT(this->Register(ep) == EC::OK);
      ep.start_tick = [this](uint32_t bound) -> uint32_t
      {
        const uint32_t now = ticks_.load(std::memory_order_acquire);
        (void)tick_.Start(1U, bound > 1U ? bound : 1U);
        return now;
      };
    }
    void Poll()
    {
      const bool hw = hw_line.exchange(false, std::memory_order_acq_rel);
      const bool pd = pend_line_.exchange(false, std::memory_order_acq_rel);
      if (!masked.load(std::memory_order_acquire) && (hw || pd))
        this->OnControllerInterrupt();
      else
        std::this_thread::yield();
    }
    template <typename Fn>
    void RunInOwner(Fn&& fn)
    {
      std::function<void(bool)> f = std::forward<Fn>(fn);
      done_.store(false, std::memory_order_release);
      job_.store(&f, std::memory_order_release);
      this->Request(USER_BIT, false);
      while (!done_.load(std::memory_order_acquire)) std::this_thread::yield();
    }
    void ServiceHardware(bool isr) override
    {
      const uint32_t cur = ticks_.fetch_add(1U, std::memory_order_relaxed) + 1U;
      for (FakeEndpoint* ep : eps_)
      {
        if (pend_ && ep->stop_pending && ep->tick_stop &&
            cur - ep->tick_start >= ep->quiet_after)
        {
          ep->tick_stop = false;
          ep->Report(isr, 0U, EC::ABORTED);
        }
        ep->FlushLater(isr);
      }
    }
    void MaskInterrupt() override { masked.store(true, std::memory_order_release); }
    void UnmaskInterrupt() override { masked.store(false, std::memory_order_release); }
    bool PendInterrupt() override
    {
      if (!pend_) return false;
      pend_line_.store(true, std::memory_order_release);
      return true;
    }
    void StartIrq()
    {
      stop_irq_.store(false, std::memory_order_release);
      irq_ = std::thread(
          [this]()
          {
            while (!stop_irq_.load(std::memory_order_acquire)) Poll();
          });
    }
    void StopIrq()
    {
      stop_irq_.store(true, std::memory_order_release);
      if (irq_.joinable()) irq_.join();
    }
    static constexpr uint32_t USER_BIT = 1U << 1U;
    uint32_t stop_failures = 0;

   private:
    bool pend_;
    std::atomic<bool> pend_line_{false};
    std::atomic<uint32_t> ticks_{0};
    std::atomic<std::function<void(bool)>*> job_{nullptr};
    std::atomic<bool> done_{false};
    std::atomic<bool> stop_irq_{false};
    std::thread irq_;
    std::vector<FakeEndpoint*> eps_;
    DriverAsyncCondition tick_;
  };

  static void CheckThreadStress()
  {
    for (bool pend : {false, true})
    {
      struct Hdr
      {
        uint32_t th, seq;
      };
      constexpr uint32_t TH = 3U, PER = 250U, TOT = TH * PER;
      Memory mem;
      OwnerThreadDev dev(pend);
      FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 4096U});
      dev.Add(ep);
      dev.StartIrq();
      dev.RunInOwner(
          [&](bool isr)
          {
            dev.SetStartGate(Gate::ALL);
            TEST_ASSERT(ep.Configure({Dir::IN, T::BULK, 64U}, isr) == EC::OK);
          });
      std::atomic<uint32_t> done{0};
      uint32_t starts_isr = 0;
      std::vector<Hdr> order;
      std::vector<Completion> comps;
      ep.on_start = [&](FakeEndpoint& self, const HwRequest& req, bool isr)
      {
        if (isr) ++starts_isr;
        Hdr h{};
        std::memcpy(&h, req.data, sizeof(h));
        order.push_back(h);
        self.Later(req.length, EC::OK);
        dev.hw_line.store(true, std::memory_order_release);
      };
      std::pair<std::vector<Completion>*, std::atomic<uint32_t>*> ctx{&comps, &done};
      ep.SetOnComplete(Callback<const Completion&>::Create(
          [](bool, std::pair<std::vector<Completion>*, std::atomic<uint32_t>*>* p,
             const Completion& c)
          {
            p->first->push_back(c);
            p->second->fetch_add(1U, std::memory_order_release);
          },
          &ctx));
      auto sub_fn = [&](uint32_t t)
      {
        for (uint32_t s = 0; s < PER; ++s)
        {
          Slot sl;
          while (ep.AcquireSlot(sl) == EC::BUSY) std::this_thread::yield();
          Hdr h{t, s};
          std::memcpy(sl.data.addr_, &h, sizeof(h));
          TEST_ASSERT(ep.Submit(sl, sizeof(Hdr) + (s * 7U) % 100U, false, false) ==
                      EC::OK);
        }
      };
      std::thread s0(sub_fn, 0U), s1(sub_fn, 1U), s2(sub_fn, 2U);
      s0.join();
      s1.join();
      s2.join();
      while (done.load(std::memory_order_acquire) < TOT) std::this_thread::yield();
      dev.StopIrq();
      TEST_ASSERT(order.size() == TOT && comps.size() == TOT &&
                  (!pend || starts_isr == TOT));
    }

    for (uint32_t tc = 0; tc < 4U; ++tc)
    {
      const bool pend = (tc & 1U) != 0U, illegal_rebind = (tc & 2U) != 0U;
      Memory mem;
      OwnerThreadDev dev(pend);
      FakeEndpoint ep(EP::EP2, Dir::OUT, {mem.bytes, 1024U});
      dev.Add(ep);
      std::atomic<bool> stop_rx{false};
      dev.StartIrq();
      dev.RunInOwner([&](bool) { dev.SetStartGate(Gate::ALL); });
      struct RxCtx
      {
        FakeEndpoint* ep = nullptr;
        std::atomic<uint32_t> cbs{0}, outside_isr{0}, ok_96{0};
      } rctx{&ep};
      uint32_t starts = 0;
      ep.on_start = [&](FakeEndpoint& self, const HwRequest& req, bool isr)
      {
        const uint16_t mps = self.MaxPacketSize();
        TEST_ASSERT((mps == 32U || mps == 64U) &&
                    (req.length == 64U || (mps == 32U && req.length == 96U)) &&
                    (illegal_rebind || mps == 64U));
        std::memcpy(req.data, &mps, sizeof(mps));
        if ((starts++ & 1U) == 0U) self.Report(isr, req.length, EC::OK);
      };
      ep.SetOnComplete(Callback<const Completion&>::Create(
          [](bool in_isr, RxCtx* p, const Completion& c)
          {
            p->cbs.fetch_add(1U, std::memory_order_relaxed);
            if (!in_isr) p->outside_isr.fetch_add(1U, std::memory_order_relaxed);
            if (c.result == EC::OK)
            {
              uint16_t start_mps = 0U;
              TEST_ASSERT(c.slot.Valid() && c.actual == c.slot.data.size_ &&
                          c.actual >= sizeof(start_mps));
              std::memcpy(&start_mps, c.slot.data.addr_, sizeof(start_mps));
              TEST_ASSERT((start_mps == 32U || start_mps == 64U) &&
                          (c.actual == 64U || (start_mps == 32U && c.actual == 96U)));
              if (c.actual == 96U) p->ok_96.fetch_add(1U, std::memory_order_release);
            }
            else
            {
              TEST_ASSERT(c.result == EC::ABORTED && !c.slot.Valid() && c.actual == 0U);
            }
            if (c.slot.Valid()) TEST_ASSERT(p->ep->ReleaseSlot(c.slot) == EC::OK);
          },
          &rctx));
      if (illegal_rebind)
      {
        dev.RunInOwner(
            [&](bool isr)
            { TEST_ASSERT(ep.Configure({Dir::OUT, T::BULK, 32U}, isr) == EC::OK); });
        TEST_ASSERT(ep.Receive(0U, false) == EC::SIZE_ERR &&
                    ep.Receive(96U, false) == EC::OK);
        while (rctx.ok_96.load(std::memory_order_acquire) != 1U)
          std::this_thread::yield();
        dev.RunInOwner([&](bool isr) { ep.Close(isr); });
        dev.RunInOwner(
            [&](bool isr)
            { TEST_ASSERT(ep.Configure({Dir::OUT, T::BULK, 64U}, isr) == EC::OK); });
        TEST_ASSERT(ep.Receive(96U, false) == EC::SIZE_ERR &&
                    ep.Receive(0U, false) == EC::SIZE_ERR);
        dev.RunInOwner(
            [&](bool isr)
            {
              ep.Close(isr);
              starts = 0U;
              rctx.cbs.store(0U, std::memory_order_relaxed);
              rctx.outside_isr.store(0U, std::memory_order_relaxed);
              rctx.ok_96.store(0U, std::memory_order_relaxed);
            });
      }
      std::atomic<uint32_t> acc{0}, odd{0}, size_err_96{0}, size_err_0{0};
      std::thread rx(
          [&]()
          {
            constexpr size_t SZ[3] = {64U, 96U, 0U};
            for (uint32_t k = 0; !stop_rx.load(std::memory_order_acquire); ++k)
            {
              const size_t sz = illegal_rebind ? SZ[k % 3U] : 64U;
              const EC r = ep.Receive(sz, false);
              if (r == EC::OK)
                acc.fetch_add(1U, std::memory_order_relaxed);
              else if (r == EC::SIZE_ERR)
              {
                TEST_ASSERT(illegal_rebind && (sz == 96U || sz == 0U));
                if (sz == 96U)
                  size_err_96.fetch_add(1U, std::memory_order_relaxed);
                else
                  size_err_0.fetch_add(1U, std::memory_order_relaxed);
              }
              else if (r != EC::BUSY && r != EC::STATE_ERR)
                odd.fetch_add(1U);
            }
          });
      for (uint32_t i = 0; i < 1500U; ++i)
      {
        const uint16_t cfg_mps =
            static_cast<uint16_t>(illegal_rebind && (i & 2U) ? 32U : 64U);
        dev.RunInOwner(
            [&](bool isr)
            {
              if ((i & 1U) == 0U)
                TEST_ASSERT(ep.Configure({Dir::OUT, T::BULK, cfg_mps}, isr) == EC::OK);
              else
                ep.Close(isr);
            });
        std::this_thread::yield();
      }
      stop_rx.store(true, std::memory_order_release);
      rx.join();
      uint32_t final_cbs = 0U, final_out_isr = 0U, final_ok96 = 0U;
      dev.RunInOwner(
          [&](bool isr)
          {
            ep.Close(isr);
            final_cbs = rctx.cbs.load(std::memory_order_relaxed);
            final_out_isr = rctx.outside_isr.load(std::memory_order_relaxed);
            final_ok96 = rctx.ok_96.load(std::memory_order_relaxed);
          });
      TEST_ASSERT(odd.load() == 0U && final_cbs == acc.load() &&
                  (!pend || final_out_isr == 0U) &&
                  (illegal_rebind || (final_ok96 == 0U && size_err_96.load() == 0U &&
                                      size_err_0.load() == 0U)));
      dev.RunInOwner(
          [&](bool isr)
          {
            ep.defer_start = true;
            ep.on_start = nullptr;
            TEST_ASSERT(ep.Configure({Dir::OUT, T::BULK, 64U}, isr) == EC::OK);
          });
      TEST_ASSERT(ep.Receive(64U, false) == EC::OK && ep.Receive(64U, false) == EC::OK &&
                  ep.Receive(64U, false) == EC::BUSY);
      dev.RunInOwner([&](bool isr) { ep.Close(isr); });
      dev.StopIrq();
    }
  }

  enum class Row : uint8_t
  {
    D0,
    I0,
    I1,
    S0,
    S1,
    DP,
    IP,
    SP,
    DF,
    IF,
    SF
  };
  using Bench = Rig;

  static std::unique_ptr<Bench> At(Row row, bool direct)
  {
    auto b = std::make_unique<Bench>(EP::EP1, Dir::IN, 0, true, direct);
    if (row == Row::D0)
    {
      Close(b->dev, b->ep);
      b->Clear();
      return b;
    }
    if (row == Row::S0 || row == Row::S1) TEST_ASSERT(Stall(b->dev, b->ep) == EC::OK);
    if (row != Row::I0 && row != Row::S0) b->Send(20U);
    if (row >= Row::DP) b->Pend();
    if (row == Row::DP || row == Row::DF)
      Close(b->dev, b->ep);
    else if (row == Row::IP || row == Row::IF)
      Flush(b->dev, b->ep);
    else if (row == Row::SP || row == Row::SF)
      TEST_ASSERT(Stall(b->dev, b->ep) == EC::OK);
    if (row >= Row::DF) b->Report(EC::TIMEOUT);
    b->Clear();
    return b;
  }

  static void CheckRowMatrix(bool direct)
  {
    auto d = At(Row::D0, direct);
    Close(d->dev, d->ep);
    Flush(d->dev, d->ep);
    Slot sl;
    TEST_ASSERT(Stall(d->dev, d->ep) == EC::STATE_ERR &&
                ClearStall(d->dev, d->ep) == EC::STATE_ERR &&
                d->ep.AcquireSlot(sl) == EC::STATE_ERR && d->ep.calls.empty());
    d->ResetAll();
    TEST_ASSERT(Configure(d->dev, d->ep, Dir::IN, T::BULK, 64U) == EC::OK);

    for (Row r : {Row::I0, Row::S0})
    {
      const bool stl = (r == Row::S0);
      auto b1 = At(r, direct), b2 = At(r, direct);
      TEST_ASSERT(Configure(b1->dev, b1->ep, Dir::IN, T::BULK, 64U) == EC::STATE_ERR);
      Close(b1->dev, b1->ep);
      TEST_ASSERT(b1->ep.CallsAre({Hw::CLOSE}) && b1->ep.GetState() == State::DISABLED);
      Flush(b2->dev, b2->ep);
      TEST_ASSERT(b2->ep.calls.empty() && b2->ep.IsStalled() == stl);
      b2->ResetAll();
      TEST_ASSERT(b2->ep.CallsAre({Hw::CLOSE}) && b2->ep.GetState() == State::DISABLED);
    }
    auto s1 = At(Row::S1, direct);
    s1->ResetAll();
    TEST_ASSERT(s1->ep.CallsAre({Hw::CLOSE}) && SeenAre(s1->rec, {EC::ABORTED}) &&
                Configure(s1->dev, s1->ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                s1->FreeSlots() == 2U);

    for (Ender how : {Ender::CLOSE, Ender::FLUSH, Ender::STALL})
    {
      auto b = At(Row::I1, direct), p = At(Row::I1, direct), z = At(Row::I0, direct);
      b->ep.stop_outcomes = {{EC::OK, 10U}};
      End(b->dev, b->ep, how);
      TEST_ASSERT(SeenAre(b->rec, {EC::OK}) && b->rec.At(0).actual == 10U);
      p->Pend();
      End(p->dev, p->ep, how);
      TEST_ASSERT(p->ep.CallsAre({Hw::STOP}) && SeenAre(p->rec, {EC::ABORTED}));
      if (how != Ender::CLOSE) TEST_ASSERT(p->FreeSlots() == (direct ? 1U : 2U));
      p->Report(EC::OK, 10U);
      TEST_ASSERT(p->ep.Count(Hw::STOP) == 1U &&
                  (how == Ender::CLOSE || p->FreeSlots() == 2U));
      z->Send(128U, true);
      SetGate(z->dev, Gate::CLOSED);
      z->Report(EC::OK, 128U);
      z->Clear();
      End(z->dev, z->ep, how);
      TEST_ASSERT(SeenAre(z->rec, {EC::ABORTED}) && z->rec.At(0).actual == 128U &&
                  z->ep.Count(Hw::STOP) == 0U);
    }
    auto dp = At(Row::DP, direct);
    TEST_ASSERT(Configure(dp->dev, dp->ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                dp->ep.calls.empty() && dp->FreeSlots() == (direct ? 1U : 2U));
    dp->Send(12U);
    dp->dev.RunInOwner([&](bool) { dp->dev.WatchStops(true); });
    dp->Report(EC::ABORTED);
    TEST_ASSERT(dp->ep.CallsAre({Hw::CLOSE, Hw::CONFIGURE, Hw::START}) &&
                dp->FreeSlots() == 1U && dp->dev.stops_ended == 1U);
    dp->dev.RunInOwner([&](bool) { dp->dev.WatchStops(false); });
    dp->Report(EC::OK, 12U);
    TEST_ASSERT(SeenAre(dp->rec, {EC::OK}));

    for (Row r : {Row::IP, Row::SP})
    {
      auto b = At(r, direct), t = At(r, direct), rs = At(r, direct);
      TEST_ASSERT(ClearStall(b->dev, b->ep) == EC::OK && b->ep.calls.empty());
      b->Send(20U);
      b->Report(EC::OK, 10U);
      t->Send(20U);
      t->Report(EC::TIMEOUT);
      rs->Send(20U);
      rs->ResetAll();
      TEST_ASSERT(b->ep.CallsAre({Hw::CLEAR_STALL, Hw::START}) &&
                  t->dev.stop_failures == 1U && t->ep.IsStalled() == (r == Row::SP) &&
                  rs->ep.CallsAre({Hw::STOP, Hw::CLOSE}) &&
                  SeenAre(rs->rec, {EC::ABORTED}));
    }
    for (Row r : {Row::DF, Row::IF, Row::SF, Row::IP, Row::I1})
    {
      auto b = At(r, direct);
      if (r == Row::IP) b->Send(20U);
      b->Pend();
      b->ResetAll();
      TEST_ASSERT(b->dev.AnyStopPending() &&
                  Configure(b->dev, b->ep, Dir::IN, T::BULK, 64U) == EC::STATE_ERR);
      b->ResetAll();
      TEST_ASSERT(!b->dev.AnyStopPending() &&
                  Configure(b->dev, b->ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                  b->FreeSlots() == 2U);
    }
  }

  static void CheckDeferredAndConfig(bool direct)
  {
    struct Chain
    {
      bool close_first, rebind, end_stall, clear_stall, send;
    };
    for (const Chain& c : std::vector<Chain>{{false, false, false, true, true},
                                             {false, false, true, false, false},
                                             {true, true, false, false, true},
                                             {true, true, true, true, false}})
    {
      Bench b(EP::EP1, Dir::IN, 0, true, direct);
      b.Send(16U);
      b.Pend();
      if (c.close_first)
        Close(b.dev, b.ep);
      else
        Flush(b.dev, b.ep);
      b.Clear();
      if (c.rebind) TEST_ASSERT(Configure(b.dev, b.ep, Dir::IN, T::BULK, 64U) == EC::OK);
      if (c.end_stall) TEST_ASSERT(Stall(b.dev, b.ep) == EC::OK);
      if (c.clear_stall) TEST_ASSERT(ClearStall(b.dev, b.ep) == EC::OK);
      if (c.send && (!c.close_first || c.rebind)) b.Send(12U);
      b.Report(EC::ABORTED);
      TEST_ASSERT(!b.ep.stop_pending);
    }
    {
      Rig r(EP::EP0, Dir::BOTH, 1U, true, direct);
      Close(r.dev, r.ep);
      TEST_ASSERT(Configure(r.dev, r.ep, Dir::IN, T::BULK, 64U) ==
                  (direct ? EC::NO_BUFF : EC::OK));
      if (!direct) Close(r.dev, r.ep);
      TEST_ASSERT(Configure(r.dev, r.ep, Dir::IN, T::CONTROL, 64U) == EC::OK);
      r.Send(16U);
      r.Pend();
      Close(r.dev, r.ep);
      TEST_ASSERT(Configure(r.dev, r.ep, Dir::OUT, T::CONTROL, 32U) == EC::OK &&
                  r.ep.HwCfg().direction == Dir::IN && r.ep.GetDirection() == Dir::OUT &&
                  r.ep.Receive(32U, false) == (direct ? EC::BUSY : EC::OK));
      r.Report(EC::ABORTED);
      TEST_ASSERT(r.ep.HwCfg().direction == Dir::OUT);
      if (direct) TEST_ASSERT(r.ep.Receive(32U, false) == EC::OK);
      r.Report(EC::ABORTED);
    }
    {
      Bench b(EP::EP1, Dir::IN, 0, true, direct);
      size_t acc = 0;
      auto send = [&](size_t len)
      {
        Slot s;
        if (b.ep.AcquireSlot(s) == EC::OK && b.ep.Submit(s, len, false, false) == EC::OK)
          ++acc;
      };
      for (uint32_t i = 0; i < 60U; ++i)
      {
        send(i);
        send(i + 1U);
        const bool p = (i % 2U) == 0U;
        if (p) b.Pend();
        if (i % 5U < 2U)
          Flush(b.dev, b.ep);
        else if (i % 5U == 2U)
          TEST_ASSERT(Stall(b.dev, b.ep) == EC::OK && ClearStall(b.dev, b.ep) == EC::OK);
        else
        {
          Close(b.dev, b.ep);
          TEST_ASSERT(Configure(b.dev, b.ep, Dir::IN, T::BULK, 64U) == EC::OK);
        }
        TEST_ASSERT(b.rec.seen.size() == acc);
        send(i + 2U);
        if (p) b.Report(EC::OK, 1U);
        if (b.ep.busy) b.Report(EC::OK, 1U);
        TEST_ASSERT(b.rec.seen.size() == acc);
      }
      TEST_ASSERT(b.FreeSlots() == 2U);
    }
    {
      Memory mem;
      FakeDevice dev;
      FakeEndpoint e1(EP::EP1, Dir::IN, {mem.bytes, 1024U}),
          e2(EP::EP2, Dir::IN, {mem.bytes + 1024U, 1024U});
      e1.defer_start = true;
      e2.defer_start = true;
      e1.limits.direct_memory = direct;
      e2.limits.direct_memory = direct;
      TEST_ASSERT(dev.RegisterEp(e1) == EC::OK && dev.RegisterEp(e2) == EC::OK);
      SetGate(dev, Gate::ALL);
      TEST_ASSERT(Configure(dev, e1, Dir::IN, T::BULK, 64U) == EC::OK &&
                  Configure(dev, e2, Dir::IN, T::BULK, 64U) == EC::OK);
      Slot s1, s2;
      TEST_ASSERT(
          e1.AcquireSlot(s1) == EC::OK && e1.Submit(s1, 8U, false, false) == EC::OK &&
          e2.AcquireSlot(s2) == EC::OK && e2.Submit(s2, 8U, false, false) == EC::OK);
      e1.stop_outcomes = {{EC::PENDING, 0U}};
      e2.stop_outcomes = {{EC::PENDING, 0U}};
      Flush(dev, e1);
      Close(dev, e2);
      TEST_ASSERT(Configure(dev, e2, Dir::IN, T::BULK, 64U) == EC::OK);
      dev.RunInOwner([&](bool) { dev.WatchStops(true); });
      dev.on_dev_evt = [&](uint32_t evts, bool isr)
      {
        if ((evts & DeviceService::STOP_FAILED_EVENT) != 0U) dev.CloseAllEndpoints(isr);
      };
      dev.RunInOwner([&](bool isr) { e1.Report(isr, 0U, EC::TIMEOUT); });
      TEST_ASSERT(dev.stop_failures == 1U && e1.GetState() == State::DISABLED &&
                  e2.GetState() == State::DISABLED);
    }
  }

  static void CheckTickAndContracts()
  {
    {
      Memory mem;
      OwnerThreadDev dev(true);
      FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
      ep.defer_start = true;
      dev.Add(ep);
      Recorder rec(ep);
      dev.StartIrq();
      dev.RunInOwner(
          [&](bool isr)
          {
            dev.SetStartGate(Gate::ALL);
            TEST_ASSERT(ep.Configure({Dir::IN, T::BULK, 64U}, isr) == EC::OK);
          });
      ep.stop_rule = [&](FakeEndpoint& self) -> StopOutcome
      {
        self.tick_stop = true;
        self.quiet_after = 1U;
        self.tick_start = self.start_tick(2U);
        return {EC::PENDING, 0U};
      };
      Slot s;
      TEST_ASSERT(ep.AcquireSlot(s) == EC::OK &&
                  ep.Submit(s, 8U, false, false) == EC::OK);
      bool started = false;
      while (!started) dev.RunInOwner([&](bool) { started = ep.in_hw == 1U; });
      bool pending = false;
      dev.RunInOwner(
          [&](bool isr)
          {
            ep.Flush(isr);
            pending = ep.stop_pending;
          });
      TEST_ASSERT(pending);
      for (int i = 0; i < 5; ++i) DriverAsyncCondition::OnTick(1U);
      const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      bool done = false;
      while (!done)
      {
        TEST_ASSERT(std::chrono::steady_clock::now() < dl);
        dev.RunInOwner([&](bool) { done = !ep.stop_pending; });
      }
      dev.StopIrq();
    }
    {
      Memory mem;
      FakeDevice dev(true);
      FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
      TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
      dev.PollReq(false);
      dev.Irq();
      TEST_ASSERT(dev.hw_passes == 1U && !dev.masked);
    }
    {
      Rig r(EP::EP1, Dir::IN);
#ifdef LIBXR_DEBUG_BUILD
      EP_FATAL_EXIT(r.dev.PollReq(true));
      EP_FATAL_EXIT(r.ep.Report(false, 0U, EC::PENDING));
      r.Send(8U);
      r.Pend();
      Flush(r.dev, r.ep);
      EP_FATAL_EXIT(r.dev.RunInOwner(
          [&](bool isr)
          {
            r.ep.Report(isr, 0U, EC::TIMEOUT);
            r.ep.Report(isr, 0U, EC::ABORTED);
          }));
#endif
      EP_FATAL_EXIT(
          ({ FakeEndpoint zero(EP::EP3, Dir::IN, {r.mem.bytes + 4096U, 0U}); }));
    }
  }

  static void CheckStopsAgainstThreads(bool direct, bool pend)
  {
    Memory mem;
    OwnerThreadDev dev(pend);
    FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U});
    ep.limits.direct_memory = direct;
    dev.Add(ep);
    const uint8_t* base = mem.bytes;
    std::atomic<bool> stop_tick{false};
    dev.StartIrq();
    std::thread tick(
        [&]()
        {
          while (pend && !stop_tick.load(std::memory_order_acquire))
          {
            DriverAsyncCondition::OnTick(1U);
            std::this_thread::sleep_for(std::chrono::microseconds(20));
          }
        });
    dev.RunInOwner([&](bool) { dev.SetStartGate(Gate::ALL); });
    std::atomic<const uint8_t*> held{nullptr};
    uint32_t starts = 0, stops = 0;
    std::atomic<uint32_t> cbs{0};
    const uint8_t* loaded = nullptr;
    ep.on_start = [&](FakeEndpoint& self, const HwRequest& req, bool isr)
    {
      loaded = req.data;
      if ((starts++ & 1U) == 0U)
        self.Report(isr, req.length, EC::OK);
      else
      {
        self.Later(req.length);
        dev.hw_line.store(true, std::memory_order_release);
      }
    };
    ep.on_stop = [&](FakeEndpoint& self, bool)
    {
      if (direct && self.stop_pending) held.store(loaded, std::memory_order_release);
    };
    ep.on_stop_end = [&]() { held.store(nullptr, std::memory_order_release); };
    ep.stop_rule = [&](FakeEndpoint& self) -> StopOutcome
    {
      const uint32_t k = stops++ % 3U;
      if (k == 0U) return {EC::ABORTED, 0U};
      if (k == 2U && pend)
      {
        self.tick_stop = true;
        self.quiet_after = 1U;
        self.tick_start = self.start_tick(10U);
      }
      else
      {
        self.Later(0U, EC::ABORTED);
        dev.hw_line.store(true, std::memory_order_release);
      }
      return {EC::PENDING, 0U};
    };
    ep.SetOnComplete(Callback<const Completion&>::Create(
        [](bool, std::atomic<uint32_t>* cnt, const Completion&)
        { cnt->fetch_add(1U, std::memory_order_relaxed); }, &cbs));
    EC res = EC::PENDING;
    dev.RunInOwner([&](bool isr) { res = ep.Configure({Dir::IN, T::BULK, 64U}, isr); });
    TEST_ASSERT(res == EC::OK);
    std::atomic<bool> stop{false};
    std::atomic<uint32_t> acc{0}, odd{0}, ready{0};
    std::atomic<int> holders[2] = {};
    auto sub_fn = [&]()
    {
      bool announced = false;
      while (!stop.load(std::memory_order_acquire))
      {
        Slot sl;
        const EC lend = ep.AcquireSlot(sl);
        if (lend != EC::OK)
        {
          if (lend != EC::BUSY && lend != EC::STATE_ERR) odd.fetch_add(1U);
          if (!announced && lend == EC::BUSY)
          {
            announced = true;
            ready.fetch_add(1U, std::memory_order_release);
          }
          std::this_thread::yield();
          continue;
        }
        auto* d = static_cast<uint8_t*>(sl.data.addr_);
        const size_t idx = (d == base) ? 0U : 1U;
        if (holders[idx].exchange(1) != 0 || held.load(std::memory_order_acquire) == d)
          odd.fetch_add(1U);
        holders[idx].store(0);
        const EC sub = ep.Submit(sl, 8U, false, false);
        if (sub == EC::OK)
        {
          acc.fetch_add(1U, std::memory_order_release);
          if (!announced)
          {
            announced = true;
            ready.fetch_add(1U, std::memory_order_release);
          }
        }
        else if (sub != EC::ABORTED)
          odd.fetch_add(1U);
      }
    };
    std::thread s0(sub_fn), s1(sub_fn);
    while (ready.load(std::memory_order_acquire) < 2U ||
           acc.load(std::memory_order_acquire) == 0U)
    {
      std::this_thread::yield();
    }
    for (uint32_t i = 0; i < 600U; ++i)
    {
      dev.RunInOwner(
          [&](bool isr)
          {
            if (i % 6U == 0U || i % 6U == 5U)
              ep.Flush(isr);
            else if (i % 6U == 1U)
              (void)ep.Stall(isr);
            else if (i % 6U == 2U)
              (void)ep.ClearStall(isr);
            else if (i % 6U == 3U)
              ep.Close(isr);
            else
              (void)ep.Configure({Dir::IN, T::BULK, 64U}, isr);
          });
      std::this_thread::yield();
    }
    stop.store(true, std::memory_order_release);
    s0.join();
    s1.join();
    auto drain = [&]()
    {
      const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      bool idle = false;
      while (!idle)
      {
        TEST_ASSERT(std::chrono::steady_clock::now() < dl);
        dev.RunInOwner([&](bool)
                       { idle = !ep.busy && !ep.stop_pending && ep.LaterCount() == 0U; });
      }
    };
    dev.RunInOwner([&](bool isr) { (void)ep.ClearStall(isr); });
    drain();
    dev.RunInOwner([&](bool isr) { ep.Close(isr); });
    drain();
    uint32_t delivered = 0U;
    bool saw_nested = false;
    dev.RunInOwner(
        [&](bool isr)
        {
          delivered = cbs.load(std::memory_order_relaxed);
          saw_nested = ep.nested;
          res = ep.Configure({Dir::IN, T::BULK, 64U}, isr);
        });
    TEST_ASSERT(odd.load() == 0U && acc.load() != 0U && delivered == acc.load() &&
                !saw_nested && res == EC::OK);
    Slot sa, sb;
    TEST_ASSERT(ep.AcquireSlot(sa) == EC::OK && ep.AcquireSlot(sb) == EC::OK &&
                ep.ReleaseSlot(sa) == EC::OK && ep.ReleaseSlot(sb) == EC::OK);
    stop_tick.store(true, std::memory_order_release);
    tick.join();
    dev.StopIrq();
  }

  static void CheckIntervalPackets()
  {
    struct Row
    {
      Speed spd;
      T type;
      uint16_t hw;
      uint8_t hppi;
      uint16_t req;
      uint8_t rppi;
      uint16_t mps;
      uint8_t ppi;
    };
    const Row rows[] = {
        {Speed::HIGH, T::ISOCHRONOUS, 1024, 3, 1024, 3, 1024, 3},
        {Speed::HIGH, T::ISOCHRONOUS, 1024, 3, 600, 3, 600, 2},
        {Speed::HIGH, T::ISOCHRONOUS, 1024, 3, 500, 3, 500, 1},
        {Speed::HIGH, T::INTR, 1024, 2, 1024, 3, 1024, 2},
        {Speed::FULL, T::ISOCHRONOUS, 1023, 3, 1023, 3, 1023, 1},
    };
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 8192U});
    TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
    for (const Row& r : rows)
    {
      SetBusSpeed(dev, r.spd);
      ep.limits.max_packet_size = r.hw;
      ep.limits.max_packets_per_interval = r.hppi;
      const size_t exp_cap = (r.type == T::ISOCHRONOUS)
                                 ? static_cast<size_t>(r.mps) * r.ppi
                                 : (4096U / r.mps * r.mps);
      TEST_ASSERT(Configure(dev, ep, Dir::IN, r.type, r.req, r.rppi) == EC::OK &&
                  ep.MaxPacketSize() == r.mps && ep.PacketsPerInterval() == r.ppi &&
                  ep.MaxTransferSize() == exp_cap);
      Close(dev, ep);
    }
  }

  static void SetLimit(Rig& r, uint8_t lim, Dir d = Dir::IN, bool direct = true)
  {
    r.ep.limits.max_requests = lim;
    r.ep.limits.direct_memory = direct;
    Close(r.dev, r.ep);
    TEST_ASSERT(Configure(r.dev, r.ep, d, T::BULK, 64U) == EC::OK);
  }

  static void CheckPipeInOut(uint8_t slots, uint8_t lim, bool out)
  {
    Rig r(out ? EP::EP2 : EP::EP1, out ? Dir::OUT : Dir::IN, slots);
    SetLimit(r, lim, out ? Dir::OUT : Dir::IN);
    for (size_t i = 0; i < slots; ++i)
    {
      if (out)
        r.Recv(64U);
      else
        r.Send(10U + i, false, static_cast<uint8_t>(0x10U + i));
    }
    TEST_ASSERT(r.ep.Count(Hw::START) == std::min<size_t>(slots, lim));
    for (size_t i = 0; i < slots; ++i)
    {
      r.Report(out ? (32U + i) : (10U + i));
      TEST_ASSERT(r.rec.At(i).actual == (out ? (32U + i) : (10U + i)));
    }
    TEST_ASSERT(r.ep.Count(Hw::START) == slots && r.rec.seen.size() == slots);
    if (out)
    {
      for (size_t i = 0; i < slots; ++i) TEST_ASSERT(r.ep.Receive(64U, false) == EC::OK);
      TEST_ASSERT(r.ep.Receive(64U, false) == EC::BUSY);
    }
    else
      TEST_ASSERT(r.FreeSlots() == slots);
  }

  static void CheckPipeZlp(uint8_t slots, uint8_t lim)
  {
    Rig r(EP::EP1, Dir::IN, slots);
    SetLimit(r, lim);
    r.Send(128U, true);
    for (uint8_t i = 1; i < slots; ++i) r.Send(10U + i * 10U, false);
    TEST_ASSERT(r.ep.Count(Hw::START) == 1U);
    r.Report(128U);
    TEST_ASSERT(r.ep.Count(Hw::START) == 2U && r.ep.Start(1).len == 0U);
    r.Report(0U);
    TEST_ASSERT(SeenAre(r.rec, {EC::OK}) &&
                r.ep.Count(Hw::START) == 2U + std::min<size_t>(slots - 1U, lim));
    for (uint8_t i = 1; i < slots; ++i) r.Report(10U + i * 10U);
    TEST_ASSERT(r.rec.seen.size() == slots);

    // 排在后面的请求欠 ZLP（含 PopAhead 提升与非整包 zlp=true） / Ahead ZLP owed &
    // promote
    if (lim >= 2U)
    {
      Rig rz(EP::EP2, Dir::IN, slots);
      SetLimit(rz, lim);
      rz.Send(20U, false);
      rz.Send(128U, true);
      if (slots > 2U) rz.Send(10U, false);
      TEST_ASSERT(rz.ep.Count(Hw::START) == 2U);
      rz.ep.stop_outcomes = {{EC::OK, 20U}, {EC::OK, 128U}};
      Flush(rz.dev, rz.ep);
      TEST_ASSERT(rz.rec.At(0).result == EC::OK && rz.rec.At(1).result == EC::ABORTED &&
                  rz.rec.At(1).actual == 128U && rz.FreeSlots() == slots);
      rz.Clear();
      rz.Send(20U, false);
      rz.Send(100U, true);
      rz.Report(20U);
      rz.Report(100U);
      rz.Send(20U, false);
      rz.Send(128U, true);
      rz.Report(20U);
      rz.Report(128U);
      rz.Report(0U);
      TEST_ASSERT(SeenAre(rz.rec, {EC::OK, EC::OK, EC::OK, EC::OK}) &&
                  rz.FreeSlots() == slots);
    }
  }

  static void CheckPipeStartFails(uint8_t slots, uint8_t lim)
  {
    Rig r(EP::EP1, Dir::IN, slots);
    SetLimit(r, lim);
    r.ep.start_errs = {EC::OK, EC::FAILED};
    r.Send(10U);
    r.Send(20U);
    if (slots > 2U) r.Send(30U);
    TEST_ASSERT(r.rec.seen.empty());
    r.Report(10U);
    TEST_ASSERT(SeenAre(r.rec, {EC::OK, EC::FAILED}));
    if (slots > 2U)
    {
      r.Report(30U);
      TEST_ASSERT(SeenAre(r.rec, {EC::OK, EC::FAILED, EC::OK}));
    }
    TEST_ASSERT(r.FreeSlots() == slots);
    if (slots > 2U && lim >= 3U)
    {
      Rig r3(EP::EP2, Dir::IN, slots);
      SetLimit(r3, lim);
      r3.ep.start_errs = {EC::OK, EC::OK, EC::FAILED};
      r3.Send(10U);
      r3.Send(20U);
      r3.Send(30U);
      r3.Report(10U);
      r3.Report(20U);
      TEST_ASSERT(SeenAre(r3.rec, {EC::OK, EC::OK, EC::FAILED}) &&
                  r3.FreeSlots() == slots);
    }

    // ahead_failed_ 时立即/挂起 Flush 走 FreeAhead(true) 与 stopped_ahead FAILED
    for (bool pend : {false, true})
    {
      Rig rf(EP::EP2, Dir::IN, slots);
      SetLimit(rf, lim, Dir::IN, true);
      rf.ep.start_errs = {EC::OK, EC::FAILED};
      rf.Send(10U);
      rf.Send(20U);
      if (pend) rf.Pend();
      Flush(rf.dev, rf.ep);
      TEST_ASSERT(SeenAre(rf.rec, {EC::ABORTED, EC::FAILED}));
      if (pend) rf.Report(0U, EC::ABORTED);
      TEST_ASSERT(rf.FreeSlots() == slots);
    }
  }

  static void CheckPipeStops(uint8_t slots, uint8_t lim)
  {
    for (Ender how : {Ender::CLOSE, Ender::FLUSH, Ender::STALL})
      for (Dir d : {Dir::IN, Dir::OUT})
      {
        Rig r(EP::EP1, d, slots);
        SetLimit(r, lim, d);
        for (uint8_t i = 0; i < slots; ++i)
          (d == Dir::IN) ? r.Send(10U + i) : r.Recv(64U);
        if (how == Ender::FLUSH && d == Dir::OUT)
          r.ep.stop_outcomes = {{EC::OK, 10U}, {EC::OK, 20U}};
        End(r.dev, r.ep, how);
        TEST_ASSERT(r.rec.seen.size() == slots &&
                    r.ep.Count(Hw::STOP) == std::min(slots, lim));
        if (how == Ender::FLUSH && d == Dir::OUT)
          TEST_ASSERT(r.rec.At(1).result == EC::ABORTED && r.rec.At(1).actual == 20U);
      }
    for (bool direct : {false, true})
    {
      Rig r(EP::EP1, Dir::IN, slots);
      SetLimit(r, lim, Dir::IN, direct);
      for (uint8_t i = 0; i < slots; ++i) r.Send(10U + i);
      r.Pend();
      Flush(r.dev, r.ep);
      const uint8_t in_hw = std::min(slots, lim);
      TEST_ASSERT(r.rec.seen.size() == slots &&
                  r.FreeSlots() == (direct ? static_cast<size_t>(slots - in_hw) : slots));
      for (uint8_t i = 0; i < in_hw; ++i) r.Report(0U, EC::ABORTED);
      TEST_ASSERT(r.FreeSlots() == slots);
    }
    Rig r(EP::EP1, Dir::IN, slots), rt(EP::EP2, Dir::IN, slots);
    SetLimit(r, lim);
    SetLimit(rt, lim);
    for (uint8_t i = 0; i < slots; ++i)
    {
      r.Send(10U + i);
      rt.Send(10U + i);
    }
    r.Pend();
    rt.Pend();
    Flush(r.dev, r.ep);
    Flush(rt.dev, rt.ep);
    r.Report(0U, EC::FAILED);
    for (uint8_t i = 1; i < std::min(slots, lim); ++i) r.Report(0U, EC::ABORTED);
    rt.Report(0U, EC::TIMEOUT);
    rt.ResetAll();
    TEST_ASSERT(r.FreeSlots() == slots && rt.dev.stop_failures == 1U &&
                Configure(rt.dev, rt.ep, Dir::IN, T::BULK, 64U) == EC::OK &&
                rt.FreeSlots() == slots);
  }

  static void CheckMostAndUnalignedSlots()
  {
    Memory mem;
    FakeDevice dev;
    FakeEndpoint ep(EP::EP1, Dir::IN, {mem.bytes, 1024U * Endpoint::MAX_SLOTS},
                    Endpoint::MAX_SLOTS);
    ep.defer_start = true;
    ep.limits.max_requests = Endpoint::MAX_SLOTS;
    TEST_ASSERT(dev.RegisterEp(ep) == EC::OK);
    Recorder rec(ep);
    SetGate(dev, Gate::ALL);
    TEST_ASSERT(Configure(dev, ep, Dir::IN, T::BULK, 64U) == EC::OK);
    for (uint8_t i = 0; i < Endpoint::MAX_SLOTS; ++i)
    {
      Slot s;
      TEST_ASSERT(ep.AcquireSlot(s) == EC::OK &&
                  ep.Submit(s, 8U + i, false, false) == EC::OK);
    }
    TEST_ASSERT(ep.Count(Hw::START) == Endpoint::MAX_SLOTS);
    for (uint8_t i = 0; i < Endpoint::MAX_SLOTS; ++i)
      dev.RunInOwner([&](bool isr) { ep.Report(isr, 8U + i); });
    FakeEndpoint unal(EP::EP2, Dir::IN, {mem.bytes + 8193U, 199U}, 3U);
    TEST_ASSERT(rec.seen.size() == Endpoint::MAX_SLOTS &&
                dev.RegisterEp(unal) == EC::OK &&
                Configure(dev, unal, Dir::IN, T::BULK, 64U) == EC::OK &&
                unal.MaxPacketSize() == 64U && unal.MaxTransferSize() == 64U);
  }

  static void RunCommonSuite()
  {
    CheckPacketSizes();
    CheckSlotsAndLimits();
    CheckConfigureErrors();
    CheckInAndReturnCodes();
    CheckOutAndZlpPaths();
    CheckCloseFlushStallAndStopFail();
    CheckCallbacksAndErrors();
    CheckDeviceService();
    CheckThreadStress();
    for (bool direct : {false, true})
    {
      CheckRowMatrix(direct);
      CheckDeferredAndConfig(direct);
      CheckStopsAgainstThreads(direct, false);
      CheckStopsAgainstThreads(direct, true);
    }
    CheckTickAndContracts();
    CheckIntervalPackets();
  }

  static void RunSingleRequestSuite()
  {
    RunCommonSuite();
    Rig r(EP::EP1, Dir::IN, 4U);
    Close(r.dev, r.ep);
#ifdef LIBXR_DEBUG_BUILD
    r.ep.limits.max_requests = 4U;
    EP_FATAL_EXIT(Configure(r.dev, r.ep, Dir::IN, T::BULK, 64U));
    r.ep.limits.max_requests = 1U;
#endif
    TEST_ASSERT(Configure(r.dev, r.ep, Dir::IN, T::BULK, 64U) == EC::OK);
    r.Send(8U);
    r.Send(16U);
    TEST_ASSERT(r.ep.Count(Hw::START) == 1U);
    r.Report(8U);
    r.Report(16U);
    TEST_ASSERT(SeenAre(r.rec, {EC::OK, EC::OK}));
  }

  static void RunPipelinedSuite()
  {
    RunCommonSuite();
    for (uint8_t lim : {uint8_t{1U}, uint8_t{2U}, uint8_t{3U}, uint8_t{4U}})
      CheckPipeInOut(4U, lim, false);
    for (uint8_t s : {uint8_t{2U}, uint8_t{4U}})
    {
      const uint8_t lim = (s == 2U) ? 2U : 3U;
      if (s == 2U) CheckPipeInOut(2U, 2U, false);
      CheckPipeInOut(s, lim, true);
      CheckPipeZlp(s, lim);
      CheckPipeStartFails(s, lim);
      CheckPipeStops(s, lim);
    }
    CheckMostAndUnalignedSlots();
  }
};

static_assert(sizeof(SingleEndpoint) < sizeof(PipelinedEndpoint),
              "SingleEndpoint must omit pipelining state");

}  // namespace

void test_usb_ep()
{
  EndpointSuite<PipelinedEndpoint>::RunPipelinedSuite();
  EndpointSuite<SingleEndpoint>::RunSingleRequestSuite();
}
