/**
 * @file test_usb_ep_pool.cpp
 * @brief 端点池假后端测试 / Fake-backend tests of EndpointPool
 */

#include <cstdint>

#include "ep.hpp"
#include "ep_pool.hpp"
#include "test_assert.hpp"
#include "usb_service.hpp"

namespace
{
using namespace LibXR;
using namespace LibXR::USB;
using Cfg = Endpoint::Config;
using Dir = Endpoint::Direction;
using EP = Endpoint::EPNumber;
using Type = Endpoint::Type;

class PoolEp final : public SingleEndpoint
{
 public:
  using Endpoint::HwLimits;
  PoolEp(EP n, Dir a, RawData m, uint8_t s = 0U) : SingleEndpoint(n, a, m, s) {}
  HwLimits limits;
  size_t cfgs = 0U;
  mutable size_t q = 0U;
  mutable Dir qd = Dir::BOTH;
  mutable Type qt = Type::CONTROL;

 protected:
  void ConfigureHardware(const Cfg&) override { ++cfgs; }
  void CloseHardware(bool) override {}
  ErrorCode StartHardware(const HwRequest&, bool) override { return ErrorCode::OK; }
  StopOutcome StopHardware(bool) override { return {ErrorCode::ABORTED, 0U}; }
  ErrorCode StallHardware(bool) override { return ErrorCode::OK; }
  ErrorCode ClearStallHardware(bool) override { return ErrorCode::OK; }
  HwLimits HardwareLimits(Dir d, Type t) const override
  {
    return (++q, qd = d, qt = t, limits);
  }
};

class PoolDev final : public DeviceService
{
 public:
  PoolDev() { SetDeviceHandler(Callback<uint32_t>::Create(OnEv, this)); }
  ErrorCode Op(uint32_t ev, Endpoint* e, Cfg c = {}, Speed s = Speed::FULL)
  {
    return (ep_ = e, c_ = c, spd_ = s, res_ = ErrorCode::PENDING, Request(ev, false),
            res_);
  }

 protected:
  void ServiceHardware(bool) override {}
  void MaskInterrupt() override {}
  void UnmaskInterrupt() override {}

 private:
  static void OnEv(bool isr, PoolDev* d, uint32_t ev)
  {
    if (ev == 1U)
      d->res_ = d->ep_->Configure(d->c_, isr);
    else if (ev == 2U)
      d->ep_->Close(isr);
    else
      d->SetSpeed(d->spd_);
  }
  Endpoint* ep_ = nullptr;
  Cfg c_{};
  Speed spd_ = Speed::FULL;
  ErrorCode res_ = ErrorCode::OK;
};
}  // namespace

void test_usb_ep_pool()
{
  alignas(64) static uint8_t b[6144];
  PoolDev dev, dev2;
  EndpointPool p1, p2;
  const Dir I = Dir::IN, O = Dir::OUT, B = Dir::BOTH;
  RawData r64{b, 64U}, r128{b + 128, 128U}, r256{b + 512, 256U}, r2k{b, 2048U};
  PoolEp ep0_o(EP::EP0, O, r64), in1(EP::EP1, I, r256), in1_d(EP::EP1, I, r128),
      out1(EP::EP1, O, r128), b1(EP::EP1, B, r128), in2(EP::EP2, I, r128),
      b2(EP::EP2, B, r256), out15(EP::EP15, O, r128), lone(EP::EP3, I, r128);
  PoolEp eps[] = {{EP::EP0, I, r64},    {EP::EP1, I, {b + 128, 1024U}},
                  {EP::EP2, B, r128},   {EP::EP3, O, r2k},
                  {EP::EP4, B, r2k},    {EP::EP5, I, {b, sizeof(b)}},
                  {EP::EP6, B, r64, 1U}};
  Endpoint* ep = nullptr;
  auto F = [&](uint8_t a)
  { return p1.FindEndpoint(a, ep) == ErrorCode::OK ? ep : nullptr; };
  auto G = [&](Dir d, int n)
  { return p1.Get(ep, d, static_cast<EP>(n)) == ErrorCode::OK ? ep : nullptr; };
  auto R = [&](Endpoint* p) { return p1.Release(p); };
  TEST_ASSERT(!p1.GetEndpoint0In() && !p1.GetEndpoint0Out() && !F(0x80U) && !F(0U));
  p1.SetEndpoint0(&eps[0], &ep0_o);
  TEST_ASSERT(p1.GetEndpoint0In() == &eps[0] && p1.GetEndpoint0Out() == &ep0_o &&
              F(0x80U) == &eps[0] && F(0U) == &ep0_o && !G(I, 0) &&
              R(&eps[0]) == ErrorCode::NOT_FOUND &&
              p1.Put(nullptr) == ErrorCode::ARG_ERR);
  for (PoolEp* p : {&in1, &out1, &b2, &out15})
    TEST_ASSERT(dev.Register(*p) == ErrorCode::OK && p1.Put(p) == ErrorCode::OK);
  for (PoolEp* d : {&in1_d, &b1, &in2}) TEST_ASSERT(p1.Put(d) == ErrorCode::FULL);
  TEST_ASSERT(!G(I, 3) && !G(O, 0) && !G(B, 1) && !G(I, 255) && G(I, 1) == &in1 &&
              !G(I, 1) && G(O, 1) == &out1 && G(O, 2) == &b2 && !G(I, 2) &&
              G(O, 15) == &out15 && !F(0x81U) && !F(0x90U) && !F(0x82U) && !F(2U) &&
              !F(3U) && !F(0x83U) && F(1U) == &out1);
  TEST_ASSERT(dev.Op(1U, &in1, {I, Type::BULK, 64U}) == ErrorCode::OK &&
              dev.Op(1U, &b2, {I, Type::INTR, 16U}) == ErrorCode::OK &&
              F(0x81U) == &in1 && F(0x82U) == &b2 && !F(2U));
  dev.Op(2U, &in1);
  dev.Op(2U, &b2);
  TEST_ASSERT(!F(0x81U) && dev.Op(1U, &in1, {I, Type::BULK, 64U}) == ErrorCode::OK &&
              F(0x81U) == &in1 && R(nullptr) == ErrorCode::NOT_FOUND &&
              R(&lone) == ErrorCode::NOT_FOUND && R(&in1) == ErrorCode::OK &&
              R(&in1) == ErrorCode::NOT_FOUND && !F(0x81U) &&
              in1.GetState() == Endpoint::State::IDLE && R(&b2) == ErrorCode::OK &&
              G(I, 2) == &b2);

  eps[1].cfgs = 0U;
  eps[3].limits.max_packet_size = 200U;
  eps[1].limits.max_packets_per_interval = 2U;
  eps[4].limits.max_packets_per_interval = eps[5].limits.max_packets_per_interval = 3U;
  for (size_t i = 0; i < 7; ++i)
    TEST_ASSERT(dev2.Register(eps[i]) == ErrorCode::OK &&
                (i == 0 || p2.Put(&eps[i]) == ErrorCode::OK));
  p2.SetEndpoint0(&eps[0], nullptr);
  constexpr uint16_t ANY = UINT16_MAX;
  auto p0 = [&](EP n, Dir d, Type t)
  { return p2.PacketSizeFor(n, {d, t, ANY}, Speed::FULL); };
  auto pi = [&](EP n, Dir d)
  { return p2.PacketsPerIntervalFor(n, {d, Type::ISOCHRONOUS, 1024U, 3U}, Speed::HIGH); };
  TEST_ASSERT(!p0(EP::EP7, I, Type::BULK) && !p0(EP::EP_INVALID, I, Type::BULK) &&
              !p0(EP::EP1, B, Type::BULK) && !pi(EP::EP7, I) && !pi(EP::EP5, O) &&
              pi(EP::EP5, I) == 3U &&
              (eps[2].q = 0U, p0(EP::EP2, O, Type::INTR) == 64U) && eps[2].q == 1U &&
              eps[2].qd == O && eps[2].qt == Type::INTR);
  for (const PoolEp& e : eps) TEST_ASSERT(e.cfgs == 0U);
  size_t ok = 0U, bad = 0U, multi = 0U;
  for (Speed spd : {Speed::LOW, Speed::FULL, Speed::HIGH})
  {
    dev2.Op(3U, nullptr, {}, spd);
    for (PoolEp& e : eps)
      for (Dir d : {I, O})
        for (Type t : {Type::CONTROL, Type::ISOCHRONOUS, Type::BULK, Type::INTR})
          for (uint16_t lim :
               std::initializer_list<uint16_t>{0U, 64U, 200U, 512U, 683U, 1023U, ANY})
            for (uint8_t cnt : {0U, 1U, 2U, 3U})
            {
              const Cfg cfg{d, t, lim, cnt};
              const uint16_t pkt = p2.PacketSizeFor(e.GetNumber(), cfg, spd);
              const uint8_t pkts = p2.PacketsPerIntervalFor(e.GetNumber(), cfg, spd);
              const ErrorCode res = dev2.Op(1U, &e, cfg);
              TEST_ASSERT((pkts == 0U) == (pkt == 0U || cnt == 0U));
              if (pkts == 0U)
              {
                TEST_ASSERT(res != ErrorCode::OK);
                ++bad;
                continue;
              }
              TEST_ASSERT(
                  res == ErrorCode::OK && e.MaxPacketSize() == pkt &&
                  e.PacketsPerInterval() == pkts && pkts <= cnt &&
                  (t != Type::ISOCHRONOUS || e.MaxTransferSize() == size_t{pkts} * pkt));
              multi += (pkts > 1U);
              dev2.Op(2U, &e);
              ++ok;
            }
  }
  TEST_ASSERT(ok > 50U && bad > 50U && multi > 10U);
  dev2.Op(3U, nullptr, {}, Speed::FULL);
  TEST_ASSERT(dev2.Op(1U, &eps[4], {O, Type::BULK, 64U}) == ErrorCode::OK);
  const size_t cfgs = eps[4].cfgs;
  TEST_ASSERT(
      p2.PacketSizeFor(EP::EP4, {I, Type::ISOCHRONOUS, 1023U}, Speed::HIGH) == 1023U &&
      eps[4].cfgs == cfgs && eps[4].GetDirection() == O && eps[4].MaxPacketSize() == 64U);
}
