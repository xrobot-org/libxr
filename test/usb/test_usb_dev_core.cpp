/**
 * @file test_usb_dev_core.cpp
 * @brief 设备核心、组合层与类接口的假后端测试 / Fake-backend tests of DeviceCore,
 *        DeviceComposition, and DeviceClass
 */

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include "fake_usb.hpp"
#include "test_assert.hpp"
#include "usb/device/bos/webusb.hpp"
#include "usb/device/bos/winusb_msos20.hpp"

namespace
{
thread_local bool counting = false;
std::atomic<size_t> allocations{0U};
}  // namespace
void* operator new(std::size_t sz)
{
  if (counting) allocations.fetch_add(1U, std::memory_order_relaxed);
  void* p = std::malloc(sz ? sz : 1U);
  if (!p) throw std::bad_alloc();
  return p;
}
void* operator new[](std::size_t sz) { return ::operator new(sz); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace
{
using namespace FakeUsbTest;
using namespace LibXR::USB;
using CB = LibXR::Callback<const Completion&>;
using CR = LibXR::ConstRawData;
using BosCap = BosCapability;
using CfgList = std::initializer_list<const std::initializer_list<DeviceClass*>>;
using DS = DescriptorStrings;
using EP = Endpoint::EPNumber;
using Dir = Endpoint::Direction;
using Type = Endpoint::Type;

struct Hw : FakeHw
{
  Hw()
  {
    for (FakeEp* e : {&ep1_in, &ep2_out, &ep3_in, &ep4_out}) Add(*e);
  }
  AlignedMemory<1024U> mem[4];
  FakeEp ep1_in{EP::EP1, Dir::IN, {mem[0].bytes, 1024U}},
      ep2_out{EP::EP2, Dir::OUT, {mem[1].bytes, 1024U}},
      ep3_in{EP::EP3, Dir::IN, {mem[2].bytes, 1024U}},
      ep4_out{EP::EP4, Dir::OUT, {mem[3].bytes, 1024U}};
};

std::vector<std::string> log;
void Log(const char* e)
{
  ScopedNoAllocCount q;
  log.emplace_back(e);
}
template <typename T>
void PushQ(std::vector<T>& v, const T& x)
{
  ScopedNoAllocCount q;
  v.push_back(x);
}
size_t CountLog(const char* e) { return size_t(std::count(log.begin(), log.end(), e)); }

class TestClass final : public DeviceClass
{
 public:
  TestClass(EP in = EP::EP1, EP out = EP::EP2, Type it = Type::BULK, const char* nm = 0,
            BosCap* bc = 0, const char* g = 0)
      : in_cb_(CB::Create(OnIn, this)), out_cb_(CB::Create(OnOut, this))
  {
    in_num_ = in, out_num_ = out, in_type_ = it, name_ = nm, bos_cap = bc, guid = g;
  }
  using DeviceClass::RequestService;
  uint8_t InAddr() const { return uint8_t(0x80U | uint8_t(in_num_)); }
  uint8_t OutAddr() const { return uint8_t(out_num_); }
  ErrorCode SendIn(size_t len)
  {
    Endpoint::Slot s;
    ErrorCode r = in->AcquireSlot(s);
    return r == ErrorCode::OK ? in->Submit(s, len, false, false) : r;
  }
  Endpoint *in = nullptr, *out = nullptr;
  ErrorCode bind_res = ErrorCode::OK, data_res = ErrorCode::OK;
  bool bad_c = false, bad_cd = false, has_iad = false;
  const char* guid = nullptr;
  Bytes response, data_seen;
  BosCap* bos_cap = nullptr;
  DeviceFeatureBuilder extra_builder = nullptr;
  const void* extra_payload = nullptr;
  std::vector<Completion> in_done, out_done;
  std::vector<uint8_t> halts;
  std::vector<uint16_t> frames;
  size_t writes = 0, binds = 0, unbinds = 0, services = 0, bos_q = 0, c_itf = 1,
         c_max = 0, reqs = 0, completes = 0, aborts = 0;
  uint16_t last_widx = 0;
  CR bad_cfg{nullptr, 0};
  uint8_t alt = 0, cdesc[4] = {4U, 0x21U, 0xaaU, 0xbbU};
  std::atomic<int>* owner_chk = nullptr;

 protected:
  size_t GetInterfaceCount() const override { return c_itf; }
  bool HasIAD() const override { return has_iad; }
  size_t GetMaxConfigSize() const override { return c_max ? c_max : 23U; }
  ErrorCode WriteDescriptors(const EndpointPool& p, Speed s, uint8_t itf, CR& b) override
  {
    ++writes;
    const uint16_t is = p.PacketSizeFor(in_num_, {Dir::IN, in_type_, 512U}, s),
                   os = p.PacketSizeFor(out_num_, {Dir::OUT, Type::BULK, 512U}, s);
    if (!is || !os) return ErrorCode::NOT_SUPPORT;
    static const uint8_t tmpl[23] = {9, 4, 0, 0, 2, 0xff, 0, 0, 0, 7, 5, 0,
                                     0, 0, 0, 1, 7, 5,    0, 2, 0, 0, 0};
    std::memcpy(desc_, tmpl, 23);
    desc_[2] = itf, desc_[8] = GetInterfaceStringIndex(0), desc_[11] = InAddr(),
    desc_[12] = uint8_t(in_type_), desc_[13] = uint8_t(is), desc_[14] = uint8_t(is >> 8),
    desc_[18] = OutAddr(), desc_[20] = uint8_t(os), desc_[21] = uint8_t(os >> 8);
    return (b = bad_c ? bad_cfg : CR{desc_, 23}, ErrorCode::OK);
  }
  ErrorCode BindEndpoints(EndpointPool& pool, uint8_t, bool isr) override
  {
    ++binds;
    if (pool.Get(in, Dir::IN, in_num_) != ErrorCode::OK)
      return in = 0, ErrorCode::NOT_FOUND;
    if (bind_res != ErrorCode::OK) return bind_res;
    if (pool.Get(out, Dir::OUT, out_num_) != ErrorCode::OK)
      return out = 0, ErrorCode::NOT_FOUND;
    in->SetOnComplete(in_cb_), out->SetOnComplete(out_cb_);
    ErrorCode r = in->Configure({Dir::IN, in_type_, 512U}, isr);
    if (r == ErrorCode::OK) r = out->Configure({Dir::OUT, Type::BULK, 512U}, isr);
    return r != ErrorCode::OK ? r
                              : ((in->MaxPacketSize() != (desc_[13] | desc_[14] << 8U) ||
                                  out->MaxPacketSize() != (desc_[20] | desc_[21] << 8U))
                                     ? ErrorCode::CHECK_ERR
                                     : out->Receive(out->MaxPacketSize(), isr));
  }
  void UnbindEndpoints(EndpointPool& pool, bool isr) override
  {
    ++unbinds;
    for (Endpoint** ep : {&in, &out})
      if (*ep) (*ep)->Close(isr), (void)pool.Release(*ep), *ep = nullptr;
  }
  ErrorCode SetAltSetting(bool, uint8_t, uint8_t v) override
  {
    return v > 1U ? ErrorCode::NOT_SUPPORT : (alt = v, ErrorCode::OK);
  }
  ErrorCode GetAltSetting(uint8_t, uint8_t& v) override { return v = alt, ErrorCode::OK; }
  bool OwnsEndpoint(uint8_t a) const override { return a == InAddr() || a == OutAddr(); }
  const char* GetInterfaceString(size_t) const override { return name_; }
  void CollectDeviceFeatures(const DeviceFeatureCollector& c) const override
  {
    WinUsbMsOs20::ContributeInterfaceGuid(c, guid);
    if (extra_builder) c.Add(extra_builder, extra_payload);
  }
  size_t GetControlReceiveCapacity() const override { return 128U; }
  size_t GetBosCapabilityCount() override { return bos_cap ? 1U : 0U; }
  BosCap* GetBosCapability(size_t i) override { return (++bos_q, i ? 0 : bos_cap); }
  ErrorCode OnGetDescriptor(bool, const SetupPacket& s, CR& d) override
  {
    return (s.wValue >> 8U) != 0x21U
               ? ErrorCode::NOT_SUPPORT
               : (d = bad_cd ? bad_cfg : CR{cdesc, 4}, ErrorCode::OK);
  }
  ErrorCode OnControlRequest(bool, const SetupPacket& s, CR& d) override
  {
    ++reqs, last_widx = s.wIndex;
    if (s.bRequest == 1U) d = {response.data(), response.size()};
    return s.bRequest >= 1U && s.bRequest <= 3U ? ErrorCode::OK : ErrorCode::NOT_SUPPORT;
  }
  ErrorCode OnControlData(bool, const SetupPacket&, CR d) override
  {
    ScopedNoAllocCount q;
    const auto* p = static_cast<const uint8_t*>(d.addr_);
    return (data_seen.assign(p, p + d.size_), data_res);
  }
  void OnControlComplete(bool, const SetupPacket&) override
  {
    ++completes, Log("complete");
  }
  void OnControlAbort(bool, const SetupPacket&) override { ++aborts; }
  void OnService(bool) override
  {
    if (owner_chk) TEST_ASSERT(!owner_chk->fetch_add(1));
    ++services;
    if (owner_chk) owner_chk->fetch_sub(1);
  }
  void OnHaltCleared(bool, uint8_t a) override { PushQ(halts, a); }
  void OnStartOfFrame(bool, uint16_t f, uint8_t) override
  {
    if (owner_chk) TEST_ASSERT(!owner_chk->fetch_add(1));
    PushQ(frames, f);
    if (owner_chk) owner_chk->fetch_sub(1);
  }

 private:
  static void OnIn(bool, TestClass* s, const Completion& c) { PushQ(s->in_done, c); }
  static void OnOut(bool, TestClass* s, const Completion& c)
  {
    PushQ(s->out_done, c);
    if (c.slot.Valid()) (void)s->out->ReleaseSlot(c.slot);
  }
  CB in_cb_, out_cb_;
  EP in_num_, out_num_;
  Type in_type_;
  const char* name_;
  uint8_t desc_[23] = {};
};

struct DevCoreUsb final : FakeUsbTest::FakeUsb
{
  using P0 = DeviceDescriptor::PacketSize0;
  DevCoreUsb(Hw& hw, const CfgList& cfgs, Speed spd = Speed::FULL,
             USBSpec spec = USBSpec::USB_2_0, P0 ep0 = P0::SIZE_64, TestClass* c = 0)
      : FakeUsbTest::FakeUsb(hw, cfgs, spd, ep0, spec), cls_ptr(c)
  {
    on_log = [this](const char* e)
    {
      if (log_ctrl || e[0] != 'c' || e[4] != '-') Log(e);
    };
  }
  using DeviceService::NotifyStopFailed;
  void Trig() { Request(DeviceService::LIFECYCLE_EVENT, false); }
  bool PendInterrupt() override { return defer_svc; }
  bool CanAttach() const override { return can_attach; }
  void StartController(bool isr) override
  {
    if (in_halt.load() || in_start.exchange(1U)) overlap.store(1U);
    FakeUsbTest::FakeUsb::StartController(isr);
    starts.fetch_add(1U);
    if (log_ctrl) Log("ctrl-start");
    in_start.store(0U);
  }
  HaltResult HaltController(bool isr) override
  {
    if (in_start.load() || in_halt.exchange(1U)) overlap.store(1U);
    halts.fetch_add(1U);
    if (cap_ub && cls_ptr) ub_at_halt = cls_ptr->unbinds, cap_ub = false;
    const HaltResult r =
        fail_halt ? HaltResult::FAULT : FakeUsbTest::FakeUsb::HaltController(isr);
    if (log_ctrl) Log("ctrl-halt");
    in_halt.store(0U);
    return r;
  }
  TestClass* cls_ptr = nullptr;
  std::atomic<uint32_t> starts{0U}, halts{0U}, in_start{0U}, in_halt{0U}, overlap{0U};
  size_t ub_at_halt = 99U;
  bool can_attach = true, fail_halt = false, log_ctrl = true, defer_svc = false,
       cap_ub = false;
};
using FakeUsb = DevCoreUsb;
const SetupPacket GET_CFG{0x80U, 8U, 0U, 0U, 1U}, GET_DEV{0x80U, 6U, 0x0100U, 0U, 18U};
SetupPacket SetCfg(uint16_t v) { return Make(0U, 9U, v, 0U, 0U); }
SetupPacket ClsIn(uint16_t l) { return Make(0xA1U, 1U, 0U, 0U, l); }
SetupPacket ClsOut(uint16_t l) { return Make(0x21U, 2U, 0U, 0U, l); }
void Boot(FakeUsb& d, Speed s = Speed::FULL) { d.Init(false), d.Reset(s); }
void Enumerate(FakeUsb& d, Hw& hw, Speed spd = Speed::FULL)
{
  d.Reset(spd);
  TEST_ASSERT(d.Inited());
  (void)GetDescriptor(d, hw, 1U, 0U, 64U);
  ControlNone(d, hw, Make(0U, 5U, 7U, 0U, 0U)), ControlNone(d, hw, SetCfg(1U));
}
void AbortEp(FakeUsb& d, FakeEp& ep)
{
  ep.stuck = false, d.Irq([&ep](bool isr) { ep.Done(isr, 0U, ErrorCode::ABORTED); });
}
struct CfgFix
{
  explicit CfgFix(bool e = true, Speed s = Speed::FULL, USBSpec u = USBSpec::USB_2_0,
                  BosCap* bc = 0, const char* g = 0)
      : cls(EP::EP1, EP::EP2, Type::BULK, 0, bc, g),
        dev(hw, {{&cls}}, s, u, DevCoreUsb::P0::SIZE_64, &cls)
  {
    if (e) dev.Init(false), Enumerate(dev, hw, s);
  }
  Hw hw;
  TestClass cls;
  FakeUsb dev;
};
Bytes GD(FakeUsb& d, Hw& h, uint8_t t, uint8_t i = 0, uint16_t l = 255, uint16_t g = 0)
{
  return GetDescriptor(d, h, t, i, l, g);
}
size_t GDS(FakeUsb& d, Hw& h, uint8_t t) { return GD(d, h, t).size(); }
Bytes CI(FakeUsb& d, Hw& h, SetupPacket s) { return ControlIn(d, h, s); }
uint8_t GC(FakeUsb& d, Hw& h) { return GetConfiguration(d, h); }
void CN(FakeUsb& d, Hw& h, SetupPacket s) { ControlNone(d, h, s); }
void RefList(FakeUsb& d, Hw& h, std::initializer_list<SetupPacket> ss)
{
  for (auto s : ss) Refused(d, h, s);
}
constexpr const char* GUID = "{01234567-89AB-CDEF-0123-456789ABCDEF}";

void TestEnumStandardAndHs()
{
  Hw hw;
  TestClass cls(EP::EP1, EP::EP2, Type::BULK, "Test");
  FakeUsb dev(hw, {{&cls}});
  TEST_ASSERT(!dev.Inited() && !hw.in0.configures);
  dev.Reset();
  TEST_ASSERT(!dev.Inited() && !dev.ready);
  Boot(dev);
  TEST_ASSERT(dev.Inited() && dev.ready == 2U && hw.in0.MaxPacketSize() == 64U &&
              hw.in0.closes == 1U);
  Bytes d = GD(dev, hw, 1U, 0U, 64U);
  CN(dev, hw, Make(0U, 5U, 7U, 0U, 0U));
  Bytes cfg = GD(dev, hw, 2U);
  TEST_ASSERT(CI(dev, hw, Make(0x80U, 0U, 0U, 0U, 2U)) == (Bytes{0U, 0U}) &&
              CI(dev, hw, Make(0x82U, 0U, 0U, 0x80U, 2U)) == (Bytes{0U, 0U}));
  TEST_ASSERT(d.size() == 18U && d[7] == 64U && d[17] == 1U &&
              GD(dev, hw, 1U, 0U, 8U).size() == 8U && dev.addresses.size() == 2U &&
              dev.addresses[0].second == DeviceCore::AddressStage::BEFORE_STATUS &&
              dev.addresses[1].second == DeviceCore::AddressStage::STATUS_COMPLETE);
  TEST_ASSERT(GD(dev, hw, 2U, 0U, 9U).size() == 9U && cfg.size() == 32U &&
              cfg[17] == 4U && cfg[22] == 64U && !cls.binds && cls.writes == 2U);
  TEST_ASSERT(GDS(dev, hw, 3U) == 4U && GD(dev, hw, 3U, 2U, 255U, 0x0409U)[2] == 'C' &&
              GD(dev, hw, 3U, 4U, 255U, 0x0409U)[8] == 't' && !GC(dev, hw));
  RefList(dev, hw,
          {{0x81, 0, 0, 0, 2},
           {0x82, 0, 0, 0x81, 2},
           {0x81, 10, 0, 0, 1},
           {0x80, 6, 0x0304, 0x0804, 255},
           {0x80, 6, 0x0305, 0x0409, 255}});
  CN(dev, hw, SetCfg(1U));
  TEST_ASSERT(cls.binds == 1U && cls.writes == 3U && hw.ep2_out.inflight &&
              GC(dev, hw) == 1U && cls.SendIn(10U) == ErrorCode::OK);
  CN(dev, hw, SetCfg(1U));
  TEST_ASSERT(cls.unbinds == 1U && cls.binds == 2U &&
              cls.in_done[0].result == ErrorCode::ABORTED);
  CN(dev, hw, SetCfg(0U));
  TEST_ASSERT(cls.unbinds == 2U && !GC(dev, hw) &&
              hw.ep1_in.GetState() == Endpoint::State::DISABLED);
  CN(dev, hw, SetCfg(1U));
  for (SetupPacket s : {Make(0x80U, 0U, 0U, 0U, 2U), Make(0x81U, 0U, 0U, 0U, 2U),
                        Make(0x82U, 0U, 0U, 0x81U, 2U)})
    TEST_ASSERT((CI(dev, hw, s) == Bytes{0U, 0U}));
  CN(dev, hw, Make(2U, 3U, 0U, 2U, 0U));
  TEST_ASSERT(hw.ep2_out.IsStalled() && !hw.ep2_out.inflight &&
              cls.out_done.back().result == ErrorCode::ABORTED &&
              CI(dev, hw, Make(0x82U, 0U, 0U, 2U, 2U)) == (Bytes{1U, 0U}));
  for (SetupPacket s :
       {Make(2U, 1U, 0U, 2U, 0U), Make(2U, 1U, 0U, 0x81U, 0U), Make(1U, 11U, 1U, 0U, 0U)})
    CN(dev, hw, s);
  TEST_ASSERT(!hw.ep2_out.IsStalled() &&
              CI(dev, hw, Make(0x82U, 0U, 0U, 2U, 2U)) == (Bytes{0U, 0U}) &&
              (cls.halts == std::vector<uint8_t>{2U, 0x81U}) &&
              CI(dev, hw, Make(0x81U, 10U, 0U, 0U, 1U)) == Bytes{1U} &&
              CI(dev, hw, Make(0x81U, 6U, 0x2100U, 0U, 64U)) ==
                  (Bytes{4U, 0x21U, 0xaaU, 0xbbU}));
  RefList(dev, hw,
          {{0x81, 0, 0, 1, 2},       {0x82, 0, 0, 0x83, 2},    {0x80, 0, 0, 0, 1},
           {0x83, 0, 0, 0, 2},       {2, 3, 0, 0x80, 0},       {2, 3, 0, 0x83, 0},
           {0, 3, 1, 0, 0},          {0, 1, 1, 0, 0},          {0, 3, 2, 0x0100, 0},
           {1, 3, 0, 0, 0},          {1, 11, 2, 0, 0},         {1, 11, 0, 1, 0},
           {0x81, 10, 0, 1, 1},      {0, 5, 3, 0, 0},          {0, 9, 2, 0, 0},
           {0, 7, 0x0100, 0, 18},    {0x82, 12, 0, 0x81, 2},   {0, 2, 0, 0, 0},
           {0, 6, 0x0100, 0, 18},    {0x81, 6, 0x2200, 0, 64}, {0x80, 6, 0x2100, 0, 64},
           {0x80, 6, 0x0101, 0, 18}, {0x80, 6, 0x0201, 0, 9},  {0x80, 6, 0x0600, 0, 10},
           {0x80, 6, 0x0700, 0, 9},  {0x80, 6, 0x0F00, 0, 5},  {0x80, 6, 0x0100, 0, 0},
           {0xA0, 1, 0, 0, 4},       {0xC0, 0x33, 0, 0, 4},    {0xE1, 1, 0, 0, 4}});
  const size_t clr = hw.in0.clears;
  TEST_ASSERT(!cls.reqs && GC(dev, hw) == 1U && hw.in0.clears == clr + 1U);
  CfgFix hfx(false, Speed::HIGH, USBSpec::USB_2_1, nullptr, GUID);
  Boot(hfx.dev, Speed::HIGH);
  TEST_ASSERT(GD(hfx.dev, hfx.hw, 2U)[23] == 2U && GD(hfx.dev, hfx.hw, 7U)[22] == 64U &&
              GD(hfx.dev, hfx.hw, 6U, 0U, 10U)[8] == 1U);
  hfx.dev.Reset(Speed::FULL);
  Bytes bos = GD(hfx.dev, hfx.hw, 15U),
        set = CI(hfx.dev, hfx.hw, Make(0xC0U, bos[31], 0U, 7U, 0xffU));
  TEST_ASSERT(GD(hfx.dev, hfx.hw, 7U)[23] == 2U && bos.size() == 40U &&
              set.size() == 0x00A2U && set[12] == 3U);
  Enumerate(hfx.dev, hfx.hw, Speed::HIGH);
  TEST_ASSERT(hfx.hw.ep1_in.MaxPacketSize() == 512U &&
              hfx.hw.ep2_out.LastLength() == 512U);
}

void TestControlAndSetupReplace()
{
  CfgFix fx;
  auto& [hw, cls, dev] = fx;
  struct CtrlInCase
  {
    size_t resp_len;
    size_t req_len;
    size_t count;
    size_t exp[3];
  };
  for (const CtrlInCase& c : {CtrlInCase{150U, 200U, 3U, {64U, 64U, 22U}},
                              CtrlInCase{128U, 255U, 3U, {64U, 64U, 0U}},
                              CtrlInCase{128U, 128U, 2U, {64U, 64U, 0U}},
                              CtrlInCase{0U, 16U, 1U, {0U, 0U, 0U}}})
  {
    cls.response.assign(c.resp_len, uint8_t(c.req_len));
    std::vector<size_t> lens;
    TEST_ASSERT(ControlIn(dev, hw, ClsIn(uint16_t(c.req_len)), &lens) == cls.response &&
                lens.size() == c.count && std::equal(lens.begin(), lens.end(), c.exp));
  }
  Bytes data(100U, 0x5AU);
  ControlOut(dev, hw, ClsOut(100U), data);
  TEST_ASSERT(cls.data_seen == data && cls.completes == 5U);
  auto ho = [&](uint16_t l, size_t n, uint8_t b)
  {
    dev.Setup(ClsOut(l));
    dev.Irq([&](bool isr) { hw.out0.HostSends(isr, Bytes(n, b)); });
  };
  ho(100U, 64U, 1U), dev.Irq([&hw](bool isr) { hw.out0.HostSends(isr, Bytes(10U, 2U)); });
  TEST_ASSERT(cls.data_seen.size() == 74U && !hw.in0.LastLength());
  InDone(dev, hw);
  CN(dev, hw, Make(0x21U, 3U, 0U, 0U, 0U)), CN(dev, hw, Make(0x22U, 3U, 0U, 0x81U, 0U));
  TEST_ASSERT(cls.completes == 8U && cls.last_widx == 0x81U);
  Refused(dev, hw, Make(0x21U, 9U, 0U, 0U, 0U)), cls.data_res = ErrorCode::FAILED,
                                                 ho(8U, 8U, 3U);
  TEST_ASSERT(Stalled(hw) && cls.aborts == 1U);
  cls.data_res = ErrorCode::OK, Refused(dev, hw, ClsOut(129U)),
  CN(dev, hw, Make(0x21U, 3U, 0U, 0U, 0U));
  TEST_ASSERT(cls.aborts == 2U && cls.completes == 9U);
  cls.response.assign(150U, 0x11U);
  auto rep = [&](FakeEp* ep)
  {
    const size_t ab = cls.aborts, cp = cls.completes, rd = dev.ready,
                 sp = ep ? ep->stops : 0U;
    TEST_ASSERT(GC(dev, hw) == 1U && cls.aborts == ab + 1U && cls.completes == cp &&
                dev.ready == rd + 1U && (!ep || ep->stops == sp + 1U));
  };
  dev.Setup(ClsIn(200U)), rep(&hw.in0), dev.Setup(ClsIn(200U)), (void)TakeIn(dev, hw),
      rep(&hw.out0);
  cls.data_seen.clear(), ho(100U, 64U, 1U), rep(nullptr);
  TEST_ASSERT(cls.data_seen.empty());
  ho(8U, 8U, 1U), rep(nullptr), Refused(dev, hw, Make(0x21U, 9U, 0U, 0U, 0U));
  const size_t ic = hw.in0.clears, oc = hw.out0.clears, rd = dev.ready, ab = cls.aborts;
  TEST_ASSERT(GC(dev, hw) == 1U && hw.in0.clears == ic + 1U && hw.out0.clears == oc + 1U);
  dev.Setup(Make(0x80U, 6U, 0x0200U, 0U, 255U));
  TEST_ASSERT(GC(dev, hw) == 1U && dev.ready == rd + 2U && cls.aborts == ab);
}

void TestResetSuspendBindAndStopFail()
{
  for (bool disc : {false, true})
    for (int st = 0; st < 5; ++st)
    {
      CfgFix fx(st > 0);
      auto& [hw, cls, dev] = fx;
      cls.response.assign(150U, 1U);
      if (st == 2) dev.Setup(ClsIn(200U));
      if (st >= 3)
        TEST_ASSERT(cls.SendIn(64U) == ErrorCode::OK && cls.SendIn(32U) == ErrorCode::OK);
      if (st == 4) dev.Suspend();
      const size_t ub = cls.unbinds, rd = dev.ready;
      const bool cfg = st > 0;
      disc ? dev.Disconnect() : dev.Reset();
      TEST_ASSERT(dev.Inited() == (!disc && cfg) && (disc || dev.ready == rd + cfg) &&
                  cls.unbinds == ub + cfg && cls.aborts == (st == 2));
      for (FakeEp* ep : hw.All()) TEST_ASSERT(!ep->inflight);
      if (st >= 3)
        TEST_ASSERT(cls.in_done.size() == 2U &&
                    cls.out_done.back().result == ErrorCode::ABORTED);
      if (disc)
      {
        dev.Reset();
        TEST_ASSERT(dev.Inited() == cfg);
      }
      if (cfg)
      {
        TEST_ASSERT(!GC(dev, hw));
        CN(dev, hw, SetCfg(1U));
        TEST_ASSERT(hw.ep2_out.inflight);
      }
    }
  {
    CfgFix fx;
    auto& [hw, cls, dev] = fx;
    dev.Deinit(false), dev.Reset(), dev.Setup(GET_CFG);
    TEST_ASSERT(!dev.Inited() && !hw.in0.inflight && cls.unbinds == 1U);
    dev.Init(false), dev.Init(false), cls.RequestService(false), dev.Reset(), dev.Sof(5U);
    TEST_ASSERT(dev.Inited() && hw.in0.configures == 4U && cls.services == 1U &&
                cls.frames.empty());
    Enumerate(dev, hw);
    dev.Sof(6U), dev.Sof(0xffffU);
    TEST_ASSERT(cls.frames == (std::vector<uint16_t>{6U, 0xffffU}) &&
                cls.SendIn(10U) == ErrorCode::OK);
    dev.Suspend();
    dev.Irq([&hw](bool isr) { hw.ep1_in.Done(isr, 10U); });
    const size_t st = hw.ep1_in.starts.size();
    TEST_ASSERT(cls.SendIn(20U) == ErrorCode::OK && hw.ep1_in.starts.size() == st);
    cls.RequestService(false), dev.Resume();
    TEST_ASSERT(hw.ep1_in.starts.size() == st + 1U && GC(dev, hw) == 1U);
    dev.Suspend(), dev.Setup(GET_CFG);
    TEST_ASSERT(!hw.in0.inflight);
    dev.Resume(), (void)TakeIn(dev, hw), StatusOut(dev, hw);
    Hw hw1, hw2;
    TestClass first, second(EP::EP3, EP::EP4), missing(EP::EP5, EP::EP2);
    second.bind_res = ErrorCode::FAILED;
    FakeUsb bdev(hw1, {{&first, &second}}), dev2(hw2, {{&missing}});
    Boot(bdev), Refused(bdev, hw1, SetCfg(1U));
    TEST_ASSERT(first.binds == 1U && first.unbinds == 1U && second.unbinds == 1U &&
                !GC(bdev, hw1));
    Refused(bdev, hw1, Make(0x82U, 0U, 0U, 0x81U, 2U)), second.bind_res = ErrorCode::OK;
    CN(bdev, hw1, SetCfg(1U));
    TEST_ASSERT(GC(bdev, hw1) == 1U && hw1.ep4_out.inflight);
    Boot(dev2), RefList(dev2, hw2, {{0x80U, 6U, 0x0200U, 0U, 255U}, SetCfg(1U)});
    TEST_ASSERT(!missing.binds);
  }
  {
    CfgFix fx;
    auto& [hw, cls, dev] = fx;
    log.clear();
    for (bool ep0 : {false, true})
    {
      cls.response.assign(150U, 1U);
      if (ep0) dev.Setup(ClsIn(200U));
      FakeEp& ep = ep0 ? hw.in0 : hw.ep2_out;
      ep.stuck = true, dev.Setup(ep0 ? GET_CFG : Make(2U, 3U, 0U, 2U, 0U));
      dev.Irq([&](bool isr) { ep.TimedOut(isr); });
      TEST_ASSERT(dev.resets == 1U + ep0 && !dev.Inited() &&
                  (ep0 || CountLog("controller-reset") == 1U));
      ep.stuck = false, dev.Start(false), Enumerate(dev, hw);
    }
    FakeEp& o2 = hw.ep2_out;
    o2.stuck = true;
    const size_t cl = o2.closes, cf = o2.configures, st = o2.starts.size();
    dev.Reset(), CN(dev, hw, SetCfg(1U)), AbortEp(dev, o2);
    TEST_ASSERT(o2.closes == cl + 1U && o2.configures == cf + 1U &&
                o2.starts.size() == st + 1U);
    o2.stuck = true, dev.Stop(false);
    const size_t ep0_cf = hw.in0.configures;
    dev.Reset();
    TEST_ASSERT(!dev.Inited() && hw.in0.configures == ep0_cf);
    AbortEp(dev, o2);
    TEST_ASSERT(!dev.Inited() && hw.in0.GetState() == Endpoint::State::DISABLED);
    dev.Start(false), dev.Reset();
    TEST_ASSERT(dev.Inited() && hw.in0.GetState() == Endpoint::State::IDLE);
  }
}

void TestFourStateLifecycle()
{
  for (bool rs : {false, true})
  {
    CfgFix fx;
    auto& d = fx.dev;
    log.clear(), fx.hw.ep2_out.stuck = true, d.Stop(false), d.Start(false);
    rs ? d.Stop(false) : d.Start(false);
    AbortEp(d, fx.hw.ep2_out);
    if (rs) d.Stop(false);
    TEST_ASSERT(
        d.halts == 1U && d.starts == !rs &&
        (rs || (log[log.size() - 2U] == "ctrl-halt" && log.back() == "ctrl-start")));
  }
  {
    CfgFix fx(false);
    auto& d = fx.dev;
    d.Init(false), d.Trig();
    TEST_ASSERT(d.Inited() && !d.starts && !d.halts);
    Enumerate(d, fx.hw);
    for (bool tw : {false, true})
    {
      d.defer_svc = true, d.Stop(false), d.Start(false);
      if (tw) d.Stop(false);
      d.defer_svc = false, d.Fire();
      if (!tw) TEST_ASSERT(!d.halts && d.starts == 1U);
    }
    d.Init(false), d.Trig();
    TEST_ASSERT(d.halts == 1U && d.Inited());
    d.Stop(false), d.can_attach = false, d.Start(false), d.Trig();
    TEST_ASSERT(!d.Inited() && d.halts == 2U && d.starts == 1U);
    d.can_attach = true, d.Trig();
    TEST_ASSERT(d.starts == 2U);
    LibXR::SerializedService svc;
    size_t c = 0U;
    svc.Publish(4U);
    TEST_ASSERT(
        svc.Claim(false, [&](uint32_t ev, bool) { TEST_ASSERT(ev == 4U && !c++); }) &&
        !svc.Claim(false, [&](uint32_t, bool) { ++c; }) && c == 1U);
  }
  for (bool ep0 : {false, true})
  {
    CfgFix fx;
    auto& [hw, cls, d] = fx;
    d.Start(false), cls.response.assign(150U, 1U);
    if (ep0) d.Setup(ClsIn(200U));
    FakeEp& tgt = ep0 ? hw.in0 : hw.ep2_out;
    const size_t cl = tgt.closes;
    tgt.stuck = true, d.fail_halt = true,
    d.Setup(ep0 ? GET_CFG : Make(2U, 3U, 0U, 2U, 0U));
    d.defer_svc = true, cls.RequestService(false), d.defer_svc = false;
    d.Irq([&](bool isr) { tgt.TimedOut(isr); });
    Endpoint::Slot slot;
    TEST_ASSERT(tgt.inflight && tgt.closes == cl && cls.services == 1U &&
                tgt.AcquireSlot(slot) == ErrorCode::STATE_ERR);
    if (!ep0) TEST_ASSERT(tgt.Receive(64U, false) != ErrorCode::OK);
    d.Start(false), d.Init(false), d.Reset(), d.NotifyStopFailed(),
        cls.RequestService(false), d.Fire(),
        d.Irq([&](bool isr) { d.CloseAllEndpoints(isr); });
    TEST_ASSERT(tgt.inflight && cls.services == 2U && !d.Inited());
    if (ep0)
    {
      tgt.stuck = false, d.Irq([&](bool isr) { d.CloseAllEndpoints(isr); });
      TEST_ASSERT(!tgt.inflight && tgt.closes == cl + 1U &&
                  tgt.Configure({Dir::IN, Type::CONTROL, 64U}, false) == ErrorCode::OK);
    }
  }
  for (int m : {0, 1, 2})
  {
    CfgFix fx;
    auto& d = fx.dev;
    d.Start(false);
    if (m < 2)
    {
      d.defer_svc = !m, d.Stop(false), d.NotifyStopFailed(), d.defer_svc = false,
      d.Fire();
      TEST_ASSERT(d.halts == 1U && d.starts == 1U && !d.Inited());
      if (m)
      {
        d.Start(false), d.NotifyStopFailed(), d.Fire();
        TEST_ASSERT(d.halts == 2U && d.starts == 3U);
      }
    }
    else
    {
      d.cap_ub = true, d.NotifyStopFailed(), d.Fire();
      TEST_ASSERT(!d.ub_at_halt && fx.cls.unbinds == 1U && d.halts.load() == 1U);
    }
  }
  CfgFix fx;
  auto& d = fx.dev;
  d.Start(false), d.log_ctrl = false;
  std::atomic<uint32_t> done{0U};
  std::thread caller(
      [&]
      {
        for (int i = 0; i < 400; ++i) d.Stop(false), d.Start(false);
        done.store(1U);
      });
  while (!done.load()) d.Fire();
  caller.join(), d.Fire();
  TEST_ASSERT(!d.overlap.load());
}

void TestEp0DefectsAllocAndThreads()
{
  {
    Hw hw;
    TestClass cls;
    FakeUsb dev(hw, {{&cls}}, Speed::FULL, USBSpec::USB_2_0, DevCoreUsb::P0::SIZE_8);
    Boot(dev);
    std::vector<size_t> lens;
    (void)ControlIn(dev, hw, GET_DEV, &lens);
    const size_t rd = dev.ready, st = hw.in0.starts.size();
    dev.Setup(GET_DEV), hw.in0.stop_outcomes.push_back({ErrorCode::OK, 8U}),
        StatusOut(dev, hw);
    TEST_ASSERT(lens == (std::vector<size_t>{8U, 8U, 2U}) && !hw.in0.inflight &&
                hw.in0.starts.size() == st + 1U && dev.ready == rd + 1U);
    Enumerate(dev, hw), cls.response.assign(20U, 7U), dev.Setup(ClsIn(20U));
    InDone(dev, hw), StatusOut(dev, hw);
    TEST_ASSERT(cls.completes == 1U && !cls.aborts);
  }
  {
    CfgFix fx(false);
    auto& [hw, cls, dev] = fx;
    Boot(dev);
    auto irqc = [&](auto fn, std::initializer_list<const char*> exp)
    {
      log.clear(), dev.Irq(fn);
      TEST_ASSERT(log == std::vector<std::string>(exp.begin(), exp.end()));
      (void)TakeIn(dev, hw), StatusOut(dev, hw);
    };
    dev.Setup(Make(0, 5, 9, 0, 0));
    irqc([&](bool isr) { hw.in0.Done(isr, 0U), dev.HwSetup(isr, GET_CFG); },
         {"address-after", "ready", "setup"});
    dev.Setup(Make(0, 5, 10, 0, 0)), hw.in0.stop_outcomes.push_back({ErrorCode::OK, 0U});
    irqc([&](bool isr) { dev.HwSetup(isr, GET_CFG); }, {"setup"});
    CN(dev, hw, SetCfg(1U)), cls.response.assign(6U, 3U), dev.Setup(ClsIn(6U));
    irqc([&](bool isr)
         { hw.in0.Done(isr, 6U), hw.out0.HostSends(isr, {}), dev.HwSetup(isr, GET_CFG); },
         {"complete", "ready", "setup"});
    TEST_ASSERT(cls.completes == 1U && !cls.aborts);
    Hw ihw;
    TestClass icls(EP::EP1, EP::EP2, Type::ISOCHRONOUS);
    icls.has_iad = true;
    FakeUsb iso(ihw, {{&icls}});
    Boot(iso), Enumerate(iso, ihw);
    for (uint16_t f : {0U, 100U, 0xffffU})
    {
      if (f) iso.Sof(f);
      Refused(iso, ihw, Make(0x82, 12, 0, 0x81, 2));
    }
    Refused(iso, ihw, Make(2, 3, 0, 0x81, 0));
  }
  {
    Hw hw;
    TestClass good, bad(EP::EP5, EP::EP4);
    FakeUsb dev(hw, {{&good}, {&bad}});
    const size_t before = allocations;
    FakeUsbTest::alloc_counting_flag = &counting, counting = true, Boot(dev);
    for (SetupPacket s :
         {Make(0x80, 6, 0x0201, 0, 255), SetCfg(2U), Make(0x80, 6, 0x0200, 0, 255)})
      dev.Setup(s);
    while (hw.in0.inflight) InDone(dev, hw);
    StatusOut(dev, hw), dev.Setup(SetCfg(1U)), InDone(dev, hw);
    dev.Reset(), dev.Deinit(false), dev.Init(false), good.RequestService(false);
    counting = false, FakeUsbTest::alloc_counting_flag = nullptr;
    TEST_ASSERT(allocations == before && good.binds == 1U && good.unbinds == 1U);
  }
  for (bool wire : {false, true})
  {
    CfgFix fx;
    auto& [hw, cls, dev] = fx;
    hw.in0.retract_on_wire = hw.out0.retract_on_wire = wire;
    const size_t st = hw.in0.starts.size();
    log.clear();
    auto latch = [&](bool later)
    {
      for (FakeEp* ep : {&hw.out0, &hw.in0})
        if (ep->retracting)
          ep->retracting = false, ep->Done(later, 0U, ErrorCode::ABORTED);
      hw.in0.setup_latched = hw.out0.setup_latched = false, dev.HwSetup(later, GET_CFG);
    };
    dev.Irq(
        [&](bool isr)
        {
          dev.HwSetup(isr, GET_DEV), hw.in0.setup_latched = hw.out0.setup_latched = true,
                                     dev.Latch(latch);
        });
    TEST_ASSERT(hw.in0.retracts == 1U && hw.in0.starts.size() == st &&
                CountLog("setup") == 1U);
    dev.Fire();
    TEST_ASSERT(CountLog("setup") == 2U && !Stalled(hw) && TakeIn(dev, hw) == Bytes{1U});
    StatusOut(dev, hw);
  }
  {
    CfgFix fx;
    auto& [hw, cls, dev] = fx;
    FakeEp& ep0 = hw.in0;
    ep0.limits.direct_memory = false, cls.response.assign(150U, 1U),
    dev.Setup(ClsIn(200U)), ep0.stuck = true;
    const size_t st = ep0.starts.size();
    dev.Setup(GET_CFG);
    TEST_ASSERT(!Stalled(hw) && ep0.starts.size() == st);
    AbortEp(dev, ep0);
    TEST_ASSERT(ep0.starts.size() == st + 1U && TakeIn(dev, hw) == Bytes{1U});
    StatusOut(dev, hw), dev.Setup(ClsIn(200U)), ep0.stuck = true;
    const size_t cl = ep0.closes, cf = ep0.configures, rd = dev.ready;
    dev.Deinit(false), dev.Init(false);
    TEST_ASSERT(dev.Inited() && dev.ready == rd + 1U && ep0.closes == cl &&
                ep0.configures == cf);
    AbortEp(dev, ep0);
    TEST_ASSERT(ep0.closes == cl + 1U && ep0.configures == cf + 1U && !GC(dev, hw));
    std::atomic<int> inside{0};
    cls.owner_chk = &inside;
    std::atomic<bool> go{false};
    auto run = [&](bool svc)
    {
      while (!go);
      for (int i = 0; i < 2000; ++i)
        svc ? cls.RequestService(false) : dev.Sof(uint16_t(i & 0x7ff));
    };
    std::thread s(run, true), r(run, false);
    go = true;
    for (int i = 0; i < 50; ++i) dev.Deinit(false), dev.Init(false);
    s.join(), r.join();
    const size_t sv = cls.services;
    cls.RequestService(false);
    TEST_ASSERT(!inside && cls.services == sv + 1U && !dev.masked);
  }
}

struct TestCap final : BosCap
{
  TestCap(const void* d = 0, size_t sz = 0, size_t m = 0) : cap{d, sz}, max_(m) {}
  CR cap{0, 0}, reply{0, 0};
  size_t max_ = 0, cnt = 0, builds = 0;
  uint8_t req = 0x55U, cfgs[4]{}, itfs[4]{}, vals[4]{};
  CR GetCapabilityDescriptor() const override { return cap; }
  size_t GetMaxCapabilityDescriptorSize() const override
  {
    return max_ ? max_ : cap.size_;
  }
  ErrorCode OnVendorRequest(bool, const SetupPacket* s, BosVendorResult& r) override
  {
    return (!s || s->bRequest != req)
               ? ErrorCode::NOT_SUPPORT
               : (r.handled = true, r.in_data = reply, ErrorCode::OK);
  }
};
static TestCap* bcap_ptr = nullptr;
BosCap* BuildCustomCap(const DeviceFeatureBuildContext& ctx)
{
  ScopedNoAllocCount q;
  ++bcap_ptr->builds, bcap_ptr->cnt = 0U;
  TEST_ASSERT(ctx.ConfigCount() == 2U && ctx.IsComposite());
  ctx.ForEachEntry(
      [](const DeviceFeatureEntry& e, void* raw)
      {
        auto* c = static_cast<TestCap*>(raw);
        c->cfgs[c->cnt] = e.configuration_index, c->itfs[c->cnt] = e.first_interface,
        c->vals[c->cnt++] = *static_cast<const uint8_t*>(e.payload);
      },
      bcap_ptr);
  return bcap_ptr;
}

void TestBosAndUtf8()
{
  auto bad_cfg = [](FakeUsb& d, Hw& h)
  { RefList(d, h, {{0x80U, 6U, 0x0200U, 0U, 255U}, SetCfg(1U)}); };
  auto cIn = [](FakeUsb& d, Hw& h, uint8_t rt, uint8_t rq, uint16_t v, uint16_t i,
                uint16_t l) { return CI(d, h, Make(rt, rq, v, i, l)); };
  static const uint8_t EXT[7]{7U, 0x10U, 2U, 0, 0, 0, 0},
      OK_CAP[7]{7U, 0x10U, 2U, 2U, 0, 0, 0}, SHORT_E[3]{3U, 0x10U, 2U},
      BLEN[4]{6U, 0x10U, 5U, 0U}, BTYPE[7]{7U, 0x99U, 2U, 0, 0, 0, 0};
  {
    WebUsb::WebUsbBosCapability webusb(0), off(0);
    CfgFix fx(false, Speed::FULL, USBSpec::USB_2_1, &webusb, GUID);
    auto& [hw, cls, dev] = fx;
    Boot(dev);
    std::vector<size_t> lens;
    auto wctrl = [&](uint16_t l)
    { return lens.clear(), ControlIn(dev, hw, Make(0xC0U, 1U, 1U, 2U, l), &lens); };
    auto url = [&](const char* u) { return webusb.SetLandingPageUrl(u); };
    TEST_ASSERT(GDS(dev, hw, 15U) == 40U);
    Refused(dev, hw, Make(0xC0U, 1U, 1U, 2U, 64U));
    TEST_ASSERT(url("https://example.com") && GDS(dev, hw, 15U) == 64U &&
                wctrl(64U) == (Bytes{14U, 3U, 1U, 'e', 'x', 'a', 'm', 'p', 'l', 'e', '.',
                                     'c', 'o', 'm'}));
    RefList(dev, hw, {{0xC0, 1, 2, 2, 64}, {0xC0, 1, 1, 2, 0}, {0xC1, 1, 1, 2, 64}});
    TEST_ASSERT(!url("ftp://a.b") && !url("http://") &&
                !url(("https://" + std::string(253U, 'y')).c_str()));
    TEST_ASSERT(url("http://a.b") && !wctrl(64U)[2] &&
                url(("https://" + std::string(252U, 'x')).c_str()) &&
                wctrl(255U).size() == 255U &&
                url(("https://" + std::string(61U, 'z')).c_str()) &&
                wctrl(128U).size() == 64U && lens == (std::vector<size_t>{64U, 0U}));
    CfgFix ofx(false, Speed::FULL, USBSpec::USB_2_1, &off);
    Boot(ofx.dev), Refused(ofx.dev, ofx.hw, Make(0xC0U, 0x20U, 0U, 7U, 64U));
    TEST_ASSERT(GDS(ofx.dev, ofx.hw, 15U) == 12U);
    TestCap dummy(EXT, 7U);
    EndpointPool cp;
    DeviceComposition comp(cp, ofx.dev, {&DEFAULT_LANGUAGE}, {{&ofx.cls}});
    TEST_ASSERT(!comp.Bos().AddCapability(&dummy) &&
                comp.Bos().GetBosDescriptor().size_ == 12U);
    for (CR b : {CR{SHORT_E, 3U}, {BLEN, 4U}, {BTYPE, 7U}, {BTYPE, 0U}, {0, 7U}})
    {
      BosManager m(64U, 1U);
      TestCap tc(b.addr_, b.size_);
      TEST_ASSERT(m.AddCapability(&tc) && !m.GetBosDescriptor().addr_);
    }
    TestCap bad0(SHORT_E, 3U), cap(OK_CAP, 7U, 7U), cap2(OK_CAP, 7U);
    CfgFix bfx(false, Speed::FULL, USBSpec::USB_2_1, &bad0);
    Boot(bfx.dev), Refused(bfx.dev, bfx.hw, Make(0x80U, 6U, 0x0F00U, 0U, 255U));
    bad0.cap = {OK_CAP, 7U};
    TEST_ASSERT(GDS(bfx.dev, bfx.hw, 15U) == 12U);
    BosManager exact(12U, 1U), tight(11U, 1U), auto_t(11U, 0U), dup(64U, 2U);
    TEST_ASSERT(!exact.AddCapability(nullptr) && exact.AddCapability(&cap) &&
                !exact.AddCapability(&cap) && exact.GetBosDescriptor().size_ == 12U &&
                tight.AddCapability(&cap) && !tight.GetBosDescriptor().addr_ &&
                !auto_t.GetBosDescriptor().addr_ && dup.AddCapability(&cap) &&
                dup.AddCapability(&cap2) && !dup.GetBosDescriptor().addr_);
  }
  {
    Hw hw, hw3, hw4;
    FakeUsb empty(hw, {{}});
    Boot(empty);
    TEST_ASSERT(GDS(empty, hw, 2U) == 9U && GD(empty, hw, 1U, 0U, 18U).size() == 18U);
    TestClass c1(EP::EP1, EP::EP2), c2(EP::EP3, EP::EP4);
    uint8_t oversized[24]{};
    FakeUsb d2(hw, {{&c1, &c2}});
    Boot(d2), c1.bad_c = true;
    for (CR bad : {CR{0, 9U}, CR{oversized, 24U}}) c1.bad_cfg = bad, bad_cfg(d2, hw);
    c1.bad_c = false, c2.c_itf = 255U, bad_cfg(d2, hw);
    TEST_ASSERT(c1.binds == 1U && c1.unbinds == 1U && !c2.binds && !GC(d2, hw));
    c2.c_itf = 1U, c1.c_max = c2.c_max = 40000U;
    FakeUsb d3(hw3, {{&c1, &c2}});
    Boot(d3);
    Bytes big(33000U, 0U);
    TEST_ASSERT(GDS(d3, hw3, 2U) == 55U);
    c1.bad_c = c2.bad_c = true, c1.bad_cfg = c2.bad_cfg = {big.data(), big.size()},
    bad_cfg(d3, hw3);
    TEST_ASSERT(c1.binds == 2U && c1.unbinds == 2U && !c2.binds);
    c1.bad_c = false, c1.c_max = 65536U;
    FakeUsb d4(hw4, {{&c1}});
    Boot(d4);
    TEST_ASSERT(GDS(d4, hw4, 2U) == 32U);
    CN(d4, hw4, SetCfg(1U));
    TEST_ASSERT(GC(d4, hw4) == 1U);
  }
  {
    TestCap vc, cap(EXT, 7U);
    BosManager mgr(64U, 1U), dmgr, zmgr(0U, 0U);
    TEST_ASSERT(mgr.AddCapability(&vc));
    const SetupPacket vs = Make(0xC0U, 0x55U, 0U, 0U, 8U);
    BosVendorResult vr{};
    CfgFix fx(false, Speed::FULL, USBSpec::USB_2_1, &vc);
    Boot(fx.dev), CN(fx.dev, fx.hw, SetCfg(1U)), fx.cls.bad_cd = true;
    for (size_t sz : {8U, 0U})
    {
      vc.reply = {0, sz}, fx.cls.bad_cfg = {0, sz};
      TEST_ASSERT(mgr.ProcessVendorRequest(false, &vs, vr) ==
                  (sz ? ErrorCode::FAILED : ErrorCode::OK));
      for (const SetupPacket& pkt : {vs, Make(0x81U, 6U, 0x2100U, 0U, 8U)})
        if (sz)
          Refused(fx.dev, fx.hw, pkt);
        else
          TEST_ASSERT(CI(fx.dev, fx.hw, pkt).empty());
    }
    static uint8_t rpl[2]{0x5AU, 0xA5U}, cblk[8]{8U, 0x10U, 5U, 0x77U, 1, 2, 3, 4},
        crpl[3]{0xAAU, 0xBBU, 0xCCU};
    allocations = 0U, counting = true;
    for (BosManager* m : {&dmgr, &zmgr})
      TEST_ASSERT(!m->AddCapability(&cap) && m->GetBosDescriptor().size_ == 12U &&
                  m->ProcessVendorRequest(false, &vs, vr) == ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(!allocations);
    vc.cap = {EXT, 7U}, vc.reply = {rpl, 2U};
    BosManager zs(0U, 1U);
    counting = false;
    TEST_ASSERT(allocations == 1U && !zs.GetBosDescriptor().addr_ &&
                zs.AddCapability(&vc) &&
                zs.ProcessVendorRequest(false, &vs, vr) == ErrorCode::OK);
    TestCap ccap(cblk, 8U);
    ccap.req = 0x66U, ccap.reply = {crpl, 3U}, bcap_ptr = &ccap;
    static const uint8_t p1 = 0x11U, p2 = 0x22U;
    Hw hw, mhw;
    WebUsb::WebUsbBosCapability webusb("https://example.com/multi");
    TestClass c1(EP::EP1, EP::EP2), c2(EP::EP3, EP::EP4), mc1, mc2;
    mc1.guid = c1.guid = GUID, c1.extra_builder = c2.extra_builder = BuildCustomCap,
    c1.extra_payload = &p1, c2.extra_payload = &p2, c2.bos_cap = &webusb;
    FakeUsb dev(hw, {{&c1, &c2}, {&c1}}, Speed::FULL, USBSpec::USB_2_1),
        mdev(mhw, {{&mc1}, {&mc2}}, Speed::HIGH, USBSpec::USB_2_1);
    Boot(dev);
    Bytes bos = GD(dev, hw, 15U);
    TEST_ASSERT(ccap.builds == 1U && ccap.cnt == 3U && ccap.vals[0] == 0x11U &&
                ccap.vals[1] == 0x22U && ccap.itfs[1] == 1U && ccap.cfgs[2] == 1U &&
                bos.size() == 72U && bos[4] == 4U && bos[36] == 0x77U &&
                cIn(dev, hw, 0xC0U, bos[31], 0U, 7U, 0xFFU).size() > 10U &&
                cIn(dev, hw, 0xC0U, 0x66U, 0U, 0U, 8U) == (Bytes{0xAAU, 0xBBU, 0xCCU}));
    Boot(mdev, Speed::HIGH);
    Bytes mbos = GD(mdev, mhw, 15U),
          mset = cIn(mdev, mhw, 0xC0U, mbos[31], 0U, 7U, 0xFFU);
    WinUsbMsOs20::DeviceScopedWinUsbMsOs20DescSet<WinUsbMsOs20::GUID_MULTI_SZ_UTF16_BYTES>
        dset{};
    dset.Init(GUID);
    TEST_ASSERT(mset.size() == 0x00B2U && mset[12] == 1U && mset[20] == 2U &&
                dset.set.wTotalLength == sizeof(dset));
  }
  using SI = DS::Index;
  static constexpr auto
      P1 = DS::MakeLanguagePack(DS::Language::EN_US, "A\xC2", "B\xE4\xB8\xAD\xE4\xB8",
                                "S\xF0\x9F\x98\x80\x80\xE4\xB8"),
      P2 = DS::MakeLanguagePack(DS::Language::EN_US, "\300\200A", "\340\200\200B",
                                "\355\240\200C\355\277\277D"),
      P3 = DS::MakeLanguagePack(
          DS::Language::EN_US,
          "0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF0123456789ABC"
          "DEF0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF0123456789ABCD",
          "P", "S");
  const uint8_t uid[4]{0x12U, 0xABU, 0U, 0xEFU};
  DS s1({&P1}, uid, 4U), s2({&P2}), s3({&P3});
  const SI idx[3]{SI::MANUFACTURER_STRING, SI::PRODUCT_STRING, SI::SERIAL_NUMBER_STRING};
  const size_t exp[2][3]{{4U, 6U, 20U}, {4U, 4U, 6U}};
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 3; ++j)
      TEST_ASSERT((i ? s2 : s1).GenerateString(idx[j], 0x0409U) == ErrorCode::OK &&
                  (i ? s2 : s1).GetData().size_ == exp[i][j]);
  TEST_ASSERT(s3.GenerateString(SI::MANUFACTURER_STRING, 0x0409U) == ErrorCode::OK &&
              s3.GetData().size_ == 254U);
  Hw hw;
  char dyn[4] = "A";
  TestClass c1(EP::EP1, EP::EP2, Type::BULK, "X\xC2"),
      c2(EP::EP3, EP::EP4, Type::BULK, dyn), c0(EP::EP1, EP::EP2);
  FakeUsb dev(hw, {{&c1, &c2}, {&c0}});
  Boot(dev);
  TEST_ASSERT((GD(dev, hw, 3U, 4U, 255U, 0x0409U) == Bytes{4U, 3U, 'X', 0U}) &&
              (GD(dev, hw, 3U, 5U, 255U, 0x0409U) == Bytes{4U, 3U, 'A', 0U}));
  dyn[1] = 'B', dyn[2] = '\0', Refused(dev, hw, Make(0x80U, 6U, 0x0305U, 0x0409U, 255U));
  const DS::LanguagePack mis{DS::Language::EN_US, {"A", "BO", "S"}, {2U, 2U, 2U}, 2U};
  DS ms({&mis});
  TEST_ASSERT(!ms.GetData().size_ &&
              ms.GenerateString(SI::MANUFACTURER_STRING, 0x0409U) == ErrorCode::OK &&
              ms.GenerateString(SI::PRODUCT_STRING, 0x0409U) == ErrorCode::FAILED &&
              !ms.GetData().size_);
}
}  // namespace

void test_usb_dev_core()
{
  TestEnumStandardAndHs();
  TestControlAndSetupReplace();
  TestResetSuspendBindAndStopFail();
  TestFourStateLifecycle();
  TestEp0DefectsAllocAndThreads();
  TestBosAndUtf8();
}
