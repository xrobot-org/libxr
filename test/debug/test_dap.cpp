/**
 * @file test_dap.cpp
 * @brief DAP v2 类的假后端测试 / Fake-backend tests of the DAP v2 class
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "debug/jtag_general_gpio.hpp"
#include "debug/swd.hpp"
#include "fake_usb.hpp"
#include "sim/jtag_target.hpp"
#include "test_assert.hpp"
#include "usb/device/dap/daplink_v2.hpp"

namespace
{
using namespace FakeUsbTest;
using namespace LibXR::USB::DapLinkV2Def;
using LibXR::USB::DapLinkV2Class;
namespace JSim = LibXR::Debug::Sim;
namespace JProto = LibXR::Debug::JtagProtocol;
namespace SProto = LibXR::Debug::SwdProtocol;

template <typename E>
constexpr uint8_t U8(E e)
{
  return static_cast<uint8_t>(e);
}

constexpr uint8_t INFO = U8(CommandId::INFO), CONNECT = U8(CommandId::CONNECT),
                  DELAY = U8(CommandId::DELAY), TRANSFER = U8(CommandId::TRANSFER),
                  TRANSFER_BLOCK = U8(CommandId::TRANSFER_BLOCK),
                  TRANSFER_ABORT = U8(CommandId::TRANSFER_ABORT),
                  QUEUE = U8(CommandId::QUEUE_COMMANDS),
                  EXECUTE = U8(CommandId::EXECUTE_COMMANDS),
                  SWJ_SEQUENCE = U8(CommandId::SWJ_SEQUENCE),
                  PACKET_SIZE_ID = U8(InfoId::PACKET_SIZE),
                  PACKET_COUNT_ID = U8(InfoId::PACKET_COUNT),
                  VENDOR_ID = U8(InfoId::VENDOR), SWD = U8(Port::SWD);

class FakeSwd : public LibXR::Debug::Swd
{
 public:
  unsigned enters = 0, closes = 0, sequences = 0, transfer_calls = 0, rdbuff_calls = 0,
           idle_cycles_sum = 0;
  uint32_t clock_hz = 0;
  bool return_wait = false;
  std::atomic<unsigned> clock_calls{0};
  std::vector<std::thread::id> callers;
  std::function<void()> on_sequence, on_enter_swd;
  std::function<void(const SProto::Request&, SProto::Response&, unsigned)> handler;

  void ResetStats() { transfer_calls = rdbuff_calls = idle_cycles_sum = 0U; }
  ErrorCode SetClockHz(uint32_t hz) override
  {
    return (clock_hz = hz, clock_calls.fetch_add(1), Note());
  }
  void Close() override { (void)Note(), ++closes; }
  ErrorCode LineReset() override { return Note(); }
  ErrorCode EnterSwd() override
  {
    if (++enters; on_enter_swd) on_enter_swd();
    return Note();
  }
  ErrorCode Transfer(const SProto::Request& req, SProto::Response& resp) override
  {
    ++transfer_calls;
    if (req.port == SProto::Port::DP && req.rnw && req.addr2b == 3U) ++rdbuff_calls;
    if (handler) return (handler(req, resp, transfer_calls), Note());
    resp.rdata = (req.rnw && !return_wait) ? 0x12345678U : 0U;
    resp.ack = return_wait ? SProto::Ack::WAIT : SProto::Ack::OK;
    resp.parity_ok = true;
    return Note();
  }
  void IdleClocks(uint32_t c) override { (void)Note(), idle_cycles_sum += c; }
  ErrorCode SeqWriteBits(uint32_t, const uint8_t*) override
  {
    ++sequences;
    if (on_sequence)
    {
      const auto h = std::move(on_sequence);
      on_sequence = nullptr;
      h();
    }
    return Note();
  }
  ErrorCode SeqReadBits(uint32_t c, uint8_t* out) override
  {
    if (out != nullptr) std::memset(out, 0, (c + 7U) / 8U);
    return Note();
  }

 private:
  ErrorCode Note()
  {
    return (callers.push_back(std::this_thread::get_id()), ErrorCode::OK);
  }
};

class ProxyJtag : public LibXR::Debug::Jtag
{
 public:
  explicit ProxyJtag(LibXR::Debug::Jtag& inner, uint32_t ir_off = 0U)
      : inner_(inner), ir_offset_(ir_off)
  {
  }
  ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
  void Close() override { inner_.Close(); }
  ErrorCode ResetTap() override { return (last_ir_val_ = 0U, inner_.ResetTap()); }
  ErrorCode GotoState(LibXR::Debug::TapState t) override { return inner_.GotoState(t); }
  ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
  {
    ++shift_ir_calls_;
    if (in_lsb != nullptr && bits >= 4U)
    {
      uint64_t w = 0U;
      for (uint32_t i = 0; i < (bits + 7U) / 8U && i < 8U; ++i)
        w |= static_cast<uint64_t>(in_lsb[i]) << (i * 8U);
      last_ir_val_ = static_cast<uint32_t>((w >> ir_offset_) & 0x0FU);
    }
    return inner_.ShiftIR(bits, in_lsb, out_lsb);
  }
  ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
  {
    ++shift_dr_calls_;
    if (fail_dr_call_ != 0U && shift_dr_calls_ == fail_dr_call_) return ErrorCode::FAILED;
    if (on_shift_dr_ && on_shift_dr_(shift_dr_calls_, bits, in_lsb, out_lsb))
      return ErrorCode::OK;
    return inner_.ShiftDR(bits, in_lsb, out_lsb);
  }
  ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
  {
    return inner_.Sequence(c, tms, tdi, tdo);
  }
  void IdleClocks(uint32_t c) override { idle_sum_ += c, inner_.IdleClocks(c); }
  bool IsRdbuffShift(uint32_t bits, const uint8_t* in_lsb) const
  {
    return bits == 35U && in_lsb != nullptr && last_ir_val_ == JProto::JTAG_IR_DPACC &&
           (in_lsb[0] & 7U) == 7U;
  }
  void ResetCounts()
  {
    shift_ir_calls_ = shift_dr_calls_ = idle_sum_ = fail_dr_call_ = 0U;
    on_shift_dr_ = nullptr;
  }

  LibXR::Debug::Jtag& inner_;
  uint32_t ir_offset_ = 0U, last_ir_val_ = 0U;
  unsigned shift_ir_calls_ = 0U, shift_dr_calls_ = 0U, idle_sum_ = 0U, fail_dr_call_ = 0U;
  std::function<bool(unsigned, uint32_t, const uint8_t*, uint8_t*)> on_shift_dr_;
};

struct JtagSimFixture
{
  explicit JtagSimFixture(std::initializer_list<JSim::JtagTapSpec> taps,
                          uint32_t ir_off = 0U)
      : target(taps),
        tck(target.wire),
        tms(target.wire),
        tdi(target.wire),
        tdo(target.wire),
        base_jtag(tck, tms, tdi, tdo, 0U),
        jtag(base_jtag, ir_off)
  {
  }
  JSim::JtagTarget target;
  JSim::SimTckPin tck;
  JSim::SimTmsPin tms;
  JSim::SimTdiPin tdi;
  JSim::SimTdoPin tdo;
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      base_jtag;
  ProxyJtag jtag;
};

void SetJtagDrAck(uint8_t* out_lsb, uint8_t ack)
{
  std::memset(out_lsb, 0, 5U), out_lsb[0] = ack;
}

struct Hw : FakeHw
{
  explicit Hw(size_t in_size = 2048U, uint8_t slots = 0U)
      : ep1_in{EPNumber::EP1, Direction::IN, {mem[0].bytes, in_size}, slots},
        ep2_out{EPNumber::EP2, Direction::OUT, {mem[1].bytes, 2048U}, slots},
        ep3_in{EPNumber::EP3, Direction::IN, {mem[2].bytes, 2048U}, slots},
        ep4_out{EPNumber::EP4, Direction::OUT, {mem[3].bytes, 2048U}, slots}
  {
    Add(ep1_in), Add(ep2_out), Add(ep3_in), Add(ep4_out);
  }
  AlignedMemory<2048U> mem[4];
  FakeEp ep1_in, ep2_out, ep3_in, ep4_out;
};

bool WaitUntil(const std::function<bool()>& cond, int sec = 5)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(sec);
  while (!cond())
  {
    if (std::chrono::steady_clock::now() > end) return false;
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
  return true;
}

template <typename Dap>
void Run(Dap& dap)
{
  for (size_t g = 0; dap.Step(0) == ErrorCode::OK; ++g) TEST_ASSERT(g < 10000U);
}

std::vector<Bytes> Responses(const FakeEp& ep)
{
  std::vector<Bytes> out;
  for (const Bytes& b : ep.transfers)
    if (!b.empty()) out.push_back(b);
  return out;
}

void BothInSlotsFree(FakeEp& ep)
{
  Endpoint::Slot a, b;
  TEST_ASSERT(ep.AcquireSlot(a) == ErrorCode::OK && ep.AcquireSlot(b) == ErrorCode::OK &&
              ep.ReleaseSlot(a) == ErrorCode::OK && ep.ReleaseSlot(b) == ErrorCode::OK);
}

Bytes CfgBytes(uint8_t idle, uint16_t wr, uint16_t mr)
{
  return {U8(CommandId::TRANSFER_CONFIGURE), idle,
          static_cast<uint8_t>(wr),          static_cast<uint8_t>(wr >> 8),
          static_cast<uint8_t>(mr),          static_cast<uint8_t>(mr >> 8)};
}
void AppendLe32(Bytes& out, uint32_t v)
{
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFU));
}
Bytes Cmd32(Bytes b, uint32_t v) { return (AppendLe32(b, v), b); }
uint16_t ReadLe16(const uint8_t* p, size_t off)
{
  return static_cast<uint16_t>(p[off] | (static_cast<uint16_t>(p[off + 1U]) << 8U));
}
uint16_t ReadLe16(const Bytes& b, size_t off)
{
  TEST_ASSERT(off + 2U <= b.size());
  return ReadLe16(b.data(), off);
}
uint32_t ReadLe32(const Bytes& b, size_t off)
{
  TEST_ASSERT(off + 4U <= b.size());
  return static_cast<uint32_t>(b[off]) | (static_cast<uint32_t>(b[off + 1U]) << 8) |
         (static_cast<uint32_t>(b[off + 2U]) << 16) |
         (static_cast<uint32_t>(b[off + 3U]) << 24);
}

template <uint16_t MaxPacketSize = 64U, uint8_t CmdSlots = 8U,
          uint16_t PacketSize = 1024U>
class Dap2T : public DapLinkV2Class<FakeSwd, MaxPacketSize, CmdSlots, PacketSize>
{
 public:
  using Base = DapLinkV2Class<FakeSwd, MaxPacketSize, CmdSlots, PacketSize>;
  using Base::Base;
  bool block_service = false;
  bool WaitArmed() const { return this->IsStepWaitArmed(); }
  void TriggerService() { this->OnService(false); }

 protected:
  void OnService(bool in_isr) override
  {
    if (!block_service) Base::OnService(in_isr);
  }
};
using Dap2 = Dap2T<>;

template <uint16_t MaxPacketSize = 64U, uint8_t CmdSlots = 8U,
          uint16_t PacketSize = 1024U>
struct V2BenchT
{
  explicit V2BenchT(Speed sp = Speed::FULL, USBSpec spec = USBSpec::USB_2_0,
                    size_t in_size = 2048U, uint8_t slots = 0U,
                    LibXR::GPIO* nrst = nullptr)
      : hw(in_size, slots),
        dap(EPNumber::EP1, EPNumber::EP2, swd, nrst),
        dev(hw, {{&dap}}, sp, spec)
  {
  }
  void Send(const Bytes& bytes) { HostOut(dev, hw.ep2_out, bytes), Run(dap); }
  void DrainIn()
  {
    for (size_t g = 0; hw.ep1_in.inflight; ++g)
    {
      TEST_ASSERT(g < 10000U);
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
  }
  void DrainAndClear() { DrainIn(), hw.ep1_in.transfers.clear(); }
  void SetupEnumerate(Speed sp = Speed::FULL) { Enumerate(dev, hw, sp), Run(dap); }
  void ConnectSwd(uint8_t idle = 0U, uint16_t wr = 0U, uint16_t mr = 0U, bool cfg = true)
  {
    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    if (cfg) HostOut(dev, hw.ep2_out, CfgBytes(idle, wr, mr));
    Run(dap), DrainAndClear();
  }
  void ConnectJtag(LibXR::Debug::Jtag& jtag, std::initializer_list<uint8_t> ir_lens,
                   uint8_t idle = 0U, uint16_t wr = 0U, uint16_t mr = 0U)
  {
    dap.SetJtag(&jtag);
    HostOut(dev, hw.ep2_out, {CONNECT, U8(Port::JTAG)});
    Bytes jcfg{U8(CommandId::JTAG_CONFIGURE), static_cast<uint8_t>(ir_lens.size())};
    jcfg.insert(jcfg.end(), ir_lens.begin(), ir_lens.end());
    HostOut(dev, hw.ep2_out, jcfg);
    HostOut(dev, hw.ep2_out, CfgBytes(idle, wr, mr));
    Run(dap), DrainAndClear();
  }
  ErrorCode TryEx(const Bytes& req, Bytes& out, uint16_t cap = 128U)
  {
    out.assign(cap, 0U);
    uint16_t len = 0U;
    const ErrorCode ec = dap.ExecuteExternal(
        req.data(), static_cast<uint16_t>(req.size()), out.data(), cap, len);
    return (out.resize(len), ec);
  }
  Bytes Ex(const Bytes& req, uint16_t cap = 128U)
  {
    Bytes out;
    TEST_ASSERT(TryEx(req, out, cap) == ErrorCode::OK);
    return out;
  }
  Bytes ExchangeCmd(const Bytes& req)
  {
    Send(req);
    TEST_ASSERT(hw.ep1_in.inflight);
    const Bytes r = hw.ep1_in.InFlight();
    DrainIn();
    TEST_ASSERT(hw.ep2_out.inflight);
    return r;
  }

  Hw hw;
  FakeSwd swd;
  Dap2T<MaxPacketSize, CmdSlots, PacketSize> dap;
  FakeUsb dev;
};
using V2Bench = V2BenchT<>;

std::vector<size_t> SentLengths(const FakeEp& ep)
{
  std::vector<size_t> out;
  for (const Bytes& b : ep.transfers) out.push_back(b.size());
  return out;
}
Bytes Block(uint16_t count)
{
  return {TRANSFER_BLOCK, 0U, static_cast<uint8_t>(count),
          static_cast<uint8_t>(count >> 8), 0x0FU};
}

struct Exchange
{
  Bytes command;
  uint8_t first;
  size_t length;
};
std::vector<Exchange> Script(size_t count)
{
  std::vector<Exchange> s{{{{CONNECT, SWD}, CONNECT, 2U}}};
  const Exchange cyc[] = {
      {{INFO, PACKET_COUNT_ID}, INFO, 3U},  {{INFO, VENDOR_ID}, INFO, 9U},
      {Block(15U), TRANSFER_BLOCK, 64U},    {Block(31U), TRANSFER_BLOCK, 128U},
      {Block(255U), TRANSFER_BLOCK, 1024U}, {Block(10U), TRANSFER_BLOCK, 44U},
      {{DELAY, 1U, 0U}, DELAY, 2U}};
  for (size_t i = 0; i < count; ++i) s.push_back(cyc[(i * 5U) % 7U]);
  return s;
}
size_t StreamLength(const std::vector<Exchange>& script)
{
  size_t c = 0;
  for (const Exchange& e : script)
    c += (e.length % 64U == 0U && e.length < 1024U) ? 2U : 1U;
  return c;
}
void CheckStream(const std::vector<Bytes>& sent, const std::vector<Exchange>& script)
{
  size_t at = 0;
  for (const Exchange& e : script)
  {
    TEST_ASSERT(at < sent.size() && sent[at].size() == e.length &&
                sent[at][0] == e.first);
    ++at;
    if (e.length % 64U == 0U && e.length < 1024U)
      TEST_ASSERT(at < sent.size() && sent[at++].empty());
  }
  TEST_ASSERT(at == sent.size());
}

std::thread::id RunIrqPair(V2Bench& b, const std::function<void(bool)>& irq,
                           const std::function<bool()>& until)
{
  std::atomic<bool> stop{false};
  std::thread step(
      [&]
      {
        while (!stop.load(std::memory_order_acquire)) (void)b.dap.Step(1);
      });
  const auto sid = step.get_id();
  std::thread intr(
      [&]
      {
        while (!stop.load(std::memory_order_acquire))
          b.dev.Irq(irq), std::this_thread::sleep_for(std::chrono::microseconds(20));
      });
  TEST_ASSERT(WaitUntil(until, 120));
  stop.store(true, std::memory_order_release);
  step.join(), intr.join();
  return sid;
}

// ---- Lifecycle, Enumeration, ZLP, Hooks, Limits ----

void TestV2EnumerationAndBindFailure()
{
  {
    V2Bench b(Speed::HIGH, USBSpec::USB_2_1);
    b.dev.Init(false), b.dev.Reset(Speed::FULL);
    TEST_ASSERT(!b.dap.IsInited() && b.dap.GetState().debug_port == DebugPort::DISABLED);
    const Bytes fs = GetDescriptor(b.dev, b.hw, 2U, 0U, 255U),
                hs = GetDescriptor(b.dev, b.hw, 7U, 0U, 255U),
                txt = GetDescriptor(b.dev, b.hw, 3U, 4U, 255U, 0x0409U);
    TEST_ASSERT(fs.size() == 32U && fs[22] == 64U && fs[29] == 64U && hs.size() == 32U &&
                hs[22] == 0U && hs[23] == 2U && txt.size() == 26U && txt[2] == 'C' &&
                txt[24] == '2');
    const Bytes bos = GetDescriptor(b.dev, b.hw, 15U, 0U, 255U);
    const Bytes set = ControlIn(b.dev, b.hw, Make(0xC0U, bos[31], 0U, 7U, 0xFFU));
    Bytes utf16;
    for (char c : std::string("{CDB3B5AD-293B-4663-AA36-1AAE46463776}"))
      utf16.push_back(static_cast<uint8_t>(c)), utf16.push_back(0U);
    TEST_ASSERT(std::search(set.begin(), set.end(), utf16.begin(), utf16.end()) !=
                    set.end() &&
                b.hw.ep1_in.configures == 0U && b.hw.ep2_out.configures == 0U);
    b.dev.Reset(Speed::HIGH);
    ControlNone(b.dev, b.hw, Make(0U, 5U, 7U, 0U, 0U));
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 512U);
    b.Send({INFO, PACKET_SIZE_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 2U, 0U, 4U}));
  }
  {
    Hw hw;
    FakeSwd swd_a, swd_b;
    Dap2 a(EPNumber::EP1, EPNumber::EP2, swd_a), b(EPNumber::EP3, EPNumber::EP4, swd_b);
    FakeUsb dev(hw, {{&a, &b}}, Speed::FULL, USBSpec::USB_2_1);
    dev.Init(false), dev.Reset();
    const Bytes cfg = GetDescriptor(dev, hw, 2U, 0U, 255U),
                bos = GetDescriptor(dev, hw, 15U, 0U, 255U),
                set = ControlIn(dev, hw, Make(0xC0U, bos[31], 0U, 7U, 0xFFU));
    const size_t fn = ReadLe16(set, 24U);
    TEST_ASSERT(cfg.size() == 55U && cfg[4] == 2U && cfg[34] == 1U && cfg[43] == 4U &&
                cfg[50] == 0x83U && set[12] == 1U && set[20] == 2U && set[22] == 0U &&
                set[18 + fn + 2] == 2U && set[18 + fn + 4] == 1U);
    Enumerate(dev, hw);
    TEST_ASSERT(hw.ep2_out.inflight && hw.ep4_out.inflight);
  }
  auto works = [](V2Bench& b)
  {
    TEST_ASSERT(b.hw.ep2_out.inflight);
    b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 4U}));
    InDone(b.dev, b.hw.ep1_in);
  };
  {
    V2Bench b;
    b.hw.ep1_in.configure_result = ErrorCode::FAILED;
    b.dev.Init(false), b.dev.Reset();
    Refused(b.dev, b.hw, Make(0U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep2_out.closes == 1U && b.hw.ep1_in.configures == 0U &&
                b.hw.ep2_out.GetState() == Endpoint::State::DISABLED &&
                ControlIn(b.dev, b.hw, Make(0x80U, 8U, 0U, 0U, 1U)) == Bytes{0U});
    b.hw.ep1_in.configure_result = ErrorCode::OK;
    SetConfiguration(b.dev, b.hw, 1U), works(b);
  }
  {
    V2Bench b;
    b.dev.Init(false), b.dev.Reset();
    b.hw.ep1_in.shrink_after = b.hw.ep1_in.limit_calls + 1;
    Refused(b.dev, b.hw, Make(0U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep1_in.MaxPacketSize() == 32U && b.hw.ep1_in.closes == 1U &&
                b.hw.ep2_out.closes == 1U);
    b.hw.ep1_in.shrink_after = -1;
    SetConfiguration(b.dev, b.hw, 1U), works(b);
  }
  {
    Hw hw;
    FakeSwd swd;
    Dap2 a(EPNumber::EP1, EPNumber::EP2, swd), b(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&a, &b}});
    dev.Init(false), dev.Reset();
    Refused(dev, hw, Make(0U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && hw.ep2_out.closes == 1U &&
                hw.ep2_out.starts.empty() && swd.callers.empty());
  }
  {
    Hw hw;
    FakeSwd swd;
    Dap2 dap(EPNumber::EP9, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}});
    dev.Init(false), dev.Reset();
    Refused(dev, hw, Make(0x80U, 6U, 0x0200U, 0U, 255U));
    Refused(dev, hw, Make(0U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep2_out.configures == 0U);
  }
}

void TestV2OrderingFramingAndClosingZlp()
{
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_COUNT_ID}), b.Send({INFO, PACKET_COUNT_ID});
    b.dap.block_service = true;
    b.swd.on_sequence = [&b]() { InDone(b.dev, b.hw.ep1_in); };
    b.Send({SWJ_SEQUENCE, 8U, 0xFFU}), b.Send({INFO, PACKET_SIZE_ID});
    b.dap.block_service = false, b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{3U, 3U, 2U, 4U}));
  }
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes first(64, 0U);
    first[0] = INFO, first[1] = PACKET_SIZE_ID;
    b.Send(first), InDone(b.dev, b.hw.ep1_in);
    b.Send(Bytes(64, 0U)), b.Send(Bytes(16, 0U)), b.Send({INFO, VENDOR_ID});
    TEST_ASSERT(b.hw.ep1_in.inflight && b.hw.ep1_in.InFlight()[0] == INFO &&
                b.hw.ep1_in.InFlight()[1] == 7U);
    InDone(b.dev, b.hw.ep1_in);
    for (int i = 0; i < 4; ++i)
    {
      TEST_ASSERT(b.hw.ep2_out.inflight);
      b.Send(first), b.Send(Bytes(64, 0U)), b.Send(Bytes(64, 0U)),
          b.Send(Bytes(1024U - 192U, 0U));
    }
    b.Send(Bytes(64, 0x11U)), b.DrainAndClear();

    Bytes queue{QUEUE, 63U};
    for (int i = 0; i < 63; ++i) queue.push_back(INFO), queue.push_back(VENDOR_ID);
    b.Send(Bytes(queue.begin(), queue.begin() + 64));
    SetHalt(b.dev, b.hw, 2U);
    TEST_ASSERT(!b.hw.ep2_out.inflight && b.hw.ep2_out.IsStalled());
    ClearHalt(b.dev, b.hw, 2U), b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 4U}));
  }
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({EXECUTE});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
    InDone(b.dev, b.hw.ep1_in);
    Bytes req{EXECUTE, 115U};
    for (int i = 0; i < 113; ++i) req.push_back(INFO), req.push_back(VENDOR_ID);
    req.insert(req.end(), {INFO, PACKET_SIZE_ID, INFO, 0xEEU});
    for (size_t off = 0; off < req.size(); off += 64U)
      b.Send(Bytes(
          req.begin() + static_cast<std::ptrdiff_t>(off),
          req.begin() + static_cast<std::ptrdiff_t>(std::min(req.size(), off + 64U))));
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
  }
  // Closing ZLP (Mutation #5): direct & staged FS 64/128/1024, 256B slot, HS 512B
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    const std::string vendor(61, 'V');
    Dap2::InfoStrings info{};
    info.vendor = vendor.c_str();
    b.dap.SetInfoStrings(info);
    b.Send({INFO, VENDOR_ID}), b.Send({CONNECT, SWD}), b.Send(Block(255U)),
        b.Send(Block(31U)), b.Send({INFO, PACKET_COUNT_ID}), b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) ==
                (std::vector<size_t>{64U, 0U, 2U, 1024U, 128U, 0U, 3U}));
    b.hw.ep1_in.transfers.clear();
    b.Send({INFO, PACKET_COUNT_ID}), b.Send({INFO, PACKET_COUNT_ID}), b.Send(Block(15U)),
        b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{3U, 3U, 64U, 0U}));
  }
  {
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 512U);
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_SIZE_ID}), b.Send({CONNECT, SWD}), b.Send(Block(63U)),
        b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{4U, 2U, 256U}));
  }
  {
    V2Bench b(Speed::HIGH);
    Enumerate(b.dev, b.hw, Speed::HIGH);
    b.Send({CONNECT, SWD}), b.Send(Block(127U)), b.Send(Block(255U)), b.Send(Block(15U)),
        b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) ==
                (std::vector<size_t>{2U, 512U, 0U, 1024U, 64U}));
  }
}

void TestV2UnbindInFlightThreadsAndSlotCounts()
{
  for (int how = 0; how < 4; ++how)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    for (int i = 0; i < 6; ++i) b.Send({INFO, PACKET_SIZE_ID});
    for (int i = 0; i < 6; ++i) HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 8U, 0xFFU});
    TEST_ASSERT(!b.hw.ep2_out.inflight && b.dap.Step(0) == ErrorCode::TIMEOUT);
    const unsigned closes = b.swd.closes;
    if (how == 0)
      SetConfiguration(b.dev, b.hw, 0U);
    else if (how == 1)
      b.dev.Reset();
    else if (how == 2)
      SetConfiguration(b.dev, b.hw, 1U);
    else
      b.dev.Deinit(false);
    TEST_ASSERT(b.hw.ep1_in.transfers.empty() && b.swd.closes == closes &&
                b.dap.IsInited() == (how == 2));
    Run(b.dap);
    TEST_ASSERT(b.swd.sequences == 0U && b.swd.closes == closes + 1U);
    if (how != 2)
    {
      if (how == 3) b.dev.Init(false);
      if (how != 0) b.dev.Reset(), ControlNone(b.dev, b.hw, Make(0U, 5U, 7U, 0U, 0U));
      SetConfiguration(b.dev, b.hw, 1U);
    }
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    for (int i = 0; i < 5; ++i) b.Send({INFO, PACKET_SIZE_ID});
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 6U);
    BothInSlotsFree(b.hw.ep1_in);
  }
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_SIZE_ID}), b.Send({INFO, PACKET_SIZE_ID});
    b.swd.on_sequence = [&b]() { SetConfiguration(b.dev, b.hw, 1U); };
    b.Send({SWJ_SEQUENCE, 8U, 0xFFU});
    for (int i = 0; i < 4; ++i)
      b.Send({INFO, i % 2 == 0 ? PACKET_COUNT_ID : PACKET_SIZE_ID});
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 4U);
  }
  for (int v = 0; v < 3; ++v)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    HostOut(b.dev, b.hw.ep2_out,
            v == 2 ? Bytes{EXECUTE, 2U, DELAY, 0xFFU, 0xFFU, INFO, PACKET_SIZE_ID}
                   : Bytes{DELAY, 0xFFU, 0xFFU});
    std::atomic<bool> ret{false};
    std::thread step([&] { (void)b.dap.Step(1000), ret.store(true); });
    TEST_ASSERT(WaitUntil([&] { return b.swd.clock_calls.load() != 0U; }));
    if (v == 1)
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_SIZE_ID});
    else
      SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(!ret.load());
    step.join(), Run(b.dap);
    if (v == 1)
    {
      b.DrainIn();
      TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U);
      continue;
    }
    BothInSlotsFree(b.hw.ep1_in), b.Send({DELAY, 0x10U, 0U});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{DELAY, 0U}));
  }
  for (int v = 0; v < 2; ++v)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.hw.ep1_in.complete_in_start = (v == 1);
    const auto script = Script(80U);
    const size_t total = StreamLength(script);
    size_t next = 0;
    const auto sid = RunIrqPair(
        b,
        [&](bool isr)
        {
          if (b.hw.ep1_in.inflight) b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
          if (b.hw.ep2_out.inflight && next < script.size())
            b.hw.ep2_out.HostSends(isr, script[next++].command);
        },
        [&] { return b.hw.ep1_in.transfer_count.load() >= total; });
    CheckStream(b.hw.ep1_in.transfers, script);
    for (const auto& id : b.swd.callers) TEST_ASSERT(id == sid);
  }
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    const Bytes cmds[] = {{INFO, PACKET_COUNT_ID}, {INFO, VENDOR_ID}, {DELAY, 1U, 0U}};
    size_t steps = 0, rebinds = 0;
    std::atomic<bool> done{false};
    (void)RunIrqPair(
        b,
        [&](bool isr)
        {
          ++steps;
          if (b.hw.in0.inflight) b.hw.in0.Done(isr, 0U);
          if (b.hw.ep1_in.inflight) b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
          if (b.hw.ep2_out.inflight) b.hw.ep2_out.HostSends(isr, cmds[steps % 3U]);
          if (steps % 37U == 0U && rebinds < 60U)
          {
            b.dev.HwSetup(isr, Make(0U, 9U, 1U, 0U, 0U));
            if (++rebinds == 60U) done.store(true, std::memory_order_release);
          }
        },
        [&] { return done.load(); });
    if (b.hw.in0.inflight) InDone(b.dev, b.hw.in0);
    Run(b.dap), b.DrainIn(), BothInSlotsFree(b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }
  for (uint8_t slots : SLOT_COUNTS)
  {
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 2048U, slots);
    Enumerate(b.dev, b.hw);
    for (int r = 0; r < 2; ++r)
    {
      size_t sent = 0;
      for (; b.hw.ep2_out.inflight; ++sent)
        HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
      TEST_ASSERT(sent == 4U + SlotsOf(slots));
      if (r == 1)
      {
        SetConfiguration(b.dev, b.hw, 1U), Run(b.dap);
        TEST_ASSERT(AllReceiving(b.hw.ep2_out));
        break;
      }
      Run(b.dap), b.DrainAndClear(), SetHalt(b.dev, b.hw, 2U), ClearHalt(b.dev, b.hw, 2U);
      TEST_ASSERT(AllReceiving(b.hw.ep2_out));
    }
  }
}

void TestV2HooksSessionGateAndPacketLimits()
{
  struct HookCtx
  {
    enum class LenMode
    {
      NORMAL,
      ZERO,
      OVERFLOW
    } mode = LenMode::NORMAL;
    size_t handled = 0U;
    std::vector<Bytes> seen_reqs;
    std::vector<std::pair<Bytes, Bytes>> posts;
  };
  auto len_hook = [](void* raw, const uint8_t* req, uint16_t avail, uint16_t& len) -> bool
  {
    auto* ctx = static_cast<HookCtx*>(raw);
    if (ctx->mode != HookCtx::LenMode::NORMAL)
      return (len = (ctx->mode == HookCtx::LenMode::ZERO)
                        ? 0U
                        : static_cast<uint16_t>(avail + 1U),
              true);
    if (avail < 2U || (req[0] != 0x80U && req[0] != 0x9FU) || avail < 2U + req[1])
      return false;
    return (len = static_cast<uint16_t>(2U + req[1]), true);
  };
  auto cmd_hook = [](void* raw, const uint8_t* req, uint16_t rl, uint8_t* resp,
                     uint16_t cap, uint16_t& out) -> bool
  {
    if (req[0] < 0x80U || req[0] > 0x9FU || cap < 3U) return false;
    auto* ctx = static_cast<HookCtx*>(raw);
    ++ctx->handled, ctx->seen_reqs.emplace_back(req, req + rl);
    return (resp[0] = req[0], resp[1] = 0U, resp[2] = static_cast<uint8_t>(rl), out = 3U,
            true);
  };
  auto post_hook =
      [](void* raw, const uint8_t* req, uint16_t rl, const uint8_t* resp, uint16_t ol)
  {
    static_cast<HookCtx*>(raw)->posts.emplace_back(Bytes(req, req + rl),
                                                   Bytes(resp, resp + ol));
  };
  {
    V2Bench b;
    HookCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx, len_hook, post_hook);
    Enumerate(b.dev, b.hw);
    Bytes v64(64U, 0x5AU), v128(128U, 0xA5U);
    v64[0] = 0x80U, v64[1] = 62U, v128[0] = 0x9FU, v128[1] = 126U;
    b.Send(v64), b.DrainIn();
    TEST_ASSERT(ctx.handled == 1U && ctx.posts.empty());
    HostOut(b.dev, b.hw.ep2_out, Bytes(v128.begin(), v128.begin() + 64));
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    HostOut(b.dev, b.hw.ep2_out, Bytes(v128.begin() + 64, v128.end()));
    Run(b.dap), b.DrainAndClear();
    TEST_ASSERT(ctx.handled == 2U && ctx.seen_reqs[1] == v128);
    b.Send({EXECUTE, 3U, INFO, PACKET_COUNT_ID, 0x80U, 1U, 0x11U, CONNECT, 2U}),
        b.DrainIn();
    TEST_ASSERT(ctx.posts.size() == 3U && ctx.posts[1].second == (Bytes{CONNECT, 0U}));
    for (auto m : {HookCtx::LenMode::ZERO, HookCtx::LenMode::OVERFLOW})
    {
      ctx.mode = m;
      TEST_ASSERT(b.Ex({EXECUTE, 1U, 0x80U, 1U, 0x55U}, 64U) == (Bytes{EXECUTE, 0xFFU}));
    }
  }
  {
    V2Bench b;
    HookCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx);
    Enumerate(b.dev, b.hw);
    b.Send({EXECUTE, 2U, INFO, PACKET_COUNT_ID, 0x80U, 1U, 0xAAU}), b.DrainIn();
    TEST_ASSERT(ctx.handled == 0U &&
                Responses(b.hw.ep1_in)[0] == (Bytes{EXECUTE, 0xFFU}));
  }
  struct MockResetGpio : LibXR::GPIO
  {
    bool state = true;
    bool Read() override { return state; }
    void Write(bool v) override { state = v; }
    ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
    ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
    ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  };
  {
    bool allow = false;
    MockResetGpio nrst;
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 2048U, 0U, &nrst);
    b.dap.SetSessionResetGate([](void* raw) { return *static_cast<bool*>(raw); }, &allow);
    b.SetupEnumerate();
    (void)b.Ex({U8(CommandId::SWJ_CLOCK), 0U, 9U, 0x3DU, 0U}, 64U);
    (void)b.Ex({CONNECT, SWD}, 64U), (void)b.Ex(CfgBytes(4U, 5U, 0U), 64U);
    (void)b.Ex({TRANSFER, 0U, 1U, DAP_TRANSFER_MATCH_MASK, 0xFFU, 0xFFU, 0U, 0U}, 64U);
    (void)b.Ex({U8(CommandId::SWJ_PINS), 0U, DAP_SWJ_NRESET, 0U, 0U, 0U, 0U}, 64U);
    TEST_ASSERT(!nrst.state);

    HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 8U, 0xFFU});
    SetConfiguration(b.dev, b.hw, 0U), Run(b.dap);
    TEST_ASSERT(b.swd.sequences == 0U && b.swd.clock_hz == 4000000U && !nrst.state);

    allow = true;
    SetConfiguration(b.dev, b.hw, 1U), Run(b.dap);
    SetConfiguration(b.dev, b.hw, 0U), Run(b.dap);
    TEST_ASSERT(nrst.state && b.swd.clock_hz == 1000000U &&
                b.swd.GetTransferPolicy().wait_retry == 100U);
    (void)b.Ex({CONNECT, SWD}, 64U);
    const Bytes mr =
        b.Ex({TRANSFER, 0U, 1U, U8(DAP_TRANSFER_RNW | DAP_TRANSFER_MATCH_VALUE), 0x78U,
              0x56U, 0xAAU, 0xAAU},
             64U);
    TEST_ASSERT((mr[2] & DAP_TRANSFER_MISMATCH) != 0U);
  }
  {
    JtagSimFixture fix(
        {{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true}});
    V2BenchT<64U, 8U, 128U> b(Speed::FULL, USBSpec::USB_2_0, 128U);
    const std::string long_vendor(300U, 'X');
    Dap2T<64U, 8U, 128U>::InfoStrings info{};
    info.vendor = long_vendor.c_str();
    b.dap.SetInfoStrings(info), b.dap.SetJtag(&fix.jtag);
    const Bytes big = b.Ex({INFO, VENDOR_ID}, 512U),
                blk = {TRANSFER_BLOCK, 0U, 1U, 0U, DAP_TRANSFER_RNW};
    Bytes tiny;
    TEST_ASSERT(big.size() == 257U && big[1] == 255U && big[256] == 0U &&
                b.TryEx(blk, tiny, 3U) == ErrorCode::ARG_ERR);
    (void)b.Ex({CONNECT, U8(Port::JTAG)}, 512U);
    TEST_ASSERT(b.TryEx(blk, tiny, 3U) == ErrorCode::ARG_ERR);

    const std::string v58(58U, 'V');
    info.vendor = v58.c_str(), b.dap.SetInfoStrings(info);
    b.SetupEnumerate(), b.ConnectSwd(0U, 0U, 0U, false);
    b.Send({INFO, PACKET_COUNT_ID}), b.Send({INFO, PACKET_COUNT_ID}), b.Send(Block(16U));
    b.Send({EXECUTE, 1U, TRANSFER_BLOCK, 0U, 16U, 0U, DAP_TRANSFER_RNW}), b.DrainIn();
    const auto r1 = Responses(b.hw.ep1_in);
    TEST_ASSERT(r1.size() == 4U && r1[2].size() == 4U && r1[2][3] == DAP_TRANSFER_ERROR &&
                r1[3][5] == DAP_TRANSFER_ERROR);
    b.hw.ep1_in.transfers.clear();
    b.dap.SetCommandHook(
        [](void*, const uint8_t*, uint16_t, uint8_t*, uint16_t, uint16_t&)
        { return false; }, nullptr,
        [](void*, const uint8_t* req, uint16_t avail, uint16_t& len)
        { return avail >= 1U && req[0] == 0x80U ? (len = 1U, true) : false; });
    b.Send({EXECUTE, 2U, INFO, VENDOR_ID, 0x80U}), b.DrainIn();
    const auto r2 = Responses(b.hw.ep1_in);
    TEST_ASSERT(r2.size() == 1U && r2[0].size() == 64U && r2[0][63] == 0xFFU);
  }
}

// ---- Async Queue, Wakeup & Backpressure (covers check_dap_wake_model.py) ----

void ArmAsyncBackpressure(V2Bench& b, uint32_t epoch, uint8_t base = 0U)
{
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t r[] = {INFO, 1U, static_cast<uint8_t>(base + i)};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, r, sizeof(r)));
  }
  const uint8_t blk[] = {INFO, 1U, 0xEEU};
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blk, sizeof(blk)));
}

void TestV2WakeBackpressureAndQueue()
{
  {
    V2Bench b;
    b.SetupEnumerate();
    TEST_ASSERT(!b.dap.HasPendingStepCommand() &&
                b.dap.WaitForWork(0U) == ErrorCode::TIMEOUT &&
                b.dap.WaitForWork(15U) == ErrorCode::TIMEOUT);
    b.dap.WakeStep(false);
    TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT &&
                b.dap.WaitForWork(500U, false) == ErrorCode::TIMEOUT &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    std::atomic<uint32_t> res{99U};
    std::thread idle(
        [&] { res.store(static_cast<uint32_t>(b.dap.WaitForWork(5000U, false))); });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    b.dap.WakeStep(false), idle.join();
    TEST_ASSERT(res.load() == static_cast<uint32_t>(ErrorCode::TIMEOUT));
    b.dap.WakeStep(false);
    TEST_ASSERT(b.dap.WaitForWork(100U, true) == ErrorCode::OK &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

    for (int i = 0; i < 6; ++i) b.Send({INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT && b.dap.HasPendingStepCommand());
    std::thread slot(
        [&] { res.store(static_cast<uint32_t>(b.dap.WaitForWork(1000U, false))); });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    InDone(b.dev, b.hw.ep1_in), slot.join();
    TEST_ASSERT(res.load() == static_cast<uint32_t>(ErrorCode::OK) &&
                b.dap.Step(0) == ErrorCode::OK && !b.dap.HasPendingStepCommand());
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 7U);
  }
  {
    V2Bench b;
    b.SetupEnumerate();
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});
    uint8_t buf[64] = {}, ok[] = {INFO, 1U, 0xEEU};
    uint16_t len = 0U;
    uint32_t ep1 = 0U, ep2 = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep1) &&
                b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2) && ep1 == ep2 &&
                b.dap.SubmitAsyncResponse(ep1, buf, 0U) &&
                b.dap.SubmitAsyncResponse(ep1, nullptr, 3U));
    ArmAsyncBackpressure(b, ep1);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT &&
                b.dap.SubmitAsyncResponse(ep1, ok, sizeof(ok)));
    b.DrainAndClear();

    SetConfiguration(b.dev, b.hw, 0U);
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2) &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT &&
                b.dap.SubmitAsyncResponse(ep1, ok, sizeof(ok)) &&
                Responses(b.hw.ep1_in).empty());
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2) &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    for (int i = 0; i < 8; ++i)
      TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, ok, sizeof(ok)));
    TEST_ASSERT(!b.hw.ep1_in.inflight);

    for (int i = 0; i < 6; ++i) b.Send({INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT &&
                !b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2));
    b.DrainAndClear();
    HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 16U, 0x11U, 0x22U});
    for (int i = 0; i < 5; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    TEST_ASSERT(!b.hw.ep2_out.inflight);
    uint8_t small[2] = {};
    TEST_ASSERT(!b.dap.TryTakeCommand(nullptr, 64U, len, ep2) && !b.hw.ep2_out.inflight &&
                !b.dap.TryTakeCommand(small, sizeof(small), len, ep2) &&
                b.hw.ep2_out.inflight);
    for (int i = 0; i < 5; ++i) TEST_ASSERT(b.dap.TryTakeCommand(buf, 64U, len, ep2));

    for (int i = 0; i < 16; ++i)
    {
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
      TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK &&
                  b.dap.Step(0) == ErrorCode::OK);
      InDone(b.dev, b.hw.ep1_in);
    }
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    b.hw.ep1_in.transfers.clear();

    ErrorCode (LibXR::Debug::Swd::* const legacy_ptr)(const SProto::Request&,
                                                      SProto::Response&) =
        &LibXR::Debug::Swd::TransferWithRetry;
    TEST_ASSERT(legacy_ptr != nullptr);
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2) &&
                buf[0] == TRANSFER_ABORT);
    const uint8_t bad_ab[] = {TRANSFER_ABORT, 0xFFU};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep2, bad_ab, sizeof(bad_ab)) &&
                Responses(b.hw.ep1_in).empty());
  }
  for (bool cw : {false, true})
  {
    V2Bench b;
    b.SetupEnumerate();
    for (int i = 0; i < 4; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t buf[64] = {}, retry[] = {INFO, 1U, 0xEEU};
    uint16_t len = 0U;
    uint32_t ep = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep) &&
                b.dap.TryTakeCommand(buf, sizeof(buf), len, ep));
    ArmAsyncBackpressure(b, ep);
    TEST_ASSERT(b.dap.WaitForWork(0U, cw) == ErrorCode::TIMEOUT);

    std::atomic<uint32_t> wres{99U};
    std::thread w1([&]
                   { wres.store(static_cast<uint32_t>(b.dap.WaitForWork(1000U, cw))); });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    InDone(b.dev, b.hw.ep1_in), w1.join();
    TEST_ASSERT(wres.load() == static_cast<uint32_t>(ErrorCode::OK));
    if (!cw)
      TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK &&
                  b.dap.WaitForWork(0U, true) == ErrorCode::OK);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT &&
                b.dap.SubmitAsyncResponse(ep, retry, sizeof(retry)) &&
                b.dap.WaitForWork(0U, cw) == ErrorCode::OK);
    b.DrainAndClear();
    while (b.dap.WaitForWork(0U, true) == ErrorCode::OK)
    {
    }
    ArmAsyncBackpressure(b, ep);
    std::thread w2([&]
                   { wres.store(static_cast<uint32_t>(b.dap.WaitForWork(2000U, cw))); });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    while (b.hw.ep1_in.inflight) InDone(b.dev, b.hw.ep1_in);
    w2.join();
    TEST_ASSERT(wres.load() == static_cast<uint32_t>(ErrorCode::OK));
    ErrorCode post = b.dap.WaitForWork(0U, true);
    if (!cw || post == ErrorCode::OK)
      TEST_ASSERT((cw || post == ErrorCode::OK) &&
                  (post = b.dap.WaitForWork(0U, true)) == ErrorCode::TIMEOUT);
    TEST_ASSERT(post == ErrorCode::TIMEOUT);
  }
  {
    V2Bench b;
    b.SetupEnumerate();
    for (int i = 0; i < 4; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t ep = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep));
    ArmAsyncBackpressure(b, ep), b.dap.CancelAsyncResponseWait();
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
    while (b.hw.ep1_in.inflight) InDone(b.dev, b.hw.ep1_in);
    Run(b.dap), b.DrainAndClear();
  }
  {
    V2Bench b;
    b.SetupEnumerate();
    std::atomic<uint32_t> hook_calls{0U};
    b.dap.SetCommandHook(
        +[](void* ctx, const uint8_t* req, uint16_t n, uint8_t* r, uint16_t cap,
            uint16_t& out) -> bool
        {
          if (n < 1U || req[0] != 0x80U || cap < 2U) return false;
          static_cast<std::atomic<uint32_t>*>(ctx)->fetch_add(1U);
          return (r[0] = 0x80U, r[1] = 0U, out = 2U, true);
        },
        &hook_calls);
    for (int i = 0; i < 6; ++i) b.Send({INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {0x80U});
    TEST_ASSERT(b.dap.Step(0U) == ErrorCode::TIMEOUT && b.dap.HasPendingStepCommand());
    std::atomic<uint32_t> sres{99U};
    std::thread stepper([&] { sres.store(static_cast<uint32_t>(b.dap.Step(1000U))); });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    SetConfiguration(b.dev, b.hw, 0U), stepper.join();
    TEST_ASSERT(sres.load() == static_cast<uint32_t>(ErrorCode::OK) &&
                !b.dap.HasPendingStepCommand() && hook_calls.load() == 0U);
  }
  for (int mode = 0; mode < 2; ++mode)
  {
    V2Bench b;
    b.SetupEnumerate();
    const auto script = Script(mode == 0 ? 150U : 120U);
    const size_t total = StreamLength(script);
    size_t next = 0U;
    std::atomic<uint32_t> stop{0U}, spurious{0U};
    auto irq = [&](bool isr)
    {
      if (b.hw.ep1_in.inflight) b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
      if (b.hw.ep2_out.inflight && next < script.size())
        b.hw.ep2_out.HostSends(isr, script[next++].command);
    };
    std::thread worker(
        [&]
        {
          if (mode == 0)
          {
            for (uint32_t it = 0U; stop.load(std::memory_order_acquire) == 0U; ++it)
              if ((it & 1U) == 0U)
              {
                if (b.dap.WaitForWork(2U, false) == ErrorCode::OK &&
                    b.dap.Step(0U) != ErrorCode::OK)
                  std::this_thread::yield();
              }
              else
                (void)b.dap.Step(2U);
            if (b.dap.Step(0U) == ErrorCode::OK) spurious.fetch_add(1U);
            return;
          }
          uint8_t cmd[1024] = {}, resp[1024] = {};
          uint16_t cl = 0U, rl = 0U;
          uint32_t ce = 0U, pe = 0U;
          bool pend = false;
          while (stop.load(std::memory_order_acquire) == 0U)
          {
            if (pend)
            {
              if (b.dap.SubmitAsyncResponse(pe, resp, rl))
                pend = false;
              else
                (void)b.dap.WaitForWork(2U, true);
            }
            else if (b.dap.TryTakeCommand(cmd, sizeof(cmd), cl, ce))
            {
              (void)b.dap.ExecuteExternal(cmd, cl, resp, sizeof(resp), rl);
              if (rl > 0U && !b.dap.SubmitAsyncResponse(ce, resp, rl))
                pend = true, pe = ce;
            }
            else
              (void)b.dap.WaitForWork(2U, true);
          }
        });
    std::thread intr(
        [&]
        {
          while (stop.load(std::memory_order_acquire) == 0U) b.dev.Irq(irq);
        });
    TEST_ASSERT(
        WaitUntil([&] { return b.hw.ep1_in.transfer_count.load() >= total; }, 120));
    stop.store(1U, std::memory_order_release), worker.join(), intr.join();
    CheckStream(b.hw.ep1_in.transfers, script);
    TEST_ASSERT(spurious.load() == 0U && b.dap.Step(0U) == ErrorCode::TIMEOUT &&
                b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  }
}

// ---- SWD, Abort Priority, External Isolation & Unbind Guards ----

void TestV2SwdParityAndRetryConfig()
{
  {
    V2Bench b;
    (void)b.Ex({CONNECT, SWD}, 64U);
    const uint8_t ap_rd =
        U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A2 | DAP_TRANSFER_A3);
    const struct
    {
      Bytes req;
      unsigned bad;
      uint16_t done, len;
      size_t ai, di;
    } cs[] = {
        {{TRANSFER_BLOCK, 0U, 3U, 0U, ap_rd}, 2U, 0U, 4U, 3U, 0U},
        {{TRANSFER_BLOCK, 0U, 3U, 0U, ap_rd}, 3U, 1U, 8U, 3U, 4U},
        {{TRANSFER, 0U, 2U, ap_rd, ap_rd}, 2U, 0U, 3U, 2U, 0U},
        {{TRANSFER, 0U, 3U, ap_rd, ap_rd, ap_rd}, 3U, 1U, 7U, 2U, 3U},
    };
    for (const auto& c : cs)
    {
      b.swd.ResetStats();
      b.swd.handler =
          [bad = c.bad](const SProto::Request&, SProto::Response& r, unsigned n)
      {
        r.ack = SProto::Ack::OK, r.parity_ok = (n != bad);
        r.rdata = (n == 2U) ? 0xAABBCCDDU : (0xBAD00000U + n);
      };
      const Bytes resp = b.Ex(c.req, 64U);
      const uint16_t got = (c.ai == 3U) ? ReadLe16(resp, 1U) : resp[1];
      TEST_ASSERT(got == c.done && resp[c.ai] == (DAP_TRANSFER_OK | DAP_TRANSFER_ERROR) &&
                  resp.size() == c.len && b.swd.rdbuff_calls == 0U);
      if (c.di != 0U) TEST_ASSERT(ReadLe32(resp, c.di) == 0xAABBCCDDU);
    }
    (void)b.Ex(CfgBytes(3U, 0U, 0U), 64U), b.swd.ResetStats(), b.swd.handler = nullptr;
    const Bytes blk1 = {TRANSFER_BLOCK, 0U, 1U, 0U, ap_rd};
    (void)b.Ex(blk1, 64U);
    TEST_ASSERT(b.swd.transfer_calls == 2U && b.swd.idle_cycles_sum == 6U);
    b.swd.ResetStats(), b.swd.return_wait = true;
    TEST_ASSERT(b.Ex(blk1, 64U)[3] == DAP_TRANSFER_WAIT && b.swd.transfer_calls == 1U &&
                b.swd.idle_cycles_sum == 3U);
  }
  {
    V2Bench b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 1000U, 0U);
    const std::pair<Bytes, size_t> ac[] = {
        {{TRANSFER, 0U, 1U, 0U, 0x11U, 0x22U, 0x33U, 0x44U}, 3U},
        {{TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}, 3U},
        {{TRANSFER, 0U, 1U, U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW)}, 3U},
        {{TRANSFER, 0U, 1U,
          U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_MATCH_VALUE), 0U, 0U,
          0U, 0U},
         3U},
        {{TRANSFER_BLOCK, 0U, 2U, 0U, 0U, 1U, 0U, 0U, 0U, 2U, 0U, 0U, 0U}, 4U},
        {{TRANSFER_BLOCK, 0U, 2U, 0U, DAP_TRANSFER_RNW}, 4U},
        {{TRANSFER_BLOCK, 0U, 2U, 0U, U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW)}, 4U},
        {{U8(CommandId::WRITE_ABORT), 0U, 0x1EU, 0U, 0U, 0U}, 2U},
    };
    for (const auto& [req, min_len] : ac)
    {
      b.swd.ResetStats();
      b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
      {
        r.ack = SProto::Ack::WAIT, r.parity_ok = true;
        if (n == 1U) HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
      };
      b.Send(req), b.DrainIn();
      if (req[0] == U8(CommandId::WRITE_ABORT))
      {
        TEST_ASSERT(b.swd.transfer_calls == 1U && b.hw.ep1_in.transfers.size() == 1U &&
                    b.hw.ep1_in.transfers[0] ==
                        (Bytes{U8(CommandId::WRITE_ABORT), U8(Status::ERROR)}));
      }
      else
      {
        TEST_ASSERT(b.swd.transfer_calls <= 2U && b.hw.ep1_in.transfers.size() == 1U &&
                    b.hw.ep1_in.transfers[0].size() >= min_len);
      }
      b.hw.ep1_in.transfers.clear(), b.swd.handler = nullptr;
      b.Send({TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}), b.DrainIn();
      TEST_ASSERT(b.hw.ep1_in.transfers.size() == 1U &&
                  b.hw.ep1_in.transfers[0][1] == 1U &&
                  b.hw.ep1_in.transfers[0][2] == DAP_TRANSFER_OK);
      b.hw.ep1_in.transfers.clear();
    }
  }
}

void TestV2AbortPriorityAndFaultPreservation()
{
  {
    V2Bench b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 2U, 2U);
    enum class FM
    {
      TAIL_WAIT,
      FIRST_FAULT,
      SECOND_FAULT,
      TAIL_FAULT
    };
    const uint8_t ap_rd = U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW),
                  ap_wr = DAP_TRANSFER_APNDP;
    const struct
    {
      Bytes req;
      FM mode;
      uint8_t done;
      size_t ai;
      uint8_t ack;
    } cs[] = {
        {{TRANSFER_BLOCK, 0U, 1U, 0U, ap_wr, 1U, 2U, 3U, 4U},
         FM::TAIL_WAIT,
         1U,
         3U,
         DAP_TRANSFER_OK},
        {{TRANSFER_BLOCK, 0U, 2U, 0U, ap_rd}, FM::TAIL_WAIT, 1U, 3U, DAP_TRANSFER_OK},
        {{TRANSFER_BLOCK, 0U, 1U, 0U, ap_wr, 1U, 2U, 3U, 4U},
         FM::FIRST_FAULT,
         0U,
         3U,
         DAP_TRANSFER_FAULT},
        {{TRANSFER, 0U, 1U, U8(ap_rd | DAP_TRANSFER_MATCH_VALUE), 1U, 2U, 3U, 4U},
         FM::SECOND_FAULT,
         0U,
         2U,
         DAP_TRANSFER_FAULT},
        {{TRANSFER, 0U, 1U,
          U8(DAP_TRANSFER_RNW | DAP_TRANSFER_MATCH_VALUE | DAP_TRANSFER_A2), 1U, 2U, 3U,
          4U},
         FM::FIRST_FAULT,
         0U,
         2U,
         DAP_TRANSFER_FAULT},
        {{TRANSFER, 0U, 2U, ap_rd, ap_rd}, FM::SECOND_FAULT, 0U, 2U, DAP_TRANSFER_FAULT},
        {{TRANSFER_BLOCK, 0U, 2U, 0U, ap_rd},
         FM::SECOND_FAULT,
         0U,
         3U,
         DAP_TRANSFER_FAULT},
        {{TRANSFER, 0U, 1U, ap_wr, 1U, 2U, 3U, 4U},
         FM::TAIL_FAULT,
         1U,
         2U,
         DAP_TRANSFER_FAULT},
        {{TRANSFER_BLOCK, 0U, 1U, 0U, ap_wr, 5U, 6U, 7U, 8U},
         FM::TAIL_FAULT,
         1U,
         3U,
         DAP_TRANSFER_FAULT},
    };
    for (const auto& c : cs)
    {
      b.swd.transfer_calls = 0U;
      b.swd.handler =
          [&, m = c.mode](const SProto::Request& req, SProto::Response& r, unsigned n)
      {
        r.parity_ok = true;
        if (m == FM::TAIL_WAIT && req.port == SProto::Port::AP)
        {
          r.ack = SProto::Ack::OK, r.rdata = 0xCAFEBABEU;
          return;
        }
        if ((m == FM::SECOND_FAULT && n == 1U) ||
            (m == FM::TAIL_FAULT && n == 1U && req.port == SProto::Port::AP && !req.rnw))
        {
          r.ack = SProto::Ack::OK, r.rdata = 0x11112222U;
          return;
        }
        HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
        r.ack = (m == FM::TAIL_WAIT) ? SProto::Ack::WAIT : SProto::Ack::FAULT;
      };
      b.Send(c.req), b.DrainIn();
    }
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(resps.size() == sizeof(cs) / sizeof(cs[0]));
    for (size_t i = 0; i < resps.size(); ++i)
      TEST_ASSERT(resps[i][0] == cs[i].req[0] && resps[i][1] == cs[i].done &&
                  resps[i][cs[i].ai] == cs[i].ack);
  }
  {
    JtagSimFixture fix(
        {{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true}});
    V2Bench b;
    b.SetupEnumerate(), b.ConnectJtag(fix.jtag, {4U}, 0U, 2U, 2U);
    b.Send({TRANSFER, 0U, 1U, DAP_TRANSFER_A2, 0U, 0U, 0U, 0x50U}), b.DrainAndClear();
    uint8_t inject_ack = 0xFFU;
    fix.jtag.on_shift_dr_ = [&](unsigned, uint32_t bits, const uint8_t* in, uint8_t* out)
    {
      if (out != nullptr && fix.jtag.IsRdbuffShift(bits, in) && inject_ack != 0xFFU)
        return (HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT}),
                SetJtagDrAck(out, inject_ack), true);
      return false;
    };
    const struct
    {
      uint8_t raw, exp;
    } jcs[] = {{4U, DAP_TRANSFER_FAULT}, {0U, 7U}};
    for (const auto& c : jcs)
    {
      inject_ack = c.raw;
      b.Send({TRANSFER, 0U, 1U,
              U8(DAP_TRANSFER_RNW | DAP_TRANSFER_MATCH_VALUE | DAP_TRANSFER_A2), 0xAAU,
              0xBBU, 0xCCU, 0xDDU});
      b.Send({TRANSFER, 0U, 1U, DAP_TRANSFER_APNDP, 1U, 2U, 3U, 4U});
      b.Send({TRANSFER_BLOCK, 0U, 1U, 0U, DAP_TRANSFER_APNDP, 5U, 6U, 7U, 8U}),
          b.DrainIn();
    }
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(resps.size() == 6U);
    for (size_t i = 0; i < 2U; ++i)
      TEST_ASSERT(resps[3U * i][2] == jcs[i].exp && resps[3U * i + 1U][1] == 1U &&
                  resps[3U * i + 1U][2] == jcs[i].exp && resps[3U * i + 2U][1] == 1U &&
                  resps[3U * i + 2U][3] == jcs[i].exp);
  }
  {
    V2Bench b;
    b.SetupEnumerate(), (void)b.Ex({CONNECT, SWD}, 64U),
        (void)b.Ex(CfgBytes(0U, 4U, 0U), 64U);
    const Bytes dp_read = {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW};
    b.dap.RequestExternalAbort();
    Bytes r = b.Ex(dp_read, 64U);
    TEST_ASSERT(r.size() == 7U && r[1] == 1U && r[2] == DAP_TRANSFER_OK);

    b.swd.transfer_calls = 0U;
    b.swd.handler = [&](const SProto::Request&, SProto::Response& rsp, unsigned n)
    {
      if (n == 1U) b.dap.RequestExternalAbort();
      rsp.ack = SProto::Ack::WAIT, rsp.parity_ok = true;
    };
    r = b.Ex(dp_read, 64U);
    TEST_ASSERT(b.swd.transfer_calls == 1U && r.size() == 3U && r[1] == 0U);
    b.swd.handler = nullptr, r = b.Ex(dp_read, 64U);
    TEST_ASSERT(r.size() == 7U && r[1] == 1U);

    b.ConnectSwd(0U, 4U, 0U), b.swd.transfer_calls = 0U;
    b.swd.handler = [&](const SProto::Request& req, SProto::Response& rsp, unsigned n)
    {
      if (n == 1U) b.dap.RequestExternalAbort();
      rsp.ack = (n >= 3U) ? SProto::Ack::OK : SProto::Ack::WAIT, rsp.parity_ok = true;
      if (req.rnw) rsp.rdata = 0x12345678U;
    };
    b.Send(dp_read), b.DrainIn();
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(b.swd.transfer_calls == 3U && resps.size() == 1U && resps[0][1] == 1U &&
                resps[0][2] == DAP_TRANSFER_OK);
  }
}

void TestV2AbortSourcesAndUnbindGuards()
{
  {
    V2Bench b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 0U, 10U);
    auto arm = [&](unsigned at)
    {
      b.swd.ResetStats();
      b.swd.handler = [&, at](const SProto::Request& req, SProto::Response& r, unsigned n)
      {
        if (req.rnw) r.rdata = 0x12345678U;
        r.ack = SProto::Ack::OK, r.parity_ok = true;
        if (n == at) HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
      };
    };
    arm(2U);
    const Bytes r1 = b.ExchangeCmd(
        {TRANSFER_BLOCK, 0U, 4U, 0U,
         U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A2 | DAP_TRANSFER_A3)});
    TEST_ASSERT(ReadLe16(r1, 1U) == 1U && r1[3] == DAP_TRANSFER_OK &&
                b.swd.rdbuff_calls == 0U);
    Bytes bw{TRANSFER_BLOCK, 0U, 4U, 0U,
             U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_A2 | DAP_TRANSFER_A3)};
    for (uint32_t i = 0; i < 4U; ++i) AppendLe32(bw, 0xA000U + i);
    arm(2U);
    const Bytes r2 = b.ExchangeCmd(bw);
    TEST_ASSERT(ReadLe16(r2, 1U) == 2U && b.swd.rdbuff_calls == 0U);
    arm(2U);
    TEST_ASSERT(b.ExchangeCmd(Cmd32(
                    {TRANSFER, 0U, 1U,
                     U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2 | DAP_TRANSFER_MATCH_VALUE)},
                    0xFFFFFFFFU))[2] == DAP_TRANSFER_OK &&
                b.swd.transfer_calls == 2U);
  }
  {
    JtagSimFixture fix(
        {{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true}});
    V2Bench b;
    b.SetupEnumerate(), b.ConnectJtag(fix.jtag, {4U}, 0U, 10U, 10U);
    fix.jtag.on_shift_dr_ = [&](unsigned n, uint32_t, const uint8_t*, uint8_t*)
    { return n == 2U ? (HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT}), false) : false; };
    const Bytes jb = b.ExchangeCmd(
        {TRANSFER_BLOCK, 0U, 5U, 0U, U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2)});
    TEST_ASSERT(ReadLe16(jb, 1U) < 5U && jb[3] == DAP_TRANSFER_OK);
    fix.jtag.shift_dr_calls_ = 0U;
    TEST_ASSERT(b.ExchangeCmd(Cmd32(
                    {TRANSFER, 0U, 1U,
                     U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2 | DAP_TRANSFER_MATCH_VALUE)},
                    0xCAFEBABEU))[2] == DAP_TRANSFER_OK &&
                fix.jtag.shift_dr_calls_ <= 3U);
  }
  {
    V2Bench b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 20U, 0U);
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      r.ack = SProto::Ack::WAIT, r.parity_ok = true;
      if (n == 1U)
      {
        for (int i = 0; i < 3; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
        TEST_ASSERT(b.hw.ep2_out.inflight);
        HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
        TEST_ASSERT(b.hw.ep2_out.inflight);
      }
    };
    b.Send({TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}), b.DrainIn();
    TEST_ASSERT(b.swd.transfer_calls == 1U && Responses(b.hw.ep1_in).size() == 4U);
  }
  {
    V2BenchT<64U, 8U, 256U> b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 20U, 0U);
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        Bytes c0(64U, 0U);
        c0[0] = TRANSFER_ABORT;
        const Bytes z(64U, 0U);
        HostOut(b.dev, b.hw.ep2_out, c0);
        for (int i = 0; i < 3; ++i) HostOut(b.dev, b.hw.ep2_out, z);
        HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});
      }
      r.ack = SProto::Ack::WAIT, r.parity_ok = true;
    };
    b.Send({TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}), b.DrainIn();
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(b.swd.transfer_calls == 1U && resps.size() == 2U && resps[0][1] == 0U &&
                resps[1].size() == 9U);
  }
  {
    V2Bench b;
    b.SetupEnumerate(), HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
    Bytes pad(64U, 0U);
    pad[0] = TRANSFER_ABORT;
    HostOut(b.dev, b.hw.ep2_out, pad),
        HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t ep = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, 64U, len, ep) && len == 1U &&
                b.dap.TryTakeCommand(buf, 64U, len, ep) && len == 64U &&
                b.dap.TryTakeCommand(buf, 64U, len, ep) && len == 2U);
    b.DrainAndClear();
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT}),
        HostOut(b.dev, b.hw.ep2_out, {CONNECT, SWD});
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}), Run(b.dap),
        b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U &&
                Responses(b.hw.ep1_in)[1][2] == DAP_TRANSFER_OK);
    (void)b.Ex({CONNECT, SWD}, 64U);
    TEST_ASSERT(b.Ex({TRANSFER_ABORT}, 64U).empty());
    const Bytes dp = b.Ex({TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}, 64U);
    TEST_ASSERT(dp[1] == 1U && dp[2] == DAP_TRANSFER_OK);
  }
  {
    bool allow = false;
    V2Bench b;
    b.dap.SetSessionResetGate([](void* raw) { return *static_cast<bool*>(raw); }, &allow);
    b.SetupEnumerate();
    const Bytes xfer2 = {TRANSFER, 0U, 2U, DAP_TRANSFER_RNW, DAP_TRANSFER_RNW};
    (void)b.Ex({CONNECT, SWD}, 64U);
    bool unb = false;
    b.swd.handler = [&](const SProto::Request& req, SProto::Response& r, unsigned n)
    {
      if (n == 1U && !unb) unb = true, SetConfiguration(b.dev, b.hw, 0U);
      if (req.rnw) r.rdata = (n == 1U) ? 0x12345678U : 0x9ABCDEF0U;
      r.ack = SProto::Ack::OK, r.parity_ok = true;
    };
    const Bytes ext_r = b.Ex(xfer2, 64U);
    TEST_ASSERT(unb && b.swd.transfer_calls == 2U &&
                ext_r == (Bytes{TRANSFER, 2U, DAP_TRANSFER_OK, 0x78U, 0x56U, 0x34U, 0x12U,
                                0xF0U, 0xDEU, 0xBCU, 0x9AU}));
    allow = true, SetConfiguration(b.dev, b.hw, 1U), Run(b.dap),
    b.ConnectSwd(0U, 0U, 0U, false), b.DrainAndClear();
    b.swd.transfer_calls = 0U, unb = false, b.Send(xfer2);
    TEST_ASSERT(unb && b.swd.transfer_calls == 1U && !b.hw.ep1_in.inflight &&
                Responses(b.hw.ep1_in).empty());

    SetConfiguration(b.dev, b.hw, 1U), Run(b.dap), b.ConnectSwd(), b.DrainAndClear(),
        b.swd.transfer_calls = 0U;
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      if (n == 2U) SetConfiguration(b.dev, b.hw, 0U);
      r.ack = SProto::Ack::OK, r.parity_ok = true, r.rdata = 0xCAFEBABEU;
    };
    b.Send({TRANSFER, 0U, 2U, U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW),
            DAP_TRANSFER_APNDP, 1U, 2U, 3U, 4U});
    TEST_ASSERT(b.swd.transfer_calls == 2U && !b.hw.ep1_in.inflight &&
                Responses(b.hw.ep1_in).empty());
  }
  for (int mode = 0; mode < 4; ++mode)
  {
    V2Bench b;
    b.SetupEnumerate();
    const Bytes tail = {TRANSFER_BLOCK, 0U,    1U,    0U,   DAP_TRANSFER_APNDP,
                        0x78U,          0x56U, 0x34U, 0x12U};
    Bytes cmd = {EXECUTE, 2U};
    if (mode < 2)
    {
      b.ConnectSwd(0U, 0U, 0U, false);
      b.swd.on_sequence = [&]
      {
        if (mode == 0)
          SetConfiguration(b.dev, b.hw, 0U);
        else
          HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
      };
      cmd.insert(cmd.end(), {SWJ_SEQUENCE, 1U, 0xFFU});
    }
    else if (mode == 2)
    {
      b.ConnectSwd(0U, 0U, 0U, false);
      b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
      {
        if (n == 1U) HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
        r.ack = SProto::Ack::OK, r.parity_ok = true, r.rdata = 0x12345678U;
      };
      cmd.insert(cmd.end(), {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW});
    }
    else
    {
      b.swd.on_enter_swd = [&]() { HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT}); };
      cmd.insert(cmd.end(), {CONNECT, SWD});
    }
    cmd.insert(cmd.end(), tail.begin(), tail.end()), b.Send(cmd);
    if (mode != 0) b.DrainIn();
    TEST_ASSERT(b.swd.transfer_calls == (mode == 2 ? 1U : 0U));
    if (mode != 0)
      TEST_ASSERT(Responses(b.hw.ep1_in).size() == 1U &&
                  Responses(b.hw.ep1_in)[0][1] == 1U);
  }
  {
    V2Bench b;
    b.SetupEnumerate(), b.ConnectSwd(0U, 2U, 0U);
    b.dap.block_service = true;
    for (int i = 0; i < 3; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW});
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT}),
        HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t ep = 0U;
    for (int i = 0; i < 3; ++i) TEST_ASSERT(b.dap.TryTakeCommand(buf, 64U, len, ep));
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      if (n == 1U) b.dap.block_service = false, b.dap.TriggerService();
      r.ack = (n <= 2U) ? SProto::Ack::WAIT : SProto::Ack::OK, r.parity_ok = true,
      r.rdata = 0x11223344U;
    };
    TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK && b.swd.transfer_calls == 3U);
    while (b.hw.ep1_in.inflight) InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(Responses(b.hw.ep1_in)[0][2] == DAP_TRANSFER_OK);
    for (int i = 0; i < 2; ++i)
      TEST_ASSERT(b.dap.TryTakeCommand(buf, 64U, len, ep) && buf[0] == TRANSFER_ABORT);
    b.hw.ep1_in.transfers.clear();

    b.dap.block_service = true;
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW});
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER, 0U, 1U, DAP_TRANSFER_RNW});
    for (int i = 0; i < 3; ++i) HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    b.swd.transfer_calls = 0U;
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      if (n == 1U) HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
      r.ack = SProto::Ack::OK, r.parity_ok = true;
    };
    TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK && b.swd.transfer_calls == 1U);
    b.swd.transfer_calls = 0U;
    b.swd.handler = [&](const SProto::Request&, SProto::Response& r, unsigned n)
    {
      if (n == 1U) b.dap.block_service = false, b.dap.TriggerService();
      r.ack = (n <= 2U) ? SProto::Ack::WAIT : SProto::Ack::OK, r.parity_ok = true;
    };
    TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK && b.swd.transfer_calls == 3U);
    while (b.hw.ep1_in.inflight) InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U);
    for (int i = 0; i < 3; ++i)
      TEST_ASSERT(b.dap.TryTakeCommand(buf, 64U, len, ep) && buf[0] == INFO);
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, 64U, len, ep));
  }
}

// ---- JTAG Suite, Stage-2 RDBUFF, Pipelined Block & Chain Parity ----

void TestV2JtagSuiteAndConfigure()
{
  constexpr uint8_t CAPABILITIES = U8(InfoId::CAPABILITIES),
                    DISCONNECT = U8(CommandId::DISCONNECT),
                    WRITE_ABORT = U8(CommandId::WRITE_ABORT),
                    SWJ_CLOCK = U8(CommandId::SWJ_CLOCK),
                    JTAG_SEQUENCE = U8(CommandId::JTAG_SEQUENCE),
                    JTAG_CONFIGURE = U8(CommandId::JTAG_CONFIGURE),
                    JTAG_IDCODE = U8(CommandId::JTAG_IDCODE), JTAG_PORT = U8(Port::JTAG);
  JtagSimFixture fix(
      {{5U, 0x1BA00477U, 1U, false},
       {4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true},
       {4U, 0x2BA00477U, JProto::JTAG_IR_IDCODE, false}});
  V2Bench b;
  Enumerate(b.dev, b.hw);
  TEST_ASSERT((b.ExchangeCmd({INFO, CAPABILITIES})[2] & DAP_CAP_JTAG) == 0U);
  b.dap.SetJtag(&fix.jtag);
  TEST_ASSERT((b.ExchangeCmd({INFO, CAPABILITIES})[2] & DAP_CAP_JTAG) != 0U);

  TEST_ASSERT(b.ExchangeCmd({CONNECT, JTAG_PORT})[1] == JTAG_PORT &&
              b.ExchangeCmd(Cmd32({SWJ_CLOCK}, 1'000'000U))[1] == 0U &&
              b.ExchangeCmd({JTAG_CONFIGURE, 3U, 5U, 4U, 4U})[1] == 0U &&
              b.ExchangeCmd({JTAG_CONFIGURE, 1U, 33U})[1] == 0xFFU &&
              b.ExchangeCmd({JTAG_CONFIGURE, 2U, 4U, 0U})[1] == 0xFFU);
  TEST_ASSERT(ReadLe32(b.ExchangeCmd({JTAG_IDCODE, 0U}), 2U) == 0x1BA00477U &&
              ReadLe32(b.ExchangeCmd({JTAG_IDCODE, 1U}), 2U) ==
                  JSim::JtagDebugPort::JTAG_DP_IDCODE &&
              ReadLe32(b.ExchangeCmd({JTAG_IDCODE, 2U}), 2U) == 0x2BA00477U &&
              b.ExchangeCmd({JTAG_IDCODE, 3U})[1] == 0xFFU);
  {
    const unsigned e0 = fix.target.wire.tck_rising_edges;
    const Bytes jseq = b.ExchangeCmd({JTAG_SEQUENCE, 2U, U8(JTAG_SEQUENCE_TMS | 5U), 0U,
                                      JTAG_SEQUENCE_TDO, 0xAAU, 0x55U, 0x12U, 0x34U,
                                      0x56U, 0x78U, 0x9AU, 0xBCU});
    TEST_ASSERT(jseq.size() == 10U && fix.target.wire.tck_rising_edges == e0 + 69U &&
                b.ExchangeCmd({JTAG_SEQUENCE, 4U, U8(JTAG_SEQUENCE_TMS | 5U), 0U, 1U, 0U,
                               U8(JTAG_SEQUENCE_TMS | 1U), 0U, 2U, 0U})[1] == 0U);
    const Bytes cap =
        b.ExchangeCmd({JTAG_SEQUENCE, 1U, U8(JTAG_SEQUENCE_TDO | 32U), 0U, 0U, 0U, 0U});
    TEST_ASSERT(ReadLe32(cap, 2U) == 0x1BA00477U &&
                fix.target.wire.State() == LibXR::Debug::TapState::SHIFT_DR);

    Bytes xfer = Cmd32({TRANSFER, 1U, 2U, DAP_TRANSFER_A2}, 0x50000000U);
    xfer.push_back(DAP_TRANSFER_RNW | DAP_TRANSFER_A2);
    TEST_ASSERT((ReadLe32(b.ExchangeCmd(xfer), 3U) & 0xF0000000U) == 0xF0000000U);

    const unsigned swd_seqs = b.swd.sequences;
    TEST_ASSERT(b.ExchangeCmd({SWJ_SEQUENCE, 7U, 0x5FU})[1] == 0U &&
                b.swd.sequences == swd_seqs &&
                fix.target.wire.State() == LibXR::Debug::TapState::SELECT_DR_SCAN);
  }
  {
    TEST_ASSERT(b.ExchangeCmd(CfgBytes(2U, 8U, 4U))[1] == 0U);
    Bytes setup = Cmd32({TRANSFER, 1U, 3U, DAP_TRANSFER_A3}, 0U);
    setup.push_back(DAP_TRANSFER_APNDP), AppendLe32(setup, 0x23000012U);
    setup.push_back(DAP_TRANSFER_APNDP | DAP_TRANSFER_A2);
    AppendLe32(setup, JSim::TargetMemory::CPUID);
    TEST_ASSERT(b.ExchangeCmd(setup)[2] == DAP_TRANSFER_OK);

    Bytes mm = Cmd32({TRANSFER, 1U, 2U, DAP_TRANSFER_MATCH_MASK}, 0xFFFFU);
    mm.push_back(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A3 |
                 DAP_TRANSFER_A2 | DAP_TRANSFER_MATCH_VALUE);
    AppendLe32(mm, 0xDEADU);
    TEST_ASSERT(b.ExchangeCmd(mm)[2] == (DAP_TRANSFER_OK | DAP_TRANSFER_MISMATCH));

    Bytes match_ok = Cmd32({TRANSFER, 1U, 3U, DAP_TRANSFER_APNDP | DAP_TRANSFER_A2},
                           JSim::TargetMemory::CPUID);
    match_ok.insert(match_ok.end(), mm.begin() + 3, mm.end());
    match_ok[match_ok.size() - 4] = 0x41U, match_ok[match_ok.size() - 3] = 0xC2U;
    TEST_ASSERT(b.ExchangeCmd(match_ok)[2] == DAP_TRANSFER_OK &&
                b.ExchangeCmd(CfgBytes(0U, 1U, 0U))[1] == 0U);

    fix.target.dp.inject_wait = 10U;
    Bytes rcpu = Cmd32({TRANSFER, 1U, 2U, DAP_TRANSFER_APNDP | DAP_TRANSFER_A2},
                       JSim::TargetMemory::CPUID);
    rcpu.push_back(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A3 |
                   DAP_TRANSFER_A2);
    TEST_ASSERT(b.ExchangeCmd(rcpu)[2] == DAP_TRANSFER_WAIT &&
                b.ExchangeCmd(Cmd32({WRITE_ABORT, 1U}, 1U))[1] == 0U &&
                fix.target.dp.inject_wait == 0U &&
                ReadLe32(b.ExchangeCmd(rcpu), 3U) == 0x410FC241U);

    TEST_ASSERT(b.ExchangeCmd({DISCONNECT})[1] == 0U &&
                b.ExchangeCmd({JTAG_IDCODE, 1U})[1] == 0xFFU &&
                b.ExchangeCmd({CONNECT, JTAG_PORT})[1] == JTAG_PORT &&
                b.ExchangeCmd({JTAG_IDCODE, 1U})[1] == 0xFFU);
    SetConfiguration(b.dev, b.hw, 0U), SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.ExchangeCmd({CONNECT, JTAG_PORT})[1] == JTAG_PORT &&
                b.ExchangeCmd({JTAG_CONFIGURE, 3U, 5U, 4U, 4U})[1] == 0U &&
                ReadLe32(b.ExchangeCmd({JTAG_IDCODE, 1U}), 2U) ==
                    JSim::JtagDebugPort::JTAG_DP_IDCODE);
  }
  TEST_ASSERT(fix.target.wire.protocol_errors == 0U);

  uint8_t bad_lens[1] = {33U};
  JProto::ChainConfig bad_chain{1U, 0U, bad_lens};
  LibXR::Debug::JtagDp dp(fix.jtag, &bad_chain);
  JProto::Response jr{};
  TEST_ASSERT(dp.Transfer(JProto::MakeDpRequest(true, 0U, 0U), jr) == ErrorCode::ARG_ERR);

  Bytes seq64{JTAG_SEQUENCE, 7U};
  for (int i = 0; i < 6; ++i)
    seq64.push_back(JTAG_SEQUENCE_TMS), seq64.insert(seq64.end(), 8U, 0U);
  seq64.push_back(56U), seq64.insert(seq64.end(), 7U, 0U);
  HostOut(b.dev, b.hw.ep2_out, seq64), Run(b.dap);
  TEST_ASSERT(b.hw.ep1_in.inflight && b.hw.ep1_in.InFlight()[0] == JTAG_SEQUENCE);
  b.DrainIn();

  Bytes bq{QUEUE,       3U, JTAG_CONFIGURE, 1U, 4U,
           JTAG_IDCODE, 0U, JTAG_SEQUENCE,  1U, U8(JTAG_SEQUENCE_TMS | 5U),
           0U};
  const Bytes qr = b.ExchangeCmd(bq);
  bq[0] = EXECUTE;
  TEST_ASSERT(qr[0] == EXECUTE && qr[1] == 3U && b.ExchangeCmd(bq) == qr);
}

void TestV2JtagStage2AndPipelinedBlock()
{
  {
    JtagSimFixture fix(
        {{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true}});
    V2Bench b;
    b.SetupEnumerate(), b.ConnectJtag(fix.jtag, {4U}, 2U, 3U, 0U);
    unsigned wait_left = 0U, wait_calls = 0U;
    bool rdbuff_wait = false, zero_rdbuff = false, ones_id = false;
    fix.jtag.on_shift_dr_ = [&](unsigned, uint32_t bits, const uint8_t* in, uint8_t* out)
    {
      if (out != nullptr && fix.jtag.IsRdbuffShift(bits, in))
      {
        if (wait_left > 0U) return (--wait_left, SetJtagDrAck(out, 1U), true);
        if (zero_rdbuff) return (SetJtagDrAck(out, 2U), true);
        if (rdbuff_wait)
        {
          if (++wait_calls == 1U) HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
          return (SetJtagDrAck(out, 1U), true);
        }
      }
      if (ones_id && bits == 32U && out != nullptr &&
          fix.jtag.last_ir_val_ == JProto::JTAG_IR_IDCODE)
        return (std::memset(out, 0xFF, 4U), true);
      return false;
    };
    (void)b.Ex({TRANSFER, 0U, 2U, DAP_TRANSFER_A2, 0U, 0U, 0U, 0x50U, DAP_TRANSFER_A3,
                0xF0U, 0U, 0U, 0U});
    const Bytes dp_ctrl = {TRANSFER, 0U, 1U, U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2)},
                ap_idr = {TRANSFER, 0U, 1U,
                          U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A2 |
                             DAP_TRANSFER_A3)};
    for (const Bytes& rq : {dp_ctrl, ap_idr})
    {
      wait_left = 2U, fix.jtag.idle_sum_ = 0U;
      const Bytes r = b.Ex(rq, 64U);
      TEST_ASSERT(r[1] == 1U && r[2] == DAP_TRANSFER_OK && fix.jtag.idle_sum_ == 8U);
    }
    wait_left = 10U;
    TEST_ASSERT(b.Ex(dp_ctrl, 64U)[2] == DAP_TRANSFER_WAIT);
    wait_left = 0U;

    const Bytes tcfg_hi = CfgBytes(0U, 1000U, 0U);
    (void)b.Ex(tcfg_hi, 64U), b.Send(tcfg_hi), b.DrainAndClear();
    rdbuff_wait = true, b.Send(dp_ctrl), b.DrainIn();
    TEST_ASSERT(wait_calls == 1U && Responses(b.hw.ep1_in)[0][1] == 0U);

    rdbuff_wait = false, zero_rdbuff = true;
    for (const auto& [m1, exp] : {std::pair<bool, uint32_t>{true, 0U},
                                  {false, JSim::JtagDebugPort::JTAG_DP_IDCODE}})
    {
      ones_id = m1;
      TEST_ASSERT(ReadLe32(b.Ex({TRANSFER, 0U, 1U, DAP_TRANSFER_RNW}, 64U), 3U) == exp);
    }
  }
  auto set_tar = [](V2Bench& b, uint8_t tap, uint32_t addr)
  {
    TEST_ASSERT(b.Ex(Cmd32({TRANSFER, tap, 1U, U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_A2)},
                           addr))[2] == DAP_TRANSFER_OK);
  };
  auto rw_ctrl = [](V2Bench& b, uint8_t tap, bool wr, uint32_t val) -> uint32_t
  {
    const uint8_t attr = wr ? DAP_TRANSFER_A2 : U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2);
    const Bytes r =
        b.Ex(wr ? Cmd32({TRANSFER, tap, 1U, attr}, val) : Bytes{TRANSFER, tap, 1U, attr});
    TEST_ASSERT(r[2] == DAP_TRANSFER_OK);
    return wr ? 0U : ReadLe32(r, 3U);
  };
  auto setup_jtag = [&](JtagSimFixture& fix, V2Bench& b,
                        std::initializer_list<uint8_t> irs, uint8_t tap, uint32_t base,
                        uint32_t seed)
  {
    b.dap.SetJtag(&fix.jtag);
    (void)b.Ex({CONNECT, U8(Port::JTAG)});
    Bytes jc{U8(CommandId::JTAG_CONFIGURE), static_cast<uint8_t>(irs.size())};
    jc.insert(jc.end(), irs.begin(), irs.end()), (void)b.Ex(jc),
        (void)b.Ex(CfgBytes(0U, 4U, 0U));
    (void)rw_ctrl(b, tap, true, 0x50000000U);
    Bytes s = Cmd32({TRANSFER, tap, 3U, DAP_TRANSFER_A3}, 0U);
    s.push_back(DAP_TRANSFER_APNDP), AppendLe32(s, 0x23000012U);
    s.push_back(DAP_TRANSFER_APNDP | DAP_TRANSFER_A2), AppendLe32(s, base), (void)b.Ex(s);
    Bytes bw{TRANSFER_BLOCK, tap, 8U, 0U,
             U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_A3 | DAP_TRANSFER_A2)};
    for (uint32_t i = 0; i < 8U; ++i) AppendLe32(bw, seed + i);
    const Bytes r = b.Ex(bw);
    TEST_ASSERT(ReadLe16(r, 1U) == 8U && r[3] == DAP_TRANSFER_OK);
  };
  {
    JtagSimFixture fix(
        {{5U, 0x1BA00477U, 1U, false},
         {4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true},
         {4U, 0x2BA00477U, JProto::JTAG_IR_IDCODE, false}},
        5U);
    V2Bench b;
    constexpr uint32_t BASE = 0x20000300U;
    setup_jtag(fix, b, {5U, 4U, 4U}, 1U, BASE, 0xC1000000U);

    const uint8_t ap_rd =
        U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A3 | DAP_TRANSFER_A2);
    const Bytes r0{TRANSFER_BLOCK, 1U, 0U, 0U, ap_rd},
        r1{TRANSFER_BLOCK, 1U, 1U, 0U, ap_rd}, r2{TRANSFER_BLOCK, 1U, 2U, 0U, ap_rd},
        r8{TRANSFER_BLOCK, 1U, 8U, 0U, ap_rd},
        rmax{TRANSFER_BLOCK, 1U, 0xFFU, 0xFFU, ap_rd},
        dpr8{TRANSFER_BLOCK, 1U, 8U, 0U, U8(DAP_TRANSFER_RNW | DAP_TRANSFER_A2)};
    const struct
    {
      Bytes rq;
      unsigned ir, dr;
      uint16_t cnt;
    } okc[] = {{r0, 0U, 0U, 0U}, {r1, 2U, 2U, 1U}, {r2, 2U, 3U, 2U}, {r8, 2U, 9U, 8U}};
    for (const auto& c : okc)
    {
      set_tar(b, 1U, BASE), fix.jtag.ResetCounts();
      const Bytes r = b.Ex(c.rq, 36U);
      TEST_ASSERT(r.size() == 4U + 4U * c.cnt && ReadLe16(r, 1U) == c.cnt &&
                  r[3] == DAP_TRANSFER_OK && fix.jtag.shift_ir_calls_ == c.ir &&
                  fix.jtag.shift_dr_calls_ == c.dr);
    }
    set_tar(b, 1U, BASE);
    const struct
    {
      Bytes rq;
      uint16_t cap;
    } errc[] = {{r8, 35U}, {r8, 16U}, {rmax, 128U}, {dpr8, 35U}};
    for (const auto& c : errc)
    {
      fix.jtag.ResetCounts();
      const Bytes r = b.Ex(c.rq, c.cap);
      TEST_ASSERT(r.size() == 4U && ReadLe16(r, 1U) == 0U && r[3] == DAP_TRANSFER_ERROR &&
                  fix.jtag.shift_ir_calls_ == 0U && fix.jtag.shift_dr_calls_ == 0U &&
                  fix.target.dp.Tar() == BASE);
    }
    set_tar(b, 1U, BASE), fix.target.dp.wait_every = 2U, fix.target.dp.wait_burst = 2U,
                          fix.jtag.ResetCounts();
    const Bytes r_ok = b.Ex(r8);
    TEST_ASSERT(r_ok.size() == 36U && ReadLe16(r_ok, 1U) == 8U &&
                r_ok[3] == DAP_TRANSFER_OK && fix.jtag.shift_dr_calls_ > 9U);
    fix.target.dp.wait_every = 0U, (void)b.Ex(CfgBytes(0U, 1U, 0U)), set_tar(b, 1U, BASE);
    fix.target.dp.wait_every = 2U, fix.target.dp.wait_burst = 5U, fix.jtag.ResetCounts();
    const Bytes r_w = b.Ex(r8);
    TEST_ASSERT(r_w[3] == DAP_TRANSFER_WAIT && ReadLe16(r_w, 1U) == 1U &&
                fix.jtag.shift_ir_calls_ == 1U && fix.jtag.shift_dr_calls_ == 4U);
    (void)b.Ex(Cmd32({U8(CommandId::WRITE_ABORT), 1U}, 1U)),
        fix.target.dp.wait_every = 0U;
    TEST_ASSERT(fix.target.wire.protocol_errors == 0U);
  }
  {
    JtagSimFixture fix(
        {{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE, JProto::JTAG_IR_IDCODE, true}});
    V2Bench b;
    constexpr uint32_t BASE = 0x20000400U, SEED = 0xD2000000U;
    setup_jtag(fix, b, {4U}, 0U, BASE, SEED);
    const Bytes r8{
        TRANSFER_BLOCK, 0U, 8U, 0U,
        U8(DAP_TRANSFER_APNDP | DAP_TRANSFER_RNW | DAP_TRANSFER_A3 | DAP_TRANSFER_A2)};

    set_tar(b, 0U, BASE);
    unsigned tail_waits = 2U;
    fix.jtag.on_shift_dr_ = [&](unsigned, uint32_t bits, const uint8_t* in, uint8_t* out)
    {
      if (out != nullptr && fix.jtag.IsRdbuffShift(bits, in) && tail_waits > 0U)
        return (--tail_waits, SetJtagDrAck(out, 1U), true);
      return false;
    };
    const Bytes r_tail = b.Ex(r8);
    TEST_ASSERT(tail_waits == 0U && r_tail.size() == 36U && ReadLe16(r_tail, 1U) == 8U);

    (void)b.Ex(CfgBytes(0U, 1U, 0U)), set_tar(b, 0U, BASE), fix.jtag.ResetCounts();
    fix.jtag.on_shift_dr_ = [](unsigned call, uint32_t, const uint8_t*, uint8_t* out)
    { return (call >= 9U && out != nullptr) ? (SetJtagDrAck(out, 1U), true) : false; };
    const Bytes r_exh = b.Ex(r8);
    TEST_ASSERT(r_exh.size() == 32U && ReadLe16(r_exh, 1U) == 7U &&
                r_exh[3] == DAP_TRANSFER_WAIT && fix.jtag.shift_dr_calls_ == 10U);
    fix.jtag.on_shift_dr_ = nullptr;
    (void)b.Ex(CfgBytes(0U, 4U, 0U));

    const struct
    {
      uint8_t ack;
      unsigned at;
      uint16_t done;
      uint8_t exp;
    } syn[] = {{4U, 1U, 0U, DAP_TRANSFER_FAULT},
               {4U, 4U, 2U, DAP_TRANSFER_FAULT},
               {4U, 9U, 7U, DAP_TRANSFER_FAULT},
               {0U, 1U, 0U, 7U},
               {0U, 4U, 2U, 7U},
               {0U, 9U, 7U, 7U}};
    for (const auto& c : syn)
    {
      set_tar(b, 0U, BASE), fix.jtag.ResetCounts();
      fix.jtag.on_shift_dr_ =
          [ra = c.ack, at = c.at](unsigned call, uint32_t, const uint8_t*, uint8_t* out)
      { return (call == at && out != nullptr) ? (SetJtagDrAck(out, ra), true) : false; };
      const Bytes r = b.Ex(r8);
      TEST_ASSERT(r.size() == 4U + 4U * c.done && ReadLe16(r, 1U) == c.done &&
                  r[3] == c.exp);
    }
    set_tar(b, 0U, BASE), fix.jtag.ResetCounts(), fix.jtag.fail_dr_call_ = 4U;
    const Bytes r_fail = b.Ex(r8);
    TEST_ASSERT(r_fail.size() == 12U && ReadLe16(r_fail, 1U) == 2U && r_fail[3] == 0x0FU);
    fix.jtag.fail_dr_call_ = 0U;

    const struct
    {
      unsigned at;
      bool iw;
      uint16_t done;
      unsigned calls;
    } ab[] = {{1U, false, 0U, 1U},
              {4U, true, 2U, 4U},
              {4U, false, 3U, 4U},
              {8U, false, 7U, 8U}};
    for (const auto& c : ab)
    {
      set_tar(b, 0U, BASE), fix.jtag.ResetCounts();
      fix.jtag.on_shift_dr_ = [&, at_c = c.at, iw = c.iw](unsigned call, uint32_t,
                                                          const uint8_t*, uint8_t* out)
      {
        if (call == at_c)
        {
          b.dap.RequestExternalAbort();
          if (iw && out != nullptr) return (SetJtagDrAck(out, 1U), true);
        }
        return false;
      };
      const Bytes r = b.Ex(r8);
      TEST_ASSERT(r.size() == 4U + 4U * c.done && ReadLe16(r, 1U) == c.done &&
                  r[3] == DAP_TRANSFER_OK && fix.jtag.shift_dr_calls_ == c.calls);
      if (c.at == 4U && !c.iw)
      {
        TEST_ASSERT(fix.target.dp.Tar() == BASE + 16U);
        TEST_ASSERT(ReadLe32(b.Ex({TRANSFER_BLOCK, 0U, 2U, 0U, r8[4]}), 4U) == SEED + 4U);
      }
    }
    fix.jtag.on_shift_dr_ = nullptr;

    auto verify_sticky = [&](uint32_t flag, uint32_t w1c, bool bus_err)
    {
      if (bus_err)
        fix.target.dp.inject_bus_error = 1U;
      else
        (void)rw_ctrl(b, 0U, true, 0x50000001U), fix.target.dp.wait_every = 2U,
                                                 fix.target.dp.wait_burst = 2U;
      set_tar(b, 0U, BASE), (void)b.Ex(r8), fix.target.dp.wait_every = 0U;
      TEST_ASSERT((rw_ctrl(b, 0U, false, 0U) & flag) != 0U);
      (void)rw_ctrl(b, 0U, true, w1c);
      TEST_ASSERT((rw_ctrl(b, 0U, false, 0U) & flag) == 0U);
      set_tar(b, 0U, BASE);
      const Bytes ok = b.Ex(r8);
      TEST_ASSERT(ok.size() == 36U && ReadLe16(ok, 1U) == 8U &&
                  ok[3] == DAP_TRANSFER_OK && ReadLe32(ok, 32U) == SEED + 7U);
    };
    verify_sticky(JSim::JtagDebugPort::STICKYERR, 0x50000020U, true);
    verify_sticky(JSim::JtagDebugPort::STICKYORUN, 0x50000002U, false);
    TEST_ASSERT(fix.target.wire.protocol_errors == 0U);
  }
}

void TestJtagDpFastAndLongChainParity()
{
  struct RecordingJtag : LibXR::Debug::Jtag
  {
    ErrorCode SetClockHz(uint32_t) override { return ErrorCode::OK; }
    void Close() override {}
    ErrorCode ResetTap() override { return ErrorCode::OK; }
    ErrorCode GotoState(LibXR::Debug::TapState) override { return ErrorCode::OK; }
    ErrorCode Sequence(uint32_t, bool, const uint8_t*, uint8_t*) override
    {
      return ErrorCode::OK;
    }
    void IdleClocks(uint32_t) override {}
    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in, uint8_t*) override
    {
      return (last_ir_bits_ = bits, last_ir_tx_.assign(in, in + ((bits + 7U) / 8U)),
              ErrorCode::OK);
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in, uint8_t* out) override
    {
      last_dr_bits_ = bits, last_dr_tx_.assign(in, in + ((bits + 7U) / 8U));
      if (out != nullptr)
      {
        std::memset(out, 0xFF, (bits + 7U) / 8U);
        for (uint32_t i = 0; i < rx_value_bits_; ++i)
        {
          const uint32_t idx = rx_offset_ + i;
          out[idx / 8U] = static_cast<uint8_t>(
              ((rx_value_ >> i) & 1U) != 0U ? (out[idx / 8U] | (1U << (idx & 7U)))
                                            : (out[idx / 8U] & ~(1U << (idx & 7U))));
        }
      }
      return ErrorCode::OK;
    }
    uint32_t last_ir_bits_ = 0U, last_dr_bits_ = 0U, rx_offset_ = 0U,
             rx_value_bits_ = 35U;
    uint64_t rx_value_ = 0U;
    Bytes last_ir_tx_, last_dr_tx_;
  };
  auto bit = [](const Bytes& buf, uint32_t i) -> uint8_t
  { return static_cast<uint8_t>((buf[i / 8U] >> (i & 7U)) & 1U); };

  const std::pair<std::vector<uint8_t>, uint8_t> chains[] = {
      {{4U}, 0U},
      {{5U, 4U, 4U}, 1U},
      {{30U, 4U, 30U}, 1U},
      {{30U, 4U, 31U}, 1U},
      {{16U, 32U, 16U}, 1U},
      {{16U, 32U, 17U}, 1U},
      {std::vector<uint8_t>(30U, 2U), 29U},
      {std::vector<uint8_t>(40U, 2U), 35U},
  };
  for (const auto& [ir_lens, index] : chains)
  {
    RecordingJtag jtag;
    JProto::ChainConfig cfg{static_cast<uint8_t>(ir_lens.size()), index, ir_lens.data()};
    JProto::UpdateChainCache(cfg);
    const auto req = JProto::MakeApRequest(false, 2U, 0x13579BDFU);
    const uint64_t packed = JProto::PackDpDr(req);
    jtag.rx_offset_ = cfg.dr_before_bits_len, jtag.rx_value_bits_ = 35U,
    jtag.rx_value_ = (uint64_t{0xA5C35A3CU} << 3) | 2U;
    LibXR::Debug::JtagDp dp(jtag, &cfg);
    JProto::Response resp{};
    TEST_ASSERT(dp.Transfer(req, resp) == ErrorCode::OK && resp.ack == JProto::Ack::OK &&
                resp.rdata == 0xA5C35A3CU &&
                jtag.last_ir_bits_ ==
                    cfg.ir_before_bits_len + ir_lens[index] + cfg.ir_after_bits_len);
    for (uint32_t i = 0; i < cfg.ir_before_bits_len; ++i)
      TEST_ASSERT(bit(jtag.last_ir_tx_, i) == 1U);
    for (uint32_t i = 0; i < ir_lens[index]; ++i)
      TEST_ASSERT(bit(jtag.last_ir_tx_, cfg.ir_before_bits_len + i) ==
                  ((JProto::JTAG_IR_APACC >> i) & 1U));
    for (uint32_t i = 0; i < cfg.ir_after_bits_len; ++i)
      TEST_ASSERT(bit(jtag.last_ir_tx_, cfg.ir_before_bits_len + ir_lens[index] + i) ==
                  1U);
    TEST_ASSERT(jtag.last_dr_bits_ ==
                cfg.dr_before_bits_len + 35U + cfg.dr_after_bits_len);
    for (uint32_t i = 0; i < 35U; ++i)
      TEST_ASSERT(bit(jtag.last_dr_tx_, cfg.dr_before_bits_len + i) ==
                  ((packed >> i) & 1U));

    jtag.rx_value_bits_ = 32U, jtag.rx_value_ = 0x4BA00477U;
    uint32_t idcode = 0U;
    TEST_ASSERT(dp.ReadIdCode(idcode) == ErrorCode::OK && idcode == 0x4BA00477U &&
                jtag.last_dr_bits_ ==
                    cfg.dr_before_bits_len + 32U + cfg.dr_after_bits_len);
  }
}
}  // namespace

void test_usb_dap()
{
  TestV2EnumerationAndBindFailure();
  TestV2OrderingFramingAndClosingZlp();
  TestV2UnbindInFlightThreadsAndSlotCounts();
  TestV2HooksSessionGateAndPacketLimits();
  TestV2WakeBackpressureAndQueue();
  TestV2SwdParityAndRetryConfig();
  TestV2AbortPriorityAndFaultPreservation();
  TestV2AbortSourcesAndUnbindGuards();
  TestV2JtagSuiteAndConfigure();
  TestV2JtagStage2AndPipelinedBlock();
  TestJtagDpFastAndLongChainParity();
}
