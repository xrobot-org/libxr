/**
 * @file test_dap_fuzz.cpp
 * @brief DAP v2 随机测试 / Randomised DAP v2 fuzz and hot-unplug test
 */

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <thread>
#include <vector>

#include "sim/swd_target.hpp"
#include "sim/usb_sim.hpp"
#include "timer.hpp"
#include "usb/device/dap/daplink_v2.hpp"

using namespace LibXR;
using namespace LibXR::USB;
using Bytes = std::vector<uint8_t>;

namespace
{
constexpr auto LANGUAGE = DescriptorStrings::MakeLanguagePack(
    DescriptorStrings::Language::EN_US, "LibXR", "DAP fuzz", "0003");
constexpr uint32_t RAM = 0x20000000u, RAM_WORDS = 64u * 1024u / 4u;
constexpr uint8_t OUT_EP = 2, IN_EP = 1;
constexpr size_t USB_PACKET = 64;
unsigned current_seed = 0;

#define FUZZ_ASSERT(cond)                                                            \
  do                                                                                 \
  {                                                                                  \
    if (!(cond))                                                                     \
    {                                                                                \
      std::fprintf(stderr, "%s:%d: seed %u: %s\n", __FILE__, __LINE__, current_seed, \
                   #cond);                                                           \
      std::abort();                                                                  \
    }                                                                                \
  } while (0)

void Put32(Bytes& b, uint32_t v)
{
  for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

struct Rig
{
  Debug::Sim::Target target;
  Debug::Sim::SimSwd swd{target.wire};
  DapLinkV2Class<Debug::Sim::SimSwd> dap{Endpoint::EPNumber::EP1, Endpoint::EPNumber::EP2,
                                         swd};
  Sim::SimDevice device;
  Sim::Host host;
  std::atomic<bool> stop{false};
  std::thread step;

  static Sim::Profile MakeProfile()
  {
    Sim::Profile p;
    p.endpoints = {{1, Endpoint::Direction::IN, 2048, 0, 0, 1},
                   {2, Endpoint::Direction::OUT, 2048, 0, 0, 1}};
    return p;
  }
  Rig(unsigned wait_every, unsigned wait_burst)
      : device(MakeProfile(), DeviceDescriptor::PacketSize0::SIZE_64, 0x1209, 0x0003,
               0x0100, {&LANGUAGE}, {{&dap}}),
        host(device)
  {
    target.dp.wait_every = wait_every, target.dp.wait_burst = wait_burst;
    device.Init(false), device.Start(false);
    FUZZ_ASSERT(host.Enumerate());
    step = std::thread(
        [this]
        {
          while (!stop.load()) (void)dap.Step(5);
        });
  }
  ~Rig() { stop = true, step.join(); }
};

class Session
{
 public:
  Session(Rig& rig, std::mt19937& rng) : r_(rig), rng_(rng) {}
  uint16_t dap_packet = 64;
  unsigned depth = 1;
  bool atomic = true;

  void Send(const Bytes& req, const Bytes& expect, bool has_resp = true)
  {
    FUZZ_ASSERT(req.size() <= dap_packet && expect.size() <= dap_packet);
    while (outstanding_ >= depth) Pump(true);
    Packetize(req);
    if (has_resp) expected_.push_back(expect), ++outstanding_;
    for (int i = Rand(0, 3); i > 0; --i) Pump(Rand(0, 1) == 1);
  }
  void SendQueued(const Bytes& req, const Bytes& expect)
  {
    if (!atomic)
    {
      Send(req, expect);
      return;
    }
    while (outstanding_ >= depth) Pump(true);
    Packetize(req), queued_expect_.push_back(expect), ++outstanding_;
  }
  void SendTrigger(const Bytes& req, const Bytes& expect)
  {
    while (outstanding_ >= depth) Pump(true);
    Packetize(req);
    for (auto& e : queued_expect_) expected_.push_back(e);
    queued_expect_.clear(), expected_.push_back(expect), ++outstanding_;
  }
  void Drain()
  {
    while (!expected_.empty() || !out_.empty()) Pump(true);
  }
  void Forget()
  {
    out_.clear(), expected_.clear(), queued_expect_.clear(), rx_.clear(),
        outstanding_ = 0;
  }
  unsigned Outstanding() const { return outstanding_; }
  int Rand(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng_); }

  void Pump(bool read)
  {
    bool progress = false;
    if (!out_.empty())
    {
      const auto hs = r_.host.TryOut(OUT_EP, out_.front());
      FUZZ_ASSERT(hs != Sim::Handshake::STALL);
      if (hs == Sim::Handshake::ACK) out_.pop_front(), progress = true;
    }
    if (read && !expected_.empty())
    {
      const auto in = r_.host.TryIn(IN_EP);
      FUZZ_ASSERT(in.handshake != Sim::Handshake::STALL);
      if (in.handshake == Sim::Handshake::ACK)
      {
        progress = true, rx_.insert(rx_.end(), in.data.begin(), in.data.end());
        if (in.data.size() < USB_PACKET || rx_.size() >= dap_packet) Complete();
      }
    }
    if (progress)
      idle_since_ = std::chrono::steady_clock::now();
    else
    {
      std::this_thread::yield();
      FUZZ_ASSERT(std::chrono::steady_clock::now() - idle_since_ <
                  std::chrono::seconds(30));
    }
  }

 private:
  void Complete()
  {
    FUZZ_ASSERT(!expected_.empty());
    if (rx_ != expected_.front())
    {
      std::fprintf(stderr, "seed %u: response mismatch (%zu bytes, want %zu)\n",
                   current_seed, rx_.size(), expected_.front().size());
      std::abort();
    }
    expected_.pop_front(), rx_.clear(), --outstanding_;
  }
  void Packetize(Bytes req)
  {
    const int mode = Rand(0, 2);
    if (mode == 2) req.resize(dap_packet, 0);
    for (size_t off = 0; off < req.size(); off += USB_PACKET)
      out_.emplace_back(req.begin() + off,
                        req.begin() + std::min(req.size(), off + USB_PACKET));
    if (mode == 1 && req.size() % USB_PACKET == 0) out_.emplace_back();
  }

  Rig& r_;
  std::mt19937& rng_;
  std::deque<Bytes> out_, expected_;
  std::vector<Bytes> queued_expect_;
  Bytes rx_;
  unsigned outstanding_ = 0;
  std::chrono::steady_clock::time_point idle_since_ = std::chrono::steady_clock::now();
};

class Generator
{
 public:
  Generator(Session& s, std::mt19937& rng) : s_(s), rng_(rng) {}
  uint8_t caps = 0, packet_count = 0;
  std::vector<uint32_t> shadow = std::vector<uint32_t>(RAM_WORDS, 0);
  int Rand(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng_); }
  uint32_t Rand32() { return static_cast<uint32_t>(rng_()); }

  void Connect()
  {
    s_.Send({2, 1}, {2, 1}), s_.Send({0x11, 0x40, 0x42, 0x0F, 0}, {0x11, 0});
    s_.Send({4, 0, 0x40, 0, 0, 0}, {4, 0});
    const Bytes ones{0x12, 51, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    s_.Send(ones, {0x12, 0}), s_.Send({0x12, 16, 0x9E, 0xE7}, {0x12, 0});
    s_.Send(ones, {0x12, 0}), s_.Send({0x12, 8, 0}, {0x12, 0});
    Bytes dpidr{5, 1, 1}, power_resp{5, 3, 1};
    Put32(dpidr, Debug::Sim::DebugPort::DPIDR), Put32(power_resp, 0xF0000000u);
    s_.Send({5, 0, 1, 2}, dpidr);
    s_.Send({5, 0, 3, 0, 0x1E, 0, 0, 0, 4, 0, 0, 0, 0x50, 6}, power_resp);
    s_.Send({5, 0, 2, 8, 0, 0, 0, 0, 1, 0x12, 0, 0, 0x23}, {5, 2, 1});
  }
  void FillRam()
  {
    for (uint32_t p = 0; p < RAM_WORDS; p += 1024)
      for (uint32_t off = 0, n = 0; off < 1024; off += n)
        n = std::min<uint32_t>(1024 - off, static_cast<uint32_t>(Rand(64, 200))),
        WriteBlock(p + off, n);
  }
  void Random()
  {
    const int op = Rand(0, 9);
    if (op == 0)
      Info();
    else if (op <= 2)
      WriteBlock(RandomWord(nullptr), 0);
    else if (op <= 4)
      ReadBlock();
    else if (op == 5)
    {
      Bytes w;
      const Bytes r = MixedRequest(w);
      s_.Send(r, w);
    }
    else if (op == 6)
    {
      const uint16_t us = static_cast<uint16_t>(Rand(0, 300));
      s_.Send({9, static_cast<uint8_t>(us), static_cast<uint8_t>(us >> 8)}, {9, 0});
    }
    else if (op == 7)
      Atomic();
    else if (op == 8)
      s_.Send({4, static_cast<uint8_t>(Rand(0, 3)), 0x40, 0, 0, 0}, {4, 0});
    else if (s_.Outstanding() == 0)
      s_.Send({7}, {}, false);
    else
      Info();
  }

 private:
  uint32_t RandomWord(uint32_t* count)
  {
    const uint32_t page = static_cast<uint32_t>(Rand(0, RAM_WORDS / 1024 - 1)) * 1024;
    return page +
           static_cast<uint32_t>(Rand(0, static_cast<int>(1024 - (count ? *count : 1))));
  }
  Bytes TarSet(uint32_t word)
  {
    Bytes b{5, 0, 1, 5};
    return (Put32(b, RAM + word * 4), b);
  }
  void Info()
  {
    const int k = Rand(0, 2);
    if (k == 0)
      s_.Send({0, 0xF0}, {0, 1, caps});
    else if (k == 1)
      s_.Send({0, 0xFE}, {0, 1, packet_count});
    else
      s_.Send({0, 0xFF}, {0, 2, static_cast<uint8_t>(s_.dap_packet),
                          static_cast<uint8_t>(s_.dap_packet >> 8)});
  }
  void WriteBlock(uint32_t word, uint32_t n)
  {
    const uint32_t mw = (s_.dap_packet - 5u) / 4u;
    if (n == 0)
      n = static_cast<uint32_t>(Rand(1, static_cast<int>(std::min<uint32_t>(mw, 254)))),
      word = RandomWord(&n);
    n = std::min<uint32_t>(n, 1024 - (word % 1024)), s_.Send(TarSet(word), {5, 1, 1});
    Bytes b{6, 0, static_cast<uint8_t>(n), static_cast<uint8_t>(n >> 8), 0x0D};
    for (uint32_t i = 0; i < n; ++i)
    {
      const uint32_t v = Rand32();
      shadow[word + i] = v, Put32(b, v);
    }
    s_.Send(b, {6, static_cast<uint8_t>(n), static_cast<uint8_t>(n >> 8), 1});
  }
  void ReadBlock()
  {
    const uint32_t mw = (s_.dap_packet - 4u) / 4u;
    uint32_t n =
        static_cast<uint32_t>(Rand(1, static_cast<int>(std::min<uint32_t>(mw, 255))));
    const uint32_t word = RandomWord(&n);
    s_.Send(TarSet(word), {5, 1, 1});
    Bytes want{6, static_cast<uint8_t>(n), static_cast<uint8_t>(n >> 8), 1};
    for (uint32_t i = 0; i < n; ++i) Put32(want, shadow[word + i]);
    s_.Send({6, 0, static_cast<uint8_t>(n), static_cast<uint8_t>(n >> 8), 0x0F}, want);
  }
  Bytes MixedRequest(Bytes& want)
  {
    uint32_t n = 2;
    const uint32_t word = RandomWord(&n), a = Rand32(), b = Rand32();
    Bytes req{5, 0, 6, 5};
    Put32(req, RAM + word * 4), req.push_back(0x0D), Put32(req, a);
    req.push_back(0x0D), Put32(req, b), req.push_back(5), Put32(req, RAM + word * 4);
    req.insert(req.end(), {0x0F, 0x0F}), shadow[word] = a, shadow[word + 1] = b;
    want = {5, 6, 1}, Put32(want, a), Put32(want, b);
    return req;
  }
  void GroupCommands(Bytes& req, Bytes& want, uint8_t& n)
  {
    n = static_cast<uint8_t>(Rand(1, 3));
    for (uint8_t i = 0; i < n; ++i)
    {
      const int k = Rand(0, 2);
      if (k == 0)
        req.insert(req.end(), {0, 0xFE}), want.insert(want.end(), {0, 1, packet_count});
      else if (k == 1)
      {
        Bytes w;
        const Bytes r = MixedRequest(w);
        req.insert(req.end(), r.begin(), r.end()),
            want.insert(want.end(), w.begin(), w.end());
      }
      else
        req.insert(req.end(), {9, 0x10, 0}), want.insert(want.end(), {9, 0});
    }
  }
  void Atomic()
  {
    const int k = Rand(0, static_cast<int>(std::min<unsigned>(2, s_.depth - 1)));
    for (int g = 0; g < k; ++g)
    {
      Bytes req{0x7E, 0}, want{0x7F, 0};
      uint8_t n = 0;
      GroupCommands(req, want, n), req[1] = want[1] = n, s_.SendQueued(req, want);
    }
    if (Rand(0, 1) == 0)
    {
      Bytes req{0x7F, 0}, want{0x7F, 0};
      uint8_t n = 0;
      GroupCommands(req, want, n), req[1] = want[1] = n, s_.SendTrigger(req, want);
    }
    else
      s_.SendTrigger({0, 0xFE}, {0, 1, packet_count});
  }

  Session& s_;
  std::mt19937& rng_;
};

Bytes Query(Rig& r, uint8_t id)
{
  FUZZ_ASSERT(r.host.TryOut(OUT_EP, {0, id}) == Sim::Handshake::ACK);
  for (int i = 0; i < 100000; ++i)
  {
    auto in = r.host.TryIn(IN_EP);
    if (in.handshake == Sim::Handshake::ACK) return in.data;
    std::this_thread::yield();
  }
  FUZZ_ASSERT(false);
  return {};
}

void Setup(Rig& r, Session& s, Generator& g)
{
  const Bytes size = Query(r, 0xFF), caps = Query(r, 0xF0), count = Query(r, 0xFE);
  FUZZ_ASSERT(size.size() == 4 && size[0] == 0 && size[1] == 2 && caps.size() == 3 &&
              count.size() == 3);
  s.dap_packet = static_cast<uint16_t>(size[2] | (size[3] << 8)),
  s.atomic = (caps[2] & 0x10u) != 0u, g.caps = caps[2], g.packet_count = count[2];
}

unsigned EnvOr(const char* name, unsigned fallback)
{
  const char* v = std::getenv(name);
  return v ? static_cast<unsigned>(std::atoi(v)) : fallback;
}

void RunSeed(unsigned seed, unsigned commands, bool unplug)
{
  current_seed = seed;
  LibXR::Timer::thread_started_.store(1U, std::memory_order_relaxed);
  LibXR::Timer::head_.store(&LibXR::Timer::tail_sentinel_, std::memory_order_relaxed);
  std::mt19937 rng(seed);
  Rig r(unplug ? 0u : std::uniform_int_distribution<unsigned>(0, 2)(rng) * 7,
        unplug ? 1u : (1u + seed % 3));
  Session s(r, rng);
  Generator g(s, rng);
  Setup(r, s, g), s.depth = unplug ? 4u : (1u + seed % 4);
  if (unplug)
    for (int round = 0; round < 3; ++round)
    {
      g.Connect(), g.FillRam();
      const unsigned cut =
          commands / 2 + static_cast<unsigned>(g.Rand(0, static_cast<int>(commands / 2)));
      for (unsigned i = 0; i < cut; ++i) g.Random();
      if (g.Rand(0, 1) == 0)
        r.device.Unplug();
      else
        r.device.BusReset();
      s.Forget(), r.device.Plug();
      FUZZ_ASSERT(r.host.Enumerate());
    }
  g.Connect(), g.FillRam();
  for (unsigned i = 0; i < commands; ++i) g.Random();
  s.Drain();
  FUZZ_ASSERT(r.target.wire.protocol_errors == 0 && r.target.wire.contention == 0);
}
}  // namespace

void test_dap_fuzz()
{
  const unsigned seeds = EnvOr("DAP_FUZZ_SEEDS", 6), cmds = EnvOr("DAP_FUZZ_CMDS", 120),
                 base = EnvOr("DAP_FUZZ_BASE", 1);
  for (unsigned s = base; s < base + seeds; ++s) RunSeed(s, cmds, false);
  for (unsigned s = base; s < base + (seeds + 1) / 2; ++s) RunSeed(1000 + s, cmds, true);
  std::printf("dap fuzz: %u seeds x %u commands, %u unplug seeds\n", seeds, cmds,
              (seeds + 1) / 2);
}
