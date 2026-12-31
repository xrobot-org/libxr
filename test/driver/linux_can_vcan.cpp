/**
 * @file linux_can_vcan.cpp
 * @brief LinuxCANFD automated tests on vcan or wired interfaces (--a/--b, SKIP=77).
 */

#include <linux/can.h>
#include <linux/can/netlink.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "linux_can.hpp"
#include "linux_can_netlink.hpp"
#include "test_assert.hpp"

namespace
{
using namespace LibXR;

constexpr uint32_t FRAME_CAPACITY = 512;
constexpr uint32_t WAIT_TIMEOUT_MS = 500;
constexpr int SKIP_EXIT_CODE = 77;
#ifdef CANXL_MTU
constexpr int LINK_CANXL_MTU = static_cast<int>(CANXL_MTU);
#else
constexpr int LINK_CANXL_MTU = 2060;
#endif

constexpr bool LinkMtuSupportsFd(int mtu) noexcept
{
  return mtu == CANFD_MTU || mtu == LINK_CANXL_MTU;
}

int RunShell(const std::string& command)
{
  const int status = std::system(command.c_str());
  return (status >= 0 && WIFEXITED(status)) ? WEXITSTATUS(status) : -1;
}

struct Frame
{
  bool fd = false;
  uint32_t id = 0;
  CAN::Type type = CAN::Type::STANDARD;
  uint8_t len = 0;
  uint8_t data[64] = {};
};

class FrameQueue
{
 public:
  void Push(const Frame& frame)
  {
    const uint32_t head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) >= FRAME_CAPACITY)
    {
      overflowed_.store(true, std::memory_order_relaxed);
      return;
    }
    frames_[head % FRAME_CAPACITY] = frame;
    head_.store(head + 1, std::memory_order_release);
  }
  bool Pop(Frame& out)
  {
    const uint32_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire))
    {
      return false;
    }
    out = frames_[tail % FRAME_CAPACITY];
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }
  bool Wait(Frame& out, uint32_t timeout_ms = WAIT_TIMEOUT_MS)
  {
    for (uint32_t w = 0; w < timeout_ms && !Pop(out); ++w)
    {
      usleep(1000);
    }
    return Pop(out) || !Empty();
  }
  void Reset()
  {
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
    overflowed_.store(false, std::memory_order_relaxed);
  }
  bool Empty()
  {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_relaxed);
  }
  bool Overflowed() const { return overflowed_.load(std::memory_order_relaxed); }

 private:
  Frame frames_[FRAME_CAPACITY];
  std::atomic<uint32_t> head_{0}, tail_{0};
  std::atomic<bool> overflowed_{false};
};

enum class SinkMode
{
  RECORD,
  CLOSE_IN_CALLBACK,
  SEND_IN_CALLBACK,
};

struct Endpoint
{
  Endpoint(const std::string& ifname, bool enable_fd, bool brs)
      : can(ifname, enable_fd, brs)
  {
  }
  void Reset()
  {
    queue.Reset();
    calls.store(0, std::memory_order_relaxed);
    close_result.store(0, std::memory_order_relaxed);
    send_result.store(0, std::memory_order_relaxed);
  }
  void Register()
  {
    auto classic = CAN::Callback::Create(&Endpoint::OnClassic, this);
    for (auto t : {CAN::Type::STANDARD, CAN::Type::EXTENDED, CAN::Type::REMOTE_STANDARD,
                   CAN::Type::REMOTE_EXTENDED})
    {
      can.Register(classic, t);
    }
    auto fd = FDCAN::CallbackFD::Create(&Endpoint::OnFd, this);
    can.Register(fd, CAN::Type::STANDARD);
    can.Register(fd, CAN::Type::EXTENDED);
  }
  static void OnClassic(bool, Endpoint* self, const CAN::ClassicPack& pack)
  {
    Frame f{false, pack.id, pack.type, pack.dlc, {}};
    std::memcpy(f.data, pack.data, pack.dlc <= 8 ? pack.dlc : 8);
    self->Handle(f);
  }
  static void OnFd(bool, Endpoint* self, const FDCAN::FDPack& pack)
  {
    Frame f{true, pack.id, pack.type, pack.len, {}};
    std::memcpy(f.data, pack.data, pack.len <= 64 ? pack.len : 64);
    self->Handle(f);
  }
  void Handle(const Frame& f)
  {
    SinkMode m = mode.load(std::memory_order_acquire);
    if (m == SinkMode::RECORD)
    {
      queue.Push(f);
    }
    else if (m == SinkMode::CLOSE_IN_CALLBACK)
    {
      close_result.store(static_cast<int>(can.Close()), std::memory_order_release);
    }
    else
    {
      CAN::ClassicPack reply{};
      reply.id = 0x7FE;
      reply.type = CAN::Type::STANDARD;
      reply.dlc = 1;
      reply.data[0] = 0x5A;
      send_result.store(static_cast<int>(can.AddMessage(reply)),
                        std::memory_order_release);
    }
    calls.fetch_add(1, std::memory_order_release);
  }
  LinuxCANFD can;
  FrameQueue queue;
  std::atomic<SinkMode> mode{SinkMode::RECORD};
  std::atomic<uint32_t> calls{0};
  std::atomic<int> close_result{0}, send_result{0};
};

struct TestConfig
{
  std::string a, b;
  bool owns_interface = false;
  ~TestConfig()
  {
    if (owns_interface)
    {
      (void)RunShell("ip link del " + a + " >/dev/null 2>&1");
    }
  }
};

bool CreateVcan(TestConfig& config)
{
  const std::string name = "xr" + std::to_string(getpid());
  if (RunShell("ip link add " + name + " type vcan >/dev/null 2>&1") != 0)
  {
    return false;
  }
  config.a = config.b = name;
  config.owns_interface = true;
  return true;
}

uint8_t WireLength(uint8_t len)
{
  if (len <= 8)
  {
    return len;
  }
  for (const uint8_t size : {12, 16, 20, 24, 32, 48, 64})
  {
    if (len <= size)
    {
      return size;
    }
  }
  return 64;
}

int InterfaceMtu(const std::string& name)
{
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0)
  {
    return -1;
  }
  ifreq request{};
  std::snprintf(request.ifr_name, IFNAMSIZ, "%s", name.c_str());
  const int result = ioctl(fd, SIOCGIFMTU, &request);
  (void)close(fd);
  return result == 0 ? request.ifr_mtu : -1;
}

bool SetLink(const std::string& name, bool up)
{
  return RunShell("ip link set " + name + (up ? " up" : " down") + " >/dev/null 2>&1") ==
         0;
}

void OpenPair(Endpoint& a, Endpoint& b)
{
  a.Register();
  b.Register();
}
void ClosePair(Endpoint& a, Endpoint& b)
{
  (void)a.can.Close();
  (void)b.can.Close();
}

void CheckClassic(Endpoint& tx, Endpoint& rx, uint32_t id, CAN::Type type, uint8_t dlc,
                  bool remote = false)
{
  CAN::ClassicPack pack{};
  pack.id = id;
  pack.type = type;
  pack.dlc = dlc;
  if (!remote)
  {
    for (uint8_t i = 0; i < dlc; ++i)
    {
      pack.data[i] = static_cast<uint8_t>(id + i * 7U + 3U);
    }
    tx.Reset();
  }
  rx.Reset();
  TEST_ASSERT(tx.can.AddMessage(pack) == ErrorCode::OK);
  Frame got;
  TEST_ASSERT(rx.queue.Wait(got) && !got.fd && got.id == id && got.type == type &&
              got.len == dlc &&
              (remote || dlc == 0 || std::memcmp(got.data, pack.data, dlc) == 0) &&
              (remote || tx.queue.Empty()));
}

void CheckFd(Endpoint& tx, Endpoint& rx, uint32_t id, CAN::Type type, uint8_t len)
{
  const uint8_t exp_len = WireLength(len);
  FDCAN::FDPack pack{};
  pack.id = id;
  pack.type = type;
  pack.len = len;
  for (uint8_t i = 0; i < len; ++i)
  {
    pack.data[i] = static_cast<uint8_t>(i * 11U + 5U);
  }
  rx.Reset();
  TEST_ASSERT(tx.can.AddMessage(pack) == ErrorCode::OK);
  Frame got;
  TEST_ASSERT(rx.queue.Wait(got) && got.fd && got.id == id && got.type == type &&
              got.len == exp_len &&
              (len == 0 || std::memcmp(got.data, pack.data, len) == 0));
  for (uint8_t i = len; i < exp_len; ++i)
  {
    TEST_ASSERT(got.data[i] == 0);
  }
}

void TestConstructorWaitsForUp(const TestConfig& config)
{
  TEST_ASSERT(SetLink(config.a, false));
  std::atomic<bool> link_raised{false};
  std::thread bring_up(
      [&]()
      {
        usleep(300 * 1000);
        link_raised.store(true);
        (void)SetLink(config.a, true);
      });
  const auto begin = std::chrono::steady_clock::now();
  Endpoint endpoint(config.a, true, false);
  const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::steady_clock::now() - begin)
                          .count();
  TEST_ASSERT(link_raised.load() && waited >= 250);
  bring_up.join();
}

void TestLifecycle(const TestConfig& config)
{
  Endpoint endpoint(config.a, true, false);
  CAN::ClassicPack pack{};
  pack.id = 0x100;
  pack.type = CAN::Type::STANDARD;
  pack.dlc = 1;
  TEST_ASSERT(endpoint.can.Close() == ErrorCode::OK &&
              endpoint.can.AddMessage(pack) == ErrorCode::STATE_ERR &&
              endpoint.can.Close() == ErrorCode::OK);
}
void TestNetlinkSnapshotAndXlRejections()
{
  auto append_attr =
      [](std::vector<uint8_t>& buf, uint16_t type, const void* p, size_t len)
  {
    const size_t start = buf.size(), attr_len = RTA_LENGTH(len);
    buf.resize(start + RTA_ALIGN(attr_len), 0U);
    auto* a = reinterpret_cast<rtattr*>(buf.data() + start);
    a->rta_type = type;
    a->rta_len = static_cast<uint16_t>(attr_len);
    if (p != nullptr && len > 0U)
    {
      std::memcpy(RTA_DATA(a), p, len);
    }
  };
  auto check = [&](const char* kind, bool has_data, uint32_t flags, uint16_t txerr,
                   uint32_t st, int mtu1, ErrorCode ec1, int mtu2, ErrorCode ec2,
                   bool exp_fd, bool chk_err)
  {
    std::vector<uint8_t> info_data, link_info, msg(NLMSG_LENGTH(sizeof(ifinfomsg)), 0U);
    if (has_data)
    {
      can_ctrlmode cm{flags, flags};
      can_berr_counter bc{txerr, 14U};
      append_attr(info_data, IFLA_CAN_CTRLMODE, &cm, sizeof(cm));
      append_attr(info_data, IFLA_CAN_BERR_COUNTER, &bc, sizeof(bc));
      append_attr(info_data, IFLA_CAN_STATE, &st, sizeof(st));
    }
    append_attr(link_info, IFLA_INFO_KIND, kind, std::strlen(kind) + 1U);
    if (has_data)
    {
      append_attr(link_info, static_cast<uint16_t>(IFLA_INFO_DATA | NLA_F_NESTED),
                  info_data.data(), info_data.size());
    }
    append_attr(msg, static_cast<uint16_t>(IFLA_LINKINFO | NLA_F_NESTED),
                link_info.data(), link_info.size());
    auto* hdr = reinterpret_cast<nlmsghdr*>(msg.data());
    hdr->nlmsg_len = static_cast<uint32_t>(msg.size());
    hdr->nlmsg_type = RTM_NEWLINK;
    LinuxCANDetail::LinkSnapshot snap{};
    bool fd = !exp_fd;
    TEST_ASSERT(
        LinuxCANDetail::ParseLinkSnapshot(msg.data(), msg.size(), snap) ==
            ErrorCode::OK &&
        LinuxCANDetail::EvaluateLinkFdSupport(snap, mtu1, fd) == ec1 &&
        (ec1 != ErrorCode::OK || fd == exp_fd) &&
        (mtu2 <= 0 || LinuxCANDetail::EvaluateLinkFdSupport(snap, mtu2, fd) == ec2) &&
        (!chk_err ||
         (snap.error_state.tx_error_counter == 255U &&
          snap.error_state.rx_error_counter == 14U && snap.error_state.bus_off)));
  };
  for (uint32_t f :
       {LinuxCANDetail::LINK_CAN_CTRLMODE_XL,
        static_cast<uint32_t>(CAN_CTRLMODE_FD) | LinuxCANDetail::LINK_CAN_CTRLMODE_XL})
  {
    check("can", true, f, 0U, CAN_STATE_ERROR_ACTIVE, LinuxCANDetail::LINK_CANXL_MTU,
          ErrorCode::NOT_SUPPORT, CANFD_MTU, ErrorCode::NOT_SUPPORT, false, false);
  }
  check("can", true, CAN_CTRLMODE_FD, 256U, CAN_STATE_BUS_OFF, CANFD_MTU, ErrorCode::OK,
        LinuxCANDetail::LINK_CANXL_MTU, ErrorCode::NOT_SUPPORT, true, true);
  for (const char* k : {"vcan", "vxcan"})
  {
    check(k, false, 0U, 0U, 0U, LinuxCANDetail::LINK_CANXL_MTU, ErrorCode::OK, 0,
          ErrorCode::OK, true, false);
  }
}

void TestConfigValidation(const TestConfig& config)
{
  Endpoint endpoint(config.a, true, false);
  CAN::Configuration invalid_classic{}, exp_timing{};
  invalid_classic.bitrate = 500000;
  invalid_classic.sample_point = 1.5f;
  FDCAN::Configuration data_no_fd{}, inc_timing{}, exp_data{};
  data_no_fd.bitrate = 500000;
  data_no_fd.data_bitrate = 2000000;
  inc_timing.bit_timing.brp = 2;
  exp_timing.bit_timing = {2, 1, 5, 2, 1};
  exp_data.bitrate = 500000;
  exp_data.fd_mode.fd_enabled = true;
  exp_data.data_timing = {2, 1, 5, 2, 1};
  TEST_ASSERT(endpoint.can.SetConfig(invalid_classic) == ErrorCode::ARG_ERR &&
              endpoint.can.SetConfig(data_no_fd) == ErrorCode::ARG_ERR &&
              endpoint.can.SetConfig(inc_timing) == ErrorCode::ARG_ERR &&
              endpoint.can.SetConfig(exp_timing) == ErrorCode::NOT_SUPPORT);
  exp_timing.bitrate = 500000;
  TEST_ASSERT(endpoint.can.SetConfig(exp_timing) == ErrorCode::NOT_SUPPORT &&
              endpoint.can.SetConfig(exp_data) == ErrorCode::NOT_SUPPORT);
}

void TestClassicTraffic(const TestConfig& config, bool with_remote)
{
  Endpoint a(config.a, false, false), b(config.b, false, false);
  OpenPair(a, b);
  for (uint8_t dlc = 0; dlc <= 8; ++dlc)
  {
    CheckClassic(a, b, 0x123, CAN::Type::STANDARD, dlc);
    CheckClassic(b, a, 0x456, CAN::Type::STANDARD, dlc);
  }
  for (auto [tx_ep, rx_ep, id, tp, len] :
       {std::tuple{&a, &b, 0x000U, CAN::Type::STANDARD, uint8_t{8}},
        std::tuple{&a, &b, 0x7FFU, CAN::Type::STANDARD, uint8_t{8}},
        std::tuple{&a, &b, 0x0U, CAN::Type::EXTENDED, uint8_t{8}},
        std::tuple{&a, &b, 0x1FFFFFFFU, CAN::Type::EXTENDED, uint8_t{8}},
        std::tuple{&b, &a, 0x1ABCDEU, CAN::Type::EXTENDED, uint8_t{4}}})
  {
    CheckClassic(*tx_ep, *rx_ep, id, tp, len);
  }
  if (with_remote)
  {
    for (const uint8_t dlc : {0, 4, 8})
    {
      CheckClassic(a, b, 0x321, CAN::Type::REMOTE_STANDARD, dlc, true);
    }
    CheckClassic(b, a, 0x12345, CAN::Type::REMOTE_EXTENDED, 4, true);
  }
  ClosePair(a, b);
}

void TestFdTraffic(const TestConfig& config)
{
  {
    Endpoint a(config.a, true, true), b(config.b, true, true);
    OpenPair(a, b);
    TEST_ASSERT(a.can.SupportsFD() && b.can.SupportsFD());
    for (const uint8_t len : {0, 1, 2, 4, 8, 9, 12, 16, 20, 24, 32, 48, 64})
    {
      CheckFd(a, b, 0x1A0, CAN::Type::STANDARD, len);
    }
    CheckFd(a, b, 0x1FFFFFFF, CAN::Type::EXTENDED, 12);
    CheckFd(b, a, 0x1A1, CAN::Type::STANDARD, 64);
    ClosePair(a, b);
  }
  Endpoint a(config.a, false, false), b(config.b, false, false);
  OpenPair(a, b);
  FDCAN::FDPack pack{};
  pack.id = 0x1A1;
  pack.type = CAN::Type::STANDARD;
  pack.len = 8;
  TEST_ASSERT(!a.can.SupportsFD() && a.can.AddMessage(pack) == ErrorCode::NOT_SUPPORT);
  ClosePair(a, b);
}

void TestCallbackReentryAndError(const TestConfig& config)
{
  Endpoint a(config.a, true, false), b(config.b, true, false);
  OpenPair(a, b);
  b.mode.store(SinkMode::CLOSE_IN_CALLBACK, std::memory_order_release);
  CAN::ClassicPack pack{};
  pack.id = 0x200;
  pack.type = CAN::Type::STANDARD;
  pack.dlc = 1;
  TEST_ASSERT(a.can.AddMessage(pack) == ErrorCode::OK);
  for (uint32_t w = 0;
       w < WAIT_TIMEOUT_MS && b.calls.load(std::memory_order_acquire) == 0; ++w)
  {
    usleep(1000);
  }
  TEST_ASSERT(b.calls.load(std::memory_order_acquire) > 0 &&
              b.close_result.load(std::memory_order_acquire) ==
                  static_cast<int>(ErrorCode::BUSY));

  b.mode.store(SinkMode::SEND_IN_CALLBACK, std::memory_order_release);
  a.Reset();
  TEST_ASSERT(a.can.AddMessage(pack) == ErrorCode::OK);
  for (uint32_t w = 0; w < WAIT_TIMEOUT_MS && b.calls.load(std::memory_order_acquire) < 2;
       ++w)
  {
    usleep(1000);
  }
  Frame reply;
  CAN::ErrorState state{};
  TEST_ASSERT(
      b.send_result.load(std::memory_order_acquire) == static_cast<int>(ErrorCode::OK) &&
      a.queue.Wait(reply) && reply.id == 0x7FE &&
      a.can.GetErrorState(state) == ErrorCode::OK && state.tx_error_counter <= 255);
  ClosePair(a, b);
}

void TestMtuModes(const TestConfig& config)
{
  const int orig_mtu = InterfaceMtu(config.a);
  TEST_ASSERT(orig_mtu > 0);
  auto set_mtu = [&](int mtu)
  {
    return SetLink(config.a, false) &&
           RunShell("ip link set " + config.a + " mtu " + std::to_string(mtu) +
                    " >/dev/null 2>&1") == 0 &&
           SetLink(config.a, true);
  };
  FDCAN::FDPack fd{};
  fd.id = 0x1A1;
  fd.type = CAN::Type::STANDARD;
  fd.len = 8;
  CAN::Configuration valid_cfg{};
  valid_cfg.bitrate = 500000;
  for (auto [mtu, exp_fd] : {std::pair{CAN_MTU, false}, std::pair{CANFD_MTU, true}})
  {
    TEST_ASSERT(set_mtu(mtu));
    Endpoint a(config.a, true, true), b(config.b, true, true);
    OpenPair(a, b);
    TEST_ASSERT(a.can.SupportsFD() == exp_fd && b.can.SupportsFD() == exp_fd);
    if (exp_fd)
    {
      CheckFd(a, b, 0x1A2, CAN::Type::STANDARD, 64);
      TEST_ASSERT(a.can.SetConfig(valid_cfg) == ErrorCode::NOT_SUPPORT);
    }
    else
    {
      CheckClassic(a, b, 0x111, CAN::Type::STANDARD, 8);
      TEST_ASSERT(a.can.AddMessage(fd) == ErrorCode::NOT_SUPPORT);
    }
    ClosePair(a, b);
  }
  if (set_mtu(LINK_CANXL_MTU))
  {
    auto xl_ok = [&](uint32_t fd_id, bool cls, bool err)
    {
      Endpoint a(config.a, true, true), b(config.b, true, true);
      OpenPair(a, b);
      TEST_ASSERT(a.can.SupportsFD() && b.can.SupportsFD());
      if (cls) CheckClassic(a, b, 0x113, CAN::Type::STANDARD, 8);
      CheckFd(a, b, fd_id, CAN::Type::STANDARD, 64);
      CAN::ErrorState es{};
      TEST_ASSERT(!err || a.can.GetErrorState(es) == ErrorCode::OK);
      ClosePair(a, b);
    };
    xl_ok(0x1A3, true, false);
    {
      Endpoint a(config.a, false, false);
      a.Register();
      fd.id = 0x1A4;
      TEST_ASSERT(!a.can.SupportsFD() && a.can.AddMessage(fd) == ErrorCode::NOT_SUPPORT &&
                  a.can.SetConfig(valid_cfg) == ErrorCode::NOT_SUPPORT);
      (void)a.can.Close();
    }
    bool added = true;
    for (int i = 0; i < 48 && added; ++i)
    {
      char alt[128]{};
      std::snprintf(alt, sizeof(alt),
                    "xralt_%s_%02d_0123456789abcdefghijklmnopqrstuvwxyz0123456789abcdef",
                    config.a.c_str(), i);
      added = RunShell("ip link property add dev " + config.a + " altname " + alt +
                       " >/dev/null 2>&1") == 0;
    }
    if (added) xl_ok(0x1A5, false, true);
  }
  TEST_ASSERT(set_mtu(orig_mtu) && InterfaceMtu(config.a) == orig_mtu);
}

void TestConcurrentSenders(const TestConfig& config)
{
  Endpoint a(config.a, true, false), b(config.b, true, false);
  OpenPair(a, b);
  b.Reset();
  constexpr uint32_t N = 200;
  auto send = [&](uint32_t tid)
  {
    for (uint32_t i = 0; i < N; ++i)
    {
      CAN::ClassicPack p{};
      p.id = 0x300 + tid;
      p.type = CAN::Type::STANDARD;
      p.dlc = 4;
      const uint32_t v = (tid << 16) | i;
      std::memcpy(p.data, &v, sizeof(v));
      while (a.can.AddMessage(p) == ErrorCode::FULL) usleep(50);
    }
  };
  std::thread t1(send, 1U), t2(send, 2U);
  t1.join();
  t2.join();
  uint32_t rx = 0;
  for (Frame f; rx < 2 * N && b.queue.Wait(f, 200); ++rx);
  TEST_ASSERT(rx == 2 * N && !b.queue.Overflowed());
  ClosePair(a, b);
}
}  // namespace

int main(int argc, char** argv)
{
  TestConfig cfg;
  bool remote = false;
  for (int i = 1; i < argc; ++i)
  {
    if (std::strcmp(argv[i], "--a") == 0 && i + 1 < argc)
      cfg.a = argv[++i];
    else if (std::strcmp(argv[i], "--b") == 0 && i + 1 < argc)
      cfg.b = argv[++i];
    else if (std::strcmp(argv[i], "--remote") == 0)
      remote = true;
  }
  (void)std::setvbuf(stdout, nullptr, _IONBF, 0);
  TestNetlinkSnapshotAndXlRejections();
  if (cfg.a.empty() && !CreateVcan(cfg)) return SKIP_EXIT_CODE;
  if (cfg.b.empty()) cfg.b = cfg.a;
  if (!SetLink(cfg.a, true) || (cfg.a != cfg.b && !SetLink(cfg.b, true)))
    return SKIP_EXIT_CODE;
  if (cfg.owns_interface) TestConstructorWaitsForUp(cfg);
  TestLifecycle(cfg);
  TestConfigValidation(cfg);
  if (cfg.owns_interface) TestMtuModes(cfg);
  const bool fd_link = LinkMtuSupportsFd(InterfaceMtu(cfg.a));
  TestClassicTraffic(cfg, remote && !fd_link);
  if (fd_link) TestFdTraffic(cfg);
  TestCallbackReentryAndError(cfg);
  TestConcurrentSenders(cfg);
  return 0;
}
