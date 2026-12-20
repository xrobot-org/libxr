/**
 * @file test_dap.cpp
 * @brief DAP v1、v2 类的假后端测试 / Fake-backend tests of the DAP v1 and v2 classes
 *
 * 用真实的设备核心、组合层、端点和 DAP 类；假后端设备同时派生 DeviceService 和
 * DeviceCore，测试把"硬件事件"排进它的队列再调用控制器中断入口，假端点记录每次启动，由
 * 测试决定何时完成。Step() 在测试线程或单独的线程里运行，和应用一样。覆盖命令往返、
 * 流水与顺序、补零、描述符、绑定失败、带在途请求解绑、结尾零长度包和多线程。
 * Uses the real device core, composition, endpoints and DAP classes; the fake backend
 * device derives from both DeviceService and DeviceCore, a test queues "hardware events"
 * and calls the controller interrupt entry, and fake endpoints record every start and
 * complete when the test says so. Step() runs in the test thread or a thread of its own,
 * as in an application. Covered: command round trips, pipeline and order, padding,
 * descriptors, bind failure, unbind with requests in flight, the closing zero-length
 * packet and threads.
 */

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../debug/sim/jtag_target.hpp"
#include "daplink_v1.hpp"
#include "daplink_v2.hpp"
#include "debug/jtag_general_gpio.hpp"
#include "debug/swd.hpp"
#include "fake_usb.hpp"
#include "test_assert.hpp"

namespace
{
using namespace FakeUsbTest;
using LibXR::USB::DapLinkV1Class;
using LibXR::USB::DapLinkV2Class;
using CommandId = LibXR::USB::DapLinkV2Def::CommandId;
using InfoId = LibXR::USB::DapLinkV2Def::InfoId;
using Port = LibXR::USB::DapLinkV2Def::Port;

constexpr uint8_t INFO = static_cast<uint8_t>(CommandId::INFO);
constexpr uint8_t CONNECT = static_cast<uint8_t>(CommandId::CONNECT);
constexpr uint8_t DELAY = static_cast<uint8_t>(CommandId::DELAY);
constexpr uint8_t TRANSFER = static_cast<uint8_t>(CommandId::TRANSFER);
constexpr uint8_t TRANSFER_BLOCK = static_cast<uint8_t>(CommandId::TRANSFER_BLOCK);
constexpr uint8_t TRANSFER_ABORT = static_cast<uint8_t>(CommandId::TRANSFER_ABORT);
constexpr uint8_t QUEUE = static_cast<uint8_t>(CommandId::QUEUE_COMMANDS);
constexpr uint8_t EXECUTE = static_cast<uint8_t>(CommandId::EXECUTE_COMMANDS);
constexpr uint8_t SWJ_SEQUENCE = static_cast<uint8_t>(CommandId::SWJ_SEQUENCE);
constexpr uint8_t PACKET_SIZE_ID = static_cast<uint8_t>(InfoId::PACKET_SIZE);
constexpr uint8_t PACKET_COUNT_ID = static_cast<uint8_t>(InfoId::PACKET_COUNT);
constexpr uint8_t VENDOR_ID = static_cast<uint8_t>(InfoId::VENDOR);
constexpr uint8_t PRODUCT_ID = static_cast<uint8_t>(InfoId::PRODUCT);
constexpr uint8_t SWD = static_cast<uint8_t>(Port::SWD);

/// 最小的 SWD 探针：每次传输都成功，读到固定的字；记录每次调用所在的线程 / Minimal SWD
/// probe: every transfer succeeds and reads a fixed word; records the thread of each call
class FakeSwd : public LibXR::Debug::Swd
{
 public:
  unsigned enters = 0;
  unsigned closes = 0;
  unsigned sequences = 0;
  uint32_t clock_hz = 0;
  /// Step 开始一个会话时最后调用 SetClockHz：等到它就知道 Step 已拿着命令 / Step ends the
  /// start of a session with SetClockHz: once it was called, Step holds the command
  std::atomic<unsigned> clock_calls{0};
  std::vector<std::thread::id> callers;
  /// SeqWriteBits 执行期间调用一次 / Called once inside SeqWriteBits
  std::function<void()> on_sequence;

  ErrorCode SetClockHz(uint32_t hz) override
  {
    Note();
    clock_hz = hz;
    clock_calls.fetch_add(1);
    return ErrorCode::OK;
  }
  void Close() override
  {
    Note();
    ++closes;
  }
  ErrorCode LineReset() override
  {
    Note();
    return ErrorCode::OK;
  }
  ErrorCode EnterSwd() override
  {
    Note();
    ++enters;
    return ErrorCode::OK;
  }
  ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                     LibXR::Debug::SwdProtocol::Response& resp) override
  {
    Note();
    if (req.rnw)
    {
      resp.rdata = 0x12345678U;
    }
    resp.ack = LibXR::Debug::SwdProtocol::Ack::OK;
    resp.parity_ok = true;
    return ErrorCode::OK;
  }
  void IdleClocks(uint32_t) override { Note(); }
  ErrorCode SeqWriteBits(uint32_t, const uint8_t*) override
  {
    Note();
    ++sequences;
    if (on_sequence)
    {
      const std::function<void()> hook = std::move(on_sequence);
      on_sequence = nullptr;
      hook();
    }
    return ErrorCode::OK;
  }
  ErrorCode SeqReadBits(uint32_t cycles, uint8_t* out) override
  {
    Note();
    if (out != nullptr)
    {
      std::memset(out, 0, (cycles + 7U) / 8U);
    }
    return ErrorCode::OK;
  }

 private:
  void Note() { callers.push_back(std::this_thread::get_id()); }
};

/**
 * @brief 假端点和端点池：EP1 IN、EP2 OUT 给第一个 DAP，EP3 IN、EP4 OUT 给第二个 / Fake
 *        endpoints and the pool: EP1 IN and EP2 OUT for the first DAP, EP3 IN and EP4 OUT
 *        for a second one
 */
struct Hw : FakeHw
{
  /// in_size：EP1 IN 的内存字节数；data_slots：数据端点的槽数，0 为核心默认 / in_size:
  /// bytes of EP1 IN memory; data_slots: slot count of the data endpoints, 0 for default
  explicit Hw(size_t in_size = 2048U, uint8_t data_slots = 0U)
      : ep1_in{EPNumber::EP1, Direction::IN, {mem[0].bytes, in_size}, data_slots},
        ep2_out{EPNumber::EP2, Direction::OUT, {mem[1].bytes, 2048U}, data_slots},
        ep3_in{EPNumber::EP3, Direction::IN, {mem[2].bytes, 2048U}, data_slots},
        ep4_out{EPNumber::EP4, Direction::OUT, {mem[3].bytes, 2048U}, data_slots}
  {
    Add(ep1_in);
    Add(ep2_out);
    Add(ep3_in);
    Add(ep4_out);
  }

  AlignedMemory<2048U> mem[4];
  FakeEp ep1_in;
  FakeEp ep2_out;
  FakeEp ep3_in;
  FakeEp ep4_out;
};

/// 等到条件成立，最多 seconds 秒 / Wait until the condition holds, seconds at most
bool WaitUntil(const std::function<bool()>& condition, int seconds = 5)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
  while (!condition())
  {
    if (std::chrono::steady_clock::now() > deadline)
    {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
  return true;
}

/// 按应用 DAP 线程的方式执行所有已到达的工作 / Run all work that has arrived, the way
/// the application's DAP thread would
template <typename Dap>
void Run(Dap& dap)
{
  for (size_t guard = 0; dap.Step(0) == ErrorCode::OK; ++guard)
  {
    TEST_ASSERT(guard < 10000U);
  }
}

/// 不含零长度包的 IN 请求 / The IN requests without zero-length packets
std::vector<Bytes> Responses(const FakeEp& ep)
{
  std::vector<Bytes> out;
  for (const Bytes& bytes : ep.transfers)
  {
    if (!bytes.empty())
    {
      out.push_back(bytes);
    }
  }
  return out;
}

/// 两个 IN 槽都能借到并交回 / Both IN slots can be borrowed and handed back
void BothInSlotsFree(FakeEp& ep)
{
  Endpoint::Slot a;
  Endpoint::Slot b;
  TEST_ASSERT(ep.AcquireSlot(a) == ErrorCode::OK);
  TEST_ASSERT(ep.AcquireSlot(b) == ErrorCode::OK);
  TEST_ASSERT(ep.ReleaseSlot(a) == ErrorCode::OK);
  TEST_ASSERT(ep.ReleaseSlot(b) == ErrorCode::OK);
}

// ---- DAP v2 ----

/// 可以挡住 OnService 的 DAP v2；services 只在 owner 中 / DAP v2 whose OnService can be
/// blocked; services is owner only
class Dap2 : public DapLinkV2Class<FakeSwd>
{
 public:
  using DapLinkV2Class<FakeSwd>::DapLinkV2Class;
  bool block_service = false;
  size_t services = 0;

  /// 查询阻塞等待标志是否已挂起（避免白盒测试依赖 sleep） / Query whether wait flag
  /// is armed (avoids sleep-based timing in white-box tests)
  bool WaitArmed() const { return IsStepWaitArmed(); }

 protected:
  void OnService(bool in_isr) override
  {
    ++services;
    if (!block_service)
    {
      DapLinkV2Class<FakeSwd>::OnService(in_isr);
    }
  }
};

/// 一个 DAP v2 的设备 / A device with one DAP v2
struct V2Bench
{
  explicit V2Bench(Speed speed = Speed::FULL, USBSpec spec = USBSpec::USB_2_0,
                   size_t in_size = 2048U, uint8_t slots = 0U)
      : hw(in_size, slots),
        dap(EPNumber::EP1, EPNumber::EP2, swd),
        dev(hw, {{&dap}}, speed, spec)
  {
  }

  /// 主机发一个包，Step 执行到没有工作 / The host sends a packet; Step runs until idle
  void Send(const Bytes& bytes)
  {
    HostOut(dev, hw.ep2_out, bytes);
    Run(dap);
  }

  /// 主机取走 IN 上全部请求，每次之后 Step 执行 / The host takes every IN request,
  /// with Step running after each
  void DrainIn()
  {
    for (size_t guard = 0; hw.ep1_in.inflight; ++guard)
    {
      TEST_ASSERT(guard < 10000U);
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
  }

  Hw hw;
  FakeSwd swd;
  Dap2 dap;
  FakeUsb dev;
};

/// IN 上每个请求的长度 / Length of every IN request
std::vector<size_t> SentLengths(const FakeEp& ep)
{
  std::vector<size_t> lengths;
  for (const Bytes& sent : ep.transfers)
  {
    lengths.push_back(sent.size());
  }
  return lengths;
}

/// 读 count 个字的 DAP_TransferBlock，响应 4 + 4 * count 字节 / DAP_TransferBlock
/// reading count words; the response is 4 + 4 * count bytes
Bytes Block(uint16_t count)
{
  return Bytes{TRANSFER_BLOCK, 0x00U, static_cast<uint8_t>(count),
               static_cast<uint8_t>(count >> 8U), 0x0FU};
}

/// 描述符、字符串、WinUSB、绑定 / Descriptors, strings, WinUSB, binding
void TestV2Enumeration()
{
  {
    V2Bench b(Speed::HIGH, USBSpec::USB_2_1);
    b.dev.Init(false);
    b.dev.Reset(Speed::FULL);
    TEST_ASSERT(!b.dap.IsInited());

    // 全速：配置头、厂商接口、OUT、IN，共 32 字节 / Full speed: header, the vendor
    // interface, OUT and IN, 32 bytes
    const Bytes fs = GetDescriptor(b.dev, b.hw, 2U, 0U, 255U);
    TEST_ASSERT(fs.size() == 32U && fs[2] == 32U && fs[4] == 1U);
    TEST_ASSERT(fs[9] == 9U && fs[10] == 4U && fs[11] == 0U && fs[13] == 2U);
    TEST_ASSERT(fs[14] == 0xFFU && fs[15] == 0U && fs[16] == 0U && fs[17] == 4U);
    TEST_ASSERT(fs[18] == 7U && fs[19] == 5U && fs[20] == 0x02U && fs[21] == 2U);
    TEST_ASSERT(fs[22] == 64U && fs[23] == 0U && fs[24] == 0U);
    TEST_ASSERT(fs[25] == 7U && fs[27] == 0x81U && fs[28] == 2U && fs[29] == 64U);
    // 高速 512 / High speed: 512
    const Bytes hs = GetDescriptor(b.dev, b.hw, 7U, 0U, 255U);
    TEST_ASSERT(hs.size() == 32U && hs[22] == 0U && hs[23] == 2U && hs[30] == 2U);

    // 接口字符串 / Interface string
    const Bytes text = GetDescriptor(b.dev, b.hw, 3U, 4U, 255U, 0x0409U);
    TEST_ASSERT(text.size() == 2U + 2U * 12U && text[2] == 'C' &&
                text[2 + 2 * 11] == '2');

    // WinUSB：设备级描述符集里有本类的 GUID / WinUSB: the device-level set carries the
    // class's GUID
    const Bytes bos = GetDescriptor(b.dev, b.hw, 15U, 0U, 255U);
    const uint8_t vendor = bos[5 + 26];
    const Bytes set = ControlIn(b.dev, b.hw, Make(0xC0U, vendor, 0U, 7U, 0xffU));
    const std::string guid = "{CDB3B5AD-293B-4663-AA36-1AAE46463776}";
    Bytes utf16;
    for (char c : guid)
    {
      utf16.push_back(static_cast<uint8_t>(c));
      utf16.push_back(0U);
    }
    TEST_ASSERT(std::search(set.begin(), set.end(), utf16.begin(), utf16.end()) !=
                set.end());

    // 写描述符不碰端点；绑定挂好两个接收，第一个开始 / Writing descriptors touches no
    // endpoint; the bind arms two receives and the first starts
    TEST_ASSERT(b.hw.ep1_in.configures == 0U && b.hw.ep2_out.configures == 0U);
    b.dev.Reset(Speed::HIGH);
    ControlNone(b.dev, b.hw, Make(0x00U, 5U, 7U, 0U, 0U));
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 512U);
    TEST_ASSERT(b.hw.ep2_out.starts.size() == 1U && b.hw.ep1_in.starts.empty());
    // 高速下 DAP 包长 1024 / The DAP packet size is 1024 at high speed
    b.Send({INFO, PACKET_SIZE_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 2U, 0x00U, 0x04U}));
  }

  // 复合设备：两个 DAP，各一个功能子集，接口 0 和 1 / Composite: two DAPs, one function
  // subset each, interfaces 0 and 1
  {
    Hw hw;
    FakeSwd swd_a;
    FakeSwd swd_b;
    Dap2 a(EPNumber::EP1, EPNumber::EP2, swd_a);
    Dap2 b(EPNumber::EP3, EPNumber::EP4, swd_b);
    FakeUsb dev(hw, {{&a, &b}}, Speed::FULL, USBSpec::USB_2_1);
    dev.Init(false);
    dev.Reset();
    const Bytes config = GetDescriptor(dev, hw, 2U, 0U, 255U);
    TEST_ASSERT(config.size() == 9U + 2U * 23U && config[4] == 2U && config[34] == 1U);
    TEST_ASSERT(config[43] == 0x04U && config[50] == 0x83U);
    const Bytes bos = GetDescriptor(dev, hw, 15U, 0U, 255U);
    const Bytes set = ControlIn(dev, hw, Make(0xC0U, bos[5 + 26], 0U, 7U, 0xffU));
    // 集合头 10、配置子集 8，之后两个功能子集 / Set header 10, configuration subset 8,
    // then two function subsets
    TEST_ASSERT(set[10 + 2] == 0x01U && set[18 + 2] == 0x02U && set[18 + 4] == 0U);
    const size_t function = set[18 + 6] | set[18 + 7] << 8U;
    TEST_ASSERT(set[18 + function + 2] == 0x02U && set[18 + function + 4] == 1U);
    Enumerate(dev, hw);
    TEST_ASSERT(hw.ep2_out.inflight && hw.ep4_out.inflight);
  }
}

/// 往返、流水、顺序、延时、批处理、补零 / Round trips, pipeline, order, delays,
/// batches, padding
void TestV2Commands()
{
  // 往返；PACKET_COUNT 回答实际的在途深度 4 / Round trip; PACKET_COUNT answers the
  // effective depth of 4
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 64U);
    b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
    InDone(b.dev, b.hw.ep1_in);
    b.Send({CONNECT, SWD});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{CONNECT, SWD}));
    TEST_ASSERT(b.swd.enters == 1U && b.swd.clock_hz == 1000000U);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }

  // 四条命令在途：两个直接进 IN 槽，两个暂存，主机取走时按序提交 / Four commands in
  // flight: two straight into IN slots, two staged and submitted in order as the host
  // takes responses
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    for (int i = 0; i < 4; ++i)
    {
      b.Send({INFO, PACKET_SIZE_ID});
    }
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    for (int i = 0; i < 4; ++i)
    {
      InDone(b.dev, b.hw.ep1_in);
    }
    TEST_ASSERT(!b.hw.ep1_in.inflight && b.hw.ep1_in.transfers.size() == 4U);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }

  // 有空闲 IN 槽时响应不经 OnService：Step 在本线程提交 / With an IN slot free the
  // response does not need OnService: Step submits it in its own thread
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.dap.block_service = true;
    b.Send({INFO, PACKET_SIZE_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 2U, 0x00U, 0x04U}));
    TEST_ASSERT(b.dap.services >= 1U);
    b.dap.block_service = false;
    InDone(b.dev, b.hw.ep1_in);
  }

  // 直接与暂存的响应交错，仍按命令顺序（3 字节和 4 字节可区分）/ Direct and staged
  // responses interleave and still keep the command order (3 and 4 bytes tell apart)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    std::vector<size_t> expected;
    auto send = [&](uint8_t id)
    {
      b.Send({INFO, id});
      expected.push_back(id == PACKET_COUNT_ID ? 3U : 4U);
    };
    send(PACKET_COUNT_ID);
    send(PACKET_SIZE_ID);
    send(PACKET_COUNT_ID);
    send(PACKET_SIZE_ID);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    InDone(b.dev, b.hw.ep1_in);
    send(PACKET_COUNT_ID);
    b.DrainIn();
    send(PACKET_SIZE_ID);
    TEST_ASSERT(b.hw.ep1_in.inflight);
    b.DrainIn();
    const auto responses = Responses(b.hw.ep1_in);
    TEST_ASSERT(responses.size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
    {
      TEST_ASSERT(responses[i].size() == expected[i]);
    }
  }

  // 暂存响应还没被 owner 提交时有 IN 槽空出：下一条命令也得暂存，不能越过它 / An IN
  // slot comes free while a staged response is not yet submitted by the owner: the next
  // command is staged too and must not overtake it
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_COUNT_ID});
    b.Send({INFO, PACKET_COUNT_ID});
    b.dap.block_service = true;
    // 第一个响应在 SWJ_Sequence 执行中途被取走：此时还没有暂存，空出的槽留着。
    // The first response is taken while SWJ_Sequence executes: nothing is staged yet,
    // so the freed slot stays free.
    b.swd.on_sequence = [&b]() { InDone(b.dev, b.hw.ep1_in); };
    b.Send({SWJ_SEQUENCE, 8U, 0xFFU});
    b.Send({INFO, PACKET_SIZE_ID});
    b.dap.block_service = false;
    b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{3U, 3U, 2U, 4U}));
  }

  // 延时命令：Step 之前只被收下；Step 在本线程等完再应答 / A delay is only received
  // before Step; Step waits it out in its own thread, then answers
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    HostOut(b.dev, b.hw.ep2_out, {DELAY, 0x10U, 0x27U});
    TEST_ASSERT(b.hw.ep1_in.starts.empty() && b.hw.ep2_out.inflight);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::OK);
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{DELAY, 0x00U}));
    InDone(b.dev, b.hw.ep1_in);
    b.Send({DELAY, 0x00U, 0x00U});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{DELAY, 0x00U}));
  }

  // 带延时的批处理整体应答一次 / A batch with a delay answers once, whole
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({QUEUE, 2U, INFO, VENDOR_ID, DELAY, 0xD0U, 0x07U});
    const Bytes batch = b.hw.ep1_in.InFlight();
    TEST_ASSERT(batch.size() == 13U && batch[0] == EXECUTE && batch[1] == 2U);
    TEST_ASSERT(batch[2] == INFO && batch[3] == 7U && batch[10] == 0U);
    TEST_ASSERT(batch[11] == DELAY && batch[12] == 0U);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(!b.hw.ep1_in.inflight && b.hw.ep2_out.inflight);
  }

  // 整包结尾的命令（128 字节、主机不发零长度包）按自己的长度结束 / A command ending on
  // a whole packet (128 bytes, no zero-length packet from the host) ends by its length
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes queue{QUEUE, 63U};
    for (int i = 0; i < 63; ++i)
    {
      queue.push_back(INFO);
      queue.push_back(VENDOR_ID);
    }
    b.Send(Bytes(queue.begin(), queue.begin() + 64));
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 64U);
    TEST_ASSERT(b.hw.ep1_in.starts.empty());
    b.Send(Bytes(queue.begin() + 64, queue.end()));
    TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == EXECUTE);
  }

  // 补零到 DAP 包长的传输：补零不是命令，按最少的请求收，命令只执行一次 / A transfer
  // padded to the DAP packet size: padding is no command, taken in as few requests as
  // possible, and the command runs once
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes first(64, 0U);
    first[0] = INFO;
    first[1] = PACKET_SIZE_ID;
    b.Send(first);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    InDone(b.dev, b.hw.ep1_in);
    b.Send(Bytes(64, 0U));
    TEST_ASSERT(b.hw.ep2_out.LastLength() == 64U);
    b.Send(Bytes(64, 0U));
    TEST_ASSERT(b.hw.ep2_out.LastLength() == 1024U - 192U);
    b.Send(Bytes(1024U - 192U, 0U));
    TEST_ASSERT(b.hw.ep2_out.LastLength() == 64U && b.hw.ep1_in.starts.size() == 1U);
    b.Send({INFO, PACKET_SIZE_ID});
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 2U);
  }

  // DAP_TransferAbort 没有响应、不占命令槽 / DAP_TransferAbort has no response and
  // takes no command slot
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({TRANSFER_ABORT});
    TEST_ASSERT(b.hw.ep1_in.starts.empty() && b.hw.ep2_out.inflight);
    b.Send({CONNECT, SWD});
    InDone(b.dev, b.hw.ep1_in);
    b.Send({TRANSFER, 0x00U, 0x01U, 0x02U});
    const Bytes response = b.hw.ep1_in.InFlight();
    TEST_ASSERT(response[0] == TRANSFER && response[1] == 1U);
  }

  // QUEUE / EXECUTE 每包一个响应；畸形包回答错误 / QUEUE and EXECUTE answer per
  // packet; a malformed packet answers an error
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({QUEUE, 1U, INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 1U, INFO, 1U, 0x04U}));
    InDone(b.dev, b.hw.ep1_in);
    b.Send({EXECUTE, 2U, INFO, PACKET_COUNT_ID, INFO, PACKET_SIZE_ID});
    const Bytes batch = b.hw.ep1_in.InFlight();
    TEST_ASSERT(batch.size() == 9U && batch[1] == 2U && batch[5] == INFO &&
                batch[6] == 2U);
    InDone(b.dev, b.hw.ep1_in);
    b.Send({EXECUTE});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
  }

  // QUEUE / EXECUTE 的请求在最后一条命令之后补零：尾部字节忽略，与不补零时应答相同
  // （CMSIS-DAP 参考实现的做法） / QUEUE and EXECUTE padded after the last command: the
  // trailing bytes are ignored and the answer equals the unpadded one (as the CMSIS-DAP
  // reference does)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({QUEUE, 1U, INFO, PACKET_COUNT_ID, 0U, 0U, 0U, 0U});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 1U, INFO, 1U, 0x04U}));
    InDone(b.dev, b.hw.ep1_in);
    b.Send({EXECUTE, 2U, INFO, PACKET_COUNT_ID, INFO, PACKET_SIZE_ID, 0U, 0U, 0U});
    const Bytes batch = b.hw.ep1_in.InFlight();
    TEST_ASSERT(batch.size() == 9U && batch[0] == EXECUTE && batch[1] == 2U &&
                batch[5] == INFO && batch[6] == 2U);
    InDone(b.dev, b.hw.ep1_in);
    // 命令数比请求里的命令多：仍然回答错误 / More commands counted than the request
    // holds: still an error
    b.Send({EXECUTE, 3U, INFO, PACKET_COUNT_ID, INFO, PACKET_SIZE_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
  }

  // 响应放不下的批处理回答错误 / A batch whose responses do not fit answers an error
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes req{EXECUTE, 121U, DELAY, 0xE8U, 0x03U};
    for (int i = 0; i < 120; ++i)
    {
      req.push_back(INFO);
      req.push_back(VENDOR_ID);
    }
    for (size_t off = 0; off < req.size(); off += 64U)
    {
      const size_t end = std::min(req.size(), off + 64U);
      b.Send(Bytes(req.begin() + static_cast<std::ptrdiff_t>(off),
                   req.begin() + static_cast<std::ptrdiff_t>(end)));
    }
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
  }

  // EXECUTE_COMMANDS 只剩 1 字节响应余量时的 INFO：绝不可越界写 resp[1] /
  // EXECUTE_COMMANDS with exactly 1 byte of resp_cap remaining before INFO must fail
  // cleanly without 1-byte out-of-bounds write
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    // 2 (hdr) + 113 * 9 (INFO VENDOR_ID -> "XRobot\0") + 4 (PACKET_SIZE) = 1023 -> 1 B
    // left
    Bytes req{EXECUTE, 115U};
    for (int i = 0; i < 113; ++i)
    {
      req.push_back(INFO);
      req.push_back(VENDOR_ID);
    }
    req.push_back(INFO);
    req.push_back(PACKET_SIZE_ID);
    req.push_back(INFO);
    req.push_back(0xEEU);
    for (size_t off = 0; off < req.size(); off += 64U)
    {
      const size_t end = std::min(req.size(), off + 64U);
      b.Send(Bytes(req.begin() + static_cast<std::ptrdiff_t>(off),
                   req.begin() + static_cast<std::ptrdiff_t>(end)));
    }
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{EXECUTE, 0xFFU}));
  }

  // pad_skip_ 期间主机提前发短包 / ZLP 结束填充：下一条命令头字节不能被吞掉 /
  // Early short packet / ZLP during pad_skip_ must clear remaining skip
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes first(64, 0U);
    first[0] = INFO;
    first[1] = PACKET_SIZE_ID;
    b.Send(first);
    InDone(b.dev, b.hw.ep1_in);
    b.Send(Bytes(64, 0U));  // opens pad_skip_ = 1024 - 128 = 896
    b.Send(Bytes(16, 0U));  // short packet (< 64): ends USB transfer early
    b.Send({INFO, VENDOR_ID});
    TEST_ASSERT(b.hw.ep1_in.inflight && b.hw.ep1_in.InFlight()[0] == INFO &&
                b.hw.ep1_in.InFlight()[1] == 7U);
    InDone(b.dev, b.hw.ep1_in);
  }

  // 补零的请求占满命令槽：补零照收，第五条命令的包留在类里，最后全部应答 / Padded
  // requests fill the command slots: padding is still taken, the fifth command's packet
  // is held by the class, and everything is answered in the end
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    auto padded = [&b]()
    {
      Bytes first(64, 0U);
      first[0] = INFO;
      first[1] = PACKET_SIZE_ID;
      b.Send(first);
      b.Send(Bytes(64, 0U));
      b.Send(Bytes(64, 0U));
      b.Send(Bytes(1024U - 192U, 0U));
    };
    for (int i = 0; i < 4; ++i)
    {
      TEST_ASSERT(b.hw.ep2_out.inflight);
      padded();
    }
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U && b.hw.ep2_out.inflight);
    Bytes fifth(64, 0x11U);
    fifth[0] = INFO;
    fifth[1] = PACKET_SIZE_ID;
    b.Send(fifth);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 5U && b.hw.ep2_out.inflight);
  }

  // 主机 HALT 数据 OUT：在拼的命令丢弃，清除后照常 / The host halts data OUT: the command
  // being assembled is dropped, and after the clear all works
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Bytes queue{QUEUE, 63U};
    for (int i = 0; i < 63; ++i)
    {
      queue.push_back(INFO);
      queue.push_back(VENDOR_ID);
    }
    b.Send(Bytes(queue.begin(), queue.begin() + 64));
    SetHalt(b.dev, b.hw, 0x02U);
    TEST_ASSERT(!b.hw.ep2_out.inflight && b.hw.ep2_out.IsStalled());
    ClearHalt(b.dev, b.hw, 0x02U);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 64U);
    b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }
}

/**
 * 结尾零长度包：短于 DAP 包长且是包长整数倍的响应带一个，等于 DAP 包长的不带；Step 直接
 * 提交和 owner 提交暂存响应两条路都一样；高速 512 字节包同理。
 * The closing zero-length packet: a response shorter than the DAP packet and a multiple
 * of the packet size gets one, one as long as the DAP packet does not; the same on the
 * direct path from Step and on the staged path from the owner; likewise with 512-byte
 * packets at high speed.
 */
void TestV2ClosingZlp()
{
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    // [INFO, 62, 61 个字符 + NUL] = 64 字节 / [INFO, 62, 61 chars + NUL] = 64 bytes
    const std::string vendor(61, 'V');
    Dap2::InfoStrings info{};
    info.vendor = vendor.c_str();
    b.dap.SetInfoStrings(info);
    b.Send({INFO, VENDOR_ID});
    b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{64U, 0U}));

    // 1024 = DAP 包长：没有零长度包；128 有；3 没有 / 1024 = the DAP packet: none; 128
    // has one; 3 has none
    b.Send({CONNECT, SWD});
    b.Send(Block(255U));
    b.Send(Block(31U));
    b.Send({INFO, PACKET_COUNT_ID});
    b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) ==
                (std::vector<size_t>{64U, 0U, 2U, 1024U, 128U, 0U, 3U}));

    // 暂存路径：两个 IN 槽占着，64 字节的响应暂存，由 owner 提交时也带零长度包。
    // Staged path: both IN slots busy, the 64-byte response is staged and the owner's
    // submission carries the zero-length packet too.
    b.hw.ep1_in.transfers.clear();
    b.Send({INFO, PACKET_COUNT_ID});
    b.Send({INFO, PACKET_COUNT_ID});
    b.Send(Block(15U));
    TEST_ASSERT(b.hw.ep1_in.inflight && b.hw.ep1_in.transfers.empty());
    b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{3U, 3U, 64U, 0U}));
  }
  // IN 槽 256 字节：DAP 包长随之为 256，256 字节的响应读满即止，不带零长度包 / 256-byte
  // IN slots: the DAP packet becomes 256 and a 256-byte response fills the read, no
  // zero-length packet
  {
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 512U);
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_SIZE_ID});
    b.Send({CONNECT, SWD});
    b.Send(Block(63U));
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in)[0] == (Bytes{INFO, 2U, 0x00U, 0x01U}));
    TEST_ASSERT(SentLengths(b.hw.ep1_in) == (std::vector<size_t>{4U, 2U, 256U}));
  }
  {
    V2Bench b(Speed::HIGH);
    Enumerate(b.dev, b.hw, Speed::HIGH);
    b.Send({CONNECT, SWD});
    b.Send(Block(127U));
    b.Send(Block(255U));
    b.Send(Block(15U));
    b.DrainIn();
    TEST_ASSERT(SentLengths(b.hw.ep1_in) ==
                (std::vector<size_t>{2U, 512U, 0U, 1024U, 64U}));
  }
}

/**
 * @brief 读回 CHECK_ERR、Configure 失败、两个 DAP 同一组端点、端点没登记 / Read-back
 *        CHECK_ERR, a failed Configure, two DAPs on the same endpoints, an unregistered
 *        endpoint
 */
void TestV2BindFailure()
{
  auto works = [](V2Bench& b)
  {
    TEST_ASSERT(b.hw.ep2_out.inflight);
    b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
    InDone(b.dev, b.hw.ep1_in);
  };

  // IN 的 Configure 失败：OUT 已配置，被关闭交回，不挂接收；修好后同一配置可用。
  // IN's Configure fails: OUT was configured, it is closed and returned and nothing is
  // armed; fixed, the same configuration works.
  {
    V2Bench b;
    b.hw.ep1_in.configure_result = ErrorCode::FAILED;
    b.dev.Init(false);
    b.dev.Reset();
    Refused(b.dev, b.hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep2_out.configures == 1U && b.hw.ep2_out.closes == 1U);
    TEST_ASSERT(b.hw.ep1_in.configures == 0U && b.hw.ep1_in.closes == 0U);
    TEST_ASSERT(b.hw.ep2_out.starts.empty() &&
                b.hw.ep2_out.GetState() == Endpoint::State::DISABLED);
    TEST_ASSERT(ControlIn(b.dev, b.hw, Make(0x80U, 8U, 0U, 0U, 1U)) == Bytes{0U});
    b.hw.ep1_in.configure_result = ErrorCode::OK;
    SetConfiguration(b.dev, b.hw, 1U);
    works(b);
  }

  // 读回的包长与描述符不同：CHECK_ERR / The size read back differs: CHECK_ERR
  {
    V2Bench b;
    b.dev.Init(false);
    b.dev.Reset();
    b.hw.ep1_in.shrink_after = b.hw.ep1_in.limit_calls + 1;
    Refused(b.dev, b.hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep1_in.MaxPacketSize() == 32U && b.hw.ep1_in.closes == 1U);
    TEST_ASSERT(b.hw.ep2_out.closes == 1U && b.hw.ep2_out.starts.empty());
    b.hw.ep1_in.shrink_after = -1;
    SetConfiguration(b.dev, b.hw, 1U);
    works(b);
  }

  // 两个 DAP 用同一组端点：第二个 Get 失败，两个都解绑 / Two DAPs on the same endpoints:
  // the second Get fails and both are unbound
  {
    Hw hw;
    FakeSwd swd;
    Dap2 first(EPNumber::EP1, EPNumber::EP2, swd);
    Dap2 second(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&first, &second}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && hw.ep2_out.closes == 1U);
    // 第一个的接收已排队、还没启动（启动在本轮硬件事件之后）/ The first one's receive
    // was queued and not started yet (starting comes after this pass's hardware events)
    TEST_ASSERT(hw.ep2_out.starts.empty() && hw.ep2_out.stops == 0U);
    TEST_ASSERT(swd.callers.empty());
  }

  // IN 端点没登记：写描述符失败，GET_DESCRIPTOR 和 SET_CONFIGURATION 都被拒 / IN not
  // registered: writing the descriptors fails; both requests are refused
  {
    Hw hw;
    FakeSwd swd;
    Dap2 dap(EPNumber::EP9, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x80U, 6U, 0x0200U, 0U, 255U));
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep2_out.configures == 0U);
  }
}

/**
 * 带在途请求解绑：IN 一个在途一个排队，四个暂存响应，命令池满，两个 OUT 槽留在类里，
 * Step 拿着一条等响应缓冲的命令。四种解绑：配置 0、复位、同一配置再设、Deinit。之后旧会话
 * 的东西一样不发，SWD 由 Step 关闭，两个 OUT 槽、两个 IN 槽、四个暂存槽都能用。
 * Unbind with requests in flight: one IN in flight and one queued, four staged
 * responses, the command pool full, both OUT slots held by the class, and Step holding a
 * command that waits for a response buffer. Four ways to unbind: configuration 0, reset,
 * the same configuration again, Deinit. Afterwards nothing of the old session is sent,
 * Step closes SWD, and both OUT slots, both IN slots and the four staging slots work.
 */
void TestV2UnbindInFlight()
{
  for (int how = 0; how < 4; ++how)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    TEST_ASSERT(b.dap.IsInited());
    for (int i = 0; i < 6; ++i)
    {
      b.Send({INFO, PACKET_SIZE_ID});
    }
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U && b.hw.ep1_in.inflight);
    for (int i = 0; i < 6; ++i)
    {
      HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 8U, 0xFFU});
    }
    // 4 条进命令池、2 个包留住：OUT 没有接收了 / Four in the command pool and two
    // packets held: OUT has no receive left
    TEST_ASSERT(!b.hw.ep2_out.inflight);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.swd.sequences == 0U);
    const size_t out_starts = b.hw.ep2_out.starts.size();
    const unsigned closes = b.swd.closes;

    switch (how)
    {
      case 0:
        SetConfiguration(b.dev, b.hw, 0U);
        break;
      case 1:
        b.dev.Reset();
        break;
      case 2:
        SetConfiguration(b.dev, b.hw, 1U);
        break;
      default:
        b.dev.Deinit(false);
        break;
    }
    TEST_ASSERT(b.hw.ep1_in.stops == 1U && b.hw.ep1_in.closes == 1U);
    TEST_ASSERT(b.hw.ep2_out.stops == 0U && b.hw.ep2_out.closes == 1U);
    TEST_ASSERT(b.hw.ep1_in.transfers.empty() && b.swd.closes == closes);
    // 只有重新配置（how 2）之后端点还绑着 / The endpoints are bound again only after
    // the reconfiguration (how 2)
    TEST_ASSERT(b.dap.IsInited() == (how == 2));
    // Step 丢弃拿着的命令，落实会话结束 / Step drops the command it holds and applies
    // the session end
    Run(b.dap);
    TEST_ASSERT(b.swd.sequences == 0U && b.swd.closes == closes + 1U);
    if (how != 2)
    {
      TEST_ASSERT(b.hw.ep2_out.starts.size() == out_starts);
      if (how == 3)
      {
        b.dev.Init(false);
      }
      if (how != 0)
      {
        b.dev.Reset();
        ControlNone(b.dev, b.hw, Make(0x00U, 5U, 7U, 0U, 0U));
      }
      SetConfiguration(b.dev, b.hw, 1U);
    }
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);

    // 两个 OUT 槽都在收：发一个包之后仍有接收在途 / Both OUT slots receive: after one
    // packet a receive is still in flight
    TEST_ASSERT(b.hw.ep2_out.inflight);
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep2_out.inflight);
    // 六条新命令：两个直接、四个暂存，按序全部发出 / Six new commands: two direct and
    // four staged, all sent in order
    for (int i = 0; i < 5; ++i)
    {
      b.Send({INFO, PACKET_SIZE_ID});
    }
    b.DrainIn();
    const auto responses = Responses(b.hw.ep1_in);
    TEST_ASSERT(responses.size() == 6U && responses[0].size() == 3U);
    for (size_t i = 1; i < responses.size(); ++i)
    {
      TEST_ASSERT(responses[i] == (Bytes{INFO, 2U, 0x00U, 0x04U}));
    }
    BothInSlotsFree(b.hw.ep1_in);
    TEST_ASSERT(b.swd.sequences == 0U);
  }

  // 旧会话的暂存响应：命令执行中途重新绑定，响应带旧 epoch 暂存，owner 丢弃它 / A staged
  // response of the old session: rebound while the command runs, the response is staged
  // with the old epoch and the owner drops it
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_SIZE_ID});
    b.Send({INFO, PACKET_SIZE_ID});
    b.swd.on_sequence = [&b]() { SetConfiguration(b.dev, b.hw, 1U); };
    b.Send({SWJ_SEQUENCE, 8U, 0xFFU});
    TEST_ASSERT(b.swd.sequences == 1U && !b.swd.on_sequence);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U && !b.hw.ep1_in.inflight);
    for (int i = 0; i < 4; ++i)
    {
      b.Send({INFO, i % 2 == 0 ? PACKET_COUNT_ID : PACKET_SIZE_ID});
    }
    b.DrainIn();
    const auto responses = Responses(b.hw.ep1_in);
    TEST_ASSERT(responses.size() == 4U);
    for (size_t i = 0; i < 4U; ++i)
    {
      TEST_ASSERT(responses[i].size() == (i % 2U == 0U ? 3U : 4U));
    }
  }

  // Step 在延时里拿着 IN 槽：重新绑定（单条或批处理）则响应作废、槽交回；或者延时期间
  // 收到下一条命令，之后按序应答 / Step holds an IN slot inside a delay: a rebind (single
  // command or batch) voids the response and gives the slot back; or the next command
  // arrives during the delay and is answered after it, in order
  for (int variant = 0; variant < 3; ++variant)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    const Bytes delay =
        (variant == 2) ? Bytes{EXECUTE, 2U, DELAY, 0xFFU, 0xFFU, INFO, PACKET_SIZE_ID}
                       : Bytes{DELAY, 0xFFU, 0xFFU};
    HostOut(b.dev, b.hw.ep2_out, delay);
    std::atomic<bool> returned{false};
    std::thread step(
        [&]
        {
          (void)b.dap.Step(1000);
          returned.store(true);
        });
    TEST_ASSERT(WaitUntil([&] { return b.swd.clock_calls.load() != 0U; }));
    if (variant == 1)
    {
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_SIZE_ID});
    }
    else
    {
      SetConfiguration(b.dev, b.hw, 1U);
    }
    TEST_ASSERT(!returned.load());
    step.join();
    Run(b.dap);
    if (variant == 1)
    {
      b.DrainIn();
      const auto responses = Responses(b.hw.ep1_in);
      TEST_ASSERT(responses.size() == 2U && responses[0] == (Bytes{DELAY, 0x00U}));
      TEST_ASSERT(responses[1][0] == INFO);
      continue;
    }
    TEST_ASSERT(b.hw.ep1_in.starts.empty());
    BothInSlotsFree(b.hw.ep1_in);
    b.Send({DELAY, 0x10U, 0x00U});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{DELAY, 0x00U}));
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }

  // 多个响应暂存且 owner 正好在解绑期间排空 resp_pool_ 时，staged_outstanding_ 只能减
  // 去实际清空的槽数，不可因 store(0) 导致 Step  THREAD 稍后归还时无符号下溢 /
  // ResetChannels must subtract only the drained staged count instead of storing 0
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.Send({INFO, PACKET_SIZE_ID});
    b.Send({INFO, PACKET_SIZE_ID});
    HostOut(b.dev, b.hw.ep2_out, {DELAY, 0xFFU, 0xFFU});
    std::atomic<bool> returned{false};
    std::thread step(
        [&]
        {
          (void)b.dap.Step(1000);
          returned.store(true);
        });
    TEST_ASSERT(WaitUntil([&] { return b.swd.clock_calls.load() != 0U; }));
    SetConfiguration(b.dev, b.hw, 1U);
    step.join();
    Run(b.dap);
    BothInSlotsFree(b.hw.ep1_in);
    b.Send({INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
    InDone(b.dev, b.hw.ep1_in);
  }

  // SWD 只归 Step 线程：绑定和解绑不调用 SWD / SWD belongs to the Step thread: bind and
  // unbind make no SWD call
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    SetConfiguration(b.dev, b.hw, 0U);
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.swd.callers.empty());
    HostOut(b.dev, b.hw.ep2_out, {CONNECT, SWD});
    std::thread first([&] { Run(b.dap); });
    const std::thread::id first_id = first.get_id();
    first.join();
    TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{CONNECT, SWD}));
    // 响应由 Step 线程提交，它的 Submit 就地运行 owner 启动了 IN / Step submitted the
    // response, and its Submit ran the owner in place and started IN
    TEST_ASSERT(b.hw.ep1_in.start_threads.back() == first_id);
    TEST_ASSERT(b.swd.enters == 1U && b.swd.closes == 1U);
    SetConfiguration(b.dev, b.hw, 0U);
    TEST_ASSERT(b.swd.closes == 1U);
    std::thread second([&] { Run(b.dap); });
    second.join();
    TEST_ASSERT(b.swd.closes == 2U);
    for (const auto& id : b.swd.callers)
    {
      TEST_ASSERT(id != std::this_thread::get_id());
    }
  }
}

/// 一条命令和它的预期响应 / One command and its expected response
struct Exchange
{
  Bytes command;
  uint8_t first;  ///< 响应的第一个字节 / First byte of the response
  size_t length;  ///< 响应长度 / Response length
};

/**
 * @brief 线程用例的命令表：长度覆盖短包、64 与 128（带零长度包）和 1024（DAP 包长）/ The
 *        command list of the thread cases: lengths cover short responses, 64 and 128
 *        (with a zero-length packet) and 1024 (the DAP packet)
 */
std::vector<Exchange> Script(size_t count)
{
  std::vector<Exchange> script;
  script.push_back({{CONNECT, SWD}, CONNECT, 2U});
  const Exchange cycle[] = {
      {{INFO, PACKET_COUNT_ID}, INFO, 3U},  {{INFO, VENDOR_ID}, INFO, 9U},
      {Block(15U), TRANSFER_BLOCK, 64U},    {Block(31U), TRANSFER_BLOCK, 128U},
      {Block(255U), TRANSFER_BLOCK, 1024U}, {Block(10U), TRANSFER_BLOCK, 44U},
      {{DELAY, 0x01U, 0x00U}, DELAY, 2U}};
  for (size_t i = 0; i < count; ++i)
  {
    script.push_back(cycle[(i * 5U) % (sizeof(cycle) / sizeof(cycle[0]))]);
  }
  return script;
}

/**
 * @brief 主机收到的 IN 请求与命令表逐条相符，零长度包恰好跟在短于 1024 的 64 整数倍之后 /
 *        The IN requests the host got match the script one by one, and a zero-length
 *        packet follows exactly the multiples of 64 below 1024
 */
void CheckStream(const std::vector<Bytes>& sent, const std::vector<Exchange>& script)
{
  size_t at = 0;
  for (const Exchange& exchange : script)
  {
    TEST_ASSERT(at < sent.size());
    TEST_ASSERT(sent[at].size() == exchange.length && sent[at][0] == exchange.first);
    ++at;
    if (exchange.length % 64U == 0U && exchange.length < 1024U)
    {
      TEST_ASSERT(at < sent.size() && sent[at].empty());
      ++at;
    }
  }
  TEST_ASSERT(at == sent.size());
}

/// 命令表在主机一侧会产生的 IN 请求数 / Number of IN requests the script produces
size_t StreamLength(const std::vector<Exchange>& script)
{
  size_t count = 0;
  for (const Exchange& exchange : script)
  {
    count += (exchange.length % 64U == 0U && exchange.length < 1024U) ? 2U : 1U;
  }
  return count;
}

/**
 * Step 在自己的线程里执行并直接提交响应，另一个线程扮控制器中断：完成 IN、送下一条命令。
 * 主机收到的响应与命令一一对应、按序，零长度包只在该有的地方。第二遍 IN 在 StartHardware
 * 内完成，完成回调和暂存响应的提交在 Step 线程里就地运行。
 * Step runs in its own thread, executing and submitting responses directly, and another
 * thread plays the controller interrupt: it completes IN requests and sends the next
 * command. The host gets one response per command, in order, with zero-length packets
 * exactly where they belong. In the second pass IN completes inside StartHardware, so
 * the completion callback and the staged submissions run in place in the Step thread.
 */
void TestV2Threads()
{
  for (int variant = 0; variant < 2; ++variant)
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    b.hw.ep1_in.complete_in_start = (variant == 1);
    const std::vector<Exchange> script = Script(300U);
    const size_t total = StreamLength(script);
    size_t next = 0;  // 只在 owner 中 / Owner only
    std::atomic<bool> stop{false};

    auto irq = [&](bool isr)
    {
      if (b.hw.ep1_in.inflight)
      {
        b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
      }
      if (b.hw.ep2_out.inflight && next < script.size())
      {
        b.hw.ep2_out.HostSends(isr, script[next++].command);
      }
    };
    std::thread step(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            (void)b.dap.Step(1);
          }
        });
    const std::thread::id step_id = step.get_id();
    std::thread interrupt(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            b.dev.Irq(irq);
            std::this_thread::sleep_for(std::chrono::microseconds(20));
          }
        });
    TEST_ASSERT(
        WaitUntil([&] { return b.hw.ep1_in.transfer_count.load() >= total; }, 120));
    stop.store(true, std::memory_order_release);
    step.join();
    interrupt.join();

    CheckStream(b.hw.ep1_in.transfers, script);
    TEST_ASSERT(b.hw.ep2_out.inflight && !b.hw.ep1_in.inflight);
    for (const auto& id : b.swd.callers)
    {
      TEST_ASSERT(id == step_id);
    }
  }
}

/**
 * 三个线程同时：Step 执行命令，中断线程收发并每 37 轮在 owner 里 SET_CONFIGURATION 一次
 * （带在途请求解绑再绑定），共 150 次。之后单线程检查：只有合法的响应，两个 OUT 槽、两个
 * IN 槽都在，新命令照常应答。
 * Three threads at once: Step executes commands, and the interrupt thread moves data and
 * every 37 rounds issues SET_CONFIGURATION inside the owner (unbind and bind with
 * requests in flight), 150 times. Then, single-threaded: only well-formed responses were
 * sent, both OUT and both IN slots are there, and a new command is answered as usual.
 */
void TestV2RebindRace()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  const Bytes commands[] = {{INFO, PACKET_COUNT_ID}, {INFO, VENDOR_ID}, {DELAY, 1U, 0U}};
  size_t steps = 0;  // 只在 owner 中 / Owner only
  size_t rebinds = 0;
  std::atomic<bool> rebinds_done{false};
  std::atomic<bool> stop{false};

  auto irq = [&](bool isr)
  {
    ++steps;
    if (b.hw.in0.inflight)
    {
      b.hw.in0.Done(isr, 0U);
    }
    if (b.hw.ep1_in.inflight)
    {
      b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
    }
    if (b.hw.ep2_out.inflight)
    {
      b.hw.ep2_out.HostSends(isr, commands[steps % 3U]);
    }
    if (steps % 37U == 0U && rebinds < 150U)
    {
      b.dev.HwSetup(isr, Make(0x00U, 9U, 1U, 0U, 0U));
      if (++rebinds == 150U)
      {
        rebinds_done.store(true, std::memory_order_release);
      }
    }
  };
  std::thread step(
      [&]
      {
        while (!stop.load(std::memory_order_acquire))
        {
          (void)b.dap.Step(1);
        }
      });
  std::thread interrupt(
      [&]
      {
        while (!stop.load(std::memory_order_acquire))
        {
          b.dev.Irq(irq);
          std::this_thread::sleep_for(std::chrono::microseconds(20));
        }
      });
  TEST_ASSERT(WaitUntil([&] { return rebinds_done.load(); }, 120));
  stop.store(true, std::memory_order_release);
  step.join();
  interrupt.join();

  // 收尾：完成 EP0 状态阶段和在途 IN，让 Step 处理剩下的 / Wind down: finish the EP0
  // status stage and the IN in flight and let Step handle the rest
  if (b.hw.in0.inflight)
  {
    InDone(b.dev, b.hw.in0);
  }
  Run(b.dap);
  b.DrainIn();
  for (const Bytes& response : Responses(b.hw.ep1_in))
  {
    TEST_ASSERT(
        (response[0] == INFO && (response.size() == 3U || response.size() == 9U)) ||
        (response[0] == DELAY && response.size() == 2U));
  }
  TEST_ASSERT(Responses(b.hw.ep1_in).size() > 100U);
  BothInSlotsFree(b.hw.ep1_in);
  // 两个 OUT 槽都在收 / Both OUT slots receive
  TEST_ASSERT(b.hw.ep2_out.inflight);
  HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  TEST_ASSERT(b.hw.ep2_out.inflight);
  Run(b.dap);
  TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
}

// ---- DAP v1 ----

using Dap1 = DapLinkV1Class<FakeSwd>;

/// 以给定字节开头、其余为零的 64 字节报告 / A 64-byte report starting with the given
/// bytes, the rest zero
Bytes Report(std::initializer_list<uint8_t> prefix)
{
  Bytes report(64U, 0U);
  std::copy(prefix.begin(), prefix.end(), report.begin());
  return report;
}

/// 一个 DAP v1 的设备 / A device with one DAP v1
struct V1Bench
{
  explicit V1Bench(Speed speed = Speed::FULL, uint8_t slots = 0U)
      : hw(2048U, slots), dap(EPNumber::EP1, EPNumber::EP2, swd), dev(hw, {{&dap}}, speed)
  {
  }

  /// 主机发一个报告，Step 执行到没有工作 / The host sends a report; Step runs until idle
  void Send(const Bytes& report)
  {
    HostOut(dev, hw.ep2_out, report);
    Run(dap);
  }

  /// 主机取走 IN 上全部报告，每次之后 Step 执行 / The host takes every IN report, with
  /// Step running after each
  void DrainIn()
  {
    for (size_t guard = 0; hw.ep1_in.inflight; ++guard)
    {
      TEST_ASSERT(guard < 10000U);
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
  }

  Hw hw;
  FakeSwd swd;
  Dap1 dap;
  FakeUsb dev;
};

/// 响应是 [INFO, n, 字符串 + NUL] 且其余为零 / The response is [INFO, n, string + NUL]
/// and zero after it
bool IsInfoString(const Bytes& report, const char* text)
{
  const size_t n = std::strlen(text) + 1U;
  return report.size() == 64U && report[0] == INFO && report[1] == n &&
         std::memcmp(&report[2], text, n) == 0 &&
         std::all_of(report.begin() + 2 + static_cast<std::ptrdiff_t>(n), report.end(),
                     [](uint8_t byte) { return byte == 0U; });
}

/// HID 描述符、报告描述符、HID 类请求、设备类字段、与 v2 复合 / HID descriptors, the
/// report descriptor, HID class requests, the device class fields, composite with v2
void TestV1Enumeration()
{
  {
    V1Bench b(Speed::HIGH);
    b.dev.Init(false);
    b.dev.Reset(Speed::FULL);
    TEST_ASSERT(!b.dap.IsInited());
    // 接口级识别：设备类为 PER_INTERFACE，HID 类在接口描述符上 / Interface-level class:
    // device class is PER_INTERFACE, HID class sits on the interface descriptor
    const Bytes device = GetDescriptor(b.dev, b.hw, 1U, 0U, 18U);
    TEST_ASSERT(device.size() == 18U && device[4] == 0x00U);

    // 配置头、接口、HID、IN、OUT，共 41 字节 / Header, interface, HID, IN, OUT: 41
    const Bytes fs = GetDescriptor(b.dev, b.hw, 2U, 0U, 255U);
    TEST_ASSERT(fs.size() == 41U && fs[2] == 41U && fs[4] == 1U);
    TEST_ASSERT(fs[9] == 9U && fs[13] == 2U && fs[14] == 0x03U && fs[17] == 4U);
    TEST_ASSERT(fs[18] == 9U && fs[19] == 0x21U && fs[20] == 0x11U && fs[21] == 0x01U);
    TEST_ASSERT(fs[23] == 1U && fs[24] == 0x22U && fs[25] == 33U && fs[26] == 0U);
    TEST_ASSERT(fs[29] == 0x81U && fs[30] == 3U && fs[31] == 64U && fs[33] == 1U);
    TEST_ASSERT(fs[36] == 0x02U && fs[37] == 3U && fs[38] == 64U && fs[40] == 1U);
    // 高速也是 64 字节的报告 / High speed keeps 64-byte reports
    const Bytes hs = GetDescriptor(b.dev, b.hw, 7U, 0U, 255U);
    TEST_ASSERT(hs.size() == 41U && hs[31] == 64U && hs[38] == 64U);
    const Bytes text = GetDescriptor(b.dev, b.hw, 3U, 4U, 255U, 0x0409U);
    TEST_ASSERT(text.size() == 2U + 2U * 9U && text[2] == 'C');

    // 未配置时接口请求找不到类 / Unconfigured, an interface request finds no class
    Refused(b.dev, b.hw, Make(0x81U, 6U, 0x2200U, 0U, 255U));
    ControlNone(b.dev, b.hw, Make(0x00U, 5U, 7U, 0U, 0U));
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.LastLength() == 64U);
    TEST_ASSERT(b.hw.ep2_out.starts.size() == 1U);

    const Bytes report = ControlIn(b.dev, b.hw, Make(0x81U, 6U, 0x2200U, 0U, 255U));
    TEST_ASSERT(report.size() == 33U && report[0] == 0x06U && report[32] == 0xC0U);
    const Bytes hid = ControlIn(b.dev, b.hw, Make(0x81U, 6U, 0x2100U, 0U, 255U));
    TEST_ASSERT(hid == Bytes(fs.begin() + 18, fs.begin() + 27));
    Refused(b.dev, b.hw, Make(0x81U, 6U, 0x2300U, 0U, 255U));

    // SET_IDLE / GET_IDLE；报告和协议请求被拒 / SET_IDLE and GET_IDLE; report and
    // protocol requests are refused
    TEST_ASSERT(ControlIn(b.dev, b.hw, Make(0xA1U, 0x02U, 0U, 0U, 1U)) == Bytes{0U});
    ControlNone(b.dev, b.hw, Make(0x21U, 0x0AU, 0x0400U, 0U, 0U));
    TEST_ASSERT(ControlIn(b.dev, b.hw, Make(0xA1U, 0x02U, 0U, 0U, 1U)) == Bytes{4U});
    Refused(b.dev, b.hw, Make(0x21U, 0x0AU, 0x0401U, 0U, 0U));
    Refused(b.dev, b.hw, Make(0xA1U, 0x02U, 0U, 0U, 2U));
    Refused(b.dev, b.hw, Make(0xA1U, 0x01U, 0x0100U, 0U, 64U));
    Refused(b.dev, b.hw, Make(0x21U, 0x09U, 0x0200U, 0U, 64U));
    Refused(b.dev, b.hw, Make(0x21U, 0x0BU, 0U, 0U, 0U));
    Refused(b.dev, b.hw, Make(0xA1U, 0x03U, 0U, 0U, 1U));
    // 重新绑定后空闲率归零 / A new bind resets the idle rate
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(ControlIn(b.dev, b.hw, Make(0xA1U, 0x02U, 0U, 0U, 1U)) == Bytes{0U});
    TEST_ASSERT(b.swd.callers.empty());
  }

  // 与 v2 组成复合设备：设备类不改，接口 0 是 HID、接口 1 是厂商 / Composite with v2:
  // the device class is left alone; interface 0 is HID, interface 1 vendor
  {
    Hw hw;
    FakeSwd swd_a;
    FakeSwd swd_b;
    Dap1 a(EPNumber::EP1, EPNumber::EP2, swd_a);
    Dap2 b(EPNumber::EP3, EPNumber::EP4, swd_b);
    FakeUsb dev(hw, {{&a, &b}});
    dev.Init(false);
    dev.Reset();
    TEST_ASSERT(GetDescriptor(dev, hw, 1U, 0U, 18U)[4] == 0xEFU);
    const Bytes config = GetDescriptor(dev, hw, 2U, 0U, 255U);
    TEST_ASSERT(config.size() == 9U + 32U + 23U && config[4] == 2U);
    TEST_ASSERT(config[14] == 0x03U && config[43] == 1U && config[46] == 0xFFU);
    Enumerate(dev, hw);
    TEST_ASSERT(hw.ep2_out.inflight && hw.ep4_out.inflight);
    const Bytes report = ControlIn(dev, hw, Make(0x81U, 6U, 0x2200U, 0U, 255U));
    TEST_ASSERT(report.size() == 33U);
    Refused(dev, hw, Make(0x81U, 6U, 0x2200U, 1U, 255U));
  }
}

/**
 * @brief 往返、背压、IN 槽用完、两报告按序 / Round trip, backpressure, IN slots used
 *        up and two reports in order
 */
void TestV1Commands()
{
  // 往返：响应是 64 字节报告，提交后 OUT 槽交回并补挂 / Round trip: the response is a
  // 64-byte report; once it is submitted the OUT slot goes back and is armed again
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);
    TEST_ASSERT(b.hw.ep1_in.starts.empty());
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, VENDOR_ID}));
    // 另一个槽开始接收；第一个槽借给 Step / The other slot starts receiving; the first
    // one is lent to Step
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.starts.size() == 2U);
    Run(b.dap);
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.InFlight(), "XRobot"));
    // 交回的槽已排在在途接收之后 / The returned slot is queued behind the receive in
    // flight
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, PRODUCT_ID}));
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep2_out.starts.size() == 3U);
    Run(b.dap);
    b.DrainIn();
    TEST_ASSERT(b.hw.ep1_in.transfers.size() == 2U &&
                IsInfoString(b.hw.ep1_in.transfers[1], "DAPLinkV1"));
  }

  // 背压：Step 没跑时两个报告占住两个 OUT 槽，主机被 NAK；Step 跑完后恢复接收 /
  // Backpressure: with Step not running two reports hold both OUT slots and the host is
  // NAKed; receiving resumes once Step ran
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, VENDOR_ID}));
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, PRODUCT_ID}));
    TEST_ASSERT(!b.hw.ep2_out.inflight && b.hw.ep1_in.starts.empty());
    Run(b.dap);
    TEST_ASSERT(b.hw.ep2_out.inflight && b.hw.ep1_in.starts.size() == 1U);
    b.DrainIn();
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.transfers[0], "XRobot") &&
                IsInfoString(b.hw.ep1_in.transfers[1], "DAPLinkV1"));
  }

  // 连接、延时、未知命令 / Connect, delay, unknown command
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    b.Send(Report({CONNECT, SWD}));
    TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == CONNECT && b.hw.ep1_in.InFlight()[1] == SWD);
    TEST_ASSERT(b.swd.enters == 1U && b.swd.clock_hz == 1000000U);
    InDone(b.dev, b.hw.ep1_in);
    b.Send(Report({DELAY, 0x64U, 0x00U}));
    TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == DELAY && b.hw.ep1_in.InFlight()[1] == 0U);
    InDone(b.dev, b.hw.ep1_in);
    b.Send(Report({0x42U}));
    TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == 0xFFU);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }

  // IN 槽用完：第三个响应在 Step 里等，主机取走一个后下一次 Step 提交 / IN slots used
  // up: the third response waits in Step, and the next Step submits it once the host
  // took one
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    const Bytes info = Report({INFO, PRODUCT_ID});
    b.Send(info);
    b.Send(info);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    HostOut(b.dev, b.hw.ep2_out, info);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U);
    // Step 拿着一个 OUT 槽，另一个在收 / Step holds one OUT slot, the other receives
    TEST_ASSERT(b.hw.ep2_out.inflight);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 2U);
    Run(b.dap);
    b.DrainIn();
    TEST_ASSERT(b.hw.ep1_in.transfers.size() == 3U && b.hw.ep2_out.inflight);
  }

  // HALT 之后连发两个报告：两条都按到达顺序应答 / Two reports back to back after a
  // HALT: both answered in arrival order
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    SetHalt(b.dev, b.hw, 0x02U);
    TEST_ASSERT(!b.hw.ep2_out.inflight);
    ClearHalt(b.dev, b.hw, 0x02U);
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, VENDOR_ID}));
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, PRODUCT_ID}));
    Run(b.dap);
    b.DrainIn();
    TEST_ASSERT(b.hw.ep1_in.transfers.size() == 2U);
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.transfers[0], "XRobot") &&
                IsInfoString(b.hw.ep1_in.transfers[1], "DAPLinkV1"));
    TEST_ASSERT(b.hw.ep2_out.inflight);
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, VENDOR_ID}));
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }

  // 未绑定时 Step 没有工作，也不碰端点 / Unbound, Step has no work and touches no
  // endpoint
  {
    V1Bench b;
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.hw.ep1_in.starts.empty() && b.swd.callers.empty());
  }
}

/// IN Configure 失败、读回 CHECK_ERR、包长不是 64、两个 v1 同一组端点 / IN Configure
/// fails, read-back CHECK_ERR, a packet that is not 64, two v1 on the same endpoints
void TestV1BindFailure()
{
  {
    V1Bench b;
    b.hw.ep1_in.configure_result = ErrorCode::FAILED;
    b.dev.Init(false);
    b.dev.Reset();
    Refused(b.dev, b.hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep1_in.configures == 0U && b.hw.ep2_out.configures == 0U);
    TEST_ASSERT(b.hw.ep1_in.closes == 0U && b.hw.ep2_out.starts.empty());
    b.hw.ep1_in.configure_result = ErrorCode::OK;
    SetConfiguration(b.dev, b.hw, 1U);
    b.Send(Report({INFO, VENDOR_ID}));
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.InFlight(), "XRobot"));
  }
  {
    V1Bench b;
    b.dev.Init(false);
    b.dev.Reset();
    b.hw.ep2_out.shrink_after = b.hw.ep2_out.limit_calls + 1;
    Refused(b.dev, b.hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep2_out.MaxPacketSize() == 32U && b.hw.ep2_out.closes == 1U);
    TEST_ASSERT(b.hw.ep1_in.closes == 1U && b.hw.ep2_out.starts.empty());
    b.hw.ep2_out.shrink_after = -1;
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.hw.ep2_out.inflight);
  }
  // 后端只给 32 字节包：报告不是一个包，描述符写不出 / The backend gives 32-byte
  // packets only: a report would not be one packet, so no descriptor is written
  {
    V1Bench b;
    b.hw.ep1_in.shrink_after = 0;
    b.dev.Init(false);
    b.dev.Reset();
    Refused(b.dev, b.hw, Make(0x80U, 6U, 0x0200U, 0U, 255U));
    Refused(b.dev, b.hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(b.hw.ep1_in.configures == 0U);
  }
  {
    Hw hw;
    FakeSwd swd;
    Dap1 first(EPNumber::EP1, EPNumber::EP2, swd);
    Dap1 second(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&first, &second}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && hw.ep2_out.closes == 1U);
    TEST_ASSERT(hw.ep2_out.starts.empty() && swd.callers.empty());
  }
}

/**
 * 带在途请求解绑：IN 一个在途一个排队，两个报告在环里（OUT 没有接收），Step 拿着一个已
 * 执行、等 IN 槽的响应。四种解绑。Step 交回作废的槽；同一配置再设时绑定只能先挂上零个
 * 接收，Step 交回之后由 OnService 补上。旧会话的响应一个不发。
 * Unbind with requests in flight: one IN in flight and one queued, two reports in the
 * ring (OUT has no receive), and Step holding an executed response that waits for an IN
 * slot. Four ways to unbind. Step hands the stale slots back; when the same
 * configuration is set again the bind can arm no receive at first, and OnService arms
 * them after Step handed the slots back. No response of the old session is sent.
 */
void TestV1UnbindInFlight()
{
  for (int how = 0; how < 4; ++how)
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    TEST_ASSERT(b.dap.IsInited());
    b.Send(Report({INFO, VENDOR_ID}));
    b.Send(Report({INFO, VENDOR_ID}));
    HostOut(b.dev, b.hw.ep2_out, Report({CONNECT, SWD}));
    HostOut(b.dev, b.hw.ep2_out, Report({CONNECT, SWD}));
    TEST_ASSERT(!b.hw.ep2_out.inflight);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.swd.enters == 1U);
    const unsigned closes = b.swd.closes;
    switch (how)
    {
      case 0:
        SetConfiguration(b.dev, b.hw, 0U);
        break;
      case 1:
        b.dev.Reset();
        break;
      case 2:
        SetConfiguration(b.dev, b.hw, 1U);
        // 两个 OUT 槽都作废、仍在 Step 手里：一个接收也挂不上 / Both OUT slots are stale
        // and still with Step: not a single receive can be armed
        TEST_ASSERT(!b.hw.ep2_out.inflight);
        break;
      default:
        b.dev.Deinit(false);
        break;
    }
    TEST_ASSERT(b.hw.ep1_in.stops == 1U && b.hw.ep1_in.closes == 1U);
    TEST_ASSERT(b.hw.ep2_out.stops == 0U && b.hw.ep2_out.closes == 1U);
    TEST_ASSERT(b.dap.IsInited() == (how == 2));
    Run(b.dap);
    TEST_ASSERT(b.swd.enters == 1U && b.swd.closes == closes + 1U);
    if (how != 2)
    {
      if (how == 3)
      {
        b.dev.Init(false);
      }
      if (how != 0)
      {
        b.dev.Reset();
        ControlNone(b.dev, b.hw, Make(0x00U, 5U, 7U, 0U, 0U));
      }
      SetConfiguration(b.dev, b.hw, 1U);
    }
    TEST_ASSERT(b.hw.ep1_in.starts.size() == 1U && b.hw.ep1_in.transfers.empty());
    TEST_ASSERT(b.hw.ep2_out.inflight);
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, PRODUCT_ID}));
    TEST_ASSERT(b.hw.ep2_out.inflight);
    b.Send(Report({INFO, VENDOR_ID}));
    b.DrainIn();
    TEST_ASSERT(b.hw.ep1_in.transfers.size() == 2U);
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.transfers[0], "DAPLinkV1") &&
                IsInfoString(b.hw.ep1_in.transfers[1], "XRobot"));
    BothInSlotsFree(b.hw.ep1_in);
  }

  // 延时执行中重新绑定：响应不进新绑定 / Rebound while a delay executes: the response
  // does not reach the new binding
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    HostOut(b.dev, b.hw.ep2_out, Report({DELAY, 0xFFU, 0xFFU}));
    std::atomic<bool> returned{false};
    std::thread step(
        [&]
        {
          (void)b.dap.Step(1000);
          returned.store(true);
        });
    TEST_ASSERT(WaitUntil([&] { return b.swd.clock_calls.load() != 0U; }));
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(!returned.load());
    step.join();
    Run(b.dap);
    TEST_ASSERT(b.hw.ep1_in.starts.empty());
    b.Send(Report({INFO, VENDOR_ID}));
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.InFlight(), "XRobot"));
    InDone(b.dev, b.hw.ep1_in);
    BothInSlotsFree(b.hw.ep1_in);
  }

  // SWD 只归 Step 线程 / SWD belongs to the Step thread
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    SetConfiguration(b.dev, b.hw, 0U);
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(b.swd.callers.empty());
    HostOut(b.dev, b.hw.ep2_out, Report({CONNECT, SWD}));
    std::thread first([&] { Run(b.dap); });
    const std::thread::id first_id = first.get_id();
    first.join();
    TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == CONNECT);
    TEST_ASSERT(b.hw.ep1_in.start_threads.back() == first_id);
    TEST_ASSERT(b.swd.enters == 1U && b.swd.closes == 1U);
    SetConfiguration(b.dev, b.hw, 0U);
    std::thread second([&] { Run(b.dap); });
    second.join();
    TEST_ASSERT(b.swd.closes == 2U);
    for (const auto& id : b.swd.callers)
    {
      TEST_ASSERT(id != std::this_thread::get_id());
    }
  }
}

/**
 * Step 在自己的线程里提交，中断线程完成 IN、送报告；第二遍每 23 轮在 owner 里重新绑定。
 * 第一遍响应与报告一一对应；第二遍只检查响应都合法，之后两个 OUT 槽、两个 IN 槽都在。
 * Step submits from its own thread while the interrupt thread completes IN and sends
 * reports; in the second pass it rebinds inside the owner every 23 rounds. In the first
 * pass the responses match the reports one by one; in the second only that every
 * response is well formed, and afterwards both OUT and both IN slots are there.
 */
void TestV1Threads()
{
  for (int variant = 0; variant < 2; ++variant)
  {
    V1Bench b;
    Enumerate(b.dev, b.hw);
    const Bytes reports[] = {Report({INFO, VENDOR_ID}), Report({INFO, PRODUCT_ID}),
                             Report({DELAY, 1U, 0U})};
    constexpr size_t COUNT = 600U;
    size_t sent = 0;  // 只在 owner 中 / Owner only
    size_t steps = 0;
    size_t rebinds = 0;
    std::atomic<bool> done{false};
    std::atomic<bool> stop{false};

    auto irq = [&](bool isr)
    {
      ++steps;
      if (b.hw.in0.inflight)
      {
        b.hw.in0.Done(isr, 0U);
      }
      if (b.hw.ep1_in.inflight)
      {
        b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
      }
      if (b.hw.ep2_out.inflight && sent < COUNT)
      {
        b.hw.ep2_out.HostSends(isr, reports[sent % 3U]);
        ++sent;
      }
      if (variant == 1 && steps % 23U == 0U && rebinds < 100U)
      {
        b.dev.HwSetup(isr, Make(0x00U, 9U, 1U, 0U, 0U));
        if (++rebinds == 100U)
        {
          done.store(true, std::memory_order_release);
        }
      }
    };
    std::thread step(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            (void)b.dap.Step(1);
          }
        });
    std::thread interrupt(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            b.dev.Irq(irq);
            std::this_thread::sleep_for(std::chrono::microseconds(20));
          }
        });
    if (variant == 0)
    {
      TEST_ASSERT(
          WaitUntil([&] { return b.hw.ep1_in.transfer_count.load() >= COUNT; }, 120));
    }
    else
    {
      TEST_ASSERT(WaitUntil([&] { return done.load(); }, 120));
    }
    stop.store(true, std::memory_order_release);
    step.join();
    interrupt.join();
    if (b.hw.in0.inflight)
    {
      InDone(b.dev, b.hw.in0);
    }
    Run(b.dap);
    b.DrainIn();

    if (variant == 0)
    {
      TEST_ASSERT(b.hw.ep1_in.transfers.size() == COUNT);
      for (size_t i = 0; i < COUNT; ++i)
      {
        const Bytes& response = b.hw.ep1_in.transfers[i];
        TEST_ASSERT(i % 3U == 0U   ? IsInfoString(response, "XRobot")
                    : i % 3U == 1U ? IsInfoString(response, "DAPLinkV1")
                                   : response[0] == DELAY && response[1] == 0U);
      }
    }
    else
    {
      for (const Bytes& response : b.hw.ep1_in.transfers)
      {
        TEST_ASSERT(IsInfoString(response, "XRobot") ||
                    IsInfoString(response, "DAPLinkV1") ||
                    (response[0] == DELAY && response[1] == 0U));
      }
      TEST_ASSERT(b.hw.ep1_in.transfers.size() > 100U);
    }
    BothInSlotsFree(b.hw.ep1_in);
    TEST_ASSERT(b.hw.ep2_out.inflight);
    HostOut(b.dev, b.hw.ep2_out, Report({INFO, VENDOR_ID}));
    TEST_ASSERT(b.hw.ep2_out.inflight);
    Run(b.dap);
    TEST_ASSERT(IsInfoString(b.hw.ep1_in.InFlight(), "XRobot"));
  }
}

/**
 * @brief DAP v2 在默认、1、3、8 个槽下的命令池满反压 / DAP v2 backpressure with the
 *        command pool full, with the default, 1, 3 and 8 slots
 * @note Step 不跑：四条命令进命令池，之后每个 OUT 槽留住一个包，全部留住时主机被 NAK。
 *       Step 跑完后全部按序应答，所有槽重新接收；HALT 再清除后所有槽仍在收；带着留住的
 *       槽重新绑定，槽全部交回。
 *       With Step not running four commands enter the command pool, then every OUT slot
 *       holds one packet and the host is NAKed once all are held. After Step ran every
 *       command is answered in order and every slot receives again; after a halt and its
 *       clear all slots still receive; a rebind with slots held gives them all back.
 */
void TestV2SlotCounts()
{
  for (uint8_t slots : SLOT_COUNTS)
  {
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 2048U, slots);
    Enumerate(b.dev, b.hw);
    for (int round = 0; round < 2; ++round)
    {
      std::vector<size_t> expected;
      for (size_t guard = 0; b.hw.ep2_out.inflight; ++guard)
      {
        TEST_ASSERT(guard < 32U);
        const uint8_t id = (guard % 2U == 0U) ? PACKET_COUNT_ID : PACKET_SIZE_ID;
        HostOut(b.dev, b.hw.ep2_out, {INFO, id});
        expected.push_back(id == PACKET_COUNT_ID ? 3U : 4U);
      }
      TEST_ASSERT(expected.size() == 4U + SlotsOf(slots));
      if (round == 1)
      {
        // 带着留住的槽重新绑定：旧会话的命令丢弃 / Rebound with slots held: the old
        // session's commands are dropped
        SetConfiguration(b.dev, b.hw, 1U);
        Run(b.dap);
        TEST_ASSERT(AllReceiving(b.hw.ep2_out));
        b.Send({INFO, PACKET_COUNT_ID});
        TEST_ASSERT(b.hw.ep1_in.InFlight() == (Bytes{INFO, 1U, 0x04U}));
        break;
      }
      Run(b.dap);
      b.DrainIn();
      const auto responses = Responses(b.hw.ep1_in);
      TEST_ASSERT(responses.size() == expected.size());
      for (size_t i = 0; i < expected.size(); ++i)
      {
        TEST_ASSERT(responses[i].size() == expected[i]);
      }
      TEST_ASSERT(AllReceiving(b.hw.ep2_out));
      b.hw.ep1_in.transfers.clear();

      // 主机 HALT 数据 OUT：每个接收以 ABORTED 结束并在回调里重挂，清除后全部在收。
      // The host halts data OUT: every receive ends ABORTED and is armed again in the
      // callback; after the clear all of them receive.
      SetHalt(b.dev, b.hw, 0x02U);
      ClearHalt(b.dev, b.hw, 0x02U);
      TEST_ASSERT(AllReceiving(b.hw.ep2_out));
    }
  }
}

/**
 * @brief DAP v1 在默认、1、3、8 个槽下的反压 / DAP v1 backpressure with the default, 1,
 *        3 and 8 slots
 * @note Step 不跑时每个 OUT 槽借出一个报告，全部借出时主机被 NAK；Step 跑完后按到达
 *       顺序应答，所有槽重新接收。
 *       With Step not running every OUT slot lends one report and the host is NAKed once
 *       all are lent; after Step ran they are answered in arrival order and every slot
 *       receives again.
 */
void TestV1SlotCounts()
{
  for (uint8_t slots : SLOT_COUNTS)
  {
    V1Bench b(Speed::FULL, slots);
    Enumerate(b.dev, b.hw);
    TEST_ASSERT(AllReceiving(b.hw.ep2_out));
    size_t reports = 0;
    for (; b.hw.ep2_out.inflight; ++reports)
    {
      TEST_ASSERT(reports < 32U);
      HostOut(b.dev, b.hw.ep2_out,
              Report({INFO, reports % 2U == 0U ? VENDOR_ID : PRODUCT_ID}));
    }
    TEST_ASSERT(reports == SlotsOf(slots));
    Run(b.dap);
    b.DrainIn();
    TEST_ASSERT(b.hw.ep1_in.transfers.size() == reports);
    for (size_t i = 0; i < reports; ++i)
    {
      TEST_ASSERT(
          IsInfoString(b.hw.ep1_in.transfers[i], i % 2U == 0U ? "XRobot" : "DAPLinkV1"));
    }
    TEST_ASSERT(AllReceiving(b.hw.ep2_out));
    // HALT 再清除：所有槽仍在收 / A halt and its clear: every slot still receives
    SetHalt(b.dev, b.hw, 0x02U);
    ClearHalt(b.dev, b.hw, 0x02U);
    TEST_ASSERT(AllReceiving(b.hw.ep2_out));
  }
}

/// 发送一次 DAP 命令并取回唯一 IN 响应包 / Send one DAP command and collect the single IN
/// response packet
template <typename Bench>
Bytes ExchangeDapCmd(Bench& b, Bytes req, bool pad_to_64)
{
  if (pad_to_64 && req.size() < 64U)
  {
    req.resize(64U, 0U);
  }
  b.Send(req);
  TEST_ASSERT(b.hw.ep1_in.inflight);
  const Bytes resp = b.hw.ep1_in.InFlight();
  b.DrainIn();
  TEST_ASSERT(b.hw.ep2_out.inflight);
  return resp;
}

void AppendLe32(Bytes& out, uint32_t value)
{
  out.push_back(static_cast<uint8_t>(value & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFU));
}

uint32_t ReadLe32(const Bytes& buf, size_t off)
{
  TEST_ASSERT(off + 4U <= buf.size());
  return static_cast<uint32_t>(buf[off]) | (static_cast<uint32_t>(buf[off + 1U]) << 8) |
         (static_cast<uint32_t>(buf[off + 2U]) << 16) |
         (static_cast<uint32_t>(buf[off + 3U]) << 24);
}

/// 经 JtagGeneralGPIO + JtagTarget 测 DAP v1/v2 的完整 JTAG 路径 / Full JTAG protocol
/// path for DAP v1/v2 over JtagGeneralGPIO and pin-level JtagTarget
template <typename Bench>
void RunDapJtagSuite(bool pad_to_64)
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  constexpr uint8_t CAPABILITIES = static_cast<uint8_t>(InfoId::CAPABILITIES);
  constexpr uint8_t DISCONNECT = static_cast<uint8_t>(CommandId::DISCONNECT);
  constexpr uint8_t TRANSFER_CONFIGURE =
      static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE);
  constexpr uint8_t WRITE_ABORT = static_cast<uint8_t>(CommandId::WRITE_ABORT);
  constexpr uint8_t SWJ_CLOCK = static_cast<uint8_t>(CommandId::SWJ_CLOCK);
  constexpr uint8_t JTAG_SEQUENCE = static_cast<uint8_t>(CommandId::JTAG_SEQUENCE);
  constexpr uint8_t JTAG_CONFIGURE = static_cast<uint8_t>(CommandId::JTAG_CONFIGURE);
  constexpr uint8_t JTAG_IDCODE = static_cast<uint8_t>(CommandId::JTAG_IDCODE);
  constexpr uint8_t JTAG_PORT = static_cast<uint8_t>(Port::JTAG);

  // 1. 未绑定 JTAG 前 CAPABILITIES 不含 JTAG 位；绑定后置位 / CAPABILITIES reports
  // DAP_CAP_JTAG only when SetJtag is attached
  JSim::JtagTarget target({
      JSim::JtagTapSpec{5U, 0x1BA00477U, 0x01U, false},
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
      JSim::JtagTapSpec{4U, 0x2BA00477U, LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE,
                        false},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      jtag(tck, tms, tdi, tdo, 0U);

  Bench b;
  Enumerate(b.dev, b.hw);

  Bytes caps = ExchangeDapCmd(b, {INFO, CAPABILITIES}, pad_to_64);
  TEST_ASSERT(caps[0] == INFO && caps[1] == 1U && (caps[2] & DDef::DAP_CAP_JTAG) == 0U &&
              (caps[2] & DDef::DAP_CAP_SWD) != 0U);

  b.dap.SetJtag(&jtag);
  caps = ExchangeDapCmd(b, {INFO, CAPABILITIES}, pad_to_64);
  TEST_ASSERT(caps[0] == INFO && caps[1] == 1U && (caps[2] & DDef::DAP_CAP_JTAG) != 0U);

  // 2. CONNECT(JTAG) + SWJ_CLOCK + 3-TAP CONFIGURE + IDCODE（含 5-bit 0x01 回退与越界）/
  // CONNECT(JTAG), SWJ_CLOCK, 3-TAP CONFIGURE and IDCODE (incl. 5-bit 0x01 &
  // out-of-range)
  const Bytes conn = ExchangeDapCmd(b, {CONNECT, JTAG_PORT}, pad_to_64);
  TEST_ASSERT(conn[0] == CONNECT && conn[1] == JTAG_PORT);

  Bytes clk_req{SWJ_CLOCK};
  AppendLe32(clk_req, 1'000'000U);
  const Bytes clk_resp = ExchangeDapCmd(b, clk_req, pad_to_64);
  TEST_ASSERT(clk_resp[0] == SWJ_CLOCK && clk_resp[1] == 0U);

  const Bytes cfg_resp = ExchangeDapCmd(b, {JTAG_CONFIGURE, 3U, 5U, 4U, 4U}, pad_to_64);
  TEST_ASSERT(cfg_resp[0] == JTAG_CONFIGURE && cfg_resp[1] == 0U);

  const Bytes id0 = ExchangeDapCmd(b, {JTAG_IDCODE, 0U}, pad_to_64);
  TEST_ASSERT(id0[0] == JTAG_IDCODE && id0[1] == 0U && ReadLe32(id0, 2U) == 0x1BA00477U);

  const Bytes id1 = ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, pad_to_64);
  TEST_ASSERT(id1[0] == JTAG_IDCODE && id1[1] == 0U &&
              ReadLe32(id1, 2U) == JSim::JtagDebugPort::JTAG_DP_IDCODE);

  const Bytes id2 = ExchangeDapCmd(b, {JTAG_IDCODE, 2U}, pad_to_64);
  TEST_ASSERT(id2[0] == JTAG_IDCODE && id2[1] == 0U && ReadLe32(id2, 2U) == 0x2BA00477U);

  const Bytes id3 = ExchangeDapCmd(b, {JTAG_IDCODE, 3U}, pad_to_64);
  TEST_ASSERT(id3[0] == JTAG_IDCODE && id3[1] == 0xFFU);

  // 3. JTAG_SEQUENCE（含 TMS=1、count=0->64、TDO 采集，并故意停在非 IDLE 状态）紧跟
  //    DAP_TRANSFER / JTAG_SEQUENCE (TMS=1, count=0->64, TDO capture, ending off-idle)
  //    followed directly by DAP_TRANSFER
  {
    Bytes jseq_long{
        JTAG_SEQUENCE,
        2U,
        static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TMS | 5U),
        0x00U,
        static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TDO | 0U),
        0xAAU,
        0x55U,
        0x12U,
        0x34U,
        0x56U,
        0x78U,
        0x9AU,
        0xBCU,
    };
    const unsigned edges_before = target.wire.tck_rising_edges;
    const Bytes jseq_long_resp = ExchangeDapCmd(b, jseq_long, pad_to_64);
    TEST_ASSERT(jseq_long_resp[0] == JTAG_SEQUENCE && jseq_long_resp[1] == 0U);
    if (!pad_to_64)
    {
      TEST_ASSERT(jseq_long_resp.size() == 2U + 8U);
    }
    TEST_ASSERT(target.wire.tck_rising_edges == edges_before + 69U);
  }

  // 把目标停到 SHIFT_DR 并在该状态下通过 JTAG_SEQUENCE 采出 TAP0 的 IDCODE / Leave TAP
  // at SHIFT_DR while capturing TAP0 IDCODE via JTAG_SEQUENCE
  {
    Bytes cap_seq{
        JTAG_SEQUENCE,
        4U,
        static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TMS | 5U),
        0x00U,  // -> TEST_LOGIC_RESET (IR=IDCODE)
        0x01U,
        0x00U,  // 1 cycle TMS=0 -> RUN_TEST_IDLE
        static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TMS | 1U),
        0x00U,  // 1 cycle TMS=1 -> SELECT_DR_SCAN
        0x02U,
        0x00U,  // 2 cycles TMS=0 -> CAPTURE_DR -> SHIFT_DR
    };
    const Bytes cap_enter = ExchangeDapCmd(b, cap_seq, pad_to_64);
    TEST_ASSERT(cap_enter[0] == JTAG_SEQUENCE && cap_enter[1] == 0U);
    TEST_ASSERT(target.wire.State() == LibXR::Debug::TapState::SHIFT_DR);

    Bytes cap_tdo{
        JTAG_SEQUENCE, 1U,    static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TDO | 32U),
        0x00U,         0x00U, 0x00U,
        0x00U,
    };
    const Bytes cap_resp = ExchangeDapCmd(b, cap_tdo, pad_to_64);
    TEST_ASSERT(cap_resp[0] == JTAG_SEQUENCE && cap_resp[1] == 0U);
    TEST_ASSERT(ReadLe32(cap_resp, 2U) == 0x1BA00477U);
    TEST_ASSERT(target.wire.State() == LibXR::Debug::TapState::SHIFT_DR);
  }

  // 此时硬件 TAP 还在 SHIFT_DR！紧接着做 DAP_TRANSFER（DP 上电写 + 读 CTRL/STAT）必须能
  // 先安全回到 IDLE 再读写 / Target is still at SHIFT_DR; immediate DAP_TRANSFER must
  // resync and access TAP1 DP CTRL/STAT cleanly
  {
    Bytes xfer{TRANSFER, 1U, 2U};
    xfer.push_back(DDef::DAP_TRANSFER_A2);  // DP write CTRL/STAT
    AppendLe32(xfer, 0x50000000U);
    xfer.push_back(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2);  // DP read CTRL/STAT
    const Bytes xresp = ExchangeDapCmd(b, xfer, pad_to_64);
    TEST_ASSERT(xresp[0] == TRANSFER && xresp[1] == 2U &&
                xresp[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT((ReadLe32(xresp, 3U) & 0xF0000000U) == 0xF0000000U);
    TEST_ASSERT(target.wire.protocol_errors == 0U);
  }

  // 4. JTAG 模式下发送 SWJ_SEQUENCE：必须走 jtag_ 而非 swd_，且之后紧跟的 TRANSFER 正常 /
  // SWJ_SEQUENCE in JTAG mode must drive jtag_ (not swd_) and keep TAP state coherent
  {
    const unsigned swd_seqs_before = b.swd.sequences;
    const unsigned tck_before = target.wire.tck_rising_edges;
    // 7 位 LSB-first: 1,1,1,1,1,0,1 (0x5FU) -> TLR -> RTI -> SELECT_DR_SCAN
    const Bytes swj_resp = ExchangeDapCmd(b, {SWJ_SEQUENCE, 7U, 0x5FU}, pad_to_64);
    TEST_ASSERT(swj_resp[0] == SWJ_SEQUENCE && swj_resp[1] == 0U);
    TEST_ASSERT(b.swd.sequences == swd_seqs_before);
    TEST_ASSERT(target.wire.tck_rising_edges == tck_before + 7U);
    TEST_ASSERT(target.wire.State() == LibXR::Debug::TapState::SELECT_DR_SCAN);
  }

  // 5. 经 DAP_TRANSFER 读写 SRAM 与读取 CPUID / DAP_TRANSFER SRAM write-read and CPUID
  {
    Bytes xfer{TRANSFER, 1U, 6U};
    xfer.push_back(DDef::DAP_TRANSFER_A3);  // DP write SELECT = 0
    AppendLe32(xfer, 0x00000000U);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP);  // AP write CSW = 0x23000012 (word + inc)
    AppendLe32(xfer, 0x23000012U);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);  // AP write TAR
    AppendLe32(xfer, 0x20000100U);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A3 |
                   DDef::DAP_TRANSFER_A2);  // AP write DRW
    AppendLe32(xfer, 0xCAFEBABEU);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);  // AP write TAR
    AppendLe32(xfer, 0x20000100U);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                   DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2);  // AP read DRW
    const Bytes xresp = ExchangeDapCmd(b, xfer, pad_to_64);
    TEST_ASSERT(xresp[0] == TRANSFER && xresp[1] == 6U &&
                xresp[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(xresp, 3U) == 0xCAFEBABEU);
  }

  {
    Bytes xfer{TRANSFER, 1U, 2U};
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);  // AP write TAR
    AppendLe32(xfer, JSim::TargetMemory::CPUID);
    xfer.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                   DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2);  // AP read DRW
    const Bytes xresp = ExchangeDapCmd(b, xfer, pad_to_64);
    TEST_ASSERT(xresp[0] == TRANSFER && xresp[1] == 2U &&
                xresp[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(xresp, 3U) == 0x410FC241U);
  }

  // 6. MATCH_MASK 与 MATCH_VALUE（不匹配返回 MISMATCH，匹配返回 OK）/ MATCH_MASK &
  // MATCH_VALUE
  {
    const Bytes cfg =
        ExchangeDapCmd(b, {TRANSFER_CONFIGURE, 2U, 8U, 0U, 4U, 0U}, pad_to_64);
    TEST_ASSERT(cfg[0] == TRANSFER_CONFIGURE && cfg[1] == 0U);

    Bytes mismatch_req{TRANSFER, 1U, 2U};
    mismatch_req.push_back(DDef::DAP_TRANSFER_MATCH_MASK);
    AppendLe32(mismatch_req, 0x0000FFFFU);
    mismatch_req.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                           DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2 |
                           DDef::DAP_TRANSFER_MATCH_VALUE);
    AppendLe32(mismatch_req, 0x0000DEADU);
    const Bytes mismatch_resp = ExchangeDapCmd(b, mismatch_req, pad_to_64);
    TEST_ASSERT(mismatch_resp[0] == TRANSFER &&
                mismatch_resp[2] ==
                    (DDef::DAP_TRANSFER_OK | DDef::DAP_TRANSFER_MISMATCH));

    // TAR 因 CSW auto-inc 前进了 4 字节，先设回 CPUID 再测匹配成功 / Reset TAR to CPUID
    Bytes match_req{TRANSFER, 1U, 3U};
    match_req.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);
    AppendLe32(match_req, JSim::TargetMemory::CPUID);
    match_req.push_back(DDef::DAP_TRANSFER_MATCH_MASK);
    AppendLe32(match_req, 0x0000FFFFU);
    match_req.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                        DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2 |
                        DDef::DAP_TRANSFER_MATCH_VALUE);
    AppendLe32(match_req, 0x0000C241U);
    const Bytes match_resp = ExchangeDapCmd(b, match_req, pad_to_64);
    TEST_ASSERT(match_resp[0] == TRANSFER && match_resp[1] == 3U &&
                match_resp[2] == DDef::DAP_TRANSFER_OK);
  }

  // 7. WAIT 重试成功 + 重试耗尽 -> WRITE_ABORT 恢复 + 总线错误置 STICKYERR 与 W1C 清除 /
  // WAIT retry recovery, WRITE_ABORT after WAIT exhaustion, bus error STICKYERR + W1C
  {
    TEST_ASSERT(
        ExchangeDapCmd(b, {TRANSFER_CONFIGURE, 0U, 4U, 0U, 0U, 0U}, pad_to_64)[1] == 0U);
    target.dp.inject_wait = 3U;
    Bytes read_ram{TRANSFER, 1U, 2U};
    read_ram.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);
    AppendLe32(read_ram, 0x20000100U);
    read_ram.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                       DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2);
    const Bytes r_ok = ExchangeDapCmd(b, read_ram, pad_to_64);
    TEST_ASSERT(r_ok[0] == TRANSFER && r_ok[1] == 2U && r_ok[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(r_ok, 3U) == 0xCAFEBABEU);
    TEST_ASSERT(target.dp.inject_wait == 0U);

    // 等待重试耗尽后发 WRITE_ABORT 清挂起请求 / Exhaust wait retries then WRITE_ABORT
    TEST_ASSERT(
        ExchangeDapCmd(b, {TRANSFER_CONFIGURE, 0U, 1U, 0U, 0U, 0U}, pad_to_64)[1] == 0U);
    target.dp.inject_wait = 10U;
    const Bytes r_wait = ExchangeDapCmd(b, read_ram, pad_to_64);
    TEST_ASSERT(r_wait[0] == TRANSFER && r_wait[2] == DDef::DAP_TRANSFER_WAIT);

    Bytes abort_req{WRITE_ABORT, 1U};
    AppendLe32(abort_req, 0x00000001U);  // DAPABORT
    TEST_ASSERT(ExchangeDapCmd(b, abort_req, pad_to_64)[1] == 0U);
    TEST_ASSERT(target.dp.inject_wait == 0U);

    const Bytes r_after_abort = ExchangeDapCmd(b, read_ram, pad_to_64);
    TEST_ASSERT(r_after_abort[0] == TRANSFER &&
                r_after_abort[2] == DDef::DAP_TRANSFER_OK &&
                ReadLe32(r_after_abort, 3U) == 0xCAFEBABEU);

    // 写只读 Flash 地址引发总线错误 -> CTRL/STAT.STICKYERR 置位 -> W1C 清除后恢复 /
    // Writing read-only flash sets STICKYERR; W1C CTRL/STAT clears it
    Bytes fault_req{TRANSFER, 1U, 3U};
    fault_req.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);
    AppendLe32(fault_req, 0x08000000U);
    fault_req.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A3 |
                        DDef::DAP_TRANSFER_A2);
    AppendLe32(fault_req, 0x11223344U);
    fault_req.push_back(DDef::DAP_TRANSFER_RNW |
                        DDef::DAP_TRANSFER_A2);  // read CTRL/STAT
    const Bytes f_resp = ExchangeDapCmd(b, fault_req, pad_to_64);
    TEST_ASSERT(f_resp[0] == TRANSFER && f_resp[1] == 3U &&
                f_resp[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT((ReadLe32(f_resp, 3U) & JSim::JtagDebugPort::STICKYERR) != 0U);

    Bytes clear_err{TRANSFER, 1U, 2U};
    clear_err.push_back(DDef::DAP_TRANSFER_A2);
    AppendLe32(clear_err, 0x50000000U | JSim::JtagDebugPort::STICKYERR);
    clear_err.push_back(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2);
    const Bytes c_resp = ExchangeDapCmd(b, clear_err, pad_to_64);
    TEST_ASSERT(c_resp[0] == TRANSFER && c_resp[1] == 2U &&
                c_resp[2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT((ReadLe32(c_resp, 3U) & JSim::JtagDebugPort::STICKYERR) == 0U);
  }

  // 8. TRANSFER_BLOCK 多字连续写入与回读（8 字 = 36 字节，适配 v1 64 字节报告和 v2）/
  // TRANSFER_BLOCK multi-word SRAM write & read (8 words fits v1 64-byte report and v2)
  {
    Bytes set_tar{TRANSFER, 1U, 1U};
    set_tar.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);
    AppendLe32(set_tar, 0x20000200U);
    TEST_ASSERT(ExchangeDapCmd(b, set_tar, pad_to_64)[2] == DDef::DAP_TRANSFER_OK);

    Bytes blk_w{TRANSFER_BLOCK, 1U, 8U, 0U,
                DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2};
    for (uint32_t i = 0; i < 8U; ++i)
    {
      AppendLe32(blk_w, 0xA1000000U + i);
    }
    const Bytes bw_resp = ExchangeDapCmd(b, blk_w, pad_to_64);
    TEST_ASSERT(bw_resp[0] == TRANSFER_BLOCK && (bw_resp[1] | (bw_resp[2] << 8)) == 8U &&
                bw_resp[3] == DDef::DAP_TRANSFER_OK);

    TEST_ASSERT(ExchangeDapCmd(b, set_tar, pad_to_64)[2] == DDef::DAP_TRANSFER_OK);
    const Bytes blk_r =
        ExchangeDapCmd(b,
                       {TRANSFER_BLOCK, 1U, 8U, 0U,
                        DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                            DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2},
                       pad_to_64);
    TEST_ASSERT(blk_r[0] == TRANSFER_BLOCK && (blk_r[1] | (blk_r[2] << 8)) == 8U &&
                blk_r[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(blk_r, 4U + 4U * i) == 0xA1000000U + i);
    }
  }

  // 9. DISCONNECT + 第二次 CONNECT(JTAG) 会话状态复位校验 + USB 重绑 /
  // DISCONNECT, second CONNECT(JTAG) state reset check, and USB rebind
  {
    const Bytes disc = ExchangeDapCmd(b, {DISCONNECT}, pad_to_64);
    TEST_ASSERT(disc[0] == DISCONNECT && disc[1] == 0U);
    TEST_ASSERT(ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, pad_to_64)[1] == 0xFFU);

    // 重连 JTAG 后链状态应被清空，重新 CONFIGURE 前 IDCODE 应报错 / Re-connecting JTAG
    // resets the configured chain until JTAG_CONFIGURE runs again
    TEST_ASSERT(ExchangeDapCmd(b, {CONNECT, JTAG_PORT}, pad_to_64)[1] == JTAG_PORT);
    TEST_ASSERT(ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, pad_to_64)[1] == 0xFFU);
    TEST_ASSERT(ExchangeDapCmd(b, {JTAG_CONFIGURE, 3U, 5U, 4U, 4U}, pad_to_64)[1] == 0U);
    TEST_ASSERT(ReadLe32(ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, pad_to_64), 2U) ==
                JSim::JtagDebugPort::JTAG_DP_IDCODE);

    // USB 解绑重绑：重绑后再次 JTAG 连接与传输 / USB unbind + rebind
    SetConfiguration(b.dev, b.hw, 0U);
    SetConfiguration(b.dev, b.hw, 1U);
    TEST_ASSERT(ExchangeDapCmd(b, {CONNECT, JTAG_PORT}, pad_to_64)[1] == JTAG_PORT);
    TEST_ASSERT(ExchangeDapCmd(b, {JTAG_CONFIGURE, 3U, 5U, 4U, 4U}, pad_to_64)[1] == 0U);
    TEST_ASSERT(ReadLe32(ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, pad_to_64), 2U) ==
                JSim::JtagDebugPort::JTAG_DP_IDCODE);
  }

  TEST_ASSERT(target.wire.protocol_errors == 0U);
}

void TestV1Jtag() { RunDapJtagSuite<V1Bench>(true); }
void TestV2Jtag() { RunDapJtagSuite<V2Bench>(false); }

/**
 * @brief CommandLengthHook：单包与多包厂商命令拼装、批命令混排 0x80..0x9F、无钩子
 *        拒绝与非法长度（0 或超界）拒绝 / CommandLengthHook: single/multi-packet
 *        vendor framing, batch interleaving of 0x80..0x9F, rejection without hook and
 *        rejection of invalid lengths (0 or > avail)
 */
void TestV2CommandLengthHook()
{
  struct VendorCtx
  {
    enum class LengthMode
    {
      NORMAL,
      RETURN_ZERO,
      RETURN_OVERFLOW,
    };
    LengthMode mode = LengthMode::NORMAL;
    size_t handled = 0U;
    std::vector<Bytes> seen_reqs;
  };

  // 厂商命令格式：[0x80|0x9F, payload_len, payload...]，总长 = 2 + payload_len
  // Vendor command format: [0x80|0x9F, payload_len, payload...], total = 2 + payload_len
  auto length_hook = [](void* raw, const uint8_t* req, uint16_t avail,
                        uint16_t& len) -> bool
  {
    auto* ctx = static_cast<VendorCtx*>(raw);
    if (ctx->mode == VendorCtx::LengthMode::RETURN_ZERO)
    {
      len = 0U;
      return true;
    }
    if (ctx->mode == VendorCtx::LengthMode::RETURN_OVERFLOW)
    {
      len = static_cast<uint16_t>(avail + 1U);
      return true;
    }
    if (avail < 2U)
    {
      return false;
    }
    if (req[0] != 0x80U && req[0] != 0x9FU)
    {
      return false;
    }
    const uint16_t total = static_cast<uint16_t>(2U + req[1]);
    if (avail < total)
    {
      return false;
    }
    len = total;
    return true;
  };

  auto cmd_hook = [](void* raw, const uint8_t* req, uint16_t req_len, uint8_t* resp,
                     uint16_t resp_cap, uint16_t& out_len) -> bool
  {
    if (req[0] < 0x80U || req[0] > 0x9FU)
    {
      return false;
    }
    auto* ctx = static_cast<VendorCtx*>(raw);
    ++ctx->handled;
    ctx->seen_reqs.emplace_back(req, req + req_len);
    if (resp_cap < 3U)
    {
      return false;
    }
    resp[0] = req[0];
    resp[1] = 0x00U;
    resp[2] = static_cast<uint8_t>(req_len);
    out_len = 3U;
    return true;
  };

  // 1. 整包（64B）和跨包（128B）厂商命令通过 CommandLengthHook 无 ZLP 直接成帧
  // Whole-packet (64B) and multi-packet (128B) vendor commands frame via length hook
  {
    V2Bench b;
    VendorCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx, length_hook);
    Enumerate(b.dev, b.hw);

    // 精确 64 字节厂商命令：无需 ZLP 即完成 / Exact 64-byte vendor command needs no ZLP
    Bytes v64(64U, 0x5AU);
    v64[0] = 0x80U;
    v64[1] = 62U;
    b.Send(v64);
    TEST_ASSERT(ctx.handled == 1U && ctx.seen_reqs[0] == v64);
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 1U);
    TEST_ASSERT(Responses(b.hw.ep1_in)[0] == (Bytes{0x80U, 0x00U, 64U}));

    // 128 字节厂商命令分两个 64 字节 OUT 包发送：第一包未完成，第二包完成后立即触发
    // 128-byte vendor command split into two 64B packets: waits on first, completes on
    // second
    Bytes v128(128U, 0xA5U);
    v128[0] = 0x9FU;
    v128[1] = 126U;
    HostOut(b.dev, b.hw.ep2_out, Bytes(v128.begin(), v128.begin() + 64));
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(ctx.handled == 1U);
    HostOut(b.dev, b.hw.ep2_out, Bytes(v128.begin() + 64, v128.end()));
    Run(b.dap);
    TEST_ASSERT(ctx.handled == 2U && ctx.seen_reqs[1] == v128);
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U);
    TEST_ASSERT(Responses(b.hw.ep1_in)[1] == (Bytes{0x9FU, 0x00U, 128U}));
  }

  // 2. DAP_ExecuteCommands / DAP_QueueCommands 混排标准命令与 0x80..0x9F 厂商命令
  // DAP_ExecuteCommands and DAP_QueueCommands interleaving standard and vendor commands
  {
    V2Bench b;
    VendorCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx, length_hook);
    Enumerate(b.dev, b.hw);

    const Bytes batch_exec = {
        EXECUTE, 4U,    INFO, PACKET_COUNT_ID, 0x80U, 2U, 0x11U, 0x22U, 0x9FU,
        1U,      0x33U, INFO, PACKET_COUNT_ID,
    };
    b.Send(batch_exec);
    b.DrainIn();
    TEST_ASSERT(ctx.handled == 2U);
    const Bytes expected = {
        EXECUTE, 4U, INFO, 1U, 0x04U, 0x80U, 0x00U, 4U, 0x9FU, 0x00U, 3U, INFO, 1U, 0x04U,
    };
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 1U &&
                Responses(b.hw.ep1_in)[0] == expected);

    // DAP_QueueCommands 同样支持厂商命令且按 ExecuteCommands 响应格式返回
    // DAP_QueueCommands also accepts vendor commands and answers in ExecuteCommands form
    Bytes batch_queue = batch_exec;
    batch_queue[0] = QUEUE;
    b.Send(batch_queue);
    b.DrainIn();
    TEST_ASSERT(ctx.handled == 4U);
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U &&
                Responses(b.hw.ep1_in)[1] == expected);

    // 恰好 64 字节的混排批次无需 ZLP 即可成帧 / Exact 64B mixed batch frames without ZLP
    Bytes batch64 = {EXECUTE, 2U, 0x80U, 58U};
    batch64.insert(batch64.end(), 58U, 0x77U);
    batch64.push_back(INFO);
    batch64.push_back(PACKET_COUNT_ID);
    TEST_ASSERT(batch64.size() == 64U);
    b.Send(batch64);
    b.DrainIn();
    TEST_ASSERT(ctx.handled == 5U);
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 3U &&
                Responses(b.hw.ep1_in)[2] ==
                    (Bytes{EXECUTE, 2U, 0x80U, 0x00U, 60U, INFO, 1U, 0x04U}));
  }

  // 3. 无 CommandLengthHook 时批命令含厂商命令被拒绝（返回 DAP_ERROR）
  // Without CommandLengthHook, batches containing vendor commands are rejected
  {
    V2Bench b;
    VendorCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx);  // length == nullptr
    Enumerate(b.dev, b.hw);

    const Bytes batch_exec = {EXECUTE, 2U, INFO, PACKET_COUNT_ID, 0x80U, 1U, 0xAAU};
    b.Send(batch_exec);
    b.DrainIn();
    TEST_ASSERT(ctx.handled == 0U);
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 1U &&
                Responses(b.hw.ep1_in)[0] == (Bytes{EXECUTE, 0xFFU}));

    Bytes batch_queue = batch_exec;
    batch_queue[0] = QUEUE;
    b.Send(batch_queue);
    b.DrainIn();
    TEST_ASSERT(ctx.handled == 0U);
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 2U &&
                Responses(b.hw.ep1_in)[1] == (Bytes{EXECUTE, 0xFFU}));
  }

  // 4. 长度钩子返回 len == 0 或 len > avail 时均拒绝
  // Length hook returning len == 0 or len > avail is rejected
  {
    V2Bench b;
    VendorCtx ctx;
    b.dap.SetCommandHook(cmd_hook, &ctx, length_hook);
    Enumerate(b.dev, b.hw);

    const Bytes batch = {EXECUTE, 1U, 0x80U, 1U, 0x55U};
    uint8_t resp[64] = {};
    uint16_t out_len = 0U;

    ctx.mode = VendorCtx::LengthMode::RETURN_ZERO;
    (void)b.dap.ExecuteExternal(batch.data(), static_cast<uint16_t>(batch.size()), resp,
                                sizeof(resp), out_len);
    TEST_ASSERT(out_len == 2U && resp[0] == EXECUTE && resp[1] == 0xFFU);
    TEST_ASSERT(ctx.handled == 0U);

    ctx.mode = VendorCtx::LengthMode::RETURN_OVERFLOW;
    (void)b.dap.ExecuteExternal(batch.data(), static_cast<uint16_t>(batch.size()), resp,
                                sizeof(resp), out_len);
    TEST_ASSERT(out_len == 2U && resp[0] == EXECUTE && resp[1] == 0xFFU);
    TEST_ASSERT(ctx.handled == 0U);
  }
}

/**
 * @brief SessionResetGate：返回 false 时 USB 绑定/解绑保留 SWD 状态与时钟、仅清
 *        transfer_abort_ 并照常丢弃旧 epoch USB 命令；返回 true 时照常复位
 *        SessionResetGate: false preserves SWD state/clock across USB bind/unbind while
 *        clearing transfer_abort_ and dropping stale USB commands; true resets normally
 */
void TestV2SessionResetGate()
{
  bool allow_reset = false;
  auto gate = [](void* raw) -> bool { return *static_cast<bool*>(raw); };

  V2Bench b;
  b.dap.SetSessionResetGate(gate, &allow_reset);
  Enumerate(b.dev, b.hw);
  Run(b.dap);  // 吸收初始 bind 的 SyncSession / absorb initial bind SyncSession

  // 通过 ExecuteExternal 建立 SWD 会话并设置 4 MHz 时钟
  // Establish an SWD session at 4 MHz via ExecuteExternal
  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t swj_clock_4m[] = {static_cast<uint8_t>(CommandId::SWJ_CLOCK), 0x00U,
                                  0x09U, 0x3DU, 0x00U};
  const uint8_t connect_swd[] = {CONNECT, SWD};
  TEST_ASSERT(b.dap.ExecuteExternal(swj_clock_4m, sizeof(swj_clock_4m), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 2U && resp[1] == 0x00U && b.swd.clock_hz == 4000000U);
  TEST_ASSERT(b.dap.ExecuteExternal(connect_swd, sizeof(connect_swd), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 2U && resp[1] == SWD);
  TEST_ASSERT(b.dap.GetState().debug_port == LibXR::USB::DapLinkV2Def::DebugPort::SWD);

  const unsigned closes_before = b.swd.closes;

  // 先在当前 USB 会话发一条命令但不 Step，然后解绑（同时置 transfer_abort_）
  // Queue a USB command without stepping, then unbind (also raises transfer_abort_)
  HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 8U, 0xFFU});
  SetConfiguration(b.dev, b.hw, 0U);
  Run(b.dap);

  // gate == false：旧 USB 命令被丢弃，SWD 未被 Close，端口与 4 MHz 时钟保持不变
  // gate == false: stale USB cmd dropped, SWD not closed, port and 4 MHz clock kept
  TEST_ASSERT(b.swd.sequences == 0U);
  TEST_ASSERT(b.swd.closes == closes_before);
  TEST_ASSERT(b.swd.clock_hz == 4000000U);
  TEST_ASSERT(b.dap.GetState().debug_port == LibXR::USB::DapLinkV2Def::DebugPort::SWD);

  // transfer_abort_ 已被清除：外部 TRANSFER 正常执行不被中止
  // transfer_abort_ was cleared: external TRANSFER succeeds without abort
  const uint8_t xfer_read[] = {
      TRANSFER, 0U, 1U, static_cast<uint8_t>(LibXR::USB::DapLinkV2Def::DAP_TRANSFER_RNW)};
  TEST_ASSERT(b.dap.ExecuteExternal(xfer_read, sizeof(xfer_read), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 7U && resp[0] == TRANSFER && resp[1] == 1U &&
              resp[2] == LibXR::USB::DapLinkV2Def::DAP_TRANSFER_OK);

  // 重绑且 gate 仍为 false：SWD 会话依旧保持 / Rebind with gate == false keeps session
  SetConfiguration(b.dev, b.hw, 1U);
  Run(b.dap);
  TEST_ASSERT(b.swd.closes == closes_before);
  TEST_ASSERT(b.swd.clock_hz == 4000000U);
  TEST_ASSERT(b.dap.GetState().debug_port == LibXR::USB::DapLinkV2Def::DebugPort::SWD);

  // gate 放开为 true：再次解绑后照常关闭 SWD 并恢复默认 1 MHz 与 DISABLED
  // gate == true: next unbind closes SWD and restores 1 MHz default and DISABLED
  allow_reset = true;
  SetConfiguration(b.dev, b.hw, 0U);
  Run(b.dap);
  TEST_ASSERT(b.swd.closes == closes_before + 1U);
  TEST_ASSERT(b.swd.clock_hz == 1000000U);
  TEST_ASSERT(b.dap.GetState().debug_port ==
              LibXR::USB::DapLinkV2Def::DebugPort::DISABLED);
}

/**
 * @brief WaitForWork / WakeStep / HasPendingStepCommand：空等超时、WakeStep 不误重投、
 *        consume_wake 消费令牌、cur_cmd_ 等响应槽期间状态与 IN 释放唤醒
 *        WaitForWork / WakeStep / HasPendingStepCommand: idle timeout, no spurious
 *        repost on WakeStep, consume_wake token consumption, and wake on IN slot release
 *        while cur_cmd_ is pending
 */
void TestV2WaitForWorkAndWakeStep()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);  // 落实初始会话 / Apply initial session

  // 1. 无工作时 WaitForWork(0) 和 WaitForWork(15) 均返回 TIMEOUT
  // Idle WaitForWork(0) and WaitForWork(15) return TIMEOUT
  TEST_ASSERT(!b.dap.HasPendingStepCommand());
  TEST_ASSERT(b.dap.WaitForWork(0U) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.WaitForWork(15U) == ErrorCode::TIMEOUT);

  // 2. WakeStep 不触发误 repost：无 USB 工作时唤醒后返回 TIMEOUT 且不留下多余计数
  // WakeStep without USB work returns TIMEOUT and does not repost
  b.dap.WakeStep(false);
  // WaitForWork(0, false) 在无 USB 工作时不偷走 WakeStep 令牌
  // WaitForWork(0, false) does not steal a pending WakeStep token when idle
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.WaitForWork(500U, false) == ErrorCode::TIMEOUT);
  // 令牌已被消费且未重投：consume_wake=true 的非阻塞检查返回 TIMEOUT
  // Token was consumed and not reposted: non-blocking consume_wake sees TIMEOUT
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // 2b. 线程阻塞在 WaitForWork(5000, false) 时由外部 WakeStep 立即唤醒并返回 TIMEOUT
  // Blocked WaitForWork(5000, false) wakes on external WakeStep and returns TIMEOUT
  {
    std::atomic<uint32_t> blocked_done{0U};
    std::atomic<uint32_t> blocked_res{99U};
    std::thread idle_waiter(
        [&]
        {
          const ErrorCode ec = b.dap.WaitForWork(5000U, false);
          blocked_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
          blocked_done.store(1U, std::memory_order_release);
        });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    b.dap.WakeStep(false);
    TEST_ASSERT(
        WaitUntil([&] { return blocked_done.load(std::memory_order_acquire) != 0U; }));
    idle_waiter.join();
    TEST_ASSERT(blocked_res.load(std::memory_order_acquire) ==
                static_cast<uint32_t>(ErrorCode::TIMEOUT));
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  }

  // 3. consume_wake=true 精确消费唤醒计数 / consume_wake=true consumes the wake token
  b.dap.WakeStep(false);
  TEST_ASSERT(b.dap.WaitForWork(100U, true) == ErrorCode::OK);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // 4. cur_cmd_ 等响应槽期间 HasPendingStepCommand()==true，IN 完成释放槽后通过
  //    resp_slot_wait_ 唤醒 WaitForWork 并完成执行
  // While cur_cmd_ waits for a response slot, HasPendingStepCommand() is true and IN
  // completion wakes WaitForWork via resp_slot_wait_
  for (int i = 0; i < 6; ++i)
  {
    b.Send({INFO, PACKET_COUNT_ID});
  }
  TEST_ASSERT(b.hw.ep1_in.inflight);
  // 2 个 IN 槽 + 4 个暂存槽全满，再送第 7 条命令使 Step(0) 持住 cur_cmd_ 返回 TIMEOUT
  // Both IN slots + all 4 staging slots are full; 7th command parks in cur_cmd_
  HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.HasPendingStepCommand());
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);

  // 另起线程阻塞在 WaitForWork(1000, false)，确认挂起等待后完成一次 IN 将其唤醒
  // Block in WaitForWork(1000, false), confirm armed wait, then wake via InDone
  std::atomic<uint32_t> wait_res{99U};
  std::thread waiter(
      [&]
      {
        const ErrorCode ec = b.dap.WaitForWork(1000U, false);
        wait_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
      });
  TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
  InDone(b.dev, b.hw.ep1_in);
  waiter.join();
  TEST_ASSERT(wait_res.load(std::memory_order_acquire) ==
              static_cast<uint32_t>(ErrorCode::OK));
  // 槽已释放使 WaitForWork(0, false) 同样看到可继续推进，随后 Step(0) 完成该命令
  // Freed slot lets WaitForWork(0, false) report OK too, then Step(0) completes it
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
  TEST_ASSERT(b.dap.Step(0) == ErrorCode::OK);
  TEST_ASSERT(!b.dap.HasPendingStepCommand());

  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).size() == 7U);
}

/**
 * @brief TryTakeCommand / SubmitAsyncResponse 全边界：流水提交、旧 epoch 静默丢弃不泄
 *        漏暂存槽与 staged_outstanding_、resp_pool_ 满返 false 后释放重试、cur_cmd_ 占
 *        用时拒取、out_buf 为空/len>cap 释放槽并恢复 held_ OUT 包
 *        TryTakeCommand / SubmitAsyncResponse full boundaries: pipelined submit, stale
 *        epoch drop without leaking resp_pool_/staged_outstanding_, full-pool retry,
 *        rejection while cur_cmd_ is held, and null/oversized release draining held OUT
 */
void TestV2AsyncForwardPipeline()
{
  // 1. 正常异步流水 + resp_pool_ 满返 false 后释放重试
  // Normal async pipeline + full resp_pool_ returning false then succeeding after drain
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    // 发送 2 条命令，异步取出并提交响应，验证主机按序收到
    // Send 2 commands, take and submit asynchronously, verify ordered host reception
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});

    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t ep1 = 0U;
    uint32_t ep2 = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep1));
    TEST_ASSERT(len == 2U && buf[0] == INFO && buf[1] == PACKET_COUNT_ID);
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2));
    TEST_ASSERT(len == 2U && buf[0] == INFO && buf[1] == VENDOR_ID);
    TEST_ASSERT(ep1 == ep2);
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, sizeof(buf), len, ep2));

    const uint8_t r1[] = {INFO, 1U, 0x11U};
    const uint8_t r2[] = {INFO, 2U, 0x22U, 0x33U};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, r1, sizeof(r1)));
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep2, r2, sizeof(r2)));
    // len == 0 或 resp == nullptr 安全丢弃且不占槽
    // len == 0 or null resp is safely ignored without taking a slot
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, r1, 0U));
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, nullptr, 3U));

    // 此时 2 个 IN 槽已被 r1（在途）与 r2（排队）占满，再提交 4 条填满全部暂存槽
    // Both IN slots are occupied by r1 (in flight) and r2 (queued); next 4 fill
    // resp_pool_
    TEST_ASSERT(b.hw.ep1_in.inflight);
    for (uint8_t i = 0U; i < 4U; ++i)
    {
      const uint8_t ri[] = {INFO, 1U, static_cast<uint8_t>(0xA0U + i)};
      TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, ri, sizeof(ri)));
    }
    // resp_pool_ 已满：第 5 次提交返回 false / resp_pool_ is full: 5th submit returns
    // false
    const uint8_t r_extra[] = {INFO, 1U, 0xEEU};
    TEST_ASSERT(!b.dap.SubmitAsyncResponse(ep1, r_extra, sizeof(r_extra)));
    // InDone 之前 cmd_sem_ 无残留令牌 / No leaked cmd_sem_ tokens before InDone
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

    // 完成 1 个 IN 传输释放暂存槽并通知 cmd_sem_，随后重试提交成功
    // Completing one IN frees a staging slot and posts cmd_sem_; retry succeeds
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.dap.SubmitAsyncResponse(ep1, r_extra, sizeof(r_extra)));

    b.DrainIn();
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(resps.size() == 7U);
    TEST_ASSERT(resps[0] == (Bytes{INFO, 1U, 0x11U}));
    TEST_ASSERT(resps[1] == (Bytes{INFO, 2U, 0x22U, 0x33U}));
    TEST_ASSERT(resps[2] == (Bytes{INFO, 1U, 0xA0U}));
    TEST_ASSERT(resps[3] == (Bytes{INFO, 1U, 0xA1U}));
    TEST_ASSERT(resps[4] == (Bytes{INFO, 1U, 0xA2U}));
    TEST_ASSERT(resps[5] == (Bytes{INFO, 1U, 0xA3U}));
    TEST_ASSERT(resps[6] == (Bytes{INFO, 1U, 0xEEU}));
  }

  // 2. 旧 epoch 静默丢弃且不泄漏 resp_pool_ 与 staged_outstanding_
  // Stale epoch is dropped silently without leaking resp_pool_ or staged_outstanding_
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t old_epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, old_epoch));

    // 解绑后用旧 epoch 提交：返回 true、不发响应 / Unbound submit returns true, sends
    // nothing
    SetConfiguration(b.dev, b.hw, 0U);
    const uint8_t stale[] = {INFO, 1U, 0x99U};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(old_epoch, stale, sizeof(stale)));
    TEST_ASSERT(Responses(b.hw.ep1_in).empty());

    // 重新绑定：再多次用旧 epoch 提交仍返回 true 且不占 resp_pool_/staged_outstanding_
    // Rebind: repeated stale submits return true and leak neither resp_pool_ nor counter
    SetConfiguration(b.dev, b.hw, 1U);
    Run(b.dap);
    for (int i = 0; i < 8; ++i)
    {
      TEST_ASSERT(b.dap.SubmitAsyncResponse(old_epoch, stale, sizeof(stale)));
    }
    TEST_ASSERT(!b.hw.ep1_in.inflight);
    TEST_ASSERT(Responses(b.hw.ep1_in).empty());

    // 新会话仍可完整使用 2 个 IN 槽 + 全部 4 个暂存槽，且清空后 Step 直写 IN 槽正常
    // New session has all 2 IN + 4 staging slots intact and direct IN submit works
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint32_t new_epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, new_epoch));
    TEST_ASSERT(new_epoch != old_epoch);
    for (uint8_t i = 0U; i < 6U; ++i)
    {
      const uint8_t ok_resp[] = {INFO, 1U, i};
      TEST_ASSERT(b.dap.SubmitAsyncResponse(new_epoch, ok_resp, sizeof(ok_resp)));
    }
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 6U);
    // staged_outstanding_ 已归零：普通 Step 直接走 IN 槽（不触发额外 OnService 发送）
    // staged_outstanding_ is 0: normal Step uses direct IN slot cleanly
    b.Send({INFO, PACKET_COUNT_ID});
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).size() == 7U);
  }

  // 3. cur_cmd_ 占用时 TryTakeCommand 拒取，不破坏待执行的 cur_cmd_
  // While cur_cmd_ is held by Step, TryTakeCommand refuses without disturbing cur_cmd_
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    for (int i = 0; i < 6; ++i)
    {
      b.Send({INFO, PACKET_COUNT_ID});
    }
    HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.dap.HasPendingStepCommand());

    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
    TEST_ASSERT(b.dap.HasPendingStepCommand());

    // 放开一个 IN 槽后 Step 完成 VENDOR_ID，随后 TryTakeCommand 可正常取到下一条命令
    // Freeing an IN slot lets Step finish VENDOR_ID, then TryTakeCommand takes the next
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::OK);
    TEST_ASSERT(!b.dap.HasPendingStepCommand());
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
    TEST_ASSERT(len == 2U && buf[0] == INFO && buf[1] == PACKET_COUNT_ID);
    b.DrainIn();
  }

  // 4. out_buf == nullptr 拒取不丢命令；len > cap 释放命令槽并恢复 held_ OUT 包
  // Null out_buf refuses without dropping; len > cap releases slot and drains held OUT
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    // 发 6 条命令：4 条进命令池，2 条被 held_ 留住导致 ep2_out 停止挂接收
    // Send 6 commands: 4 fill cmd_pool_, 2 stay in held_ so ep2_out has no armed receive
    HostOut(b.dev, b.hw.ep2_out, {SWJ_SEQUENCE, 16U, 0x11U, 0x22U});  // 4 bytes
    for (int i = 0; i < 4; ++i)
    {
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    }
    HostOut(b.dev, b.hw.ep2_out, {INFO, VENDOR_ID});
    TEST_ASSERT(!b.hw.ep2_out.inflight);

    uint16_t len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(!b.dap.TryTakeCommand(nullptr, 64U, len, epoch));
    TEST_ASSERT(!b.hw.ep2_out.inflight);

    // 用 cap=2 取第一条 4 字节命令：返回 false、释放槽、通过 RequestService 排空 1 个
    // held_ Take first 4-byte command with cap=2: fails, releases slot, drains one held
    // packet
    uint8_t small_buf[2] = {};
    TEST_ASSERT(!b.dap.TryTakeCommand(small_buf, sizeof(small_buf), len, epoch));
    TEST_ASSERT(b.hw.ep2_out.inflight);

    // 剩余 5 条（4 条 PACKET_COUNT + 1 条 VENDOR_ID）均可正常取出
    // All 5 remaining commands (4 PACKET_COUNT + 1 VENDOR_ID) are taken in order
    uint8_t buf[64] = {};
    for (int i = 0; i < 4; ++i)
    {
      TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
      TEST_ASSERT(len == 2U && buf[0] == INFO && buf[1] == PACKET_COUNT_ID);
    }
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
    TEST_ASSERT(len == 2U && buf[0] == INFO && buf[1] == VENDOR_ID);
    TEST_ASSERT(!b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
  }

  // 5. 连续 64+ 次 Step(0) 快路径与 TryTakeCommand+SubmitAsyncResponse 异步流水均不泄
  //    漏 cmd_sem_ 令牌；cur_cmd_ 等槽恢复后亦无残留令牌
  // 64+ fast-path Step(0) calls and 64+ TryTakeCommand+SubmitAsyncResponse calls leak
  // zero cmd_sem_ tokens; recovering a waiting cur_cmd_ also leaves zero stale tokens
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

    for (int i = 0; i < 72; ++i)
    {
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
      TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
      TEST_ASSERT(b.dap.Step(0) == ErrorCode::OK);
      InDone(b.dev, b.hw.ep1_in);
    }
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t epoch = 0U;
    const uint8_t ok_resp[] = {INFO, 1U, 0x04U};
    for (int i = 0; i < 72; ++i)
    {
      HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
      TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));
      TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, ok_resp, sizeof(ok_resp)));
      InDone(b.dev, b.hw.ep1_in);
    }
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

    // Step(0) 遇满暂存池返 TIMEOUT -> InDone 释放 -> Step(0) 恢复完成，cmd_sem_ 归零
    // Step(0) full-pool TIMEOUT -> InDone frees slot -> Step(0) completes with 0 tokens
    for (int i = 0; i < 6; ++i)
    {
      b.Send({INFO, PACKET_COUNT_ID});
    }
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::TIMEOUT);
    TEST_ASSERT(b.dap.HasPendingStepCommand());
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
    InDone(b.dev, b.hw.ep1_in);
    TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
    TEST_ASSERT(b.dap.Step(0) == ErrorCode::OK);
    TEST_ASSERT(!b.dap.HasPendingStepCommand());
    b.DrainIn();
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  }

  // 6. SubmitAsyncResponse 按有效 GetDapPacketSize() 截断响应长度（与 ExecuteCurrent
  // 一致） SubmitAsyncResponse clips response length by GetDapPacketSize() like
  // ExecuteCurrent
  {
    V2Bench b(Speed::FULL, USBSpec::USB_2_0, 512U);
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_SIZE_ID});
    uint8_t buf[64] = {};
    uint16_t len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(buf, sizeof(buf), len, epoch));

    Bytes oversized(300U, 0x5CU);
    oversized[0] = INFO;
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, oversized.data(),
                                          static_cast<uint16_t>(oversized.size())));
    b.DrainIn();
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U && resps[0].size() == 256U && resps[0][0] == INFO &&
                resps[0][255] == 0x5CU);
  }
}

/**
 * @brief 异步响应等暂存槽背压期间（async_resp_waiting_ != 0）即使命令队列非空也不空转
 *        Backpressure regression (Greptile Issue 1): while SubmitAsyncResponse waits on
 *        full staging slots, queued OUT commands must not cause WaitForWork(consume_wake)
 *        to return OK immediately and busy-spin
 */
void TestV2AsyncRespBackpressureNoSpin()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  // 发 3 条命令先填满 2 个 IN 槽 + 1 个暂存槽（并再放 1 条待取命令在 cmd_pool_ 里）
  // Queue 4 commands; take 2 to occupy IN, submit 4 more staged responses to fill pool,
  // and keep the 3rd/4th commands queued inside cmd_pool_ (cmd_queued_ != 0)
  for (int i = 0; i < 4; ++i)
  {
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  }
  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  // 此刻仍有 2 条命令留在 cmd_pool_ (cmd_queued_ == 2) / 2 commands remain queued
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t ok_resp[] = {INFO, 1U, i};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, ok_resp, sizeof(ok_resp)));
  }

  // 再提交第 7 条触发暂存池满（async_resp_waiting_ = 1）
  // 7th submit hits full staging pool and arms async_resp_waiting_ = 1
  const uint8_t blocked_resp[] = {INFO, 1U, 0xEEU};
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked_resp, sizeof(blocked_resp)));

  // 虽然 cmd_queued_ != 0，非阻塞 WaitForWork(0, true) 必须返回 TIMEOUT（不得空转）
  // Even though cmd_queued_ != 0, WaitForWork(0, true) must return TIMEOUT (no spin)
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // 阻塞调用 WaitForWork(1000, true) 必须真正挂起 WaitArmed()，直到 InDone 释放暂存槽
  // Blocking WaitForWork(1000, true) must arm sleep until InDone frees a staging slot
  std::atomic<uint32_t> wait_res{99U};
  std::thread waiter(
      [&]
      {
        const ErrorCode ec = b.dap.WaitForWork(1000U, true);
        wait_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
      });
  TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
  InDone(b.dev, b.hw.ep1_in);
  waiter.join();
  TEST_ASSERT(wait_res.load(std::memory_order_acquire) ==
              static_cast<uint32_t>(ErrorCode::OK));

  // 在尚未重试 SubmitAsyncResponse 前，即使 cmd_queued_ != 0 再次非阻塞
  // WaitForWork(0, true) 也必须返回 TIMEOUT（resp_seq 已消费且不可清除背压标志）
  // Before retrying SubmitAsyncResponse, an immediate 2nd WaitForWork(0, true) must
  // return TIMEOUT even though cmd_queued_ != 0
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // 重试提交成功后 async_resp_waiting_ 清零，其余待取命令立即可被 WaitForWork 感知
  // Retry submit clears async_resp_waiting_, so remaining queued commands become visible
  TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, blocked_resp, sizeof(blocked_resp)));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).size() == 7U);

  // 背压触发后若重试提交为空响应，也必须清零 async_resp_waiting_
  // Clearing backpressure via an empty/null retry must restore queued command visibility
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t ok_resp[] = {INFO, 1U, static_cast<uint8_t>(0xB0U + i)};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, ok_resp, sizeof(ok_resp)));
  }
  HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked_resp, sizeof(blocked_resp)));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, nullptr, 0U));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).size() == 13U);
}

template <typename WorkerFn>
void RunConcurrentInterleaving(size_t count, WorkerFn&& make_worker,
                               bool run_initial_sync = false)
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  if (run_initial_sync)
  {
    Run(b.dap);
  }
  const std::vector<Exchange> script = Script(count);
  const size_t total = StreamLength(script);
  size_t next = 0U;  // 仅 owner / Owner only
  std::atomic<uint32_t> stop{0U};

  auto irq = [&](bool isr)
  {
    if (b.hw.ep1_in.inflight)
    {
      b.hw.ep1_in.Done(isr, b.hw.ep1_in.LastLength());
    }
    if (b.hw.ep2_out.inflight && next < script.size())
    {
      b.hw.ep2_out.HostSends(isr, script[next++].command);
    }
  };

  std::thread worker = make_worker(b, stop);
  std::thread interrupt(
      [&]
      {
        while (stop.load(std::memory_order_acquire) == 0U)
        {
          b.dev.Irq(irq);
        }
      });

  TEST_ASSERT(WaitUntil([&] { return b.hw.ep1_in.transfer_count.load() >= total; }, 120));
  stop.store(1U, std::memory_order_release);
  worker.join();
  interrupt.join();

  CheckStream(b.hw.ep1_in.transfers, script);
  TEST_ASSERT(!b.dap.HasPendingStepCommand());
  TEST_ASSERT(b.dap.Step(0U) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.Step(10U) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
}

/**
 * @brief Owner 与 Step 并发交错：覆盖 fast-path Step / WaitForWork 阻塞及
 *        TryTakeCommand / SubmitAsyncResponse 异步流水；空闲后 Step(0/10) 与
 *        WaitForWork(0) 严格返回 TIMEOUT（无残留令牌或虚假 OK）
 *        Owner vs Step concurrent interleaving: covers fast-path Step / WaitForWork
 *        blocking and TryTakeCommand / SubmitAsyncResponse pipeline; once idle, Step
 *        and WaitForWork strictly return TIMEOUT with no phantom tokens or spurious OK
 */
void TestV2OwnerStepInterleaving()
{
  // 1. 并发 Step(0) + WaitForWork(2, false) / 阻塞 Step(2) 与 Owner 无休眠交错
  // Concurrent Step(0)+WaitForWork(2, false) and Step(2) interleaved with tight Owner
  std::atomic<uint32_t> spurious_ok{0U};
  RunConcurrentInterleaving(
      400U,
      [&](V2Bench& b, std::atomic<uint32_t>& stop)
      {
        return std::thread(
            [&]
            {
              uint32_t iter = 0U;
              while (stop.load(std::memory_order_acquire) == 0U)
              {
                if ((iter++ & 1U) == 0U)
                {
                  if (b.dap.WaitForWork(2U, false) == ErrorCode::OK &&
                      b.dap.Step(0U) != ErrorCode::OK)
                  {
                    std::this_thread::yield();
                  }
                }
                else
                {
                  (void)b.dap.Step(2U);
                }
              }
              if (b.dap.Step(0U) == ErrorCode::OK)
              {
                spurious_ok.fetch_add(1U, std::memory_order_release);
              }
            });
      },
      false);
  TEST_ASSERT(spurious_ok.load(std::memory_order_acquire) == 0U);

  // 2. 并发 Owner 与 TryTakeCommand / SubmitAsyncResponse + WaitForWork(2, true)
  // Concurrent Owner with TryTakeCommand / SubmitAsyncResponse + WaitForWork(2, true)
  RunConcurrentInterleaving(
      300U,
      [](V2Bench& b, std::atomic<uint32_t>& stop)
      {
        return std::thread(
            [&]
            {
              uint8_t cmd[1024] = {};
              uint8_t resp[1024] = {};
              uint16_t cmd_len = 0U;
              uint32_t cmd_epoch = 0U;
              bool pending_resp = false;
              uint16_t pending_len = 0U;
              uint32_t pending_epoch = 0U;

              while (stop.load(std::memory_order_acquire) == 0U)
              {
                if (pending_resp)
                {
                  if (b.dap.SubmitAsyncResponse(pending_epoch, resp, pending_len))
                  {
                    pending_resp = false;
                  }
                  else
                  {
                    (void)b.dap.WaitForWork(2U, true);
                  }
                  continue;
                }
                if (b.dap.TryTakeCommand(cmd, sizeof(cmd), cmd_len, cmd_epoch))
                {
                  uint16_t rlen = 0U;
                  (void)b.dap.ExecuteExternal(cmd, cmd_len, resp, sizeof(resp), rlen);
                  if (rlen > 0U && !b.dap.SubmitAsyncResponse(cmd_epoch, resp, rlen))
                  {
                    pending_resp = true;
                    pending_len = rlen;
                    pending_epoch = cmd_epoch;
                  }
                  continue;
                }
                (void)b.dap.WaitForWork(2U, true);
              }
            });
      },
      true);
}

/**
 * @brief Phase 2 等响应槽期间解绑（ResetChannels）应放弃旧命令而不误执行
 *        Phase 2 unbind (ResetChannels) while waiting for a response slot must abandon
 *        the stale command without executing it
 */
void TestV2Phase2ResetChannelsUnbind()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  std::atomic<uint32_t> hook_calls{0U};
  b.dap.SetCommandHook(
      +[](void* ctx, const uint8_t* req, uint16_t req_len, uint8_t* resp, uint16_t cap,
          uint16_t& out_len) -> bool
      {
        if (req_len >= 1U && req[0] == 0x80U && cap >= 2U)
        {
          static_cast<std::atomic<uint32_t>*>(ctx)->fetch_add(1U,
                                                              std::memory_order_acq_rel);
          resp[0] = 0x80U;
          resp[1] = 0x00U;
          out_len = 2U;
          return true;
        }
        return false;
      },
      &hook_calls);

  // 填满 2 个 IN 槽 + 4 个暂存槽，再投递 0x80 厂商命令使其在 Phase 2 等响应槽
  // Fill both IN slots + all 4 staging slots, then enqueue 0x80 vendor cmd so Phase 2
  // blocks waiting for a response slot
  for (int i = 0; i < 6; ++i)
  {
    b.Send({INFO, PACKET_COUNT_ID});
  }
  TEST_ASSERT(b.hw.ep1_in.inflight);
  HostOut(b.dev, b.hw.ep2_out, {0x80U});
  TEST_ASSERT(b.dap.Step(0U) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.HasPendingStepCommand());
  TEST_ASSERT(hook_calls.load(std::memory_order_acquire) == 0U);

  // 另起线程阻塞在 Step(1000)，挂起后在 owner 端解绑（ResetChannels）
  // Block in Step(1000), then unbind on the owner thread once armed
  std::atomic<uint32_t> step_res{99U};
  std::thread stepper(
      [&]
      {
        const ErrorCode ec = b.dap.Step(1000U);
        step_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
      });
  TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
  SetConfiguration(b.dev, b.hw, 0U);
  stepper.join();

  TEST_ASSERT(step_res.load(std::memory_order_acquire) ==
              static_cast<uint32_t>(ErrorCode::OK));
  TEST_ASSERT(!b.dap.HasPendingStepCommand());
  TEST_ASSERT(hook_calls.load(std::memory_order_acquire) == 0U);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // 重新绑定后新会话正常执行 / Re-enumerate and execute cleanly in new session
  SetConfiguration(b.dev, b.hw, 1U);
  TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK);
  HostOut(b.dev, b.hw.ep2_out, {0x80U});
  TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK);
  TEST_ASSERT(hook_calls.load(std::memory_order_acquire) == 1U);
}

/**
 * @brief P0-1: consume_wake == false 下异步响应背压等待必须抑制 queued 命令空转，
 *        且 InDone 释槽后应立刻唤醒；重连提交前再次 WaitForWork(0, false) 不空转 /
 *        With consume_wake == false, async response backpressure must suppress queued
 *        command spins and wake on InDone without spinning on an immediate re-poll
 */
void TestV2AsyncRespBackpressureNoSpinConsumeFalse()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  for (int i = 0; i < 4; ++i)
  {
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  }
  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t ok_resp[] = {INFO, 1U, i};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, ok_resp, sizeof(ok_resp)));
  }

  const uint8_t blocked_resp[] = {INFO, 1U, 0xEEU};
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked_resp, sizeof(blocked_resp)));
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);

  std::atomic<uint32_t> wait_res{99U};
  std::thread waiter(
      [&]
      {
        const ErrorCode ec = b.dap.WaitForWork(1000U, false);
        wait_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
      });
  TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
  InDone(b.dev, b.hw.ep1_in);
  waiter.join();
  TEST_ASSERT(wait_res.load(std::memory_order_acquire) ==
              static_cast<uint32_t>(ErrorCode::OK));

  // consume_wake == false 为非消费窥视：响应槽已释放且未调用
  // Wait(true)/SubmitAsyncResponse 前，Wait(0, false) 与随后的 Wait(0, true) 均应返回
  // OK（不丢失 Executor::Run() 唤醒）； 一旦 Wait(0, true) 消费唤醒，二次 Wait(0, true)
  // 在重试 SubmitAsyncResponse 前保持 TIMEOUT。
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, blocked_resp, sizeof(blocked_resp)));
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);

  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).size() == 7U);
}

/**
 * @brief P1-1: 空队列且 USB 重绑后 TryTakeCommand 须同步 session_epoch_，使
 *        WaitForWork(0, true) 返回 TIMEOUT 而非永久空转 /
 *        On an empty queue after USB unbind, TryTakeCommand must sync session_epoch_
 *        so WaitForWork(0, true) returns TIMEOUT rather than spinning
 */
void TestV2TryTakeEmptyEpochSync()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  SetConfiguration(b.dev, b.hw, 0U);

  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(!b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  SetConfiguration(b.dev, b.hw, 1U);
  TEST_ASSERT(!b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
}

/**
 * @brief P1-4: SessionResetGate 返回 false 时 USB 解绑不得中断在执行的外部 TRANSFER，
 *        而在途 USB Step() TRANSFER 则必须被及时中止 /
 *        When SessionResetGate returns false, UnbindEndpoints must not abort an active
 *        ExecuteExternal TRANSFER, whereas an in-flight USB Step() TRANSFER is aborted
 */
void TestV2ExternalTransferNotAbortedByUnbind()
{
  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(unsigned)> on_transfer;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (on_transfer)
      {
        on_transfer(transfer_calls);
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  bool allow_reset = false;
  auto gate = [](void* raw) -> bool { return *static_cast<bool*>(raw); };

  Hw hw;
  HookSwd swd;
  LibXR::USB::DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  dap.SetSessionResetGate(gate, &allow_reset);
  Enumerate(dev, hw);
  Run(dap);

  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t conn[] = {CONNECT, SWD};
  TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);

  const uint8_t xfer2[] = {TRANSFER, 0U, 2U, LibXR::USB::DapLinkV2Def::DAP_TRANSFER_RNW,
                           LibXR::USB::DapLinkV2Def::DAP_TRANSFER_RNW};
  bool did_unbind = false;
  swd.on_transfer = [&](unsigned n)
  {
    if (n == 1U && !did_unbind)
    {
      did_unbind = true;
      SetConfiguration(dev, hw, 0U);
    }
  };
  TEST_ASSERT(dap.ExecuteExternal(xfer2, sizeof(xfer2), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);
  TEST_ASSERT(did_unbind);
  TEST_ASSERT(swd.transfer_calls == 2U);
  TEST_ASSERT(resp[1] == 2U && resp[2] == LibXR::USB::DapLinkV2Def::DAP_TRANSFER_OK);

  // 允许复位 + 重绑后再测 USB Step() 途中解绑会中止剩余 TRANSFER
  // Rebind and test that unbind mid USB Step() TRANSFER aborts remaining ops
  allow_reset = true;
  SetConfiguration(dev, hw, 1U);
  Run(dap);
  HostOut(dev, hw.ep2_out, Bytes(conn, conn + sizeof(conn)));
  Run(dap);
  for (size_t g = 0; hw.ep1_in.inflight && g < 100U; ++g)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }

  swd.transfer_calls = 0U;
  did_unbind = false;
  swd.on_transfer = [&](unsigned n)
  {
    if (n == 1U && !did_unbind)
    {
      did_unbind = true;
      SetConfiguration(dev, hw, 0U);
    }
  };
  HostOut(dev, hw.ep2_out, Bytes(xfer2, xfer2 + sizeof(xfer2)));
  Run(dap);
  TEST_ASSERT(did_unbind);
  TEST_ASSERT(swd.transfer_calls == 1U);
}

/**
 * @brief P0-2: JTAG_CONFIGURE 拒绝 ir_len==0 或 ir_len==33 并保留原扫描链状态；
 *        JtagDp::SelectIr 直接传入非法 ir_bits 返回 ARG_ERR /
 *        JTAG_CONFIGURE rejects ir_len==0 or 33 while preserving prior chain state;
 *        JtagDp::SelectIr returns ARG_ERR for invalid ir_bits
 */
void TestV2JtagConfigureValidation()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;
  constexpr uint8_t JTAG_CONFIGURE = static_cast<uint8_t>(CommandId::JTAG_CONFIGURE);
  constexpr uint8_t JTAG_IDCODE = static_cast<uint8_t>(CommandId::JTAG_IDCODE);
  constexpr uint8_t JTAG_PORT = static_cast<uint8_t>(Port::JTAG);

  JSim::JtagTarget target({
      JSim::JtagTapSpec{5U, 0x1BA00477U, 0x01U, false},
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      jtag(tck, tms, tdi, tdo, 0U);

  V2Bench b;
  b.dap.SetJtag(&jtag);
  Enumerate(b.dev, b.hw);

  TEST_ASSERT(ExchangeDapCmd(b, {CONNECT, JTAG_PORT}, false)[1] == JTAG_PORT);
  TEST_ASSERT(ExchangeDapCmd(b, {JTAG_CONFIGURE, 2U, 5U, 4U}, false)[1] == 0U);
  TEST_ASSERT(ExchangeDapCmd(b, {JTAG_CONFIGURE, 1U, 33U}, false)[1] == 0xFFU);
  TEST_ASSERT(ExchangeDapCmd(b, {JTAG_CONFIGURE, 2U, 4U, 0U}, false)[1] == 0xFFU);

  // 非法配置不得破坏原有 2-TAP 链 / Invalid configure must leave prior chain intact
  const Bytes id1 = ExchangeDapCmd(b, {JTAG_IDCODE, 1U}, false);
  TEST_ASSERT(id1[0] == JTAG_IDCODE && id1[1] == 0U &&
              ReadLe32(id1, 2U) == JSim::JtagDebugPort::JTAG_DP_IDCODE);

  // 直接校验 JtagDp 对越界 ir_bits 的防御 / Direct JtagDp check for out-of-range ir_bits
  uint8_t bad_lens[1] = {33U};
  LibXR::Debug::JtagProtocol::ChainConfig bad_chain{};
  bad_chain.count = 1U;
  bad_chain.index = 0U;
  bad_chain.ir_length = bad_lens;
  LibXR::Debug::JtagDp dp(jtag, &bad_chain);
  LibXR::Debug::JtagProtocol::Response jresp = {};
  TEST_ASSERT(dp.Transfer(LibXR::Debug::JtagProtocol::MakeDpRequest(true, 0U, 0U),
                          jresp) == ErrorCode::ARG_ERR);
}

/**
 * @brief P1-5 & P1-7: AP 块读 i>=1 校验失败不读 RDBUFF 且不错位；TransferTxnFast
 *        遵守 wait_retry=0 并在每次尝试后插入 idle_cycles /
 *        SWD AP block read parity failure on i>=1 avoids RDBUFF read/shift;
 *        TransferTxnFast obeys wait_retry=0 and inserts idle_cycles per attempt
 */
void TestV2SwdBlockApReadParityAndFastRetryIdle()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct DetailedSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    unsigned rdbuff_calls = 0U;
    unsigned idle_cycles_sum = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (req.port == LibXR::Debug::SwdProtocol::Port::DP && req.rnw && req.addr2b == 3U)
      {
        ++rdbuff_calls;
      }
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }

    void IdleClocks(uint32_t cycles) override { idle_cycles_sum += cycles; }
  };

  Hw hw;
  DetailedSwd swd;
  LibXR::USB::DapLinkV2Class<DetailedSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);

  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t conn[] = {CONNECT, SWD};
  TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);

  // P1-5 Case A: i == 1 返回 Ack::OK 但 !parity_ok -> done=0, 无 RDBUFF 补读
  swd.transfer_calls = 0U;
  swd.rdbuff_calls = 0U;
  swd.handler = [](const LibXR::Debug::SwdProtocol::Request&,
                   LibXR::Debug::SwdProtocol::Response& r, unsigned n)
  {
    r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
    r.parity_ok = (n != 2U);
    r.rdata = 0xDEAD0000U + n;
  };
  const uint8_t blk_ap_read3[] = {
      TRANSFER_BLOCK, 0U, 3U, 0U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                           DDef::DAP_TRANSFER_A2 | DDef::DAP_TRANSFER_A3)};
  TEST_ASSERT(dap.ExecuteExternal(blk_ap_read3, sizeof(blk_ap_read3), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT((resp[1] | (resp[2] << 8U)) == 0U);
  TEST_ASSERT(resp[3] == (DDef::DAP_TRANSFER_OK | DDef::DAP_TRANSFER_ERROR));
  TEST_ASSERT(out_len == 4U);
  TEST_ASSERT(swd.rdbuff_calls == 0U);

  // P1-5 Case B: i == 1 成功返回 word 0，i == 2 返回 Ack::OK && !parity_ok -> done=1
  swd.transfer_calls = 0U;
  swd.rdbuff_calls = 0U;
  swd.handler = [](const LibXR::Debug::SwdProtocol::Request&,
                   LibXR::Debug::SwdProtocol::Response& r, unsigned n)
  {
    r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
    r.parity_ok = (n != 3U);
    r.rdata = (n == 2U) ? 0x11223344U : 0xBAD00000U;
  };
  TEST_ASSERT(dap.ExecuteExternal(blk_ap_read3, sizeof(blk_ap_read3), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT((resp[1] | (resp[2] << 8U)) == 1U);
  TEST_ASSERT(resp[3] == (DDef::DAP_TRANSFER_OK | DDef::DAP_TRANSFER_ERROR));
  TEST_ASSERT(out_len == 8U);
  TEST_ASSERT((static_cast<uint32_t>(resp[4]) | (static_cast<uint32_t>(resp[5]) << 8U) |
               (static_cast<uint32_t>(resp[6]) << 16U) |
               (static_cast<uint32_t>(resp[7]) << 24U)) == 0x11223344U);
  TEST_ASSERT(swd.rdbuff_calls == 0U);

  // P1-7: TRANSFER_CONFIGURE idle_cycles=3, retry_count=0 -> 1) 每次 OK 插 3 idle；2)
  // WAIT 不重试
  const uint8_t cfg[] = {
      static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 3U, 0U, 0U, 0U, 0U};
  TEST_ASSERT(dap.ExecuteExternal(cfg, sizeof(cfg), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);

  swd.transfer_calls = 0U;
  swd.idle_cycles_sum = 0U;
  swd.handler = nullptr;
  const uint8_t blk_ap_read1[] = {
      TRANSFER_BLOCK, 0U, 1U, 0U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                           DDef::DAP_TRANSFER_A2 | DDef::DAP_TRANSFER_A3)};
  TEST_ASSERT(dap.ExecuteExternal(blk_ap_read1, sizeof(blk_ap_read1), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(swd.transfer_calls == 2U);
  TEST_ASSERT(swd.idle_cycles_sum == 6U);

  swd.transfer_calls = 0U;
  swd.idle_cycles_sum = 0U;
  swd.handler = [](const LibXR::Debug::SwdProtocol::Request&,
                   LibXR::Debug::SwdProtocol::Response& r, unsigned)
  { r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT; };
  TEST_ASSERT(dap.ExecuteExternal(blk_ap_read1, sizeof(blk_ap_read1), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(swd.transfer_calls == 1U);
  TEST_ASSERT(swd.idle_cycles_sum == 3U);
  TEST_ASSERT(resp[3] == DDef::DAP_TRANSFER_WAIT);
}

/**
 * @brief P1-6: SWD 与 JTAG 的 TransferBlock 及 MatchValue 在收到 TRANSFER_ABORT 后必须
 *        立刻停止且不再产生尾随 AP 检查或 RDBUFF 读取 /
 *        SWD & JTAG TransferBlock and MatchValue must stop immediately on TRANSFER_ABORT
 *        without trailing AP checks or RDBUFF reads
 */
void TestV2SwdAndJtagAbortInBlockAndMatch()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct AbortHookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    unsigned rdbuff_calls = 0U;
    std::function<void(unsigned)> on_transfer;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (req.port == LibXR::Debug::SwdProtocol::Port::DP && req.rnw && req.addr2b == 3U)
      {
        ++rdbuff_calls;
      }
      if (req.rnw)
      {
        resp.rdata = 0x12345678U;
      }
      resp.ack = LibXR::Debug::SwdProtocol::Ack::OK;
      resp.parity_ok = true;
      if (on_transfer)
      {
        on_transfer(transfer_calls);
      }
      return ErrorCode::OK;
    }
  };

  struct AbortHookJtag : LibXR::Debug::Jtag
  {
    explicit AbortHookJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
    ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
    void Close() override { inner_.Close(); }
    ErrorCode ResetTap() override { return inner_.ResetTap(); }
    ErrorCode GotoState(LibXR::Debug::TapState t) override { return inner_.GotoState(t); }
    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      return inner_.ShiftIR(bits, in_lsb, out_lsb);
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      ++dr_calls;
      if (on_dr)
      {
        on_dr(dr_calls);
      }
      return inner_.ShiftDR(bits, in_lsb, out_lsb);
    }
    ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
    {
      return inner_.Sequence(c, tms, tdi, tdo);
    }
    void IdleClocks(uint32_t c) override { inner_.IdleClocks(c); }

    LibXR::Debug::Jtag& inner_;
    unsigned dr_calls = 0U;
    std::function<void(unsigned)> on_dr;
  };

  // SWD: Block AP Read, Block AP Write, MatchValue
  {
    Hw hw;
    AbortHookSwd swd;
    LibXR::USB::DapLinkV2Class<AbortHookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    Run(dap);
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 0U, 0U, 10U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    const Bytes blk_r{
        TRANSFER_BLOCK, 0U, 4U, 0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                             DDef::DAP_TRANSFER_A2 | DDef::DAP_TRANSFER_A3)};
    swd.transfer_calls = 0U;
    swd.rdbuff_calls = 0U;
    swd.on_transfer = [&](unsigned n)
    {
      if (n == 2U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
    };
    HostOut(dev, hw.ep2_out, blk_r);
    Run(dap);
    TEST_ASSERT(hw.ep1_in.inflight);
    const Bytes r1 = hw.ep1_in.InFlight();
    InDone(dev, hw.ep1_in);
    Run(dap);
    TEST_ASSERT((r1[1] | (r1[2] << 8U)) == 1U && r1[3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(swd.rdbuff_calls == 0U);

    Bytes blk_w{TRANSFER_BLOCK, 0U, 4U, 0U,
                static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2 |
                                     DDef::DAP_TRANSFER_A3)};
    for (uint32_t i = 0; i < 4U; ++i)
    {
      AppendLe32(blk_w, 0xA000U + i);
    }
    swd.transfer_calls = 0U;
    swd.rdbuff_calls = 0U;
    HostOut(dev, hw.ep2_out, blk_w);
    Run(dap);
    const Bytes r2 = hw.ep1_in.InFlight();
    InDone(dev, hw.ep1_in);
    Run(dap);
    TEST_ASSERT((r2[1] | (r2[2] << 8U)) == 2U && r2[3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(swd.rdbuff_calls == 0U);

    Bytes match_req{TRANSFER, 0U, 1U,
                    static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2 |
                                         DDef::DAP_TRANSFER_MATCH_VALUE)};
    AppendLe32(match_req, 0xFFFFFFFFU);  // 不会匹配 FakeSwd 0x12345678
    swd.transfer_calls = 0U;
    HostOut(dev, hw.ep2_out, match_req);
    Run(dap);
    const Bytes r3 = hw.ep1_in.InFlight();
    InDone(dev, hw.ep1_in);
    Run(dap);
    TEST_ASSERT(swd.transfer_calls == 2U);
    TEST_ASSERT(r3[2] == DDef::DAP_TRANSFER_OK);
  }

  // JTAG: Block Read & MatchValue 中止
  {
    JSim::JtagTarget target({
        JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                          LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
    });
    JSim::SimTckPin tck(target.wire);
    JSim::SimTmsPin tms(target.wire);
    JSim::SimTdiPin tdi(target.wire);
    JSim::SimTdoPin tdo(target.wire);
    LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                  JSim::SimTdoPin>
        raw_jtag(tck, tms, tdi, tdo, 0U);
    AbortHookJtag jtag(raw_jtag);

    Hw hw;
    FakeSwd swd;
    LibXR::USB::DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    dap.SetJtag(&jtag);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    auto run_jtag_cmd = [&](const Bytes& cmd) -> Bytes
    {
      HostOut(dev, hw.ep2_out, cmd);
      Run(dap);
      TEST_ASSERT(hw.ep1_in.inflight);
      const Bytes resp = hw.ep1_in.InFlight();
      InDone(dev, hw.ep1_in);
      Run(dap);
      return resp;
    };

    TEST_ASSERT(run_jtag_cmd({CONNECT, static_cast<uint8_t>(Port::JTAG)})[1] ==
                static_cast<uint8_t>(Port::JTAG));
    TEST_ASSERT(
        run_jtag_cmd({static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U})[1] == 0U);
    TEST_ASSERT(run_jtag_cmd({static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U,
                              10U, 0U, 10U, 0U})[1] == 0U);

    jtag.dr_calls = 0U;
    jtag.on_dr = [&](unsigned n)
    {
      if (n == 2U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
    };
    const Bytes jb = run_jtag_cmd(
        {TRANSFER_BLOCK, 0U, 5U, 0U,
         static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2)});
    TEST_ASSERT((jb[1] | (jb[2] << 8U)) < 5U && jb[3] == DDef::DAP_TRANSFER_OK);

    Bytes jm{TRANSFER, 0U, 1U,
             static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2 |
                                  DDef::DAP_TRANSFER_MATCH_VALUE)};
    AppendLe32(jm, 0xCAFEBABEU);
    jtag.dr_calls = 0U;
    jtag.on_dr = [&](unsigned n)
    {
      if (n == 2U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
    };
    const Bytes jmr = run_jtag_cmd(jm);
    TEST_ASSERT(jtag.dr_calls <= 3U);
    TEST_ASSERT(jmr[2] == DDef::DAP_TRANSFER_OK);
  }
}

/**
 * @brief P1-8: 全速下正好 64 字节无 ZLP 的 JTAG_SEQUENCE 须立刻成帧，且批命令须接受
 *        JTAG_CONFIGURE + JTAG_IDCODE + JTAG_SEQUENCE /
 *        Exactly-64-byte JTAG_SEQUENCE at FS without ZLP must frame immediately, and
 *        QUEUE/EXECUTE must support JTAG_CONFIGURE + JTAG_IDCODE + JTAG_SEQUENCE
 */
void TestV2JtagFullSpeed64AndBatchedQueue()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;
  constexpr uint8_t JTAG_SEQUENCE = static_cast<uint8_t>(CommandId::JTAG_SEQUENCE);
  constexpr uint8_t JTAG_CONFIGURE = static_cast<uint8_t>(CommandId::JTAG_CONFIGURE);
  constexpr uint8_t JTAG_IDCODE = static_cast<uint8_t>(CommandId::JTAG_IDCODE);

  JSim::JtagTarget target({
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      jtag(tck, tms, tdi, tdo, 0U);

  V2Bench b(Speed::FULL);
  b.dap.SetJtag(&jtag);
  Enumerate(b.dev, b.hw);
  TEST_ASSERT(ExchangeDapCmd(b, {CONNECT, static_cast<uint8_t>(Port::JTAG)}, false)[1] ==
              static_cast<uint8_t>(Port::JTAG));

  // 构造正好 64 字节的 JTAG_SEQUENCE：2 字节头 + 6*9 字节(64 周期 TMS=1) + 1*8 字节(56
  // 周期) Build an exact 64-byte JTAG_SEQUENCE at FS and verify framing without a closing
  // ZLP
  Bytes seq64{JTAG_SEQUENCE, 7U};
  for (int i = 0; i < 6; ++i)
  {
    seq64.push_back(DDef::JTAG_SEQUENCE_TMS);  // cycles=0 -> 64 (8 bytes)
    for (int j = 0; j < 8; ++j)
    {
      seq64.push_back(0x00U);
    }
  }
  seq64.push_back(56U);  // 56 cycles -> 7 bytes
  for (int j = 0; j < 7; ++j)
  {
    seq64.push_back(0x00U);
  }
  TEST_ASSERT(seq64.size() == 64U);
  HostOut(b.dev, b.hw.ep2_out, seq64);
  Run(b.dap);
  TEST_ASSERT(b.hw.ep1_in.inflight);
  TEST_ASSERT(b.hw.ep1_in.InFlight()[0] == JTAG_SEQUENCE &&
              b.hw.ep1_in.InFlight()[1] == 0U);
  b.DrainIn();

  // QUEUE_COMMANDS / EXECUTE_COMMANDS 混排 JTAG_CONFIGURE + JTAG_IDCODE + JTAG_SEQUENCE
  // Batch JTAG_CONFIGURE + JTAG_IDCODE + JTAG_SEQUENCE inside QUEUE_COMMANDS & EXECUTE
  const Bytes batch_q{QUEUE,
                      3U,
                      JTAG_CONFIGURE,
                      1U,
                      4U,
                      JTAG_IDCODE,
                      0U,
                      JTAG_SEQUENCE,
                      1U,
                      static_cast<uint8_t>(DDef::JTAG_SEQUENCE_TMS | 5U),
                      0x00U};
  const Bytes qr = ExchangeDapCmd(b, batch_q, false);
  TEST_ASSERT(qr[0] == EXECUTE && qr[1] == 3U);
  TEST_ASSERT(qr[2] == JTAG_CONFIGURE && qr[3] == 0U);
  TEST_ASSERT(qr[4] == JTAG_IDCODE && qr[5] == 0U &&
              ReadLe32(qr, 6U) == JSim::JtagDebugPort::JTAG_DP_IDCODE);
  TEST_ASSERT(qr[10] == JTAG_SEQUENCE && qr[11] == 0U);

  Bytes batch_e = batch_q;
  batch_e[0] = EXECUTE;
  const Bytes er = ExchangeDapCmd(b, batch_e, false);
  TEST_ASSERT(er[0] == EXECUTE && er[1] == 3U);
  TEST_ASSERT(er[2] == JTAG_CONFIGURE && er[3] == 0U);
  TEST_ASSERT(er[4] == JTAG_IDCODE && er[5] == 0U &&
              ReadLe32(er, 6U) == JSim::JtagDebugPort::JTAG_DP_IDCODE);
  TEST_ASSERT(er[10] == JTAG_SEQUENCE && er[11] == 0U);
}

/**
 * @brief P1-9: SyncSession 须恢复 match_mask_、SWD TransferPolicy 及拉低中的物理 nRESET /
 *        SyncSession must reset match_mask_, SWD TransferPolicy, and held-low nRESET pin
 */
void TestV2SyncSessionResetsMaskPolicyAndNreset()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct MockResetGpio : LibXR::GPIO
  {
    bool state = true;
    bool Read() override { return state; }
    void Write(bool value) override { state = value; }
    ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
    ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
    ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  };

  Hw hw;
  FakeSwd swd;
  MockResetGpio nreset_pin;
  DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd, &nreset_pin);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t conn[] = {CONNECT, SWD};
  TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);
  const uint8_t cfg[] = {
      static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 4U, 5U, 0U, 0U, 0U};
  TEST_ASSERT(dap.ExecuteExternal(cfg, sizeof(cfg), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);
  TEST_ASSERT(swd.GetTransferPolicy().idle_cycles == 4U &&
              swd.GetTransferPolicy().wait_retry == 5U);

  // 将 match_mask_ 设为仅低 16 位并拉低物理 nRESET / Mask high bits & assert physical
  // nRESET
  const uint8_t set_mask[] = {TRANSFER, 0U,    1U,    DDef::DAP_TRANSFER_MATCH_MASK,
                              0xFFU,    0xFFU, 0x00U, 0x00U};
  TEST_ASSERT(dap.ExecuteExternal(set_mask, sizeof(set_mask), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  const uint8_t drive_low[] = {static_cast<uint8_t>(CommandId::SWJ_PINS),
                               0x00U,
                               DDef::DAP_SWJ_NRESET,
                               0U,
                               0U,
                               0U,
                               0U};
  TEST_ASSERT(dap.ExecuteExternal(drive_low, sizeof(drive_low), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(!nreset_pin.state);

  // 解绑触发 SyncSession / Unbind triggers SyncSession
  SetConfiguration(dev, hw, 0U);
  Run(dap);
  TEST_ASSERT(nreset_pin.state);
  TEST_ASSERT(swd.GetTransferPolicy().idle_cycles == 0U &&
              swd.GetTransferPolicy().wait_retry == 100U);

  // 重建 SWD 连接并用 0xAAAA5678 进行 MATCH_VALUE（FakeSwd 返回 0x12345678），
  // 若 match_mask_ 已恢复为 0xFFFFFFFF 则高 16 位不匹配，返回 DAP_TRANSFER_MISMATCH
  TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);
  const uint8_t match_chk[] = {
      TRANSFER,
      0U,
      1U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_MATCH_VALUE),
      0x78U,
      0x56U,
      0xAAU,
      0xAAU};
  TEST_ASSERT(dap.ExecuteExternal(match_chk, sizeof(match_chk), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT((resp[2] & DDef::DAP_TRANSFER_MISMATCH) != 0U);
}

/**
 * @brief P2-1 & P2-2: 超过 255 字节的 DAP_Info 字符串须截断至 255 字节且带 NUL 结尾；
 *        resp_cap < 4 的 ExecuteExternal(TRANSFER_BLOCK) 对 SWD 和 JTAG 均返回 ARG_ERR /
 *        Over-255-byte DAP_Info strings clamp to 255 NUL-terminated bytes, and
 *        ExecuteExternal(TRANSFER_BLOCK) with resp_cap < 4 returns ARG_ERR for SWD & JTAG
 */
void TestV2InfoStringClampAndSmallBlockCap()
{
  namespace JSim = LibXR::Debug::Sim;
  JSim::JtagTarget target({
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      jtag(tck, tms, tdi, tdo, 0U);

  std::string long_vendor(300U, 'X');
  Hw hw;
  FakeSwd swd;
  DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  DapLinkV2Class<FakeSwd>::InfoStrings info{};
  info.vendor = long_vendor.c_str();
  dap.SetInfoStrings(info);
  dap.SetJtag(&jtag);

  uint8_t big_resp[512] = {};
  uint16_t out_len = 0U;
  const uint8_t q_vendor[] = {INFO, VENDOR_ID};
  TEST_ASSERT(dap.ExecuteExternal(q_vendor, sizeof(q_vendor), big_resp, sizeof(big_resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 2U + 255U);
  TEST_ASSERT(big_resp[0] == INFO && big_resp[1] == 255U);
  TEST_ASSERT(big_resp[2U + 253U] == static_cast<uint8_t>('X'));
  TEST_ASSERT(big_resp[2U + 254U] == 0x00U);

  uint8_t tiny_resp[3] = {};
  const uint8_t blk_req[] = {TRANSFER_BLOCK, 0U, 1U, 0U,
                             LibXR::USB::DapLinkV2Def::DAP_TRANSFER_RNW};
  TEST_ASSERT(dap.ExecuteExternal(blk_req, sizeof(blk_req), tiny_resp, sizeof(tiny_resp),
                                  out_len) == ErrorCode::ARG_ERR);
  const uint8_t conn_jtag[] = {CONNECT, static_cast<uint8_t>(Port::JTAG)};
  TEST_ASSERT(dap.ExecuteExternal(conn_jtag, sizeof(conn_jtag), big_resp,
                                  sizeof(big_resp), out_len) == ErrorCode::OK);
  TEST_ASSERT(dap.ExecuteExternal(blk_req, sizeof(blk_req), tiny_resp, sizeof(tiny_resp),
                                  out_len) == ErrorCode::ARG_ERR);
}

/**
 * @brief R6 P0-2: JTAG Stage-2 RDBUFF WAIT 必须独立重试并计入空闲周期，且受
 *        TRANSFER_ABORT 中止 /
 *        JTAG Stage-2 RDBUFF WAIT must retry independently with IdleClocks and honor
 *        TRANSFER_ABORT
 */
void TestV2JtagStage2WaitRetryAndAbort()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct Stage2WaitJtag : LibXR::Debug::Jtag
  {
    explicit Stage2WaitJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
    ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
    void Close() override { inner_.Close(); }
    ErrorCode ResetTap() override
    {
      current_ir = 0U;
      return inner_.ResetTap();
    }
    ErrorCode GotoState(LibXR::Debug::TapState t) override { return inner_.GotoState(t); }
    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      if (in_lsb != nullptr && bits >= 4U)
      {
        current_ir = static_cast<uint32_t>(in_lsb[0] & 0x0FU);
      }
      return inner_.ShiftIR(bits, in_lsb, out_lsb);
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      if (bits == 35U && in_lsb != nullptr && out_lsb != nullptr &&
          current_ir == LibXR::Debug::JtagProtocol::JTAG_IR_DPACC &&
          (in_lsb[0] & 0x07U) == 0x07U && wait_left > 0U)
      {
        --wait_left;
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x01U;  // raw JTAG Ack::WAIT
        return ErrorCode::OK;
      }
      return inner_.ShiftDR(bits, in_lsb, out_lsb);
    }
    ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
    {
      return inner_.Sequence(c, tms, tdi, tdo);
    }
    void IdleClocks(uint32_t c) override
    {
      idle_sum += c;
      inner_.IdleClocks(c);
    }

    LibXR::Debug::Jtag& inner_;
    uint32_t current_ir = 0U;
    unsigned wait_left = 0U;
    unsigned idle_sum = 0U;
  };

  JSim::JtagTarget target({
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      base_jtag(tck, tms, tdi, tdo, 0U);
  Stage2WaitJtag jtag(base_jtag);

  Hw hw;
  FakeSwd swd;
  DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  dap.SetJtag(&jtag);

  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t conn_jtag[] = {CONNECT, static_cast<uint8_t>(Port::JTAG)};
  TEST_ASSERT(dap.ExecuteExternal(conn_jtag, sizeof(conn_jtag), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  const uint8_t jtag_cfg[] = {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U};
  TEST_ASSERT(dap.ExecuteExternal(jtag_cfg, sizeof(jtag_cfg), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  const uint8_t cfg[] = {
      static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 2U, 3U, 0U, 0U, 0U};
  TEST_ASSERT(dap.ExecuteExternal(cfg, sizeof(cfg), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);

  // 写入 DP CTRL/STAT (0x50000000 -> ACK=0xF0000000) 与 DP SELECT (0x000000F0 选中
  // AP_IDR)
  const uint8_t init_dp[] = {
      TRANSFER, 0U,    2U,    DDef::DAP_TRANSFER_A2, 0x00U,
      0x00U,    0x00U, 0x50U, DDef::DAP_TRANSFER_A3, 0xF0U,
      0x00U,    0x00U, 0x00U,
  };
  TEST_ASSERT(dap.ExecuteExternal(init_dp, sizeof(init_dp), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(resp[1] == 2U && resp[2] == DDef::DAP_TRANSFER_OK);

  // 1) DP 读 Stage-2 RDBUFF WAIT 2 次后在第 3 次成功（retry_count=3, idle_cycles=2）
  jtag.wait_left = 2U;
  jtag.idle_sum = 0U;
  const uint8_t dp_ctrl_read[] = {
      TRANSFER, 0U, 1U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2)};
  TEST_ASSERT(dap.ExecuteExternal(dp_ctrl_read, sizeof(dp_ctrl_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(resp[1] == 1U && resp[2] == DDef::DAP_TRANSFER_OK);
  TEST_ASSERT(out_len == 7U);
  const uint32_t dp_val =
      static_cast<uint32_t>(resp[3]) | (static_cast<uint32_t>(resp[4]) << 8U) |
      (static_cast<uint32_t>(resp[5]) << 16U) | (static_cast<uint32_t>(resp[6]) << 24U);
  TEST_ASSERT((dp_val & 0xF0000000U) == 0xF0000000U);
  TEST_ASSERT(jtag.idle_sum == 8U);  // 1 stage1 + 3 stage2 attempts * 2 idle cycles

  // 2) AP IDR 读 Stage-2 RDBUFF WAIT 2 次后成功
  jtag.wait_left = 2U;
  jtag.idle_sum = 0U;
  const uint8_t ap_idr_read[] = {
      TRANSFER, 0U, 1U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                           DDef::DAP_TRANSFER_A2 | DDef::DAP_TRANSFER_A3)};
  TEST_ASSERT(dap.ExecuteExternal(ap_idr_read, sizeof(ap_idr_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(resp[1] == 1U && resp[2] == DDef::DAP_TRANSFER_OK);
  const uint32_t ap_val =
      static_cast<uint32_t>(resp[3]) | (static_cast<uint32_t>(resp[4]) << 8U) |
      (static_cast<uint32_t>(resp[5]) << 16U) | (static_cast<uint32_t>(resp[6]) << 24U);
  TEST_ASSERT(ap_val == JSim::JtagDebugPort::AP_IDR);
  TEST_ASSERT(jtag.idle_sum == 8U);

  // 3) Stage-2 WAIT 超出 retry_count 后返回 DAP_TRANSFER_WAIT
  jtag.wait_left = 10U;
  TEST_ASSERT(dap.ExecuteExternal(dp_ctrl_read, sizeof(dp_ctrl_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(resp[1] == 0U && resp[2] == DDef::DAP_TRANSFER_WAIT);
  jtag.wait_left = 0U;
}

/**
 * @brief R6 P0-3: EXECUTE_COMMANDS 序列中，若前一条命令期间 USB 解绑或收到
 *        TRANSFER_ABORT，后续 TRANSFER_BLOCK 不得执行 /
 *        Inside EXECUTE_COMMANDS, if USB unbinds or receives TRANSFER_ABORT during an
 *        earlier subcommand, a subsequent TRANSFER_BLOCK must not execute
 */
void TestV2ExecuteCommandsUnbindAndAbortBeforeBlock()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct CountingSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      return FakeSwd::Transfer(req, resp);
    }
  };

  auto build_exec_seq_then_block = []() -> Bytes
  {
    return Bytes{
        EXECUTE,      2U,
        SWJ_SEQUENCE, 1U,
        0xFFU,        TRANSFER_BLOCK,
        0U,           1U,
        0U,           static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
        0x78U,        0x56U,
        0x34U,        0x12U,
    };
  };

  // Case A: USB unbind during SWJ_SEQUENCE stops EXECUTE_COMMANDS before TRANSFER_BLOCK
  {
    Hw hw;
    CountingSwd swd;
    Dap2 dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    Run(dap);
    InDone(dev, hw.ep1_in);
    hw.ep1_in.transfers.clear();

    swd.on_sequence = [&] { SetConfiguration(dev, hw, 0U); };
    HostOut(dev, hw.ep2_out, build_exec_seq_then_block());
    Run(dap);
    TEST_ASSERT(swd.sequences == 1U);
    TEST_ASSERT(swd.transfer_calls == 0U);
  }

  // Case B: TRANSFER_ABORT during SWJ_SEQUENCE prevents trailing TRANSFER_BLOCK
  {
    Hw hw;
    CountingSwd swd;
    Dap2 dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    Run(dap);
    InDone(dev, hw.ep1_in);
    hw.ep1_in.transfers.clear();

    swd.on_sequence = [&] { HostOut(dev, hw.ep2_out, {TRANSFER_ABORT}); };
    HostOut(dev, hw.ep2_out, build_exec_seq_then_block());
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    TEST_ASSERT(swd.sequences == 1U);
    TEST_ASSERT(swd.transfer_calls == 0U);
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U);
    TEST_ASSERT(resps[0].size() == 4U);
    TEST_ASSERT(resps[0][0] == EXECUTE && resps[0][1] == 1U);
    TEST_ASSERT(resps[0][2] == SWJ_SEQUENCE && resps[0][3] == 0U);
  }
}

/**
 * @brief R6 P1-2 & P1-3: 普通 SWD TRANSFER 第 2 次 AP 读校验错不得用 RDBUFF 提交第 1 笔；
 *        SWD wait_retry=1000 期间收到 TRANSFER_ABORT 必须立即终止 /
 *        Normal SWD TRANSFER 2nd AP read parity error must not commit the 1st read via
 *        RDBUFF; SWD wait_retry=1000 must abort promptly on TRANSFER_ABORT
 */
void TestV2SwdNormalTransferParityAndWaitAbort()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct ParityWaitSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    unsigned rdbuff_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (req.port == LibXR::Debug::SwdProtocol::Port::DP && req.rnw && req.addr2b == 3U)
      {
        ++rdbuff_calls;
      }
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  // Case 1 (P1-2): normal TRANSFER AP reads parity error on 2nd / 3rd transfer
  {
    Hw hw;
    ParityWaitSwd swd;
    DapLinkV2Class<ParityWaitSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);

    uint8_t resp[64] = {};
    uint16_t out_len = 0U;
    const uint8_t conn[] = {CONNECT, SWD};
    TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);

    const uint8_t ap_rq =
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                             DDef::DAP_TRANSFER_A2 | DDef::DAP_TRANSFER_A3);
    const uint8_t xfer_2ap[] = {TRANSFER, 0U, 2U, ap_rq, ap_rq};
    swd.transfer_calls = 0U;
    swd.rdbuff_calls = 0U;
    swd.handler = [](const LibXR::Debug::SwdProtocol::Request&,
                     LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = (n != 2U);
      r.rdata = 0xBAD00000U + n;
    };
    TEST_ASSERT(dap.ExecuteExternal(xfer_2ap, sizeof(xfer_2ap), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[1] == 0U);
    TEST_ASSERT(resp[2] == (DDef::DAP_TRANSFER_OK | DDef::DAP_TRANSFER_ERROR));
    TEST_ASSERT(out_len == 3U);
    TEST_ASSERT(swd.rdbuff_calls == 0U);

    const uint8_t xfer_3ap[] = {TRANSFER, 0U, 3U, ap_rq, ap_rq, ap_rq};
    swd.transfer_calls = 0U;
    swd.rdbuff_calls = 0U;
    swd.handler = [](const LibXR::Debug::SwdProtocol::Request&,
                     LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = (n != 3U);
      r.rdata = (n == 2U) ? 0xAABBCCDDU : 0xDEAD0000U;
    };
    TEST_ASSERT(dap.ExecuteExternal(xfer_3ap, sizeof(xfer_3ap), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[1] == 1U);
    TEST_ASSERT(resp[2] == (DDef::DAP_TRANSFER_OK | DDef::DAP_TRANSFER_ERROR));
    TEST_ASSERT(out_len == 7U);
    const uint32_t w0 =
        static_cast<uint32_t>(resp[3]) | (static_cast<uint32_t>(resp[4]) << 8U) |
        (static_cast<uint32_t>(resp[5]) << 16U) | (static_cast<uint32_t>(resp[6]) << 24U);
    TEST_ASSERT(w0 == 0xAABBCCDDU);
    TEST_ASSERT(swd.rdbuff_calls == 0U);
  }

  // Case 2 (P1-3): SWD WAIT retry=1000 aborted on 1st attempt across TRANSFER & BLOCK
  {
    Hw hw;
    ParityWaitSwd swd;
    DapLinkV2Class<ParityWaitSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    HostOut(
        dev, hw.ep2_out,
        {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 0xE8U, 0x03U, 0U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    auto run_abort_wait = [&](const Bytes& req, size_t min_resp_len)
    {
      swd.transfer_calls = 0U;
      swd.rdbuff_calls = 0U;
      swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                        LibXR::Debug::SwdProtocol::Response& r, unsigned n)
      {
        r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
        r.parity_ok = true;
        if (n == 1U)
        {
          HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
        }
      };
      HostOut(dev, hw.ep2_out, req);
      Run(dap);
      while (hw.ep1_in.inflight)
      {
        InDone(dev, hw.ep1_in);
        Run(dap);
      }
      TEST_ASSERT(swd.transfer_calls <= 2U);
      TEST_ASSERT(hw.ep1_in.transfers.size() == 1U);
      TEST_ASSERT(hw.ep1_in.transfers[0].size() >= min_resp_len);
      hw.ep1_in.transfers.clear();

      // Verify transfer_abort_ does not leak into the following transfer
      swd.handler = nullptr;
      HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
      Run(dap);
      while (hw.ep1_in.inflight)
      {
        InDone(dev, hw.ep1_in);
        Run(dap);
      }
      TEST_ASSERT(hw.ep1_in.transfers.size() == 1U);
      TEST_ASSERT(hw.ep1_in.transfers[0][1] == 1U);
      TEST_ASSERT(hw.ep1_in.transfers[0][2] == DDef::DAP_TRANSFER_OK);
      hw.ep1_in.transfers.clear();
    };

    run_abort_wait({TRANSFER, 0U, 1U, 0U, 0x11U, 0x22U, 0x33U, 0x44U}, 3U);
    run_abort_wait({TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW}, 3U);
    run_abort_wait(
        {TRANSFER, 0U, 1U,
         static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW)},
        3U);
    run_abort_wait(
        {TRANSFER, 0U, 1U,
         static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                              DDef::DAP_TRANSFER_MATCH_VALUE),
         0x00U, 0x00U, 0x00U, 0x00U},
        3U);
    run_abort_wait({TRANSFER_BLOCK, 0U, 2U, 0U, 0U, 1U, 0U, 0U, 0U, 2U, 0U, 0U, 0U}, 4U);
    run_abort_wait({TRANSFER_BLOCK, 0U, 2U, 0U, DDef::DAP_TRANSFER_RNW}, 4U);
    run_abort_wait(
        {TRANSFER_BLOCK, 0U, 2U, 0U,
         static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW)},
        4U);
  }
}

/**
 * @brief R6 P1-4: cmd_pool_ 已满时 TRANSFER_ABORT 快速路径直接生效且不占 held_，
 *        同时 usb_exec_active_==0 时不得误中止 ExecuteExternal /
 *        Full cmd_pool_ fast-paths TRANSFER_ABORT without holding OUT, while USB
 *        TRANSFER_ABORT with usb_exec_active_==0 does not abort ExecuteExternal
 */
void TestV2TransferAbortFastPathAndExternalIsolation()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct WaitAbortSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  // Part A: cmd_pool_ (4 slots) full while Step() executes TRANSFER -> 5th packet is
  // TRANSFER_ABORT fast-pathed, releasing OUT immediately and aborting TRANSFER
  {
    Hw hw;
    WaitAbortSwd swd;
    DapLinkV2Class<WaitAbortSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 20U, 0U, 0U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    bool abort_sent = false;
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
      r.parity_ok = true;
      if (n == 1U)
      {
        // Step() holds 1 slot for TRANSFER, so 3 INFO packets fill cmd_pool_ (4/4) with
        // held_n_ == 0; the 4th packet (TRANSFER_ABORT) triggers the fast-path
        for (int i = 0; i < 3; ++i)
        {
          HostOut(dev, hw.ep2_out, {INFO, PACKET_COUNT_ID});
        }
        TEST_ASSERT(hw.ep2_out.inflight);
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
        TEST_ASSERT(hw.ep2_out.inflight);
        abort_sent = true;
      }
    };

    HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    TEST_ASSERT(abort_sent);
    TEST_ASSERT(swd.transfer_calls == 1U);
    TEST_ASSERT(Responses(hw.ep1_in).size() == 4U);
    TEST_ASSERT(Responses(hw.ep1_in)[0][0] == TRANSFER);
    for (size_t i = 1; i <= 3U; ++i)
    {
      TEST_ASSERT(Responses(hw.ep1_in)[i] == (Bytes{INFO, 1U, 0x04U}));
    }
  }

  // Part B: usb_exec_active_ == 0 -> USB TRANSFER_ABORT does not abort ExecuteExternal
  {
    Hw hw;
    WaitAbortSwd swd;
    DapLinkV2Class<WaitAbortSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    uint8_t resp[64] = {};
    uint16_t out_len = 0U;
    const uint8_t conn[] = {CONNECT, SWD};
    const uint8_t cfg[] = {
        static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 3U, 0U, 0U, 0U};
    TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(dap.ExecuteExternal(cfg, sizeof(cfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);

    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
      r.ack = (n <= 2U) ? LibXR::Debug::SwdProtocol::Ack::WAIT
                        : LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = true;
      r.rdata = 0x13572468U;
    };
    const uint8_t dp_read[] = {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW};
    TEST_ASSERT(dap.ExecuteExternal(dp_read, sizeof(dp_read), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(swd.transfer_calls == 3U);
    TEST_ASSERT(resp[1] == 1U && resp[2] == DDef::DAP_TRANSFER_OK);
  }
}

/**
 * @brief R6 P1-6: CancelAsyncResponseWait() 与 Step() 入口必须清除 async_resp_waiting_，
 *        恢复 WaitForWork 对待取命令的可见性 /
 *        CancelAsyncResponseWait() and Step() entry must clear async_resp_waiting_,
 *        restoring WaitForWork visibility of queued commands
 */
void TestV2CancelAsyncWaitAndStepClearsBackpressure()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  for (int i = 0; i < 4; ++i)
  {
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  }
  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));

  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t r[] = {INFO, 1U, i};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, r, sizeof(r)));
  }
  const uint8_t blocked[] = {INFO, 1U, 0xEEU};
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked, sizeof(blocked)));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);

  // CancelAsyncResponseWait() clears async_resp_waiting_ -> queued commands visible
  b.dap.CancelAsyncResponseWait();
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);

  // Re-arm async_resp_waiting_, then clear via Step()
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked, sizeof(blocked)));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  InDone(b.dev, b.hw.ep1_in);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
  TEST_ASSERT(b.dap.Step(0U) == ErrorCode::OK);  // executes one queued command
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
}

/**
 * @brief R6 P1-7 & P1-8: USB 提交上限须受 GetDapPacketSize() 约束；EXECUTE_COMMANDS
 *        剩余仅 1 字节时仍须允许 1 字节 0xFF 非法命令响应 /
 *        USB response staging must be capped by GetDapPacketSize(), and EXECUTE_COMMANDS
 *        with 1 byte remaining must still emit a 1-byte 0xFF invalid-command response
 */
void TestV2FsPacketSizeLimitAndExecuteOneByteTail()
{
  // Full-Speed (in_size=128U -> 2x64B IN slots): GetDapPacketSize() == 64U while
  // RESP_SLOT_SIZE == 1024U
  V2Bench b(Speed::FULL, USBSpec::USB_2_0, 128U);
  const std::string vendor58(58U, 'V');
  Dap2::InfoStrings info{};
  info.vendor = vendor58.c_str();
  b.dap.SetInfoStrings(info);
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  b.Send({CONNECT, SWD});
  b.DrainIn();
  b.hw.ep1_in.transfers.clear();

  // P1-7: fill both IN slots first so subsequent commands use staged resp_pool_
  // (!cur_in_.Valid()), then verify TRANSFER_BLOCK(16 words = 68B) and EXECUTE wrapping
  // it are both capped at 64B GetDapPacketSize()
  b.Send({INFO, PACKET_COUNT_ID});
  b.Send({INFO, PACKET_COUNT_ID});
  b.Send(Block(16U));
  b.Send({EXECUTE, 1U, TRANSFER_BLOCK, 0U, 16U, 0U,
          LibXR::USB::DapLinkV2Def::DAP_TRANSFER_RNW});
  b.DrainIn();
  const auto resps1 = Responses(b.hw.ep1_in);
  TEST_ASSERT(resps1.size() == 4U);
  TEST_ASSERT(resps1[2].size() == 4U);
  TEST_ASSERT(resps1[2][0] == TRANSFER_BLOCK);
  TEST_ASSERT(resps1[2][3] == LibXR::USB::DapLinkV2Def::DAP_TRANSFER_ERROR);
  TEST_ASSERT(resps1[3].size() == 6U);
  TEST_ASSERT(resps1[3][0] == EXECUTE && resps1[3][1] == 1U);
  TEST_ASSERT(resps1[3][5] == LibXR::USB::DapLinkV2Def::DAP_TRANSFER_ERROR);
  b.hw.ep1_in.transfers.clear();

  // P1-8: EXECUTE header(2) + INFO(VENDOR)(2+59=61) = 63 bytes used (1 byte left),
  // followed by vendor opcode 0x80 with len=1 and unhandled cmd_hook -> 1-byte 0xFF
  // emitted at resp[63], total 64 bytes
  auto noop_cmd_hook = [](void*, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                          uint16_t&) -> bool { return false; };
  auto one_byte_len_hook = [](void*, const uint8_t* req, uint16_t avail,
                              uint16_t& len) -> bool
  {
    if (avail >= 1U && req[0] == 0x80U)
    {
      len = 1U;
      return true;
    }
    return false;
  };
  b.dap.SetCommandHook(noop_cmd_hook, nullptr, one_byte_len_hook);
  b.Send({EXECUTE, 2U, INFO, VENDOR_ID, 0x80U});
  b.DrainIn();
  const auto resps2 = Responses(b.hw.ep1_in);
  TEST_ASSERT(resps2.size() == 1U);
  TEST_ASSERT(resps2[0].size() == 64U);
  TEST_ASSERT(resps2[0][0] == EXECUTE && resps2[0][1] == 2U);
  TEST_ASSERT(resps2[0][63] == 0xFFU);
}

/**
 * @brief R7 P0: 单条 TRANSFER(AP_READ, AP_WRITE) 中 CompletePendingApRead 回读 RDBUFF
 *        期间若 USB 解绑，后续 AP_WRITE 不得再触发物理 SWD 事务 /
 *        If USB unbinds during RDBUFF in TRANSFER(AP_READ, AP_WRITE), the following
 *        AP_WRITE must not issue a physical SWD transfer
 */
void TestV2TransferApReadThenWriteUnbindAbort()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  Hw hw;
  HookSwd swd;
  DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(dev, hw.ep2_out,
          {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 0U, 0U, 0U, 0U});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  hw.ep1_in.transfers.clear();

  swd.transfer_calls = 0U;
  swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                    LibXR::Debug::SwdProtocol::Response& r, unsigned n)
  {
    if (n == 2U)
    {
      // CompletePendingApRead() RDBUFF before AP_WRITE unbinds USB
      SetConfiguration(dev, hw, 0U);
    }
    r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
    r.parity_ok = true;
    r.rdata = 0xCAFEBABEU;
  };

  const Bytes ap_read_then_write = {
      TRANSFER,
      0U,
      2U,
      static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW),
      static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
      0x11U,
      0x22U,
      0x33U,
      0x44U,
  };
  HostOut(dev, hw.ep2_out, ap_read_then_write);
  Run(dap);

  TEST_ASSERT(swd.transfer_calls == 2U);  // 1=AP_READ, 2=RDBUFF, no 3rd AP_WRITE

  SetConfiguration(dev, hw, 1U);
  Run(dap);
  swd.handler = nullptr;
  swd.transfer_calls = 0U;
  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  const auto resps = Responses(hw.ep1_in);
  TEST_ASSERT(resps.size() >= 2U);
  TEST_ASSERT(resps.back()[0] == TRANSFER && resps.back()[1] == 1U &&
              resps.back()[2] == DDef::DAP_TRANSFER_OK);
}

/**
 * @brief R7 P1-1: EXECUTE_COMMANDS(TRANSFER, TRANSFER_BLOCK_WRITE) 与
 *        EXECUTE_COMMANDS(CONNECT, TRANSFER_BLOCK_WRITE) 在首条期间收到 abort 后
 *        不得清除并继续执行后续写块 /
 *        Inside EXECUTE_COMMANDS, abort latched during TRANSFER or CONNECT must not be
 *        cleared before the following TRANSFER_BLOCK_WRITE
 */
void TestV2ExecuteCommandsAbortAcrossTransferAndConnectBlock()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void()> on_enter_swd;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode EnterSwd() override
    {
      if (on_enter_swd)
      {
        on_enter_swd();
      }
      return FakeSwd::EnterSwd();
    }

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  // Case A: EXECUTE_COMMANDS(TRANSFER, TRANSFER_BLOCK_WRITE)
  {
    Hw hw;
    HookSwd swd;
    DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
      r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = true;
      r.rdata = 0x12345678U;
    };

    const Bytes cmd = {
        EXECUTE,
        2U,
        TRANSFER,
        0U,
        1U,
        DDef::DAP_TRANSFER_RNW,
        TRANSFER_BLOCK,
        0U,
        1U,
        0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
        0x78U,
        0x56U,
        0x34U,
        0x12U,
    };
    HostOut(dev, hw.ep2_out, cmd);
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    TEST_ASSERT(swd.transfer_calls == 1U);
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U);
    TEST_ASSERT(resps[0][0] == EXECUTE && resps[0][1] == 1U);
  }

  // Case B: EXECUTE_COMMANDS(CONNECT, TRANSFER_BLOCK_WRITE)
  {
    Hw hw;
    HookSwd swd;
    DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    swd.on_enter_swd = [&]() { HostOut(dev, hw.ep2_out, {TRANSFER_ABORT}); };
    swd.transfer_calls = 0U;
    const Bytes cmd = {
        EXECUTE,
        2U,
        CONNECT,
        SWD,
        TRANSFER_BLOCK,
        0U,
        1U,
        0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
        0x78U,
        0x56U,
        0x34U,
        0x12U,
    };
    HostOut(dev, hw.ep2_out, cmd);
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    TEST_ASSERT(swd.transfer_calls == 0U);
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U);
    TEST_ASSERT(resps[0][0] == EXECUTE && resps[0][1] == 1U);
  }
}

/**
 * @brief R7 P1-2: FS 64B MPS + 256B DAP 包长下，带零填充多包 TRANSFER_ABORT 的快速路径
 *        必须设置 pad_base_，使后续全零填充包及下一条真实命令成帧保持完好 /
 *        Under FS 64B MPS and 256B DAP packet size, zero-padded multi-packet
 *        TRANSFER_ABORT on the fast path must update pad_base_ so trailing zero chunks
 *        and the next real command stay framed
 */
void TestV2TransferAbortFastPathZeroPaddedFsFraming()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  Hw hw(2048U);
  HookSwd swd;
  DapLinkV2Class<HookSwd, 64U, 8U, 256U> dap(EPNumber::EP1, EPNumber::EP2, swd);
  DapLinkV2Class<HookSwd, 64U, 8U, 256U>::InfoStrings info{};
  info.vendor = "XRLINK";
  dap.SetInfoStrings(info);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(dev, hw.ep2_out,
          {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 20U, 0U, 0U, 0U});
  HostOut(dev, hw.ep2_out, {INFO, PACKET_SIZE_ID});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  const auto init_resps = Responses(hw.ep1_in);
  TEST_ASSERT(init_resps.size() == 3U);
  TEST_ASSERT(init_resps[2].size() == 4U &&
              (static_cast<uint16_t>(init_resps[2][2]) |
               (static_cast<uint16_t>(init_resps[2][3]) << 8U)) == 256U);
  hw.ep1_in.transfers.clear();

  swd.transfer_calls = 0U;
  swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                    LibXR::Debug::SwdProtocol::Response& r, unsigned n)
  {
    if (n == 1U)
    {
      Bytes abort_chunk0(64U, 0U);
      abort_chunk0[0] = TRANSFER_ABORT;
      const Bytes zeros64(64U, 0U);
      HostOut(dev, hw.ep2_out, abort_chunk0);
      HostOut(dev, hw.ep2_out, zeros64);
      HostOut(dev, hw.ep2_out, zeros64);
      HostOut(dev, hw.ep2_out, zeros64);
      HostOut(dev, hw.ep2_out, {INFO, VENDOR_ID});
    }
    r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
    r.parity_ok = true;
  };

  HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }

  TEST_ASSERT(swd.transfer_calls == 1U);
  const auto resps = Responses(hw.ep1_in);
  TEST_ASSERT(resps.size() == 2U);
  TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][1] == 0U &&
              resps[0][2] == DDef::DAP_TRANSFER_OK);
  TEST_ASSERT(resps[1].size() == 9U && resps[1][0] == INFO && resps[1][1] == 7U);
}

/**
 * @brief R7 P1-3 & P1-5: 空闲/异步转发模式下 USB TRANSFER_ABORT 必须交给 TryTakeCommand()
 *        或由 Step() 无毒消费；ExecuteExternal() 必须前后隔离外部 TRANSFER_ABORT /
 *        In idle/async-forwarder mode USB TRANSFER_ABORT must reach TryTakeCommand()
 *        instead of being dropped, and ExecuteExternal() must isolate TRANSFER_ABORT
 */
void TestV2TransferAbortAsyncForwarderAndExternalIsolation()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  // Part A: Idle / async forwarder via TryTakeCommand() + Step() queued fallback
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
    Bytes padded_abort(64U, 0U);
    padded_abort[0] = TRANSFER_ABORT;
    HostOut(b.dev, b.hw.ep2_out, padded_abort);
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});

    uint8_t cmd_buf[64] = {};
    uint16_t cmd_len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(cmd_len == 1U && cmd_buf[0] == TRANSFER_ABORT);
    TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(cmd_len == 64U && cmd_buf[0] == TRANSFER_ABORT);
    TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(cmd_len == 2U && cmd_buf[0] == INFO);

    b.DrainIn();
    b.hw.ep1_in.transfers.clear();

    // If a queued USB TRANSFER_ABORT is handled by Step(), it drops cleanly with 0-byte
    // response and clears DAP_EXEC_ABORT_BIT so the next Step() TRANSFER succeeds.
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
    HostOut(b.dev, b.hw.ep2_out, {CONNECT, SWD});
    HostOut(b.dev, b.hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
    Run(b.dap);
    b.DrainIn();
    const auto resps = Responses(b.hw.ep1_in);
    TEST_ASSERT(resps.size() == 2U);
    TEST_ASSERT(resps[1][0] == TRANSFER && resps[1][1] == 1U &&
                resps[1][2] == DDef::DAP_TRANSFER_OK);
  }

  // Part B: ExecuteExternal(TRANSFER_ABORT) followed by ExecuteExternal(TRANSFER)
  {
    V2Bench b;
    uint8_t resp[64] = {};
    uint16_t out_len = 0U;
    const uint8_t conn[] = {CONNECT, SWD};
    const uint8_t abort_cmd[] = {TRANSFER_ABORT};
    const uint8_t dp_read[] = {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW};

    TEST_ASSERT(b.dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(b.dap.ExecuteExternal(abort_cmd, sizeof(abort_cmd), resp, sizeof(resp),
                                      out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 0U);
    TEST_ASSERT(b.dap.ExecuteExternal(dp_read, sizeof(dp_read), resp, sizeof(resp),
                                      out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[0] == TRANSFER && resp[1] == 1U && resp[2] == DDef::DAP_TRANSFER_OK);
  }
}

/**
 * @brief R7 P1-4: 所有暂存异步响应排空（staged_outstanding_ == 0）后，即使不调用
 *        SubmitAsyncResponse / CancelAsyncResponseWait / Step，WaitForWork(0, true) 与
 *        WaitForWork(0, false) 也必须恢复看待取 USB 命令 /
 *        Once all staged async responses drain (staged_outstanding_ == 0), WaitForWork
 *        with consume_wake=true/false must auto-clear backpressure and expose queued
 *        commands without calling SubmitAsyncResponse, CancelAsyncResponseWait, or Step
 */
void TestV2AbandonedAsyncBackpressureClearsOnDrainIn()
{
  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  for (int i = 0; i < 4; ++i)
  {
    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  }
  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));

  for (uint8_t i = 0U; i < 6U; ++i)
  {
    const uint8_t r[] = {INFO, 1U, i};
    TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, r, sizeof(r)));
  }
  const uint8_t blocked[] = {INFO, 1U, 0xEEU};
  TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked, sizeof(blocked)));
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::TIMEOUT);

  // Drain all staged IN packets without calling Step()/Run() -> staged_outstanding_ == 0
  // auto-clears waiting flag
  while (b.hw.ep1_in.inflight)
  {
    InDone(b.dev, b.hw.ep1_in);
  }
  TEST_ASSERT(b.dap.WaitForWork(0U, false) == ErrorCode::OK);
  TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
  Run(b.dap);
  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).size() == 9U);  // 6 async + 3 remaining INFO
}

/**
 * @brief R7 P1-6: SWD WRITE_ABORT 在配置大 wait_retry 时遇到 WAIT 并收到 USB
 *        TRANSFER_ABORT 后必须立即中止，不得空转完 1000 次重试 /
 *        SWD WRITE_ABORT configured with high wait_retry must abort promptly on
 *        TRANSFER_ABORT instead of spinning all 1000 WAIT retries
 */
void TestV2SwdWriteAbortWaitRetryPromptAbort()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  Hw hw;
  HookSwd swd;
  DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(
      dev, hw.ep2_out,
      {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 0xE8U, 0x03U, 0U, 0U});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  hw.ep1_in.transfers.clear();

  swd.transfer_calls = 0U;
  swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                    LibXR::Debug::SwdProtocol::Response& r, unsigned n)
  {
    if (n == 1U)
    {
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
    }
    r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
    r.parity_ok = true;
  };

  const uint8_t write_abort[] = {
      static_cast<uint8_t>(CommandId::WRITE_ABORT), 0U, 0x1EU, 0U, 0U, 0U};
  HostOut(dev, hw.ep2_out, Bytes(write_abort, write_abort + sizeof(write_abort)));
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }

  TEST_ASSERT(swd.transfer_calls == 1U);
  const auto resps = Responses(hw.ep1_in);
  TEST_ASSERT(resps.size() == 1U);
  TEST_ASSERT(resps[0].size() == 2U &&
              resps[0][0] == static_cast<uint8_t>(CommandId::WRITE_ABORT) &&
              resps[0][1] == static_cast<uint8_t>(DDef::Status::ERROR));
}

/**
 * @brief R7 P1-7 & P2-2: JTAG Stage-2 RDBUFF WAIT 期间收到 USB TRANSFER_ABORT 须立即
 *        中止；JTAG DP0 回退必须过滤 0xFFFFFFFF 无效 IDCODE /
 *        JTAG Stage-2 RDBUFF WAIT must abort promptly on USB TRANSFER_ABORT, and
 *        JTAG DP0 fallback must reject invalid 0xFFFFFFFF IDCODE values
 */
void TestV2JtagStage2RdbuffWaitAbortAndDp0Filter()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct RdbuffControlJtag : LibXR::Debug::Jtag
  {
    explicit RdbuffControlJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
    ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
    void Close() override { inner_.Close(); }
    ErrorCode ResetTap() override
    {
      current_ir = 0U;
      return inner_.ResetTap();
    }
    ErrorCode GotoState(LibXR::Debug::TapState t) override { return inner_.GotoState(t); }
    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      if (in_lsb != nullptr && bits >= 4U)
      {
        current_ir = static_cast<uint32_t>(in_lsb[0] & 0x0FU);
      }
      return inner_.ShiftIR(bits, in_lsb, out_lsb);
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      if (bits == 35U && in_lsb != nullptr && out_lsb != nullptr &&
          current_ir == LibXR::Debug::JtagProtocol::JTAG_IR_DPACC &&
          (in_lsb[0] & 0x07U) == 0x07U)
      {
        if (force_zero_rdbuff)
        {
          std::memset(out_lsb, 0, 5U);
          out_lsb[0] = 0x02U;  // JTAG Ack::OK + rdata == 0
          return ErrorCode::OK;
        }
        if (rdbuff_wait)
        {
          ++rdbuff_wait_calls;
          if (on_rdbuff_wait)
          {
            on_rdbuff_wait(rdbuff_wait_calls);
          }
          std::memset(out_lsb, 0, 5U);
          out_lsb[0] = 0x01U;  // raw JTAG Ack::WAIT
          return ErrorCode::OK;
        }
      }
      if (force_all_ones_idcode && bits == 32U && out_lsb != nullptr &&
          current_ir == LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE)
      {
        std::memset(out_lsb, 0xFF, 4U);
        return ErrorCode::OK;
      }
      return inner_.ShiftDR(bits, in_lsb, out_lsb);
    }
    ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
    {
      return inner_.Sequence(c, tms, tdi, tdo);
    }
    void IdleClocks(uint32_t c) override { inner_.IdleClocks(c); }

    LibXR::Debug::Jtag& inner_;
    uint32_t current_ir = 0U;
    bool rdbuff_wait = false;
    bool force_zero_rdbuff = false;
    bool force_all_ones_idcode = false;
    unsigned rdbuff_wait_calls = 0U;
    std::function<void(unsigned)> on_rdbuff_wait;
  };

  JSim::JtagTarget target({
      JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                        LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
  });
  JSim::SimTckPin tck(target.wire);
  JSim::SimTmsPin tms(target.wire);
  JSim::SimTdiPin tdi(target.wire);
  JSim::SimTdoPin tdo(target.wire);
  LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                JSim::SimTdoPin>
      base_jtag(tck, tms, tdi, tdo, 0U);
  RdbuffControlJtag jtag(base_jtag);

  Hw hw;
  FakeSwd swd;
  DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  dap.SetJtag(&jtag);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  HostOut(dev, hw.ep2_out, {CONNECT, static_cast<uint8_t>(Port::JTAG)});
  HostOut(dev, hw.ep2_out, {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U});
  HostOut(
      dev, hw.ep2_out,
      {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 0xE8U, 0x03U, 0U, 0U});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  hw.ep1_in.transfers.clear();

  // Part A: USB TRANSFER_ABORT stops JTAG Stage-2 RDBUFF retry after 1 attempt
  jtag.rdbuff_wait = true;
  jtag.rdbuff_wait_calls = 0U;
  jtag.on_rdbuff_wait = [&](unsigned n)
  {
    if (n == 1U)
    {
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
    }
  };
  HostOut(dev, hw.ep2_out,
          {TRANSFER, 0U, 1U,
           static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2)});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  TEST_ASSERT(jtag.rdbuff_wait_calls == 1U);
  const auto resps = Responses(hw.ep1_in);
  TEST_ASSERT(resps.size() == 1U);
  TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][1] == 0U &&
              resps[0][2] == DDef::DAP_TRANSFER_OK);

  // Part B: DP0 RDBUFF == 0 with stuck-high ReadIdCode() == 0xFFFFFFFF is filtered out
  jtag.rdbuff_wait = false;
  jtag.force_zero_rdbuff = true;
  jtag.force_all_ones_idcode = true;
  uint8_t ext_resp[64] = {};
  uint16_t ext_len = 0U;
  const uint8_t dp0_read[] = {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW};
  TEST_ASSERT(dap.ExecuteExternal(dp0_read, sizeof(dp0_read), ext_resp, sizeof(ext_resp),
                                  ext_len) == ErrorCode::OK);
  TEST_ASSERT(ext_len == 7U && ext_resp[1] == 1U && ext_resp[2] == DDef::DAP_TRANSFER_OK);
  const uint32_t filtered_dp0 = static_cast<uint32_t>(ext_resp[3]) |
                                (static_cast<uint32_t>(ext_resp[4]) << 8U) |
                                (static_cast<uint32_t>(ext_resp[5]) << 16U) |
                                (static_cast<uint32_t>(ext_resp[6]) << 24U);
  TEST_ASSERT(filtered_dp0 == 0U);

  // Valid IDCODE fallback still recovers target IDCODE
  jtag.force_all_ones_idcode = false;
  TEST_ASSERT(dap.ExecuteExternal(dp0_read, sizeof(dp0_read), ext_resp, sizeof(ext_resp),
                                  ext_len) == ErrorCode::OK);
  TEST_ASSERT(ext_len == 7U && ext_resp[1] == 1U && ext_resp[2] == DDef::DAP_TRANSFER_OK);
  const uint32_t valid_dp0 = static_cast<uint32_t>(ext_resp[3]) |
                             (static_cast<uint32_t>(ext_resp[4]) << 8U) |
                             (static_cast<uint32_t>(ext_resp[5]) << 16U) |
                             (static_cast<uint32_t>(ext_resp[6]) << 24U);
  TEST_ASSERT(valid_dp0 == JSim::JtagDebugPort::JTAG_DP_IDCODE);
}

/**
 * @brief R8 P1-1: 空闲时到达并因 cmd_pool_ 满而暂存于 held_[] 的 TRANSFER_ABORT，
 *        在后续 Step() 执行期间被 DrainHeldPackets() 排空时不得误中止正在执行的命令 /
 *        A TRANSFER_ABORT received while idle and buffered in held_[] when cmd_pool_
 *        is full must remember abort_decided_idle and never abort a later active Step()
 *        command when drained mid-execution
 */
void TestV2IdleTransferAbortHeldDoesNotAbortLaterCommand()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;
    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  struct CustomDap : public DapLinkV2Class<HookSwd>
  {
    using DapLinkV2Class<HookSwd>::DapLinkV2Class;
    bool block_service = false;
    void TriggerService() { OnService(false); }

   protected:
    void OnService(bool in_isr) override
    {
      if (!block_service)
      {
        DapLinkV2Class<HookSwd>::OnService(in_isr);
      }
    }
  };

  Hw hw;
  HookSwd swd;
  CustomDap dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(dev, hw.ep2_out,
          {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 2U, 0U, 0U, 0U});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  hw.ep1_in.transfers.clear();

  // Part A: Two consecutive idle TRANSFER_ABORT packets buffered in held_[] while
  // cmd_pool_ is full must both preserve arrival_exec == IDLE and never abort a later
  // active Step() TRANSFER when DrainHeldPackets() runs mid-execution.
  {
    dap.block_service = true;
    for (int i = 0; i < 3; ++i)
    {
      HostOut(dev, hw.ep2_out, {INFO, PACKET_COUNT_ID});
    }
    HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
    HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
    HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});

    uint8_t cmd_buf[64] = {};
    uint16_t cmd_len = 0U;
    uint32_t epoch = 0U;
    for (int i = 0; i < 3; ++i)
    {
      TEST_ASSERT(dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    }

    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        dap.block_service = false;
        dap.TriggerService();
      }
      r.ack = (n <= 2U) ? LibXR::Debug::SwdProtocol::Ack::WAIT
                        : LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = true;
      r.rdata = 0x11223344U;
    };
    TEST_ASSERT(dap.Step(0U) == ErrorCode::OK);
    TEST_ASSERT(swd.transfer_calls == 3U);

    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
    }
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U);
    TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][1] == 1U &&
                resps[0][2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(cmd_len == 1U && cmd_buf[0] == TRANSFER_ABORT);
    TEST_ASSERT(dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(cmd_len == 1U && cmd_buf[0] == TRANSFER_ABORT);
    hw.ep1_in.transfers.clear();
  }

  // Part B: A TRANSFER_ABORT arriving while held_n_ > 0 during active seq S captures
  // arrival_exec == (seq S | ACTIVE) and must be dropped as ALREADY_ENDED (without
  // aborting seq S+2 or forwarding to TryTakeCommand) when drained during seq S+2.
  {
    dap.block_service = true;
    HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
    HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
    HostOut(dev, hw.ep2_out, {INFO, PACKET_COUNT_ID});
    HostOut(dev, hw.ep2_out, {INFO, PACKET_COUNT_ID});
    // cmd_pool_ now full (4 slots); next packet stays in held_[0] so held_n_ == 1.
    HostOut(dev, hw.ep2_out, {INFO, PACKET_COUNT_ID});

    // Execute TRANSFER #1; during attempt 1, TRANSFER_ABORT arrives while held_n_ == 1.
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      }
      r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = true;
      r.rdata = 0x22334455U;
    };
    TEST_ASSERT(dap.Step(0U) == ErrorCode::OK);
    TEST_ASSERT(swd.transfer_calls == 1U);

    // Execute TRANSFER #2; on attempt 1, unblocking service drains held_[0..1] while
    // seq S+2 is active. held_[1] (TRANSFER_ABORT from seq S) must be dropped cleanly.
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U)
      {
        dap.block_service = false;
        dap.TriggerService();
      }
      r.ack = (n <= 2U) ? LibXR::Debug::SwdProtocol::Ack::WAIT
                        : LibXR::Debug::SwdProtocol::Ack::OK;
      r.parity_ok = true;
      r.rdata = 0x55667788U;
    };
    TEST_ASSERT(dap.Step(0U) == ErrorCode::OK);
    TEST_ASSERT(swd.transfer_calls == 3U);

    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
    }
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 2U);
    TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][2] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(resps[1][0] == TRANSFER && resps[1][2] == DDef::DAP_TRANSFER_OK);

    // Remaining queued commands must only be the 3 INFO packets (no stale
    // TRANSFER_ABORT).
    uint8_t cmd_buf[64] = {};
    uint16_t cmd_len = 0U;
    uint32_t epoch = 0U;
    for (int i = 0; i < 3; ++i)
    {
      TEST_ASSERT(dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
      TEST_ASSERT(cmd_buf[0] == INFO);
    }
    TEST_ASSERT(!dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  }
}

/**
 * @brief R8 P1-2: 空命令队列（cmd_queued_ == 0）异步背压期间排空所有暂存响应后，
 *        consume_wake == false/true 的阻塞 WaitForWork 均不得丢唤醒死锁，且消费后不空转 /
 *        With an empty command queue (cmd_queued_ == 0), draining all staged responses
 *        must wake WaitForWork(consume_wake=false/true) without deadlock and stop
 *        spinning once consumed
 */
void TestV2EmptyQueueAsyncDrainRecovery()
{
  // Part A: blocking WaitForWork(2000, false) -> WaitForWork(0, true) -> WaitForWork(0,
  // true) == TIMEOUT
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t cmd_buf[64] = {};
    uint16_t cmd_len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);  // cmd_queued_ == 0

    for (uint8_t i = 0U; i < 6U; ++i)
    {
      const uint8_t r[] = {INFO, 1U, i};
      TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, r, sizeof(r)));
    }
    const uint8_t blocked[] = {INFO, 1U, 0xEEU};
    TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked, sizeof(blocked)));

    std::atomic<uint32_t> wait_res{99U};
    std::thread waiter(
        [&]
        {
          const ErrorCode ec = b.dap.WaitForWork(2000U, false);
          wait_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
        });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    while (b.hw.ep1_in.inflight)
    {
      InDone(b.dev, b.hw.ep1_in);
    }
    waiter.join();
    TEST_ASSERT(wait_res.load(std::memory_order_acquire) ==
                static_cast<uint32_t>(ErrorCode::OK));

    // Consumer WaitForWork(0, true) still sees drained wakeup and clears waiting flag
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::OK);
    // Queue is empty and waiting flag cleared -> must sleep/TIMEOUT cleanly (no spin)
    TEST_ASSERT(b.dap.WaitForWork(0U, true) == ErrorCode::TIMEOUT);
  }

  // Part B: blocking WaitForWork(2000, true) wakes directly on empty queue drain
  {
    V2Bench b;
    Enumerate(b.dev, b.hw);
    Run(b.dap);

    HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
    uint8_t cmd_buf[64] = {};
    uint16_t cmd_len = 0U;
    uint32_t epoch = 0U;
    TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));

    for (uint8_t i = 0U; i < 6U; ++i)
    {
      const uint8_t r[] = {INFO, 1U, i};
      TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, r, sizeof(r)));
    }
    const uint8_t blocked[] = {INFO, 1U, 0xEEU};
    TEST_ASSERT(!b.dap.SubmitAsyncResponse(epoch, blocked, sizeof(blocked)));

    std::atomic<uint32_t> wait_res{99U};
    std::thread waiter(
        [&]
        {
          const ErrorCode ec = b.dap.WaitForWork(2000U, true);
          wait_res.store(static_cast<uint32_t>(ec), std::memory_order_release);
        });
    TEST_ASSERT(WaitUntil([&] { return b.dap.WaitArmed(); }));
    while (b.hw.ep1_in.inflight)
    {
      InDone(b.dev, b.hw.ep1_in);
    }
    waiter.join();
    TEST_ASSERT(wait_res.load(std::memory_order_acquire) ==
                static_cast<uint32_t>(ErrorCode::OK));
    // If waiter woke mid-drain (before staged_outstanding_ reached 0), consume at most
    // one final drained wakeup; the queue is empty so no further spin is allowed.
    ErrorCode post = b.dap.WaitForWork(0U, true);
    if (post == ErrorCode::OK)
    {
      post = b.dap.WaitForWork(0U, true);
    }
    TEST_ASSERT(post == ErrorCode::TIMEOUT);
  }
}

/**
 * @brief R8 P1-3: 尾部 posted AP 写检查返回真实 FAULT 时即使同步触发了
 *        TRANSFER_ABORT，SWD/JTAG 的 TRANSFER 与 TRANSFER_BLOCK 均须保留 FAULT /
 *        Real FAULT returned by tail posted-AP write checks must be preserved across SWD
 *        and JTAG TRANSFER/TRANSFER_BLOCK even when TRANSFER_ABORT arrives during the
 *        tail RDBUFF / CTRL_STAT check
 */
void TestV2TailAbortPreservesObservedRealFault()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;
    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  // Case A & B: SWD TRANSFER(AP write) and TRANSFER_BLOCK(AP write) tail FAULT
  {
    Hw hw;
    HookSwd swd;
    DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 3U, 0U, 0U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    auto arm_tail_fault = [&]()
    {
      swd.transfer_calls = 0U;
      swd.handler = [&](const LibXR::Debug::SwdProtocol::Request& req,
                        LibXR::Debug::SwdProtocol::Response& r, unsigned n)
      {
        if (n == 1U && req.port == LibXR::Debug::SwdProtocol::Port::AP && !req.rnw)
        {
          r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
          r.parity_ok = true;
          return;
        }
        // Tail RDBUFF check observes real FAULT while TRANSFER_ABORT also arrives
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
        r.ack = LibXR::Debug::SwdProtocol::Ack::FAULT;
        r.parity_ok = true;
      };
    };

    arm_tail_fault();
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP), 0x01U,
             0x02U, 0x03U, 0x04U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    arm_tail_fault();
    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 1U, 0U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
             0x05U, 0x06U, 0x07U, 0x08U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 2U);
    TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][1] == 1U &&
                resps[0][2] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[1][0] == TRANSFER_BLOCK && resps[1][1] == 1U &&
                resps[1][3] == DDef::DAP_TRANSFER_FAULT);
  }

  // Case C & D: JTAG TRANSFER(AP write) and TRANSFER_BLOCK(AP write) tail FAULT
  {
    struct TailFaultJtag : LibXR::Debug::Jtag
    {
      explicit TailFaultJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
      ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
      void Close() override { inner_.Close(); }
      ErrorCode ResetTap() override
      {
        current_ir = 0U;
        return inner_.ResetTap();
      }
      ErrorCode GotoState(LibXR::Debug::TapState t) override
      {
        return inner_.GotoState(t);
      }
      ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
      {
        if (in_lsb != nullptr && bits >= 4U)
        {
          current_ir = static_cast<uint32_t>(in_lsb[0] & 0x0FU);
        }
        return inner_.ShiftIR(bits, in_lsb, out_lsb);
      }
      ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
      {
        if (bits == 35U && in_lsb != nullptr && out_lsb != nullptr &&
            current_ir == LibXR::Debug::JtagProtocol::JTAG_IR_DPACC &&
            (in_lsb[0] & 0x07U) == 0x07U && inject_rdbuff_ack != 0xFFU)
        {
          if (on_tail_rdbuff)
          {
            on_tail_rdbuff();
          }
          std::memset(out_lsb, 0, 5U);
          // MapJtagAck: 0x04 -> Ack::FAULT (DAP_TRANSFER_FAULT=4); 0x00 -> Ack::NO_ACK
          // (7).
          out_lsb[0] = inject_rdbuff_ack;
          return ErrorCode::OK;
        }
        return inner_.ShiftDR(bits, in_lsb, out_lsb);
      }
      ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
      {
        return inner_.Sequence(c, tms, tdi, tdo);
      }
      void IdleClocks(uint32_t c) override { inner_.IdleClocks(c); }

      LibXR::Debug::Jtag& inner_;
      uint32_t current_ir = 0U;
      uint8_t inject_rdbuff_ack = 0xFFU;
      std::function<void()> on_tail_rdbuff;
    };

    JSim::JtagTarget target({
        JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                          LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
    });
    JSim::SimTckPin tck(target.wire);
    JSim::SimTmsPin tms(target.wire);
    JSim::SimTdiPin tdi(target.wire);
    JSim::SimTdoPin tdo(target.wire);
    LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                  JSim::SimTdoPin>
        base_jtag(tck, tms, tdi, tdo, 0U);
    TailFaultJtag jtag(base_jtag);

    Hw hw;
    FakeSwd swd;
    DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    dap.SetJtag(&jtag);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, static_cast<uint8_t>(Port::JTAG)});
    HostOut(dev, hw.ep2_out, {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U});
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 3U, 0U, 0U, 0U});
    // Power up DP so posted AP write completes stage-1 cleanly
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_A2, 0x00U, 0x00U, 0x00U, 0x50U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    jtag.on_tail_rdbuff = [&]() { HostOut(dev, hw.ep2_out, {TRANSFER_ABORT}); };

    // Case C: raw JTAG ACK 0x04 -> Ack::FAULT -> exact DAP_TRANSFER_FAULT
    jtag.inject_rdbuff_ack = 0x04U;
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP), 0x11U,
             0x22U, 0x33U, 0x44U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 1U, 0U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
             0x55U, 0x66U, 0x77U, 0x88U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    // Case D: raw JTAG ACK 0x00 -> Ack::NO_ACK -> exact 7U
    jtag.inject_rdbuff_ack = 0x00U;
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP), 0x99U,
             0xAAU, 0xBBU, 0xCCU});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 1U, 0U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
             0xDDU, 0xEEU, 0xFFU, 0x00U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 4U);
    TEST_ASSERT(resps[0][0] == TRANSFER && resps[0][1] == 1U &&
                resps[0][2] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[1][0] == TRANSFER_BLOCK && resps[1][1] == 1U &&
                resps[1][3] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[2][0] == TRANSFER && resps[2][1] == 1U && resps[2][2] == 7U);
    TEST_ASSERT(resps[3][0] == TRANSFER_BLOCK && resps[3][1] == 1U && resps[3][3] == 7U);
  }
}

/**
 * @brief R8 P1-4 & P2-2: SubmitAsyncResponse 不得向 USB 发送 TRANSFER_ABORT 响应；
 *        Swd::TransferWithRetry 必须保持原两参数成员函数指针签名 /
 *        SubmitAsyncResponse must silently drop TRANSFER_ABORT responses so wireless
 *        failures cannot desync USB framing, and Swd::TransferWithRetry must keep its
 *        original 2-argument member-function-pointer signature
 */
void TestV2SubmitAsyncDropsAbortAndSwdSignatureCompat()
{
  ErrorCode (LibXR::Debug::Swd::* const legacy_ptr)(
      const LibXR::Debug::SwdProtocol::Request&, LibXR::Debug::SwdProtocol::Response&) =
      &LibXR::Debug::Swd::TransferWithRetry;
  TEST_ASSERT(legacy_ptr != nullptr);

  V2Bench b;
  Enumerate(b.dev, b.hw);
  Run(b.dap);

  HostOut(b.dev, b.hw.ep2_out, {TRANSFER_ABORT});
  HostOut(b.dev, b.hw.ep2_out, {INFO, PACKET_COUNT_ID});
  uint8_t cmd_buf[64] = {};
  uint16_t cmd_len = 0U;
  uint32_t epoch = 0U;
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(cmd_buf[0] == TRANSFER_ABORT);

  // Even if an async forwarder accidentally attempts SubmitAsyncResponse for
  // TRANSFER_ABORT, DapLinkV2Class drops it cleanly with zero USB IN packet.
  const uint8_t spurious_abort_err[] = {TRANSFER_ABORT, 0xFFU};
  TEST_ASSERT(
      b.dap.SubmitAsyncResponse(epoch, spurious_abort_err, sizeof(spurious_abort_err)));
  b.DrainIn();
  TEST_ASSERT(Responses(b.hw.ep1_in).empty());

  // Next queued INFO still gets its exact 1:1 response
  TEST_ASSERT(b.dap.TryTakeCommand(cmd_buf, sizeof(cmd_buf), cmd_len, epoch));
  TEST_ASSERT(cmd_buf[0] == INFO);
  const uint8_t info_ok[] = {INFO, 1U, 4U};
  TEST_ASSERT(b.dap.SubmitAsyncResponse(epoch, info_ok, sizeof(info_ok)));
  b.DrainIn();
  const auto resps = Responses(b.hw.ep1_in);
  TEST_ASSERT(resps.size() == 1U && resps[0].size() == 3U && resps[0][0] == INFO &&
              resps[0][2] == 4U);
}

/**
 * @brief R9 P1-2 & P1-3: SWD 块读写尾部 RDBUFF 遇 WAIT+ABORT 返回 OK，且
 *        SWD/JTAG 在块写、MatchValue 及连续 AP 读失败时均保留已观测的真实 FAULT /
 *        SWD block write/read tail RDBUFF WAIT+ABORT returns DAP_TRANSFER_OK, and
 *        concurrent TRANSFER_ABORT never masks observed real FAULT in block writes,
 *        SWD/JTAG MATCH_VALUE, or 2nd AP read paths
 */
void TestV2AbortOutcomeAndFaultPreservation()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    std::function<void(const LibXR::Debug::SwdProtocol::Request&,
                       LibXR::Debug::SwdProtocol::Response&, unsigned)>
        handler;
    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (handler)
      {
        handler(req, resp, transfer_calls);
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  // SWD scenarios: R9 P1-2 (tail RDBUFF WAIT+ABORT) & R9 P1-3 (preserve real FAULT)
  {
    Hw hw;
    HookSwd swd;
    DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, SWD});
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 2U, 0U, 2U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    // 1. SWD TRANSFER_BLOCK AP write tail RDBUFF WAIT + TRANSFER_ABORT -> DAP_TRANSFER_OK
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request& req,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned)
    {
      if (req.port == LibXR::Debug::SwdProtocol::Port::AP)
      {
        r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
        r.parity_ok = true;
        return;
      }
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
      r.parity_ok = true;
    };
    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 1U, 0U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
             0x01U, 0x02U, 0x03U, 0x04U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    // 2. SWD TRANSFER_BLOCK AP read (count=2) tail RDBUFF WAIT + TRANSFER_ABORT ->
    // DAP_TRANSFER_OK, done == 1
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request& req,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned)
    {
      if (req.port == LibXR::Debug::SwdProtocol::Port::AP)
      {
        r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
        r.parity_ok = true;
        r.rdata = 0xCAFEBABEU;
        return;
      }
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      r.ack = LibXR::Debug::SwdProtocol::Ack::WAIT;
      r.parity_ok = true;
    };
    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 2U, 0U,
             static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW)});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    // 3. SWD TRANSFER_BLOCK AP write item 1 FAULT + concurrent TRANSFER_ABORT -> FAULT
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned)
    {
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      r.ack = LibXR::Debug::SwdProtocol::Ack::FAULT;
      r.parity_ok = true;
    };
    HostOut(dev, hw.ep2_out,
            {TRANSFER_BLOCK, 0U, 1U, 0U, static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP),
             0x11U, 0x22U, 0x33U, 0x44U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    // 4. SWD TRANSFER MATCH_VALUE (AP & DP) FAULT + concurrent TRANSFER_ABORT -> FAULT
    swd.transfer_calls = 0U;
    swd.handler = [&](const LibXR::Debug::SwdProtocol::Request& req,
                      LibXR::Debug::SwdProtocol::Response& r, unsigned n)
    {
      if (n == 1U && req.port == LibXR::Debug::SwdProtocol::Port::AP)
      {
        r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
        r.parity_ok = true;
        return;
      }
      HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
      r.ack = LibXR::Debug::SwdProtocol::Ack::FAULT;
      r.parity_ok = true;
    };
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U,
             static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                                  DDef::DAP_TRANSFER_MATCH_VALUE),
             0x01U, 0x02U, 0x03U, 0x04U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    swd.transfer_calls = 0U;
    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U,
             static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW |
                                  DDef::DAP_TRANSFER_MATCH_VALUE | DDef::DAP_TRANSFER_A2),
             0x01U, 0x02U, 0x03U, 0x04U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    // 5. SWD TRANSFER 2nd AP read FAULT + TRANSFER_ABORT -> FAULT
    // 6. SWD TRANSFER_BLOCK AP read (count=2) 2nd read FAULT + TRANSFER_ABORT -> FAULT
    auto arm_2nd_ap_fault = [&]()
    {
      swd.transfer_calls = 0U;
      swd.handler = [&](const LibXR::Debug::SwdProtocol::Request&,
                        LibXR::Debug::SwdProtocol::Response& r, unsigned n)
      {
        if (n == 1U)
        {
          r.ack = LibXR::Debug::SwdProtocol::Ack::OK;
          r.parity_ok = true;
          r.rdata = 0x11112222U;
          return;
        }
        HostOut(dev, hw.ep2_out, {TRANSFER_ABORT});
        r.ack = LibXR::Debug::SwdProtocol::Ack::FAULT;
        r.parity_ok = true;
      };
    };

    arm_2nd_ap_fault();
    const uint8_t ap_rd_rq =
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW);
    HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 2U, ap_rd_rq, ap_rd_rq});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    arm_2nd_ap_fault();
    HostOut(dev, hw.ep2_out, {TRANSFER_BLOCK, 0U, 2U, 0U, ap_rd_rq});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }

    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 7U);
    TEST_ASSERT(resps[0][0] == TRANSFER_BLOCK && resps[0][1] == 1U &&
                resps[0][3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(resps[1][0] == TRANSFER_BLOCK && resps[1][1] == 1U &&
                resps[1][3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(resps[2][0] == TRANSFER_BLOCK && resps[2][1] == 0U &&
                resps[2][3] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[3][0] == TRANSFER && resps[3][2] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[4][0] == TRANSFER && resps[4][2] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[5][0] == TRANSFER && resps[5][2] == DDef::DAP_TRANSFER_FAULT);
    TEST_ASSERT(resps[6][0] == TRANSFER_BLOCK && resps[6][3] == DDef::DAP_TRANSFER_FAULT);
  }

  // JTAG TRANSFER MATCH_VALUE FAULT + concurrent TRANSFER_ABORT -> FAULT
  {
    struct MatchFaultJtag : LibXR::Debug::Jtag
    {
      explicit MatchFaultJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
      ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
      void Close() override { inner_.Close(); }
      ErrorCode ResetTap() override
      {
        current_ir = 0U;
        return inner_.ResetTap();
      }
      ErrorCode GotoState(LibXR::Debug::TapState t) override
      {
        return inner_.GotoState(t);
      }
      ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
      {
        if (in_lsb != nullptr && bits >= 4U)
        {
          current_ir = static_cast<uint32_t>(in_lsb[0] & 0x0FU);
        }
        return inner_.ShiftIR(bits, in_lsb, out_lsb);
      }
      ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
      {
        if (bits == 35U && in_lsb != nullptr && out_lsb != nullptr &&
            current_ir == LibXR::Debug::JtagProtocol::JTAG_IR_DPACC &&
            (in_lsb[0] & 0x07U) == 0x07U && inject_rdbuff_fault)
        {
          if (on_rdbuff)
          {
            on_rdbuff();
          }
          std::memset(out_lsb, 0, 5U);
          out_lsb[0] = 0x04U;  // JTAG Ack::FAULT
          return ErrorCode::OK;
        }
        return inner_.ShiftDR(bits, in_lsb, out_lsb);
      }
      ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
      {
        return inner_.Sequence(c, tms, tdi, tdo);
      }
      void IdleClocks(uint32_t c) override { inner_.IdleClocks(c); }

      LibXR::Debug::Jtag& inner_;
      uint32_t current_ir = 0U;
      bool inject_rdbuff_fault = false;
      std::function<void()> on_rdbuff;
    };

    JSim::JtagTarget target({
        JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                          LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
    });
    JSim::SimTckPin tck(target.wire);
    JSim::SimTmsPin tms(target.wire);
    JSim::SimTdiPin tdi(target.wire);
    JSim::SimTdoPin tdo(target.wire);
    LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                  JSim::SimTdoPin>
        base_jtag(tck, tms, tdi, tdo, 0U);
    MatchFaultJtag jtag(base_jtag);

    Hw hw;
    FakeSwd swd;
    DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    dap.SetJtag(&jtag);
    FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
    Enumerate(dev, hw);
    Run(dap);

    HostOut(dev, hw.ep2_out, {CONNECT, static_cast<uint8_t>(Port::JTAG)});
    HostOut(dev, hw.ep2_out, {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U});
    HostOut(dev, hw.ep2_out,
            {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 2U, 0U, 2U, 0U});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    hw.ep1_in.transfers.clear();

    jtag.inject_rdbuff_fault = true;
    jtag.on_rdbuff = [&]() { HostOut(dev, hw.ep2_out, {TRANSFER_ABORT}); };

    HostOut(dev, hw.ep2_out,
            {TRANSFER, 0U, 1U,
             static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW |
                                  DDef::DAP_TRANSFER_MATCH_VALUE | DDef::DAP_TRANSFER_A2),
             0xAAU, 0xBBU, 0xCCU, 0xDDU});
    Run(dap);
    while (hw.ep1_in.inflight)
    {
      InDone(dev, hw.ep1_in);
      Run(dap);
    }
    const auto resps = Responses(hw.ep1_in);
    TEST_ASSERT(resps.size() == 1U && resps[0][0] == TRANSFER &&
                resps[0][2] == DDef::DAP_TRANSFER_FAULT);
  }
}

/**
 * @brief RequestExternalAbort() 契约测试：空闲调用不污染后续 ExecuteExternal()，在途
 *        ExecuteExternal() 可被跨上下文即时中止且后续恢复正常，Active Step() 期间调用不
 *        得打断 USB 传输 / RequestExternalAbort() contract: idle call does not poison a
 *        later ExecuteExternal(), in-flight ExecuteExternal() aborts promptly and leaves
 *        next call clean, and calls during active Step() do not abort the USB transfer
 */
void TestV2RequestExternalAbort()
{
  namespace DDef = LibXR::USB::DapLinkV2Def;
  using Ack = LibXR::Debug::SwdProtocol::Ack;

  struct HookSwd : FakeSwd
  {
    unsigned transfer_calls = 0U;
    bool return_wait = false;
    std::function<void(unsigned)> on_transfer;

    ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                       LibXR::Debug::SwdProtocol::Response& resp) override
    {
      ++transfer_calls;
      if (on_transfer)
      {
        on_transfer(transfer_calls);
      }
      if (return_wait)
      {
        resp.rdata = 0U;
        resp.ack = Ack::WAIT;
        resp.parity_ok = true;
        return ErrorCode::OK;
      }
      return FakeSwd::Transfer(req, resp);
    }
  };

  Hw hw;
  HookSwd swd;
  LibXR::USB::DapLinkV2Class<HookSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
  FakeUsb dev(hw, {{&dap}}, Speed::FULL, USBSpec::USB_2_0);
  Enumerate(dev, hw);
  Run(dap);

  uint8_t resp[64] = {};
  uint16_t out_len = 0U;
  const uint8_t conn[] = {CONNECT, SWD};
  const uint8_t xfer_cfg[] = {
      static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 4U, 0U, 0U, 0U};
  const uint8_t dp_read[] = {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW};

  TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
              ErrorCode::OK);
  TEST_ASSERT(dap.ExecuteExternal(xfer_cfg, sizeof(xfer_cfg), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);

  // 1. 空闲时调用 RequestExternalAbort()，后续 ExecuteExternal() 入口自动清除且不被中止
  //    Idle RequestExternalAbort() is cleared on next ExecuteExternal() entry
  dap.RequestExternalAbort();
  TEST_ASSERT(dap.ExecuteExternal(dp_read, sizeof(dp_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 7U && resp[0] == TRANSFER && resp[1] == 1U &&
              resp[2] == DDef::DAP_TRANSFER_OK);

  // 2. 在途 ExecuteExternal() 重试 WAIT 时跨上下文调用 RequestExternalAbort()，立即中止
  //    In-flight ExecuteExternal() WAIT retry aborts cleanly on RequestExternalAbort()
  swd.transfer_calls = 0U;
  swd.return_wait = true;
  swd.on_transfer = [&](unsigned n)
  {
    if (n == 1U)
    {
      dap.RequestExternalAbort();
    }
  };
  TEST_ASSERT(dap.ExecuteExternal(dp_read, sizeof(dp_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(swd.transfer_calls == 1U);
  TEST_ASSERT(out_len == 3U && resp[0] == TRANSFER && resp[1] == 0U &&
              resp[2] == DDef::DAP_TRANSFER_OK);

  swd.on_transfer = nullptr;
  swd.return_wait = false;
  TEST_ASSERT(dap.ExecuteExternal(dp_read, sizeof(dp_read), resp, sizeof(resp),
                                  out_len) == ErrorCode::OK);
  TEST_ASSERT(out_len == 7U && resp[0] == TRANSFER && resp[1] == 1U &&
              resp[2] == DDef::DAP_TRANSFER_OK);

  // 3. USB Step() 正在执行期间（DAP_EXEC_ACTIVE_BIT == 1）调用 RequestExternalAbort()，
  //    必须被忽略、不得打断 USB 传输 / Guarded while USB Step() is active
  hw.ep1_in.transfers.clear();
  HostOut(dev, hw.ep2_out, {CONNECT, SWD});
  HostOut(dev, hw.ep2_out,
          {static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 4U, 0U, 0U, 0U});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  hw.ep1_in.transfers.clear();

  swd.transfer_calls = 0U;
  swd.return_wait = true;
  swd.on_transfer = [&](unsigned n)
  {
    if (n == 1U)
    {
      dap.RequestExternalAbort();
    }
    if (n == 3U)
    {
      swd.return_wait = false;
    }
  };
  HostOut(dev, hw.ep2_out, {TRANSFER, 0U, 1U, DDef::DAP_TRANSFER_RNW});
  Run(dap);
  while (hw.ep1_in.inflight)
  {
    InDone(dev, hw.ep1_in);
    Run(dap);
  }
  const auto resps = Responses(hw.ep1_in);
  TEST_ASSERT(swd.transfer_calls == 3U);
  TEST_ASSERT(resps.size() == 1U && resps[0].size() == 7U && resps[0][0] == TRANSFER &&
              resps[0][1] == 1U && resps[0][2] == DDef::DAP_TRANSFER_OK);
}

void TestV2CommandPostHook()
{
  struct Record
  {
    Bytes req;
    Bytes resp;
  };
  struct HookCtx
  {
    size_t pre_handled = 0U;
    std::vector<Record> posts;
  };

  auto pre_hook = [](void* raw, const uint8_t* req, uint16_t req_len, uint8_t* resp,
                     uint16_t resp_cap, uint16_t& out_len) -> bool
  {
    if (req_len >= 1U && req[0] == 0x81U && resp_cap >= 2U)
    {
      auto* ctx = static_cast<HookCtx*>(raw);
      ++ctx->pre_handled;
      resp[0] = 0x81U;
      resp[1] = 0x00U;
      out_len = 2U;
      return true;
    }
    return false;
  };

  auto post_hook = [](void* raw, const uint8_t* req, uint16_t req_len,
                      const uint8_t* resp, uint16_t out_len)
  {
    auto* ctx = static_cast<HookCtx*>(raw);
    Record rec{};
    rec.req.assign(req, req + req_len);
    rec.resp.assign(resp, resp + out_len);
    ctx->posts.push_back(std::move(rec));
  };

  const uint8_t exec_cmd = static_cast<uint8_t>(CommandId::EXECUTE_COMMANDS);

  // 1-5: single SWD connect, rejected JTAG connect, trailing batch connect,
  //      ExecuteExternal(), and pre-hook-handled command (must skip post_hook).
  {
    V2Bench b;
    HookCtx ctx;
    b.dap.SetCommandHook(pre_hook, &ctx, nullptr, post_hook);
    Enumerate(b.dev, b.hw);

    // 1. Single USB Step() SWD connect
    b.Send({CONNECT, 0x01U});
    b.DrainIn();
    TEST_ASSERT(ctx.posts.size() == 1U);
    TEST_ASSERT(ctx.posts[0].req == (Bytes{CONNECT, 0x01U}));
    TEST_ASSERT(ctx.posts[0].resp == (Bytes{CONNECT, 0x01U}));

    // 2. Single USB Step() rejected JTAG connect (no JTAG backend attached)
    ctx.posts.clear();
    b.Send({CONNECT, 0x02U});
    b.DrainIn();
    TEST_ASSERT(ctx.posts.size() == 1U);
    TEST_ASSERT(ctx.posts[0].req == (Bytes{CONNECT, 0x02U}));
    TEST_ASSERT(ctx.posts[0].resp == (Bytes{CONNECT, 0x00U}));

    // 3. Batched USB Step() EXECUTE_COMMANDS [INFO(0x01), CONNECT(JTAG)] (trailing)
    ctx.posts.clear();
    b.Send({exec_cmd, 0x02U, INFO, 0x01U, CONNECT, 0x02U});
    b.DrainIn();
    TEST_ASSERT(ctx.posts.size() == 3U);
    TEST_ASSERT(ctx.posts[0].req == (Bytes{INFO, 0x01U}));
    TEST_ASSERT(ctx.posts[1].req == (Bytes{CONNECT, 0x02U}));
    TEST_ASSERT(ctx.posts[1].resp == (Bytes{CONNECT, 0x00U}));
    TEST_ASSERT(ctx.posts[2].req[0] == exec_cmd);

    // 4. ExecuteExternal() rejected JTAG connect
    ctx.posts.clear();
    const uint8_t ext_req[2] = {CONNECT, 0x02U};
    uint8_t ext_resp[8] = {};
    uint16_t ext_out = 0U;
    TEST_ASSERT(b.dap.ExecuteExternal(ext_req, sizeof(ext_req), ext_resp,
                                      sizeof(ext_resp), ext_out) == ErrorCode::OK);
    TEST_ASSERT(ext_out == 2U && ext_resp[0] == CONNECT && ext_resp[1] == 0x00U);
    TEST_ASSERT(ctx.posts.size() == 1U);
    TEST_ASSERT(ctx.posts[0].resp == (Bytes{CONNECT, 0x00U}));

    // 5. Command handled by pre_hook must NOT invoke post_hook
    ctx.posts.clear();
    b.Send({0x81U});
    b.DrainIn();
    TEST_ASSERT(ctx.pre_handled == 1U);
    TEST_ASSERT(ctx.posts.empty());
  }

  // 6. Legacy 3-argument SetCommandHook(hook, ctx, length) remains compatible.
  {
    V2Bench b;
    HookCtx ctx;
    b.dap.SetCommandHook(pre_hook, &ctx, nullptr);
    Enumerate(b.dev, b.hw);
    b.Send({0x81U});
    b.DrainIn();
    TEST_ASSERT(ctx.pre_handled == 1U);
    b.Send({CONNECT, 0x01U});
    b.DrainIn();
    TEST_ASSERT(Responses(b.hw.ep1_in).back() == (Bytes{CONNECT, 0x01U}));
  }
}

// 验证 Stage-2 JTAG AP 块读管线、响应容量预检、WAIT 重试、粘性错误、取消契约与边界。
// Verify Stage-2 JTAG AP block-read pipelining, upfront capacity check, WAIT retries,
// sticky errors, abort contract, and error/boundary handling.
void TestV2JtagTransferBlockPipelined()
{
  namespace JSim = LibXR::Debug::Sim;
  namespace DDef = LibXR::USB::DapLinkV2Def;

  struct CountingJtag : LibXR::Debug::Jtag
  {
    explicit CountingJtag(LibXR::Debug::Jtag& inner) : inner_(inner) {}
    ErrorCode SetClockHz(uint32_t hz) override { return inner_.SetClockHz(hz); }
    void Close() override { inner_.Close(); }
    ErrorCode ResetTap() override { return inner_.ResetTap(); }
    ErrorCode GotoState(LibXR::Debug::TapState t) override { return inner_.GotoState(t); }
    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      ++shift_ir_calls_;
      if (in_lsb != nullptr && bits >= 4U)
      {
        const uint32_t nbytes = (bits + 7U) / 8U;
        uint64_t word = 0U;
        for (uint32_t i = 0; i < nbytes && i < 8U; ++i)
        {
          word |= static_cast<uint64_t>(in_lsb[i]) << (i * 8U);
        }
        last_ir_val_ = static_cast<uint32_t>((word >> ir_offset_) & 0x0FU);
      }
      return inner_.ShiftIR(bits, in_lsb, out_lsb);
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      ++shift_dr_calls_;
      if (fail_dr_call_ != 0U && shift_dr_calls_ == fail_dr_call_)
      {
        return ErrorCode::FAILED;
      }
      if (on_shift_dr_ && on_shift_dr_(shift_dr_calls_, bits, in_lsb, out_lsb))
      {
        return ErrorCode::OK;
      }
      return inner_.ShiftDR(bits, in_lsb, out_lsb);
    }
    ErrorCode Sequence(uint32_t c, bool tms, const uint8_t* tdi, uint8_t* tdo) override
    {
      return inner_.Sequence(c, tms, tdi, tdo);
    }
    void IdleClocks(uint32_t c) override { inner_.IdleClocks(c); }

    void ResetCounts()
    {
      shift_ir_calls_ = 0U;
      shift_dr_calls_ = 0U;
      fail_dr_call_ = 0U;
      on_shift_dr_ = nullptr;
    }

    LibXR::Debug::Jtag& inner_;
    uint32_t ir_offset_ = 0U;
    uint32_t last_ir_val_ = 0U;
    unsigned shift_ir_calls_ = 0U;
    unsigned shift_dr_calls_ = 0U;
    unsigned fail_dr_call_ = 0U;
    std::function<bool(unsigned, uint32_t, const uint8_t*, uint8_t*)> on_shift_dr_;
  };

  auto write_sram_words = [](DapLinkV2Class<FakeSwd>& dap, uint8_t tap_idx,
                             uint32_t base_addr, uint16_t count, uint32_t seed)
  {
    uint8_t resp[128] = {};
    uint16_t out_len = 0U;
    Bytes setup{TRANSFER, tap_idx, 3U};
    setup.push_back(DDef::DAP_TRANSFER_A3);  // DP SELECT = 0
    AppendLe32(setup, 0x00000000U);
    setup.push_back(DDef::DAP_TRANSFER_APNDP);  // AP CSW = 0x23000012 (字自增 / auto-inc)
    AppendLe32(setup, 0x23000012U);
    setup.push_back(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2);  // AP TAR
    AppendLe32(setup, base_addr);
    TEST_ASSERT(dap.ExecuteExternal(setup.data(), static_cast<uint16_t>(setup.size()),
                                    resp, sizeof(resp), out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[2] == DDef::DAP_TRANSFER_OK);

    Bytes blk_w{TRANSFER_BLOCK, tap_idx, static_cast<uint8_t>(count),
                static_cast<uint8_t>(count >> 8),
                static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A3 |
                                     DDef::DAP_TRANSFER_A2)};
    for (uint16_t i = 0; i < count; ++i)
    {
      AppendLe32(blk_w, seed + i);
    }
    TEST_ASSERT(dap.ExecuteExternal(blk_w.data(), static_cast<uint16_t>(blk_w.size()),
                                    resp, sizeof(resp), out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[0] == TRANSFER_BLOCK && (resp[1] | (resp[2] << 8)) == count &&
                resp[3] == DDef::DAP_TRANSFER_OK);
  };

  auto set_tar = [](DapLinkV2Class<FakeSwd>& dap, uint8_t tap_idx, uint32_t addr)
  {
    uint8_t resp[32] = {};
    uint16_t out_len = 0U;
    Bytes req{TRANSFER, tap_idx, 1U,
              static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_A2)};
    AppendLe32(req, addr);
    TEST_ASSERT(dap.ExecuteExternal(req.data(), static_cast<uint16_t>(req.size()), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[2] == DDef::DAP_TRANSFER_OK);
  };

  auto read_ctrl_stat = [](DapLinkV2Class<FakeSwd>& dap, uint8_t tap_idx) -> uint32_t
  {
    uint8_t resp[32] = {};
    uint16_t out_len = 0U;
    const uint8_t req[] = {
        TRANSFER, tap_idx, 1U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2)};
    TEST_ASSERT(dap.ExecuteExternal(req, sizeof(req), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(out_len == 7U && resp[1] == 1U && resp[2] == DDef::DAP_TRANSFER_OK);
    return ReadLe32(Bytes(resp, resp + out_len), 3U);
  };

  auto write_ctrl_stat = [](DapLinkV2Class<FakeSwd>& dap, uint8_t tap_idx, uint32_t value)
  {
    uint8_t resp[32] = {};
    uint16_t out_len = 0U;
    Bytes req{TRANSFER, tap_idx, 1U, DDef::DAP_TRANSFER_A2};
    AppendLe32(req, value);
    TEST_ASSERT(dap.ExecuteExternal(req.data(), static_cast<uint16_t>(req.size()), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[2] == DDef::DAP_TRANSFER_OK);
  };

  // A 部分：3-TAP 菊花链（TAP_INDEX=1，前后非零 BYPASS/IR 填充）。
  // Part A: 3-TAP chain (TAP_INDEX=1, non-zero IR/DR pre/post padding).
  {
    JSim::JtagTarget target({
        JSim::JtagTapSpec{5U, 0x1BA00477U, 0x01U, false},
        JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                          LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
        JSim::JtagTapSpec{4U, 0x2BA00477U, LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE,
                          false},
    });
    JSim::SimTckPin tck(target.wire);
    JSim::SimTmsPin tms(target.wire);
    JSim::SimTdiPin tdi(target.wire);
    JSim::SimTdoPin tdo(target.wire);
    LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                  JSim::SimTdoPin>
        base_jtag(tck, tms, tdi, tdo, 0U);
    CountingJtag jtag(base_jtag);
    jtag.ir_offset_ = 5U;

    FakeSwd swd;
    DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    dap.SetJtag(&jtag);

    uint8_t resp[128] = {};
    uint16_t out_len = 0U;
    const uint8_t conn[] = {CONNECT, static_cast<uint8_t>(Port::JTAG)};
    TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    const uint8_t jcfg[] = {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 3U, 5U, 4U,
                            4U};
    TEST_ASSERT(dap.ExecuteExternal(jcfg, sizeof(jcfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    const uint8_t tcfg[] = {
        static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 4U, 0U, 0U, 0U};
    TEST_ASSERT(dap.ExecuteExternal(tcfg, sizeof(tcfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);

    // 上电 DP / Power up DP.
    write_ctrl_stat(dap, 1U, 0x50000000U);

    constexpr uint32_t BASE = 0x20000300U;
    constexpr uint32_t SEED = 0xC1000000U;
    write_sram_words(dap, 1U, BASE, 8U, SEED);

    const uint8_t ap_drw_rd =
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                             DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2);
    const uint8_t req_0w[] = {TRANSFER_BLOCK, 1U, 0U, 0U, ap_drw_rd};
    const uint8_t req_1w[] = {TRANSFER_BLOCK, 1U, 1U, 0U, ap_drw_rd};
    const uint8_t req_2w[] = {TRANSFER_BLOCK, 1U, 2U, 0U, ap_drw_rd};
    const uint8_t req_8w[] = {TRANSFER_BLOCK, 1U, 8U, 0U, ap_drw_rd};
    const uint8_t req_max[] = {TRANSFER_BLOCK, 1U, 0xFFU, 0xFFU, ap_drw_rd};
    const uint8_t dp_req_8w[] = {
        TRANSFER_BLOCK, 1U, 8U, 0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_RNW | DDef::DAP_TRANSFER_A2)};

    // count=0 零扫描返回 OK / count=0 returns OK with zero JTAG shifts.
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_0w, sizeof(req_0w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_OK && jtag.shift_ir_calls_ == 0U &&
                jtag.shift_dr_calls_ == 0U);

    // count=1 与 count=2 均只需 2 次 ShiftIR 和 count+1 次 ShiftDR。
    // count=1 and count=2 each use 2 ShiftIR calls and count+1 ShiftDR calls.
    set_tar(dap, 1U, BASE);
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_1w, sizeof(req_1w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 8U && (resp[1] | (resp[2] << 8)) == 1U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U) == SEED);
    TEST_ASSERT(jtag.shift_ir_calls_ == 2U && jtag.shift_dr_calls_ == 2U);

    set_tar(dap, 1U, BASE);
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_2w, sizeof(req_2w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 12U && (resp[1] | (resp[2] << 8)) == 2U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U) == SEED + 0U &&
                ReadLe32(Bytes(resp, resp + out_len), 8U) == SEED + 1U);
    TEST_ASSERT(jtag.shift_ir_calls_ == 2U && jtag.shift_dr_calls_ == 3U);

    // count=8 精确容量（36 B）通过 / count=8 with exact response capacity (36 B) passes.
    set_tar(dap, 1U, BASE);
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, 36U, out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }
    TEST_ASSERT(jtag.shift_ir_calls_ == 2U && jtag.shift_dr_calls_ == 9U);

    // 响应容量不足（cap-1、16 B、count=65535）均须零副作用立即返回 0x08，AP 与 DP 一致。
    // Insufficient response capacity (cap-1, 16 B, count=65535) must fail upfront with
    // 0x08 and zero JTAG shifts for both AP and DP reads (matching SWD).
    set_tar(dap, 1U, BASE);
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, 35U, out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_ERROR && jtag.shift_ir_calls_ == 0U &&
                jtag.shift_dr_calls_ == 0U && target.dp.Tar() == BASE);

    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, 16U, out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_ERROR && jtag.shift_ir_calls_ == 0U &&
                jtag.shift_dr_calls_ == 0U && target.dp.Tar() == BASE);

    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_max, sizeof(req_max), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_ERROR && jtag.shift_ir_calls_ == 0U &&
                jtag.shift_dr_calls_ == 0U);

    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(dp_req_8w, sizeof(dp_req_8w), resp, 35U, out_len) ==
                ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_ERROR && jtag.shift_ir_calls_ == 0U &&
                jtag.shift_dr_calls_ == 0U);

    // 周期性 WAIT 重试必须完整恢复 8 字且不重复提交 / Periodic WAIT retries recover
    // all 8.
    set_tar(dap, 1U, BASE);
    target.dp.wait_every = 2U;
    target.dp.wait_burst = 2U;
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }
    TEST_ASSERT(jtag.shift_ir_calls_ == 2U && jtag.shift_dr_calls_ > 9U);
    target.dp.wait_every = 0U;

    // 确定性 WAIT 耗尽精确断言 / Exact assertion for deterministic mid-block WAIT
    // exhaust.
    const uint8_t tcfg_low_retry[] = {
        static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 1U, 0U, 0U, 0U};
    TEST_ASSERT(dap.ExecuteExternal(tcfg_low_retry, sizeof(tcfg_low_retry), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
    set_tar(dap, 1U, BASE);
    target.dp.wait_every = 2U;
    target.dp.wait_burst = 5U;
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(resp[3] == DDef::DAP_TRANSFER_WAIT && (resp[1] | (resp[2] << 8)) == 1U &&
                out_len == 8U && jtag.shift_ir_calls_ == 1U &&
                jtag.shift_dr_calls_ == 4U);
    TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U) == SEED);
    // 清除挂起 WAIT 后校验无协议错误 / Clear pending WAIT before checking wire errors.
    Bytes abort_cmd{static_cast<uint8_t>(CommandId::WRITE_ABORT), 1U};
    AppendLe32(abort_cmd, 0x00000001U);
    TEST_ASSERT(dap.ExecuteExternal(abort_cmd.data(),
                                    static_cast<uint16_t>(abort_cmd.size()), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
    target.dp.wait_every = 0U;
    TEST_ASSERT(target.wire.protocol_errors == 0U);
  }

  // B 部分：1-TAP 合成三阶段异常、取消契约与真实引脚级粘性错误回归。
  // Part B: 1-TAP 3-stage errors, abort contract, and real sticky-error regressions.
  {
    JSim::JtagTarget target({
        JSim::JtagTapSpec{4U, JSim::JtagDebugPort::JTAG_DP_IDCODE,
                          LibXR::Debug::JtagProtocol::JTAG_IR_IDCODE, true},
    });
    JSim::SimTckPin tck(target.wire);
    JSim::SimTmsPin tms(target.wire);
    JSim::SimTdiPin tdi(target.wire);
    JSim::SimTdoPin tdo(target.wire);
    LibXR::Debug::JtagGeneralGPIO<JSim::SimTckPin, JSim::SimTmsPin, JSim::SimTdiPin,
                                  JSim::SimTdoPin>
        base_jtag(tck, tms, tdi, tdo, 0U);
    CountingJtag jtag(base_jtag);

    FakeSwd swd;
    DapLinkV2Class<FakeSwd> dap(EPNumber::EP1, EPNumber::EP2, swd);
    dap.SetJtag(&jtag);

    uint8_t resp[128] = {};
    uint16_t out_len = 0U;
    const uint8_t conn[] = {CONNECT, static_cast<uint8_t>(Port::JTAG)};
    TEST_ASSERT(dap.ExecuteExternal(conn, sizeof(conn), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    const uint8_t jcfg[] = {static_cast<uint8_t>(CommandId::JTAG_CONFIGURE), 1U, 4U};
    TEST_ASSERT(dap.ExecuteExternal(jcfg, sizeof(jcfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);
    const uint8_t tcfg[] = {
        static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 4U, 0U, 0U, 0U};
    TEST_ASSERT(dap.ExecuteExternal(tcfg, sizeof(tcfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);

    write_ctrl_stat(dap, 0U, 0x50000000U);

    constexpr uint32_t BASE = 0x20000400U;
    constexpr uint32_t SEED = 0xD2000000U;
    write_sram_words(dap, 0U, BASE, 8U, SEED);

    const uint8_t req_8w[] = {
        TRANSFER_BLOCK, 0U, 8U, 0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                             DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2)};

    // 尾部 RDBUFF WAIT 重试成功 / Tail RDBUFF WAIT retry succeeds.
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    unsigned tail_waits = 2U;
    jtag.on_shift_dr_ = [&](unsigned, uint32_t bits, const uint8_t* in_lsb,
                            uint8_t* out_lsb) -> bool
    {
      if (bits == 35U && in_lsb != nullptr && out_lsb != nullptr &&
          jtag.last_ir_val_ == LibXR::Debug::JtagProtocol::JTAG_IR_DPACC &&
          (in_lsb[0] & 0x07U) == 0x07U && tail_waits > 0U)
      {
        --tail_waits;
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x01U;  // WAIT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(tail_waits == 0U && out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }

    // 尾部 RDBUFF WAIT 耗尽应停在 done=7 / Tail RDBUFF WAIT exhaust stops at done=7.
    const uint8_t tcfg_tail_retry[] = {
        static_cast<uint8_t>(CommandId::TRANSFER_CONFIGURE), 0U, 1U, 0U, 0U, 0U};
    TEST_ASSERT(dap.ExecuteExternal(tcfg_tail_retry, sizeof(tcfg_tail_retry), resp,
                                    sizeof(resp), out_len) == ErrorCode::OK);
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [](unsigned call, uint32_t, const uint8_t*,
                           uint8_t* out_lsb) -> bool
    {
      if (call >= 9U && out_lsb != nullptr)
      {
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x01U;  // WAIT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 32U && (resp[1] | (resp[2] << 8)) == 7U &&
                resp[3] == DDef::DAP_TRANSFER_WAIT && jtag.shift_dr_calls_ == 10U);
    jtag.on_shift_dr_ = nullptr;
    TEST_ASSERT(dap.ExecuteExternal(tcfg, sizeof(tcfg), resp, sizeof(resp), out_len) ==
                ErrorCode::OK);

    // 三阶段合成 FAULT / NO_ACK / 底层失败断言 / Synthetic FAULT, NO_ACK, ErrorCode
    // fails.
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [](unsigned call, uint32_t, const uint8_t*,
                           uint8_t* out_lsb) -> bool
    {
      if (call == 1U && out_lsb != nullptr)
      {
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x04U;  // FAULT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_FAULT && jtag.shift_dr_calls_ == 1U);

    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [](unsigned call, uint32_t, const uint8_t*,
                           uint8_t* out_lsb) -> bool
    {
      if (call == 4U && out_lsb != nullptr)
      {
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x04U;  // FAULT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 12U && (resp[1] | (resp[2] << 8)) == 2U &&
                resp[3] == DDef::DAP_TRANSFER_FAULT && jtag.shift_dr_calls_ == 4U);
    TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U) == SEED + 0U &&
                ReadLe32(Bytes(resp, resp + out_len), 8U) == SEED + 1U);

    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [](unsigned call, uint32_t, const uint8_t*,
                           uint8_t* out_lsb) -> bool
    {
      if (call == 9U && out_lsb != nullptr)
      {
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x04U;  // Tail FAULT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 32U && (resp[1] | (resp[2] << 8)) == 7U &&
                resp[3] == DDef::DAP_TRANSFER_FAULT && jtag.shift_dr_calls_ == 9U);
    jtag.on_shift_dr_ = nullptr;

    for (auto [fail_call, exp_done] :
         {std::pair<unsigned, uint16_t>{1U, 0U}, {4U, 2U}, {9U, 7U}})
    {
      set_tar(dap, 0U, BASE);
      jtag.ResetCounts();
      jtag.on_shift_dr_ = [fail_call](unsigned call, uint32_t, const uint8_t*,
                                      uint8_t* out_lsb) -> bool
      {
        if (call == fail_call && out_lsb != nullptr)
        {
          std::memset(out_lsb, 0, 5U);
          out_lsb[0] = 0x00U;  // NO_ACK -> DAP 7
          return true;
        }
        return false;
      };
      TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                      out_len) == ErrorCode::OK);
      TEST_ASSERT(out_len == static_cast<uint16_t>(4U + 4U * exp_done) &&
                  (resp[1] | (resp[2] << 8)) == exp_done && resp[3] == 7U);
    }
    jtag.on_shift_dr_ = nullptr;

    // 底层 ShiftDR 返回 ErrorCode::FAILED 应映射为 0x0F（PROTOCOL|ERROR）。
    // Underlying ShiftDR ErrorCode failure maps to 0x0F (PROTOCOL|ERROR).
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.fail_dr_call_ = 4U;
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 12U && (resp[1] | (resp[2] << 8)) == 2U && resp[3] == 0x0FU);
    jtag.fail_dr_call_ = 0U;

    // 取消契约：预取阶段取消 / 中段 WAIT 取消 / 中段 OK 取消（显式验证 posted 读与续读）/
    // 尾部取消（RequestExternalAbort 仅在执行期间生效）。
    // Abort contract: prime abort, mid WAIT abort, mid OK abort (verify posted read &
    // un-reset continuation), and tail abort (RequestExternalAbort acts while active).
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [&](unsigned call, uint32_t, const uint8_t*, uint8_t*) -> bool
    {
      if (call == 1U)
      {
        dap.RequestExternalAbort();
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 4U && (resp[1] | (resp[2] << 8)) == 0U &&
                resp[3] == DDef::DAP_TRANSFER_OK && jtag.shift_dr_calls_ == 1U);
    jtag.on_shift_dr_ = nullptr;

    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [&](unsigned call, uint32_t, const uint8_t*,
                            uint8_t* out_lsb) -> bool
    {
      if (call == 4U && out_lsb != nullptr)
      {
        dap.RequestExternalAbort();
        std::memset(out_lsb, 0, 5U);
        out_lsb[0] = 0x01U;  // WAIT
        return true;
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 12U && (resp[1] | (resp[2] << 8)) == 2U &&
                resp[3] == DDef::DAP_TRANSFER_OK && jtag.shift_dr_calls_ == 4U);

    // 中段 OK 取消：返回 done=3，目标已完成 W3 的 posted 读（TAR=BASE+16）。
    // Mid-block OK abort: done=3 delivered while target already posted W3 (TAR=BASE+16).
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [&](unsigned call, uint32_t, const uint8_t*, uint8_t*) -> bool
    {
      if (call == 4U)
      {
        dap.RequestExternalAbort();
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 16U && (resp[1] | (resp[2] << 8)) == 3U &&
                resp[3] == DDef::DAP_TRANSFER_OK && jtag.shift_dr_calls_ == 4U);
    TEST_ASSERT(target.dp.Tar() == BASE + 16U);

    // 不重置 TAR 直接续读：下一次 prime 会丢弃未交付的 W3，首字为 W4。
    // Un-reset sequential read discards uncollected W3 on next prime, starting at W4.
    const uint8_t req_2w_c[] = {
        TRANSFER_BLOCK, 0U, 2U, 0U,
        static_cast<uint8_t>(DDef::DAP_TRANSFER_APNDP | DDef::DAP_TRANSFER_RNW |
                             DDef::DAP_TRANSFER_A3 | DDef::DAP_TRANSFER_A2)};
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_2w_c, sizeof(req_2w_c), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 12U && (resp[1] | (resp[2] << 8)) == 2U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U) == SEED + 4U &&
                ReadLe32(Bytes(resp, resp + out_len), 8U) == SEED + 5U);

    // 重新定位 TAR 后应逐字完整读回 W0..W7 / After resetting TAR, all 8 words match.
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }

    // 尾部取消（RDBUFF 前）：返回 done=7，跳过尾随 RDBUFF。
    // Tail abort before RDBUFF returns done=7 without running trailing RDBUFF.
    set_tar(dap, 0U, BASE);
    jtag.ResetCounts();
    jtag.on_shift_dr_ = [&](unsigned call, uint32_t, const uint8_t*, uint8_t*) -> bool
    {
      if (call == 8U)
      {
        dap.RequestExternalAbort();
      }
      return false;
    };
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 32U && (resp[1] | (resp[2] << 8)) == 7U &&
                resp[3] == DDef::DAP_TRANSFER_OK && jtag.shift_dr_calls_ == 8U);
    jtag.on_shift_dr_ = nullptr;

    // 真实引脚级粘性错误（STICKYERR）：inject_bus_error -> 置位 -> W1C 清除 -> 恢复 8
    // 字。 Real pin-level STICKYERR via inject_bus_error, W1C clear, and full 8-word
    // recovery.
    set_tar(dap, 0U, BASE);
    target.dp.inject_bus_error = 1U;
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT((read_ctrl_stat(dap, 0U) & JSim::JtagDebugPort::STICKYERR) != 0U);
    TEST_ASSERT(target.dp.Tar() == BASE);
    write_ctrl_stat(dap, 0U, 0x50000020U);
    TEST_ASSERT((read_ctrl_stat(dap, 0U) & JSim::JtagDebugPort::STICKYERR) == 0U);
    set_tar(dap, 0U, BASE);
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }

    // 真实引脚级溢出检测（ORUNDETECT -> STICKYORUN）：置位 -> TAR 停滞 -> W1C 清除 ->
    // 恢复。 Real pin-level ORUNDETECT (STICKYORUN), TAR stop, W1C clear, and full
    // recovery.
    write_ctrl_stat(dap, 0U, 0x50000001U);
    set_tar(dap, 0U, BASE);
    target.dp.wait_every = 2U;
    target.dp.wait_burst = 2U;
    jtag.ResetCounts();
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    target.dp.wait_every = 0U;
    TEST_ASSERT((read_ctrl_stat(dap, 0U) & JSim::JtagDebugPort::STICKYORUN) != 0U);
    TEST_ASSERT(target.dp.Tar() == BASE + 8U);
    write_ctrl_stat(dap, 0U, 0x50000002U);
    TEST_ASSERT((read_ctrl_stat(dap, 0U) & JSim::JtagDebugPort::STICKYORUN) == 0U);
    set_tar(dap, 0U, BASE);
    TEST_ASSERT(dap.ExecuteExternal(req_8w, sizeof(req_8w), resp, sizeof(resp),
                                    out_len) == ErrorCode::OK);
    TEST_ASSERT(out_len == 36U && (resp[1] | (resp[2] << 8)) == 8U &&
                resp[3] == DDef::DAP_TRANSFER_OK);
    for (uint32_t i = 0; i < 8U; ++i)
    {
      TEST_ASSERT(ReadLe32(Bytes(resp, resp + out_len), 4U + 4U * i) == SEED + i);
    }

    TEST_ASSERT(target.wire.protocol_errors == 0U);
  }
}

// 验证 JtagDp 快路径（<=64 位）与慢路径（>64 位）的逐位打包与解包一致性。
// Verify JtagDp fast-path (<=64 bits) vs slow-path (>64 bits) packing and RX parity.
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

    ErrorCode ShiftIR(uint32_t bits, const uint8_t* in_lsb, uint8_t*) override
    {
      last_ir_bits_ = bits;
      last_ir_tx_.assign(in_lsb, in_lsb + ((bits + 7U) / 8U));
      return ErrorCode::OK;
    }
    ErrorCode ShiftDR(uint32_t bits, const uint8_t* in_lsb, uint8_t* out_lsb) override
    {
      last_dr_bits_ = bits;
      last_dr_tx_.assign(in_lsb, in_lsb + ((bits + 7U) / 8U));
      if (out_lsb != nullptr)
      {
        const uint32_t nbytes = (bits + 7U) / 8U;
        std::memset(out_lsb, 0xFF, nbytes);
        for (uint32_t i = 0; i < rx_value_bits_; ++i)
        {
          const uint32_t idx = rx_offset_ + i;
          const uint8_t bit = static_cast<uint8_t>((rx_value_ >> i) & 1U);
          if (bit != 0U)
          {
            out_lsb[idx / 8U] =
                static_cast<uint8_t>(out_lsb[idx / 8U] | (1U << (idx & 7U)));
          }
          else
          {
            out_lsb[idx / 8U] =
                static_cast<uint8_t>(out_lsb[idx / 8U] & ~(1U << (idx & 7U)));
          }
        }
      }
      return ErrorCode::OK;
    }

    uint32_t last_ir_bits_ = 0U;
    uint32_t last_dr_bits_ = 0U;
    Bytes last_ir_tx_;
    Bytes last_dr_tx_;
    uint32_t rx_offset_ = 0U;
    uint32_t rx_value_bits_ = 35U;
    uint64_t rx_value_ = 0U;
  };

  auto get_bit = [](const Bytes& buf, uint32_t idx) -> uint8_t
  { return static_cast<uint8_t>((buf[idx / 8U] >> (idx & 7U)) & 1U); };

  auto check_chain = [&](const std::vector<uint8_t>& ir_lens, uint8_t index)
  {
    RecordingJtag jtag;
    LibXR::Debug::JtagProtocol::ChainConfig cfg{};
    cfg.count = static_cast<uint8_t>(ir_lens.size());
    cfg.index = index;
    cfg.ir_length = ir_lens.data();
    LibXR::Debug::JtagProtocol::UpdateChainCache(cfg);

    const uint32_t ir_bits = ir_lens[index];
    const uint32_t ir_pre = cfg.ir_before_bits_len;
    const uint32_t ir_post = cfg.ir_after_bits_len;
    const uint32_t dr_pre = cfg.dr_before_bits_len;
    const uint32_t dr_post = cfg.dr_after_bits_len;

    const auto req = LibXR::Debug::JtagProtocol::MakeApRequest(false, 2U, 0x13579BDFU);
    const uint64_t packed_dr = LibXR::Debug::JtagProtocol::PackDpDr(req);
    constexpr uint32_t EXPECTED_RDATA = 0xA5C35A3CU;
    jtag.rx_offset_ = dr_pre;
    jtag.rx_value_bits_ = 35U;
    jtag.rx_value_ = (uint64_t{EXPECTED_RDATA} << 3) | 0x02U;  // Ack::OK

    LibXR::Debug::JtagDp dp(jtag, &cfg);
    LibXR::Debug::JtagProtocol::Response resp{};
    TEST_ASSERT(dp.Transfer(req, resp) == ErrorCode::OK);
    TEST_ASSERT(resp.ack == LibXR::Debug::JtagProtocol::Ack::OK &&
                resp.rdata == EXPECTED_RDATA);

    TEST_ASSERT(jtag.last_ir_bits_ == ir_pre + ir_bits + ir_post);
    for (uint32_t i = 0; i < ir_pre; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_ir_tx_, i) == 1U);
    }
    for (uint32_t i = 0; i < ir_bits; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_ir_tx_, ir_pre + i) ==
                  ((LibXR::Debug::JtagProtocol::JTAG_IR_APACC >> i) & 1U));
    }
    for (uint32_t i = 0; i < ir_post; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_ir_tx_, ir_pre + ir_bits + i) == 1U);
    }

    TEST_ASSERT(jtag.last_dr_bits_ == dr_pre + 35U + dr_post);
    for (uint32_t i = 0; i < dr_pre; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_dr_tx_, i) == 1U);
    }
    for (uint32_t i = 0; i < 35U; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_dr_tx_, dr_pre + i) == ((packed_dr >> i) & 1U));
    }
    for (uint32_t i = 0; i < dr_post; ++i)
    {
      TEST_ASSERT(get_bit(jtag.last_dr_tx_, dr_pre + 35U + i) == 1U);
    }

    // 校验 ReadIdCode 在快慢路径下的一致性 / ReadIdCode parity across fast/slow paths.
    jtag.rx_offset_ = dr_pre;
    jtag.rx_value_bits_ = 32U;
    jtag.rx_value_ = 0x4BA00477U;
    uint32_t idcode = 0U;
    TEST_ASSERT(dp.ReadIdCode(idcode) == ErrorCode::OK && idcode == 0x4BA00477U);
    TEST_ASSERT(jtag.last_dr_bits_ == dr_pre + 32U + dr_post);
  };

  check_chain({4U}, 0U);                            // 1-TAP：ir=4, dr=35
  check_chain({5U, 4U, 4U}, 1U);                    // 3-TAP：ir=13, dr=37
  check_chain({30U, 4U, 30U}, 1U);                  // 边界：ir=64 (fast, 4-bit 目标 IR)
  check_chain({30U, 4U, 31U}, 1U);                  // 边界：ir=65 (slow, 4-bit 目标 IR)
  check_chain({16U, 32U, 16U}, 1U);                 // 边界：ir=64 (fast, 32-bit 目标 IR)
  check_chain({16U, 32U, 17U}, 1U);                 // 边界：ir=65 (slow, 32-bit 目标 IR)
  check_chain(std::vector<uint8_t>(30U, 2U), 29U);  // 边界：ir=60, dr=64 (fast)
  check_chain(std::vector<uint8_t>(40U, 2U), 35U);  // 长链：ir=80, dr=74 (slow)
}

}  // namespace

void test_usb_dap()
{
  TestV1Enumeration();
  TestV1Commands();
  TestV1BindFailure();
  TestV1UnbindInFlight();
  TestV1Threads();
  TestV2Enumeration();
  TestV2Commands();
  TestV2ClosingZlp();
  TestV2BindFailure();
  TestV2UnbindInFlight();
  TestV2Threads();
  TestV2RebindRace();
  TestV1SlotCounts();
  TestV2SlotCounts();
  TestV1Jtag();
  TestV2Jtag();
  TestV2CommandLengthHook();
  TestV2SessionResetGate();
  TestV2WaitForWorkAndWakeStep();
  TestV2AsyncForwardPipeline();
  TestV2AsyncRespBackpressureNoSpin();
  TestV2OwnerStepInterleaving();
  TestV2Phase2ResetChannelsUnbind();
  TestV2AsyncRespBackpressureNoSpinConsumeFalse();
  TestV2TryTakeEmptyEpochSync();
  TestV2ExternalTransferNotAbortedByUnbind();
  TestV2JtagConfigureValidation();
  TestV2SwdBlockApReadParityAndFastRetryIdle();
  TestV2SwdAndJtagAbortInBlockAndMatch();
  TestV2JtagFullSpeed64AndBatchedQueue();
  TestV2SyncSessionResetsMaskPolicyAndNreset();
  TestV2InfoStringClampAndSmallBlockCap();
  TestV2JtagStage2WaitRetryAndAbort();
  TestV2ExecuteCommandsUnbindAndAbortBeforeBlock();
  TestV2SwdNormalTransferParityAndWaitAbort();
  TestV2TransferAbortFastPathAndExternalIsolation();
  TestV2CancelAsyncWaitAndStepClearsBackpressure();
  TestV2FsPacketSizeLimitAndExecuteOneByteTail();
  TestV2TransferApReadThenWriteUnbindAbort();
  TestV2ExecuteCommandsAbortAcrossTransferAndConnectBlock();
  TestV2TransferAbortFastPathZeroPaddedFsFraming();
  TestV2TransferAbortAsyncForwarderAndExternalIsolation();
  TestV2AbandonedAsyncBackpressureClearsOnDrainIn();
  TestV2SwdWriteAbortWaitRetryPromptAbort();
  TestV2JtagStage2RdbuffWaitAbortAndDp0Filter();
  TestV2IdleTransferAbortHeldDoesNotAbortLaterCommand();
  TestV2EmptyQueueAsyncDrainRecovery();
  TestV2TailAbortPreservesObservedRealFault();
  TestV2SubmitAsyncDropsAbortAndSwdSignatureCompat();
  TestV2AbortOutcomeAndFaultPreservation();
  TestV2RequestExternalAbort();
  TestV2CommandPostHook();
  TestV2JtagTransferBlockPipelined();
  TestJtagDpFastAndLongChainParity();
}
