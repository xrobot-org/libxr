/**
 * @file test_cdc.cpp
 * @brief CDC 类的假后端测试 / Fake-backend tests of the CDC classes
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <utility>
#include <vector>

#include "class_lifecycle_test_common.hpp"
#include "fatal_hook.hpp"
#include "libxr_pipe.hpp"
#include "test_assert.hpp"
#include "usb/device/cdc/cdc_test.hpp"
#include "usb/device/cdc/cdc_to_uart.hpp"
#include "usb/device/cdc/cdc_uart.hpp"

namespace
{
using namespace UsbClassTest;
using LibXR::AsyncRequest;
using LibXR::Callback;
using LibXR::ConstRawData;
using LibXR::MakeSync;
using LibXR::UART;
using LibXR::USB::CDCReadTest;
using LibXR::USB::CDCToUart;
using LibXR::USB::CDCUart;
using LibXR::USB::CDCWriteTest;

struct Hw : FakeHw
{
  explicit Hw(uint8_t data_slots = 0U, size_t comm_bytes = 128U)
      : ep1_in{EPNumber::EP1, Direction::IN, {mem[0].bytes, 1024U}, data_slots},
        ep2_out{EPNumber::EP2, Direction::OUT, {mem[1].bytes, 1024U}, data_slots},
        ep3_in{EPNumber::EP3, Direction::IN, {ep3_mem.bytes, comm_bytes}}
  {
    Add(ep1_in);
    Add(ep2_out);
    Add(ep3_in);
  }
  AlignedMemory<1024U> mem[2];
  AlignedMemory<128U> ep3_mem;
  FakeEp ep1_in, ep2_out, ep3_in;
};

constexpr uint8_t SET_LINE_CODING = 0x20U, GET_LINE_CODING = 0x21U,
                  SET_CONTROL_LINE_STATE = 0x22U, SEND_BREAK = 0x23U;

Bytes Coding(uint32_t baud, uint8_t fmt, uint8_t parity, uint8_t bits)
{
  Bytes b(7);
  std::memcpy(b.data(), &baud, sizeof(baud));
  b[4] = fmt;
  b[5] = parity;
  b[6] = bits;
  return b;
}

Bytes GetLineCoding(FakeUsb& dev, Hw& hw)
{
  return ControlIn(dev, hw, Make(0xA1U, GET_LINE_CODING, 0U, 0U, 7U));
}
void SetLineCoding(FakeUsb& dev, Hw& hw, const Bytes& c)
{
  ControlOut(dev, hw, Make(0x21U, SET_LINE_CODING, 0U, 0U, 7U), c);
}
void SetLineState(FakeUsb& dev, Hw& hw, uint16_t st)
{
  ControlNone(dev, hw, Make(0x21U, SET_CONTROL_LINE_STATE, st, 0U, 0U));
}
void Write(CDCUart& cdc, const Bytes& b)
{
  TEST_ASSERT(cdc.Write({b.data(), b.size()}) == ErrorCode::OK);
}
Bytes ReadAll(CDCUart& cdc)
{
  const size_t sz = cdc.Read->Size();
  Bytes b(sz);
  if (sz != 0U)
  {
    TEST_ASSERT(MakeSync(cdc.Read, std::chrono::milliseconds(0))({b.data(), sz}) ==
                ErrorCode::OK);
  }
  return b;
}
void PushUartRx(LibXR::ReadPort& rx, const Bytes& data)
{
  auto q = rx.GetReadQueue(false);
  TEST_ASSERT(q.PushBatch(data.data(), data.size()) == ErrorCode::OK);
  q.Publish();
}
Bytes ReadUartOut(LibXR::ReadPort& out, size_t sz)
{
  TEST_ASSERT(out.Size() == sz);
  Bytes got(sz);
  TEST_ASSERT(MakeSync(out, std::chrono::milliseconds(0))({got.data(), sz}) ==
              ErrorCode::OK);
  return got;
}

struct LimitedUartPorts
{
  LibXR::ReadPort rx{256};
  LibXR::Pipe tx_pipe{1024};
};
class LimitedUart : private LimitedUartPorts, public UART
{
 public:
  LimitedUart() : UART(&rx, &tx_pipe.GetWritePort()) {}
  ErrorCode SetConfig(Configuration cfg, bool = false) override
  {
    if (reject_all || cfg.baudrate < 9600U || cfg.baudrate > 115200U ||
        cfg.data_bits != 8U || cfg.stop_bits != 1U)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    applied = cfg;
    return ErrorCode::OK;
  }
  bool reject_all = false;
  Configuration applied{115200, Parity::NO_PARITY, 8, 1};
  using LimitedUartPorts::rx;
  using LimitedUartPorts::tx_pipe;
};

struct DelayedWriteUartPorts
{
  LibXR::ReadPort rx{256U};
  LibXR::WritePort tx{16U, 1024U};
};
class DelayedWriteUart : private DelayedWriteUartPorts, public UART
{
 public:
  DelayedWriteUart() : UART(&rx, &tx) { tx = OnWrite; }
  ErrorCode SetConfig(Configuration cfg, bool = false) override
  {
    applied = cfg;
    return ErrorCode::OK;
  }
  static void OnWrite(LibXR::WritePort&, bool) {}
  bool DrainOne(Bytes& out, bool in_isr = false)
  {
    auto q = tx.GetWriteQueue(in_isr);
    if (q.Empty())
    {
      return false;
    }
    const size_t n = q.AvailableSize(), off = out.size();
    out.resize(off + n);
    q.PopAll(out.data() + off);
    return true;
  }
  Configuration applied{115200U, Parity::NO_PARITY, 8U, 1U};
  using DelayedWriteUartPorts::rx;
  using DelayedWriteUartPorts::tx;
};

void TestEnumerationAndRequests()
{
  Hw hw;
  CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3);
  FakeUsb dev(hw, {{&cdc}}, Speed::HIGH);
  const Bytes fs = CheckDescriptorBasics(dev, hw, 75U, 2U, 4U, 17U);
  TEST_ASSERT(fs[13] == 0x02U && fs[49] == 16U && Le16(fs, 65) == 64U &&
              hw.ep2_out.inflight);
  dev.Reset(Speed::HIGH);
  SetAddress(dev, hw);
  SetConfiguration(dev, hw, 1U);
  TEST_ASSERT(hw.ep1_in.MaxPacketSize() == 512U && hw.ep2_out.LastLength() == 512U);

  struct Seen
  {
    UART::Configuration cfg{};
    unsigned codings = 0, lines = 0;
  } seen;
  cdc.SetOnSetLineCodingCallback(Callback<UART::Configuration>::Create(
      [](bool, Seen* s, UART::Configuration c)
      {
        s->cfg = c;
        ++s->codings;
      },
      &seen));
  cdc.SetOnSetControlLineStateCallback(
      Callback<bool, bool>::Create([](bool, Seen* s, bool, bool) { ++s->lines; }, &seen));

  TEST_ASSERT(GetLineCoding(dev, hw) == Coding(115200, 0, 0, 8));
  SetLineCoding(dev, hw, Coding(9600, 1, 3, 7));
  TEST_ASSERT(GetLineCoding(dev, hw) == Coding(9600, 1, 3, 7) && seen.codings == 1U);
  dev.Setup(Make(0x21U, SET_LINE_CODING, 0U, 0U, 7U));
  HostOut(dev, hw.out0, Bytes(6, 0));
  TEST_ASSERT(Stalled(hw) && GetLineCoding(dev, hw) == Coding(9600, 1, 3, 7));

  SetLineState(dev, hw, 0x03U);
  TEST_ASSERT(cdc.IsDtrSet() && cdc.IsRtsSet() && seen.lines == 1U && hw.ep3_in.inflight);
  InDone(dev, hw.ep3_in);
  SetLineState(dev, hw, 0x02U);
  SetLineState(dev, hw, 0x01U);
  SetLineState(dev, hw, 0x03U);
  Drain(dev, hw.ep3_in);

  ControlNone(dev, hw, Make(0x21U, SEND_BREAK, 100U, 0U, 0U));
  RefusedAll(
      dev, hw,
      {Make(0x21U, GET_LINE_CODING, 0U, 0U, 7U), Make(0xA1U, SET_LINE_CODING, 0U, 0U, 7U),
       Make(0x21U, SET_LINE_CODING, 0U, 0U, 6U), Make(0xA1U, GET_LINE_CODING, 0U, 0U, 8U),
       Make(0x21U, SET_CONTROL_LINE_STATE, 1U, 0U, 2U),
       Make(0xA1U, GET_LINE_CODING, 0U, 1U, 7U),
       Make(0xA2U, GET_LINE_CODING, 0U, 0x81U, 7U),
       Make(0xC1U, GET_LINE_CODING, 0U, 0U, 7U), Make(0x21U, 0x30U, 0U, 0U, 0U)});

  TEST_ASSERT(cdc.SetConfig({57600, UART::Parity::EVEN, 8, 1}) == ErrorCode::OK &&
              GetLineCoding(dev, hw) == Coding(57600, 0, 2, 8) &&
              cdc.SetConfig({0, UART::Parity::EVEN, 8, 1}) == ErrorCode::ARG_ERR);
  dev.Reset();
  TEST_ASSERT(!cdc.IsDtrSet() && !cdc.IsRtsSet());
}

void TestCdcToUart()
{
  {
    Hw hw;
    LimitedUart uart;
    CDCToUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, uart);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);

    struct CodingCase
    {
      uint32_t baud;
      uint8_t fmt, parity, bits;
      uint32_t exp_baud;
      uint8_t exp_fmt, exp_parity, exp_bits;
    };
    for (const CodingCase& c : {CodingCase{57600, 0, 2, 8, 57600, 0, 2, 8},
                                CodingCase{19200, 2, 1, 8, 19200, 0, 1, 8},
                                CodingCase{38400, 1, 2, 7, 38400, 0, 0, 8},
                                CodingCase{3000000, 0, 0, 8, 38400, 0, 0, 8}})
    {
      SetLineCoding(dev, hw, Coding(c.baud, c.fmt, c.parity, c.bits));
      TEST_ASSERT(GetLineCoding(dev, hw) ==
                  Coding(c.exp_baud, c.exp_fmt, c.exp_parity, c.exp_bits));
    }
    uart.reject_all = true;
    SetLineCoding(dev, hw, Coding(115200, 0, 0, 8));
    TEST_ASSERT(uart.applied.baudrate == 38400U);
    uart.reject_all = false;

    const Bytes hello{'h', 'e', 'l', 'l', 'o'};
    HostOut(dev, hw.ep2_out, hello);
    LibXR::ReadPort& uart_out = uart.tx_pipe.GetReadPort();
    TEST_ASSERT(ReadUartOut(uart_out, hello.size()) == hello);
    const Bytes world{'w', 'o', 'r', 'l', 'd'};
    PushUartRx(uart.rx, world);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire == world);

    Reenumerate(dev, hw);
    const Bytes bulk = Pattern(200U, 21U);
    for (size_t off = 0U; off < bulk.size(); off += 64U)
    {
      const size_t n = std::min<size_t>(64U, bulk.size() - off);
      HostOut(dev, hw.ep2_out,
              Bytes(bulk.begin() + static_cast<ptrdiff_t>(off),
                    bulk.begin() + static_cast<ptrdiff_t>(off + n)));
    }
    TEST_ASSERT(ReadUartOut(uart_out, bulk.size()) == bulk);
  }
  {
    Hw pre_hw;
    LimitedUart pre_uart;
    const Bytes pre{'p', 'r', 'e', '!'};
    PushUartRx(pre_uart.rx, pre);
    CDCToUart pre_cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, pre_uart);
    FakeUsb pre_dev(pre_hw, {{&pre_cdc}});
    Enumerate(pre_dev, pre_hw);
    Drain(pre_dev, pre_hw.ep1_in);
    TEST_ASSERT(pre_hw.ep1_in.wire == pre);
  }
  {
    Hw hw;
    DelayedWriteUart uart;
    CDCToUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, uart);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    Bytes sent;
    for (size_t i = 0; hw.ep2_out.inflight && i < 16U; ++i)
    {
      const Bytes chunk = Pattern(64U, static_cast<uint8_t>(0x30U + i));
      HostOut(dev, hw.ep2_out, chunk);
      sent.insert(sent.end(), chunk.begin(), chunk.end());
    }
    TEST_ASSERT(!hw.ep2_out.inflight && cdc.Read->Size() == cdc.Read->Capacity());
    Bytes received;
    while (uart.DrainOne(received))
    {
    }
    TEST_ASSERT(received == sent && hw.ep2_out.inflight && AllReceiving(hw.ep2_out));
  }
  {
    static constexpr size_t TOTAL = 4U * 1024U;
    Hw hw;
    DelayedWriteUart uart;
    CDCToUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, uart, 128U, 128U, 8U);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    const Bytes h2u = Pattern(TOTAL, 0x11U), u2h = Pattern(TOTAL, 0x5DU);
    std::atomic<size_t> host_sent{0U};
    std::atomic<bool> stop_usb{false};
    Bytes uart_rx;
    std::thread usb_t(
        [&]()
        {
          for (size_t step = 1U;
               !stop_usb.load(std::memory_order_acquire) ||
               hw.ep1_in.wire_bytes.load(std::memory_order_acquire) < TOTAL;
               ++step)
          {
            dev.Irq(
                [&](bool isr)
                {
                  const size_t s = host_sent.load(std::memory_order_relaxed);
                  if (hw.ep2_out.inflight && s < TOTAL)
                  {
                    const size_t n = std::min<size_t>(1U + (step * 17U) % 64U, TOTAL - s);
                    hw.ep2_out.HostSends(
                        isr, Bytes(h2u.begin() + static_cast<ptrdiff_t>(s),
                                   h2u.begin() + static_cast<ptrdiff_t>(s + n)));
                    host_sent.store(s + n, std::memory_order_release);
                  }
                  if (hw.ep1_in.inflight)
                  {
                    hw.ep1_in.Done(isr, hw.ep1_in.LastLength());
                  }
                });
            std::this_thread::yield();
          }
        });
    std::thread uart_t(
        [&]()
        {
          for (size_t rx_sent = 0U, step = 1U; rx_sent < TOTAL || uart_rx.size() < TOTAL;
               ++step)
          {
            if (rx_sent < TOTAL)
            {
              auto q = uart.rx.GetReadQueue(true);
              const size_t n = std::min<size_t>(
                  {q.EmptySize(), 1U + (step * 13U) % 31U, TOTAL - rx_sent});
              if (n != 0U)
              {
                TEST_ASSERT(q.PushBatch(u2h.data() + rx_sent, n) == ErrorCode::OK);
                rx_sent += n;
              }
              q.Publish();
            }
            while (uart.DrainOne(uart_rx, true))
            {
            }
            std::this_thread::yield();
          }
        });
    uart_t.join();
    stop_usb.store(true, std::memory_order_release);
    usb_t.join();
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(uart_rx == h2u && hw.ep1_in.wire == u2h && AllReceiving(hw.ep2_out));
  }
}

void TestTransmitReceiveAndTestClasses()
{
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128, 2048, 8);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    Write(cdc, Pattern(64, 1));
    Drain(dev, hw.ep1_in);
    Write(cdc, Pattern(33, 2));
    Drain(dev, hw.ep1_in);
    Write(cdc, Pattern(128, 3));
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.Lengths() == (std::vector<size_t>{64U, 0U, 33U, 128U, 0U}));
    Write(cdc, Pattern(600, 4));
    TEST_ASSERT(hw.ep1_in.LastLength() == 512U);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.Lengths().size() == 7U && hw.ep1_in.Lengths()[6] == 88U);

    SetHalt(dev, hw, 0x81U);
    const Bytes later = Pattern(30, 2);
    Write(cdc, later);
    ClearHalt(dev, hw, 0x81U);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(Bytes(hw.ep1_in.wire.end() - 30, hw.ep1_in.wire.end()) == later);
  }
  for (const bool in_isr : {false, true})
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128, 128, 3);
    FakeUsb dev(hw, {{&cdc}});
    const Bytes pkt = Pattern(99, 1);
    TEST_ASSERT(cdc.Write({pkt.data(), pkt.size()}, {}, in_isr) == ErrorCode::OK);
    Enumerate(dev, hw);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire == pkt);
  }
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    for (uint8_t i = 0; i < 4U; ++i)
    {
      HostOut(dev, hw.ep2_out, Pattern(64, static_cast<uint8_t>(10U + i)));
    }
    TEST_ASSERT(!hw.ep2_out.inflight && cdc.Read->Size() == 128U);
    Bytes got(128);
    TEST_ASSERT(MakeSync(cdc.Read, std::chrono::milliseconds(0))({got.data(), 128U}) ==
                    ErrorCode::OK &&
                hw.ep2_out.inflight);
    SetHalt(dev, hw, 0x02U);
    ClearHalt(dev, hw, 0x02U);
    HostOut(dev, hw.ep2_out, Pattern(20, 30));
    TEST_ASSERT(hw.ep2_out.inflight);
  }
  {
    Hw hw;
    CDCWriteTest cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    HostOut(dev, hw.ep2_out, Pattern(64, 3));
    TEST_ASSERT(hw.ep1_in.starts.empty());
    SetLineState(dev, hw, 0x01U);
    InDone(dev, hw.ep3_in);
    HostOut(dev, hw.ep2_out, Pattern(10, 7));
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == 512U);
    SetHalt(dev, hw, 0x02U);
    SetLineState(dev, hw, 0x00U);
    InDone(dev, hw.ep3_in);
    Drain(dev, hw.ep1_in);
    ClearHalt(dev, hw, 0x02U);
    const size_t in_after = hw.ep1_in.starts.size();
    HostOut(dev, hw.ep2_out, Pattern(10, 8));
    TEST_ASSERT(hw.ep1_in.starts.size() == in_after && !hw.ep1_in.inflight);
  }
  {
    Hw hw;
    CDCReadTest cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    HostOut(dev, hw.ep2_out, Pattern(64, 1));
    SetHalt(dev, hw, 0x02U);
    ClearHalt(dev, hw, 0x02U);
    HostOut(dev, hw.ep2_out, Pattern(64, 9));
    TEST_ASSERT(hw.ep2_out.inflight && hw.ep1_in.starts.empty());
  }
}

void TestBindUnbindThreadsSlots()
{
  {
    Hw hw;
    hw.ep3_in.configure_result = ErrorCode::FAILED;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3);
    FakeUsb dev(hw, {{&cdc}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && hw.ep2_out.closes == 1U &&
                hw.ep3_in.configures == 0U);
    hw.ep3_in.configure_result = ErrorCode::OK;
    SetConfiguration(dev, hw, 1U);
    Write(cdc, Pattern(21, 40));
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire == Pattern(21, 40));
  }
  {
    class ProbeCdc : public LibXR::USB::CDCBase
    {
     public:
      using CDCBase::BindEndpoints;
      using CDCBase::CDCBase;
      using CDCBase::GetDataInEndpoint;
      using CDCBase::WriteDescriptors;

     protected:
      void OnDataOutComplete(bool, const Endpoint::Completion&) override {}
      void OnDataInComplete(bool, const Endpoint::Completion&) override {}
    };
    Hw hw(0U, 16U);  // 2 x 8 B slots < 10 B notification
    ProbeCdc cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3);
    FakeUsb dev(hw, {{&cdc}});
    dev.Init(false);
    dev.Reset();
    ConstRawData block{};
    TEST_ASSERT(cdc.WriteDescriptors(hw.pool, Speed::FULL, 0U, block) == ErrorCode::OK &&
                cdc.BindEndpoints(hw.pool, 0U, false) == ErrorCode::NO_BUFF &&
                cdc.GetDataInEndpoint() == nullptr);
    for (auto spec : {std::pair{Direction::IN, EPNumber::EP1},
                      std::pair{Direction::OUT, EPNumber::EP2},
                      std::pair{Direction::IN, EPNumber::EP3}})
    {
      Endpoint* ep = nullptr;
      TEST_ASSERT(hw.pool.Get(ep, spec.first, spec.second) == ErrorCode::OK &&
                  hw.pool.Release(ep) == ErrorCode::OK);
    }
  }
  auto make_recorder = [](std::vector<ErrorCode>* out)
  {
    return Callback<ErrorCode>::Create(
        [](bool, std::vector<ErrorCode>* dst, ErrorCode result)
        { dst->push_back(result); }, out);
  };
  for (int how = 0; how < 4; ++how)
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 64, 2048, 8);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    SetLineState(dev, hw, 0x01U);
    const Bytes data = Pattern(1500, 50);
    const Bytes queued = Pattern(200, 55);
    std::vector<ErrorCode> partial_results;
    std::vector<ErrorCode> queued_results;
    TEST_ASSERT(cdc.Write({data.data(), data.size()}, make_recorder(&partial_results)) ==
                ErrorCode::OK);
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == 512U);
    TEST_ASSERT(cdc.Write->Size() == 1500U - 1024U);
    TEST_ASSERT(partial_results.empty());
    TEST_ASSERT(cdc.Write({queued.data(), queued.size()},
                          make_recorder(&queued_results)) == ErrorCode::OK);
    TEST_ASSERT(cdc.Write->Size() == (1500U - 1024U) + queued.size());
    TEST_ASSERT(queued_results.empty());
    const Bytes first = Pattern(64, 60);
    HostOut(dev, hw.ep2_out, first);
    HostOut(dev, hw.ep2_out, Pattern(64, 61));
    TriggerUnbind(dev, hw, how);
    TEST_ASSERT(hw.ep1_in.stops == 1U && hw.ep2_out.stops == 1U &&
                hw.ep3_in.stops == 1U && hw.ep1_in.wire.empty() &&
                partial_results == std::vector<ErrorCode>{ErrorCode::FAILED} &&
                (how == 2 ? queued_results == std::vector<ErrorCode>{ErrorCode::OK}
                          : queued_results.empty()) &&
                (how == 2 || cdc.Write->Size() == queued.size()) && !cdc.IsDtrSet() &&
                ReadAll(cdc) == first);
    RebindAfterUnbind(dev, hw, how);
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == queued.size());
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire == queued &&
                partial_results == std::vector<ErrorCode>{ErrorCode::FAILED} &&
                queued_results == std::vector<ErrorCode>{ErrorCode::OK});
  }
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 64, 2048, 8);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);

    const Bytes s1 = Pattern(512, 11);
    const Bytes s2 = Pattern(512, 22);
    const Bytes untouched = Pattern(120, 33);
    std::vector<ErrorCode> r1;
    std::vector<ErrorCode> r2;
    std::vector<ErrorCode> r3;
    TEST_ASSERT(cdc.Write({s1.data(), s1.size()}, make_recorder(&r1)) == ErrorCode::OK &&
                cdc.Write({s2.data(), s2.size()}, make_recorder(&r2)) == ErrorCode::OK &&
                cdc.Write({untouched.data(), untouched.size()}, make_recorder(&r3)) ==
                    ErrorCode::OK);
    TEST_ASSERT(r1 == std::vector<ErrorCode>{ErrorCode::OK} &&
                r2 == std::vector<ErrorCode>{ErrorCode::OK} && r3.empty() &&
                cdc.Write->Size() == untouched.size());

    SetConfiguration(dev, hw, 0U);
    dev.Reset();
    TEST_ASSERT(r1 == std::vector<ErrorCode>{ErrorCode::OK} &&
                r2 == std::vector<ErrorCode>{ErrorCode::OK} && r3.empty() &&
                cdc.Write->Size() == untouched.size());

    ControlNone(dev, hw, Make(0x00U, 5U, 7U, 0U, 0U));
    SetConfiguration(dev, hw, 1U);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire == untouched &&
                r3 == std::vector<ErrorCode>{ErrorCode::OK});
  }
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 64, 256, 4);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    constexpr uint32_t RECORDS = 300U;
    constexpr size_t RECORD = 8U;
    const Bytes host_data = Pattern(3000, 90);
    size_t host_sent = 0, steps = 0;
    std::atomic<bool> stop{false}, reader_done{false};
    std::thread irq(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            dev.Irq(
                [&](bool isr)
                {
                  ++steps;
                  if (hw.ep1_in.inflight)
                  {
                    hw.ep1_in.Done(isr, hw.ep1_in.LastLength());
                  }
                  if (hw.ep2_out.inflight && host_sent < host_data.size())
                  {
                    const size_t n = std::min<size_t>(1U + (steps * 37U) % 64U,
                                                      host_data.size() - host_sent);
                    hw.ep2_out.HostSends(
                        isr,
                        Bytes(host_data.begin() + static_cast<ptrdiff_t>(host_sent),
                              host_data.begin() + static_cast<ptrdiff_t>(host_sent + n)));
                    host_sent += n;
                  }
                });
            std::this_thread::yield();
          }
        });
    auto writer = [&](uint8_t id)
    {
      for (uint32_t seq = 0; seq < RECORDS; ++seq)
      {
        uint8_t rec[RECORD] = {id, 0, 0, 0, 0, static_cast<uint8_t>(~id), 0x5AU, 0xA5U};
        std::memcpy(rec + 1, &seq, sizeof(seq));
        while (cdc.Write({rec, sizeof(rec)}) != ErrorCode::OK)
        {
          std::this_thread::yield();
        }
      }
    };
    std::thread wa(writer, 1U), wb(writer, 2U);
    Bytes received;
    std::thread reader(
        [&]
        {
          Bytes buf(64);
          std::atomic<int32_t> res{static_cast<int32_t>(ErrorCode::BUSY)};
          auto done = Callback<ErrorCode>::Create(
              [](bool, std::atomic<int32_t>* out, ErrorCode r)
              { out->store(static_cast<int32_t>(r), std::memory_order_release); }, &res);
          while (received.size() < host_data.size())
          {
            const size_t sz = std::min<size_t>(cdc.Read->Size(), buf.size());
            if (sz == 0U)
            {
              std::this_thread::yield();
              continue;
            }
            res.store(static_cast<int32_t>(ErrorCode::BUSY), std::memory_order_release);
            const AsyncRequest req = cdc.Read({buf.data(), sz}, done);
            if (req.SubmitResult() == ErrorCode::OK)
            {
              TEST_ASSERT(static_cast<ErrorCode>(res.load(std::memory_order_acquire)) ==
                          ErrorCode::OK);
              received.insert(received.end(), buf.begin(),
                              buf.begin() + static_cast<ptrdiff_t>(sz));
            }
          }
          reader_done.store(true, std::memory_order_release);
        });
    uint32_t baud = 9600U, last = baud;
    const size_t total = 2U * RECORDS * RECORD;
    while (!reader_done.load(std::memory_order_acquire) ||
           hw.ep1_in.wire_bytes.load(std::memory_order_acquire) < total)
    {
      TEST_ASSERT(cdc.SetConfig({baud, UART::Parity::NO_PARITY, 8, 1}) == ErrorCode::OK);
      last = baud;
      baud = baud >= 921600U ? 9600U : baud * 2U;
      std::this_thread::yield();
    }
    wa.join();
    wb.join();
    reader.join();
    stop.store(true, std::memory_order_release);
    irq.join();
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.wire.size() == total && received == host_data);
    uint32_t next[3] = {0U, 0U, 0U};
    for (size_t at = 0; at < total; at += RECORD)
    {
      const uint8_t* rec = hw.ep1_in.wire.data() + at;
      const uint8_t id = rec[0];
      TEST_ASSERT((id == 1U || id == 2U) && rec[5] == static_cast<uint8_t>(~id) &&
                  rec[6] == 0x5AU && rec[7] == 0xA5U);
      uint32_t seq = 0;
      std::memcpy(&seq, rec + 1, sizeof(seq));
      TEST_ASSERT(seq == next[id]++);
    }
    TEST_ASSERT(next[1] == RECORDS && next[2] == RECORDS);
    const std::vector<size_t> lens = hw.ep1_in.Lengths();
    for (size_t i = 0; i < lens.size(); ++i)
      if (lens[i] == 0U)
        TEST_ASSERT(i > 0U && lens[i - 1] != 0U && lens[i - 1] % 64U == 0U);
    TEST_ASSERT(!lens.empty() && (lens.back() == 0U || lens.back() % 64U != 0U));
    dev.Irq([](bool) {});
    const Bytes coding = GetLineCoding(dev, hw);
    uint32_t seen = 0;
    std::memcpy(&seen, coding.data(), sizeof(seen));
    TEST_ASSERT(seen == last && !dev.masked.load());
  }
  for (uint8_t slots : {0U, 1U, 8U})
  {
    const size_t count = SlotsOf(slots);
    Hw hw(slots);
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128, 2048, 8);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    Bytes sent;
    for (size_t g = 0; hw.ep2_out.inflight && g < 32U; ++g)
    {
      const Bytes pkt = Pattern(64, static_cast<uint8_t>(1U + g));
      HostOut(dev, hw.ep2_out, pkt);
      sent.insert(sent.end(), pkt.begin(), pkt.end());
    }
    TEST_ASSERT(sent.size() == 64U * (2U + count));
  }
}

void TestTxQueueConfig()
{
  {
    Hw hw;
    CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128, 0, 0);
    FakeUsb dev(hw, {{&cdc}});
    Enumerate(dev, hw);
    const Bytes payload = Pattern(16, 5);
    TEST_ASSERT(cdc.Write({payload.data(), payload.size()}) == ErrorCode::NOT_SUPPORT);
    HostOut(dev, hw.ep2_out, payload);
    TEST_ASSERT(ReadAll(cdc) == payload);
  }

#if defined(LIBXR_DEBUG_BUILD) && defined(LIBXR_SYSTEM_POSIX_HOST)
  LibXR::TestFatalHook::ExpectHookFatal(
      []() { CDCUart cdc(EPNumber::EP1, EPNumber::EP2, EPNumber::EP3, 128, 128, 0); });
#endif
}

}  // namespace

void test_usb_cdc()
{
  TestEnumerationAndRequests();
  TestCdcToUart();
  TestTransmitReceiveAndTestClasses();
  TestBindUnbindThreadsSlots();
  TestTxQueueConfig();
}
