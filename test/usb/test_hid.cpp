/**
 * @file test_hid.cpp
 * @brief HID 类的假后端测试 / Fake-backend tests of the HID classes
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <thread>
#include <vector>

#include "class_lifecycle_test_common.hpp"
#include "test_assert.hpp"
#include "usb/device/hid/hid.hpp"
#include "usb/device/hid/hid_gamepad.hpp"
#include "usb/device/hid/hid_keyboard.hpp"
#include "usb/device/hid/hid_mouse.hpp"

namespace
{
using namespace UsbClassTest;
using LibXR::Callback;
using LibXR::ConstRawData;
using LibXR::USB::HID;
using LibXR::USB::HIDGamepad;
using LibXR::USB::HIDGamepadBipolar;
using LibXR::USB::HIDKeyboard;
using LibXR::USB::HIDMouse;

struct Hw : FakeHw
{
  explicit Hw(uint8_t data_slots = 0U)
      : ep1_in{EPNumber::EP1, Direction::IN, {mem[0].bytes, 1024U}, data_slots},
        ep2_out{EPNumber::EP2, Direction::OUT, {mem[1].bytes, 1024U}, data_slots}
  {
    Add(ep1_in);
    Add(ep2_out);
    Add(ep3_in);
  }
  AlignedMemory<1024U> mem[3];
  FakeEp ep1_in, ep2_out;
  FakeEp ep3_in{EPNumber::EP3, Direction::IN, {mem[2].bytes, 128U}};
};

SetupPacket InterfaceDescriptor(uint8_t type, uint8_t index, uint16_t length)
{
  return Make(0x81U, 6U, static_cast<uint16_t>(type << 8U | index), 0U, length);
}

constexpr uint8_t GET_REPORT = 0x01U, GET_IDLE = 0x02U, GET_PROTOCOL = 0x03U;
constexpr uint8_t SET_REPORT = 0x09U, SET_IDLE = 0x0AU, SET_PROTOCOL = 0x0BU;
constexpr uint8_t INPUT = 1U, OUTPUT = 2U, FEATURE = 3U;
uint16_t Report(uint8_t type, uint8_t id)
{
  return static_cast<uint16_t>(type << 8U | id);
}
constexpr uint8_t TEST_REPORT_DESC[8] = {0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0xC0, 0x00};

class TestHid : public HID
{
 public:
  TestHid(EPNumber in, EPNumber out, size_t in_sz = 8U, size_t out_sz = 2U)
      : HID(in, out, in_sz, out_sz, 10U, 10U)
  {
  }
  using HID::GetInEndpoint;
  using HID::GetOutEndpoint;
  size_t in_completions = 0, out_reports = 0;
  ErrorCode last_in_result = ErrorCode::OK;
  Bytes last_out, feature{0x11U, 0x22U, 0x33U};

 protected:
  ConstRawData GetReportDesc() const override { return {TEST_REPORT_DESC, 8U}; }
  void OnDataInComplete(bool, const Endpoint::Completion& c) override
  {
    ++in_completions;
    last_in_result = c.result;
  }
  ErrorCode OnOutReport(bool, ConstRawData r) override
  {
    const auto* p = static_cast<const uint8_t*>(r.addr_);
    last_out.assign(p, p + r.size_);
    ++out_reports;
    return ErrorCode::OK;
  }
  ErrorCode OnGetReport(bool isr, ReportType t, uint8_t id, ConstRawData& d) override
  {
    if (t == ReportType::FEATURE && id == 5U)
    {
      d = {feature.data(), feature.size()};
      return ErrorCode::OK;
    }
    return HID::OnGetReport(isr, t, id, d);
  }
  ErrorCode OnSetReport(bool isr, ReportType t, uint8_t id, ConstRawData d) override
  {
    if (t == ReportType::FEATURE && id == 5U)
    {
      const auto* p = static_cast<const uint8_t*>(d.addr_);
      feature.assign(p, p + d.size_);
      return ErrorCode::OK;
    }
    return HID::OnSetReport(isr, t, id, d);
  }
};

class TestKeyboard : public HIDKeyboard
{
 public:
  using HIDKeyboard::HIDKeyboard;
  size_t in_completions = 0;
  void OnDataInComplete(bool, const Endpoint::Completion&) override { ++in_completions; }
};

struct LedSeen
{
  Callback<bool, bool, bool> Cb()
  {
    return Callback<bool, bool, bool>::Create(
        [](bool, LedSeen* s, bool n, bool c, bool sc)
        {
          ++s->calls;
          s->num = n;
          s->caps = c;
          s->scroll = sc;
        },
        this);
  }
  unsigned calls = 0;
  bool num = false, caps = false, scroll = false;
};

void TestEnumeration()
{
  {
    Hw hw;
    HIDKeyboard kbd(EPNumber::EP1, EPNumber::EP2, true);
    FakeUsb dev(hw, {{&kbd}}, Speed::HIGH);
    const Bytes fs = CheckDescriptorBasics(dev, hw, 41U, 1U, 4U, 9U),
                report = ControlIn(dev, hw, InterfaceDescriptor(0x22U, 0U, 255U));
    TEST_ASSERT(fs[13] == 2U && fs[14] == 3U && fs[15] == 1U && fs[16] == 1U &&
                Le16(fs, 25) == 63U && Le16(fs, 31) == 8U && Le16(fs, 38) == 1U &&
                hw.ep2_out.inflight && hw.ep2_out.LastLength() == 1U &&
                report.size() == 63U && report[0] == 0x05U && report[62] == 0xC0U &&
                ControlIn(dev, hw, InterfaceDescriptor(0x21U, 0U, 255U)) ==
                    Bytes(fs.begin() + 18, fs.begin() + 27) &&
                ControlIn(dev, hw, InterfaceDescriptor(0x22U, 0U, 4U)).size() == 4U);
    RefusedAll(
        dev, hw,
        {InterfaceDescriptor(0x22U, 1U, 255U), InterfaceDescriptor(0x23U, 0U, 255U)});
    HIDMouse mouse(EPNumber::EP1, 4U);
    Hw mhw;
    FakeUsb mdev(mhw, {{&mouse}});
    Enumerate(mdev, mhw);
    TEST_ASSERT(GetDescriptor(mdev, mhw, 2U, 0U, 255U).size() == 34U &&
                ControlIn(mdev, mhw, InterfaceDescriptor(0x22U, 0U, 255U)).size() == 52U);
    HIDGamepadBipolar pad(EPNumber::EP1);
    Hw phw;
    FakeUsb pdev(phw, {{&pad}});
    Enumerate(pdev, phw);
    const Bytes greport = ControlIn(pdev, phw, InterfaceDescriptor(0x22U, 0U, 255U));
    TEST_ASSERT(greport.size() == 50U && Le16(greport, 21) == 0xF800U &&
                Le16(greport, 24) == 0x07FFU);
  }
  {
    Hw hw;
    TestHid hid(EPNumber::EP1, EPNumber::EP2, 100U, 100U);
    FakeUsb dev(hw, {{&hid}}, Speed::HIGH);
    Enumerate(dev, hw, Speed::HIGH);
    TEST_ASSERT(Le16(GetDescriptor(dev, hw, 2U, 0U, 255U), 31) == 100U &&
                Le16(GetDescriptor(dev, hw, 7U, 0U, 255U), 31) == 64U &&
                hw.ep2_out.LastLength() == 100U);
    Enumerate(dev, hw, Speed::FULL);
    const Bytes report = Pattern(100U, 3U, 1U);
    TEST_ASSERT(hw.ep1_in.MaxPacketSize() == 64U && hw.ep2_out.LastLength() == 128U &&
                hid.SendInputReport({report.data(), report.size()}, false) ==
                    ErrorCode::OK &&
                hw.ep1_in.LastLength() == 100U && hw.ep1_in.LastBytes() == report);
    HostOut(dev, hw.ep2_out, Pattern(100U, 9U, 1U));
    TEST_ASSERT(hid.out_reports == 1U && hid.last_out == Pattern(100U, 9U, 1U));
  }
}

void TestRequests()
{
  Hw hw;
  TestHid hid(EPNumber::EP1, EPNumber::EP2);
  FakeUsb dev(hw, {{&hid}});
  Enumerate(dev, hw);

  ControlNone(dev, hw, Make(0x21U, SET_IDLE, 0x7D00U, 0U, 0U));
  ControlNone(dev, hw, Make(0x21U, SET_PROTOCOL, 0U, 0U, 0U));
  TEST_ASSERT(
      ControlIn(dev, hw, Make(0xA1U, GET_IDLE, 0U, 0U, 1U)) == Bytes{0x7DU} &&
      hid.GetIdleRate() == 0x7DU &&
      ControlIn(dev, hw, Make(0xA1U, GET_PROTOCOL, 0U, 0U, 1U)) == Bytes{0U} &&
      ControlIn(dev, hw, Make(0xA1U, GET_REPORT, Report(INPUT, 0U), 0U, 8U)).empty() &&
      ControlIn(dev, hw, Make(0xA1U, GET_REPORT, Report(FEATURE, 5U), 0U, 2U)) ==
          (Bytes{0x11U, 0x22U}));
  ControlOut(dev, hw, Make(0x21U, SET_REPORT, Report(FEATURE, 5U), 0U, 2U),
             {0x44U, 0x55U});
  ControlOut(dev, hw, Make(0x21U, SET_REPORT, Report(OUTPUT, 0U), 0U, 2U),
             {0x66U, 0x77U});
  TEST_ASSERT(hid.feature == (Bytes{0x44U, 0x55U}) &&
              hid.last_out == (Bytes{0x66U, 0x77U}));
  RefusedData(dev, hw, Make(0x21U, SET_REPORT, Report(INPUT, 0U), 0U, 1U), {0x01U});
  RefusedAll(
      dev, hw,
      {Make(0x21U, SET_IDLE, 0x7D01U, 0U, 0U), Make(0xA1U, GET_IDLE, 1U, 0U, 1U),
       Make(0xA1U, GET_IDLE, 0U, 0U, 2U), Make(0x21U, GET_IDLE, 0U, 0U, 1U),
       Make(0x21U, SET_PROTOCOL, 2U, 0U, 0U), Make(0xA1U, GET_PROTOCOL, 0U, 0U, 2U),
       Make(0xA1U, GET_REPORT, Report(0U, 0U), 0U, 8U),
       Make(0xA1U, GET_REPORT, Report(4U, 0U), 0U, 8U),
       Make(0x21U, GET_REPORT, Report(INPUT, 0U), 0U, 8U),
       Make(0x21U, SET_REPORT, Report(OUTPUT, 0U), 0U, 0U),
       Make(0xA1U, SET_REPORT, Report(OUTPUT, 0U), 0U, 2U),
       Make(0x21U, SET_REPORT, Report(5U, 0U), 0U, 2U),
       Make(0xA2U, GET_REPORT, Report(INPUT, 0U), 0x81U, 8U),
       Make(0xC1U, GET_REPORT, Report(INPUT, 0U), 0U, 8U),
       Make(0xA1U, 0x05U, 0U, 0U, 1U)});
  SetConfiguration(dev, hw, 1U);
  TEST_ASSERT(ControlIn(dev, hw, Make(0xA1U, GET_PROTOCOL, 0U, 0U, 1U)) == Bytes{1U} &&
              hid.GetIdleRate() == 0U);
  Hw khw, mhw;
  HIDKeyboard keyboard(EPNumber::EP1, EPNumber::EP2);
  LedSeen led;
  keyboard.SetOnLedChangeCallback(led.Cb());
  FakeUsb kdev(khw, {{&keyboard}});
  Enumerate(kdev, khw);
  ControlOut(kdev, khw, Make(0x21U, SET_REPORT, Report(OUTPUT, 0U), 0U, 1U), {0x04U});
  TEST_ASSERT(led.calls == 1U && keyboard.GetScrollLock() && !keyboard.GetNumLock());
  Refused(kdev, khw, Make(0x21U, SET_REPORT, Report(OUTPUT, 0U), 0U, 65U));
  HIDMouse mouse(EPNumber::EP1);
  FakeUsb mdev(mhw, {{&mouse}});
  Enumerate(mdev, mhw);
  RefusedData(mdev, mhw, Make(0x21U, SET_REPORT, Report(OUTPUT, 0U), 0U, 1U), {0x01U});
}

void TestInputAndOutput()
{
  {
    Hw hw;
    TestHid hid(EPNumber::EP1, EPNumber::EP_INVALID, 8U, 0U);
    FakeUsb dev(hw, {{&hid}});
    Bytes report = Pattern(8U, 0x40U, 1U), second = Pattern(5U, 0x60U, 1U);
    auto send = [&](const Bytes& b, bool isr = false)
    { return hid.SendInputReport({b.data(), b.size()}, isr); };
    TEST_ASSERT(send(report) == ErrorCode::FAILED);
    Enumerate(dev, hw);
    TEST_ASSERT(hid.GetInEndpoint() == &hw.ep1_in && hid.GetOutEndpoint() == nullptr &&
                hid.SendInputReport({nullptr, 8U}, false) == ErrorCode::ARG_ERR &&
                hid.SendInputReport({report.data(), 0U}, false) == ErrorCode::ARG_ERR &&
                hid.SendInputReport({report.data(), 9U}, false) == ErrorCode::ARG_ERR &&
                send(report) == ErrorCode::OK && send(second, true) == ErrorCode::OK &&
                send(report) == ErrorCode::BUSY);
    report[0] = 0xEEU;
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(hid.in_completions == 1U && send(report) == ErrorCode::OK);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hid.in_completions == 3U &&
                hw.ep1_in.transfers[0] == Pattern(8U, 0x40U, 1U) &&
                hw.ep1_in.transfers[2] == report && send(report) == ErrorCode::OK);
    SetHalt(dev, hw, 0x81U);
    TEST_ASSERT(hid.last_in_result == ErrorCode::ABORTED &&
                send(second) == ErrorCode::OK);
    ClearHalt(dev, hw, 0x81U);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.transfers.back() == second);
  }
  {
    Hw hw;
    HIDKeyboard kbd(EPNumber::EP1, EPNumber::EP2, true);
    LedSeen led;
    kbd.SetOnLedChangeCallback(led.Cb());
    FakeUsb dev(hw, {{&kbd}}, Speed::HIGH);
    Enumerate(dev, hw);
    using Key = HIDKeyboard::KeyCode;
    TEST_ASSERT(kbd.PressKey({Key::A, Key::B}, HIDKeyboard::LEFT_SHIFT) == ErrorCode::OK);
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(kbd.PressKey({Key::A, Key::B, Key::C, Key::D, Key::E, Key::F, Key::G},
                             HIDKeyboard::LEFT_SHIFT, true) == ErrorCode::OK &&
                hw.ep1_in.LastBytes() ==
                    (Bytes{HIDKeyboard::LEFT_SHIFT, 0, 1, 1, 1, 1, 1, 1}));
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(
        kbd.PressKey({Key::A, Key::B, Key::C, Key::D, Key::E, Key::F, Key::G, Key::H,
                      Key::I, Key::J, Key::K, Key::L, Key::M, Key::N, Key::O, Key::P},
                     HIDKeyboard::RIGHT_CTRL, false) == ErrorCode::OK &&
        hw.ep1_in.LastBytes() == (Bytes{HIDKeyboard::RIGHT_CTRL, 0, 1, 1, 1, 1, 1, 1}));
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(kbd.PressKey({Key::Z}) == ErrorCode::OK &&
                kbd.ReleaseAll() == ErrorCode::OK);
    Drain(dev, hw.ep1_in);
    HostOut(dev, hw.ep2_out, {0x03U});
    TEST_ASSERT(hw.ep1_in.transfers.back() == Bytes(8U, 0U) && led.calls == 1U &&
                kbd.GetNumLock() && kbd.GetCapsLock());
    HostOut(dev, hw.ep2_out, {});
    TEST_ASSERT(led.calls == 1U && hw.ep2_out.inflight);
  }
  {
    Hw hw;
    HIDMouse mouse(EPNumber::EP1);
    HIDGamepad pad(EPNumber::EP3);
    FakeUsb dev(hw, {{&mouse, &pad}});
    Enumerate(dev, hw);
    TEST_ASSERT(mouse.Move(HIDMouse::LEFT, 5, -3, 1) == ErrorCode::OK &&
                hw.ep1_in.LastBytes() == (Bytes{0x01U, 0x05U, 0xFDU, 0x01U}) &&
                pad.Send(100, -100, 3000, 1024, 0x03U) == ErrorCode::OK &&
                hw.ep3_in.LastBytes() ==
                    (Bytes{100, 0, 0, 0, 0xFF, 0x07, 0x00, 0x04, 0x03}) &&
                pad.SendButtons(0x80U) == ErrorCode::OK &&
                pad.SendAxes(1, 2, 3, 4) == ErrorCode::BUSY);
    Drain(dev, hw.ep3_in);
    TEST_ASSERT(pad.SendButtons(0x01U) == ErrorCode::OK &&
                (Drain(dev, hw.ep3_in),
                 hw.ep3_in.transfers.back() == (Bytes{1, 0, 2, 0, 3, 0, 4, 0, 0x01})));
  }
  {
    Hw hw;
    TestHid hid(EPNumber::EP1, EPNumber::EP2);
    FakeUsb dev(hw, {{&hid}});
    Enumerate(dev, hw);
    dev.Irq([&hw](bool isr) { hw.ep2_out.Done(isr, 0U, ErrorCode::FAILED); });
    TEST_ASSERT(hid.out_reports == 0U && hw.ep2_out.inflight);
    SetHalt(dev, hw, 0x02U);
    TEST_ASSERT(hw.ep2_out.stops == 1U && !hw.ep2_out.inflight);
    ClearHalt(dev, hw, 0x02U);
    HostOut(dev, hw.ep2_out, {0x10U, 0x20U});
    TEST_ASSERT(hid.out_reports == 1U && hid.last_out == (Bytes{0x10U, 0x20U}));
  }
}

void TestBindUnbindThreadsSlots()
{
  {
    Hw hw;
    hw.ep2_out.configure_result = ErrorCode::FAILED;
    HIDKeyboard kbd(EPNumber::EP1, EPNumber::EP2, true);
    FakeUsb dev(hw, {{&kbd}}, Speed::HIGH);
    dev.Init(false), dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && kbd.ReleaseAll() == ErrorCode::FAILED);
    hw.ep2_out.configure_result = ErrorCode::OK;
    SetConfiguration(dev, hw, 1U);
    Hw hw2;
    TestHid hid(EPNumber::EP3, EPNumber::EP_INVALID, 100U, 0U);
    FakeUsb hdev(hw2, {{&hid}});
    hdev.Init(false), hdev.Reset();
    Refused(hdev, hw2, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(kbd.ReleaseAll() == ErrorCode::OK && hw2.ep3_in.closes == 1U &&
                hw2.ep3_in.MaxTransferSize() == 64U);
  }
  for (int how = 0; how < 4; ++how)
  {
    Hw hw;
    TestKeyboard kbd(EPNumber::EP1, EPNumber::EP2, true);
    FakeUsb dev(hw, {{&kbd}}, Speed::HIGH);
    Enumerate(dev, hw);
    HostOut(dev, hw.ep2_out, {0x02U});
    TEST_ASSERT(kbd.PressKey({HIDKeyboard::KeyCode::A}) == ErrorCode::OK &&
                kbd.ReleaseAll() == ErrorCode::OK);
    TriggerUnbind(dev, hw, how);
    TEST_ASSERT(hw.ep1_in.stops == 1U && hw.ep2_out.stops == 1U &&
                hw.ep1_in.transfers.empty() && kbd.in_completions == 0U);
    RebindAfterUnbind(dev, hw, how);
    TEST_ASSERT(hw.ep2_out.inflight && kbd.GetCapsLock() &&
                kbd.PressKey({HIDKeyboard::KeyCode::C}) == ErrorCode::OK);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.transfers.size() == 1U && kbd.in_completions == 1U);
  }
  {
    Hw hw;
    TestHid a(EPNumber::EP1, EPNumber::EP2),
        b(EPNumber::EP1, EPNumber::EP_INVALID, 8U, 0U);
    FakeUsb dev(hw, {{&a}, {&b}});
    Enumerate(dev, hw);
    size_t steps = 0, switches = 0;
    uint8_t cfg = 1U;
    bool ctrl_open = false;
    std::atomic<bool> stop{false};
    std::thread irq(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            dev.Irq(
                [&](bool isr)
                {
                  ++steps;
                  if (ctrl_open && hw.in0.inflight)
                  {
                    hw.in0.Done(isr, 0U), ctrl_open = false;
                  }
                  if (hw.ep1_in.inflight)
                  {
                    hw.ep1_in.Done(isr, hw.ep1_in.LastLength());
                  }
                  if (hw.ep2_out.inflight && steps % 3U == 0U)
                  {
                    hw.ep2_out.HostSends(isr, {static_cast<uint8_t>(steps), 0x00U});
                  }
                  if (!ctrl_open && steps % 7U == 0U)
                  {
                    dev.HwSetup(isr, Make(0x00U, 9U, cfg = 3U - cfg, 0U, 0U)),
                        ctrl_open = true, ++switches;
                  }
                });
            std::this_thread::yield();
          }
        });
    constexpr size_t PER_SENDER = 160U;
    std::vector<uint32_t> ok[4];
    auto send = [&](uint8_t id, TestHid& h, uint8_t tag, bool isr)
    {
      for (uint32_t seq = 0; ok[id].size() < PER_SENDER; ++seq)
      {
        uint8_t r[8] = {tag,
                        id,
                        0,
                        0,
                        0,
                        0,
                        static_cast<uint8_t>(~id),
                        static_cast<uint8_t>(tag ^ id)};
        std::memcpy(r + 2, &seq, sizeof(seq));
        const ErrorCode res = h.SendInputReport({r, 8U}, isr);
        TEST_ASSERT(res == ErrorCode::OK || res == ErrorCode::BUSY ||
                    res == ErrorCode::FAILED);
        if (res == ErrorCode::OK)
        {
          ok[id].push_back(seq);
        }
        else
        {
          std::this_thread::yield();
        }
      }
    };
    std::thread s0(send, 0U, std::ref(a), 0xA1U, false),
        s1(send, 1U, std::ref(a), 0xA1U, true), s2(send, 2U, std::ref(a), 0xA1U, false),
        s3(send, 3U, std::ref(b), 0xB2U, false);
    s0.join(), s1.join(), s2.join(), s3.join();
    stop.store(true, std::memory_order_release), irq.join();
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(!dev.masked.load());
    size_t a_starts = 0, b_starts = 0;
    for (const FakeEp::Start& st : hw.ep1_in.starts)
    {
      TEST_ASSERT(st.bytes.size() == 8U &&
                  (st.bytes[0] == 0xA1U || st.bytes[0] == 0xB2U) &&
                  (st.epoch % 2U == 1U) == (st.bytes[0] == 0xA1U));
      (st.bytes[0] == 0xA1U ? a_starts : b_starts)++;
    }
    size_t next_at[4] = {};
    for (const Bytes& r : hw.ep1_in.transfers)
    {
      const uint8_t id = r[1];
      TEST_ASSERT(r.size() == 8U && id < 4U && r[6] == static_cast<uint8_t>(~id) &&
                  r[7] == static_cast<uint8_t>(r[0] ^ id) &&
                  (id == 3U) == (r[0] == 0xB2U));
      uint32_t seq = 0;
      std::memcpy(&seq, r.data() + 2, sizeof(seq));
      size_t& at = next_at[id];
      while (at < ok[id].size() && ok[id][at] != seq) ++at;
      TEST_ASSERT(at < ok[id].size());
      ++at;
    }
    TEST_ASSERT(switches > 2U && a_starts > 0U && b_starts > 0U);
  }
  for (uint8_t slots : {0U, 1U, 8U})
  {
    Hw hw(slots);
    TestHid hid(EPNumber::EP1, EPNumber::EP2);
    FakeUsb dev(hw, {{&hid}});
    Enumerate(dev, hw);
    size_t accepted = 0;
    for (Bytes p = Pattern(8U, 0U, 1U);
         accepted < 16U && hid.SendInputReport({p.data(), 8U}, false) == ErrorCode::OK;
         p[0] = static_cast<uint8_t>(++accepted));
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(accepted == SlotsOf(slots) && hw.ep1_in.transfers.size() == accepted);
  }
}

}  // namespace

void test_usb_hid()
{
  TestEnumeration();
  TestRequests();
  TestInputAndOutput();
  TestBindUnbindThreadsSlots();
}
