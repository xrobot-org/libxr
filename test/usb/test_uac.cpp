/**
 * @file test_uac.cpp
 * @brief UAC1 麦克风的假后端测试 / Fake-backend tests of the UAC1 microphone
 */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "class_lifecycle_test_common.hpp"
#include "test_assert.hpp"
#include "usb/device/uac/uac_mic.hpp"

namespace
{
using namespace UsbClassTest;
using LibXR::USB::UAC1MicrophoneQ;
using State = Endpoint::State;

struct Hw : FakeHw
{
  explicit Hw(size_t iso_bytes = 512U, uint8_t iso_slots = 0U)
      : ep1_in{EPNumber::EP1, Direction::IN, {mem.bytes, iso_bytes}, iso_slots}
  {
    Add(ep1_in);
  }
  AlignedMemory<512U> mem;
  FakeEp ep1_in;
};

class Mic : public UAC1MicrophoneQ<1, 16>
{
 public:
  using UAC1MicrophoneQ<1, 16>::UAC1MicrophoneQ;
  using UAC1MicrophoneQ<1, 16>::UnderrunCount;
  using UAC1MicrophoneQ<1, 16>::MissedTransferCount;
  using UAC1MicrophoneQ<1, 16>::DroppedFrameCount;
};

class StereoMic : public UAC1MicrophoneQ<2, 16>
{
 public:
  using UAC1MicrophoneQ<2, 16>::UAC1MicrophoneQ;
};

void InEnds(FakeUsb& dev, FakeEp& ep, ErrorCode result)
{
  TEST_ASSERT(ep.inflight);
  dev.Irq([&ep, result](bool isr) { ep.Done(isr, 0U, result); });
}

SetupPacket SetInterface(uint16_t itf, uint16_t alt)
{
  return Make(0x01U, 11U, alt, itf, 0U);
}

uint8_t GetInterface(FakeUsb& dev, Hw& hw, uint16_t itf)
{
  const Bytes got = ControlIn(dev, hw, Make(0x81U, 10U, 0U, itf, 1U));
  TEST_ASSERT(got.size() == 1U);
  return got[0];
}

constexpr uint8_t SET_CUR = Mic::SET_CUR, GET_CUR = Mic::GET_CUR, GET_MIN = Mic::GET_MIN,
                  GET_MAX = Mic::GET_MAX, SET_RES = Mic::SET_RES, GET_RES = Mic::GET_RES;
constexpr uint8_t EP_IN = 0xA2U, EP_OUT = 0x22U, ITF_IN = 0xA1U, ITF_OUT = 0x21U;
constexpr uint16_t FU = static_cast<uint16_t>(Mic::ID_FU << 8U);
constexpr uint16_t VOLUME = static_cast<uint16_t>(Mic::FU_VOLUME << 8U);
constexpr uint16_t MUTE = static_cast<uint16_t>(Mic::FU_MUTE << 8U);
constexpr uint16_t RATE = static_cast<uint16_t>(Mic::SAMPLING_FREQ_CONTROL << 8U);

void TestEnumeration()
{
  Hw hw;
  Mic mic(EPNumber::EP1, 16000U);
  FakeUsb dev(hw, {{&mic}}, Speed::HIGH);
  const Bytes fs = CheckDescriptorBasics(dev, hw, 117U, 2U, 4U, 18U);
  TEST_ASSERT(Le16(fs, 31) == 39U && fs[103] == 0x81U && Le16(fs, 105) == 34U &&
              hw.ep1_in.GetState() == State::DISABLED &&
              hw.ep1_in.MaxPacketSize() == 34U &&
              hw.ep1_in.GetType() == Endpoint::Type::ISOCHRONOUS &&
              GetInterface(dev, hw, 1U) == 0U && GetInterface(dev, hw, 0U) == 0U);
  dev.Reset(Speed::HIGH);
  SetAddress(dev, hw);
  SetConfiguration(dev, hw, 1U);
  TEST_ASSERT(hw.ep1_in.MaxPacketSize() == 34U);

  Hw hw2;
  StereoMic stereo(EPNumber::EP1, 44100U);
  FakeUsb dev2(hw2, {{&stereo}});
  dev2.Init(false);
  dev2.Reset();
  const Bytes st = GetDescriptor(dev2, hw2, 2U, 0U, 255U);
  TEST_ASSERT(st.size() == 118U && st[42] == 2U && Le16(st, 106) == 180U);
}

void TestStreamAndAlignment()
{
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    FakeEp& ep = hw.ep1_in;

    const Bytes stale(200U, 0xAAU);
    TEST_ASSERT(mic.WritePcm(stale.data(), stale.size()) == ErrorCode::OK);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.GetState() == State::IDLE && ep.LastLength() == 32U &&
                mic.QueueSize() == 0U && mic.UnderrunCount() == 1U);
    InDone(dev, ep);
    TEST_ASSERT(ep.transfers.back() == Bytes(32U, 0U));

    const Bytes pcm = Pattern(16U, 1U);
    TEST_ASSERT(mic.WritePcm(pcm.data(), pcm.size()) == ErrorCode::OK);
    dev.Sof(1U);
    InDone(dev, ep);
    Bytes exp = pcm;
    exp.insert(exp.end(), 16U, 0U);
    TEST_ASSERT(ep.transfers.back() == exp && mic.UnderrunCount() == 2U);

    const Bytes tail{7U, 7U, 7U};
    TEST_ASSERT(mic.WritePcm(tail.data(), tail.size()) == ErrorCode::OK);
    dev.Sof(2U);
    InDone(dev, ep);
    TEST_ASSERT(mic.QueueSize() == 1U);
    mic.ResetQueue();

    dev.Sof(4U);
    dev.Sof(5U);
    dev.Sof(6U);
    TEST_ASSERT(mic.DroppedFrameCount() == 1U);
    Drain(dev, ep);

    dev.Sof(8U);
    InEnds(dev, ep, ErrorCode::FAILED);
    dev.Sof(9U);
    InEnds(dev, ep, ErrorCode::OUT_OF_RANGE);
    TEST_ASSERT(mic.MissedTransferCount() == 2U && ep.GetState() == State::IDLE);

    ControlNone(dev, hw, SetInterface(1U, 0U));
    dev.Sof(10U);
    TEST_ASSERT(ep.GetState() == State::DISABLED && GetInterface(dev, hw, 1U) == 0U);
    ControlNone(dev, hw, SetInterface(0U, 0U));
    RefusedAll(dev, hw,
               {SetInterface(1U, 2U), SetInterface(0U, 1U), SetInterface(2U, 0U)});
  }
  // 跨开流边界拆散写同一采样帧保持 FRAME_BYTES 对齐 / Keep FRAME_BYTES alignment across
  // StartStreaming
  {
    using Stereo24Mic = LibXR::USB::UAC1MicrophoneQ<2U, 24U>;
    Hw hw;
    Stereo24Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    FakeEp& ep = hw.ep1_in;
    const uint8_t p1[1] = {0x01U}, p2[2] = {0x02U, 0x03U}, p3[2] = {0x04U, 0x05U};
    const uint8_t tail_plus[7] = {0x06U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U};
    TEST_ASSERT(mic.WritePcm(p1, sizeof(p1)) == ErrorCode::OK);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, ep);
    ControlNone(dev, hw, SetInterface(1U, 0U));
    TEST_ASSERT(mic.WritePcm(p2, sizeof(p2)) == ErrorCode::OK);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, ep);
    TEST_ASSERT(mic.WritePcm(p3, sizeof(p3)) == ErrorCode::OK);
    dev.Sof(1U);
    InDone(dev, ep);
    TEST_ASSERT(mic.WritePcm(tail_plus, sizeof(tail_plus)) == ErrorCode::OK);
    dev.Sof(2U);
    InDone(dev, ep);
    Bytes expected{0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U};
    expected.insert(expected.end(), 90U, 0U);
    TEST_ASSERT(ep.transfers.back() == expected && mic.QueueSize() == 0U);

    ControlNone(dev, hw, SetInterface(1U, 0U));
    TEST_ASSERT(mic.WritePcm(p1, sizeof(p1)) == ErrorCode::OK);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, ep);
    ControlNone(dev, hw, SetInterface(1U, 0U));
    mic.ResetQueue();
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, ep);
    TEST_ASSERT(mic.WritePcm(tail_plus + 1, 6U) == ErrorCode::OK);
    dev.Sof(3U);
    InDone(dev, ep);
    TEST_ASSERT(ep.transfers.back() == expected && mic.QueueSize() == 0U);
  }
}

void TestRequestsAndPacing()
{
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U, -0x2000, 0x0600, 0x0100);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    const Bytes rate{0x80U, 0x3EU, 0x00U};
    TEST_ASSERT(ControlIn(dev, hw, Make(EP_IN, GET_CUR, RATE, 0x81U, 3U)) == rate &&
                ControlIn(dev, hw, Make(EP_IN, GET_RES, RATE, 0x81U, 3U)) ==
                    (Bytes{1U, 0U, 0U}));
    ControlOut(dev, hw, Make(EP_OUT, SET_CUR, RATE, 0x81U, 3U), rate);
    RefusedData(dev, hw, Make(EP_OUT, SET_CUR, RATE, 0x81U, 3U), {0x80U, 0xBBU, 0x00U});

    TEST_ASSERT(ControlIn(dev, hw, Make(ITF_IN, GET_MIN, VOLUME, FU, 2U)) ==
                    (Bytes{0x00U, 0xE0U}) &&
                ControlIn(dev, hw, Make(ITF_IN, GET_MAX, VOLUME, FU, 2U)) ==
                    (Bytes{0x00U, 0x06U}) &&
                ControlIn(dev, hw, Make(ITF_IN, GET_RES, VOLUME, FU, 2U)) ==
                    (Bytes{0x00U, 0x01U}));
    ControlOut(dev, hw, Make(ITF_OUT, SET_CUR, VOLUME, FU, 2U), {0x00U, 0xF0U});
    TEST_ASSERT(ControlIn(dev, hw, Make(ITF_IN, GET_CUR, VOLUME | 1U, FU, 2U)) ==
                (Bytes{0x00U, 0xF0U}));
    ControlOut(dev, hw, Make(ITF_OUT, SET_CUR, MUTE, FU, 1U), {1U});
    TEST_ASSERT(ControlIn(dev, hw, Make(ITF_IN, GET_CUR, MUTE, FU, 1U)) == Bytes{1U});
    ControlOut(dev, hw, Make(ITF_OUT, SET_RES, VOLUME, FU, 2U), {0x05U, 0x00U});

    RefusedAll(
        dev, hw,
        {Make(EP_IN, GET_CUR, RATE, 0x81U, 2U), Make(EP_OUT, GET_CUR, RATE, 0x81U, 3U),
         Make(EP_IN, SET_CUR, RATE, 0x81U, 3U), Make(EP_IN, GET_CUR, 0x0200U, 0x81U, 3U),
         Make(EP_IN, GET_CUR, RATE, 0x82U, 3U),
         Make(ITF_IN, GET_CUR, VOLUME, 0x0100U, 2U),
         Make(ITF_IN, GET_CUR, VOLUME | 2U, FU, 2U),
         Make(ITF_IN, GET_CUR, VOLUME, FU, 1U), Make(ITF_IN, GET_CUR, MUTE, FU, 2U),
         Make(ITF_OUT, GET_CUR, VOLUME, FU, 2U), Make(ITF_IN, SET_CUR, VOLUME, FU, 2U),
         Make(ITF_IN, GET_MIN, MUTE, FU, 1U), Make(ITF_IN, GET_CUR, 0x0300U, FU, 1U),
         Make(ITF_IN, GET_CUR, VOLUME, FU | 1U, 2U),
         Make(0xC1U, GET_CUR, VOLUME, FU, 2U)});
    SetConfiguration(dev, hw, 0U);
    Refused(dev, hw, Make(EP_IN, GET_CUR, RATE, 0x81U, 3U));
  }
  {
    Hw hw;
    StereoMic mic(EPNumber::EP1, 44100U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, hw.ep1_in);
    for (uint16_t frame = 0; frame < 19U; ++frame)
    {
      dev.Sof(frame);
      InDone(dev, hw.ep1_in);
    }
    std::vector<size_t> expected(20U, 176U);
    expected[9] = 180U;
    expected[19] = 180U;
    TEST_ASSERT(hw.ep1_in.Lengths() == expected);
  }
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 8000U, 0, 0, 1, Speed::HIGH, 1024U, 3U);
    FakeUsb dev(hw, {{&mic}}, Speed::HIGH);
    Enumerate(dev, hw, Speed::HIGH);
    FakeEp& ep = hw.ep1_in;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.MaxPacketSize() == 10U && ep.LastLength() == 8U);
    InDone(dev, ep);
    dev.Sof(10U, 0U);
    dev.Sof(10U, 2U);
    TEST_ASSERT(ep.starts.size() == 1U);
    dev.Sof(10U, 3U);
    InDone(dev, ep);
    dev.Sof(2047U, 6U);
    InDone(dev, ep);
    dev.Sof(0U, 2U);
    InDone(dev, ep);
    ControlNone(dev, hw, SetInterface(1U, 0U));
    ControlNone(dev, hw, SetInterface(1U, 1U));
    InDone(dev, ep);
    dev.Sof(0U, 6U);
    TEST_ASSERT(ep.starts.size() == 5U);
    dev.Sof(1U, WHOLE_FRAME);
    TEST_ASSERT(ep.starts.size() == 6U);
    InDone(dev, ep);
  }
}

void TestBindSetInterfaceThreadsSlots()
{
  {
    Hw hw;
    hw.ep1_in.configure_result = ErrorCode::NOT_SUPPORT;
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    hw.ep1_in.configure_result = ErrorCode::OK;
    SetConfiguration(dev, hw, 1U);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(hw.ep1_in.inflight);
  }
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    FakeEp& ep = hw.ep1_in;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    ep.shrink_after = ep.limit_calls;
    Refused(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.MaxPacketSize() == 32U && ep.GetState() == State::DISABLED &&
                ep.stops == 1U && ep.closes == 3U && !ep.inflight &&
                GetInterface(dev, hw, 1U) == 0U);
    dev.Sof(1U);
    TEST_ASSERT(ep.starts.size() == 1U);
    ep.shrink_after = -1;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.MaxPacketSize() == 34U && ep.inflight && ep.starts.size() == 2U);
    ep.configure_result = ErrorCode::FAILED;
    Refused(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.GetState() == State::DISABLED && !ep.inflight &&
                GetInterface(dev, hw, 1U) == 0U);
    ep.configure_result = ErrorCode::OK;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.inflight);
  }
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U, 0, 0, 1, Speed::HIGH, 2048U, 1U);
    FakeUsb dev(hw, {{&mic}}, Speed::HIGH);
    Enumerate(dev, hw, Speed::HIGH);
    const Bytes other = GetDescriptor(dev, hw, 7U, 0U, 255U);
    TEST_ASSERT(Le16(other, 105) == 34U);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(hw.ep1_in.MaxPacketSize() == 6U && hw.ep1_in.LastLength() == 4U);
  }
  {
    Hw hw(256U);
    StereoMic stereo(EPNumber::EP1, 48000U);
    FakeUsb dev(hw, {{&stereo}});
    dev.Init(false);
    dev.Reset();
    RefusedAll(dev, hw,
               {Make(0x80U, 6U, 0x0200U, 0U, 255U), Make(0x00U, 9U, 1U, 0U, 0U)});
  }
  for (int how = 0; how < 4; ++how)
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    const Bytes pcm = Pattern(64U, 90U);
    TEST_ASSERT(mic.WritePcm(pcm.data(), pcm.size()) == ErrorCode::OK);
    dev.Sof(1U);
    TriggerUnbind(dev, hw, how);
    TEST_ASSERT(!hw.ep1_in.inflight && hw.ep1_in.transfers.empty() &&
                mic.QueueSize() == 32U);
    RebindAfterUnbind(dev, hw, how);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(hw.ep1_in.inflight && mic.QueueSize() == 0U);
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.transfers.back() == Bytes(32U, 0U));
  }
  {
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    FakeEp& ep = hw.ep1_in;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    ep.stuck = true;
    const size_t cfg = ep.configures;
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(dev.resets == 0U && ep.configures == cfg);
    dev.Irq([&ep](bool isr) { ep.TimedOut(isr); });
    TEST_ASSERT(dev.resets == 1U && !dev.Inited() && ep.GetState() == State::DISABLED);
    ep.stuck = false;
    Enumerate(dev, hw);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    TEST_ASSERT(ep.inflight);
  }
  {
    constexpr uint16_t SAMPLES = 2000U;
    Hw hw;
    Mic mic(EPNumber::EP1, 16000U, 0, 0, 1, Speed::FULL, 256U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    FakeEp& ep = hw.ep1_in;
    std::atomic<bool> written{false};
    std::thread producer(
        [&]()
        {
          Bytes all;
          for (uint16_t s = 1; s <= SAMPLES; ++s)
          {
            all.push_back(static_cast<uint8_t>(s));
            all.push_back(static_cast<uint8_t>(s >> 8U));
          }
          for (size_t at = 0, step = 1; at < all.size();)
          {
            const size_t n = std::min(all.size() - at, 1U + (step * 37U) % 61U);
            if (mic.WritePcm(all.data() + at, n) == ErrorCode::OK)
            {
              at += n;
              ++step;
            }
            else
            {
              std::this_thread::yield();
            }
          }
          written.store(true, std::memory_order_release);
        });
    std::thread irq(
        [&]()
        {
          uint16_t frame = 0;
          for (size_t idle = 0, g = 0; g < 500000U && idle < 50U; ++g)
          {
            dev.Sof(frame);
            frame = static_cast<uint16_t>((frame + 1U) & 0x7ffU);
            dev.Irq(
                [&ep](bool isr)
                {
                  if (ep.inflight)
                  {
                    ep.Done(isr, ep.LastLength());
                  }
                });
            const bool drained =
                written.load(std::memory_order_acquire) && mic.QueueSize() < 2U;
            idle = drained ? idle + 1U : 0U;
            if (!drained)
            {
              std::this_thread::yield();
            }
          }
        });
    producer.join();
    irq.join();
    std::vector<uint16_t> samples;
    for (const Bytes& p : ep.transfers)
    {
      for (size_t i = 0; i < p.size(); i += 2U)
      {
        if (const uint16_t s = Le16(p, i); s != 0U)
        {
          samples.push_back(s);
        }
      }
    }
    TEST_ASSERT(samples.size() == SAMPLES && mic.DroppedFrameCount() == 0U);
    for (size_t i = 0; i < samples.size(); ++i)
    {
      TEST_ASSERT(samples[i] == i + 1U);
    }
  }
  for (uint8_t slots : {0U, 1U, 8U})
  {
    const size_t count = SlotsOf(slots);
    Hw hw(512U, slots);
    Mic mic(EPNumber::EP1, 16000U);
    FakeUsb dev(hw, {{&mic}});
    Enumerate(dev, hw);
    ControlNone(dev, hw, SetInterface(1U, 1U));
    for (uint16_t frame = 1U; frame <= count + 1U; ++frame)
    {
      dev.Sof(frame);
    }
    TEST_ASSERT(mic.DroppedFrameCount() == 2U);
    Drain(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.transfers.size() == count);
  }
}

}  // namespace

void test_usb_uac()
{
  TestEnumeration();
  TestStreamAndAlignment();
  TestRequestsAndPacing();
  TestBindSetInterfaceThreadsSlots();
}
