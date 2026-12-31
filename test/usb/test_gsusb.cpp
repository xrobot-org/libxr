/**
 * @file test_gsusb.cpp
 * @brief gs_usb 类的假后端测试 / Fake-backend tests of the gs_usb class
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "class_lifecycle_test_common.hpp"
#include "flash.hpp"
#include "gs_usb.hpp"
#include "raw_sequential.hpp"
#include "test_assert.hpp"
#include "timer.hpp"

namespace
{
using namespace UsbClassTest;
using LibXR::ConstRawData;
using LibXR::USB::GsUsbClass;
namespace Gs = LibXR::USB::GsUsb;

struct Hw : FakeHw
{
  explicit Hw(size_t data_mem = 1024U, uint8_t slots = 0U)
      : ep1_in(EPNumber::EP1, Direction::IN, {mem[0].bytes, data_mem}, slots),
        ep2_out(EPNumber::EP2, Direction::OUT, {mem[1].bytes, data_mem}, slots)
  {
    Add(ep1_in);
    Add(ep2_out);
  }
  AlignedMemory<1024U> mem[2];
  FakeEp ep1_in, ep2_out;
};

constexpr uint8_t OUT_VENDOR = 0x41U, IN_VENDOR = 0xC1U;
constexpr uint8_t Req(Gs::BReq r) { return static_cast<uint8_t>(r); }

Bytes U32s(std::initializer_list<uint32_t> values)
{
  Bytes b;
  for (uint32_t v : values)
  {
    const auto* p = reinterpret_cast<const uint8_t*>(&v);
    b.insert(b.end(), p, p + sizeof(v));
  }
  return b;
}

uint32_t U32(const Bytes& b, size_t off)
{
  uint32_t v = 0;
  std::memcpy(&v, &b[off], sizeof(v));
  return v;
}

void VendorOut(FakeUsb& dev, Hw& hw, Gs::BReq r, uint16_t val, const Bytes& d)
{
  ControlOut(dev, hw, Make(OUT_VENDOR, Req(r), val, 0U, static_cast<uint16_t>(d.size())),
             d);
}
Bytes VendorIn(FakeUsb& dev, Hw& hw, Gs::BReq r, uint16_t val, uint16_t len)
{
  return ControlIn(dev, hw, Make(IN_VENDOR, Req(r), val, 0U, len));
}
void HostFormat(FakeUsb& dev, Hw& hw)
{
  VendorOut(dev, hw, Gs::BReq::HOST_FORMAT, 1U, U32s({0x0000BEEFU}));
}
void Mode(FakeUsb& dev, Hw& hw, uint16_t ch, Gs::CanMode m, uint32_t flags = 0U)
{
  VendorOut(dev, hw, Gs::BReq::MODE, ch, U32s({static_cast<uint32_t>(m), flags}));
}

Bytes Frame(uint32_t echo_id, uint32_t can_id, uint8_t dlc, uint8_t ch, uint8_t flags,
            const Bytes& data)
{
  const size_t ds = (flags & Gs::CAN_FLAG_FD) != 0U ? 64U : 8U;
  Bytes f(12U + ds, 0U);
  std::memcpy(&f[0], &echo_id, 4U);
  std::memcpy(&f[4], &can_id, 4U);
  f[8] = dlc;
  f[9] = ch;
  f[10] = flags;
  std::copy(data.begin(), data.begin() + std::min(data.size(), ds), f.begin() + 12);
  return f;
}

struct TxQueueModel
{
  size_t capacity = SIZE_MAX, queued = 0;
  unsigned refused = 0;
  ErrorCode full_error = ErrorCode::FULL;
  bool Take()
  {
    if (queued >= capacity)
    {
      ++refused;
      return false;
    }
    ++queued;
    return true;
  }
  void Drain(size_t n) { queued -= std::min(n, queued); }
};

class StubCan : public LibXR::CAN
{
 public:
  ErrorCode SetConfig(const Configuration& cfg) override
  {
    if (configure_result != ErrorCode::OK)
    {
      return configure_result;
    }
    last = cfg;
    ++configures;
    return ErrorCode::OK;
  }
  uint32_t GetClockFreq() const override { return 42000000U; }
  ErrorCode AddMessage(const ClassicPack& pack) override
  {
    if (!queue.Take())
    {
      return queue.full_error;
    }
    tx.push_back(pack);
    return ErrorCode::OK;
  }
  ErrorCode GetErrorState(ErrorState& state) const override
  {
    if (!has_state)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    state = error_state;
    return ErrorCode::OK;
  }
  void Inject(uint32_t id, const Bytes& data, Type type = Type::STANDARD)
  {
    ClassicPack p{};
    p.id = id;
    p.type = type;
    p.dlc = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), p.data);
    OnMessage(p, false);
  }
  Configuration last{};
  size_t configures = 0;
  std::vector<ClassicPack> tx;
  bool has_state = false;
  ErrorState error_state{};
  ErrorCode configure_result = ErrorCode::OK;
  TxQueueModel queue;
};

class StubFdCan : public LibXR::FDCAN
{
 public:
  ErrorCode SetConfig(const CAN::Configuration& cfg) override
  {
    static_cast<CAN::Configuration&>(last) = cfg;
    return ErrorCode::OK;
  }
  ErrorCode SetConfig(const FDCAN::Configuration& cfg) override
  {
    last = cfg;
    ++fd_configures;
    return ErrorCode::OK;
  }
  uint32_t GetClockFreq() const override { return 80000000U; }
  ErrorCode AddMessage(const ClassicPack& pack) override
  {
    if (!queue.Take())
    {
      return queue.full_error;
    }
    tx.push_back(pack);
    return ErrorCode::OK;
  }
  ErrorCode AddMessage(const FDPack& pack) override
  {
    if (!queue.Take())
    {
      return queue.full_error;
    }
    fd_tx.push_back(pack);
    return ErrorCode::OK;
  }
  void InjectFd(uint32_t id, const Bytes& data)
  {
    FDPack p{};
    p.id = id;
    p.type = Type::STANDARD;
    p.len = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), p.data);
    OnMessage(p, false);
  }
  void Inject(uint32_t id, const Bytes& data)
  {
    ClassicPack p{};
    p.id = id;
    p.type = Type::STANDARD;
    p.dlc = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), p.data);
    OnMessage(p, false);
  }
  FDCAN::Configuration last{};
  size_t fd_configures = 0;
  std::vector<ClassicPack> tx;
  std::vector<FDPack> fd_tx;
  TxQueueModel queue;
};

class StubGpio : public LibXR::GPIO
{
 public:
  bool Read() override { return value; }
  void Write(bool on) override
  {
    value = on;
    ++writes;
  }
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  bool value = false;
  size_t writes = 0;
};

using Gs2 = GsUsbClass<2>;

struct Fixture
{
  explicit Fixture(size_t rx_q = 32U, size_t echo_q = 32U, LibXR::Database* db = nullptr,
                   uint8_t slots = 0U, size_t tx_stage = Gs2::DEFAULT_TX_STAGE_SIZE)
      : hw(1024U, slots),
        gs(EPNumber::EP1, EPNumber::EP2, {&can0, &can1}, rx_q, echo_q, nullptr, {}, db,
           Gs2::DEFAULT_INTERFACE_STRING, tx_stage),
        dev(hw, {{&gs}})
  {
    Enumerate(dev, hw);
    HostFormat(dev, hw);
  }
  void Start(bool c0, bool c1, uint32_t flags = 0U)
  {
    if (c0)
    {
      Mode(dev, hw, 0U, Gs::CanMode::START, flags);
    }
    if (c1)
    {
      Mode(dev, hw, 1U, Gs::CanMode::START, flags);
    }
  }
  std::vector<Bytes>& Sent() { return hw.ep1_in.transfers; }
  Hw hw;
  StubCan can0, can1;
  Gs2 gs;
  FakeUsb dev;
};

void TestEnumerationAndRequests()
{
  {
    Hw hw;
    StubCan can0, can1;
    StubGpio identify, term0;
    Gs2 gs(EPNumber::EP1, EPNumber::EP2, {&can0, &can1}, 32U, 32U, &identify,
           {&term0, nullptr});
    FakeUsb dev(hw, {{&gs}}, Speed::HIGH);
    const Bytes fs = CheckDescriptorBasics(dev, hw, 32U, 1U, 4U, 12U);
    TEST_ASSERT(fs[13] == 2U && fs[14] == 0xFFU && hw.ep2_out.MaxTransferSize() == 512U &&
                hw.ep2_out.inflight && !gs.IsHostFormatOK());
    dev.Reset(Speed::HIGH);
    SetAddress(dev, hw);
    SetConfiguration(dev, hw, 1U);
    TEST_ASSERT(hw.ep1_in.MaxPacketSize() == 512U && hw.ep2_out.LastLength() == 512U);

    const Bytes cfg = VendorIn(dev, hw, Gs::BReq::DEVICE_CONFIG, 0U, 12U);
    const Bytes bt = VendorIn(dev, hw, Gs::BReq::BT_CONST, 0U, 40U);
    const uint32_t feat = U32(bt, 0);
    TEST_ASSERT(cfg[3] == 1U && U32(cfg, 4) == 2U &&
                (feat & Gs::CAN_FEAT_IDENTIFY) != 0U &&
                (feat & Gs::CAN_FEAT_TERMINATION) != 0U &&
                (feat & Gs::CAN_FEAT_FD) == 0U && U32(bt, 4) == 42000000U);

    RefusedAll(dev, hw,
               {Make(IN_VENDOR, Req(Gs::BReq::BT_CONST_EXT), 0U, 0U, 72U),
                Make(OUT_VENDOR, Req(Gs::BReq::DATA_BITTIMING), 0U, 0U, 20U)});
    RefusedData(dev, hw, Make(OUT_VENDOR, Req(Gs::BReq::MODE), 0U, 0U, 8U),
                U32s({1U, 0U}));
    RefusedData(dev, hw, Make(OUT_VENDOR, Req(Gs::BReq::BITTIMING), 0U, 0U, 20U),
                U32s({1U, 10U, 2U, 1U, 4U}));
    VendorOut(dev, hw, Gs::BReq::HOST_FORMAT, 1U, U32s({0xEFBE0000U}));
    TEST_ASSERT(!gs.IsHostFormatOK());
    HostFormat(dev, hw);
    TEST_ASSERT(gs.IsHostFormatOK());

    VendorOut(dev, hw, Gs::BReq::BITTIMING, 1U, U32s({1U, 10U, 2U, 1U, 4U}));
    TEST_ASSERT(can1.last.bitrate == 750000U && can1.last.sample_point > 0.857f);
    Mode(dev, hw, 0U, Gs::CanMode::START,
         Gs::GSCAN_MODE_LOOP_BACK | Gs::GSCAN_MODE_ONE_SHOT);
    TEST_ASSERT(can0.last.mode.loopback && can0.last.mode.one_shot);
    RefusedData(dev, hw, Make(OUT_VENDOR, Req(Gs::BReq::MODE), 0U, 0U, 8U),
                U32s({7U, 0U}));

    // 溢出/除零与 MODE 失败回滚 / Wrap/div-by-zero & MODE failure rollback
    VendorOut(dev, hw, Gs::BReq::BITTIMING, 0U, U32s({0xFFFFFFFFU, 0U, 0U, 1U, 1U}));
    VendorOut(dev, hw, Gs::BReq::BITTIMING, 0U, U32s({0xFFFFU, 0U, 0U, 1U, 0x10000U}));
    can0.configure_result = ErrorCode::FAILED;
    RefusedData(dev, hw, Make(OUT_VENDOR, Req(Gs::BReq::MODE), 0U, 0U, 8U),
                U32s({static_cast<uint32_t>(Gs::CanMode::RESET), 0U}));
    can0.configure_result = ErrorCode::OK;
    can0.Inject(0x321U, {9U});
    Drain(dev, hw.ep1_in);

    VendorOut(dev, hw, Gs::BReq::IDENTIFY, 0U, U32s({1U}));
    VendorOut(dev, hw, Gs::BReq::SET_TERMINATION, 0U, U32s({1U}));
    VendorOut(dev, hw, Gs::BReq::SET_TERMINATION, 1U, U32s({1U}));
    TEST_ASSERT(identify.value && term0.value &&
                VendorIn(dev, hw, Gs::BReq::GET_TERMINATION, 1U, 4U) == U32s({1U}));
    TEST_ASSERT(U32(VendorIn(dev, hw, Gs::BReq::GET_STATE, 0U, 12U), 0) ==
                static_cast<uint32_t>(Gs::CanState::ERROR_ACTIVE));
    can1.has_state = true;
    can1.error_state.error_passive = true;
    can1.error_state.rx_error_counter = 130U;
    TEST_ASSERT(U32(VendorIn(dev, hw, Gs::BReq::GET_STATE, 1U, 12U), 0) ==
                static_cast<uint32_t>(Gs::CanState::ERROR_PASSIVE));
    can1.error_state.bus_off = true;
    TEST_ASSERT(U32(VendorIn(dev, hw, Gs::BReq::GET_STATE, 1U, 12U), 0) ==
                static_cast<uint32_t>(Gs::CanState::BUS_OFF));
    TEST_ASSERT(VendorIn(dev, hw, Gs::BReq::TIMESTAMP, 0U, 4U).size() == 4U);
    VendorOut(dev, hw, Gs::BReq::SET_USER_ID, 0U, U32s({0xA5A5F00DU}));
    TEST_ASSERT(VendorIn(dev, hw, Gs::BReq::GET_USER_ID, 0U, 4U) == U32s({0xA5A5F00DU}));
    VendorOut(dev, hw, Gs::BReq::BERR, 1U, U32s({1U}));

    RefusedAll(dev, hw,
               {Make(0xA1U, Req(Gs::BReq::BT_CONST), 0U, 0U, 40U),
                Make(OUT_VENDOR, Req(Gs::BReq::BT_CONST), 0U, 0U, 40U),
                Make(IN_VENDOR, Req(Gs::BReq::BT_CONST), 0U, 0U, 39U),
                Make(OUT_VENDOR, Req(Gs::BReq::MODE), 2U, 0U, 8U),
                Make(OUT_VENDOR, Req(Gs::BReq::BITTIMING), 2U, 0U, 20U),
                Make(IN_VENDOR, Req(Gs::BReq::GET_STATE), 2U, 0U, 12U),
                Make(IN_VENDOR, Req(Gs::BReq::GET_TERMINATION), 2U, 0U, 4U),
                Make(OUT_VENDOR, Req(Gs::BReq::SET_USER_ID), 0U, 0U, 2U),
                Make(IN_VENDOR, 0x7FU, 0U, 0U, 4U),
                Make(0xC2U, Req(Gs::BReq::BT_CONST), 0U, 0x81U, 40U)});
  }
}

void TestHostAndMultiPacket()
{
  {
    Fixture f;
    f.Start(true, true);
    HostOut(f.dev, f.hw.ep2_out, Frame(0x1234U, 0x123U, 3U, 0U, 0U, {0x11U, 0x22U}));
    HostOut(f.dev, f.hw.ep2_out,
            Frame(0x10U, Gs::CAN_EFF_FLAG | Gs::CAN_RTR_FLAG | 0x12345678U, 12U, 1U, 0U,
                  Pattern(8, 1)));
    f.can0.Inject(0x12345678U, {0xAAU}, LibXR::CAN::Type::EXTENDED);
    f.can0.Inject(0x321U, {}, LibXR::CAN::Type::REMOTE_STANDARD);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.can0.tx[0].id == 0x123U &&
                f.can1.tx[0].type == LibXR::CAN::Type::REMOTE_EXTENDED &&
                f.can1.tx[0].dlc == 8U && U32(f.Sent()[0], 0) == 0x1234U &&
                U32(f.Sent()[2], 4) == (0x12345678U | Gs::CAN_EFF_FLAG) &&
                U32(f.Sent()[3], 4) == (0x321U | Gs::CAN_RTR_FLAG));

    const size_t sent = f.Sent().size();
    HostOut(f.dev, f.hw.ep2_out, Frame(0xFFFFFFFFU, 0x7U, 1U, 0U, 0U, {1U}));
    Mode(f.dev, f.hw, 0U, Gs::CanMode::RESET);
    for (const Bytes& bad :
         {Frame(0x1235U, 0x124U, 1U, 0U, 0U, {1U}),
          Frame(0x1236U, 0x124U, 1U, 5U, 0U, {1U}), Bytes(12U, 0U),
          Frame(0x1237U, 0x124U, 1U, 1U, Gs::CAN_FLAG_FD, {1U}), Bytes{}})
    {
      HostOut(f.dev, f.hw.ep2_out, bad);
    }
    TEST_ASSERT(f.Sent().size() == sent && f.hw.ep2_out.inflight);

    Mode(f.dev, f.hw, 0U, Gs::CanMode::START);
    SetHalt(f.dev, f.hw, 0x02U);
    ClearHalt(f.dev, f.hw, 0x02U);
    SetHalt(f.dev, f.hw, 0x81U);
    f.can0.Inject(0x600U, {1U});
    TEST_ASSERT(!f.hw.ep1_in.inflight);
    ClearHalt(f.dev, f.hw, 0x81U);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.Sent().size() == sent + 1U && U32(f.Sent()[sent], 4) == 0x600U);
  }
  {
    Hw hw;
    StubFdCan fd0;
    GsUsbClass<1> gs(EPNumber::EP1, EPNumber::EP2,
                     std::initializer_list<LibXR::FDCAN*>{&fd0});
    FakeUsb dev(hw, {{&gs}}, Speed::HIGH);
    Enumerate(dev, hw);
    const Bytes bt = VendorIn(dev, hw, Gs::BReq::BT_CONST_EXT, 0U, 72U);
    TEST_ASSERT(bt.size() == 72U && (U32(bt, 0) & Gs::CAN_FEAT_FD) != 0U);
    HostFormat(dev, hw);
    VendorOut(dev, hw, Gs::BReq::DATA_BITTIMING, 0U, U32s({1U, 6U, 2U, 1U, 1U}));
    Mode(dev, hw, 0U, Gs::CanMode::START,
         Gs::GSCAN_MODE_FD | Gs::GSCAN_MODE_HW_TIMESTAMP);
    const Bytes data = Pattern(64, 3);
    const Bytes frame =
        Frame(0x77U, 0x123U, 15U, 0U, Gs::CAN_FLAG_FD | Gs::CAN_FLAG_BRS, data);
    HostOut(dev, hw.ep2_out, frame);
    TEST_ASSERT(fd0.fd_tx.size() == 1U && hw.ep1_in.LastLength() == 80U);
    Drain(dev, hw.ep1_in);
    fd0.InjectFd(0x54U, Bytes(64U, 0xFFU));
    InDone(dev, hw.ep1_in);
    fd0.InjectFd(0x55U, Pattern(20, 9));
    InDone(dev, hw.ep1_in);
    const Bytes& rx = hw.ep1_in.transfers.back();
    TEST_ASSERT(U32(rx, 4) == 0x55U && std::all_of(rx.begin() + 32, rx.begin() + 76,
                                                   [](uint8_t b) { return b == 0U; }));
    Mode(dev, hw, 0U, Gs::CanMode::START);
    HostOut(dev, hw.ep2_out, frame);
    HostOut(dev, hw.ep2_out, Frame(0x7AU, 0x126U, 1U, 0U, 0U, {1U}));
    TEST_ASSERT(fd0.fd_tx.size() == 1U && fd0.tx.size() == 1U);
  }
}

void TestToHostAndSession()
{
  {
    Fixture f(4U, 32U);
    f.Start(true, true);
    for (unsigned i = 0; i < 7U; ++i)
    {
      f.can0.Inject(0x100U + i, {static_cast<uint8_t>(i)});
    }
    HostOut(f.dev, f.hw.ep2_out, Frame(0x20U, 0x300U, 1U, 0U, 0U, {0x22U}));
    HostOut(f.dev, f.hw.ep2_out, Frame(0x10U, 0x301U, 1U, 1U, 0U, {0x11U}));
    Drain(f.dev, f.hw.ep1_in);
    size_t overflow = 0;
    for (const Bytes& frame : f.Sent())
    {
      if ((frame[10] & Gs::CAN_FLAG_OVERFLOW) != 0U)
      {
        ++overflow;
        TEST_ASSERT(U32(frame, 0) == 0x20U && frame[9] == 0U);
      }
    }
    TEST_ASSERT(f.Sent().size() == 8U && overflow == 1U);
  }
  {
    Fixture f(2U, 32U);
    f.Start(true, false, Gs::GSCAN_MODE_BERR_REPORTING);
    for (unsigned i = 0; i < 6U; ++i)
    {
      f.can0.Inject(0x100U + i, {static_cast<uint8_t>(i)});
    }
    f.can0.Inject(LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_BUS_OFF), {},
                  LibXR::CAN::Type::ERROR);
    f.can0.has_state = true;
    f.can0.error_state.tx_error_counter = 100U;
    f.can0.Inject(
        LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_ERROR_WARNING), {},
        LibXR::CAN::Type::ERROR);
    f.can0.error_state.rx_error_counter = 130U;
    f.can0.Inject(
        LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_ERROR_PASSIVE), {},
        LibXR::CAN::Type::ERROR);
    f.can0.has_state = false;
    f.can0.Inject(
        LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_ERROR_WARNING), {},
        LibXR::CAN::Type::ERROR);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.Sent().size() == 8U &&
                U32(f.Sent()[2], 4) == (Gs::CAN_ERR_FLAG | Gs::CAN_ERR_BUSOFF | 0x200U) &&
                (U32(f.Sent()[3], 4) & Gs::CAN_ERR_CRTL) != 0U &&
                f.Sent()[3][13] == 0x08U && f.Sent()[4][13] == 0x10U &&
                f.Sent()[5][13] == 0x0CU);

    f.can0.Inject(LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_RX_OVERRUN),
                  {}, LibXR::CAN::Type::ERROR);
    TEST_ASSERT(!f.hw.ep1_in.inflight);
    f.can0.Inject(0x321U, {0xAAU});
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT((f.Sent().back()[10] & Gs::CAN_FLAG_OVERFLOW) != 0U);
    VendorOut(f.dev, f.hw, Gs::BReq::BERR, 0U, U32s({0U}));
    f.can0.Inject(LibXR::CAN::FromErrorID(LibXR::CAN::ErrorID::CAN_ERROR_ID_ACK), {},
                  LibXR::CAN::Type::ERROR);
    TEST_ASSERT(!f.hw.ep1_in.inflight);
  }
  {
    Fixture f(32U, 32U, nullptr, 1U);
    f.Start(true, true, Gs::GSCAN_MODE_BERR_REPORTING);
    f.can1.Inject(0x111U, {1U});
    HostOut(f.dev, f.hw.ep2_out, Frame(0x99U, 0x112U, 1U, 1U, 0U, {5U}));
    f.can0.Inject(0x201U, {2U});
    f.can1.Inject(0x301U, {4U});
    Mode(f.dev, f.hw, 0U, Gs::CanMode::RESET);
    TEST_ASSERT(f.hw.ep1_in.inflight && f.hw.ep1_in.stops == 0U);
    f.Sent().clear();
    Drain(f.dev, f.hw.ep1_in);
    bool saw_rx = false, saw_echo = false;
    for (const Bytes& pkt : f.Sent())
    {
      TEST_ASSERT(pkt[9] == 1U);
      if (U32(pkt, 0) == 0xFFFFFFFFU && U32(pkt, 4) == 0x301U && pkt[12] == 4U)
        saw_rx = true;
      if (U32(pkt, 0) == 0x99U && U32(pkt, 4) == 0x112U && pkt[12] == 5U) saw_echo = true;
    }
    TEST_ASSERT(saw_rx && saw_echo);
    f.can1.Inject(0x401U, {6U}), f.can1.Inject(0x402U, {7U});
    Mode(f.dev, f.hw, 1U, Gs::CanMode::START);
    f.can1.Inject(0x404U, {9U});
    f.Sent().clear(), Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.Sent().size() == 2U && U32(f.Sent()[0], 4) == 0x401U &&
                U32(f.Sent()[1], 4) == 0x404U);
    f.can1.Inject(0x403U, {8U});
    f.hw.ep1_in.stuck = true;
    Mode(f.dev, f.hw, 1U, Gs::CanMode::RESET);
    TEST_ASSERT(f.hw.ep1_in.stops == 1U && f.hw.ep1_in.inflight);
    f.hw.ep1_in.stuck = false;
    f.dev.Irq([&](bool isr) { f.hw.ep1_in.Done(isr, 0U, ErrorCode::ABORTED); });
    TEST_ASSERT(!f.hw.ep1_in.inflight);
  }
}

void TestCanTxStagingAndFrameEnd()
{
  {
    Fixture f(32U, 32U, nullptr, 0U, 10U);
    f.Start(true, true);
    f.can0.queue.capacity = 3U;
    for (uint32_t i = 0U; i < 10U; ++i)
    {
      HostOut(f.dev, f.hw.ep2_out,
              Frame(i, 0x100U + i, 1U, 0U, 0U, {static_cast<uint8_t>(i)}));
    }
    TEST_ASSERT(f.hw.ep2_out.inflight && f.can0.tx.size() == 3U &&
                f.can0.queue.refused >= 1U);
    Drain(f.dev, f.hw.ep1_in);
    for (uint32_t sent = 10U, sof = 1U; f.Sent().size() < 30U;)
    {
      f.can0.queue.Drain(3U);
      f.dev.Sof(static_cast<uint16_t>(sof++));
      Drain(f.dev, f.hw.ep1_in);
      TEST_ASSERT(f.Sent().size() <= f.can0.tx.size());
      while (sent < 30U && (sent - f.Sent().size()) < 10U)
      {
        HostOut(f.dev, f.hw.ep2_out,
                Frame(sent, 0x100U + sent, 1U, 0U, 0U, {static_cast<uint8_t>(sent)}));
        ++sent;
        Drain(f.dev, f.hw.ep1_in);
      }
    }
    for (uint32_t i = 0U; i < 30U; ++i)
    {
      TEST_ASSERT(f.can0.tx[i].id == 0x100U + i && U32(f.Sent()[i], 0) == i);
    }
  }
  {
    Fixture f(32U, 4U, nullptr, 1U, 4U);
    f.Start(true, false);
    f.can0.Inject(0x600U, {9U});
    for (uint32_t i = 0U; i < 4U; ++i)
    {
      HostOut(f.dev, f.hw.ep2_out, Frame(i, 0x610U + i, 1U, 0U, 0U, {1U}));
    }
    f.can0.queue.capacity = 0U;
    f.can0.queue.full_error = ErrorCode::BUSY;
    HostOut(f.dev, f.hw.ep2_out, Frame(0x55U, 0x620U, 1U, 0U, 0U, {2U}));
    f.can0.queue.capacity = 10U;
    f.dev.Sof(1U);
    f.dev.Sof(2U);
    TEST_ASSERT(f.can0.tx.size() == 5U);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.can0.tx.size() == 5U);
  }
  {
    Fixture f(32U, 32U, nullptr, 0U, 4U);
    f.Start(true, false);
    f.can0.queue.capacity = 0U;
    HostOut(f.dev, f.hw.ep2_out, Frame(0U, 0x400U, 1U, 0U, 0U, {0U}));
    Mode(f.dev, f.hw, 0U, Gs::CanMode::RESET);
    f.can0.queue.capacity = 10U;
    Mode(f.dev, f.hw, 0U, Gs::CanMode::START);
    f.dev.Sof(1U);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.can0.tx.empty() && f.Sent().empty());
  }
  {
    Hw hw;
    hw.ep1_in.limits.max_packet_size = 8U;
    StubFdCan fd0;
    GsUsbClass<1> gs(EPNumber::EP1, EPNumber::EP2,
                     std::initializer_list<LibXR::FDCAN*>{&fd0});
    FakeUsb dev(hw, {{&gs}});
    Enumerate(dev, hw);
    HostFormat(dev, hw);
    Mode(dev, hw, 0U, Gs::CanMode::START,
         Gs::GSCAN_MODE_FD | Gs::GSCAN_MODE_HW_TIMESTAMP);
    fd0.Inject(0x123U, {1U, 2U});
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == 24U);
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == 0U);
    InDone(dev, hw.ep1_in);
    fd0.InjectFd(0x124U, Pattern(64, 5));
    TEST_ASSERT(hw.ep1_in.inflight && hw.ep1_in.LastLength() == 80U);
    InDone(dev, hw.ep1_in);
    TEST_ASSERT(!hw.ep1_in.inflight);
  }
}

void TestBindUnbindThreadsSlots()
{
  for (int how = 0; how < 3; ++how)
  {
    Hw hw(how == 0 ? 128U : 1024U);
    if (how == 1)
    {
      hw.ep2_out.limits.max_packets = 1U;
    }
    if (how == 2)
    {
      hw.ep1_in.limits = {64U, SIZE_MAX, 79U};
    }
    StubFdCan fd0;
    GsUsbClass<1> gs(EPNumber::EP1, EPNumber::EP2,
                     std::initializer_list<LibXR::FDCAN*>{&fd0});
    FakeUsb dev(hw, {{&gs}});
    dev.Init(false);
    dev.Reset();
    Refused(dev, hw, Make(0x00U, 9U, 1U, 0U, 0U));
    TEST_ASSERT(hw.ep1_in.closes == 1U && hw.ep2_out.closes == 1U);
  }
  for (int held = 0; held < 2; ++held)
  {
    for (int how = 0; how < 4; ++how)
    {
      Fixture f(32U, held != 0 ? 2U : 32U);
      f.Start(true, true, Gs::GSCAN_MODE_BERR_REPORTING);
      for (unsigned i = 0; i < 5U; ++i)
      {
        f.can0.Inject(0x100U + i, {static_cast<uint8_t>(i)});
      }
      if (held != 0)
      {
        for (unsigned i = 0; i < 3U; ++i)
        {
          HostOut(f.dev, f.hw.ep2_out, Frame(0x40U + i, 0x40U, 1U, 1U, 0U, {1U}));
        }
        TEST_ASSERT(!f.hw.ep2_out.inflight && f.can1.tx.size() == 3U);
      }
      TriggerUnbind(f.dev, f.hw, how);
      TEST_ASSERT(f.hw.ep1_in.stops == 1U && f.hw.ep1_in.closes == 1U &&
                  f.Sent().empty() && !f.gs.IsHostFormatOK());
      RebindAfterUnbind(f.dev, f.hw, how);
      TEST_ASSERT(!f.hw.ep1_in.inflight && f.hw.ep2_out.inflight);
      HostFormat(f.dev, f.hw), f.Sent().clear(), f.can1.tx.clear();
      Mode(f.dev, f.hw, 0U, Gs::CanMode::START);
      Mode(f.dev, f.hw, 1U, Gs::CanMode::START);
      f.can0.Inject(0x503U, {3U});
      HostOut(f.dev, f.hw.ep2_out, Frame(0x99U, 0x504U, 1U, 1U, 0U, {4U}));
      Drain(f.dev, f.hw.ep1_in);
      bool saw_rx = false, saw_echo = false;
      for (const Bytes& p : f.Sent())
      {
        if (U32(p, 0) == 0xFFFFFFFFU)
        {
          TEST_ASSERT(p[9] == 0U && U32(p, 4) == 0x503U && p[12] == 3U);
          saw_rx = true;
        }
        else
        {
          TEST_ASSERT(p[9] == 1U && U32(p, 0) == 0x99U && U32(p, 4) == 0x504U &&
                      p[12] == 4U);
          saw_echo = true;
        }
      }
      TEST_ASSERT(f.Sent().size() == 2U && saw_rx && saw_echo && f.can1.tx.size() == 1U &&
                  f.hw.ep2_out.inflight);
    }
  }
  {
    Fixture f(16U, 4U);
    f.Start(true, true);
    constexpr uint32_t RX_FRAMES = 300U, HOST_FRAMES = 200U;
    std::vector<Bytes> host;
    for (uint32_t i = 0; i < HOST_FRAMES; ++i)
    {
      Bytes d(8U);
      std::memcpy(d.data(), &i, sizeof(i));
      host.push_back(Frame(i, 0x300U, 4U, static_cast<uint8_t>(i & 1U), 0U, d));
    }
    std::atomic<size_t> host_sent{0U};
    std::atomic<bool> stop{false};
    std::thread irq(
        [&]
        {
          while (!stop.load(std::memory_order_acquire))
          {
            f.dev.Irq(
                [&](bool isr)
                {
                  if (f.hw.ep1_in.inflight)
                  {
                    f.hw.ep1_in.Done(isr, f.hw.ep1_in.LastLength());
                  }
                  const size_t next = host_sent.load(std::memory_order_relaxed);
                  if (f.hw.ep2_out.inflight && next < host.size())
                  {
                    host_sent.store(next + 1U, std::memory_order_release);
                    f.hw.ep2_out.HostSends(isr, host[next]);
                  }
                });
            std::this_thread::yield();
          }
        });
    auto prod = [&](StubCan& can)
    {
      for (uint32_t seq = 0; seq < RX_FRAMES; ++seq)
      {
        Bytes d(4U);
        std::memcpy(d.data(), &seq, sizeof(seq));
        can.Inject(0x100U, d);
      }
    };
    std::thread ca(prod, std::ref(f.can0)), cb(prod, std::ref(f.can1));
    ca.join();
    cb.join();
    while (host_sent.load(std::memory_order_acquire) < host.size())
    {
      std::this_thread::yield();
    }
    stop.store(true, std::memory_order_release);
    irq.join();
    Drain(f.dev, f.hw.ep1_in);
    uint32_t next_echo = 0U, next_rx[2] = {0U, 0U}, rx_cnt[2] = {0U, 0U};
    bool gap[2] = {false, false};
    size_t flags[2] = {0U, 0U};
    for (const Bytes& fr : f.Sent())
    {
      const uint8_t ch = fr[9];
      TEST_ASSERT(ch < 2U);
      flags[ch] += (fr[10] & Gs::CAN_FLAG_OVERFLOW) != 0U ? 1U : 0U;
      if (U32(fr, 0) != 0xFFFFFFFFU)
      {
        TEST_ASSERT(U32(fr, 0) == next_echo++);
        continue;
      }
      const uint32_t seq = U32(fr, 12);
      TEST_ASSERT(seq >= next_rx[ch]);
      gap[ch] = gap[ch] || seq != next_rx[ch], next_rx[ch] = seq + 1U, ++rx_cnt[ch];
    }
    TEST_ASSERT(next_echo == HOST_FRAMES && rx_cnt[0] > 0U && rx_cnt[1] > 0U);
    for (int ch = 0; ch < 2; ++ch)
      TEST_ASSERT(!(gap[ch] || next_rx[ch] != RX_FRAMES) || flags[ch] != 0U);
    TEST_ASSERT(f.hw.ep2_out.inflight && !f.dev.masked.load());
  }
  {
    Fixture f(32U, 32U);
    f.Start(true, true);
    for (uint32_t i = 0U; i < 8U; ++i)
    {
      HostOut(f.dev, f.hw.ep2_out,
              Frame(i, 0x100U + i, 1U, 0U, 0U, {static_cast<uint8_t>(i)}));
      f.can0.Inject(0x200U + i, {static_cast<uint8_t>(i)});
    }
    Drain(f.dev, f.hw.ep1_in);
    uint32_t exp_echo = 0U, exp_rx = 0U;
    bool prev_rx = false, echo_then_rx = false, rx_then_echo = false;
    for (size_t i = 0U; i < f.Sent().size(); ++i)
    {
      const Bytes& p = f.Sent()[i];
      const bool rx = U32(p, 0) == 0xFFFFFFFFU;
      TEST_ASSERT((p[10] & Gs::CAN_FLAG_OVERFLOW) == 0U &&
                  (rx ? U32(p, 4) == 0x200U + exp_rx++
                      : (U32(p, 0) == exp_echo && U32(p, 4) == 0x100U + exp_echo++)));
      if (i > 0U)
      {
        echo_then_rx = echo_then_rx || (!prev_rx && rx);
        rx_then_echo = rx_then_echo || (prev_rx && !rx);
      }
      prev_rx = rx;
    }
    TEST_ASSERT(exp_echo == 8U && exp_rx == 8U && echo_then_rx && rx_then_echo);
  }
  for (uint8_t slots : {0U, 1U, 8U})
  {
    const size_t count = SlotsOf(slots);
    Fixture f(32U, 4U, nullptr, slots);
    f.Start(true, false);
    unsigned sent = 0;
    while (f.hw.ep2_out.inflight && sent < 32U)
    {
      HostOut(f.dev, f.hw.ep2_out,
              Frame(0x2000U + sent, 0x200U + sent, 1U, 0U, 0U, {1U}));
      ++sent;
    }
    TEST_ASSERT(!f.hw.ep2_out.inflight && sent == count + 4U + 1U);
    Drain(f.dev, f.hw.ep1_in);
    TEST_ASSERT(f.Sent().size() == sent && f.hw.ep2_out.inflight);
  }
}

void TestUserId()
{
  LibXR::Timer::thread_started_.store(1U, std::memory_order_relaxed);
  LibXR::Timer::head_.store(&LibXR::Timer::tail_sentinel_, std::memory_order_relaxed);
  class RamFlash : public LibXR::Flash
  {
   public:
    RamFlash(size_t me, size_t mw, RawData a) : Flash(me, mw, a), area_(a) {}
    ErrorCode Erase(size_t off, size_t sz) override
    {
      std::memset(static_cast<uint8_t*>(area_.addr_) + off, 0xFF, sz);
      return ErrorCode::OK;
    }
    ErrorCode Write(size_t off, ConstRawData d) override
    {
      std::memcpy(static_cast<uint8_t*>(area_.addr_) + off, d.addr_, d.size_);
      return ErrorCode::OK;
    }
    RawData area_;
  };
  std::array<uint8_t, 8192> db_mem{};
  RamFlash flash(256U, 8U, {db_mem.data(), db_mem.size()});
  LibXR::DatabaseRawSequential db(flash, 256U);
  db.Init();
  Fixture f(32U, 32U, &db);
  VendorOut(f.dev, f.hw, Gs::BReq::SET_USER_ID, 0U, U32s({0x11223344U}));
  for (unsigned i = 0; i < 100U; ++i)
  {
    LibXR::Timer::Refresh();
  }
  Hw hw;
  StubCan can0, can1;
  Gs2 gs(EPNumber::EP1, EPNumber::EP2, {&can0, &can1}, 8U, 8U, nullptr, {}, &db);
  FakeUsb dev(hw, {{&gs}});
  Enumerate(dev, hw);
  TEST_ASSERT(VendorIn(dev, hw, Gs::BReq::GET_USER_ID, 0U, 4U) == U32s({0x11223344U}));
}

}  // namespace

void test_usb_gsusb()
{
  TestEnumerationAndRequests();
  TestHostAndMultiPacket();
  TestToHostAndSession();
  TestCanTxStagingAndFrameEnd();
  TestBindUnbindThreadsSlots();
}

void test_usb_gsusb_user_id() { TestUserId(); }
