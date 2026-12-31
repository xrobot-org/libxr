/**
 * @file test_usb_fsdev.cpp
 * @brief FSDEV 后端在寄存器级假控制器上的测试 / Register-level fake controller tests
 *        for the FSDEV USB backend
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "driver_async_condition.hpp"
#include "test_assert.hpp"
#include "usb/backend/fsdev.hpp"
#include "usb/core/ep.hpp"
#include "usb/device/cdc/cdc_uart.hpp"
#include "usb/device/dev_core.hpp"
#include "usb/device/device_class.hpp"

namespace
{
using namespace LibXR::USB;
using LibXR::Callback;
using LibXR::ConstRawData;
using ErrorCode = LibXR::ErrorCode;
using EC = LibXR::ErrorCode;
using LibXR::RawData;
using Completion = Endpoint::Completion;
using Direction = Endpoint::Direction;
using Dir = Endpoint::Direction;
using EPNumber = Endpoint::EPNumber;
using EP = Endpoint::EPNumber;
using Type = Endpoint::Type;
using T = Endpoint::Type;
using Bytes = std::vector<uint8_t>;

constexpr uint32_t CTR_RX = 0x8000U, DTOG_RX = 0x4000U, STAT_RX = 0x3000U,
                   SETUP = 0x0800U, CTR_TX = 0x0080U, DTOG_TX = 0x0040U,
                   STAT_TX = 0x0030U, RX_NAK = 0x2000U, RX_VALID = 0x3000U,
                   TX_NAK = 0x0020U, TX_VALID = 0x0030U, ISO_TYPE = 0x0400U;
constexpr uint8_t REQ_IN = 0x01U, REQ_OUT = 0x02U;

struct Ctl
{
  static inline uint16_t cntr = 0, istr = 0, fnr = 0, daddr = 0;
  static inline uint32_t ep[8] = {};
  alignas(4) static inline uint8_t pma[2048] = {};
  static inline bool pull_up = false, in_reset = false, fast_ack = true,
                     late_status = true, early_out = false, blind_out = false,
                     ep0_gate = false, drd = false, nak_count = false, rx_latch = false,
                     pend = false, pended = false, hold = false, held = false,
                     rx_exposed[8] = {};
  static inline int stuck = -1;
  static inline unsigned fnr_reads = 0, connects = 0, setup_violations = 0,
                         setups_refused = 0, setups_ignored = 0, rx_overflows = 0,
                         iso_bad_stat = 0, irq_depth = 0, holds = 0, releases = 0,
                         held_accesses = 0;
  static inline std::function<void(uint8_t)> before_read, before_rx_size;
  static inline std::function<void(uint8_t, uint32_t)> before_write;

  static constexpr uint32_t KEEP = 0x0F0FU;
  static constexpr uint32_t TOGGLE = STAT_TX | STAT_RX | DTOG_TX | DTOG_RX;

  static void Reset()
  {
    cntr = istr = fnr = daddr = 0, stuck = -1;
    std::memset(ep, 0, sizeof(ep)), std::memset(pma, 0, sizeof(pma)),
        std::memset(rx_exposed, 0, sizeof(rx_exposed));
    pull_up = in_reset = drd = nak_count = pend = pended = hold = held = false;
    fnr_reads = connects = setup_violations = setups_refused = setups_ignored =
        rx_overflows = iso_bad_stat = irq_depth = holds = releases = held_accesses = 0;
    before_read = before_rx_size = nullptr, before_write = nullptr;
  }
  static void UpdateIstr()
  {
    for (uint8_t i = 0; i < 8U; ++i)
      if (ep[i] & (CTR_RX | CTR_TX))
        return void(istr = uint16_t((istr & 0x7FF0U) | 0x8000U | i));
    istr &= 0x7FF0U;
  }
  static uint32_t ReadEp(uint8_t n)
  {
    if (before_read) before_read(n);
    return in_reset ? 0U : ep[n];
  }
  static void WriteEp(uint8_t n, uint32_t v)
  {
    if (before_write) before_write(n, v);
    if (in_reset) return;
    const uint32_t old = ep[n];
    uint32_t next = ((old & (v | ~(CTR_RX | CTR_TX))) & ~KEEP) | (v & KEEP),
             tog = v & (int(n) == stuck ? TOGGLE & ~(STAT_TX | STAT_RX) : TOGGLE);
    next = ((next ^ tog) & ~SETUP) | (old & SETUP);
    setup_violations += !n && (old & (CTR_RX | SETUP)) == (CTR_RX | SETUP) &&
                        (next & STAT_TX) == TX_VALID && (old & STAT_TX) != TX_VALID;
    iso_bad_stat += (next & 0x0600U) == ISO_TYPE &&
                    (((next & STAT_TX) && (next & STAT_TX) != TX_VALID) ||
                     ((next & STAT_RX) && (next & STAT_RX) != RX_VALID));
    ep[n] = next, UpdateIstr();
  }
  static uint32_t ReadRegister(uint32_t o)
  {
    held_accesses += held;
    return o < 32U               ? ReadEp(uint8_t(o / 4U))
           : o == FSDEV_REG_CNTR ? cntr
           : o == FSDEV_REG_ISTR ? istr
           : o == FSDEV_REG_FNR  ? (++fnr_reads, fnr)
                                 : (o == FSDEV_REG_DADDR ? daddr : 0U);
  }
  static void WriteRegister(uint32_t o, uint32_t v)
  {
    held_accesses += held;
    if (o < 32U) return WriteEp(uint8_t(o / 4U), v & 0xFFFFU);
    const auto w = uint16_t(v);
    if (o == FSDEV_REG_CNTR)
    {
      if (w & 1U) istr = daddr = 0, stuck = -1, std::memset(ep, 0, sizeof(ep));
      cntr = w;
    }
    else if (o == FSDEV_REG_ISTR)
      istr &= w;
    else if (o == FSDEV_REG_DADDR)
      daddr = w;
    UpdateIstr();
  }
  static uint32_t& Bd32(uint8_t n, bool rx)
  {
    return *reinterpret_cast<uint32_t*>(pma + n * 8U + (rx ? 4U : 0U));
  }
  static uint16_t BufAddr(uint8_t n, unsigned b)
  {
    return drd ? uint16_t(Bd32(n, b == 1U))
               : *reinterpret_cast<uint16_t*>(pma + (n * 8U + (b == 1U ? 4U : 0U)) * 2U);
  }
  static uint16_t BufCount(uint8_t n, unsigned b)
  {
    return drd ? uint16_t(Bd32(n, b == 1U) >> 16U)
               : *reinterpret_cast<uint16_t*>(pma + (n * 8U + (b == 1U ? 6U : 2U)) * 2U);
  }
  static void SetReceived(uint8_t n, unsigned b, size_t len)
  {
    if (drd)
      Bd32(n, b == 1U) =
          (Bd32(n, b == 1U) & 0xFC00FFFFU) | (uint32_t(len & 0x3FFU) << 16U);
    else
    {
      auto& f = *reinterpret_cast<uint16_t*>(pma + (n * 8U + (b == 1U ? 6U : 2U)) * 2U);
      f = uint16_t((f & 0xFC00U) | (len & 0x3FFU));
    }
  }
  static size_t RoomOf(uint16_t c)
  {
    const size_t blk = (c >> 10U) & 0x1FU;
    return (c & 0x8000U) ? (blk + 1U) * 32U : blk * 2U;
  }
  static void CopyPma(bool wr, uint16_t addr, uint8_t* ptr, size_t len)
  {
    if (drd)
      return void(len && (wr ? std::memcpy(pma + addr, ptr, len)
                             : std::memcpy(ptr, pma + addr, len)));
    for (size_t i = 0; i < len; ++i)
    {
      uint8_t& c = pma[(size_t(addr) + (i & ~size_t{1})) * 2U + (i & 1U)];
      wr ? void(c = ptr[i]) : void(ptr[i] = c);
    }
  }
  static bool Answers(uint8_t n) { return (ep[n] & 0x000FU) == n; }
  static bool RxPacket(uint8_t n, const uint8_t* data, size_t len, bool setup,
                       bool force = false)
  {
    const bool blind = blind_out && !n && (ep[n] & 0x0600U) == 0x0200U,
               keep_s = blind && !setup && (ep[n] & (CTR_RX | SETUP)) == (CTR_RX | SETUP);
    if (!setup && !force && (((ep[n] & STAT_RX) != RX_VALID && !blind) || !Answers(n)))
    {
      if (nak_count && rx_exposed[n] && (ep[n] & CTR_RX) && Answers(n))
        SetReceived(n, 1U, 0x3FEU);
      return false;
    }
    if (setup && blind_out && !n && !(ep[n] & 0x0600U)) return ++setups_ignored, false;
    if (setup && ((ep[n] & CTR_RX) || !Answers(n))) return ++setups_refused, false;
    if (len > RoomOf(BufCount(n, 1U))) return ++rx_overflows, false;
    if (len) CopyPma(true, BufAddr(n, 1U), const_cast<uint8_t*>(data), len);
    SetReceived(n, 1U, len), rx_exposed[n] = false;
    ep[n] = (ep[n] & ~(STAT_RX | SETUP)) | CTR_RX | RX_NAK | (keep_s ? SETUP : 0U);
    if (setup) ep[n] = (ep[n] & ~(STAT_TX | DTOG_RX)) | SETUP | TX_NAK | DTOG_TX;
    UpdateIstr();
    return true;
  }
  static void AckIn(uint8_t n)
  {
    for (uint8_t i = 0; nak_count && i < 8U; ++i)
      if (ep[i] & CTR_RX) rx_exposed[i] = true;
    ep[n] = (ep[n] & ~STAT_TX) | CTR_TX | TX_NAK, UpdateIstr();
  }
  static Bytes ArmedIn(uint8_t n)
  {
    Bytes d(BufCount(n, 0U) & 0x3FFU);
    CopyPma(false, BufAddr(n, 0U), d.data(), d.size());
    return d;
  }
  static bool IsoIn(uint8_t n, Bytes& d, bool force = false)
  {
    if ((ep[n] & 0x0600U) != ISO_TYPE || (ep[n] & STAT_TX) != TX_VALID ||
        (!force && !Answers(n)))
      return false;
    const unsigned b = (ep[n] & DTOG_TX) != 0U;
    d.assign(BufCount(n, b) & 0x3FFU, 0U),
        CopyPma(false, BufAddr(n, b), d.data(), d.size());
    return ep[n] = (ep[n] ^ DTOG_TX) | CTR_TX, UpdateIstr(), true;
  }
  static bool IsoOut(uint8_t n, const Bytes& d, bool crc_err = false, bool force = false)
  {
    if ((ep[n] & 0x0600U) != ISO_TYPE || (ep[n] & STAT_RX) != RX_VALID ||
        (!force && !Answers(n)))
      return false;
    const unsigned b = (ep[n] & DTOG_RX) != 0U;
    TEST_ASSERT(d.size() <= RoomOf(BufCount(n, b)));
    if (!d.empty())
      CopyPma(true, BufAddr(n, b), const_cast<uint8_t*>(d.data()), d.size());
    SetReceived(n, b, d.size()), ep[n] = (ep[n] ^ DTOG_RX) | CTR_RX;
    if (crc_err) istr |= 0x2000U;
    return UpdateIstr(), true;
  }
  static void BusReset()
  {
    in_reset = false, daddr = 0, istr |= 0x0400U;
    std::memset(ep, 0, sizeof(ep)), UpdateIstr();
  }
};

class TestDevice final : public FSDevDevice
{
 public:
  using Base = FSDevDevice;
  using EPL = const std::initializer_list<EPConfig>&;
  using CfgL = const std::initializer_list<const std::initializer_list<DeviceClass*>>&;
  static MemoryMap DevCfg()
  {
    return {0U, uintptr_t(Ctl::pma), 512U, uint8_t(Ctl::drd ? 1U : 2U),
            uint8_t(Ctl::drd ? 4U : 2U)};
  }
  template <typename... Iso>
  TestDevice(EPL rx, EPL tx, CfgL cfgs, size_t pma_limit = 0, Iso... iso)
      : FSDevDevice(iso..., DevCfg(), rx, tx, DeviceDescriptor::PacketSize0::SIZE_64,
                    0x1209U, 0x0001U, 0x0100U, {&LANGUAGE}, cfgs, {nullptr, 0}, pma_limit)
  {
    if (Ctl::fast_ack) EnableEp0FastAck();
    if (Ctl::late_status) EnableEp0LateStatus();
    if (Ctl::early_out) EnableEp0EarlyOut();
    if (Ctl::ep0_gate) EnableEp0BulkGate();
    if (Ctl::rx_latch) EnableRxCountLatch();
    InitController();
  }

  std::vector<std::string> log;
  bool masked = false;
  unsigned masks = 0, cntr_writes = 0;
  std::function<void()> on_init_regs, on_before_mask, on_hold_detached;
  std::function<void(uint16_t, size_t)> on_after_pma_read;
  void ForceReset() { (void)HaltController(true); }
  void TriggerStopFailed()
  {
    NotifyStopFailed(), Request(DeviceService::LIFECYCLE_EVENT, false);
  }
  using FSDevDevice::EnableRxCountLatch;
  using FSDevDevice::EnableRxCountSweep;
  using FSDevDevice::IsInited;
  using FSDevDevice::SetSharedIrq;
  static constexpr auto LANGUAGE = DescriptorStrings::MakeLanguagePack(
      DescriptorStrings::Language::EN_US, "XRobot", "FSDEV", "0001");

 protected:
  void InitRegs() override
  {
    Base::InitRegs();
    if (on_init_regs) on_init_regs();
  }
  void Connect(bool on) override { Ctl::pull_up = on, Ctl::connects += on; }
  uint32_t ReadRegister(uint32_t o) override { return Ctl::ReadRegister(o); }
  void WriteRegister(uint32_t o, uint32_t v) override
  {
    cntr_writes += (o == FSDEV_REG_CNTR), Ctl::WriteRegister(o, v);
  }
  static uint32_t EncodeRx32(uint16_t m)
  {
    return !m ? 0x80000000UL
              : (m <= 62U ? ((uint32_t(m) + 1U) / 2U << 26U)
                          : (((uint32_t(m) + 31U) / 32U - 1U) << 26U | 0x80000000UL));
  }
  static void SetBd(uint8_t n, bool hi, uint32_t keep, uint32_t val, int sh)
  {
    uint32_t& bd = Ctl::Bd32(n, hi);
    bd = (bd & keep) | (val << sh);
  }
  void SetTxBuf(uint8_t n, uint16_t a) override
  {
    Ctl::drd ? SetBd(n, false, 0xFFFF0000U, a & 0xFFFCU, 0) : Base::SetTxBuf(n, a);
  }
  void SetTxCount(uint8_t n, uint16_t b) override
  {
    Ctl::drd ? SetBd(n, false, 0x0000FFFFU, b, 16) : Base::SetTxCount(n, b);
  }
  void SetRxBuf(uint8_t n, uint16_t a) override
  {
    Ctl::drd ? SetBd(n, true, 0xFFFF0000U, a & 0xFFFCU, 0) : Base::SetRxBuf(n, a);
  }
  void SetRxCountEncoded(uint8_t n, uint16_t m) override
  {
    if (Ctl::before_rx_size) Ctl::before_rx_size(n);
    Ctl::drd ? SetBd(n, true, 0x0000FFFFU, EncodeRx32(m), 0)
             : Base::SetRxCountEncoded(n, m);
  }
  uint16_t GetRxCount(uint8_t n) override
  {
    return Ctl::drd ? uint16_t((Ctl::Bd32(n, true) >> 16U) & 0x3FFU)
                    : Base::GetRxCount(n);
  }
  void SetIsoTxCount(uint8_t n, uint8_t b, uint16_t c) override
  {
    Ctl::drd ? SetBd(n, b == 1U, 0x0000FFFFU, c & 0x3FFU, 16)
             : Base::SetIsoTxCount(n, b, c);
  }
  void SetIsoRxSize(uint8_t n, uint8_t b, uint16_t m) override
  {
    Ctl::drd ? SetBd(n, b == 1U, 0x0000FFFFU, EncodeRx32(m), 0)
             : Base::SetIsoRxSize(n, b, m);
  }
  uint16_t GetIsoRxCount(uint8_t n, uint8_t b) override
  {
    return Ctl::drd ? uint16_t((Ctl::Bd32(n, b == 1U) >> 16U) & 0x3FFU)
                    : Base::GetIsoRxCount(n, b);
  }
  void PmaWrite(uint16_t addr, const uint8_t* src, size_t len) override
  {
    log.push_back("in" + std::to_string(len));
    if (!Ctl::drd) return Base::PmaWrite(addr, src, len);
    if (len)
      std::memcpy(Ctl::pma + addr, src, len),
          std::memset(Ctl::pma + addr + len, 0, (4U - len % 4U) % 4U);
  }
  void PmaRead(uint8_t* dst, uint16_t addr, size_t len) override
  {
    if (len == 8U && addr == Ctl::BufAddr(0, 1U)) log.push_back("setup");
    Ctl::drd ? (len ? (void)std::memcpy(dst, Ctl::pma + addr, len) : void())
             : Base::PmaRead(dst, addr, len);
    if (on_after_pma_read) on_after_pma_read(addr, len);
  }
  void MaskInterrupt() override
  {
    if (on_before_mask) on_before_mask();
    masked = true, ++masks;
  }
  void UnmaskInterrupt() override;
  bool PendInterrupt() override;
  bool HoldDetached() override
  {
    if (Ctl::hold) Ctl::held = true, ++Ctl::holds;
    if (on_hold_detached) on_hold_detached();
    return Ctl::hold;
  }
  void ReleaseDetached() override
  {
    TEST_ASSERT(Ctl::held);
    Ctl::held = false, ++Ctl::releases;
  }
};

ErrorCode SendSlot(Endpoint* ep, const Bytes& bytes)
{
  Endpoint::Slot slot;
  const ErrorCode res = ep->AcquireSlot(slot);
  if (res != EC::OK) return res;
  if (!bytes.empty()) std::memcpy(slot.data.addr_, bytes.data(), bytes.size());
  return ep->Submit(slot, bytes.size(), false, false);
}

class BulkClass final : public DeviceClass
{
 public:
  explicit BulkClass(EPNumber num = EP::EP1) : num_(num) {}
  ErrorCode Send(const Bytes& b) { return SendSlot(in, b); }
  Endpoint *in = nullptr, *out = nullptr;
  bool arm_out = false;
  Bytes response, data_seen, received;
  size_t completes = 0, aborts = 0;
  std::vector<Completion> in_done, out_done;

 protected:
  size_t GetInterfaceCount() const override { return 1U; }
  bool HasIAD() const override { return false; }
  size_t GetMaxConfigSize() const override { return sizeof(desc_); }
  ErrorCode WriteDescriptors(const EndpointPool& pool, Speed spd, uint8_t itf,
                             ConstRawData& blk) override
  {
    const uint8_t s = uint8_t(pool.PacketSizeFor(num_, {Dir::IN, T::BULK, 64U}, spd));
    const auto n = uint8_t(num_);
    const uint8_t d[sizeof(desc_)] = {
        9, 4, itf, 0, 2, 0xff, 0, 0, 0, 7, 5, uint8_t(0x80U | n),
        2, s, 0,   0, 7, 5,    n, 2, s, 0, 0};
    std::memcpy(desc_, d, sizeof(desc_));
    return blk = {desc_, sizeof(desc_)}, EC::OK;
  }
  ErrorCode BindEndpoints(EndpointPool& pool, uint8_t, bool isr) override
  {
    if (pool.Get(in, Dir::IN, num_) != EC::OK || pool.Get(out, Dir::OUT, num_) != EC::OK)
      return EC::NOT_FOUND;
    in->SetOnComplete(in_cb_), out->SetOnComplete(out_cb_);
    ErrorCode r = in->Configure({Dir::IN, T::BULK, 64U}, isr);
    if (r == EC::OK) r = out->Configure({Dir::OUT, T::BULK, 64U}, isr);
    return (r == EC::OK && arm_out) ? out->Receive(out->MaxTransferSize(), isr) : r;
  }
  void UnbindEndpoints(EndpointPool& pool, bool isr) override
  {
    for (Endpoint** ep : {&in, &out})
      if (*ep) (*ep)->Close(isr), (void)pool.Release(*ep), *ep = nullptr;
  }
  bool OwnsEndpoint(uint8_t a) const override { return (a & 0x7FU) == uint8_t(num_); }
  size_t GetControlReceiveCapacity() const override { return 256U; }
  ErrorCode OnControlRequest(bool, const SetupPacket& s, ConstRawData& d) override
  {
    return s.bRequest == REQ_IN ? (d = {response.data(), response.size()}, EC::OK)
                                : (s.bRequest == REQ_OUT ? EC::OK : EC::NOT_SUPPORT);
  }
  ErrorCode OnControlData(bool, const SetupPacket&, ConstRawData d) override
  {
    const auto* p = static_cast<const uint8_t*>(d.addr_);
    return data_seen.assign(p, p + d.size_), EC::OK;
  }
  void OnControlComplete(bool, const SetupPacket&) override { ++completes; }
  void OnControlAbort(bool, const SetupPacket&) override { ++aborts; }

 private:
  static void OnIn(bool, BulkClass* s, const Completion& c) { s->in_done.push_back(c); }
  static void OnOut(bool, BulkClass* s, const Completion& c)
  {
    s->out_done.push_back(c);
    if (c.slot.Valid())
    {
      const auto* p = static_cast<const uint8_t*>(c.slot.data.addr_);
      s->received.insert(s->received.end(), p, p + c.slot.data.size_);
      (void)s->out->ReleaseSlot(c.slot);
    }
  }
  EPNumber num_;
  uint8_t desc_[23] = {};
  Callback<const Completion&> in_cb_ = Callback<const Completion&>::Create(OnIn, this),
                              out_cb_ = Callback<const Completion&>::Create(OnOut, this);
};

struct alignas(64) Block
{
  uint8_t bytes[256];
  RawData Raw(size_t size = 256U) { return {bytes, size}; }
};

Bytes Pat(size_t count, uint8_t seed)
{
  Bytes d(count);
  for (size_t i = 0; i < count; ++i) d[i] = static_cast<uint8_t>(seed + i);
  return d;
}
SetupPacket Make(uint8_t t, uint8_t r, uint16_t v, uint16_t i, uint16_t l)
{
  return {t, r, v, i, l};
}
void Irq()
{
  ++Ctl::irq_depth;
  do Ctl::pended = false, FSDevDevice::Dispatch();
  while (Ctl::pend && Ctl::pended);
  --Ctl::irq_depth;
}
void DispatchOnce() { ++Ctl::irq_depth, FSDevDevice::Dispatch(), --Ctl::irq_depth; }
bool TestDevice::PendInterrupt()
{
  if (!Ctl::pend) return false;
  Ctl::pended = true, WakeHeldOnPend();
  if (Ctl::irq_depth == 0U && !masked) Irq();
  return true;
}
void TestDevice::UnmaskInterrupt()
{
  masked = false;
  if (Ctl::pend && Ctl::pended && Ctl::irq_depth == 0U) Irq();
}
void Ticks(int n)
{
  while (n-- > 0) LibXR::DriverAsyncCondition::OnTick(1U);
}
bool RxSetup(const SetupPacket& s)
{
  uint8_t raw[8];
  return std::memcpy(raw, &s, 8U), Ctl::RxPacket(0, raw, 8U, true);
}
void SendSetup(const SetupPacket& s) { TEST_ASSERT(RxSetup(s) && !Ctl::rx_overflows); }
Bytes TakeIn(uint8_t num)
{
  TEST_ASSERT((Ctl::ep[num] & STAT_TX) == TX_VALID);
  Bytes d = Ctl::ArmedIn(num);
  return Ctl::AckIn(num), Irq(), d;
}
void SendOut(uint8_t num, const Bytes& d)
{
  TEST_ASSERT(Ctl::RxPacket(num, d.data(), d.size(), false));
  Irq();
}
Bytes ControlIn(const SetupPacket& s)
{
  SendSetup(s), Irq();
  Bytes got;
  for (Bytes pkt; (pkt = TakeIn(0), got.insert(got.end(), pkt.begin(), pkt.end()),
                  pkt.size() == 64U);)
  {
  }
  return SendOut(0, {}), got;
}
void ControlNone(const SetupPacket& s)
{
  SendSetup(s), Irq();
  TEST_ASSERT(TakeIn(0).empty());
}
void Enumerate(bool set_addr = true)
{
  if (set_addr)
  {
    ControlNone(Make(0U, 5U, 9U, 0U, 0U));
    TEST_ASSERT(Ctl::daddr == 0x0089U);
  }
  ControlNone(Make(0U, 9U, 1U, 0U, 0U));
}
void ReEnum(bool set_addr = false) { Ctl::BusReset(), Irq(), Enumerate(set_addr); }
bool RxPkt(uint8_t n, const Bytes& b, bool setup = false, bool force = false)
{
  return Ctl::RxPacket(n, b.data(), b.size(), setup, force);
}
bool RxZero(uint8_t n, bool force = false)
{
  return Ctl::RxPacket(n, nullptr, 0U, false, force);
}
void SendIrq(const SetupPacket& s) { SendSetup(s), Irq(); }
void SetupIn(BulkClass& k, uint16_t len, uint8_t seed, uint16_t wlen = 0U)
{
  k.response = Pat(len, seed);
  SendIrq(Make(0xC1U, REQ_IN, 0U, 0U, wlen ? wlen : len));
}
Bytes CtlInReq(uint8_t req, uint16_t len)
{
  return ControlIn(Make(0xC1U, req, 0U, 0U, len));
}
void SetupOut(uint16_t len) { SendIrq(Make(0x41U, REQ_OUT, 0U, 0U, len)); }
void GetDev18()
{
  SendIrq(Make(0x80U, 6U, 0x0100U, 0U, 18U));
  TEST_ASSERT(TakeIn(0).size() == 18U);
  SendOut(0, {});
}
void ClearHooks()
{
  Ctl::before_read = Ctl::before_rx_size = nullptr, Ctl::before_write = nullptr;
}
void ReEnumCheck(BulkClass& k, uint8_t len, uint8_t seed, bool addr = false)
{
  ReEnum(addr);
  TEST_ASSERT(k.Send(Pat(len, seed)) == EC::OK && TakeIn(1) == Pat(len, seed));
}
void BusEv(uint16_t f, uint16_t fnr_val = Ctl::fnr)
{
  Ctl::fnr = fnr_val, Ctl::istr |= f, Irq();
}
void Sof() { BusEv(0x0200U, uint16_t((Ctl::fnr + 1U) & 0x07FFU)); }
void SofN(int n = 3)
{
  while (n-- > 0) Sof();
}
EC CfgOk(Endpoint* e, Dir d, Type t) { return e->Configure({d, t, 64U}, false); }
bool SendOk(BulkClass& k, uint16_t n, uint8_t s) { return k.Send(Pat(n, s)) == EC::OK; }
bool RecvOk(BulkClass& k, size_t n = 128U) { return k.out->Receive(n, false) == EC::OK; }
void WaitTick(unsigned c, bool hold_mid = false, bool chk_rel = false)
{
  Ticks(5);
  TEST_ASSERT(!Ctl::pull_up && (!hold_mid || Ctl::held) && (!chk_rel || !Ctl::releases));
  Ticks(1);
  TEST_ASSERT(Ctl::pull_up && Ctl::connects == c + 1U && !Ctl::held &&
              (!chk_rel || Ctl::releases == 1U));
}
void HookNakRx(bool& flag, const Bytes& pkt)
{
  Ctl::before_write = [&flag, pkt](uint8_t n, uint32_t v)
  {
    if (!flag && n == 1U && !(v & CTR_TX) && (Ctl::ep[1] & CTR_TX) && (flag = true))
      TEST_ASSERT(!RxPkt(1, pkt));
  };
}

struct Fixture
{
  explicit Fixture(bool arm_out = false, bool pend = false, bool hold = false)
      : clean(pend, hold),
        device({{ep0_out.Raw(64), 64}, {ep1_out.Raw(), 64}, {ep2_out.Raw(), 96}},
               {{ep0_in.Raw(64), 64}, {ep1_in.Raw(128), 64}, {ep2_in.Raw(), 40}},
               {{&klass}})
  {
    klass.arm_out = arm_out, device.Init(false), device.Start(false);
    TEST_ASSERT(Ctl::pull_up && (Ctl::cntr & 0x8000U));
    ReEnum(true);
    TEST_ASSERT((Ctl::ep[0] & 0x0600U) == 0x0200U && klass.in && klass.out);
  }
  struct Clean
  {
    Clean(bool p, bool h) { Ctl::Reset(), Ctl::pend = p, Ctl::hold = h; }
  } clean;
  Block ep0_out, ep0_in, ep1_out, ep1_in, ep2_out, ep2_in;
  BulkClass klass;
  TestDevice device;
};

void TestEnumerationAndControl()
{
  Fixture f;
  const Bytes dev = ControlIn(Make(0x80U, 6U, 0x0100U, 0U, 18U)),
              cfg = ControlIn(Make(0x80U, 6U, 0x0200U, 0U, 255U)),
              payload = Pat(150, 0x40);
  SendIrq(Make(0x41U, 0x77U, 0U, 0U, 0U));
  TEST_ASSERT(dev.size() == 18U && dev[7] == 64U && cfg.size() == 32U && cfg[22] == 64U &&
              cfg[29] == 64U && (Ctl::ep[0] & STAT_TX) == 0x0010U &&
              (Ctl::ep[0] & STAT_RX) == 0x1000U);
  f.klass.response = Pat(100, 0x30);
  TEST_ASSERT(ControlIn(Make(0xC1U, REQ_IN, 0U, 0U, 100U)) == Pat(100, 0x30));
  SetupOut(150U);
  SendOut(0, Bytes(payload.begin(), payload.begin() + 64));
  SendOut(0, Bytes(payload.begin() + 64, payload.begin() + 128));
  SendOut(0, Bytes(payload.begin() + 128, payload.end()));
  TEST_ASSERT(f.klass.data_seen == payload && TakeIn(0).empty() &&
              f.klass.completes == 2U);
  SetupIn(f.klass, 10U, 0x10);
  TEST_ASSERT(TakeIn(0) == Pat(10, 0x10));
  SendOut(0, Pat(8, 0));
  TEST_ASSERT(f.klass.completes == 2U &&
              ControlIn(Make(0xC1U, REQ_IN, 0U, 0U, 10U)) == Pat(10, 0x10) &&
              f.klass.completes == 3U);
}

void TestBulkConfigureAndClose()
{
  Fixture f;
  BulkClass& k = f.klass;
  TEST_ASSERT(k.in->MaxTransferSize() == 64U && k.out->MaxTransferSize() == 128U &&
              SendOk(k, 64, 1) && SendOk(k, 10, 2) && TakeIn(1) == Pat(64, 1) &&
              TakeIn(1) == Pat(10, 2) && k.in_done.size() == 2U &&
              k.in_done[0].actual == 64U && k.in_done[1].actual == 10U && RecvOk(k) &&
              (Ctl::ep[1] & STAT_RX) == RX_VALID);
  SendOut(1, Pat(64, 3));
  TEST_ASSERT(k.out_done.empty() && (Ctl::ep[1] & STAT_RX) == RX_VALID);
  SendOut(1, Pat(64, 3 + 64));
  TEST_ASSERT(k.out_done.size() == 1U && k.out_done[0].actual == 128U &&
              k.received == Pat(128, 3) && RecvOk(k));
  SendOut(1, Pat(20, 9));
  TEST_ASSERT(k.out_done.size() == 2U && k.out_done[1].actual == 20U &&
              (Ctl::ep[1] & 0x060FU) == 1U);
  ReEnum(true), k.in_done.clear(), k.out_done.clear(), k.received.clear();
  Endpoint *in2 = nullptr, *out2 = nullptr;
  auto ps = [&](EP ep, Dir d, Type t, uint16_t m)
  { return f.device.PacketSizeFor(ep, {d, t, m}, Speed::FULL); };
  TEST_ASSERT(f.device.Get(in2, Dir::IN, EP::EP2) == EC::OK &&
              f.device.Get(out2, Dir::OUT, EP::EP2) == EC::OK &&
              ps(EP::EP2, Dir::IN, T::INTR, 64U) == 40U &&
              ps(EP::EP2, Dir::OUT, T::INTR, 64U) == 64U &&
              ps(EP::EP2, Dir::IN, T::BULK, 64U) == 32U &&
              !ps(EP::EP2, Dir::IN, T::ISOCHRONOUS, 40U) &&
              in2->Configure({Dir::IN, T::ISOCHRONOUS, 40U}, false) == EC::NO_BUFF &&
              CfgOk(in2, Dir::IN, T::INTR) == EC::OK && in2->MaxPacketSize() == 40U &&
              CfgOk(out2, Dir::OUT, T::BULK) == EC::FAILED &&
              CfgOk(out2, Dir::OUT, T::INTR) == EC::OK);
  Ctl::ep[2] |= DTOG_TX, out2->Close(false);
  TEST_ASSERT(CfgOk(out2, Dir::OUT, T::INTR) == EC::OK && (Ctl::ep[2] & DTOG_TX));
  k.in->Close(false), k.out->Close(false);
  TEST_ASSERT(!ps(EP::EP1, Dir::IN, T::ISOCHRONOUS, 64U) &&
              CfgOk(k.in, Dir::IN, T::ISOCHRONOUS) == EC::NO_BUFF &&
              CfgOk(k.out, Dir::OUT, T::BULK) == EC::OK &&
              CfgOk(k.in, Dir::IN, T::BULK) == EC::OK && RecvOk(k, 64U) &&
              SendOk(k, 10, 0x21));
  k.in->Close(false), k.out->Close(false), SofN(4);
  const Bytes d = Pat(64, 0x22);
  TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK && (Ctl::ep[1] & STAT_RX) == RX_NAK &&
              !RxPkt(1, d));
  Irq();
  TEST_ASSERT(!(Ctl::ep[1] & (CTR_RX | CTR_TX)) && k.in_done.size() == 1U &&
              k.out_done.size() == 1U && CfgOk(k.out, Dir::OUT, T::BULK) == EC::OK &&
              CfgOk(k.in, Dir::IN, T::BULK) == EC::OK && RecvOk(k, 64U));
  SendOut(1, d);
  TEST_ASSERT(k.received == d);
}

void TestStopPaths()
{
  auto rst = [](Fixture& f)
  {
    ReEnum(true), Ctl::fnr = 0U, f.klass.in_done.clear(), f.klass.out_done.clear(),
                  f.klass.received.clear();
  };
  {
    Fixture f;
    BulkClass& k = f.klass;
    TEST_ASSERT(SendOk(k, 64, 5));
    k.in->Flush(false);
    TEST_ASSERT(k.in_done.size() == 1U && k.in_done[0].result == EC::ABORTED &&
                !k.in_done[0].actual && (Ctl::ep[1] & STAT_TX) == TX_NAK &&
                SendOk(k, 10, 2) && SendOk(k, 12, 3));
    Irq();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK);
    Ctl::AckIn(1), Irq();
    TEST_ASSERT(k.in_done.size() == 1U && (Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_VALID &&
                TakeIn(1) == Pat(10, 2) && TakeIn(1) == Pat(12, 3));
    const unsigned reads = Ctl::fnr_reads;
    Irq();
    TEST_ASSERT(Ctl::fnr_reads == reads);

    rst(f);
    TEST_ASSERT(SendOk(k, 64, 5));
    Ctl::fnr = 5U, k.in->Flush(false);
    TEST_ASSERT(SendOk(k, 10, 2));
    BusEv(0x0200U);
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK);
    Sof();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_VALID && Ctl::ArmedIn(1) == Pat(10, 2));

    rst(f);
    TEST_ASSERT(SendOk(k, 64, 5));
    k.in->Flush(false), Ctl::ep[1] = (Ctl::ep[1] & ~STAT_TX) | CTR_TX | TX_NAK,
                        BusEv(0x0200U, 7U);
    TEST_ASSERT((Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_NAK && k.in_done.size() == 1U &&
                SendOk(k, 10, 2) && TakeIn(1) == Pat(10, 2));

    rst(f);
    TEST_ASSERT(SendOk(k, 64, 1));
    Ctl::AckIn(1), k.in->Flush(false);
    TEST_ASSERT(k.in_done.size() == 1U && k.in_done[0].result == EC::OK &&
                k.in_done[0].actual == 64U && k.Send({}) == EC::OK &&
                (Ctl::ep[1] & STAT_TX) == TX_VALID && Ctl::ArmedIn(1).empty());
    Ctl::AckIn(1), k.in->Flush(false);
    TEST_ASSERT(k.in_done.size() == 2U && k.in_done[1].result == EC::OK &&
                !k.in_done[1].actual && RecvOk(k) && RxPkt(1, Pat(64, 1)));
    k.out->Flush(false);
    TEST_ASSERT(k.out_done.size() == 1U && k.out_done[0].result == EC::ABORTED &&
                k.out_done[0].actual == 64U && RecvOk(k) &&
                (Ctl::ep[1] & (CTR_RX | STAT_RX)) == RX_VALID);

    rst(f);
    TEST_ASSERT(SendOk(k, 64, 5));
    bool armed = false;
    Ctl::before_write = [&armed](uint8_t n, uint32_t v)
    {
      if (n == 1U && ((Ctl::ep[1] ^ v) & STAT_TX) == TX_NAK) armed = true;
    };
    Ctl::before_read = [&armed](uint8_t n)
    {
      if (n == 1U && armed) armed = false, Ctl::AckIn(1);
    };
    k.in->Flush(false), ClearHooks();
    TEST_ASSERT(k.in_done.size() == 1U && k.in_done[0].result == EC::OK &&
                k.in_done[0].actual == 64U &&
                (Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_NAK && SendOk(k, 10, 2) &&
                (Ctl::ep[1] & STAT_TX) == TX_VALID);
  }
  {
    // Mutation #6: OUT late packet during stop must not enter freed slot
    Fixture f;
    BulkClass& k = f.klass;
    TEST_ASSERT(RecvOk(k));
    k.out->Flush(false), std::memset(f.ep1_out.bytes, 0xEE, sizeof(f.ep1_out.bytes));
    TEST_ASSERT(k.out_done.size() == 1U && k.out_done[0].result == EC::ABORTED &&
                RecvOk(k) && RxPkt(1, Pat(64, 7), false, true));
    Irq();
    TEST_ASSERT(k.out_done.size() == 1U && f.ep1_out.bytes[0] == 0xEE &&
                f.ep1_out.bytes[128] == 0xEE &&
                (Ctl::ep[1] & (CTR_RX | STAT_RX)) == RX_VALID);
    SendOut(1, Pat(20, 9));
    TEST_ASSERT(k.out_done.size() == 2U && k.out_done[1].actual == 20U &&
                k.received == Pat(20, 9));
  }
  for (unsigned hit : {2U, 1U})
  {
    Fixture f;
    TEST_ASSERT(SendOk(f.klass, 64, 5));
    bool raced = false, retaken = false;
    unsigned reads = 0U;
    Ctl::before_write = [&](uint8_t num, uint32_t value)
    {
      if (num == 1U && !raced && (Ctl::ep[1] & STAT_TX) == TX_VALID &&
          (value & STAT_TX) == 0x0010U)
        raced = true, Ctl::AckIn(1);
    };
    Ctl::before_read = [&](uint8_t num)
    {
      if (num == 1U && raced && ++reads == hit && Ctl::Answers(1) &&
          (Ctl::ep[1] & STAT_TX) == TX_VALID)
        retaken = true, Ctl::AckIn(1);
    };
    f.klass.in->Flush(false), ClearHooks();
    TEST_ASSERT(raced && !retaken && Ctl::Answers(1) &&
                f.klass.in_done[0].result == EC::OK &&
                (Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_NAK);
  }
}

void TestClearStall()
{
  {
    Fixture f;
    BulkClass& k = f.klass;
    TEST_ASSERT(RecvOk(k, 64U));
    Ctl::ep[1] |= DTOG_RX | DTOG_TX;
    TEST_ASSERT(k.out->ClearStall(false) == EC::OK &&
                (Ctl::ep[1] & STAT_RX) == RX_VALID && !(Ctl::ep[1] & DTOG_RX) &&
                (Ctl::ep[1] & DTOG_TX) && Ctl::Answers(1));
    SendOut(1, Pat(64, 0x11));
    TEST_ASSERT(k.received == Pat(64, 0x11) && RecvOk(k, 64U));
    SendOut(1, Pat(10, 0x21)), Ctl::ep[1] |= DTOG_RX;
    TEST_ASSERT(k.out_done.size() == 2U && k.out_done[1].actual == 10U &&
                k.out->ClearStall(false) == EC::OK &&
                (Ctl::ep[1] & (STAT_RX | DTOG_RX)) == RX_NAK && Ctl::Answers(1) &&
                SendOk(k, 40, 0x31));
    Ctl::ep[1] |= DTOG_TX | DTOG_RX;
    TEST_ASSERT(k.in->ClearStall(false) == EC::OK && (Ctl::ep[1] & STAT_TX) == TX_VALID &&
                !(Ctl::ep[1] & DTOG_TX) && (Ctl::ep[1] & DTOG_RX) &&
                TakeIn(1) == Pat(40, 0x31) && SendOk(k, 5, 0x41) &&
                TakeIn(1) == Pat(5, 0x41) && k.out->Stall(false) == EC::OK &&
                (Ctl::ep[1] & STAT_RX) == 0x1000U);
    Ctl::ep[1] |= DTOG_RX;
    TEST_ASSERT(k.out->ClearStall(false) == EC::OK &&
                (Ctl::ep[1] & (STAT_RX | DTOG_RX)) == RX_NAK &&
                k.in->Stall(false) == EC::OK && SendOk(k, 20, 0x51) &&
                (Ctl::ep[1] & STAT_TX) == 0x0010U);
    Ctl::ep[1] |= DTOG_TX;
    TEST_ASSERT(k.in->ClearStall(false) == EC::OK &&
                (Ctl::ep[1] & (STAT_TX | DTOG_TX)) == TX_VALID &&
                TakeIn(1) == Pat(20, 0x51));
  }
  {
    Fixture f;
    BulkClass& k = f.klass;
    TEST_ASSERT(RecvOk(k, 64U));
    Ctl::ep[1] |= DTOG_RX;
    const Bytes data = Pat(64, 0x61);
    bool fired = false, taken_in = false, clearing = true;
    unsigned reads = 0U;
    Ctl::before_write = [&](uint8_t num, uint32_t value)
    {
      if (num == 1U && !fired && (value & DTOG_RX))
      {
        fired = true;
        TEST_ASSERT(RxPkt(1, data, false, true));
        Ctl::ep[1] ^= DTOG_RX;
      }
    };
    Ctl::before_read = [&](uint8_t num)
    {
      if (num == 1U && clearing && ++reads >= 2U && Ctl::Answers(1) &&
          (Ctl::ep[1] & STAT_RX) == RX_VALID)
        taken_in = true;
    };
    TEST_ASSERT(k.out->ClearStall(false) == EC::OK);
    clearing = false, ClearHooks(), Irq();
    TEST_ASSERT(fired && !taken_in && !(Ctl::ep[1] & DTOG_RX) && Ctl::Answers(1) &&
                k.out_done.size() == 1U && k.received == data && RecvOk(k, 64U));
    SendOut(1, Pat(8, 0x71));
    TEST_ASSERT(k.out_done.size() == 2U && k.out_done[1].actual == 8U);
  }
}

void FailStop(Fixture& f)
{
  TEST_ASSERT(f.klass.Send(Pat(64, 1)) == EC::OK);
  Ctl::stuck = 1;
  f.klass.in->Flush(false);
  Irq();
}

void TestLifecycleAndDetach()
{
  {
    Fixture f;
    SetupIn(f.klass, 100U, 0x30);
    bool wrote = false, sent = false, taken = false;
    Ctl::before_write = [&](uint8_t n, uint32_t) { wrote = wrote || !n; };
    Ctl::before_read = [&](uint8_t n)
    {
      if (!n && wrote && !sent)
        sent = true, taken = RxSetup(Make(0x80U, 6U, 0x0100U, 0U, 18U));
    };
    f.device.Deinit(false), ClearHooks();
    TEST_ASSERT(sent && taken);
  }
  {
    Fixture f;
    BulkClass& k = f.klass;
    auto rst = [&]
    { ReEnum(true), k.in_done.clear(), k.out_done.clear(), k.received.clear(); };
    TEST_ASSERT(SendOk(k, 64, 5));
    k.in->Flush(false);
    TEST_ASSERT(SendOk(k, 10, 2));
    BusEv(0x0800U), BusEv(0x1000U);
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_VALID && Ctl::ArmedIn(1) == Pat(10, 2));
    BusEv(0x0800U), k.in->Flush(false);
    TEST_ASSERT(k.in_done.size() == 2U && SendOk(k, 12, 3));
    BusEv(0x1000U);
    TEST_ASSERT(Ctl::ArmedIn(1) == Pat(12, 3));
    k.in->Flush(false);
    TEST_ASSERT(SendOk(k, 14, 4));
    Irq();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK);
    ReEnumCheck(k, 30, 4), rst();
    TEST_ASSERT(SendOk(k, 64, 1));
    k.in->Flush(false), Sof(), Ctl::ep[1] = (Ctl::ep[1] & ~STAT_TX) | CTR_TX | TX_NAK;
    TEST_ASSERT(SendOk(k, 10, 2) && (Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_VALID &&
                TakeIn(1) == Pat(10, 2));
    Ctl::AckIn(1), Irq();
    TEST_ASSERT((Ctl::ep[1] & (CTR_TX | STAT_TX)) == TX_NAK && RecvOk(k));
    k.out->Flush(false), Sof(),
        std::memset(f.ep1_out.bytes, 0xEE, sizeof(f.ep1_out.bytes));
    TEST_ASSERT(RxPkt(1, Pat(64, 9), false, true));
    Irq();
    TEST_ASSERT((Ctl::ep[1] & (CTR_RX | STAT_RX)) == RX_NAK && k.out_done.size() == 1U &&
                f.ep1_out.bytes[0] == 0xEE && f.ep1_out.bytes[128] == 0xEE);
    rst();
    TEST_ASSERT(SendOk(k, 64, 1));
    Ctl::stuck = 1, k.in->Flush(false), Ctl::stuck = -1;
    const unsigned c = Ctl::connects;
    TEST_ASSERT(SendOk(k, 10, 2));
    Ctl::fnr = 3U, Ctl::before_write = [](uint8_t n, uint32_t)
    {
      if (n == 1U) Ctl::fnr = 4U;
    };
    Irq(), ClearHooks();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK && Ctl::connects == c);
    Irq();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_NAK);
    Sof();
    TEST_ASSERT((Ctl::ep[1] & STAT_TX) == TX_VALID && Ctl::ArmedIn(1) == Pat(10, 2));
    rst(), Ctl::in_reset = true;
    TEST_ASSERT(SendOk(k, 10, 1) && RecvOk(k));
    Irq();
    TEST_ASSERT(k.in_done.empty() && k.out_done.empty());
    k.out->Flush(false);
    TEST_ASSERT(k.out_done.size() == 1U && k.out_done[0].result == EC::ABORTED);
    ReEnumCheck(k, 30, 4);
    TEST_ASSERT(k.in_done.size() == 2U && k.in_done[0].result == EC::ABORTED);
  }
  {
    Fixture f(false, true);
    const unsigned c = Ctl::connects;
    const auto t0 = std::chrono::steady_clock::now();
    FailStop(f);
    TEST_ASSERT(std::chrono::steady_clock::now() - t0 < std::chrono::microseconds(1000) &&
                Ctl::connects == c && !Ctl::pull_up && !(Ctl::cntr & 0x8000U));
    WaitTick(c);
    TEST_ASSERT(Ctl::cntr & 0x8000U);
    ReEnumCheck(f.klass, 30, 4);
  }
  {
    Fixture f(false, true);
    BulkClass& k = f.klass;
    TEST_ASSERT(k.Send(Pat(64, 5)) == EC::OK);
    k.in->Flush(false);
    TEST_ASSERT(k.Send(Pat(10, 2)) == EC::OK && k.out->Receive(128U, false) == EC::OK);
    f.device.Stop(false);
    TEST_ASSERT(!k.in && k.in_done.size() == 2U && k.out_done.size() == 1U &&
                Ctl::pull_up && (Ctl::cntr & 0x8200U) == 0x8200U);
    Irq();
    TEST_ASSERT(Ctl::pull_up);
    Sof();
    TEST_ASSERT(!Ctl::pull_up && !(Ctl::cntr & 0x8200U));
    const unsigned reads = Ctl::fnr_reads;
    Irq();
    TEST_ASSERT(Ctl::fnr_reads == reads);
    f.device.Start(false), WaitTick(Ctl::connects);
    TEST_ASSERT((Ctl::cntr & 0x8200U) == 0x8200U);
    ReEnumCheck(k, 30, 4);
  }
  {
    Fixture f(false, true, true);
    const unsigned c = Ctl::connects;
    FailStop(f);
    const unsigned acc = Ctl::held_accesses;
    TEST_ASSERT(Ctl::held && Ctl::holds == 1U && !Ctl::pull_up);
    Irq();
    TEST_ASSERT(f.device.masked);
    f.device.Deinit(false), f.device.Init(false), f.device.Stop(false),
        f.device.ForceReset();
    TEST_ASSERT(Ctl::held && Ctl::holds == 1U && Ctl::held_accesses == acc);
    f.device.Start(false), WaitTick(c, true, true);
    TEST_ASSERT(!f.device.masked && Ctl::held_accesses == acc);
    ReEnumCheck(f.klass, 30, 4);
  }
  for (bool hold : {false, true})
  {
    Fixture f(false, true, hold);
    const unsigned c = Ctl::connects;
    FailStop(f), f.device.Stop(false), Ticks(hold ? 6 : 10);
    TEST_ASSERT(Ctl::connects == c && !Ctl::pull_up && Ctl::held == hold);
    if (hold) Ticks(10);
    f.device.Start(false);
    TEST_ASSERT(Ctl::pull_up && !Ctl::held && Ctl::connects == c + 1U);
  }
}

void TestSharedIrqDetachHeld()
{
  {
    Fixture f(false, true, true);
    f.device.SetSharedIrq(true);
    const unsigned c = Ctl::connects;
    FailStop(f);
    const unsigned m = f.device.masks;
    TEST_ASSERT(Ctl::held && !Ctl::pull_up && !f.device.masked);
    Irq();
    TEST_ASSERT(!f.device.masked && f.device.masks == m);
    f.device.Start(false), WaitTick(c, true, true);
    TEST_ASSERT(f.device.masks == m);
    ReEnumCheck(f.klass, 30, 4);
  }
  for (const bool shared : {false, true})
  {
    Fixture f(false, true, true);
    TestDevice& d = f.device;
    d.SetSharedIrq(shared);
    const unsigned c = Ctl::connects;
    d.Stop(false);
    const unsigned acc = Ctl::held_accesses, m = d.masks;
    TEST_ASSERT(Ctl::held && !Ctl::pull_up && d.masked == !shared && !d.IsInited() &&
                d.masks == m);
    if (!shared)
    {
      d.Init(false), Ticks(6);
      TEST_ASSERT(d.IsInited() && Ctl::held && Ctl::held_accesses == acc &&
                  Ctl::holds == 1U);
      d.masked = false, DispatchOnce();
      TEST_ASSERT(d.masked && Ctl::held_accesses == acc);
      d.Start(false);
    }
    else
    {
      DispatchOnce(), d.Init(false);
      TEST_ASSERT(d.IsInited() && Ctl::held && !d.masked && d.masks == m &&
                  Ctl::held_accesses == acc);
      Ticks(6), d.Start(false);
      ReEnumCheck(f.klass, 12, 0x44);
    }
    TEST_ASSERT(!Ctl::held && Ctl::pull_up && !d.masked && Ctl::connects == c + 1U &&
                d.IsInited());
  }
  {
    Fixture f(false, true, true);
    const unsigned c = Ctl::connects;
    bool ticked = false;
    FailStop(f), Ticks(5);
    f.device.on_before_mask = [&]
    {
      if (!ticked && (ticked = true)) Ticks(1);
    };
    DispatchOnce(), f.device.on_before_mask = nullptr;
    TEST_ASSERT(ticked && !Ctl::held && Ctl::pull_up && !f.device.masked &&
                Ctl::connects == c + 1U);
    ReEnum(true), Ctl::releases = 0U, Ctl::stuck = -1;
    f.device.on_hold_detached = [&]
    {
      if (ticked && !(ticked = false)) Ticks(6);
    };
    const unsigned c2 = Ctl::connects;
    FailStop(f), f.device.on_hold_detached = nullptr;
    TEST_ASSERT(!ticked && Ctl::held && !Ctl::releases && Ctl::connects == c2);
    WaitTick(c2, true, true);
  }
  for (const bool shared : {false, true})
  {
    Fixture f(false, true, false);
    f.device.SetSharedIrq(shared);
    const unsigned cntr_w = f.device.cntr_writes;
    f.device.Start(false);
    TEST_ASSERT(f.device.cntr_writes == cntr_w);
    f.device.Stop(false);
    TEST_ASSERT(!Ctl::held && !Ctl::pull_up && !f.device.masked);
    Ticks(6), f.device.Start(false);
    TEST_ASSERT(!Ctl::held && Ctl::pull_up && !f.device.masked);
    ReEnumCheck(f.klass, 12, 0x22);
  }
  {
    Ctl::late_status = true;
    Fixture f(false, true, true);
    Ctl::late_status = false, SetupIn(f.klass, 8U, 0x71), Ctl::AckIn(0);
    ++Ctl::irq_depth, f.device.Stop(true), --Ctl::irq_depth;
    const unsigned acc = Ctl::held_accesses;
    Irq();
    TEST_ASSERT(Ctl::held && !Ctl::pull_up && Ctl::held_accesses == acc);
  }
  {
    Ctl::rx_latch = true;
    Fixture f(false, false, true);
    Ctl::rx_latch = false, f.device.EnableRxCountSweep(), f.device.SetSharedIrq(true);
    bool ran = false;
    f.device.on_hold_detached = [&]
    {
      if (!ran && (ran = true)) DispatchOnce();
    };
    const unsigned acc = Ctl::held_accesses;
    f.device.Stop(false), f.device.on_hold_detached = nullptr;
    TEST_ASSERT(ran && Ctl::held && Ctl::held_accesses == acc);
  }
  for (uint8_t tc = 0; tc < 4U; ++tc)
  {
    const bool with_pend = (tc & 1U) != 0U, hold = (tc & 2U) == 0U;
    Fixture f(false, with_pend, hold);
    bool checked = false, masked_on_enter = false;
    f.device.on_hold_detached = [&]
    {
      if (!checked)
      {
        checked = true, masked_on_enter = f.device.masked;
        if (hold)
        {
          f.device.masked = false, DispatchOnce();
          TEST_ASSERT(f.device.masked);
          f.device.Init(true);
        }
      }
    };
    const unsigned acc = Ctl::held_accesses;
    f.device.Stop(false), f.device.on_hold_detached = nullptr;
    TEST_ASSERT(checked && masked_on_enter && Ctl::held == hold &&
                f.device.masked == hold &&
                (!hold || (Ctl::held_accesses == acc && f.device.IsInited())));
    if (!hold) break;
  }
}

void ReadUpToStatus(BulkClass& k, uint8_t seed)
{
  SetupIn(k, 10U, seed);
  TEST_ASSERT(TakeIn(0) == Pat(10, seed) && (Ctl::ep[0] & STAT_RX) == RX_VALID);
}
void ReadUpToStatus(Fixture& f, uint8_t seed) { ReadUpToStatus(f.klass, seed); }

void TestSetupAndLateStatus()
{
  {
    Fixture f;
    BulkClass& k = f.klass;
    SetupIn(k, 100U, 0x50);
    TEST_ASSERT(Ctl::ArmedIn(0) == Pat(64, 0x50));
    f.device.log.clear(), Ctl::AckIn(0), SendIrq(Make(0x80U, 6U, 0x0100U, 0U, 18U));
    TEST_ASSERT(!Ctl::setup_violations && f.device.log.size() == 2U &&
                f.device.log[0] == "setup" && f.device.log[1] == "in18" &&
                k.aborts == 1U && !k.completes && TakeIn(0).size() == 18U);
    SendOut(0, {}), ReEnum(true), k.aborts = 0U;
    bool inj = false;
    Ctl::before_write = [&inj](uint8_t n, uint32_t v)
    {
      if (!n && !inj && ((Ctl::ep[0] ^ v) & STAT_TX) == TX_VALID)
        inj = true, SendSetup(Make(0x80U, 6U, 0x0100U, 0U, 18U));
    };
    SetupIn(k, 20U, 0x60), ClearHooks();
    TEST_ASSERT(inj && (Ctl::ep[0] & STAT_TX) == TX_NAK);
    Irq();
    TEST_ASSERT(TakeIn(0).size() == 18U);
    SendOut(0, {});
    TEST_ASSERT(!k.completes && k.aborts == 1U);
  }
  for (const bool late : {true, false})
  {
    Ctl::late_status = late;
    Fixture f;
    SetupIn(f.klass, 20U, 0x70);
    TEST_ASSERT((Ctl::ep[0] & STAT_RX) == (late ? RX_NAK : RX_VALID));
    SendSetup(Make(0x80U, 6U, 0x0100U, 0U, 18U)), f.device.Deinit(false);
    TEST_ASSERT((Ctl::ep[0] & (CTR_RX | SETUP)) == (CTR_RX | SETUP));
    f.device.Init(false), Irq();
    TEST_ASSERT((Ctl::ep[0] & DTOG_TX) && TakeIn(0).size() == 18U);
    SendOut(0, {});
  }
  Ctl::late_status = true;
  {
    Fixture f;
    BulkClass& k = f.klass;
    auto rst = [&] { ReEnum(true), k.completes = k.aborts = 0U; };
    bool rx_valid = false;
    Ctl::before_write = [&rx_valid](uint8_t n, uint32_t v)
    {
      if (!n && (Ctl::ep[0] & STAT_RX) != RX_VALID &&
          ((Ctl::ep[0] ^ v) & STAT_RX) == RX_VALID)
        rx_valid = true;
    };
    SetupIn(k, 100U, 0x20);
    TEST_ASSERT((Ctl::ep[0] & STAT_RX) == RX_NAK && !rx_valid && !RxZero(0) &&
                TakeIn(0) == Pat(64, 0x20) && (Ctl::ep[0] & STAT_RX) == RX_NAK &&
                !rx_valid);
    Ctl::AckIn(0);
    TEST_ASSERT(!RxZero(0));
    unsigned retries = 0;
    bool taken = false;
    Ctl::before_read = [&](uint8_t n)
    {
      if (!n && f.device.masked) ++retries, taken = RxZero(0) || taken;
    };
    Irq(), ClearHooks();
    TEST_ASSERT(retries && !taken && rx_valid && (Ctl::ep[0] & STAT_RX) == RX_VALID &&
                !k.completes);
    SendOut(0, {});
    TEST_ASSERT(k.completes == 1U && CtlInReq(REQ_IN, 100U) == Pat(100, 0x20) &&
                !Ctl::setups_refused);
    rx_valid = false, SetupIn(k, 64U, 0x30, 100U);
    TEST_ASSERT(TakeIn(0) == Pat(64, 0x30) && (Ctl::ep[0] & STAT_RX) == RX_NAK &&
                !rx_valid && TakeIn(0).empty() && (Ctl::ep[0] & STAT_RX) == RX_VALID);
    SendOut(0, {});
    TEST_ASSERT(k.completes == 3U);

    rst();
    SetupIn(k, 100U, 0x40), GetDev18();
    TEST_ASSERT(k.aborts == 1U && !k.completes && !Ctl::setup_violations);
    ReEnum(true);
    SetupIn(k, 100U, 0x48), SendIrq(Make(0x41U, 0x77U, 0U, 0U, 0U));
    TEST_ASSERT((Ctl::ep[0] & STAT_TX) == 0x0010U && (Ctl::ep[0] & STAT_RX) == 0x1000U &&
                k.aborts == 2U);
    ReEnum(true);
    SetupIn(k, 10U, 0x80), ReEnum(true);
    TEST_ASSERT(CtlInReq(REQ_IN, 10U) == Pat(10, 0x80) && k.aborts == 3U);

    rst();
    SetupIn(k, 10U, 0x58);
    for (int i = 0; i < 3; ++i, Irq()) TEST_ASSERT(!RxZero(0));
    GetDev18(), k.response = Pat(10, 0x59);
    TEST_ASSERT(CtlInReq(REQ_IN, 10U) == Pat(10, 0x59) && k.completes == 1U &&
                k.aborts == 1U);

    rst();
    SetupIn(k, 10U, 0x50);
    bool inj = false;
    Ctl::before_write = [&inj](uint8_t n, uint32_t v)
    {
      if (!n && !inj && (Ctl::ep[0] & STAT_RX) != RX_VALID &&
          ((Ctl::ep[0] ^ v) & STAT_RX) == RX_VALID)
        inj = true, SendSetup(Make(0x80U, 6U, 0x0100U, 0U, 18U));
    };
    TEST_ASSERT(TakeIn(0) == Pat(10, 0x50));
    ClearHooks();
    TEST_ASSERT(inj && (Ctl::ep[0] & STAT_RX) == RX_NAK);
    Irq();
    TEST_ASSERT(TakeIn(0).size() == 18U);
    SendOut(0, {});
    TEST_ASSERT(k.aborts == 1U);

    rst();
    SetupIn(k, 10U, 0x60), Ctl::AckIn(0), Ctl::stuck = 0, Irq();
    TEST_ASSERT((Ctl::ep[0] & STAT_RX) == RX_NAK && !RxZero(0));
    Ctl::stuck = -1, Irq(), SendOut(0, {});
    TEST_ASSERT(k.completes == 1U && CtlInReq(REQ_IN, 10U) == Pat(10, 0x60));

    rst();
    SetupIn(k, 10U, 0x70), Ctl::AckIn(0);
    bool in_pass = false;
    Ctl::before_read = [&](uint8_t n)
    {
      if (!n) in_pass ? (Ctl::in_reset = true) : (in_pass = f.device.masked);
    };
    Irq(), ClearHooks();
    TEST_ASSERT(Ctl::in_reset);
    ReEnum(true);
    TEST_ASSERT(CtlInReq(REQ_IN, 10U) == Pat(10, 0x70));
  }
}

void TestStatusWindowAll()
{
  auto arm = [&](Fixture& f, uint8_t ds, uint8_t cs)
  {
    TEST_ASSERT(SendOk(f.klass, 40, ds));
    ReadUpToStatus(f, cs);
  };
  for (const bool fast : {true, false})
  {
    Ctl::fast_ack = fast;
    Fixture f(true);
    BulkClass& k = f.klass;
    const Bytes out_data = Pat(40, 0x31);
    arm(f, 0x11, 0x21);
    const unsigned m = f.device.masks;
    Ctl::AckIn(1);
    TEST_ASSERT(RxPkt(1, out_data));
    Irq();
    TEST_ASSERT(f.device.masks == m && !(Ctl::ep[1] & (CTR_RX | CTR_TX)) &&
                k.in_done.empty() && k.received.empty());
    Sof();
    TEST_ASSERT(f.device.masks == m && !(Ctl::istr & 0x0200U));
    SendOut(0, {});
    TEST_ASSERT(f.device.masks > m && k.completes == 1U &&
                k.in_done[0].result == EC::OK && k.received == out_data &&
                SendOk(k, 40, 0x12) && TakeIn(1) == Pat(40, 0x12) &&
                k.in_done.size() == 2U);
  }
  struct EpCbCtx
  {
    Endpoint* target = nullptr;
    bool flag = false;
  };
  {
    Ctl::rx_latch = true;
    Fixture fl(true);
    Ctl::nak_count = true;
    BulkClass& fk = fl.klass;
    const Bytes latched = Pat(32, 0x77);
    TEST_ASSERT(SendOk(fk, 16, 0x33));
    ReadUpToStatus(fl, 0x29);
    TEST_ASSERT(RxPkt(1, latched));
    Ctl::AckIn(1);
    bool nacked = false;
    HookNakRx(nacked, Bytes(16, 0xEE));
    Irq(), ClearHooks();
    TEST_ASSERT(nacked && fk.out_done.empty() &&
                (Ctl::BufCount(1U, 1U) & 0x3FFU) == 0x3FEU);
    SendOut(0, {});
    TEST_ASSERT(fk.out_done.size() == 1U && fk.out_done[0].actual == 32U &&
                fk.received == latched);
    Ctl::nak_count = false, ReEnum(true), fk.out_done.clear(), fk.received.clear(),
    fk.out->Flush(false), ReadUpToStatus(fl, 0x2A);
    TEST_ASSERT(RxPkt(1, Pat(48, 0xAA), false, true));
    Irq(), SendOut(0, {});
    const Bytes next = Pat(12, 0x55);
    TEST_ASSERT(RecvOk(fk, 64U) && RxPkt(1, next));
    Irq();
    TEST_ASSERT(fk.out_done.size() == 2U && fk.out_done.back().result == EC::OK &&
                fk.out_done.back().actual == 12U && fk.received == next);
    ReEnum(true), fk.out_done.clear(), fk.received.clear();
    EpCbCtx ctx{fk.out, false};
    fk.in->SetOnComplete(Callback<const Completion&>::Create(
        [](bool isr, EpCbCtx* c, const Completion& comp)
        {
          if (comp.result == EC::OK && !c->flag)
            c->target->Flush(isr), c->flag = (c->target->Receive(64U, isr) == EC::OK);
        },
        &ctx));
    TEST_ASSERT(SendOk(fk, 20, 0x11));
    ReadUpToStatus(fl, 0x2B);
    TEST_ASSERT(RxPkt(1, Pat(40, 0xCC)));
    Ctl::AckIn(1), Irq();
    TEST_ASSERT(fk.out_done.empty());
    SendOut(0, {});
    TEST_ASSERT(ctx.flag && fk.out_done.size() == 1U &&
                fk.out_done[0].result == EC::ABORTED && fk.out_done[0].actual == 40U &&
                fk.received.empty());
    const Bytes fresh = Pat(16, 0x33);
    TEST_ASSERT(RxPkt(1, fresh));
    Irq();
    TEST_ASSERT(fk.out_done.size() == 2U && fk.received == fresh);
    Ctl::rx_latch = false;
  }
  {
    std::vector<Completion> ep2_done;
    Fixture f;
    Endpoint* ep2 = nullptr;
    TEST_ASSERT(f.device.Get(ep2, Dir::IN, EP::EP2) == EC::OK &&
                CfgOk(ep2, Dir::IN, T::BULK) == EC::OK);
    EpCbCtx fctx{ep2, false};
    ep2->SetOnComplete(Callback<const Completion&>::Create(
        [](bool, std::vector<Completion>* out, const Completion& c)
        { out->push_back(c); }, &ep2_done));
    f.klass.in->SetOnComplete(Callback<const Completion&>::Create(
        [](bool isr, EpCbCtx* c, const Completion& comp)
        {
          if (comp.result == EC::OK && !c->flag) c->flag = true, c->target->Flush(isr);
        },
        &fctx));
    for (const auto& tc :
         {std::tuple<size_t, EC, size_t, uint8_t>{20U, EC::OK, 20U, 0x2C},
          {64U, EC::ABORTED, 32U, 0x2D}})
    {
      const auto [len, res, act, s] = tc;
      fctx.flag = false, ep2_done.clear();
      TEST_ASSERT(SendOk(f.klass, 16, s) && SendSlot(ep2, Pat(len, s)) == EC::OK);
      ReadUpToStatus(f, s), Ctl::AckIn(1), Ctl::AckIn(2), Irq();
      TEST_ASSERT(ep2_done.empty());
      SendOut(0, {});
      TEST_ASSERT(fctx.flag && ep2_done.size() == 1U && ep2_done[0].result == res &&
                  ep2_done[0].actual == act);
    }
    TEST_ASSERT(SendSlot(ep2, Pat(12, 0x55)) == EC::OK && TakeIn(2) == Pat(12, 0x55));
    ep2->Close(false), (void)f.device.Release(ep2);
  }
  Ctl::fast_ack = true;
  {
    Fixture f;
    BulkClass& k = f.klass;
    auto rst = [&](uint8_t ds = 0U, uint8_t cs = 0U)
    {
      ReEnum(true), k.in_done.clear(), k.out_done.clear(), k.data_seen.clear(),
          k.completes = k.aborts = 0U;
      if (ds || cs) arm(f, ds, cs);
    };
    arm(f, 0x13, 0x22), Ctl::AckIn(1);
    bool sent = false;
    Ctl::before_read = [&sent](uint8_t n)
    {
      if (n == 1U && !sent && (sent = true)) TEST_ASSERT(RxZero(0));
    };
    Irq(), ClearHooks();
    TEST_ASSERT(sent && !(Ctl::ep[0] & CTR_RX) && k.completes == 1U &&
                k.in_done.size() == 1U);
    rst(0x14, 0x23), Ctl::AckIn(1), Irq(), GetDev18();
    TEST_ASSERT(k.in_done.size() == 1U && k.aborts == 1U);
    rst(0x16, 0x25), Ctl::AckIn(1), Irq(), ReEnum(true);
    TEST_ASSERT(k.in_done.size() == 1U && k.in_done[0].result == EC::ABORTED &&
                CtlInReq(REQ_IN, 10U) == Pat(10, 0x25) && SendOk(k, 40, 0x17) &&
                TakeIn(1) == Pat(40, 0x17));
    rst(0x15, 0x24);
    const unsigned m = f.device.masks;
    Ctl::AckIn(1), Irq(), SofN();
    TEST_ASSERT(f.device.masks == m && k.in_done.empty());
    Sof();
    TEST_ASSERT(f.device.masks > m && k.in_done.size() == 1U);
    SendOut(0, {});
    TEST_ASSERT(k.completes == 1U);
    ReadUpToStatus(f, 0x26), SofN(), SendOut(0, {}), arm(f, 0x18, 0x27);
    const unsigned m2 = f.device.masks;
    Ctl::AckIn(1), Irq(), Sof();
    TEST_ASSERT(f.device.masks == m2 && k.in_done.size() == 1U);
    SendOut(0, {});
    TEST_ASSERT(k.completes == 3U && k.in_done.size() == 2U);
    rst();
    const Bytes payload = Pat(70, 0x41);
    TEST_ASSERT(SendOk(k, 40, 0x19));
    SendIrq(Make(0x41U, REQ_OUT, 0U, 0U, 70U));
    TEST_ASSERT((Ctl::ep[0] & STAT_RX) == RX_VALID && TakeIn(1) == Pat(40, 0x19));
    SendOut(0, Bytes(payload.begin(), payload.begin() + 64));
    SendOut(0, Bytes(payload.begin() + 64, payload.end()));
    TEST_ASSERT(k.data_seen == payload && TakeIn(0).empty() && k.completes == 1U);
  }
  {
    Ctl::blind_out = Ctl::early_out = Ctl::ep0_gate = true;
    struct OcCtx
    {
      BulkClass* klass;
      unsigned calls = 0U;
      size_t aborts = 99U, completes = 99U;
    };
    Fixture f;
    OcCtx oc{&f.klass};
    f.klass.in->SetOnComplete(Callback<const Completion&>::Create(
        [](bool, OcCtx* c, const Completion& comp)
        {
          ++c->calls, c->aborts = c->klass->aborts, c->completes = c->klass->completes,
                      c->klass->in_done.push_back(comp);
        },
        &oc));
    for (bool do_setup : {true, false})
    {
      oc.calls = 0U, oc.aborts = oc.completes = 99U, f.klass.in_done.clear(),
      f.klass.completes = 0U, arm(f, 0x1A, 0x2E), Ctl::AckIn(1), Irq();
      TEST_ASSERT(f.klass.in_done.empty());
      do_setup ? GetDev18() : SendOut(0, {});
      TEST_ASSERT(oc.calls == 1U &&
                  (do_setup ? (!oc.aborts && f.klass.aborts == 1U)
                            : (!oc.completes && f.klass.completes == 1U)));
    }
    Ctl::ep0_gate = Ctl::early_out = Ctl::blind_out = false;
  }
}

void TestEp0FastEarlyBlindCdcBus()
{
  Ctl::late_status = false;
  for (const bool fast : {true, false})
  {
    Ctl::fast_ack = fast;
    Fixture f;
    SetupIn(f.klass, 10U, 0x10), Ctl::AckIn(0);
    TEST_ASSERT(RxZero(0));
    bool sent = false, taken = false;
    unsigned reads = 0;
    Ctl::before_read = [&](uint8_t n)
    {
      if (n == 0U && ++reads == 3U && !sent)
        sent = true, taken = RxSetup(Make(0xC1U, REQ_IN, 0U, 0U, 10U));
    };
    Irq(), Ctl::before_read = nullptr;
    TEST_ASSERT(sent && taken == fast && f.klass.completes == 1U);
    if (fast)
    {
      Irq();
      TEST_ASSERT(TakeIn(0) == Pat(10, 0x10));
      SendOut(0, {});
      TEST_ASSERT(f.klass.completes == 2U && !Ctl::setups_refused);
    }
    else
      TEST_ASSERT(Ctl::setups_refused == 1U);
  }
  Ctl::fast_ack = Ctl::late_status = true, Ctl::early_out = true;
  auto pump_out = [](Fixture& f, uint16_t len, uint8_t seed, bool force, size_t comp)
  {
    const Bytes payload = Pat(len, seed);
    size_t sent = 0U;
    auto pump = [&]()
    {
      const bool ok = force ? !(Ctl::ep[0] & CTR_RX)
                            : (Ctl::ep[0] & (CTR_RX | SETUP)) != (CTR_RX | SETUP);
      if (sent < payload.size() && ok)
      {
        const size_t n = std::min<size_t>(64U, payload.size() - sent);
        if (Ctl::RxPacket(0, payload.data() + sent, n, false, force)) sent += n;
      }
    };
    Ctl::before_read = [&](uint8_t n)
    {
      if (!n) pump();
    };
    SetupOut(len);
    for (unsigned i = 0; i < (force ? 16U : 32U); ++i)
    {
      if (!force)
        pump();
      else if (sent >= payload.size() && !(Ctl::istr & 0x8000U))
        break;
      Irq();
    }
    ClearHooks();
    TEST_ASSERT(sent == payload.size() && f.klass.data_seen == payload &&
                TakeIn(0).empty() && f.klass.completes == comp && !Ctl::rx_overflows);
  };
  {
    Fixture f;
    pump_out(f, 150U, 0x40U, true, 1U);
  }
  auto run_early_out =
      [&](bool pre_in, uint8_t req, uint8_t len, uint8_t seed, bool rx_wr = false)
  {
    Fixture f;
    if (pre_in) SetupIn(f.klass, 100U, 0x30);
    bool sent = false;
    auto send = [&](bool cond)
    {
      if (!sent && cond && (sent = true))
        TEST_ASSERT(RxPkt(0, Pat(len, seed), false, true));
    };
    if (rx_wr)
    {
      Ctl::before_rx_size = [&](uint8_t n) { send(!n); };
      Ctl::before_write = [&](uint8_t n, uint32_t v)
      { send(!n && ((Ctl::ep[0] ^ v) & STAT_RX) == RX_VALID); };
    }
    else
      Ctl::before_read = [&](uint8_t n) { send(!n && !(Ctl::ep[0] & CTR_RX)); };
    SendIrq(Make(0x41U, req, 0U, 0U, len)), Irq(), ClearHooks();
    TEST_ASSERT(sent);
    if (req == 0x77U)
    {
      TEST_ASSERT(!(Ctl::ep[0] & CTR_RX) && (Ctl::ep[0] & STAT_TX) == 0x0010U);
      f.klass.response = Pat(100, 0x30);
      TEST_ASSERT(CtlInReq(REQ_IN, 100U) == Pat(100, 0x30) && !Ctl::setups_refused);
    }
    else
      TEST_ASSERT(f.klass.data_seen == Pat(len, seed) && TakeIn(0).empty() &&
                  (!pre_in || (f.klass.completes == 1U && !Ctl::rx_overflows)));
  };
  run_early_out(false, 0x77U, 8U, 0x55U);
  run_early_out(true, REQ_OUT, 40U, 0x70U);
  run_early_out(false, REQ_OUT, 40U, 0x21U, true);
  {
    Fixture f;
    SetupIn(f.klass, 10U, 0x10), Ctl::AckIn(0);
    TEST_ASSERT(RxZero(0, true));
    Irq();
    TEST_ASSERT(f.klass.completes == 1U && (Ctl::ep[0] & STAT_RX) != RX_VALID &&
                CtlInReq(REQ_IN, 10U) == Pat(10, 0x10) && !Ctl::setups_refused);
    ReEnum(true);
    const Bytes stale = Pat(64, 0x11);
    TEST_ASSERT(RxPkt(1, stale, false, true));
    Irq();
    TEST_ASSERT(!(Ctl::ep[1] & CTR_RX) && f.klass.out_done.empty());
    bool sent = false;
    Ctl::before_read = [&](uint8_t n)
    {
      if (n == 1U && !sent && (sent = true)) TEST_ASSERT(RxPkt(1, stale, false, true));
    };
    TEST_ASSERT(RecvOk(f.klass, 64U));
    ClearHooks(), Irq();
    TEST_ASSERT(sent && f.klass.out_done.empty() && (Ctl::ep[1] & STAT_RX) == RX_VALID);
  }
  Ctl::early_out = false, Ctl::blind_out = Ctl::early_out = Ctl::ep0_gate = true;
  {
    Fixture f;
    size_t completes = 0U;
    auto read_ctl = [&]()
    {
      SetupIn(f.klass, 100U, 0x30);
      Bytes got;
      bool st = false;
      for (unsigned i = 0; i < 16U && !st; ++i)
      {
        if (got.size() < 100U && (Ctl::ep[0] & STAT_TX) == TX_VALID)
        {
          const Bytes pkt = Ctl::ArmedIn(0);
          got.insert(got.end(), pkt.begin(), pkt.end()), Ctl::AckIn(0);
        }
        if (got.size() == 100U) st = RxZero(0);
        Irq();
      }
      Irq();
      TEST_ASSERT(got == Pat(100, 0x30) && st && f.klass.completes == ++completes);
    };
    for (const uint16_t len : {1U, 63U, 64U, 65U, 128U, 150U})
      pump_out(f, len, 0x40U, false, ++completes), read_ctl();
    for (unsigned k = 1U; k <= 6U; ++k)
    {
      SetupIn(f.klass, 10U, 0x31), Ctl::AckIn(0);
      unsigned r = 0U;
      bool st = false;
      Ctl::before_read = [&](uint8_t n)
      {
        if (!n && !st && ++r == k) st = RxZero(0);
      };
      for (unsigned i = 0; i < 6U; ++i)
      {
        Irq();
        if (!st && (Ctl::ep[0] & STAT_RX) == RX_VALID) st = RxZero(0);
      }
      ClearHooks();
      TEST_ASSERT(st && f.klass.completes == ++completes);
    }
    unsigned dropped = 0U;
    for (unsigned k = 1U; k <= 6U; ++k)
    {
      const Bytes payload = Pat(40, uint8_t(0x70U + k));
      bool sent = false;
      unsigned r = 0U;
      Ctl::before_read = [&](uint8_t n)
      {
        if (!n && !sent && ++r >= k) sent = RxPkt(0, payload);
      };
      f.klass.data_seen.clear(), SetupOut(40U);
      for (unsigned i = 0; i < 6U; ++i) Irq();
      ClearHooks();
      TEST_ASSERT(sent && (Ctl::ep[0] & STAT_TX) != 0x0010U);
      if (f.klass.data_seen.empty() && (++dropped, true))
        TEST_ASSERT(k <= 2U && f.klass.completes == completes);
      else
        TEST_ASSERT(f.klass.data_seen == payload && TakeIn(0).empty() &&
                    f.klass.completes == ++completes);
      read_ctl();
    }
    TEST_ASSERT(dropped >= 1U);
    SendSetup(Make(0x41U, 0x77U, 0U, 0U, 8U));
    for (int i = 0; i < 4; ++i) (void)RxPkt(0, Pat(8, 0x66)), Irq();
    read_ctl();
    TEST_ASSERT(!Ctl::setups_ignored);
  }
  Ctl::blind_out = Ctl::early_out = Ctl::ep0_gate = false;
  {
    Ctl::Reset();
    Block b[8];
    CDCUart c1(EP::EP1, EP::EP1, EP::EP2, 256, 1024, 8),
        c2(EP::EP3, EP::EP3, EP::EP4, 256, 1024, 8);
    TestDevice dev(
        {{b[0].Raw(64), 64}, {b[1].Raw(128), 64}, {{0, 0}, 0}, {b[2].Raw(128), 64}},
        {{b[3].Raw(64), 64},
         {b[4].Raw(128), 64},
         {b[5].Raw(128), 16},
         {b[6].Raw(128), 64},
         {b[7].Raw(128), 16}},
        {{&c1, &c2}});
    dev.Init(false), dev.Start(false), ReEnum(), SendOut(1, Pat(64, 0x55)),
        SendOut(3, Pat(64, 0x77));
    Bytes g1(64), g3(64), wire;
    const Bytes p = Pat(150, 0x66);
    auto r0 = [](CDCUart& c, Bytes& b)
    {
      return LibXR::MakeSync(c.Read, std::chrono::milliseconds(0))({b.data(), 64}) ==
             EC::OK;
    };
    TEST_ASSERT(r0(c1, g1) && g1 == Pat(64, 0x55) && r0(c2, g3) && g3 == Pat(64, 0x77) &&
                c1.Write({p.data(), p.size()}) == EC::OK);
    while ((Ctl::ep[1] & STAT_TX) == TX_VALID)
    {
      const Bytes pkt = TakeIn(1);
      wire.insert(wire.end(), pkt.begin(), pkt.end());
    }
    TEST_ASSERT(wire == p);
  }
  {
    Fixture f(true);
    TEST_ASSERT(SendOk(f.klass, 64, 1));
    Ctl::BusReset(), Irq();
    TEST_ASSERT(Ctl::daddr == 0x0080U && f.klass.in_done[0].result == EC::ABORTED &&
                f.klass.out_done[0].result == EC::ABORTED && !f.klass.in);
    auto bus_chk = [](uint16_t ev, uint16_t fv, bool s, bool r)
    {
      BusEv(ev, fv);
      TEST_ASSERT(bool(Ctl::cntr & 0x0200U) == s && bool(Ctl::cntr & 0x0008U) == r);
    };
    bus_chk(0x0800U, Ctl::fnr, false, true), bus_chk(0x1000U, Ctl::fnr, true, false);
    TEST_ASSERT(!f.device.masked);
    BusEv(0x0800U);
    for (uint16_t lvl : {uint16_t{0x8000U}, uint16_t{0xC000U}, uint16_t{0x4000U}})
      bus_chk(0x1000U, lvl, lvl == 0x4000U, lvl != 0x4000U);
    BusEv(0x0800U), Ctl::fnr = 0x8000U;
    for (int i = 0; i < 3; ++i) bus_chk(0x1000U, Ctl::fnr, i == 2, i < 2);
    BusEv(0x0800U), BusEv(0x1000U, 0x4000U), BusEv(0x1000U, 0x8000U);
    TEST_ASSERT((Ctl::cntr & 0x0200U) && !(Ctl::cntr & 0x0008U));
    Ctl::fnr = 0U, f.device.Stop(false);
    TEST_ASSERT(!Ctl::pull_up && !(Ctl::cntr & 0x8000U));
  }
  {
    Ctl::rx_latch = true;
    Fixture f;
    BulkClass& k = f.klass;
    Ctl::nak_count = true;
    TEST_ASSERT(RecvOk(k, 64U) && SendOk(k, 10, 0x31));
    const Bytes d = Pat(32, 0x41);
    TEST_ASSERT(RxPkt(1, d));
    Ctl::AckIn(1);
    bool sent = false;
    HookNakRx(sent, Pat(32, 0x51));
    Irq(), ClearHooks();
    TEST_ASSERT(sent && k.out_done.size() == 1U && k.out_done[0].actual == 32U &&
                k.received == d);
    Ctl::nak_count = Ctl::rx_latch = false;
  }
}

class IsoClass final : public DeviceClass
{
 public:
  IsoClass(Direction dir, EPNumber num, uint16_t mps, bool bind)
      : dir_(dir), num_(num), mps_(mps), bind_(bind)
  {
  }
  ErrorCode Send(const Bytes& b) { return SendSlot(ep, b); }
  Endpoint* ep = nullptr;
  std::vector<Completion> done;
  std::vector<Bytes> packets;

 protected:
  size_t GetInterfaceCount() const override { return 1U; }
  bool HasIAD() const override { return false; }
  size_t GetMaxConfigSize() const override { return sizeof(desc_); }
  ErrorCode WriteDescriptors(const EndpointPool& p, Speed spd, uint8_t itf,
                             ConstRawData& blk) override
  {
    const uint16_t sz = p.PacketSizeFor(num_, {dir_, T::ISOCHRONOUS, mps_}, spd);
    const uint8_t a = uint8_t(dir_ == Dir::IN ? 0x80U | uint8_t(num_) : uint8_t(num_)),
                  b = uint8_t(bind_), s0 = uint8_t(sz), s1 = uint8_t(sz >> 8U);
    const uint8_t d[16] = {9, 4, itf, 0, b, 0xff, 0, 0, 0, 7, 5, a, 1, s0, s1, 1};
    std::memcpy(desc_, d, sizeof(desc_));
    return blk = {desc_, bind_ ? sizeof(desc_) : size_t{9U}}, EC::OK;
  }
  ErrorCode BindEndpoints(EndpointPool& pool, uint8_t, bool isr) override
  {
    if (!bind_) return EC::OK;
    if (pool.Get(ep, dir_, num_) != EC::OK) return EC::NOT_FOUND;
    return ep->SetOnComplete(cb_), ep->Configure({dir_, T::ISOCHRONOUS, mps_}, isr);
  }
  void UnbindEndpoints(EndpointPool& pool, bool isr) override
  {
    if (ep) ep->Close(isr), (void)pool.Release(ep), ep = nullptr;
  }
  bool OwnsEndpoint(uint8_t a) const override
  {
    return bind_ && (a & 0x7FU) == uint8_t(num_);
  }

 private:
  static void OnDone(bool, IsoClass* s, const Completion& c)
  {
    s->done.push_back(c);
    if (s->dir_ == Dir::OUT && c.slot.Valid())
    {
      const auto* p = static_cast<const uint8_t*>(c.slot.data.addr_);
      s->packets.emplace_back(p, p + c.slot.data.size_), (void)s->ep->ReleaseSlot(c.slot);
    }
  }
  Direction dir_;
  EPNumber num_;
  uint16_t mps_;
  bool bind_;
  uint8_t desc_[16] = {};
  Callback<const Completion&> cb_ = Callback<const Completion&>::Create(OnDone, this);
};

struct IsoFixture
{
  explicit IsoFixture(Direction dir, bool drd = false, bool bind = true,
                      size_t other_pma = 64U)
      : clean(drd),
        iso(dir, EP::EP1, 64U, bind),
        device({{b[0].Raw(64), 64},
                {b[1].Raw(), dir == Dir::OUT ? 64U : other_pma},
                {b[2].Raw(), 64}},
               {{b[3].Raw(64), 64},
                {b[4].Raw(), dir == Dir::IN ? 64U : other_pma},
                {b[5].Raw(), 64}},
               {{&bulk, &iso}}, 0U, FSDevIso{})
  {
    device.Init(false), device.Start(false), ReEnum(true);
  }
  struct Clean
  {
    explicit Clean(bool drd) { Ctl::Reset(), Ctl::drd = drd; }
  } clean;
  Block b[6];
  BulkClass bulk{EP::EP2};
  IsoClass iso;
  TestDevice device;
};

Bytes IsoFrame()
{
  Bytes d;
  TEST_ASSERT(Ctl::IsoIn(1, d));
  return Irq(), d;
}
void IsoFrameOut(const Bytes& d, bool crc_err = false)
{
  TEST_ASSERT(Ctl::IsoOut(1, d, crc_err));
  Irq();
}

void TestIsoSuite()
{
  auto iso_empty = [](int n = 1)
  {
    while (n-- > 0) TEST_ASSERT(IsoFrame().empty());
  };
  auto snd = [](IsoClass& k, uint16_t l, uint8_t s)
  { return k.Send(Pat(l, s)) == EC::OK; };
  auto rcv = [](Endpoint* e) { return e->Receive(64U, false) == EC::OK; };
  auto rcv2 = [&](Endpoint* e) { return rcv(e) && rcv(e); };
  auto fls = [](IsoClass& k, size_t n)
  {
    k.ep->Flush(false);
    TEST_ASSERT(k.done.size() == n);
  };
  for (bool drd : {false, true})
  {
    {
      IsoFixture f(Dir::IN, drd);
      IsoClass& k = f.iso;
      TEST_ASSERT((Ctl::ep[1] & 0x0600U) == ISO_TYPE &&
                  (Ctl::ep[1] & STAT_TX) == TX_VALID && !(Ctl::ep[1] & DTOG_TX));
      iso_empty(3);
      std::vector<Bytes> sent, got;
      for (uint8_t seed = 1U; got.size() < sent.size() || seed <= 2U;)
      {
        while (sent.size() < 2U || (sent.size() < 16U && got.size() == sent.size() - 1U))
        {
          sent.push_back(Pat(1U + (seed * 7U) % 64U, seed));
          ++seed;
          TEST_ASSERT(k.Send(sent.back()) == EC::OK);
        }
        if (seed == 3U && got.empty()) iso_empty();
        got.push_back(IsoFrame());
        TEST_ASSERT(!got.back().empty() && k.done.size() == got.size());
      }
      Bytes d;
      TEST_ASSERT(got == sent && IsoFrame().empty() && Ctl::IsoIn(1, d) && d.empty() &&
                  snd(k, 40, 0x70));
      Irq();
      TEST_ASSERT(k.done.size() == sent.size() && IsoFrame() == Pat(40, 0x70) &&
                  !Ctl::iso_bad_stat);
      ReEnum(true), k.done.clear(), k.ep->Close(false);
      TEST_ASSERT(CfgOk(k.ep, Dir::IN, T::ISOCHRONOUS) == EC::OK);
      k.ep->Flush(false);
      TEST_ASSERT(snd(k, 30, 0x10));
      fls(k, 1U), iso_empty(2);
      TEST_ASSERT(snd(k, 30, 0x11) && snd(k, 31, 0x12));
      fls(k, 3U), iso_empty(2);
      TEST_ASSERT(snd(k, 32, 0x13) && snd(k, 33, 0x14));
      iso_empty();
      TEST_ASSERT(Ctl::IsoIn(1, d) && d == Pat(32, 0x13));
      fls(k, 5U);
      TEST_ASSERT(k.done[3].result == EC::OK && k.done[3].actual == 32U &&
                  k.done[4].result == EC::ABORTED);
      Irq(), iso_empty();
      TEST_ASSERT(snd(k, 34, 0x15) && snd(k, 35, 0x16));
      iso_empty();
      bool fired = false;
      Ctl::before_write = [&](uint8_t n, uint32_t v)
      {
        if (n == 1U && !fired && (v & 0x000FU) == 0x000FU && (fired = true))
          TEST_ASSERT(Ctl::IsoIn(1, d, true) && d == Pat(34, 0x15));
      };
      k.ep->Flush(false), ClearHooks(), Irq(), iso_empty();
      TEST_ASSERT(fired && k.done.size() == 7U && !Ctl::iso_bad_stat);
    }
    {
      IsoFixture f(Dir::OUT, drd);
      IsoClass& k = f.iso;
      IsoFrameOut(Pat(20, 0x01));
      TEST_ASSERT(k.done.empty() && rcv2(k.ep));
      std::vector<Bytes> sent;
      for (uint8_t i = 0; i < 16U; ++i)
      {
        sent.push_back(Pat(i == 5U ? 0U : 1U + (i * 13U) % 64U, i));
        IsoFrameOut(sent.back(), i == 7U);
        TEST_ASSERT(k.done.size() == sent.size() && !(Ctl::istr & 0x2000U) &&
                    (i >= 14U || rcv(k.ep)));
      }
      IsoFrameOut(Pat(9, 0x40));
      TEST_ASSERT(k.packets == sent && k.done.size() == sent.size() &&
                  !Ctl::iso_bad_stat);
      ReEnum(true), k.done.clear(), k.packets.clear();
      TEST_ASSERT(rcv2(k.ep));
      k.ep->Flush(false);
      TEST_ASSERT(k.done.size() == 2U && rcv2(k.ep) && Ctl::IsoOut(1, Pat(40, 0x20)));
      k.ep->Flush(false);
      TEST_ASSERT(k.done.size() == 4U && k.done[2].result == EC::ABORTED &&
                  k.done[2].actual == 40U && k.packets.empty() && rcv(k.ep));
      Irq(), IsoFrameOut(Pat(12, 0x21));
      TEST_ASSERT(k.done.size() == 5U && k.packets.back() == Pat(12, 0x21) &&
                  !Ctl::iso_bad_stat);
    }
  }
  {
    int dummy = 0;
    auto noop =
        Callback<const Completion&>::Create([](bool, int*, const Completion&) {}, &dummy);
    IsoFixture f(Dir::IN, false, false);
    Endpoint *in1 = nullptr, *out1 = nullptr;
    TEST_ASSERT(f.device.Get(in1, Dir::IN, EP::EP1) == EC::OK &&
                f.device.Get(out1, Dir::OUT, EP::EP1) == EC::OK &&
                CfgOk(in1, Dir::IN, T::ISOCHRONOUS) == EC::OK &&
                CfgOk(out1, Dir::OUT, T::BULK) == EC::STATE_ERR &&
                CfgOk(out1, Dir::OUT, T::ISOCHRONOUS) == EC::STATE_ERR);
    in1->Close(false);
    TEST_ASSERT(CfgOk(out1, Dir::OUT, T::BULK) == EC::OK &&
                CfgOk(in1, Dir::IN, T::ISOCHRONOUS) == EC::STATE_ERR);
    out1->Close(false), out1->SetOnComplete(noop);
    TEST_ASSERT(CfgOk(out1, Dir::OUT, T::BULK) == EC::OK &&
                out1->Receive(64U, false) == EC::OK);
    out1->Close(false);
    TEST_ASSERT(CfgOk(in1, Dir::IN, T::ISOCHRONOUS) == EC::STATE_ERR &&
                CfgOk(in1, Dir::IN, T::INTR) == EC::FAILED &&
                CfgOk(in1, Dir::IN, T::BULK) == EC::OK);
    in1->Close(false), Sof();
    TEST_ASSERT(CfgOk(in1, Dir::IN, T::ISOCHRONOUS) == EC::OK);
    in1->Close(false);
    TEST_ASSERT(CfgOk(out1, Dir::OUT, T::BULK) == EC::OK &&
                out1->Receive(64U, false) == EC::OK);
    out1->Close(false);
    TEST_ASSERT(CfgOk(out1, Dir::OUT, T::ISOCHRONOUS) == EC::OK &&
                CfgOk(in1, Dir::IN, T::BULK) == EC::STATE_ERR);
    Sof();
    TEST_ASSERT((Ctl::ep[1] & 0x0600U) == ISO_TYPE);
    out1->Close(false), Sof();
  }
  {
    IsoFixture f32(Dir::IN, false, false, 32U);
    Endpoint* small1 = nullptr;
    TEST_ASSERT(f32.device.Get(small1, Dir::IN, EP::EP1) == EC::OK &&
                CfgOk(small1, Dir::IN, T::ISOCHRONOUS) == EC::NO_BUFF);
  }
  {
    IsoFixture f(Dir::IN);
    IsoClass& k = f.iso;
    Bytes d;
    TEST_ASSERT(IsoFrame().empty() && k.ep->Stall(false) == EC::OK &&
                !(Ctl::ep[1] & STAT_TX) && !Ctl::IsoIn(1, d) &&
                k.ep->ClearStall(false) == EC::OK && (Ctl::ep[1] & STAT_TX) == TX_VALID &&
                !(Ctl::ep[1] & DTOG_TX) && IsoFrame().empty() &&
                k.Send(Pat(20, 0x30)) == EC::OK && IsoFrame().empty() &&
                IsoFrame() == Pat(20, 0x30));
    if (Ctl::ep[1] & DTOG_TX) iso_empty();
    TEST_ASSERT(k.Send(Pat(21, 0x31)) == EC::OK && IsoFrame().empty() &&
                k.Send(Pat(22, 0x32)) == EC::OK);
    const uint32_t before = Ctl::ep[1];
    TEST_ASSERT(k.ep->ClearStall(false) == EC::OK && Ctl::ep[1] == before &&
                IsoFrame() == Pat(21, 0x31) && IsoFrame() == Pat(22, 0x32) &&
                IsoFrame().empty() && !Ctl::iso_bad_stat &&
                k.Send(Pat(20, 0x50)) == EC::OK && IsoFrame().empty());
    ReadUpToStatus(f.bulk, 0x51);
    const unsigned m = f.device.masks;
    TEST_ASSERT(Ctl::IsoIn(1, d) && d == Pat(20, 0x50));
    Irq();
    TEST_ASSERT(f.device.masks > m && k.done.size() == 4U);
    SendOut(0, {});
    TEST_ASSERT(f.bulk.completes == 1U);
    k.done.clear();
    TEST_ASSERT(k.Send(Pat(20, 0x40)) == EC::OK && k.Send(Pat(21, 0x41)) == EC::OK);
    ReEnum(true);
    TEST_ASSERT(k.done.size() == 2U && k.done[0].result == EC::ABORTED &&
                k.Send(Pat(22, 0x42)) == EC::OK && IsoFrame().empty() &&
                IsoFrame() == Pat(22, 0x42));
    if (!(Ctl::ep[1] & DTOG_TX)) iso_empty();
    k.ep->Close(false);
    TEST_ASSERT(CfgOk(k.ep, Dir::IN, T::ISOCHRONOUS) == EC::OK &&
                (Ctl::ep[1] & (DTOG_TX | STAT_TX)) == TX_VALID);
  }
  {
    Ctl::Reset();
    Block b[6];
    BulkClass b0{EP::EP2}, b1{EP::EP1};
    IsoClass iso{Dir::IN, EP::EP1, 64U, true};
    TestDevice dev({{b[0].Raw(64), 64}, {b[1].Raw(), 64}, {b[2].Raw(), 64}},
                   {{b[3].Raw(64), 64}, {b[4].Raw(256), 64}, {b[5].Raw(), 64}},
                   {{&b0, &iso}, {&b0, &b1}}, 0U, FSDevIso{});
    dev.Init(false), dev.Start(false), ReEnum(true);
    Ctl::pend = Ctl::hold = true, dev.ForceReset();
    const unsigned acc = Ctl::held_accesses;
    iso.ep->Close(false);
    Endpoint* out1 = nullptr;
    TEST_ASSERT(CfgOk(iso.ep, Dir::IN, T::BULK) == EC::OK &&
                dev.Get(out1, Dir::OUT, EP::EP1) == EC::OK &&
                CfgOk(out1, Dir::OUT, T::BULK) == EC::OK);
    out1->Close(false), (void)dev.Release(out1);
    TEST_ASSERT(Ctl::held_accesses == acc);
    dev.TriggerStopFailed(), Ticks(6);
    TEST_ASSERT(!Ctl::held);
    Ctl::BusReset(), Irq(), ControlNone(Make(0U, 5U, 9U, 0U, 0U)),
        ControlNone(Make(0U, 9U, 2U, 0U, 0U));
    const Bytes payload = Pat(80U, 0x61U);
    TEST_ASSERT(b1.in && !(Ctl::ep[1] & 0x0600U) && b1.Send(payload) == EC::OK);
    Bytes got = TakeIn(1), tail = TakeIn(1);
    got.insert(got.end(), tail.begin(), tail.end());
    TEST_ASSERT(got == payload && b1.in_done.size() == 1U && !Ctl::iso_bad_stat);
  }
}
}  // namespace

void test_usb_fsdev()
{
  TestEnumerationAndControl();
  TestBulkConfigureAndClose();
  TestStopPaths();
  TestClearStall();
  TestLifecycleAndDetach();
  TestSharedIrqDetachHeld();
  TestSetupAndLateStatus();
  TestStatusWindowAll();
  TestEp0FastEarlyBlindCdcBus();
  TestIsoSuite();
}
