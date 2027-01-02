/**
 * @file swd_target.hpp
 * @brief SWD 目标仿真：ADIv5 SW-DP + AHB-AP + 最小 Cortex-M 调试寄存器 / SWD target
 *        simulation: ADIv5 SW-DP, AHB-AP and minimal Cortex-M debug registers
 */

#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "debug/swd.hpp"
#include "gpio.hpp"

namespace LibXR::Debug::Sim
{
inline bool EvenParity32(uint32_t v)
{
  return (v ^= v >> 16, v ^= v >> 8, v ^= v >> 4, v ^= v >> 2, v ^= v >> 1,
          (v & 1u) != 0u);
}

/// 目标的地址空间与 Cortex-M 调试寄存器 / Target address space and Cortex-M debug regs
class TargetMemory
{
 public:
  struct Region
  {
    uint32_t base;
    std::vector<uint8_t> bytes;
    bool writable;
  };
  static constexpr uint32_t CPUID = 0xE000ED00u, AIRCR = 0xE000ED0Cu, DHCSR = 0xE000EDF0u,
                            DCRSR = 0xE000EDF4u, DCRDR = 0xE000EDF8u, DEMCR = 0xE000EDFCu,
                            DWT_CTRL = 0xE0001000u, DBGMCU_IDCODE = 0xE0042000u,
                            FP_CTRL = 0xE0002000u, FP_COMP0 = 0xE0002008u,
                            ROM_TABLE = 0xE00FF000u, SCS_BASE = 0xE000E000u;

  TargetMemory()
  {
    AddRegion(0x20000000u, 64u * 1024u, true),
        AddRegion(0x08000000u, 128u * 1024u, false);
    AddRegion(0u, 128u * 1024u, false), Reset();
  }
  void AddRegion(uint32_t base, uint32_t size, bool writable)
  {
    regions_.push_back({base, std::vector<uint8_t>(size, 0u), writable});
  }
  void Reset()
  {
    regs_.fill(0u), regs_[16] = 0x01000000u, reset_seen_ = true;
    halted_ = debug_enabled_ && (demcr_ & 1u) != 0u, ++resets;
  }

  unsigned resets = 0;
  bool Halted() const { return halted_; }
  uint32_t Reg(unsigned n) const { return regs_.at(n); }

  bool Read(uint32_t addr, uint8_t size, uint32_t& lanes)
  {
    if (!Aligned(addr, size)) return false;
    if (Region* r = Find(addr, size))
    {
      uint32_t v = 0;
      std::memcpy(&v, &r->bytes[(addr & ~3u) - r->base], 4);
      return (lanes = Mask(v, addr, size), true);
    }
    uint32_t word = 0;
    return ReadSystem(addr & ~3u, word) ? (lanes = Mask(word, addr, size), true) : false;
  }
  bool Write(uint32_t addr, uint8_t size, uint32_t lanes)
  {
    if (!Aligned(addr, size)) return false;
    if (Region* r = Find(addr, size))
    {
      if (!r->writable) return false;
      for (uint32_t i = 0; i < (1u << size); ++i)
        r->bytes[addr - r->base + i] =
            static_cast<uint8_t>(lanes >> (((addr & 3u) + i) * 8u));
      return true;
    }
    return size == 2 && WriteSystem(addr, lanes);
  }

 private:
  static bool Aligned(uint32_t a, uint8_t sz)
  {
    return sz <= 2 && (a & ((1u << sz) - 1u)) == 0u;
  }
  static uint32_t Mask(uint32_t w, uint32_t a, uint8_t sz)
  {
    return sz == 2 ? w : (w & ((sz == 0 ? 0xFFu : 0xFFFFu) << ((a & 3u) * 8u)));
  }
  static bool InPpb(uint32_t a) { return a >= 0xE0000000u && a < 0xE0100000u; }
  Region* Find(uint32_t addr, uint8_t size)
  {
    for (auto& r : regions_)
      if (addr >= r.base && addr + (1u << size) <= r.base + r.bytes.size()) return &r;
    return nullptr;
  }
  static bool ComponentId(uint32_t off, const std::array<uint8_t, 12>& id, uint32_t& w)
  {
    return (off < 0xFD0u || off > 0xFFCu) ? false : (w = id[(off - 0xFD0u) / 4u], true);
  }

  bool ReadSystem(uint32_t addr, uint32_t& word)
  {
    static constexpr struct
    {
      uint32_t a, v;
    } FIXED[] = {{CPUID, 0x410FC241u},
                 {AIRCR, 0xFA050000u},
                 {DCRSR, 0u},
                 {DWT_CTRL, 0u},
                 {DBGMCU_IDCODE, 0x20016468u}};
    for (const auto& r : FIXED)
      if (addr == r.a) return (word = r.v, true);
    if (addr == DHCSR)
    {
      word = (debug_enabled_ ? 1u : 0u) | (halted_ ? (1u << 1) : 0u) | (1u << 16) |
             (halted_ ? (1u << 17) : 0u) | (!halted_ ? (1u << 24) : 0u) |
             (reset_seen_ ? (1u << 25) : 0u);
      return (reset_seen_ = false, true);
    }
    if (addr == DCRDR) return (word = dcrdr_, true);
    if (addr == DEMCR) return (word = demcr_, true);
    if (addr == FP_CTRL)
      return (word = 0x10000000u | (2u << 8) | (6u << 4) | (fp_enable_ ? 1u : 0u), true);
    if (addr >= FP_COMP0 && addr < FP_COMP0 + 4u * fp_comp_.size())
      return (word = fp_comp_[(addr - FP_COMP0) / 4u], true);
    if (addr >= ROM_TABLE && addr < ROM_TABLE + 0x1000u)
    {
      const uint32_t off = addr - ROM_TABLE;
      word = off == 0u       ? 0xFFF0F003u
             : off == 4u     ? 0xFFF02003u
             : off == 8u     ? 0xFFF03003u
             : off == 0xFCCu ? 1u
                             : 0u;
      if (word == 0u)
        (void)ComponentId(off, {0, 0, 0, 0, 0x68, 4, 0x0A, 0, 0x0D, 0x10, 5, 0xB1}, word);
      return true;
    }
    static constexpr struct
    {
      uint32_t base;
      std::array<uint8_t, 12> id;
    } PAGES[] = {
        {SCS_BASE, {4, 0, 0, 0, 0x0C, 0xB0, 0x0B, 0, 0x0D, 0xE0, 5, 0xB1}},
        {0xE0001000u, {4, 0, 0, 0, 2, 0xB0, 0x3B, 0, 0x0D, 0xE0, 5, 0xB1}},
        {0xE0002000u, {4, 0, 0, 0, 3, 0xB0, 0x3B, 0, 0x0D, 0xE0, 5, 0xB1}},
    };
    for (const auto& p : PAGES)
      if ((addr & 0xFFFFF000u) == p.base)
        return (ComponentId(addr & 0xFFFu, p.id, word) || (word = 0, true), true);
    return InPpb(addr) ? (word = 0, true) : false;
  }

  bool WriteSystem(uint32_t addr, uint32_t value)
  {
    if (addr == DHCSR)
    {
      if ((value >> 16) != 0xA05Fu) return true;
      debug_enabled_ = (value & 1u) != 0u;
      return (halted_ = debug_enabled_ && ((value & (1u << 1)) != 0u ||
                                           (halted_ && (value & (1u << 2)) != 0u)),
              true);
    }
    if (addr == DCRSR)
    {
      const uint32_t sel = value & 0x7Fu;
      return (
          ((value & (1u << 16)) != 0u ? (regs_[sel] = dcrdr_) : (dcrdr_ = regs_[sel])),
          true);
    }
    if (addr == DCRDR) return (dcrdr_ = value, true);
    if (addr == FP_CTRL)
      return ((value & 2u) != 0u ? (fp_enable_ = (value & 1u) != 0u) : false, true);
    if (addr == DEMCR) return (demcr_ = value, true);
    if (addr == AIRCR)
      return ((value >> 16) == 0x05FAu && (value & 5u) != 0u ? Reset() : (void)0, true);
    if (addr >= FP_COMP0 && addr < FP_COMP0 + 4u * fp_comp_.size())
      return (fp_comp_[(addr - FP_COMP0) / 4u] = value, true);
    return InPpb(addr);
  }

  std::vector<Region> regions_;
  std::array<uint32_t, 128> regs_{};
  uint32_t dcrdr_ = 0, demcr_ = 0;
  bool debug_enabled_ = false, halted_ = false, reset_seen_ = false, fp_enable_ = false;
  std::array<uint32_t, 8> fp_comp_{};
};

/// SW-DP 与 JTAG-DP 共用的 ADIv5 DP/AHB-AP 状态基类 / Shared ADIv5 DP/AHB-AP state
class AhbApPortBase
{
 public:
  static constexpr uint32_t AP_IDR = 0x24770011u, STICKYORUN = 1u << 1,
                            STICKYCMP = 1u << 4, STICKYERR = 1u << 5, READOK = 1u << 6,
                            WDATAERR = 1u << 7;
  explicit AhbApPortBase(TargetMemory& memory) : memory_(memory) {}
  unsigned inject_wait = 0, inject_bus_error = 0, wait_every = 0, wait_burst = 1;

  uint32_t CtrlStat() const
  {
    uint32_t v = ctrl_ & (SwdProtocol::DP_CTRLSTAT_CDBGPWRUPREQ |
                          SwdProtocol::DP_CTRLSTAT_CSYSPWRUPREQ | 1u);
    if (v & SwdProtocol::DP_CTRLSTAT_CDBGPWRUPREQ)
      v |= SwdProtocol::DP_CTRLSTAT_CDBGPWRUPACK;
    if (v & SwdProtocol::DP_CTRLSTAT_CSYSPWRUPREQ)
      v |= SwdProtocol::DP_CTRLSTAT_CSYSPWRUPACK;
    return v | sticky_ | (read_ok_ ? READOK : 0u);
  }
  bool OverrunDetect() const { return (ctrl_ & 1u) != 0u; }
  uint32_t Select() const { return select_; }
  uint32_t Csw() const { return csw_; }
  uint32_t Tar() const { return tar_; }

 protected:
  void ApplyCtrlStatWrite(uint32_t wdata, uint32_t sticky_mask)
  {
    sticky_ &= ~(wdata & sticky_mask);
    ctrl_ = wdata & ~(STICKYORUN | STICKYCMP | STICKYERR | READOK |
                      SwdProtocol::DP_CTRLSTAT_CDBGPWRUPACK |
                      SwdProtocol::DP_CTRLSTAT_CSYSPWRUPACK);
    read_ok_ = true;
  }
  bool ApRead(uint8_t a32, uint32_t& value)
  {
    if ((select_ >> 24) != 0u) return (value = 0u, true);
    const uint32_t reg = (select_ & 0xF0u) | (static_cast<uint32_t>(a32) << 2);
    if (reg == 0u)
      return (value = (csw_ & ~0x30u) | ((csw_ & 0x30u) == 0x10u ? 0x10u : 0u) | 0x40u,
              true);
    if (reg == 4u) return (value = tar_, true);
    if (reg == 12u) return MemTransfer(true, tar_, value);
    if (reg >= 0x10u && reg <= 0x1Cu)
      return MemTransfer(true, (tar_ & ~0xFu) | (reg & 0xCu), value, false);
    return (value = reg == 0xF8u   ? (TargetMemory::ROM_TABLE | 3u)
                    : reg == 0xFCu ? AP_IDR
                                   : 0u,
            true);
  }
  void ApWrite(uint8_t a32, uint32_t value)
  {
    if ((select_ >> 24) != 0u) return;
    const uint32_t reg = (select_ & 0xF0u) | (static_cast<uint32_t>(a32) << 2);
    uint32_t dummy = value;
    if (reg == 0u)
      csw_ = value;
    else if (reg == 4u)
      tar_ = value;
    else if (reg == 12u)
      (void)MemTransfer(false, tar_, dummy);
    else if (reg >= 0x10u && reg <= 0x1Cu)
      (void)MemTransfer(false, (tar_ & ~0xFu) | (reg & 0xCu), dummy, false);
  }
  bool MemTransfer(bool read, uint32_t addr, uint32_t& value, bool use_tar = true)
  {
    const uint8_t size = use_tar ? static_cast<uint8_t>(csw_ & 7u) : 2u;
    const bool ok = inject_bus_error != 0u ? (--inject_bus_error, false)
                                           : (read ? memory_.Read(addr, size, value)
                                                   : memory_.Write(addr, size, value));
    if (!ok) return (sticky_ |= STICKYERR, false);
    if (use_tar && (csw_ & 0x30u) == 0x10u)
      tar_ = (tar_ & ~0xFFFu) | ((tar_ + (1u << size)) & 0xFFFu);
    return true;
  }

  TargetMemory& memory_;
  uint32_t ctrl_ = 0u, select_ = 0u, sticky_ = 0u, csw_ = 2u, tar_ = 0u;
  unsigned ap_accesses_ = 0u;
  bool read_ok_ = false;
};

/// ADIv5 SW-DP（DPv1）与一个 AHB-AP / ADIv5 SW-DP (DPv1) with one AHB-AP
class DebugPort : public AhbApPortBase
{
 public:
  static constexpr uint32_t DPIDR = 0x2BA01477u;
  using Ack = SwdProtocol::Ack;
  using AhbApPortBase::AhbApPortBase;
  unsigned inject_bad_parity = 0;

  Ack Header(bool ap, bool rnw, uint8_t a32, uint32_t& rdata)
  {
    const bool rdbuff = !ap && rnw && a32 == 3;
    if ((ap || rdbuff) && wait_every != 0 && ++ap_accesses_ % wait_every == 0)
      inject_wait += wait_burst;
    if ((ap || rdbuff) && inject_wait != 0)
      return (--inject_wait, sticky_ |= OverrunDetect() ? STICKYORUN : 0u, Ack::WAIT);
    if ((sticky_ & (STICKYERR | WDATAERR | STICKYORUN)) != 0u &&
        !(!ap && ((rnw && a32 <= 2) || (!rnw && a32 == 0))))
      return Ack::FAULT;
    pending_ap_ = ap, pending_a32_ = a32;
    if (!rnw) return Ack::OK;
    if (!ap)
      rdata = a32 == 0   ? DPIDR
              : a32 == 1 ? ((select_ & 0xFu) == 0u ? CtrlStat() : wcr_)
              : a32 == 2 ? last_read_
                         : ap_buffer_;
    else
      rdata = ap_buffer_, read_ok_ = ApRead(a32, ap_buffer_);
    return (last_read_ = rdata, Ack::OK);
  }
  void WriteData(uint32_t wdata, bool parity_ok)
  {
    if (!parity_ok)
    {
      sticky_ |= WDATAERR;
      return;
    }
    if (pending_ap_)
    {
      ApWrite(pending_a32_, wdata);
      return;
    }
    if (pending_a32_ == 0)
    {
      if (wdata & SwdProtocol::DP_ABORT_STKERRCLR) sticky_ &= ~STICKYERR;
      if (wdata & SwdProtocol::DP_ABORT_WDERRCLR) sticky_ &= ~WDATAERR;
      if (wdata & SwdProtocol::DP_ABORT_ORUNERRCLR) sticky_ &= ~STICKYORUN;
    }
    else if (pending_a32_ == 1)
    {
      if ((select_ & 0xFu) == 0u)
        ctrl_ = wdata;
      else if ((select_ & 0xFu) == 1u)
        wcr_ = (wdata & 0x300u) | 0x40u;
    }
    else if (pending_a32_ == 2)
      select_ = wdata;
  }
  unsigned Turnaround() const { return ((wcr_ >> 8) & 3u) + 1u; }
  bool BadParity()
  {
    return inject_bad_parity == 0 ? false : (--inject_bad_parity, true);
  }
  void LineReset() { read_ok_ = false; }

 private:
  uint32_t wcr_ = 0x40u, ap_buffer_ = 0, last_read_ = 0;
  bool pending_ap_ = false;
  uint8_t pending_a32_ = 0;
};

/// SWD 线协议目标端 / Target side of the SWD wire protocol
class WireTarget
{
 public:
  using Ack = SwdProtocol::Ack;
  explicit WireTarget(DebugPort& dp, bool swd_sel = false) : dp_(dp), swd_(swd_sel) {}
  bool disconnected = false;
  unsigned contention = 0, protocol_errors = 0, line_resets = 0;
  bool SwdSelected() const { return swd_; }
  void SetHostDriving(bool d) { host_driving_ = d; }
  void SetHostLevel(bool l) { host_level_ = l; }
  bool Line() const
  {
    return target_driving_ ? target_bit_ : (host_driving_ ? host_level_ : true);
  }

  void Rising()
  {
    if (target_driving_ && host_driving_) ++contention;
    ++edges_;
    const bool bit = Line(), host_bit = !target_driving_;
    target_driving_ = false;
    if (host_bit && bit)
    {
      if (++ones_ == 50) EnterReset();
    }
    else
      ones_ = 0;
    if (state_ == State::RESET)
    {
      if (bit) return;
      window_ = true, window_bits_ = window_value_ = 0;
      state_ = swd_ ? State::IDLE : State::LOCKOUT;
    }
    if (window_)
    {
      window_value_ |= static_cast<uint16_t>(static_cast<uint16_t>(bit) << window_bits_);
      if (++window_bits_ == 16)
      {
        window_ = false;
        if ((!swd_ && window_value_ == 0xE79Eu) || (swd_ && window_value_ == 0xE73Cu))
          return (swd_ = !swd_, state_ = State::LOCKOUT, void());
      }
    }
    if (!swd_) return;
    switch (state_)
    {
      case State::IDLE:
        if (bit) state_ = State::HEADER, header_ = header_bits_ = 1;
        return;
      case State::HEADER:
        header_ |= static_cast<uint8_t>(bit) << header_bits_;
        if (++header_bits_ == 8) DecodeHeader();
        return;
      case State::TURN_TO_TARGET:
        if (--turn_left_ != 0) return;
        if (respond_)
          Drive((static_cast<uint8_t>(ack_) & 1u) != 0u), state_ = State::ACK, count_ = 1;
        else
          state_ = State::SKIP, count_ = 3 + dp_.Turnaround();
        return;
      case State::ACK:
        if (count_ < 3)
          return (Drive(((static_cast<uint8_t>(ack_) >> count_) & 1u) != 0u), ++count_,
                  void());
        if (ack_ != Ack::OK)
        {
          if (!dp_.OverrunDetect())
            return (state_ = State::TURN_TO_HOST, turn_left_ = dp_.Turnaround(), void());
          dummy_ = true;
        }
        if (rnw_) return (state_ = State::RDATA, count_ = 0, SendData());
        state_ = State::TURN_WRITE, turn_left_ = dp_.Turnaround();
        return;
      case State::RDATA:
        return SendData();
      case State::TURN_TO_HOST:
      case State::TURN_WRITE:
        if (--turn_left_ != 0) return;
        if (state_ == State::TURN_WRITE)
          state_ = State::WDATA, count_ = 0, wdata_ = 0;
        else
          state_ = State::IDLE;
        return;
      case State::WDATA:
        if (count_ < 32)
          return (wdata_ |= static_cast<uint32_t>(bit) << count_, ++count_, void());
        if (!dummy_) dp_.WriteData(wdata_, bit == EvenParity32(wdata_));
        state_ = State::IDLE;
        return;
      case State::SKIP:
        if (--count_ == 0) state_ = State::IDLE;
        return;
      default:
        return;
    }
  }

 private:
  enum class State : uint8_t
  {
    LOCKOUT,
    RESET,
    IDLE,
    HEADER,
    TURN_TO_TARGET,
    ACK,
    RDATA,
    TURN_TO_HOST,
    TURN_WRITE,
    WDATA,
    SKIP
  };
  void Drive(bool bit)
  {
    if (!disconnected) target_driving_ = true, target_bit_ = bit;
  }
  void EnterReset()
  {
    if (error_pending_ && edges_ - error_edge_ <= 50u) --protocol_errors;
    error_pending_ = false, state_ = State::RESET, need_dpidr_ = true, ++line_resets,
    dp_.LineReset();
  }
  void DecodeHeader()
  {
    const bool start = header_ & 1u, ap = (header_ >> 1) & 1u, rnw = (header_ >> 2) & 1u;
    const uint8_t a32 = (header_ >> 3) & 3u;
    const bool parity = (header_ >> 5) & 1u, stop = (header_ >> 6) & 1u,
               park = (header_ >> 7) & 1u;
    state_ = State::TURN_TO_TARGET, turn_left_ = dp_.Turnaround(), rnw_ = rnw;
    respond_ = dummy_ = false;
    if (!start || stop || !park || parity != (ap ^ rnw ^ (a32 & 1u) ^ (a32 >> 1)))
    {
      if (!window_) ++protocol_errors, error_edge_ = edges_, error_pending_ = true;
      state_ = State::LOCKOUT;
      return;
    }
    if (disconnected || (need_dpidr_ && !(!ap && rnw && a32 == 0))) return;
    rdata_ = 0, ack_ = dp_.Header(ap, rnw, a32, rdata_);
    if (need_dpidr_ && ack_ == Ack::OK) need_dpidr_ = false;
    respond_ = true;
  }
  void SendData()
  {
    if (dummy_ && count_ <= 32)
    {
      ++count_;
      return;
    }
    if (count_ < 32) return (Drive(((rdata_ >> count_) & 1u) != 0u), ++count_, void());
    if (count_ == 32)
      return (Drive(EvenParity32(rdata_) != dp_.BadParity()), ++count_, void());
    state_ = State::TURN_TO_HOST, turn_left_ = dp_.Turnaround();
  }

  DebugPort& dp_;
  bool swd_;
  State state_ = State::LOCKOUT;
  bool host_driving_ = true, host_level_ = true, target_driving_ = false,
       target_bit_ = false;
  unsigned ones_ = 0, header_bits_ = 0, count_ = 0, turn_left_ = 1, window_bits_ = 0;
  uint32_t edges_ = 0, error_edge_ = 0, rdata_ = 0, wdata_ = 0;
  bool error_pending_ = false, window_ = false, rnw_ = false, respond_ = false,
       need_dpidr_ = true, dummy_ = false;
  uint16_t window_value_ = 0;
  uint8_t header_ = 0;
  Ack ack_ = Ack::OK;
};

struct Target
{
  TargetMemory memory;
  DebugPort dp{memory};
  WireTarget wire{dp};
};

/// `Debug::Swd` 仿真探针 / `Debug::Swd` waveform-level simulator
class SimSwd : public Swd
{
 public:
  explicit SimSwd(WireTarget& wire) : wire_(wire) {}
  ErrorCode SetClockHz(uint32_t hz) override { return (clock_hz = hz, ErrorCode::OK); }
  void Close() override {}
  ErrorCode LineReset() override
  {
    for (int i = 0; i < 64; ++i) WriteBit(true);
    return ErrorCode::OK;
  }
  ErrorCode EnterSwd() override
  {
    return (LineReset(), WriteByte(0x9E), WriteByte(0xE7), LineReset(), WriteByte(0),
            ErrorCode::OK);
  }

  ErrorCode Transfer(const SwdProtocol::Request& req,
                     SwdProtocol::Response& resp) override
  {
    const bool ap = req.port == SwdProtocol::Port::AP;
    const uint8_t a2 = req.addr2b & 1u, a3 = (req.addr2b >> 1) & 1u;
    const uint8_t par = (ap ^ req.rnw ^ a2 ^ a3) & 1u;
    WriteByte(static_cast<uint8_t>(1u | (ap << 1) | (req.rnw << 2) | (a2 << 3) |
                                   (a3 << 4) | (par << 5) | (1u << 7)));
    for (unsigned i = 0; i < turnaround; ++i) TurnToTarget();
    uint8_t ack = 0;
    for (int i = 0; i < 3; ++i) ack |= static_cast<uint8_t>(ReadBit()) << i;
    resp.ack = ack == 1   ? SwdProtocol::Ack::OK
               : ack == 2 ? SwdProtocol::Ack::WAIT
               : ack == 4 ? SwdProtocol::Ack::FAULT
               : ack == 0 ? SwdProtocol::Ack::NO_ACK
                          : SwdProtocol::Ack::PROTOCOL;
    resp.rdata = 0, resp.parity_ok = true;
    if (resp.ack != SwdProtocol::Ack::OK)
    {
      const bool phase = data_phase && (resp.ack == SwdProtocol::Ack::WAIT ||
                                        resp.ack == SwdProtocol::Ack::FAULT);
      if (phase && req.rnw)
        for (int i = 0; i < 33; ++i) (void)ReadBit();
      TurnToHost();
      if (phase && !req.rnw)
        for (int i = 0; i < 33; ++i) WriteBit(false);
      return ErrorCode::OK;
    }
    if (req.rnw)
    {
      uint32_t data = 0;
      for (int i = 0; i < 32; ++i) data |= static_cast<uint32_t>(ReadBit()) << i;
      resp.rdata = data, resp.parity_ok = ReadBit() == EvenParity32(data), TurnToHost();
    }
    else
    {
      TurnToHost();
      for (int i = 0; i < 32; ++i) WriteBit(((req.wdata >> i) & 1u) != 0u);
      WriteBit(EvenParity32(req.wdata) != corrupt_write_parity);
    }
    return ErrorCode::OK;
  }

  void IdleClocks(uint32_t cycles) override
  {
    for (uint32_t i = 0; i < cycles; ++i) WriteBit(false);
  }
  ErrorCode SeqWriteBits(uint32_t cycles, const uint8_t* data) override
  {
    for (uint32_t i = 0; i < cycles; ++i) WriteBit(((data[i / 8] >> (i % 8)) & 1u) != 0u);
    return ErrorCode::OK;
  }
  ErrorCode SeqReadBits(uint32_t cycles, uint8_t* out) override
  {
    std::memset(out, 0, (cycles + 7) / 8), wire_.SetHostDriving(false);
    for (uint32_t i = 0; i < cycles; ++i)
      if (ReadBit()) out[i / 8] = static_cast<uint8_t>(out[i / 8] | (1u << (i % 8)));
    return ErrorCode::OK;
  }

  uint32_t clock_hz = 0;
  bool corrupt_write_parity = false, data_phase = false;
  unsigned turnaround = 1;

 private:
  void WriteBit(bool bit)
  {
    wire_.SetHostDriving(true), wire_.SetHostLevel(bit), wire_.Rising();
  }
  void WriteByte(uint8_t b)
  {
    for (int i = 0; i < 8; ++i) WriteBit(((b >> i) & 1u) != 0u);
  }
  bool ReadBit()
  {
    const bool bit = wire_.Line();
    return (wire_.Rising(), bit);
  }
  void TurnToTarget() { wire_.SetHostDriving(false), wire_.Rising(); }
  void TurnToHost()
  {
    wire_.SetHostDriving(false);
    for (unsigned i = 0; i < turnaround; ++i) wire_.Rising();
    wire_.SetHostDriving(true);
  }
  WireTarget& wire_;
};

/// 仿真 GPIO 公共桩 / Shared simulated GPIO stub
class SimGpioStub : public GPIO
{
 public:
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
};

class SimSwclkPin : public SimGpioStub
{
 public:
  explicit SimSwclkPin(WireTarget& wire) : wire_(wire) {}
  bool Read() override { return level_; }
  void Write(bool v) override
  {
    if (v && !level_) wire_.Rising();
    level_ = v;
  }

 private:
  WireTarget& wire_;
  bool level_ = false;
};

class SimSwdioPin : public GPIO
{
 public:
  explicit SimSwdioPin(WireTarget& wire) : wire_(wire) {}
  bool Read() override { return wire_.Line(); }
  void Write(bool value) override { wire_.SetHostLevel(value); }
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration cfg) override
  {
    return (wire_.SetHostDriving(cfg.direction != Direction::INPUT), ErrorCode::OK);
  }

 private:
  WireTarget& wire_;
};
}  // namespace LibXR::Debug::Sim
