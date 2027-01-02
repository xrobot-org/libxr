/**
 * @file jtag_target.hpp
 * @brief 引脚级 JTAG 目标仿真：IEEE 1149.1 TAP + 多 TAP 菊花链 + ADIv5 JTAG-DP /
 *        Pin-level JTAG target simulation: IEEE 1149.1 TAP, multi-TAP chain and JTAG-DP
 */

#pragma once

#include <cstdint>
#include <vector>

#include "debug/jtag.hpp"
#include "debug/jtag_protocol.hpp"
#include "debug/swd_protocol.hpp"
#include "gpio.hpp"
#include "swd_target.hpp"

namespace LibXR::Debug::Sim
{
/// ADIv5 JTAG-DP 与一个 AHB-AP / ADIv5 JTAG-DP with one AHB-AP
class JtagDebugPort : public AhbApPortBase
{
 public:
  static constexpr uint32_t JTAG_DP_IDCODE = 0x4BA00477u;
  static constexpr uint8_t RAW_ACK_WAIT = 1u, RAW_ACK_OK_FAULT = 2u;
  using AhbApPortBase::AhbApPortBase;

  void ResetTapState()
  {
    captured_wait_ = read_ok_ = false, next_raw_ack_ = RAW_ACK_OK_FAULT;
    pending_rdata_ = queued_rdata_ = 0u;
  }
  uint64_t CaptureAcc()
  {
    captured_wait_ = (next_raw_ack_ == RAW_ACK_WAIT);
    if (captured_wait_ && OverrunDetect()) sticky_ |= STICKYORUN;
    return (static_cast<uint64_t>(pending_rdata_) << 3) | (next_raw_ack_ & 7u);
  }
  void UpdateAbort(uint64_t dr_bits)
  {
    if ((static_cast<uint32_t>(dr_bits >> 3) & 1u) != 0u)
      inject_wait = 0u, captured_wait_ = false, next_raw_ack_ = RAW_ACK_OK_FAULT,
      pending_rdata_ = queued_rdata_;
  }
  void UpdateAcc(bool ap, uint64_t dr_bits)
  {
    const bool rnw = (dr_bits & 1u) != 0u;
    const uint8_t a32 = static_cast<uint8_t>((dr_bits >> 1) & 3u);
    const uint32_t wdata = static_cast<uint32_t>(dr_bits >> 3);
    if (captured_wait_)
    {
      captured_wait_ = false;
      if (!ap && !rnw && a32 == 1u)
        ApplyCtrlStatWrite(wdata, STICKYORUN | STICKYCMP | STICKYERR);
      if (inject_wait > 0u) --inject_wait;
      if (inject_wait == 0u)
        next_raw_ack_ = RAW_ACK_OK_FAULT, pending_rdata_ = queued_rdata_;
      return;
    }

    uint32_t result_data = pending_rdata_;
    if (!ap)
    {
      if (!rnw)
      {
        if (a32 == 1u)
          ApplyCtrlStatWrite(wdata, STICKYORUN | STICKYCMP | STICKYERR);
        else if (a32 == 2u)
          select_ = wdata, read_ok_ = true;
      }
      else if (a32 <= 2u)
        result_data = a32 == 0 ? 0u : a32 == 1 ? CtrlStat() : select_, read_ok_ = true;
    }
    else if ((sticky_ & (STICKYERR | STICKYORUN | STICKYCMP)) == 0u)
    {
      if (wait_every != 0u && ((++ap_accesses_ % wait_every) == 0u))
        inject_wait += wait_burst;
      if (rnw)
        read_ok_ = ApRead(a32, result_data);
      else
        ApWrite(a32, wdata), result_data = 0u;
    }
    else
      read_ok_ = false, result_data = 0u;

    queued_rdata_ = result_data;
    if (inject_wait != 0u)
      pending_rdata_ = 0u, next_raw_ack_ = RAW_ACK_WAIT;
    else
      pending_rdata_ = result_data, next_raw_ack_ = RAW_ACK_OK_FAULT;
  }

 private:
  uint32_t pending_rdata_ = 0u, queued_rdata_ = 0u;
  uint8_t next_raw_ack_ = RAW_ACK_OK_FAULT;
  bool captured_wait_ = false;
};

struct JtagTapSpec
{
  uint8_t ir_len = 4u;
  uint32_t idcode = JtagDebugPort::JTAG_DP_IDCODE,
           idcode_ir = JtagProtocol::JTAG_IR_IDCODE;
  bool has_dp = true;
};

/// IEEE 1149.1 线协议目标端（支持多 TAP 菊花链）/ Pin-level JTAG chain target
class JtagWireTarget
{
 public:
  JtagWireTarget(JtagDebugPort& dp, std::vector<JtagTapSpec> specs) : dp_(dp)
  {
    if (specs.empty()) specs.push_back(JtagTapSpec{});
    taps_.reserve(specs.size());
    for (const JtagTapSpec& s : specs)
      taps_.push_back({s, s.ir_len >= 32u ? UINT32_MAX : ((1u << s.ir_len) - 1u),
                       s.idcode_ir, 32u, 0u, s.has_dp ? &dp_ : nullptr});
  }

  bool disconnected = false;
  unsigned protocol_errors = 0u, line_resets = 0u, tck_rising_edges = 0u;
  const unsigned contention = 0u;
  void SetTms(bool v) { tms_ = v; }
  void SetTdi(bool v) { tdi_ = v; }
  void SetTck(bool v)
  {
    if (v && !tck_)
      tck_ = true, OnRisingEdge();
    else if (!v && tck_)
      tck_ = false, tdo_ = (state_ == TapState::SHIFT_IR || state_ == TapState::SHIFT_DR)
                               ? ((taps_[0].shift_reg & 1u) != 0u)
                               : false;
  }
  bool Tdo() const { return disconnected ? true : tdo_; }
  TapState State() const { return state_; }

 private:
  struct TapNode
  {
    JtagTapSpec spec{};
    uint32_t bypass_ir = 0xFu, ir = 0xEu, active_len = 32u;
    uint64_t shift_reg = 0u;
    JtagDebugPort* dp = nullptr;
  };

  static TapState NextState(TapState s, bool tms)
  {
    static constexpr TapState FSM[16][2] = {
        {TapState::RUN_TEST_IDLE, TapState::TEST_LOGIC_RESET},
        {TapState::RUN_TEST_IDLE, TapState::SELECT_DR_SCAN},
        {TapState::CAPTURE_DR, TapState::SELECT_IR_SCAN},
        {TapState::SHIFT_DR, TapState::EXIT1_DR},
        {TapState::SHIFT_DR, TapState::EXIT1_DR},
        {TapState::PAUSE_DR, TapState::UPDATE_DR},
        {TapState::PAUSE_DR, TapState::EXIT2_DR},
        {TapState::SHIFT_DR, TapState::UPDATE_DR},
        {TapState::RUN_TEST_IDLE, TapState::SELECT_DR_SCAN},
        {TapState::CAPTURE_IR, TapState::TEST_LOGIC_RESET},
        {TapState::SHIFT_IR, TapState::EXIT1_IR},
        {TapState::SHIFT_IR, TapState::EXIT1_IR},
        {TapState::PAUSE_IR, TapState::UPDATE_IR},
        {TapState::PAUSE_IR, TapState::EXIT2_IR},
        {TapState::SHIFT_IR, TapState::UPDATE_IR},
        {TapState::RUN_TEST_IDLE, TapState::SELECT_DR_SCAN},
    };
    return FSM[static_cast<size_t>(s)][tms ? 1u : 0u];
  }
  static uint64_t MaskBits(uint32_t b)
  {
    return b >= 64u ? UINT64_MAX : ((uint64_t{1} << b) - 1u);
  }

  void ShiftChain()
  {
    bool feed = tdi_;
    for (size_t idx = taps_.size(); idx > 0u; --idx)
    {
      TapNode& tap = taps_[idx - 1u];
      const bool out = (tap.shift_reg & 1u) != 0u;
      const uint32_t len = tap.active_len == 0u ? 1u : tap.active_len;
      tap.shift_reg = ((tap.shift_reg >> 1) | (feed ? (uint64_t{1} << (len - 1u)) : 0u)) &
                      MaskBits(len);
      feed = out;
    }
  }
  void OnCaptureIr()
  {
    shift_bits_ = 0u;
    for (TapNode& t : taps_)
      t.active_len = t.spec.ir_len, t.shift_reg = 1u & MaskBits(t.active_len);
  }
  void OnCaptureDr()
  {
    shift_bits_ = chain_dr_bits_ = 0u;
    for (TapNode& tap : taps_)
    {
      const uint32_t ir = tap.ir;
      if (ir == tap.spec.idcode_ir)
        tap.active_len = 32u, tap.shift_reg = tap.spec.idcode;
      else if (tap.dp != nullptr && ir == JtagProtocol::JTAG_IR_ABORT)
        tap.active_len = JtagProtocol::JTAG_DP_DR_LEN, tap.shift_reg = 0u;
      else if (tap.dp != nullptr &&
               (ir == JtagProtocol::JTAG_IR_DPACC || ir == JtagProtocol::JTAG_IR_APACC))
        tap.active_len = JtagProtocol::JTAG_DP_DR_LEN,
        tap.shift_reg = tap.dp->CaptureAcc();
      else
        tap.active_len = 1u, tap.shift_reg = 0u;
      chain_dr_bits_ += tap.active_len;
    }
  }
  void OnUpdateDr()
  {
    for (TapNode& tap : taps_)
    {
      if (tap.dp == nullptr) continue;
      const bool acc =
          tap.ir == JtagProtocol::JTAG_IR_DPACC || tap.ir == JtagProtocol::JTAG_IR_APACC;
      if (!acc && tap.ir != JtagProtocol::JTAG_IR_ABORT) continue;
      if (shift_bits_ != chain_dr_bits_)
        ++protocol_errors;
      else if (acc)
        tap.dp->UpdateAcc(tap.ir == JtagProtocol::JTAG_IR_APACC, tap.shift_reg);
      else
        tap.dp->UpdateAbort(tap.shift_reg);
    }
  }
  void OnRisingEdge()
  {
    ++tck_rising_edges;
    if (state_ == TapState::SHIFT_IR || state_ == TapState::SHIFT_DR)
      ShiftChain(), ++shift_bits_;
    const TapState next = NextState(state_, tms_);
    const bool entered_tlr = next == TapState::TEST_LOGIC_RESET && state_ != next;
    state_ = next;
    if (state_ == TapState::TEST_LOGIC_RESET && entered_tlr)
    {
      ++line_resets;
      for (TapNode& tap : taps_)
      {
        tap.ir = tap.spec.idcode_ir;
        if (tap.dp != nullptr) tap.dp->ResetTapState();
      }
    }
    else if (state_ == TapState::CAPTURE_IR)
      OnCaptureIr();
    else if (state_ == TapState::CAPTURE_DR)
      OnCaptureDr();
    else if (state_ == TapState::UPDATE_IR)
      for (TapNode& tap : taps_)
        tap.ir = static_cast<uint32_t>(tap.shift_reg & MaskBits(tap.spec.ir_len));
    else if (state_ == TapState::UPDATE_DR)
      OnUpdateDr();
  }

  JtagDebugPort& dp_;
  std::vector<TapNode> taps_;
  TapState state_ = TapState::TEST_LOGIC_RESET;
  bool tck_ = false, tms_ = true, tdi_ = false, tdo_ = false;
  uint32_t shift_bits_ = 0u, chain_dr_bits_ = 32u;
};

struct JtagTarget
{
  explicit JtagTarget(std::vector<JtagTapSpec> chain = {JtagTapSpec{}})
      : dp(memory), wire(dp, std::move(chain))
  {
  }
  TargetMemory memory;
  JtagDebugPort dp;
  JtagWireTarget wire;
};

template <void (JtagWireTarget::*Setter)(bool), bool InitLevel>
class SimJtagOutPin final : public SimGpioStub
{
 public:
  explicit SimJtagOutPin(JtagWireTarget& wire) : wire_(wire) {}
  bool Read() override { return level_; }
  void Write(bool v) override { level_ = v, (wire_.*Setter)(v); }

 private:
  JtagWireTarget& wire_;
  bool level_ = InitLevel;
};
using SimTckPin = SimJtagOutPin<&JtagWireTarget::SetTck, false>;
using SimTmsPin = SimJtagOutPin<&JtagWireTarget::SetTms, true>;
using SimTdiPin = SimJtagOutPin<&JtagWireTarget::SetTdi, false>;

class SimTdoPin final : public SimGpioStub
{
 public:
  explicit SimTdoPin(JtagWireTarget& wire) : wire_(wire) {}
  bool Read() override { return wire_.Tdo(); }
  void Write(bool) override {}

 private:
  JtagWireTarget& wire_;
};
}  // namespace LibXR::Debug::Sim
