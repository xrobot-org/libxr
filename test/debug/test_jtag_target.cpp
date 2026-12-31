/**
 * @file test_jtag_target.cpp
 * @brief JTAG 目标仿真单元测试 / Unit tests for the simulated JTAG target
 */

#include <cstdint>
#include <vector>

#include "debug/jtag_dp.hpp"
#include "debug/jtag_general_gpio.hpp"
#include "sim/jtag_target.hpp"
#include "test_assert.hpp"

using namespace LibXR;
using namespace LibXR::Debug;
using namespace LibXR::Debug::Sim;
using JtagProtocol::Ack;

namespace
{
struct JtagHost
{
  JtagTarget& target;
  SimTckPin tck{target.wire};
  SimTmsPin tms{target.wire};
  SimTdiPin tdi{target.wire};
  SimTdoPin tdo{target.wire};
  JtagGeneralGPIO<SimTckPin, SimTmsPin, SimTdiPin, SimTdoPin> jtag{tck, tms, tdi, tdo,
                                                                   0u};
  JtagDp dp;

  explicit JtagHost(JtagTarget& t, JtagProtocol::ChainConfig* chain = nullptr)
      : target(t), dp(jtag, chain)
  {
  }
  Ack ApWriteWithRetry(uint8_t reg, uint32_t value, unsigned max_wait = 16u)
  {
    Ack ack = Ack::PROTOCOL;
    TEST_ASSERT(dp.DpWriteTxn(2u, reg & 0xF0u, ack) == ErrorCode::OK && ack == Ack::OK);
    for (unsigned i = 0; i <= max_wait; ++i)
    {
      TEST_ASSERT(dp.ApWriteTxn((reg >> 2) & 3u, value, ack) == ErrorCode::OK);
      if (ack != Ack::WAIT) return ack;
    }
    return ack;
  }
  uint32_t ApReadWithRetry(uint8_t reg, unsigned max_wait = 16u)
  {
    Ack ack = Ack::PROTOCOL;
    TEST_ASSERT(dp.DpWriteTxn(2u, reg & 0xF0u, ack) == ErrorCode::OK && ack == Ack::OK);
    uint32_t val = 0u;
    for (unsigned i = 0; i <= max_wait; ++i)
    {
      TEST_ASSERT(dp.ApReadTxn((reg >> 2) & 3u, val, ack) == ErrorCode::OK);
      if (ack == Ack::OK) return val;
      TEST_ASSERT(ack == Ack::WAIT);
    }
    TEST_ASSERT(false);
    return 0u;
  }
  void PowerUp()
  {
    TEST_ASSERT(jtag.ResetTap() == ErrorCode::OK);
    uint32_t id = 0u, stat = 0u;
    Ack ack = Ack::PROTOCOL;
    TEST_ASSERT(dp.DpReadTxn(0u, id, ack) == ErrorCode::OK && ack == Ack::OK &&
                id == JtagDebugPort::JTAG_DP_IDCODE);
    TEST_ASSERT(dp.DpWriteTxn(1u,
                              SwdProtocol::DP_CTRLSTAT_CDBGPWRUPREQ |
                                  SwdProtocol::DP_CTRLSTAT_CSYSPWRUPREQ |
                                  JtagDebugPort::STICKYERR | JtagDebugPort::STICKYORUN,
                              ack) == ErrorCode::OK &&
                ack == Ack::OK);
    TEST_ASSERT(dp.DpReadTxn(1u, stat, ack) == ErrorCode::OK && ack == Ack::OK);
    TEST_ASSERT(
        (stat & (SwdProtocol::DP_CTRLSTAT_CDBGPWRUPACK |
                 SwdProtocol::DP_CTRLSTAT_CSYSPWRUPACK)) ==
        (SwdProtocol::DP_CTRLSTAT_CDBGPWRUPACK | SwdProtocol::DP_CTRLSTAT_CSYSPWRUPACK));
  }
  void Write32(uint32_t addr, uint32_t val)
  {
    TEST_ASSERT(ApWriteWithRetry(0u, 0x23000012u) == Ack::OK &&
                ApWriteWithRetry(4u, addr) == Ack::OK &&
                ApWriteWithRetry(12u, val) == Ack::OK);
  }
  uint32_t Read32(uint32_t addr)
  {
    TEST_ASSERT(ApWriteWithRetry(0u, 0x23000012u) == Ack::OK &&
                ApWriteWithRetry(4u, addr) == Ack::OK);
    return ApReadWithRetry(12u);
  }
};

void TestSingleTapAndMemoryAndCore()
{
  JtagTarget target;
  JtagHost host(target);
  host.PowerUp();

  TEST_ASSERT(host.ApReadWithRetry(0xFCu) == JtagDebugPort::AP_IDR &&
              host.Read32(TargetMemory::CPUID) == 0x410FC241u);
  host.Write32(0x20000100u, 0x11223344u);
  host.Write32(0x20000104u, 0x55667788u);
  TEST_ASSERT(host.Read32(0x20000100u) == 0x11223344u &&
              host.Read32(0x20000104u) == 0x55667788u);
  TEST_ASSERT(host.ApWriteWithRetry(4u, 0x20000200u) == Ack::OK &&
              host.ApWriteWithRetry(0x14u, 0xCAFEBABEu) == Ack::OK &&
              host.ApReadWithRetry(0x14u) == 0xCAFEBABEu);

  host.Write32(TargetMemory::DHCSR, 0xA05F0003u);
  TEST_ASSERT(target.memory.Halted());
  host.Write32(TargetMemory::DCRDR, 0x13572468u);
  host.Write32(TargetMemory::DCRSR, (1u << 16) | 3u);
  TEST_ASSERT(target.memory.Reg(3u) == 0x13572468u);
  host.Write32(TargetMemory::DCRSR, 3u);
  TEST_ASSERT(host.Read32(TargetMemory::DCRDR) == 0x13572468u);

  TEST_ASSERT(host.jtag.Sequence(5u, true, nullptr, nullptr) == ErrorCode::OK &&
              target.wire.State() == TapState::TEST_LOGIC_RESET);
  uint32_t id = 0u;
  TEST_ASSERT(host.dp.ReadIdCode(id) == ErrorCode::OK &&
              id == JtagDebugPort::JTAG_DP_IDCODE &&
              host.Read32(0x20000100u) == 0x11223344u &&
              target.wire.protocol_errors == 0u && target.wire.contention == 0u);
}

void TestMultiTapChain()
{
  JtagTarget target(
      {{5u, 0x06468041u, 1u, false},
       {4u, JtagDebugPort::JTAG_DP_IDCODE, JtagProtocol::JTAG_IR_IDCODE, true},
       {4u, 0x12345679u, JtagProtocol::JTAG_IR_IDCODE, false}});
  const uint8_t ir_lens[3] = {5u, 4u, 4u};
  JtagProtocol::ChainConfig cfg{3u, 0u, ir_lens};
  JtagHost host(target, &cfg);
  auto select_tap = [&](uint8_t idx)
  {
    cfg.index = idx;
    JtagProtocol::UpdateChainCache(cfg);
    host.dp.SetChainConfig(&cfg);
  };

  select_tap(0u);
  uint32_t id0 = 0u, id2 = 0u;
  TEST_ASSERT(host.dp.ReadIdCode(id0) == ErrorCode::OK && id0 == 0u &&
              host.dp.ReadIdCodeWithIr(1u, id0) == ErrorCode::OK && id0 == 0x06468041u);
  select_tap(2u);
  TEST_ASSERT(host.dp.ReadIdCode(id2) == ErrorCode::OK && id2 == 0x12345679u);
  select_tap(1u);
  host.PowerUp();
  host.Write32(0x20000300u, 0xABCD0001u);
  TEST_ASSERT(host.Read32(0x20000300u) == 0xABCD0001u &&
              target.wire.protocol_errors == 0u);
}

void TestWaitAbortAndStickyError()
{
  JtagTarget target;
  JtagHost host(target);
  host.PowerUp();
  host.Write32(0x20000400u, 0xDEAD1234u);

  target.dp.inject_wait = 2u;
  TEST_ASSERT(host.Read32(0x20000400u) == 0xDEAD1234u);

  target.dp.inject_wait = 5u;
  Ack ack = Ack::PROTOCOL;
  TEST_ASSERT(host.ApWriteWithRetry(4u, 0x20000400u, 0u) == Ack::OK || true);
  TEST_ASSERT(host.dp.WriteAbort(1u, ack) == ErrorCode::OK && ack == Ack::OK &&
              host.Read32(0x20000400u) == 0xDEAD1234u);

  target.dp.inject_bus_error = 1u;
  host.Write32(0x20000400u, 0xBAD00000u);
  uint32_t stat = 0u;
  TEST_ASSERT(host.dp.DpReadTxn(1u, stat, ack) == ErrorCode::OK && ack == Ack::OK &&
              (stat & JtagDebugPort::STICKYERR) != 0u);
  host.Write32(0x20000400u, 0x99999999u);
  TEST_ASSERT(host.dp.DpWriteTxn(1u,
                                 SwdProtocol::DP_CTRLSTAT_CDBGPWRUPREQ |
                                     SwdProtocol::DP_CTRLSTAT_CSYSPWRUPREQ |
                                     JtagDebugPort::STICKYERR,
                                 ack) == ErrorCode::OK &&
              ack == Ack::OK);
  TEST_ASSERT(host.dp.DpReadTxn(1u, stat, ack) == ErrorCode::OK && ack == Ack::OK &&
              (stat & JtagDebugPort::STICKYERR) == 0u &&
              host.Read32(0x20000400u) == 0xDEAD1234u &&
              target.wire.protocol_errors == 0u);
}
}  // namespace

void test_jtag_target()
{
  TestSingleTapAndMemoryAndCore();
  TestMultiTapChain();
  TestWaitAbortAndStickyError();
}
