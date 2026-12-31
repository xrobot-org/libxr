/**
 * @file test_swd_target.cpp
 * @brief SWD 目标仿真单元测试 / Unit tests for the simulated SWD target
 */

#include <cstdio>
#include <functional>

#include "debug/swd_general_gpio.hpp"
#include "sim/swd_target.hpp"
#include "test_assert.hpp"

using namespace LibXR;
using namespace LibXR::Debug;
using namespace LibXR::Debug::Sim;
using SwdProtocol::Ack;

namespace
{
struct Adi
{
  Swd& swd;
  Ack Dp(bool rnw, uint8_t a32, uint32_t& data)
  {
    SwdProtocol::Response r;
    TEST_ASSERT(swd.Transfer({SwdProtocol::Port::DP, rnw, a32, data}, r) ==
                ErrorCode::OK);
    if (rnw) data = r.rdata;
    if (r.ack == Ack::OK && rnw) TEST_ASSERT(r.parity_ok);
    return r.ack;
  }
  Ack Ap(bool rnw, uint8_t a32, uint32_t& data)
  {
    SwdProtocol::Response r;
    TEST_ASSERT(swd.Transfer({SwdProtocol::Port::AP, rnw, a32, data}, r) ==
                ErrorCode::OK);
    if (rnw) data = r.rdata;
    return r.ack;
  }
  uint32_t DpRead(uint8_t a32)
  {
    uint32_t v = 0;
    TEST_ASSERT(Dp(true, a32, v) == Ack::OK);
    return v;
  }
  void DpWrite(uint8_t a32, uint32_t v) { TEST_ASSERT(Dp(false, a32, v) == Ack::OK); }
  void ApWrite(uint8_t reg, uint32_t v)
  {
    DpWrite(2, reg & 0xF0u);
    TEST_ASSERT(Ap(false, (reg >> 2) & 3u, v) == Ack::OK);
  }
  uint32_t ApRead(uint8_t reg)
  {
    uint32_t v = 0;
    DpWrite(2, reg & 0xF0u);
    TEST_ASSERT(Ap(true, (reg >> 2) & 3u, v) == Ack::OK);
    return DpRead(3);
  }
  void Connect()
  {
    TEST_ASSERT(swd.EnterSwd() == ErrorCode::OK && DpRead(0) == DebugPort::DPIDR);
    DpWrite(0, 0x1E), DpWrite(1, 0x50000000u);
    TEST_ASSERT((DpRead(1) & 0xA0000000u) == 0xA0000000u);
  }
  void Write32(uint32_t a, uint32_t v)
  {
    ApWrite(0, 0x23000012u), ApWrite(4, a), ApWrite(12, v);
  }
  uint32_t Read32(uint32_t a)
  {
    return (ApWrite(0, 0x23000012u), ApWrite(4, a), ApRead(12));
  }
};

void ForEachConnection(const std::function<void(Target&, Swd&)>& body,
                       bool sim_only = false)
{
  {
    Target t;
    SimSwd swd(t.wire);
    body(t, swd);
    TEST_ASSERT(t.wire.contention == 0);
  }
  if (sim_only) return;
  Target t;
  SimSwclkPin swclk(t.wire);
  SimSwdioPin swdio(t.wire);
  SwdGeneralGPIO<SimSwclkPin, SimSwdioPin> swd(swclk, swdio, 0u, SwdGpioTiming{},
                                               1'000'000u);
  body(t, swd);
  TEST_ASSERT(t.wire.contention == 0);
}

void SetWireConfig(Swd& swd, uint8_t turn, bool dp)
{
  if (auto* s = dynamic_cast<SimSwd*>(&swd))
  {
    s->turnaround = turn, s->data_phase = dp;
    return;
  }
  TEST_ASSERT(turn == 1U && !dp);
}

void TestSwitchAndResetSequence()
{
  ForEachConnection(
      [](Target& t, Swd& swd)
      {
        Adi adi{swd};
        uint32_t v = 0;
        TEST_ASSERT(swd.LineReset() == ErrorCode::OK && adi.Dp(true, 0, v) != Ack::OK &&
                    !t.wire.SwdSelected());
        adi.Connect();
        TEST_ASSERT(t.wire.SwdSelected() && t.wire.protocol_errors == 0);
        adi.Connect();
        TEST_ASSERT(swd.LineReset() == ErrorCode::OK);
        swd.IdleClocks(2);
        TEST_ASSERT(adi.Dp(true, 1, v) == Ack::PROTOCOL &&
                    adi.DpRead(0) == DebugPort::DPIDR);
        TEST_ASSERT(adi.Dp(true, 1, v) == Ack::OK && t.wire.protocol_errors == 0);
      });
}

void TestMemApWordsAndLanes()
{
  ForEachConnection(
      [](Target& t, Swd& swd)
      {
        Adi adi{swd};
        adi.Connect(), adi.Write32(0x20000000u, 0x12345678u), swd.IdleClocks(4);
        TEST_ASSERT(adi.Read32(0x20000000u) == 0x12345678u);
        adi.ApWrite(0, 0x23000012u), adi.ApWrite(4, 0x20000FF8u);
        for (uint32_t i = 0; i < 4; ++i)
        {
          uint32_t v = 0xA0000000u + i;
          TEST_ASSERT(adi.Ap(false, 3, v) == Ack::OK);
          swd.IdleClocks(1);
        }
        TEST_ASSERT(t.dp.Tar() == 0x20000008u && adi.Read32(0x20000FF8u) == 0xA0000000u &&
                    adi.Read32(0x20000FFCu) == 0xA0000001u &&
                    adi.Read32(0x20000000u) == 0xA0000002u);
        adi.ApWrite(4, 0x20000FF8u);
        uint32_t a = 0, b = 0;
        TEST_ASSERT(adi.Ap(true, 3, a) == Ack::OK && adi.Ap(true, 3, b) == Ack::OK &&
                    b == 0xA0000000u && adi.DpRead(3) == 0xA0000001u);

        adi.Write32(0x20000010u, 0);
        adi.ApWrite(0, 0x23000010u), adi.ApWrite(4, 0x20000011u),
            adi.ApWrite(12, 0x0000AB00u);
        adi.ApWrite(0, 0x23000011u), adi.ApWrite(4, 0x20000012u),
            adi.ApWrite(12, 0xCDEF0000u);
        TEST_ASSERT(adi.Read32(0x20000010u) == 0xCDEFAB00u);
        adi.ApWrite(0, 0x23000010u), adi.ApWrite(4, 0x20000013u);
        TEST_ASSERT(adi.ApRead(12) == 0xCD000000u);
      });
}

void TestErrorsWaitAndDisconnect()
{
  ForEachConnection(
      [](Target& t, Swd& swd)
      {
        Adi adi{swd};
        adi.Connect(), adi.ApWrite(0, 0x23000012u), adi.ApWrite(4, 0x40000000u);
        uint32_t v = 0;
        TEST_ASSERT(adi.Ap(true, 3, v) == Ack::OK && adi.Dp(true, 3, v) == Ack::FAULT &&
                    (adi.DpRead(1) & DebugPort::STICKYERR) != 0u &&
                    adi.Dp(false, 2, v) == Ack::FAULT);
        adi.DpWrite(0, SwdProtocol::DP_ABORT_STKERRCLR);
        TEST_ASSERT((adi.DpRead(1) & DebugPort::STICKYERR) == 0u &&
                    adi.Read32(0x20000000u) == 0u);
        adi.ApWrite(4, 0x08000000u), v = 1;
        TEST_ASSERT(adi.Ap(false, 3, v) == Ack::OK &&
                    (adi.DpRead(1) & DebugPort::STICKYERR) != 0u);
        adi.DpWrite(0, SwdProtocol::DP_ABORT_STKERRCLR);

        adi.Write32(0x20000020u, 0xCAFEF00Du), adi.ApWrite(4, 0x20000020u),
            t.dp.inject_wait = 3;
        int waits = 0;
        Ack ack;
        while ((ack = adi.Ap(true, 3, v)) == Ack::WAIT) ++waits;
        TEST_ASSERT(ack == Ack::OK && waits == 3 && adi.DpRead(3) == 0xCAFEF00Du);

        t.dp.inject_bad_parity = 1;
        SwdProtocol::Response r;
        TEST_ASSERT(swd.Transfer({SwdProtocol::Port::DP, true, 0, 0}, r) ==
                        ErrorCode::OK &&
                    r.ack == Ack::OK && !r.parity_ok && r.rdata == DebugPort::DPIDR);
        t.wire.disconnected = true;
        TEST_ASSERT(swd.Transfer({SwdProtocol::Port::DP, true, 0, 0}, r) ==
                        ErrorCode::OK &&
                    r.ack == Ack::PROTOCOL);
        t.wire.disconnected = false, adi.Connect();
      });
}

void TestOverrunTurnaroundAndWriteParity()
{
  for (const bool dp : {true, false})
    ForEachConnection(
        [&](Target& t, Swd& swd)
        {
          Adi adi{swd};
          adi.Connect(), adi.Write32(0x20000040u, 0x5A5A5A5Au),
              adi.DpWrite(1, 0x50000001u);
          SetWireConfig(swd, 1, dp), adi.ApWrite(4, 0x20000040u), t.dp.inject_wait = 1;
          uint32_t v = 0;
          TEST_ASSERT(adi.Ap(true, 3, v) == Ack::WAIT);
          if (!dp)
          {
            SwdProtocol::Response r;
            TEST_ASSERT(swd.Transfer({SwdProtocol::Port::DP, true, 1, 0}, r) ==
                            ErrorCode::OK &&
                        r.ack != Ack::OK);
            return;
          }
          TEST_ASSERT((adi.DpRead(1) & DebugPort::STICKYORUN) != 0u);
          adi.DpWrite(0, SwdProtocol::DP_ABORT_ORUNERRCLR);
          TEST_ASSERT(adi.Ap(true, 3, v) == Ack::OK && adi.DpRead(3) == 0x5A5A5A5Au);
          t.dp.inject_wait = 1, v = 0x12345678u;
          TEST_ASSERT(adi.Ap(false, 3, v) == Ack::WAIT);
          adi.DpWrite(0, SwdProtocol::DP_ABORT_ORUNERRCLR);
          TEST_ASSERT(adi.Ap(false, 3, v) == Ack::OK &&
                      adi.Read32(0x20000044u) == 0x12345678u &&
                      t.wire.protocol_errors == 0);
        },
        dp);

  for (const uint8_t turn : {2, 3, 4})
  {
    Target t;
    SimSwd swd(t.wire);
    Adi adi{swd};
    adi.Connect(), adi.DpWrite(2, 1u),
        adi.DpWrite(1, static_cast<uint32_t>(turn - 1u) << 8);
    SetWireConfig(swd, turn, true);
    TEST_ASSERT(adi.DpRead(1) == ((static_cast<uint32_t>(turn - 1u) << 8) | 0x40u));
    adi.DpWrite(2, 0u), adi.Write32(0x20000050u, 0xA5A5C3C3u);
    TEST_ASSERT(adi.Read32(0x20000050u) == 0xA5A5C3C3u);
    adi.DpWrite(1, 0x50000001u), t.dp.inject_wait = 1;
    uint32_t v = 0;
    TEST_ASSERT(adi.Ap(true, 3, v) == Ack::WAIT);
    adi.DpWrite(0, SwdProtocol::DP_ABORT_ORUNERRCLR);
    t.dp.inject_wait = 1, v = 0x0F0F0F0Fu;
    TEST_ASSERT(adi.Ap(false, 3, v) == Ack::WAIT);
    adi.DpWrite(0, SwdProtocol::DP_ABORT_ORUNERRCLR);
    TEST_ASSERT(adi.Read32(0x20000050u) == 0xA5A5C3C3u && t.wire.protocol_errors == 0);
    SetWireConfig(swd, 1, true);
    uint32_t id = 0;
    TEST_ASSERT(adi.Dp(true, 0, id) != Ack::OK || id != DebugPort::DPIDR);
  }

  Target t;
  SimSwd swd(t.wire);
  Adi adi{swd};
  adi.Connect(), adi.Write32(0x20000030u, 0x11111111u), adi.ApWrite(4, 0x20000030u);
  swd.corrupt_write_parity = true;
  uint32_t v = 0x22222222u;
  TEST_ASSERT(adi.Ap(false, 3, v) == Ack::OK);
  swd.corrupt_write_parity = false;
  TEST_ASSERT((adi.DpRead(1) & DebugPort::WDATAERR) != 0u &&
              adi.Ap(true, 3, v) == Ack::FAULT);
  adi.DpWrite(0, SwdProtocol::DP_ABORT_WDERRCLR);
  TEST_ASSERT(adi.Read32(0x20000030u) == 0x11111111u);
}

void TestRomTableAndCoreDebug()
{
  Target t;
  SimSwd swd(t.wire);
  Adi adi{swd};
  adi.Connect();
  TEST_ASSERT(adi.ApRead(0xFC) == DebugPort::AP_IDR);
  const uint32_t base = adi.ApRead(0xF8) & ~0xFFFu, entry = adi.Read32(base),
                 scs = base + (entry & ~0xFFFu);
  TEST_ASSERT(base == TargetMemory::ROM_TABLE && (entry & 3u) == 3u &&
              scs == TargetMemory::SCS_BASE && adi.Read32(scs + 0xFF0u) == 0x0Du &&
              adi.Read32(scs + 0xFF4u) == 0xE0u && adi.Read32(scs + 0xFFCu) == 0xB1u &&
              adi.Read32(base + 0xFF4u) == 0x10u &&
              adi.Read32(TargetMemory::CPUID) == 0x410FC241u);
  adi.Write32(TargetMemory::DHCSR, 0xA05F0003u);
  const uint32_t dhcsr = adi.Read32(TargetMemory::DHCSR);
  TEST_ASSERT((dhcsr & (1u << 17)) != 0u && (dhcsr & (1u << 16)) != 0u);
  adi.Write32(TargetMemory::DCRDR, 0x55AA55AAu),
      adi.Write32(TargetMemory::DCRSR, (1u << 16) | 3u);
  adi.Write32(TargetMemory::DCRDR, 0), adi.Write32(TargetMemory::DCRSR, 3u);
  TEST_ASSERT(adi.Read32(TargetMemory::DCRDR) == 0x55AA55AAu);
  adi.Write32(TargetMemory::DEMCR, 1u), adi.Write32(TargetMemory::AIRCR, 0x05FA0004u);
  TEST_ASSERT(t.memory.resets == 2 && t.memory.Halted() &&
              (adi.Read32(TargetMemory::DHCSR) & (1u << 25)) != 0u &&
              (adi.Read32(TargetMemory::DHCSR) & (1u << 25)) == 0u &&
              t.memory.Reg(3) == 0u);
  adi.Write32(TargetMemory::DHCSR, 0xA05F0001u);
  TEST_ASSERT((adi.Read32(TargetMemory::DHCSR) & (1u << 17)) == 0u);
}
}  // namespace

void test_swd_target()
{
  TestSwitchAndResetSequence();
  TestMemApWordsAndLanes();
  TestErrorsWaitAndDisconnect();
  TestOverrunTurnaroundAndWriteParity();
  TestRomTableAndCoreDebug();
  std::puts("swd target: ADIv5 SW-DP and MEM-AP simulation");
}
