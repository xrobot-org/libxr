/**
 * @file test_jtag_general_gpio.cpp
 * @brief JtagGeneralGPIO 主机测试 / Host tests for JtagGeneralGPIO
 */

#include <cstdint>
#include <functional>
#include <vector>

#include "debug/jtag_general_gpio.hpp"
#include "gpio.hpp"
#include "test_assert.hpp"

using namespace LibXR;

namespace
{
class RecordingPin : public GPIO
{
 public:
  bool Read() override { return level; }
  void Write(bool value) override
  {
    level = value;
    writes.push_back(value);
  }
  ErrorCode EnableInterrupt() override { return ErrorCode::OK; }
  ErrorCode DisableInterrupt() override { return ErrorCode::OK; }
  ErrorCode SetConfig(Configuration cfg) override
  {
    last_cfg = cfg;
    ++cfg_calls;
    return ErrorCode::OK;
  }
  bool level = false;
  Configuration last_cfg{};
  unsigned cfg_calls = 0u;
  std::vector<bool> writes;
};

struct AnsweringTdoPin : public RecordingPin
{
  bool Read() override
  {
    return next < answers.size() ? static_cast<bool>(answers[next++]) : false;
  }
  std::vector<bool> answers;
  size_t next = 0u;
};

struct TckMonitorPin : public RecordingPin
{
  RecordingPin* tms = nullptr;
  RecordingPin* tdi = nullptr;
  std::vector<std::pair<bool, bool>> edges;
  std::function<void(bool)> on_edge;

  void Write(bool value) override
  {
    const bool rising = value && !level, falling = !value && level;
    RecordingPin::Write(value);
    if (rising && tms != nullptr && tdi != nullptr)
    {
      edges.emplace_back(tms->level, tdi->level);
      if (on_edge) on_edge(true);
    }
    else if (falling && on_edge)
      on_edge(false);
  }
};

void TestInitAndCloseAndClock()
{
  TckMonitorPin tck;
  RecordingPin tms, tdi;
  AnsweringTdoPin tdo;
  tck.tms = &tms;
  tck.tdi = &tdi;
  Debug::JtagGeneralGPIO<TckMonitorPin, RecordingPin, RecordingPin, AnsweringTdoPin> jtag(
      tck, tms, tdi, tdo, 0u);

  TEST_ASSERT(tck.cfg_calls == 1u &&
              tck.last_cfg.direction == GPIO::Direction::OUTPUT_PUSH_PULL &&
              tms.cfg_calls == 1u && tms.last_cfg.pull == GPIO::Pull::UP &&
              tdi.cfg_calls == 1u && tdo.cfg_calls == 1u &&
              tdo.last_cfg.direction == GPIO::Direction::INPUT && tck.edges.size() == 5u);
  for (const auto& e : tck.edges) TEST_ASSERT(e.first);
  for (uint32_t hz : {0u, 100u, 200'000'000u})
    TEST_ASSERT(jtag.SetClockHz(hz) == ErrorCode::OK);
  TEST_ASSERT(jtag.GotoState(Debug::TapState::PAUSE_DR) == ErrorCode::NOT_SUPPORT &&
              jtag.GotoState(Debug::TapState::EXIT1_IR) == ErrorCode::NOT_SUPPORT);
  jtag.Close();
  TEST_ASSERT(!tck.level && tms.level && !tdi.level);
}

void TestShiftIrDrAndTiming()
{
  TckMonitorPin tck;
  RecordingPin tms, tdi;
  AnsweringTdoPin tdo;
  tck.tms = &tms;
  tck.tdi = &tdi;
  Debug::JtagGeneralGPIO<TckMonitorPin, RecordingPin, RecordingPin, AnsweringTdoPin> jtag(
      tck, tms, tdi, tdo, 0u);
  tck.edges.clear();

  tdo.answers = {true, false, true, false};
  const uint8_t tx_ir = 0x0Au;
  uint8_t rx_ir = 0xFFu;
  TEST_ASSERT(jtag.ShiftIR(4u, &tx_ir, &rx_ir) == ErrorCode::OK && rx_ir == 5u &&
              tdo.next == 4u && tck.edges.size() == 16u);
  const bool exp_tms[16] = {true,  true,  true,  true,  true,  false, true, true,
                            false, false, false, false, false, true,  true, false};
  for (size_t i = 0; i < 16u; ++i) TEST_ASSERT(tck.edges[i].first == exp_tms[i]);
  TEST_ASSERT(!tck.edges[10].second && tck.edges[11].second && !tck.edges[12].second &&
              tck.edges[13].second);

  tck.edges.clear();
  TEST_ASSERT(jtag.ShiftDR(0u, &tx_ir, &rx_ir) == ErrorCode::OK && tck.edges.empty());

  tdo.answers = {false, true, true, false, true, false, false, true};
  tdo.next = 0u;
  const uint8_t tx_dr[1] = {0x3Cu};
  uint8_t rx_dr[1] = {0u};
  TEST_ASSERT(jtag.ShiftDR(8u, tx_dr, rx_dr) == ErrorCode::OK && rx_dr[0] == 0x96u &&
              tck.edges.size() == 13u);
  uint8_t obs_tdi = 0u;
  for (size_t i = 0; i < 8u; ++i)
  {
    if (tck.edges[3u + i].second) obs_tdi = static_cast<uint8_t>(obs_tdi | (1u << i));
    TEST_ASSERT(tck.edges[3u + i].first == (i == 7u));
  }
  TEST_ASSERT(obs_tdi == 0x3Cu);
}

void TestSequenceUpdatesTapStateAndIdleClocks()
{
  using S = Debug::TapState;
  static constexpr S FSM[16][2] = {
      {S::RUN_TEST_IDLE, S::TEST_LOGIC_RESET},
      {S::RUN_TEST_IDLE, S::SELECT_DR_SCAN},
      {S::CAPTURE_DR, S::SELECT_IR_SCAN},
      {S::SHIFT_DR, S::EXIT1_DR},
      {S::SHIFT_DR, S::EXIT1_DR},
      {S::PAUSE_DR, S::UPDATE_DR},
      {S::PAUSE_DR, S::EXIT2_DR},
      {S::SHIFT_DR, S::UPDATE_DR},
      {S::RUN_TEST_IDLE, S::SELECT_DR_SCAN},
      {S::CAPTURE_IR, S::TEST_LOGIC_RESET},
      {S::SHIFT_IR, S::EXIT1_IR},
      {S::SHIFT_IR, S::EXIT1_IR},
      {S::PAUSE_IR, S::UPDATE_IR},
      {S::PAUSE_IR, S::EXIT2_IR},
      {S::SHIFT_IR, S::UPDATE_IR},
      {S::RUN_TEST_IDLE, S::SELECT_DR_SCAN},
  };
  TckMonitorPin tck;
  RecordingPin tms, tdi;
  AnsweringTdoPin tdo;
  tck.tms = &tms;
  tck.tdi = &tdi;
  S hw_state = S::TEST_LOGIC_RESET;
  std::vector<S> states;
  tck.on_edge = [&](bool rising)
  {
    if (!rising) return;
    if (hw_state == S::SHIFT_IR || hw_state == S::SHIFT_DR) states.push_back(hw_state);
    hw_state = FSM[static_cast<size_t>(hw_state)][tms.level ? 1u : 0u];
  };

  Debug::JtagGeneralGPIO<TckMonitorPin, RecordingPin, RecordingPin, AnsweringTdoPin> jtag(
      tck, tms, tdi, tdo, 0u);
  TEST_ASSERT(hw_state == S::TEST_LOGIC_RESET);

  uint8_t dummy = 0u, cap = 0u, ir = 0x0Eu;
  TEST_ASSERT(jtag.ShiftDR(1u, &dummy, nullptr) == ErrorCode::OK &&
              hw_state == S::RUN_TEST_IDLE);
  tdo.answers = {true, false, true, false, true};
  tdo.next = 0u;
  TEST_ASSERT(jtag.Sequence(5u, true, nullptr, &cap) == ErrorCode::OK && cap == 0x15u &&
              hw_state == S::TEST_LOGIC_RESET);

  states.clear();
  TEST_ASSERT(jtag.ShiftIR(4u, &ir, nullptr) == ErrorCode::OK && states.size() == 4u &&
              hw_state == S::RUN_TEST_IDLE);
  for (auto s : states) TEST_ASSERT(s == S::SHIFT_IR);

  TEST_ASSERT(jtag.Sequence(1u, true, nullptr, nullptr) == ErrorCode::OK &&
              hw_state == S::SELECT_DR_SCAN);
  states.clear();
  const uint32_t dr = 0x12345678u;
  TEST_ASSERT(jtag.ShiftDR(32u, reinterpret_cast<const uint8_t*>(&dr), nullptr) ==
                  ErrorCode::OK &&
              states.size() == 32u && hw_state == S::RUN_TEST_IDLE);
  for (auto s : states) TEST_ASSERT(s == S::SHIFT_DR);

  tck.edges.clear();
  jtag.IdleClocks(3u);
  TEST_ASSERT(tck.edges.size() == 3u && hw_state == S::RUN_TEST_IDLE);
  for (const auto& e : tck.edges) TEST_ASSERT(!e.first && !e.second);
}
}  // namespace

void test_jtag_general_gpio()
{
  TestInitAndCloseAndClock();
  TestShiftIrDrAndTiming();
  TestSequenceUpdatesTapStateAndIdleClocks();
}
