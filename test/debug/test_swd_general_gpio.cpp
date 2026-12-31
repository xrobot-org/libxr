/**
 * @file test_swd_general_gpio.cpp
 * @brief SwdGeneralGPIO 主机测试 / Host tests for SwdGeneralGPIO
 */

#include <cstddef>
#include <vector>

#include "debug/swd_general_gpio.hpp"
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
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  bool level = true;
  std::vector<bool> writes;
};

struct ClockedPin : public RecordingPin
{
  RecordingPin* data = nullptr;
  std::vector<bool> sampled;
  void Write(bool value) override
  {
    const bool rising = value && !level;
    RecordingPin::Write(value);
    if (rising && data != nullptr) sampled.push_back(data->level);
  }
};

struct AnsweringPin : public RecordingPin
{
  bool Read() override
  {
    return next < answers.size() ? static_cast<bool>(answers[next++]) : level;
  }
  std::vector<bool> answers;
  size_t next = 0;
};

void TestIdleAndRequestOnWire()
{
  ClockedPin swclk;
  RecordingPin swdio;
  swclk.data = &swdio;
  Debug::SwdGeneralGPIO<ClockedPin, RecordingPin> swd(swclk, swdio, 0u,
                                                      Debug::SwdGpioTiming{});
  swclk.sampled.clear();
  swd.IdleClocks(4);
  TEST_ASSERT(swclk.sampled.size() == 4 && !swdio.level);
  for (const bool lv : swclk.sampled) TEST_ASSERT(!lv);

  swclk.sampled.clear();
  Debug::SwdProtocol::Response resp{};
  (void)swd.Transfer(
      Debug::SwdProtocol::MakeDpReadRequest(Debug::SwdProtocol::DpReadReg::IDCODE), resp);
  TEST_ASSERT(swclk.sampled.size() >= 8);
  uint8_t req = 0;
  for (unsigned i = 0; i < 8; ++i)
    if (swclk.sampled[i]) req = static_cast<uint8_t>(req | (1u << i));
  TEST_ASSERT(req == 0xA5u);
}

void TestWriteIsFollowedByIdleClocks()
{
  ClockedPin swclk;
  AnsweringPin swdio;
  swclk.data = &swdio;
  Debug::SwdGeneralGPIO<ClockedPin, AnsweringPin> swd(swclk, swdio, 0u,
                                                      Debug::SwdGpioTiming{});
  swclk.sampled.clear();
  swdio.answers = {true, false, false};

  constexpr uint32_t WDATA = 0xC000'0001u;
  Debug::SwdProtocol::Response resp{};
  TEST_ASSERT(swd.Transfer(Debug::SwdProtocol::MakeApWriteRequest(1u, WDATA), resp) ==
                  ErrorCode::OK &&
              resp.ack == Debug::SwdProtocol::Ack::OK);

  constexpr size_t DATA_AT = 13u, PARITY_AT = DATA_AT + 32u;
  TEST_ASSERT(swclk.sampled.size() == PARITY_AT + 4u);
  uint32_t data = 0;
  for (unsigned i = 0; i < 32u; ++i)
    if (swclk.sampled[DATA_AT + i]) data |= (1u << i);
  TEST_ASSERT(data == WDATA && swclk.sampled[PARITY_AT]);
  for (size_t i = PARITY_AT + 1u; i < swclk.sampled.size(); ++i)
    TEST_ASSERT(!swclk.sampled[i]);
}

void TestDelayLoopsAndTiming()
{
  constexpr uint32_t CPU = 100'000'000u;
  constexpr Debug::SwdGpioTiming T{10.0f, 15.0f, 12.0f};
  const struct
  {
    uint32_t cpu, hz, expected;
  } cases[] = {
      {CPU, 3'000'000u, 2u},         {CPU, 4'000'000u, 1u},
      {CPU, 5'000'000u, 1u},         {CPU, 6'000'000u, 1u},
      {CPU, 10'000'000u, 0u},        {CPU, 1'000'000u, 9u},
      {CPU, 2'000'000u, 4u},         {CPU, 50'000u, 199u},
      {37'000'000u, 2'000'000u, 1u}, {96'000'000u, 8'000'000u, 0u},
      {CPU, 8'000'000u, 1u},         {0u, 1'000'000u, 0u},
  };
  for (const auto& c : cases) TEST_ASSERT(T.DelayLoops(c.cpu, c.hz) == c.expected);
  TEST_ASSERT(Debug::SwdGpioTiming{}.DelayLoops(CPU, 1'000'000u) == 50u);

  constexpr uint32_t SWEEP_CPU = 64'000'000u, B10 = 88u, A10 = 160u, C10 = 110u;
  constexpr Debug::SwdGpioTiming TS{8.8f, 16.0f, 11.0f};
  const uint64_t target = static_cast<uint64_t>(SWEEP_CPU) * 10u;
  auto cost = [&](uint32_t n) -> uint64_t { return A10 + uint64_t{B10} * n; };
  auto err = [&](uint64_t c, uint32_t hz) -> uint64_t
  {
    const uint64_t x = c * hz;
    return x > target ? x - target : target - x;
  };
  for (uint32_t hz = 50'000u; hz <= 20'000'000u; hz += 25'000u)
  {
    const uint32_t n = TS.DelayLoops(SWEEP_CPU, hz);
    TEST_ASSERT((n == 0u) == (uint64_t{C10} * hz >= target));
    if (n == 0u) continue;
    const uint64_t e = err(cost(n), hz);
    for (const uint32_t other : {n - 1u, n + 1u})
    {
      if (other == 0u) continue;
      const uint64_t oe = err(cost(other), hz);
      TEST_ASSERT(e <= oe && (e != oe || cost(n) > cost(other)));
    }
    if (n >= 2u) TEST_ASSERT(2u * e <= uint64_t{B10} * hz);
  }

  constexpr uint32_t CPU72 = 72'000'000u;
  constexpr Debug::SwdGpioTiming TF{9.0f, 16.9f, 11.4f}, TD{9.0, 16.9, 11.4};
  static_assert(TF.DelayLoops(CPU72, 6'315'790u) == 0u &&
                TF.DelayLoops(CPU72, 6'315'789u) == 1u);
  static_assert(TF.DelayLoops(CPU72, 1'000'000u) == 6u &&
                TF.DelayLoops(CPU72, 100'000u) == 78u);
  static_assert(TF.DelayLoops(CPU72, 300'000u) == 25u);
  static_assert(TD.DelayLoops(CPU72, 6'315'790u) == 0u &&
                TD.DelayLoops(CPU72, 6'315'789u) == 1u);
  TEST_ASSERT(TF.DelayLoops(CPU72, 1'000'000u) == TD.DelayLoops(CPU72, 1'000'000u));
}

class RecordingTimebase : public Timebase
{
 public:
  static void BusyLoop(uint32_t loops)
  {
    ++calls;
    last_loops = loops;
  }
  static inline uint32_t calls = 0, last_loops = 0;
};

void TestDelayedPathUsesTimebase()
{
  using DelayedGpio =
      Debug::SwdGeneralGPIO<ClockedPin, RecordingPin, Debug::SwdIoDriveMode::PUSH_PULL,
                            RecordingTimebase>;
  constexpr uint32_t CPU = 100'000'000u;
  constexpr Debug::SwdGpioTiming T{10.0f, 15.0f, 12.0f};
  ClockedPin swclk;
  RecordingPin swdio;
  swclk.data = &swdio;
  DelayedGpio swd(swclk, swdio, CPU, T);

  TEST_ASSERT(swd.SetClockHz(1'000'000u) == ErrorCode::OK);
  const uint32_t loops = T.DelayLoops(CPU, 1'000'000u);
  TEST_ASSERT(loops >= 1u);
  RecordingTimebase::calls = 0;
  swclk.sampled.clear();
  swd.IdleClocks(4);
  TEST_ASSERT(swclk.sampled.size() == 4 && RecordingTimebase::calls == 8u &&
              RecordingTimebase::last_loops == loops);
  TEST_ASSERT(swd.SetClockHz(10'000'000u) == ErrorCode::OK);
  RecordingTimebase::calls = 0;
  swd.IdleClocks(4);
  TEST_ASSERT(RecordingTimebase::calls == 0u);
}
}  // namespace

void test_swd_general_gpio()
{
  TestIdleAndRequestOnWire();
  TestWriteIsFollowedByIdleClocks();
  TestDelayLoopsAndTiming();
  TestDelayedPathUsesTimebase();
}
