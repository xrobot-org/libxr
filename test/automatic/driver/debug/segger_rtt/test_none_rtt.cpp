/**
 * @file test_none_rtt.cpp
 * @brief 裸机 RTT UART、空闲轮询与格式化输出测试 /
 *        Bare-metal RTT UART, idle polling, and formatted output tests.
 */
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include "debug/rtt_uart.hpp"
#include "stdio.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"
#include "timer.hpp"

namespace
{
using namespace LibXR;
using LibXR::Debug::RttUart;
using LibXR::Debug::SeggerRtt;

uint32_t now_ms = 0u;
bool advance_clock = false;

// 探针按官方描述符读写，不调用被测 UART 路径 / Probe uses official descriptors directly.
void InjectDown(std::string_view bytes)
{
  auto& down = _SEGGER_RTT.down[0];
  TEST_ASSERT(down.buffer != nullptr && down.size > bytes.size());
  for (char byte : bytes)
  {
    const uint32_t next = (down.wr_off + 1u) % down.size;
    TEST_ASSERT(next != down.rd_off);
    down.buffer[down.wr_off] = byte;
    down.wr_off = next;
  }
}

void ExpectUp(std::string_view bytes)
{
  auto& up = _SEGGER_RTT.up[0];
  for (char byte : bytes)
  {
    TEST_ASSERT(up.rd_off != up.wr_off);
    TEST_ASSERT(up.buffer[up.rd_off] == byte);
    up.rd_off = (up.rd_off + 1u) % up.size;
  }
  TEST_ASSERT(up.rd_off == up.wr_off);
}

void CheckTxRx(RttUart& rtt)
{
  UART& uart = rtt;
  constexpr char TX[] = "none-uart";
  WriteOperation write_op;
  TEST_ASSERT(uart.Write(ConstRawData{TX, sizeof(TX) - 1u}, write_op) == ErrorCode::OK);
  ExpectUp(TX);
  TEST_ASSERT((*rtt.write_port_)(ConstRawData{"port", 4u}, write_op) == ErrorCode::OK);
  ExpectUp("port");

  std::array<char, 8> received{};
  ReadOperation read_op;
  InjectDown("poll");
  rtt.Poll();
  TEST_ASSERT(rtt.read_port_->Size() == 4u);
  TEST_ASSERT(uart.Read(RawData{received.data(), 4u}, read_op) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(received.data(), "poll", 4u) == 0);
  InjectDown("task");
  RttUart::PollTask(&rtt);
  TEST_ASSERT((*rtt.read_port_)(RawData{received.data(), 4u}, read_op) == ErrorCode::OK);
  TEST_ASSERT(std::memcmp(received.data(), "task", 4u) == 0);
  TEST_ASSERT(_SEGGER_RTT.down[0].wr_off == _SEGGER_RTT.down[0].rd_off);
}

struct Injection
{
  uint32_t ticks = 0u;
  uint32_t target_tick = 3u;

  static void Tick(Injection* self)
  {
    ++self->ticks;
    if (self->target_tick != 0u && self->ticks == self->target_tick)
    {
      InjectDown("idle-rx");
    }
  }
};

void CheckBlockingRead(RttUart& rtt)
{
  // 此处建立静止时基，BLOCK 内只有 Semaphore::Wait 能驱动空闲刷新。
  // Establish a stationary baseline; only Semaphore::Wait drives idle refresh in BLOCK.
  Timer::RefreshTimerInIdle();
  Injection injection;
  auto poll_task = Timer::CreateTask(RttUart::PollTask, &rtt, 1u);
  auto inject_task = Timer::CreateTask(Injection::Tick, &injection, 1u);
  Timer::Start(poll_task);
  Timer::Add(poll_task);
  Timer::Start(inject_task);
  Timer::Add(inject_task);

  WriteOperation deferred;
  TEST_ASSERT(rtt.Write(ConstRawData{"irq", 3u}, deferred, true) == ErrorCode::OK);
  rtt.Poll(true);
  ExpectUp("");

  std::array<char, 7> received{};
  Semaphore sem(0u);
  ReadOperation block(sem, 50u);
  TEST_ASSERT(rtt.read_port_->Size() == 0u);
  advance_clock = true;
  TEST_ASSERT(rtt.Read(RawData{received.data(), received.size()}, block) ==
              ErrorCode::OK);
  advance_clock = false;
  ExpectUp("irq");
  TEST_ASSERT(injection.ticks >= injection.target_tick);
  TEST_ASSERT(std::memcmp(received.data(), "idle-rx", received.size()) == 0);
  TEST_ASSERT(sem.Value() == 0u);
  TEST_ASSERT(rtt.read_port_->Size() == 0u);
  TEST_ASSERT(_SEGGER_RTT.down[0].rd_off == _SEGGER_RTT.down[0].wr_off);

  injection.target_tick = 0u;
  const uint32_t before_ticks = injection.ticks;
  const uint32_t before_ms = now_ms;
  received.fill('!');
  ReadOperation timeout(sem, 12u);
  advance_clock = true;
  TEST_ASSERT(rtt.Read(RawData{received.data(), received.size()}, timeout) ==
              ErrorCode::TIMEOUT);
  advance_clock = false;
  TEST_ASSERT(now_ms - before_ms >= 12u);
  TEST_ASSERT(injection.ticks > before_ticks);
  TEST_ASSERT(sem.Value() == 0u);
  for (char byte : received)
  {
    TEST_ASSERT(byte == '!');
  }
  Timer::Stop(inject_task);
  Timer::Stop(poll_task);
}

void CheckStdio(RttUart& rtt)
{
  auto* const previous_write = STDIO::write_;
  auto* const previous_mutex = STDIO::write_mutex_;
  auto* const previous_stream = STDIO::write_stream_;
  Mutex mutex;
  STDIO::write_ = rtt.write_port_;
  STDIO::write_mutex_ = &mutex;
  STDIO::write_stream_ = nullptr;
  TEST_ASSERT(STDIO::Printf<"hello %d %s">(42, "rtt") == 12);
  ExpectUp("hello 42 rtt");
  TEST_ASSERT(STDIO::Printf<"">() == 0);
  ExpectUp("");
  STDIO::write_ = previous_write;
  STDIO::write_mutex_ = previous_mutex;
  STDIO::write_stream_ = previous_stream;
}
}  // namespace

LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  const uint32_t result = now_ms;
  if (advance_clock)
  {
    ++now_ms;
  }
  return result;
}

LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds()
{
  return static_cast<uint64_t>(now_ms) * 1000u;
}

extern "C" void libxr_fatal_error(const char* file, uint32_t line, bool)
{
  std::fprintf(stderr, "%s:%u: product assertion failed\n", file ? file : "(no location)",
               line);
  std::abort();
}

extern "C" void libxr_fatal_error_and_print(const char* file, uint32_t line, bool in_isr)
{
  libxr_fatal_error(file, line, in_isr);
}

int main()
{
  SeggerRtt::Reset();
  std::array<char, 64> up{};
  std::array<char, 16> down{};
  TEST_ASSERT(SeggerRtt::ConfigUpBuffer(0u, "Test", up.data(), up.size()) ==
              ErrorCode::OK);
  TEST_ASSERT(SeggerRtt::ConfigDownBuffer(0u, "Test", down.data(), down.size()) ==
              ErrorCode::OK);
  RttUart rtt(0u, 0u, 128u, 512u, 8u, RttUart::TxFullPolicy::DROP_ON_FULL,
              RttUart::IsrTxPolicy::DEFER_TO_POLL);
  CheckTxRx(rtt);
  CheckBlockingRead(rtt);
  CheckStdio(rtt);
  std::puts("none RTT: TX/RX/idle BLOCK/timeout/STDIO passed");
  return 0;
}
