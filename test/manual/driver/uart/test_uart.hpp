/**
 * @file test_uart.hpp
 * @brief UART 接线回环测试 / Wired UART loopback test.
 */
#pragma once

#include <chrono>
#include <initializer_list>
#include <utility>

#include "make_sync.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"
#include "transfer_wait.hpp"
#include "uart.hpp"

namespace LibXR::Test
{
/** @brief 调用方常驻持有的 UART 同步测试上下文 / Caller-retained UART sync state. */
struct UARTTestSync
{
  UART* owner = nullptr;
  decltype(MakeSync(std::declval<UART&>().Read)) read;
  decltype(MakeSync(std::declval<UART&>().Write)) write;
  explicit UARTTestSync(UART& uart)
      : owner(&uart), read(MakeSync(uart.Read)), write(MakeSync(uart.Write))
  {
  }
  UARTTestSync(const UARTTestSync&) = delete;
  UARTTestSync& operator=(const UARTTestSync&) = delete;
};

/**
 * @brief 检查不同长度下的串口收发回环 / Check UART loopback at selected lengths.
 * @param uart 已初始化且可读写的串口 / Initialized UART.
 * @param sync 常驻同步上下文 / Caller-retained UART sync state.
 * @param tx 发送工作缓冲区 / Transmit work buffer.
 * @param rx 接收工作缓冲区 / Receive work buffer.
 * @param lengths 每轮正字节数列表 / Positive byte lengths per round.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @param iterations 重复轮数 / Rounds.
 */
inline void TestUARTLoopback(UART& uart, UARTTestSync& sync, RawData tx, RawData rx,
                             std::initializer_list<size_t> lengths,
                             uint32_t timeout_ms = 1000, uint32_t iterations = 100)
{
  TEST_ASSERT(sync.owner == &uart && uart.Read.Port() && uart.Write.Port() &&
              uart.Read->Readable() && uart.Write->Writable() && iterations > 0U &&
              lengths.size() > 0U && lengths.size() <= UINT32_MAX / iterations);
  Detail::CheckDisjointBuffers(tx.addr_, tx.size_, rx.addr_, rx.size_);
  for (size_t length : lengths)
    TEST_ASSERT(length > 0U && length <= tx.size_ && length <= rx.size_ &&
                length <= uart.Read->Capacity() && length <= uart.Write->Capacity());
  auto* sent = static_cast<uint8_t*>(tx.addr_);
  auto* received = static_cast<uint8_t*>(rx.addr_);
  constexpr Detail::TransferMode MODES[] = {Detail::TransferMode::BLOCK,
                                            Detail::TransferMode::CALLBACK};
  Detail::TransferTestCompletion tx_comp(timeout_ms), rx_comp(timeout_ms);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  for (uint32_t round = 0; round < iterations; ++round)
    for (size_t len : lengths)
      for (size_t mi = 0U; mi < 2U; ++mi)
      {
        const auto mode = MODES[mi];
        TEST_ASSERT(uart.Read->Size() == 0U);
        const auto seed = static_cast<uint8_t>(round + len + mi * 85U);
        auto exp = [&](size_t i) { return static_cast<uint8_t>((i % 251U) ^ seed); };
        Detail::FillPatternPair(sent, received, len, exp);
        auto rb = [&]() { return sync.read.WithTimeout(timeout, {received, len}); };
        auto rc = [&](Callback<ErrorCode> cb) { return uart.Read({received, len}, cb); };
        auto wb = [&]() { return sync.write.WithTimeout(timeout, {sent, len}); };
        auto wc = [&](Callback<ErrorCode> cb) { return uart.Write({sent, len}, cb); };
        if (mode != Detail::TransferMode::BLOCK) rx_comp.Start(mode, rb, rc);
        tx_comp.Start(mode, wb, wc);
        for (size_t i = 0; i < len; ++i) sent[i] = static_cast<uint8_t>(~exp(i));
        if (mode == Detail::TransferMode::BLOCK) rx_comp.Start(mode, rb, rc);
        tx_comp.Wait();
        rx_comp.Wait();
        for (size_t i = 0; i < len; ++i) TEST_ASSERT(received[i] == exp(i));
        TEST_ASSERT(uart.Read->Size() == 0U);
        tx_comp.Check();
        rx_comp.Check();
      }
}

/**
 * @brief 检查配置后的回环数据和传输耗时 / Check loopback data and timing after setup.
 * @param uart 已初始化的串口 / Initialized UART.
 * @param sync 常驻同步上下文 / Caller-retained UART sync state.
 * @param config 串口配置 / UART configuration.
 * @param tx 发送工作区 / Transmit work buffer.
 * @param rx 接收工作区 / Receive work buffer.
 * @param min_elapsed_us 总耗时下限（微秒）/ Lower bound on summed time (us).
 * @param max_elapsed_us 总耗时上限（微秒）/ Upper bound on summed time (us).
 * @param iterations 数据包数量 / Number of packets.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @return 实测传输耗时之和（微秒）/ Measured sum of transfer times (us).
 */
inline uint64_t TestUARTConfig(UART& uart, UARTTestSync& sync, UART::Configuration config,
                               RawData tx, RawData rx, uint64_t min_elapsed_us,
                               uint64_t max_elapsed_us, uint32_t iterations = 100,
                               uint32_t timeout_ms = 1000)
{
  TEST_ASSERT(sync.owner == &uart && Timebase::IsReady() && iterations > 0U &&
              min_elapsed_us > 0U && max_elapsed_us >= min_elapsed_us &&
              timeout_ms > 0U && timeout_ms < UINT32_MAX / 2U && config.data_bits > 0U &&
              config.data_bits <= 8U && uart.Read.Port() && uart.Write.Port() &&
              uart.Read->Readable() && uart.Write->Writable() && tx.size_ == rx.size_ &&
              tx.size_ <= uart.Read->Capacity() && tx.size_ <= uart.Write->Capacity());
  Detail::CheckDisjointBuffers(tx.addr_, tx.size_, rx.addr_, rx.size_);
  TEST_ASSERT(uart.Read->Size() == 0U && uart.SetConfig(config) == ErrorCode::OK);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto* sent = static_cast<uint8_t*>(tx.addr_);
  auto* received = static_cast<uint8_t*>(rx.addr_);
  const auto mask = static_cast<uint8_t>((1U << config.data_bits) - 1U);
  uint64_t elapsed_us = 0;
  for (uint32_t round = 0; round < iterations; ++round)
  {
    auto exp = [&](size_t i)
    { return static_cast<uint8_t>(((i % 251U) * 37U ^ round) & mask); };
    Detail::FillPatternPair(sent, received, tx.size_, exp);
    const auto start = Timebase::GetMicroseconds();
    TEST_ASSERT(sync.write.WithTimeout(timeout, {sent, tx.size_}) == ErrorCode::OK &&
                sync.read.WithTimeout(timeout, rx) == ErrorCode::OK);
    elapsed_us += (Timebase::GetMicroseconds() - start).ToMicrosecond();
    TEST_ASSERT(elapsed_us <= max_elapsed_us && uart.Read->Size() == 0U);
    for (size_t i = 0; i < tx.size_; ++i) TEST_ASSERT((received[i] & mask) == exp(i));
  }
  TEST_ASSERT(elapsed_us >= min_elapsed_us);
  return elapsed_us;
}
}  // namespace LibXR::Test
