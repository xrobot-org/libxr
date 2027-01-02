/**
 * @file test_spi.hpp
 * @brief SPI 全双工接线回环测试 / Wired full-duplex SPI loopback test.
 */
#pragma once

#include <chrono>
#include <initializer_list>
#include <utility>

#include "make_sync.hpp"
#include "spi.hpp"
#include "test_assert.hpp"
#include "timebase.hpp"
#include "transfer_wait.hpp"

namespace LibXR::Test
{
/** @brief 调用方常驻持有的 SPI 同步测试上下文 / Caller-retained SPI sync state. */
struct SPITestSync
{
  SPIDevice* owner = nullptr;
  decltype(MakeSync(std::declval<SPIDevice&>().Lock)) lock;
  decltype(MakeSync(std::declval<SPIDevice&>().ReadAndWrite)) rw;
  explicit SPITestSync(SPIDevice& spi)
      : owner(&spi), lock(MakeSync(spi.Lock)), rw(MakeSync(spi.ReadAndWrite))
  {
  }
  SPITestSync(const SPITestSync&) = delete;
  SPITestSync& operator=(const SPITestSync&) = delete;
};

/**
 * @brief 检查不同长度下的全双工回环 / Check full-duplex loopback at selected lengths.
 * @param spi 已注册的 SPI 设备 / Registered SPI device.
 * @param sync 常驻同步上下文 / Caller-retained SPI sync state.
 * @param tx 发送工作缓冲区 / Transmit work buffer.
 * @param rx 接收工作缓冲区 / Receive work buffer.
 * @param lengths 每轮测试字节数列表 / Byte lengths tested each round.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @param iterations 重复轮数 / Rounds.
 */
inline void TestSPILoopback(SPIDevice& spi, SPITestSync& sync, RawData tx, RawData rx,
                            std::initializer_list<size_t> lengths,
                            uint32_t timeout_ms = 1000, uint32_t iterations = 1000)
{
  TEST_ASSERT(sync.owner == &spi && iterations > 0U && lengths.size() > 0U &&
              lengths.size() <= UINT32_MAX / iterations);
  Detail::CheckDisjointBuffers(tx.addr_, tx.size_, rx.addr_, rx.size_);
  for (size_t length : lengths)
    TEST_ASSERT(length > 0U && length <= tx.size_ && length <= rx.size_);
  auto* sent = static_cast<uint8_t*>(tx.addr_);
  auto* received = static_cast<uint8_t*>(rx.addr_);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto guard = sync.lock.WithTimeout(timeout);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  constexpr Detail::TransferMode MODES[] = {Detail::TransferMode::BLOCK,
                                            Detail::TransferMode::CALLBACK};
  Detail::TransferTestCompletion comp(timeout_ms);
  for (uint32_t round = 0; round < iterations; ++round)
    for (size_t len : lengths)
      for (size_t mi = 0U; mi < 2U; ++mi)
      {
        const auto seed = static_cast<uint8_t>(round + len + mi * 85U);
        auto exp = [&](size_t i) { return static_cast<uint8_t>((i % 251U) ^ seed); };
        Detail::FillPatternPair(sent, received, len, exp);
        auto rw_block = [&]()
        {
          return sync.rw.WithTimeout(timeout, {received, len}, {sent, len},
                                     guard.GetLock());
        };
        auto rw_cb = [&](Callback<ErrorCode> cb)
        {
          return spi.ReadAndWrite({received, len}, {sent, len}, cb, guard.GetLock(),
                                  false);
        };
        comp.Run(MODES[mi], rw_block, rw_cb);
        for (size_t i = 0; i < len; ++i)
          TEST_ASSERT(sent[i] == exp(i) && received[i] == exp(i));
        comp.Check();
      }
}

/**
 * @brief 检查配置后的 SPI 回环数据和耗时 / Check SPI loopback data and timing after
 * setup.
 * @param spi 已注册的 SPI 设备 / Registered SPI device.
 * @param sync 常驻同步上下文 / Caller-retained SPI sync state.
 * @param config SPI 配置 / SPI configuration.
 * @param tx 发送工作区 / Transmit work buffer.
 * @param rx 接收工作区 / Receive work buffer.
 * @param min_elapsed_us 总耗时下限（微秒）/ Lower bound on summed time (us).
 * @param max_elapsed_us 总耗时上限（微秒）/ Upper bound on summed time (us).
 * @param iterations 传输次数 / Number of transfers.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @return 实测传输耗时之和（微秒）/ Measured sum of transfer times (us).
 */
inline uint64_t TestSPIConfig(SPIDevice& spi, SPITestSync& sync,
                              SPI::Configuration config, RawData tx, RawData rx,
                              uint64_t min_elapsed_us, uint64_t max_elapsed_us,
                              uint32_t iterations = 100, uint32_t timeout_ms = 1000)
{
  TEST_ASSERT(sync.owner == &spi && Timebase::IsReady() && iterations > 0U &&
              min_elapsed_us > 0U && max_elapsed_us >= min_elapsed_us &&
              timeout_ms > 0U && timeout_ms < UINT32_MAX / 2U && !config.double_buffer &&
              tx.size_ == rx.size_);
  Detail::CheckDisjointBuffers(tx.addr_, tx.size_, rx.addr_, rx.size_);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto guard = sync.lock.WithTimeout(timeout);
  TEST_ASSERT(guard.Error() == ErrorCode::OK &&
              spi.GetBus().SetConfig(config) == ErrorCode::OK);
  auto* sent = static_cast<uint8_t*>(tx.addr_);
  auto* received = static_cast<uint8_t*>(rx.addr_);
  uint64_t elapsed_us = 0;
  for (uint32_t round = 0; round < iterations; ++round)
  {
    auto exp = [&](size_t i) { return static_cast<uint8_t>((i % 251U) * 37U ^ round); };
    Detail::FillPatternPair(sent, received, tx.size_, exp);
    const auto start = Timebase::GetMicroseconds();
    TEST_ASSERT(sync.rw.WithTimeout(timeout, rx, {sent, tx.size_}, guard.GetLock()) ==
                ErrorCode::OK);
    elapsed_us += (Timebase::GetMicroseconds() - start).ToMicrosecond();
    TEST_ASSERT(elapsed_us <= max_elapsed_us);
    for (size_t i = 0; i < tx.size_; ++i)
      TEST_ASSERT(sent[i] == exp(i) && received[i] == exp(i));
  }
  TEST_ASSERT(elapsed_us >= min_elapsed_us);
  return elapsed_us;
}
}  // namespace LibXR::Test
