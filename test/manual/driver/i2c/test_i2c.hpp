/**
 * @file test_i2c.hpp
 * @brief I2C 寄存器读写测试 / I2C register read and write tests.
 */
#pragma once

#include <chrono>
#include <cstring>
#include <utility>

#include "i2c.hpp"
#include "make_sync.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transfer_wait.hpp"

namespace LibXR::Test
{
/** @brief 调用方常驻持有的 I2C 同步测试上下文 / Caller-retained I2C sync state. */
struct I2CTestSync
{
  I2CDevice* owner = nullptr;
  decltype(MakeSync(std::declval<I2CDevice&>().Lock)) lock;
  decltype(MakeSync(std::declval<I2CDevice&>().MemRead)) mem_read;
  decltype(MakeSync(std::declval<I2CDevice&>().MemWrite)) mem_write;
  explicit I2CTestSync(I2CDevice& i2c)
      : owner(&i2c),
        lock(MakeSync(i2c.Lock)),
        mem_read(MakeSync(i2c.MemRead)),
        mem_write(MakeSync(i2c.MemWrite))
  {
  }
  I2CTestSync(const I2CTestSync&) = delete;
  I2CTestSync& operator=(const I2CTestSync&) = delete;
};

namespace Detail
{
inline void CheckI2CSetup(uint16_t mem_addr, I2C::MemAddrLength addr_length,
                          ConstRawData expected, RawData buffer)
{
  TEST_ASSERT((addr_length == I2C::MemAddrLength::BYTE_8 ||
               addr_length == I2C::MemAddrLength::BYTE_16) &&
              (addr_length != I2C::MemAddrLength::BYTE_8 || mem_addr <= 0xFFU) &&
              expected.size_ <= buffer.size_);
  CheckDisjointBuffers(expected.addr_, expected.size_, buffer.addr_, expected.size_);
}

inline void RunI2CReadCheck(I2CDevice& i2c, I2CTestSync& sync, uint16_t mem_addr,
                            I2C::MemAddrLength addr_len, ConstRawData exp, RawData rb,
                            TransferTestCompletion& comp, TransferMode mode,
                            std::chrono::milliseconds timeout, BusLock* lock)
{
  const auto* w = static_cast<const uint8_t*>(exp.addr_);
  auto* r = static_cast<uint8_t*>(rb.addr_);
  for (size_t i = 0; i < exp.size_; ++i) r[i] = static_cast<uint8_t>(~w[i]);
  auto r_blk = [&]()
  { return sync.mem_read.WithTimeout(timeout, mem_addr, rb, addr_len, lock); };
  auto r_cb = [&](Callback<ErrorCode> cb)
  { return i2c.MemRead(mem_addr, rb, cb, addr_len, lock, false); };
  comp.Run(mode, r_blk, r_cb);
  TEST_ASSERT(std::memcmp(r, w, exp.size_) == 0);
  comp.Check();
}
}  // namespace Detail

/**
 * @brief 检查两种完成方式下的固定寄存器读数 / Check fixed reads in BLOCK and CALLBACK
 * modes.
 * @param i2c 已注册的 I2C 设备 / Registered I2C device.
 * @param sync 常驻同步上下文 / Caller-retained I2C sync state.
 * @param mem_addr 起始寄存器地址 / Starting register address.
 * @param addr_length 寄存器地址长度 / Register address width.
 * @param expected 预期字节 / Expected bytes.
 * @param buffer 接收区 / Receive storage.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @param iterations 轮数 / Rounds.
 */
inline void TestI2CMemRead(I2CDevice& i2c, I2CTestSync& sync, uint16_t mem_addr,
                           I2C::MemAddrLength addr_length, ConstRawData expected,
                           RawData buffer, uint32_t timeout_ms = 1000,
                           uint32_t iterations = 1000)
{
  TEST_ASSERT(sync.owner == &i2c && iterations > 0U);
  Detail::CheckI2CSetup(mem_addr, addr_length, expected, buffer);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto guard = sync.lock.WithTimeout(timeout);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  Detail::TransferTestCompletion comp(timeout_ms);
  const RawData rb{buffer.addr_, expected.size_};
  for (uint32_t r = 0; r < iterations; ++r)
    for (auto mode : {Detail::TransferMode::BLOCK, Detail::TransferMode::CALLBACK})
      Detail::RunI2CReadCheck(i2c, sync, mem_addr, addr_length, expected, rb, comp, mode,
                              timeout, guard.GetLock());
}

/**
 * @brief 交替写入两组合法数据并回读 / Alternate two legal patterns and check readback.
 * @param i2c 已注册的 I2C 设备 / Registered I2C device.
 * @param sync 常驻同步上下文 / Caller-retained I2C sync state.
 * @param mem_addr 可读写区域起始地址 / Start of read/write region.
 * @param addr_length 寄存器地址长度 / Register address width.
 * @param first 第一组数据 / First legal write pattern.
 * @param second 第二组数据 / Distinct second pattern.
 * @param buffer 独立回读缓冲区 / Separate receive buffer.
 * @param settle_ms 写完成到回读等待时间 / Delay between write and readback (ms).
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @param iterations 轮数 / Rounds.
 */
inline void TestI2CMemWriteRead(I2CDevice& i2c, I2CTestSync& sync, uint16_t mem_addr,
                                I2C::MemAddrLength addr_length, ConstRawData first,
                                ConstRawData second, RawData buffer,
                                uint32_t settle_ms = 0, uint32_t timeout_ms = 1000,
                                uint32_t iterations = 100)
{
  TEST_ASSERT(sync.owner == &i2c && first.size_ == second.size_ &&
              settle_ms < UINT32_MAX / 2U && iterations > 0U &&
              iterations <= UINT32_MAX / 4U);
  Detail::CheckI2CSetup(mem_addr, addr_length, first, buffer);
  Detail::CheckI2CSetup(mem_addr, addr_length, second, buffer);
  TEST_ASSERT(std::memcmp(first.addr_, second.addr_, first.size_) != 0);
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto guard = sync.lock.WithTimeout(timeout);
  TEST_ASSERT(guard.Error() == ErrorCode::OK);
  Detail::TransferTestCompletion comp(timeout_ms);
  const RawData rb{buffer.addr_, first.size_};
  for (uint32_t r = 0; r < iterations; ++r)
    for (auto mode : {Detail::TransferMode::BLOCK, Detail::TransferMode::CALLBACK})
      for (const auto& pat : {first, second})
      {
        auto w_blk = [&]()
        {
          return sync.mem_write.WithTimeout(timeout, mem_addr, pat, addr_length,
                                            guard.GetLock());
        };
        auto w_cb = [&](Callback<ErrorCode> cb)
        { return i2c.MemWrite(mem_addr, pat, cb, addr_length, guard.GetLock(), false); };
        comp.Run(mode, w_blk, w_cb);
        Thread::Sleep(settle_ms);
        Detail::RunI2CReadCheck(i2c, sync, mem_addr, addr_length, pat, rb, comp, mode,
                                timeout, guard.GetLock());
      }
}

/**
 * @brief 检查配置后的寄存器读数和耗时 / Check register data and timing after setup.
 * @param i2c 已注册的 I2C 设备 / Registered I2C device.
 * @param sync 常驻同步上下文 / Caller-retained I2C sync state.
 * @param config 时钟配置 / Clock configuration.
 * @param mem_addr 起始寄存器地址 / Starting register address.
 * @param addr_length 寄存器地址长度 / Register address width.
 * @param expected 固定预期字节 / Fixed expected bytes.
 * @param buffer 独立接收区 / Separate receive storage.
 * @param min_elapsed_us 总耗时下限（微秒）/ Lower bound on summed read time (us).
 * @param max_elapsed_us 总耗时上限（微秒）/ Upper bound on summed read time (us).
 * @param iterations 读取次数 / Number of reads.
 * @param timeout_ms 超时时间 / Timeout in milliseconds.
 * @return 实测读取耗时之和（微秒）/ Measured sum of read times (us).
 */
inline uint64_t TestI2CConfig(I2CDevice& i2c, I2CTestSync& sync,
                              I2C::Configuration config, uint16_t mem_addr,
                              I2C::MemAddrLength addr_length, ConstRawData expected,
                              RawData buffer, uint64_t min_elapsed_us,
                              uint64_t max_elapsed_us, uint32_t iterations = 100,
                              uint32_t timeout_ms = 1000)
{
  TEST_ASSERT(sync.owner == &i2c && Timebase::IsReady() && iterations > 0U &&
              min_elapsed_us > 0U && max_elapsed_us >= min_elapsed_us &&
              timeout_ms > 0U && timeout_ms < UINT32_MAX / 2U);
  Detail::CheckI2CSetup(mem_addr, addr_length, expected, buffer);
  const RawData rb{buffer.addr_, expected.size_};
  const auto timeout = std::chrono::milliseconds(timeout_ms);
  auto guard = sync.lock.WithTimeout(timeout);
  TEST_ASSERT(guard.Error() == ErrorCode::OK &&
              i2c.GetBus().SetConfig(config) == ErrorCode::OK);
  uint64_t elapsed_us = 0;
  auto* r = static_cast<uint8_t*>(rb.addr_);
  const auto* w = static_cast<const uint8_t*>(expected.addr_);
  for (uint32_t round = 0; round < iterations; ++round)
  {
    for (size_t i = 0; i < expected.size_; ++i) r[i] = static_cast<uint8_t>(~w[i]);
    const auto start = Timebase::GetMicroseconds();
    TEST_ASSERT(sync.mem_read.WithTimeout(timeout, mem_addr, rb, addr_length,
                                          guard.GetLock()) == ErrorCode::OK);
    elapsed_us += (Timebase::GetMicroseconds() - start).ToMicrosecond();
    TEST_ASSERT(elapsed_us <= max_elapsed_us && std::memcmp(r, w, expected.size_) == 0);
  }
  TEST_ASSERT(elapsed_us >= min_elapsed_us);
  return elapsed_us;
}
}  // namespace LibXR::Test
