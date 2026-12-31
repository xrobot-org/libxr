/**
 * @file test_flash.hpp
 * @brief 专用区域内的 Flash 擦写回读测试 / Flash erase, program and readback in a
 * reserved region.
 */
#pragma once

#include <cstring>
#include <optional>

#include "flash.hpp"
#include "test_assert.hpp"

namespace LibXR::Test
{
/**
 * @brief 检查合法区域内的顺序写入和擦除后重写（破坏性操作，仅限专供测试的区域）。
 *        Check sequential programming and erase/rewrite in a reserved region.
 * @param flash 已初始化的 Flash / Initialized Flash device.
 * @param offset 测试区起始偏移 / Region offset.
 * @param size 测试区大小 / Region size.
 * @param buffer 写入和回读共用的工作缓冲区 / Shared work buffer.
 * @param erased_value 擦除字节值，未知传 nullopt / Erased byte value or nullopt.
 * @param iterations 重复轮数 / Rounds (2*iterations+1 erases total).
 */
inline void TestFlash(Flash& flash, size_t offset, size_t size, RawData buffer,
                      std::optional<uint8_t> erased_value, uint32_t iterations = 1)
{
  const size_t erase_size = flash.MinEraseSize(), write_size = flash.MinWriteSize();
  TEST_ASSERT(erase_size > 0 && write_size > 0 && iterations > 0 &&
              offset <= flash.Size() && size > 0 && size <= flash.Size() - offset &&
              offset % erase_size == 0 && size % erase_size == 0 &&
              offset % write_size == 0 && buffer.addr_ != nullptr && buffer.size_ > 0 &&
              buffer.size_ <= size && buffer.size_ % write_size == 0 &&
              size % buffer.size_ == 0);
  auto* bytes = static_cast<uint8_t*>(buffer.addr_);

  auto erase = [&]
  {
    TEST_ASSERT(flash.Erase(offset, size) == ErrorCode::OK);
    if (erased_value.has_value())
    {
      for (size_t pos = 0; pos < size; pos += buffer.size_)
      {
        std::memset(bytes, static_cast<uint8_t>(~*erased_value), buffer.size_);
        TEST_ASSERT(flash.Read(offset + pos, buffer) == ErrorCode::OK);
        for (size_t i = 0; i < buffer.size_; ++i) TEST_ASSERT(bytes[i] == *erased_value);
      }
    }
  };

  for (uint32_t round = 0; round < iterations; ++round)
    for (uint32_t inv = 0; inv < 2; ++inv)
    {
      auto pat = [&](size_t pos)
      { return static_cast<uint8_t>((pos % 251U + round) ^ (inv ? 0xFFU : 0U)); };
      erase();
      for (size_t pos = 0; pos < size; pos += buffer.size_)
      {
        for (size_t i = 0; i < buffer.size_; ++i) bytes[i] = pat(offset + pos + i);
        TEST_ASSERT(flash.Write(offset + pos, {bytes, buffer.size_}) == ErrorCode::OK);
        std::memset(bytes, 0, buffer.size_);
        TEST_ASSERT(flash.Read(offset + pos, buffer) == ErrorCode::OK);
        for (size_t i = 0; i < buffer.size_; ++i)
          TEST_ASSERT(bytes[i] == pat(offset + pos + i));
      }
    }
  erase();
}
}  // namespace LibXR::Test
