#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "libxr_def.hpp"

namespace LibXR
{
namespace Detail
{
/**
 * @brief 编译期生成 256 项反射 CRC 查找表（存于只读段，无运行期初始化竞争） /
 *        Compile-time 256-entry reflected CRC table (read-only data, race-free)
 */
template <typename T, T POLY>
constexpr std::array<T, 256> GenerateReflectedCrcTable()
{
  std::array<T, 256> table{};
  for (size_t i = 0; i < table.size(); ++i)
  {
    T crc = static_cast<T>(i);
    for (int j = 0; j < 8; ++j)
    {
      crc = (crc & 1U) ? static_cast<T>((crc >> 1U) ^ POLY) : static_cast<T>(crc >> 1U);
    }
    table[i] = crc;
  }
  return table;
}
}  // namespace Detail

/// @brief CRC-8 校验计算与验证 / CRC-8 checksum calculation and verification
class CRC8
{
 private:
  static const uint8_t INIT = 0xFF;  ///< 初始值 / Initial value

 public:
  /// @brief 编译期生成的 CRC8 查找表 / Compile-time CRC8 lookup table
  static constexpr std::array<uint8_t, 256> TABLE =
      Detail::GenerateReflectedCrcTable<uint8_t, 0x8C>();

  CRC8() {}

  /// @brief 计算 CRC8 校验码 / Compute CRC8 checksum
  static uint8_t Calculate(const void* raw, size_t len);

  /// @brief 验证末尾附带 CRC8 的数据 / Verify trailing CRC8 checksum
  static bool Verify(const void* raw, size_t len)
  {
    const uint8_t* buf = reinterpret_cast<const uint8_t*>(raw);

    if (len < 2)
    {
      return false;
    }
    uint8_t expected = Calculate(buf, len - sizeof(uint8_t));
    return expected == buf[len - sizeof(uint8_t)];
  }
};

/// @brief CRC-16 校验计算与验证 / CRC-16 checksum calculation and verification
class CRC16
{
 private:
  static const uint16_t INIT = 0xFFFF;  ///< 初始值 / Initial value

 public:
  /// @brief 编译期生成的 CRC16 查找表 / Compile-time CRC16 lookup table
  static constexpr std::array<uint16_t, 256> TABLE =
      Detail::GenerateReflectedCrcTable<uint16_t, 0x8408>();

  CRC16() {}

  /// @brief 计算 CRC16 校验码 / Compute CRC16 checksum
  static uint16_t Calculate(const void* raw, size_t len);

  /// @brief 验证末尾附带 CRC16 的数据 / Verify trailing CRC16 checksum
  static bool Verify(const void* raw, size_t len)
  {
    const uint8_t* buf = reinterpret_cast<const uint8_t*>(raw);

    if (len < 2)
    {
      return false;
    }

    uint16_t actual = 0;
    std::memcpy(&actual, buf + len - sizeof(actual), sizeof(actual));

    uint16_t expected = Calculate(buf, len - sizeof(uint16_t));
    return expected == actual;
  }
};

/// @brief CRC-32 校验计算与验证 / CRC-32 checksum calculation and verification
class CRC32
{
 private:
  static const uint32_t INIT = 0xFFFFFFFF;  ///< 初始值 / Initial value

 public:
  /// @brief 编译期生成的 CRC32 查找表 / Compile-time CRC32 lookup table
  static constexpr std::array<uint32_t, 256> TABLE =
      Detail::GenerateReflectedCrcTable<uint32_t, 0xEDB88320U>();

  CRC32() {}

  /// @brief 计算 CRC32 校验码 / Compute CRC32 checksum
  static uint32_t Calculate(const void* raw, size_t len);

  /// @brief 验证末尾附带 CRC32 的数据 / Verify trailing CRC32 checksum
  static bool Verify(const void* raw, size_t len)
  {
    const uint8_t* buf = reinterpret_cast<const uint8_t*>(raw);

    if (len < sizeof(uint32_t))
    {
      return false;
    }

    uint32_t actual = 0;
    std::memcpy(&actual, buf + len - sizeof(actual), sizeof(actual));

    uint32_t expected = Calculate(buf, len - sizeof(uint32_t));
    return expected == actual;
  }
};

/// @brief CRC-64 校验计算 / CRC-64 checksum calculation
class CRC64
{
 private:
  static const uint64_t INIT = 0xFFFFFFFFFFFFFFFFULL;  ///< 初始值 / Initial value

 public:
  /// @brief 编译期生成的 CRC64 查找表 / Compile-time CRC64 lookup table
  static constexpr std::array<uint64_t, 256> TABLE =
      Detail::GenerateReflectedCrcTable<uint64_t, 0xC96C5795D7870F42ULL>();

  CRC64() {}

  /// @brief 计算 CRC64 校验码 / Compute CRC64 checksum
  static uint64_t Calculate(const void* raw, size_t len);
};
}  // namespace LibXR
