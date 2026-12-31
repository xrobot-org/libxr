/**
 * @file print_test_common.hpp
 * @brief 打印测试共用的输出接收器、格式比较和失败格式。 /
 * Shared output sinks, format comparisons and malformed formats for print tests.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>

#include "libxr.hpp"

static_assert(LibXR::Format<"abc">::ArgumentCount() == 0);
static_assert(LibXR::Format<"{1} {0}">::ArgumentCount() == 2);
static_assert(LibXR::Format<"{:d} {}">::template Matches<int, const char*>());
static_assert(LibXR::Format<"{}">::template Matches<int>());
static_assert(!LibXR::Format<"{}">::template Matches<int, int>());
static_assert(!LibXR::Format<"abc">::template Matches<int>());
static_assert(!LibXR::Format<"{:d} {}">::template Matches<const char*, int>());

namespace LibXRPrintTest::CompileProfile
{
template <typename Format>
[[nodiscard]] consteval bool HasOp(LibXR::Print::FormatOp op)
{
  auto codes = Format::Codes();
  size_t pos = 0;
  while (pos < codes.size())
  {
    auto cur = static_cast<LibXR::Print::FormatOp>(codes[pos++]);
    if (cur == op)
    {
      return true;
    }
    const size_t n = LibXR::Print::FormatOpPayloadBytes(cur);
    if (cur == LibXR::Print::FormatOp::TEXT_INLINE)
    {
      while (pos < codes.size() && codes[pos++] != 0)
      {
      }
    }
    else if (cur == LibXR::Print::FormatOp::END)
    {
      return false;
    }
    else if (n != 0)
    {
      pos += n;
    }
    else if (cur != LibXR::Print::FormatOp::TEXT_SPACE &&
             cur != LibXR::Print::FormatOp::U32_DEC &&
             cur != LibXR::Print::FormatOp::I32_DEC &&
             cur != LibXR::Print::FormatOp::U32_BINARY &&
             cur != LibXR::Print::FormatOp::U32_OCTAL &&
             cur != LibXR::Print::FormatOp::U32_HEX_LOWER &&
             cur != LibXR::Print::FormatOp::U32_HEX_UPPER &&
             cur != LibXR::Print::FormatOp::STRING_RAW &&
             cur != LibXR::Print::FormatOp::CHARACTER_RAW)
    {
      return false;
    }
  }
  return false;
}

template <typename Format>
[[nodiscard]] consteval bool HasBit(LibXR::Print::FormatProfile bit)
{
  return LibXR::Print::HasProfile(Format::Profile(), bit);
}

using PrintfRawInt = decltype(LibXR::Print::Printf::Build<"%d %u %b %o %x %X">());
using PrintfIntText =
    decltype(LibXR::Print::Printf::Build<"id=%d hex=%x msg=%s ch=%c">());
using FormatRawInt = LibXR::Format<"{} {:x} {:c}">::Compiled<int, unsigned, int>;
using FormatGenInt = LibXR::Format<"{:5d}">::Compiled<int>;
using FormatGenText = LibXR::Format<"{:.2s}">::Compiled<const char*>;
using FormatGenFloat = LibXR::Format<"{:5.2f}">::Compiled<float>;

using P = LibXR::Print::FormatProfile;
using Op = LibXR::Print::FormatOp;

static_assert(!HasBit<PrintfRawInt>(P::GENERIC) && HasBit<PrintfRawInt>(P::NARROW_INT) &&
              HasOp<PrintfRawInt>(Op::I32_DEC) && HasOp<PrintfRawInt>(Op::U32_DEC) &&
              HasOp<PrintfRawInt>(Op::U32_BINARY) && HasOp<PrintfRawInt>(Op::U32_OCTAL) &&
              HasOp<PrintfRawInt>(Op::U32_HEX_LOWER) &&
              HasOp<PrintfRawInt>(Op::U32_HEX_UPPER));
static_assert(!HasBit<PrintfIntText>(P::GENERIC) &&
              HasBit<PrintfIntText>(P::NARROW_INT) &&
              HasBit<PrintfIntText>(P::TEXT_ARG) && HasOp<PrintfIntText>(Op::I32_DEC) &&
              HasOp<PrintfIntText>(Op::U32_HEX_LOWER) &&
              HasOp<PrintfIntText>(Op::STRING_RAW) &&
              HasOp<PrintfIntText>(Op::CHARACTER_RAW));
static_assert(!HasBit<FormatRawInt>(P::GENERIC) && HasBit<FormatRawInt>(P::NARROW_INT) &&
              HasBit<FormatRawInt>(P::TEXT_ARG) && HasOp<FormatRawInt>(Op::I32_DEC) &&
              HasOp<FormatRawInt>(Op::U32_HEX_LOWER) &&
              HasOp<FormatRawInt>(Op::CHARACTER_RAW));
static_assert(HasBit<FormatGenInt>(P::GENERIC_SIGNED32) &&
              !HasBit<FormatGenInt>(P::GENERIC_STRING) &&
              !HasBit<FormatGenInt>(P::GENERIC_FLOAT_FIXED));
static_assert(HasBit<FormatGenText>(P::GENERIC_STRING) &&
              !HasBit<FormatGenText>(P::GENERIC_SIGNED32) &&
              !HasBit<FormatGenText>(P::GENERIC_FLOAT_FIXED));
static_assert(HasBit<FormatGenFloat>(P::GENERIC_FLOAT_FIXED) &&
              !HasBit<FormatGenFloat>(P::GENERIC_SIGNED32) &&
              !HasBit<FormatGenFloat>(P::GENERIC_STRING));
}  // namespace LibXRPrintTest::CompileProfile

using LF = LibXR::Detail::LoggerLiteral::Frontend;
using LR = LibXR::Detail::LoggerLiteral::Resolution;
template <LibXR::Print::Text S, typename... Args>
inline constexpr LR ResolveLog =
    LibXR::Detail::LoggerLiteral::ResolveFrontend<LF::AUTO, S, Args...>();

static_assert(ResolveLog<"logger {}", int> == LR::FORMAT);
static_assert(ResolveLog<"logger %d", int> == LR::PRINTF);
static_assert(ResolveLog<"value=%u", unsigned> == LR::PRINTF);
static_assert(ResolveLog<"{{}}"> == LR::FORMAT);
static_assert(ResolveLog<"%%"> == LR::PRINTF);
static_assert(ResolveLog<"plain text"> == LR::FORMAT);
static_assert(ResolveLog<"plain text", int> == LR::NONE);
static_assert(ResolveLog<"logger {}", int, int> == LR::NONE);
#if LIBXR_PRINT_INTEGER_ENABLE_64BIT
static_assert(ResolveLog<"frame=%llu", unsigned long long> == LR::PRINTF);
#else
static_assert(ResolveLog<"frame=%llu", unsigned long long> == LR::NONE);
#endif
static_assert(ResolveLog<"{} %d", int> == LR::AMBIGUOUS);
static_assert(ResolveLog<"%s {}", const char*> == LR::AMBIGUOUS);
static_assert(ResolveLog<"{0}%1$d", int> == LR::AMBIGUOUS);
static_assert(ResolveLog<"{%"> == LR::NONE);
static_assert(ResolveLog<"{%d}", int> == LR::PRINTF);
static_assert(ResolveLog<"{123abc} %d", int> == LR::PRINTF);

namespace LibXRPrintTest
{
struct StringSink
{
  LibXR::ErrorCode Write(std::string_view text)
  {
    buffer.append(text.data(), text.size());
    return LibXR::ErrorCode::OK;
  }
  std::string buffer;
};

struct LimitedSink
{
  size_t limit = 0;
  std::string buffer;
  LibXR::ErrorCode Write(std::string_view text)
  {
    if (buffer.size() + text.size() > limit)
    {
      return LibXR::ErrorCode::NO_BUFF;
    }
    buffer.append(text.data(), text.size());
    return LibXR::ErrorCode::OK;
  }
};

template <bool WithPrefix>
struct BrokenFormat
{
  template <typename... Args>
  [[nodiscard]] static consteval bool Matches()
  {
    return sizeof...(Args) == 0;
  }
  [[nodiscard]] static constexpr auto Codes()
  {
    using Op = LibXR::Print::FormatOp;
    using Ty = LibXR::Print::FormatType;
    if constexpr (WithPrefix)
    {
      return std::to_array<uint8_t>({uint8_t(Op::TEXT_INLINE), 'h', 'e', 'l', 'l', 'o',
                                     ' ', 0, uint8_t(Op::GENERIC_FIELD), uint8_t(Ty::END),
                                     0, ' ', 0, 0xFF, uint8_t(Op::END)});
    }
    else
    {
      return std::to_array<uint8_t>({uint8_t(Op::GENERIC_FIELD), uint8_t(Ty::END), 0, ' ',
                                     0, 0xFF, uint8_t(Op::END)});
    }
  }
  [[nodiscard]] static constexpr auto ArgumentList()
  {
    return std::array<LibXR::Print::FormatArgumentInfo, 0>{};
  }
  [[nodiscard]] static constexpr auto ArgumentOrder() { return std::array<size_t, 0>{}; }
  [[nodiscard]] static constexpr LibXR::Print::FormatProfile Profile()
  {
    return LibXR::Print::FormatProfile::GENERIC;
  }
};

using BrokenGenericFormat = BrokenFormat<false>;
using PrefixThenBrokenFormat = BrokenFormat<true>;

template <LibXR::Print::Text Source, typename... Args>
bool SameAsSnprintf(Args... args)
{
  std::array<char, 1024> expected{};
  int n = 0;
  if constexpr (sizeof...(Args) == 0)
  {
    n = std::snprintf(expected.data(), expected.size(), "%s", Source.Data());
  }
  else
  {
    n = std::snprintf(expected.data(), expected.size(), Source.Data(), args...);
  }
  if (n < 0 || static_cast<size_t>(n) >= expected.size())
  {
    return false;
  }
  StringSink sink;
  constexpr auto FORMAT = LibXR::Print::Printf::Build<Source>();
  if (LibXR::Print::Write(sink, FORMAT, args...) != LibXR::ErrorCode::OK)
  {
    return false;
  }
  return sink.buffer == std::string_view(expected.data(), static_cast<size_t>(n));
}

template <LibXR::Print::Text Source, typename... Args>
bool SameFormatAsExpected(std::string_view expected, Args&&... args)
{
  StringSink sink;
  constexpr LibXR::Format<Source> FORMAT{};
  return FORMAT.WriteTo(sink, std::forward<Args>(args)...) == LibXR::ErrorCode::OK &&
         sink.buffer == expected;
}

template <LibXR::Print::Text Source, typename... Args>
bool SamePrintfAsExpected(std::string_view expected, Args&&... args)
{
  StringSink sink;
  constexpr auto FORMAT = LibXR::Print::Printf::Build<Source>();
  return LibXR::Print::Write(sink, FORMAT, std::forward<Args>(args)...) ==
             LibXR::ErrorCode::OK &&
         sink.buffer == expected;
}

inline std::string PointerText(const void* value)
{
  std::array<char, 128> buf{};
  int n = std::snprintf(buf.data(), buf.size(), "%p", value);
  return (n > 0 && static_cast<size_t>(n) < buf.size())
             ? std::string(buf.data(), static_cast<size_t>(n))
             : std::string{};
}

template <typename UInt>
std::string UnsignedBaseText(UInt value, uint8_t base, bool upper = false)
{
  static_assert(std::is_unsigned_v<UInt>);
  const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
  if (value == 0)
  {
    return "0";
  }
  std::string rev;
  for (; value != 0; value /= static_cast<UInt>(base))
  {
    rev.push_back(digits[static_cast<size_t>(value % static_cast<UInt>(base))]);
  }
  return std::string(rev.rbegin(), rev.rend());
}

inline int Fail(const char* message)
{
  std::cerr << message << '\n';
  std::exit(1);
  return 0;
}

void TestPrintfFrontendSemantics();
void TestFormatFrontendSemantics();
void TestPrintApiWrappers();
void TestStreamBackedPrintFailureKeepsPrefix();
}  // namespace LibXRPrintTest
