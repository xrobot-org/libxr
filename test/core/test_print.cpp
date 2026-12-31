/**
 * @file test_print.cpp
 * @brief 打印测试，覆盖 printf/format 两个前端、编译期配置画像、公共 API 与写入失败处理。
 * / Tests printf and brace-format frontends, compile profiles, public APIs and writer
 * failures.
 */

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
#include <utility>

#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "logger.hpp"
#include "print.hpp"
#include "test_assert.hpp"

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

void TestPrintfFrontendSemantics()
{
  TEST_ASSERT((SameAsSnprintf<"abc">()));
  TEST_ASSERT((SameAsSnprintf<"0123456789abcdef">()));
  TEST_ASSERT((SameAsSnprintf<"%d|%+d|% d|%05d|%-5d|%.0d">(-7, 7, 7, 7, 7, 0)));
  TEST_ASSERT((SameAsSnprintf<"%+ d|% +d|%05d|%-05d|%+05d|% 05d">(7, 7, 7, 7, 7, 7)));
  TEST_ASSERT((SameAsSnprintf<"%05.3d|%5.0d|%5.0x|%#.0x">(7, 0, 0U, 0U)));
  TEST_ASSERT((SameAsSnprintf<"%u|%.0u|%5.3u|%-5u">(7U, 0U, 7U, 7U)));
  TEST_ASSERT((SameAsSnprintf<"%#x|%#X|%#.0x|%08x|%#08x">(42U, 42U, 0U, 42U, 42U)));
  TEST_ASSERT((SameAsSnprintf<"%o|%#o|%#.0o|%#.3o">(8U, 8U, 0U, 1U)));
  TEST_ASSERT((SamePrintfAsExpected<"%b|%B|%#b|%#B|%08b">("101|101|0b101|0B101|00000101",
                                                          5U, 5U, 5U, 5U, 5U)));

  {
    unsigned long long m = std::numeric_limits<unsigned long long>::max();
    std::string b = UnsignedBaseText(m, 2), o = UnsignedBaseText(m, 8),
                xl = UnsignedBaseText(m, 16), xu = UnsignedBaseText(m, 16, true);
    TEST_ASSERT((SamePrintfAsExpected<"%llb|%#llb|%#llo|%llx|%llX">(
        b + "|0b" + b + "|0" + o + "|" + xl + "|" + xu, m, m, m, m, m)));
  }

  {
    signed char sc = -3;
    unsigned char uc = 4;
    short ss = -5;
    unsigned short us = 6;
    long long lls = -7;
    unsigned long long llu = 8;
    intmax_t im = -9;
    uintmax_t um = 10;
    ptrdiff_t pd = -11;
    std::make_unsigned_t<ptrdiff_t> upd = 12;
    TEST_ASSERT((SameAsSnprintf<"%hhd %hhu %hd %hu %lld %llu %jd %ju %td %tu">(
        sc, uc, ss, us, lls, llu, im, um, pd, upd)));
  }
  enum PlainHex : unsigned
  {
    PLAIN_HEX = 42U
  };
  TEST_ASSERT((SameAsSnprintf<"%#x|%u">(PLAIN_HEX, PLAIN_HEX)));

  TEST_ASSERT((SameAsSnprintf<"x=%+08d y=%-4s z=%#x %% %.2f">(-12, "ok", 42U, 1.25)));
  int value = 7;
  TEST_ASSERT((SameAsSnprintf<"%c %.3s %p">('A', "abcdef", &value)));
  TEST_ASSERT((SameAsSnprintf<"%c|%3c|%-3c">('A', 'B', 'C')));
  TEST_ASSERT((SameAsSnprintf<"[%s]">("abc")));
  TEST_ASSERT(
      (SameAsSnprintf<"%s|%.3s|%6.3s|%-6.3s">("abcdef", "abcdef", "abcdef", "abcdef")));
  TEST_ASSERT((SameAsSnprintf<"%ld %zu %.2Lf">(-12L, size_t{34}, 1.25L)));
  TEST_ASSERT((SameAsSnprintf<"%2$u %1$s %2$#x">("ok", 7U)));

  std::string text = "hello";
  std::string_view view = "xy";
  char bounded[4] = {'i', 'm', 'u', '\0'};
  const char embedded[5] = {'a', 'b', '\0', 'c', 'd'};
  TEST_ASSERT((SamePrintfAsExpected<"[%s][%s]">("[hello][xy]", text, view)));
  TEST_ASSERT((SamePrintfAsExpected<"[%s][%s]">("[imu][ab]", bounded, embedded)));
  TEST_ASSERT(
      (SamePrintfAsExpected<"[%s]">("[(null)]", static_cast<const char*>(nullptr))));

  TEST_ASSERT((SameAsSnprintf<"%Lg|%Le|%Lf">(1.25L, 1.25L, 1.25L)));
  TEST_ASSERT((SameAsSnprintf<"%F|%E|%G|%LG">(1.25, 1.25, 1.25, 2.25L)));
  TEST_ASSERT((SameAsSnprintf<"%#.0f|%#.0e|%#.3g">(12.0, 12.0, 1.2)));
  TEST_ASSERT((SameAsSnprintf<"%.0f|%.0f|%.0f|%.0f">(0.5, 1.5, 2.5, 3.5)));
  TEST_ASSERT((SameAsSnprintf<"%010f|%+010f|% 010f">(1.25, 1.25, 1.25)));
  TEST_ASSERT((SameAsSnprintf<"%010f|%+010f|% 010f|%010f">(
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN())));
  TEST_ASSERT((SameAsSnprintf<"%g|%g|%.0g|%#.0g">(1000000.0, 999999.0, 12.0, 12.0)));
  TEST_ASSERT((SameAsSnprintf<"%.6g|%.6g|%.5g|%.4g|%.6g|%.6g">(
      999999.4, 999999.5, 99999.9, 9999.9, 0.0000999999, 0.00009999999)));

  // %g/%G must only trim trailing fractional zeros, never integer zeros when no
  // decimal point is emitted (e.g. fractional precision == 0).
  TEST_ASSERT((SameAsSnprintf<"%g|%g|%g|%G|%Lg">(100000.0, 120000.0, 99999.99, 100000.0,
                                                 100000.0L)));
  TEST_ASSERT((SameAsSnprintf<"%.2g|%.3g|%.2g|%.1g|%.0g|%.1g|%g">(20.0, 500.0, 9.99, 0.0,
                                                                  0.0, -0.0, 120.0)));

  TEST_ASSERT((SameAsSnprintf<"%.2e|%.2g">(std::numeric_limits<double>::max(),
                                           std::numeric_limits<double>::max())));
  TEST_ASSERT((SameAsSnprintf<"%f|%e|%g">(-0.0, -0.0, -0.0)));
  TEST_ASSERT((SameAsSnprintf<"%f|%F|%e">(std::numeric_limits<double>::infinity(),
                                          -std::numeric_limits<double>::infinity(),
                                          std::numeric_limits<double>::quiet_NaN())));
  TEST_ASSERT(
      (SameAsSnprintf<"a%d 0123456789abcdef %u %o %x %X %p %c %s %f %e %g %Lf %Le %Lg">(
          -1, 2U, 8U, 42U, 42U, &value, 'Q', "xy", 1.5, 1.5, 1.5, 2.25L, 2.25L, 2.25L)));
}

void TestFormatFrontendSemantics()
{
  TEST_ASSERT((SameFormatAsExpected<"abc">("abc")));
  TEST_ASSERT((SameFormatAsExpected<"{{x}}={0} {1} {0}">("{x}=7 ok 7", 7, "ok")));
  TEST_ASSERT((SameFormatAsExpected<"x={:+08d} y={:*^6s} z={:#x} {:.2f}">(
      "x=-0000012 y=**ok** z=0x2a 1.25", -12, "ok", 42U, 1.25)));
  TEST_ASSERT((SameFormatAsExpected<"{:#b} {:#B} {:#o}">("0b101 0B101 010", 5U, 5U, 8U)));

  {
    uint64_t m = std::numeric_limits<uint64_t>::max();
    std::string b = UnsignedBaseText(m, 2), o = UnsignedBaseText(m, 8),
                xl = UnsignedBaseText(m, 16), xu = UnsignedBaseText(m, 16, true);
    TEST_ASSERT((SameFormatAsExpected<"{:b}|{:#b}|{:#o}|{:x}|{:X}">(
        b + "|0b" + b + "|0" + o + "|" + xl + "|" + xu, m, m, m, m, m)));
  }

  TEST_ASSERT((SameFormatAsExpected<"[{:.3s}] [{:_>6s}] [{:*^7s}]">(
      "[abc] [___abc] [**abc**]", "abcdef", "abc", "abc")));
  TEST_ASSERT((SameFormatAsExpected<"{:c} {:c}">("A B", 'A', 66)));
  TEST_ASSERT(
      (SameFormatAsExpected<"{:.2f}|{:.1E}|{:g}">("1.25|1.2E+01|12", 1.25, 12.0, 12.0)));
  TEST_ASSERT((SameFormatAsExpected<"{:.0f}|{:.0f}|{:.0f}|{:.0f}">("0|2|2|4", 0.5, 1.5,
                                                                   2.5, 3.5)));
  TEST_ASSERT((SameFormatAsExpected<"{:010f}|{:+010f}|{: 010f}|{:010f}">(
      "       inf|      +inf|       inf|       nan",
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN())));
  TEST_ASSERT((SameFormatAsExpected<"{:.2e}|{:.2g}">(
      "1.80e+308|1.8e+308", std::numeric_limits<double>::max(),
      std::numeric_limits<double>::max())));
  TEST_ASSERT((SameFormatAsExpected<"{:.6g}|{:.6g}|{:.5g}|{:.4g}|{:.6g}|{:.6g}">(
      "999999|1e+06|1e+05|1e+04|9.99999e-05|0.0001", 999999.4, 999999.5, 99999.9, 9999.9,
      0.0000999999, 0.00009999999)));

  // General formatting ({}, {:g}, {:G}) must not strip integer trailing zeros when no
  // decimal point is present.
  TEST_ASSERT((SameFormatAsExpected<"{}|{:g}|{:g}|{:G}|{:g}">(
      "100000|100000|120000|100000|100000", 100000.0, 100000.0f, 120000.0, 100000.0,
      100000.0L)));
  TEST_ASSERT(
      (SameFormatAsExpected<"{:.2g}|{:.3g}|{:.2g}|{:.1g}|{:.0g}|{:.1g}|{:g}|{:g}">(
          "20|500|10|0|0|-0|100000|120", 20.0, 500.0, 9.99, 0.0, 0.0, -0.0, 99999.99,
          120.0)));

  TEST_ASSERT((SameFormatAsExpected<"{:+d}|{: d}|{:08d}|{:#x}">("+7| 7|00000007|0x2a", 7,
                                                                7, 7, 42U)));
  TEST_ASSERT(
      (SameFormatAsExpected<"{1:+08d} {0:#x} {1}">("-0000012 0x2a -12", 42U, -12)));
  TEST_ASSERT((SameFormatAsExpected<"{:f}|{:E}|{:g}">("-0.000000|-0.000000E+00|-0", -0.0,
                                                      -0.0, -0.0)));
  TEST_ASSERT((SameFormatAsExpected<"{:f}|{:F}|{:e}">(
      "inf|-INF|nan", std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN())));
  TEST_ASSERT((SameFormatAsExpected<"{:.2f}|{:.2f}|{:.2f}">(
      "nan|inf|-inf", std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity())));
  TEST_ASSERT((SameFormatAsExpected<"{:.2f}|{:-.2f}|{:+.2f}|{: .2f}">(
      "nan|nan|+nan| nan", std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::quiet_NaN())));

  {
    constexpr LibXR::Format<"{:.2f}"> FORMAT{};
    StringSink sink;
    TEST_ASSERT(LibXR::Print::Write(sink, FORMAT, std::numeric_limits<float>::max()) ==
                LibXR::ErrorCode::OUT_OF_RANGE);
  }

  TEST_ASSERT((SameFormatAsExpected<"[{:3}] [{:6}]">("[A  ] [abc   ]", 'A', "abc")));
  {
    std::string text = "hello";
    std::string_view view = "xy";
    char bounded[4] = {'i', 'm', 'u', '\0'};
    const char embedded[5] = {'a', 'b', '\0', 'c', 'd'};
    TEST_ASSERT((SameFormatAsExpected<"[{}][{}]">("[hello][xy]", text, view)));
    TEST_ASSERT((SameFormatAsExpected<"[{}][{}]">("[imu][ab]", bounded, embedded)));
  }
  TEST_ASSERT(
      (SameFormatAsExpected<"[{}]">("[(null)]", static_cast<const char*>(nullptr))));

  {
    constexpr LibXR::Format<"{:c} {:.3s} {:p}"> FORMAT{};
    int value = 7;
    StringSink sink;
    TEST_ASSERT(FORMAT.WriteTo(sink, 'A', "abcdef", &value) == LibXR::ErrorCode::OK &&
                sink.buffer.starts_with("A abc 0x"));
    std::string ptr = PointerText(&value);
    TEST_ASSERT((SameFormatAsExpected<"ptr={}">("ptr=" + ptr, &value)));
    std::string expected = "[";
    if (ptr.size() < 32) expected.append(32 - ptr.size(), ' ');
    expected += ptr + "]";
    TEST_ASSERT((SameFormatAsExpected<"[{:32}]">(expected, &value)));
  }
}

void TestPrintApiWrappers()
{
  constexpr LibXR::Format<"x={:+05d} {:#x} {}"> FMT_OBJ{};
  constexpr auto PF_OBJ = LibXR::Print::Printf::Build<"%+05d %#x %s">();

  {
    StringSink s1, s2, s3, s4;
    TEST_ASSERT(LibXR::Print::FormatTo(s1, FMT_OBJ, 7, 42U, "ok") ==
                    LibXR::ErrorCode::OK &&
                s1.buffer == "x=+0007 0x2a ok");
    TEST_ASSERT(LibXR::Print::FormatTo(s2, PF_OBJ, 7, 42U, "ok") ==
                    LibXR::ErrorCode::OK &&
                s2.buffer == "+0007 0x2a ok");
    TEST_ASSERT(LibXR::Print::FormatTo<"x={:+05d} {:#x} {}">(s3, 7, 42U, "ok") ==
                    LibXR::ErrorCode::OK &&
                s3.buffer == "x=+0007 0x2a ok");
    TEST_ASSERT(LibXR::Print::PrintfTo<"%+05d %#x %s">(s4, 7, 42U, "ok") ==
                    LibXR::ErrorCode::OK &&
                s4.buffer == "+0007 0x2a ok");
  }

  {
    char b1[32] = {}, b2[6] = {}, b3[32] = {}, b4[16] = {};
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(b1, sizeof(b1), FMT_OBJ, 7, 42U, "ok") ==
                    15 &&
                std::string_view(b1) == "x=+0007 0x2a ok");
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(b2, sizeof(b2),
                                               LibXR::Print::Printf::Build<"%d %s">(),
                                               123, "xy") == 6 &&
                std::string_view(b2) == "123 x");
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer<"x={:+05d} {:#x} {}">(b3, sizeof(b3), 7,
                                                                     42U, "ok") == 15 &&
                std::string_view(b3) == "x=+0007 0x2a ok");
    TEST_ASSERT(LibXR::Print::PrintfIntoBuffer<"%d %s">(b4, sizeof(b4), 123, "xy") == 6 &&
                std::string_view(b4) == "123 xy");
  }

  {
    constexpr LibXR::Format<"{} {}"> PAIR_FMT{};
    char b0[8] = {'x', 'x', 'x', 'x', 'x', 'x', 'x', '\0'};
    char b1[4] = {'x', 'x', 'x', '\0'}, sn1[6] = {}, sn2[6] = {};
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(b0, 0, PAIR_FMT, 123, "xy") == 6 &&
                b0[0] == 'x');
    TEST_ASSERT(LibXR::Print::PrintfIntoBuffer<"%d %s">(b1, 1, 123, "xy") == 6 &&
                b1[0] == '\0');
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(nullptr, 0, PAIR_FMT, 123, "xy") == 6);
    TEST_ASSERT(LibXR::Print::SNPrintf(sn1, sizeof(sn1), PAIR_FMT, 123, "xy") == 6 &&
                std::string_view(sn1) == "123 x");
    TEST_ASSERT(LibXR::Print::SNPrintf<"%d %s">(sn2, sizeof(sn2), 123, "xy") == 6 &&
                std::string_view(sn2) == "123 x");
  }

  {
    LimitedSink s1{.limit = 6}, s2{.limit = 5};
    TEST_ASSERT(LibXR::Print::FormatTo(s1, LibXR::Format<"hello {}">{}, "xy") ==
                    LibXR::ErrorCode::NO_BUFF &&
                s1.buffer == "hello ");
    TEST_ASSERT(LibXR::Print::PrintfTo<"%d %s">(s2, 123, "xy") ==
                    LibXR::ErrorCode::NO_BUFF &&
                s2.buffer == "123 ");

    char b[8] = {'x', 'x', 'x', '\0'};
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(b, sizeof(b), BrokenGenericFormat{}) ==
                    -1 &&
                b[0] == '\0');
    b[0] = 'x';
    TEST_ASSERT(LibXR::Print::SNPrintf(b, sizeof(b), BrokenGenericFormat{}) == -1 &&
                b[0] == '\0');
    b[0] = 'x';
    TEST_ASSERT(LibXR::Print::FormatIntoBuffer(b, sizeof(b), LibXR::Format<"">{}) == 0 &&
                b[0] == '\0');
  }
}

void TestStreamBackedPrintFailureKeepsPrefix()
{
  static constexpr char EXPECTED[] = "hello ";

  // Pipe 读端先挂起，写入流提交格式化失败前已经写出的前缀。
  // Arm the pipe read first; the write stream only has to commit the emitted prefix.
  LibXR::Pipe pipe(64);
  LibXR::ReadPort& read = pipe.GetReadPort();
  LibXR::WritePort& write = pipe.GetWritePort();

  uint8_t rx[sizeof(EXPECTED) - 1] = {0};
  if (!read(LibXR::RawData{rx, sizeof(rx)}).Ok())
  {
    Fail("stream-backed print failure read arm failed");
  }

  LibXR::WritePort::Stream stream(&write);
  auto ec = LibXR::Print::Write(stream, PrefixThenBrokenFormat{});
  if (ec != LibXR::ErrorCode::STATE_ERR)
  {
    Fail("stream-backed print failure status mismatch");
  }

  if (stream.Commit() != LibXR::ErrorCode::OK)
  {
    Fail("stream-backed print failure commit mismatch");
  }

  if (std::memcmp(rx, EXPECTED, sizeof(rx)) != 0)
  {
    Fail("stream-backed print failure prefix mismatch");
  }
}
}  // namespace LibXRPrintTest

void test_print()
{
  // 按分类顺序执行，便于失败时先定位到子系统再看具体断言。
  // Keep the category order explicit so failures point at the affected subsystem first.
  LibXRPrintTest::TestPrintfFrontendSemantics();
  LibXRPrintTest::TestFormatFrontendSemantics();
  LibXRPrintTest::TestPrintApiWrappers();
  LibXRPrintTest::TestStreamBackedPrintFailureKeepsPrefix();
}
