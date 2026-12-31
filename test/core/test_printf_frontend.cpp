/**
 * @file test_printf_frontend.cpp
 * @brief 检查 printf 格式的整数、文本、指针和浮点输出。 /
 * Tests printf integer, text, pointer and float formatting.
 */

#include "print_test_common.hpp"
#include "test_assert.hpp"

namespace LibXRPrintTest
{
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
}  // namespace LibXRPrintTest
