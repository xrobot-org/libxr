/**
 * @file test_format_frontend.cpp
 * @brief 检查花括号格式的参数索引、填充和各类数据输出。 /
 * Tests brace-format argument indexing, padding and formatted values.
 */

#include "print_test_common.hpp"
#include "test_assert.hpp"

namespace LibXRPrintTest
{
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
}  // namespace LibXRPrintTest
