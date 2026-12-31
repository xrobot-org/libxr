/**
 * @file test_print_api.cpp
 * @brief 检查打印 API 的输出长度、缓冲区截断和错误返回。 /
 * Tests print API output lengths, buffer truncation and errors.
 */

#include "print_test_common.hpp"
#include "test_assert.hpp"

namespace LibXRPrintTest
{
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
}  // namespace LibXRPrintTest
