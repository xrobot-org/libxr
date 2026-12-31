/**
 * @file test_string.cpp
 * @brief 检查 RuntimeStringView 的文本构造、错误和重新格式化。 /
 * Tests RuntimeStringView text construction, errors and reformatting.
 */

#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>

#include "libxr_def.hpp"
#include "libxr_string.hpp"
#include "test.hpp"
#include "test_assert.hpp"

template <typename T>
constexpr bool ACCEPTS_UINT32_REFORMAT = requires(
    LibXR::RuntimeStringView<"stamp_{}", std::uint32_t>& v, T x) { v.Reformat(x); };
template <typename T>
constexpr bool ACCEPTS_UINT_REPRINTF = requires(
    LibXR::RuntimeStringView<"stamp_%u", unsigned int>& v, T x) { v.Reprintf(x); };

static_assert(ACCEPTS_UINT32_REFORMAT<std::uint32_t> &&
              !ACCEPTS_UINT32_REFORMAT<std::uint64_t>);
static_assert(ACCEPTS_UINT_REPRINTF<unsigned int> &&
              !ACCEPTS_UINT_REPRINTF<std::uint64_t>);
static_assert(std::is_move_constructible_v<LibXR::RuntimeStringView<>> &&
              !std::is_move_assignable_v<LibXR::RuntimeStringView<>>);

void test_string()
{
  LibXR::RuntimeStringView<> copied("camera");
  std::string_view copied_view = copied;
  const char* copied_cstr = copied;
  TEST_ASSERT(copied.Status() == LibXR::ErrorCode::OK && !copied.Empty() &&
              copied.View() == "camera" && copied.CStr()[copied.Size()] == '\0' &&
              copied_view == "camera" && copied_cstr == copied.CStr());

  LibXR::RuntimeStringView<> empty_text("");
  TEST_ASSERT(empty_text.Status() == LibXR::ErrorCode::OK && empty_text.Empty() &&
              empty_text.View().empty());

  char b_imu[3] = {'i', 'm', 'u'};
  const char b_gpu[3] = {'g', 'p', 'u'};
  char padded_name[8] = {'a', '\0', 'x', 'x'};
  std::string base = "camera";

  auto check_ok = [](const auto& s, std::string_view expected)
  {
    TEST_ASSERT(s.Status() == LibXR::ErrorCode::OK && !s.Empty() &&
                s.View() == expected && s.CStr()[s.Size()] == '\0');
  };
  check_ok(LibXR::RuntimeStringView<>(b_imu), "imu");
  check_ok(LibXR::RuntimeStringView<>(b_gpu), "gpu");
  check_ok(LibXR::RuntimeStringView<>("ab\0cd"), "ab");
  check_ok(LibXR::RuntimeStringView<>(std::string_view("ab\0cd", 5)),
           std::string_view("ab\0cd", 5));
  check_ok(LibXR::RuntimeStringView(std::string_view("camera"), "_gyro"), "camera_gyro");
  check_ok(LibXR::RuntimeStringView<>(base, "_accl"), "camera_accl");
  check_ok(LibXR::RuntimeStringView<>(copied, "_quat"), "camera_quat");
  check_ok(LibXR::RuntimeStringView<>(b_imu, "_rx"), "imu_rx");
  check_ok(LibXR::RuntimeStringView<>(b_gpu, "_tx"), "gpu_tx");
  check_ok(LibXR::RuntimeStringView<>(padded_name, "_1"), "a_1");
  check_ok(LibXR::RuntimeStringView<>("ab\0cd", "_x"), "ab_x");

  auto check_null = [](const auto& s)
  {
    TEST_ASSERT(s.Empty() && s.Status() == LibXR::ErrorCode::PTR_NULL && s.Size() == 0 &&
                s.View().empty() && s.CStr()[0] == '\0');
  };
  check_null(LibXR::RuntimeStringView<>("camera", static_cast<const char*>(nullptr)));
  check_null(LibXR::RuntimeStringView<>(static_cast<const char*>(nullptr)));
  check_null(LibXR::RuntimeStringView<>(nullptr));
  check_null(LibXR::RuntimeStringView<>("camera", nullptr));

  LibXR::RuntimeStringView<"camera_{}", unsigned int> fmt;
  TEST_ASSERT(fmt.Reformat(7U) == LibXR::ErrorCode::OK);
  check_ok(fmt, "camera_7");

  LibXR::RuntimeStringView<"frame_%03u", unsigned int> pfmt;
  TEST_ASSERT(pfmt.Reprintf(5U) == LibXR::ErrorCode::OK);
  check_ok(pfmt, "frame_005");

  LibXR::RuntimeStringView<"stamp_%u", unsigned int> ts;
  TEST_ASSERT(ts.Reprintf(1U) == LibXR::ErrorCode::OK);
  const char* ts_ptr = ts.CStr();
  TEST_ASSERT(ts.Reprintf(1234567890U) == LibXR::ErrorCode::OK && ts.CStr() == ts_ptr &&
              ts.View() == "stamp_1234567890");

  LibXR::RuntimeStringView<"stamp_{}", std::uint32_t> fts;
  TEST_ASSERT(fts.Reformat(std::uint32_t{1}) == LibXR::ErrorCode::OK);
  const char* fts_ptr = fts.CStr();
  TEST_ASSERT(fts.Reformat(std::numeric_limits<std::uint32_t>::max()) ==
                  LibXR::ErrorCode::OK &&
              fts.CStr() == fts_ptr && fts.View() == "stamp_4294967295");

  LibXR::RuntimeStringView<"float_%.0f", float> ff;
  TEST_ASSERT(ff.Reprintf(1.0F) == LibXR::ErrorCode::OK);
  const char* ff_ptr = ff.CStr();
  TEST_ASSERT(ff.Reprintf(12345.0F) == LibXR::ErrorCode::OK && ff.CStr() == ff_ptr &&
              ff.View() == "float_12345");
}
