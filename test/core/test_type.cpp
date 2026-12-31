/**
 * @file test_type.cpp
 * @brief 检查 RawData 和 ConstRawData 的地址及长度。 /
 * Tests RawData and ConstRawData addresses and lengths.
 */

#include <cstddef>
#include <string>
#include <string_view>
#include <type_traits>

#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "test.hpp"
#include "test_assert.hpp"

static_assert(!std::is_convertible_v<std::string, LibXR::ConstRawData> &&
              !std::is_convertible_v<const std::string&, LibXR::ConstRawData> &&
              !std::is_convertible_v<std::string_view, LibXR::ConstRawData> &&
              !std::is_convertible_v<std::string&, LibXR::RawData> &&
              !std::is_convertible_v<std::string_view&, LibXR::RawData>);
static_assert(std::is_constructible_v<LibXR::ConstRawData, const std::string&> &&
              std::is_constructible_v<LibXR::ConstRawData, std::string_view> &&
              std::is_constructible_v<LibXR::RawData, std::string&>);
static_assert(std::is_constructible_v<LibXR::RawData, char*> &&
              std::is_constructible_v<LibXR::RawData, char*&> &&
              std::is_constructible_v<LibXR::RawData, char* const&> &&
              !std::is_constructible_v<LibXR::RawData, const char*> &&
              !std::is_constructible_v<LibXR::RawData, const char*&> &&
              !std::is_constructible_v<LibXR::RawData, int*&>);
static_assert(std::is_constructible_v<LibXR::ConstRawData, char*> &&
              std::is_constructible_v<LibXR::ConstRawData, char*&> &&
              std::is_constructible_v<LibXR::ConstRawData, const char*> &&
              std::is_constructible_v<LibXR::ConstRawData, const char*&> &&
              !std::is_constructible_v<LibXR::ConstRawData, int*&>);
static_assert(!std::is_constructible_v<LibXR::RawData, std::nullptr_t> &&
              !std::is_constructible_v<LibXR::RawData, std::nullptr_t&> &&
              !std::is_constructible_v<LibXR::ConstRawData, std::nullptr_t> &&
              !std::is_constructible_v<LibXR::ConstRawData, std::nullptr_t&>);

void test_type()
{
  char mut_text[] = "abc", mut_pay[3] = {'i', 'm', 'u'};
  const char l_text[] = "abc", emb[] = "ab\0cd", b_pay[3] = {'g', 'p', 'u'};
  const std::string_view exp_view("ab\0cd", 5);
  const std::string c_str("hello");
  std::string mut_str("world!");

  TEST_ASSERT(LibXR::RawData(mut_text).addr_ == mut_text &&
              LibXR::RawData(mut_text).size_ == 3);
  TEST_ASSERT(LibXR::RawData(mut_pay).addr_ == mut_pay &&
              LibXR::RawData(mut_pay).size_ == 3);
  TEST_ASSERT(LibXR::ConstRawData(l_text).addr_ == l_text &&
              LibXR::ConstRawData(l_text).size_ == 3);
  TEST_ASSERT(LibXR::ConstRawData(emb).size_ == 5);
  TEST_ASSERT(LibXR::ConstRawData(b_pay).addr_ == b_pay &&
              LibXR::ConstRawData(b_pay).size_ == 3);
  TEST_ASSERT(LibXR::ConstRawData(exp_view).addr_ == exp_view.data() &&
              LibXR::ConstRawData(exp_view).size_ == 5);
  TEST_ASSERT(LibXR::ConstRawData(c_str).addr_ == c_str.data() &&
              LibXR::ConstRawData(c_str).size_ == 5);
  TEST_ASSERT(LibXR::RawData(mut_str).addr_ == mut_str.data() &&
              LibXR::RawData(mut_str).size_ == 6);

  char cstr_buf[] = "hello";
  char* mut_ptr = cstr_buf;
  char* const cmut_ptr = cstr_buf;
  char* null_ptr = nullptr;
  const char* ro_ptr = "world!";

  TEST_ASSERT(LibXR::RawData(mut_ptr).addr_ == cstr_buf &&
              LibXR::RawData(mut_ptr).size_ == 5);
  TEST_ASSERT(LibXR::RawData(cmut_ptr).addr_ == cstr_buf &&
              LibXR::RawData(cmut_ptr).size_ == 5);
  TEST_ASSERT(LibXR::RawData(null_ptr).addr_ == nullptr &&
              LibXR::RawData(null_ptr).size_ == 0);
  TEST_ASSERT(LibXR::ConstRawData(mut_ptr).addr_ == cstr_buf &&
              LibXR::ConstRawData(mut_ptr).size_ == 5);
  TEST_ASSERT(LibXR::ConstRawData(ro_ptr).addr_ == ro_ptr &&
              LibXR::ConstRawData(ro_ptr).size_ == 6);
  TEST_ASSERT(LibXR::ConstRawData("lit").size_ == 3);
}
