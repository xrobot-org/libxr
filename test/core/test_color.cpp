/**
 * @file test_color.cpp
 * @brief 检查终端样式枚举与转义字符串的对应关系。 /
 * Tests terminal style table sizes and selected escape sequences.
 */

#include <cstddef>
#include <iterator>
#include <string_view>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_color()
{
  static_assert(std::size(LibXR::LIBXR_TEXT_STYLE_STR) ==
                static_cast<size_t>(LibXR::TextStyle::COUNT));
  static_assert(std::size(LibXR::LIBXR_TERMINAL_CONTROL_STR) ==
                static_cast<size_t>(LibXR::TerminalControl::COUNT));
  static_assert(std::size(LibXR::LIBXR_FOREGROUND_STR) ==
                static_cast<size_t>(LibXR::Foreground::COUNT));
  static_assert(std::size(LibXR::LIBXR_BACKGROUND_STR) ==
                static_cast<size_t>(LibXR::Background::COUNT));
  static_assert(std::size(LibXR::LIBXR_PRESET_STR) ==
                static_cast<size_t>(LibXR::Preset::COUNT));

  auto sv = [](const auto& arr, auto e)
  { return std::string_view(arr[static_cast<size_t>(e)]); };
  TEST_ASSERT(sv(LibXR::LIBXR_TEXT_STYLE_STR, LibXR::TextStyle::NONE) == "");
  TEST_ASSERT(sv(LibXR::LIBXR_TEXT_STYLE_STR, LibXR::TextStyle::BOLD) == "\033[1m");
  TEST_ASSERT(sv(LibXR::LIBXR_TEXT_STYLE_STR, LibXR::TextStyle::UNDERLINE) == "\033[4m");
  TEST_ASSERT(sv(LibXR::LIBXR_TERMINAL_CONTROL_STR, LibXR::TerminalControl::RESET) ==
              "\033[m");
  TEST_ASSERT(sv(LibXR::LIBXR_TERMINAL_CONTROL_STR, LibXR::TerminalControl::ERASE_LINE) ==
              "\033[K");
  TEST_ASSERT(sv(LibXR::LIBXR_FOREGROUND_STR, LibXR::Foreground::GREEN) == "\033[32m");
  TEST_ASSERT(sv(LibXR::LIBXR_BACKGROUND_STR, LibXR::Background::BLUE) == "\033[44m");
  TEST_ASSERT(sv(LibXR::LIBXR_PRESET_STR, LibXR::Preset::YELLOW_BOLD) ==
              "\033[33m\033[1m");
  TEST_ASSERT(sv(LibXR::LIBXR_PRESET_STR, LibXR::Preset::BOLD_ON_RED) ==
              "\033[1m\033[41m");
}
