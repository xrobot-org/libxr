#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include "format_protocol.hpp"

namespace LibXR::Print::Detail::FormatArgument
{
/// 编译期参数匹配与运行期参数打包共用的内部类型工具 / Internal argument-type utilities
/// for matching and packing
template <typename T>
struct TypeTraits
{
  using Decayed = std::remove_cvref_t<T>;  ///< 退化后类型 / Decayed argument type.
  /// 枚举归一到底层整数后的类型 / Normalized type mapping enums to underlying integers.
  using Normalized =
      typename std::conditional_t<std::is_enum_v<Decayed>, std::underlying_type<Decayed>,
                                  std::type_identity<Decayed>>::type;

  /// 是否为有符号整数 / Whether `Normalized` is a signed integer type.
  static constexpr bool IS_SIGNED_INTEGER = std::is_integral_v<Normalized> &&
                                            !std::is_same_v<Normalized, bool> &&
                                            std::is_signed_v<Normalized>;
  /// 是否为无符号整数 / Whether `Normalized` is an unsigned integer type.
  static constexpr bool IS_UNSIGNED_INTEGER = std::is_integral_v<Normalized> &&
                                              !std::is_same_v<Normalized, bool> &&
                                              std::is_unsigned_v<Normalized>;
  /// 是否可按默认 `int` 宽度打包 / Whether representable within signed `int` width.
  static constexpr bool IS_DEFAULT_SIGNED_INTEGER =
      IS_SIGNED_INTEGER && sizeof(Normalized) <= sizeof(int);
  /// 是否可按默认 `unsigned int` 宽度打包 / Whether representable within `unsigned int`.
  static constexpr bool IS_DEFAULT_UNSIGNED_INTEGER =
      IS_UNSIGNED_INTEGER && sizeof(Normalized) <= sizeof(unsigned int);
  /// 是否为 `char` 数组 / Whether `Decayed` is a character array.
  static constexpr bool IS_CHAR_ARRAY =
      std::is_array_v<Decayed> &&
      std::is_same_v<std::remove_cv_t<std::remove_extent_t<Decayed>>, char>;
  /// 是否为 C 字符串类型 / Whether `Decayed` is a C-string pointer or char array.
  static constexpr bool IS_C_STRING = std::is_same_v<Decayed, const char*> ||
                                      std::is_same_v<Decayed, char*> || IS_CHAR_ARRAY;
  /// 是否为字符串视图可接收类型 / Whether compatible with `std::string_view` packing.
  static constexpr bool IS_STRING_LIKE = IS_C_STRING ||
                                         std::is_same_v<Decayed, std::string_view> ||
                                         std::is_same_v<Decayed, std::string>;
  /// 是否为指针或空指针类型 / Whether `Decayed` is a data pointer or `std::nullptr_t`.
  static constexpr bool IS_POINTER_LIKE =
      (std::is_pointer_v<Decayed> &&
       !std::is_function_v<std::remove_pointer_t<Decayed>>) ||
      std::is_same_v<Decayed, std::nullptr_t>;
  /// 是否可作字符格式输出 / Whether `Normalized` is integral and character-compatible.
  static constexpr bool IS_CHARACTER_LIKE = std::is_integral_v<Normalized>;
  /// 是否为 `float` 或 `double` / Whether `Decayed` is `float` or `double`.
  static constexpr bool IS_FLOAT =
      std::is_same_v<Decayed, float> || std::is_same_v<Decayed, double>;
  /// 是否为 `long double` / Whether `Decayed` is `long double`.
  static constexpr bool IS_LONG_DOUBLE = std::is_same_v<Decayed, long double>;

  /// 判断当前 C++ 实参类型是否满足编译期匹配规则 / Return whether this type satisfies one
  /// compile-time rule
  [[nodiscard]] static consteval bool MatchesRule(FormatArgumentRule rule)
  {
    if (rule == FormatArgumentRule::NONE)
    {
      return true;
    }

    switch (rule)
    {
      case FormatArgumentRule::SIGNED_ANY:
        return IS_DEFAULT_SIGNED_INTEGER;
      case FormatArgumentRule::SIGNED_CHAR:
        return std::is_same_v<Normalized, signed char>;
      case FormatArgumentRule::SIGNED_SHORT:
        return std::is_same_v<Normalized, short>;
      case FormatArgumentRule::SIGNED_LONG:
        return std::is_same_v<Normalized, long>;
      case FormatArgumentRule::SIGNED_LONG_LONG:
        return std::is_same_v<Normalized, long long>;
      case FormatArgumentRule::SIGNED_INT_MAX:
        return std::is_same_v<Normalized, intmax_t>;
      case FormatArgumentRule::SIGNED_SIZE:
        return std::is_same_v<Normalized, std::make_signed_t<size_t>>;
      case FormatArgumentRule::SIGNED_PTR_DIFF:
        return std::is_same_v<Normalized, ptrdiff_t>;
      case FormatArgumentRule::UNSIGNED_ANY:
        return IS_DEFAULT_UNSIGNED_INTEGER;
      case FormatArgumentRule::UNSIGNED_CHAR:
        return std::is_same_v<Normalized, unsigned char>;
      case FormatArgumentRule::UNSIGNED_SHORT:
        return std::is_same_v<Normalized, unsigned short>;
      case FormatArgumentRule::UNSIGNED_LONG:
        return std::is_same_v<Normalized, unsigned long>;
      case FormatArgumentRule::UNSIGNED_LONG_LONG:
        return std::is_same_v<Normalized, unsigned long long>;
      case FormatArgumentRule::UNSIGNED_INT_MAX:
        return std::is_same_v<Normalized, uintmax_t>;
      case FormatArgumentRule::UNSIGNED_SIZE:
        return std::is_same_v<Normalized, size_t>;
      case FormatArgumentRule::UNSIGNED_PTR_DIFF:
        return std::is_same_v<Normalized, std::make_unsigned_t<ptrdiff_t>>;
      case FormatArgumentRule::POINTER:
        return IS_POINTER_LIKE;
      case FormatArgumentRule::CHARACTER:
        return IS_CHARACTER_LIKE;
      case FormatArgumentRule::STRING:
        return IS_STRING_LIKE;
      case FormatArgumentRule::FLOAT:
        return IS_FLOAT;
      case FormatArgumentRule::LONG_DOUBLE:
        return IS_LONG_DOUBLE;
      default:
        return false;
    }
  }
};

/// 将模板实参与规则数组逐项展开比对 / Expand argument list against rule array
template <typename... Args, size_t N, size_t... I>
[[nodiscard]] consteval bool MatchesImpl(
    const std::array<FormatArgumentInfo, N>& arguments, std::index_sequence<I...>)
{
  return (TypeTraits<Args>::MatchesRule(arguments[I].rule) && ...);
}

/// 判断实参列表是否与编译参数元信息完全匹配 / Return whether argument list matches
/// compiled metadata array
template <typename... Args, size_t N>
[[nodiscard]] consteval bool Matches(const std::array<FormatArgumentInfo, N>& arguments)
{
  if constexpr (sizeof...(Args) != N)
  {
    return false;
  }
  else
  {
    return MatchesImpl<Args...>(arguments, std::make_index_sequence<N>{});
  }
}
}  // namespace LibXR::Print::Detail::FormatArgument
