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
/**
 * @brief 编译期参数匹配与运行期参数打包共用的内部 C++ 参数类型工具。
 *        Internal C++ argument-type utilities shared by compile-time matching
 *        and runtime packing.
 *
 * 此命名空间内的内容全部属于实现细节，不应泄漏到公开 LibXR::Print 接口中。
 * Everything in this namespace is implementation detail and should not leak into
 * the public LibXR::Print surface.
 * @tparam T 待归类的源 C++ 实参类型 / Source C++ argument type being classified.
 */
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

  /**
   * @brief 判断当前 C++ 实参类型是否满足某条编译期匹配规则 / Returns whether this C++
   * argument type satisfies one compile-time rule.
   * @param rule 待测试的编译期匹配规则 / Compile-time matching rule to test.
   * @return 当前类型满足 `rule` 时返回 `true`，否则返回 `false`。
   *         Returns `true` when the current type satisfies `rule`, otherwise `false`.
   */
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

/**
 * @brief 将一组模板实参与一组规则数组逐项展开比对 / Expand one argument list against one
 * rule array
 * @tparam Args 参与匹配的 C++ 实参类型列表 / C++ argument types being matched
 * @tparam N 规则数组元素个数 / Rule-array element count
 * @tparam I 展开的索引序列 / Expanded index sequence
 * @param arguments 编译后的参数元信息数组 / Compiled argument metadata array
 * @return 仅当每个参数都满足对应规则时返回 `true` / Returns `true` only when every
 * argument satisfies its matching rule
 */
template <typename... Args, size_t N, size_t... I>
[[nodiscard]] consteval bool MatchesImpl(
    const std::array<FormatArgumentInfo, N>& arguments, std::index_sequence<I...>)
{
  return (TypeTraits<Args>::MatchesRule(arguments[I].rule) && ...);
}

/**
 * @brief 判断给定实参列表是否与编译得到的参数元信息数组完全匹配 / Return whether the
 * provided argument list exactly matches the compiled argument metadata array
 * @tparam Args 参与匹配的 C++ 实参类型列表 / C++ argument types being matched
 * @tparam N 元信息数组元素个数 / Metadata-array element count
 * @param arguments 编译后的参数元信息数组 / Compiled argument metadata array
 * @return 当参数个数和每一项规则都完全匹配时返回 `true`，否则返回 `false` / Returns
 * `true` when the argument count and every argument rule match exactly, otherwise `false`
 */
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
