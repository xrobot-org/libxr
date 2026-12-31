#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

#include "../libxr_def.hpp"
#include "format_argument.hpp"
#include "format_protocol.hpp"
#include "print_contract.hpp"

namespace LibXR::Print
{
namespace Detail::WriterFloatLimit
{
/**
 * @brief 返回一个正整数的十进制位数 / Return the base-10 digit count of one positive
 * integer value
 * @param value 正整数值 / Positive integer value
 * @return 十进制位数 / Returns the decimal digit count
 */
[[nodiscard]] constexpr size_t DecimalDigitCount(size_t value)
{
  size_t digits = 1;
  while (value >= 10)
  {
    value /= 10;
    ++digits;
  }
  return digits;
}

/**
 * @brief 返回某个浮点类型在定点格式下的有界文本长度 / Return the bounded fixed-format
 * text length for one float family
 * @tparam Float 浮点类型 / Float type
 * @return 有界定点文本长度 / Returns the bounded fixed-format text length
 */
template <typename Float>
[[nodiscard]] constexpr size_t FixedTextLimit()
{
  constexpr size_t DECIMAL_POINT =
      (Config::MAX_FLOAT_PRECISION != 0 || Config::ENABLE_ALTERNATE) ? 1U : 0U;
  return Config::MAX_FLOAT_INTEGER_DIGITS + DECIMAL_POINT +
         static_cast<size_t>(Config::MAX_FLOAT_PRECISION);
}

/**
 * @brief 返回某个浮点类型在科学计数法下的有界文本长度 / Return the bounded
 * scientific-format text length for one float family
 * @tparam Float 浮点类型 / Float type
 * @return 有界科学计数法文本长度 / Returns the bounded scientific-format text length
 */
template <typename Float>
[[nodiscard]] constexpr size_t ScientificTextLimit()
{
  constexpr size_t DECIMAL_POINT =
      (Config::MAX_FLOAT_PRECISION != 0 || Config::ENABLE_ALTERNATE) ? 1U : 0U;
  constexpr size_t EXPONENT_DIGITS =
      DecimalDigitCount(static_cast<size_t>(std::numeric_limits<Float>::max_exponent10));
  return 1U + DECIMAL_POINT + static_cast<size_t>(Config::MAX_FLOAT_PRECISION) + 2U +
         EXPONENT_DIGITS;
}

/**
 * @brief 返回定点与科学计数法文本长度上界中的较大者 / Return the larger bound between
 * fixed and scientific text lengths
 * @tparam Float 浮点类型 / Float type
 * @return 两种有界文本长度中的较大值 / Returns the larger of the two bounded text lengths
 */
template <typename Float>
[[nodiscard]] constexpr size_t FloatTextLimit()
{
  constexpr size_t FIXED_LIMIT = FixedTextLimit<Float>();
  constexpr size_t SCIENTIFIC_LIMIT = ScientificTextLimit<Float>();
  return FIXED_LIMIT > SCIENTIFIC_LIMIT ? FIXED_LIMIT : SCIENTIFIC_LIMIT;
}

/**
 * @brief 计算当前启用的浮点格式族共用的本地文本缓冲区容量 / Compute the shared local
 * float text-buffer capacity required by the enabled float families
 * @return 所需的共享浮点缓冲区容量 / Returns the required shared float buffer capacity
 */
[[nodiscard]] constexpr size_t ComputeBufferCapacity()
{
  size_t capacity = 4;
  if constexpr (Config::ENABLE_FLOAT_FIXED || Config::ENABLE_FLOAT_SCIENTIFIC ||
                Config::ENABLE_FLOAT_GENERAL)
  {
    capacity = FloatTextLimit<float>();
  }
  if constexpr (Config::ENABLE_FLOAT_DOUBLE)
  {
    constexpr size_t DOUBLE_LIMIT = FloatTextLimit<double>();
    capacity = capacity > DOUBLE_LIMIT ? capacity : DOUBLE_LIMIT;
  }
  if constexpr (Config::ENABLE_FLOAT_LONG_DOUBLE)
  {
    constexpr size_t LONG_DOUBLE_LIMIT = FloatTextLimit<long double>();
    capacity = capacity > LONG_DOUBLE_LIMIT ? capacity : LONG_DOUBLE_LIMIT;
  }
  return capacity;
}
}  // namespace Detail::WriterFloatLimit

/**
 * @brief 运行期 writer，负责打包调用点参数并执行编译好的字节流 / Runtime writer that
 * packs call-site arguments and executes the compiled byte stream
 */
class Writer
{
 public:
  /**
   * @brief 执行一份编译格式；它的字段顺序与源参数顺序可以不同 / Run one compiled format
   * whose field order and source argument order may differ
   * @tparam Sink 输出端类型，需满足 `OutputSink` / Sink type satisfying `OutputSink`
   * @tparam Format 编译格式类型 / Compiled format type
   * @tparam ArgumentOrder 按字段顺序排列的源参数索引表 / Source-argument index list
   * ordered by emitted fields
   * @tparam Args 调用点实参类型列表 / Call-site argument types
   * @param sink 输出端 / Destination sink
   * @param args 调用点实参 / Call-site arguments
   *
   * 这条路径用于 `{1} {0}` 这种格式：字段仍然按源串顺序执行，
   * 但运行期参数包要按另一种顺序构造。
   * This path is used by formats such as `{1} {0}`: fields are still executed
   * in source order, but the runtime argument pack must be built in another order.
   *
   * @note 这条接口不重新解析源格式串；它直接执行编译好的字节流 / This function does not
   * re-parse the source format string; it executes the compiled byte stream directly
   * @return 运行期 writer 执行状态 / Returns the runtime writer status
   */
  template <typename Sink, typename Format, auto ArgumentOrder, typename... Args>
    requires OutputSink<Sink> && CompiledFormat<std::remove_cvref_t<Format>>
  [[nodiscard]] static ErrorCode RunArgumentOrder(Sink& sink, const Format&,
                                                  Args&&... args)
  {
    using Built = std::remove_cvref_t<Format>;
    static_assert(ArgumentOrder.size() == Built::ArgumentList().size(),
                  "LibXR::Print::Writer: argument reorder list must match the "
                  "compiled field count");
    static_assert(
        Built::template Matches<Args...>(),
        "LibXR::Print::Writer::RunArgumentOrder: format arguments do not match");

    return RunTaggedArgumentOrder<Sink, Built::ArgumentList(), ArgumentOrder,
                                  Built::Profile()>(sink, Built::Codes().data(),
                                                    std::forward<Args>(args)...);
  }

 private:
  static constexpr uint8_t UNSPECIFIED_PRECISION = 0xFF;
  template <FormatPackKind K>
  static constexpr bool dependent_false_v = false;
  static constexpr size_t FLOAT_BUFFER_CAPACITY =
      Detail::WriterFloatLimit::ComputeBufferCapacity();

  [[nodiscard]] static constexpr bool HasFlag(uint8_t flags, uint8_t bit)
  {
    return (flags & bit) != 0;
  }

  /// @brief 运行期字段描述解码视图 / Runtime view of one decoded field spec
  struct Spec
  {
    uint8_t flags = 0;                          ///< 修饰位 / FormatFlag bitset
    char fill = ' ';                            ///< 填充字符 / Fill character
    uint8_t width = 0;                          ///< 字段宽度 / Field width
    uint8_t precision = UNSPECIFIED_PRECISION;  ///< 字段精度 / Precision or sentinel

    [[nodiscard]] constexpr bool LeftAlign() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::LEFT_ALIGN));
    }

    [[nodiscard]] constexpr bool ForceSign() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::FORCE_SIGN));
    }

    [[nodiscard]] constexpr bool CenterAlign() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::CENTER_ALIGN));
    }

    [[nodiscard]] constexpr bool SpaceSign() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::SPACE_SIGN));
    }

    [[nodiscard]] constexpr bool Alternate() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::ALTERNATE));
    }

    [[nodiscard]] constexpr bool ZeroPad() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::ZERO_PAD));
    }

    [[nodiscard]] constexpr bool UpperCase() const
    {
      return Writer::HasFlag(flags, static_cast<uint8_t>(FormatFlag::UPPER_CASE));
    }

    [[nodiscard]] constexpr bool HasPrecision() const
    {
      return precision != UNSPECIFIED_PRECISION;
    }
  };

  template <size_t N>
  [[nodiscard]] static constexpr size_t BoundedTextLength(const char (&text)[N]) noexcept;

  template <typename T>
  [[nodiscard]] static constexpr std::string_view ToStringView(const T& text);

  template <FormatPackKind pack, typename T>
  [[nodiscard]] static constexpr auto PackValue(T&& value);

  template <typename T>
  static void StoreArgument(uint8_t*& out, const T& value);

  template <auto ArgumentInfoList>
  [[nodiscard]] static consteval size_t PackedArgumentBytes();

  template <auto ArgumentInfoList, auto ArgumentOrder, typename Tuple>
  static void StoreArgumentsOrdered(uint8_t*& out, Tuple& tuple);

  /// @brief consteval 精确整数除法求无符号整数在指定进制下的最大位数 / Exact consteval
  /// max digit count for unsigned integer in radix
  template <std::unsigned_integral UInt, uint8_t Base>
  [[nodiscard]] static consteval size_t UnsignedDigitCapacity();

  template <uint8_t Base, bool UpperCase = false, size_t N, std::unsigned_integral UInt>
  [[nodiscard]] static size_t AppendUnsigned(char (&out)[N], UInt value);

  template <size_t N>
  [[nodiscard]] static size_t AppendSmallUnsigned(char (&out)[N], uint8_t value);

  [[nodiscard]] static constexpr size_t FieldPadding(uint8_t width, size_t payload_size);

  [[nodiscard]] static constexpr size_t IntegerPrecisionZeros(const Spec& spec,
                                                              size_t digit_count);

  template <std::unsigned_integral UInt>
  [[nodiscard]] static constexpr std::string_view IntegerPrefix(FormatType type,
                                                                const Spec& spec,
                                                                UInt value);

  /// @brief 应用 `%#o` 规则（直接在数字载荷前补 0，且 `%#.0o` 零值保留单个 0） /
  ///        Apply `%#o` leading zero directly on digit payload (keeps 0 for `%#.0o`)
  template <std::unsigned_integral UInt>
  [[nodiscard]] static size_t ApplyAlternateOctal(char* digits, size_t digit_count,
                                                  const Spec& spec, UInt value);

  [[nodiscard]] static constexpr bool UsesFloatTextBackend(FormatType type);

  [[nodiscard]] static constexpr bool FloatEnabled(FormatType type);
  [[nodiscard]] static constexpr uint8_t DefaultFloatPrecision();
  template <typename Float>
  [[nodiscard]] static bool ExceedsFixedIntegerDigits(Float value, uint8_t precision);

  [[nodiscard]] static bool AppendBufferChar(char* buffer, size_t capacity, size_t& size,
                                             char ch);

  [[nodiscard]] static bool AppendBufferText(char* buffer, size_t capacity, size_t& size,
                                             std::string_view text);

  [[nodiscard]] static bool AppendBufferU32ZeroPad(char* buffer, size_t capacity,
                                                   size_t& size, uint32_t value,
                                                   uint8_t width);

#if LIBXR_PRINT_ENABLE_FLOAT
  template <typename Float>
  struct DecimalScale;

  template <typename Float>
  struct ScientificDigits;

  template <typename Float>
  [[nodiscard]] static Float Power10(int exponent);

  template <typename Float>
  [[nodiscard]] static Float RoundDecimal(Float value, uint8_t precision);

  template <typename Float>
  [[nodiscard]] static ScientificDigits<Float> RoundScientificDigits(Float value,
                                                                     uint8_t precision);

  template <typename Float>
  [[nodiscard]] static DecimalScale<Float> NormalizeDecimal(Float value);

  template <typename Float>
  [[nodiscard]] static uint8_t ExtractDigit(Float& value, Float scale);

  [[nodiscard]] static size_t TrimGeneralText(char* text, size_t size);

  template <typename Float>
  [[nodiscard]] static bool FormatFixedText(Float value, uint8_t precision,
                                            bool alternate, char* out, size_t& out_size);

  [[nodiscard]] static bool AppendExponentText(char* out, size_t& out_size, int exponent,
                                               bool upper_case);

  template <typename Float>
  [[nodiscard]] static bool FormatScientificText(Float value, uint8_t precision,
                                                 bool alternate, bool upper_case,
                                                 char* out, size_t& out_size);

  template <typename Float>
  [[nodiscard]] static bool FormatFloatText(FormatType type, const Spec& spec,
                                            Float value, char* out, size_t& out_size);
#endif

  class CodeReader;
  class ArgumentReader;

  template <OutputSink Sink>
  class Executor;

  template <OutputSink Sink, FormatProfile Profile>
  [[nodiscard]] static LIBXR_NOINLINE ErrorCode Execute(Sink& sink, const uint8_t* codes,
                                                        const uint8_t* args)
  {
    return Executor<Sink>(sink, codes, args).template Run<Profile>();
  }

  template <OutputSink Sink, auto ArgumentInfoList, auto ArgumentOrder,
            FormatProfile Profile, typename... Args>
  [[nodiscard]] static LIBXR_NOINLINE ErrorCode
  RunTaggedArgumentOrder(Sink& sink, const uint8_t* codes, Args&&... args)
  {
    if constexpr (ArgumentInfoList.size() == 0)
    {
      return Execute<Sink, Profile>(sink, codes, nullptr);
    }
    else
    {
      constexpr size_t PACKED_ARG_BYTES = PackedArgumentBytes<ArgumentInfoList>();
      uint8_t packed[PACKED_ARG_BYTES];
      auto tuple = std::forward_as_tuple(std::forward<Args>(args)...);
      auto* cursor = packed;
      StoreArgumentsOrdered<ArgumentInfoList, ArgumentOrder>(cursor, tuple);
      return Execute<Sink, Profile>(sink, codes, packed);
    }
  }
};

// These implementation headers form an ordered dependency chain.
// clang-format off
#include "writer/writer_argument.hpp"
#include "writer/writer_integer.hpp"
#if LIBXR_PRINT_ENABLE_FLOAT
#include "writer/writer_float_runtime.hpp"
#include "writer/writer_float_math.hpp"
#include "writer/writer_float_fixed.hpp"
#include "writer/writer_float_general.hpp"
#endif
#include "writer/writer_reader.hpp"
#include "writer/writer_executor.hpp"
// clang-format on
}  // namespace LibXR::Print
