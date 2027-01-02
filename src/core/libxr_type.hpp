#pragma once

#include <cstring>
#include <string>
#include <string_view>
#include <type_traits>

#include "libxr_def.hpp"

namespace LibXR
{

namespace Detail
{
/**
 * @brief 仅裁掉数组末尾的一个 `\\0`；其余字节按原始数据保留。
 *        Trim at most one trailing `\\0` from a bounded char array and keep all
 *        preceding bytes untouched.
 */
template <size_t N>
[[nodiscard]] constexpr size_t TrailingNulTrimmedArraySize(char (&data)[N]) noexcept
{
  return (data[N - 1] == '\0') ? (N - 1) : N;
}

template <size_t N>
[[nodiscard]] constexpr size_t TrailingNulTrimmedArraySize(const char (&data)[N]) noexcept
{
  return (data[N - 1] == '\0') ? (N - 1) : N;
}

/**
 * @brief `std::string` 或 `std::string_view`（忽略 cv 和引用）。通用对象构造函数会取这类
 *        对象本身的字节而不是文本，因此它们不能隐式转换为 `RawData` / `ConstRawData`。
 *        `std::string` or `std::string_view`, ignoring cv and reference. The generic
 *        object constructors would view the object's own bytes instead of the text, so
 *        these types do not convert implicitly to `RawData` / `ConstRawData`.
 */
template <typename T>
concept StdStringOrView = std::is_same_v<std::remove_cvref_t<T>, std::string> ||
                          std::is_same_v<std::remove_cvref_t<T>, std::string_view>;

/**
 * @brief 显式禁止隐式转为 `RawData` / `ConstRawData` 的自描述值类型（例如
 * `HardwareID`）。 Value types (such as `HardwareID`) that opt out of implicit `RawData`
 * / `ConstRawData` construction so callers must call `.Data()`.
 */
template <typename T>
concept NonRawViewable =
    requires { typename std::remove_cvref_t<T>::LibXRDisableRawView; };
}  // namespace Detail

/**
 * @brief 可写原始数据视图（不拥有数据，调用方须保证被引用对象在使用期间有效可写） /
 *        Non-owning mutable raw data view (caller keeps pointee alive and writable)
 */
class RawData
{
 public:
  /// @brief 按地址与字节数构造 / Construct from address and byte size
  RawData(void* addr, size_t size) : addr_(addr), size_(size) {}

  /// @brief 默认构造为空视图 / Default-construct empty view
  RawData() = default;

  /// @brief 从可写对象构造视图（大小为 `sizeof(DataType)`） / Construct from writable
  /// object (`sizeof(DataType)`)
  template <typename DataType>
    requires(!std::is_const_v<DataType> &&
             !std::is_pointer_v<std::remove_cvref_t<DataType>> &&
             !std::is_null_pointer_v<std::remove_cvref_t<DataType>> &&
             !std::is_same_v<std::remove_cvref_t<DataType>, RawData> &&
             !Detail::StdStringOrView<DataType> && !Detail::NonRawViewable<DataType>)
  RawData(DataType& data) : addr_(&data), size_(sizeof(DataType))
  {
  }

  /// @brief 禁止 `std::string` 隐式转换，请显式使用 `RawData(text)` / Deleted; use
  /// `RawData(text)`
  template <typename Text>
    requires(std::is_same_v<Text, std::string>)
  RawData(Text&) = delete;  // 用 RawData(text) / Use RawData(text)

  /// @brief 禁止标记了 `LibXRDisableRawView` 的类型隐式转换 / Disallow opt-out types
  template <typename T>
    requires(Detail::NonRawViewable<T>)
  RawData(T&) = delete;

  /// @brief 拷贝构造 / Copy constructor
  RawData(const RawData& data) = default;

  /// @brief 从 `char*` 构造（不含 `\0`；空视图请用 `RawData{nullptr, 0}`） / Construct
  /// from `char*` (excluding `\0`; use `RawData{nullptr, 0}` for empty)
  template <typename CharPtr>
    requires(std::is_same_v<std::remove_cvref_t<CharPtr>, char*>)
  RawData(CharPtr&& data) : addr_(data), size_(data != nullptr ? std::strlen(data) : 0)
  {
  }

  /// @brief 从可写字符数组构造（仅裁掉末尾单个 `\0`） / Construct from char array
  /// (trims at most one trailing `\0`)
  template <size_t N>
  RawData(char (&data)[N]) : addr_(data), size_(Detail::TrailingNulTrimmedArraySize(data))
  {
  }

  /// @brief 从可写 `std::string` 显式构造 / Explicit construct from `std::string`
  explicit RawData(std::string& data)
      : addr_(data.empty() ? nullptr : data.data()), size_(data.size())
  {
  }

  /// @brief 拷贝赋值 / Copy assignment
  RawData& operator=(const RawData& data) = default;

  void* addr_ = nullptr;  ///< 数据起始地址 / Data start address
  size_t size_ = 0;       ///< 数据字节数 / Data size in bytes
};

/**
 * @brief 只读原始数据视图（不拥有数据，调用方须保证被引用对象在使用期间有效） /
 *        Non-owning read-only raw data view (caller keeps pointee alive)
 */
class ConstRawData
{
 public:
  /// @brief 按地址与字节数构造 / Construct from address and byte size
  ConstRawData(const void* addr, size_t size) : addr_(addr), size_(size) {}

  /// @brief 默认构造为空视图 / Default-construct empty view
  ConstRawData() = default;

  /// @brief 从对象构造只读视图（大小为 `sizeof(DataType)`） / Construct from object
  /// (`sizeof(DataType)`)
  template <typename DataType>
    requires(!std::is_pointer_v<std::remove_cvref_t<DataType>> &&
             !std::is_null_pointer_v<std::remove_cvref_t<DataType>> &&
             !std::is_same_v<std::remove_cvref_t<DataType>, ConstRawData> &&
             !std::is_same_v<std::remove_cvref_t<DataType>, RawData> &&
             !Detail::StdStringOrView<DataType> && !Detail::NonRawViewable<DataType>)
  ConstRawData(const DataType& data)
      : addr_(reinterpret_cast<const DataType*>(&data)), size_(sizeof(DataType))
  {
  }

  /// @brief 禁止 `std::string`/`string_view` 隐式转换，请显式使用 `ConstRawData(text)`
  ///        / Deleted; use `ConstRawData(text)`
  template <typename Text>
    requires(Detail::StdStringOrView<Text>)
  ConstRawData(const Text&) = delete;  // 用 ConstRawData(text) / Use ConstRawData(text)

  /// @brief 禁止标记了 `LibXRDisableRawView` 的类型隐式转换，请调用 `.Data()` /
  ///        Disallow opt-out types; call `.Data()` explicitly
  template <typename T>
    requires(Detail::NonRawViewable<T>)
  ConstRawData(const T&) = delete;

  /// @brief 拷贝构造 / Copy constructor
  ConstRawData(const ConstRawData& data) = default;

  /// @brief 从 `RawData` 构造 / Construct from `RawData`
  ConstRawData(const RawData& data) : addr_(data.addr_), size_(data.size_) {}

  /// @brief 从 C 字符串指针构造（不含 `\0`；空视图请用 `ConstRawData{nullptr, 0}`） /
  ///        Construct from C string (excluding `\0`; use `ConstRawData{nullptr, 0}`)
  template <typename CharPtr>
    requires(std::is_pointer_v<std::remove_cvref_t<CharPtr>> &&
             std::is_same_v<
                 std::remove_cv_t<std::remove_pointer_t<std::remove_cvref_t<CharPtr>>>,
                 char> &&
             !std::is_volatile_v<std::remove_pointer_t<std::remove_cvref_t<CharPtr>>>)
  ConstRawData(CharPtr&& data)
      : addr_(data),
        size_(data != nullptr ? std::strlen(static_cast<const char*>(data)) : 0)
  {
  }

  /// @brief 从 `std::string` 显式构造 / Explicit construct from `std::string`
  explicit ConstRawData(const std::string& data)
      : addr_(data.empty() ? nullptr : data.data()), size_(data.size())
  {
  }

  /// @brief 从 `std::string_view` 显式构造 / Explicit construct from `std::string_view`
  explicit ConstRawData(std::string_view data)
      : addr_(data.empty() ? nullptr : data.data()), size_(data.size())
  {
  }

  /// @brief 从字符数组构造（仅裁掉末尾单个 `\0`） / Construct from char array (trims
  /// at most one trailing `\0`)
  template <size_t N>
  ConstRawData(char (&data)[N])
      : addr_(reinterpret_cast<const void*>(data)),
        size_(Detail::TrailingNulTrimmedArraySize(data))
  {
  }

  /// @brief 从常量字符数组构造（仅裁掉末尾单个 `\0`） / Construct from const char
  /// array (trims at most one trailing `\0`)
  template <size_t N>
  ConstRawData(const char (&data)[N])
      : addr_(reinterpret_cast<const void*>(data)),
        size_(Detail::TrailingNulTrimmedArraySize(data))
  {
  }

  /**
   * @brief 赋值运算符重载。
   *        Overloaded assignment operator.
   *
   * @param data 另一个 `ConstRawData` 对象。
   *             Another `ConstRawData` object.
   * @return 返回赋值后的 `ConstRawData` 对象引用。
   *         Returns a reference to the assigned `ConstRawData` object.
   */
  ConstRawData& operator=(const ConstRawData& data) = default;

  const void* addr_ = nullptr;  ///< 数据起始地址 / Data start address
  size_t size_ = 0;             ///< 数据字节数 / Data size in bytes
};

/**
 * @brief 类型标识符生成器 / RTTI-free type identifier generator
 */
class TypeID
{
 public:
  using ID = const void*;  ///< 类型唯一标识符指针类型 / Type alias for the unique type ID
                           ///< pointer.

  /**
   * @brief 获取类型的唯一标识符 / Get a unique identifier for type `T`
   * @tparam T 目标类型 / Target type
   * @return 类型唯一标识符指针 / Unique type identifier pointer
   */
  template <typename T>
  static ID GetID()
  {
    static char id;  // NOLINT
    return &id;
  }
};

}  // namespace LibXR
