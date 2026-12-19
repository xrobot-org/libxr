#pragma once

/**
 * @brief 运行期执行器中 `GenericField` 的分发桥接函数 / `GenericField` dispatch bridges
 * for the runtime executor
 */

/**
 * @brief 读取一个有符号载荷并转发给具体有符号写出路径 / Read one signed payload and
 * forward it to the concrete signed writer
 * @tparam Int 有符号打包存储类型 / Signed packed-storage type
 * @return 返回具体有符号字段写出结果 / Returns the concrete signed-field write result
 */
template <OutputSink Sink>
template <std::signed_integral Int>
ErrorCode Writer::Executor<Sink>::DispatchSignedField()
{
  return WriteSigned(codes_.ReadSpec(), args_.Read<Int>());
}

/**
 * @brief 读取一个无符号载荷并转发给选定的整数语义写出路径 / Read one unsigned payload and
 * forward it to the selected integer semantic writer
 * @tparam Type 运行期整数语义类型 / Runtime integer semantic type
 * @tparam UInt 无符号打包存储类型 / Unsigned packed-storage type
 * @return 返回选定整数语义路径的写出结果 / Returns the selected integer-field write
 * result
 */
template <OutputSink Sink>
template <FormatType Type, std::unsigned_integral UInt>
ErrorCode Writer::Executor<Sink>::DispatchUnsignedField()
{
  return DispatchUnsigned<Type>(codes_.ReadSpec(), args_.Read<UInt>());
}

#if LIBXR_PRINT_ENABLE_FLOAT
/**
 * @brief 读取一个浮点载荷并转发给选定的浮点语义写出路径 / Read one float payload and
 * forward it to the selected float semantic writer
 * @tparam Type 运行期浮点语义类型 / Runtime float semantic type
 * @tparam Float 打包浮点存储类型 / Packed float storage type
 * @return 返回选定浮点语义路径的写出结果 / Returns the selected float-field write result
 */
template <OutputSink Sink>
template <FormatType Type, typename Float>
ErrorCode Writer::Executor<Sink>::DispatchFloatField()
{
  return WriteFloat(Type, codes_.ReadSpec(), args_.Read<Float>());
}
#endif

/**
 * @brief 读取一个指针载荷并走指针字段写出路径 / Read one pointer payload and write it
 * through the pointer field path
 * @return 返回指针字段写出结果 / Returns the pointer-field write result
 */
template <OutputSink Sink>
ErrorCode Writer::Executor<Sink>::DispatchPointerField()
{
  return WritePointer(codes_.ReadSpec(), args_.Read<uintptr_t>());
}

/**
 * @brief 读取一个字符载荷并走字符字段写出路径 / Read one character payload and write it
 * through the character field path
 * @return 返回字符字段写出结果 / Returns the character-field write result
 */
template <OutputSink Sink>
ErrorCode Writer::Executor<Sink>::DispatchCharacterField()
{
  return WriteCharacter(codes_.ReadSpec(), args_.Read<char>());
}

/**
 * @brief 读取一个字符串载荷并走字符串字段写出路径 / Read one string payload and write it
 * through the string field path
 * @return 返回字符串字段写出结果 / Returns the string-field write result
 */
template <OutputSink Sink>
ErrorCode Writer::Executor<Sink>::DispatchStringField()
{
  return WriteString(codes_.ReadSpec(), args_.Read<std::string_view>());
}

/**
 * @brief 将一个 `GenericField` 语义类型分发到具体宽回退写出路径 / Dispatch one
 * `GenericField` semantic type to the concrete wide fallback writer
 * @param type 当前 `GenericField` 携带的运行期语义类型 / Runtime semantic type carried by
 * this `GenericField`
 * @return 返回具体宽回退路径的写出结果 / Returns the concrete wide-path write result
 */
template <OutputSink Sink>
template <FormatProfile Profile>
ErrorCode Writer::Executor<Sink>::DispatchGenericField(FormatType type)
{
  switch (type)
  {
    case FormatType::SIGNED32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_SIGNED32) &&
                    Config::ENABLE_INTEGER)
      {
        return DispatchSignedField<int32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::SIGNED64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_SIGNED64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchSignedField<int64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::UNSIGNED32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_UNSIGNED32) &&
                    Config::ENABLE_INTEGER)
      {
        return DispatchUnsignedField<FormatType::UNSIGNED32, uint32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::UNSIGNED64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_UNSIGNED64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchUnsignedField<FormatType::UNSIGNED64, uint64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::BINARY32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_BINARY32) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16)
      {
        return DispatchUnsignedField<FormatType::BINARY32, uint32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::BINARY64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_BINARY64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16 &&
                    Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchUnsignedField<FormatType::BINARY64, uint64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::OCTAL32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_OCTAL32) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16)
      {
        return DispatchUnsignedField<FormatType::OCTAL32, uint32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::OCTAL64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_OCTAL64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16 &&
                    Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchUnsignedField<FormatType::OCTAL64, uint64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::HEX_LOWER32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_HEX_LOWER32) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16)
      {
        return DispatchUnsignedField<FormatType::HEX_LOWER32, uint32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::HEX_LOWER64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_HEX_LOWER64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16 &&
                    Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchUnsignedField<FormatType::HEX_LOWER64, uint64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::HEX_UPPER32:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_HEX_UPPER32) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16)
      {
        return DispatchUnsignedField<FormatType::HEX_UPPER32, uint32_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::HEX_UPPER64:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_HEX_UPPER64) &&
                    Config::ENABLE_INTEGER && Config::ENABLE_INTEGER_BASE8_16 &&
                    Config::ENABLE_INTEGER_64BIT)
      {
        return DispatchUnsignedField<FormatType::HEX_UPPER64, uint64_t>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::POINTER:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_POINTER) &&
                    Config::ENABLE_POINTER)
      {
        return DispatchPointerField();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::CHARACTER:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_CHARACTER) &&
                    Config::ENABLE_TEXT)
      {
        return DispatchCharacterField();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::STRING:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_STRING) &&
                    Config::ENABLE_TEXT)
      {
        return DispatchStringField();
      }
      return ErrorCode::STATE_ERR;
#if LIBXR_PRINT_ENABLE_FLOAT
    case FormatType::FLOAT_FIXED:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_FLOAT_FIXED) &&
                    FloatEnabled(FormatType::FLOAT_FIXED))
      {
        return DispatchFloatField<FormatType::FLOAT_FIXED, float>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::DOUBLE_FIXED:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_DOUBLE_FIXED) &&
                    FloatEnabled(FormatType::DOUBLE_FIXED))
      {
        return DispatchFloatField<FormatType::DOUBLE_FIXED, double>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::FLOAT_SCIENTIFIC:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_FLOAT_SCIENTIFIC) &&
                    FloatEnabled(FormatType::FLOAT_SCIENTIFIC))
      {
        return DispatchFloatField<FormatType::FLOAT_SCIENTIFIC, float>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::DOUBLE_SCIENTIFIC:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_DOUBLE_SCIENTIFIC) &&
                    FloatEnabled(FormatType::DOUBLE_SCIENTIFIC))
      {
        return DispatchFloatField<FormatType::DOUBLE_SCIENTIFIC, double>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::FLOAT_GENERAL:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_FLOAT_GENERAL) &&
                    FloatEnabled(FormatType::FLOAT_GENERAL))
      {
        return DispatchFloatField<FormatType::FLOAT_GENERAL, float>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::DOUBLE_GENERAL:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_DOUBLE_GENERAL) &&
                    FloatEnabled(FormatType::DOUBLE_GENERAL))
      {
        return DispatchFloatField<FormatType::DOUBLE_GENERAL, double>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::LONG_DOUBLE_FIXED:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_LONG_DOUBLE_FIXED) &&
                    FloatEnabled(FormatType::LONG_DOUBLE_FIXED))
      {
        return DispatchFloatField<FormatType::LONG_DOUBLE_FIXED, long double>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::LONG_DOUBLE_SCIENTIFIC:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_LONG_DOUBLE_SCIENTIFIC) &&
                    FloatEnabled(FormatType::LONG_DOUBLE_SCIENTIFIC))
      {
        return DispatchFloatField<FormatType::LONG_DOUBLE_SCIENTIFIC, long double>();
      }
      return ErrorCode::STATE_ERR;
    case FormatType::LONG_DOUBLE_GENERAL:
      if constexpr (HasProfile(Profile, FormatProfile::GENERIC_LONG_DOUBLE_GENERAL) &&
                    FloatEnabled(FormatType::LONG_DOUBLE_GENERAL))
      {
        return DispatchFloatField<FormatType::LONG_DOUBLE_GENERAL, long double>();
      }
      return ErrorCode::STATE_ERR;
#endif
    case FormatType::TEXT_INLINE:
    case FormatType::TEXT_REF:
    case FormatType::TEXT_SPACE:
    case FormatType::END:
    default:
      return ErrorCode::STATE_ERR;
  }
}
