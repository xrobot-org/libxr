#pragma once

// writer 执行器的顶层运行期操作码循环 / Top-level runtime opcode loop for writer executor

// 绑定输出端、码流与参数字节块 / Bind sink, code stream, and packed-argument blob
template <OutputSink Sink>
Writer::Executor<Sink>::Executor(Sink& sink, const uint8_t* codes, const uint8_t* args)
    : sink_(sink), codes_(codes), args_(args)
{
}

// 运行操作码循环直到 End 或首个错误 / Run opcode loop until End or first error
template <OutputSink Sink>
template <FormatProfile Profile>
ErrorCode Writer::Executor<Sink>::Run()
{
  while (true)
  {
    auto op = codes_.ReadOp();
    if (op == FormatOp::END)
    {
      return ErrorCode::OK;
    }

    auto ec = DispatchOp<Profile>(op);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
  }
}

// 分发顶层操作码到特化运行期路径 / Dispatch top-level opcode to specialized runtime path
template <OutputSink Sink>
template <FormatProfile Profile>
ErrorCode Writer::Executor<Sink>::DispatchOp(FormatOp op)
{
  switch (op)
  {
    case FormatOp::TEXT_INLINE:
      return WriteRaw(codes_.ReadInlineText());
    case FormatOp::TEXT_REF:
      return WriteRaw(codes_.ReadTextRef());
    case FormatOp::TEXT_SPACE:
      return WriteRaw(" ");
    case FormatOp::U32_DEC:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32Dec(args_.Read<uint32_t>());
    case FormatOp::I32_DEC:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteI32Dec(args_.Read<int32_t>());
    case FormatOp::U32_ZERO_PAD_WIDTH:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32ZeroPadWidth(codes_.Read<uint8_t>(), args_.Read<uint32_t>());
    case FormatOp::U32_BINARY:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER || !Config::ENABLE_INTEGER_BASE8_16)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32Base<2>(args_.Read<uint32_t>());
    case FormatOp::U32_OCTAL:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER || !Config::ENABLE_INTEGER_BASE8_16)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32Base<8>(args_.Read<uint32_t>());
    case FormatOp::U32_HEX_LOWER:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER || !Config::ENABLE_INTEGER_BASE8_16)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32Base<16>(args_.Read<uint32_t>());
    case FormatOp::U32_HEX_UPPER:
      if constexpr (!HasProfile(Profile, FormatProfile::NARROW_INT) ||
                    !Config::ENABLE_INTEGER || !Config::ENABLE_INTEGER_BASE8_16)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteU32Base<16, true>(args_.Read<uint32_t>());
    case FormatOp::STRING_RAW:
      if constexpr (!HasProfile(Profile, FormatProfile::TEXT_ARG) || !Config::ENABLE_TEXT)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteStringRaw(args_.Read<std::string_view>());
    case FormatOp::CHARACTER_RAW:
      if constexpr (!HasProfile(Profile, FormatProfile::TEXT_ARG) || !Config::ENABLE_TEXT)
      {
        return ErrorCode::STATE_ERR;
      }
      return WriteCharacterRaw(args_.Read<char>());
    case FormatOp::GENERIC_FIELD:
      if constexpr (!HasProfile(Profile, FormatProfile::GENERIC))
      {
        return ErrorCode::STATE_ERR;
      }
      return DispatchGenericField<Profile>(codes_.ReadFormatType());
    case FormatOp::END:
    default:
      return ErrorCode::STATE_ERR;
  }
}
