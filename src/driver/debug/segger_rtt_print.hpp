// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <string_view>
#include <utility>

#include "libxr_mem.hpp"
#include "print.hpp"
#include "segger_rtt.hpp"

namespace LibXR::Debug
{

/** @brief 格式化写入策略 / Formatted output write policy. */
enum class RttPrintWritePolicy : uint8_t
{
  SKIP,       ///< 整块跳过 / Skip an entire block.
  TRIM,       ///< 保留可写前缀 / Retain the writable prefix.
  OVERWRITE,  ///< 离线覆盖最旧数据 / Overwrite oldest offline data.
};

/**
 * @brief 栈上分块格式化输出端 / Stack-buffered formatted output sink.
 * @tparam CHUNK_SIZE 每次发布的最大字节数 / Maximum bytes per publication.
 * @pre 每通道仅一个写者，或使用外部串行化 / Single writer or external serialization.
 * @warning OVERWRITE 仅用于无实时探针的离线通道 / OVERWRITE requires an offline channel
 * with no live probe, as documented by SeggerRtt::WriteWithOverwriteNoLock.
 * @note 不自动析构刷新；调用 Flush 检查丢弃 / Call Flush explicitly to observe loss.
 */
template <size_t CHUNK_SIZE = 64u>
class SeggerRttSink
{
 public:
  static_assert(CHUNK_SIZE >= 16u, "CHUNK_SIZE must be at least 16");

  /**
   * @brief 选择通道与非阻塞模式 / Select a channel and non-blocking mode.
   * @param up_index 上行通道索引 / Up-channel index.
   * @param mode 写入模式 / Write mode.
   */
  explicit SeggerRttSink(uint32_t up_index,
                         SeggerRtt::Mode mode = SeggerRtt::Mode::NO_BLOCK_SKIP) noexcept
      : SeggerRttSink(up_index, mode == SeggerRtt::Mode::NO_BLOCK_SKIP
                                    ? RttPrintWritePolicy::SKIP
                                : mode == SeggerRtt::Mode::NO_BLOCK_TRIM
                                    ? RttPrintWritePolicy::TRIM
                                    : static_cast<RttPrintWritePolicy>(255u))
  {
  }

  /**
   * @brief 显式选择含覆盖的策略 / Select an explicit policy including overwrite.
   * @param up_index 上行通道索引 / Up-channel index.
   * @param policy 写入策略 / Write policy.
   */
  SeggerRttSink(uint32_t up_index, RttPrintWritePolicy policy) noexcept
      : up_index_(up_index), policy_(policy)
  {
  }

  /**
   * @brief 缓冲格式片段，满后发布 / Buffer format fragments and publish full blocks.
   * @param chunk 格式片段 / Formatted fragment.
   * @return OK 或 FULL；首次无效覆盖返回 FAILED / OK or FULL; invalid overwrite gives
   * FAILED.
   */
  [[nodiscard]] LIBXR_ALWAYS_INLINE ErrorCode Write(std::string_view chunk) noexcept
  {
    if (!overflowed_ && chunk.size() <= CHUNK_SIZE - used_) [[likely]]
    {
      LibXR::Memory::FastCopy(buf_ + used_, chunk.data(), chunk.size());
      used_ += chunk.size();
      return ErrorCode::OK;
    }
    return WriteSlow(chunk);
  }

  /**
   * @brief 发布剩余字节 / Publish the remaining buffered bytes.
   * @return OK、FULL 或 FAILED / Publication status.
   */
  [[nodiscard]] ErrorCode Flush() noexcept
  {
    if (overflowed_)
    {
      return ErrorCode::FULL;
    }
    if (used_ == 0u)
    {
      return ErrorCode::OK;
    }
    const size_t len = used_;
    used_ = 0u;
    return Publish(buf_, len);
  }

  /** @brief 已提交的新字节累计数，含后续被覆盖的字节 / Total new bytes committed,
   * including later overwritten bytes. */
  [[nodiscard]] size_t WrittenBytes() const noexcept { return total_written_; }

  /** @brief 是否曾溢出或通道无效 / Whether output overflowed or the channel was invalid.
   */
  [[nodiscard]] bool Overflowed() const noexcept { return overflowed_; }

 private:
  LIBXR_NOINLINE ErrorCode WriteSlow(std::string_view chunk) noexcept
  {
    if (overflowed_) [[unlikely]]
    {
      return ErrorCode::FULL;
    }
    while (!chunk.empty())
    {
      const size_t remaining = CHUNK_SIZE - used_;
      if (chunk.size() <= remaining) [[likely]]
      {
        LibXR::Memory::FastCopy(buf_ + used_, chunk.data(), chunk.size());
        used_ += chunk.size();
        return ErrorCode::OK;
      }
      if (used_ == 0u)
      {
        const ErrorCode ec = Publish(chunk.data(), CHUNK_SIZE);
        if (ec != ErrorCode::OK)
        {
          return ec;
        }
        chunk.remove_prefix(CHUNK_SIZE);
        continue;
      }
      if (remaining > 0u)
      {
        LibXR::Memory::FastCopy(buf_ + used_, chunk.data(), remaining);
        used_ += remaining;
        chunk.remove_prefix(remaining);
      }
      const ErrorCode ec = Flush();
      if (ec != ErrorCode::OK)
      {
        return ec;
      }
    }
    return ErrorCode::OK;
  }

  /** @brief 发布单块并记录截断 / Publish one block and record truncation. */
  ErrorCode Publish(const char* data, size_t size) noexcept
  {
    size_t written = 0u;
    switch (policy_)
    {
      case RttPrintWritePolicy::SKIP:
        written = SeggerRtt::WriteSkipNoLock(up_index_, data, size);
        break;
      case RttPrintWritePolicy::TRIM:
        written = SeggerRtt::WriteTrimNoLock(up_index_, data, size);
        break;
      case RttPrintWritePolicy::OVERWRITE:
        written = SeggerRtt::WriteWithOverwriteNoLock(up_index_, data, size);
        break;
      default:
        overflowed_ = true;
        return ErrorCode::FAILED;
    }
    total_written_ += written;
    // Overwrite may retain fewer than size bytes successfully on a tiny ring.
    if (policy_ == RttPrintWritePolicy::OVERWRITE && written > 0u)
    {
      return ErrorCode::OK;
    }
    if (written < size)
    {
      overflowed_ = true;
      used_ = 0u;
      return policy_ == RttPrintWritePolicy::OVERWRITE ? ErrorCode::FAILED
                                                       : ErrorCode::FULL;
    }
    return ErrorCode::OK;
  }

  const uint32_t up_index_;           ///< 上行通道索引 / Up-channel index.
  const RttPrintWritePolicy policy_;  ///< 发布策略 / Publication policy.
  char buf_[CHUNK_SIZE];              ///< 栈上缓冲 / Stack buffer.
  size_t used_ = 0u;                  ///< 暂存字节数 / Buffered bytes.
  size_t total_written_ = 0u;         ///< 累计提交字节 / Total committed bytes.
  bool overflowed_ = false;           ///< 首次溢出后停止 / Stop after first overflow.
};

/**
 * @brief 无堆分配写入编译格式并刷新 / Write a compiled format without heap allocation.
 * @tparam CHUNK_SIZE 栈缓冲字节数 / Stack buffer size in bytes.
 * @param up_index 上行通道索引 / Up-channel index.
 * @param policy 写入策略 / Write policy.
 * @param format 编译格式 / Compiled format.
 * @param args 格式参数 / Format arguments.
 * @return 实际提交字节数，错误时保留已提交前缀 / Committed bytes, including prefix on
 * error.
 * @pre ISR 调用须满足单写者及参数格式化的 ISR 安全前提 / ISR use requires a single writer
 * and ISR-safe argument formatting.
 */
template <size_t CHUNK_SIZE = 64u, typename Format, typename... Args>
  requires requires(SeggerRttSink<CHUNK_SIZE>& sink, const Format& format,
                    Args&&... args) {
    Print::Write(sink, format, std::forward<Args>(args)...);
  }
[[nodiscard]] size_t WriteFormattedNoLock(uint32_t up_index, RttPrintWritePolicy policy,
                                          const Format& format, Args&&... args) noexcept
{
  SeggerRttSink<CHUNK_SIZE> sink(up_index, policy);
  if (Print::Write(sink, format, std::forward<Args>(args)...) == ErrorCode::OK)
  {
    (void)sink.Flush();
  }
  return sink.WrittenBytes();
}

/** @brief 以显式模式写入编译格式 / Write a compiled format with an explicit mode. */
template <size_t CHUNK_SIZE = 64u, typename Format, typename... Args>
  requires requires(SeggerRttSink<CHUNK_SIZE>& sink, const Format& format,
                    Args&&... args) {
    Print::Write(sink, format, std::forward<Args>(args)...);
  }
[[nodiscard]] size_t WriteFormattedNoLock(uint32_t up_index, SeggerRtt::Mode mode,
                                          const Format& format, Args&&... args) noexcept
{
  const auto policy = mode == SeggerRtt::Mode::NO_BLOCK_SKIP ? RttPrintWritePolicy::SKIP
                      : mode == SeggerRtt::Mode::NO_BLOCK_TRIM
                          ? RttPrintWritePolicy::TRIM
                          : static_cast<RttPrintWritePolicy>(255u);
  return WriteFormattedNoLock<CHUNK_SIZE>(up_index, policy, format,
                                          std::forward<Args>(args)...);
}

/** @brief 默认以 SKIP 写入编译格式 / Write a compiled format using SKIP by default. */
template <size_t CHUNK_SIZE = 64u, typename Format, typename... Args>
  requires requires(SeggerRttSink<CHUNK_SIZE>& sink, const Format& format,
                    Args&&... args) {
    Print::Write(sink, format, std::forward<Args>(args)...);
  }
[[nodiscard]] size_t WriteFormattedNoLock(uint32_t up_index, const Format& format,
                                          Args&&... args) noexcept
{
  return WriteFormattedNoLock<CHUNK_SIZE>(up_index, SeggerRtt::Mode::NO_BLOCK_SKIP,
                                          format, std::forward<Args>(args)...);
}

/**
 * @brief 编译期检查 printf 格式并输出 / Emit a compile-time checked printf format.
 * @tparam Source printf 格式字面量 / Printf literal.
 * @tparam CHUNK_SIZE 栈缓冲字节数 / Stack buffer size.
 * @tparam MODE 非阻塞策略 / Non-blocking policy.
 * @param up_index 上行通道索引 / Up-channel index.
 * @param args 格式参数 / Format arguments.
 * @return 实际提交字节数 / Committed byte count.
 */
template <Print::Text Source, size_t CHUNK_SIZE = 64u,
          SeggerRtt::Mode MODE = SeggerRtt::Mode::NO_BLOCK_SKIP, typename... Args>
[[nodiscard]] size_t PrintfNoLock(uint32_t up_index, Args&&... args) noexcept
{
  constexpr auto format = Print::Printf::Build<Source>();
  return WriteFormattedNoLock<CHUNK_SIZE>(up_index, MODE, format,
                                          std::forward<Args>(args)...);
}

/**
 * @brief 编译期检查花括号格式并输出 / Emit a compile-time checked brace format.
 * @tparam Source 花括号格式字面量 / Brace format literal.
 * @tparam CHUNK_SIZE 栈缓冲字节数 / Stack buffer size.
 * @tparam MODE 非阻塞策略 / Non-blocking policy.
 * @param up_index 上行通道索引 / Up-channel index.
 * @param args 格式参数 / Format arguments.
 * @return 实际提交字节数 / Committed byte count.
 */
template <Print::Text Source, size_t CHUNK_SIZE = 64u,
          SeggerRtt::Mode MODE = SeggerRtt::Mode::NO_BLOCK_SKIP, typename... Args>
[[nodiscard]] size_t PrintNoLock(uint32_t up_index, Args&&... args) noexcept
{
  constexpr LibXR::Format<Source> format{};
  return WriteFormattedNoLock<CHUNK_SIZE>(up_index, MODE, format,
                                          std::forward<Args>(args)...);
}

}  // namespace LibXR::Debug
