#pragma once

#include <cstdint>
#include <utility>

#include "libxr_color.hpp"
#include "libxr_rw.hpp"
#include "libxr_time.hpp"

namespace LibXR
{

#include "literal.hpp"

/// @brief 日志级别 / Log level
enum class LogLevel : uint8_t
{
  XR_LOG_LEVEL_ERROR = 0,  ///< 错误 / Error
  XR_LOG_LEVEL_WARN = 1,   ///< 警告 / Warning
  XR_LOG_LEVEL_PASS = 2,   ///< 通过 / Pass
  XR_LOG_LEVEL_INFO = 3,   ///< 信息 / Info
  XR_LOG_LEVEL_DEBUG = 4,  ///< 调试 / Debug
};

/// @brief 日志消息结构体 / Log record struct
struct LogData
{
  LogLevel level;                        ///< 日志级别 / Log level
  const char* file;                      ///< 来源文件名 / Source file name
  uint32_t line;                         ///< 行号 / Line number
  char message[XR_LOG_MESSAGE_MAX_LEN];  ///< 格式化消息内容 / Formatted message
};

/// @brief 日志管理器 / LibXR Logger Manager
class Logger
{
 public:
  /**
   * @brief 初始化 `/xr/log` 主题（仅非 ISR 且堆/互斥量就绪时调用；禁止初始化期间重入） /
   *        Initialize `/xr/log` topic (non-ISR with heap/mutex ready; no reentry)
   * @note 并发初始化时等待方会调用 `Thread::Sleep(1)` / Concurrent callers wait via
   *       `Thread::Sleep(1)`
   */
  static void Init();

  /**
   * @brief 发布一条字面量日志（非 ISR-safe，使用带互斥量的 `Topic` 并惰性初始化） /
   *        Publish a literal log (not ISR-safe; uses mutex-backed `Topic`, lazy init)
   */
  template <Print::Text Source, typename... Args>
  static void Publish(LogLevel level, const char* file, uint32_t line, Args&&... args)
  {
    constexpr auto FRONTEND =
        Detail::LoggerLiteral::SelectFrontend<Detail::LoggerLiteral::Frontend::AUTO,
                                              Source, Args...>();
    PublishSelected<FRONTEND, Source>(level, file, line, std::forward<Args>(args)...);
  }

  /**
   * @brief 发布带显式前端标签（`XR_FMT`/`XR_PRINTF`）的日志（非 ISR-safe） /
   *        Publish log with explicit frontend tag (`XR_FMT`/`XR_PRINTF`; not ISR-safe)
   */
  template <Detail::LoggerLiteral::Frontend Forced, Print::Text Source, typename... Args>
  static void Publish(LogLevel level, const char* file, uint32_t line, Args&&... args)
  {
    static_assert(
        Forced != Detail::LoggerLiteral::Frontend::AUTO,
        "LibXR::Logger: explicit literal tag must be XR_FMT(...) or XR_PRINTF(...)");

    constexpr auto FRONTEND =
        Detail::LoggerLiteral::SelectFrontend<Forced, Source, Args...>();
    PublishSelected<FRONTEND, Source>(level, file, line, std::forward<Args>(args)...);
  }

 private:
  template <Detail::LoggerLiteral::Frontend FrontendMode, Print::Text Source,
            typename... Args>
  static void PublishSelected(LogLevel level, const char* file, uint32_t line,
                              Args&&... args)
  {
    LogData data;
    data.level = level;
    data.file = file;
    data.line = line;

    if constexpr (FrontendMode == Detail::LoggerLiteral::Frontend::FORMAT)
    {
      constexpr LibXR::Format<Source> FORMAT{};
      auto written = Print::FormatIntoBuffer(data.message, sizeof(data.message), FORMAT,
                                             std::forward<Args>(args)...);
      UNUSED(written);
    }
    else
    {
      constexpr auto FORMAT = Print::Printf::Build<Source>();
      auto written = Print::FormatIntoBuffer(data.message, sizeof(data.message), FORMAT,
                                             std::forward<Args>(args)...);
      UNUSED(written);
    }

    PublishToTopic(data);
  }

  static void PublishToTopic(LogData& data);
};

}  // namespace LibXR

#include "macros.hpp"
