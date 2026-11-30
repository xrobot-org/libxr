#pragma once

#include <cstdint>
#include <utility>

#include "libxr_color.hpp"
#include "libxr_rw.hpp"
#include "libxr_time.hpp"

namespace LibXR
{

/**
 * @brief `logger` 对外包含入口 / Public include entry for `logger`
 *
 * @note 外部代码仍应优先包含这个头；字面量前端选择和日志宏定义已拆到同目录的内部片段。
 *       External code should still include this header first; literal-frontend
 *       selection and log macro definitions are split into internal fragments
 *       in the same directory.
 */

/**
 * @brief logger 字面量前端解析片段 / Logger literal-frontend resolution fragment
 */
#include "literal.hpp"

/**
 * @enum LogLevel
 * @brief 日志级别枚举 / Log level enumeration
 */
enum class LogLevel : uint8_t
{
  XR_LOG_LEVEL_ERROR = 0,  ///< 错误信息 / Error message
  XR_LOG_LEVEL_WARN = 1,   ///< 警告信息 / Warning message
  XR_LOG_LEVEL_PASS = 2,   ///< 通过信息 / Pass message
  XR_LOG_LEVEL_INFO = 3,   ///< 一般信息 / Informational message
  XR_LOG_LEVEL_DEBUG = 4,  ///< 调试信息 / Debug message
};

/**
 * @struct LogData
 * @brief 日志数据结构体 / Log data structure
 */
struct LogData
{
  LogLevel level;                        ///< 日志级别 / Log level
  const char* file;                      ///< 文件名指针 / Source file name pointer
  uint32_t line;                         ///< 行号 / Line number
  char message[XR_LOG_MESSAGE_MAX_LEN];  ///< 日志消息内容 / Log message content
};

/**
 * @class Logger
 * @brief 日志管理器 / LibXR Logger Manager
 */
class Logger
{
 public:
  /**
   * @brief 初始化日志主题 / Initialize the log topic
   *
   * @note
   * 仅用于堆与互斥量后端已就绪的普通（非中断）执行上下文：若另一线程正在执行初始化，
   *       本函数可能调用 `Thread::Sleep(1)` 等待其完成。禁止在中断服务例程（ISR）中调用，
   *       亦禁止在初始化尚未完成前于同一执行流内重入。
   *       For normal (non-ISR) execution context once heap and `Mutex` backends are
   *       ready: if another thread is initializing `/xr/log`, callers wait via
   *       `Thread::Sleep(1)`. Calling from an ISR or re-entering on the same execution
   *       flow during initialization is forbidden.
   */
  static void Init();

  /**
   * @brief 发布一条字面量日志 / Publish one literal log message
   * @param level 日志级别 / Log level
   * @param file 来源文件名 / Source file name
   * @param line 行号 / Line number
   * @param args 格式参数 / Format arguments
   *
   * @note 仅用于普通（非中断）执行上下文，需堆与互斥量后端就绪：首次调用会惰性初始化
   *       `/xr/log`（并发等待期间可能调用 `Thread::Sleep(1)`），且发布始终经由带互斥量的
   *       `Topic` 路径——即便预先完成 `Init()`，本函数仍非
   * ISR-safe，且初始化期间禁止重入。 For normal (non-ISR) execution context with heap and
   * `Mutex` backends ready: the first call lazily initializes `/xr/log` (concurrent
   * callers wait via `Thread::Sleep(1)`), and publishing always uses a mutex-backed
   * `Topic`. Even after `Init()` completes, `Publish()` is not ISR-safe and must not be
   *       re-entered during initialization.
   */
  template <Print::Text Source, typename... Args>
  static void Publish(LogLevel level, const char* file, uint32_t line, Args&&... args)
  {
    constexpr auto frontend =
        Detail::LoggerLiteral::SelectFrontend<Detail::LoggerLiteral::Frontend::Auto,
                                              Source, Args...>();
    PublishSelected<frontend, Source>(level, file, line, std::forward<Args>(args)...);
  }

  /**
   * @brief 发布一条带显式前端标签的字面量日志 / Publish one literal log message
   *        with an explicit frontend tag
   * @param level 日志级别 / Log level
   * @param file 来源文件名 / Source file name
   * @param line 行号 / Line number
   * @param args 格式参数 / Format arguments
   *
   * @note 仅用于普通（非中断）执行上下文，需堆与互斥量后端就绪：首次调用会惰性初始化
   *       `/xr/log`（并发等待期间可能调用 `Thread::Sleep(1)`），且发布始终经由带互斥量的
   *       `Topic` 路径——即便预先完成 `Init()`，本函数仍非
   * ISR-safe，且初始化期间禁止重入。 For normal (non-ISR) execution context with heap and
   * `Mutex` backends ready: the first call lazily initializes `/xr/log` (concurrent
   * callers wait via `Thread::Sleep(1)`), and publishing always uses a mutex-backed
   * `Topic`. Even after `Init()` completes, `Publish()` is not ISR-safe and must not be
   *       re-entered during initialization.
   */
  template <Detail::LoggerLiteral::Frontend Forced, Print::Text Source, typename... Args>
  static void Publish(LogLevel level, const char* file, uint32_t line, Args&&... args)
  {
    static_assert(
        Forced != Detail::LoggerLiteral::Frontend::Auto,
        "LibXR::Logger: explicit literal tag must be XR_FMT(...) or XR_PRINTF(...)");

    constexpr auto frontend =
        Detail::LoggerLiteral::SelectFrontend<Forced, Source, Args...>();
    PublishSelected<frontend, Source>(level, file, line, std::forward<Args>(args)...);
  }

 private:
  /**
   * @brief 按已确定前端发布一条日志
   *        Publish one log entry under the already selected frontend
   * @tparam FrontendMode 已选定的日志字面量前端 / Already selected literal frontend
   * @tparam Source 日志源串 / Log source literal
   * @tparam Args 格式参数类型 / Format argument types
   * @param level 日志级别 / Log level
   * @param file 来源文件名 / Source file name
   * @param line 行号 / Line number
   * @param args 格式参数 / Format arguments
   *
   * @note 惰性初始化日志主题的逻辑已统一收敛在 `PublishToTopic()`；这里负责把格式化后的
   *       文本写进固定 `LogData` 缓冲区。
   *       Lazy logger-topic initialization is handled inside `PublishToTopic()`; this
   *       path formats the final text into the fixed `LogData` buffer.
   */
  template <Detail::LoggerLiteral::Frontend FrontendMode, Print::Text Source,
            typename... Args>
  static void PublishSelected(LogLevel level, const char* file, uint32_t line,
                              Args&&... args)
  {
    LogData data;
    data.level = level;
    data.file = file;
    data.line = line;

    if constexpr (FrontendMode == Detail::LoggerLiteral::Frontend::Format)
    {
      constexpr LibXR::Format<Source> format{};
      auto written = Print::FormatIntoBuffer(data.message, sizeof(data.message), format,
                                             std::forward<Args>(args)...);
      UNUSED(written);
    }
    else
    {
      constexpr auto format = Print::Printf::Build<Source>();
      auto written = Print::FormatIntoBuffer(data.message, sizeof(data.message), format,
                                             std::forward<Args>(args)...);
      UNUSED(written);
    }

    PublishToTopic(data);
  }

  /**
   * @brief 把一条日志数据发布到内部日志 topic
   *        Publish one log record into the internal log topic
   * @param data 待发布日志 / Log record to publish
   */
  static void PublishToTopic(LogData& data);
};

}  // namespace LibXR

/**
 * @brief logger 宏表面片段 / Logger macro-surface fragment
 */
#include "macros.hpp"
