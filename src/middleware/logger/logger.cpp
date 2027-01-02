#include "logger.hpp"

#include <atomic>
#include <cstdint>
#include <type_traits>

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "message.hpp"
#include "thread.hpp"

using namespace LibXR;

namespace
{
constexpr uint32_t INIT_UNINIT = 0U;
constexpr uint32_t INIT_IN_PROGRESS = 1U;
constexpr uint32_t INIT_READY = 2U;
constinit std::atomic<uint32_t> init_state{INIT_UNINIT};
constinit Topic log_topic{};  ///< 日志发布主题 / Log publish topic

static_assert(std::is_trivially_destructible_v<Topic>);
static_assert(std::is_trivially_destructible_v<decltype(log_topic)>);

const char* GetLogColor(LogLevel level)
{
  switch (level)
  {
    case LogLevel::XR_LOG_LEVEL_DEBUG:
      return LIBXR_FOREGROUND_STR[static_cast<uint8_t>(Foreground::MAGENTA)];
    case LogLevel::XR_LOG_LEVEL_INFO:
      return LIBXR_FOREGROUND_STR[static_cast<uint8_t>(Foreground::CYAN)];
    case LogLevel::XR_LOG_LEVEL_PASS:
      return LIBXR_FOREGROUND_STR[static_cast<uint8_t>(Foreground::GREEN)];
    case LogLevel::XR_LOG_LEVEL_WARN:
      return LIBXR_FOREGROUND_STR[static_cast<uint8_t>(Foreground::YELLOW)];
    case LogLevel::XR_LOG_LEVEL_ERROR:
      return LIBXR_FOREGROUND_STR[static_cast<uint8_t>(Foreground::RED)];
    default:
      return "";
  }
}

const char* LogLevelToString(LogLevel level)
{
  switch (level)
  {
    case LogLevel::XR_LOG_LEVEL_DEBUG:
      return "D";
    case LogLevel::XR_LOG_LEVEL_INFO:
      return "I";
    case LogLevel::XR_LOG_LEVEL_PASS:
      return "P";
    case LogLevel::XR_LOG_LEVEL_WARN:
      return "W";
    case LogLevel::XR_LOG_LEVEL_ERROR:
      return "E";
    default:
      return "UNKNOWN";
  }
}

void PrintLogToTerminal(const LogData& data, MicrosecondTimestamp timestamp)
{
  const char* color = GetLogColor(data.level);
  const uint32_t timestamp_ms =
      static_cast<uint32_t>(static_cast<uint64_t>(timestamp) / 1000U);
  STDIO::Print<"{}{} [{}]({}:{}) {}{}\r\n">(
      color, LogLevelToString(data.level), timestamp_ms, data.file, data.line,
      data.message,
      LIBXR_TERMINAL_CONTROL_STR[static_cast<uint8_t>(TerminalControl::RESET)]);
}

void OnLogMessage([[maybe_unused]] bool in_isr, Topic tp,
                  const Topic::MessageView<LogData>& log_message)
{
  UNUSED(tp);

  DEV_ASSERT_FROM_CALLBACK(log_message.data != nullptr, in_isr);

  auto* write = STDIO::write_.load(std::memory_order_acquire);
  if (LIBXR_LOG_OUTPUT_LEVEL >= static_cast<uint8_t>(log_message.data->level) &&
      write != nullptr && write->Writable())
  {
    PrintLogToTerminal(*log_message.data, log_message.timestamp);
  }
}
}  // namespace

void Logger::Init()
{
#if defined(__cpp_exceptions)
  for (;;)
  {
    uint32_t expected = init_state.load(std::memory_order_acquire);
    if (expected == INIT_READY)
    {
      return;
    }

    if (expected == INIT_UNINIT &&
        init_state.compare_exchange_strong(expected, INIT_IN_PROGRESS,
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire))
    {
      try
      {
        log_topic = Topic::CreateTopic<LogData>("/xr/log", nullptr, true);

        static bool cb_created = false;
        static LibXR::Topic::Callback log_cb;
        if (!cb_created)
        {
          log_cb = LibXR::Topic::Callback::Create(OnLogMessage, log_topic);
          cb_created = true;
        }
        log_topic.RegisterCallback(log_cb);

        init_state.store(INIT_READY, std::memory_order_release);
        return;
      }
      catch (...)
      {
        init_state.store(INIT_UNINIT, std::memory_order_release);
        throw;
      }
    }

    Thread::Sleep(1);
  }
#else
  if (init_state.load(std::memory_order_acquire) == INIT_READY)
  {
    return;
  }

  uint32_t expected = INIT_UNINIT;
  if (init_state.compare_exchange_strong(expected, INIT_IN_PROGRESS,
                                         std::memory_order_acq_rel,
                                         std::memory_order_acquire))
  {
    log_topic = Topic::CreateTopic<LogData>("/xr/log", nullptr, true);

    auto log_cb = LibXR::Topic::Callback::Create(OnLogMessage, log_topic);
    log_topic.RegisterCallback(log_cb);

    init_state.store(INIT_READY, std::memory_order_release);
    return;
  }

  while (init_state.load(std::memory_order_acquire) != INIT_READY)
  {
    Thread::Sleep(1);
  }
#endif
}

void Logger::PublishToTopic(LogData& data)
{
  if (init_state.load(std::memory_order_acquire) != INIT_READY)
  {
    Init();
  }
  log_topic.Publish(data);
}
