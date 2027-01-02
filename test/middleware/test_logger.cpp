/**
 * @file test_logger.cpp
 * @brief Logger 格式选择与输出测试 / Logger format selection and output tests.
 */

#include <cstddef>
#include <latch>
#include <string>
#include <string_view>
#include <thread>

#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "logger.hpp"
#include "stdio.hpp"
#include "test_assert.hpp"

static_assert(LibXR::Detail::LoggerLiteral::SelectFrontend<
                  LibXR::Detail::LoggerLiteral::Frontend::AUTO, "brace {}", int>() ==
                  LibXR::Detail::LoggerLiteral::Frontend::FORMAT &&
              LibXR::Detail::LoggerLiteral::SelectFrontend<
                  LibXR::Detail::LoggerLiteral::Frontend::AUTO, "printf %d", int>() ==
                  LibXR::Detail::LoggerLiteral::Frontend::PRINTF &&
              LibXR::Detail::LoggerLiteral::SelectFrontend<
                  LibXR::Detail::LoggerLiteral::Frontend::PRINTF, "forced %d", int>() ==
                  LibXR::Detail::LoggerLiteral::Frontend::PRINTF);

namespace
{

size_t CountSubstring(std::string_view text, std::string_view needle)
{
  size_t count = 0, pos = 0;
  while ((pos = text.find(needle, pos)) != std::string_view::npos)
  {
    ++count;
    pos += needle.size();
  }
  return count;
}

std::string ReadPipeText(LibXR::Pipe& pipe)
{
  const size_t sz = pipe.GetReadPort().Size();
  TEST_ASSERT(sz > 0);
  std::string text(sz, '\0');
  TEST_ASSERT(pipe.GetReadPort()(LibXR::RawData{text.data(), sz}).SubmitResult() ==
              LibXR::ErrorCode::OK);
  return text;
}

}  // namespace

void test_logger()
{
  LibXR::Pipe output(2048);
  auto* old_write = LibXR::STDIO::write_;
  auto* old_stream = LibXR::STDIO::write_stream_;
  LibXR::STDIO::write_ = &output.GetWritePort();
  LibXR::STDIO::write_stream_ = nullptr;

  {
    constexpr uint32_t THREADS = 4U;
    std::latch gate(static_cast<std::ptrdiff_t>(THREADS));
    std::thread workers[THREADS];
    for (uint32_t i = 0; i < THREADS; ++i)
    {
      workers[i] = std::thread(
          [i, &gate]()
          {
            gate.arrive_and_wait();
            LibXR::Logger::Publish<"race_log_{}">(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                                  "logger_race.cpp", 100U + i, i);
          });
    }
    for (auto& w : workers)
    {
      w.join();
    }
    const auto race_text = ReadPipeText(output);
    TEST_ASSERT(CountSubstring(race_text, "\r\n") == THREADS);
    for (uint32_t i = 0; i < THREADS; ++i)
    {
      TEST_ASSERT(CountSubstring(race_text, "race_log_" + std::to_string(i)) == 1U);
    }
  }

  LibXR::Logger::Publish<"brace {}">(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                     "logger_test.cpp", 123, 7);
  LibXR::Logger::Publish<XR_PRINTF("printf %d")>(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                                 "logger_test.cpp", 124, 9);
  LibXR::Logger::Publish<"plain literal">(LibXR::LogLevel::XR_LOG_LEVEL_ERROR,
                                          "logger_test.cpp", 125);
  const auto text = ReadPipeText(output);
  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_stream_ = old_stream;

  TEST_ASSERT(
      text.find(
          LibXR::LIBXR_FOREGROUND_STR[static_cast<size_t>(LibXR::Foreground::RED)]) !=
          std::string::npos &&
      text.find("(logger_test.cpp:123) brace 7") != std::string::npos &&
      text.find("(logger_test.cpp:124) printf 9") != std::string::npos &&
      text.find("(logger_test.cpp:125) plain literal") != std::string::npos &&
      text.find(LibXR::LIBXR_TERMINAL_CONTROL_STR[static_cast<size_t>(
          LibXR::TerminalControl::RESET)]) != std::string::npos &&
      CountSubstring(text, "\r\n") == 3);
}
