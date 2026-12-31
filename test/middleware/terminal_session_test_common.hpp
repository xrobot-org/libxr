/**
 * @file terminal_session_test_common.hpp
 * @brief Terminal 测试辅助代码 / Helpers for Terminal tests.
 */

#pragma once

#include <atomic>
#include <cstring>
#include <string>
#include <string_view>

#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "ramfs.hpp"
#include "stdio.hpp"
#include "terminal.hpp"
#include "test_assert.hpp"
#include "thread.hpp"
#include "timebase.hpp"

namespace
{

struct CommandState
{
  const char* expected_name = nullptr;
  int* count = nullptr;
};

int CountCommand(CommandState* state, int argc, char** argv)
{
  TEST_ASSERT(state != nullptr && state->count != nullptr && argc == 1 &&
              std::strcmp(argv[0], state->expected_name) == 0);
  (*state->count)++;
  return 0;
}

inline size_t CountSubstring(std::string_view text, std::string_view needle)
{
  size_t count = 0, pos = 0;
  while ((pos = text.find(needle, pos)) != std::string_view::npos)
  {
    ++count;
    pos += needle.size();
  }
  return count;
}

template <LibXR::Terminal<>::Mode ModeValue = LibXR::Terminal<>::Mode::CRLF>
struct TerminalFixtureT
{
  LibXR::RamFS ramfs;
  LibXR::Pipe input, output;
  LibXR::Terminal<> terminal;

  TerminalFixtureT(size_t in_sz = 128, size_t out_sz = 4096)
      : input(in_sz),
        output(out_sz),
        terminal(ramfs, nullptr, &input.GetReadPort(), &output.GetWritePort(), ModeValue)
  {
  }

  void RunUntilIdle()
  {
    for (size_t i = 0; i < 8; ++i)
    {
      LibXR::Terminal<>::TaskFun(&terminal);
      if (input.GetReadPort().Size() == 0 &&
          terminal.read_state_.load(std::memory_order_acquire) ==
              LibXR::Terminal<>::ReadState::RUNNING)
      {
        return;
      }
    }
    TEST_ASSERT(false);
  }

  std::string DrainOutput()
  {
    const size_t sz = output.GetReadPort().Size();
    if (sz == 0)
    {
      return {};
    }
    std::string text(sz, '\0');
    TEST_ASSERT(output.GetReadPort()(LibXR::RawData{text.data(), sz}).SubmitResult() ==
                LibXR::ErrorCode::OK);
    return text;
  }

  std::string FlushOutput()
  {
    TEST_ASSERT(terminal.write_stream_.Commit() == LibXR::ErrorCode::OK);
    return DrainOutput();
  }

  std::string SendRaw(const void* data, size_t size)
  {
    TEST_ASSERT(input.GetWritePort()(LibXR::ConstRawData{data, size}) ==
                LibXR::ErrorCode::OK);
    RunUntilIdle();
    return DrainOutput();
  }

  std::string SendText(const char* text) { return SendRaw(text, std::strlen(text)); }
};

using TerminalFixture = TerminalFixtureT<>;

}  // namespace
