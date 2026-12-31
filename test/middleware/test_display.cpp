/**
 * @file test_display.cpp
 * @brief Terminal 显示测试 / Terminal display tests.
 */

#include "terminal_session_test_common.hpp"
#include "test_assert.hpp"

namespace
{

void FillInputLine(LibXR::Terminal<>& terminal, const char* text)
{
  const size_t len = std::strlen(text);
  TEST_ASSERT(len < terminal.input_line_.size());
  if (len > 0)
  {
    std::memcpy(terminal.input_line_.data(), text, len);
  }
  terminal.input_len_ = len;
  terminal.input_line_[len] = '\0';
}

void TestHistoryDisplayAndRestore()
{
  TerminalFixtureT<LibXR::Terminal<>::Mode::CRLF> fixture(64, 1024);

  FillInputLine(fixture.terminal, "alpha");
  fixture.terminal.AddHistory();
  FillInputLine(fixture.terminal, "beta");
  fixture.terminal.AddHistory();

  fixture.terminal.history_index_ = 0;
  fixture.terminal.offset_ = -3;
  fixture.terminal.ShowHistory();
  TEST_ASSERT(fixture.terminal.offset_ == 0 &&
              fixture.FlushOutput() == "\033[2K\rramfs:/$ beta");

  fixture.terminal.history_index_ = 1;
  fixture.terminal.ShowHistory();
  TEST_ASSERT(fixture.FlushOutput() == "\033[2K\rramfs:/$ alpha");

  fixture.terminal.CopyHistoryToInputLine();
  TEST_ASSERT(fixture.terminal.history_index_ == -1 && fixture.terminal.offset_ == 0 &&
              fixture.terminal.input_len_ == 5 &&
              std::strcmp(&fixture.terminal.input_line_[0], "alpha") == 0);

  for (const char* cmd : {"cmd3", "cmd4", "cmd5", "cmd6", "cmd7", "cmd8"})
  {
    FillInputLine(fixture.terminal, cmd);
    fixture.terminal.AddHistory();
  }
  const char* expected[5] = {"cmd8", "cmd7", "cmd6", "cmd5", "cmd4"};
  for (int i = 0; i < 5; ++i)
  {
    fixture.terminal.history_index_ = i;
    fixture.terminal.ShowHistory();
    TEST_ASSERT(fixture.FlushOutput() == std::string("\033[2K\rramfs:/$ ") + expected[i]);
  }
}

void TestMidLineDisplayEditing()
{
  TerminalFixtureT<LibXR::Terminal<>::Mode::CRLF> fixture(64, 1024);
  FillInputLine(fixture.terminal, "ab");
  fixture.terminal.offset_ = -1;
  fixture.terminal.DisplayChar('X');
  TEST_ASSERT(std::strcmp(&fixture.terminal.input_line_[0], "aXb") == 0 &&
              fixture.FlushOutput() == "X\033[s\033[Kb\033[u");

  fixture.terminal.DeleteChar();
  TEST_ASSERT(std::strcmp(&fixture.terminal.input_line_[0], "ab") == 0 &&
              fixture.FlushOutput() == "\b \b\033[s\033[Kb\033[u");
}

template <LibXR::Terminal<>::Mode M>
void CheckLineFeed(const char* expected)
{
  TerminalFixtureT<M> f(64, 1024);
  f.terminal.LineFeed();
  TEST_ASSERT(f.FlushOutput() == expected);
}

void TestHeaderAndClearSequences()
{
  CheckLineFeed<LibXR::Terminal<>::Mode::CRLF>("\r\n");
  CheckLineFeed<LibXR::Terminal<>::Mode::LF>("\n");
  CheckLineFeed<LibXR::Terminal<>::Mode::CR>("\r");

  TerminalFixtureT<LibXR::Terminal<>::Mode::CRLF> fixture(64, 1024);
  fixture.terminal.ShowHeader();
  TEST_ASSERT(fixture.FlushOutput() == "ramfs:/$ ");

  auto dir = LibXR::RamFS::CreateDir("dir1");
  fixture.ramfs.Add(dir);
  fixture.terminal.current_dir_ = &dir;
  fixture.terminal.ShowHeader();
  TEST_ASSERT(fixture.FlushOutput() == "ramfs:dir1$ ");

  fixture.terminal.ClearLine();
  TEST_ASSERT(fixture.FlushOutput() == "\033[2K\r");
  fixture.terminal.Clear();
  TEST_ASSERT(fixture.FlushOutput() == "\033[2J\033[1H");
}

}  // namespace

void test_terminal_display()
{
  TestHeaderAndClearSequences();
  TestHistoryDisplayAndRestore();
  TestMidLineDisplayEditing();
}
