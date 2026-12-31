/**
 * @file test_input.cpp
 * @brief Terminal 输入处理测试 / Terminal input handling tests.
 */

#include "terminal_session_test_common.hpp"
#include "test_assert.hpp"

namespace
{

void TestMidLineInputEditing()
{
  TerminalFixture fixture;
  int acbd_count = 0;
  CommandState acbd_state{"acbd", &acbd_count};
  auto acbd_cmd =
      LibXR::RamFS::CreateCommand<CommandState*>("acbd", CountCommand, &acbd_state);
  fixture.ramfs.Add(acbd_cmd);

  fixture.SendText("abd");
  auto moves = fixture.SendRaw("\033[D\033[D", 6);
  TEST_ASSERT(CountSubstring(moves, "\033[D") == 2);
  fixture.SendText("c\n");
  TEST_ASSERT(acbd_count == 1);
}

void TestInputCrLfAndHistory()
{
  TerminalFixture fixture;
  int one_count = 0, two_count = 0;
  CommandState one_state{"one", &one_count}, two_state{"two", &two_count};
  auto one_cmd =
      LibXR::RamFS::CreateCommand<CommandState*>("one", CountCommand, &one_state);
  auto two_cmd =
      LibXR::RamFS::CreateCommand<CommandState*>("two", CountCommand, &two_state);
  fixture.ramfs.Add(one_cmd);
  fixture.ramfs.Add(two_cmd);

  fixture.SendText("one\r\n");
  TEST_ASSERT(one_count == 1 && two_count == 0);
  fixture.SendText("two\n");
  TEST_ASSERT(two_count == 1);

  auto newest = fixture.SendRaw("\033[A", 3);
  TEST_ASSERT(newest.find("\033[2K\r") != std::string::npos &&
              newest.find("two") != std::string::npos);
  fixture.SendText("\n");
  TEST_ASSERT(two_count == 2);

  fixture.SendRaw("\033[A", 3);
  fixture.SendRaw("\033[A", 3);
  TEST_ASSERT(fixture.SendRaw("\033[A", 3).find("one") != std::string::npos);
  TEST_ASSERT(fixture.SendRaw("\033[B", 3).find("two") != std::string::npos);
  fixture.SendText("\n");
  TEST_ASSERT(two_count == 3);
}

void TestMixedLineEndings()
{
  // 仅相邻的异种换行字节合并为一次回车；夹有可打印字符或直接控制字符时不得误吞后续换行。
  // Only adjacent CR/LF pairs coalesce; intervening printable or direct control chars
  // reset it.
  TerminalFixture fixture;
  int calls = 0;
  CommandState state{"run", &calls};
  auto command = LibXR::RamFS::CreateCommand<CommandState*>("run", CountCommand, &state);
  fixture.ramfs.Add(command);

  fixture.SendText("run\r");
  fixture.SendText("run\n");
  TEST_ASSERT(calls == 2);
  TEST_ASSERT(fixture.SendText("\r").empty());
  fixture.SendText("run\nrun\r");
  TEST_ASSERT(calls == 4);
  TEST_ASSERT(fixture.SendText("\n").empty());

  // 直接调用公开的 HandleControlCharacter（持
  // write_mutex_）遇到非换行控制字符也须重置配对标志。 Direct HandleControlCharacter
  // calls under write_mutex_ reset pairing on control bytes.
  {
    LibXR::Mutex::LockGuard lock(*fixture.terminal.write_mutex_);
    fixture.terminal.HandleControlCharacter('\r');
    fixture.terminal.HandleControlCharacter('\b');
    std::memcpy(fixture.terminal.input_line_.data(), "run", 4U);
    fixture.terminal.input_len_ = 3U;
    fixture.terminal.HandleControlCharacter('\n');
    TEST_ASSERT(fixture.terminal.write_stream_.Commit() == LibXR::ErrorCode::OK);
  }
  TEST_ASSERT(fixture.terminal.write_mutex_->TryLock() == LibXR::ErrorCode::OK);
  fixture.terminal.write_mutex_->Unlock();
  (void)fixture.DrainOutput();
  TEST_ASSERT(calls == 5);
}

void TestOverlongLineNotice()
{
  TerminalFixture fixture;
  const std::string kept(32, 'a');
  auto echo = fixture.SendText((kept + "bcdefgh").c_str());
  TEST_ASSERT(echo.find(kept) != std::string::npos &&
              echo.find('b') == std::string::npos);

  auto result = fixture.SendText("\n");
  const auto notice = result.find("Line truncated to 32 characters (MAX_LINE_SIZE).\r\n");
  const auto not_found = result.find("Command not found.");
  TEST_ASSERT(notice != std::string::npos && not_found != std::string::npos &&
              not_found > notice);

  fixture.SendText("abc");
  auto normal = fixture.SendText("\n");
  TEST_ASSERT(normal.find("Line truncated") == std::string::npos &&
              normal.find("Command not found.") != std::string::npos);
}

}  // namespace

void test_terminal_input()
{
  TestInputCrLfAndHistory();
  TestMixedLineEndings();
  TestMidLineInputEditing();
  TestOverlongLineNotice();
}
