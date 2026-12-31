/**
 * @file test_command.cpp
 * @brief Terminal 内置命令测试 / Terminal built-in command tests.
 */

#include "terminal_session_test_common.hpp"
#include "test_assert.hpp"

namespace
{

void TestArgumentLimitAndReset()
{
  // 参数超限（含命令名超过 MAX_ARG_NUMBER）拒绝执行但保留完整历史；直接调用 GetArgs
  // 自动清零计数。 Excess arguments reject execution while preserving history; direct
  // GetArgs resets count.
  TerminalFixture fixture;
  int calls = 0;
  auto command = LibXR::RamFS::CreateCommand<int*>(
      "run",
      [](int* count, int argc, char** argv)
      {
        ++(*count);
        TEST_ASSERT(argc == 5);
        TEST_ASSERT(std::strcmp(argv[4], "d") == 0);
        return 0;
      },
      &calls);
  fixture.ramfs.Add(command);
  auto dir = LibXR::RamFS::CreateDir("dir");
  fixture.ramfs.Add(dir);

  auto output = fixture.SendText("run a b c d e\r\n");
  TEST_ASSERT(calls == 0);
  TEST_ASSERT(output.ends_with("Too many arguments.\r\nramfs:/$ "));
  TEST_ASSERT(CountSubstring(output, "Too many arguments.") == 1U);

  // 历史记录必须在 GetArgs 原地写 '\0' 之前保存完整输入行。
  // History must capture the full unmutated command line before GetArgs splits in-place.
  constexpr char KEY_UP[] = "\033[A";
  auto recalled = fixture.SendRaw(KEY_UP, sizeof(KEY_UP) - 1U);
  TEST_ASSERT(recalled.find("run a b c d e") != std::string::npos);
  fixture.SendText("\b\b\r");
  TEST_ASSERT(calls == 1);

  output = fixture.SendText("cd dir a b c d\r");
  TEST_ASSERT(fixture.terminal.current_dir_ == &fixture.ramfs.root_);
  TEST_ASSERT(output.ends_with("Too many arguments.\r\nramfs:/$ "));

  output = fixture.SendText("  run  a b  c d  \r");
  TEST_ASSERT(calls == 2 && output.ends_with("ramfs:/$ "));

  // 直接连续调用公开的 ExecuteCommand / GetArgs 时，须持有 write_mutex_
  // 且入口自动清零计数。 Direct repeated ExecuteCommand / GetArgs calls under
  // write_mutex_ reset arg_number_.
  static constexpr char DIRECT_LINE[] = "run a b c d";
  for (int i = 0; i < 2; ++i)
  {
    {
      LibXR::Mutex::LockGuard lock(*fixture.terminal.write_mutex_);
      std::memcpy(fixture.terminal.input_line_.data(), DIRECT_LINE, sizeof(DIRECT_LINE));
      fixture.terminal.input_len_ = sizeof(DIRECT_LINE) - 1U;
      fixture.terminal.ExecuteCommand();
      TEST_ASSERT(fixture.terminal.write_stream_.Commit() == LibXR::ErrorCode::OK);
    }
    TEST_ASSERT(fixture.terminal.write_mutex_->TryLock() == LibXR::ErrorCode::OK);
    fixture.terminal.write_mutex_->Unlock();
    (void)fixture.DrainOutput();
  }
  TEST_ASSERT(calls == 4);
}

void TestLongOutputAndFullQueueRecovery()
{
  // 小写缓冲在后端可排空时须分块完整输出；队列满且无消费者时零空间退出不得残留生产者空锁。
  // Small draining ports stream multi-chunk output; full non-draining queues release
  // ownership.
  using namespace LibXR;
  {
    RamFS fs;
    Pipe input(64);
    WritePort output(1, 16);
    static std::string received;
    received.clear();
    output = [](WritePort& port, bool in_isr)
    {
      auto queue = port.GetWriteQueue(in_isr);
      uint8_t bytes[16];
      const size_t size = queue.AvailableSize();
      TEST_ASSERT(size > 0U && size <= sizeof(bytes));
      queue.PopAll(bytes);
      received.append(reinterpret_cast<const char*>(bytes), size);
    };
    Terminal<> terminal(fs, nullptr, &input.GetReadPort(), &output);
    int value = 0;
    const std::string name(600, 'x');
    auto file = RamFS::CreateFile(name.c_str(), value);
    fs.Add(file);
    auto other = RamFS::CreateDir("xy");
    fs.Add(other);

    auto send = [&](const char* text)
    {
      received.clear();
      TEST_ASSERT(input.GetWritePort()(ConstRawData(text)) == ErrorCode::OK);
      for (int i = 0; i < 4; ++i)
      {
        Terminal<>::TaskFun(&terminal);
      }
    };
    send("ls\r");
    TEST_ASSERT(received == "ls\r\nd xy\r\nf " + name + "\r\nd bin\r\nramfs:/$ ");
    send("x\t");
    TEST_ASSERT(received == "x\r\nxy\r\n" + name + "\r\nramfs:/$ x");
  }

  {
    RamFS fs;
    Pipe input(16);
    Pipe output(8);
    Terminal<> terminal(fs, nullptr, &input.GetReadPort(), &output.GetWritePort());

    // 9 字节提示符写入 8 字节满队列后，第二轮零空间退出必须释放写入权，不阻塞其他生产者。
    // After filling 8 bytes of a 9-byte prompt, zero-space exit must release producer
    // lock.
    terminal.ShowHeader();
    char bytes[8] = {};
    TEST_ASSERT(output.GetReadPort()(RawData(bytes, sizeof(bytes))).SubmitResult() ==
                ErrorCode::OK);
    TEST_ASSERT(std::memcmp(bytes, "ramfs:/$", sizeof(bytes)) == 0);

    static constexpr char DIRECT_BYTE = '!';
    TEST_ASSERT(output.GetWritePort()(ConstRawData(&DIRECT_BYTE, 1U)) == ErrorCode::OK);
    TEST_ASSERT(output.GetReadPort()(RawData(bytes, 1U)).SubmitResult() == ErrorCode::OK);
    TEST_ASSERT(bytes[0] == '!');

    terminal.LineFeed();
    TEST_ASSERT(terminal.write_stream_.Commit() == ErrorCode::OK);
    TEST_ASSERT(output.GetReadPort()(RawData(bytes, 2U)).SubmitResult() == ErrorCode::OK);
    TEST_ASSERT(std::memcmp(bytes, "\r\n", 2U) == 0);
  }
}

void TestCdAndLsBuiltins()
{
  TerminalFixture f;
  auto dir1 = LibXR::RamFS::CreateDir("dir1"), dir2 = LibXR::RamFS::CreateDir("dir2"),
       nested = LibXR::RamFS::CreateDir("nested");
  int file_val = 42;
  auto run = LibXR::RamFS::CreateCommand<void*>(
      "run", [](void*, int, char**) { return 0; }, nullptr);
  auto file = LibXR::RamFS::CreateFile("file", file_val);
  LibXR::RamFS::Custom custom("custom", 7);

  f.ramfs.Add(dir1);
  f.ramfs.Add(run);
  f.ramfs.Add(file);
  f.ramfs.Add(custom);
  dir1.Add(dir2);
  dir1.Add(nested);

  auto out = f.SendText("ls\n");
  for (const char* s : {"d dir1", "x run", "f file", "? custom", "ramfs:/$ "})
  {
    TEST_ASSERT(out.find(s) != std::string::npos);
  }

  struct Step
  {
    const char* cmd;
    LibXR::RamFS::Dir* dir;
    const char* prompt;
  };
  for (const auto& s :
       {Step{"cd dir1\n", &dir1, "ramfs:dir1$ "}, Step{"cd .\n", &dir1, "ramfs:dir1$ "},
        Step{"cd dir2\n", &dir2, "ramfs:dir2$ "}, Step{"cd ..\n", &dir1, "ramfs:dir1$ "},
        Step{"cd /\n", &f.ramfs.root_, "ramfs:/$ "},
        Step{"cd missing\n", &f.ramfs.root_, "ramfs:/$ "}})
  {
    out = f.SendText(s.cmd);
    TEST_ASSERT(f.terminal.current_dir_ == s.dir &&
                out.find(s.prompt) != std::string::npos);
    if (std::strcmp(s.cmd, "cd missing\n") == 0)
    {
      TEST_ASSERT(out.find("Command not found.") == std::string::npos);
    }
  }

  f.SendText("cd dir1\n");
  out = f.SendText("ls\n");
  TEST_ASSERT(
      f.terminal.current_dir_ == &dir1 && out.find("d nested") != std::string::npos &&
      out.find("x run") == std::string::npos && out.find("f file") == std::string::npos &&
      out.find("? custom") == std::string::npos &&
      out.find("ramfs:dir1$ ") != std::string::npos);
}

void TestTabCompleteLcpAndSingleMatch()
{
  for (bool rev : {false, true})
  {
    TerminalFixture f;
    int abc_c = 0, ax1_c = 0, ax2_c = 0, zz_c = 0;
    CommandState abc_s{"abc", &abc_c}, ax1_s{"ax1", &ax1_c}, ax2_s{"ax2", &ax2_c},
        zz_s{"zz_cmd", &zz_c};
    auto c_abc = LibXR::RamFS::CreateCommand<CommandState*>("abc", CountCommand, &abc_s);
    auto c_ax1 = LibXR::RamFS::CreateCommand<CommandState*>("ax1", CountCommand, &ax1_s);
    auto c_ax2 = LibXR::RamFS::CreateCommand<CommandState*>("ax2", CountCommand, &ax2_s);
    auto c_zz = LibXR::RamFS::CreateCommand<CommandState*>("zz_cmd", CountCommand, &zz_s);
    if (rev)
    {
      f.ramfs.Add(c_ax2);
      f.ramfs.Add(c_ax1);
      f.ramfs.Add(c_abc);
    }
    else
    {
      f.ramfs.Add(c_abc);
      f.ramfs.Add(c_ax1);
      f.ramfs.Add(c_ax2);
    }
    f.ramfs.Add(c_zz);

    auto out = f.SendText("a\t");
    TEST_ASSERT(out.find("abc") != std::string::npos &&
                out.find("ax1") != std::string::npos &&
                out.find("ax2") != std::string::npos && out.ends_with("ramfs:/$ a") &&
                f.terminal.input_line_[0] == 'a' && f.terminal.input_len_ == 1U);
    f.SendText("bc\n");
    TEST_ASSERT(abc_c == 1 && ax1_c == 0 && ax2_c == 0);
    TEST_ASSERT(f.SendText("z\t") == "zz_cmd");
    f.SendText("\n");
    TEST_ASSERT(zz_c == 1);
  }
}

}  // namespace

void test_terminal_command()
{
  TestArgumentLimitAndReset();
  TestLongOutputAndFullQueueRecovery();
  TestCdAndLsBuiltins();
  TestTabCompleteLcpAndSingleMatch();
}
