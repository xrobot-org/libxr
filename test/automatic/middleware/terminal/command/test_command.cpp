/**
 * @file test_command.cpp
 * @brief Terminal 内置命令测试 / Terminal built-in command tests.
 *
 * 检查 cd 的目录与提示符变化，以及 ls 对当前目录中不同节点的显示。
 * Check directory and prompt changes from cd, and ls output for the current directory's
 * node types.
 */

#include "middleware/terminal/terminal_session_test_common.hpp"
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

void TestCdBuiltins()
{
  // 切换目录后，当前目录和提示符都应更新；无效路径不能改变当前目录。
  // Changing directories updates both location and prompt; an invalid path leaves the
  // location unchanged.
  TerminalFixture fixture;

  auto dir1 = LibXR::RamFS::CreateDir("dir1");
  auto dir2 = LibXR::RamFS::CreateDir("dir2");
  fixture.ramfs.Add(dir1);
  dir1.Add(dir2);

  auto output = fixture.SendText("cd dir1\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &dir1);
  TEST_ASSERT(output.find("ramfs:dir1$ ") != std::string::npos);

  output = fixture.SendText("cd .\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &dir1);
  TEST_ASSERT(output.find("ramfs:dir1$ ") != std::string::npos);

  output = fixture.SendText("cd dir2\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &dir2);
  TEST_ASSERT(output.find("ramfs:dir2$ ") != std::string::npos);

  output = fixture.SendText("cd ..\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &dir1);
  TEST_ASSERT(output.find("ramfs:dir1$ ") != std::string::npos);

  output = fixture.SendText("cd /\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &fixture.ramfs.root_);
  TEST_ASSERT(output.find("ramfs:/$ ") != std::string::npos);

  output = fixture.SendText("cd missing\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &fixture.ramfs.root_);
  TEST_ASSERT(output.find("Command not found.") == std::string::npos);
  TEST_ASSERT(output.find("ramfs:/$ ") != std::string::npos);
}

void TestLsBuiltin()
{
  // 分别列出根目录和子目录，检查文件、目录和命令的显示标记。
  // List the root and a subdirectory, checking the markers for files, directories and
  // commands.
  TerminalFixture fixture;

  int file_value = 42;
  auto dir1 = LibXR::RamFS::CreateDir("dir1");
  auto run = LibXR::RamFS::CreateCommand<void*>(
      "run",
      [](void*, int argc, char** argv)
      {
        UNUSED(argc);
        UNUSED(argv);
        return 0;
      },
      nullptr);
  auto file = LibXR::RamFS::CreateFile("file", file_value);
  LibXR::RamFS::Custom custom("custom", 7);
  auto nested = LibXR::RamFS::CreateDir("nested");
  fixture.ramfs.Add(dir1);
  fixture.ramfs.Add(run);
  fixture.ramfs.Add(file);
  fixture.ramfs.Add(custom);
  dir1.Add(nested);

  auto output = fixture.SendText("ls\n");
  TEST_ASSERT(output.find("d dir1") != std::string::npos);
  TEST_ASSERT(output.find("x run") != std::string::npos);
  TEST_ASSERT(output.find("f file") != std::string::npos);
  TEST_ASSERT(output.find("? custom") != std::string::npos);
  TEST_ASSERT(output.find("ramfs:/$ ") != std::string::npos);

  output = fixture.SendText("cd dir1\n");
  TEST_ASSERT(fixture.terminal.current_dir_ == &dir1);

  output = fixture.SendText("ls\n");
  TEST_ASSERT(output.find("d nested") != std::string::npos);
  TEST_ASSERT(output.find("x run") == std::string::npos);
  TEST_ASSERT(output.find("f file") == std::string::npos);
  TEST_ASSERT(output.find("? custom") == std::string::npos);
  TEST_ASSERT(output.find("ramfs:dir1$ ") != std::string::npos);
}

void TestTabCompleteLcpAndSingleMatch()
{
  // 验证 abc / ax1 / ax2 的公共前缀在两种挂接顺序下都严格收缩为 "a"，且单候选直接补全。
  // Verify abc / ax1 / ax2 LCP shrinks strictly to "a" in both insertion orders and a
  // single match completes inline.
  auto run_lcp_order = [](bool reverse_order)
  {
    TerminalFixture fixture;
    int abc_cnt = 0;
    int ax1_cnt = 0;
    int ax2_cnt = 0;
    int single_cnt = 0;
    CommandState abc_state{"abc", &abc_cnt};
    CommandState ax1_state{"ax1", &ax1_cnt};
    CommandState ax2_state{"ax2", &ax2_cnt};
    CommandState zz_state{"zz_cmd", &single_cnt};

    auto cmd_abc =
        LibXR::RamFS::CreateCommand<CommandState*>("abc", CountCommand, &abc_state);
    auto cmd_ax1 =
        LibXR::RamFS::CreateCommand<CommandState*>("ax1", CountCommand, &ax1_state);
    auto cmd_ax2 =
        LibXR::RamFS::CreateCommand<CommandState*>("ax2", CountCommand, &ax2_state);
    auto cmd_zz =
        LibXR::RamFS::CreateCommand<CommandState*>("zz_cmd", CountCommand, &zz_state);

    if (reverse_order)
    {
      fixture.ramfs.Add(cmd_ax2);
      fixture.ramfs.Add(cmd_ax1);
      fixture.ramfs.Add(cmd_abc);
    }
    else
    {
      fixture.ramfs.Add(cmd_abc);
      fixture.ramfs.Add(cmd_ax1);
      fixture.ramfs.Add(cmd_ax2);
    }
    fixture.ramfs.Add(cmd_zz);

    // "a\t" 若误扩张成 "ax"，继续输入 "bc\n" 将成为 "axbc" 而非 "abc"。
    // If "a\t" wrongly expanded to "ax", typing "bc\n" would invoke "axbc" instead of
    // "abc".
    auto out = fixture.SendText("a\t");
    TEST_ASSERT(out.find("abc") != std::string::npos);
    TEST_ASSERT(out.find("ax1") != std::string::npos);
    TEST_ASSERT(out.find("ax2") != std::string::npos);
    TEST_ASSERT(out.size() >= std::strlen("ramfs:/$ a") &&
                out.compare(out.size() - std::strlen("ramfs:/$ a"),
                            std::strlen("ramfs:/$ a"), "ramfs:/$ a") == 0);
    TEST_ASSERT(fixture.terminal.input_line_[0] == 'a' &&
                fixture.terminal.input_len_ == 1U);

    fixture.SendText("bc\n");
    TEST_ASSERT(abc_cnt == 1 && ax1_cnt == 0 && ax2_cnt == 0);

    // 单候选 "z\t" 应直接在当前行补全为 "zz_cmd" 且不输出候选列表换行。
    // Single match "z\t" completes inline to "zz_cmd" without printing a candidate list.
    auto single_out = fixture.SendText("z\t");
    TEST_ASSERT(single_out == "zz_cmd");
    fixture.SendText("\n");
    TEST_ASSERT(single_cnt == 1);
  };

  run_lcp_order(false);
  run_lcp_order(true);
}

}  // namespace

void test_terminal_command()
{
  TestArgumentLimitAndReset();
  TestLongOutputAndFullQueueRecovery();
  TestCdBuiltins();
  TestLsBuiltin();
  TestTabCompleteLcpAndSingleMatch();
}
