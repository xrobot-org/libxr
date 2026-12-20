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
  TestCdBuiltins();
  TestLsBuiltin();
  TestTabCompleteLcpAndSingleMatch();
}
