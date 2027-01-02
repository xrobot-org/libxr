/**
 * @file test_integration.cpp
 * @brief Terminal 命令处理集成测试 / Terminal command-processing integration tests.
 */

#include "terminal_session_test_common.hpp"
#include "test_assert.hpp"

namespace
{
void TestTerminalStdioLifetimeAndRebind()
{
  LibXR::WritePort* old_write = LibXR::STDIO::write_.load(std::memory_order_acquire);
  LibXR::RamFS ramfs;
  LibXR::Pipe input(64), output1(256), output2(256);
  auto expect_pipe = [](LibXR::Pipe& p, const char* exp, int written)
  {
    const size_t n = std::strlen(exp);
    char rx[16]{};
    TEST_ASSERT(written == static_cast<int>(n) && p.GetReadPort().Size() == n &&
                p.GetReadPort()(LibXR::RawData{rx, n}).SubmitResult() ==
                    LibXR::ErrorCode::OK &&
                std::strcmp(rx, exp) == 0);
  };

  LibXR::STDIO::write_.store(&output1.GetWritePort(), std::memory_order_release);
  {
    LibXR::Terminal<> t(ramfs, nullptr, &input.GetReadPort(), &output1.GetWritePort());
    TEST_ASSERT(t.write_mutex_ == LibXR::STDIO::EnsureWriteMutex() &&
                !t.owns_write_mutex_);
  }
  expect_pipe(output1, "after_dtor\n", LibXR::STDIO::Print<"after_dtor\n">());

  // Live Terminal on output1 must not hijack Print() after STDIO::write_ rebinds.
  {
    LibXR::Terminal<> t(ramfs, nullptr, &input.GetReadPort(), &output1.GetWritePort());
    LibXR::STDIO::write_.store(&output2.GetWritePort(), std::memory_order_release);
    expect_pipe(output2, "rebound\n", LibXR::STDIO::Print<"rebound\n">());
    TEST_ASSERT(output1.GetReadPort().Size() == 0U);
  }
  {
    LibXR::Terminal<> t(ramfs, nullptr, &input.GetReadPort(), &output1.GetWritePort());
    TEST_ASSERT(t.write_mutex_ != nullptr &&
                t.write_mutex_ != LibXR::STDIO::EnsureWriteMutex() &&
                t.owns_write_mutex_);
  }
  LibXR::STDIO::write_.store(old_write, std::memory_order_release);
}
}  // namespace

void test_terminal()
{
  TerminalFixture f(64, 256);
  // 构造终端不应提前抢占输出端口；直接写入探测字节须成功并排空。
  // Constructing Terminal must not lock the output port before any terminal write.
  {
    static const uint8_t DIRECT_TX[] = {0x31, 0x32, 0x33};
    uint8_t received[sizeof(DIRECT_TX)] = {};
    TEST_ASSERT(f.output.GetWritePort()(LibXR::ConstRawData{
                    DIRECT_TX, sizeof(DIRECT_TX)}) == LibXR::ErrorCode::OK);
    TEST_ASSERT(f.output.GetReadPort().Size() == sizeof(DIRECT_TX));
    TEST_ASSERT(f.output.GetReadPort()(LibXR::RawData{received, sizeof(received)})
                    .SubmitResult() == LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(received, DIRECT_TX, sizeof(DIRECT_TX)) == 0);
    TEST_ASSERT(f.output.GetReadPort().Size() == 0U);
  }

  auto d1 = LibXR::RamFS::CreateDir("dir1"), d2 = LibXR::RamFS::CreateDir("dir2"),
       d3 = LibXR::RamFS::CreateDir("dir3");
  int cmd_cnt = 0, data_val = 0;
  auto cmd = LibXR::RamFS::CreateCommand<int*>(
      "run",
      [](int* c, int argc, char** argv)
      {
        TEST_ASSERT(argc == 1 && (std::strcmp(argv[0], "dir1/dir2/dir3/run") == 0 ||
                                  std::strcmp(argv[0], "/dir1/dir2/dir3/run") == 0));
        (*c)++;
        return 0;
      },
      &cmd_cnt);
  auto df = LibXR::RamFS::CreateFile("data", data_val),
       af = LibXR::RamFS::CreateFile("alpha", data_val),
       abf = LibXR::RamFS::CreateFile("alphabet", data_val);

  f.ramfs.Add(d1);
  f.ramfs.Add(af);
  f.ramfs.Add(abf);
  d1.Add(d2);
  d2.Add(d3);
  d3.Add(cmd);
  d3.Add(df);

  char abs_p[] = "/dir1/dir2/dir3", root_p[] = "/", rel_p[] = "dir1/dir2/dir3";
  TEST_ASSERT(
      f.terminal.Path2Dir(abs_p) == &d3 && std::strcmp(abs_p, "/dir1/dir2/dir3") == 0 &&
      f.terminal.Path2Dir(root_p) == &f.ramfs.root_ && std::strcmp(root_p, "/") == 0 &&
      f.terminal.Path2Dir(rel_p) == &d3 && std::strcmp(rel_p, "dir1/dir2/dir3") == 0);

  std::string out;
  out += f.SendText("dir1/dir2/dir3/run\n");
  TEST_ASSERT(cmd_cnt == 1);
  out += f.SendText("/dir1/dir2/dir3/run\n");
  TEST_ASSERT(cmd_cnt == 2);
  out += f.SendText("/dir1/dir2/dir3/data\n");
  TEST_ASSERT(cmd_cnt == 2);
  out += f.SendText("unknown\n");
  out += f.SendText("alph\t\n");
  const unsigned char bad[] = {0xFF, 'u', 'n', 'k', 'n', 'o', 'w', 'n', '\n'};
  out += f.SendRaw(bad, sizeof(bad));

  TEST_ASSERT(!out.empty() && out.find("Not an executable file.") != std::string::npos &&
              out.find("alpha") != std::string::npos &&
              out.find("alphabet") != std::string::npos &&
              out.find(static_cast<char>(0xFF)) == std::string::npos &&
              CountSubstring(out, "Command not found.") == 2);

  TEST_ASSERT(f.input.GetWritePort()(LibXR::ConstRawData{"\n", 1U}) ==
                  LibXR::ErrorCode::OK &&
              f.terminal.read_state_.load(std::memory_order_acquire) ==
                  LibXR::Terminal<>::ReadState::DONE);
  TestTerminalStdioLifetimeAndRebind();
}
