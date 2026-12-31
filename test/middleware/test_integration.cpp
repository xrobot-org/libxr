/**
 * @file test_integration.cpp
 * @brief Terminal 命令处理集成测试 / Terminal command-processing integration tests.
 */

#include "terminal_session_test_common.hpp"
#include "test_assert.hpp"

namespace
{
void TestTerminalDestructorUnbindsStdioStream()
{
  auto* old_write = LibXR::STDIO::write_;
  auto* old_mutex = LibXR::STDIO::write_mutex_;
  auto* old_stream = LibXR::STDIO::write_stream_;

  LibXR::RamFS ramfs;
  LibXR::Pipe input(64), output(256);
  LibXR::Mutex mutex;
  LibXR::STDIO::write_ = &output.GetWritePort();
  LibXR::STDIO::write_mutex_ = &mutex;
  LibXR::STDIO::write_stream_ = nullptr;

  {
    LibXR::Terminal<> t(ramfs, nullptr, &input.GetReadPort(), LibXR::STDIO::write_);
    TEST_ASSERT(LibXR::STDIO::write_stream_ == &t.write_stream_);
  }
  TEST_ASSERT(LibXR::STDIO::write_stream_ == nullptr);

  static constexpr char EXP[] = "after_dtor\n";
  char rx[sizeof(EXP)]{};
  TEST_ASSERT(LibXR::STDIO::Print<"after_dtor\n">() ==
                  static_cast<int>(sizeof(EXP) - 1U) &&
              output.GetReadPort().Size() == sizeof(EXP) - 1U &&
              output.GetReadPort()(LibXR::RawData{rx, sizeof(EXP) - 1U}).SubmitResult() ==
                  LibXR::ErrorCode::OK &&
              std::strcmp(rx, EXP) == 0);

  LibXR::WritePort::Stream ext(&output.GetWritePort());
  {
    LibXR::Terminal<> t(ramfs, nullptr, &input.GetReadPort(), LibXR::STDIO::write_);
    LibXR::STDIO::write_stream_ = &ext;
  }
  TEST_ASSERT(LibXR::STDIO::write_stream_ == &ext &&
              ext.Commit() == LibXR::ErrorCode::OK);

  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_mutex_ = old_mutex;
  LibXR::STDIO::write_stream_ = old_stream;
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
  TestTerminalDestructorUnbindsStdioStream();
}
