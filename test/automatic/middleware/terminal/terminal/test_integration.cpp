/**
 * @file test_integration.cpp
 * @brief Terminal 命令处理集成测试 / Terminal command-processing integration tests.
 *
 * 检查路径解析、命令执行、无效命令和普通文件的报错，以及补全与不可打印字符处理。
 * Check paths, command execution, error messages, completion and handling of
 * non-printable input.
 */

#include <atomic>
#include <cstring>
#include <vector>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
void CheckPollingContention()
{
  using namespace LibXR;
  using Status = ReadOperation::OperationPollingStatus;
  RamFS ramfs;
  Pipe input(16);
  Pipe output(256);
  auto& port = input.GetReadPort();
  Terminal<> terminal(ramfs, nullptr, &port, &output.GetWritePort());
  int calls = 0;
  auto command = RamFS::CreateCommand<int*>(
      "go",
      [](int* count, int, char**)
      {
        ++*count;
        return 0;
      },
      &calls);
  ramfs.Add(command);
  auto feed = [&](const char* data)
  {
    WriteOperation op;
    TEST_ASSERT(input.GetWritePort()(ConstRawData{data, std::strlen(data)}, op) ==
                ErrorCode::OK);
  };

  terminal.read_status_ = Status::ERROR;
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(terminal.read_status_ == Status::READY);

  uint8_t other_byte = 0;
  std::atomic<Status> other_status{Status::READY};
  ReadOperation other(other_status);
  TEST_ASSERT(port(RawData{&other_byte, 1u}, other) == ErrorCode::OK);
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(terminal.read_status_ == Status::READY);
  feed("!");
  TEST_ASSERT(other_status == Status::DONE && other_byte == '!');
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(terminal.read_status_ == Status::RUNNING);
  feed("\ngo\n");
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(terminal.read_status_ == Status::DONE);

  // Another reader wins the port between completion and resubmission.
  uint8_t more[4]{};
  TEST_ASSERT(port(RawData{more, sizeof(more)}, other) == ErrorCode::OK);
  feed("abc");
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(calls == 1);
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(calls == 1);
  TEST_ASSERT(terminal.read_status_ == Status::READY);
  feed("?go\n");
  TEST_ASSERT(other_status == Status::DONE && more[3] == '?');
  Terminal<>::TaskFun(&terminal);
  TEST_ASSERT(calls == 2 && terminal.read_status_ == Status::RUNNING);
  feed(" ");
  TEST_ASSERT(terminal.read_status_ == Status::DONE);
}

void TestTerminalDestructorUnbindsStdioStream()
{
  // Terminal 销毁时若 STDIO::write_stream_ 仍指向自身，必须清空并释放写端口，避免后续
  // STDIO::Print 产生 UAF；若已指向外部流则不得覆盖。
  // ~Terminal() must clear STDIO::write_stream_ and release the port when still bound
  // to it, preventing UAF on subsequent STDIO::Print, without clobbering a rebound
  // stream.
  auto* old_write = LibXR::STDIO::write_;
  auto* old_mutex = LibXR::STDIO::write_mutex_;
  auto* old_stream = LibXR::STDIO::write_stream_;

  LibXR::RamFS ramfs;
  LibXR::Pipe input(64);
  LibXR::Pipe output(256);
  LibXR::Mutex mutex;

  LibXR::STDIO::write_ = &output.GetWritePort();
  LibXR::STDIO::write_mutex_ = &mutex;
  LibXR::STDIO::write_stream_ = nullptr;

  {
    LibXR::Terminal<> scoped_terminal(ramfs, nullptr, &input.GetReadPort(),
                                      LibXR::STDIO::write_);
    TEST_ASSERT(LibXR::STDIO::write_stream_ == &scoped_terminal.write_stream_);
  }

  TEST_ASSERT(LibXR::STDIO::write_stream_ == nullptr);

  static constexpr char EXPECTED[] = "after_dtor\n";
  const int written = LibXR::STDIO::Print<"after_dtor\n">();
  TEST_ASSERT(written == static_cast<int>(sizeof(EXPECTED) - 1U));
  TEST_ASSERT(output.GetReadPort().Size() == sizeof(EXPECTED) - 1U);

  char rx[sizeof(EXPECTED)]{};
  LibXR::ReadOperation read_op;
  TEST_ASSERT(output.GetReadPort()(LibXR::RawData{rx, sizeof(EXPECTED) - 1U}, read_op) ==
              LibXR::ErrorCode::OK);
  TEST_ASSERT(std::strcmp(rx, EXPECTED) == 0);

  LibXR::WriteOperation external_op;
  LibXR::WritePort::Stream external_stream(&output.GetWritePort(), external_op);
  {
    LibXR::Terminal<> rebound_terminal(ramfs, nullptr, &input.GetReadPort(),
                                       LibXR::STDIO::write_);
    LibXR::STDIO::write_stream_ = &external_stream;
  }
  TEST_ASSERT(LibXR::STDIO::write_stream_ == &external_stream);
  TEST_ASSERT(external_stream.Commit() == LibXR::ErrorCode::OK);

  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_mutex_ = old_mutex;
  LibXR::STDIO::write_stream_ = old_stream;
}
}  // namespace

void test_terminal()
{
  CheckPollingContention();
  LibXR::RamFS ramfs;
  LibXR::Pipe input(64);
  LibXR::Pipe output(256);
  LibXR::Terminal<> terminal(ramfs, nullptr, &input.GetReadPort(),
                             &output.GetWritePort());

  // 构造终端不应占用输出端口；探测字节须读完，避免混入后续终端输出。
  // Terminal construction leaves output available; drain the probe before later output.
  {
    static const uint8_t DIRECT_TX[] = {0x31, 0x32, 0x33};
    uint8_t received[sizeof(DIRECT_TX)] = {};
    LibXR::WriteOperation write_op;
    LibXR::ReadOperation read_op;
    TEST_ASSERT(output.GetWritePort()(LibXR::ConstRawData{DIRECT_TX, sizeof(DIRECT_TX)},
                                      write_op) == LibXR::ErrorCode::OK);
    TEST_ASSERT(output.GetReadPort().Size() == sizeof(DIRECT_TX));
    TEST_ASSERT(output.GetReadPort()(LibXR::RawData{received, sizeof(received)},
                                     read_op) == LibXR::ErrorCode::OK);
    TEST_ASSERT(std::memcmp(received, DIRECT_TX, sizeof(DIRECT_TX)) == 0);
    TEST_ASSERT(output.GetReadPort().Size() == 0U);
  }

  // 空格式化也应成功；检查结果前先恢复全局写端口。
  // Empty formatting also succeeds; restore the global write port before checking.
  {
    auto* saved_write = LibXR::STDIO::write_;
    LibXR::STDIO::write_ = &output.GetWritePort();
    const int result = LibXR::STDIO::Printf<"">();
    LibXR::STDIO::write_ = saved_write;
    TEST_ASSERT(result == 0);
    TEST_ASSERT(output.GetReadPort().Size() == 0U);
  }

  auto dir_1 = LibXR::RamFS::CreateDir("dir1");
  auto dir_2 = LibXR::RamFS::CreateDir("dir2");
  auto dir_3 = LibXR::RamFS::CreateDir("dir3");
  int command_count = 0;
  int data_value = 0;
  auto command = LibXR::RamFS::CreateCommand<int*>(
      "run",
      [](int* count, int argc, char** argv)
      {
        TEST_ASSERT(argc == 1);
        TEST_ASSERT(std::strcmp(argv[0], "dir1/dir2/dir3/run") == 0 ||
                    std::strcmp(argv[0], "/dir1/dir2/dir3/run") == 0);
        (*count)++;
        return 0;
      },
      &command_count);
  auto data_file = LibXR::RamFS::CreateFile("data", data_value);
  auto alpha_file = LibXR::RamFS::CreateFile("alpha", data_value);
  auto alphabet_file = LibXR::RamFS::CreateFile("alphabet", data_value);

  ramfs.Add(dir_1);
  ramfs.Add(alpha_file);
  ramfs.Add(alphabet_file);
  dir_1.Add(dir_2);
  dir_2.Add(dir_3);
  dir_3.Add(command);
  dir_3.Add(data_file);

  char absolute_path[] = "/dir1/dir2/dir3";
  TEST_ASSERT(terminal.Path2Dir(absolute_path) == &dir_3);
  TEST_ASSERT(std::strcmp(absolute_path, "/dir1/dir2/dir3") == 0);

  char root_path[] = "/";
  TEST_ASSERT(terminal.Path2Dir(root_path) == &ramfs.root_);
  TEST_ASSERT(std::strcmp(root_path, "/") == 0);

  char relative_path[] = "dir1/dir2/dir3";
  TEST_ASSERT(terminal.Path2Dir(relative_path) == &dir_3);
  TEST_ASSERT(std::strcmp(relative_path, "dir1/dir2/dir3") == 0);

  // 手动推进终端任务，直到输入处理完并等待下一次输入，不启动常驻终端线程。
  // Drive the task until it has consumed the input and awaits more; no permanent terminal
  // thread is started.
  auto run_terminal_until_idle = [&]()
  {
    for (size_t i = 0; i < 4; i++)
    {
      LibXR::Terminal<>::TaskFun(&terminal);
      if (input.GetReadPort().Size() == 0 &&
          terminal.read_status_ == LibXR::ReadOperation::OperationPollingStatus::RUNNING)
      {
        return;
      }
    }
    TEST_ASSERT(false);
  };

  auto write_raw = [&](const void* data, size_t size)
  {
    LibXR::WriteOperation write_op;
    TEST_ASSERT(input.GetWritePort()(LibXR::ConstRawData{data, size}, write_op) ==
                LibXR::ErrorCode::OK);
    run_terminal_until_idle();
  };

  auto write_line = [&](const char* command_line)
  { write_raw(command_line, std::strlen(command_line)); };

  // 相对路径和绝对路径各执行一次命令；普通文件和未知名称只输出错误。
  // Run the command once by each path form; a plain file and unknown names only report
  // errors.
  write_line("dir1/dir2/dir3/run\n");
  TEST_ASSERT(command_count == 1);
  write_line("/dir1/dir2/dir3/run\n");
  TEST_ASSERT(command_count == 2);
  write_line("/dir1/dir2/dir3/data\n");
  TEST_ASSERT(command_count == 2);
  write_line("unknown\n");
  // 两个文件共享 alph 前缀，Tab 应列出候选而不是任意选中其中一个。
  // Two files share the alph prefix; Tab must list candidates rather than choose one
  // arbitrarily.
  write_line("alph\t\n");
  const unsigned char non_printable_unknown[] = {0xFF, 'u', 'n', 'k', 'n',
                                                 'o',  'w', 'n', '\n'};
  write_raw(non_printable_unknown, sizeof(non_printable_unknown));

  const size_t output_size = output.GetReadPort().Size();
  TEST_ASSERT(output_size > 0);

  std::vector<char> terminal_output(output_size + 1, '\0');
  LibXR::ReadOperation read_op;
  TEST_ASSERT(output.GetReadPort()(LibXR::RawData{terminal_output.data(), output_size},
                                   read_op) == LibXR::ErrorCode::OK);
  TEST_ASSERT(std::strstr(terminal_output.data(), "Not an executable file.") != nullptr);
  TEST_ASSERT(std::strstr(terminal_output.data(), "Command not found.") != nullptr);
  TEST_ASSERT(std::memchr(terminal_output.data(), static_cast<unsigned char>(0xFF),
                          output_size) == nullptr);
  TEST_ASSERT(std::strstr(terminal_output.data(), "alpha") != nullptr);
  TEST_ASSERT(std::strstr(terminal_output.data(), "alphabet") != nullptr);

  size_t command_not_found_count = 0;
  const char* search = terminal_output.data();
  while ((search = std::strstr(search, "Command not found.")) != nullptr)
  {
    command_not_found_count++;
    search += std::strlen("Command not found.");
  }
  TEST_ASSERT(command_not_found_count == 2);

  // 结束前满足最后一笔挂起读请求，保证销毁 Terminal 和 Pipe 时没有在途异步读。
  // Settle the final pending read before ~Terminal() and ~Pipe() run.
  {
    LibXR::WriteOperation settle_op;
    TEST_ASSERT(input.GetWritePort()(LibXR::ConstRawData{"\n", 1U}, settle_op) ==
                LibXR::ErrorCode::OK);
    TEST_ASSERT(terminal.read_status_.load(std::memory_order_acquire) ==
                LibXR::ReadOperation::OperationPollingStatus::DONE);
  }

  TestTerminalDestructorUnbindsStdioStream();
}
