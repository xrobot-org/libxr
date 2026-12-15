/**
 * @file test_integration.cpp
 * @brief Terminal 命令处理集成测试 / Terminal command-processing integration tests.
 *
 * 检查路径解析、命令执行、无效命令和普通文件的报错，以及补全与不可打印字符处理。
 * Check paths, command execution, error messages, completion and handling of
 * non-printable input.
 */

#include <cstring>
#include <vector>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
struct TerminalDestroyProbe
{
  LibXR::Terminal<>* active_terminal = nullptr;
  LibXR::WriteOperation::OperationType observed_op_type =
      LibXR::WriteOperation::OperationType::BLOCK;
  size_t flushed_bytes = 0U;
  char rx[8]{};
};

TerminalDestroyProbe g_destroy_probe;

void ObserveTerminalDestroyWriteFun(LibXR::WritePort& port, bool in_isr)
{
  auto queue = port.GetWriteQueue(in_isr);
  if (!queue.Empty())
  {
    TEST_ASSERT(g_destroy_probe.active_terminal != nullptr);
    g_destroy_probe.observed_op_type = g_destroy_probe.active_terminal->write_op_.type;
    const size_t n = queue.AvailableSize();
    TEST_ASSERT(g_destroy_probe.flushed_bytes + n <= sizeof(g_destroy_probe.rx) - 1U);
    queue.PopAll(
        reinterpret_cast<uint8_t*>(g_destroy_probe.rx + g_destroy_probe.flushed_bytes));
    g_destroy_probe.flushed_bytes += n;
  }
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

void TestTerminalDestructorResetsWriteOp()
{
  auto* old_write = LibXR::STDIO::write_;
  auto* old_mutex = LibXR::STDIO::write_mutex_;
  auto* old_stream = LibXR::STDIO::write_stream_;

  LibXR::RamFS ramfs;
  LibXR::Pipe input(64);
  LibXR::Mutex mutex;
  LibXR::Semaphore block_sem;

  g_destroy_probe = TerminalDestroyProbe{};
  LibXR::WritePort queued_port(4, 64);
  queued_port = &ObserveTerminalDestroyWriteFun;

  LibXR::STDIO::write_ = &queued_port;
  LibXR::STDIO::write_mutex_ = &mutex;
  LibXR::STDIO::write_stream_ = nullptr;

  {
    LibXR::Terminal<> bound_terminal(ramfs, nullptr, &input.GetReadPort(),
                                     LibXR::STDIO::write_);
    g_destroy_probe.active_terminal = &bound_terminal;
    bound_terminal.write_op_ = LibXR::WriteOperation(block_sem, 10);
    TEST_ASSERT(bound_terminal.write_op_.type ==
                LibXR::WriteOperation::OperationType::BLOCK);
    TEST_ASSERT(bound_terminal.write_stream_.Write(LibXR::ConstRawData{"bnd", 3U}) ==
                LibXR::ErrorCode::OK);
  }
  g_destroy_probe.active_terminal = nullptr;
  TEST_ASSERT(g_destroy_probe.observed_op_type ==
              LibXR::WriteOperation::OperationType::NONE);
  TEST_ASSERT(g_destroy_probe.flushed_bytes == 3U);
  TEST_ASSERT(LibXR::STDIO::write_stream_ == nullptr);
  TEST_ASSERT(block_sem.Wait(0) == LibXR::ErrorCode::TIMEOUT);

  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_mutex_ = old_mutex;
  LibXR::STDIO::write_stream_ = old_stream;

  g_destroy_probe.observed_op_type = LibXR::WriteOperation::OperationType::BLOCK;
  {
    LibXR::Terminal<> unbound_terminal(ramfs, nullptr, &input.GetReadPort(),
                                       &queued_port);
    TEST_ASSERT(&queued_port != LibXR::STDIO::write_);
    g_destroy_probe.active_terminal = &unbound_terminal;
    unbound_terminal.write_op_ = LibXR::WriteOperation(block_sem, 10);
    TEST_ASSERT(unbound_terminal.write_op_.type ==
                LibXR::WriteOperation::OperationType::BLOCK);
    TEST_ASSERT(unbound_terminal.write_stream_.Write(LibXR::ConstRawData{"ubd", 3U}) ==
                LibXR::ErrorCode::OK);
  }
  g_destroy_probe.active_terminal = nullptr;
  TEST_ASSERT(g_destroy_probe.observed_op_type ==
              LibXR::WriteOperation::OperationType::NONE);
  TEST_ASSERT(g_destroy_probe.flushed_bytes == 6U);
  TEST_ASSERT(std::strcmp(g_destroy_probe.rx, "bndubd") == 0);
  TEST_ASSERT(block_sem.Wait(0) == LibXR::ErrorCode::TIMEOUT);
}
}  // namespace

void test_terminal()
{
  LibXR::RamFS ramfs;
  LibXR::Pipe input(64);
  LibXR::Pipe output(256);
  LibXR::Terminal<> terminal(ramfs, nullptr, &input.GetReadPort(),
                             &output.GetWritePort());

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
  TestTerminalDestructorResetsWriteOp();
}
