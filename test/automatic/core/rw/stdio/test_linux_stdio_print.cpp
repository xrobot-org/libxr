/**
 * @file test_linux_stdio_print.cpp
 * @brief 检查 STDIO 格式化输出及容量不足时保留的前缀。 /
 * Tests STDIO formatting and retained prefixes when capacity is limited.
 *
 * 用 Pipe 接收输出，分别检查直接绑定 WritePort 和绑定 Stream 的路径。
 * Receives output through a Pipe with either a direct WritePort or a bound Stream.
 */

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "libxr.hpp"
#include "test.hpp"

namespace LibXRLinuxStdioPrintTest
{

struct StdioWriteScope
{
  // 构造时替换 STDIO 全局写端，析构时恢复为空，避免影响后续测试。
  // Replace the STDIO global writer during this scope and clear it on destruction.
  explicit StdioWriteScope(LibXR::WritePort& write, LibXR::Mutex& mutex,
                           LibXR::WritePort::Stream* stream = nullptr)
  {
    LibXR::STDIO::write_ = &write;
    LibXR::STDIO::write_mutex_ = &mutex;
    LibXR::STDIO::write_stream_ = stream;
  }

  StdioWriteScope(const StdioWriteScope&) = delete;
  StdioWriteScope& operator=(const StdioWriteScope&) = delete;

  ~StdioWriteScope()
  {
    LibXR::STDIO::write_ = nullptr;
    LibXR::STDIO::write_mutex_ = nullptr;
    LibXR::STDIO::write_stream_ = nullptr;
  }
};

inline int Fail(const char* message)
{
  std::cerr << message << '\n';
  std::exit(1);
  return 0;
}

void TestStdioPrintWrappers()
{
  // Empty fields consume no capacity and must not discard later text.
  {
    LibXR::Pipe pipe(16);
    LibXR::Mutex mutex;
    StdioWriteScope scope(pipe.GetWritePort(), mutex);
    const char* blank = "";
    int written = LibXR::STDIO::Print<"{}a{}b">(blank, blank);
    char rx[2] = {};
    LibXR::ReadOperation op;
    if (written != 2 ||
        pipe.GetReadPort()(LibXR::RawData{rx, sizeof(rx)}, op) != LibXR::ErrorCode::OK ||
        std::memcmp(rx, "ab", sizeof(rx)) != 0)
    {
      Fail("empty field discarded the following text");
    }
  }

  // STDIO::Print 直接使用全局写端口。
  // Format direct: `STDIO::Print` writes directly to global `write_`.
  {
    static constexpr char expected[] = "x=+0007 0x2a ok";

    LibXR::Pipe pipe(64);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    StdioWriteScope stdio_scope(write, mutex);

    uint8_t rx[sizeof(expected) - 1] = {0};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx, sizeof(rx)}, read_op) != LibXR::ErrorCode::OK)
    {
      Fail("format frontend stdio read arm failed");
    }

    int written = LibXR::STDIO::Print<"x={:+05d} {:#x} {}">(7, 42U, "ok");
    if (written != static_cast<int>(sizeof(expected) - 1))
    {
      Fail("format frontend stdio length mismatch");
    }

    if (std::memcmp(rx, expected, sizeof(rx)) != 0)
    {
      Fail("format frontend stdio output mismatch");
    }
  }

  // STDIO::Print 使用绑定的 Stream，输出内容和返回长度保持一致。
  // Format stream-backed: with a bound stream, output still reaches the pipe and returns
  // full length.
  {
    static constexpr char expected[] = "x=+0007 0x2a ok";

    LibXR::Pipe pipe(64);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    LibXR::WriteOperation stream_op;
    LibXR::WritePort::Stream stream(&write, stream_op);
    StdioWriteScope stdio_scope(write, mutex, &stream);

    uint8_t rx[sizeof(expected) - 1] = {0};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx, sizeof(rx)}, read_op) != LibXR::ErrorCode::OK)
    {
      Fail("format frontend stdio stream read arm failed");
    }

    int written = LibXR::STDIO::Print<"x={:+05d} {:#x} {}">(7, 42U, "ok");
    if (written != static_cast<int>(sizeof(expected) - 1))
    {
      Fail("format frontend stdio stream length mismatch");
    }

    if (std::memcmp(rx, expected, sizeof(rx)) != 0)
    {
      Fail("format frontend stdio stream output mismatch");
    }
  }

  // STDIO::Printf 使用全局写端口。
  // Printf direct: printf-literal wrapper uses the same global writer binding.
  {
    static constexpr char expected[] = "+0007 0x2a ok";

    LibXR::Pipe pipe(64);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    StdioWriteScope stdio_scope(write, mutex);

    uint8_t rx[sizeof(expected) - 1] = {0};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx, sizeof(rx)}, read_op) != LibXR::ErrorCode::OK)
    {
      Fail("printf frontend stdio read arm failed");
    }

    int written = LibXR::STDIO::Printf<"%+05d %#x %s">(7, 42U, "ok");
    if (written != static_cast<int>(sizeof(expected) - 1))
    {
      Fail("printf frontend stdio length mismatch");
    }

    if (std::memcmp(rx, expected, sizeof(rx)) != 0)
    {
      Fail("printf frontend stdio output mismatch");
    }
  }

  // STDIO::Printf 使用绑定的 Stream。
  // Printf stream-backed: printf path must also honor the `write_stream_` binding.
  {
    static constexpr char expected[] = "+0007 0x2a ok";

    LibXR::Pipe pipe(64);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    LibXR::WriteOperation stream_op;
    LibXR::WritePort::Stream stream(&write, stream_op);
    StdioWriteScope stdio_scope(write, mutex, &stream);

    uint8_t rx[sizeof(expected) - 1] = {0};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx, sizeof(rx)}, read_op) != LibXR::ErrorCode::OK)
    {
      Fail("printf frontend stdio stream read arm failed");
    }

    int written = LibXR::STDIO::Printf<"%+05d %#x %s">(7, 42U, "ok");
    if (written != static_cast<int>(sizeof(expected) - 1))
    {
      Fail("printf frontend stdio stream length mismatch");
    }

    if (std::memcmp(rx, expected, sizeof(rx)) != 0)
    {
      Fail("printf frontend stdio stream output mismatch");
    }
  }
}

void TestStdioTruncation()
{
  // 直接输出容量不足时，只保留 Pipe 空闲空间可容纳的前缀。
  // Direct writer with insufficient capacity: retain only the prefix that fits the pipe.
  {
    constexpr size_t pipe_capacity = 64;
    constexpr size_t payload_size = pipe_capacity + 16;

    std::array<char, payload_size> payload{};
    for (size_t i = 0; i + 1 < payload.size(); ++i)
    {
      payload[i] = static_cast<char>('a' + (i % 26));
    }
    payload.back() = '\0';

    LibXR::Pipe pipe(pipe_capacity);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    const size_t expected_retained = write.EmptySize();
    StdioWriteScope stdio_scope(write, mutex);

    std::array<uint8_t, payload_size> rx{};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx.data(), expected_retained}, read_op) !=
        LibXR::ErrorCode::OK)
    {
      Fail("stdio pipe-capacity truncation read arm failed");
    }

    int written = LibXR::STDIO::Print<"{}">(payload.data());
    if (written != static_cast<int>(expected_retained))
    {
      Fail("stdio pipe-capacity truncation length mismatch");
    }

    if (std::memcmp(rx.data(), payload.data(), expected_retained) != 0)
    {
      Fail("stdio pipe-capacity truncation payload mismatch");
    }
  }

  // 通过 Stream 输出时，按写端空闲空间截断。
  // Stream-backed insufficient capacity: truncation still follows the underlying writer
  // space.
  {
    constexpr size_t stream_capacity = 64;
    constexpr size_t payload_size = stream_capacity + 16;

    std::array<char, payload_size> payload{};
    for (size_t i = 0; i + 1 < payload.size(); ++i)
    {
      payload[i] = static_cast<char>('a' + (i % 26));
    }
    payload.back() = '\0';

    LibXR::Pipe pipe(stream_capacity);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    LibXR::WriteOperation stream_op;
    LibXR::WritePort::Stream stream(&write, stream_op);
    const size_t expected_retained = write.EmptySize();
    StdioWriteScope stdio_scope(write, mutex, &stream);

    std::array<uint8_t, payload_size> rx{};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx.data(), expected_retained}, read_op) !=
        LibXR::ErrorCode::OK)
    {
      Fail("stdio bound-stream truncation read arm failed");
    }

    int written = LibXR::STDIO::Print<"{}">(payload.data());
    if (written != static_cast<int>(expected_retained))
    {
      Fail("stdio bound-stream truncation length mismatch");
    }

    if (std::memcmp(rx.data(), payload.data(), expected_retained) != 0)
    {
      Fail("stdio bound-stream truncation payload mismatch");
    }
  }

  // 使用小容量 Stream 检查截断返回值和保留的前缀。
  // Very small stream capacity: cover return value and prefix retention for tiny buffers.
  {
    constexpr size_t stream_capacity = 4;
    constexpr size_t payload_size = stream_capacity + 16;

    std::array<char, payload_size> payload{};
    for (size_t i = 0; i + 1 < payload.size(); ++i)
    {
      payload[i] = static_cast<char>('a' + (i % 26));
    }
    payload.back() = '\0';

    LibXR::Pipe pipe(stream_capacity);
    LibXR::ReadPort& read = pipe.GetReadPort();
    LibXR::WritePort& write = pipe.GetWritePort();
    LibXR::Mutex mutex;
    LibXR::WriteOperation stream_op;
    LibXR::WritePort::Stream stream(&write, stream_op);
    const size_t expected_retained = write.EmptySize();
    StdioWriteScope stdio_scope(write, mutex, &stream);

    std::array<uint8_t, payload_size> rx{};
    LibXR::ReadOperation read_op;
    if (read(LibXR::RawData{rx.data(), expected_retained}, read_op) !=
        LibXR::ErrorCode::OK)
    {
      Fail("stdio bound-stream small-capacity truncation read arm failed");
    }

    int written = LibXR::STDIO::Print<"{}">(payload.data());
    if (written != static_cast<int>(expected_retained))
    {
      Fail("stdio bound-stream small-capacity truncation length mismatch");
    }

    if (std::memcmp(rx.data(), payload.data(), expected_retained) != 0)
    {
      Fail("stdio bound-stream small-capacity truncation payload mismatch");
    }
  }
}

void TestStdioConcurrentLazyMutexInit()
{
  // 多个线程在 write_mutex_ 为空时并发首次初始化或打印，必须共用同一把延迟创建的
  // 互斥锁并完整写出全部消息，不发生重复分配或数据损坏。
  // Concurrent first EnsureWriteMutex() / STDIO::Print calls with null write_mutex_ must
  // publish one shared mutex across all threads and write every message intact.
  constexpr uint32_t THREADS = 4U;
  constexpr uint32_t ROUNDS = 8U;

  auto* old_write = LibXR::STDIO::write_;
  auto* old_mutex = LibXR::STDIO::write_mutex_;
  auto* old_stream = LibXR::STDIO::write_stream_;

  for (uint32_t round = 0; round < ROUNDS; ++round)
  {
    LibXR::STDIO::write_mutex_ = nullptr;
    std::atomic<uint32_t> ready{0U};
    std::atomic<uint32_t> start{0U};
    std::array<LibXR::Mutex*, THREADS> seen{};
    std::vector<std::thread> workers;
    workers.reserve(THREADS);

    for (uint32_t i = 0; i < THREADS; ++i)
    {
      workers.emplace_back(
          [i, &ready, &start, &seen]()
          {
            ready.fetch_add(1U, std::memory_order_release);
            while (start.load(std::memory_order_acquire) == 0U)
            {
              std::this_thread::yield();
            }
            seen[i] = LibXR::STDIO::EnsureWriteMutex();
          });
    }

    while (ready.load(std::memory_order_acquire) != THREADS)
    {
      std::this_thread::yield();
    }
    start.store(1U, std::memory_order_release);
    for (auto& w : workers)
    {
      w.join();
    }

    LibXR::Mutex* published = LibXR::STDIO::write_mutex_;
    if (published == nullptr)
    {
      Fail("concurrent EnsureWriteMutex left write_mutex_ null");
    }
    for (uint32_t i = 0; i < THREADS; ++i)
    {
      if (seen[i] != published)
      {
        Fail("concurrent EnsureWriteMutex returned distinct mutex instances");
      }
    }
    delete published;
    LibXR::STDIO::write_mutex_ = nullptr;
  }

  LibXR::Pipe pipe(256);
  LibXR::STDIO::write_ = &pipe.GetWritePort();
  LibXR::STDIO::write_mutex_ = nullptr;
  LibXR::STDIO::write_stream_ = nullptr;

  std::atomic<uint32_t> ready{0U};
  std::atomic<uint32_t> start{0U};
  std::vector<std::thread> workers;
  workers.reserve(THREADS);

  for (uint32_t i = 0; i < THREADS; ++i)
  {
    workers.emplace_back(
        [i, &ready, &start]()
        {
          ready.fetch_add(1U, std::memory_order_release);
          while (start.load(std::memory_order_acquire) == 0U)
          {
            std::this_thread::yield();
          }
          if (LibXR::STDIO::Print<"m{}\n">(i) != 3)
          {
            Fail("concurrent lazy-mutex stdio print returned wrong length");
          }
        });
  }

  while (ready.load(std::memory_order_acquire) != THREADS)
  {
    std::this_thread::yield();
  }
  start.store(1U, std::memory_order_release);
  for (auto& w : workers)
  {
    w.join();
  }

  auto* created_mutex = LibXR::STDIO::write_mutex_;
  if (created_mutex == nullptr)
  {
    Fail("concurrent lazy-mutex stdio print did not initialize write_mutex_");
  }

  const size_t rx_size = pipe.GetReadPort().Size();
  if (rx_size != THREADS * 3U)
  {
    Fail("concurrent lazy-mutex stdio print byte count mismatch");
  }

  std::string rx(rx_size, '\0');
  LibXR::ReadOperation read_op;
  if (pipe.GetReadPort()(LibXR::RawData{rx.data(), rx.size()}, read_op) !=
      LibXR::ErrorCode::OK)
  {
    Fail("concurrent lazy-mutex stdio print read failed");
  }

  for (uint32_t i = 0; i < THREADS; ++i)
  {
    if (rx.find("m" + std::to_string(i) + "\n") == std::string::npos)
    {
      Fail("concurrent lazy-mutex stdio print missing message");
    }
  }

  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_mutex_ = old_mutex;
  LibXR::STDIO::write_stream_ = old_stream;
  delete created_mutex;
}

}  // namespace LibXRLinuxStdioPrintTest

void test_linux_stdio_print()
{
  // 先测正常写入路径，再测容量不足时返回值和保留内容。
  // Check normal write paths first, then truncation return values and retained payload.
  LibXRLinuxStdioPrintTest::TestStdioPrintWrappers();
  LibXRLinuxStdioPrintTest::TestStdioTruncation();
  LibXRLinuxStdioPrintTest::TestStdioConcurrentLazyMutexInit();
}
