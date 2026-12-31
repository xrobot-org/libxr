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
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"
#include "mutex.hpp"
#include "stdio.hpp"

namespace LibXRLinuxStdioPrintTest
{

struct StdioWriteScope
{
  LibXR::WritePort* old_write = LibXR::STDIO::write_;
  LibXR::Mutex* old_mutex = LibXR::STDIO::write_mutex_;
  LibXR::WritePort::Stream* old_stream = LibXR::STDIO::write_stream_;

  StdioWriteScope(LibXR::WritePort& write, LibXR::Mutex* mutex,
                  LibXR::WritePort::Stream* stream = nullptr)
  {
    LibXR::STDIO::write_ = &write;
    LibXR::STDIO::write_mutex_ = mutex;
    LibXR::STDIO::write_stream_ = stream;
  }
  ~StdioWriteScope()
  {
    LibXR::STDIO::write_ = old_write;
    LibXR::STDIO::write_mutex_ = old_mutex;
    LibXR::STDIO::write_stream_ = old_stream;
  }
};

inline void CheckOrFail(bool cond, const char* msg)
{
  if (!cond)
  {
    std::cerr << msg << '\n';
    std::exit(1);
  }
}

void CheckEmptyAndBlankFields()
{
  // Empty fields and all-empty formats must neither discard later text nor hold the port.
  LibXR::Pipe pipe(16);
  LibXR::ReadPort& read = pipe.GetReadPort();
  LibXR::WritePort& write = pipe.GetWritePort();
  LibXR::Mutex mutex;
  const char* blank = "";

  {
    StdioWriteScope scope(write, &mutex);
    CheckOrFail(LibXR::STDIO::Print<"">() == 0 && LibXR::STDIO::Print<"{}">(blank) == 0 &&
                    write.Size() == 0U,
                "empty direct stdio print unexpected output");

    const int written = LibXR::STDIO::Print<"{}a{}b">(blank, blank);
    char rx[2] = {};
    CheckOrFail(written == 2 && read(LibXR::RawData{rx, sizeof(rx)}).Ok() &&
                    std::memcmp(rx, "ab", sizeof(rx)) == 0,
                "empty field in direct Print discarded following text");
  }

  {
    LibXR::WritePort::Stream deferred_stream(&write, {}, false);
    StdioWriteScope scope(write, &mutex, &deferred_stream);
    CheckOrFail(LibXR::STDIO::Printf<"">() == 0 &&
                    LibXR::STDIO::Printf<"%s">(blank) == 0 && write.Size() == 0U,
                "empty deferred-stream stdio printf unexpected output");

    static constexpr char PROBE[] = "!";
    char probe_rx = '\0';
    CheckOrFail(write(LibXR::ConstRawData{PROBE, 1U}) == LibXR::ErrorCode::OK &&
                    read(LibXR::RawData{&probe_rx, 1U}).Ok() && probe_rx == '!',
                "empty deferred-stream stdio printf held producer lock");

    const int written = LibXR::STDIO::Printf<"%sa%sb">(blank, blank);
    char rx[2] = {};
    CheckOrFail(written == 2 && read(LibXR::RawData{rx, sizeof(rx)}).Ok() &&
                    std::memcmp(rx, "ab", sizeof(rx)) == 0,
                "empty field in stream Printf discarded following text");
  }
}

void CheckPrintWrapper(bool use_stream, bool use_printf)
{
  const std::string expected = use_printf ? "+0007 0x2a ok" : "x=+0007 0x2a ok";
  LibXR::Pipe pipe(64);
  LibXR::Mutex mutex;
  std::optional<LibXR::WritePort::Stream> stream;
  if (use_stream)
  {
    stream.emplace(pipe.GetWritePort());
  }
  StdioWriteScope scope(pipe.GetWritePort(), &mutex, use_stream ? &*stream : nullptr);
  std::vector<uint8_t> rx(expected.size(), 0U);
  CheckOrFail(pipe.GetReadPort()(LibXR::RawData{rx.data(), rx.size()}).Ok(),
              "stdio read arm failed");
  const int written = use_printf
                          ? LibXR::STDIO::Printf<"%+05d %#x %s">(7, 42U, "ok")
                          : LibXR::STDIO::Print<"x={:+05d} {:#x} {}">(7, 42U, "ok");
  CheckOrFail(written == static_cast<int>(expected.size()), "stdio length mismatch");
  CheckOrFail(std::memcmp(rx.data(), expected.data(), rx.size()) == 0,
              "stdio output mismatch");
}

void CheckTruncation(size_t capacity, bool use_stream)
{
  const size_t payload_size = capacity + 16U;
  std::vector<char> payload(payload_size, '\0');
  for (size_t i = 0; i + 1 < payload_size; ++i)
  {
    payload[i] = static_cast<char>('a' + (i % 26));
  }
  LibXR::Pipe pipe(capacity);
  LibXR::Mutex mutex;
  std::optional<LibXR::WritePort::Stream> stream;
  if (use_stream)
  {
    stream.emplace(pipe.GetWritePort());
  }
  const size_t expected_retained = pipe.GetWritePort().EmptySize();
  StdioWriteScope scope(pipe.GetWritePort(), &mutex, use_stream ? &*stream : nullptr);
  std::vector<uint8_t> rx(payload_size, 0U);
  CheckOrFail(pipe.GetReadPort()(LibXR::RawData{rx.data(), expected_retained}).Ok(),
              "stdio truncation read arm failed");
  CheckOrFail(
      LibXR::STDIO::Print<"{}">(payload.data()) == static_cast<int>(expected_retained),
      "stdio truncation length mismatch");
  CheckOrFail(std::memcmp(rx.data(), payload.data(), expected_retained) == 0,
              "stdio truncation payload mismatch");
}

template <typename Fn>
void RunBarrierThreads(uint32_t count, Fn&& fn)
{
  std::atomic<uint32_t> ready{0U}, start{0U};
  std::vector<std::thread> workers;
  workers.reserve(count);
  for (uint32_t i = 0; i < count; ++i)
  {
    workers.emplace_back(
        [i, &ready, &start, &fn]()
        {
          ready.fetch_add(1U, std::memory_order_release);
          while (start.load(std::memory_order_acquire) == 0U)
          {
            std::this_thread::yield();
          }
          fn(i);
        });
  }
  while (ready.load(std::memory_order_acquire) != count)
  {
    std::this_thread::yield();
  }
  start.store(1U, std::memory_order_release);
  for (auto& w : workers)
  {
    w.join();
  }
}

void TestStdioConcurrentLazyMutexInit()
{
  constexpr uint32_t THREADS = 4U, ROUNDS = 8U;
  auto* old_write = LibXR::STDIO::write_;
  auto* old_mutex = LibXR::STDIO::write_mutex_;
  auto* old_stream = LibXR::STDIO::write_stream_;

  for (uint32_t round = 0; round < ROUNDS; ++round)
  {
    LibXR::STDIO::write_mutex_ = nullptr;
    std::array<LibXR::Mutex*, THREADS> seen{};
    RunBarrierThreads(THREADS,
                      [&](uint32_t i) { seen[i] = LibXR::STDIO::EnsureWriteMutex(); });
    LibXR::Mutex* published = LibXR::STDIO::write_mutex_;
    CheckOrFail(published != nullptr,
                "concurrent EnsureWriteMutex left write_mutex_ null");
    for (uint32_t i = 0; i < THREADS; ++i)
    {
      CheckOrFail(seen[i] == published, "EnsureWriteMutex returned distinct mutexes");
    }
    delete published;
    LibXR::STDIO::write_mutex_ = nullptr;
  }

  LibXR::Pipe pipe(256);
  StdioWriteScope scope(pipe.GetWritePort(), nullptr, nullptr);
  RunBarrierThreads(THREADS,
                    [](uint32_t i)
                    {
                      CheckOrFail(LibXR::STDIO::Print<"m{}\n">(i) == 3,
                                  "concurrent lazy-mutex stdio print wrong length");
                    });
  auto* created_mutex = LibXR::STDIO::write_mutex_;
  CheckOrFail(created_mutex != nullptr, "lazy-mutex stdio print left mutex null");
  const size_t rx_size = pipe.GetReadPort().Size();
  CheckOrFail(rx_size == THREADS * 3U, "lazy-mutex stdio print byte count mismatch");
  std::string rx(rx_size, '\0');
  CheckOrFail(pipe.GetReadPort()(LibXR::RawData{rx.data(), rx.size()}).Ok(),
              "lazy-mutex stdio print read failed");
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    CheckOrFail(rx.find("m" + std::to_string(i) + "\n") != std::string::npos,
                "lazy-mutex stdio print missing message");
  }
  LibXR::STDIO::write_ = old_write;
  LibXR::STDIO::write_mutex_ = old_mutex;
  LibXR::STDIO::write_stream_ = old_stream;
  delete created_mutex;
}

}  // namespace LibXRLinuxStdioPrintTest

void test_linux_stdio_print()
{
  LibXRLinuxStdioPrintTest::CheckEmptyAndBlankFields();
  for (bool p : {false, true})
  {
    for (bool s : {false, true})
    {
      LibXRLinuxStdioPrintTest::CheckPrintWrapper(s, p);
    }
  }
  LibXRLinuxStdioPrintTest::CheckTruncation(64U, false);
  LibXRLinuxStdioPrintTest::CheckTruncation(64U, true);
  LibXRLinuxStdioPrintTest::CheckTruncation(4U, true);
  LibXRLinuxStdioPrintTest::TestStdioConcurrentLazyMutexInit();
}
