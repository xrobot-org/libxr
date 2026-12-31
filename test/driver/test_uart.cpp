/**
 * @file test_uart.cpp
 * @brief UART tests using Linux pseudo-terminals.
 */

#include <poll.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "linux_uart.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
using namespace LibXR;
using Clock = std::chrono::steady_clock;
constexpr auto WAIT_LIMIT = std::chrono::seconds(5);

template <typename Predicate>
void WaitUntil(Predicate predicate)
{
  const auto deadline = Clock::now() + WAIT_LIMIT;
  while (!predicate())
  {
    TEST_ASSERT(Clock::now() < deadline);
    Thread::Sleep(1);
  }
}

struct Pty
{
  Pty()
  {
    master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    TEST_ASSERT(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
    char* name = ptsname(master);
    TEST_ASSERT(name != nullptr);
    path = name;
    observer = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    TEST_ASSERT(observer >= 0);
  }
  uint32_t Baudrate() const
  {
    termios2 cfg{};
    TEST_ASSERT(ioctl(observer, TCGETS2, &cfg) == 0);
    return cfg.c_ospeed;
  }
  void Send(const std::vector<uint8_t>& d)
  {
    Transfer(true, const_cast<uint8_t*>(d.data()), d.size());
  }
  std::vector<uint8_t> Receive(size_t sz)
  {
    std::vector<uint8_t> d(sz);
    Transfer(false, d.data(), sz);
    return d;
  }
  void Transfer(bool wr, uint8_t* buf, size_t sz)
  {
    size_t off = 0;
    const auto dl = Clock::now() + WAIT_LIMIT;
    while (off < sz)
    {
      const ssize_t n =
          wr ? write(master, buf + off, sz - off) : read(master, buf + off, sz - off);
      if (n > 0)
      {
        off += static_cast<size_t>(n);
        continue;
      }
      TEST_ASSERT(n < 0 && (errno == EINTR || errno == EAGAIN) && Clock::now() < dl);
      Thread::Sleep(1);
    }
  }
  void ExpectNoOutput()
  {
    pollfd item{master, POLLIN, 0};
    TEST_ASSERT(poll(&item, 1, 20) == 0);
  }
  int master = -1, observer = -1;
  std::string path;
};

enum class CompletionState : uint32_t
{
  READY = 0U,
  RUNNING = 1U,
  DONE = 2U,
  ERROR = 3U,
};

struct Completion
{
  Completion()
      : cb(Callback<ErrorCode>::Create(
            [](bool, Completion* s, ErrorCode r)
            {
              s->last_result.store(static_cast<int32_t>(r), std::memory_order_release);
              s->state.store(
                  r == ErrorCode::OK ? CompletionState::DONE : CompletionState::ERROR,
                  std::memory_order_release);
            },
            this))
  {
  }
  Completion(const Completion&) = delete;
  Completion& operator=(const Completion&) = delete;
  void Begin()
  {
    last_result.store(static_cast<int32_t>(ErrorCode::BUSY), std::memory_order_release);
    state.store(CompletionState::RUNNING, std::memory_order_release);
  }
  bool Is(CompletionState e) const { return state.load(std::memory_order_acquire) == e; }
  void Wait(CompletionState e = CompletionState::DONE) const
  {
    WaitUntil([&] { return Is(e); });
  }
  std::atomic<CompletionState> state{CompletionState::READY};
  std::atomic<int32_t> last_result{static_cast<int32_t>(ErrorCode::EMPTY)};
  Callback<ErrorCode> cb;
};

struct DevicePath
{
  explicit DevicePath(const Pty* initial = nullptr)
  {
    TEST_ASSERT(mkdtemp(directory) != nullptr);
    path = std::string(directory) + "/uart";
    if (initial != nullptr)
    {
      Connect(*initial);
    }
    else
    {
      const int fd = open(path.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0600);
      TEST_ASSERT(fd >= 0 && close(fd) == 0);
    }
  }
  ~DevicePath()
  {
    Remove();
    TEST_ASSERT(rmdir(directory) == 0);
  }
  void Remove() { TEST_ASSERT(unlink(path.c_str()) == 0); }
  void Connect(const Pty& pty)
  {
    TEST_ASSERT(symlink(pty.path.c_str(), path.c_str()) == 0);
  }
  void Disconnect(const Pty& pty)
  {
    Remove();
    TEST_ASSERT(close(pty.observer) == 0 && close(pty.master) == 0);
  }
  char directory[sizeof("/tmp/libxr-uart-test-XXXXXX")] = "/tmp/libxr-uart-test-XXXXXX";
  std::string path;
};

std::vector<uint8_t> Pattern(size_t size)
{
  std::vector<uint8_t> result(size);
  for (size_t i = 0; i < size; ++i)
  {
    result[i] = static_cast<uint8_t>(i * 17U + i / 251U);
  }
  return result;
}

struct Fixture
{
  explicit Fixture(size_t capacity = 64)
  {
    uart = new LinuxUART(pty.path.c_str(), 115200, UART::Parity::NO_PARITY, 8, 1, 8,
                         capacity);
    TEST_ASSERT(pty.Baudrate() == 115200);
  }
  Pty pty;
  LinuxUART* uart = nullptr;
  Completion completion;
};
}  // namespace

void test_linux_uart_rx_backpressure()
{
  auto* f = new Fixture;
  auto read_sync = MakeSync(f->uart->Read, std::chrono::milliseconds(1000));
  const auto expected = Pattern(192);
  f->pty.Send(expected);
  WaitUntil([&] { return f->uart->Read->Size() == 64; });
  std::vector<uint8_t> received;
  for (size_t i = 0; i < 3; ++i)
  {
    std::array<uint8_t, 64> chunk{};
    TEST_ASSERT(read_sync(RawData{chunk.data(), chunk.size()}) == ErrorCode::OK);
    received.insert(received.end(), chunk.begin(), chunk.end());
  }
  TEST_ASSERT(received == expected && f->uart->Read->Size() == 0);
}

void test_linux_uart_tx_backpressure()
{
  constexpr size_t SZ = 256 * 1024;
  auto* f = new Fixture(SZ + 64);
  auto exp = Pattern(SZ);
  f->completion.Begin();
  TEST_ASSERT(f->uart->Write(ConstRawData{exp.data(), exp.size()}, f->completion.cb) ==
              ErrorCode::OK);
  WaitUntil([&] { return f->uart->Write->Size() > 0 && f->uart->Write->Size() < SZ; });
  const UART::Configuration cfg{57600, UART::Parity::NO_PARITY, 8, 1};
  const std::vector<uint8_t> sfx{0, 0xFF, '\r', '\n', 0x11, 0x13};
  auto* sfx_c = new Completion;
  sfx_c->Begin();
  TEST_ASSERT(f->completion.Is(CompletionState::RUNNING) &&
              f->uart->SetConfig(cfg) == ErrorCode::OK && f->pty.Baudrate() == 115200 &&
              f->uart->Write(ConstRawData{sfx.data(), sfx.size()}, sfx_c->cb) ==
                  ErrorCode::OK);
  exp.insert(exp.end(), sfx.begin(), sfx.end());
  TEST_ASSERT(f->pty.Receive(exp.size()) == exp);
  sfx_c->Wait();
  TEST_ASSERT(f->completion.Is(CompletionState::DONE));
  WaitUntil([&] { return f->pty.Baudrate() == cfg.baudrate; });
}

void test_linux_uart_block_timeout()
{
  auto* f = new Fixture(256 * 1024);
  auto write_sync = MakeSync(f->uart->Write, std::chrono::milliseconds(30));
  const auto exp = Pattern(256 * 1024);
  TEST_ASSERT(write_sync(ConstRawData{exp.data(), exp.size()}) == ErrorCode::TIMEOUT &&
              f->uart->Write->Size() > 0 && f->pty.Receive(exp.size()) == exp);
  WaitUntil([&] { return f->uart->Write->Size() == 0; });
  const uint8_t m = 0xA5;
  TEST_ASSERT(write_sync.WithTimeout(std::chrono::milliseconds(1000),
                                     ConstRawData{&m, 1}) == ErrorCode::OK &&
              f->pty.Receive(1) == std::vector<uint8_t>{0xA5});
}

void test_linux_uart_callback_write()
{
  struct Ctx
  {
    Fixture fixture;
    std::atomic<int> calls{0};
    std::atomic<int32_t> submit_result{static_cast<int32_t>(ErrorCode::FAILED)};
    std::array<uint8_t, 3> second{4, 5, 6};
  };
  auto* ctx = new Ctx;
  auto cb = Callback<ErrorCode>::Create(
      [](bool isr, Ctx* s, ErrorCode ec)
      {
        TEST_ASSERT(!isr && ec == ErrorCode::OK);
        s->fixture.completion.Begin();
        s->submit_result.store(
            static_cast<int32_t>(s->fixture.uart->Write(ConstRawData{s->second.data(), 3},
                                                        s->fixture.completion.cb)),
            std::memory_order_release);
        s->calls.fetch_add(1, std::memory_order_release);
      },
      ctx);
  const uint8_t first[3]{1, 2, 3};
  TEST_ASSERT(ctx->fixture.uart->Write(ConstRawData{first, 3}, cb) == ErrorCode::OK &&
              ctx->fixture.pty.Receive(6) == std::vector<uint8_t>({1, 2, 3, 4, 5, 6}));
  ctx->fixture.completion.Wait();
  TEST_ASSERT(ctx->calls.load(std::memory_order_acquire) == 1 &&
              static_cast<ErrorCode>(
                  ctx->submit_result.load(std::memory_order_acquire)) == ErrorCode::OK);
}

void test_linux_uart_stream_config()
{
  auto* f = new Fixture;
  auto* stream = new WritePort::Stream(f->uart->Write.Port(), f->completion.cb);
  const auto exp = Pattern(32);
  const UART::Configuration cfg{57600, UART::Parity::NO_PARITY, 8, 1};
  TEST_ASSERT(stream->Write(ConstRawData{exp.data(), exp.size()}) == ErrorCode::OK);
  f->pty.ExpectNoOutput();
  TEST_ASSERT(f->uart->SetConfig(cfg) == ErrorCode::OK);
  WaitUntil([&] { return f->pty.Baudrate() == cfg.baudrate; });
  f->pty.ExpectNoOutput();
  f->completion.Begin();
  TEST_ASSERT(stream->Commit() == ErrorCode::OK && f->pty.Receive(exp.size()) == exp);
  f->completion.Wait();
  TEST_ASSERT(f->uart->SetConfig({0, UART::Parity::NO_PARITY, 8, 1}) ==
              ErrorCode::ARG_ERR);
}

void test_linux_uart_reconnect()
{
  auto *old_p = new Pty, *next_p = new Pty;
  DevicePath dev(old_p);
  auto* uart = new LinuxUART(dev.path.c_str());
  TEST_ASSERT(old_p->Baudrate() == 115200);
  dev.Disconnect(*old_p);
  WaitUntil(
      [&]
      {
        for (const auto& e : std::filesystem::directory_iterator("/proc/self/fd"))
        {
          std::error_code ec;
          const auto t = std::filesystem::read_symlink(e.path(), ec).string();
          if (!ec && (t == old_p->path || t == old_p->path + " (deleted)"))
          {
            return false;
          }
        }
        return true;
      });
  auto *c = new Completion, *rc = new Completion;
  const auto exp = Pattern(48);
  c->Begin();
  rc->Begin();
  const UART::Configuration cfg{38400, UART::Parity::NO_PARITY, 8, 1};
  auto* rx = new std::array<uint8_t, 48>;
  TEST_ASSERT(
      uart->Write(ConstRawData{exp.data(), 48}, c->cb) == ErrorCode::OK &&
      uart->SetConfig(cfg) == ErrorCode::OK && uart->SetConfig(cfg) == ErrorCode::BUSY &&
      uart->Read(RawData{rx->data(), 48}, rc->cb).SubmitResult() == ErrorCode::OK);
  dev.Connect(*next_p);
  TEST_ASSERT(next_p->Receive(48) == exp && next_p->Baudrate() == cfg.baudrate);
  next_p->Send(exp);
  rc->Wait();
  TEST_ASSERT(std::memcmp(rx->data(), exp.data(), 48) == 0 &&
              c->Is(CompletionState::DONE));
}

void test_linux_uart_partial_disconnect()
{
  auto *old_p = new Pty, *next_p = new Pty;
  DevicePath dev(old_p);
  constexpr size_t SZ = 256 * 1024;
  auto* uart =
      new LinuxUART(dev.path.c_str(), 115200, UART::Parity::NO_PARITY, 8, 1, 8, SZ + 64);
  const auto first = Pattern(SZ), second = Pattern(32);
  auto *c1 = new Completion, *c2 = new Completion;
  c1->Begin();
  c2->Begin();
  TEST_ASSERT(uart->Write(ConstRawData{first.data(), SZ}, c1->cb) == ErrorCode::OK);
  WaitUntil([&] { return uart->Write->Size() > 0 && uart->Write->Size() < SZ; });
  TEST_ASSERT(uart->Write(ConstRawData{second.data(), 32}, c2->cb) == ErrorCode::OK);
  dev.Disconnect(*old_p);
  c1->Wait(CompletionState::ERROR);
  TEST_ASSERT(c2->Is(CompletionState::RUNNING));
  dev.Connect(*next_p);
  TEST_ASSERT(next_p->Receive(32) == second);
  c2->Wait();
  next_p->ExpectNoOutput();
}

void test_linux_uart_initial_open_recovery()
{
  auto* pty = new Pty;
  DevicePath device;
  auto* uart = new LinuxUART(device.path.c_str());
  auto* completion = new Completion;
  const auto expected = Pattern(32);
  completion->Begin();
  TEST_ASSERT(uart->Write(ConstRawData{expected.data(), expected.size()},
                          completion->cb) == ErrorCode::OK);
  device.Remove();
  device.Connect(*pty);
  TEST_ASSERT(pty->Receive(expected.size()) == expected);
  completion->Wait();
}
