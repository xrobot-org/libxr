#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "libxr_pipe.hpp"
#include "libxr_rw.hpp"
#include "mutex.hpp"
#include "power.hpp"
#include "ramfs.hpp"
#include "stdio.hpp"
#include "test_assert.hpp"

namespace LibXR
{
struct StdioTestPeer
{
  static LibXR::Mutex* LoadMutex() noexcept
  {
    return STDIO::write_mutex_.load(std::memory_order_acquire);
  }
  static void StoreMutex(LibXR::Mutex* mutex) noexcept
  {
    STDIO::write_mutex_.store(mutex, std::memory_order_release);
  }
};
}  // namespace LibXR

namespace power_test
{

struct ScopedStdioCapture
{
  ScopedStdioCapture()
      : prev_write(LibXR::STDIO::write_.load(std::memory_order_acquire)),
        prev_mutex(LibXR::StdioTestPeer::LoadMutex())
  {
    LibXR::STDIO::write_.store(&pipe.GetWritePort(), std::memory_order_release);
    LibXR::StdioTestPeer::StoreMutex(&mutex);
  }
  ~ScopedStdioCapture()
  {
    LibXR::STDIO::write_.store(prev_write, std::memory_order_release);
    LibXR::StdioTestPeer::StoreMutex(prev_mutex);
  }
  std::string_view ReadAll()
  {
    const size_t avail = pipe.GetReadPort().Size();
    TEST_ASSERT(avail < sizeof(buf));
    if (avail > 0U)
    {
      TEST_ASSERT(pipe.GetReadPort()(LibXR::RawData{buf, avail}).SubmitResult() ==
                  LibXR::ErrorCode::OK);
    }
    buf[avail] = '\0';
    return std::string_view(buf, avail);
  }
  LibXR::Pipe pipe{128};
  LibXR::Mutex mutex;
  LibXR::WritePort* prev_write = nullptr;
  LibXR::Mutex* prev_mutex = nullptr;
  char buf[128] = {};
};

class MockPower : public LibXR::PowerManager
{
 public:
  MockPower(bool platform_bootloader, bool platform_app, std::uintptr_t app_addr = 0U)
      : PowerManager(app_addr),
        platform_bootloader_(platform_bootloader),
        platform_app_(platform_app)
  {
  }
  void Reset() override { resets++; }
  void Shutdown() override { shutdowns++; }

  int resets = 0, shutdowns = 0, bootloaders = 0, apps = 0;
  std::uintptr_t last_app_addr = 0U;
  LibXR::ErrorCode app_result = LibXR::ErrorCode::OK;

 protected:
  void EnterBootloader() override { bootloaders++; }
  bool HasPlatformBootloader() const override { return platform_bootloader_; }
  LibXR::ErrorCode EnterApp(std::uintptr_t addr) override
  {
    last_app_addr = addr;
    apps++;
    return app_result;
  }
  bool HasPlatformJumpToApp() const override { return platform_app_; }

 private:
  bool platform_bootloader_ = false, platform_app_ = false;
};

class FixedGPIO : public LibXR::GPIO
{
 public:
  explicit FixedGPIO(bool level) : level_(level) {}
  bool Read() override { return level_; }
  void Write(bool) override {}
  LibXR::ErrorCode EnableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode DisableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode SetConfig(Configuration) override { return LibXR::ErrorCode::OK; }

 private:
  bool level_;
};

inline int Run(LibXR::RamFS::File& command, const char* arg)
{
  char name[] = "power", buffer[16] = {};
  char* argv[2] = {name, buffer};
  if (arg == nullptr)
  {
    return command.Run(1, argv);
  }
  for (int i = 0; arg[i] != '\0' && i < 15; i++)
  {
    buffer[i] = arg[i];
  }
  return command.Run(2, argv);
}

inline void ExpectCmd(LibXR::RamFS::File& command, const char* arg, int expected_rc,
                      std::string_view expected_out)
{
  ScopedStdioCapture capture;
  TEST_ASSERT(Run(command, arg) == expected_rc && capture.ReadAll() == expected_out);
}
}  // namespace power_test
