/**
 * @file test_power.cpp
 * @brief PowerManager 命令、能力门控与启动引脚测试 /
 *        PowerManager command, capability gating, and boot pin tests.
 *
 * 检查无外部钩子可执行文件中：默认无能力时的回退与拒绝、仅平台 bootloader、
 * 仅平台 JumpToApp 与完整能力四种组合的命令/usage/返回值，以及 LinuxPowerManager
 * 构造与拒绝语义。
 * Check capability gating, dynamic usage, error returns, and boot pin behavior in the
 * hookless executable, as well as LinuxPowerManager construction and rejection.
 */

#include <cstring>
#include <string_view>

#include "gpio.hpp"
#include "libxr.hpp"
#include "linux_power.hpp"
#include "power.hpp"
#include "test_assert.hpp"

namespace
{

struct ScopedStdioCapture
{
  explicit ScopedStdioCapture()
      : prev_write(LibXR::STDIO::write_),
        prev_mutex(LibXR::STDIO::write_mutex_),
        prev_stream(LibXR::STDIO::write_stream_)
  {
    LibXR::STDIO::write_ = &pipe.GetWritePort();
    LibXR::STDIO::write_mutex_ = &mutex;
    LibXR::STDIO::write_stream_ = nullptr;
  }

  ~ScopedStdioCapture()
  {
    LibXR::STDIO::write_ = prev_write;
    LibXR::STDIO::write_mutex_ = prev_mutex;
    LibXR::STDIO::write_stream_ = prev_stream;
  }

  std::string_view ReadAll()
  {
    const size_t avail = pipe.GetReadPort().Size();
    TEST_ASSERT(avail < sizeof(buf));
    if (avail > 0U)
    {
      LibXR::ReadOperation op;
      TEST_ASSERT(pipe.GetReadPort()(LibXR::RawData{buf, avail}, op) ==
                  LibXR::ErrorCode::OK);
    }
    buf[avail] = '\0';
    return std::string_view(buf, avail);
  }

  LibXR::Pipe pipe{128};
  LibXR::Mutex mutex;
  LibXR::WritePort* prev_write = nullptr;
  LibXR::Mutex* prev_mutex = nullptr;
  LibXR::WritePort::Stream* prev_stream = nullptr;
  char buf[128] = {};
};

class ConfigurablePower : public LibXR::PowerManager
{
 public:
  ConfigurablePower(bool platform_bootloader, bool platform_app,
                    std::uintptr_t app_addr = 0U)
      : PowerManager(app_addr),
        platform_bootloader_(platform_bootloader),
        platform_app_(platform_app)
  {
  }

  void Reset() override { resets++; }
  void Shutdown() override { shutdowns++; }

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

 public:
  int resets = 0;
  int shutdowns = 0;
  int bootloaders = 0;
  int apps = 0;
  std::uintptr_t last_app_addr = 0U;
  LibXR::ErrorCode app_result = LibXR::ErrorCode::OK;

 private:
  bool platform_bootloader_ = false;
  bool platform_app_ = false;
};

class DefaultBasePower : public LibXR::PowerManager
{
 public:
  using LibXR::PowerManager::PowerManager;

  void Reset() override { resets++; }
  void Shutdown() override { shutdowns++; }

  int resets = 0;
  int shutdowns = 0;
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

int Run(LibXR::RamFS::File& command, const char* arg)
{
  char name[] = "power";
  char buffer[16] = {};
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

}  // namespace

void test_power()
{
  // 1. 基类默认实现：无 bootloader、无 app，直接调用退化为 Reset() / NOT_SUPPORT。
  {
    LibXR::RamFS ramfs("test_default");
    DefaultBasePower power;
    TEST_ASSERT(!power.HasBootloader());
    TEST_ASSERT(!power.HasApp());
    TEST_ASSERT(power.GetAppAddress() == 0U);

    power.JumpToBootloader();
    TEST_ASSERT(power.resets == 1);
    TEST_ASSERT(power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(power.JumpToApp(0x80020000U) == LibXR::ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(power.resets == 1);

    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr && command->IsExecutable());

    TEST_ASSERT(Run(*command, "reset") == 0);
    TEST_ASSERT(power.resets == 2);
    TEST_ASSERT(Run(*command, "shutdown") == 0);
    TEST_ASSERT(power.shutdowns == 1);

    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "bootloader") == -1);
      TEST_ASSERT(capture.ReadAll() == "usage: power reset|shutdown\r\n");
    }
    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "app") == -1);
      TEST_ASSERT(capture.ReadAll() == "usage: power reset|shutdown\r\n");
    }
    TEST_ASSERT(power.resets == 2 && power.shutdowns == 1);

    // 无 bootloader 能力时，按键匹配也不应触发 Reset()。
    FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.resets == 2);
  }

  // 2. 仅平台 bootloader 能力。
  {
    LibXR::RamFS ramfs("test_boot");
    ConfigurablePower power(true, false, 0x80020000U);
    TEST_ASSERT(power.HasBootloader());
    TEST_ASSERT(!power.HasApp());
    power.RegisterCommand(ramfs);

    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);
    TEST_ASSERT(Run(*command, "bootloader") == 0);
    TEST_ASSERT(power.bootloaders == 1);

    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "app") == -1);
      TEST_ASSERT(capture.ReadAll() == "usage: power reset|shutdown|bootloader\r\n");
    }
    TEST_ASSERT(power.apps == 0);

    FixedGPIO low(false);
    FixedGPIO high(true);
    power.CheckBootloaderPin(high, false);
    TEST_ASSERT(power.bootloaders == 1);
    power.CheckBootloaderPin(low, false);
    TEST_ASSERT(power.bootloaders == 2);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.bootloaders == 3);
  }

  // 3. 仅 JumpToApp 能力，含零地址/失败拒绝边界。
  {
    LibXR::RamFS ramfs("test_app");
    ConfigurablePower power(false, true, 0x08020000U);
    TEST_ASSERT(!power.HasBootloader());
    TEST_ASSERT(power.HasApp());
    power.RegisterCommand(ramfs);

    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);
    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "bootloader") == -1);
      TEST_ASSERT(capture.ReadAll() == "usage: power reset|shutdown|app\r\n");
    }

    TEST_ASSERT(Run(*command, "app") == 0);
    TEST_ASSERT(power.apps == 1 && power.last_app_addr == 0x08020000U);

    power.app_result = LibXR::ErrorCode::FAILED;
    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "app") == -1);
      TEST_ASSERT(capture.ReadAll() == "power app failed\r\n");
    }
    TEST_ASSERT(power.apps == 2 && power.resets == 0);

    // 传入了 JumpToApp 实现但未传非零地址时，power app 也不开放。
    ConfigurablePower unset_addr(false, true, 0U);
    TEST_ASSERT(!unset_addr.HasApp());
  }

  // 4. 同时开启两种能力时的 usage 与命令路由。
  {
    LibXR::RamFS ramfs("test_both");
    ConfigurablePower power(true, true, 0x80020004U);
    TEST_ASSERT(power.HasBootloader() && power.HasApp());
    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);

    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "invalid") == -1);
      TEST_ASSERT(capture.ReadAll() == "usage: power reset|shutdown|bootloader|app\r\n");
    }
    TEST_ASSERT(Run(*command, "bootloader") == 0 && power.bootloaders == 1);
    TEST_ASSERT(Run(*command, "app") == 0 && power.apps == 1 &&
                power.last_app_addr == 0x80020004U);
  }

  // 5. LinuxPowerManager 双构造与拒绝语义（不调用真实关机/重启）。
  {
    LibXR::LinuxPowerManager linux_default;
    LibXR::LinuxPowerManager linux_with_app(0x1000U);
    TEST_ASSERT(!linux_default.HasBootloader() && !linux_default.HasApp());
    TEST_ASSERT(linux_default.GetAppAddress() == 0U);
    TEST_ASSERT(!linux_with_app.HasBootloader() && !linux_with_app.HasApp());
    TEST_ASSERT(linux_with_app.GetAppAddress() == 0x1000U);
    TEST_ASSERT(linux_with_app.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(linux_with_app.JumpToApp(0x1000U) == LibXR::ErrorCode::NOT_SUPPORT);
  }
}
