/**
 * @file test_power_hooks.cpp
 * @brief PowerManager 强符号外部钩子覆盖测试 /
 *        PowerManager strong external hook override tests.
 *
 * 在独立可执行文件中定义 `libxr_jump_to_bootloader` 与 `libxr_jump_to_app`，
 * 验证 ELF 强符号优先级、返回后单次 Reset() 兜底及拒绝语义。
 * Defines strong `libxr_jump_to_bootloader` and `libxr_jump_to_app` symbols in an
 * isolated executable to verify ELF override priority, single Reset() fallback on return,
 * and non-resetting rejection.
 */

#include <cstdint>
#include <string_view>

#include "gpio.hpp"
#include "libxr.hpp"
#include "power.hpp"
#include "test_assert.hpp"

namespace
{

int g_ext_bootloader_calls = 0;
int g_ext_app_calls = 0;
std::uintptr_t g_last_app_addr = 0U;
int g_ext_app_return = 0;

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

class HookedPower : public LibXR::PowerManager
{
 public:
  HookedPower(bool platform_bootloader, bool platform_app, std::uintptr_t app_addr = 0U)
      : PowerManager(app_addr),
        platform_bootloader_(platform_bootloader),
        platform_app_(platform_app)
  {
  }

  void Reset() override { resets++; }
  void Shutdown() override { shutdowns++; }

 protected:
  void EnterBootloader() override { platform_bootloaders++; }
  bool HasPlatformBootloader() const override { return platform_bootloader_; }

  LibXR::ErrorCode EnterApp(std::uintptr_t addr) override
  {
    UNUSED(addr);
    platform_apps++;
    return LibXR::ErrorCode::OK;
  }

  bool HasPlatformJumpToApp() const override { return platform_app_; }

 public:
  int resets = 0;
  int shutdowns = 0;
  int platform_bootloaders = 0;
  int platform_apps = 0;

 private:
  bool platform_bootloader_ = false;
  bool platform_app_ = false;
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

extern "C" void libxr_jump_to_bootloader(void) { g_ext_bootloader_calls++; }

extern "C" int libxr_jump_to_app(std::uintptr_t addr)
{
  g_ext_app_calls++;
  g_last_app_addr = addr;
  return g_ext_app_return;
}

int main()
{
  LibXR::PlatformInit();

  // 1. 无平台实现的子类：凭借强符号钩子开启 HasBootloader / HasApp。
  {
    HookedPower power_no_addr(false, false, 0U);
    TEST_ASSERT(power_no_addr.HasBootloader());
    TEST_ASSERT(!power_no_addr.HasApp());

    HookedPower power(false, false, 0x80020004U);
    TEST_ASSERT(power.HasBootloader());
    TEST_ASSERT(power.HasApp());

    LibXR::RamFS ramfs("hooks_plain");
    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);

    TEST_ASSERT(Run(*command, "bootloader") == 0);
    TEST_ASSERT(g_ext_bootloader_calls == 1);
    TEST_ASSERT(power.resets == 1);
    TEST_ASSERT(power.platform_bootloaders == 0);

    g_ext_app_return = 0;
    TEST_ASSERT(Run(*command, "app") == 0);
    TEST_ASSERT(g_ext_app_calls == 1 && g_last_app_addr == 0x80020004U);
    TEST_ASSERT(power.platform_apps == 0);
    TEST_ASSERT(power.resets == 1);

    // 钩子返回非 0：拒绝跳转且不触发 Reset()。
    g_ext_app_return = -1;
    {
      ScopedStdioCapture capture;
      TEST_ASSERT(Run(*command, "app") == -1);
      TEST_ASSERT(capture.ReadAll() == "power app failed\r\n");
    }
    TEST_ASSERT(g_ext_app_calls == 2 && power.resets == 1);
    TEST_ASSERT(power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(g_ext_app_calls == 2);
  }

  // 2. 存在平台内置实现时：外部强钩子优先，返回后只调 Reset()，绝不回落
  // EnterBootloader()。
  {
    HookedPower power(true, true, 0x08040000U);
    FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(g_ext_bootloader_calls == 2);
    TEST_ASSERT(power.resets == 1);
    TEST_ASSERT(power.platform_bootloaders == 0);

    g_ext_app_return = 0;
    TEST_ASSERT(power.JumpToApp(0x08040000U) == LibXR::ErrorCode::OK);
    TEST_ASSERT(g_ext_app_calls == 3 && g_last_app_addr == 0x08040000U);
    TEST_ASSERT(power.platform_apps == 0);
  }

  return 0;
}
