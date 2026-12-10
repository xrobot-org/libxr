#include "power.hpp"

#include <cstring>

#include "stdio.hpp"

// Keep HasExternal* and JumpTo* out-of-line so `!= nullptr` checks see weak symbols.
#if defined(__ELF__) && (defined(__GNUC__) || defined(__clang__))
extern "C" __attribute__((weak)) void libxr_jump_to_bootloader(void);
extern "C" __attribute__((weak)) int libxr_jump_to_app(std::uintptr_t addr);
#endif

using namespace LibXR;

namespace
{

void PrintUsage(bool has_bootloader, bool has_app)
{
  STDIO::Print<"usage: power reset|shutdown">();
  if (has_bootloader)
  {
    STDIO::Print<"|bootloader">();
  }
  if (has_app)
  {
    STDIO::Print<"|app">();
  }
  STDIO::Print<"\r\n">();
}

int PowerCommand(PowerManager* power, int argc, char** argv)
{
  const bool has_bootloader = power->HasBootloader();
  const bool has_app = power->HasApp();

  if (argc == 2)
  {
    if (std::strcmp(argv[1], "reset") == 0)
    {
      power->Reset();
      return 0;
    }
    if (std::strcmp(argv[1], "shutdown") == 0)
    {
      power->Shutdown();
      return 0;
    }
    if (has_bootloader && std::strcmp(argv[1], "bootloader") == 0)
    {
      power->JumpToBootloader();
      return 0;
    }
    if (has_app && std::strcmp(argv[1], "app") == 0)
    {
      if (power->JumpToApp(power->GetAppAddress()) == ErrorCode::OK)
      {
        return 0;
      }
      STDIO::Print<"power app failed\r\n">();
      return -1;
    }
  }
  PrintUsage(has_bootloader, has_app);
  return -1;
}

}  // namespace

bool PowerManager::HasExternalBootloader()
{
#if defined(__ELF__) && (defined(__GNUC__) || defined(__clang__))
  return libxr_jump_to_bootloader != nullptr;
#else
  return false;
#endif
}

bool PowerManager::HasExternalApp()
{
#if defined(__ELF__) && (defined(__GNUC__) || defined(__clang__))
  return libxr_jump_to_app != nullptr;
#else
  return false;
#endif
}

bool PowerManager::HasBootloader() const
{
  return HasExternalBootloader() || HasPlatformBootloader();
}

bool PowerManager::HasApp() const
{
  return app_addr_ != 0U && (HasExternalApp() || HasPlatformJumpToApp());
}

void PowerManager::JumpToBootloader()
{
#if defined(__ELF__) && (defined(__GNUC__) || defined(__clang__))
  if (libxr_jump_to_bootloader != nullptr)
  {
    libxr_jump_to_bootloader();
    // 外部钩子返回视为未完成跳转，兜底执行一次复位，不再串联进入平台内置入口。
    // If the external hook returns without transferring control, fall back to Reset()
    // once rather than chaining into the platform bootloader entry.
    Reset();
    return;
  }
#endif
  if (HasPlatformBootloader())
  {
    EnterBootloader();
    return;
  }
  Reset();
}

ErrorCode PowerManager::JumpToApp(std::uintptr_t addr)
{
  if (addr == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
#if defined(__ELF__) && (defined(__GNUC__) || defined(__clang__))
  if (libxr_jump_to_app != nullptr)
  {
    return (libxr_jump_to_app(addr) == 0) ? ErrorCode::OK : ErrorCode::FAILED;
  }
#endif
  if (HasPlatformJumpToApp())
  {
    return EnterApp(addr);
  }
  return ErrorCode::NOT_SUPPORT;
}

void PowerManager::RegisterCommand(RamFS& ramfs)
{
  auto* command = new RamFS::File(RamFS::CreateCommand("power", PowerCommand, this));
  ramfs.Add(*command);
}

void PowerManager::CheckBootloaderPin(GPIO& pin, bool level)
{
  if (!HasBootloader())
  {
    return;
  }
  if (pin.Read() == level)
  {
    JumpToBootloader();
  }
}
