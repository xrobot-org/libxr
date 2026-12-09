#include <cstdint>

#include "power.hpp"
#include "power_test_helpers.hpp"
#include "test_assert.hpp"

namespace
{

int g_ext_bootloader_calls = 0;
int g_ext_app_calls = 0;
std::uintptr_t g_last_app_addr = 0U;
int g_ext_app_return = 0;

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
  // 1. Subclass without platform support: external hooks enable both capabilities.
  {
    power_test::MockPower power_no_addr(false, false, 0U);
    TEST_ASSERT(power_no_addr.HasBootloader() && !power_no_addr.HasApp());

    power_test::MockPower power(false, false, 0x80020004U);
    TEST_ASSERT(power.HasBootloader() && power.HasApp());

    LibXR::RamFS ramfs("hooks_plain");
    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);

    TEST_ASSERT(power_test::Run(*command, "bootloader") == 0);
    TEST_ASSERT(g_ext_bootloader_calls == 1 && power.resets == 1 &&
                power.bootloaders == 0);

    g_ext_app_return = 0;
    TEST_ASSERT(power_test::Run(*command, "app") == 0);
    TEST_ASSERT(g_ext_app_calls == 1 && g_last_app_addr == 0x80020004U);
    TEST_ASSERT(power.apps == 0 && power.resets == 1);

    g_ext_app_return = -1;
    power_test::ExpectCmd(*command, "app", -1, "power app failed\r\n");
    TEST_ASSERT(g_ext_app_calls == 2 && power.resets == 1);
    TEST_ASSERT(power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(g_ext_app_calls == 2);
  }

  // 2. Subclass with platform support: external hooks take precedence over platform
  // methods.
  {
    power_test::MockPower power(true, true, 0x08040000U);
    power_test::FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(g_ext_bootloader_calls == 2 && power.resets == 1 &&
                power.bootloaders == 0);

    g_ext_app_return = 0;
    TEST_ASSERT(power.JumpToApp(0x08040000U) == LibXR::ErrorCode::OK);
    TEST_ASSERT(g_ext_app_calls == 3 && g_last_app_addr == 0x08040000U &&
                power.apps == 0);
  }

  return 0;
}
