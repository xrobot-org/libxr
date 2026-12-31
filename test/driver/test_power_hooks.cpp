#include <cstdint>

#include "power.hpp"
#include "power_test_helpers.hpp"
#include "test_assert.hpp"

namespace
{

int ext_bootloader_calls = 0;
int ext_app_calls = 0;
std::uintptr_t last_app_addr = 0U;
int ext_app_return = 0;

}  // namespace

extern "C" void libxr_jump_to_bootloader(void) { ext_bootloader_calls++; }

extern "C" int libxr_jump_to_app(std::uintptr_t addr)
{
  ext_app_calls++;
  last_app_addr = addr;
  return ext_app_return;
}

int main()
{
  {
    power_test::MockPower power_no_addr(false, false, 0U),
        power(false, false, 0x80020004U);
    LibXR::RamFS ramfs("hooks_plain");
    power.RegisterCommand(ramfs);
    auto* cmd = ramfs.FindFile("power");
    TEST_ASSERT(power_no_addr.HasBootloader() && !power_no_addr.HasApp() &&
                power.HasBootloader() && power.HasApp() && cmd != nullptr &&
                power_test::Run(*cmd, "bootloader") == 0 && ext_bootloader_calls == 1 &&
                power.resets == 1 && power.bootloaders == 0);

    ext_app_return = 0;
    TEST_ASSERT(power_test::Run(*cmd, "app") == 0 && ext_app_calls == 1 &&
                last_app_addr == 0x80020004U && power.apps == 0 && power.resets == 1);
    ext_app_return = -1;
    power_test::ExpectCmd(*cmd, "app", -1, "power app failed\r\n");
    TEST_ASSERT(ext_app_calls == 2 && power.resets == 1 &&
                power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR && ext_app_calls == 2);
  }
  {
    power_test::MockPower power(true, true, 0x08040000U);
    power_test::FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    ext_app_return = 0;
    TEST_ASSERT(ext_bootloader_calls == 2 && power.resets == 1 &&
                power.bootloaders == 0 &&
                power.JumpToApp(0x08040000U) == LibXR::ErrorCode::OK &&
                ext_app_calls == 3 && last_app_addr == 0x08040000U && power.apps == 0);
  }
  return 0;
}
