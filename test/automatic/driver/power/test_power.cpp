#include "linux_power.hpp"
#include "power.hpp"
#include "power_test_helpers.hpp"
#include "test_assert.hpp"

namespace
{

class DefaultBasePower : public LibXR::PowerManager
{
 public:
  using LibXR::PowerManager::PowerManager;
  void Reset() override { resets++; }
  void Shutdown() override { shutdowns++; }

  int resets = 0;
  int shutdowns = 0;
};

}  // namespace

void test_power()
{
  // 1. Default base: no bootloader, no app.
  {
    LibXR::RamFS ramfs("test_default");
    DefaultBasePower power;
    TEST_ASSERT(!power.HasBootloader() && !power.HasApp());
    TEST_ASSERT(power.GetAppAddress() == 0U);

    power.JumpToBootloader();
    TEST_ASSERT(power.resets == 1);
    TEST_ASSERT(power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR);
    TEST_ASSERT(power.JumpToApp(0x80020000U) == LibXR::ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(power.resets == 1);

    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr && command->IsExecutable());
    TEST_ASSERT(power_test::Run(*command, "reset") == 0 && power.resets == 2);
    TEST_ASSERT(power_test::Run(*command, "shutdown") == 0 && power.shutdowns == 1);

    power_test::ExpectCmd(*command, nullptr, -1, "usage: power reset|shutdown\r\n");
    power_test::ExpectCmd(*command, "bootloader", -1, "usage: power reset|shutdown\r\n");
    power_test::ExpectCmd(*command, "app", -1, "usage: power reset|shutdown\r\n");
    TEST_ASSERT(power.resets == 2 && power.shutdowns == 1);

    power_test::FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.resets == 2);
  }

  // 2. Platform bootloader only.
  {
    LibXR::RamFS ramfs("test_boot");
    power_test::MockPower power(true, false, 0x80020000U);
    TEST_ASSERT(power.HasBootloader() && !power.HasApp());
    TEST_ASSERT(power.JumpToApp(0x80020000U) == LibXR::ErrorCode::NOT_SUPPORT);
    TEST_ASSERT(power.apps == 0);
    power.RegisterCommand(ramfs);

    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);
    TEST_ASSERT(power_test::Run(*command, "bootloader") == 0 && power.bootloaders == 1);
    power_test::ExpectCmd(*command, "app", -1,
                          "usage: power reset|shutdown|bootloader\r\n");
    TEST_ASSERT(power.apps == 0);

    power_test::FixedGPIO low(false);
    power_test::FixedGPIO high(true);
    power.CheckBootloaderPin(high, false);
    TEST_ASSERT(power.bootloaders == 1);
    power.CheckBootloaderPin(low, false);
    TEST_ASSERT(power.bootloaders == 2);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.bootloaders == 3);
  }

  // 3. Platform JumpToApp only.
  {
    LibXR::RamFS ramfs("test_app");
    power_test::MockPower power(false, true, 0x08020000U);
    TEST_ASSERT(!power.HasBootloader() && power.HasApp());
    power.RegisterCommand(ramfs);

    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);
    power_test::ExpectCmd(*command, "bootloader", -1,
                          "usage: power reset|shutdown|app\r\n");

    TEST_ASSERT(power_test::Run(*command, "app") == 0);
    TEST_ASSERT(power.apps == 1 && power.last_app_addr == 0x08020000U);

    power.app_result = LibXR::ErrorCode::FAILED;
    power_test::ExpectCmd(*command, "app", -1, "power app failed\r\n");
    TEST_ASSERT(power.apps == 2 && power.resets == 0);

    power.JumpToBootloader();
    TEST_ASSERT(power.bootloaders == 0 && power.resets == 1);

    power_test::MockPower unset_addr(false, true, 0U);
    TEST_ASSERT(!unset_addr.HasApp());
  }

  // 4. Both capabilities enabled.
  {
    LibXR::RamFS ramfs("test_both");
    power_test::MockPower power(true, true, 0x80020004U);
    TEST_ASSERT(power.HasBootloader() && power.HasApp());
    power.RegisterCommand(ramfs);
    auto* command = ramfs.FindFile("power");
    TEST_ASSERT(command != nullptr);

    power_test::ExpectCmd(*command, "invalid", -1,
                          "usage: power reset|shutdown|bootloader|app\r\n");
    TEST_ASSERT(power_test::Run(*command, "bootloader") == 0 && power.bootloaders == 1);
    TEST_ASSERT(power_test::Run(*command, "app") == 0 && power.apps == 1 &&
                power.last_app_addr == 0x80020004U);
  }

  // 5. LinuxPowerManager dual constructors and rejection.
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
