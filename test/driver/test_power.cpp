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
  {
    LibXR::RamFS ramfs("test_default");
    DefaultBasePower power;
    TEST_ASSERT(!power.HasBootloader() && !power.HasApp() && power.GetAppAddress() == 0U);
    power.JumpToBootloader();
    TEST_ASSERT(power.resets == 1 && power.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR &&
                power.JumpToApp(0x80020000U) == LibXR::ErrorCode::NOT_SUPPORT &&
                power.resets == 1);
    power.RegisterCommand(ramfs);
    auto* cmd = ramfs.FindFile("power");
    TEST_ASSERT(cmd != nullptr && cmd->IsExecutable() &&
                power_test::Run(*cmd, "reset") == 0 && power.resets == 2 &&
                power_test::Run(*cmd, "shutdown") == 0 && power.shutdowns == 1);
    for (const char* bad : {static_cast<const char*>(nullptr), "bootloader", "app"})
    {
      power_test::ExpectCmd(*cmd, bad, -1, "usage: power reset|shutdown\r\n");
    }
    power_test::FixedGPIO high(true);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.resets == 2 && power.shutdowns == 1);
  }
  {
    LibXR::RamFS ramfs("test_boot");
    power_test::MockPower power(true, false, 0x80020000U);
    power.RegisterCommand(ramfs);
    auto* cmd = ramfs.FindFile("power");
    TEST_ASSERT(power.HasBootloader() && !power.HasApp() &&
                power.JumpToApp(0x80020000U) == LibXR::ErrorCode::NOT_SUPPORT &&
                cmd != nullptr && power_test::Run(*cmd, "bootloader") == 0 &&
                power.bootloaders == 1);
    power_test::ExpectCmd(*cmd, "app", -1, "usage: power reset|shutdown|bootloader\r\n");
    power_test::FixedGPIO low(false), high(true);
    power.CheckBootloaderPin(high, false);
    TEST_ASSERT(power.apps == 0 && power.bootloaders == 1);
    power.CheckBootloaderPin(low, false);
    power.CheckBootloaderPin(high, true);
    TEST_ASSERT(power.bootloaders == 3);
  }
  {
    LibXR::RamFS ramfs("test_app");
    power_test::MockPower power(false, true, 0x08020000U);
    power.RegisterCommand(ramfs);
    auto* cmd = ramfs.FindFile("power");
    TEST_ASSERT(!power.HasBootloader() && power.HasApp() && cmd != nullptr);
    power_test::ExpectCmd(*cmd, "bootloader", -1, "usage: power reset|shutdown|app\r\n");
    TEST_ASSERT(power_test::Run(*cmd, "app") == 0 && power.apps == 1 &&
                power.last_app_addr == 0x08020000U);
    power.app_result = LibXR::ErrorCode::FAILED;
    power_test::ExpectCmd(*cmd, "app", -1, "power app failed\r\n");
    power.JumpToBootloader();
    TEST_ASSERT(power.apps == 2 && power.bootloaders == 0 && power.resets == 1 &&
                !power_test::MockPower(false, true, 0U).HasApp());
  }
  {
    LibXR::RamFS ramfs("test_both");
    power_test::MockPower power(true, true, 0x80020004U);
    power.RegisterCommand(ramfs);
    auto* cmd = ramfs.FindFile("power");
    TEST_ASSERT(power.HasBootloader() && power.HasApp() && cmd != nullptr);
    power_test::ExpectCmd(*cmd, "invalid", -1,
                          "usage: power reset|shutdown|bootloader|app\r\n");
    TEST_ASSERT(power_test::Run(*cmd, "bootloader") == 0 && power.bootloaders == 1 &&
                power_test::Run(*cmd, "app") == 0 && power.apps == 1 &&
                power.last_app_addr == 0x80020004U);
  }
  {
    LibXR::LinuxPowerManager linux_default, linux_with_app(0x1000U);
    TEST_ASSERT(!linux_default.HasBootloader() && !linux_default.HasApp() &&
                linux_default.GetAppAddress() == 0U && !linux_with_app.HasBootloader() &&
                !linux_with_app.HasApp() && linux_with_app.GetAppAddress() == 0x1000U &&
                linux_with_app.JumpToApp(0U) == LibXR::ErrorCode::ARG_ERR &&
                linux_with_app.JumpToApp(0x1000U) == LibXR::ErrorCode::NOT_SUPPORT);
  }
}
