#include "mspm0_power.hpp"

// SysConfig 链接脚本提供的 SRAM_BANK0 栈顶地址 / SRAM_BANK0 top from linker script.
extern "C" uint32_t __StackTop;

using namespace LibXR;

// 退出 SHUTDOWN 唤醒后须先重新配置引脚再构造 MSPM0PowerManager（构造函数会写
// SHDNIOREL 释放 IO 锁存，SLAU846B 2.4.7）；
// 用 SYSSTATUS.SHDNIOLOCK 而非读即清的 RSTCAUSE 判断。
MSPM0PowerManager::MSPM0PowerManager() : MSPM0PowerManager(0U) {}

MSPM0PowerManager::MSPM0PowerManager(std::uintptr_t app_addr) : PowerManager(app_addr)
{
  if (DL_SYSCTL_getStatus() & DL_SYSCTL_STATUS_SHUTDOWN_IO_LOCK_TRUE)
  {
    DL_SYSCTL_releaseShutdownIO();
  }
}

// 使用 RESET_BOOT 重启整机并给 SRAM 重新上电 / RESET_BOOT power-cycles SRAM.
void MSPM0PowerManager::Reset() { DL_SYSCTL_resetDevice(DL_SYSCTL_RESET_BOOT); }

// 勘误 SYSCTL_ERR_05 (SLAZ758E)：Gx51x 上 LFCLK_IN 配为上拉输入会导致退出后卡住。
void MSPM0PowerManager::Shutdown()
{
  DL_SYSCTL_setPowerPolicySHUTDOWN();
  while (true)
  {
    __WFI();
  }
}

// 规避 BSL_ERR_01 与 FLASH_ERR_01 (SLAZ758E)：复位进 BSL 前用寄存器清零
// SRAM_BANK0 (0x20200000..__StackTop) 及对应 ECC 区 (0x20300000)，不读 FACTORY。
void MSPM0PowerManager::EnterBootloader()
{
  __disable_irq();
  const uint32_t size = reinterpret_cast<uint32_t>(&__StackTop) - 0x20200000U;
  __asm volatile(
      ".syntax unified\n"
      "ldr     r1, =0x20300000\n"
      "adds    r2, %[size], r1\n"
      "movs    r3, #0\n"
      "1:\n"
      "str     r3, [r1]\n"
      "adds    r1, r1, #4\n"
      "cmp     r1, r2\n"
      "blo     1b\n"
      "ldr     r1, =0x20200000\n"
      "adds    r2, %[size], r1\n"
      "2:\n"
      "str     r3, [r1]\n"
      "adds    r1, r1, #4\n"
      "cmp     r1, r2\n"
      "blo     2b\n"
      "str     %[lvl_val], [%[lvl_addr]]\n"
      "str     %[cmd_val], [%[cmd_addr]]\n"
      :
      : [size] "l"(size), [lvl_addr] "l"(&SYSCTL->SOCLOCK.RESETLEVEL),
        [lvl_val] "l"(DL_SYSCTL_RESET_BOOTLOADER_ENTRY),
        [cmd_addr] "l"(&SYSCTL->SOCLOCK.RESETCMD),
        [cmd_val] "l"(SYSCTL_RESETCMD_KEY_VALUE | SYSCTL_RESETCMD_GO_TRUE)
      : "r1", "r2", "r3", "memory");
  while (true)
  {
  }
}
