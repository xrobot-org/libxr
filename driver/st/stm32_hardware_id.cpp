// NOLINTBEGIN(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#include "stm32_hardware_id.hpp"

#include "main.h"

namespace LibXR
{

STM32HardwareID::STM32HardwareID() noexcept
{
#if defined(UID_BASE)
  constexpr uintptr_t UID_ADDR = static_cast<uintptr_t>(UID_BASE);
#if defined(CORE_CM4)
  // STM32H745/747/755/757 双核工程中 CM4 核直读 D1 domain 0x1FF1E800 可能触发跨桥
  // BusFault。 Avoid cross-domain BusFault on dual-core STM32H7 CM4 cores targeting
  // 0x1FF1E800.
  if constexpr (UID_ADDR == 0x1FF1E800UL)
  {
    return;
  }
#endif

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U) && defined(SCB_CCR_DC_Msk) && \
    defined(MPU_CTRL_ENABLE_Msk)
  // STM32H7R/S 共享 0x08FFF800 且为 Cortex-M7 D-Cache；未启用 MPU Non-cacheable
  // 区域时开启 D-Cache 直读可能触发 32 B cache linefill 双位 ECC BusFault。
  // On STM32H7R/S (0x08FFF800 with Cortex-M7 D-Cache), abort safely if D-Cache is
  // enabled without MPU enabled (cannot disable D-Cache at runtime due to DMA coherency).
  if constexpr (UID_ADDR == 0x08FFF800UL)
  {
    if (((SCB->CCR & SCB_CCR_DC_Msk) != 0U) && ((MPU->CTRL & MPU_CTRL_ENABLE_Msk) == 0U))
    {
      return;
    }
  }
#endif

  uint32_t words[3]{};

#if defined(ICACHE) && defined(ICACHE_CR_EN)
  uint32_t primask = 0U;
  bool icache_was_en = false;
  if constexpr (UID_ADDR == 0x08FFF800UL)
  {
    primask = __get_PRIMASK();
    __disable_irq();

    uint32_t busy_spin = 0U;
    while ((busy_spin < 10000U) && ((ICACHE->SR & ICACHE_SR_BUSYF) != 0U))
    {
      ++busy_spin;
    }
    if ((ICACHE->SR & ICACHE_SR_BUSYF) != 0U)
    {
      __set_PRIMASK(primask);
      return;
    }

    icache_was_en = ((ICACHE->CR & ICACHE_CR_EN) != 0U);
    if (icache_was_en)
    {
#if defined(ICACHE_FCR_CBSYENDF)
      ICACHE->FCR = ICACHE_FCR_CBSYENDF;
#endif
      ICACHE->CR &= ~ICACHE_CR_EN;
      uint32_t dis_spin = 0U;
      while ((dis_spin < 1024U) && ((ICACHE->CR & ICACHE_CR_EN) != 0U))
      {
        ++dis_spin;
      }
      // 若 TrustZone GTZC 锁定了 ICACHE（Non-Secure
      // 写被忽略），绝对不能继续读取，否则必然 BusFault。 Abort safely if ICACHE remains
      // enabled (e.g. TrustZone GTZC Secure lock).
      if ((ICACHE->CR & ICACHE_CR_EN) != 0U)
      {
        __set_PRIMASK(primask);
        return;
      }
      __DSB();
      __ISB();
    }
  }
#endif

  const auto* base = reinterpret_cast<volatile const uint32_t*>(UID_ADDR);
  words[0] = base[0];
  words[1] = base[1];
#if defined(STM32L0) || defined(STM32L1) || defined(__STM32L0xx_H) || \
    defined(__STM32L1xx_H)
  words[2] = base[5];  // L0/L1 第 3 个字位于偏移 +0x14U / L0/L1 word 2 is at +0x14U
#else
  words[2] = base[2];
#endif

#if defined(ICACHE) && defined(ICACHE_CR_EN)
  if constexpr (UID_ADDR == 0x08FFF800UL)
  {
    if (icache_was_en)
    {
      __DSB();
      ICACHE->CR |= ICACHE_CR_EN;
      __DSB();
      __ISB();
    }
    __set_PRIMASK(primask);
  }
#endif

  if (words[0] != 0U || words[1] != 0U || words[2] != 0U)
  {
    Assign(words, sizeof(words));
  }
#elif defined(UID64_BASE)
  uint32_t words[2]{};
  const auto* base =
      reinterpret_cast<volatile const uint32_t*>(static_cast<uintptr_t>(UID64_BASE));
  words[0] = base[0];
  words[1] = base[1];
  if (words[0] != 0U || words[1] != 0U)
  {
    Assign(words, sizeof(words));
  }
#endif
}

}  // namespace LibXR
// NOLINTEND(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
