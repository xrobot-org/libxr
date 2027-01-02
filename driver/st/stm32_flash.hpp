#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>

#include "flash.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "main.h"

#ifdef HAL_FLASH_MODULE_ENABLED

namespace LibXR
{

#if defined(FLASH_BANK_2) && defined(FLASH_BANK_1)
// NOLINTNEXTLINE
inline uint32_t STM32FlashBankOf(uint32_t addr)
{
#if !defined(FLASH_BANK2_BASE)
// NOLINTNEXTLINE
#if defined(FLASH_BANK_SIZE)
  const auto FLASH_BANK2_BASE = FLASH_BANK_SIZE + FLASH_BASE;
#else
  const auto FLASH_BANK2_BASE = 0x100000 + FLASH_BASE;
#endif
#endif
  return (addr >= FLASH_BANK2_BASE) ? FLASH_BANK_2 : FLASH_BANK_1;
}
#elif defined(FLASH_BANK_1)
/// 返回单 Bank STM32 的 Flash Bank 编号 / Return the flash bank identifier for
/// single-bank STM32.
// NOLINTNEXTLINE
inline uint32_t STM32FlashBankOf(uint32_t) { return FLASH_BANK_1; }
#else
/// 返回默认 Flash Bank 编号（无 `FLASH_BANK_1` 定义时的回退） / Return default flash bank
/// ID when `FLASH_BANK_1` is undefined.
// NOLINTNEXTLINE
inline uint32_t STM32FlashBankOf(uint32_t) { return 1; }
#endif

/**
 * @brief 由 HAL 的 `FLASH_TYPEPROGRAM_*` 宏确定的最小写入单位（字节） / Minimum write
 *        unit in bytes, determined from the HAL `FLASH_TYPEPROGRAM_*` macros
 */
// NOLINTNEXTLINE
constexpr size_t STM32FlashMinWriteSize()
{
#if defined(FLASH_TYPEPROGRAM_BYTE) && defined(FLASH_TYPEPROGRAM_QUADWORD)
  // H7R/S：小于四字的编程类型是对整个 128 位 Flash 字的强制写入，而一个 Flash 字连同
  // ECC 只能写一次，所以按四字编程。
  // H7R/S: the program types smaller than a quad-word are forced writes of the whole
  // 128-bit flash word, and a flash word with its ECC can be written only once, so the
  // driver programs quad-words.
  return 16;
#elif defined(FLASH_TYPEPROGRAM_BYTE)
  return 1;
#elif defined(FLASH_TYPEPROGRAM_HALFWORD)
  return 2;
#elif defined(FLASH_TYPEPROGRAM_WORD)
  return 4;
#elif defined(FLASH_TYPEPROGRAM_DOUBLEWORD)
  return 8;
#elif defined(FLASH_TYPEPROGRAM_FLASHWORD)
  return FLASH_NB_32BITWORD_IN_FLASHWORD * 4;
#elif defined(FLASH_TYPEPROGRAM_QUADWORD)
  return 16;
#else
#error "No supported FLASH_TYPEPROGRAM_xxx defined"
#endif
}

#ifndef __DOXYGEN__

template <typename, typename = void>
struct HasFlashPage : std::false_type
{
};

template <typename, typename = void>
struct HasFlashBank : std::false_type
{
};

template <typename T>
struct HasFlashPage<T, std::void_t<decltype(std::declval<T>().Page)>> : std::true_type
{
};

template <typename T>
struct HasFlashBank<T, std::void_t<decltype(std::declval<T>().Banks)>> : std::true_type
{
};

template <typename T>
// NOLINTNEXTLINE
typename std::enable_if<!HasFlashPage<T>::value>::type SetNbPages(T& init, uint32_t addr,
                                                                  uint32_t page)
{
  UNUSED(page);
  init.PageAddress = addr;
}

template <typename T>
// NOLINTNEXTLINE
typename std::enable_if<HasFlashPage<T>::value>::type SetNbPages(T& init, uint32_t addr,
                                                                 uint32_t page)
{
  UNUSED(addr);
  init.Page = page;
}

template <typename T>
// NOLINTNEXTLINE
typename std::enable_if<!HasFlashBank<T>::value>::type SetBanks(T&, uint32_t)
{
}

template <typename T>
// NOLINTNEXTLINE
typename std::enable_if<HasFlashBank<T>::value>::type SetBanks(T& init, uint32_t addr)
{
  init.Banks = STM32FlashBankOf(addr);
}

#endif

// H7：读到双位 ECC 错误的 Flash 字时产生总线错误，并置位 FLASH_SR 的 DBECCERR。
// H7R/S 相同，标志是 FLASH_ISR 的 DBECCERRF，由 FLASH_ICR 清除。
// H7: reading a flash word with a double ECC error raises a bus error and sets DBECCERR
// in FLASH_SR. H7R/S does the same; its flag is DBECCERRF in FLASH_ISR, cleared through
// FLASH_ICR.
#if defined(SCB_CCR_BFHFNMIGN_Msk) &&                                  \
    ((defined(FLASH_SR_DBECCERR) && defined(FLASH_CCR_CLR_DBECCERR) && \
      defined(FLASH_CCR_CLR_SNECCERR)) ||                              \
     (defined(FLASH_ISR_DBECCERRF) && defined(FLASH_ICR_DBECCERRF) &&  \
      defined(FLASH_ICR_SNECCERRF)))
#define LIBXR_STM32_FLASH_ECC_BUS_ERROR 1
#endif

/**
 * @brief STM32 闪存驱动实现 / STM32 flash driver implementation
 * @pre 擦写与缓存控制由调用方串行化；等待期间 HAL tick 必须能推进。/
 *      Caller serializes erase/program and cache control; HAL tick must advance.
 * @note 擦写期间临时关闭并随后恢复相关缓存与 Flash 锁。扇区表须从 Flash 起始地址
 *       按地址顺序覆盖整片 Flash；不支持 bank 交换（SWAP_BANK/BFB2）。/
 *       Temporarily disables/restores caches around erase/program. Sector table must
 *       start at Flash base in address order; bank swap is unsupported.
 * @note H7 与 H7R/S 上硬件上报双位 ECC 错误时，`Read` 按字屏蔽中断并忽略总线错误，
 *       出错字填 0 并返回 `OK`；`Write` 前比较若读错则返回 `CHECK_ERR`；解锁后擦写前
 *       先清除残留粘滞错误标志（据 ST AN4894，擦写中断不保证必然触发 ECC，仅读出无错
 *       不能证明事务原子性）。/
 *       On H7/H7R/S, when hardware reports double-bit ECC errors, `Read` reads per
 *       flash word with IRQs masked and bus faults ignored, zero-filling failing words
 *       and returning `OK`; `Write` returns `CHECK_ERR` on unreadable targets; sticky
 *       error flags are cleared before HAL erase/program (per ST AN4894, interrupted
 *       erase/write is not guaranteed to trigger ECC, so a clean read alone does not
 *       prove transaction atomicity).
 * @note G0/G4/L4/L5/WB/WL/U0/U3/U5/WBA/H5 读到硬件上报的双位 ECC 错误单元会触发 NMI，
 *       须在 `NMI_Handler` 中调用 `libxr_stm32_flash_ecc_nmi()`（stm32_flash_nmi.h）。/
 *       On NMI-based ECC families, hardware-reported double-bit ECC errors raise NMI;
 *       call `libxr_stm32_flash_ecc_nmi()` from `NMI_Handler`.
 */
class STM32Flash : public Flash
{
 public:
  /**
   * @brief 最小写入单位（字节），由 HAL 的 `FLASH_TYPEPROGRAM_*` 宏确定；可直接作为
   *        `DatabaseRaw` 的模板参数 / Minimum write unit in bytes, determined from the
   *        HAL `FLASH_TYPEPROGRAM_*` macros; usable directly as the `DatabaseRaw`
   *        template argument
   */
  static constexpr size_t MIN_WRITE_SIZE = STM32FlashMinWriteSize();

  /**
   * @brief 构造闪存对象 / Construct flash object
   * @param regions 扇区表 / Sector table
   * @param region_count 扇区表的段数 / Number of runs in the sector table
   * @param start_address 存储区的起始地址，须正好是某个扇区的起点；存储区一直到 Flash
   *        末尾 / Start address of the storage area; must be exactly the start of a
   *        sector; the area extends to the end of the Flash
   */
  STM32Flash(const FlashRegion* regions, size_t region_count, uint32_t start_address);

  /**
   * @brief 用末尾两个扇区构造，供 DatabaseRaw 的主块和备份块使用 / Construct with the
   *        last two sectors, for the main and backup blocks of DatabaseRaw
   * @param regions 扇区表 / Sector table
   * @param region_count 扇区表的段数 / Number of runs in the sector table
   */
  STM32Flash(const FlashRegion* regions, size_t region_count);

  ErrorCode Erase(size_t offset, size_t size) override;

  ErrorCode Write(size_t offset, ConstRawData data) override;

#if defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
  ErrorCode Read(size_t offset, RawData data) override;
#endif

 private:
  const FlashRegion* regions_;
  uint32_t base_address_;
  uint32_t program_type_;
  size_t region_count_;

  static constexpr uint32_t DetermineProgramType()
  {
#if defined(FLASH_TYPEPROGRAM_BYTE) && defined(FLASH_TYPEPROGRAM_QUADWORD)
    return FLASH_TYPEPROGRAM_QUADWORD;
#elif defined(FLASH_TYPEPROGRAM_BYTE)
    return FLASH_TYPEPROGRAM_BYTE;
#elif defined(FLASH_TYPEPROGRAM_HALFWORD)
    return FLASH_TYPEPROGRAM_HALFWORD;
#elif defined(FLASH_TYPEPROGRAM_WORD)
    return FLASH_TYPEPROGRAM_WORD;
#elif defined(FLASH_TYPEPROGRAM_DOUBLEWORD)
    return FLASH_TYPEPROGRAM_DOUBLEWORD;
#elif defined(FLASH_TYPEPROGRAM_FLASHWORD)
    return FLASH_TYPEPROGRAM_FLASHWORD;
#elif defined(FLASH_TYPEPROGRAM_QUADWORD)
    return FLASH_TYPEPROGRAM_QUADWORD;
#else
#error "No supported FLASH_TYPEPROGRAM_xxx defined"
#endif
  }

  bool IsInRange(uint32_t addr, size_t size) const;
};

}  // namespace LibXR

#endif
