#include "stm32_flash.hpp"

#include "libxr_mem.hpp"

#ifdef HAL_FLASH_MODULE_ENABLED

using namespace LibXR;

namespace
{
#if defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
// 清除 ECC 错误标志：读到单位错误（已纠正）或双位错误的 Flash 字都会置位，直到软件清除。
// HAL
// 在编程和擦除前后把仍然置位的标志当作操作失败，所以每次读完后都清掉；擦写前的残留标志
// 统一由 ClearErrorFlags() 清除，仅在未提供 HAL 清除宏时由本函数兜底。
// Clear ECC error flags: reading a flash word with a single error (corrected) or a double
// error sets a sticky flag until software clears it. The HAL treats a still-set flag
// before or after program/erase as a failed operation, so ECC flags are cleared after
// each read; pre-existing flags before erase or program are handled by ClearErrorFlags(),
// with this helper only as a fallback when HAL clear macros are unavailable.
void ClearEccFlags()
{
#if defined(FLASH_ICR_DBECCERRF)
  FLASH->ICR = FLASH_ICR_SNECCERRF | FLASH_ICR_DBECCERRF;
#else
  FLASH->CCR1 = FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR;
#if defined(DUAL_BANK)
  FLASH->CCR2 = FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR;
#endif
#endif
}

/** @brief 是否有双位 ECC 错误标志 / Whether a double ECC error flag is set */
bool HasEccDoubleError()
{
#if defined(FLASH_ISR_DBECCERRF)
  return (FLASH->ISR & FLASH_ISR_DBECCERRF) != 0U;
#elif defined(DUAL_BANK)
  return ((FLASH->SR1 | FLASH->SR2) & FLASH_SR_DBECCERR) != 0U;
#else
  return (FLASH->SR1 & FLASH_SR_DBECCERR) != 0U;
#endif
}

/**
 * @brief 读取落在同一个 Flash 字内的若干字节 / Read bytes that lie inside one flash word
 * @param dst 目标缓冲区 / Destination buffer
 * @param address Flash 地址 / Flash address
 * @param size 字节数 / Byte count
 * @return 该字读不出来（双位 ECC 错误）时返回 false，`dst` 的内容无意义
 *         Returns false when the word cannot be read (double ECC error); `dst` then
 *         holds no meaningful data
 * @note 执行优先级为 -1（FAULTMASK）且 CCR.BFHFNMIGN 置位时，读操作的总线错误不产生
 *       异常；这时读到的不是该字的内容，而是之前读操作留下的值，所以由 DBECCERR 判断。
 *       At execution priority -1 (FAULTMASK) with CCR.BFHFNMIGN set, a bus error on a
 *       load raises no exception; the load then delivers what earlier loads left behind,
 *       not the contents of the word, so DBECCERR decides.
 */
bool ReadFlashWord(uint8_t* dst, uint32_t address, size_t size)
{
  const uint32_t faultmask = __get_FAULTMASK();
  __set_FAULTMASK(1U);
  const uint32_t ccr = SCB->CCR;
  SCB->CCR = ccr | SCB_CCR_BFHFNMIGN_Msk;
  __DSB();
  __ISB();
  ClearEccFlags();
  Memory::FastCopy(dst, reinterpret_cast<const uint8_t*>(address), size);
  __DSB();
  __ISB();
  const bool failed = HasEccDoubleError();
  ClearEccFlags();
  if (failed)
  {
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    SCB->SHCSR &= ~SCB_SHCSR_BUSFAULTPENDED_Msk;
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    // 不让出错的这次读取留在数据缓存里。
    // Keep the failed read out of the data cache.
    SCB_InvalidateDCache_by_Addr(
        reinterpret_cast<uint32_t*>(address & ~(STM32FlashMinWriteSize() - 1U)),
        static_cast<int32_t>(STM32FlashMinWriteSize()));
#endif
  }
  SCB->CCR = ccr;
  __DSB();
  __ISB();
  __set_FAULTMASK(faultmask);
  return !failed;
}
#endif

// 清除擦写前残留的粘滞错误标志 / Clear sticky error flags left before erase or program
void ClearErrorFlags()
{
#if defined(FLASH_FLAG_ALL_ERRORS_BANK1) && defined(__HAL_FLASH_CLEAR_FLAG_BANK1)
  __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_ALL_ERRORS_BANK1);
#if defined(DUAL_BANK) && defined(FLASH_FLAG_ALL_ERRORS_BANK2) && \
    defined(__HAL_FLASH_CLEAR_FLAG_BANK2)
  __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
#endif
#elif defined(FLASH_FLAG_ALL_ERRORS) && defined(__HAL_FLASH_CLEAR_FLAG)
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
#if defined(__HAL_FLASH_CLEAR_FLAG_NS)
  // TrustZone 安全构建上，__HAL_FLASH_CLEAR_FLAG 仅清 SECCCR；若此前有非安全操作留下
  // NSSR 标志，HAL 前置检查仍会读取上一次安全域的状态位
  // On TrustZone secure builds, __HAL_FLASH_CLEAR_FLAG clears only SECCCR; clear NSSR
  // too in case the previous operation left sticky non-secure status bits
  __HAL_FLASH_CLEAR_FLAG_NS(FLASH_FLAG_ALL_ERRORS);
#endif
#elif defined(FLASH_SR_ERRORS)
  // G0/U0 等系列将标志编码为寄存器编号与位号，不可按位或传入 __HAL_FLASH_CLEAR_FLAG
  // G0/U0 encode flags with register ID plus bit position and cannot be OR'd
  WRITE_REG(FLASH->SR, FLASH_SR_ERRORS);
#elif defined(__HAL_FLASH_CLEAR_FLAG)
  // F1/F2/F3/F4 等老系列未定义 FLASH_FLAG_ALL_ERRORS，按状态寄存器位掩码合并清除
  // Older families (F1/F2/F3/F4, etc.) lack FLASH_FLAG_ALL_ERRORS; combine SR bitmasks
  uint32_t flags = 0U;
#if defined(FLASH_FLAG_OPERR)
  flags |= FLASH_FLAG_OPERR;
#endif
#if defined(FLASH_FLAG_WRPERR)
  flags |= FLASH_FLAG_WRPERR;
#endif
#if defined(FLASH_FLAG_PGAERR)
  flags |= FLASH_FLAG_PGAERR;
#endif
#if defined(FLASH_FLAG_PGPERR)
  flags |= FLASH_FLAG_PGPERR;
#endif
#if defined(FLASH_FLAG_PGSERR)
  flags |= FLASH_FLAG_PGSERR;
#endif
#if defined(FLASH_FLAG_RDERR)
  flags |= FLASH_FLAG_RDERR;
#endif
#if defined(FLASH_FLAG_PGERR)
  flags |= FLASH_FLAG_PGERR;
#endif
#if defined(FLASH_FLAG_PGERR_BANK2)
  flags |= FLASH_FLAG_PGERR_BANK2;
#endif
#if defined(FLASH_FLAG_WRPERR_BANK2)
  flags |= FLASH_FLAG_WRPERR_BANK2;
#endif
#if defined(FLASH_FLAG_SIZERR)
  flags |= FLASH_FLAG_SIZERR;
#endif
#if defined(FLASH_FLAG_FWWERR)
  flags |= FLASH_FLAG_FWWERR;
#endif
#if defined(FLASH_FLAG_NOTZEROERR)
  flags |= FLASH_FLAG_NOTZEROERR;
#endif
#if defined(FLASH_FLAG_OPTVERRUSR)
  flags |= FLASH_FLAG_OPTVERRUSR;
#endif
#if defined(FLASH_FLAG_OPTVERR) && !defined(FLASH_OBR_OPTERR)
  flags |= FLASH_FLAG_OPTVERR;
#endif
  if (flags != 0U)
  {
    __HAL_FLASH_CLEAR_FLAG(flags);
  }
#elif defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
  ClearEccFlags();
#endif
}

/** @brief Flash 擦写期间的缓存状态与写锁管理 / Cache state and write lock for Flash
 * operations. */
class FlashOperationGuard
{
 public:
  FlashOperationGuard()
  {
#if defined(ICACHE) && defined(ICACHE_CR_EN) && defined(ICACHE_SR_BUSYF)
    standalone_enabled_ = (ICACHE->CR & ICACHE_CR_EN) != 0U;
    if (standalone_enabled_)
    {
      // 关闭独立 ICACHE 会自动失效；等硬件空闲，不消费共享的完成标志。
      // Disabling standalone ICACHE invalidates it; wait for idle without consuming
      // the shared completion flag.
      CLEAR_BIT(ICACHE->CR, ICACHE_CR_EN);
      __DSB();
      __ISB();
      const uint32_t start = HAL_GetTick();
      while ((ICACHE->CR & ICACHE_CR_EN) != 0U || (ICACHE->SR & ICACHE_SR_BUSYF) != 0U)
      {
        if (static_cast<uint32_t>(HAL_GetTick() - start) > 1U)
        {
          // 抢占期间可能已完成，超时报错前重新确认。
          // Completion may occur during preemption; recheck before failing.
          REQUIRE((ICACHE->CR & ICACHE_CR_EN) == 0U &&
                  (ICACHE->SR & ICACHE_SR_BUSYF) == 0U);
        }
      }
    }
#endif
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    i_cache_enabled_ = (SCB->CCR & SCB_CCR_IC_Msk) != 0U;
    if (i_cache_enabled_) SCB_DisableICache();
#endif
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    d_cache_enabled_ = (SCB->CCR & SCB_CCR_DC_Msk) != 0U;
    if (d_cache_enabled_) SCB_DisableDCache();
#endif
    unlocked_ = (HAL_FLASH_Unlock() == HAL_OK);
  }

  ~FlashOperationGuard()
  {
    // 双 Bank 型号上 HAL_FLASH_Unlock() 可能在解锁 Bank 1 后于 Bank 2 失败返回错误；
    // 无条件加锁可确保已解锁的 Bank 仍被重新锁住。
    // On dual-bank parts HAL_FLASH_Unlock() may unlock Bank 1 before failing on Bank 2;
    // lock unconditionally so any partially unlocked bank is locked on exit.
    HAL_FLASH_Lock();
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
    if (i_cache_enabled_) SCB_EnableICache();
#endif
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (d_cache_enabled_) SCB_EnableDCache();
#endif
#if defined(ICACHE) && defined(ICACHE_CR_EN) && defined(ICACHE_SR_BUSYF)
    if (standalone_enabled_)
    {
      __DSB();
      SET_BIT(ICACHE->CR, ICACHE_CR_EN);
      __DSB();
      __ISB();
    }
#endif
  }

  FlashOperationGuard(const FlashOperationGuard&) = delete;
  FlashOperationGuard& operator=(const FlashOperationGuard&) = delete;

  bool Unlocked() const { return unlocked_; }

 private:
  bool unlocked_ = false;
#if defined(ICACHE) && defined(ICACHE_CR_EN) && defined(ICACHE_SR_BUSYF)
  bool standalone_enabled_ = false;
#endif
#if defined(__ICACHE_PRESENT) && (__ICACHE_PRESENT == 1U)
  bool i_cache_enabled_ = false;
#endif
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  bool d_cache_enabled_ = false;
#endif
};

/** @brief 扇区表的结束地址 / End address of the sector table */
uint32_t TableEnd(const FlashRegion* regions, size_t region_count)
{
  const auto& last = regions[region_count - 1];
  return last.address + last.sector_size * last.sector_count;
}

/** @brief 从 address 开始的扇区的字节数 / Size of the sector starting at address */
uint32_t SectorSizeAt(const FlashRegion* regions, size_t region_count, uint32_t address)
{
  for (size_t i = 0; i < region_count; ++i)
  {
    const auto& region = regions[i];
    if (address >= region.address &&
        address - region.address < region.sector_size * region.sector_count)
    {
      ASSERT((address - region.address) % region.sector_size == 0U);
      return region.sector_size;
    }
  }
  ASSERT(false);
  return 0U;
}

/** @brief 倒数第二个扇区的地址 / Address of the second-to-last sector */
uint32_t SecondToLastSector(const FlashRegion* regions, size_t region_count)
{
  const auto& last = regions[region_count - 1];
  if (last.sector_count >= 2U)
  {
    return last.address + last.sector_size * (last.sector_count - 2U);
  }
  ASSERT(region_count >= 2U);
  const auto& previous = regions[region_count - 2];
  return previous.address + previous.sector_size * (previous.sector_count - 1U);
}
}  // namespace

STM32Flash::STM32Flash(const FlashRegion* regions, size_t region_count,
                       uint32_t start_address)
    : Flash(SectorSizeAt(regions, region_count, start_address), MIN_WRITE_SIZE,
            {reinterpret_cast<void*>(start_address),
             TableEnd(regions, region_count) - start_address}),
      regions_(regions),
      base_address_(start_address),
      program_type_(DetermineProgramType()),
      region_count_(region_count)
{
}

STM32Flash::STM32Flash(const FlashRegion* regions, size_t region_count)
    : STM32Flash(regions, region_count, SecondToLastSector(regions, region_count))
{
}

ErrorCode STM32Flash::Erase(size_t offset, size_t size)
{
  if (size == 0)
  {
    return ErrorCode::ARG_ERR;
  }

  uint32_t start_addr = base_address_ + offset;
  uint32_t end_addr = start_addr + size;

  FlashOperationGuard operation;
  if (!operation.Unlocked())
  {
    return ErrorCode::FAILED;
  }

  // 表按地址排列；index 是跨段的扇区序号，bank_entries 记录每个 bank 中已经走过的扇区
  // 数，即下一个扇区在该 bank 内的序号。bank 2 的起点由表给出，小容量型号上它与 bank 1
  // 之间可能有空洞（如 H743xG 在 0x08100000，G474xC 在 0x08040000）。
  // The table is ordered by address; index is the sector number across runs, and
  // bank_entries counts the sectors already passed in each bank, which is the next
  // sector's number within that bank. The table gives where bank 2 starts, after a gap on
  // smaller parts (H743xG at 0x08100000, G474xC at 0x08040000).
  uint32_t bank_entries[2] = {0U, 0U};
  [[maybe_unused]] uint32_t index = 0U;
  for (size_t r = 0; r < region_count_; ++r)
  {
    const auto& region = regions_[r];
    for (uint32_t k = 0; k < region.sector_count; ++k, ++index)
    {
      const uint32_t address = region.address + region.sector_size * k;
#if defined(FLASH_BANK_2)
      const size_t bank_slot = (STM32FlashBankOf(address) == FLASH_BANK_2) ? 1U : 0U;
#else
      const size_t bank_slot = 0U;
#endif
      [[maybe_unused]] const uint32_t number_in_bank = bank_entries[bank_slot]++;
      if (address + region.sector_size <= start_addr)
      {
        continue;
      }
      if (address >= end_addr)
      {
        return ErrorCode::OK;
      }
      FLASH_EraseInitTypeDef erase_init = {};

#if defined(FLASH_TYPEERASE_PAGES) && defined(FLASH_PAGE_SIZE)  // STM32F1/G4... series
      // 有 Page 字段的系列（G0、G4、L4、L5、U5 等）按 bank 内页号编号；其余系列用页地址。
      // Families with a Page field (G0, G4, L4, L5, U5, ...) number pages within each
      // bank; the others take the page address.
      erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
      SetNbPages(erase_init, address, number_in_bank);
      erase_init.NbPages = 1;
      SetBanks(erase_init, address);
#elif defined(FLASH_TYPEERASE_SECTORS)  // STM32F4/F7/H7... series
      erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
#if defined(FLASH_SECTOR_SIZE)
      // H5、H7 的扇区大小一致，按 bank 内扇区号编号。
      // H5 and H7 have uniform sectors numbered within each bank.
      erase_init.Sector = number_in_bank;
#elif defined(FLASH_SECTOR_TOTAL)
      // F2、F4、F7 的扇区号跨两个 bank 连续编号，等于跨段的扇区序号。
      // F2, F4 and F7 number sectors across both banks, as the index across runs does.
      erase_init.Sector = index;
#else
#error "No supported Flash sector numbering defined"
#endif
      erase_init.NbSectors = 1;
#if defined(FLASH_BANK_1)
      erase_init.Banks = STM32FlashBankOf(address);
#endif
#if defined(FLASH_CR_PSIZE)
      erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_1;
#endif
#else
      return ErrorCode::NOT_SUPPORT;
#endif

      ClearErrorFlags();
      uint32_t error = 0;
      HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase_init, &error);
      if (status != HAL_OK || error != 0xFFFFFFFFU)
      {
        return ErrorCode::FAILED;
      }
    }
  }

  return ErrorCode::OK;
}

ErrorCode STM32Flash::Write(size_t offset, ConstRawData data)
{
  if (!data.addr_ || data.size_ == 0)
  {
    return ErrorCode::ARG_ERR;
  }

  uint32_t addr = base_address_ + offset;
  if (!IsInRange(addr, data.size_))
  {
    return ErrorCode::OUT_OF_RANGE;
  }

  FlashOperationGuard operation;
  if (!operation.Unlocked())
  {
    return ErrorCode::FAILED;
  }

  const uint8_t* src = reinterpret_cast<const uint8_t*>(data.addr_);
  size_t written = 0;

#if defined(FLASH_TYPEPROGRAM_FLASHWORD) || defined(FLASH_TYPEPROGRAM_QUADWORD)
  alignas(LibXR::HW_CACHE_LINE_SIZE)
      uint32_t flash_word_buffer[MIN_WRITE_SIZE / sizeof(uint32_t)];
  while (written < data.size_)
  {
    size_t chunk_size = LibXR::min<size_t>(MinWriteSize(), data.size_ - written);

    Memory::FastSet(flash_word_buffer, 0xFF, sizeof(flash_word_buffer));
    Memory::FastCopy(flash_word_buffer, src + written, chunk_size);

#if defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
    uint8_t current[MIN_WRITE_SIZE];
    if (!ReadFlashWord(current, addr + written, chunk_size))
    {
      return ErrorCode::CHECK_ERR;
    }
    if (Memory::FastCmp(current, src + written, chunk_size) == 0)
    {
      written += chunk_size;
      continue;
    }
#else
    if (Memory::FastCmp(reinterpret_cast<const uint8_t*>(addr + written), src + written,
                        chunk_size) == 0)
    {
      written += chunk_size;
      continue;
    }
#endif

    ClearErrorFlags();
    if (HAL_FLASH_Program(program_type_, addr + written,
                          reinterpret_cast<uint32_t>(flash_word_buffer)) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }

    written += chunk_size;
  }

#else
  while (written < data.size_)
  {
    size_t chunk_size = LibXR::min<size_t>(MinWriteSize(), data.size_ - written);

    if (Memory::FastCmp(reinterpret_cast<const uint8_t*>(addr + written), src + written,
                        chunk_size) == 0)
    {
      written += chunk_size;
      continue;
    }

    uint64_t word = 0xFFFFFFFFFFFFFFFF;
    Memory::FastCopy(&word, src + written, chunk_size);

    ClearErrorFlags();
    if (HAL_FLASH_Program(program_type_, addr + written, word) != HAL_OK)
    {
      return ErrorCode::FAILED;
    }

    written += chunk_size;
  }
#endif

  return ErrorCode::OK;
}

#if defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
ErrorCode STM32Flash::Read(size_t offset, RawData data)
{
  ASSERT(offset + data.size_ <= Size());

  auto* dst = static_cast<uint8_t*>(data.addr_);
  const uint32_t begin = base_address_ + offset;

  for (size_t done = 0; done < data.size_;)
  {
    const uint32_t address = begin + done;
    const size_t chunk = LibXR::min<size_t>(MIN_WRITE_SIZE - (address % MIN_WRITE_SIZE),
                                            data.size_ - done);
    if (!ReadFlashWord(dst + done, address, chunk))
    {
      Memory::FastSet(dst + done, 0, chunk);
    }
    done += chunk;
  }

  return ErrorCode::OK;
}
#endif

bool STM32Flash::IsInRange(uint32_t addr, size_t size) const
{
  const uint32_t BEGIN = base_address_;
  const uint32_t LIMIT = TableEnd(regions_, region_count_);
  const uint32_t END = addr + size;
  return (addr >= BEGIN) && (END <= LIMIT) && (END >= addr);  // 最后一项防溢出
}

#endif
