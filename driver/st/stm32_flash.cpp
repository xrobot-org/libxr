#include "stm32_flash.hpp"

#include "libxr_mem.hpp"

#ifdef HAL_FLASH_MODULE_ENABLED

using namespace LibXR;

namespace
{
#if defined(LIBXR_STM32_FLASH_ECC_BUS_ERROR)
// Clear sticky ECC flags (HAL treats pre-existing flags as operation errors).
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

// Read within one flash word under FAULTMASK + BFHFNMIGN; returns false on double ECC
// error.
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
    // Keep failed read out of D-Cache.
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

// Clear sticky error flags before erase or program.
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
  // TrustZone secure builds: __HAL_FLASH_CLEAR_FLAG clears only SECCCR; clear NSSR too.
  __HAL_FLASH_CLEAR_FLAG_NS(FLASH_FLAG_ALL_ERRORS);
#endif
#elif defined(FLASH_SR_ERRORS)
  // G0/U0 encode flags with register ID + bit position and cannot be OR'd.
  WRITE_REG(FLASH->SR, FLASH_SR_ERRORS);
#elif defined(__HAL_FLASH_CLEAR_FLAG)
  // Older families (F1/F2/F3/F4) lack FLASH_FLAG_ALL_ERRORS.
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

class FlashOperationGuard
{
 public:
  FlashOperationGuard()
  {
#if defined(ICACHE) && defined(ICACHE_CR_EN) && defined(ICACHE_SR_BUSYF)
    standalone_enabled_ = (ICACHE->CR & ICACHE_CR_EN) != 0U;
    if (standalone_enabled_)
    {
      // Disabling standalone ICACHE invalidates it; poll idle without consuming
      // completion flag.
      CLEAR_BIT(ICACHE->CR, ICACHE_CR_EN);
      __DSB();
      __ISB();
      const uint32_t start = HAL_GetTick();
      while ((ICACHE->CR & ICACHE_CR_EN) != 0U || (ICACHE->SR & ICACHE_SR_BUSYF) != 0U)
      {
        if (static_cast<uint32_t>(HAL_GetTick() - start) > 1U)
        {
          // Recheck after preemption before failing.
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
    // Lock unconditionally: dual-bank unlock may have unlocked Bank 1 before failing on
    // Bank 2.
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

uint32_t TableEnd(const FlashRegion* regions, size_t region_count)
{
  const auto& last = regions[region_count - 1];
  return last.address + last.sector_size * last.sector_count;
}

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

  // Table is address-ordered; bank_entries tracks per-bank sector index.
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
      // Families with Page field number pages per bank; others use page address.
      erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
      SetNbPages(erase_init, address, number_in_bank);
      erase_init.NbPages = 1;
      SetBanks(erase_init, address);
#elif defined(FLASH_TYPEERASE_SECTORS)  // STM32F4/F7/H7... series
      erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
#if defined(FLASH_SECTOR_SIZE)
      // H5/H7 number sectors within each bank.
      erase_init.Sector = number_in_bank;
#elif defined(FLASH_SECTOR_TOTAL)
      // F2/F4/F7 number sectors continuously across both banks.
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
