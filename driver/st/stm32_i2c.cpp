#include "stm32_i2c.hpp"

#include "libxr_mem.hpp"
#include "stm32_dcache.hpp"
#include "stm32_i2c_timing.hpp"
#include "timebase.hpp"
#if defined(STM32F7)
#include "stm32f7xx_ll_rcc.h"
#endif
#if defined(STM32H7)
#include "stm32h7xx_ll_rcc.h"
#endif
#ifdef HAL_I2C_MODULE_ENABLED

using namespace LibXR;

STM32I2C* STM32I2C::map[STM32_I2C_NUMBER] = {nullptr};

stm32_i2c_id_t STM32_I2C_GetID(I2C_TypeDef* hi2c)
{  // NOLINT
  if (hi2c == nullptr)
  {
    return stm32_i2c_id_t::STM32_I2C_ID_ERROR;
  }
#ifdef I2C1
  else if (hi2c == I2C1)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C1;
  }
#endif
#ifdef I2C2
  else if (hi2c == I2C2)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C2;
  }
#endif
#ifdef I2C3
  else if (hi2c == I2C3)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C3;
  }
#endif
#ifdef I2C4
  else if (hi2c == I2C4)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C4;
  }
#endif
#ifdef I2C5
  else if (hi2c == I2C5)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C5;
  }
#endif
#ifdef I2C6
  else if (hi2c == I2C6)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C6;
  }
#endif
#ifdef I2C7
  else if (hi2c == I2C7)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C7;
  }
#endif
#ifdef I2C8
  else if (hi2c == I2C8)
  {  // NOLINT
    return stm32_i2c_id_t::STM32_I2C8;
  }
#endif
  return stm32_i2c_id_t::STM32_I2C_ID_ERROR;
}

namespace
{

// 统一输入：
// - 7-bit 模式：传 0x00~0x7F（不带 R/W 位），内部左移 1 给 HAL
// - 10-bit 模式：传 0x000~0x3FF（不带 R/W 位），内部直接给 HAL
static inline bool IsValidSlaveAddress(const I2C_HandleTypeDef* hi2c, uint16_t slave_addr)
{
  DEV_ASSERT(hi2c != nullptr);
#if defined(I2C_ADDRESSINGMODE_10BIT)
  if (hi2c->Init.AddressingMode == I2C_ADDRESSINGMODE_10BIT)
  {
    return slave_addr <= 0x03FFU;
  }
#endif
  return slave_addr <= 0x007FU;
}

static inline uint16_t EncodeHalDevAddress(const I2C_HandleTypeDef* hi2c,
                                           uint16_t slave_addr)
{
  DEV_ASSERT(hi2c != nullptr);

#if defined(I2C_ADDRESSINGMODE_10BIT)
  if (hi2c->Init.AddressingMode == I2C_ADDRESSINGMODE_10BIT)
  {
    DEV_ASSERT(slave_addr <= 0x03FFU);
    return static_cast<uint16_t>(slave_addr & 0x03FFU);
  }
#endif

  // 默认按 7-bit
  DEV_ASSERT(slave_addr <= 0x007FU);
  return static_cast<uint16_t>((slave_addr & 0x007FU) << 1);
}

static inline ErrorCode MapHalStartFailure(const I2C_HandleTypeDef* hi2c,
                                           HAL_StatusTypeDef st)
{
  // Preserve HAL's immediate start-failure signal without forcing a full controller
  // reset.
#ifdef HAL_I2C_ERROR_NONE
  const uint32_t err = hi2c->ErrorCode;
#ifdef HAL_I2C_WRONG_START
  if ((err & (HAL_I2C_ERROR_TIMEOUT | HAL_I2C_WRONG_START)) != 0U)
#else
  if ((err & HAL_I2C_ERROR_TIMEOUT) != 0U)
#endif
  {
    return ErrorCode::TIMEOUT;
  }
  if (err != HAL_I2C_ERROR_NONE)
  {
    return ErrorCode::FAILED;
  }
#else
  UNUSED(hi2c);
#endif
  return (st == HAL_BUSY) ? ErrorCode::BUSY : ErrorCode::FAILED;
}

static inline ErrorCode MapHalErrorCode(uint32_t err)
{
  uint32_t known_mask = 0U;
#ifdef HAL_I2C_ERROR_AF
  known_mask |= HAL_I2C_ERROR_AF;
#endif
#ifdef HAL_I2C_ERROR_TIMEOUT
  known_mask |= HAL_I2C_ERROR_TIMEOUT;
#endif
  if (err == 0U || (err & ~known_mask) != 0U)
  {
    return ErrorCode::FAILED;
  }
#ifdef HAL_I2C_ERROR_TIMEOUT
  if ((err & HAL_I2C_ERROR_TIMEOUT) != 0U)
  {
    return ErrorCode::TIMEOUT;
  }
#endif
#ifdef HAL_I2C_ERROR_AF
  if ((err & HAL_I2C_ERROR_AF) != 0U)
  {
    return ErrorCode::NO_RESPONSE;
  }
#endif
  return ErrorCode::FAILED;
}

static inline ErrorCode MapHalCallbackStatus(const I2C_HandleTypeDef* hi2c)
{
#ifdef HAL_I2C_ERROR_NONE
  return (hi2c->ErrorCode == HAL_I2C_ERROR_NONE) ? ErrorCode::OK
                                                 : MapHalErrorCode(hi2c->ErrorCode);
#else
  UNUSED(hi2c);
  return ErrorCode::OK;
#endif
}

struct I2CFilterState
{
  bool analog_filter{false};
  uint32_t digital_filter{0U};
};

static I2CFilterState CaptureI2CFilterState(const I2C_HandleTypeDef* handle);
static void RestoreI2CFilterState(I2C_HandleTypeDef* handle, I2CFilterState state);
static bool ResetI2CPeripheral(I2C_TypeDef* instance);

static void RecoverPhysicalTransfer(STM32I2C* i2c)
{
  DEV_ASSERT(i2c != nullptr);

  auto* hi2c = i2c->i2c_handle_;
  const I2CFilterState filter_state = CaptureI2CFilterState(hi2c);
  i2c->recovering_ = true;
  if (hi2c->hdmarx != nullptr)
  {
    (void)HAL_DMA_Abort(hi2c->hdmarx);
  }
  if (hi2c->hdmatx != nullptr)
  {
    (void)HAL_DMA_Abort(hi2c->hdmatx);
  }

  // Reset only the I2C peripheral so GPIO/NVIC and the selected RCC kernel
  // clock source survive timeout recovery. Fall back to the legacy HAL
  // DeInit path only on families without an RCC peripheral-reset primitive.
  bool initialized = false;
  if (ResetI2CPeripheral(hi2c->Instance))
  {
    initialized = HAL_I2C_Init(hi2c) == HAL_OK;
  }
  else
  {
    (void)HAL_I2C_DeInit(hi2c);
    initialized = HAL_I2C_Init(hi2c) == HAL_OK;
  }
  if (initialized)
  {
    RestoreI2CFilterState(hi2c, filter_state);
  }

  i2c->read_buff_ = {nullptr, 0};
  i2c->seq_phase_ = STM32I2C::SeqPhase::NONE;
  i2c->seq_addr_ = 0U;
  i2c->recovering_ = false;
}

static bool ResetI2CPeripheral(I2C_TypeDef* instance)
{
#if defined(I2C1) && defined(__HAL_RCC_I2C1_FORCE_RESET) && \
    defined(__HAL_RCC_I2C1_RELEASE_RESET)
  if (instance == I2C1)
  {
    __HAL_RCC_I2C1_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C1_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C2) && defined(__HAL_RCC_I2C2_FORCE_RESET) && \
    defined(__HAL_RCC_I2C2_RELEASE_RESET)
  if (instance == I2C2)
  {
    __HAL_RCC_I2C2_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C2_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C3) && defined(__HAL_RCC_I2C3_FORCE_RESET) && \
    defined(__HAL_RCC_I2C3_RELEASE_RESET)
  if (instance == I2C3)
  {
    __HAL_RCC_I2C3_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C3_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C4) && defined(__HAL_RCC_I2C4_FORCE_RESET) && \
    defined(__HAL_RCC_I2C4_RELEASE_RESET)
  if (instance == I2C4)
  {
    __HAL_RCC_I2C4_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C4_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C5) && defined(__HAL_RCC_I2C5_FORCE_RESET) && \
    defined(__HAL_RCC_I2C5_RELEASE_RESET)
  if (instance == I2C5)
  {
    __HAL_RCC_I2C5_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C5_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C6) && defined(__HAL_RCC_I2C6_FORCE_RESET) && \
    defined(__HAL_RCC_I2C6_RELEASE_RESET)
  if (instance == I2C6)
  {
    __HAL_RCC_I2C6_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C6_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C7) && defined(__HAL_RCC_I2C7_FORCE_RESET) && \
    defined(__HAL_RCC_I2C7_RELEASE_RESET)
  if (instance == I2C7)
  {
    __HAL_RCC_I2C7_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C7_RELEASE_RESET();
    return true;
  }
#endif

#if defined(I2C8) && defined(__HAL_RCC_I2C8_FORCE_RESET) && \
    defined(__HAL_RCC_I2C8_RELEASE_RESET)
  if (instance == I2C8)
  {
    __HAL_RCC_I2C8_FORCE_RESET();
    __NOP();
    __HAL_RCC_I2C8_RELEASE_RESET();
    return true;
  }
#endif

  return false;
}

/* Resolve a non-zero clock only when the selected source is known. */
#if defined(STM32H7) && defined(HAL_RCC_MODULE_ENABLED)
static uint32_t GetH7HSIClock()
{
#if defined(RCC_CR_HSIRDY)
  if ((RCC->CR & RCC_CR_HSIRDY) == 0U)
  {
    return 0U;
  }
#endif
#if defined(__HAL_RCC_GET_HSI_DIVIDER) && defined(RCC_CR_HSIDIV_Pos)
  return HSI_VALUE >> (__HAL_RCC_GET_HSI_DIVIDER() >> RCC_CR_HSIDIV_Pos);
#else
  return HSI_VALUE;
#endif
}

static uint32_t GetH7CSIClock()
{
#if defined(RCC_CR_CSIRDY)
  return (RCC->CR & RCC_CR_CSIRDY) != 0U ? CSI_VALUE : 0U;
#else
  return 0U;
#endif
}

static uint32_t GetH7Pll3RClock()
{
#if defined(RCC_CR_PLL3RDY)
  if ((RCC->CR & RCC_CR_PLL3RDY) == 0U)
  {
    return 0U;
  }
#endif
#if defined(RCC_PLLCFGR_DIVR3EN)
  if ((RCC->PLLCFGR & RCC_PLLCFGR_DIVR3EN) == 0U)
  {
    return 0U;
  }
#elif defined(RCC_PLLCFGR_PLL3REN)
  if ((RCC->PLLCFGR & RCC_PLLCFGR_PLL3REN) == 0U)
  {
    return 0U;
  }
#else
  return 0U;
#endif
  PLL3_ClocksTypeDef pll3{};
  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return pll3.PLL3_R_Frequency;
}

static uint32_t GetH7I2CClock(I2C_TypeDef* instance)
{
#if defined(I2C4) && defined(LL_RCC_I2C4_CLKSOURCE)
  if (instance == I2C4)
  {
    const uint32_t source = LL_RCC_GetI2CClockSource(LL_RCC_I2C4_CLKSOURCE);
#if defined(LL_RCC_I2C4_CLKSOURCE_PCLK4)
    if (source == LL_RCC_I2C4_CLKSOURCE_PCLK4)
    {
      return HAL_RCCEx_GetD3PCLK1Freq();
    }
#endif
#if defined(LL_RCC_I2C4_CLKSOURCE_PLL3R)
    if (source == LL_RCC_I2C4_CLKSOURCE_PLL3R)
    {
      return GetH7Pll3RClock();
    }
#endif
#if defined(LL_RCC_I2C4_CLKSOURCE_HSI)
    if (source == LL_RCC_I2C4_CLKSOURCE_HSI)
    {
      return GetH7HSIClock();
    }
#endif
#if defined(LL_RCC_I2C4_CLKSOURCE_CSI)
    if (source == LL_RCC_I2C4_CLKSOURCE_CSI)
    {
      return GetH7CSIClock();
    }
#endif
    return 0U;
  }
#endif

#if defined(LL_RCC_I2C123_CLKSOURCE)
  const uint32_t source = LL_RCC_GetI2CClockSource(LL_RCC_I2C123_CLKSOURCE);
#if defined(LL_RCC_I2C123_CLKSOURCE_PCLK1)
  if (source == LL_RCC_I2C123_CLKSOURCE_PCLK1)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(LL_RCC_I2C123_CLKSOURCE_PLL3R)
  if (source == LL_RCC_I2C123_CLKSOURCE_PLL3R)
  {
    return GetH7Pll3RClock();
  }
#endif
#if defined(LL_RCC_I2C123_CLKSOURCE_HSI)
  if (source == LL_RCC_I2C123_CLKSOURCE_HSI)
  {
    return GetH7HSIClock();
  }
#endif
#if defined(LL_RCC_I2C123_CLKSOURCE_CSI)
  if (source == LL_RCC_I2C123_CLKSOURCE_CSI)
  {
    return GetH7CSIClock();
  }
#endif
#elif defined(LL_RCC_I2C1235_CLKSOURCE)
  const uint32_t source = LL_RCC_GetI2CClockSource(LL_RCC_I2C1235_CLKSOURCE);
#if defined(LL_RCC_I2C1235_CLKSOURCE_PCLK1)
  if (source == LL_RCC_I2C1235_CLKSOURCE_PCLK1)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(LL_RCC_I2C1235_CLKSOURCE_PLL3R)
  if (source == LL_RCC_I2C1235_CLKSOURCE_PLL3R)
  {
    return GetH7Pll3RClock();
  }
#endif
#if defined(LL_RCC_I2C1235_CLKSOURCE_HSI)
  if (source == LL_RCC_I2C1235_CLKSOURCE_HSI)
  {
    return GetH7HSIClock();
  }
#endif
#if defined(LL_RCC_I2C1235_CLKSOURCE_CSI)
  if (source == LL_RCC_I2C1235_CLKSOURCE_CSI)
  {
    return GetH7CSIClock();
  }
#endif
#endif
  return 0U;
}
#endif

#if defined(STM32F7) && defined(HAL_RCC_MODULE_ENABLED)
static uint32_t GetF7I2CClock(I2C_TypeDef* instance)
{
#define LIBXR_F7_I2C_CLOCK(ID)                                                         \
  if (instance == I2C##ID)                                                             \
  {                                                                                    \
    const uint32_t source = LL_RCC_GetI2CClockSource(LL_RCC_I2C##ID##_CLKSOURCE);      \
    if (source == LL_RCC_I2C##ID##_CLKSOURCE_PCLK1) return HAL_RCC_GetPCLK1Freq();     \
    if (source == LL_RCC_I2C##ID##_CLKSOURCE_SYSCLK) return HAL_RCC_GetSysClockFreq(); \
    if (source == LL_RCC_I2C##ID##_CLKSOURCE_HSI)                                      \
    {                                                                                  \
      return (RCC->CR & RCC_CR_HSIRDY) != 0U ? HSI_VALUE : 0U;                         \
    }                                                                                  \
    return 0U;                                                                         \
  }
#if defined(I2C1)
  LIBXR_F7_I2C_CLOCK(1)
#endif
#if defined(I2C2)
  LIBXR_F7_I2C_CLOCK(2)
#endif
#if defined(I2C3)
  LIBXR_F7_I2C_CLOCK(3)
#endif
#if defined(I2C4)
  LIBXR_F7_I2C_CLOCK(4)
#endif
#undef LIBXR_F7_I2C_CLOCK
  return 0U;
}
#endif

template <typename I2CInstance>
static uint32_t GetI2CClock(I2CInstance* instance)
{
#if defined(STM32H7) && defined(HAL_RCC_MODULE_ENABLED)
  return GetH7I2CClock(instance);
#endif
#if defined(STM32F7) && defined(HAL_RCC_MODULE_ENABLED)
  return GetF7I2CClock(instance);
#endif
#if defined(HAL_RCC_MODULE_ENABLED)
#if defined(RCC_PERIPHCLK_I2C8) && defined(I2C8)
  if (instance == I2C8) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C8);
#endif
#if defined(RCC_PERIPHCLK_I2C7) && defined(I2C7)
  if (instance == I2C7) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C7);
#endif
#if defined(RCC_PERIPHCLK_I2C6) && defined(I2C6)
  if (instance == I2C6) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C6);
#endif
#if defined(RCC_PERIPHCLK_I2C5) && defined(I2C5)
  if (instance == I2C5) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C5);
#endif
#if defined(RCC_PERIPHCLK_I2C4) && defined(I2C4)
  if (instance == I2C4) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C4);
#endif
#if defined(RCC_PERIPHCLK_I2C1_I3C1) && defined(I2C1)
  if (instance == I2C1) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C1_I3C1);
#endif
#if defined(RCC_PERIPHCLK_I2C23)
#if defined(I2C2)
  if (instance == I2C2) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C23);
#endif
#if defined(I2C3)
  if (instance == I2C3) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C23);
#endif
#endif
#if defined(RCC_PERIPHCLK_I2C3) && defined(I2C3)
  if (instance == I2C3) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C3);
#endif
#if defined(RCC_PERIPHCLK_I2C2) && defined(I2C2)
  if (instance == I2C2) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C2);
#endif
#if defined(RCC_PERIPHCLK_I2C1) && defined(I2C1)
  if (instance == I2C1) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C1);
#endif
#if defined(RCC_PERIPHCLK_I2C1235) && defined(I2C5)
  if (instance == I2C5) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C1235);
#endif
#if defined(RCC_PERIPHCLK_I2C123)
#if defined(I2C1)
  if (instance == I2C1) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C123);
#endif
#if defined(I2C2)
  if (instance == I2C2) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C123);
#endif
#if defined(I2C3)
  if (instance == I2C3) return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C123);
#endif
#endif
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32C0) && defined(I2C2) && \
    defined(RCC_PERIPHCLK_I2C1) && !defined(RCC_CCIPR_I2C2SEL)
  // C0 aliases I2C2's selector to I2C1's RCC field.
  if (instance == I2C2)
  {
    return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_I2C1);
  }
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32F0) && defined(I2C2) && \
    !defined(RCC_CFGR3_I2C2SW)
  // F0's I2C2 is fixed to the APB1 clock; only I2C1 has a selector.
  if (instance == I2C2)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32G0) && defined(I2C3) && \
    !defined(RCC_CCIPR_I2C3SEL)
  // I2C3 on the G0 parts with this instance is a fixed APB1 peripheral.
  if (instance == I2C3)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32U0) && defined(I2C2) && \
    !defined(RCC_CCIPR_I2C2SEL)
  if (instance == I2C2)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32U0) && defined(I2C4) && \
    !defined(RCC_CCIPR_I2C4SEL)
  if (instance == I2C4)
  {
    return HAL_RCC_GetPCLK1Freq();
  }
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32WB0) && \
    (defined(I2C1) || defined(I2C2))
  // WB0 has no independent I2C kernel selector; APB1 follows SYSCLK.
#if defined(I2C2)
  if (instance == I2C2)
  {
    return HAL_RCC_GetSysClockFreq();
  }
#endif
#if defined(I2C1)
  if (instance == I2C1)
  {
    return HAL_RCC_GetSysClockFreq();
  }
#endif
#endif
#if defined(HAL_RCC_MODULE_ENABLED) && defined(STM32WL3) && \
    (defined(I2C1) || defined(I2C2))
  // WL3 has no independent I2C kernel selector; APB1 follows SYSCLK.
#if defined(I2C2)
  if (instance == I2C2)
  {
    return HAL_RCC_GetSysClockFreq();
  }
#endif
#if defined(I2C1)
  if (instance == I2C1)
  {
    return HAL_RCC_GetSysClockFreq();
  }
#endif
#endif
  return 0U;
}

static I2CFilterState CaptureI2CFilterState(const I2C_HandleTypeDef* handle)
{
  UNUSED(handle);
  I2CFilterState state;
#if defined(I2C_CR1_ANFOFF)
  state.analog_filter = (handle->Instance->CR1 & I2C_CR1_ANFOFF) == 0U;
#elif defined(I2C_FLTR_ANOFF)
  state.analog_filter = (handle->Instance->FLTR & I2C_FLTR_ANOFF) == 0U;
#endif
#if defined(I2C_CR1_DNF) && defined(I2C_CR1_DNF_Pos)
  state.digital_filter = (handle->Instance->CR1 & I2C_CR1_DNF) >> I2C_CR1_DNF_Pos;
#elif defined(I2C_FLTR_DNF)
  state.digital_filter = handle->Instance->FLTR & I2C_FLTR_DNF;
#endif
  return state;
}

static void RestoreI2CFilterState(I2C_HandleTypeDef* handle, I2CFilterState state)
{
  UNUSED(state);
  const uint32_t was_enabled = handle->Instance->CR1 & I2C_CR1_PE;
  // PE must already be clear before modifying a filter register.
  CLEAR_BIT(handle->Instance->CR1, I2C_CR1_PE);
#if defined(I2C_CR1_ANFOFF)
  MODIFY_REG(handle->Instance->CR1, I2C_CR1_ANFOFF,
             state.analog_filter ? 0U : I2C_CR1_ANFOFF);
#elif defined(I2C_FLTR_ANOFF)
  MODIFY_REG(handle->Instance->FLTR, I2C_FLTR_ANOFF,
             state.analog_filter ? 0U : I2C_FLTR_ANOFF);
#endif
#if defined(I2C_CR1_DNF) && defined(I2C_CR1_DNF_Pos)
  MODIFY_REG(handle->Instance->CR1, I2C_CR1_DNF, state.digital_filter << I2C_CR1_DNF_Pos);
#elif defined(I2C_FLTR_DNF)
  MODIFY_REG(handle->Instance->FLTR, I2C_FLTR_DNF, state.digital_filter);
#endif
  SET_BIT(handle->Instance->CR1, was_enabled);
}

static STM32I2C* FindI2C(I2C_HandleTypeDef* handle)
{
  if (handle == nullptr || handle->Instance == nullptr)
  {
    return nullptr;
  }
  const stm32_i2c_id_t id = STM32_I2C_GetID(handle->Instance);
  if (id == STM32_I2C_ID_ERROR || id >= STM32_I2C_NUMBER)
  {
    return nullptr;
  }
  return STM32I2C::map[id];
}
}  // namespace

STM32I2C::STM32I2C(I2C_HandleTypeDef* hi2c, RawData buff)
    : I2C(),
      id_(hi2c == nullptr ? STM32_I2C_ID_ERROR : STM32_I2C_GetID(hi2c->Instance)),
      i2c_handle_(hi2c),
      buff_(buff)
{
  ASSERT(id_ != STM32_I2C_ID_ERROR);
  ASSERT(id_ < STM32_I2C_NUMBER);
  map[id_] = this;
}

bool STM32I2C::IsControllerBusy() const
{
  if (recovering_ || transfer_active_ || seq_phase_ != SeqPhase::NONE ||
      i2c_handle_->State != HAL_I2C_STATE_READY || i2c_handle_->Lock == HAL_LOCKED)
  {
    return true;
  }
  if (__HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) == RESET)
  {
    return false;
  }
  if constexpr (HasClockSpeed<decltype(i2c_handle_)>::value)
  {
    // I2C v1 HAL invokes completion callbacks immediately after setting CR1.STOP
    // while SR2.BUSY still takes ~2-11 us to clear on the wire; wait briefly here so
    // back-to-back callers succeed without falling into HAL's 25 ms BUSY spin.
    constexpr uint32_t STOP_TAIL_TIMEOUT_US = 50U;
    constexpr uint32_t MAX_FALLBACK_SPINS = 20000U;
    const bool has_timebase = Timebase::IsReady();
    const auto begin =
        has_timebase ? Timebase::GetMicroseconds() : MicrosecondTimestamp{};
    for (uint32_t spins = 0U; spins < MAX_FALLBACK_SPINS; ++spins)
    {
      if (__HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) == RESET)
      {
        return false;
      }
      if (has_timebase &&
          (Timebase::GetMicroseconds() - begin).ToMicrosecond() >= STOP_TAIL_TIMEOUT_US)
      {
        return true;
      }
    }
    return __HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) != RESET;
  }
  return true;
}

ErrorCode STM32I2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                         bool in_isr)
{
  if ((read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(i2c_handle_, slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (read_data.size_ > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  // Force single-byte RX through IT: I2C v1 HAL DMA paths do not guarantee single-byte
  // ACK/STOP sequencing.
  const bool use_dma = (i2c_handle_->hdmarx != nullptr) && (read_data.size_ > 1U);
  if (use_dma && (buff_.addr_ == nullptr || read_data.size_ > buff_.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (IsControllerBusy())
  {
    return ErrorCode::BUSY;
  }
  if (read_data.size_ == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  const uint16_t address = EncodeHalDevAddress(i2c_handle_, slave_addr);
  uint8_t* data = use_dma ? static_cast<uint8_t*>(buff_.addr_)
                          : static_cast<uint8_t*>(read_data.addr_);
  if (use_dma)
  {
    STM32_InvalidateDCacheByAddr(data, read_data.size_);
  }
  seq_phase_ = SeqPhase::NONE;
  seq_addr_ = 0U;
  dma_read_ = use_dma;
  read_buff_ = read_data;
  completion_ = callback;
  transfer_active_ = true;
  const HAL_StatusTypeDef status =
      use_dma ? HAL_I2C_Master_Receive_DMA(i2c_handle_, address, data,
                                           static_cast<uint16_t>(read_data.size_))
              : HAL_I2C_Master_Receive_IT(i2c_handle_, address, data,
                                          static_cast<uint16_t>(read_data.size_));
  if (status != HAL_OK)
  {
    const auto error = MapHalStartFailure(i2c_handle_, status);
    transfer_active_ = false;
    completion_ = {};
    dma_read_ = false;
    read_buff_ = {};
    if (status != HAL_BUSY || i2c_handle_->State != HAL_I2C_STATE_READY)
    {
      RecoverPhysicalTransfer(this);
    }
    return error;
  }
  return ErrorCode::OK;
}

ErrorCode STM32I2C::Write(uint16_t slave_addr, ConstRawData prefix,
                          ConstRawData write_data, Callback callback, bool in_isr)
{
  if ((prefix.size_ > 0U && prefix.addr_ == nullptr) ||
      (write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(i2c_handle_, slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (prefix.size_ > UINT16_MAX || write_data.size_ > (UINT16_MAX - prefix.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  const size_t total = prefix.size_ + write_data.size_;
  const bool use_dma = (i2c_handle_->hdmatx != nullptr);
  const bool zero_copy_it = !use_dma && (prefix.size_ == 0U || write_data.size_ == 0U);
  if (total > 0U && !zero_copy_it && (buff_.addr_ == nullptr || total > buff_.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (IsControllerBusy())
  {
    return ErrorCode::BUSY;
  }
  if (total == 0U)
  {
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  uint8_t* data = nullptr;
  if (zero_copy_it)
  {
    const void* src = (prefix.size_ > 0U) ? prefix.addr_ : write_data.addr_;
    data = const_cast<uint8_t*>(static_cast<const uint8_t*>(src));
  }
  else
  {
    data = static_cast<uint8_t*>(buff_.addr_);
    if (prefix.size_ > 0U && data != prefix.addr_)
    {
      Memory::FastCopy(data, prefix.addr_, prefix.size_);
    }
    if (write_data.size_ > 0U && (data + prefix.size_) != write_data.addr_)
    {
      Memory::FastCopy(data + prefix.size_, write_data.addr_, write_data.size_);
    }
    if (use_dma)
    {
      STM32_CleanDCacheByAddr(data, total);
    }
  }
  const uint16_t address = EncodeHalDevAddress(i2c_handle_, slave_addr);
  seq_phase_ = SeqPhase::NONE;
  seq_addr_ = 0U;
  dma_read_ = false;
  read_buff_ = {};
  completion_ = callback;
  transfer_active_ = true;
  const HAL_StatusTypeDef status =
      use_dma ? HAL_I2C_Master_Transmit_DMA(i2c_handle_, address, data,
                                            static_cast<uint16_t>(total))
              : HAL_I2C_Master_Transmit_IT(i2c_handle_, address, data,
                                           static_cast<uint16_t>(total));
  if (status != HAL_OK)
  {
    const auto error = MapHalStartFailure(i2c_handle_, status);
    transfer_active_ = false;
    completion_ = {};
    if (status != HAL_BUSY || i2c_handle_->State != HAL_I2C_STATE_READY)
    {
      RecoverPhysicalTransfer(this);
    }
    return error;
  }
  return ErrorCode::OK;
}

ErrorCode STM32I2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                              RawData read_data, Callback callback, bool in_isr)
{
  if ((write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      (read_data.size_ > 0U && read_data.addr_ == nullptr) ||
      !IsValidSlaveAddress(i2c_handle_, slave_addr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (write_data.size_ > UINT16_MAX || read_data.size_ > UINT16_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (write_data.size_ == 0U && read_data.size_ == 0U)
  {
    if (IsControllerBusy())
    {
      return ErrorCode::BUSY;
    }
    callback.Run(in_isr, ErrorCode::OK);
    return ErrorCode::OK;
  }
  if (write_data.size_ == 0U)
  {
    return Read(slave_addr, read_data, callback, in_isr);
  }
  if (read_data.size_ == 0U)
  {
    return Write(slave_addr, ConstRawData{}, write_data, callback, in_isr);
  }
  const bool rx_dma = (i2c_handle_->hdmarx != nullptr) && (read_data.size_ > 1U);
  if (rx_dma && (buff_.addr_ == nullptr || read_data.size_ > buff_.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  if (IsControllerBusy())
  {
    return ErrorCode::BUSY;
  }
  const uint16_t address = EncodeHalDevAddress(i2c_handle_, slave_addr);
  seq_phase_ = SeqPhase::WRITE_THEN_READ_TX;
  seq_addr_ = address;
  dma_read_ = rx_dma;
  read_buff_ = read_data;
  completion_ = callback;
  transfer_active_ = true;
  const HAL_StatusTypeDef status = HAL_I2C_Master_Seq_Transmit_IT(
      i2c_handle_, address,
      const_cast<uint8_t*>(static_cast<const uint8_t*>(write_data.addr_)),
      static_cast<uint16_t>(write_data.size_), I2C_FIRST_FRAME);
  if (status != HAL_OK)
  {
    const auto error = MapHalStartFailure(i2c_handle_, status);
    transfer_active_ = false;
    completion_ = {};
    seq_phase_ = SeqPhase::NONE;
    seq_addr_ = 0U;
    dma_read_ = false;
    read_buff_ = {};
    if (status != HAL_BUSY || i2c_handle_->State != HAL_I2C_STATE_READY)
    {
      RecoverPhysicalTransfer(this);
    }
    return error;
  }
  return ErrorCode::OK;
}

void STM32I2C::HandleMasterTxComplete()
{
  if (recovering_ || !transfer_active_)
  {
    return;
  }
  const ErrorCode status_err = MapHalCallbackStatus(i2c_handle_);
  if (seq_phase_ == SeqPhase::WRITE_THEN_READ_TX)
  {
    if (status_err != ErrorCode::OK)
    {
      FinishTransfer(true, status_err);
      return;
    }
    seq_phase_ = SeqPhase::WRITE_THEN_READ_RX;
    uint8_t* rx_ptr = dma_read_ ? static_cast<uint8_t*>(buff_.addr_)
                                : static_cast<uint8_t*>(read_buff_.addr_);
    if (dma_read_)
    {
      STM32_InvalidateDCacheByAddr(rx_ptr, read_buff_.size_);
    }
    const HAL_StatusTypeDef status =
        dma_read_ ? HAL_I2C_Master_Seq_Receive_DMA(
                        i2c_handle_, seq_addr_, rx_ptr,
                        static_cast<uint16_t>(read_buff_.size_), I2C_LAST_FRAME)
                  : HAL_I2C_Master_Seq_Receive_IT(i2c_handle_, seq_addr_, rx_ptr,
                                                  static_cast<uint16_t>(read_buff_.size_),
                                                  I2C_LAST_FRAME);
    if (status != HAL_OK)
    {
      FinishTransfer(true, MapHalStartFailure(i2c_handle_, status));
    }
    return;
  }
  if (seq_phase_ == SeqPhase::NONE)
  {
    FinishTransfer(true, status_err);
  }
}

void STM32I2C::FinishTransfer(bool in_isr, ErrorCode result)
{
  if (recovering_ || !transfer_active_)
  {
    return;
  }
  transfer_active_ = false;
  seq_phase_ = SeqPhase::NONE;
  seq_addr_ = 0U;
  auto callback = completion_;
  completion_ = {};
  if (result != ErrorCode::OK)
  {
    RecoverPhysicalTransfer(this);
  }
  else if (dma_read_ && read_buff_.size_)
  {
    STM32_InvalidateDCacheByAddr(buff_.addr_, read_buff_.size_);
    if (read_buff_.addr_ != buff_.addr_)
    {
      Memory::FastCopy(read_buff_.addr_, buff_.addr_, read_buff_.size_);
    }
  }
  read_buff_ = {};
  dma_read_ = false;
  callback.Run(in_isr, result);
}

ErrorCode STM32I2C::SetConfig(Configuration config)
{
  if (i2c_handle_ == nullptr ||
      STM32_I2C_GetID(i2c_handle_->Instance) == STM32_I2C_ID_ERROR ||
      config.clock_speed == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  uint32_t timing = 0U;
  const auto old_init = i2c_handle_->Init;
  const I2CFilterState old_filter_state = CaptureI2CFilterState(i2c_handle_);
  if constexpr (HasClockSpeed<decltype(i2c_handle_)>::value)
  {
    if (config.clock_speed > 400000U)
    {
      return ErrorCode::NOT_SUPPORT;
    }
#if defined(I2C_CCR_CCR) && defined(HAL_RCC_MODULE_ENABLED)
    const uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    const uint32_t factor =
        config.clock_speed <= 100000U
            ? 2U
            : (i2c_handle_->Init.DutyCycle == I2C_DUTYCYCLE_16_9 ? 25U : 3U);
    const uint64_t denominator = uint64_t(config.clock_speed) * factor;
    if (pclk == 0U || (uint64_t(pclk) + denominator - 1U) / denominator > I2C_CCR_CCR)
    {
      return ErrorCode::NOT_SUPPORT;
    }
#endif
  }
  else if constexpr (HasTiming<decltype(i2c_handle_)>::value)
  {
    if (!STM32I2CTiming::Compute(GetI2CClock(i2c_handle_->Instance), config.clock_speed,
                                 old_filter_state.analog_filter,
                                 old_filter_state.digital_filter, timing))
    {
      return ErrorCode::NOT_SUPPORT;
    }
  }
  else
  {
    return ErrorCode::NOT_SUPPORT;
  }

  // Report intrinsic configuration errors before transient controller state.
  // Calculation can be preempted, so re-check immediately before reset.
  if (IsControllerBusy())
  {
    return ErrorCode::BUSY;
  }
  if constexpr (HasClockSpeed<decltype(i2c_handle_)>::value)
  {
    SetClockSpeed(i2c_handle_, config);
  }
  else
  {
    SetTiming(i2c_handle_, timing);
  }
  if (!ResetI2CPeripheral(i2c_handle_->Instance))
  {
    i2c_handle_->Init = old_init;
    return ErrorCode::NOT_SUPPORT;
  }
  if (HAL_I2C_Init(i2c_handle_) != HAL_OK)
  {
    i2c_handle_->Init = old_init;
    if (ResetI2CPeripheral(i2c_handle_->Instance) && HAL_I2C_Init(i2c_handle_) == HAL_OK)
    {
      RestoreI2CFilterState(i2c_handle_, old_filter_state);
    }
    return ErrorCode::INIT_ERR;
  }
  RestoreI2CFilterState(i2c_handle_, old_filter_state);
  return ErrorCode::OK;
}

extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    i2c->FinishTransfer(true, MapHalCallbackStatus(hi2c));
  }
}

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    i2c->HandleMasterTxComplete();
  }
}

extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    const uint32_t err = HAL_I2C_GetError(hi2c);
    i2c->FinishTransfer(true, MapHalErrorCode(err));
  }
}

#endif
