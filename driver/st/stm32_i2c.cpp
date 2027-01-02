#include "stm32_i2c.hpp"

#include <algorithm>

#include "libxr_mem.hpp"
#include "stm32_dcache.hpp"
#include "stm32_i2c_timing.hpp"
#include "stm32_i2c_wrap.hpp"
#include "stm32_primask_guard.hpp"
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

static inline uint32_t ReadNowMs()
{
  return static_cast<uint32_t>(Timebase::GetMilliseconds());
}

constexpr uint32_t MIN_ASYNC_TIMEOUT_MS = 20U;

static inline uint32_t ComputeAsyncTimeoutMs(size_t wire_bytes, uint32_t scl_hz)
{
  const uint64_t rate = (scl_hz == 0U) ? 100000ULL : static_cast<uint64_t>(scl_hz);
  // Allow 10 SCL cycles per byte (9 data+ACK clocks plus START/RESTART/STOP overhead
  // and minor v1 CCR divider rounding).
  const uint64_t transfer_ms =
      (10000ULL * static_cast<uint64_t>(wire_bytes) + rate - 1ULL) / rate;
  const uint64_t total_ms = transfer_ms + static_cast<uint64_t>(MIN_ASYNC_TIMEOUT_MS);
  return static_cast<uint32_t>(
      total_ms > static_cast<uint64_t>(DriverAsyncCondition::MAX_WAIT_MS)
          ? DriverAsyncCondition::MAX_WAIT_MS
          : total_ms);
}

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
static inline bool IsCacheAlignedSpan(RawData buf)
{
  return buf.size_ == 0U ||
         (buf.addr_ != nullptr &&
          (reinterpret_cast<uintptr_t>(buf.addr_) % HW_CACHE_LINE_SIZE) == 0U &&
          (buf.size_ % HW_CACHE_LINE_SIZE) == 0U);
}
#endif

static void ResolveI2CIrqns(const I2C_TypeDef* instance, IRQn_Type& ev_irqn,
                            IRQn_Type& er_irqn)
{
  ev_irqn = NonMaskableInt_IRQn;
  er_irqn = NonMaskableInt_IRQn;
  if (instance == nullptr)
  {
    return;
  }
#if defined(STM32F0) || defined(STM32G0) || defined(STM32C0) || defined(STM32L0) || \
    defined(STM32U0) || defined(STM32WB0) || defined(STM32WL3)
#ifdef I2C1
  if (instance == I2C1)
  {
    ev_irqn = I2C1_IRQn;
    er_irqn = I2C1_IRQn;
    return;
  }
#endif
#ifdef I2C2
  if (instance == I2C2)
  {
#if (defined(STM32G0) &&                                                        \
     (defined(STM32G0B0xx) || defined(STM32G0B1xx) || defined(STM32G0C1xx))) || \
    (defined(STM32U0) && defined(STM32U031xx))
    ev_irqn = I2C2_3_IRQn;
#elif defined(STM32U0)
    ev_irqn = I2C2_3_4_IRQn;
#else
    ev_irqn = I2C2_IRQn;
#endif
    er_irqn = ev_irqn;
    return;
  }
#endif
#ifdef I2C3
  if (instance == I2C3)
  {
#if defined(STM32G0) || (defined(STM32U0) && defined(STM32U031xx))
    ev_irqn = I2C2_3_IRQn;
#elif defined(STM32U0)
    ev_irqn = I2C2_3_4_IRQn;
#else
    ev_irqn = I2C3_IRQn;
#endif
    er_irqn = ev_irqn;
    return;
  }
#endif
#ifdef I2C4
  if (instance == I2C4)
  {
#if defined(STM32U0)
    ev_irqn = I2C2_3_4_IRQn;
#else
    ev_irqn = I2C4_IRQn;
#endif
    er_irqn = ev_irqn;
    return;
  }
#endif
#else
#ifdef I2C1
  if (instance == I2C1)
  {
    ev_irqn = I2C1_EV_IRQn;
    er_irqn = I2C1_ER_IRQn;
    return;
  }
#endif
#ifdef I2C2
  if (instance == I2C2)
  {
    ev_irqn = I2C2_EV_IRQn;
    er_irqn = I2C2_ER_IRQn;
    return;
  }
#endif
#ifdef I2C3
  if (instance == I2C3)
  {
    ev_irqn = I2C3_EV_IRQn;
    er_irqn = I2C3_ER_IRQn;
    return;
  }
#endif
#ifdef I2C4
  if (instance == I2C4)
  {
    ev_irqn = I2C4_EV_IRQn;
    er_irqn = I2C4_ER_IRQn;
    return;
  }
#endif
#ifdef I2C5
  if (instance == I2C5)
  {
    ev_irqn = I2C5_EV_IRQn;
    er_irqn = I2C5_ER_IRQn;
    return;
  }
#endif
#ifdef I2C6
  if (instance == I2C6)
  {
    ev_irqn = I2C6_EV_IRQn;
    er_irqn = I2C6_ER_IRQn;
    return;
  }
#endif
#ifdef I2C7
  if (instance == I2C7)
  {
    ev_irqn = I2C7_EV_IRQn;
    er_irqn = I2C7_ER_IRQn;
    return;
  }
#endif
#ifdef I2C8
  if (instance == I2C8)
  {
    ev_irqn = I2C8_EV_IRQn;
    er_irqn = I2C8_ER_IRQn;
    return;
  }
#endif
#endif
}

static IRQn_Type ResolveI2CEvIrqn(const I2C_TypeDef* instance)
{
  IRQn_Type ev_irqn = NonMaskableInt_IRQn;
  IRQn_Type er_irqn = NonMaskableInt_IRQn;
  ResolveI2CIrqns(instance, ev_irqn, er_irqn);
  return ev_irqn;
}

static IRQn_Type ResolveI2CErIrqn(const I2C_TypeDef* instance)
{
  IRQn_Type ev_irqn = NonMaskableInt_IRQn;
  IRQn_Type er_irqn = NonMaskableInt_IRQn;
  ResolveI2CIrqns(instance, ev_irqn, er_irqn);
  return er_irqn;
}

static inline uint32_t ReadNvicPreemptPriority(IRQn_Type irqn)
{
#if defined(SCB_AIRCR_PRIGROUP_Msk)
  uint32_t preempt = 0U;
  uint32_t sub = 0U;
  NVIC_DecodePriority(NVIC_GetPriority(irqn), NVIC_GetPriorityGrouping(), &preempt, &sub);
  return preempt;
#else
  return NVIC_GetPriority(irqn);
#endif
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

static void ClearDmaCallbacks(DMA_HandleTypeDef* hdma)
{
  if (hdma == nullptr)
  {
    return;
  }
  hdma->XferCpltCallback = nullptr;
  hdma->XferHalfCpltCallback = nullptr;
  hdma->XferErrorCallback = nullptr;
  hdma->XferAbortCallback = nullptr;
}

template <typename StateT>
static bool IsDmaAborting(StateT state)
{
  if constexpr (requires { StateT::HAL_DMA_STATE_ABORT; })
  {
    return state == StateT::HAL_DMA_STATE_ABORT;
  }
  UNUSED(state);
  return false;
}

#if defined(DMA_SxCR_EN)
static bool IsStreamDmaHandle(const DMA_HandleTypeDef* hdma)
{
  if (hdma == nullptr || hdma->Instance == nullptr)
  {
    return false;
  }
#if defined(IS_DMA_STREAM_INSTANCE)
  return IS_DMA_STREAM_INSTANCE(hdma->Instance) != 0U;
#else
  return true;
#endif
}

static bool IsDmaHardwareStopped(const DMA_HandleTypeDef* hdma)
{
  return (static_cast<const DMA_Stream_TypeDef*>(hdma->Instance)->CR & DMA_SxCR_EN) == 0U;
}

static void SettleStoppedDmaHandle(DMA_HandleTypeDef* hdma)
{
  auto* stream = static_cast<DMA_Stream_TypeDef*>(hdma->Instance);
  stream->CR &= ~(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_HT);
  stream->FCR &= ~(DMA_IT_FE);
  struct DmaBaseRegs
  {
    __IO uint32_t ISR;
    __IO uint32_t Reserved0;
    __IO uint32_t IFCR;
  };
  auto* regs =
      reinterpret_cast<DmaBaseRegs*>(static_cast<uintptr_t>(hdma->StreamBaseAddress));
  regs->IFCR = 0x3FUL << (hdma->StreamIndex & 0x1FU);
  hdma->ErrorCode = HAL_DMA_ERROR_NONE;
  hdma->State = HAL_DMA_STATE_READY;
  __HAL_UNLOCK(hdma);
}
#elif defined(DMA_CCR_EN) && defined(DMA_CCR_SUSP) && defined(DMA_CCR_RESET) && \
    defined(DMA_CSR_SUSPF)
static bool IsDmaHardwareStopped(const DMA_HandleTypeDef* hdma)
{
  return ((hdma->Instance->CCR & DMA_CCR_EN) == 0U) ||
         ((hdma->Instance->CSR & DMA_CSR_SUSPF) != 0U);
}

static bool NeedsGpdmaResettle(const DMA_HandleTypeDef* hdma)
{
  return hdma->Instance != nullptr &&
         (IsDmaAborting(hdma->State) ||
          (hdma->Instance->CCR & (DMA_CCR_SUSP | DMA_CCR_SUSPIE)) != 0U ||
          (hdma->Instance->CSR & DMA_CSR_SUSPF) != 0U);
}

static void SettleStoppedDmaHandle(DMA_HandleTypeDef* hdma)
{
  __HAL_DMA_DISABLE_IT(hdma, (DMA_IT_TC | DMA_IT_HT | DMA_IT_DTE | DMA_IT_ULE |
                              DMA_IT_USE | DMA_IT_SUSP | DMA_IT_TO));
  // CCR.RESET clears internal FSM, FIFO, EN, and SUSP (handles both SUSPF == 1
  // normal suspend and ST CDM0066217 where EN was already 0 before Abort_IT).
  hdma->Instance->CCR |= DMA_CCR_RESET;
  __HAL_DMA_CLEAR_FLAG(hdma, (DMA_FLAG_TC | DMA_FLAG_HT | DMA_FLAG_DTE | DMA_FLAG_ULE |
                              DMA_FLAG_USE | DMA_FLAG_SUSP | DMA_FLAG_TO));
  hdma->ErrorCode = HAL_DMA_ERROR_NONE;
  hdma->State = HAL_DMA_STATE_READY;
#if defined(DMA_LINKEDLIST)
  if ((hdma->Mode & DMA_LINKEDLIST) == DMA_LINKEDLIST)
  {
    if (hdma->LinkedListQueue != nullptr)
    {
      hdma->LinkedListQueue->State = HAL_DMA_QUEUE_STATE_READY;
    }
    hdma->Instance->CBR1 = 0U;
  }
#endif
  __HAL_UNLOCK(hdma);
}
#endif

static void AbortDmaTransfer(DMA_HandleTypeDef* hdma, bool in_isr)
{
  if (hdma == nullptr)
  {
    return;
  }
  if (in_isr)
  {
    (void)HAL_DMA_Abort_IT(hdma);
#if defined(DMA_SxCR_EN) || (defined(DMA_CCR_EN) && defined(DMA_CCR_SUSP) && \
                             defined(DMA_CCR_RESET) && defined(DMA_CSR_SUSPF))
    constexpr uint32_t MAX_DMA_DISABLE_POLLS = 512U;
#endif
#if defined(DMA_SxCR_EN)
    if (IsDmaAborting(hdma->State) && IsStreamDmaHandle(hdma))
    {
      // ResetI2CPeripheral already cut I2C DRQ; poll briefly for hardware EN == 0 so
      // Stream DMA (F2/F4/F7/H7) handles settle synchronously without calling
      // HAL_GetTick() in ISR.
      bool stopped = IsDmaHardwareStopped(hdma);
      for (uint32_t i = 0U; !stopped && i < MAX_DMA_DISABLE_POLLS; ++i)
      {
        stopped = IsDmaHardwareStopped(hdma);
      }
      if (stopped)
      {
        HAL_DMA_IRQHandler(hdma);
        if (IsDmaAborting(hdma->State))
        {
          SettleStoppedDmaHandle(hdma);
        }
      }
    }
#elif defined(DMA_CCR_EN) && defined(DMA_CCR_SUSP) && defined(DMA_CCR_RESET) && \
    defined(DMA_CSR_SUSPF)
    if (NeedsGpdmaResettle(hdma))
    {
      // ResetI2CPeripheral already cut I2C DRQ; poll briefly for EN == 0 or SUSPF != 0
      // and reset directly so GPDMA settles synchronously without hitting CDM0066217
      // inside HAL_DMA_IRQHandler() and clears SUSP/SUSPIE after HAL-initiated aborts.
      bool stopped = IsDmaHardwareStopped(hdma);
      for (uint32_t i = 0U; !stopped && i < MAX_DMA_DISABLE_POLLS; ++i)
      {
        stopped = IsDmaHardwareStopped(hdma);
      }
      if (stopped)
      {
        SettleStoppedDmaHandle(hdma);
      }
    }
#endif
  }
  else
  {
    (void)HAL_DMA_Abort(hdma);
#if defined(DMA_CCR_EN) && defined(DMA_CCR_SUSP) && defined(DMA_CCR_RESET) && \
    defined(DMA_CSR_SUSPF)
    if (NeedsGpdmaResettle(hdma) && IsDmaHardwareStopped(hdma))
    {
      SettleStoppedDmaHandle(hdma);
    }
#endif
  }
}

static void RecoverPhysicalTransfer(STM32I2C* i2c, bool in_isr)
{
  DEV_ASSERT(i2c != nullptr);

  auto* hi2c = i2c->i2c_handle_;
  const I2CFilterState filter_state = CaptureI2CFilterState(hi2c);
  i2c->recovering_ = true;

  // Clear DMA callbacks and silence the I2C peripheral before aborting DMA so late
  // stream IRQs cannot fire stale HAL callbacks or re-trigger peripheral DRQs.
  ClearDmaCallbacks(hi2c->hdmarx);
  ClearDmaCallbacks(hi2c->hdmatx);

  // Reset only the I2C peripheral so GPIO/NVIC and the selected RCC kernel
  // clock source survive timeout recovery. Fall back to the legacy HAL
  // DeInit path only on families without an RCC peripheral-reset primitive.
  if (!ResetI2CPeripheral(hi2c->Instance))
  {
    (void)HAL_I2C_DeInit(hi2c);
  }
  AbortDmaTransfer(hi2c->hdmarx, in_isr);
  AbortDmaTransfer(hi2c->hdmatx, in_isr);

  // HAL_I2C_Init only unlocks when State == HAL_I2C_STATE_RESET; reset Lock explicitly
  // because ResetI2CPeripheral bypasses HAL_I2C_DeInit.
  hi2c->Lock = HAL_UNLOCKED;
  if (HAL_I2C_Init(hi2c) == HAL_OK)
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

template <typename HandlePtr>
static uint32_t ReadHandleClockSpeed(HandlePtr handle)
{
  if (handle == nullptr)
  {
    return 0U;
  }
  if constexpr (STM32I2C::HasClockSpeed<HandlePtr>::value)
  {
#if defined(I2C_CCR_CCR) && defined(HAL_RCC_MODULE_ENABLED)
    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    if (pclk1 != 0U && handle->Instance != nullptr)
    {
      const uint32_t ccr_reg = handle->Instance->CCR;
      uint32_t ccr = ccr_reg & I2C_CCR_CCR;
      uint32_t factor = 2U;
      if (ccr != 0U)
      {
#if defined(I2C_CCR_FS) && defined(I2C_CCR_DUTY)
        if ((ccr_reg & I2C_CCR_FS) != 0U)
        {
          factor = ((ccr_reg & I2C_CCR_DUTY) != 0U) ? 25U : 3U;
        }
#endif
      }
      else if (handle->Init.ClockSpeed != 0U)
      {
        const uint32_t target = handle->Init.ClockSpeed;
#if defined(I2C_DUTYCYCLE_16_9)
        factor = (target <= 100000U)
                     ? 2U
                     : (handle->Init.DutyCycle == I2C_DUTYCYCLE_16_9 ? 25U : 3U);
#else
        factor = (target <= 100000U) ? 2U : 3U;
#endif
        ccr = ((pclk1 - 1U) / (target * factor)) + 1U;
        if (target <= 100000U && ccr < 4U)
        {
          ccr = 4U;
        }
        ccr &= I2C_CCR_CCR;
      }
      if (ccr != 0U)
      {
        const uint32_t actual = pclk1 / (factor * ccr);
        return (actual > 0U) ? actual : 1U;
      }
    }
#endif
    return handle->Init.ClockSpeed;
  }
  else if constexpr (STM32I2C::HasTiming<HandlePtr>::value)
  {
    const uint32_t timing = handle->Init.Timing;
    const uint32_t i2c_clk =
        (handle->Instance != nullptr) ? GetI2CClock(handle->Instance) : 0U;
    if (timing != 0U && i2c_clk != 0U)
    {
      const I2CFilterState filter = CaptureI2CFilterState(handle);
      const uint64_t presc = ((timing >> 28U) & 0xFU) + 1ULL;
      const uint64_t scll = (timing & 0xFFU) + 1ULL;
      const uint64_t sclh = ((timing >> 8U) & 0xFFU) + 1ULL;
      const uint64_t cycles =
          presc * (scll + sclh) + 2ULL * (2ULL + filter.digital_filter);
      const uint64_t raw_hz = static_cast<uint64_t>(i2c_clk) / cycles;
      // Include worst-case analog filter (2 * 260 ns) and I2C mode rise+fall edge budget
      // (1300 ns Sm, 600 ns Fm, 240 ns Fm+) matching stm32_i2c_timing.hpp.
      const uint64_t cycles_ns =
          (cycles * 1000000000ULL + static_cast<uint64_t>(i2c_clk) - 1ULL) /
          static_cast<uint64_t>(i2c_clk);
      const uint64_t af_ns = filter.analog_filter ? 520ULL : 0ULL;
      const uint64_t edge_ns =
          (raw_hz <= 120000ULL) ? 1300ULL : ((raw_hz <= 500000ULL) ? 600ULL : 240ULL);
      const uint64_t period_ns = cycles_ns + af_ns + edge_ns;
      return static_cast<uint32_t>(std::max<uint64_t>(1ULL, 1000000000ULL / period_ns));
    }
    return 0U;
  }
  else
  {
    return 0U;
  }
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
      buff_(buff),
      watchdog_(&STM32I2C::OnTimeoutCheck, &STM32I2C::OnTimeoutDone, this),
      ev_irqn_(hi2c == nullptr ? NonMaskableInt_IRQn : ResolveI2CEvIrqn(hi2c->Instance))
{
  STM32I2CRequireWrap();
  REQUIRE(DriverAsyncCondition::HasTickSource());
  ASSERT(i2c_handle_ != nullptr);
  ASSERT(id_ != STM32_I2C_ID_ERROR);
  ASSERT(id_ < STM32_I2C_NUMBER);
  REQUIRE(ev_irqn_ != NonMaskableInt_IRQn);
  REQUIRE(NVIC_GetEnableIRQ(ev_irqn_) != 0U);
  const IRQn_Type er_irqn = ResolveI2CErIrqn(i2c_handle_->Instance);
  REQUIRE(er_irqn != NonMaskableInt_IRQn);
  if (er_irqn != ev_irqn_)
  {
    REQUIRE(NVIC_GetEnableIRQ(er_irqn) != 0U);
  }
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (hi2c->hdmarx != nullptr || hi2c->hdmatx != nullptr)
  {
    ASSERT(IsCacheAlignedSpan(buff_));
  }
#endif
  const uint32_t init_speed = ReadHandleClockSpeed(i2c_handle_);
  if (init_speed > 0U)
  {
    clock_speed_hz_ = init_speed;
  }
  map[id_] = this;
}

bool STM32I2C::OnTimeoutCheck(void* arg)
{
  auto* self = static_cast<STM32I2C*>(arg);
  STM32PrimaskGuard guard;
  return !self->transfer_started_ || self->active_gen_ == 0U ||
         self->active_gen_ != self->watchdog_armed_gen_;
}

void STM32I2C::OnTimeoutDone(void* arg, ErrorCode ec)
{
  auto* self = static_cast<STM32I2C*>(arg);
  if (self == nullptr)
  {
    return;
  }

  bool pend_irq = false;
  IRQn_Type ev_irqn = NonMaskableInt_IRQn;
  {
    STM32PrimaskGuard guard;
    ev_irqn = self->ev_irqn_;
    const uint32_t finished_gen = self->watchdog_armed_gen_;
    self->watchdog_armed_gen_ = 0U;

    if (ec == ErrorCode::TIMEOUT && finished_gen != 0U && self->transfer_started_ &&
        self->active_gen_ == finished_gen)
    {
      self->watchdog_timeout_gen_ = finished_gen;
      pend_irq = true;
    }
    else if (self->transfer_started_ && self->active_gen_ != 0U)
    {
      const uint32_t elapsed_ms = ReadNowMs() - self->watchdog_start_ms_;
      if (elapsed_ms >= self->watchdog_budget_ms_)
      {
        self->watchdog_timeout_gen_ = self->active_gen_;
        pend_irq = true;
      }
      else if (self->watchdog_.Start(0U, self->watchdog_budget_ms_ - elapsed_ms) ==
               ErrorCode::OK)
      {
        self->watchdog_armed_gen_ = self->active_gen_;
      }
      else
      {
        self->watchdog_timeout_gen_ = self->active_gen_;
        pend_irq = true;
      }
    }
  }

  if (pend_irq)
  {
    __DMB();
    NVIC_SetPendingIRQ(ev_irqn);
  }
}

uint32_t STM32I2C::PrepareTransfer(size_t wire_bytes, SeqPhase phase, uint16_t seq_addr,
                                   bool dma_read, RawData read_buff, Callback callback)
{
  STM32PrimaskGuard guard;
  do
  {
    ++gen_counter_;
  } while (gen_counter_ == 0U || gen_counter_ == watchdog_armed_gen_ ||
           gen_counter_ == watchdog_timeout_gen_);
  const uint32_t gen = gen_counter_;
  active_gen_ = gen;
  transfer_started_ = false;
  watchdog_timeout_gen_ = 0U;
  watchdog_budget_ms_ = ComputeAsyncTimeoutMs(wire_bytes, clock_speed_hz_);
  watchdog_start_ms_ = ReadNowMs();
  seq_phase_ = phase;
  seq_addr_ = seq_addr;
  dma_read_ = dma_read;
  read_buff_ = read_buff;
  completion_ = callback;
  transfer_active_ = true;
  return gen;
}

ErrorCode STM32I2C::CompleteTransferStart(uint32_t gen, HAL_StatusTypeDef status,
                                          bool in_isr)
{
  if (status == HAL_OK)
  {
    STM32PrimaskGuard guard;
    if (active_gen_ == gen)
    {
      transfer_started_ = true;
      watchdog_start_ms_ = ReadNowMs();
      if (watchdog_armed_gen_ == 0U &&
          watchdog_.Start(0U, watchdog_budget_ms_) == ErrorCode::OK)
      {
        watchdog_armed_gen_ = gen;
      }
    }
    return ErrorCode::OK;
  }

  ErrorCode error = ErrorCode::FAILED;
  bool need_recover = false;
  {
    STM32PrimaskGuard guard;
    error = MapHalStartFailure(i2c_handle_, status);
    if (active_gen_ != gen)
    {
      return error;
    }
    active_gen_ = 0U;
    transfer_started_ = false;
    watchdog_timeout_gen_ = 0U;
    seq_phase_ = SeqPhase::NONE;
    seq_addr_ = 0U;
    completion_ = {};
    dma_read_ = false;
    read_buff_ = {};
    need_recover = (status != HAL_BUSY || i2c_handle_->State != HAL_I2C_STATE_READY);
    recovering_ = need_recover;
    transfer_active_ = need_recover;
  }

  if (need_recover)
  {
    RecoverPhysicalTransfer(this, in_isr);
    STM32PrimaskGuard guard;
    recovering_ = false;
    transfer_active_ = false;
  }
  return error;
}

void STM32I2C::HandleWrappedIrq(I2C_HandleTypeDef* hi2c,
                                void (*real_handler)(I2C_HandleTypeDef*))
{
  uint32_t retire_gen = 0U;
  {
    STM32PrimaskGuard guard;
    if (irq_nesting_ == 0U && watchdog_timeout_gen_ != 0U &&
        watchdog_timeout_gen_ == active_gen_)
    {
      retire_gen = active_gen_;
    }
    else
    {
      ++irq_nesting_;
    }
  }
  if (retire_gen != 0U)
  {
    // Retire timed-out transfers in peripheral IRQ context outside PRIMASK guard.
    FinishTransfer(true, ErrorCode::TIMEOUT, retire_gen);
    return;
  }

  real_handler(hi2c);

  uint32_t retire_timeout_gen = 0U;
  {
    STM32PrimaskGuard guard;
    --irq_nesting_;
    if (irq_nesting_ == 0U && watchdog_timeout_gen_ != 0U &&
        watchdog_timeout_gen_ == active_gen_)
    {
      retire_timeout_gen = active_gen_;
    }
  }
  if (retire_timeout_gen != 0U)
  {
    FinishTransfer(true, ErrorCode::TIMEOUT, retire_timeout_gen);
  }
}

void STM32I2C::VerifyDmaIrqPriority() const
{
  const uint32_t ipsr = __get_IPSR();
  if (ipsr < 16U || i2c_handle_ == nullptr || i2c_handle_->Instance == nullptr)
  {
    return;
  }
  const auto active_irq = static_cast<IRQn_Type>(static_cast<int32_t>(ipsr) - 16);
  const IRQn_Type er_irqn = ResolveI2CErIrqn(i2c_handle_->Instance);
  const uint32_t active_preempt = ReadNvicPreemptPriority(active_irq);
  const bool has_dma = (i2c_handle_->hdmarx != nullptr || i2c_handle_->hdmatx != nullptr);
  // Enforce equal NVIC preemption priority across DMA, I2C EV, and enabled I2C ER
  // IRQs so none can preempt an in-flight HAL completion or error-abort recovery path.
  if (active_irq != ev_irqn_ && (has_dma || active_irq != er_irqn))
  {
    REQUIRE_FROM_CALLBACK(active_preempt == ReadNvicPreemptPriority(ev_irqn_), true);
  }
  if (has_dma && active_irq != er_irqn && er_irqn != NonMaskableInt_IRQn &&
      er_irqn != ev_irqn_ && NVIC_GetEnableIRQ(er_irqn) != 0U)
  {
    REQUIRE_FROM_CALLBACK(active_preempt == ReadNvicPreemptPriority(er_irqn), true);
  }
}

void STM32I2C::DispatchWrappedIrq(I2C_HandleTypeDef* hi2c,
                                  void (*real_handler)(I2C_HandleTypeDef*))
{
  auto* i2c = FindI2C(hi2c);
  if (i2c != nullptr)
  {
    i2c->HandleWrappedIrq(hi2c, real_handler);
    return;
  }
  real_handler(hi2c);
}

bool STM32I2C::IsControllerBusy() const
{
  auto is_dma_busy = [](const DMA_HandleTypeDef* hdma) -> bool
  {
    return (hdma != nullptr) &&
           (hdma->State == HAL_DMA_STATE_BUSY || IsDmaAborting(hdma->State));
  };
  if (recovering_ || transfer_active_ || seq_phase_ != SeqPhase::NONE ||
      i2c_handle_->State != HAL_I2C_STATE_READY || i2c_handle_->Lock == HAL_LOCKED ||
      is_dma_busy(i2c_handle_->hdmarx) || is_dma_busy(i2c_handle_->hdmatx))
  {
    return true;
  }
  if (__HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) == RESET)
  {
    return false;
  }
#if defined(I2C_CR1_STOP)
  // Wait briefly only for our own in-flight CR1.STOP tail (2..15 us); return BUSY
  // immediately when BUSY is set without STOP (external master or stuck bus).
  if ((i2c_handle_->Instance->CR1 & I2C_CR1_STOP) == 0U)
  {
    return true;
  }
  constexpr uint32_t STOP_TAIL_TIMEOUT_US = 50U;
  constexpr uint32_t MAX_FALLBACK_SPINS = 4000U;
  const bool has_timebase = Timebase::IsReady();
  const auto begin = has_timebase ? Timebase::GetMicroseconds() : MicrosecondTimestamp{};
  for (uint32_t spins = 0U; spins < MAX_FALLBACK_SPINS; ++spins)
  {
    if ((i2c_handle_->Instance->CR1 & I2C_CR1_STOP) == 0U &&
        __HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) == RESET)
    {
      return false;
    }
    if (has_timebase &&
        (Timebase::GetMicroseconds() - begin).ToMicrosecond() >= STOP_TAIL_TIMEOUT_US)
    {
      return true;
    }
  }
  return (i2c_handle_->Instance->CR1 & I2C_CR1_STOP) != 0U ||
         __HAL_I2C_GET_FLAG(i2c_handle_, I2C_FLAG_BUSY) != RESET;
#else
  return true;
#endif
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
  const uint32_t gen = PrepareTransfer(1U + read_data.size_, SeqPhase::NONE, 0U, use_dma,
                                       read_data, callback);
  const HAL_StatusTypeDef status =
      use_dma ? HAL_I2C_Master_Receive_DMA(i2c_handle_, address, data,
                                           static_cast<uint16_t>(read_data.size_))
              : HAL_I2C_Master_Receive_IT(i2c_handle_, address, data,
                                          static_cast<uint16_t>(read_data.size_));
  return CompleteTransferStart(gen, status, in_isr);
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
  const uint32_t gen =
      PrepareTransfer(1U + total, SeqPhase::NONE, 0U, false, {}, callback);
  const HAL_StatusTypeDef status =
      use_dma ? HAL_I2C_Master_Transmit_DMA(i2c_handle_, address, data,
                                            static_cast<uint16_t>(total))
              : HAL_I2C_Master_Transmit_IT(i2c_handle_, address, data,
                                           static_cast<uint16_t>(total));
  return CompleteTransferStart(gen, status, in_isr);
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
  const uint32_t gen =
      PrepareTransfer(2U + write_data.size_ + read_data.size_,
                      SeqPhase::WRITE_THEN_READ_TX, address, rx_dma, read_data, callback);
  const HAL_StatusTypeDef status = HAL_I2C_Master_Seq_Transmit_IT(
      i2c_handle_, address,
      const_cast<uint8_t*>(static_cast<const uint8_t*>(write_data.addr_)),
      static_cast<uint16_t>(write_data.size_), I2C_FIRST_FRAME);
  return CompleteTransferStart(gen, status, in_isr);
}

void STM32I2C::HandleMasterTxComplete()
{
  bool retire = false;
  ErrorCode retire_err = ErrorCode::OK;
  uint32_t expected_gen = 0U;
  bool rx_dma = false;
  uint16_t seq_addr = 0U;
  RawData rx_target{};
  {
    STM32PrimaskGuard guard;
    if (recovering_ || !transfer_active_ || active_gen_ == 0U)
    {
      return;
    }
    expected_gen = active_gen_;
    if (watchdog_timeout_gen_ == active_gen_)
    {
      retire = true;
      retire_err = ErrorCode::TIMEOUT;
    }
    else
    {
      const ErrorCode status_err = MapHalCallbackStatus(i2c_handle_);
      if (seq_phase_ == SeqPhase::WRITE_THEN_READ_TX)
      {
        if (status_err != ErrorCode::OK)
        {
          retire = true;
          retire_err = status_err;
        }
        else
        {
          seq_phase_ = SeqPhase::WRITE_THEN_READ_RX;
          rx_dma = dma_read_;
          seq_addr = seq_addr_;
          rx_target = read_buff_;
        }
      }
      else if (seq_phase_ == SeqPhase::NONE)
      {
        retire = true;
        retire_err = status_err;
      }
      else
      {
        if (watchdog_armed_gen_ == 0U && active_gen_ != 0U)
        {
          const uint32_t elapsed_ms = ReadNowMs() - watchdog_start_ms_;
          const uint32_t rem = (elapsed_ms < watchdog_budget_ms_)
                                   ? (watchdog_budget_ms_ - elapsed_ms)
                                   : 1U;
          if (watchdog_.Start(0U, rem) == ErrorCode::OK)
          {
            watchdog_armed_gen_ = active_gen_;
          }
        }
        return;
      }
    }
  }

  if (retire)
  {
    FinishTransfer(true, retire_err, expected_gen);
    return;
  }

  uint8_t* rx_ptr = rx_dma ? static_cast<uint8_t*>(buff_.addr_)
                           : static_cast<uint8_t*>(rx_target.addr_);
  if (rx_dma)
  {
    STM32_InvalidateDCacheByAddr(rx_ptr, rx_target.size_);
  }
  const HAL_StatusTypeDef status =
      rx_dma ? HAL_I2C_Master_Seq_Receive_DMA(i2c_handle_, seq_addr, rx_ptr,
                                              static_cast<uint16_t>(rx_target.size_),
                                              I2C_LAST_FRAME)
             : HAL_I2C_Master_Seq_Receive_IT(i2c_handle_, seq_addr, rx_ptr,
                                             static_cast<uint16_t>(rx_target.size_),
                                             I2C_LAST_FRAME);
  if (status != HAL_OK)
  {
    FinishTransfer(true, MapHalStartFailure(i2c_handle_, status), expected_gen);
  }
}

void STM32I2C::FinishTransfer(bool in_isr, ErrorCode result, uint32_t expected_gen)
{
  Callback callback;
  RawData read_buff{};
  bool dma_read = false;
  {
    STM32PrimaskGuard guard;
    if (recovering_ || !transfer_active_ || active_gen_ == 0U ||
        (expected_gen != 0U && active_gen_ != expected_gen))
    {
      return;
    }
    if (result == ErrorCode::OK && watchdog_timeout_gen_ == active_gen_)
    {
      result = ErrorCode::TIMEOUT;
    }
    active_gen_ = 0U;
    transfer_started_ = false;
    watchdog_timeout_gen_ = 0U;
    seq_phase_ = SeqPhase::NONE;
    seq_addr_ = 0U;
    callback = completion_;
    completion_ = {};
    read_buff = read_buff_;
    dma_read = dma_read_;
    read_buff_ = {};
    dma_read_ = false;
    recovering_ = (result != ErrorCode::OK);
    transfer_active_ = true;
  }

  if (result != ErrorCode::OK)
  {
    RecoverPhysicalTransfer(this, in_isr);
  }
  else if (dma_read && read_buff.size_)
  {
    STM32_InvalidateDCacheByAddr(buff_.addr_, read_buff.size_);
    if (read_buff.addr_ != buff_.addr_)
    {
      Memory::FastCopy(read_buff.addr_, buff_.addr_, read_buff.size_);
    }
  }

  {
    STM32PrimaskGuard guard;
    recovering_ = false;
    transfer_active_ = false;
  }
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
  const uint32_t effective_speed = ReadHandleClockSpeed(i2c_handle_);
  clock_speed_hz_ = (effective_speed > 0U) ? effective_speed : config.clock_speed;
  return ErrorCode::OK;
}

extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    i2c->VerifyDmaIrqPriority();
    i2c->FinishTransfer(true, MapHalCallbackStatus(hi2c));
  }
}

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    i2c->VerifyDmaIrqPriority();
    i2c->HandleMasterTxComplete();
  }
}

// NOLINTBEGIN(bugprone-reserved-identifier,readability-identifier-naming)
extern "C" void libxr_stm32_i2c_irq_dispatch(I2C_HandleTypeDef* hi2c,
                                             void (*real_handler)(I2C_HandleTypeDef*))
{
  STM32I2C::DispatchWrappedIrq(hi2c, real_handler);
}
// NOLINTEND(bugprone-reserved-identifier,readability-identifier-naming)

extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef* hi2c)
{
  auto* i2c = FindI2C(hi2c);
  if (i2c)
  {
    i2c->VerifyDmaIrqPriority();
    const uint32_t err = HAL_I2C_GetError(hi2c);
    i2c->FinishTransfer(true, MapHalErrorCode(err));
  }
}

#endif
