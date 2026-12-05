#include "stm32_uart.hpp"

#include <algorithm>

#include "stm32_dcache.hpp"
#ifdef HAL_UART_MODULE_ENABLED

using namespace LibXR;

namespace
{

bool Stm32DataBitsSupported(const UART::Configuration& config)
{
  if (config.parity == UART::Parity::NO_PARITY)
  {
    return config.data_bits == 8U;
  }

  return (config.parity == UART::Parity::EVEN || config.parity == UART::Parity::ODD) &&
         (config.data_bits == 7U || config.data_bits == 8U);
}

bool Stm32StopBitsSupported(const UART::Configuration& config)
{
  return config.stop_bits == 1U || config.stop_bits == 2U;
}

}  // namespace

STM32UART* STM32UART::map[STM32_UART_NUMBER] = {nullptr};

stm32_uart_id_t stm32_uart_get_id(USART_TypeDef* addr)
{
  if (addr == nullptr)
  {  // NOLINT
    return stm32_uart_id_t::STM32_UART_ID_ERROR;
  }
#ifdef USART1
  else if (addr == USART1)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART1;
  }
#endif
#ifdef USART2
  else if (addr == USART2)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART2;
  }
#endif
#ifdef USART3
  else if (addr == USART3)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART3;
  }
#endif
#ifdef USART4
  else if (addr == USART4)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART4;
  }
#endif
#ifdef USART5
  else if (addr == USART5)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART5;
  }
#endif
#ifdef USART6
  else if (addr == USART6)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART6;
  }
#endif
#ifdef USART7
  else if (addr == USART7)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART7;
  }
#endif
#ifdef USART8
  else if (addr == USART8)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART8;
  }
#endif
#ifdef USART9
  else if (addr == USART9)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART9;
  }
#endif
#ifdef USART10
  else if (addr == USART10)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART10;
  }
#endif
#ifdef USART11
  else if (addr == USART11)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART11;
  }
#endif
#ifdef USART12
  else if (addr == USART12)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART12;
  }
#endif
#ifdef USART13
  else if (addr == USART13)  // NOLINT
  {
    return stm32_uart_id_t::STM32_USART13;
  }
#endif
#ifdef UART1
  else if (addr == UART1)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART1;
  }
#endif
#ifdef UART2
  else if (addr == UART2)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART2;
  }
#endif
#ifdef UART3
  else if (addr == UART3)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART3;
  }
#endif
#ifdef UART4
  else if (addr == UART4)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART4;
  }
#endif
#ifdef UART5
  else if (addr == UART5)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART5;
  }
#endif
#ifdef UART6
  else if (addr == UART6)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART6;
  }
#endif
#ifdef UART7
  else if (addr == UART7)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART7;
  }
#endif
#ifdef UART8
  else if (addr == UART8)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART8;
  }
#endif
#ifdef UART9
  else if (addr == UART9)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART9;
  }
#endif
#ifdef UART10
  else if (addr == UART10)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART10;
  }
#endif
#ifdef UART11
  else if (addr == UART11)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART11;
  }
#endif
#ifdef UART12
  else if (addr == UART12)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART12;
  }
#endif
#ifdef UART13
  else if (addr == UART13)  // NOLINT
  {
    return stm32_uart_id_t::STM32_UART13;
  }
#endif
#ifdef LPUART1
  else if (addr == LPUART1)  // NOLINT
  {
    return stm32_uart_id_t::STM32_LPUART1;
  }
#endif
#ifdef LPUART2
  else if (addr == LPUART2)  // NOLINT
  {
    return stm32_uart_id_t::STM32_LPUART2;
  }
#endif
#ifdef LPUART3
  else if (addr == LPUART3)  // NOLINT
  {
    return stm32_uart_id_t::STM32_LPUART3;
  }
#endif
  else
  {
    return stm32_uart_id_t::STM32_UART_ID_ERROR;
  }
}

IRQn_Type stm32_uart_get_irq(USART_TypeDef* addr)
{
  if (addr == nullptr)
  {
    return NonMaskableInt_IRQn;
  }

#if defined(STM32C0)
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
#ifdef USART2
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
#endif
#if defined(USART3) || defined(USART4)
#ifdef USART3
  if (addr == USART3)
  {
    return USART3_4_IRQn;
  }
#endif
#ifdef USART4
  if (addr == USART4)
  {
    return USART3_4_IRQn;
  }
#endif
#endif

#elif defined(STM32F0)
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
#ifdef USART2
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
#endif
#if defined(STM32F030xC)
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6)
  {
    return USART3_6_IRQn;
  }
#elif defined(STM32F091xC) || defined(STM32F098xx)
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6 ||
      addr == USART7 || addr == USART8)
  {
    return USART3_8_IRQn;
  }
#elif defined(STM32F070xB) || defined(STM32F071xB) || defined(STM32F072xB) || \
    defined(STM32F078xx)
  if (addr == USART3 || addr == USART4)
  {
    return USART3_4_IRQn;
  }
#endif

#elif defined(STM32G0)
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
#if defined(STM32G0B1xx) || defined(STM32G0C1xx)
  if (addr == USART2 || addr == LPUART2)
  {
    return USART2_LPUART2_IRQn;
  }
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6 ||
      addr == LPUART1)
  {
    return USART3_4_5_6_LPUART1_IRQn;
  }
#elif defined(STM32G0B0xx)
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
  if (addr == USART3 || addr == USART4 || addr == USART5 || addr == USART6)
  {
    return USART3_4_5_6_IRQn;
  }
#elif defined(STM32G071xx) || defined(STM32G081xx)
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
  if (addr == USART3 || addr == USART4 || addr == LPUART1)
  {
    return USART3_4_LPUART1_IRQn;
  }
#elif defined(STM32G070xx)
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
  if (addr == USART3 || addr == USART4)
  {
    return USART3_4_IRQn;
  }
#else
#ifdef USART2
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
#endif
#ifdef LPUART1
  if (addr == LPUART1)
  {
    return LPUART1_IRQn;
  }
#endif
#endif

#elif defined(STM32L0)
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
#ifdef USART2
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
#endif
#if defined(USART4) || defined(USART5)
#ifdef USART4
  if (addr == USART4)
  {
    return USART4_5_IRQn;
  }
#endif
#ifdef USART5
  if (addr == USART5)
  {
    return USART4_5_IRQn;
  }
#endif
#endif
#ifdef LPUART1
  if (addr == LPUART1)
  {
#if defined(STM32L021xx) || defined(STM32L041xx) || defined(STM32L081xx)
    return AES_LPUART1_IRQn;
#elif defined(STM32L052xx) || defined(STM32L053xx) || defined(STM32L072xx) || \
    defined(STM32L073xx)
    return RNG_LPUART1_IRQn;
#elif defined(STM32L062xx) || defined(STM32L063xx) || defined(STM32L082xx) || \
    defined(STM32L083xx)
    return AES_RNG_LPUART1_IRQn;
#else
    return LPUART1_IRQn;
#endif
  }
#endif

#elif defined(STM32U0)
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
  if (addr == USART2 || addr == LPUART2)
  {
    return USART2_LPUART2_IRQn;
  }
  if (addr == USART3 || addr == LPUART1)
  {
    return USART3_LPUART1_IRQn;
  }
#if defined(STM32U031xx)
  if (addr == USART4)
  {
    return USART4_IRQn;
  }
#else
  if (addr == USART4 || addr == LPUART3)
  {
    return USART4_LPUART3_IRQn;
  }
#endif

#else
#ifdef USART1
  if (addr == USART1)
  {
    return USART1_IRQn;
  }
#endif
#ifdef USART2
  if (addr == USART2)
  {
    return USART2_IRQn;
  }
#endif
#ifdef USART3
  if (addr == USART3)
  {
    return USART3_IRQn;
  }
#endif
#ifdef USART4
  if (addr == USART4)
  {
    return USART4_IRQn;
  }
#endif
#ifdef USART5
  if (addr == USART5)
  {
    return USART5_IRQn;
  }
#endif
#ifdef USART6
  if (addr == USART6)
  {
    return USART6_IRQn;
  }
#endif
#ifdef USART7
  if (addr == USART7)
  {
    return USART7_IRQn;
  }
#endif
#ifdef USART8
  if (addr == USART8)
  {
    return USART8_IRQn;
  }
#endif
#ifdef USART9
  if (addr == USART9)
  {
    return USART9_IRQn;
  }
#endif
#ifdef USART10
  if (addr == USART10)
  {
    return USART10_IRQn;
  }
#endif
#ifdef USART11
  if (addr == USART11)
  {
    return USART11_IRQn;
  }
#endif
#ifdef USART12
  if (addr == USART12)
  {
    return USART12_IRQn;
  }
#endif
#ifdef USART13
  if (addr == USART13)
  {
    return USART13_IRQn;
  }
#endif
#ifdef UART1
  if (addr == UART1)
  {
    return UART1_IRQn;
  }
#endif
#ifdef UART2
  if (addr == UART2)
  {
    return UART2_IRQn;
  }
#endif
#ifdef UART3
  if (addr == UART3)
  {
    return UART3_IRQn;
  }
#endif
#ifdef UART4
  if (addr == UART4)
  {
    return UART4_IRQn;
  }
#endif
#ifdef UART5
  if (addr == UART5)
  {
    return UART5_IRQn;
  }
#endif
#ifdef UART6
  if (addr == UART6)
  {
    return UART6_IRQn;
  }
#endif
#ifdef UART7
  if (addr == UART7)
  {
    return UART7_IRQn;
  }
#endif
#ifdef UART8
  if (addr == UART8)
  {
    return UART8_IRQn;
  }
#endif
#ifdef UART9
  if (addr == UART9)
  {
    return UART9_IRQn;
  }
#endif
#ifdef UART10
  if (addr == UART10)
  {
    return UART10_IRQn;
  }
#endif
#ifdef UART11
  if (addr == UART11)
  {
    return UART11_IRQn;
  }
#endif
#ifdef UART12
  if (addr == UART12)
  {
    return UART12_IRQn;
  }
#endif
#ifdef UART13
  if (addr == UART13)
  {
    return UART13_IRQn;
  }
#endif
#ifdef LPUART1
  if (addr == LPUART1)
  {
    return LPUART1_IRQn;
  }
#endif
#ifdef LPUART2
  if (addr == LPUART2)
  {
    return LPUART2_IRQn;
  }
#endif
#ifdef LPUART3
  if (addr == LPUART3)
  {
    return LPUART3_IRQn;
  }
#endif
#endif

  return NonMaskableInt_IRQn;
}

extern "C" void libxr_stm32_uart_irq_dispatch(UART_HandleTypeDef* huart,
                                              void (*real_handler)(UART_HandleTypeDef*))
{
  if (huart == nullptr)
  {
    return;
  }

  const auto id = stm32_uart_get_id(huart->Instance);
  STM32UART* const uart = (id != STM32_UART_ID_ERROR) ? STM32UART::map[id] : nullptr;
  if (uart == nullptr)
  {
    real_handler(huart);
    return;
  }

  uart->HandleWrappedIrq(huart, real_handler);
}

void STM32UART::PostEvent(uint32_t events) noexcept
{
  DEV_ASSERT((events != 0U) && ((events & IN_HAL_IRQ_BIT) == 0U));
  const uint32_t prev = pending_events_.fetch_or(events, std::memory_order_release);
  if ((prev & IN_HAL_IRQ_BIT) == 0U)
  {
    NVIC_SetPendingIRQ(irqn_);
  }
}

void STM32UART::HandleWrappedIrq(UART_HandleTypeDef* huart,
                                 void (*real_handler)(UART_HandleTypeDef*))
{
  // 单核 STM32 下本中断不会自我抢占；先置位 IN_HAL_IRQ_BIT 使 HAL 回调及更高
  // 优先级中断只登记事件位而不重复 pend，退出前排空并清零 IN_HAL_IRQ_BIT。
  // On single-core STM32 this IRQ cannot preempt itself; setting IN_HAL_IRQ_BIT lets
  // HAL callbacks and higher-priority ISRs record events without re-pending until drain
  // completes and releases IN_HAL_IRQ_BIT.
  pending_events_.fetch_or(IN_HAL_IRQ_BIT, std::memory_order_relaxed);
  real_handler(huart);

  while (true)
  {
    const uint32_t events =
        pending_events_.exchange(IN_HAL_IRQ_BIT, std::memory_order_acq_rel) &
        ~IN_HAL_IRQ_BIT;
    if (events != 0U)
    {
      HandleTxService(events, true);
      continue;
    }

    uint32_t expected = IN_HAL_IRQ_BIT;
    if (pending_events_.compare_exchange_strong(expected, 0U, std::memory_order_acq_rel,
                                                std::memory_order_relaxed))
    {
      break;
    }
  }
}

void STM32UART::WriteFun(WritePort& port, bool in_isr)
{
  UNUSED(in_isr);
  auto* uart = LibXR::ContainerOf(&port, &STM32UART::_write_port);
  uart->PostEvent(TX_EVENT_WRITE);
}

#if defined(LIBXR_STM32_UART_ASYNC_ACK)
bool STM32UART::ConfigAckCheck(void* arg)
{
  return static_cast<const STM32UART*>(arg)->IsConfigAckReady();
}

void STM32UART::ConfigAckDone(void* arg, ErrorCode result)
{
  auto* uart = static_cast<STM32UART*>(arg);
  uart->config_ack_result_ = result;
  uart->PostEvent(TX_EVENT_CONFIG_READY);
}

bool STM32UART::IsConfigAckReady() const
{
  uint32_t required = 0U;
  const uint32_t cr1 = uart_handle_->Instance->CR1;
#if defined(USART_ISR_TEACK)
  if ((cr1 & USART_CR1_TE) == USART_CR1_TE)
  {
    required |= USART_ISR_TEACK;
  }
#endif
#if defined(USART_ISR_REACK)
  if ((cr1 & USART_CR1_RE) == USART_CR1_RE)
  {
    required |= USART_ISR_REACK;
  }
#endif
  return (uart_handle_->Instance->ISR & required) == required;
}
#endif

void STM32UART::FinishConfigReload(bool in_isr)
{
  last_rx_pos_ = 0U;
  SetRxDMA(in_isr);
  if (config_state_.load(std::memory_order_acquire) == ConfigState::PUBLISHED)
  {
    config_state_.store(ConfigState::EMPTY, std::memory_order_release);
  }
}

void STM32UART::HandleTxService(uint32_t events, bool in_isr)
{
  if ((events & TX_EVENT_CONFIG) != 0U)
  {
    ConfigState state = config_state_.load(std::memory_order_acquire);
    if (state == ConfigState::RESERVED)
    {
      config_state_.store(ConfigState::PUBLISHED, std::memory_order_release);
    }
    else
    {
      DEV_ASSERT_FROM_CALLBACK(state == ConfigState::PUBLISHED, in_isr);
    }
  }

#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  if (config_ack_pending_)
  {
    if ((events & TX_EVENT_CONFIG_READY) == 0U)
    {
      return;
    }
    REQUIRE_FROM_CALLBACK(config_ack_result_ == ErrorCode::OK, in_isr);
    config_ack_pending_ = false;
    FinishConfigReload(in_isr);
  }
  else
#endif
      if (abort_pending_)
  {
#if defined(LIBXR_STM32_UART_GPDMA)
    // HAL 自有的 RX 中止通过错误回调通知，因此按硬件状态判断是否全部停止。
    // HAL-owned RX aborts notify through the error callback; check actual stop state.
    if (!gpdma_adapter_.AllStopsComplete())
    {
      return;
    }
    abort_pending_ = false;
    events |= TX_EVENT_ABORT;
    [[maybe_unused]] const auto uart_abort_result = HAL_UART_Abort(uart_handle_);
    REQUIRE_FROM_CALLBACK(uart_abort_result == HAL_OK, in_isr);
    if (uart_handle_->hdmatx != nullptr)
    {
      STM32GpdmaUartAdapter::FinalizeStopped(uart_handle_->hdmatx, in_isr);
    }
    if (uart_handle_->hdmarx != nullptr)
    {
      STM32GpdmaUartAdapter::FinalizeStopped(uart_handle_->hdmarx, in_isr);
    }
#else
    if ((events & TX_EVENT_ABORT) == 0U)
    {
      return;
    }
    abort_pending_ = false;
#endif
    HandleTxDone(in_isr);
    if (config_state_.load(std::memory_order_acquire) == ConfigState::PUBLISHED)
    {
      ApplyConfig(pending_config_, in_isr);
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
      if (config_ack_pending_)
      {
        return;
      }
#endif
      FinishConfigReload(in_isr);
    }
    else
    {
      last_rx_pos_ = 0U;
      SetRxDMA(in_isr);
    }
  }
  else if ((events & TX_EVENT_ERROR) != 0U)
  {
    // 中止可能同步完成，调用 HAL 前先记录等待状态。
    // Record the wait before calling HAL, which may complete the abort synchronously.
    abort_pending_ = true;
    BeginAbort(in_isr);
    return;
  }
  else if ((events & TX_EVENT_DONE) != 0U)
  {
    HandleTxDone(in_isr);
  }

  if ((events & TX_EVENT_RX_WORK) != 0U)
  {
    HandleRxData(in_isr);
  }

  if ((events & (TX_EVENT_CONFIG | TX_EVENT_DONE | TX_EVENT_ABORT)) != 0U)
  {
    TryApplyConfig(in_isr);
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
    if (abort_pending_ || config_ack_pending_)
#else
    if (abort_pending_)
#endif
    {
      return;
    }
  }

  uint32_t tx_wake_mask =
      TX_EVENT_WRITE | TX_EVENT_DONE | TX_EVENT_CONFIG | TX_EVENT_ABORT;
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  tx_wake_mask |= TX_EVENT_CONFIG_READY;
#endif
  if ((uart_handle_->Init.Mode & UART_MODE_TX) != 0U && (events & tx_wake_mask) != 0U &&
      config_state_.load(std::memory_order_acquire) == ConfigState::EMPTY)
  {
    FillTx(in_isr);
  }
}

void STM32UART::FillTx(bool in_isr)
{
  if (!tx_busy_)
  {
    if (dma_buff_tx_.HasPending())
    {
      if (config_state_.load(std::memory_order_acquire) != ConfigState::EMPTY)
      {
        return;
      }
      const size_t size = dma_buff_tx_.GetPendingLength();
      dma_buff_tx_.Switch();
      dma_buff_tx_.SetActiveLength(size);
      StartTxDma(in_isr);
    }
    else if (dma_buff_tx_.GetActiveLength() != 0U)
    {
      if (config_state_.load(std::memory_order_acquire) != ConfigState::EMPTY)
      {
        return;
      }
      StartTxDma(in_isr);
    }
    else
    {
      if (config_state_.load(std::memory_order_acquire) != ConfigState::EMPTY)
      {
        return;
      }

      size_t size = 0U;
      {
        auto queue = _write_port.GetWriteQueue(in_isr);
        if (queue.Empty())
        {
          return;
        }
        size = queue.AvailableSize();
        DEV_ASSERT_FROM_CALLBACK(size <= dma_buff_tx_.Size(), in_isr);
        queue.PopAll(dma_buff_tx_.ActiveBuffer());
        dma_buff_tx_.SetActiveLength(size);
      }

      if (config_state_.load(std::memory_order_acquire) != ConfigState::EMPTY)
      {
        return;
      }
      StartTxDma(in_isr);
    }
  }

  if (tx_busy_ && !dma_buff_tx_.HasPending() &&
      config_state_.load(std::memory_order_acquire) == ConfigState::EMPTY)
  {
    auto queue = _write_port.GetWriteQueue(in_isr);
    if (!queue.Empty())
    {
      const size_t size = queue.AvailableSize();
      DEV_ASSERT_FROM_CALLBACK(size <= dma_buff_tx_.Size(), in_isr);
      queue.PopAll(dma_buff_tx_.PendingBuffer());
      dma_buff_tx_.SetPendingLength(size);
      dma_buff_tx_.EnablePending();
    }
  }
}

void STM32UART::HandleTxDone(bool in_isr)
{
  UNUSED(in_isr);
  if (!tx_busy_)
  {
    return;
  }

  tx_busy_ = false;
  dma_buff_tx_.SetActiveLength(0U);
}

STM32UART::STM32UART(UART_HandleTypeDef* uart_handle, RawData dma_buff_rx,
                     RawData dma_buff_tx, uint32_t tx_queue_size)
    : UART(&_read_port, &_write_port),
      _read_port(dma_buff_rx.size_),
      _write_port(tx_queue_size, dma_buff_tx.size_ / 2),
      dma_buff_rx_(dma_buff_rx),
      dma_buff_tx_(dma_buff_tx),
      uart_handle_(uart_handle),
      id_(stm32_uart_get_id(uart_handle != nullptr ? uart_handle->Instance : nullptr)),
      irqn_(stm32_uart_get_irq(uart_handle != nullptr ? uart_handle->Instance : nullptr))
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
      ,
      config_ack_cond_(&STM32UART::ConfigAckCheck, &STM32UART::ConfigAckDone, this)
#endif
#if defined(LIBXR_STM32_UART_GPDMA)
      ,
      gpdma_adapter_(uart_handle)
#endif
{
  ASSERT(uart_handle != nullptr);
  STM32UARTRequireWrap();
  ASSERT(id_ != STM32_UART_ID_ERROR);
  ASSERT(dma_buff_rx.size_ == 0U || dma_buff_rx.addr_ != nullptr);
  REQUIRE(static_cast<int32_t>(irqn_) >= 0);
  REQUIRE(NVIC_GetEnableIRQ(irqn_) != 0U);
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  REQUIRE(DriverAsyncCondition::HasTickSource());
#endif

  if ((uart_handle->Init.Mode & UART_MODE_TX) == UART_MODE_TX)
  {
    ASSERT(tx_queue_size > 0U);
    ASSERT(uart_handle_->hdmatx != NULL);
#if defined(LIBXR_STM32_UART_GPDMA)
    ASSERT(uart_handle_->hdmatx->Mode == DMA_NORMAL);
#endif
    _write_port = WriteFun;
  }

  NVIC_DisableIRQ(irqn_);
  __DSB();
  __ISB();
  map[id_] = this;
  SetRxDMA(false);
  __DSB();
  __ISB();
  NVIC_EnableIRQ(irqn_);
}

ErrorCode STM32UART::SetConfig(UART::Configuration config, bool in_isr)
{
  UNUSED(in_isr);
  if (config.baudrate == 0U)
  {
    return ErrorCode::ARG_ERR;
  }

  switch (config.parity)
  {
    case UART::Parity::NO_PARITY:
    case UART::Parity::EVEN:
    case UART::Parity::ODD:
      break;
    default:
      return ErrorCode::NOT_SUPPORT;
  }

  if (!Stm32DataBitsSupported(config))
  {
    return ErrorCode::ARG_ERR;
  }

  if (!Stm32StopBitsSupported(config))
  {
    return ErrorCode::ARG_ERR;
  }

  ConfigState expected = ConfigState::EMPTY;
  if (!config_state_.compare_exchange_strong(expected, ConfigState::RESERVED,
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire))
  {
    return ErrorCode::BUSY;
  }

  pending_config_ = config;
  PostEvent(TX_EVENT_CONFIG);
  return ErrorCode::OK;
}

void STM32UART::ApplyConfig(UART::Configuration config, bool in_isr)
{
  uart_handle_->Init.BaudRate = config.baudrate;

  switch (config.parity)
  {
    case UART::Parity::NO_PARITY:
      uart_handle_->Init.Parity = UART_PARITY_NONE;
      uart_handle_->Init.WordLength = UART_WORDLENGTH_8B;
      break;
    case UART::Parity::EVEN:
      uart_handle_->Init.Parity = UART_PARITY_EVEN;
      uart_handle_->Init.WordLength =
          config.data_bits == 7U ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
      break;
    case UART::Parity::ODD:
      uart_handle_->Init.Parity = UART_PARITY_ODD;
      uart_handle_->Init.WordLength =
          config.data_bits == 7U ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B;
      break;
    default:
      DEV_ASSERT_FROM_CALLBACK(false, in_isr);
      return;
  }

  switch (config.stop_bits)
  {
    case 1:
      uart_handle_->Init.StopBits = UART_STOPBITS_1;
      break;
    case 2:
      uart_handle_->Init.StopBits = UART_STOPBITS_2;
      break;
    default:
      DEV_ASSERT_FROM_CALLBACK(false, in_isr);
      return;
  }

#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  // 通道已停止，直接写配置寄存器，必要时由 DriverAsyncCondition 异步等 TEACK/REACK。
  // Channels are stopped; write registers directly and wait for TEACK/REACK
  // asynchronously via DriverAsyncCondition when needed.
  __HAL_UART_DISABLE(uart_handle_);
  [[maybe_unused]] const auto uart_set_config_result = UART_SetConfig(uart_handle_);
  REQUIRE_FROM_CALLBACK(uart_set_config_result == HAL_OK, in_isr);
#if defined(USART_CR2_LINEN)
  CLEAR_BIT(uart_handle_->Instance->CR2, USART_CR2_LINEN | USART_CR2_CLKEN);
#else
  CLEAR_BIT(uart_handle_->Instance->CR2, USART_CR2_CLKEN);
#endif
  uint32_t cr3_clear = USART_CR3_HDSEL;
#if defined(USART_CR3_SCEN)
  cr3_clear |= USART_CR3_SCEN;
#endif
#if defined(USART_CR3_IREN)
  cr3_clear |= USART_CR3_IREN;
#endif
  CLEAR_BIT(uart_handle_->Instance->CR3, cr3_clear);
  __HAL_UART_ENABLE(uart_handle_);

  uart_handle_->ErrorCode = HAL_UART_ERROR_NONE;
  uart_handle_->gState = HAL_UART_STATE_READY;
  uart_handle_->RxState = HAL_UART_STATE_READY;
  uart_handle_->ReceptionType = HAL_UART_RECEPTION_STANDARD;
  uart_handle_->RxEventType = HAL_UART_RXEVENT_TC;
  __HAL_UNLOCK(uart_handle_);

  if (!IsConfigAckReady())
  {
    config_ack_pending_ = true;
    const ErrorCode start_res = config_ack_cond_.Start(0U, CONFIG_ACK_TIMEOUT_MS);
    REQUIRE_FROM_CALLBACK(start_res == ErrorCode::OK, in_isr);
  }
#else
  [[maybe_unused]] const auto uart_init_result = HAL_UART_Init(uart_handle_);
  REQUIRE_FROM_CALLBACK(uart_init_result == HAL_OK, in_isr);
#endif
}

void STM32UART::TryApplyConfig(bool in_isr)
{
  if (config_state_.load(std::memory_order_acquire) != ConfigState::PUBLISHED)
  {
    return;
  }

  if (tx_busy_)
  {
    return;
  }

  // 重配前统一中止活动 RX DMA，保证软硬件状态已停机且一致。
  // Always abort active RX DMA before reconfiguration so hardware and HAL states are
  // idle and consistent.
  abort_pending_ = true;
  BeginAbort(in_isr);
}

void STM32UART::SetRxDMA(bool in_isr)
{
  if ((uart_handle_->Init.Mode & UART_MODE_RX) == UART_MODE_RX)
  {
    ASSERT_FROM_CALLBACK(uart_handle_->hdmarx != NULL, in_isr);

#if defined(LIBXR_STM32_UART_GPDMA)
    [[maybe_unused]] const auto start_linked_list_dma_rx_result =
        gpdma_adapter_.StartLinkedListDmaRx(static_cast<uint8_t*>(dma_buff_rx_.addr_),
                                            dma_buff_rx_.size_, in_isr);
    REQUIRE_FROM_CALLBACK(start_linked_list_dma_rx_result == HAL_OK, in_isr);
#else
    uart_handle_->hdmarx->Init.Mode = DMA_CIRCULAR;
    [[maybe_unused]] const auto dma_init_result = HAL_DMA_Init(uart_handle_->hdmarx);
    REQUIRE_FROM_CALLBACK(dma_init_result == HAL_OK, in_isr);

    [[maybe_unused]] const auto uart_ex_receive_to_idle_dma_result =
        HAL_UARTEx_ReceiveToIdle_DMA(uart_handle_,
                                     reinterpret_cast<uint8_t*>(dma_buff_rx_.addr_),
                                     dma_buff_rx_.size_);
    REQUIRE_FROM_CALLBACK(uart_ex_receive_to_idle_dma_result == HAL_OK, in_isr);
#endif
  }
}

void STM32UART::HandleRxData(bool in_isr)
{
  const size_t dma_size = dma_buff_rx_.size_;
  if (dma_size == 0U)
  {
    return;
  }

  auto* const rx_buf = static_cast<uint8_t*>(dma_buff_rx_.addr_);

#if defined(LIBXR_STM32_UART_GPDMA)
  const uintptr_t destination =
      reinterpret_cast<uintptr_t>(gpdma_adapter_.GetLinkedListDmaRxProducer());
  const uintptr_t begin = reinterpret_cast<uintptr_t>(rx_buf);
  DEV_ASSERT_FROM_CALLBACK(destination >= begin && destination - begin <= dma_size,
                           in_isr);
  const size_t curr_pos = destination - begin;
#else
  const size_t remaining = __HAL_DMA_GET_COUNTER(uart_handle_->hdmarx);
  DEV_ASSERT_FROM_CALLBACK(remaining <= dma_size, in_isr);
  const size_t curr_pos = remaining == 0U ? dma_size : dma_size - remaining;
#endif
  const size_t last_pos = last_rx_pos_;
  DEV_ASSERT_FROM_CALLBACK(last_pos < dma_size, in_isr);

  STM32_InvalidateDCacheByAddr(rx_buf, dma_size);

  if (curr_pos != last_pos)
  {
    const size_t first_size =
        curr_pos > last_pos ? curr_pos - last_pos : dma_size - last_pos;
    const size_t second_size = curr_pos > last_pos ? 0U : curr_pos;
    auto queue = _read_port.GetReadQueue(in_isr);
    size_t accepted = std::min(first_size + second_size, queue.EmptySize());

    if (accepted != 0U)
    {
      const size_t first_accepted = std::min(first_size, accepted);
      if (first_accepted != 0U)
      {
        [[maybe_unused]] const auto push_batch_result =
            queue.PushBatch(rx_buf + last_pos, first_accepted);
        DEV_ASSERT_FROM_CALLBACK(push_batch_result == ErrorCode::OK, in_isr);
        accepted -= first_accepted;
      }
      if (accepted != 0U)
      {
        [[maybe_unused]] const auto push_batch_result = queue.PushBatch(rx_buf, accepted);
        DEV_ASSERT_FROM_CALLBACK(push_batch_result == ErrorCode::OK, in_isr);
      }
    }

    last_rx_pos_ = curr_pos == dma_size ? 0U : curr_pos;
    queue.Publish();
  }
}

void STM32UART::TxCompleteIRQHandler() { PostEvent(TX_EVENT_DONE); }

void STM32UART::RxEventIRQHandler() { PostEvent(TX_EVENT_RX_WORK); }

void STM32UART::ErrorIRQHandler() { PostEvent(TX_EVENT_ERROR); }

void STM32UART::AbortCompleteIRQHandler() { PostEvent(TX_EVENT_ABORT); }

// HAL 在串口发送完成后调用此入口，此处只通知后端处理器。
// HAL invokes this entry at UART transmission completion; only notify the service.
void STM32_UART_ISR_Handler_TX_CPLT(stm32_uart_id_t id)
{
  auto uart = STM32UART::map[id];
  if (uart != nullptr)
  {
    uart->TxCompleteIRQHandler();
  }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t)
{
  auto uart = STM32UART::map[stm32_uart_get_id(huart->Instance)];
  if (uart != nullptr)
  {
    uart->RxEventIRQHandler();
  }
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
  STM32_UART_ISR_Handler_TX_CPLT(stm32_uart_get_id(huart->Instance));
}

extern "C" __attribute__((used)) void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
  const auto id = stm32_uart_get_id(huart->Instance);
  if (id == STM32_UART_ID_ERROR)
  {
    return;
  }
  auto* uart = STM32UART::map[id];
  if (uart != nullptr)
  {
    uart->ErrorIRQHandler();
  }
}

extern "C" void HAL_UART_AbortCpltCallback(UART_HandleTypeDef* huart)
{
  auto uart = STM32UART::map[stm32_uart_get_id(huart->Instance)];
  if (uart != nullptr)
  {
    uart->AbortCompleteIRQHandler();
  }
}

void STM32UART::BeginAbort(bool in_isr)
{
#if defined(LIBXR_STM32_UART_GPDMA)
  gpdma_adapter_.CloseTxTerminalSource();
  if (uart_handle_->hdmatx != nullptr)
  {
    [[maybe_unused]] const auto launch_stop_result =
        gpdma_adapter_.LaunchStop(uart_handle_->hdmatx, DmaAbortCallback, in_isr);
    REQUIRE_FROM_CALLBACK(launch_stop_result, in_isr);
  }
  if (uart_handle_->hdmarx != nullptr)
  {
    [[maybe_unused]] const auto launch_stop_result =
        gpdma_adapter_.LaunchStop(uart_handle_->hdmarx, DmaAbortCallback, in_isr);
    REQUIRE_FROM_CALLBACK(launch_stop_result, in_isr);
  }
  if (gpdma_adapter_.AllStopsComplete())
  {
    PostEvent(TX_EVENT_ABORT);
  }
#else
  [[maybe_unused]] const auto uart_abort_it_result = HAL_UART_Abort_IT(uart_handle_);
  REQUIRE_FROM_CALLBACK(uart_abort_it_result == HAL_OK, in_isr);
#endif
}

#if defined(LIBXR_STM32_UART_GPDMA)
void STM32UART::DmaAbortCallback(DMA_HandleTypeDef* dma_handle)
{
  auto* handle = static_cast<UART_HandleTypeDef*>(dma_handle->Parent);
  const auto id = stm32_uart_get_id(handle->Instance);
  if (id != STM32_UART_ID_ERROR && map[id] != nullptr)
  {
    map[id]->AbortCompleteIRQHandler();
  }
}
#endif

void STM32UART::StartTxDma(bool in_isr)
{
  const size_t size = dma_buff_tx_.GetActiveLength();
  DEV_ASSERT_FROM_CALLBACK(size != 0U && size <= dma_buff_tx_.Size(), in_isr);

  STM32_CleanDCacheByAddr(dma_buff_tx_.ActiveBuffer(), size);
  tx_busy_ = true;
  const HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(
      uart_handle_, static_cast<uint8_t*>(dma_buff_tx_.ActiveBuffer()), size);
  REQUIRE_FROM_CALLBACK(status == HAL_OK, in_isr);
}

#endif
