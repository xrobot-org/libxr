#include "hc32_can.hpp"

#include <algorithm>

#include "hc32f4xx_canfd.h"
#include "timebase.hpp"

namespace
{
constexpr uint32_t ELEMENT_WORDS = 4U;
constexpr uint32_t RX_FIFO_DEPTH = 16U;
constexpr uint32_t RX_OFFSET = CAN_RxFIFO0_BASE & 0xFFFFU;
constexpr uint32_t TX_OFFSET = CAN_TxBUFFER_BASE & 0xFFFFU;
constexpr uint32_t FILTER_OFFSET = CAN_FILTER_BASE & 0xFFFFU;

constexpr uint32_t WORD0_XTD = 1U << 30U;
constexpr uint32_t WORD0_RTR = 1U << 29U;
constexpr uint32_t WORD0_ID = 0x1FFFFFFFU;
constexpr uint32_t WORD1_FDF = 1U << 21U;
constexpr uint32_t DLC_SHIFT = 16U;

constexpr uint32_t PSR_EP = 1U << 5U;
constexpr uint32_t PSR_EW = 1U << 6U;
constexpr uint32_t PSR_BO = 1U << 7U;
constexpr uint32_t TEST_LBCK = 1U << 4U;
constexpr uint32_t TX_SLOT = 1U;

constexpr uint32_t BRP_MAX = 512U;
constexpr uint32_t TSEG1_MAX = 256U;
constexpr uint32_t TSEG2_MAX = 128U;
constexpr uint32_t SJW_MAX = 128U;
constexpr float DEFAULT_SAMPLE_POINT = 0.875F;

constexpr uint32_t IRQ_MASK = CAN_IT_RF0N | CAN_IT_RF0L | CAN_IT_TC | CAN_IT_TCF |
                              CAN_IT_BO | CAN_IT_EP | CAN_IT_EW;
constexpr uint32_t HOLDOFF_MS = 100U;
constexpr uint32_t WAIT_LIMIT = 20000U;
constexpr uint32_t TX_EVENT = 1U << 0U;
constexpr uint32_t RECOVER_EVENT = 1U << 1U;

LibXR::HC32CAN* instance = nullptr;

volatile uint32_t* Element(uint32_t base, uint32_t index)
{
  return reinterpret_cast<volatile uint32_t*>(base) + index * ELEMENT_WORDS;
}

uint32_t PackWord(const uint8_t* data, uint32_t count)
{
  uint32_t word = 0U;
  for (uint32_t i = 0U; i < count; ++i)
  {
    word |= static_cast<uint32_t>(data[i]) << (8U * i);
  }
  return word;
}

uint32_t EncodeTiming(uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw)
{
  return ((sjw - 1U) << 25U) | ((brp - 1U) << 16U) | ((tseg1 - 1U) << 8U) | (tseg2 - 1U);
}

bool ValidTiming(uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw)
{
  return brp >= 1U && brp <= BRP_MAX && tseg1 >= 2U && tseg1 <= TSEG1_MAX &&
         tseg2 >= 2U && tseg2 <= TSEG2_MAX && sjw >= 1U && sjw <= SJW_MAX && sjw <= tseg2;
}

bool DeriveTiming(uint32_t clock, uint32_t bitrate, float sample_point, uint32_t& nbtp)
{
  if (bitrate == 0U || clock % bitrate != 0U)
  {
    return false;
  }
  const uint32_t cycles = clock / bitrate;
  for (uint32_t quanta = 25U; quanta >= 8U; --quanta)
  {
    if (cycles % quanta != 0U)
    {
      continue;
    }
    const uint32_t brp = cycles / quanta;
    const uint32_t before = static_cast<uint32_t>(sample_point * quanta + 0.5F);
    if (before < 3U || before + 2U > quanta)
    {
      continue;
    }
    const uint32_t tseg1 = before - 1U;
    const uint32_t tseg2 = quanta - before;
    const uint32_t sjw = std::min<uint32_t>(tseg2, 4U);
    if (ValidTiming(brp, tseg1, tseg2, sjw))
    {
      nbtp = EncodeTiming(brp, tseg1, tseg2, sjw);
      return true;
    }
  }
  return false;
}
}  // namespace

namespace LibXR
{

HC32CAN::HC32CAN(CAN_TypeDef& can, uint32_t queue_size, uint32_t irq_priority)
    : can_(can), tx_queue_(queue_size)
{
  REQUIRE(&can == CAN1 && instance == nullptr && queue_size > 0U);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
  CAN_DeInit(&can_);
  REQUIRE(CAN_EnterInitMode(&can_) == CAN_InitStatus_Success);
  ConfigureMemory();
  instance = this;
  HC32EnableIrq(CAN1_INT0_IRQn, irq_priority);
}

void HC32CAN::ConfigureMemory()
{
  can_.GFC = 0U;
  can_.SIDFC = FILTER_OFFSET;
  can_.XIDFC = FILTER_OFFSET;
  can_.RXESC = 0U;
  can_.RXF0C = (RX_FIFO_DEPTH << 16U) | RX_OFFSET;
  can_.RXF1C = 0U;
  can_.TXESC = 0U;
  can_.TXBC = (1U << 16U) | TX_OFFSET;
  can_.TXEFC = 0U;
  can_.TXBTIE = TX_SLOT;
  can_.TXBCIE = TX_SLOT;
  can_.ILS = 0U;
  can_.ILE = 1U;
}

uint32_t HC32CAN::GetClockFreq() const
{
  if ((RCC->CFGR & PLLCANFDSource_Mask) == PLLCANFDSource_PCLK1)
  {
    return HC32GetClocks().PCLK1_Frequency;
  }
  const uint32_t pll = RCC->PLLCFGR;
  const uint32_t source = (pll & (1U << 22U)) != 0U ? HSE_VALUE : HSI_VALUE;
  const uint32_t pllm = pll & 0x3FU;
  const uint32_t plln = (pll >> 6U) & 0x1FFU;
  const uint32_t pllr = (pll & RCC_PLLCFGR_PLLR) >> 28U;
  if (pllm == 0U || pllr == 0U)
  {
    return 0U;
  }
  return (source / pllm) * plln / pllr;
}

ErrorCode HC32CAN::ResolveTiming(const CAN::Configuration& cfg, uint32_t& nbtp) const
{
  const BitTiming& timing = cfg.bit_timing;
  if (timing.brp != 0U)
  {
    if (timing.prop_seg > TSEG1_MAX || timing.phase_seg1 > TSEG1_MAX)
    {
      return ErrorCode::ARG_ERR;
    }
    const uint32_t tseg1 = timing.prop_seg + timing.phase_seg1;
    if (!ValidTiming(timing.brp, tseg1, timing.phase_seg2, timing.sjw))
    {
      return ErrorCode::ARG_ERR;
    }
    nbtp = EncodeTiming(timing.brp, tseg1, timing.phase_seg2, timing.sjw);
    return ErrorCode::OK;
  }

  const float sample_point =
      cfg.sample_point == 0.0F ? DEFAULT_SAMPLE_POINT : cfg.sample_point;
  if (!(sample_point > 0.0F && sample_point < 1.0F) ||
      !DeriveTiming(GetClockFreq(), cfg.bitrate, sample_point, nbtp))
  {
    return ErrorCode::ARG_ERR;
  }
  return ErrorCode::OK;
}

ErrorCode HC32CAN::SetConfig(const CAN::Configuration& cfg)
{
  if (cfg.mode.triple_sampling)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  uint32_t nbtp = 0U;
  const ErrorCode ec = ResolveTiming(cfg, nbtp);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  NVIC_DisableIRQ(CAN1_INT0_IRQn);
  started_ = false;
  can_.IE = 0U;
  if (CAN_EnterInitMode(&can_) != CAN_InitStatus_Success)
  {
    NVIC_EnableIRQ(CAN1_INT0_IRQn);
    return ErrorCode::TIMEOUT;
  }

  uint32_t cccr = CAN_CCCR_INIT | CAN_CCCR_CCE;
  cccr |= cfg.mode.one_shot ? CAN_CCCR_DAR : 0U;
  cccr |= cfg.mode.listen_only ? CAN_CCCR_MON : 0U;
  cccr |= cfg.mode.loopback ? CAN_CCCR_TEST : 0U;
  can_.CCCR = cccr;
  if (cfg.mode.loopback)
  {
    can_.TEST = TEST_LBCK;
  }
  can_.NBTP = nbtp;
  ConfigureMemory();
  can_.IR = 0xFFFFFFFFU;
  holdoff_ = false;

  if (CAN_ExitInitMode(&can_) != CAN_InitStatus_Success)
  {
    NVIC_EnableIRQ(CAN1_INT0_IRQn);
    return ErrorCode::TIMEOUT;
  }
  started_ = true;
  can_.IE = IRQ_MASK;
  NVIC_EnableIRQ(CAN1_INT0_IRQn);
  ServiceTx(false);
  return ErrorCode::OK;
}

ErrorCode HC32CAN::AddMessage(const ClassicPack& pack)
{
  const bool extended = pack.type == Type::EXTENDED || pack.type == Type::REMOTE_EXTENDED;
  if (pack.type >= Type::ERROR || pack.dlc > 8U ||
      pack.id > (extended ? WORD0_ID : 0x7FFU))
  {
    return ErrorCode::ARG_ERR;
  }
  if (TxBlocked())
  {
    return ErrorCode::STATE_ERR;
  }
  if (tx_queue_.Put(pack) != ErrorCode::OK)
  {
    return ErrorCode::FULL;
  }
  ServiceTx(false);
  return ErrorCode::OK;
}

bool HC32CAN::TxBlocked()
{
  if (!started_ || (can_.PSR & PSR_BO) != 0U)
  {
    return true;
  }
  if (holdoff_)
  {
    const uint32_t now = static_cast<uint32_t>(Timebase::GetMilliseconds());
    if (now - holdoff_start_ms_ < HOLDOFF_MS)
    {
      return true;
    }
    holdoff_ = false;
  }
  return false;
}

void HC32CAN::ServiceTx(bool in_isr)
{
  service_.Invoke(TX_EVENT, in_isr,
                  [this](uint32_t events, bool)
                  {
                    if ((events & RECOVER_EVENT) != 0U)
                    {
                      RecoverBusOff();
                    }
                    ClassicPack pack{};
                    if (started_ && (can_.TXBRP & TX_SLOT) == 0U &&
                        (can_.CCCR & CAN_CCCR_INIT) == 0U && !holdoff_ &&
                        tx_queue_.Get(pack) == ErrorCode::OK)
                    {
                      WriteTxBuffer(pack);
                    }
                  });
}

void HC32CAN::WriteTxBuffer(const ClassicPack& pack)
{
  const bool extended = pack.type == Type::EXTENDED || pack.type == Type::REMOTE_EXTENDED;
  const bool remote =
      pack.type == Type::REMOTE_STANDARD || pack.type == Type::REMOTE_EXTENDED;
  uint32_t word0 = extended ? (pack.id | WORD0_XTD) : (pack.id << 18U);
  word0 |= remote ? WORD0_RTR : 0U;
  const uint32_t length = remote ? 0U : pack.dlc;

  volatile uint32_t* element = Element(CAN_TxBUFFER_BASE, 0U);
  element[0] = word0;
  element[1] = static_cast<uint32_t>(pack.dlc) << DLC_SHIFT;
  element[2] = PackWord(pack.data, std::min<uint32_t>(length, 4U));
  element[3] = length > 4U ? PackWord(pack.data + 4, length - 4U) : 0U;
  __DSB();
  can_.TXBAR = TX_SLOT;
}

void HC32CAN::OnInterrupt()
{
  if (instance != nullptr)
  {
    instance->HandleInterrupt();
  }
}

void HC32CAN::HandleInterrupt()
{
  const uint32_t flags = can_.IR & IRQ_MASK;
  can_.IR = flags;

  ReceiveFrames();
  if ((can_.RXF0S & 0x1FU) != 0U)
  {
    NVIC_SetPendingIRQ(CAN1_INT0_IRQn);
  }
  HandleErrors(flags);
  if ((flags & (CAN_IT_TC | CAN_IT_TCF)) != 0U)
  {
    ServiceTx(true);
  }
}

void HC32CAN::ReceiveFrames()
{
  for (uint32_t budget = 0U; budget < RX_FIFO_DEPTH; ++budget)
  {
    const uint32_t status = can_.RXF0S;
    if ((status & 0x1FU) == 0U)
    {
      return;
    }
    const uint32_t index = (status >> 8U) & 0x1FU;
    volatile uint32_t* element = Element(CAN_RxFIFO0_BASE, index);
    const uint32_t word0 = element[0];
    const uint32_t word1 = element[1];
    const uint32_t data0 = element[2];
    const uint32_t data1 = element[3];
    can_.RXF0A = index;

    if ((word1 & WORD1_FDF) != 0U)
    {
      continue;
    }
    ClassicPack pack{};
    const bool extended = (word0 & WORD0_XTD) != 0U;
    const bool remote = (word0 & WORD0_RTR) != 0U;
    pack.id = extended ? (word0 & WORD0_ID) : ((word0 & WORD0_ID) >> 18U);
    pack.type = static_cast<Type>((extended ? 1U : 0U) + (remote ? 2U : 0U));
    pack.dlc = static_cast<uint8_t>(std::min<uint32_t>((word1 >> DLC_SHIFT) & 0xFU, 8U));
    for (uint32_t i = 0U; i < 8U; ++i)
    {
      const uint32_t word = i < 4U ? data0 : data1;
      pack.data[i] = i < pack.dlc ? static_cast<uint8_t>(word >> (8U * (i & 3U))) : 0U;
    }
    OnMessage(pack, true);
  }
}

void HC32CAN::HandleErrors(uint32_t flags)
{
  if ((flags & CAN_IT_RF0L) != 0U)
  {
    ReportError(ErrorID::CAN_ERROR_ID_RX_OVERRUN);
  }
  if ((flags & (CAN_IT_BO | CAN_IT_EP | CAN_IT_EW)) == 0U)
  {
    return;
  }
  const uint32_t psr = can_.PSR;
  if ((flags & CAN_IT_EW) != 0U && (psr & PSR_EW) != 0U)
  {
    ReportError(ErrorID::CAN_ERROR_ID_ERROR_WARNING);
  }
  if ((flags & CAN_IT_EP) != 0U && (psr & PSR_EP) != 0U)
  {
    ReportError(ErrorID::CAN_ERROR_ID_ERROR_PASSIVE);
  }
  if ((flags & CAN_IT_BO) != 0U && (psr & PSR_BO) != 0U)
  {
    service_.Publish(RECOVER_EVENT);
    ServiceTx(true);
    ReportError(ErrorID::CAN_ERROR_ID_BUS_OFF);
  }
}

void HC32CAN::RecoverBusOff()
{
  ClassicPack dropped{};
  while (tx_queue_.Get(dropped) == ErrorCode::OK)
  {
  }
  if ((can_.CCCR & CAN_CCCR_INIT) == 0U)
  {
    return;
  }

  // 先取消待发帧再退出初始化，避免恢复期间立即发送。
  // Cancel the pending frame before leaving init so recovery stays passive.
  can_.TXBCR = TX_SLOT;
  for (uint32_t i = 0U; i < WAIT_LIMIT && (can_.TXBRP & TX_SLOT) != 0U; ++i)
  {
  }
  holdoff_start_ms_ = static_cast<uint32_t>(Timebase::GetMilliseconds());
  holdoff_ = true;
  can_.CCCR &= ~CAN_CCCR_INIT;
  for (uint32_t i = 0U; i < WAIT_LIMIT && (can_.CCCR & CAN_CCCR_INIT) != 0U; ++i)
  {
  }
}

void HC32CAN::ReportError(ErrorID id)
{
  ClassicPack pack{};
  pack.id = FromErrorID(id);
  pack.type = Type::ERROR;
  OnMessage(pack, true);
}

ErrorCode HC32CAN::GetErrorState(ErrorState& state) const
{
  const uint32_t ecr = can_.ECR;
  const uint32_t psr = can_.PSR;
  state.tx_error_counter = static_cast<uint8_t>(ecr & 0xFFU);
  state.rx_error_counter =
      (ecr & (1U << 15U)) != 0U ? 128U : static_cast<uint8_t>((ecr >> 8U) & 0x7FU);
  state.bus_off = (psr & PSR_BO) != 0U;
  state.error_passive = (psr & PSR_EP) != 0U;
  state.error_warning = (psr & PSR_EW) != 0U;
  return ErrorCode::OK;
}

}  // namespace LibXR

extern "C" void CAN1_INT0_IRQHandler(void) { LibXR::HC32CAN::OnInterrupt(); }
