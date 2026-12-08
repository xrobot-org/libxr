#include "ch32_can.hpp"

#include "ch32_usbcan_shared.hpp"

using namespace LibXR;

CH32CAN* CH32CAN::map[CH32_CAN_NUMBER] = {nullptr};

#if defined(CAN1) && defined(RCC_APB1Periph_USB)
static void can1_rx0_thunk()
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN1])
  {
    can->ProcessRxInterrupt();
  }
}

static void can1_tx_thunk()
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN1])
  {
    can->ProcessTxInterrupt();
  }
}
#endif

static inline uint8_t ch32_can_mode_macro(const CAN::Mode& m)
{
  if (m.loopback && m.listen_only)
  {
    return CAN_Mode_Silent_LoopBack;
  }
  if (m.loopback)
  {
    return CAN_Mode_LoopBack;
  }
  if (m.listen_only)
  {
    return CAN_Mode_Silent;
  }
  return CAN_Mode_Normal;
}

static inline void ch32_can_enable_irq_line(IRQn_Type irqn,
                                            std::optional<uint8_t> irq_priority)
{
  if (irq_priority.has_value())
  {
    NVIC_SetPriority(irqn, *irq_priority);
  }
  NVIC_EnableIRQ(irqn);
}

static inline void ch32_can_enable_nvic(ch32_can_id_t id, uint8_t fifo,
                                        std::optional<uint8_t> irq_priority)
{
  // TX 中断线。
  // TX interrupt line.
  switch (id)
  {
#if defined(CAN1)
    case CH32_CAN1:
      ch32_can_enable_irq_line(USB_HP_CAN1_TX_IRQn, irq_priority);
      break;
#endif

#if LIBXR_CH32_HAS_CAN2
    case CH32_CAN2:
      ch32_can_enable_irq_line(CAN2_TX_IRQn, irq_priority);
      break;
#endif
    default:
      break;
  }

  // RX 中断线：FIFO0 -> RX0 vector，FIFO1 -> RX1 vector。
  // RX interrupt line: FIFO0 -> RX0 vector, FIFO1 -> RX1 vector.
  if (fifo == 0u)
  {
    switch (id)
    {
#if defined(CAN1)
      case CH32_CAN1:
        ch32_can_enable_irq_line(USB_LP_CAN1_RX0_IRQn, irq_priority);
        break;
#endif

#if LIBXR_CH32_HAS_CAN2
      case CH32_CAN2:
        ch32_can_enable_irq_line(CAN2_RX0_IRQn, irq_priority);
        break;
#endif
      default:
        break;
    }
  }
  else
  {
    switch (id)
    {
#if defined(CAN1)
      case CH32_CAN1:
        ch32_can_enable_irq_line(CAN1_RX1_IRQn, irq_priority);
        break;
#endif

#if LIBXR_CH32_HAS_CAN2
      case CH32_CAN2:
        ch32_can_enable_irq_line(CAN2_RX1_IRQn, irq_priority);
        break;
#endif

      default:
        break;
    }
  }

  // SCE 中断线。
  // SCE interrupt line.
  switch (id)
  {
#if defined(CAN1)
    case CH32_CAN1:
      ch32_can_enable_irq_line(CAN1_SCE_IRQn, irq_priority);
      break;
#endif

#if LIBXR_CH32_HAS_CAN2
    case CH32_CAN2:
      ch32_can_enable_irq_line(CAN2_SCE_IRQn, irq_priority);
      break;
#endif

    default:
      break;
  }
}

CH32CAN::CH32CAN(ch32_can_id_t id, uint32_t queue_size,
                 std::optional<uint8_t> irq_priority)
    : CAN(),
      instance_(CH32_CAN_GetInstanceID(id)),
      id_(id),
      irq_priority_(irq_priority),
      tx_queue_(queue_size)
{
  if constexpr (LibXR::CH32UsbCanShared::usb_can_share_enabled())
  {
    // 端点地址在 Stop 后仍有效，不能在分配 PMA 后扩大 CAN 过滤器占用。
    // Endpoint addresses survive Stop; reserve CAN filters before allocating PMA.
    REQUIRE(LibXR::CH32UsbCanShared::usb_pma_configured.load(std::memory_order_acquire) ==
            0U);
  }

#if LIBXR_CH32_HAS_CAN2
  if (id == CH32_CAN1)
  {
    filter_bank_ = 0;
    fifo_ = CAN_FilterFIFO0;  // 0
  }
  else
  {
    filter_bank_ = 14;
    fifo_ = CAN_FilterFIFO1;  // 1
  }
#else
  filter_bank_ = 0;
  fifo_ = CAN_FilterFIFO0;  // 0
#endif

  ASSERT(id_ < CH32_CAN_NUMBER);
  ASSERT(instance_ != nullptr);

  map[id_] = this;

  // 打开外设时钟。
  // Enable the peripheral clock.
  RCC_APB1PeriphClockCmd(CH32_CAN_RCC_PERIPH_MAP[id_], ENABLE);
#if LIBXR_CH32_HAS_CAN2
  if (id_ == CH32_CAN2)
  {
    // CAN2 的共享过滤器寄存器位于 CAN1，不能依赖应用先创建 CAN1 对象。
    // CAN2 filter registers belong to CAN1, even in a CAN2-only application.
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
  }
#endif

  // 在调用 SetConfig() 之前，保持 CAN 处于初始化模式。
  // Keep CAN in initialization mode until SetConfig() is called.
  (void)CAN_OperatingModeRequest(instance_, CAN_OperatingMode_Initialization);

#if LIBXR_CH32_HAS_CAN2
  // 在双 CAN 变体上，配置默认的共享过滤器分界点。
  // On dual-CAN variants, configure the default shared filter split point.
  CAN_SlaveStartBank(CH32_CAN_DEFAULT_SLAVE_START_BANK);
#endif

  (void)Init();
}

ErrorCode CH32CAN::Init()
{
  if (instance_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }

  // 默认全接收过滤器（ID-mask 模式，全 0）。
  // Default accept-all filter (ID-mask mode, all zeros).
  CAN_FilterInitTypeDef f = {};
  f.CAN_FilterIdHigh = 0u;
  f.CAN_FilterIdLow = 0u;
  f.CAN_FilterMaskIdHigh = 0u;
  f.CAN_FilterMaskIdLow = 0u;
  f.CAN_FilterFIFOAssignment = fifo_;
  f.CAN_FilterNumber = filter_bank_;
  f.CAN_FilterMode = CAN_FilterMode_IdMask;
  f.CAN_FilterScale = CAN_FilterScale_32bit;
  f.CAN_FilterActivation = ENABLE;

  CAN_FilterInit(&f);

  // 在放行中断源之前发布回调，防止已有 pending 中断进入空分发器。
  // Publish callbacks before enabling an interrupt source with pending events.
  if constexpr (LibXR::CH32UsbCanShared::usb_can_irq_share_enabled())
  {
#if defined(CAN1) && defined(RCC_APB1Periph_USB)
    if (id_ == CH32_CAN1)
    {
      LibXR::CH32UsbCanShared::register_can1_rx0(&can1_rx0_thunk);
      LibXR::CH32UsbCanShared::register_can1_tx(&can1_tx_thunk);
      LibXR::CH32UsbCanShared::can1_inited.store(1U, std::memory_order_release);
    }
#if LIBXR_CH32_HAS_CAN2
    else if (id_ == CH32_CAN2)
    {
      LibXR::CH32UsbCanShared::can2_inited.store(1U, std::memory_order_release);
    }
#endif
#endif
  }

  EnableIRQs();
  ch32_can_enable_nvic(id_, fifo_, irq_priority_);

  return ErrorCode::OK;
}

void CH32CAN::DisableIRQs()
{
  uint32_t it = 0u;

#ifdef CAN_IT_FMP0
  if (fifo_ == 0u)
  {
    it |= CAN_IT_FMP0;
#ifdef CAN_IT_FOV0
    it |= CAN_IT_FOV0;
#endif
  }
#endif
#ifdef CAN_IT_FMP1
  if (fifo_ == 1u)
  {
    it |= CAN_IT_FMP1;
#ifdef CAN_IT_FOV1
    it |= CAN_IT_FOV1;
#endif
  }
#endif

#ifdef CAN_IT_TME
  it |= CAN_IT_TME;
#endif

#ifdef CAN_IT_ERR
  it |= CAN_IT_ERR;
#endif
#ifdef CAN_IT_BOF
  it |= CAN_IT_BOF;
#endif
#ifdef CAN_IT_EPV
  it |= CAN_IT_EPV;
#endif
#ifdef CAN_IT_EWG
  it |= CAN_IT_EWG;
#endif
#ifdef CAN_IT_LEC
  it |= CAN_IT_LEC;
#endif

  if (it != 0u)
  {
    CAN_ITConfig(instance_, it, DISABLE);
  }
}

void CH32CAN::EnableIRQs()
{
  uint32_t it = 0u;

#ifdef CAN_IT_FMP0
  if (fifo_ == 0u)
  {
    it |= CAN_IT_FMP0;
#ifdef CAN_IT_FOV0
    it |= CAN_IT_FOV0;
#endif
  }
#endif
#ifdef CAN_IT_FMP1
  if (fifo_ == 1u)
  {
    it |= CAN_IT_FMP1;
#ifdef CAN_IT_FOV1
    it |= CAN_IT_FOV1;
#endif
  }
#endif

#ifdef CAN_IT_TME
  it |= CAN_IT_TME;
#endif

#ifdef CAN_IT_ERR
  it |= CAN_IT_ERR;
#endif
#ifdef CAN_IT_BOF
  it |= CAN_IT_BOF;
#endif
#ifdef CAN_IT_EPV
  it |= CAN_IT_EPV;
#endif
#ifdef CAN_IT_EWG
  it |= CAN_IT_EWG;
#endif
#ifdef CAN_IT_LEC
  it |= CAN_IT_LEC;
#endif

  if (it != 0u)
  {
    // Clear pending interrupt flags before enabling interrupt sources.
#ifdef CAN_IT_TME
    if ((it & CAN_IT_TME) != 0u)
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_TME);
    }
#endif

#ifdef CAN_IT_FMP0
    if (fifo_ == 0u && ((it & CAN_IT_FMP0) != 0u))
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FMP0);
    }
#endif
#ifdef CAN_IT_FOV0
    if (fifo_ == 0u && ((it & CAN_IT_FOV0) != 0u))
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FOV0);
    }
#endif
#ifdef CAN_IT_FMP1
    if (fifo_ == 1u && ((it & CAN_IT_FMP1) != 0u))
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FMP1);
    }
#endif
#ifdef CAN_IT_FOV1
    if (fifo_ == 1u && ((it & CAN_IT_FOV1) != 0u))
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FOV1);
    }
#endif

    CAN_ITConfig(instance_, it, ENABLE);
  }
}

static inline bool fill_keep_zero_from_cache(CAN::BitTiming& dst,
                                             const CAN::BitTiming& cache)
{
  auto keep = [&](uint32_t& field, uint32_t cached) -> bool
  {
    if (field == 0u)
    {
      if (cached == 0u)
      {
        return false;
      }
      field = cached;
    }
    return true;
  };

  bool ok = true;
  ok &= keep(dst.brp, cache.brp);
  ok &= keep(dst.prop_seg, cache.prop_seg);
  ok &= keep(dst.phase_seg1, cache.phase_seg1);
  ok &= keep(dst.phase_seg2, cache.phase_seg2);
  ok &= keep(dst.sjw, cache.sjw);
  return ok;
}

static inline void fill_ch32_can_init(const CAN::Configuration& cfg,
                                      CAN_InitTypeDef& init)
{
  const CAN::BitTiming& bt = cfg.bit_timing;
  const uint32_t bs1 = bt.prop_seg + bt.phase_seg1;

  std::memset(&init, 0, sizeof(init));
  CAN_StructInit(&init);

  init.CAN_Prescaler = static_cast<uint16_t>(bt.brp);
  init.CAN_Mode = ch32_can_mode_macro(cfg.mode);

  init.CAN_SJW = static_cast<uint8_t>(bt.sjw - 1u);
  init.CAN_BS1 = static_cast<uint8_t>(bs1 - 1u);
  init.CAN_BS2 = static_cast<uint8_t>(bt.phase_seg2 - 1u);

  // 工作模式映射。
  // Mode mapping.
  init.CAN_NART = cfg.mode.one_shot ? ENABLE : DISABLE;

  // 控制器默认选项。
  // Default controller options.
  init.CAN_TTCM = DISABLE;
  init.CAN_ABOM = ENABLE;   // auto bus-off management
  init.CAN_AWUM = DISABLE;  // auto wake-up
  init.CAN_RFLM = DISABLE;  // FIFO not locked
  init.CAN_TXFP = ENABLE;   // prioritize by TX request order
}

ErrorCode CH32CAN::SetConfig(const CAN::Configuration& cfg_in)
{
  if (instance_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }

  ErrorCode ec = ErrorCode::OK;
  bool kick_tx = false;
  {
    // 保证所有返回路径都会恢复 IRQ 状态。
    // Ensure IRQ state restoration on all return paths.
    struct IrqGuard
    {
      CH32CAN* self;
      explicit IrqGuard(CH32CAN* s) : self(s) { self->DisableIRQs(); }
      ~IrqGuard() { self->EnableIRQs(); }
    } guard(this);

    // 构造实际使用的时序参数；为 0 的字段复用缓存配置。
    // Build effective timing values; zero fields reuse cached configuration.
    CAN::Configuration cfg = cfg_in;
    const bool has_valid_cache = (cfg_cache_.bit_timing.brp != 0u);

    bool args_valid = fill_keep_zero_from_cache(cfg.bit_timing, cfg_cache_.bit_timing);
    const CAN::BitTiming& bt = cfg.bit_timing;

    // 校验 bxCAN 时序约束（先防无符号加法回绕，再保持基线参数与错误语义）。
    // Validate bxCAN timing constraints (overflow-safe before summing).
    if (args_valid)
    {
      if (bt.brp < 1u || bt.brp > 1024u || bt.prop_seg > 16u ||
          bt.phase_seg1 > 16u - bt.prop_seg || bt.prop_seg + bt.phase_seg1 < 1u ||
          bt.phase_seg2 < 1u || bt.phase_seg2 > 8u || bt.sjw < 1u || bt.sjw > 4u ||
          bt.sjw > bt.phase_seg2)
      {
        args_valid = false;
      }
    }

    if (!args_valid)
    {
      ec = ErrorCode::ARG_ERR;
    }
    else
    {
      // 进入重配流程前关闭软件发送门控，阻止高优先级上下文在停机/重配窗口写邮箱。
      // Close the TX gate before reconfiguring so concurrent contexts cannot load
      // mailboxes during Init/reconfig windows.
      controller_normal_.store(0U, std::memory_order_release);

      // 进入初始化模式（若超时，WCH SDK 已置位 INRQ，不得启动发送）。
      // Enter initialization mode (on timeout WCH SDK leaves INRQ set; do not kick TX).
      if (CAN_OperatingModeRequest(instance_, CAN_OperatingMode_Initialization) ==
          CAN_ModeStatus_Failed)
      {
        ec = ErrorCode::FAILED;
      }
      else
      {
        CAN_InitTypeDef init;
        fill_ch32_can_init(cfg, init);

        if (CAN_Init(instance_, &init) == CAN_InitStatus_Success)
        {
          // CAN_Init 已将新配置写入硬件寄存器；若首次或重试切回 Normal 成功，
          // 硬件已按新配置生效，同步更新 cfg_cache_ 并返回 OK。
          // Hardware registers now hold cfg; if entering Normal succeeds (initial or
          // retry), commit cfg_cache_ and report OK to keep cache/HW in sync.
          if (CAN_OperatingModeRequest(instance_, CAN_OperatingMode_Normal) ==
                  CAN_ModeStatus_Success ||
              CAN_OperatingModeRequest(instance_, CAN_OperatingMode_Normal) ==
                  CAN_ModeStatus_Success)
          {
            cfg_cache_ = cfg;
            kick_tx = true;
            ec = ErrorCode::OK;
          }
          else
          {
            ec = ErrorCode::FAILED;
          }
        }
        else
        {
          ec = ErrorCode::FAILED;
          // WCH CAN_Init 在退出 INAK 超时前已改写 CTLR/BTIMR；仅当用既有 cfg_cache_
          // 成功回滚并重新切回 Normal 后才恢复发送，避免按新波特率发包且缓存失步。
          // WCH CAN_Init overwrites CTLR/BTIMR before timing out; roll back to cfg_cache_
          // before re-entering Normal and kicking TX.
          if (has_valid_cache)
          {
            CAN_InitTypeDef rollback_init;
            fill_ch32_can_init(cfg_cache_, rollback_init);
            if (CAN_Init(instance_, &rollback_init) == CAN_InitStatus_Success &&
                CAN_OperatingModeRequest(instance_, CAN_OperatingMode_Normal) ==
                    CAN_ModeStatus_Success)
            {
              kick_tx = true;
            }
          }
        }
      }
    }
  }

  // 仅当本次停机重配或失败恢复已确认切回 Normal 模式时，在恢复 IRQ 后打开门控并触发
  // TxService() 续发挂起帧；ARG_ERR 与进入 Init 失败路径不附加额外发送动作。
  // Re-open the TX gate and kick TxService() after IRQ restore only when this call
  // confirmed transition back to Normal mode.
  if (kick_tx)
  {
    controller_normal_.store(1U, std::memory_order_release);
    TxService(false);
  }

  return ec;
}

uint32_t CH32CAN::GetClockFreq() const
{
  RCC_ClocksTypeDef clocks{};
  RCC_GetClocksFreq(&clocks);
  return clocks.PCLK1_Frequency;
}

inline void CH32CAN::BuildTxMsg(const ClassicPack& p, CanTxMsg& m)
{
  const bool IS_EXT = (p.type == Type::EXTENDED) || (p.type == Type::REMOTE_EXTENDED);
  const bool IS_RTR =
      (p.type == Type::REMOTE_STANDARD) || (p.type == Type::REMOTE_EXTENDED);

  m.DLC = (p.dlc <= 8u) ? static_cast<uint8_t>(p.dlc) : 8u;
  m.IDE = IS_EXT ? CAN_ID_EXT : CAN_ID_STD;
  m.RTR = IS_RTR ? CAN_RTR_REMOTE : CAN_RTR_DATA;

  m.StdId = IS_EXT ? 0u : (p.id & 0x7FFu);
  m.ExtId = IS_EXT ? (p.id & 0x1FFFFFFFu) : 0u;

  std::memcpy(m.Data, p.data, 8);
}

void CH32CAN::TxService(bool in_isr)
{
  if (instance_ == nullptr)
  {
    return;
  }

  constexpr uint32_t TX_EVENT = 1U;

  tx_service_.Invoke(
      TX_EVENT, in_isr,
      [this](uint32_t, bool)
      {
        constexpr uint32_t TME_MASK =
            (CAN_TSTATR_TME0 | CAN_TSTATR_TME1 | CAN_TSTATR_TME2);
        constexpr uint32_t CTLR_NOT_NORMAL = (CAN_CTLR_INRQ | CAN_CTLR_SLEEP);
        constexpr uint32_t STATR_NOT_NORMAL = (CAN_STATR_INAK | CAN_STATR_SLAK);

        while (controller_normal_.load(std::memory_order_acquire) != 0U &&
               (instance_->CTLR & CTLR_NOT_NORMAL) == 0u &&
               (instance_->STATR & STATR_NOT_NORMAL) == 0u &&
               (instance_->TSTATR & TME_MASK) != 0u)
        {
          ClassicPack p{};
          if (tx_retry_valid_)
          {
            p = tx_retry_pack_;
          }
          else if (tx_queue_.Get(p) != ErrorCode::OK)
          {
            break;
          }

          BuildTxMsg(p, tx_msg_);

          uint8_t mb = CAN_Transmit(instance_, &tx_msg_);
          if (mb == CAN_TxStatus_NoMailBox)
          {
            tx_retry_pack_ = p;
            tx_retry_valid_ = true;
            break;
          }

          tx_retry_valid_ = false;
        }
      });
}

ErrorCode CH32CAN::AddMessage(const ClassicPack& pack)
{
  if (pack.type == Type::ERROR)
  {
    return ErrorCode::ARG_ERR;
  }

  if (tx_queue_.Put(pack) != ErrorCode::OK)
  {
    return ErrorCode::FULL;
  }

  TxService(false);
  return ErrorCode::OK;
}

void CH32CAN::ProcessTxInterrupt()
{
#ifdef CAN_IT_TME
  if (instance_ == nullptr)
  {
    return;
  }

  if (CAN_GetITStatus(instance_, CAN_IT_TME) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_TME);
    TxService(true);
  }
#else
  TxService(true);
#endif
}

void CH32CAN::ProcessRxInterrupt()
{
  if (instance_ == nullptr)
  {
    return;
  }

  bool rx_overrun = false;
#ifdef CAN_FLAG_FOV0
  if (fifo_ == 0u && CAN_GetFlagStatus(instance_, CAN_FLAG_FOV0) != RESET)
  {
    CAN_ClearFlag(instance_, CAN_FLAG_FOV0);
    rx_overrun = true;
  }
#endif
#ifdef CAN_FLAG_FOV1
  if (fifo_ == 1u && CAN_GetFlagStatus(instance_, CAN_FLAG_FOV1) != RESET)
  {
    CAN_ClearFlag(instance_, CAN_FLAG_FOV1);
    rx_overrun = true;
  }
#endif
#ifdef CAN_IT_FOV0
  if (fifo_ == 0u && CAN_GetITStatus(instance_, CAN_IT_FOV0) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_FOV0);
    rx_overrun = true;
  }
#endif
#ifdef CAN_IT_FOV1
  if (fifo_ == 1u && CAN_GetITStatus(instance_, CAN_IT_FOV1) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_FOV1);
    rx_overrun = true;
  }
#endif
  if (rx_overrun)
  {
    ClassicPack overrun_pack{};
    overrun_pack.type = Type::ERROR;
    overrun_pack.dlc = 0u;
    overrun_pack.id = static_cast<uint32_t>(CAN::ErrorID::CAN_ERROR_ID_RX_OVERRUN);
    OnMessage(overrun_pack, true);
  }

  // 先排空 RX FIFO，再确认 RX 挂起标志。
  // Drain the RX FIFO first, then acknowledge RX pending flags.
  while (CAN_MessagePending(instance_, fifo_) != 0u)
  {
    CAN_Receive(instance_, fifo_, &rx_msg_);

    ClassicPack p{};
    if (rx_msg_.IDE == CAN_ID_STD)
    {
      p.id = rx_msg_.StdId;
      p.type = Type::STANDARD;
    }
    else
    {
      p.id = rx_msg_.ExtId;
      p.type = Type::EXTENDED;
    }

    if (rx_msg_.RTR == CAN_RTR_REMOTE)
    {
      p.type = (p.type == Type::STANDARD) ? Type::REMOTE_STANDARD : Type::REMOTE_EXTENDED;
    }

    p.dlc = (rx_msg_.DLC <= 8u) ? rx_msg_.DLC : 8u;
    std::memcpy(p.data, rx_msg_.Data, 8);

    OnMessage(p, true);
  }

  // 确认 RX 挂起标志。
  // Acknowledge RX pending flags.
#ifdef CAN_IT_FMP0
  if (fifo_ == 0u)
  {
    if (CAN_GetITStatus(instance_, CAN_IT_FMP0) != RESET)
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FMP0);
    }
  }
#endif
#ifdef CAN_IT_FMP1
  if (fifo_ == 1u)
  {
    if (CAN_GetITStatus(instance_, CAN_IT_FMP1) != RESET)
    {
      CAN_ClearITPendingBit(instance_, CAN_IT_FMP1);
    }
  }
#endif
}

void CH32CAN::ProcessErrorInterrupt()
{
  if (instance_ == nullptr)
  {
    return;
  }

  // 在清 pending 位前先快照错误标志和 LEC。
  // Snapshot error flags and LEC before clearing pending bits.
  const bool BOF = (CAN_GetFlagStatus(instance_, CAN_FLAG_BOF) != RESET);
  const bool EPV = (CAN_GetFlagStatus(instance_, CAN_FLAG_EPV) != RESET);
  const bool EWG = (CAN_GetFlagStatus(instance_, CAN_FLAG_EWG) != RESET);
  const uint8_t LEC = CAN_GetLastErrorCode(instance_);

#ifdef CAN_IT_LEC
  if (CAN_GetITStatus(instance_, CAN_IT_LEC) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_LEC);
  }
#endif
#ifdef CAN_IT_ERR
  if (CAN_GetITStatus(instance_, CAN_IT_ERR) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_ERR);
  }
#endif
#ifdef CAN_IT_BOF
  if (CAN_GetITStatus(instance_, CAN_IT_BOF) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_BOF);
  }
#endif
#ifdef CAN_IT_EPV
  if (CAN_GetITStatus(instance_, CAN_IT_EPV) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_EPV);
  }
#endif
#ifdef CAN_IT_EWG
  if (CAN_GetITStatus(instance_, CAN_IT_EWG) != RESET)
  {
    CAN_ClearITPendingBit(instance_, CAN_IT_EWG);
  }
#endif

  ClassicPack p{};
  p.type = Type::ERROR;
  p.dlc = 0u;

  CAN::ErrorID eid = CAN::ErrorID::CAN_ERROR_ID_GENERIC;

  if (BOF)
  {
    eid = CAN::ErrorID::CAN_ERROR_ID_BUS_OFF;
  }
  else if (EPV)
  {
    eid = CAN::ErrorID::CAN_ERROR_ID_ERROR_PASSIVE;
  }
  else if (EWG)
  {
    eid = CAN::ErrorID::CAN_ERROR_ID_ERROR_WARNING;
  }
  else
  {
    switch (LEC)
    {
      case CAN_ErrorCode_StuffErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_STUFF;
        break;
      case CAN_ErrorCode_FormErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_FORM;
        break;
      case CAN_ErrorCode_ACKErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_ACK;
        break;
      case CAN_ErrorCode_BitRecessiveErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_BIT1;
        break;
      case CAN_ErrorCode_BitDominantErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_BIT0;
        break;
      case CAN_ErrorCode_CRCErr:
        eid = CAN::ErrorID::CAN_ERROR_ID_CRC;
        break;
      default:
        eid = CAN::ErrorID::CAN_ERROR_ID_OTHER;
        break;
    }
  }

  p.id = static_cast<uint32_t>(eid);
  OnMessage(p, true);
}

ErrorCode CH32CAN::GetErrorState(CAN::ErrorState& state) const
{
  if (instance_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }

  state.rx_error_counter = CAN_GetReceiveErrorCounter(instance_);
  state.tx_error_counter = CAN_GetLSBTransmitErrorCounter(instance_);

  state.bus_off = (CAN_GetFlagStatus(instance_, CAN_FLAG_BOF) != RESET);
  state.error_passive = (CAN_GetFlagStatus(instance_, CAN_FLAG_EPV) != RESET);
  state.error_warning = (CAN_GetFlagStatus(instance_, CAN_FLAG_EWG) != RESET);

  return ErrorCode::OK;
}

#if defined(CAN1)
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_TX_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_TX_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN1])
  {
    can->ProcessTxInterrupt();
  }
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_RX1_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_RX1_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN1])
  {
    can->ProcessRxInterrupt();
  }
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_SCE_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN1_SCE_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN1])
  {
    can->ProcessErrorInterrupt();
  }
}
#endif

#if LIBXR_CH32_HAS_CAN2
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_TX_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_TX_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN2])
  {
    can->ProcessTxInterrupt();
  }
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_RX0_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_RX0_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN2])
  {
    can->ProcessRxInterrupt();
  }
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_RX1_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_RX1_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN2])
  {
    can->ProcessRxInterrupt();
  }
}

// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_SCE_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));
// NOLINTNEXTLINE(readability-identifier-naming)
extern "C" void CAN2_SCE_IRQHandler(void)
{
  if (auto* can = LibXR::CH32CAN::map[CH32_CAN2])
  {
    can->ProcessErrorInterrupt();
  }
}
#endif
