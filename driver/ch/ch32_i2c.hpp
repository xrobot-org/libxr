#pragma once

#include <cstdint>
#include <optional>

#include "libxr_def.hpp"
#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

#ifdef I2C
#undef I2C
#endif

#include "ch32_i2c_def.hpp"
#include "driver_async_condition.hpp"
#include "i2c.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"
#include "serialized_service.hpp"
#include "timebase.hpp"

namespace LibXR
{

/**
 * @class CH32I2C
 * @brief CH32 I2C 主机驱动实现，支持 7/10 位寻址与 DMA / 中断异步传输
 *        CH32 I2C master driver supporting 7/10-bit addressing and DMA / interrupt-driven
 *        asynchronous transfers.
 *
 * @note 在途异步传输的软超时通过 `DriverAsyncCondition`（见
 * `driver_async_condition.hpp`） 触发：FreeRTOS / ThreadX
 * 由系统层自动提供节拍；裸机工程须在首笔异步传输前调用
 *       `DriverAsyncCondition::RegisterTickSource()` 并按固定间隔调用 `OnTick()`
 * 才会启用看门狗。 In-flight async transfer timeouts use `DriverAsyncCondition`: FreeRTOS
 * and ThreadX provide the tick automatically, while bare-metal builds must call
 *       `DriverAsyncCondition::RegisterTickSource()` and `OnTick()` periodically before
 *       the first async transfer to enable the watchdog.
 *
 * @note 在途看门狗状态迁移（`STARTING -> RUNNING -> RETIRING`）：
 *       `StartAsyncTransfer()` 在 `Ch32IrqGuard` 内生成非零代际（跳过 `0U` 与
 *       `watchdog_armed_gen_` / `watchdog_timeout_gen_`），同域发出 `START`、开启
 *       `I2C_IT_EVT | I2C_IT_ERR` 并调用 `ArmAsyncWatchdogLocked()`（仅在
 *       `watchdog_armed_gen_ == 0U` 时占有 `async_timeout_cond_`）。超时触发时
 *       `OnTimeoutDone()` 在 `Ch32IrqGuard` 下发布 `watchdog_timeout_gen_`（若已被新代
 *       覆盖则按 `Timebase` 剩余毫秒重挂），执行 `fence iorw, iorw` 后挂起
 *       `CH32_I2C_ER_IRQ_MAP[id_]`。`ErrorIRQHandler()` 入口先清 `NVIC_ClearPendingIRQ`
 *       再进入 `ServiceInterrupt(false)`；嵌套失主时由 `irq_service_` 记录事件并仅在 EV
 *       分支屏蔽 `EVT | BUF`，唯一 owner 优先处理硬件 `IRQ_ERROR` 或正常终态，否则仲裁
 *       `watchdog_timeout_gen_ == watchdog_running_gen_`：调用
 * `DisarmAsyncWatchdogLocked()` 与 `RecoverAfterImmediateFailure(true)`（停
 * DMA、必要时重建外设、清零 `busy_`）后仅回调一次。 Watchdog state-transition contract
 * (`STARTING -> RUNNING -> RETIRING`): `StartAsyncTransfer()` allocates a non-zero
 * generation (skipping `0U`, `watchdog_armed_gen_`, and `watchdog_timeout_gen_`) and
 * commits `START`, `I2C_IT_EVT | I2C_IT_ERR`, and `ArmAsyncWatchdogLocked()` together
 * inside `Ch32IrqGuard` (calling `async_timeout_cond_.Start()` only when
 *       `watchdog_armed_gen_ == 0U`). On tick expiry, `OnTimeoutDone()` publishes
 *       `watchdog_timeout_gen_` under `Ch32IrqGuard` (or re-arms using remaining
 *       `Timebase` budget if superseded by a newer generation), executes `fence iorw,
 * iorw`, and pends `CH32_I2C_ER_IRQ_MAP[id_]`. `ErrorIRQHandler()` clears PFIC pending
 *       via `NVIC_ClearPendingIRQ` at entry before calling `ServiceInterrupt(false)`.
 *       Nested non-owners publish events to `irq_service_` (masking `EVT | BUF` on EV
 *       entry), while the single `irq_service_` owner prioritizes hardware `IRQ_ERROR` or
 *       normal completion and otherwise arbitrates `watchdog_timeout_gen_`: disarming via
 *       `DisarmAsyncWatchdogLocked()`, recovering via
 * `RecoverAfterImmediateFailure(true)` (DMA disable, controller reset when BUSY, clearing
 * `busy_`), and running one callback.
 */
class CH32I2C : public I2C
{
 public:
  /**
   * @brief 构造 I2C 驱动对象 / Construct I2C driver object
   * @details `slave_addr` 使用不带 R/W 位的原始 7 位或 10 位地址。
   *          `slave_addr` uses raw 7-bit or 10-bit addresses without the R/W bit.
   * @param id I2C 外设编号 / I2C peripheral ID.
   * @param dma_buff DMA 缓冲区（`enable_dma == false` 时可传空） / DMA staging buffer
   *                 (may be empty when `enable_dma == false`).
   * @param scl_port SCL 端口 / SCL GPIO port.
   * @param scl_pin SCL 引脚 / SCL GPIO pin.
   * @param sda_port SDA 端口 / SDA GPIO port.
   * @param sda_pin SDA 引脚 / SDA GPIO pin.
   * @param pin_remap 引脚重映射 / Pin remap configuration.
   * @param default_clock_hz 默认时钟频率 (Hz) / Default clock frequency in Hz.
   * @param ten_bit_addr 是否启用 10 位地址 / Enable 10-bit addressing.
   * @param irq_priority 可选 PFIC 原始 `IPRIOR` 编码字节（非逻辑等级；有效位主要在
   *                     `[7:5]`，抢占/子优先级划分取决于芯片与嵌套配置），用于所启用的
   *                     DMA 与 I2C 中断线；留空（`std::nullopt`）保持 BSP 当前配置。
   * / Optional raw PFIC `IPRIOR` byte (not an unshifted level; effective bits are mainly
   * `[7:5]`, split per chip/nesting config) for enabled DMA and I2C IRQs;
   * `std::nullopt` keeps BSP settings.
   * @param enable_dma 是否启用 DMA（false 时全程使用纯中断异步传输） / Whether to enable
   *                   DMA (when false, transfers use interrupt-driven async mode).
   */
  CH32I2C(ch32_i2c_id_t id, RawData dma_buff, GPIO_TypeDef* scl_port, uint16_t scl_pin,
          GPIO_TypeDef* sda_port, uint16_t sda_pin, uint32_t pin_remap = 0,
          uint32_t default_clock_hz = 400000, bool ten_bit_addr = false,
          std::optional<uint8_t> irq_priority = std::nullopt, bool enable_dma = true);

  ErrorCode Read(uint16_t slave_addr, RawData read_data, Callback callback,
                 bool in_isr = false) override;

  ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                  Callback callback, bool in_isr = false) override;

  ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data, RawData read_data,
                      Callback callback, bool in_isr = false) override;

  ErrorCode SetConfig(Configuration config) override;

  /// DMA 接收中断回调入口 / DMA RX interrupt handler entry.
  void RxDmaIRQHandler();
  /// DMA 发送中断回调入口 / DMA TX interrupt handler entry.
  void TxDmaIRQHandler();

  /// 事件中断回调 / I2C event IRQ callback
  void EventIRQHandler();

  /// 错误中断回调 / I2C error IRQ callback
  void ErrorIRQHandler();

  static CH32I2C* map_[CH32_I2C_NUMBER];  ///< 按 I2C 外设 ID 索引的驱动实例表 / Driver
                                          ///< instance lookup table indexed by I2C ID.

 private:
  /// 默认超时（微秒） / Default timeout in microseconds
  static constexpr uint32_t K_DEFAULT_TIMEOUT_US = 20000;  // 20ms

  inline bool Busy() const
  {
    return busy_ || (enable_dma_ &&
                     ((dma_rx_channel_->CNTR != 0) || (dma_tx_channel_->CNTR != 0)));
  }

  inline bool IsValidSlaveAddress(uint16_t slave_addr) const
  {
    return slave_addr <= (ten_bit_addr_ ? 0x3FFU : 0x7FU);
  }

  static inline uint8_t Addr7ToAddr8(uint16_t addr7)
  {
    // WCH SPL 在 I2C_Send7bitAddress 中仅更新 bit0(R/W)。
    // WCH SPL updates only bit0 (R/W) in I2C_Send7bitAddress.
    DEV_ASSERT(addr7 <= 0x7F);
    return static_cast<uint8_t>(((addr7 & 0x7F) << 1) & 0xFE);
  }

  static inline uint16_t Addr10Clamp(uint16_t addr10)
  {
    DEV_ASSERT(addr10 <= 0x3FF);
    return static_cast<uint16_t>(addr10 & 0x3FF);
  }

  bool WaitFlag(uint32_t flag, FlagStatus st, uint32_t timeout_us = K_DEFAULT_TIMEOUT_US);

  void ClearAddrFlag();

  void StartTxDma(uint32_t len);
  void StartRxDma(uint32_t len);

  // Caller has either checked idle state or stopped DMA for recovery.
  void ApplyConfig(Configuration config);

  enum : uint32_t
  {
    IRQ_RX_DONE = 1U,
    IRQ_TX_DONE = 2U,
    IRQ_ERROR = 4U,
    IRQ_EVENT = 8U,
    IRQ_CHECK = 16U
  };

  enum class AsyncState : uint8_t
  {
    IDLE = 0,
    START_TX,
    ADDR10_WR,
    ADDR_TX,
    TX_IT,
    START_RX,
    ADDR_RX,
    TX_DMA,
    TX_WAIT_BTF,
    RX_DMA,
    RX_IT
  };

  bool HasMoreTxBytes() const;
  bool NextTxByte(uint8_t& out);
  uint32_t CaptureInterruptEvents();
  void ServiceInterrupt(bool from_event = false);
  ErrorCode StartAsyncTransfer(uint16_t slave_addr, ConstRawData tx_prefix,
                               ConstRawData tx_data, RawData rx_data, bool read,
                               Callback callback, bool in_isr);
  SerializedService irq_service_;
  void RecoverAfterImmediateFailure(bool in_isr = false);
  uint32_t NextAsyncGenerationLocked();
  void ArmAsyncWatchdogLocked(uint32_t transfer_gen, uint32_t timeout_ms);
  void DisarmAsyncWatchdogLocked();
  static bool OnTimeoutCheck(void* arg);
  static void OnTimeoutDone(void* arg, ErrorCode result);

 public:
  I2C_TypeDef* instance_;  ///< CH32 I2C 外设寄存器基址 / I2C peripheral registers.
  DMA_Channel_TypeDef* dma_rx_channel_;  ///< RX DMA 通道 / RX DMA channel.
  DMA_Channel_TypeDef* dma_tx_channel_;  ///< TX DMA 通道 / TX DMA channel.
  ch32_i2c_id_t id_;                     ///< I2C 实例编号 / I2C instance ID.
  bool enable_dma_ = true;               ///< 是否启用 DMA / DMA enable flag.

  RawData dma_buff_;  ///< 内部 DMA 暂存缓冲区 / Internal DMA staging buffer.

  Callback completion_;  ///< 当前异步传输完成回调 / Pending transfer completion callback.
  RawData read_buff_;    ///< 当前读请求目标缓冲区 / Active read destination buffer.
  bool read_ =
      false;  ///< 当前传输方向标志（true 为读） / Current direction flag (true for read).
  bool busy_ = false;  ///< 传输忙碌标志 / Active transfer busy flag.
  bool recovering_ =
      false;  ///< 总线错误恢复中标志 / Bus error recovery in progress flag.

  GPIO_TypeDef* scl_port_;  ///< SCL 引脚端口 / SCL GPIO port.
  uint16_t scl_pin_;        ///< SCL 引脚掩码 / SCL GPIO pin mask.
  GPIO_TypeDef* sda_port_;  ///< SDA 引脚端口 / SDA GPIO port.
  uint16_t sda_pin_;        ///< SDA 引脚掩码 / SDA GPIO pin mask.

  Configuration cfg_{400000};  ///< 当前 I2C 时钟配置 / Current I2C clock configuration.

  bool ten_bit_addr_ =
      false;  ///< 是否启用 10 位从机地址 / Whether 10-bit slave addressing is enabled.
  AsyncState async_state_ =
      AsyncState::IDLE;             ///< 异步状态机状态 / Async state machine state.
  uint16_t async_slave_addr_ = 0U;  ///< 异步传输目标从机地址 / Async slave address.
  const uint8_t* async_tx_segs_[2] = {nullptr,
                                      nullptr};  ///< 异步发送段指针 / Async TX segments.
  uint32_t async_tx_lens_[2] = {0U, 0U};  ///< 异步发送段长度 / Async TX segment lengths.
  uint8_t async_tx_seg_idx_ = 0U;         ///< 当前发送段索引 / Active TX segment index.
  uint32_t async_tx_seg_off_ = 0U;  ///< 当前段内偏移 / Offset inside active TX segment.
  uint32_t async_tx_total_ = 0U;    ///< 发送阶段总字节数 / Total TX bytes.
  uint32_t async_data_len_ = 0U;    ///< 接收阶段字节数 / Active RX byte count.
  uint32_t async_rx_idx_ = 0U;      ///< 中断接收索引 / Interrupt RX byte index.
  ErrorCode last_err_ =
      ErrorCode::OK;  ///< 最近异步错误码 / Last latched async error code.
  DriverAsyncCondition
      async_timeout_cond_;  ///< 在途传输看门狗 / Active transfer timeout watchdog.
  uint32_t async_generation_ =
      0U;  ///< 异步传输代际计数 / Async transfer generation counter.
  uint32_t watchdog_running_gen_ = 0U;  ///< 看门狗视角的当前在途传输代际（0 为空闲） /
                                        ///< Active transfer gen for watchdog.
  uint32_t watchdog_armed_gen_ =
      0U;  ///< 独占绑定到 async_timeout_cond_ 的代际令牌 / Exclusive wait token.
  uint32_t watchdog_timeout_gen_ =
      0U;  ///< 已触发待由 I2C ER IRQ 处理的超时代际 / Pending timed-out generation.
  uint32_t watchdog_budget_ms_ =
      0U;  ///< 当前在途传输的超时预算（毫秒） / Current transfer timeout budget (ms).
  uint32_t watchdog_start_ms_ =
      0U;  ///< 当前在途传输起始时间戳（毫秒） / Transfer start timestamp (ms).
};

}  // namespace LibXR
