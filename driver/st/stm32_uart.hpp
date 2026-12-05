#pragma once

#include <atomic>

#include "main.h"
#include "stm32_uart_gpdma.hpp"
#include "stm32_uart_wrap.hpp"

#ifdef HAL_UART_MODULE_ENABLED

#if defined(USART_ISR_TEACK) || defined(USART_ISR_REACK)
#define LIBXR_STM32_UART_ASYNC_ACK 1
#endif

#if defined(LIBXR_STM32_UART_ASYNC_ACK)
#include "driver_async_condition.hpp"
#endif

#ifdef UART
#undef UART
#endif

#include "double_buffer.hpp"
#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "uart.hpp"

typedef enum : uint8_t
{
#ifdef USART1
  STM32_USART1,
#endif
#ifdef USART2
  STM32_USART2,
#endif
#ifdef USART3
  STM32_USART3,
#endif
#ifdef USART4
  STM32_USART4,
#endif
#ifdef USART5
  STM32_USART5,
#endif
#ifdef USART6
  STM32_USART6,
#endif
#ifdef USART7
  STM32_USART7,
#endif
#ifdef USART8
  STM32_USART8,
#endif
#ifdef USART9
  STM32_USART9,
#endif
#ifdef USART10
  STM32_USART10,
#endif
#ifdef USART11
  STM32_USART11,
#endif
#ifdef USART12
  STM32_USART12,
#endif
#ifdef USART13
  STM32_USART13,
#endif
#ifdef UART1
  STM32_UART1,
#endif
#ifdef UART2
  STM32_UART2,
#endif
#ifdef UART3
  STM32_UART3,
#endif
#ifdef UART4
  STM32_UART4,
#endif
#ifdef UART5
  STM32_UART5,
#endif
#ifdef UART6
  STM32_UART6,
#endif
#ifdef UART7
  STM32_UART7,
#endif
#ifdef UART8
  STM32_UART8,
#endif
#ifdef UART9
  STM32_UART9,
#endif
#ifdef UART10
  STM32_UART10,
#endif
#ifdef UART11
  STM32_UART11,
#endif
#ifdef UART12
  STM32_UART12,
#endif
#ifdef UART13
  STM32_UART13,
#endif
#ifdef LPUART1
  STM32_LPUART1,
#endif
#ifdef LPUART2
  STM32_LPUART2,
#endif
#ifdef LPUART3
  STM32_LPUART3,
#endif
  STM32_UART_NUMBER,
  STM32_UART_ID_ERROR
} stm32_uart_id_t;

/// 获取 UART 外设基址对应的驱动实例编号 / Get the driver instance ID for a UART base
/// address.
stm32_uart_id_t stm32_uart_get_id(USART_TypeDef* addr);

/// 获取 UART 外设基址对应的 NVIC 中断号 / Get the NVIC IRQ number for a UART base
/// address.
IRQn_Type stm32_uart_get_irq(USART_TypeDef* addr);

/// 链接期包装后的 UART 中断分发入口 / Dispatch hook invoked by wrapped
/// HAL_UART_IRQHandler.
extern "C" void libxr_stm32_uart_irq_dispatch(UART_HandleTypeDef* huart,
                                              void (*real_handler)(UART_HandleTypeDef*));

namespace LibXR
{
/**
 * @brief 使用循环接收 DMA 和双缓冲发送的 STM32 串口
 *        / STM32 UART with circular RX DMA and double-buffered TX.
 *
 * 写请求完整复制到发送缓冲半区后完成，DMA 完成仅释放半区。接收持续运行，
 * 按 DMA 位置变化向 ReadPort 发布数据；软件队列放不下的部分作为接收溢出丢弃。
 * 构造期间会在暂时屏蔽串口全局 NVIC 中断的状态下启动初始接收 DMA；构造完成后，
 * 任意优先级中断或任务调用 Write/SetConfig 时仅登记事件并软触发串口全局中断，
 * LibXR 侧对 HAL 句柄、DMA 启动/中止与 D-Cache 的操作统一在串口全局中断上下文
 * 串行推进；ST HAL 自身的 DMA 完成/错误回调仍在同抢占优先级的 DMA 中断内执行。
 * Writes complete once copied into a TX half; DMA completion only releases that half.
 * RX runs continuously and publishes observed DMA bytes to ReadPort, discarding any
 * overflow beyond available software capacity. During construction, initial RX DMA is
 * armed while masking the UART global NVIC IRQ; after construction completes, calls to
 * Write/SetConfig from tasks or ISRs of any priority only record an event bit and pend
 * the UART global IRQ, so all post-construction LibXR-side HAL calls, DMA control, and
 * D-Cache maintenance run serialized inside the wrapped UART global IRQ, while ST HAL's
 * own DMA callbacks run in the same-priority DMA IRQ.
 *
 * @pre 调用遵守 ReadPort/WritePort 约定；DMA 缓冲区满足平台访问和对齐要求，运行期间有效。
 *      Follow the port contracts. DMA buffers must meet platform access/alignment
 *      requirements and remain valid throughout operation.
 * @pre 使用 HAL 默认回调模式（USE_HAL_UART_REGISTER_CALLBACKS == 0）；串口全局中断与
 *      其 TX/RX DMA 中断具有相同抢占优先级，构造前须已在 NVIC 中使能串口全局中断，且
 *      链接器 `--wrap=HAL_UART_IRQHandler` 生效（并关闭相关单元的 LTO）。在 USART v2/v3
 *      系列（LIBXR_STM32_UART_ASYNC_ACK）上构造前须已登记 DriverAsyncCondition 节拍源。
 *      若串口全局中断被 BASEPRI/PRIMASK 屏蔽（如 FreeRTOS 调度前），已投递事件将延迟
 *      到中断取消屏蔽后执行。
 *      Default HAL callbacks are active (USE_HAL_UART_REGISTER_CALLBACKS == 0); UART and
 *      its TX/RX DMA IRQs share the same preemption priority; the UART global IRQ is
 *      enabled in NVIC before construction; and linker `--wrap=HAL_UART_IRQHandler` is
 *      active with LTO disabled on HAL UART and wrapper sources. On USART v2/v3 families
 *      (LIBXR_STM32_UART_ASYNC_ACK), a DriverAsyncCondition tick source must be
 *      registered prior to construction. If the UART IRQ is masked by BASEPRI or PRIMASK
 *      (such as in FreeRTOS before the scheduler starts), posted events wait until it is
 *      unmasked.
 * @pre H5 的 RX 句柄已挂接静止的循环链表，缓冲区长度是 4 的倍数，每段不超过
 *      65535 字节；TX 使用普通单次 DMA。
 *      On H5, RX starts with a stopped circular seed list. The buffer size is a multiple
 *      of four, with at most 65535 bytes per node; TX uses normal one-shot DMA.
 */
class STM32UART : public UART
{
  friend void ::libxr_stm32_uart_irq_dispatch(UART_HandleTypeDef* huart,
                                              void (*real_handler)(UART_HandleTypeDef*));

 public:
  /// 通知后端处理已提交的写请求 / Notify the backend of released writes.
  static void WriteFun(WritePort& port, bool in_isr);

  /**
   * @brief 构造串口并关联 DMA 缓冲区 / Construct a UART with DMA buffers.
   * @param uart_handle 已初始化的 HAL 句柄 / Initialized HAL handle.
   * @param dma_buff_rx 接收 DMA 缓冲区 / RX DMA buffer.
   * @param dma_buff_tx 双缓冲发送存储，每半区容纳一个请求 / TX storage, one request per
   * half.
   * @param tx_queue_size 写请求队列容量，启用发送时须大于零 / Positive TX request
   * capacity.
   */
  STM32UART(UART_HandleTypeDef* uart_handle, RawData dma_buff_rx, RawData dma_buff_tx,
            uint32_t tx_queue_size = 5);

  /**
   * @brief 提交串口配置请求 / Submit a UART configuration request.
   * @param config 目标配置 / Requested configuration.
   * @param in_isr 当前调用是否在中断中 / Whether this call is in an ISR.
   * @return 接纳返回 OK，配置槽被占用返回 BUSY，参数不支持返回 ARG_ERR 或 NOT_SUPPORT。
   *         OK on admission, BUSY for an occupied slot, ARG_ERR or NOT_SUPPORT for
   *         unsupported settings.
   * @note 接纳后在发送空闲且中止活动接收 DMA 后应用；不保证返回前已经生效。
   *       Applies when TX is idle after stopping active RX DMA. May apply after return.
   */
  ErrorCode SetConfig(UART::Configuration config, bool in_isr = false) override;

  /// 初始化循环接收 DMA 并检查启动结果 / Initialize circular RX DMA and check startup.
  void SetRxDMA(bool in_isr = false);
  /// 通知发送完成，交给后端释放半区 / Notify TX completion to release the active half.
  void TxCompleteIRQHandler();
  /// 通知接收位置变化 / Notify RX position changes.
  void RxEventIRQHandler();
  /// 通知错误，由后端处理器启动中止 / Report an error; the service initiates the abort.
  void ErrorIRQHandler();
  /// 通知 HAL 中止完成，由后端恢复收发 / Notify HAL abort completion for backend
  /// recovery.
  void AbortCompleteIRQHandler();

  /// 接收字节队列与读请求 / RX byte queue and read requests.
  ReadPort _read_port;
  /// 写请求及发送字节队列 / Write requests and TX byte queue.
  WritePort _write_port;

  /// 调用者提供的接收 DMA 缓冲区 / Caller-provided RX DMA buffer.
  RawData dma_buff_rx_;
  /// 当前与待发送的 DMA 半区 / Active and pending TX DMA halves.
  DoubleBuffer dma_buff_tx_;

  /// 上次已处理的 DMA 接收位置 / Last processed RX DMA position.
  size_t last_rx_pos_ = 0;

  UART_HandleTypeDef* uart_handle_;  ///< HAL UART 句柄 / HAL UART handle.

  /// 发送半区是否在使用，仅后端处理器访问 / TX half in use; service-only access.
  bool tx_busy_ = false;

  stm32_uart_id_t id_ =
      STM32_UART_ID_ERROR;  ///< STM32 UART 实例编号 / STM32 UART instance ID.

  static STM32UART* map[STM32_UART_NUMBER];  ///< 按实例 ID 索引的驱动映射表 / Driver map
                                             ///< indexed by UART ID. NOLINT

 private:
  /// 待应用配置的发布阶段 / Pending configuration publication phase.
  enum class ConfigState : uint32_t
  {
    EMPTY = 0U,
    RESERVED = 1U,
    PUBLISHED = 2U,
  };

  static constexpr uint32_t IN_HAL_IRQ_BIT = 1U << 31U;
  static constexpr uint32_t EVENT_TX_WRITE = 1U << 0U;
  static constexpr uint32_t EVENT_TX_DONE = 1U << 1U;
  static constexpr uint32_t EVENT_CONFIG = 1U << 2U;
  static constexpr uint32_t EVENT_RX_WORK = 1U << 3U;
  static constexpr uint32_t EVENT_ABORT = 1U << 4U;
  static constexpr uint32_t EVENT_ERROR = 1U << 5U;
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  static constexpr uint32_t EVENT_CONFIG_READY = 1U << 6U;
  static constexpr uint32_t CONFIG_ACK_TIMEOUT_MS = 100U;
  static bool ConfigAckCheck(void* arg);
  static void ConfigAckDone(void* arg, ErrorCode result);
  [[nodiscard]] bool IsConfigAckReady() const;
#endif
#if defined(LIBXR_STM32_UART_GPDMA)
  static void DmaAbortCallback(DMA_HandleTypeDef* dma_handle);
#endif

  /// 登记事件并在未处于 UART HAL 中断时软触发其 NVIC 中断 / Record event bits and pend
  /// the UART NVIC IRQ if not inside the wrapped HAL IRQ handler.
  void PostEvent(uint32_t events) noexcept;
  /// 由包装后的 HAL_UART_IRQHandler 调用，先执行原始中断再排空挂起事件 / Called by
  /// wrapped HAL_UART_IRQHandler; runs the real HAL handler then drains pending events.
  void HandleWrappedIrq(UART_HandleTypeDef* huart,
                        void (*real_handler)(UART_HandleTypeDef*));

  /// 启动或接续硬件中止，由串行处理器调用 / Start or join a hardware abort from the
  /// service.
  void BeginAbort(bool in_isr);
  /// 完成配置重载：复位接收游标、重启接收 DMA 并释放配置槽 / Complete config reload.
  void FinishConfigReload(bool in_isr);

  /// 串行处理收发和配置通知 / Serialize RX, TX, and configuration progress.
  void HandleService(uint32_t events, bool in_isr);
  /// 是否有待应用的配置请求 / Whether a configuration update is queued or active.
  [[nodiscard]] bool HasPendingConfig() const noexcept
  {
    return config_state_.load(std::memory_order_acquire) != ConfigState::EMPTY;
  }
  /// 填充空闲发送半区并启动 DMA / Fill available TX halves and start DMA.
  void FillTx(bool in_isr);
  /// 释放已发送半区，不重复完成写请求 / Release the sent half without completing again.
  void HandleTxDone(bool in_isr);
  /// 启动当前半区发送 / Start transmitting the active half.
  void StartTxDma(bool in_isr);
  /// 应用已验证配置并检查 HAL 结果 / Apply validated settings and check HAL results.
  void ApplyConfig(UART::Configuration config, bool in_isr);
  /// 在发送空闲边界触发中止以准备重配 / Trigger abort at TX idle to reconfigure.
  void TryApplyConfig(bool in_isr);
  /// 复制可容纳的接收前缀，更新游标后发布 / Copy fitting RX bytes, advance, then publish.
  void HandleRxData(bool in_isr);

  IRQn_Type irqn_ = NonMaskableInt_IRQn;  ///< UART 全局中断号 / UART global NVIC IRQn.
  /// 高位 IN_HAL_IRQ_BIT 与低 31 位待处理事件掩码 / High bit IN_HAL_IRQ_BIT + low 31
  /// pending event bits.
  std::atomic<uint32_t> pending_events_{0U};
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  /// 非阻塞等待 USART TEACK/REACK 就绪 / Non-blocking wait for USART TEACK/REACK.
  DriverAsyncCondition config_ack_cond_;
#endif
  /// 中止完成前保留发送半区并暂停硬件操作，仅后端中断访问。
  /// Retain TX half and defer hardware operations until abort completes; service-only.
  bool abort_pending_ = false;
  /// 构造期环回挂起自检是否已通过包装入口 / Whether wrapped-IRQ loopback self-check ran.
  volatile bool wrap_verified_ = false;
#if defined(LIBXR_STM32_UART_ASYNC_ACK)
  /// 正在等待 TEACK/REACK，暂停收发直至就绪 / Waiting for TEACK/REACK before RX/TX.
  bool config_ack_pending_ = false;
  /// DriverAsyncCondition 完成结果 / Terminal result from DriverAsyncCondition.
  ErrorCode config_ack_result_ = ErrorCode::OK;
#endif
  /// 配置槽的并发发布状态 / Concurrent configuration slot state.
  std::atomic<ConfigState> config_state_{ConfigState::EMPTY};
  /// 由调用者发布、后端应用的配置 / Caller-published configuration for backend
  /// application.
  UART::Configuration pending_config_{};
#if defined(LIBXR_STM32_UART_GPDMA)
  STM32GpdmaUartAdapter gpdma_adapter_;
#endif
};

}  // namespace LibXR

#endif
