#pragma once

#include <type_traits>
#include <utility>

#include "main.h"

#ifdef HAL_I2C_MODULE_ENABLED

#ifdef I2C
#undef I2C
#endif

#include "driver_async_condition.hpp"
#include "i2c.hpp"
#include "libxr_assert.hpp"

typedef enum
{
#ifdef I2C1
  STM32_I2C1,
#endif
#ifdef I2C2
  STM32_I2C2,
#endif
#ifdef I2C3
  STM32_I2C3,
#endif
#ifdef I2C4
  STM32_I2C4,
#endif
#ifdef I2C5
  STM32_I2C5,
#endif
#ifdef I2C6
  STM32_I2C6,
#endif
#ifdef I2C7
  STM32_I2C7,
#endif
#ifdef I2C8
  STM32_I2C8,
#endif
  STM32_I2C_NUMBER,
  STM32_I2C_ID_ERROR
} stm32_i2c_id_t;

stm32_i2c_id_t STM32_I2C_GetID(I2C_TypeDef* hi2c);  // NOLINT

namespace LibXR
{
/**
 * @brief STM32 I2C 驱动实现 / STM32 I2C driver implementation
 */
class STM32I2C : public I2C
{
 public:
  /**
   * @brief 构造 I2C 对象 / Construct I2C object
   * @param hi2c HAL I2C 句柄 / HAL I2C handle
   * @param buff 内部暂存缓冲区（用于 DMA 与两段写拼包；带 D-Cache 且启用 DMA 时须按缓存行
   *             地址与长度对齐） / Internal staging buffer (used for DMA and two-part
   * writes; cache-line aligned address and size multiple on D-Cache MCUs with DMA)
   * @note 构造前需启用对应 I2C 中断（独立 `EV`/`ER` 向量的 STM32 须同时使能并接入
   *       `HAL_I2C_EV_IRQHandler` 与 `HAL_I2C_ER_IRQHandler`，构造函数会校验两者均已在
   *       NVIC 中使能；合并向量则在共享中断中接入两者）、所配置 DMA 通道/流中断（DMA 须与
   *       I2C `EV`/`ER` 同抢占优先级）、注册 `DriverAsyncCondition` 节拍源，并链接
   *       `driver/st` 的 `HAL_I2C_EV/ER_IRQHandler` `--wrap` 选项（`EV` 或合并向量须在
   *       软件挂起 NVIC 触发时也进入包装函数，不得先以外设标志过滤，否则看门狗超时无法
   *       完成）。/
   *       Requires I2C IRQs enabled and wired to HAL (both `EV` and `ER` on split-vector
   *       parts via `HAL_I2C_EV_IRQHandler` / `HAL_I2C_ER_IRQHandler`, both verified
   *       enabled in the constructor; or both in the shared IRQ on combined-vector
   * parts), configured DMA IRQs sharing the same preemption priority as `EV`/`ER`, a
   *       `DriverAsyncCondition` tick source, and `driver/st` `--wrap` on
   *       `HAL_I2C_EV/ER_IRQHandler` (`EV` or combined IRQ vectors must enter the wrapper
   *       even on software-pended NVIC triggers; BSP filtering on peripheral flags blocks
   *       watchdog timeout completion).
   */
  STM32I2C(I2C_HandleTypeDef* hi2c, RawData buff);

  /** @copydoc LibXR::I2C::Read */
  ErrorCode Read(uint16_t slave_addr, RawData read_data, Callback callback,
                 bool in_isr) override;

  /** @copydoc LibXR::I2C::Write */
  ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                  Callback callback, bool in_isr) override;

  /** @copydoc LibXR::I2C::WriteRead */
  ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data, RawData read_data,
                      Callback callback, bool in_isr) override;

  template <typename, typename = void>
  struct HasTiming : std::false_type
  {
  };

  template <typename T>
  struct HasTiming<T, std::void_t<decltype(std::declval<T>()->Init.Timing)>>
      : std::true_type
  {
  };

  template <typename, typename = void>
  struct HasClockSpeed : std::false_type
  {
  };

  template <typename T>
  struct HasClockSpeed<T, std::void_t<decltype(std::declval<T>()->Init.ClockSpeed)>>
      : std::true_type
  {
  };

  /**
   * @brief 在不具备 `Init.ClockSpeed` 字段的 HAL 句柄上空操作回退 / No-op fallback when
   *        `Init.ClockSpeed` is absent.
   * @tparam T HAL I2C 句柄指针类型 / HAL I2C handle pointer type.
   */
  template <typename T>
  typename std::enable_if<!HasClockSpeed<T>::value>::type SetClockSpeed(
      T&, const Configuration&)
  {
  }

  /**
   * @brief 写入 HAL 句柄的 `Init.ClockSpeed` 字段 / Write `Init.ClockSpeed` on the HAL
   *        I2C handle.
   * @tparam T HAL I2C 句柄指针类型 / HAL I2C handle pointer type.
   * @param i2c_handle HAL I2C 句柄 / HAL I2C handle.
   * @param config 目标 I2C 总线配置 / Target I2C configuration.
   */
  template <typename T>
  typename std::enable_if<HasClockSpeed<T>::value>::type SetClockSpeed(
      T& i2c_handle, const Configuration& config)
  {
    i2c_handle->Init.ClockSpeed = config.clock_speed;
  }

  /**
   * @brief 写入 HAL 句柄的 `Init.Timing` 字段 / Write `Init.Timing` on the HAL I2C
   * handle.
   * @tparam T HAL I2C 句柄指针类型 / HAL I2C handle pointer type.
   * @param i2c_handle HAL I2C 句柄 / HAL I2C handle.
   * @param timing 编码后的时序寄存器值 / Encoded timing register value.
   */
  template <typename T>
  typename std::enable_if<HasTiming<T>::value>::type SetTiming(T& i2c_handle,
                                                               uint32_t timing)
  {
    i2c_handle->Init.Timing = timing;
  }

  /**
   * @brief 在不具备 `Init.Timing` 字段的 HAL 句柄上空操作回退 / No-op fallback when
   *        `Init.Timing` is absent.
   * @tparam T HAL I2C 句柄指针类型 / HAL I2C handle pointer type.
   */
  template <typename T>
  typename std::enable_if<!HasTiming<T>::value>::type SetTiming(T&, uint32_t)
  {
  }

  ErrorCode SetConfig(Configuration config) override;

  stm32_i2c_id_t id_;              ///< STM32 I2C 实例编号 / STM32 I2C instance ID.
  I2C_HandleTypeDef* i2c_handle_;  ///< HAL I2C 句柄 / HAL I2C handle.

  RawData buff_;  ///< 内部 DMA 与拼包暂存缓冲区 / Internal DMA & staging buffer.

  Callback completion_;  ///< 当前异步传输完成回调 / Active transfer completion callback.
  bool transfer_active_ = false;  ///< 传输进行中标志 / Active transfer flag.
  bool dma_read_ = false;         ///< 是否使用 DMA 接收 / Whether RX used DMA.
  RawData read_buff_;             ///< 当前读目标缓冲区 / Active read destination buffer.

  bool recovering_ =
      false;  ///< 总线错误恢复进行中标志 / Bus error recovery in progress flag.

  /**
   * @brief 组合读写传输阶段状态 / Sequential write-then-read transfer phase.
   */
  enum class SeqPhase : uint8_t
  {
    NONE,                ///< 无组合阶段 / No sequential phase active.
    WRITE_THEN_READ_TX,  ///< 写后读的写阶段 / TX phase of sequential WriteRead.
    WRITE_THEN_READ_RX   ///< 写后读的读阶段 / RX phase of sequential WriteRead.
  };
  SeqPhase seq_phase_ =
      SeqPhase::NONE;       ///< 组合读写序列阶段 / Combined sequence transfer phase.
  uint16_t seq_addr_ = 0U;  ///< 组合读写第二阶段地址 / Encoded address for sequence RX.

  /**
   * @brief 检查控制器当前是否处于忙或恢复状态 / Check whether the I2C controller is
   *        currently busy or recovering.
   * @return 若忙或正在恢复则返回 true / True if busy or recovering.
   */
  bool IsControllerBusy() const;

  /**
   * @brief 完成并结算当前 I2C 传输 / Finish and settle the active I2C transfer.
   * @param in_isr 是否处于中断上下文 / Whether running in ISR context.
   * @param result 传输结果状态 / Transfer completion result.
   * @param expected_gen 可选的预期传输代号（非 0 时仅当匹配当前在途代号才结算） /
   *                     Optional expected transfer generation (when non-zero, retires
   *                     only if matching the active generation).
   */
  void FinishTransfer(bool in_isr, ErrorCode result, uint32_t expected_gen = 0U);

  /**
   * @brief 处理主机发送完成回调（含 WriteRead 阶段衔接）/ Handle master TX completion
   *        and advance sequential WriteRead phase if active.
   */
  void HandleMasterTxComplete();

  /**
   * @brief 校验当前中断与所属 I2C EV/ER 中断抢占优先级一致 / Verify that the active
   *        IRQ shares the same NVIC preemption priority as the I2C EV/ER IRQs.
   */
  void VerifyDmaIrqPriority() const;

  /**
   * @brief 转发并仲裁包装后的 HAL I2C EV/ER 中断 / Dispatch wrapped HAL I2C EV/ER IRQ
   *        and arbitrate software timeout retirement.
   * @param hi2c HAL I2C 句柄 / HAL I2C handle.
   * @param real_handler 真实 ST HAL 中断入口 / Real HAL IRQ handler pointer.
   */
  static void DispatchWrappedIrq(I2C_HandleTypeDef* hi2c,
                                 void (*real_handler)(I2C_HandleTypeDef*));

  static STM32I2C* map[STM32_I2C_NUMBER];  ///< 按实例 ID 索引的驱动映射表 / Driver map
                                           ///< indexed by I2C ID. NOLINT

 private:
  static bool OnTimeoutCheck(void* arg);
  static void OnTimeoutDone(void* arg, ErrorCode ec);

  uint32_t PrepareTransfer(size_t wire_bytes, SeqPhase phase, uint16_t seq_addr,
                           bool dma_read, RawData read_buff, Callback callback);
  ErrorCode CompleteTransferStart(uint32_t gen, HAL_StatusTypeDef status, bool in_isr);
  void HandleWrappedIrq(I2C_HandleTypeDef* hi2c,
                        void (*real_handler)(I2C_HandleTypeDef*));

  DriverAsyncCondition watchdog_;
  uint32_t clock_speed_hz_ = 100000U;
  uint32_t gen_counter_ = 0U;
  uint32_t active_gen_ = 0U;
  uint32_t watchdog_armed_gen_ = 0U;
  uint32_t watchdog_timeout_gen_ = 0U;
  uint32_t watchdog_budget_ms_ = 20U;
  uint32_t watchdog_start_ms_ = 0U;
  IRQn_Type ev_irqn_ = NonMaskableInt_IRQn;
  uint8_t irq_nesting_ = 0U;
  bool transfer_started_ = false;
};
}  // namespace LibXR

#endif
