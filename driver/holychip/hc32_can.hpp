#pragma once

#include <cstdint>

#include "can.hpp"
#include "hc32_def.hpp"
#include "serialized_service.hpp"
#include "slot_pool.hpp"

namespace LibXR
{

/**
 * @class HC32CAN
 * @brief HC32F401 经典 CAN 驱动 / HC32F401 classic CAN driver.
 *
 * 所有帧进入接收 FIFO0，由软件过滤。发送帧按提交顺序逐帧发出。Bus-Off 后驱动取消
 * 待发帧并启动恢复，恢复后的 100 ms 内拒绝新的发送请求。
 * Every frame enters RX FIFO0 and is filtered in software. TX frames leave one at a
 * time in submission order. On bus-off the driver cancels pending frames, starts
 * recovery and rejects new TX requests for 100 ms.
 *
 * @pre 芯圣 SDK 要求 CAN 时钟不高于 48 MHz，且 HCLK 等于 PCLK。时基已就绪。
 *      The Holychip SDK requires a CAN clock of at most 48 MHz and HCLK equal to PCLK.
 *      The timebase is ready.
 */
class HC32CAN : public CAN
{
 public:
  /**
   * @brief 构造 CAN 驱动 / Construct the CAN driver.
   * @param can CAN1 外设 / The CAN1 peripheral.
   * @param queue_size 发送队列帧数，必须大于零 / Positive TX queue capacity in frames.
   * @param irq_priority 中断优先级，必须大于 0 / IRQ priority, above 0.
   * @note 构造后控制器保持初始化模式，调用 `SetConfig()` 后开始工作。
   *       The controller stays in init mode until `SetConfig()` starts it.
   */
  HC32CAN(CAN_TypeDef& can, uint32_t queue_size, uint32_t irq_priority);

  /**
   * @brief 配置位时序和工作模式 / Configure bit timing and operating mode.
   * @param cfg `bit_timing.brp` 非零时使用显式位时序，否则按 `bitrate` 和
   *            `sample_point` 计算。`loopback` 与 `listen_only` 同时置位为内部回环。
   *            Explicit timing when `bit_timing.brp` is nonzero, otherwise derived from
   *            `bitrate` and `sample_point`. `loopback` with `listen_only` selects
   *            internal loopback.
   * @return 操作结果 / Operation result.
   */
  ErrorCode SetConfig(const CAN::Configuration& cfg) override;
  uint32_t GetClockFreq() const override;
  ErrorCode AddMessage(const ClassicPack& pack) override;
  ErrorCode GetErrorState(ErrorState& state) const override;

  /// 分发 CAN1 中断 / Dispatch the CAN1 interrupt.
  static void OnInterrupt();

 private:
  ErrorCode ResolveTiming(const CAN::Configuration& cfg, uint32_t& nbtp) const;
  void ConfigureMemory();
  void HandleInterrupt();
  void ReceiveFrames();
  void HandleErrors(uint32_t flags);
  void RecoverBusOff();
  void ReportError(ErrorID id);
  void ServiceTx(bool in_isr);
  void WriteTxBuffer(const ClassicPack& pack);
  bool TxBlocked();

  CAN_TypeDef& can_;
  SlotPool<ClassicPack> tx_queue_;
  SerializedService service_{};
  uint32_t holdoff_start_ms_ = 0U;
  bool holdoff_ = false;
  bool started_ = false;
};

}  // namespace LibXR
