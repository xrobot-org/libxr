#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <optional>

#include "can.hpp"
#include "ch32_can_def.hpp"
#include "serialized_service.hpp"
#include "slot_pool.hpp"

#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

namespace LibXR
{
/**
 * @brief CH32 CAN 驱动实现 / CH32 CAN driver implementation
 *
 * 设计目标与 STM32 CAN 驱动行为保持一致。
 * Designed to keep behavior aligned with the STM32 CAN driver.
 *
 * @note 基于 WCH StdPeriph CAN 接口实现 / Implemented on top of WCH StdPeriph CAN APIs.
 * @note 若在构造参数保留默认 `std::nullopt` 而由外部配置中断优先级，同一 CAN 实例的
 * RX0/RX1 与 SCE（以及共享
 * `USB_LP_CAN1_RX0`）中断须具备相同抢占优先级，防止错误帧嵌套重入。 When leaving
 * `irq_priority` as `std::nullopt`, keep RX0/RX1 and SCE (plus shared `USB_LP_CAN1_RX0`)
 * at the same preemption priority to prevent nested error-callback reentry.
 */
class CH32CAN : public CAN
{
 public:
  /**
   * @brief 构造 CAN 驱动对象 / Construct CAN driver object
   *
   * @param id CAN 实例编号 / CAN instance ID
   * @param queue_size 发送队列大小 / TX queue size (ClassicPack entries)
   * @param irq_priority 可选 PFIC 原始 `IPRIOR` 编码字节（非逻辑等级 0/1 等；有效位主要在
   *                     `[7:5]`，抢占/子优先级划分取决于芯片与嵌套配置）。同时作用于
   *                     CAN 各启用中断线，并与复用该向量的共享 USB/CAN 外设共用整条
   *                     IRQ。留空（`std::nullopt`）保持当前设置。 /
   *                     Optional raw PFIC `IPRIOR` byte (not an unshifted level;
   *                     effective bits are mainly `[7:5]`, split per chip/nesting
   *                     config). Applies to each enabled CAN IRQ line and affects any
   *                     shared USB/CAN peripheral on the same vector; `std::nullopt`
   *                     keeps current settings.
   * @pre queue_size 必须大于 1 / queue_size must be greater than 1.
   */
  explicit CH32CAN(ch32_can_id_t id, uint32_t queue_size,
                   std::optional<uint8_t> irq_priority = std::nullopt);
  ~CH32CAN() override = default;

  /**
   * @brief 初始化过滤器和中断路由 / Initialize filters and IRQ routing
   */
  ErrorCode Init();

  /**
   * @brief 设置 CAN 配置 / Set CAN configuration
   */
  ErrorCode SetConfig(const CAN::Configuration& cfg) override;

  /**
   * @brief 获取 CAN 时钟频率 / Get CAN clock frequency
   */
  uint32_t GetClockFreq() const override;

  /**
   * @brief 发送消息入队 / Enqueue TX message
   */
  ErrorCode AddMessage(const ClassicPack& pack) override;

  /**
   * @brief 获取总线错误状态 / Get bus error state
   */
  ErrorCode GetErrorState(CAN::ErrorState& state) const override;

  /**
   * @brief 处理接收中断 / Handle RX interrupt
   */
  void ProcessRxInterrupt();

  /**
   * @brief 处理发送中断 / Handle TX interrupt
   */
  void ProcessTxInterrupt();

  /**
   * @brief 处理错误中断 / Handle error interrupt
   * @note 错误帧在独立错误中断上下文中分发，与接收中断分属不同中断入口。
   *       Error frames are dispatched from the dedicated error IRQ context, separate
   *       from RX IRQ handlers.
   */
  void ProcessErrorInterrupt();

  /// 中断分发表 / IRQ dispatch map
  static CH32CAN* map[CH32_CAN_NUMBER];  // NOLINT

 private:
  static inline void BuildTxMsg(const ClassicPack& p, CanTxMsg& m);

  void EnableIRQs();
  void DisableIRQs();

  void TxService(bool in_isr = false);

 private:
  CAN_TypeDef* instance_{nullptr};
  ch32_can_id_t id_{CH32_CAN_ID_ERROR};
  std::optional<uint8_t> irq_priority_{std::nullopt};

  uint8_t fifo_{0};
  uint8_t filter_bank_{0};

  /// 发送槽池 / TX slot pool.
  SlotPool<ClassicPack> tx_queue_;
  /// 待重试帧有效标记 / Pending retry frame flag.
  bool tx_retry_valid_{false};
  /// 待重试帧 / Pending retry frame.
  ClassicPack tx_retry_pack_{};

  SerializedService tx_service_;  ///< 发送服务串行化调度器 / TX service serializer.
  /// 控制器已确认处于 Normal 模式（0=否，1=是；用 4 字节原子避免 RV32 1B 原子调用） /
  /// Controller confirmed in Normal mode (0=no, 1=yes; 4-byte atomic avoids 1B libcalls).
  std::atomic<uint32_t> controller_normal_{0U};

  /// 缓存配置（用于保留原值语义） / Cached configuration for keep-previous semantics
  CAN::Configuration cfg_cache_{};

  /// 中断上下文收发缓冲 / RX/TX buffers in IRQ context
  CanRxMsg rx_msg_{};
  CanTxMsg tx_msg_{};
};
}  // namespace LibXR
