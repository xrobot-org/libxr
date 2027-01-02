#pragma once

/**
 * @file hpm_i2c.hpp
 * @brief HPM I2C 主机驱动适配头文件 / Adapter header for the HPM I2C master driver.
 */

#include <atomic>

#include "driver_async_condition.hpp"
#include "hpm_clock_drv.h"
#include "hpm_soc.h"
#include "i2c.hpp"
#include "libxr_rw.hpp"

#if defined(HPMSOC_HAS_HPMSDK_I2C) && __has_include("hpm_i2c_drv.h")
#include "hpm_i2c_drv.h"
/// 当前芯片是否包含 HPM SDK I2C 驱动支持 / Whether the SoC supports HPM SDK I2C.
#define LIBXR_HPM_I2C_SUPPORTED 1
/// HPM I2C 外设类型别名 / Type alias for HPM I2C peripheral registers.
using LibXRHpmI2cType = I2C_Type;
#else
/// 当前芯片是否包含 HPM SDK I2C 驱动支持 / Whether the SoC supports HPM SDK I2C.
#define LIBXR_HPM_I2C_SUPPORTED 0
/// HPM I2C 外设不可用时的占位类型 / Placeholder type when HPM SDK I2C is absent.
using LibXRHpmI2cType = void;
#endif

#include "hpm_dma.hpp"

/// HPM I2C 中断处理 C 入口 / C interrupt handler entry for HPM I2C.
extern "C" void libxr_hpm_i2c_process_interrupt(LibXRHpmI2cType* ptr);

namespace LibXR
{

/**
 * @class HPMI2C
 * @brief HPM SDK I2C 主机驱动 / HPM SDK based I2C master driver.
 * @note 默认 7-bit 寻址，可通过 `SetAddressMode()` 切换 10-bit；启用 DMA 时通过
 *       `dma_mgr` (`CONFIG_DMA_MGR=1`) 异步传输，无 DMA 时使用 FIFO 中断，多段写可在
 *       暂存区内拼接后使用 DMA，暂存区不足时回退到 FIFO 中断；在途看门狗使用
 *       `DriverAsyncCondition`（裸机需先注册节拍源）；缺少 `HPMSOC_HAS_HPMSDK_I2C` /
 *       `hpm_i2c_drv.h` 时事务返回 `NOT_SUPPORT`。
 *       Starts in 7-bit mode (`SetAddressMode()` switches to 10-bit). Uses `dma_mgr`
 *       (`CONFIG_DMA_MGR=1`) when enabled, FIFO IRQ when DMA is disabled, or stages
 *       multi-segment writes into the staging buffer before falling back to FIFO IRQ
 *       when the buffer is too small. In-flight watchdog uses `DriverAsyncCondition`
 *       (bare-metal must register tick source first). Returns `NOT_SUPPORT` if SDK
 *       I2C support is absent.
 */
class HPMI2C final : public I2C
{
 public:
  /// HPM I2C 主机寻址模式 / HPM I2C master addressing mode.
  enum class AddressMode : uint8_t
  {
    ADDR_7BIT,  ///< 7-bit 从地址 / 7-bit slave addressing.
    ADDR_10BIT  ///< 10-bit 从地址 / 10-bit slave addressing.
  };

  /// HPM I2C 后台事务类型 / HPM I2C asynchronous transfer kind.
  enum class AsyncTransferKind : uint8_t
  {
    NONE,
    READ,
    WRITE,
    WRITE_READ
  };

  /**
   * @brief 构造 HPM I2C 主机对象 / Construct an HPM I2C master object.
   * @param i2c 外设基地址，非空 / Peripheral base address (non-null).
   * @param clock 时钟树名称，BSP 须先配好引脚复用与时钟源 /
   *              Clock name; BSP must configure pinmux and clock source beforehand.
   * @param dma_buff DMA 暂存缓冲区（启用 DMA 时非空且上限异步读长度；须在驱动存续期
   *                 内有效、独占且不与调用方载荷重叠；启用 L1C 时地址和容量均须按
   *                 `HPM_L1C_CACHELINE_SIZE` 对齐）/
   *                 DMA staging buffer (non-empty when DMA enabled, caps async RX;
   *                 must remain valid for the driver's lifetime, be exclusively
   *                 owned, and not overlap caller payloads; both address and
   *                 capacity must be `HPM_L1C_CACHELINE_SIZE`-aligned when L1C is
   *                 enabled).
   * @param config 初始配置（仅支持 100 kHz / 400 kHz / 1 MHz）/
   *               Initial config (100 kHz / 400 kHz / 1 MHz only).
   * @param irq_priority PLIC 优先级（>= 1U，如 HPM5300 1..31）；共享 DMA 优先级只升不降
   *                     / PLIC priority (>= 1U); shared DMA IRQ priority never lowered.
   * @param enable_dma 是否启用 DMA（false 时走 FIFO IRQ）/
   *                   Enable DMA (false uses FIFO IRQ).
   */
  HPMI2C(LibXRHpmI2cType* i2c, clock_name_t clock, RawData dma_buff,
         I2C::Configuration config, uint32_t irq_priority = 1U, bool enable_dma = true);

  /**
   * @brief 设置寻址模式并重建控制器 / Set addressing mode and rebuild controller.
   * @param mode 目标寻址模式 / Target addressing mode.
   */
  ErrorCode SetAddressMode(AddressMode mode);

  /// 获取当前寻址模式 / Get current master addressing mode.
  AddressMode GetAddressMode() const { return address_mode_; }

  /** @copydoc LibXR::I2C::Read */
  ErrorCode Read(uint16_t slave_addr, RawData read_data, Callback callback,
                 bool in_isr = false) override;

  /** @copydoc LibXR::I2C::Write */
  ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                  Callback callback, bool in_isr = false) override;

  /** @copydoc LibXR::I2C::WriteRead */
  ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data, RawData read_data,
                      Callback callback, bool in_isr = false) override;

  /// 应用 I2C 时序配置（仅 100k/400k/1M Hz）/ Apply I2C timing (100k/400k/1M Hz only).
  ErrorCode SetConfig(Configuration config) override;

  /// 获取缓存的 I2C 源时钟频率（Hz）/ Get cached I2C source clock frequency (Hz).
  uint32_t GetClockFreq() const { return source_clock_hz_; }

  /// 供 DMA / 中断路径调用的异步完成入口 / Async completion entry for DMA/IRQ paths.
  void CompleteAsyncTransfer(bool in_isr, ErrorCode ans);

 private:
  friend void ::libxr_hpm_i2c_process_interrupt(LibXRHpmI2cType* ptr);

  /// 后台事务上下文 / Asynchronous transfer context.
  struct AsyncTransferContext
  {
    AsyncTransferKind kind = AsyncTransferKind::NONE;
    uint16_t slave_addr = 0U;
    const uint8_t* tx_segs[2] = {nullptr, nullptr};
    size_t tx_lens[2] = {0U, 0U};
    uint8_t tx_seg_idx = 0U;
    size_t tx_seg_off = 0U;
    RawData read_data = {nullptr, 0};
    size_t rx_received = 0U;
    Callback completion{};
    bool write_phase = false;
    bool use_dma = false;
    std::atomic<hpm_stat_t> final_status{status_success};  ///< 最终状态 / Final status.
    std::atomic<uint32_t> state_flags{
        0U};  ///< 状态位掩码（恢复/DMA完成/I2C完成） / State bitmask.
  };

  static constexpr uint32_t STATE_SHOULD_RECOVER = 1U << 0;
  static constexpr uint32_t STATE_DMA_DONE = 1U << 1;
  static constexpr uint32_t STATE_CMPL_DONE = 1U << 2;

  /// 异步 DMA/I2C 完成状态机 / Async DMA/I2C completion state helper.
  struct AsyncCompletionStateMachine
  {
    static void Reset(AsyncTransferContext& ctx);
    static void MarkDmaDone(AsyncTransferContext& ctx);
    static void MarkI2cDone(AsyncTransferContext& ctx, hpm_stat_t status, bool recover);
    static void MarkFailure(AsyncTransferContext& ctx, hpm_stat_t status, bool recover);
    static void SetFinalStatus(AsyncTransferContext& ctx, hpm_stat_t status);
    static bool DmaDone(const AsyncTransferContext& ctx);
    static bool Ready(const AsyncTransferContext& ctx);
    static hpm_stat_t FinalStatus(const AsyncTransferContext& ctx);
    static bool ShouldRecover(const AsyncTransferContext& ctx);
  };

  static constexpr uint16_t MAX_7_BIT_ADDRESS = 0x7FU;    ///< 最大 7-bit 地址
  static constexpr uint16_t MAX_10_BIT_ADDRESS = 0x3FFU;  ///< 最大 10-bit 地址

  static ErrorCode ConvertStatus(hpm_stat_t status);
#if LIBXR_HPM_I2C_SUPPORTED
  static ErrorCode ResolveMode(uint32_t clock_speed, i2c_mode_t& mode);
#endif
  static ErrorCode ConvertDmaStatus(hpm_stat_t status);
  static uint16_t GetMaxSlaveAddress(AddressMode mode);
  ErrorCode ValidateSlaveAddress(uint16_t slave_addr) const;
  static uint32_t ToSystemAddress(const void* addr);
  ErrorCode StartAsyncReadDma(void* dst, uint32_t size);
  ErrorCode StartAsyncWriteDma(const void* src, uint32_t size);
  void StopAsyncDma();
  void ResetAsyncState();
  void ClearAsyncContext();
  bool TryAbortAsyncStart(uint32_t transfer_gen, bool stop_dma, bool disable_irq,
                          bool recover_controller);
  ErrorCode StartAsyncTransfer(uint16_t slave_addr, ConstRawData prefix,
                               ConstRawData write_data, RawData read_data, bool read,
                               Callback callback, bool in_isr);

  bool HasMoreTxBytesLocked() const;
  void FillTxFifoLocked();
  void DrainRxFifoLocked();
  ErrorCode EnsureAsyncDmaReady();
  void ReleaseAsyncBus();
  ErrorCode EnsureAsyncI2cIrqRegistered();
  ErrorCode EnableAsyncI2cIrq(uint32_t event_mask = 0U);
  uint32_t NextAsyncGenerationLocked();
  void ArmAsyncWatchdogLocked(uint32_t transfer_gen, uint32_t timeout_ms);
  void DisarmAsyncWatchdogLocked();
  static bool OnTimeoutCheck(void* arg);
  static void OnTimeoutDone(void* arg, ErrorCode result);
  void DisableAsyncI2cIrq();
  /// ARBLOSE 按致命总线错误触发恢复 / ARBLOSE triggers bus error recovery.
  void HandleAsyncInterrupt(bool in_isr);

  struct PendingAsyncCompletion
  {
    bool claimed = false;
    bool should_recover = false;
    bool copy_dma_rx = false;
    RawData read_data{};
    ErrorCode ans = ErrorCode::OK;
    Callback completion{};
  };

  PendingAsyncCompletion CompleteAsyncTransferLocked(ErrorCode ans);
  PendingAsyncCompletion MaybeCompleteAsyncTransferLocked();
  void FinishPendingCompletion(PendingAsyncCompletion& pending, bool in_isr);
  bool TryClaimAsyncCompletion();
  static void OnDmaTcCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr);
  static void OnDmaErrorCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr);
  static void OnDmaAbortCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr);

  bool AsyncTransferActive() const
  {
    return async_busy_.load(std::memory_order_acquire) != 0U;
  }

  ErrorCode EnsureClockReady();
  ErrorCode EnsureControllerReady();
  ErrorCode ApplyConfig(const Configuration& config);
  static bool ShouldRecover(hpm_stat_t status);
  void RecoverController();
  void RecoverControllerInIsr();
  void TryRecoverBusLines();

  static ErrorCode FinishOperation(Callback callback, bool in_isr, ErrorCode result)
  {
    callback.Run(in_isr, result);
    return ErrorCode::OK;
  }

  LibXRHpmI2cType* i2c_;          ///< I2C 外设实例 / I2C peripheral instance.
  clock_name_t clock_;            ///< I2C 源时钟名称 / I2C source clock name.
  uint32_t irq_priority_ = 1U;    ///< PLIC 中断优先级 / PLIC interrupt priority.
  uint32_t source_clock_hz_ = 0;  ///< 缓存源时钟频率 / Cached source clock frequency.
  Configuration current_config_{100000};  ///< 最近成功配置 / Last valid config.
  AddressMode address_mode_ = AddressMode::ADDR_7BIT;  ///< 寻址模式 / Addressing mode.
  bool configured_ = false;                            ///< 已配置标志 / Configured flag.
  std::atomic<uint32_t> async_busy_{0U};               ///< 后台活动标志 / Async active.
  AsyncTransferContext async_ctx_{};                   ///< 异步上下文 / Async context.
  std::atomic<uint32_t> async_completion_claim_{0U};   ///< 完成抢占 / Completion claim.
  uint32_t async_generation_ = 0U;  ///< 异步传输代际 / Async transfer generation.
  uint32_t async_dma_gen_ = 0U;     ///< DMA 绑定代际 / Active DMA generation.
  int32_t async_irq_ = -1;          ///< 缓存 PLIC IRQ / Cached PLIC IRQ number.
  DriverAsyncCondition async_timeout_cond_;  ///< 在途看门狗 / In-flight watchdog.
  uint32_t watchdog_running_gen_ = 0U;       ///< 看门狗运行代际 / Watchdog running gen.
  uint32_t watchdog_armed_gen_ = 0U;         ///< 看门狗独占令牌 / Watchdog armed token.
  uint32_t watchdog_timeout_gen_ = 0U;       ///< 待处理超时代际 / Pending timeout gen.
  uint32_t watchdog_budget_ms_ = 0U;         ///< 超时预算 (ms) / Timeout budget (ms).
  uint32_t watchdog_start_ms_ = 0U;          ///< 起始时间戳 (ms) / Start timestamp (ms).
  dma_resource_t async_dma_resource_{nullptr, 0U, -1};  ///< DMA 资源 / DMA resource.
  uint8_t async_dma_source_ = 0U;                       ///< DMAMUX 源 / DMAMUX source.
  bool async_dma_ready_ = false;  ///< DMA 就绪标志 / DMA ready flag.
  bool dma_enabled_ = true;       ///< 启用 DMA 标志 / DMA enabled flag.
  RawData dma_buff_{};            ///< DMA 暂存区 / DMA staging buffer.
};

}  // namespace LibXR
