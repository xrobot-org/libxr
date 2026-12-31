#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "hpm_soc.h"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

#if defined(HPM_USB0_BASE) || defined(__DOXYGEN__)

namespace LibXR
{

class HPMUSBEndpoint;

/**
 * @brief 端点方向槽内存与槽数 / Slot memory and count of one endpoint direction.
 * @note 槽数为 0 时取默认：EP0 为 1，其余为 `HPMUSBEndpoint::DEFAULT_SLOTS`；每槽一个
 *       dTD（32 B），内存由核心平分。
 *       `slots == 0` uses defaults (1 for EP0, `DEFAULT_SLOTS` otherwise); one 32 B dTD
 *       per slot, memory split evenly by core.
 */
struct HPMUSBEndpointMemory
{
  /// 默认槽数构造 / Construct with default slot count.
  HPMUSBEndpointMemory(RawData memory, uint8_t slots = 0U) : memory(memory), slots(slots)
  {
  }
  /// 指定地址、长度和槽数 / Construct with address, size, and slot count.
  HPMUSBEndpointMemory(void* addr, size_t size, uint8_t slots = 0U)
      : memory(addr, size), slots(slots)
  {
  }
  RawData memory;  ///< 槽内存（nullptr 表示无此方向）/ Slot memory (null: none).
  uint8_t slots;   ///< 槽数，0 为默认 / Slot count (0 for default).
};

/**
 * @class HPMUSBController
 * @brief HPM USB 设备控制器 / HPM USB device controller.
 * @note 构造时先于 DeviceCore 初始化 PHY、控制器与端点；BSP 须先配好时钟和引脚。
 *       本对象含 dQH/dTD，必须置于无 D-Cache 且 USB DMA 可达的内存（如 HPM5301 DLM）。
 *       Initializes PHY, controller, and endpoints before `DeviceCore`; BSP must set
 *       clocks/pins beforehand. Must reside in uncached DMA-accessible memory (e.g.
 *       HPM5301 DLM).
 */
class HPMUSBController : public USB::EndpointPool
{
 public:
  /// 端点号上限（ENDPTCTRL 的个数）/ Endpoint numbers (count of ENDPTCTRL registers)
#if defined(USB_SOC_DCD_MAX_ENDPOINT_COUNT)
  static constexpr uint8_t MAX_ENDPOINTS =
      static_cast<uint8_t>(USB_SOC_DCD_MAX_ENDPOINT_COUNT);
#else
  static constexpr uint8_t MAX_ENDPOINTS =
      static_cast<uint8_t>(sizeof(USB_Type::ENDPTCTRL) / sizeof(USB_Type::ENDPTCTRL[0]));
#endif
  /// ENDPTCOMPLETE 等寄存器中 IN 方向的位偏移 / Bit offset of the IN direction in
  /// ENDPTCOMPLETE and the like
  static constexpr uint32_t IN_SHIFT = 16U;

  /// 端点队列头（dQH，64 字节）/ Endpoint queue head (dQH, 64 bytes).
  struct alignas(64) QueueHead
  {
    volatile uint32_t capabilities;  ///< 包长、ZLT、IOS、MULT / Size, ZLT, IOS, MULT
    volatile uint32_t current;       ///< 当前 dTD / Current dTD
    volatile uint32_t next;          ///< 覆盖区：下一 dTD / Overlay: next dTD
    volatile uint32_t token;         ///< 覆盖区：令牌 / Overlay: token
    volatile uint32_t buffer[5];     ///< 覆盖区：页指针 / Overlay: page pointers
    volatile uint32_t reserved;      ///< 保留 / Reserved
    volatile uint32_t setup[2];      ///< SETUP 包（仅 EP0 OUT）/ SETUP packet (EP0 OUT)
    uint32_t padding[4];             ///< 对齐到 64 字节 / Up to 64 bytes
  };
  static_assert(sizeof(QueueHead) == 64U, "dQH is 64 bytes");

  /// 传输描述符（dTD），32 字节对齐 / Transfer descriptor (dTD), 32-byte aligned
  struct alignas(32) TransferDescriptor
  {
    volatile uint32_t next;       ///< 下一 dTD，位 0 为结束 / Next dTD, bit 0 terminates
    volatile uint32_t token;      ///< 状态、IOC、剩余字节 / Status, IOC, bytes left
    volatile uint32_t buffer[5];  ///< 页指针 / Page pointers
    uint32_t length;              ///< 软件：请求长度 / Software: request length
  };
  static_assert(sizeof(TransferDescriptor) == 32U, "dTD is 32 bytes");

 protected:
  /**
   * @brief 初始化 PHY、控制器与端点 / Initialize PHY, controller, and endpoints.
   * @param regs USB 寄存器块 / USB register block.
   * @param irq 控制器中断号 / Controller IRQ number.
   * @param high_speed `false` 强制全速 / `false` forces full speed (`PORTSC1.PFSC`).
   * @param rx_ep_cfgs 各 OUT 端点槽配置（下标为端点号）/ OUT configs indexed by EP.
   * @param tx_ep_cfgs 各 IN 端点槽配置（下标为端点号）/ IN configs indexed by EP.
   */
  HPMUSBController(USB_Type* regs, uint32_t irq, bool high_speed,
                   const std::initializer_list<HPMUSBEndpointMemory>& rx_ep_cfgs,
                   const std::initializer_list<HPMUSBEndpointMemory>& tx_ep_cfgs);

  /// 队列头表下标 / Index in the dQH list.
  static uint8_t QueueIndex(uint8_t num, bool in) { return num * 2U + (in ? 1U : 0U); }
  /// 端点在 ENDPTPRIME 等寄存器中的位掩码 / Bit mask in ENDPTPRIME etc.
  static uint32_t EndpointBit(uint8_t num, bool in)
  {
    return 1UL << (num + (in ? IN_SHIFT : 0U));
  }

  /// 所有端点握手并 FLUSH（仅在总线无包时调用）/ Flush all endpoints (idle bus only).
  bool FlushAll();

  /// 初始化或软复位后恢复控制器寄存器与 EP0 dQH / Init/restore regs & EP0 dQH.
  void InitControllerRegs();

  static constexpr uint32_t POLL_US = 100U;  ///< GPTIMER0 轮询周期 (us) / Poll period.
  void SyncPollTimer();   ///< 按挂起标志启停 GPTIMER0 / Sync GPTIMER0 with pending work.
  void StartPollTimer();  ///< 启动 GPTIMER0 / Start GPTIMER0.
  void StopPollTimer();   ///< 停止 GPTIMER0 / Stop GPTIMER0.

  alignas(2048) QueueHead qh_[MAX_ENDPOINTS * 2U] = {};        ///< dQH 表 (2048 B 对齐)
  static constexpr uint8_t TD_POOL = MAX_ENDPOINTS * 2U * 2U;  ///< dTD 池容量
  TransferDescriptor td_[TD_POOL] = {};  ///< dTD 池（超出时构造失败）/ dTD pool.
  uint8_t td_used_ = 0U;                 ///< 已分配 dTD 数 / Allocated dTDs.
  USB_Type* const regs_;                 ///< 寄存器块 / Register block.
  const uint32_t irq_;                   ///< 中断号 / IRQ number.
  const bool high_speed_;                ///< 高速枚举标志 / High-speed enable.
  bool controller_fault_ = false;        ///< 软复位失败锁存 / Fault latch on halt fail.
  bool poll_running_ = false;            ///< 轮询定时器运行中 / Poll timer active.
  bool reset_flush_pending_ = false;     ///< 复位 FLUSH 重试中 / Reset flush pending.
  HPMUSBEndpoint* in_[MAX_ENDPOINTS] = {};   ///< IN 端点表 / IN endpoints.
  HPMUSBEndpoint* out_[MAX_ENDPOINTS] = {};  ///< OUT 端点表 / OUT endpoints.
  uint8_t pending_stops_ = 0U;               ///< 未决停止数 / Pending stop count.
  uint8_t pending_appends_ = 0U;             ///< 延迟追加恢复数 / Pending append count.

 private:
  friend class HPMUSBEndpoint;
};

/**
 * @class HPMUSBDevice
 * @brief HPM USB 设备 / HPM USB device.
 * @note owner 在 PLIC USB 中断中运行（由 `PendInterrupt` 触发）；启用 SOF 中断驱动微帧
 *       调度；无 VBUS 检测，断开表现为挂起。
 *       Owner runs in the USB PLIC IRQ (`PendInterrupt`); uses SOF IRQ for microframe
 *       pacing; no VBUS detect (disconnect appears as suspend).
 */
class HPMUSBDevice : public HPMUSBController,
                     public USB::DeviceService,
                     public USB::DeviceCore
{
 public:
  /// 设备类列表 / Class lists of the configurations
  using Configs = std::initializer_list<const std::initializer_list<USB::DeviceClass*>>;
  /// 字符串语言包 / String language packs
  using Languages = std::initializer_list<const USB::DescriptorStrings::LanguagePack*>;

  /**
   * @brief 构造 HPM USB 设备与核心 / Construct HPM USB device and core.
   * @param regs USB 寄存器块（如 `HPM_USB0`）/ USB register block.
   * @param irq 中断号（如 `IRQn_USB0`）/ IRQ number.
   * @param high_speed `false` 强制全速 / `false` forces full speed.
   * @param rx_ep_cfgs OUT 端点槽配置（EP0 首位）/ OUT configs (EP0 first).
   * @param tx_ep_cfgs IN 端点槽配置（EP0 首位）/ IN configs (EP0 first).
   * @param vid 厂商 ID / Vendor ID.
   * @param pid 产品 ID / Product ID.
   * @param bcd 设备版本号 / bcdDevice.
   * @param languages 字符串语言包 / String language packs.
   * @param configs 配置类列表 / Class lists per configuration.
   * @param uid 序列号后缀（构造时拷贝）/ Serial suffix (copied on construction).
   * @param irq_priority PLIC 优先级（>= 1U）/ PLIC IRQ priority (>= 1U).
   * @note EP0 包长固定 64 B；对象须置于 DLM。EP0 MPS is 64 B; place object in DLM.
   */
  HPMUSBDevice(USB_Type* regs, uint32_t irq, bool high_speed,
               const std::initializer_list<HPMUSBEndpointMemory>& rx_ep_cfgs,
               const std::initializer_list<HPMUSBEndpointMemory>& tx_ep_cfgs,
               uint16_t vid, uint16_t pid, uint16_t bcd, const Languages& languages,
               const Configs& configs, ConstRawData uid = {nullptr, 0},
               uint32_t irq_priority = 1U);

  /// USB 中断分发入口 / USB interrupt dispatch entry.
  static void Dispatch(USB_Type* regs = HPM_USB0);

 protected:
  /// @name 设备服务入口 / DeviceService overrides
  /// @{
  void ServiceHardware(bool in_isr) override;
  void MaskInterrupt() override;
  void UnmaskInterrupt() override;
  bool PendInterrupt() override;
  /// @}

  /// @name 设备核心钩子 / DeviceCore hooks
  /// @{
  /// 在 BEFORE_STATUS 以 USBADRA 延迟生效新地址 / Set address via USBADRA.
  void SetAddress(uint8_t address, AddressStage stage) override;
  void StartController(bool in_isr) override;
  USB::HaltResult HaltController(bool in_isr) override;
  bool CanAttach() const override { return detach_.Elapsed(); }
  /// @}

 private:
  static constexpr uint32_t RESET_DETACH_MS = 10U;  ///< 最短断开时长 (ms)

  bool HaltHardware();
  void Attach();
  void OnUsbReset(bool in_isr);
  void FinishResetSetup(bool in_isr);
  void HandleCompletions(bool in_isr);
  void ReportReset(bool in_isr);
  void ReportFrame(bool in_isr);
  void HandleSetup(bool in_isr);
  void FinishPendingStops(bool in_isr, bool flushed);
  void AdvanceStops(bool in_isr);
  void AdvanceAppends(bool in_isr);

  /// 最短断开计时器（裸机须周期调用 `DriverAsyncCondition::OnTick`）/ Detach timer.
  USB::DetachTimer detach_{*this, RESET_DETACH_MS};
  bool reset_pending_ = false;
  bool ambiguous_reset_setup_ = false;
  bool suspended_ = false;
  uint64_t reset_flush_at_us_ = 0U;

  static inline HPMUSBDevice* device_ = nullptr;  ///< 单实例指针 / Active instance.
};

/**
 * @class HPMUSBEndpoint
 * @brief HPM USB 端点 / HPM USB endpoint.
 * @note 每请求一个 dTD（最多 `MAX_BYTES`）；通过检查内存中的 dTD
 * 令牌确认完成，不依赖会合并 事件的 `ENDPTCOMPLETE`。停止数据端点写 `ENDPTFLUSH` 并以
 * `ENDPTFLUSH`/`ENDPTSTAT` 归零判稳；EP0 收到 SETUP 后不写 FLUSH。EP0 STALL
 * 写后读回重试以规避硬件清零窗口。 One dTD per request (up to `MAX_BYTES`); completion
 * checks dTD tokens rather than coalesced `ENDPTCOMPLETE`. Data stops use `ENDPTFLUSH`;
 * EP0 skips FLUSH after SETUP. EP0 STALL reads back and retries around the hardware clear
 * window.
 */
class HPMUSBEndpoint : public USB::PipelinedEndpoint
{
 public:
  static constexpr uint32_t HANDSHAKE_SPINS = 64U;          ///< 握手自旋上限 / Spins.
  static constexpr size_t MAX_BYTES = 16384U;               ///< 单请求上限 / Max bytes.
  static constexpr uint8_t ISO_PACKETS_PER_INTERVAL = 3U;   ///< 等时间隔包数 / Iso pkts.
  static constexpr uint8_t INTR_PACKETS_PER_INTERVAL = 3U;  ///< 中断间隔包数 / Int pkts.
  static constexpr uint8_t DEFAULT_SLOTS = 2U;              ///< 默认槽数 / Default slots.
  static constexpr uint64_t STOP_REFLUSH_US = 2000U;        ///< 重写 FLUSH 阈值 (us)
  static constexpr uint64_t STOP_TIMEOUT_US = 20000U;       ///< 停止超时 (us)

  /// 构造并登记端点（槽数 0 时 EP0 取 1，其余取 DEFAULT_SLOTS）/ Construct endpoint.
  HPMUSBEndpoint(HPMUSBController& controller, EPNumber number, Direction direction,
                 const HPMUSBEndpointMemory& memory);

 protected:
  ErrorCode CheckHardware(const Config& cfg) const override;
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class HPMUSBDevice;
  friend class HPMUSBController;

  bool IsIn() const { return AvailableDirection() == Direction::IN; }
  uint8_t Num() const { return EPNumberToInt8(GetNumber()); }
  uint8_t Index() const { return HPMUSBController::QueueIndex(Num(), IsIn()); }
  uint32_t Bit() const { return HPMUSBController::EndpointBit(Num(), IsIn()); }
  HPMUSBController::QueueHead& Qh() const { return controller_.qh_[Index()]; }
  HPMUSBController::TransferDescriptor& Td(uint8_t which) const { return td_[which]; }
  uint8_t RingAt(uint8_t which, uint8_t step) const
  {
    return static_cast<uint8_t>((which + step) % slots_);
  }
  USB_Type* Regs() const { return controller_.regs_; }

  uint32_t CtrlShift() const { return IsIn() ? 16U : 0U; }
  void WriteStall();
  void ResetOverlay();
  bool Quiescent() const;
  bool SpinQuiescent() const;
  StopOutcome OutcomeOf(uint8_t which) const;
  uint8_t TakeOutcomes(StopOutcome (&outcomes)[MAX_SLOTS]) const;
  void ClearRequests();
  void PrimeOverlay(HPMUSBController::TransferDescriptor& td);
  void Prime(HPMUSBController::TransferDescriptor& td);
  void Append(HPMUSBController::TransferDescriptor& td);
  void ClearAppendPending();
  bool AdvanceAppend(bool in_isr);
  void Complete(bool in_isr);
  void BeginPending();
  void EndPending();
  bool FinishStop(bool in_isr);

  HPMUSBController& controller_;
  HPMUSBController::TransferDescriptor* td_ = nullptr;
  uint8_t slots_ = 0U;
  static uint8_t SlotsFor(EPNumber number, uint8_t slots);

  /// @name 在途请求（仅 owner）/ In-flight requests (owner only)
  /// @{
  uint8_t queued_ = 0U;
  uint8_t head_ = 0U;
  /// PrimeOverlay 代次，防 Complete 回调重启动后重复装入 / Generation guard.
  uint8_t prime_gen_ = 0U;
  StopOutcome further_[MAX_SLOTS - 1U];
  uint8_t further_count_ = 0U;
  uint8_t further_next_ = 0U;
  bool stopping_ = false;
  bool self_stop_ = false;
  bool stop_failed_ = false;
  bool reflushed_ = false;
  uint64_t stop_at_us_ = 0U;
  bool append_pending_ = false;
  uint64_t append_at_us_ = 0U;
  /// @}
};

}  // namespace LibXR

#endif
