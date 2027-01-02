#pragma once

#include "main.h"

#undef USB

#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

#if defined(HAL_PCD_MODULE_ENABLED) && (defined(USB_OTG_FS) || defined(USB_OTG_HS) || \
                                        defined(USB1_OTG_HS) || defined(USB2_OTG_HS))

namespace LibXR
{

class STM32OtgEndpoint;

/**
 * @class STM32OtgController
 * @brief STM32 OTG（DWC2）控制器：寄存器、FIFO 与端点 / STM32 OTG (DWC2) controller
 *
 * 构造时调用一次 `HAL_PCD_MspInit()` 配置时钟、引脚和 NVIC，随后直接以寄存器/LL
 * 初始化 core 并构建全部端点（先于 DeviceCore）。链接期通过 stm32_usb_wrap.cpp 包装
 * `HAL_PCD_Init()` 与 `HAL_PCD_IRQHandler()`。构造后寄存器仅在设备 owner 中访问。
 * Construction invokes `HAL_PCD_MspInit()` once for clocks, pins, and NVIC, then
 * initializes the core directly and builds endpoints before DeviceCore.
 * stm32_usb_wrap.cpp wraps `HAL_PCD_Init()` and `HAL_PCD_IRQHandler()`. Registers
 * are owner-only after construction.
 */
class STM32OtgController : public USB::EndpointPool
{
 public:
  /// PHY 接口 / PHY interface
  enum class Phy : uint8_t
  {
    EMBEDDED_FS,  ///< 片内全速 PHY / Embedded full-speed PHY
    ULPI,         ///< 外部 ULPI 高速 PHY / External ULPI high-speed PHY
    EMBEDDED_HS   ///< 片内高速 PHY / Embedded high-speed PHY
  };

  /// 控制器配置 / Controller configuration
  struct HardwareConfig
  {
#if defined(USB_OTG_EMBEDDED_PHY)
    Phy phy = Phy::EMBEDDED_FS;  ///< PHY 接口 / PHY interface
#elif defined(USB_OTG_HS_EMBEDDED_PHY)
    Phy phy = Phy::EMBEDDED_HS;  ///< PHY 接口 / PHY interface
#else
    Phy phy = Phy::ULPI;  ///< PHY 接口 / PHY interface
#endif
    bool dma = false;           ///< 使用 core 内部 DMA / Use internal DMA
    bool vbus_sensing = false;  ///< VBUS 检测 / VBUS sensing
    bool high_speed = false;    ///< 以高速枚举（需高速 PHY）/ Enumerate at high speed
    /// DMA 时 EP0 OUT 缓冲：>= 64 B、32 字节对齐、DMA 可达 /
    /// EP0 OUT DMA buffer: >= 64 B, 32-byte aligned, DMA-reachable
    RawData ep0_dma_buffer{nullptr, 0};
  };

  /// IN 端点配置：槽内存与 TX FIFO 字节数 / IN endpoint: slot memory and TX FIFO bytes
  struct EPInConfig
  {
    RawData buffer;    ///< 槽内存 / Slot memory
    size_t fifo_size;  ///< TX FIFO 字节数（>= 64 且为 4 的倍数）/ TX FIFO bytes
  };

 protected:
  /**
   * @brief 初始化 core、建端点并划分 FIFO / Init core, build endpoints, lay out FIFOs
   * @param core OTG core 寄存器 / OTG core registers
   * @param irqn 本控制器中断线 / Controller IRQ line
   * @param endpoint_count 端点数（<= 16）/ Endpoint count (<= 16)
   * @param total_fifo core FIFO RAM 字节数 / Core FIFO RAM bytes
   * @param hw 控制器配置 / Controller configuration
   * @param rx_fifo_size 共享 RX FIFO 字节数（4 的倍数且 >= 64 * OUT 端点数）/
   *        Shared RX FIFO bytes (multiple of 4, >= 64 * OUT endpoint count)
   * @param rx_ep_cfgs 各 OUT 端点槽内存（首项 EP0）/ OUT slot buffers (EP0 first)
   * @param tx_ep_cfgs 各 IN 端点配置（首项 EP0；FIFO 总和 <= total_fifo）/
   *        IN configs (EP0 first; RX + TX FIFOs <= total_fifo)
   * @note 由 STM32USBOtgDevice 构造函数在使能控制器中断前调用。/
   *       Called by STM32USBOtgDevice constructor before controller IRQ is enabled.
   */
  STM32OtgController(USB_OTG_GlobalTypeDef* core, IRQn_Type irqn, uint8_t endpoint_count,
                     size_t total_fifo, const HardwareConfig& hw, size_t rx_fifo_size,
                     const std::initializer_list<RawData>& rx_ep_cfgs,
                     const std::initializer_list<EPInConfig>& tx_ep_cfgs);

  /// @name 寄存器块（仅 owner）/ Register blocks (owner only)
  /// @{
  USB_OTG_DeviceTypeDef* Device() const;  ///< 设备寄存器块 / Device registers
  USB_OTG_INEndpointTypeDef* InEp(uint8_t num) const;    ///< IN 端点寄存器 / IN EP regs
  USB_OTG_OUTEndpointTypeDef* OutEp(uint8_t num) const;  ///< OUT 端点寄存器 / OUT EP regs
  volatile uint32_t& Fifo(uint8_t num) const;  ///< 端点 FIFO 窗口 / EP FIFO window
  /// @}

  /// 使能 EP0 OUT 接收 SETUP / Arm EP0 OUT for SETUP packets
  void ArmSetup();

  /// FIFO 模式下从 RX FIFO 弹出最多 16 项并搬入 OUT 端点（SETUP 拷入 rx_setup_）/
  /// Pop up to 16 RX FIFO entries in FIFO mode (copies SETUP to rx_setup_)
  void DrainRxFifo();

  /**
   * @brief 请求全局 OUT NAK / Request global OUT NAK
   * @note 写 SGONAK 前需 GONAKEFF 为 0（RM0468 p.2717），握手以 HANDSHAKE_SPINS 为界。/
   *       GONAKEFF must be 0 before setting SGONAK (RM0468 p.2717), bounded by
   *       HANDSHAKE_SPINS.
   */
  void RequestGlobalOutNak();

  /// 清中断状态、使能中断并连接总线 / Clear status, enable IRQs, and attach
  void Connect();

  USB_OTG_GlobalTypeDef* const core_;    ///< core 寄存器 / Core registers
  const IRQn_Type irqn_;                 ///< 中断线 / IRQ line
  const uint8_t endpoint_count_;         ///< 端点数 / Endpoint count
  const HardwareConfig hw_;              ///< 控制器配置 / Controller config
  uint32_t core_id_ = 0U;                ///< GSNPSID / Core ID (GSNPSID)
  size_t rx_packet_limit_ = 0U;          ///< RX FIFO 单包可用字节上限 / RX packet limit
  STM32OtgEndpoint* in_[16] = {};        ///< IN 端点表 / IN endpoint table
  STM32OtgEndpoint* out_[16] = {};       ///< OUT 端点表 / OUT endpoint table
  alignas(4) uint8_t rx_setup_[8] = {};  ///< FIFO 模式最近 SETUP / Last FIFO-mode SETUP
  bool setup_pending_ = false;           ///< 已锁存待交付 SETUP / Pending SETUP latched
  uint8_t in_stops_ = 0U;                ///< 未结束 IN 停止数 / Pending IN stops
  uint8_t out_stops_ = 0U;               ///< 未结束 OUT 停止数 / Pending OUT stops
  bool halt_failed_ = false;             ///< HaltController 失败锁存 / Halt failure latch

  /// 硬件已收到未交付 SETUP（DOEPINT0 STUP/STPKTRX 或 RX FIFO 队首）/
  /// True when hardware holds an undelivered SETUP
  bool SetupLatched() const;

 private:
  friend class STM32OtgEndpoint;

  void ProgramFifos(size_t rx_fifo_size);
};

/**
 * @class STM32USBOtgDevice
 * @brief STM32 OTG（DWC2）USB 设备 / STM32 OTG (DWC2) USB device
 *
 * 通过 NVIC 本线屏蔽与挂起实现设备服务（owner 总在 OTG 中断运行）。端点停止不自旋
 * 等总线，未立即停稳时返回 PENDING；若 HaltController 未能停稳则关中断并锁存直至复位。
 * Implements DeviceService via per-line NVIC mask/pend (owner runs in OTG IRQ).
 * Endpoint stops return PENDING instead of spinning on the bus; HaltController failure
 * silences controller IRQs until hardware reset.
 */
class STM32USBOtgDevice : public STM32OtgController,
                          public USB::DeviceService,
                          public USB::DeviceCore
{
 public:
  /// 中断入口（由 libxr_stm32_otg_dispatch 调用）/ ISR entry point
  static void Dispatch(USB_OTG_GlobalTypeDef* core);

 protected:
  /**
   * @brief 构造并登记设备与全部端点 / Construct and register device and endpoints
   * @param index core 编号（0 FS，1 HS）/ Core index (0 FS, 1 HS)
   * @param core OTG core 寄存器 / OTG core registers
   * @param irqn 中断线 / IRQ line
   * @param endpoint_count 端点数（<= 16）/ Endpoint count (<= 16)
   * @param total_fifo FIFO RAM 字节数 / FIFO RAM bytes
   * @param hw 控制器配置 / Controller configuration
   * @param rx_fifo_size 共享 RX FIFO 字节数 / Shared RX FIFO bytes
   * @param rx_ep_cfgs 各 OUT 端点槽内存（首项 EP0）/ OUT slot buffers (EP0 first)
   * @param tx_ep_cfgs 各 IN 端点配置（首项 EP0）/ IN configs (EP0 first)
   * @param packet_size EP0 包长 / EP0 packet size
   * @param vid 厂商 ID / Vendor ID
   * @param pid 产品 ID / Product ID
   * @param bcd bcdDevice 版本号 / bcdDevice release number
   * @param lang_list 字符串语言包 / String language packs
   * @param configs 每个配置的类列表 / Class lists per configuration
   * @param uid 可选序列号后缀（构造期间拷贝）/ Optional serial suffix (copied)
   */
  STM32USBOtgDevice(
      uint8_t index, USB_OTG_GlobalTypeDef* core, IRQn_Type irqn, uint8_t endpoint_count,
      size_t total_fifo, const HardwareConfig& hw, size_t rx_fifo_size,
      const std::initializer_list<RawData>& rx_ep_cfgs,
      const std::initializer_list<EPInConfig>& tx_ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& lang_list,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>&
          configs,
      ConstRawData uid);

  /// @name 设备服务入口 / DeviceService entries
  /// @{
  void ServiceHardware(bool in_isr) override;
  void MaskInterrupt() override;
  void UnmaskInterrupt() override;
  bool PendInterrupt() override;
  /// @}

  /// @name 设备核心后端钩子（owner）/ DeviceCore backend hooks (owner)
  /// @{
  /// 仅在 BEFORE_STATUS 写入 DCFG.DAD / Write DCFG.DAD at BEFORE_STATUS only
  void SetAddress(uint8_t address, AddressStage stage) override;
  void OnControlReady() override;
  void StartController(bool in_isr) override;
  USB::HaltResult HaltController(bool in_isr) override;
  bool CanAttach() const override { return detach_.Elapsed(); }
  /// @}

 private:
  static constexpr uint8_t MAX_DEVICES = 2;
  /// 断开并停稳硬件；失败时锁存 halt_failed_ / Detach and quiesce; latches halt_failed_
  bool HaltHardware();
  static constexpr uint32_t RESET_DETACH_MS = 10U;
  /// 最短断开计时（HaltController 停稳后启动）/ Minimum detach timer
  USB::DetachTimer detach_{*this, RESET_DETACH_MS};
  static constexpr uint32_t NO_SOF_POSITION = 0xFFFFFFFFU;

  void OnUsbReset(bool in_isr);
  void OnEnumerationDone(bool in_isr);
  void HandleInEndpoints(bool in_isr);
  void HandleOutEndpoints(bool in_isr);
  void HandleSetup(bool in_isr, USB_OTG_OUTEndpointTypeDef* out0, uint32_t events);
  void HandleIsoIncomplete(bool in_isr);
  void HandleSof(bool in_isr);
  void HandleGlobalOutNak(bool in_isr);
  /// 总线复位/挂起/断开时当场结束未结束停止（仍不成功报 TIMEOUT）/
  /// Finish pending stops immediately on reset/suspend/disconnect
  void FinishPendingStops(bool in_isr);
  /// 按 SOF 计数超时未结束停止（满 STOP_TIMEOUT_SOFS 报 TIMEOUT）/
  /// Count SOFs for pending stops and report TIMEOUT at STOP_TIMEOUT_SOFS
  void CountStopTimeouts(bool in_isr);

  const uint8_t index_;
  /// 上次处理的 DSTS.FNSOF（忽略同一微帧重复 SOF 标志）/ Last handled DSTS.FNSOF
  uint32_t last_sof_position_ = NO_SOF_POSITION;
  static inline STM32USBOtgDevice* devices_[MAX_DEVICES] = {};
};

/**
 * @class STM32OtgEndpoint
 * @brief STM32 OTG 端点 / STM32 OTG endpoint
 *
 * FIFO 模式由 CPU 读写 FIFO；DMA 模式直接读写槽（EP0 OUT 除外，经设备缓冲拷贝）。
 * 停止遵循 RM0468 p.2807 (IN) 与 p.2799-2800 (OUT)，但不在调用内等待总线 NAK 生效；
 * 未立即停稳时返回 PENDING，由 INEPNE、全局 OUT NAK 生效或 XFRC 确认，满
 * STOP_TIMEOUT_SOFS 个 SOF 报 TIMEOUT。全局 OUT NAK 窗口内 SETUP 仍接收，非等时 OUT
 * 回 NAK，等时 OUT 被丢弃（RM0090 p.1361、RM0468 p.2798）。片内禁用/刷 FIFO 握手
 * 以 HANDSHAKE_SPINS 为界。
 * FIFO mode uses CPU FIFO copies; DMA mode accesses slots directly (EP0 OUT copies via
 * device buffer). Stops follow RM0468 p.2807 (IN) and p.2799-2800 (OUT) without
 * bus-bound spins, returning PENDING until INEPNE, global OUT NAK effective, or XFRC
 * (TIMEOUT after STOP_TIMEOUT_SOFS SOFs). While global OUT NAK is active, SETUP is
 * accepted, non-iso OUT NAKs, and iso OUT is dropped (RM0090 p.1361, RM0468 p.2798).
 */
class STM32OtgEndpoint : public USB::SingleEndpoint
{
 public:
  /// 片内寄存器握手最大轮询次数 / Max reads for chip-bounded register handshakes
  static constexpr uint32_t HANDSHAKE_SPINS = 256U;
  /// 未结束停止超过该 SOF 数报 TIMEOUT / SOF limit before pending stop reports TIMEOUT
  static constexpr uint8_t STOP_TIMEOUT_SOFS = 16U;

  /**
   * @brief 构造端点并登记到控制器 / Construct endpoint and register with controller
   * @param controller 所属控制器 / Owning controller
   * @param number 端点号 / Endpoint number
   * @param direction 端点方向 / Endpoint direction
   * @param fifo_size IN TX FIFO 字节数（OUT 不用）/ IN TX FIFO bytes (unused for OUT)
   * @param buffer 槽内存 / Slot memory
   */
  STM32OtgEndpoint(STM32OtgController& controller, EPNumber number, Direction direction,
                   size_t fifo_size, RawData buffer);

 protected:
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  /// 批量/中断复位 DATA0；EP0 STALL 由下个 SETUP 清除 / Reset DATA0; EP0 clears on SETUP
  ErrorCode ClearStallHardware(bool in_isr) override;
  /**
   * @brief 返回硬件传输上限 / Hardware limits from FIFO sizes
   * @note 单包须完整放入 FIFO；批量/中断单次最多 1023 包、524284 B（10 位 PKTCNT、
   *       19 位 XFRSIZ 且 OUT 字对齐，RM0468 p.2735/2744/2801）；控制/等时单次 1 包。/
   *       Packets must fit their FIFO; bulk/int up to 1023 packets / 524284 B
   *       (RM0468 p.2735, p.2744, p.2801); control/iso 1 packet.
   */
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class STM32USBOtgDevice;
  friend class STM32OtgController;

  bool IsIn() const { return AvailableDirection() == Direction::IN; }
  uint8_t Num() const { return EPNumberToInt8(GetNumber()); }
  bool Dma() const { return controller_.hw_.dma; }

  void FillFifo();
  void ReadFifo(size_t bytes);
  void Complete(bool in_isr);
  size_t OutBytes() const;
  size_t InBytesSent() const;

  StopOutcome StopIn();
  StopOutcome StopOut();
  StopOutcome StopOutEp0();
  bool DisableIn();
  bool DisableOut();
  StopOutcome DisabledOutcome();
  void BeginPending();
  void EndPending();
  bool FinishStop(bool in_isr, bool quiescent);

  STM32OtgController& controller_;
  const size_t fifo_size_;

  /// @name 在途请求（仅 owner）/ Request in flight (owner only)
  /// @{
  bool active_ = false;       ///< 请求在途 / Request active on hardware
  bool stopping_ = false;     ///< 已写停、等停稳（期间不读写槽）/ Stopping
  bool self_stop_ = false;    ///< 后端自发起停止 / Backend-initiated stop
  bool stop_failed_ = false;  ///< 本次停止已报 TIMEOUT / Stop TIMEOUT reported
  uint8_t stop_sofs_ = 0U;    ///< 停止等待期间经过的 SOF 数 / SOFs while stopping
  ErrorCode stop_report_ = ErrorCode::ABORTED;
  uint8_t* hw_data_ = nullptr;  ///< 请求数据指针 / Request data pointer
  size_t hw_length_ = 0U;       ///< 请求总长度 / Request length
  size_t hw_programmed_ = 0U;   ///< DOEPTSIZ.XFRSIZ 编程值 / Programmed XFRSIZ
  size_t hw_done_ = 0U;         ///< FIFO 模式已搬运字节 / FIFO-mode bytes moved
  /// @}
};

#if defined(USB_OTG_FS)
/// STM32 OTG FS 设备 / STM32 OTG FS device
class STM32USBDeviceOtgFS : public STM32USBOtgDevice
{
 public:
  /// 参数见 STM32USBOtgDevice / Parameters as for STM32USBOtgDevice
  STM32USBDeviceOtgFS(
      const HardwareConfig& hw, size_t rx_fifo_size,
      const std::initializer_list<RawData> RX_EP_CFGS,
      const std::initializer_list<EPInConfig> TX_EP_CFGS,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
      ConstRawData uid = {nullptr, 0});
};
#endif

#if defined(USB_OTG_HS)
/// STM32 OTG HS 设备 / STM32 OTG HS device
class STM32USBDeviceOtgHS : public STM32USBOtgDevice
{
 public:
  /// 参数见 STM32USBOtgDevice / Parameters as for STM32USBOtgDevice
  STM32USBDeviceOtgHS(
      const HardwareConfig& hw, size_t rx_fifo_size,
      const std::initializer_list<RawData> RX_EP_CFGS,
      const std::initializer_list<EPInConfig> TX_EP_CFGS,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
      ConstRawData uid = {nullptr, 0});
};
#endif

#if !defined(USB_OTG_HS) && defined(USB1_OTG_HS)
/// STM32 OTG HS1 设备 / STM32 OTG HS1 device
class STM32USBDeviceOtgHS1 : public STM32USBOtgDevice
{
 public:
  /// 参数见 STM32USBOtgDevice / Parameters as for STM32USBOtgDevice
  STM32USBDeviceOtgHS1(
      const HardwareConfig& hw, size_t rx_fifo_size,
      const std::initializer_list<RawData> RX_EP_CFGS,
      const std::initializer_list<EPInConfig> TX_EP_CFGS,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
      ConstRawData uid = {nullptr, 0});
};
#endif

#if !defined(USB_OTG_HS) && defined(USB2_OTG_HS)
/// STM32 OTG HS2 设备 / STM32 OTG HS2 device
class STM32USBDeviceOtgHS2 : public STM32USBOtgDevice
{
 public:
  /// 参数见 STM32USBOtgDevice / Parameters as for STM32USBOtgDevice
  STM32USBDeviceOtgHS2(
      const HardwareConfig& hw, size_t rx_fifo_size,
      const std::initializer_list<RawData> RX_EP_CFGS,
      const std::initializer_list<EPInConfig> TX_EP_CFGS,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> LANG_LIST,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> CONFIGS,
      ConstRawData uid = {nullptr, 0});
};
#endif

}  // namespace LibXR

#endif
