#pragma once

#include <cstdint>
#include <initializer_list>
#include <optional>

#include "ch32_usb.hpp"
#include "ch32_usb_endpoint.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

namespace LibXR
{

#if defined(USBFSD) || defined(__DOXYGEN__)

/**
 * @class CH32USBOtgFS
 * @brief CH32 OTG FS 设备/ CH32 OTG FS device
 *
 * 一个控制器一个对象。控制器中断只调用 OnControllerInterrupt；硬件事件在
 * ServiceHardware 里处理，线程的请求挂起本中断，所以 owner 总在 USBFS 中断里。
 * One object per controller. The controller interrupt only calls
 * OnControllerInterrupt; hardware events are handled in ServiceHardware, and a thread's
 * request pends this interrupt, so the owner always runs in the USBFS interrupt.
 */
class CH32USBOtgFS : public USB::DeviceService,
                     private USB::EndpointPool,
                     public USB::DeviceCore
{
 public:
  /// 设备类列表 / Class lists of the configurations
  using Configs = std::initializer_list<const std::initializer_list<USB::DeviceClass*>>;
  /// 字符串语言包 / String language packs
  using Languages = std::initializer_list<const USB::DescriptorStrings::LanguagePack*>;

  /**
   * @brief 构造设备、端点和设备核心 / Construct the device, endpoints, and core
   * @param rx_ep_cfgs OUT 块数组（下标为端点号，缺席传 {nullptr, 0}）/
   *        OUT blocks indexed by endpoint number ({nullptr, 0} when absent)
   * @param tx_ep_cfgs IN 块数组（同上）/ IN blocks (same layout)
   * @param packet_size EP0 包长 / EP0 packet size
   * @param vid 厂商 ID / Vendor ID
   * @param pid 产品 ID / Product ID
   * @param bcd bcdDevice 版本号 / bcdDevice release number
   * @param languages 字符串语言包 / String language packs
   * @param configs 每个配置的类列表 / Class lists per configuration
   * @param uid 可选序列号后缀（构造期间拷贝）/ Optional serial suffix (copied)
   * @param irq_priority 可选 PFIC 原始 IPRIOR 字节（std::nullopt 保留当前配置）/
   *        Optional raw PFIC IPRIOR byte (std::nullopt keeps BSP priority)
   * @note 双向同号时共享（IN 块在 OUT+64，各 >=64 B）；单向块 >=128 B；EP0 双向传同一块
   *       （>=64 B）。/
   *       Shared ep_num requires IN at OUT+64 (>=64 B each); single >=128 B; both EP0 IN
   *       and OUT must pass the same memory block (>=64 B).
   */
  CH32USBOtgFS(const std::initializer_list<RawData>& rx_ep_cfgs,
               const std::initializer_list<RawData>& tx_ep_cfgs,
               USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
               uint16_t bcd, const Languages& languages, const Configs& configs,
               ConstRawData uid = {nullptr, 0},
               std::optional<uint8_t> irq_priority = std::nullopt);

  /// 构造末尾发布的静态实例指针（供中断入口分派）/ Published instance for ISR dispatch
  static inline CH32USBOtgFS* self_ = nullptr;

 protected:
  void ServiceHardware(bool in_isr) override;
  /// NVIC_DisableIRQ(USBFS_IRQn)
  void MaskInterrupt() override;
  /// NVIC_EnableIRQ(USBFS_IRQn)
  void UnmaskInterrupt() override;
  /// NVIC_SetPendingIRQ(USBFS_IRQn)，返回 true / NVIC_SetPendingIRQ(USBFS_IRQn), true
  bool PendInterrupt() override;
  /// 状态 IN 完成时写 DEV_ADDR / Writes DEV_ADDR when the status IN has completed
  void SetAddress(uint8_t address, AddressStage stage) override;
  /// EP0 RX 置 ACK / EP0 RX to ACK
  void OnControlReady() override;
  /// 仅 owner：复位 SIE、使能中断和上拉 / Owner only: set up SIE and attach
  void StartController(bool in_isr) override;
  /// 仅 owner：断开、复位 SIE 并启动最短断开计时 / Owner only: detach, reset SIE, arm
  USB::HaltResult HaltController(bool in_isr) override;
  /// 仅 owner：最短断开时间是否已满足 / Owner only: whether minimum detach elapsed
  bool CanAttach() const override { return detach_.Elapsed(); }

 private:
  /// 建端点、登记到端点池和设备服务 / Build the endpoints, register them with the pool
  /// and the device service
  static USB::EndpointPool& AddEndpoints(CH32USBOtgFS& self,
                                         const std::initializer_list<RawData>& rx,
                                         const std::initializer_list<RawData>& tx);
  /// 最短断开时间（5 ms）/ Minimum detach time (5 ms)
  USB::DetachTimer detach_{*this, 5U};
  /// 已向设备核心报告挂起（之后还没有报告恢复或复位）；仅 owner / A suspend was
  /// reported to the device core (no resume or reset since); owner only
  bool suspended_ = false;
  /// 控制器寄存器初始化，由 StartController 调用 / Controller register set-up called by
  /// StartController
  static void SetUpController();
  /// EP0 两个方向 NAK，下一包 DATA1；总线复位和 SETUP 时 / Both EP0 directions NAK,
  /// DATA1 next; on bus reset and SETUP
  static void ResetEp0();
};

#endif  // defined(USBFSD) || defined(__DOXYGEN__)

#if LIBXR_CH32_HAS_USBHS || defined(__DOXYGEN__)

/**
 * @class CH32USBOtgHS
 * @brief CH32 OTG HS 设备/ CH32 OTG HS device
 *
 * 一个控制器一个对象。控制器中断只调用 OnControllerInterrupt；硬件事件在
 * ServiceHardware 里处理，线程的请求挂起本中断，所以 owner 总在 USBHS 中断里。
 * One object per controller. The controller interrupt only calls
 * OnControllerInterrupt; hardware events are handled in ServiceHardware, and a thread's
 * request pends this interrupt, so the owner always runs in the USBHS interrupt.
 */
class CH32USBOtgHS : public USB::DeviceService,
                     private USB::EndpointPool,
                     public USB::DeviceCore
{
 public:
  /// 设备类列表 / Class lists of the configurations
  using Configs = std::initializer_list<const std::initializer_list<USB::DeviceClass*>>;
  /// 字符串语言包 / String language packs
  using Languages = std::initializer_list<const USB::DescriptorStrings::LanguagePack*>;

  /**
   * @brief 构造设备、端点和设备核心 / Construct the device, endpoints, and core
   * @param rx_ep_cfgs OUT 块数组（下标为端点号，缺席传 {nullptr, 0}）/
   *        OUT blocks indexed by endpoint number ({nullptr, 0} when absent)
   * @param tx_ep_cfgs IN 块数组（同上）/ IN blocks (same layout)
   * @param vid 厂商 ID / Vendor ID
   * @param pid 产品 ID / Product ID
   * @param bcd bcdDevice 版本号 / bcdDevice release number
   * @param languages 字符串语言包 / String language packs
   * @param configs 每个配置的类列表 / Class lists per configuration
   * @param uid 可选序列号后缀（构造期间拷贝）/ Optional serial suffix (copied)
   * @param irq_priority 可选 PFIC 原始 IPRIOR 字节（std::nullopt 保留当前配置）/
   *        Optional raw PFIC IPRIOR byte (std::nullopt keeps BSP priority)
   * @note EP1-15 双向块独立（各 >=64 B）；EP0 共用同一块（>=64 B）。/
   *       EP1-15 blocks are independent (>=64 B each); EP0 shares one block (>=64 B).
   */
  CH32USBOtgHS(const std::initializer_list<RawData>& rx_ep_cfgs,
               const std::initializer_list<RawData>& tx_ep_cfgs, uint16_t vid,
               uint16_t pid, uint16_t bcd, const Languages& languages,
               const Configs& configs, ConstRawData uid = {nullptr, 0},
               std::optional<uint8_t> irq_priority = std::nullopt);

  /// 构造末尾发布的静态实例指针（供中断入口分派）/ Published instance for ISR dispatch
  static inline CH32USBOtgHS* self_ = nullptr;

 protected:
  void ServiceHardware(bool in_isr) override;
  /// NVIC_DisableIRQ(USBHS_IRQn)
  void MaskInterrupt() override;
  /// NVIC_EnableIRQ(USBHS_IRQn)
  void UnmaskInterrupt() override;
  /// NVIC_SetPendingIRQ(USBHS_IRQn)，返回 true / NVIC_SetPendingIRQ(USBHS_IRQn), true
  bool PendInterrupt() override;
  /// 状态 IN 完成时写 DEV_AD / Writes DEV_AD when the status IN has completed
  void SetAddress(uint8_t address, AddressStage stage) override;
  /// EP0 RX 置 ACK / EP0 RX to ACK
  void OnControlReady() override;
  /// 仅 owner：复位 SIE、以高速使能 DMA、中断和上拉 / Owner only: set up SIE & attach
  void StartController(bool in_isr) override;
  /// 仅 owner：断开、复位 SIE 并启动最短断开计时 / Owner only: detach, reset SIE, arm
  USB::HaltResult HaltController(bool in_isr) override;
  /// 仅 owner：最短断开时间是否已满足 / Owner only: whether minimum detach elapsed
  bool CanAttach() const override { return detach_.Elapsed(); }

 private:
  /// 建端点、登记到端点池和设备服务 / Build the endpoints, register them with the pool
  /// and the device service
  static USB::EndpointPool& AddEndpoints(CH32USBOtgHS& self,
                                         const std::initializer_list<RawData>& rx,
                                         const std::initializer_list<RawData>& tx);
  /// 最短断开时间（5 ms）/ Minimum detach time (5 ms)
  USB::DetachTimer detach_{*this, 5U};
  /// 控制器寄存器初始化，由 StartController 调用 / Controller register set-up called by
  /// StartController
  static void SetUpController();
  /// SPEED_TYPE 给出的当前速度 / The current speed from SPEED_TYPE
  static USB::Speed ReadBusSpeed();
  /**
   * @brief EP0 回到等待 SETUP：两个方向 DATA1，IN NAK / EP0 back to waiting for a SETUP:
   *        both directions DATA1, IN NAK
   * @param rx_res EP0 RX 的 RES：总线复位后 ACK，SETUP 后 NAK / RES of EP0 RX: ACK after
   *        a bus reset, NAK after a SETUP
   */
  static void ResetEp0(uint8_t rx_res);
  /// 节拍等待的条件：恒成立，只用它的延时 / Condition of the tick wait: always true,
  /// only its delay is used
  static bool TickCheck(void* arg);
  /// 节拍等待结束（节拍上下文）：挂起 USB 中断 / The tick wait ended (tick context):
  /// pend the USB interrupt
  static void TickDone(void* arg, ErrorCode result);

  /**
   * @brief 约 1 ms 后挂起 USB 中断的节拍等待 / Tick wait to pend USB IRQ after ~1 ms
   * @note 非挂起时每轮末尾及有停止未结束时启动；裸机需每毫秒调用
   *       DriverAsyncCondition::OnTick（见 CH32Timebase）。/
   *       Armed at pass end when awake or while stops are pending; bare-metal requires
   *       1 ms DriverAsyncCondition::OnTick calls (see CH32Timebase).
   */
  DriverAsyncCondition tick_;

  /// owner 每轮末尾检查 FRAME_NO 变化并上报 SOF（不开 SOF 中断，手册 p.340）/
  /// Owner checks FRAME_NO at pass end and reports SOF (SOF IRQ off, manual p.340)
  void ReportFrame(bool in_isr);
  static constexpr uint16_t FRAME_NO_MASK = 0xE7FFU;
  uint32_t last_frame_no_ = UINT32_MAX;  ///< 上次上报的 FRAME_NO / Last reported FRAME_NO
  bool suspended_ = false;               ///< 已向核心报告挂起 / Suspend reported to core

  /// 复位后尚未收到 SETUP（第一个 SETUP 时校准高速 chirp 后的速度）/
  /// No SETUP since bus reset (re-checks speed after HS chirp on first SETUP)
  bool setup_since_reset_ = false;
};

#endif  // LIBXR_CH32_HAS_USBHS || defined(__DOXYGEN__)

}  // namespace LibXR
