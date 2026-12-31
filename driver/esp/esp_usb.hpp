#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "esp_def.hpp"
#include "esp_intr_alloc.h"
#include "libxr_type.hpp"
#include "soc/soc_caps.h"
#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

#if (SOC_USB_OTG_SUPPORTED &&                                                \
     ((defined(CONFIG_IDF_TARGET_ESP32S2) && CONFIG_IDF_TARGET_ESP32S2) ||   \
      (defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_IDF_TARGET_ESP32S3))) || \
    defined(__DOXYGEN__)

namespace LibXR
{

class ESP32USBEndpoint;

/**
 * @class ESP32USBController
 * @brief ESP32-S2/S3 USB OTG（DWC2，全速，内部 DMA）控制器 /
 *        ESP32-S2/S3 USB OTG (DWC2, full-speed, internal DMA) controller.
 * @note 构造时先于 DeviceCore 建端点、开 PHY、清 ROM 栈并划分 FIFO（EP0 TX 16 字，
 *       IN 按 `in_fifo_bytes`，余下给共享 RX FIFO），之后不再改动。
 *       Builds endpoints, enables PHY, resets core, and lays out FIFOs before
 *       `DeviceCore` (EP0 TX 16 words, IN per `in_fifo_bytes`, remainder shared RX).
 */
class ESP32USBController : public USB::EndpointPool
{
 public:
  /// 端点配置项；第一项属于 EP0 / Endpoint config entry (first is EP0).
  struct EPConfig
  {
    /// 方向提示 / Direction hint.
    enum class DirectionHint : int8_t
    {
      BOTH_DIRECTIONS = -1,  ///< 内存平分给 OUT/IN / Split for OUT and IN.
      OUT_ONLY = 0,          ///< 仅 OUT / OUT only.
      IN_ONLY = 1            ///< 仅 IN / IN only.
    };

    /// 内部 DMA 可达 RAM，起点和单槽长度须 4 字节对齐 / Internal DMA RAM, 4B aligned.
    RawData buffer;
    /// 方向提示 / Direction hint.
    DirectionHint direction_hint = DirectionHint::BOTH_DIRECTIONS;
    /// IN TX FIFO 字节数（4 的倍数且 >= 64；EP0 不用）/ IN TX FIFO bytes (4B aligned).
    size_t in_fifo_bytes = 64U;

    EPConfig() = delete;
    /// 双向共用内存构造 / Construct with shared memory for both directions.
    EPConfig(RawData buffer) : buffer(buffer) {}
    /// 单方向构造 / Construct for a single direction.
    EPConfig(RawData buffer, bool is_in)
        : buffer(buffer),
          direction_hint(is_in ? DirectionHint::IN_ONLY : DirectionHint::OUT_ONLY)
    {
    }
  };

 protected:
  /**
   * @brief 建端点并初始化硬件（任务上下文，中断分配前）/
   *        Build endpoints and init hardware (task context, before IRQ alloc).
   * @param ep_cfgs 端点配置（EP0 首位）/ Endpoint configs (EP0 first).
   * @param packet_size EP0 包长 / EP0 packet size.
   */
  ESP32USBController(const std::initializer_list<EPConfig>& ep_cfgs, size_t packet_size);

  /// 复位 core 并重建寄存器基线（超时返回 false）/ Reset core; false on timeout.
  bool ResetCore();

  /// 清中断状态、使能中断并接上总线 / Clear status, enable IRQs, and attach.
  void Connect();

  /// 让 EP0 OUT 只收 SETUP，OUT 数据保持 NAK（仅 owner）/
  /// Arm EP0 OUT for SETUP only, keeping OUT data NAKed (owner only).
  void ArmSetup();

  /// 检查是否已锁存未交付的 SETUP（结合 STUP/STPKTRX/setup_pending_）/
  /// Check if a SETUP is latched and not yet handed to DeviceCore.
  bool SetupLatched() const;

  static constexpr uint32_t EP0_FIFO_WORDS = 16U;        ///< EP0 TX FIFO 字数
  static constexpr uint8_t ENDPOINT_COUNT = 7U;          ///< 端点数 / Endpoint count.
  static constexpr uint8_t MAX_IN_NUMBER = 4U;           ///< 最大 IN 号 / Max IN EP.
  static constexpr size_t SETUP_SIZE = 8U;               ///< SETUP 包长 / SETUP bytes.
  static constexpr size_t EP0_BUFFER_SIZE = 64U;         ///< EP0 缓冲 / EP0 buf size.
  static constexpr int64_t CORE_RESET_BOUND_US = 20000;  ///< 复位上限 (us)

  ESP32USBEndpoint* in_[ENDPOINT_COUNT] = {};   ///< IN 端点表 / IN endpoints.
  ESP32USBEndpoint* out_[ENDPOINT_COUNT] = {};  ///< OUT 端点表 / OUT endpoints.

  alignas(4) uint8_t setup_buffer_[EP0_BUFFER_SIZE] = {};    ///< SETUP DMA 缓冲
  alignas(4) uint8_t ep0_out_buffer_[EP0_BUFFER_SIZE] = {};  ///< EP0 OUT DMA 缓冲

 private:
  friend class ESP32USBEndpoint;

  void ProgramFifos();

  uint32_t rx_fifo_words_ = 0U;
  uint32_t tx_fifo_words_[MAX_IN_NUMBER + 1U] = {};
  size_t rx_packet_limit_ = 0U;

 protected:
  /// @name 未决停止与状态（仅 owner）/ Pending stops & state (owner only)
  /// @{
  bool setup_pending_ = false;  ///< 已锁存待交付 SETUP / Pending SETUP.
  uint8_t in_stops_ = 0U;       ///< 未决 IN 停止数 / Pending IN stops.
  uint8_t out_stops_ = 0U;      ///< 未决 OUT 停止数 / Pending OUT stops.
  bool halt_failed_ = false;    ///< ResetCore 失败锁存 / Latch when ResetCore fails.
  /// @}
};

/**
 * @class ESP32USBDevice
 * @brief ESP32-S2/S3 USB 设备 / ESP32-S2/S3 USB device.
 * @note 必须在任务中构造（分配中断并打开 PHY）。无 `PendInterrupt`（电平触发），
 *       屏蔽时将中断源改接到不用的 6 号 CPU 中断。
 *       Construct in a task (allocates IRQ and opens PHY). No `PendInterrupt` (level
 *       IRQ); masking routes the source to unused CPU interrupt 6.
 */
class ESP32USBDevice : public ESP32USBController,
                       public USB::DeviceService,
                       public USB::DeviceCore
{
 public:
  /**
   * @brief 构造 ESP32 USB 设备 / Construct ESP32 USB device.
   * @param ep_cfgs 端点配置 / Endpoint configurations.
   * @param packet_size EP0 包长 / EP0 packet size.
   * @param vid 厂商 ID / Vendor ID.
   * @param pid 产品 ID / Product ID.
   * @param bcd 设备版本号 / bcdDevice.
   * @param lang_list 字符串语言包 / String language packs.
   * @param configs 配置类列表 / Class lists per configuration.
   * @param uid 序列号后缀（构造时拷贝）/ Serial suffix (copied on construction).
   * @note 设备对象自身（内含 EP0 DMA 缓冲）与各端点缓冲区均须置于内部 DMA 可达 RAM。
   *       Both the device object itself (embedding the EP0 DMA buffer) and all endpoint
   *       buffers must reside in internal DMA-capable RAM.
   */
  ESP32USBDevice(
      const std::initializer_list<EPConfig> ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*> lang_list,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>> configs,
      ConstRawData uid = {nullptr, 0});

 protected:
  /// @name 设备服务入口 / DeviceService overrides
  /// @{
  void ServiceHardware(bool in_isr) override;
  void MaskInterrupt() override;
  void UnmaskInterrupt() override;
  /// @}

  /// @name 设备核心钩子 / DeviceCore hooks
  /// @{
  void SetAddress(uint8_t address, AddressStage stage) override;
  void OnControlReady() override;
  void StartController(bool in_isr) override;
  USB::HaltResult HaltController(bool in_isr) override;
  bool CanAttach() const override { return detach_.Elapsed(); }
  /// @}

 private:
  static constexpr uint32_t RESET_DETACH_MS = 10U;
  /// 到期后经 `xTimerPendFunctionCallFromISR` 在任务中置位 / Deferred via timer task.
  USB::DetachTimer detach_{*this, RESET_DETACH_MS, DeferAttach, this};
  static bool DeferAttach(void* arg);
  static void AttachInTask(void* arg, uint32_t unused);
  static constexpr uint32_t DISABLED_CPU_INTERRUPT = 6U;

  static void IsrEntry(void* arg);
  bool HaltHardware();
  void OnUsbReset(bool in_isr);
  void HandleInEndpoints(bool in_isr);
  void HandleOutEndpoints(bool in_isr);
  void HandleEp0Out(bool in_isr, uint32_t events);
  void HandleIsoIncomplete(bool in_isr);
  void HandleGlobalOutNak(bool in_isr);
  void FinishPendingStops(bool in_isr);
  void CountStopTimeouts(bool in_isr);
  void RecoverFalseSuspend();

  intr_handle_t intr_handle_ = nullptr;
  int intr_cpu_ = 0;
  uint32_t intr_number_ = 0U;
  bool reset_enum_pending_ = false;
};

/**
 * @class ESP32USBEndpoint
 * @brief ESP32-S2/S3 USB 端点（内部 DMA，停止不等总线）/
 *        ESP32-S2/S3 USB endpoint (internal DMA, non-blocking stop).
 * @note 停稳依赖 INEPNE（IN）或全局 OUT NAK（OUT，会暂时 NAK 全部 OUT 端点并丢等时 OUT
 *       包），超时以 `STOP_TIMEOUT_SOFS` 计。EP0 OUT 经 `ep0_out_buffer_` 中转拷贝。
 *       Quiescence uses INEPNE (IN) or global OUT NAK (OUT, temporarily NAKing all OUT
 *       EPs and dropping iso OUT packets), bounded by `STOP_TIMEOUT_SOFS`. EP0 OUT
 *       copies through `ep0_out_buffer_`.
 */
class ESP32USBEndpoint : public USB::SingleEndpoint
{
 public:
  static constexpr uint32_t HANDSHAKE_SPINS = 256U;  ///< 握手自旋上限 / Handshake spins.
  static constexpr uint8_t STOP_TIMEOUT_SOFS = 16U;  ///< 停止超时 SOF 数 / Stop SOFs.

  /// 构造端点（槽内存须在内部 DMA 可达 RAM）/ Construct endpoint (DMA-capable RAM).
  ESP32USBEndpoint(ESP32USBController& controller, EPNumber number, Direction direction,
                   RawData buffer);

 protected:
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  /// 批量/中断上限 127 包、IN 65535 B / OUT 65532 B；控制/等时单包 /
  /// Bulk/intr: up to 127 pkts, 65535 B IN / 65532 B OUT; ctrl/iso: 1 pkt.
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class ESP32USBDevice;
  friend class ESP32USBController;

  enum class Ep0Armed : uint8_t
  {
    SETUP,
    DATA
  };

  bool IsIn() const { return AvailableDirection() == Direction::IN; }
  uint8_t Num() const { return EPNumberToInt8(GetNumber()); }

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

  ESP32USBController& controller_;

  /// @name 在途请求（仅 owner）/ Request in flight (owner only)
  /// @{
  bool active_ = false;       ///< 硬件持有一笔请求 / Request in flight on hardware.
  bool stopping_ = false;     ///< 停止已下发未停稳 / Stop issued, not quiescent.
  bool self_stop_ = false;    ///< 后端自发停止 / Backend-initiated stop.
  bool stop_failed_ = false;  ///< 已报 TIMEOUT / TIMEOUT already reported.
  uint8_t stop_sofs_ = 0U;    ///< 停止挂起期间 SOF 计数 / SOFs while stopping.
  ErrorCode stop_report_ = ErrorCode::FAILED;  ///< 自发停止报告结果 / Self-stop result.
  uint8_t* hw_data_ = nullptr;                 ///< 请求数据指针 / Request data.
  size_t hw_length_ = 0U;                      ///< 请求长度 / Request length.
  size_t hw_programmed_ = 0U;                  ///< 写入 XFERSIZE 值 / Programmed size.
  Ep0Armed ep0_armed_ = Ep0Armed::SETUP;       ///< EP0 OUT 当前装填模式 / EP0 OUT mode.
  /// @}
};

}  // namespace LibXR

#endif
