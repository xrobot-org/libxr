#pragma once

#include <optional>

#include "libxr_def.hpp"
#include DEF2STR(LIBXR_CH32_CONFIG_FILE)

#include "usb/backend/fsdev.hpp"

#if defined(RCC_APB1Periph_USB) || defined(__DOXYGEN__)

/**
 * @brief 断开时把 D+（PA12）拉低 / Drive D+ (PA12) low while detached
 * @note 默认 1，见 CH32USBDeviceFS 的说明；PA12 不能被驱动的板子定义为 0。
 *       Default 1, see the notes of CH32USBDeviceFS; a board whose PA12 must not be
 *       driven defines it as 0.
 */
#if !defined(LIBXR_CH32_USBD_DP_DETACH)
#define LIBXR_CH32_USBD_DP_DETACH 1
#endif

namespace LibXR
{

/**
 * @class CH32USBDeviceFS
 * @brief CH32 USBD（PMA 型全速设备控制器）/ CH32 USBD (PMA full-speed controller)
 *
 * 寄存器与 PMA 模型同 USB::FSDevDevice（CH32FV2x_V3xRM 21.3, p.326-337）。
 * Register and PMA model match USB::FSDevDevice (CH32FV2x_V3xRM 21.3, p.326-337).
 *
 * @note 中断：同时使能同优先级的 USB_LP_CAN1_RX0 与 USB_HP_CAN1_TX（等时传输不及时
 *       触发 LP，板测现象与手册 p.321 描述有出入；同优先级保证 Dispatch 不重入，并
 *       与 ch32_usbcan_shared.cpp 中的 CAN1 共享向量互斥）。
 *       Interrupts: both USB_LP_CAN1_RX0 and USB_HP_CAN1_TX are enabled at equal
 *       priority (observed on-board behavior differs from manual p.321 for isochronous
 *       LP triggers; equal priority keeps Dispatch non-reentrant and serialized with
 *       CAN1).
 * @note 硬件约束与缓解措施：启用 EnableEp0BulkGate / EnableEp0EarlyOut 缓解 CONTROL
 *       EP0 忽略 STAT_RX 覆盖多包控制写，关闭数据端点置 NAK 而非 DISABLED 规避 IN
 *       半字损坏，启用 EnableRxCountLatch 缓解 IN ACK 导致未读 COUNTn_RX 变为 0x3FE
 *       （EP0 SETUP 覆盖与 OUT 计数锁存两路径在中断读取前仍存在残余窗口）；SYSCLK 需
 *       >= 96 MHz 以缩短 EP0 SETUP 覆盖窗口。
 *       Hardware constraints and mitigations: EnableEp0BulkGate / EnableEp0EarlyOut
 *       mitigate EP0 CONTROL overwrites and EnableRxCountLatch mitigates IN ACK
 *       corrupting unread COUNTn_RX to 0x3FE (a pre-ISR read window still remains on
 *       both paths); data endpoints close to NAK (not DISABLED) to avoid IN half-word
 *       corruption; SYSCLK >= 96 MHz bounds the EP0 SETUP overwrite window.
 * @note PMA 共用 512 B：CAN1 占高 128 B，CAN1+CAN2 占高 256 B（手册 p.322），构造后
 *       禁止再创建 CH32CAN。LIBXR_CH32_USBD_DP_DETACH=1 时断开期间拉低 PA12。
 *       PMA shares 512 B with CAN (CAN1 takes top 128 B, CAN1+CAN2 top 256 B; manual
 *       p.322); no CH32CAN may be constructed afterwards.
 */
class CH32USBDeviceFS : public USB::FSDevDevice
{
 public:
  /**
   * @brief 构造并初始化 USBD 控制器 / Construct and initialize the USBD controller
   * @param rx_ep_cfgs OUT 端点配置（下标为端点号，EP0 必填）/ OUT endpoint configs
   * @param tx_ep_cfgs IN 端点配置（同上）/ IN endpoint configs
   * @param packet_size EP0 包长 / EP0 max packet size
   * @param vid 厂商 ID / Vendor ID
   * @param pid 产品 ID / Product ID
   * @param bcd bcdDevice 版本号 / bcdDevice release number
   * @param languages 字符串语言包 / String language packs
   * @param configs 每个配置的类列表 / Class lists per configuration
   * @param uid 可选序列号后缀（构造期间拷贝）/ Optional serial suffix (copied)
   * @param pma_limit PMA 可用字节上限（0 表示使用 CAN 剩余全部）/
   *        Usable PMA byte limit (0 = all bytes left by CAN)
   * @param slot_count 每端点槽数（0 为默认）/ Slots per endpoint (0 = default)
   * @param irq_priority 可选 PFIC 原始 IPRIOR 字节（写入 USB_LP 并同步 USB_HP；
   *        std::nullopt 保留当前 USB_LP 优先级）/ Optional raw PFIC IPRIOR byte
   * @note 打开 48 MHz 与 USBD 时钟并复位控制器；中断源与上拉在 Start 时开启。/
   *       Enables USB clocks and resets controller; IRQs and pull-up enable at Start.
   */
  CH32USBDeviceFS(
      const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>&
          configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0,
      std::optional<uint8_t> irq_priority = std::nullopt);

  /**
   * @brief 构造支持硬件双缓冲等时端点的控制器；参数见默认构造函数 / Construct with
   *        isochronous double-buffer endpoint support; parameters as for default ctor
   */
  CH32USBDeviceFS(
      USB::FSDevIso, const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>&
          configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0,
      std::optional<uint8_t> irq_priority = std::nullopt);

 protected:
  /// 内部 1.5 kΩ 上拉：EXTEN_CTR 的 USBD_PU_EN / The internal 1.5 kOhm pull-up:
  /// USBD_PU_EN of EXTEN_CTR
  void Connect(bool on) override;
  /// 屏蔽两条线 / Mask both lines (NVIC_DisableIRQ)
  void MaskInterrupt() override;
  /// 高优先级线取低优先级线的优先级，开两条线 / The high-priority line takes the
  /// low-priority line's priority; both lines unmasked
  void UnmaskInterrupt() override;
  /// NVIC_SetPendingIRQ(USB_LP_CAN1_RX0_IRQn)，返回 true / NVIC_SetPendingIRQ, true
  bool PendInterrupt() override;
  /// 断开期间：收发器断电、关 USBD 时钟、PA12 推挽输出低 / While detached: transceiver
  /// powered down, USBD clock off, PA12 push-pull low
  bool HoldDetached() override;
  /// 恢复 PA12 的配置、开 USBD 时钟 / Restore PA12's configuration, USBD clock on
  void ReleaseDetached() override;

 private:
  static USB::FSDevDevice::MemoryMap ControllerMemoryMap();
  static size_t PmaLimit(size_t requested);
  void InitPlatform(std::optional<uint8_t> irq_priority);

  /// HoldDetached 保存的 PA12 配置（CFGHR[19:16]、OUTDR12）/ PA12's configuration saved
  /// by HoldDetached (CFGHR[19:16], OUTDR12)
  uint32_t dp_saved_[2] = {};
};

}  // namespace LibXR

#endif  // defined(RCC_APB1Periph_USB) || defined(__DOXYGEN__)
