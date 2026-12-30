#pragma once

#include "main.h"

/*
 * 设备头文件的 USB 宏（寄存器指针）与命名空间 LibXR::USB 冲突，这里取消定义。控制器是否
 * 存在用 USB_BASE（经典型）和 USB_DRD_FS（DRD）判断，不受影响。
 * The device header's USB macro (the register pointer) collides with the LibXR::USB
 * namespace and is undefined here. Whether the controller exists is told by USB_BASE
 * (classic) and USB_DRD_FS (DRD), which are not affected.
 */
#undef USB

#include "usb/backend/fsdev.hpp"

#if defined(HAL_PCD_MODULE_ENABLED) && (defined(USB_BASE) || defined(USB_DRD_FS))

/*
 * PMA 的字节数：设备或 HAL 头文件给出 PMA_END_ADDR / USB_DRD_PMA_SIZE 时用它，否则按系列
 * 取；应用可以预先定义 LIBXR_STM32_USB_PMA_SIZE 覆盖。
 * Size of the PMA in bytes: PMA_END_ADDR or USB_DRD_PMA_SIZE when the device or HAL
 * header gives it, otherwise by family; an application may define
 * LIBXR_STM32_USB_PMA_SIZE beforehand to override it.
 */
#if !defined(LIBXR_STM32_USB_PMA_SIZE)
#if defined(PMA_END_ADDR)
#define LIBXR_STM32_USB_PMA_SIZE PMA_END_ADDR
#elif defined(USB_DRD_PMA_SIZE)
#define LIBXR_STM32_USB_PMA_SIZE USB_DRD_PMA_SIZE
// --- F0: USB FS Device, PMA = 1024B (dedicated) -------------------------
#elif defined(STM32F0)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- F1: F102/F103 USB FS Device, PMA = 512B，与 CAN 共用，不能并行使用 ---
#elif defined(STM32F102xB) || defined(STM32F102xC) || defined(STM32F103x6) || \
    defined(STM32F103xB) || defined(STM32F103xE) || defined(STM32F103xG)
#define LIBXR_STM32_USB_PMA_SIZE 512u

#if defined(HAL_CAN_MODULE_ENABLED)
#error "STM32F102/F103 cannot use CAN at the same time with USB."
#endif

// --- F3 小容量带 USB ：PMA = 512B，专用给 USB --------------------
#elif defined(STM32F302xB) || defined(STM32F302xC) || defined(STM32F303xB) || \
    defined(STM32F303xC) || defined(STM32F373xC)
#define LIBXR_STM32_USB_PMA_SIZE 512u

// --- F3 大容量（和 CAN 共享 1KB）的几种：F302x6/8,D/E & F303xD/E -------
// - 总共 1KB USB+CAN SRAM
// - 若 CAN 在用：USB 只能用前 768B，最后 256B 给 CAN
#elif defined(STM32F302x6) || defined(STM32F302x8) || defined(STM32F302xD) || \
    defined(STM32F302xE) || defined(STM32F303xD) || defined(STM32F303xE)

#if defined(HAL_CAN_MODULE_ENABLED)
// 给 USB 768B
#define LIBXR_STM32_USB_PMA_SIZE 768u
#else
// 整 1KB 给 USB
#define LIBXR_STM32_USB_PMA_SIZE 1024u
#endif

// --- L0: USB FS Device, PMA = 1024B (dedicated) -------------------------
#elif defined(STM32L0)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- L1: USB FS Device, PMA = 512B (dedicated) --------------------------
#elif defined(STM32L1)
#define LIBXR_STM32_USB_PMA_SIZE 512u

// --- G4: USB FS Device (V1), PMA = 1024B (dedicated) --------------------
#elif defined(STM32G4)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- G0: USB_DRD_FS (V2), PMA = 2048B (dedicated) -----------------------
#elif defined(STM32G0)
#define LIBXR_STM32_USB_PMA_SIZE 2048u

// --- C0: USB_DRD_FS (V2), PMA = 2048B (dedicated) -----------------------
#elif defined(STM32C0)
#define LIBXR_STM32_USB_PMA_SIZE 2048u

// --- H5: USB_DRD_FS (V2), PMA = 2048B (dedicated) -----------------------
#elif defined(STM32H5)
#define LIBXR_STM32_USB_PMA_SIZE 2048u

// --- WB55/35: USB FS Device, PMA = 1024B (专门给 USB) ------------------
#elif defined(STM32WB)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- L4: USB FS Device (非 OTG)，PMA = 1024B ----------------------------
#elif defined(STM32L4)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- L5: USB FS Device/DRD，PMA = 1024B -------------------------------
#elif defined(STM32L5)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- U5: USB_DRD_FS (V2)，PMA = 2048B -----------------------------------
#elif defined(STM32U5)
#define LIBXR_STM32_USB_PMA_SIZE 2048u

// --- U0: USB_DRD_FS (V2，1KB 专用) --------------------------------------
#elif defined(STM32U0)
#define LIBXR_STM32_USB_PMA_SIZE 1024u

// --- U3: USB_DRD_FS (V2，2KB 专用) --------------------------------------
#elif defined(STM32U3)
#define LIBXR_STM32_USB_PMA_SIZE 2048u

#else
#error \
    "Unknown STM32 USB FS/DRD with PMA. Please define LIBXR_STM32_USB_PMA_SIZE manually."
#endif
#endif

/*
 * 断开时把 D+（PA12）当 GPIO 推挽输出低，让带固定外部 D+ 上拉的板子也真正断开（见
 * STM32USBDeviceDevFs 的说明）。默认 1；PA12 不能被驱动的板子定义为 0。
 * While detached, D+ (PA12) is driven low as a GPIO push-pull output so that boards with
 * a fixed external D+ pull-up detach as well (see the STM32USBDeviceDevFs notes). Default
 * 1; a board whose PA12 must not be driven defines it as 0.
 */
#if !defined(LIBXR_STM32_FSDEV_DP_DETACH)
#define LIBXR_STM32_FSDEV_DP_DETACH 1
#endif

namespace LibXR
{

/**
 * @class STM32USBDeviceDevFs
 * @brief STM32 FSDEV / DRD 设备 / STM32 FSDEV or DRD device
 *
 * 基于 `USB::FSDevDevice`（经典 16 位 FSDEV，并在 `USB_DRD_FS` 上覆写 32
 * 位寄存器、缓冲描述符 与整字 PMA 访问），对控制器所属 NVIC
 * 线逐条执行屏蔽、开线并挂起首条（LP）线，不关全局中断、 不写 `CNTR`。 Builds on
 * `USB::FSDevDevice` (classic 16-bit FSDEV, overriding 32-bit registers, buffer
 * descriptors and word-only PMA accesses on `USB_DRD_FS`), masking/unmasking the
 * controller's NVIC lines and pending the first (LP) line without disabling global IRQs
 * or touching `CNTR`.
 *
 * @note 断开拉低（`LIBXR_STM32_FSDEV_DP_DETACH`，默认 1）：断开期间将收发器断电，在提供对
 *       应 HAL 时钟门控宏的系列上关闭 USB 外设时钟（无对应宏时仅置 `PDWN`），并把 `PA12`
 *       （D+）临时切为推挽低电平，使带固定外部 D+ 上拉的板卡也能触发主机重枚举；`PA12` 不
 *       可被驱动的板卡须定义
 * `LIBXR_STM32_FSDEV_DP_DETACH=0`。断开保持期间不访问控制器寄存
 *       器；非共享线在拉低期间屏蔽，待 `PendInterrupt()` 调用 `WakeHeldOnPend()`
 * 时按需恢复。 D+ detach drive (`LIBXR_STM32_FSDEV_DP_DETACH`, default 1): while
 * detached, powers down the transceiver, gates the USB peripheral clock off where HAL
 *       provides the clock macro (keeping `PDWN` alone otherwise), and drives `PA12` (D+)
 *       push-pull low so boards with a fixed external pull-up re-enumerate; define as `0`
 *       if `PA12` must not be driven. Controller registers stay untouched while held;
 *       non-shared IRQ lines are masked while held and restored as needed via
 *       `PendInterrupt()` -> `WakeHeldOnPend()`.
 * @note 最短断开计时：构造与 `HaltController()` 依赖 `DriverAsyncCondition` 节拍源计时
 *       `DETACH_MS`；到点仅解除重连门控，由 `DeviceCore` 在 owner
 * 中按运行意图决定是否连接。 Detach timing: construction and `HaltController()` count
 * `DETACH_MS` via the `DriverAsyncCondition` tick source; expiry only clears the attach
 * gate, leaving `DeviceCore` to reconnect in the owner when running is requested.
 * @note 中断线与抢占优先级：支持 `LIBXR_STM32_FSDEV_IRQS` 与
 * `LIBXR_STM32_FSDEV_SHARED_IRQ` 覆盖（未重映射 F3 19/20、带 `UCPD1` 的 G0
 * 自动按共享线处理；F1 默认按独立线管理，与 CAN 共用时须定义
 * `LIBXR_STM32_FSDEV_SHARED_IRQ=1`）。Cortex-M3+ 双线平台要求 LP 与 HP
 * 抢占优先级相同：共享线由 BSP 保证（构造期 `REQUIRE`），独立线按 LP 对齐 HP（不抬 高
 * LP）。 IRQ lines and priority: `LIBXR_STM32_FSDEV_IRQS` and
 *       `LIBXR_STM32_FSDEV_SHARED_IRQ` override defaults (unremapped F3 19/20 and G0 with
 *       `UCPD1` mark shared automatically; F1 defaults to dedicated unless
 *       `LIBXR_STM32_FSDEV_SHARED_IRQ=1` is set for CAN sharing). Cortex-M3+ dual-line
 *       parts require equal LP/HP preemption priority: enforced via `REQUIRE` on shared
 *       lines, or aligned from LP onto HP on dedicated lines without raising LP.
 * @note F1/F3 外部上拉：通过 `HAL_PCDEx_SetConnectionState` 控制，优先复用传入
 *       `HAL_PCD_Init`
 * 的持久句柄（须在设备运行期保持有效），未登记时在构造期分配一次句柄。 F1/F3 external
 * pull-up: controlled via `HAL_PCDEx_SetConnectionState`, reusing the persistent handle
 * recorded by `HAL_PCD_Init` (which must outlive the device) or allocating one once at
 * construction if none was registered.
 */
class STM32USBDeviceDevFs : public USB::FSDevDevice
{
 public:
  /// 构造并初始化控制器；参数见 FSDevDevice / Construct and initialize the controller;
  /// parameters as for FSDevDevice
  STM32USBDeviceDevFs(
      const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>&
          configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0);

  /// 构造支持硬件双缓冲等时端点的控制器；参数见默认构造函数 / Construct with
  /// isochronous double-buffer endpoint support; parameters as for default ctor
  STM32USBDeviceDevFs(
      USB::FSDevIso, const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      USB::DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid,
      uint16_t bcd,
      const std::initializer_list<const USB::DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<USB::DeviceClass*>>&
          configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0);

 protected:
  void Connect(bool on) override;
  /// 逐条 NVIC_DisableIRQ（CMSIS 自带 DSB、ISB）/ NVIC_DisableIRQ per line (CMSIS adds
  /// DSB and ISB)
  void MaskInterrupt() override;
  /// 逐条 NVIC_EnableIRQ / NVIC_EnableIRQ per line
  void UnmaskInterrupt() override;
  /// 置 LP 线挂起，返回 true / Set the LP line pending, return true
  bool PendInterrupt() override;

#if defined(USB_DRD_FS) || defined(__DOXYGEN__)
  uint32_t ReadRegister(uint32_t offset) override;
  void WriteRegister(uint32_t offset, uint32_t value) override;
  void SetTxBuf(uint8_t num, uint16_t addr) override;
  void SetTxCount(uint8_t num, uint16_t bytes) override;
  void SetRxBuf(uint8_t num, uint16_t addr) override;
  void SetRxCountEncoded(uint8_t num, uint16_t mps) override;
  uint16_t GetRxCount(uint8_t num) override;
  void SetIsoTxCount(uint8_t num, uint8_t buffer, uint16_t bytes) override;
  void SetIsoRxSize(uint8_t num, uint8_t buffer, uint16_t mps) override;
  uint16_t GetIsoRxCount(uint8_t num, uint8_t buffer) override;
  void PmaWrite(uint16_t addr, const uint8_t* src, size_t len) override;
  void PmaRead(uint8_t* dst, uint16_t addr, size_t len) override;
  void InitRegs() override;
  void SuspendRegs() override;
  void SuspendClocked() override;
  void ResumeRegs() override;
#endif
  /// 断开期间拉低 D+，见类说明 / Hold D+ low while detached, see the class notes
  bool HoldDetached() override;
  /// 放开 D+、恢复时钟 / Release D+ and restore the clock
  void ReleaseDetached() override;

 private:
  static USB::FSDevDevice::MemoryMap ControllerMemoryMap();
  void InitPlatform();
  void InitInterrupts();

  /// 控制器处理函数所挂的 NVIC 线；构造时写 / NVIC lines of the controller handler;
  /// written at construction
  IRQn_Type lines_[2] = {};
  /// 有效线数；构造时写 / Lines in use; written at construction
  uint8_t line_count_ = 0;
  /// HoldDetached 保存的 PA12 配置，ReleaseDetached 恢复 / PA12's configuration saved
  /// by HoldDetached, restored by ReleaseDetached
  uint32_t dp_saved_[5] = {};
  /// F1/F3：HAL_PCDEx_SetConnectionState 的句柄，构造时定，见类说明 / F1/F3: handle for
  /// HAL_PCDEx_SetConnectionState, set at construction, see the class notes
  PCD_HandleTypeDef* connection_handle_ = nullptr;
};

}  // namespace LibXR

#endif
