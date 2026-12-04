#pragma once
#include <atomic>
#include <cstdint>

#include "ch32_can_caps.hpp"
#include "shared_resource.hpp"

namespace LibXR::CH32UsbCanShared
{
/**
 * @brief USB/CAN 共享中断与资源状态 / Shared USB/CAN IRQ and resource state
 *
 * 内部共享中断包装层，采用永久登记语义：不支持空指针注销或覆盖已有不同回调。
 * Internal shared-IRQ wrapper using permanent registration: null-pointer unregistration
 * and overwriting with a different handler/context are disallowed; unused legacy
 * `register_usb_irq` has been removed.
 */
using IrqTable = SharedIrqTable<4U>;
using IrqFn = IrqTable::Handler;

/// 共享向量固定槽位：无论初始化先后，USB 始终在 CAN1 之前分发 /
/// Fixed dispatch slots: USB always runs before CAN1 regardless of init order.
inline constexpr uint32_t USB_IRQ_SLOT = 0U;
inline constexpr uint32_t CAN1_IRQ_SLOT = 1U;

inline std::atomic<uint32_t> usb_inited{0U};
inline std::atomic<uint32_t> can1_inited{0U};
inline std::atomic<uint32_t> can2_inited{0U};
// 端点对象在 Stop/Start 后仍保留 PMA 地址；分配后不能再增加 CAN 占用。
// Endpoint objects retain their PMA addresses across Stop/Start.
inline std::atomic<uint32_t> usb_pma_configured{0U};

static constexpr uint16_t USBD_PMA_BYTES_SOLO = 512;
static constexpr uint16_t USBD_PMA_BYTES_WITHCAN = 384;
static constexpr uint16_t USBD_PMA_BYTES_WITHCAN2 = 256;

// USB/CAN 共享中断拓扑的编译期能力标志。
// Build-time capability flags for USB/CAN shared interrupt topology.
#if defined(RCC_APB1Periph_USB)
inline constexpr bool K_HAS_USB_DEV_FS = true;
#else
inline constexpr bool K_HAS_USB_DEV_FS = false;
#endif

#if defined(CAN1)
inline constexpr bool K_HAS_CAN1 = true;
#else
inline constexpr bool K_HAS_CAN1 = false;
#endif

#if LIBXR_CH32_HAS_CAN2
inline constexpr bool K_HAS_CAN2 = true;
#else
inline constexpr bool K_HAS_CAN2 = false;
#endif

inline constexpr bool K_SINGLE_CAN1 = K_HAS_CAN1 && !K_HAS_CAN2;
// CAN1 在双 CAN 器件上仍使用 USB 命名的共享中断向量。
// CAN1 uses the USB-named IRQ vectors even on dual-CAN devices.
inline constexpr bool K_USB_CAN_IRQ_SHARE = K_HAS_USB_DEV_FS && K_HAS_CAN1;
// 单 CAN、双 CAN 器件上的 FSDEV 都与 CAN 共享 PMA。
// FSDEV shares PMA with CAN on both single- and dual-CAN devices.
inline constexpr bool K_USB_CAN_SHARE = K_HAS_USB_DEV_FS && K_HAS_CAN1;

inline constexpr bool usb_can_irq_share_enabled() { return K_USB_CAN_IRQ_SHARE; }
inline constexpr bool usb_can_share_enabled() { return K_USB_CAN_SHARE; }

inline uint16_t usb_pma_limit_bytes()
{
  if constexpr (!K_USB_CAN_SHARE)
  {
    return USBD_PMA_BYTES_SOLO;
  }

  // CAN2 使用高编号过滤器组，即使应用没有创建 CAN1 对象也必须预留。
  // CAN2 uses the upper filter banks, including when no CAN1 object was created.
  if constexpr (K_HAS_CAN2)
  {
    if (can2_inited.load(std::memory_order_acquire) != 0U)
    {
      return USBD_PMA_BYTES_WITHCAN2;
    }
  }
  return can1_inited.load(std::memory_order_acquire) != 0U ? USBD_PMA_BYTES_WITHCAN
                                                           : USBD_PMA_BYTES_SOLO;
}

constinit inline IrqTable lp_rx0_irq_table{};
constinit inline IrqTable hp_tx_irq_table{};

// 非内联注册使静态库链接必须带入共享 ISR 所在的目标文件。
// Out-of-line registration retains the shared ISR object when linking libxr.a.
void register_usb_lp_irq(IrqFn fn, void* ctx = nullptr);
void register_usb_hp_irq(IrqFn fn, void* ctx = nullptr);
void register_can1_rx0(IrqFn fn, void* ctx = nullptr);
void register_can1_tx(IrqFn fn, void* ctx = nullptr);

/**
 * @brief 查询 CAN1 在共享中断模式下是否已激活 / Return whether CAN1 is active in
 *        shared-IRQ mode.
 *
 * 以 `can1_inited` 标志为准，该标志在 `CH32CAN::Init()` 完成 RX0 与 TX
 * 共享中断回调注册后置位。
 * Reflects `can1_inited`, which is published after `CH32CAN::Init()` registers both
 * RX0 and TX shared-IRQ callbacks.
 */
inline bool can1_active()
{
  if constexpr (!K_USB_CAN_IRQ_SHARE)
  {
    return false;
  }
  return can1_inited.load(std::memory_order_acquire) != 0U;
}
}  // namespace LibXR::CH32UsbCanShared
