#include "stm32_usb_wrap.hpp"

#include "libxr_def.hpp"

#if defined(HAL_PCD_MODULE_ENABLED)

// 链接时包装 CubeMX 调用的 HAL_PCD_Init 与 HAL_PCD_IRQHandler（见
// driver/st/CMakeLists.txt，stm32*_hal_pcd.c 须排除在 LTO 之外）；不保留
// __real_HAL_PCD_* 回退以便 --gc-sections 裁剪未使用的 HAL PCD 实现。OTG 与 FSDEV/DRD
// 运行期通过弱符号按需接入；共用 .ioc 但未启用 LibXR USB 时包装函数静默返回。
// Link-time wrappers for CubeMX's HAL_PCD_Init and HAL_PCD_IRQHandler (see
// driver/st/CMakeLists.txt; stm32*_hal_pcd.c stays out of LTO), without
// __real_HAL_PCD_* fallbacks so --gc-sections drops unused HAL PCD code. OTG and
// FSDEV/DRD runtimes hook in via weak symbols on demand; shared-.ioc builds without
// LibXR USB stay safe no-ops.

extern "C" void libxr_stm32_otg_dispatch(PCD_HandleTypeDef* hpcd) __attribute__((weak));
extern "C" void libxr_stm32_fsdev_dispatch(PCD_HandleTypeDef* hpcd) __attribute__((weak));

namespace
{
PCD_HandleTypeDef* init_handles[2] = {};
PCD_HandleTypeDef* last_init_handle = nullptr;

LIBXR_NOINLINE void CallMspInitColdFallback(PCD_TypeDef& instance)
{
  PCD_HandleTypeDef hpcd = {};
  hpcd.Instance = &instance;
  HAL_PCD_MspInit(&hpcd);
}
}  // namespace

extern "C" HAL_StatusTypeDef __wrap_HAL_PCD_Init(PCD_HandleTypeDef* hpcd)
{
  last_init_handle = hpcd;
  if (hpcd != nullptr && hpcd->Instance != nullptr)
  {
    for (auto*& slot : init_handles)
    {
      if (slot == nullptr || slot->Instance == hpcd->Instance)
      {
        slot = hpcd;
        break;
      }
    }
  }
  return HAL_OK;
}

extern "C" void __wrap_HAL_PCD_IRQHandler(PCD_HandleTypeDef* hpcd)
{
  if (libxr_stm32_otg_dispatch != nullptr)
  {
    libxr_stm32_otg_dispatch(hpcd);
    return;
  }
  if (libxr_stm32_fsdev_dispatch != nullptr)
  {
    libxr_stm32_fsdev_dispatch(hpcd);
    return;
  }
}

PCD_HandleTypeDef* LibXR::STM32USBInitHandle() { return last_init_handle; }

PCD_HandleTypeDef* LibXR::Detail::STM32USBMspInit(PCD_TypeDef& instance, bool keep_handle)
{
  for (auto* slot : init_handles)
  {
    if (slot != nullptr && slot->Instance == &instance)
    {
      HAL_PCD_MspInit(slot);
      return slot;
    }
  }
  if (keep_handle)
  {
    auto* hpcd = new PCD_HandleTypeDef{};
    hpcd->Instance = &instance;
    HAL_PCD_MspInit(hpcd);
    return hpcd;
  }
  CallMspInitColdFallback(instance);
  return nullptr;
}

void LibXR::STM32USBRequireWrap()
{
  // 通过 volatile 指针比较最终链接地址 / Read via volatile pointer to compare linked
  // addresses.
  void (*volatile handler)(PCD_HandleTypeDef*) = &HAL_PCD_IRQHandler;
  REQUIRE(handler == &__wrap_HAL_PCD_IRQHandler);
}

#endif
