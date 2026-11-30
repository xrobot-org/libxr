#include "stm32_usb_wrap.hpp"

#include "libxr_def.hpp"
#include "main.h"

#if defined(HAL_PCD_MODULE_ENABLED)

// CubeMX 保持默认代码：MX_USB_*_PCD_Init() 调用 HAL_PCD_Init()，
// 生成的中断函数调用 HAL_PCD_IRQHandler()。
// 链接时包装这两个函数（见 driver/st/CMakeLists.txt）。
// 本文件只包含这些包装函数，因此只要 CubeMX 引用它们就会被链接。
// stm32_usb_otg.cpp（OTG）和 stm32_usb_fsdev.cpp（FSDEV/DRD）
// 中的寄存器运行期在构造设备对象时按需链接，并通过弱引用访问。包装不回退到
// __real_HAL_PCD_*，以便链接器（--gc-sections）整块裁剪未使用的 HAL PCD 实现，
// 也因此不再兼容在同一工程中通过 __real_HAL_PCD_* 使用 ST HAL PCD / USB 中间件或
// TinyUSB。 当工程共用带 USB 的 `.ioc` 但禁用 LibXR USB（如 `USB.*.enable: false`
// 或未构造任何 USB 设备对象）时：默认静态库构建下弱符号保持为空，而
// `LIBXR_OBJECT_BUILD=ON` 下运行期 目标文件无条件参与链接且其 `Dispatch()`
// 在未构造设备时为空操作；两种构建模式及多控制器 仅启用一路时，__wrap_HAL_PCD_Init()
// 统一记录句柄并返回 HAL_OK，__wrap_HAL_PCD_IRQHandler()
// 在未绑定运行期时静默返回（对共享向量及调度器启动前初始化安全）。
// 包装按工程生效，不区分 PCD 句柄：一旦链接了寄存器运行期，工程里所有 USB 设备控制器的
// 初始化和中断都交给 LibXR。
// 链接时优化（LTO）：包装是链接器解析符号时做的替换。开了 LTO 之后，调用方和定义被编译器
// 分到同一个分区时，调用在到达链接器之前就已绑定到 ST 的函数（直接调用或内联），包装对它
// 不起作用；哪些调用受影响取决于分区，随工程和优化等级变化。所以定义这两个函数的
// stm32*_hal_pcd.c 必须不参与 LTO，这样所有对它们的引用都由链接器解析；
// driver/st/CMakeLists.txt 会在工程的所有目标里找到它并加上 -fno-lto。不用 CMake 的工程开
// LTO 时要自己做到这一点。
// CubeMX keeps its default code: MX_USB_*_PCD_Init() calls HAL_PCD_Init() and the
// generated interrupt handlers call HAL_PCD_IRQHandler(). The link wraps both (see
// driver/st/CMakeLists.txt). This file holds only the wrappers, so it is linked
// whenever CubeMX references them. The register runtimes in stm32_usb_otg.cpp (OTG)
// and stm32_usb_fsdev.cpp (FSDEV/DRD) are linked on demand when a device object is
// constructed, and they are reached through weak references. No __real_HAL_PCD_* fallback
// is kept so the linker (--gc-sections) discards unused HAL PCD code, which also drops
// support for mixing ST HAL PCD / USB middleware / TinyUSB in the same project.
// When a project shares a `.ioc` with USB enabled in CubeMX but disables LibXR USB (e.g.
// `USB.*.enable: false` or no USB device constructed): weak dispatch references stay null
// under default static library builds, whereas `LIBXR_OBJECT_BUILD=ON` links the driver
// objects unconditionally and their `Dispatch()` is a no-op with no constructed device.
// Across both build modes and partial multi-controller setups, __wrap_HAL_PCD_Init()
// records `init_handle` and returns HAL_OK, and __wrap_HAL_PCD_IRQHandler() returns
// silently when no runtime is linked (safe before RTOS start and on shared IRQ vectors).
// The wrappers act for the whole project and do not tell PCD handles apart:
// once a register runtime is linked, initialization and interrupts of every USB device
// controller in the project go to LibXR. Link-time optimization
// (LTO): a wrap is a replacement the linker makes when it resolves a symbol. With LTO, a
// call whose caller and definition the compiler puts into the same partition is bound to
// ST's function (called directly or inlined) before it reaches the linker, and the wrap
// does not apply to it; which calls are affected depends on the partitioning and changes
// with the project and the optimization level. So stm32*_hal_pcd.c, which defines both
// functions, has to stay out of LTO, which leaves every reference to them to the linker;
// driver/st/CMakeLists.txt finds it in every target of the project and adds -fno-lto. A
// project that does not use CMake has to do the same when it enables LTO.

extern "C" void libxr_stm32_otg_dispatch(PCD_HandleTypeDef* hpcd) __attribute__((weak));
extern "C" void libxr_stm32_fsdev_dispatch(PCD_HandleTypeDef* hpcd) __attribute__((weak));

namespace
{
/// __wrap_HAL_PCD_Init 记下的句柄 / The handle __wrap_HAL_PCD_Init recorded
PCD_HandleTypeDef* init_handle = nullptr;
}  // namespace

extern "C" HAL_StatusTypeDef __wrap_HAL_PCD_Init(PCD_HandleTypeDef* hpcd)
{
  // 设备对象构造时由驱动初始化 core。句柄记下来，F1/F3 的连接回调要用；未构造 USB 设备
  // 时同样静默返回 HAL_OK，避免共用 .ioc 禁用 USB 时在 app_main 前触发断言。
  // The driver initializes the core when its device object is constructed. The handle
  // is kept for the connection hook of F1/F3; also returns HAL_OK when no USB device is
  // constructed so shared-.ioc projects with USB disabled stay safe before app_main.
  init_handle = hpcd;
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

PCD_HandleTypeDef* LibXR::STM32USBInitHandle() { return init_handle; }

void LibXR::STM32USBRequireWrap()
{
  // 通过 volatile 指针读取，使比较针对链接后的地址。
  // Read through a volatile pointer so the comparison is made on the linked addresses.
  void (*volatile handler)(PCD_HandleTypeDef*) = &HAL_PCD_IRQHandler;
  REQUIRE(handler == &__wrap_HAL_PCD_IRQHandler);
}

#endif
