#pragma once

#include "main.h"

namespace LibXR
{

/**
 * @brief 确认链接器对 HAL_UART_IRQHandler 的 --wrap 已生效 / Check that the linker wrap
 * of HAL_UART_IRQHandler is in effect
 * @note 串口运行期靠 stm32_uart_wrap.cpp 里的包装函数闭合 HAL 中断并排空异步事件。
 *       包装没有生效时高优先级中断与 HAL 中断会并发修改句柄状态，
 *       所以构造串口对象时在这里直接报致命错误。比较的是 stm32_uart_wrap.cpp 自己对
 *       HAL_UART_IRQHandler 的引用被链接到哪里：能发现链接选项缺失；开了链接时优化而
 *       HAL 源文件仍参与其中时，CubeMX 代码里的调用可能已被编译器直接绑定，
 *       这里不一定看得出来，见 stm32_uart_wrap.cpp。
 *
 *       UART runtime relies on the wrapper in stm32_uart_wrap.cpp to bracket HAL IRQs
 *       and drain deferred events. Without the wrap, higher-priority ISRs and HAL IRQs
 *       concurrently mutate handle state, so constructing a UART stops here with a fatal
 *       error instead. The comparison checks where stm32_uart_wrap.cpp's own reference
 *       to HAL_UART_IRQHandler was linked: it catches missing link options; with
 *       link-time optimization enabled while HAL sources still participate in LTO, calls
 *       in CubeMX code may have bound directly, which this cannot always detect, see
 *       stm32_uart_wrap.cpp.
 */
void STM32UARTRequireWrap();

}  // namespace LibXR
