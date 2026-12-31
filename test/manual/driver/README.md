# 驱动手动测试 / Manual Driver Tests

驱动手动测试用于验证真实外设的物理接线回环、中断上下文、配置切换与存储擦写。Linux 主机上可通过伪终端或文件验证的行为保留在自动测试中，本目录仅覆盖需要真实硬件或芯片后端的场景。

Manual driver tests verify physical loopback wiring, interrupt context, configuration switching, and non-volatile storage operations on real peripherals. Behavior reproducible on Linux hosts via pseudo-terminals or files lives in automatic tests; this directory covers checks requiring real hardware.

## 测试清单与接线要求 / Test Matrix and Wiring

| 外设 / Peripheral | 头文件与入口 / Header and Entry | 接线与前置条件 / Wiring and Preconditions |
| --- | --- | --- |
| GPIO | `gpio/test_gpio.hpp`: `TestGPIO`, `GPIOInterruptTest::Run` | 两专用引脚直连；中断测试独占输入引脚且确认 `expected_in_isr` / Wire two dedicated pins; reserve input IRQ and specify `expected_in_isr` |
| PWM | `pwm/test_pwm.hpp`: `TestPWM` | 高电平有效 PWM 输出接支持下拉的 GPIO 输入；关闭输入中断，已初始化微秒时间基 / Connect active-high PWM to pull-down GPIO; disable input IRQ and initialize microsecond timebase |
| ADC | `adc/test_adc.hpp`: `TestADC` | 向 ADC 通道施加已知稳定电压 / Apply a known stable voltage to the ADC channel |
| DAC | `dac/test_dac.hpp`: `TestDAC` | DAC 输出接 ADC 输入；电压范围满足两端外设要求 / Wire DAC output to ADC input within both devices' voltage limits |
| Flash | `flash/test_flash.hpp`: `TestFlash` | 见下方破坏性操作警告与区域要求 / See destructive-operation warning and region rules below |
| I2C | `i2c/test_i2c.hpp`: `TestI2CMemRead`, `TestI2CMemWriteRead`, `TestI2CConfig` | 独占 I2C 总线与设备；提供常驻 `I2CTestSync` 及独立工作缓冲区 / Reserve bus and device; provide caller-retained `I2CTestSync` and disjoint work buffers |
| SPI | `spi/test_spi.hpp`: `TestSPILoopback`, `TestSPIConfig` | 8 位全双工主机，`MOSI` 接 `MISO`；提供常驻 `SPITestSync` 及独立缓冲区 / 8-bit full-duplex master with `MOSI` wired to `MISO`; provide caller-retained `SPITestSync` and disjoint buffers |
| CAN / FDCAN | `can/test_can.hpp`: `CANLoopbackTest::Run`, `can/test_fdcan.hpp`: `FDCANLoopbackTest::Run` | 控制器配置为内部回环并允许接收全部标准与扩展帧；测试对象保留至系统复位 / Configure internal loopback accepting all standard and extended frames; retain test object until reset |
| UART | `uart/test_uart.hpp`: `TestUARTLoopback`, `TestUARTConfig`, `uart/test_uart_config_stress.hpp`: `TestUARTConfigStress` | `TX` 接 `RX`，8 位数据且初始队列为空；提供常驻 `UARTTestSync` 或 `UARTConfigStressSync` / Wire `TX` to `RX`, 8-bit mode with empty RX queue; provide caller-retained sync object |

## 调用与预期结果 / Invocation and Expected Behavior

调用方完成外设与系统初始化后，在普通任务上下文中构造所需的常驻同步对象（如 `UARTTestSync`、`I2CTestSync`、`SPITestSync`、`CANLoopbackTest`）与独立收发 RAM 缓冲区，再调用对应测试函数。所有测试默认执行 `BLOCK`（`MakeSync` 阻塞）与 `CALLBACK`（异步回调）模式并核对数据逐字节一致；`TestUARTConfig`、`TestI2CConfig`、`TestSPIConfig` 额外校验实测总耗时落在 `[min_elapsed_us, max_elapsed_us]` 区间内。正常返回即表示全部断言通过；任意超时、计数偏差或数据失配会立即触发 `TEST_ASSERT` 停机。

After initializing the system and peripherals, construct the required caller-retained synchronization state and disjoint RAM buffers in normal task context, then invoke the test entry. Transfers exercise both `BLOCK` (`MakeSync`) and `CALLBACK` completion modes and verify byte-for-byte payload integrity; configuration tests also verify total elapsed time within `[min_elapsed_us, max_elapsed_us]`. Normal return indicates all checks passed; any timeout, count mismatch, or data corruption halts immediately via `TEST_ASSERT`.

## Flash 破坏性操作警告与恢复 / Flash Destructive Warning and Recovery

`TestFlash` 会彻底擦除并改写指定区域内原有数据，仅可用于专供测试、可整体擦除且不包含固件或配置数据的区域；`MinEraseSize()` 与 `MinWriteSize()` 仅检查基本对齐，实际扇区独立性与合法写入批次须由调用方确认。`iterations` 默认为 1，每轮执行 2 次写入-回读校验（正向数据与逐位取反数据），共发出 `2 * iterations + 1` 次区域擦除请求，并在正常结束时将测试区域擦除为空白态。若测试中途失败或断电，区域内可能残留测试数据，需由调用方重新擦除或烧录恢复。`erased_value` 须显式传入确认的擦除字节值（如 `0xFF` 或 `0x00`），未知时传 `std::nullopt` 跳过空白校验。

`TestFlash` destructively erases and overwrites all existing contents in the target range. Reserve a legally whole-erasable region containing no firmware or configuration data; `MinEraseSize()` and `MinWriteSize()` check basic alignment only, so sector isolation and legal programming batch sizes must be verified by the caller. With `iterations = 1` by default, the test performs `2 * iterations + 1` region erases (normal pattern, bitwise inverse, and final blank erase). If a run fails or loses power mid-test, re-erase or re-flash the region to recover. Pass the documented erased byte explicitly (for example `0xFF` or `0x00`), or `std::nullopt` to skip blank verification.

## I2C 写入后恢复要求 / I2C Write-Read Persistence

`TestI2CMemWriteRead` 通过时会将第二组测试数据保留在目标寄存器或 EEPROM 地址中。需要保持原有数据的调用方必须在测试前自行保存原内容，并在测试结束后写回原值并回读校验。

A passing `TestI2CMemWriteRead` run leaves the second test pattern written in the target register or EEPROM address. Callers that require the original contents to be preserved must save them before the test, restore them afterward, and verify the restored bytes.

## MCU 板测并发与硬件覆盖范围 / MCU On-Board Concurrency and Hardware Coverage

Linux 主机自动测试不覆盖芯片专用硬件队列、DMA 停止时序与 NVIC 中断使能路径，下列条目须在对应目标板上结合真实外设与中断验证：

Linux host automatic tests do not cover chip-specific hardware queues, DMA stop sequences, or NVIC interrupt enable paths. Verify the following items on target hardware with real peripherals and interrupts:

| 平台与驱动 / Platform and Driver | 须板测验证的并发与硬件项 / Required On-Board Concurrency and Hardware Checks |
| --- | --- |
| `STM32I2C` / `CH32I2C` / `HPMI2C` | 异步看门狗超时、DMA 停止流程以及超时与迟到中断之间的交错 / Async watchdog timeout, DMA stop sequence, and interleave between timeout and late IRQ |
| `HPM5301` USB | USB 端点硬件队列追加操作的并发竞争 / Concurrent append races on the USB endpoint hardware queue |
| `MSPM0Group1Shared::EnableIRQ()` | NVIC 中断使能路径与共享中断分发行为 / NVIC interrupt enable path and shared IRQ dispatch |
