# Usage Guide for Agents

This Guide is written in Chinese.

## 范围

这些准则适用于整个仓库，除非被子目录中的 `AGENTS.md` 覆盖。

## 项目介绍

LibXR 是由 C++20 实现的嵌入式软件框架，运行于 Linux、RTOS 和裸机平台，使用 CMake 构建。项目概况见 [README.md](./README.md)，完整的设计规范与示例见 [架构与设计规范](https://xrobot.work/docs/con_guide/architecture)。

## 命名与格式

- 以下规则适用于 `src/`、`driver/`、`system/` 和 `test/` 下所有 LibXR 自有代码，版式以根目录 `.clang-format` 为准。
- 类型、方法和自由函数使用 `PascalCase`，包括内部辅助函数。对外公开的可调用操作成员对象（如 `UART::Read`、`UART::Write`、`I2CDevice::Read`、`BusDevice::Lock`）同样使用 `PascalCase`，以保持 `obj.Read(...)` 的方法调用写法。
- 局部变量、参数、文件作用域静态变量和全局变量使用 `snake_case`；运行期 `const` 局部变量和 `const` 数据成员同样遵循变量/成员命名（分别使用 `snake_case` / `snake_case_`）。类的数据成员使用带尾部 `_` 的 `snake_case`。
- 宏、编译期常量（`constexpr` 或用于常量表达式的全局/命名空间常量）、错误码和枚举值使用 `UPPER_SNAKE_CASE`。LibXR 自有符号禁止使用 `kCamelCase` 以及 `g_`、`s_`、`m_` 匈牙利前缀。
- 第三方、厂商 SDK 及操作系统符号沿用原名，例如 GLib 的 `g_error_free`、POSIX 类型 `pollfd`/`termios` 和 HAL、ESP-IDF、HPM、TI、WCH、FreeRTOS、ThreadX API。
- C ABI、链接器和中断向量符号沿用原名，例如 `extern "C"` 接口、`__wrap_*`、`__real_*`、`libxr_*` 和 `__atomic_*`。
- STL 协议和类型特征沿用其惯例，例如 `begin`、`end`、`type`、`is_*`、`has_*`、`*_v` 和 `dependent_false_v`。数学矩阵符号（如 `EKF` 的 `P_`/`F`/`Q`/`H`/`R`、`Transform`/`Inertia` 的 `R`）与物理单位（如 `kHz`、`kB`、`kV`）沿用标准写法。
- `test/` 测试套件入口函数沿用 `test_*`。
- 为向后兼容保留已公开的底层 C/硬件映射入口，例如 CH32 的 `ch32_dma_get_channel`、`ch32_dma_get_id`、`ch32_dma_register_callback`、`ch32_get_gpio_periph`、`ch32_*_get_id`、`ch32_*_get_instance_id`、`register_usb_*_irq` 和 `register_can1_*`，以及 STM32 的 `stm32_uart_get_id` 和 `stm32_uart_get_irq`。

## 代码与构建约定

- 生产代码（`src/`、`driver/`、`system/`）不直接 `#include "libxr.hpp"`，按实际依赖引入所需头文件。
- 根目录 `CMakeLists.txt` 与 `src/`、`driver/`、`system/`、`cmake/` 不使用 `file(GLOB)` 和 `file(GLOB_RECURSE)`，全部 `.c`/`.cpp` 源文件与 `_xr_public_include_dirs` 在对应构建文件中直接列出并配置编译属性。
- `system/` 下的代码不直接包含芯片厂商 SDK 头文件。
- MCU 及跨平台共享层（`src/`、MCU `driver/`、RTOS/裸机 `system/`）的原子状态使用 32 位存储，指针原子保持 `std::atomic<T*>`，并且不新增小于 32 位的窄原子（第三方和外部 ABI 文件除外）。纯宿主平台层（`driver/{linux,webots,webasm}/` 和 `system/{linux,webots,webasm}/`）不受该限制，与 `tools/check_architecture.py` 的 `no-narrow-atomic` 规则一致。`*_atomic_shim.c` 中不恢复已废弃的 1/2 字节原子实现。
- MCU 生产路径及共享代码的 MCU 可达分支不引入 `<stdexcept>`、`<iostream>`、`<sstream>` 和 `<regex>`。
- 纯软件层（`src/core/`、`src/structure/`、`src/system/` 及纯软件 `src/middleware/`，含 `database/interface.hpp`）不直接依赖外设驱动接口 `src/driver/`（`timebase.hpp` 及同层无环边除外）；`src/structure/` 不新增 `#include "mutex.hpp"`；`src/` 不新增文件级循环包含。
- `LIBXR_SINGLE_CORE` 按 `0/1` 值宏使用（`#if LIBXR_SINGLE_CORE`），普通生产分支不使用 `#ifdef` 或 `#if defined(LIBXR_SINGLE_CORE)`。
- 许多组件只在初始化阶段分配一次内存并在运行周期内保持有效，不为了形式对称额外添加释放逻辑；实时路径不执行堆分配。
- 必选且非空的单对象参数使用 `T&` 或 `const T&`，连续内存使用 `RawData`、`ConstRawData`、`std::span` 或写明前提与长度单位的指针加长度，可选单对象使用 `T*` 并说明 `nullptr` 含义，裸指针不移交 `delete` 责任。
- 同一事务的多个步骤不通过两个及以上多语句局部 lambda 共享并修改游标、缓冲区或完成状态，改为栈上辅助结构体或显式传参的私有函数，并保持原有错误优先级与硬件副作用顺序。
- 修改 `src/`、`driver/`、`system/` 生产代码触及以下阈值时，在 PR 说明中给出取舍：`.hpp > 400` NLOC、`.cpp > 1000` NLOC、控制流嵌套 `> 4`、认知复杂度 `> 25`、非模板 `.hpp` 实现体 `> 60` NLOC、单类可变状态字段 `> 4`。

## 测试与验证

- 自动回归测试应直接编译、调用或执行被验证的生产实现。禁止将独立重写生产状态机的一次性 Python、C++ 模型作为常规回归提交。
- 新增或修改跨上下文并发原语时，应提供可复跑的有界验证、关键交错验证及负向对照。独立设计模型可以在临时目录执行，说明验证边界与结果，并将有价值的反例收敛为针对真实实现的最小回归。
- 涉及超时、取消、重入、恢复的状态机修改，应补充状态迁移说明，并验证关键事件发生在操作中段时的行为。优先扩展已有测试。
- 一个行为只在能够完整验证它的最低适当层次维护。不同参数优先使用数据表，相同测试环境复用现有辅助代码。
- 修复缺陷时，应证明新增或保留的回归能够捕获原缺陷。禁止按审查轮次、补丁编号机械追加测试函数。
- `test/` 使用 C++、必要的 C 和 CMake 构建声明。外部工具及其自身验证放入 `tools/`。
- 新增独立测试程序应说明不可共用现有程序的编译、链接或运行环境原因。
- 测试重构不得通过降低断言强度、删除关键交错、移动文件或压缩测试数据取得规模指标。
- 涉及链接、热路径、`-fno-lto` 垫片、中断向量或公共契约的改动，在最终 ELF/map 上核对符号解析与各段大小，并按需编译代表性 BSP。

每次代码改动后在仓库根目录运行构建、测试和格式检查：

```sh
cmake -S . -B build -DLIBXR_TEST_BUILD=ON -DLIBXR_DEV_ASSERT_BUILD=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel 8
ctest --test-dir build --output-on-failure --no-tests=error
tools/format_cpp_files.sh --check
tools/format_cmake_files.sh --check
tools/check_doxygen_warnings.sh
```

自动测试位于 `test/`；根 CTest 通过 util-linux `script` 为终端与交互测试提供伪终端。
