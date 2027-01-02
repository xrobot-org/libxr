# LibXR 测试 / LibXR Tests

LibXR 的测试分为两类。直接位于 `test/` 各域目录中的自动测试在 Linux 主机与 CI 中运行，验证核心库、数据结构、中间件、驱动抽象与 USB/DAP 模拟行为；位于 [manual/](manual/README.md) 的手动测试面向真实外设与目标 RTOS 调度。

LibXR tests fall into two groups. Automatic tests under the domain directories in `test/` run on Linux hosts and in CI to verify core modules, data structures, middleware, driver abstractions, and USB/DAP simulations. Manual tests under [manual/](manual/README.md) target physical peripherals and target RTOS scheduling.

## 构建并运行 / Build and Run

构建并运行自动测试需要支持 C++20 的编译器、CMake 3.19 或更高版本（以下 `--no-tests=error` 需 CTest 3.17+，`--test-dir` 需 CTest 3.20+），以及 util-linux 提供的 `script`（为 `xr_test_terminal` 提供伪终端；缺失时自动回退到 `--no-platform-init`）。Linux 开发依赖见 [CI 镜像定义](../doc/ci.Dockerfile)。在仓库根目录执行：

Building and running the automatic tests requires a C++20 compiler, CMake 3.19 or newer (`--no-tests=error` requires CTest 3.17+ and `--test-dir` requires CTest 3.20+), and `script` from util-linux to provide a pseudo-terminal for `xr_test_terminal` (falling back to `--no-platform-init` when absent). See the [CI image definition](../doc/ci.Dockerfile) for Linux development packages. Run from the repository root:

```sh
cmake -S . -B build -DLIBXR_TEST_BUILD=ON -DLIBXR_DEV_ASSERT_BUILD=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel 8
ctest --test-dir build --output-on-failure --no-tests=error
```

常规自动测试分为五个主程序：`xr_test_core`、`xr_test_driver`、`xr_test_middleware`、`xr_test_usb` 与 `xr_test_debug`，各程序的用例列表分别声明在 `support/main_core.cpp` 及各领域目录下的 `main.cpp`。默认运行中不执行的独立或耗时用例（如 `timer_semantics`、`timebase`、`linux_shm_topic`、`usb_ep`、`dap_fuzz` 与 `dap_replay` 等）以 `--direct-case` 注册为独立具名 CTest，`xr_test_terminal` 以 `--group terminal` 运行终端交互分组。按名称或分组过滤时使用 `--case`、`--exclude-case`、`--group`、`--exclude-group`；需要查看完整日志时使用 `ctest -V -R`：

Ordinary automatic tests are grouped into five executables: `xr_test_core`, `xr_test_driver`, `xr_test_middleware`, `xr_test_usb`, and `xr_test_debug`, with case tables declared in `support/main_core.cpp` and each domain directory's `main.cpp`. Standalone or long-running cases excluded from default runs (such as `timer_semantics`, `timebase`, `linux_shm_topic`, `usb_ep`, `dap_fuzz`, and `dap_replay`) are registered as separate named CTests via `--direct-case`, and `xr_test_terminal` runs the `terminal` group via `--group terminal`. Filter by case or group with `--case`, `--exclude-case`, `--group`, and `--exclude-group`, or use `ctest -V -R` for full output:

```sh
./build/test/xr_test_core --case lockfree_list
./build/test/xr_test_middleware --exclude-group terminal
ctest --test-dir build -V -R '^(xr_test_debug|dap_fuzz|dap_replay)$' --no-tests=error
```

## 构建选项 / Build Options

日常开发可使用上方的 Debug 配置。CI 同时运行两种 Release 配置，分别验证开启与关闭开发断言时的优化构建；设置 `LIBXR_TEST_BUILD=OFF` 则只构建产品库。

Everyday development uses the Debug configuration above. CI also runs two Release configurations to verify optimized code with developer assertions enabled and disabled, while setting `LIBXR_TEST_BUILD=OFF` builds only the library.

| `CMAKE_BUILD_TYPE` | `LIBXR_DEV_ASSERT_BUILD` | 用途 / Purpose |
| --- | --- | --- |
| Debug | ON | 调试与完整断言检查 / Debugging with all assertions enabled |
| Release | ON | 优化代码并保留开发断言 / Optimized build keeping developer assertions |
| Release | OFF | 关闭开发断言的发布配置 / Optimized build with developer assertions off |

`test_assert_0_0` 至 `test_assert_1_1` 分别验证 `ASSERT` 与 `DEV_ASSERT` 宏的四种开关组合；`test_assert_disabled` 与 `test_print_config_matrix` 在编译期检查关闭断言或裁剪打印选项后的公共头文件；`test_none_semaphore`、`test_dfu_runtime_aba`、`test_ekf`、`test_oom_rollback`、`test_linux_can` 与 `test_power_hooks` 验证各自独立的链接或运行环境；`xrobot_freshness`、`keep_out_of_lto` 与 `config_options` 执行位于 `tools/cmake/` 的 CMake 脚本检查。测试源码中的 `TEST_ASSERT` 在测试构建中保持启用。

Targets `test_assert_0_0` through `test_assert_1_1` verify all four macro combinations of `ASSERT` and `DEV_ASSERT`. Compile-only targets `test_assert_disabled` and `test_print_config_matrix` verify public headers with assertions or print options disabled. Targets `test_none_semaphore`, `test_dfu_runtime_aba`, `test_ekf`, `test_oom_rollback`, `test_linux_can`, and `test_power_hooks` cover standalone link or runtime environments. CTests `xrobot_freshness`, `keep_out_of_lto`, and `config_options` execute the CMake script checks under `tools/cmake/`. `TEST_ASSERT` remains active in all test builds.

## 目录结构 / Directory Layout

`test/` 按验证对象划分为单层领域目录，所有测试可执行程序与具名 CTest 在 [CMakeLists.txt](CMakeLists.txt) 中显式列出。

`test/` is organized into flat domain directories by test subject, with all executables and named CTests listed explicitly in [CMakeLists.txt](CMakeLists.txt).

| 目录 / Directory | 内容 / Contents | 对应目标 / Target |
| --- | --- | --- |
| `core/` | 核心基础、打印与异步读写接口 / Core primitives, print, and RW | `xr_test_core`, `test_oom_rollback` |
| `structure/` | 容器、无锁队列与对象池 / Containers, lock-free queues, and pools | `xr_test_core` |
| `system/` | 线程、互斥量、信号量与定时器 / Thread, mutex, semaphore, and timer | `xr_test_core`, `test_none_semaphore` |
| `utils/` | 数学、CRC、变换与滤波器 / Math, CRC, transforms, and filters | `xr_test_core`, `test_ekf` |
| `middleware/` | Topic、数据库、终端、日志与 RamFS / Topic, database, terminal, logger, and RamFS | `xr_test_middleware`, `xr_test_terminal` |
| `driver/` | Bus、CAN、UART、GPIO、Flash、电源与时间基 / Bus, CAN, UART, GPIO, Flash, power, and timebase | `xr_test_driver`, `test_linux_can`, `test_power_hooks` |
| `usb/` | USB 端点、设备核心、FSDev 与设备类 / USB endpoints, device core, FSDev, and classes | `xr_test_usb`, `test_dfu_runtime_aba` |
| `debug/` | DAP、SWD/JTAG 协议、目标仿真与回放数据 / DAP, SWD/JTAG, target sims, and `replay/` | `xr_test_debug`, `dap_fuzz`, `dap_replay` |
| `config/` | 断言宏、内存策略与打印配置编译探针 / Assert modes, memory policies, and print config probes | `test_assert_*`, `test_mem_policy_*`, `test_print_config_matrix` |
| `support/` | 公共执行器、Core 入口、断言钩子与 USB 假后端 / Shared runner, core entry, fatal hook, and USB backends | `xr_test_core` 及共用支撑 / `xr_test_core` and shared support |
| `manual/` | 真实硬件与目标 RTOS 手动测试 / Real hardware and target RTOS manual tests | 手动集成 / Manual integration |

## 添加测试 / Add a Test

1. 将测试源码放入对应的领域目录，在 [CMakeLists.txt](CMakeLists.txt) 中显式列出源文件，并使用 `LibXRTest::Case<Fn>(group, name, opts)` 注册到对应主程序的用例表（`support/main_core.cpp` 或领域目录下的 `main.cpp`）；单次使用的辅助代码保留在测试文件内，跨文件共用的辅助代码放入所属目录或 `support/`。
2. 在文件头部注释说明测试覆盖的行为与前置条件，在关键步骤旁注释原因与预期结果，并使用 `TEST_ASSERT` 校验状态与输出。
3. 使用全局状态、常驻线程或子进程时，在对应代码旁说明生命周期，并在 `Case<Fn>` 选项中按需配置进程隔离（`isolated`）、启用 `PlatformInit`（`platform_init`，默认为 `false`）或从默认运行排除（`in_default`）。

1. Place the test source in the matching domain directory, list it explicitly in [CMakeLists.txt](CMakeLists.txt), and register it with `LibXRTest::Case<Fn>(group, name, opts)` in the corresponding runner table (`support/main_core.cpp` or the domain directory's `main.cpp`). Keep single-use helpers inside the test file and place shared helpers in the domain directory or `support/`.
2. Document the checked behavior and preconditions in the file header comment, explain non-obvious steps and expected results beside the code, and verify outcomes with `TEST_ASSERT`.
3. Document lifetimes beside any global state, permanent threads, or child processes, and configure process isolation (`isolated`), `PlatformInit` enabling (`platform_init`, defaults to `false`), or default-run exclusion (`in_default`) in `Case<Fn>` options.
