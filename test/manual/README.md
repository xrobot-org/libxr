# 手动测试 / Manual Tests

本目录存放需要真实硬件外设或目标 RTOS 调度的手动测试头文件，以及 SlotPool Cortex-M 抢占仿真所需的 C++ 测试桩。所有检查均通过 `test/test_assert.hpp` 中的 `TEST_ASSERT` 断言，失败时立即打印位置并中止；CI 不自动运行这些测试。

This directory contains header-only manual tests for real hardware peripherals and target RTOS scheduling, together with the C++ harness used by the SlotPool Cortex-M preemption simulation. All checks use `TEST_ASSERT` from `test/test_assert.hpp`, printing the failure location and halting immediately on mismatch. CI does not execute these tests automatically.

## 目录结构 / Layout

| 路径 / Path | 说明 / Description |
| --- | --- |
| [driver/README.md](driver/README.md) | GPIO、PWM、ADC、DAC、Flash、I2C、SPI、CAN/FDCAN、UART 硬件测试 / Peripheral hardware tests |
| [system/README.md](system/README.md) | Thread、Semaphore、Mutex、Timer 目标系统测试 / Target OS concurrency and timer tests |
| `structure/slot_pool/cortex_m_preemption.cpp` | Cortex-M4 Unicorn 抢占回归测试桩，由 `tools/slot_pool/run_slot_pool_preemption.py` 编译执行 / Cortex-M4 preemption harness invoked by `tools/slot_pool/run_slot_pool_preemption.py` |

## 头文件包含 / Include Paths

外部应用将 `test/` 与对应子目录（`test/manual/driver` 或 `test/manual/system`）加入头文件搜索路径即可调用，保持原有头文件相对路径不变。

Applications can invoke these tests by adding `test/` and the corresponding subdirectory (`test/manual/driver` or `test/manual/system`) to the include search paths while keeping all header include paths unchanged.

## SlotPool Cortex-M 抢占仿真复现 / SlotPool Cortex-M Preemption Simulation

`tools/slot_pool/run_slot_pool_preemption.py` 使用 `arm-none-eabi-g++`（支持 C++20）将 `test/manual/structure/slot_pool/cortex_m_preemption.cpp` 与 `src/structure/slot_pool.cpp` 编译为 `-mcpu=cortex-m4 -mthumb -nostdlib` 的 `debug.elf` 与 `release.elf`，并在 Unicorn 仿真器中逐条指令验证抢占安全性。运行环境需要安装 `arm-none-eabi-g++` 以及 Python 依赖包 `unicorn` 和 `pyelftools`。

`tools/slot_pool/run_slot_pool_preemption.py` compiles `test/manual/structure/slot_pool/cortex_m_preemption.cpp` and `src/structure/slot_pool.cpp` with `arm-none-eabi-g++` (C++20) into `-mcpu=cortex-m4 -mthumb -nostdlib` `debug.elf` and `release.elf` images, then runs instruction-level preemption checks in Unicorn. Running it requires `arm-none-eabi-g++` and the Python packages `unicorn` and `pyelftools`.

从仓库根目录执行：

Run from the repository root:

```bash
python3 tools/slot_pool/run_slot_pool_preemption.py \
  --compiler arm-none-eabi-g++ \
  --output-dir <output-dir>
```

通过判据：脚本向标准输出和 `<output-dir>/results.json` 写入 JSON 结果，顶层 `status` 为 `"PASS"`，且 `results` 数组中的 8 个条目（`debug` 与 `release` 两种优化模式下的 `intermediate_points`、`preempted_put_get`、`multi_consumer_stale_take`、`half_cycle_ring`）状态均为 `"PASS"`。

Pass criteria: the script writes JSON to stdout and `<output-dir>/results.json` with top-level `"status": "PASS"` and all 8 entries in `results` (`intermediate_points`, `preempted_put_get`, `multi_consumer_stale_take`, and `half_cycle_ring` in both `debug` and `release` modes) reporting `"status": "PASS"`.
