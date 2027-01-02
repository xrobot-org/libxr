#!/usr/bin/env python3
"""Unit tests for tools/check_architecture.py (7 Tier-1 static architecture boundaries)."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "tools"))

import check_architecture as ca  # noqa: E402


class CheckArchitectureTests(unittest.TestCase):
    """Covers positive, negative, and ratcheted edge cases for all 7 Tier-1 checks."""

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def write(self, rel_path: str, content: str) -> None:
        full = self.root / rel_path
        full.parent.mkdir(parents=True, exist_ok=True)
        full.write_text(content, encoding="utf-8")

    def keys(self) -> dict[tuple[str, str, str], int]:
        return ca.count_findings(ca.analyze_repository(self.root))

    def test_rule1_no_umbrella_include(self) -> None:
        self.write("src/libxr.hpp", "#pragma once\n")
        self.write(
            "src/core/clean.hpp",
            '#pragma once\n// #include "libxr.hpp"\nconst char* s = "#include \\"libxr.hpp\\"";\n',
        )
        self.write("src/driver/bad.hpp", '#pragma once\n#include "libxr.hpp"\n')
        self.write("driver/st/bad2.hpp", '#pragma once\n#include "../../src/libxr.hpp"\n')
        counts = self.keys()
        self.assertEqual(
            counts,
            {
                ("no-umbrella-include", "driver/st/bad2.hpp", "libxr.hpp"): 1,
                ("no-umbrella-include", "src/driver/bad.hpp", "libxr.hpp"): 1,
            },
        )

    def test_rule2_no_vendor_sdk_in_system(self) -> None:
        self.write(
            "system/freertos/good.hpp",
            '#pragma once\n#include "FreeRTOS.h"\n#include "task.h"\n',
        )
        self.write(
            "system/freertos/bad.cpp",
            '#include "esp_attr.h"\n'
            '#include "esp32s3/rom/usb/cdc_acm.h"\n'
            '#include "nvs_flash.h"\n'
            '#include <stm32f4xx.h>\n'
            '#include "stm32h7xx_ll_rcc.h"\n'
            '#include "ch32v30x.h"\n'
            '#include "debug.h"\n'
            '#include "hpm_soc.h"\n'
            '#include "board.h"\n'
            '#include "ti/devices/msp/msp.h"\n'
            '#include "ti_msp_dl_config.h"\n'
            '#include "ti/driverlib/dl_gpio.h"\n',
        )
        self.assertEqual(
            self.keys(),
            {
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "board.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "ch32v30x.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "debug.h"): 1,
                (
                    "no-vendor-sdk-in-system",
                    "system/freertos/bad.cpp",
                    "esp32s3/rom/usb/cdc_acm.h",
                ): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "esp_attr.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "hpm_soc.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "nvs_flash.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "stm32f4xx.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "stm32h7xx_ll_rcc.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "ti/devices/msp/msp.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "ti/driverlib/dl_gpio.h"): 1,
                ("no-vendor-sdk-in-system", "system/freertos/bad.cpp", "ti_msp_dl_config.h"): 1,
            },
        )

    def test_rule3_no_byte_atomic_shim(self) -> None:
        self.write(
            "driver/ch/ch32_atomic_shim.c",
            "/* __atomic_store_1 deprecated */\n"
            'const char* msg = "__atomic_test_and_set libxr_atomic_foo_1";\n'
            'const char* raw = R"(void __atomic_store_1() {})";\n'
            "unsigned int __atomic_load_4(const volatile void* ptr, int memorder) { return 0; }\n"
            "void __atomic_store_1(volatile void* ptr, unsigned char val, int m) {}\n"
            "int __atomic_test_and_set(volatile void* ptr, int m) { return 0; }\n",
        )
        self.assertEqual(
            self.keys(),
            {
                ("no-byte-atomic-shim", "driver/ch/ch32_atomic_shim.c", "__atomic_store_1"): 1,
                ("no-byte-atomic-shim", "driver/ch/ch32_atomic_shim.c", "__atomic_test_and_set"): 1,
            },
        )

    def test_rule4_no_narrow_atomic(self) -> None:
        self.write(
            "driver/linux/host_atom.hpp",
            "#include <atomic>\n"
            "std::atomic<bool> host_ok_bool{false};\n"
            "std::atomic<uint8_t> host_ok_u8{0};\n"
            "std::atomic_flag host_ok_flag = ATOMIC_FLAG_INIT;\n",
        )
        self.write(
            "system/webots/host_atom.hpp",
            "#include <atomic>\n"
            "std::atomic_flag webots_ok_flag = ATOMIC_FLAG_INIT;\n",
        )
        self.write(
            "driver/hpm/mcu_atom.hpp",
            "#include <atomic>\n"
            "std::atomic_flag mcu_bad_flag = ATOMIC_FLAG_INIT;\n",
        )
        self.write(
            "system/freertos/rtos_atom.hpp",
            "#include <atomic>\n"
            "std::atomic<bool> rtos_bad_bool{false};\n",
        )
        self.write(
            "src/core/atom.hpp",
            "#include <atomic>\n"
            'const char* s = "std::atomic<bool>";\n'
            'const char* r = R"(std::atomic<uint8_t>)";\n'
            "std::atomic<uint32_t> ok_u32{0};\n"
            "std::atomic<void*> ok_ptr{nullptr};\n"
            "std::atomic<bool*> ok_bptr{nullptr};\n"
            "std::atomic_ref<uint32_t> ok_ref_u32{val};\n"
            "std::atomic<\n  bool\n> bad_multi_bool{false};\n"
            "std::atomic<bool> bad_bool{false};\n"
            "std::atomic<uint8_t> bad_u8{0};\n"
            "std::atomic_ref<volatile uint8_t> bad_ref_u8{v};\n"
            "std::atomic_ref<const short unsigned int> bad_ref_short{sval};\n"
            "std::atomic_uint16_t bad_u16{0};\n"
            "std::atomic_flag bad_flag = ATOMIC_FLAG_INIT;\n"
            "wchar_t q1 = L'\"'; std::atomic<char> bad_after_lchar{0};\n"
            "auto q2 = u8'\"'; auto num = 1'000; std::atomic<char8_t> bad_after_u8char{0};\n",
        )
        self.assertEqual(
            self.keys(),
            {
                ("no-narrow-atomic", "driver/hpm/mcu_atom.hpp", "std::atomic_flag"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic<bool>"): 2,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic<char8_t>"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic<char>"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic<uint8_t>"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic_flag"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic_ref<const short unsigned int>"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic_ref<volatile uint8_t>"): 1,
                ("no-narrow-atomic", "src/core/atom.hpp", "std::atomic_uint16_t"): 1,
                ("no-narrow-atomic", "system/freertos/rtos_atom.hpp", "std::atomic<bool>"): 1,
            },
        )

    def test_rule5_no_heavy_stl_in_mcu(self) -> None:
        self.write("driver/linux/host_ok.hpp", "#include <stdexcept>\n#include <sstream>\n")
        self.write(
            "src/core/guarded.hpp",
            "#if defined(__linux__) || defined(__APPLE__)\n#include <sstream>\n#endif\n"
            "#if defined(__linux__) && defined(SOME_FEATURE)\n#include <sstream>\n#endif\n"
            "#if !defined(__linux__)\n#include <regex>\n#else\n#include <iostream>\n#endif\n"
            "#if defined(__linux__)\n#elif defined(FOO_MCU)\n#include <stdexcept>\n#endif\n"
            "#if !((FOO) == (BAR)) && defined(__linux__)\n#include <sstream>\n#endif\n"
            "#if ((FOO) + (BAR)) && defined(__linux__)\n#include <sstream>\n#endif\n"
            "#if 010 && defined(__linux__)\n#include <sstream>\n#endif\n"
            "#if 00\n#include <regex>\n#endif\n"
            'const char* multi_raw = R"(\n#include <regex>\n#if defined(__linux__)\n)";\n'
            "#if 0777\n#include <iostream>\n#endif\n",
        )
        self.write(
            "src/core/mixed.hpp",
            "#if defined(__linux__) || defined(FOO_MCU)\n#include <sstream>\n#endif\n"
            "#if 0b1010'0101u\n#include <regex>\n#endif\n"
            "#if !((FOO) == (BAR)) || defined(FOO_MCU)\n#include <iostream>\n#endif\n",
        )
        self.write("driver/st/bad_mcu.cpp", "#include <iostream>\n")
        self.write("src/core/bad_shared.cpp", "#include <stdexcept>\n")
        self.assertEqual(
            self.keys(),
            {
                ("no-heavy-stl-in-mcu", "driver/st/bad_mcu.cpp", "<iostream>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/bad_shared.cpp", "<stdexcept>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/guarded.hpp", "<iostream>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/guarded.hpp", "<regex>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/guarded.hpp", "<stdexcept>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/mixed.hpp", "<iostream>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/mixed.hpp", "<regex>"): 1,
                ("no-heavy-stl-in-mcu", "src/core/mixed.hpp", "<sstream>"): 1,
            },
        )

    def test_rule6_include_dag_and_cycles(self) -> None:
        self.write("src/system/mutex.hpp", "#pragma once\n")
        self.write("src/driver/timebase.hpp", "#pragma once\n")
        self.write("src/driver/spi.hpp", "#pragma once\n")
        self.write("src/driver/flash.hpp", "#pragma once\n")

        # Pure layer allowing timebase.hpp, Flash adapter allowing flash.hpp
        self.write("system/none/ok.cpp", '#include "timebase.hpp"\n')
        self.write("src/system/ok_sys.hpp", '#pragma once\n#include "timebase.hpp"\n')
        self.write("src/middleware/database/raw/raw.hpp", '#pragma once\n#include "flash.hpp"\n')
        self.write("driver/esp/ok_sdk.hpp", "#pragma once\n#include <driver/gpio.h>\n")

        # Disallowed driver include from pure software + src/system + angle includes + mutex
        self.write("src/core/win_inc.hpp", '#pragma once\n#include "..\\\\driver\\\\spi.hpp"\n')
        self.write("src/system/bad_sys.hpp", '#pragma once\n#include "../driver/spi.hpp"\n')
        self.write("src/core/angle_bad.hpp", "#pragma once\n#include <spi.hpp>\n")
        self.write("src/middleware/database/interface.hpp", '#pragma once\n#include "spi.hpp"\n')
        self.write("src/structure/bad_struct.hpp", '#pragma once\n#include "mutex.hpp"\n')
        self.write(
            "src/structure/angle_mutex.hpp",
            "#pragma once\n#include <mutex.hpp>\n#include <mutex>\n",
        )

        # #ifndef ... #else ... #endif is not a pure include guard (stays conditional)
        self.write(
            "src/core/non_guard.hpp",
            '#ifndef NON_GUARD_HPP\n#define NON_GUARD_HPP\n#include "spi.hpp"\n#else\n#endif\n',
        )

        # Ambiguous header basename is skipped without false positive
        self.write("system/linux/ambig.hpp", "#pragma once\n")
        self.write("src/driver/ambig.hpp", "#pragma once\n")
        self.write("src/core/uses_ambig.hpp", '#pragma once\n#include "ambig.hpp"\n')

        # Include-guarded 2-node unconditional cycle + 1-node self-include cycle + angle cycle
        self.write(
            "src/core/a.hpp",
            '#ifndef A_HPP\n#define A_HPP\n#include "b.hpp"\n#endif\n',
        )
        self.write(
            "src/core/b.hpp",
            '#ifndef B_HPP\n#define B_HPP\n#include "a.hpp"\n#endif\n',
        )
        self.write("src/core/aa.hpp", "#pragma once\n#include <core/bb.hpp>\n")
        self.write("src/core/bb.hpp", "#pragma once\n#include <aa.hpp>\n")
        self.write(
            "src/core/self.hpp",
            '#ifndef SELF_HPP\n#define SELF_HPP\n#include "self.hpp"\n#endif\n',
        )
        # Conditional back-edge does not form an unconditional cycle
        self.write("src/core/c.hpp", '#pragma once\n#include "d.hpp"\n')
        self.write("src/core/d.hpp", '#pragma once\n#ifdef ENABLE_C\n#include "c.hpp"\n#endif\n')

        self.assertEqual(
            self.keys(),
            {
                ("layer-no-driver", "src/core/angle_bad.hpp", "src/driver/spi.hpp"): 1,
                ("layer-no-driver", "src/core/win_inc.hpp", "src/driver/spi.hpp"): 1,
                ("layer-no-driver", "src/middleware/database/interface.hpp", "src/driver/spi.hpp"): 1,
                ("layer-no-driver", "src/system/bad_sys.hpp", "src/driver/spi.hpp"): 1,
                ("no-src-include-cycle", "src/core/a.hpp", "src/core/b.hpp"): 1,
                ("no-src-include-cycle", "src/core/aa.hpp", "src/core/bb.hpp"): 1,
                ("no-src-include-cycle", "src/core/b.hpp", "src/core/a.hpp"): 1,
                ("no-src-include-cycle", "src/core/bb.hpp", "src/core/aa.hpp"): 1,
                ("no-src-include-cycle", "src/core/self.hpp", "src/core/self.hpp"): 1,
                ("structure-no-mutex", "src/structure/angle_mutex.hpp", "src/system/mutex.hpp"): 1,
                ("structure-no-mutex", "src/structure/bad_struct.hpp", "src/system/mutex.hpp"): 1,
            },
        )

    def test_rule7_no_ifdef_single_core(self) -> None:
        self.write(
            "src/core/libxr_def.hpp",
            "#ifndef LIBXR_SINGLE_CORE\n#define LIBXR_SINGLE_CORE 0\n#endif\n"
            "#if LIBXR_SINGLE_CORE\n#endif\n"
            "#if defined(LIBXR_SINGLE_CORE) && LIBXR_SINGLE_CORE\n#endif\n"
            "#if 0\n#elif defined(LIBXR_SINGLE_CORE) && LIBXR_SINGLE_CORE\n#endif\n",
        )
        self.write(
            "src/core/bad_sc.hpp",
            "#ifdef LIBXR_SINGLE_CORE\n#endif\n"
            "#ifndef LIBXR_SINGLE_CORE\n#endif\n"
            "#if defined(LIBXR_SINGLE_CORE)\n#elif defined(LIBXR_SINGLE_CORE)\n#endif\n"
            "#if defined(LIBXR_SINGLE_CORE) && defined(OTHER)\n#endif\n"
            "#if 0\n#elifdef LIBXR_SINGLE_CORE\n#elifndef LIBXR_SINGLE_CORE\n#endif\n",
        )
        self.assertEqual(
            self.keys(),
            {("no-ifdef-single-core", "src/core/bad_sc.hpp", "LIBXR_SINGLE_CORE"): 7},
        )

    def test_rule8_no_forbidden_naming(self) -> None:
        self.write(
            "src/core/good.hpp",
            "#pragma once\n"
            "// kOldComment g_comment\n"
            'const char* s = "kString s_string";\n'
            "constexpr uint32_t MAX_HZ = 100;\n"
            "int kHz = 1;\n"
            "int m_0 = 0;\n"
            "int s_1 = 0;\n",
        )
        self.write(
            "src/core/bad.hpp",
            "#pragma once\n"
            "constexpr int kBadConst = 1;\n"
            "constexpr int kSplit\\\nConst = 2;\n"
            "int g_global = 0;\n"
            "int g_Count = 0;\n"
            "int g_fooBar = 0;\n",
        )
        self.write(
            "test/bad_test.cpp",
            "int s_local = 0;\n"
            "int m_field = 0;\n"
            "int m_Field = 0;\n"
            "int g_\\\nsplit = 0;\n"
            "void f() { g_error_free(); }\n",
        )
        self.write(
            "driver/linux/glib_ok.cpp",
            "void f() { g_error_free(); g_free(nullptr); }\n",
        )
        self.assertEqual(
            self.keys(),
            {
                ("no-forbidden-naming", "src/core/bad.hpp", "g_Count"): 1,
                ("no-forbidden-naming", "src/core/bad.hpp", "g_fooBar"): 1,
                ("no-forbidden-naming", "src/core/bad.hpp", "g_global"): 1,
                ("no-forbidden-naming", "src/core/bad.hpp", "kBadConst"): 1,
                ("no-forbidden-naming", "src/core/bad.hpp", "kSplitConst"): 1,
                ("no-forbidden-naming", "test/bad_test.cpp", "g_error_free"): 1,
                ("no-forbidden-naming", "test/bad_test.cpp", "g_split"): 1,
                ("no-forbidden-naming", "test/bad_test.cpp", "m_Field"): 1,
                ("no-forbidden-naming", "test/bad_test.cpp", "m_field"): 1,
                ("no-forbidden-naming", "test/bad_test.cpp", "s_local"): 1,
            },
        )

    def test_unified_ratchet_and_scc_new_edge(self) -> None:
        self.write("src/core/a.hpp", '#ifndef A_H\n#define A_H\n#include "b.hpp"\n#endif\n')
        self.write("src/core/b.hpp", '#ifndef B_H\n#define B_H\n#include "a.hpp"\n#endif\n')
        baseline_file = self.root / "tools" / "architecture_baseline.json"
        ca.write_baseline(baseline_file, self.keys())

        # Equal to baseline passes
        baseline = ca.load_baseline(baseline_file)
        reg, shrink = ca.evaluate_ratchet(ca.analyze_repository(self.root), baseline)
        self.assertEqual(reg, [])
        self.assertEqual(shrink, [])

        # Adding a 3rd edge into an existing SCC fails ratchet immediately
        self.write("src/core/b.hpp", '#ifndef B_H\n#define B_H\n#include "c.hpp"\n#endif\n')
        self.write("src/core/c.hpp", '#ifndef C_H\n#define C_H\n#include "a.hpp"\n#endif\n')
        reg, _ = ca.evaluate_ratchet(ca.analyze_repository(self.root), baseline)
        self.assertIn((("no-src-include-cycle", "src/core/b.hpp", "src/core/c.hpp"), 1, 0), reg)
        self.assertIn((("no-src-include-cycle", "src/core/c.hpp", "src/core/a.hpp"), 1, 0), reg)

    def test_cli_baseline_paths(self) -> None:
        self.write("src/core/clean.hpp", "#pragma once\n")
        with tempfile.TemporaryDirectory() as ext_dir:
            ext_baseline = Path(ext_dir) / "outside_baseline.json"
            rc_update = ca.main(
                ["--repo-root", str(self.root), "--baseline", str(ext_baseline), "--update-baseline"]
            )
            self.assertEqual(rc_update, 0)
            self.assertTrue(ext_baseline.is_file())
            missing = Path(ext_dir) / "does_not_exist.json"
            rc_missing = ca.main(["--repo-root", str(self.root), "--baseline", str(missing)])
            self.assertEqual(rc_missing, 2)


if __name__ == "__main__":
    unittest.main()
