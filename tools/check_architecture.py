#!/usr/bin/env python3
"""LibXR 零编译 Tier-1 静态架构边界检查器。
Zero-build Tier-1 static architecture boundary checker for LibXR.

实现架构规范（Route B）中的 8 条确定性静态阻断检查，并采用按 (rule, path, target)
计数的统一棘轮基线（tools/architecture_baseline.json）：
1. no-umbrella-include: 生产代码（src/、driver/、system/）禁止直接 #include "libxr.hpp"；
2. no-vendor-sdk-in-system: system/* 禁止直接包含已登记的厂商芯片 SDK 头文件；
3. no-byte-atomic-shim: *_atomic_shim.c 禁止恢复 1/2 字节或 __atomic_test_and_set 兼容垫片；
4. no-narrow-atomic: MCU 及跨平台共享生产代码禁止新增小于 32 位的窄原子类型（std::atomic<bool>/8/16-bit、std::atomic_ref 及 std::atomic_flag），豁免纯宿主平台文件（driver|system/{linux,webots,webasm}/*）；
5. no-heavy-stl-in-mcu: MCU 生产文件及非纯宿主分支禁止包含 <stdexcept>/<iostream>/<sstream>/<regex>；
6. include-dag: 强制无条件头文件有向无环图（layer-no-driver、structure-no-mutex、no-src-include-cycle）；
7. no-ifdef-single-core: 禁止独立的 LIBXR_SINGLE_CORE 存在性判断分支（#ifdef/#elifdef/#elifndef/纯 defined(LIBXR_SINGLE_CORE)）。
8. no-forbidden-naming: 禁止 LibXR 自有代码使用 kCamelCase（物理单位除外）与 g_/s_/m_ 匈牙利前缀（第三方/厂商符号除外）。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path

PRODUCTION_ROOTS = ("src", "driver", "system")
SOURCE_EXTS = (".h", ".hpp", ".hh", ".hxx", ".c", ".cc", ".cpp", ".cxx")
HEADER_EXTS = (".h", ".hpp", ".hh", ".hxx")
HOST_PLATFORMS = frozenset({"linux", "webots", "webasm"})

VENDOR_SDK_HEADER_RE = re.compile(
    r"^(?:"
    r"stm32[a-z0-9_]*\.h|"
    r"core_cm[0-9+]+[a-z0-9_]*\.h|"
    r"ch32[a-z0-9_]*\.h|"
    r"debug\.h|"
    r"hpm_[a-z0-9_]*\.h|"
    r"board\.h|"
    r"ti/driverlib/.*|"
    r"ti/devices/.*|"
    r"ti_msp_dl_config\.h|"
    r"esp_[a-z0-9_./]*\.h|"
    r"esp[a-z0-9_]+/[a-z0-9_./]*\.h|"
    r"driver/[a-z0-9_./]*\.h|"
    r"hal/[a-z0-9_./]*\.h|"
    r"soc/[a-z0-9_./]*\.h|"
    r"rom/[a-z0-9_./]*\.h|"
    r"nvs(?:_flash)?\.h|"
    r"freertos/idf_additions\.h|"
    r"sdkconfig\.h"
    r")$",
    re.IGNORECASE,
)

DEPRECATED_BYTE_SHIM_RE = re.compile(
    r"\b(?:"
    r"__atomic_(?:load|store|exchange|compare_exchange|fetch_add|fetch_sub|fetch_and|fetch_or|fetch_xor|fetch_nand)_[12]|"
    r"libxr_atomic_[a-z0-9_]+_[12]|"
    r"__atomic_test_and_set"
    r")\b"
)

ATOMIC_TMPL_CANDIDATE_RE = re.compile(r"\bstd::(atomic(?:_ref)?)\s*<([^<>]+)>")
NARROW_SCALAR_SINGLE = frozenset(
    {"bool", "char", "char8_t", "char16_t", "short", "int8_t", "uint8_t", "int16_t", "uint16_t"}
)
INT_SPECIFIER_TOKENS = frozenset({"signed", "unsigned", "char", "short", "int"})
NARROW_ATOMIC_ALIAS_RE = re.compile(
    r"\bstd::atomic_(flag|bool|s?char|uchar|u?short|u?int(?:8|16)_t)\b"
)

HEAVY_STL_HEADERS = frozenset({"stdexcept", "iostream", "sstream", "regex"})
HOST_ONLY_MACROS = frozenset(
    {"__linux__", "__EMSCRIPTEN__", "LIBXR_SYSTEM_POSIX_HOST", "__APPLE__", "_WIN32", "WEBOTS"}
)
PP_TOKEN_RE = re.compile(
    r"\s*(\|\||&&|!|\(|\)|0[xX][0-9A-Fa-f']+[uUlL]*|0[bB][01']+[uUlL]*|\d[\d']*[uUlL]*|[A-Za-z_][A-Za-z0-9_]*|\S)"
)
INT_LITERAL_RE = re.compile(r"^(?:0[xX][0-9A-Fa-f']+|0[bB][01']+|\d[\d']*)[uUlL]*$")
INCLUDE_RE = re.compile(r'^\s*#\s*include\s*(?:"([^"]+)"|<([^>]+)>)')
SINGLE_CORE_EXISTS_DIRECTIVE_RE = re.compile(r"^\s*#\s*(ifdef|ifndef|elifdef|elifndef)\s+LIBXR_SINGLE_CORE\b")
IF_OPEN_RE = re.compile(r"^\s*#\s*(if|ifdef|ifndef)\b(.*)$")
ELIF_RE = re.compile(r"^\s*#\s*(elif|elifdef|elifndef)\b(.*)$")
ELSE_RE = re.compile(r"^\s*#\s*else\b")
ENDIF_RE = re.compile(r"^\s*#\s*endif\b")
IFNDEF_GUARD_RE = re.compile(r"^\s*#\s*ifndef\s+([A-Za-z_][A-Za-z0-9_]*)\s*$")
DEFINE_RE = re.compile(r"^\s*#\s*define\s+([A-Za-z_][A-Za-z0-9_]*)(?:\s|$)")

RAW_STRING_PREFIX_RE = re.compile(r'(?:u8|u|U|L)?R"([^()\\\s]{0,16})\(')
CHAR_LITERAL_PREFIX_RE = re.compile(r"(?:u8|u|U|L)?'")
LEX_TRIGGER_RE = re.compile(r'/[/*]|["\']|(?:u8|u|U|L)?R"|(?:u8|u|U|L)\'')

PUBLIC_INCLUDE_ROOTS = (
    "",
    "src",
    "src/core",
    "src/system",
    "src/utils",
    "src/structure",
    "src/middleware",
    "src/driver",
    "src/core/assert",
    "src/core/print",
    "src/core/rw",
    "src/structure/queue",
    "src/middleware/database",
    "src/middleware/logger",
    "src/middleware/message",
)

FLASH_MIDDLEWARE_PREFIXES = ("src/middleware/database/raw/",)
FLASH_MIDDLEWARE_FILES = frozenset(
    {
        "src/middleware/database/raw_sequential.hpp",
        "src/middleware/database/raw_sequential.cpp",
        "src/middleware/database/database.hpp",
    }
)
ALLOWED_SYSTEM_DRIVER_HEADERS = frozenset({"src/driver/timebase.hpp"})

FORBIDDEN_KCAMEL_RE = re.compile(r"\bk[A-Z][A-Za-z0-9_]*\b")
FORBIDDEN_HUNGARIAN_RE = re.compile(r"\b[gsm]_[A-Za-z][A-Za-z0-9_]*\b")
EXEMPT_KCAMEL_UNITS = frozenset(
    {"kHz", "kB", "kV", "kW", "kWh", "kPa", "kOhm", "kBit", "kBps", "kSps", "kM", "kN"}
)
EXEMPT_VENDOR_HUNGARIAN = frozenset(
    {
        "g_error_free",
        "g_clear_error",
        "g_object_unref",
        "g_strfreev",
        "g_free",
        "g_strdup",
        "g_ptr_array_unref",
        "g_ptr_array_index",
        "g_bytes_get_data",
        "g_bytes_unref",
        "g_variant_unref",
        "g_variant_get",
        "g_variant_new",
        "g_main_loop_run",
        "g_main_loop_quit",
        "g_main_loop_new",
        "g_main_loop_unref",
        "g_main_context_unref",
        "g_signal_connect",
        "g_source_remove",
        "g_idle_add",
        "g_timeout_add",
        "g_async_initable_new_async",
        "g_file_get_contents",
        "g_list_free",
        "g_slist_free",
    }
)


@dataclass(frozen=True)
class Finding:
    """单条静态架构边界检查命中项。
    A single static architecture boundary finding.
    """

    rule: str
    path: str
    target: str
    line: int
    detail: str


def _mask_preserving_newlines(segment: str) -> str:
    """用空格屏蔽文本段中的非换行字符，保持精确行号不变。
    Replace non-newline characters in segment with spaces to preserve exact line numbers.
    """
    if "\n" not in segment:
        return " " * len(segment)
    return "\n".join(" " * len(line) for line in segment.split("\n"))


def strip_c_comments(text: str) -> tuple[str, str]:
    """单遍扫描移除 C/C++ 注释并保留精确行号，同时返回（保留字面量文本, 屏蔽字面量文本）。
    Single-pass strip of C/C++ comments preserving line numbers, returning (stripped, code_only).
    """
    stripped_out: list[str] = []
    code_out: list[str] = []
    i = 0
    n = len(text)
    while i < n:
        m_trig = LEX_TRIGGER_RE.search(text, i)
        if m_trig is None:
            tail = text[i:]
            stripped_out.append(tail)
            code_out.append(tail)
            break
        hit = m_trig.start()
        if hit > i:
            plain = text[i:hit]
            stripped_out.append(plain)
            code_out.append(plain)
            i = hit
        ch = text[i]
        # Raw string literal: R"delim(...)delim" (always masked so multiline raw literals cannot spoof directives)
        if ch in ("R", "u", "U", "L"):
            m = RAW_STRING_PREFIX_RE.match(text, i)
            if m and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
                end_marker = f'){m.group(1)}"'
                start = i
                end_idx = text.find(end_marker, m.end())
                if end_idx == -1:
                    masked = _mask_preserving_newlines(text[start:])
                    stripped_out.append(masked)
                    code_out.append(masked)
                    break
                masked = _mask_preserving_newlines(text[start : end_idx + len(end_marker)])
                stripped_out.append(masked)
                code_out.append(masked)
                i = end_idx + len(end_marker)
                continue
        if ch in ("u", "U", "L", "'") and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
            m_char = CHAR_LITERAL_PREFIX_RE.match(text, i)
            if m_char:
                start = i
                i = m_char.end()
                while i < n:
                    if text[i] == "\\" and i + 1 < n:
                        i += 2
                        continue
                    if text[i] == "'" or text[i] == "\n":
                        if text[i] == "'":
                            i += 1
                        break
                    i += 1
                seg = text[start:i]
                stripped_out.append(seg)
                code_out.append(_mask_preserving_newlines(seg))
                continue
        if ch == '"':
            start = i
            i += 1
            while i < n:
                if text[i] == "\\" and i + 1 < n:
                    i += 2
                    continue
                if text[i] == '"':
                    i += 1
                    break
                if text[i] == "\n":
                    break
                i += 1
            seg = text[start:i]
            stripped_out.append(seg)
            code_out.append(_mask_preserving_newlines(seg))
            continue
        if ch == "/" and i + 1 < n:
            nxt = text[i + 1]
            if nxt == "/":
                i += 2
                while i < n:
                    if text[i] == "\\" and i + 1 < n and text[i + 1] == "\n":
                        stripped_out.append("\n")
                        code_out.append("\n")
                        i += 2
                        continue
                    if (
                        text[i] == "\\"
                        and i + 2 < n
                        and text[i + 1] == "\r"
                        and text[i + 2] == "\n"
                    ):
                        stripped_out.append("\n")
                        code_out.append("\n")
                        i += 3
                        continue
                    if text[i] == "\n":
                        break
                    i += 1
                continue
            if nxt == "*":
                end_idx = text.find("*/", i + 2)
                if end_idx == -1:
                    masked = _mask_preserving_newlines(text[i + 2 :])
                    stripped_out.append(masked)
                    code_out.append(masked)
                    break
                masked = _mask_preserving_newlines(text[i + 2 : end_idx])
                stripped_out.append(masked)
                code_out.append(masked)
                i = end_idx + 2
                continue
        stripped_out.append(ch)
        code_out.append(ch)
        i += 1
    return "".join(stripped_out), "".join(code_out)


def join_logical_lines(stripped_text: str) -> list[tuple[int, str]]:
    """把带反斜杠续行的预处理器/源码逻辑行合并，并保留起始 1-based 行号。
    Join backslash-continued logical lines while keeping the starting 1-based line number.
    """
    raw_lines = stripped_text.splitlines()
    logical: list[tuple[int, str]] = []
    i = 0
    n = len(raw_lines)
    while i < n:
        start_line = i + 1
        parts = [raw_lines[i]]
        while parts[-1].endswith("\\") and i + 1 < n:
            parts[-1] = parts[-1][:-1]
            i += 1
            parts.append(raw_lines[i])
        logical.append((start_line, "".join(parts)))
        i += 1
    return logical


def discover_production_files(repo_root: Path) -> list[str]:
    """发现 src/、driver/、system/ 下的全部 C/C++ 头文件与源文件，返回排序后的 POSIX 路径。
    Discover all C/C++ header and source files under src/, driver/, and system/ as sorted POSIX paths.
    """
    files: list[str] = []
    for root_name in PRODUCTION_ROOTS:
        root_dir = repo_root / root_name
        if not root_dir.is_dir():
            continue
        for dirpath, dirnames, filenames in os.walk(root_dir):
            dirnames.sort()
            for fn in sorted(filenames):
                if fn.endswith(SOURCE_EXTS):
                    rel = (Path(dirpath) / fn).relative_to(repo_root).as_posix()
                    files.append(rel)
    files.sort()
    return files


def build_header_index(prod_files: list[str]) -> tuple[set[str], dict[str, list[str]]]:
    """构建生产头文件全集及按文件名索引，用于歧义感知的路径解析。
    Build the set of production headers and basename index for ambiguity-aware include resolution.
    """
    headers = {p for p in prod_files if p.endswith(HEADER_EXTS)}
    by_basename: dict[str, list[str]] = defaultdict(list)
    for hdr in sorted(headers):
        by_basename[Path(hdr).name].append(hdr)
    return headers, by_basename


def resolve_include(
    importer: str,
    include_str: str,
    headers: set[str],
    by_basename: dict[str, list[str]],
    *,
    is_angle: bool = False,
) -> str | None:
    """解析 #include 对应的仓库内头文件；双引号优先相对路径与唯一后缀/文件名，尖括号仅按公开 include 搜索根目录解析。
    Resolve an #include to a unique repository header path, using public include roots for angle includes.
    """
    norm_inc = include_str.replace("\\", "/").strip()
    if not norm_inc:
        return None
    if is_angle:
        candidates: list[str] = []
        for root in PUBLIC_INCLUDE_ROOTS:
            raw_path = f"{root}/{norm_inc}" if root else norm_inc
            resolved = Path(os.path.normpath(raw_path)).as_posix()
            if resolved in headers and resolved not in candidates:
                candidates.append(resolved)
        return candidates[0] if len(candidates) == 1 else None
    rel_candidate = Path(importer).parent / norm_inc
    resolved_rel = Path(os.path.normpath(rel_candidate.as_posix())).as_posix()
    if resolved_rel in headers:
        return resolved_rel
    base_matches = by_basename.get(Path(norm_inc).name, [])
    if "/" in norm_inc:
        suffix = f"/{norm_inc}"
        suffix_matches = [h for h in base_matches if h == norm_inc or h.endswith(suffix)]
        if len(suffix_matches) == 1:
            return suffix_matches[0]
        return None
    if len(base_matches) == 1:
        return base_matches[0]
    return None


def detect_include_guard(logical_lines: list[tuple[int, str]], rel_path: str) -> tuple[int, int] | None:
    """识别经典顶层头文件的 #ifndef/#define/.../#endif 包含守卫所在逻辑行下标区间。
    Detect the classic top-level #ifndef/#define/.../#endif include guard index span in a header.
    """
    if not rel_path.endswith(HEADER_EXTS):
        return None
    non_empty = [idx for idx, (_, line) in enumerate(logical_lines) if line.strip()]
    if len(non_empty) < 3:
        return None
    first_idx = non_empty[0]
    second_idx = non_empty[1]
    last_idx = non_empty[-1]
    m_ifndef = IFNDEF_GUARD_RE.match(logical_lines[first_idx][1])
    if not m_ifndef:
        return None
    macro = m_ifndef.group(1)
    m_def = DEFINE_RE.match(logical_lines[second_idx][1])
    if not m_def or m_def.group(1) != macro:
        return None
    if not ENDIF_RE.match(logical_lines[last_idx][1]):
        return None
    depth = 0
    for idx in range(first_idx, len(logical_lines)):
        line = logical_lines[idx][1]
        if IF_OPEN_RE.match(line):
            depth += 1
        elif depth == 1 and (ELIF_RE.match(line) or ELSE_RE.match(line)):
            return None
        elif ENDIF_RE.match(line):
            depth -= 1
            if depth == 0:
                if idx == last_idx:
                    return (first_idx, last_idx)
                return None
    return None


def _parse_cpp_int(tok: str) -> int | None:
    """按 C/C++ 整数前缀（十六进制/二进制/八进制/十进制与单引号分隔符）安全解析整数字面量。
    Safely parse a C/C++ integer literal (hex/bin/oct/dec with optional ' separators and u/l suffixes).
    """
    if not INT_LITERAL_RE.fullmatch(tok):
        return None
    core = tok.rstrip("uUlL").replace("'", "")
    if not core:
        return None
    try:
        if core.startswith(("0x", "0X")):
            return int(core[2:], 16)
        if core.startswith(("0b", "0B")):
            return int(core[2:], 2)
        if len(core) > 1 and core.startswith("0"):
            return int(core, 8)
        return int(core, 10)
    except ValueError:
        return None


def _eval_mcu_if_expr(expr: str) -> tuple[bool, bool]:
    """保守求值 #if / #elif 表达式在 MCU 构造下的真假可达性：(may_be_true, may_be_false)。
    Conservatively evaluate whether an #if/#elif expression can evaluate to true or false under
    any MCU build configuration, returning (may_be_true_on_mcu, may_be_false_on_mcu).
    """
    tokens = PP_TOKEN_RE.findall(expr)
    pos = 0

    def _skip_opaque_tail() -> None:
        nonlocal pos
        depth = 0
        while pos < len(tokens):
            t = tokens[pos]
            if t == "(":
                depth += 1
            elif t == ")":
                if depth == 0:
                    break
                depth -= 1
            elif depth == 0 and t in ("||", "&&"):
                break
            pos += 1

    def parse_or() -> tuple[bool, bool]:
        nonlocal pos
        t, f = parse_and()
        while pos < len(tokens) and tokens[pos] == "||":
            pos += 1
            rt, rf = parse_and()
            t, f = (t or rt), (f and rf)
        return t, f

    def parse_and() -> tuple[bool, bool]:
        nonlocal pos
        t, f = parse_unary()
        while pos < len(tokens) and tokens[pos] == "&&":
            pos += 1
            rt, rf = parse_unary()
            t, f = (t and rt), (f or rf)
        return t, f

    def parse_unary() -> tuple[bool, bool]:
        nonlocal pos
        if pos < len(tokens) and tokens[pos] == "!":
            pos += 1
            t, f = parse_unary()
            return f, t
        return parse_atom()

    def parse_atom() -> tuple[bool, bool]:
        nonlocal pos
        if pos >= len(tokens):
            return True, True
        tok = tokens[pos]
        if tok == "(":
            pos += 1
            val = parse_or()
            depth = 1
            while pos < len(tokens) and depth > 0:
                if tokens[pos] == "(":
                    depth += 1
                elif tokens[pos] == ")":
                    depth -= 1
                    if depth == 0:
                        pos += 1
                        break
                else:
                    val = (True, True)
                pos += 1
            if pos < len(tokens) and tokens[pos] not in ("||", "&&", ")"):
                _skip_opaque_tail()
                return True, True
            return val
        if tok == "defined":
            pos += 1
            if pos < len(tokens) and tokens[pos] == "(":
                pos += 1
                ident = tokens[pos] if pos < len(tokens) else ""
                if pos < len(tokens):
                    pos += 1
                if pos < len(tokens) and tokens[pos] == ")":
                    pos += 1
                else:
                    return True, True
            elif pos < len(tokens):
                ident = tokens[pos]
                pos += 1
            else:
                return True, True
            if pos < len(tokens) and tokens[pos] not in ("||", "&&", ")"):
                _skip_opaque_tail()
                return True, True
            if ident in HOST_ONLY_MACROS:
                return False, True
            return True, True
        pos += 1
        # Consume trailing relational/arithmetic operators as opaque (may be true or false on MCU)
        if pos < len(tokens) and tokens[pos] not in ("||", "&&", ")"):
            _skip_opaque_tail()
            return True, True
        parsed_int = _parse_cpp_int(tok)
        if parsed_int is not None:
            return (True, False) if parsed_int != 0 else (False, True)
        if tok in HOST_ONLY_MACROS:
            return False, True
        return True, True

    res = parse_or()
    if pos != len(tokens):
        return True, True
    return res


def eval_mcu_reachability(kw: str, expr: str) -> tuple[bool, bool]:
    """返回预处理器条件在 MCU 配置下是否可能为真与可能为假：(may_true, may_false)。
    Return (may_be_true_on_mcu, may_be_false_on_mcu) for an #if/#ifdef/#ifndef/#elif condition.
    """
    ident = expr.strip()
    if kw == "ifdef":
        return (False, True) if ident in HOST_ONLY_MACROS else (True, True)
    if kw == "ifndef":
        return (True, False) if ident in HOST_ONLY_MACROS else (True, True)
    return _eval_mcu_if_expr(expr)


def is_host_platform_file(rel_path: str) -> bool:
    """判断路径是否属于纯宿主平台（driver/linux|webots|webasm 或 system/linux|webots|webasm）。
    Return True if rel_path belongs to a hosted platform (linux, webots, or webasm).
    """
    parts = rel_path.split("/")
    return len(parts) >= 2 and parts[0] in ("driver", "system") and parts[1] in HOST_PLATFORMS


def _normalize_narrow_atomic_inner(raw_inner: str) -> str | None:
    """若模板实参属于小于 32 位的窄标量类型，返回规范化类型字符串；否则返回 None。
    Return a normalized inner type string if raw_inner is a sub-32-bit scalar type, else None.
    """
    tokens = [tok[5:] if tok.startswith("std::") else tok for tok in raw_inner.split()]
    if not tokens:
        return None
    base = [tok for tok in tokens if tok not in ("const", "volatile")]
    if not base:
        return None
    if len(base) == 1:
        return " ".join(tokens) if base[0] in NARROW_SCALAR_SINGLE else None
    if len(base) != len(set(base)) or any(tok not in INT_SPECIFIER_TOKENS for tok in base):
        return None
    base_set = set(base)
    if "signed" in base_set and "unsigned" in base_set:
        return None
    if "char" in base_set and base_set <= {"signed", "unsigned", "char"}:
        return " ".join(tokens)
    if "short" in base_set and base_set <= {"signed", "unsigned", "short", "int"}:
        return " ".join(tokens)
    return None


def _line_snippet(text: str, pos: int) -> str:
    """提取包含偏移 pos 的单行首尾去空白片段，用于构建告警 detail。
    Extract the stripped line containing byte/char offset pos for compact Finding detail strings.
    """
    line_start = text.rfind("\n", 0, pos) + 1
    line_end = text.find("\n", pos)
    if line_end == -1:
        line_end = len(text)
    return text[line_start:line_end].strip()


def _is_invalid_single_core_directive(rel_path: str, line: str) -> bool:
    """判断预处理器行是否违反 Rule 7（禁止 LIBXR_SINGLE_CORE 存在性分支）。
    Return True if a preprocessor directive uses LIBXR_SINGLE_CORE existence instead of value checks.
    """
    m_exist = SINGLE_CORE_EXISTS_DIRECTIVE_RE.match(line)
    if m_exist:
        kw = m_exist.group(1)
        if kw == "ifndef" and rel_path == "src/core/libxr_def.hpp":
            return False
        return True
    m_if = IF_OPEN_RE.match(line)
    if m_if and m_if.group(1) == "if":
        expr = m_if.group(2)
    else:
        m_elif = ELIF_RE.match(line)
        if not m_elif or m_elif.group(1) != "elif":
            return False
        expr = m_elif.group(2)
    tokens = PP_TOKEN_RE.findall(expr)
    has_defined_sc = False
    has_value_sc = False
    i = 0
    n = len(tokens)
    while i < n:
        tok = tokens[i]
        if tok == "defined":
            if i + 3 < n and tokens[i + 1] == "(" and tokens[i + 3] == ")":
                if tokens[i + 2] == "LIBXR_SINGLE_CORE":
                    has_defined_sc = True
                i += 4
                continue
            if i + 1 < n and tokens[i + 1] != "(":
                if tokens[i + 1] == "LIBXR_SINGLE_CORE":
                    has_defined_sc = True
                i += 2
                continue
        elif tok == "LIBXR_SINGLE_CORE":
            has_value_sc = True
        i += 1
    return has_defined_sc and not has_value_sc


def is_pure_software_layer(rel_path: str) -> bool:
    """判断文件是否属于禁止直接包含外设驱动头文件（timebase.hpp 等豁免除外）的纯软件层。
    Return True when rel_path belongs to a pure software layer forbidden from depending on peripheral drivers.
    """
    if rel_path.startswith(("src/core/", "src/structure/", "src/system/", "system/")):
        return True
    if rel_path.startswith("src/middleware/"):
        if rel_path in FLASH_MIDDLEWARE_FILES or rel_path.startswith(FLASH_MIDDLEWARE_PREFIXES):
            return False
        return True
    return False


def tarjan_scc(nodes: set[str], edges: dict[str, set[str]]) -> list[list[str]]:
    """使用 Tarjan 算法计算有向图中强连通分量（SCC）。
    Compute strongly connected components (SCCs) of a directed graph using Tarjan's algorithm.
    """
    index_counter = 0
    indices: dict[str, int] = {}
    lowlink: dict[str, int] = {}
    stack: list[str] = []
    on_stack: set[str] = set()
    sccs: list[list[str]] = []

    def strongconnect(node: str) -> None:
        nonlocal index_counter
        indices[node] = index_counter
        lowlink[node] = index_counter
        index_counter += 1
        stack.append(node)
        on_stack.add(node)

        for nbr in sorted(edges.get(node, ())):
            if nbr not in nodes:
                continue
            if nbr not in indices:
                strongconnect(nbr)
                if lowlink[nbr] < lowlink[node]:
                    lowlink[node] = lowlink[nbr]
            elif nbr in on_stack and indices[nbr] < lowlink[node]:
                lowlink[node] = indices[nbr]

        if lowlink[node] == indices[node]:
            scc: list[str] = []
            while True:
                w = stack.pop()
                on_stack.remove(w)
                scc.append(w)
                if w == node:
                    break
            sccs.append(scc)

    sys.setrecursionlimit(max(sys.getrecursionlimit(), len(nodes) + 500))
    for n in sorted(nodes):
        if n not in indices:
            strongconnect(n)
    return sccs


def _is_linux_platform_file(rel_path: str) -> bool:
    """判断路径是否属于 Linux 宿主平台（允许引用 GLib C API）。
    Return True if rel_path belongs to the Linux platform (GLib C API scope).
    """
    parts = rel_path.split("/")
    return len(parts) >= 2 and parts[0] in ("driver", "system") and parts[1] == "linux"


def _scan_forbidden_naming(
    rel_path: str, raw_code_only: str, findings: list[Finding]
) -> None:
    """在合并反斜杠续行后的逻辑行上扫描禁用命名。
    Scan forbidden naming patterns on backslash-continuation-joined logical lines.
    """
    allow_glib = _is_linux_platform_file(rel_path)
    for lineno, line in join_logical_lines(raw_code_only):
        for m_kcamel in FORBIDDEN_KCAMEL_RE.finditer(line):
            ident = m_kcamel.group(0)
            if ident in EXEMPT_KCAMEL_UNITS:
                continue
            findings.append(
                Finding(
                    rule="no-forbidden-naming",
                    path=rel_path,
                    target=ident,
                    line=lineno,
                    detail=line.strip(),
                )
            )
        for m_hung in FORBIDDEN_HUNGARIAN_RE.finditer(line):
            ident = m_hung.group(0)
            if allow_glib and ident in EXEMPT_VENDOR_HUNGARIAN:
                continue
            findings.append(
                Finding(
                    rule="no-forbidden-naming",
                    path=rel_path,
                    target=ident,
                    line=lineno,
                    detail=line.strip(),
                )
            )


def analyze_repository(repo_root: Path) -> list[Finding]:
    """对仓库执行全套 8 条 Tier-1 静态架构边界检查并返回全部命中项。
    Run all 8 Tier-1 static architecture boundary checks on repo_root and return all findings.
    """
    prod_files = discover_production_files(repo_root)
    headers, by_basename = build_header_index(prod_files)
    findings: list[Finding] = []
    src_graph: dict[str, set[str]] = defaultdict(set)
    src_edge_lines: dict[tuple[str, str], int] = {}
    src_nodes = {p for p in prod_files if p.startswith("src/")}

    for rel_path in prod_files:
        full_path = repo_root / rel_path
        text = full_path.read_text(encoding="utf-8", errors="replace")
        stripped, raw_code_only = strip_c_comments(text)
        code_only = re.sub(r"\\\r?\n", " \n", raw_code_only)
        logical_lines = join_logical_lines(stripped)
        guard_span = detect_include_guard(logical_lines, rel_path)

        is_shim = rel_path.startswith("driver/") and rel_path.endswith("_atomic_shim.c")
        is_mcu_file = not is_host_platform_file(rel_path)
        is_pure_sw = is_pure_software_layer(rel_path)
        is_structure = rel_path.startswith("src/structure/")
        is_tick_cpp = rel_path.startswith("system/") and rel_path.endswith("/tick.cpp")

        # Rules 3 & 4 run over multiline code_only with comments and literals masked
        if is_shim:
            for m_shim in DEPRECATED_BYTE_SHIM_RE.finditer(code_only):
                lineno = 1 + code_only.count("\n", 0, m_shim.start())
                findings.append(
                    Finding(
                        rule="no-byte-atomic-shim",
                        path=rel_path,
                        target=m_shim.group(0),
                        line=lineno,
                        detail=_line_snippet(code_only, m_shim.start()),
                    )
                )
        if is_mcu_file:
            for m_atomic in ATOMIC_TMPL_CANDIDATE_RE.finditer(code_only):
                inner = _normalize_narrow_atomic_inner(m_atomic.group(2))
                if inner is not None:
                    lineno = 1 + code_only.count("\n", 0, m_atomic.start())
                    findings.append(
                        Finding(
                            rule="no-narrow-atomic",
                            path=rel_path,
                            target=f"std::{m_atomic.group(1)}<{inner}>",
                            line=lineno,
                            detail=_line_snippet(code_only, m_atomic.start()),
                        )
                    )
            for m_alias in NARROW_ATOMIC_ALIAS_RE.finditer(code_only):
                lineno = 1 + code_only.count("\n", 0, m_alias.start())
                findings.append(
                    Finding(
                        rule="no-narrow-atomic",
                        path=rel_path,
                        target=f"std::atomic_{m_alias.group(1)}",
                        line=lineno,
                        detail=_line_snippet(code_only, m_alias.start()),
                    )
                )

        # Rule 8: ban kCamelCase and g_/s_/m_ Hungarian prefixes in LibXR code
        _scan_forbidden_naming(rel_path, raw_code_only, findings)

        # Preprocessor state stack: list of (is_guard, may_true_on_mcu, remaining_may_true_on_mcu)
        cond_stack: list[tuple[bool, bool, bool]] = []

        for idx, (lineno, line) in enumerate(logical_lines):
            if not line.lstrip().startswith("#"):
                continue

            # Rule 7: LIBXR_SINGLE_CORE existence checks (#ifdef/#elifdef/#elifndef/defined without value)
            if _is_invalid_single_core_directive(rel_path, line):
                findings.append(
                    Finding(
                        rule="no-ifdef-single-core",
                        path=rel_path,
                        target="LIBXR_SINGLE_CORE",
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            m_open = IF_OPEN_RE.match(line)
            if m_open:
                kw, expr = m_open.group(1), m_open.group(2)
                is_guard = guard_span is not None and idx == guard_span[0]
                may_t, rem_t = eval_mcu_reachability(kw, expr)
                cond_stack.append((is_guard, may_t, rem_t))
                continue
            m_elif = ELIF_RE.match(line)
            if m_elif:
                if cond_stack:
                    is_guard, _, rem_t = cond_stack[-1]
                    elif_kw, elif_expr = m_elif.group(1), m_elif.group(2)
                    eval_kw = {"elifdef": "ifdef", "elifndef": "ifndef"}.get(elif_kw, "elif")
                    t2, f2 = eval_mcu_reachability(eval_kw, elif_expr)
                    cond_stack[-1] = (is_guard, rem_t and t2, rem_t and f2)
                continue
            if ELSE_RE.match(line):
                if cond_stack:
                    is_guard, _, rem_t = cond_stack[-1]
                    cond_stack[-1] = (is_guard, rem_t, False)
                continue
            if ENDIF_RE.match(line):
                if cond_stack:
                    cond_stack.pop()
                continue

            m_inc = INCLUDE_RE.match(line)
            if not m_inc:
                continue
            in_conditional = any(not is_guard for is_guard, _, _ in cond_stack)
            in_host_only_branch = any(not may_t for _, may_t, _ in cond_stack)
            quoted_inc, system_inc = m_inc.group(1), m_inc.group(2)
            inc_name = (quoted_inc if quoted_inc is not None else system_inc).replace("\\", "/")
            resolved = resolve_include(
                rel_path,
                inc_name,
                headers,
                by_basename,
                is_angle=(quoted_inc is None),
            )

            # Rule 1: direct #include "libxr.hpp" / <libxr.hpp> in production code
            if inc_name == "libxr.hpp" or resolved == "src/libxr.hpp":
                findings.append(
                    Finding(
                        rule="no-umbrella-include",
                        path=rel_path,
                        target="libxr.hpp",
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            # Rule 2: vendor chip SDK header bleed in system/*
            if rel_path.startswith("system/") and VENDOR_SDK_HEADER_RE.match(inc_name):
                findings.append(
                    Finding(
                        rule="no-vendor-sdk-in-system",
                        path=rel_path,
                        target=inc_name,
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            # Rule 5: heavy / exception STL headers in MCU paths or shared MCU branches
            if system_inc in HEAVY_STL_HEADERS and is_mcu_file and not in_host_only_branch:
                findings.append(
                    Finding(
                        rule="no-heavy-stl-in-mcu",
                        path=rel_path,
                        target=f"<{system_inc}>",
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            # Rule 6: unconditional resolved #include DAG checks (quoted + public-root angle includes)
            if in_conditional:
                continue

            # Rule 6b: L0 src/structure/ must not include mutex.hpp
            if is_structure and (
                resolved == "src/system/mutex.hpp"
                or Path(inc_name).name == "mutex.hpp"
            ):
                findings.append(
                    Finding(
                        rule="structure-no-mutex",
                        path=rel_path,
                        target="src/system/mutex.hpp",
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            if resolved is None:
                continue

            # Rule 6a: pure software layers must not depend on peripheral src/driver/*
            if is_pure_sw and resolved.startswith("src/driver/"):
                allowed = resolved in ALLOWED_SYSTEM_DRIVER_HEADERS or (
                    is_tick_cpp and resolved == "src/driver/driver_async_condition.hpp"
                )
                if not allowed:
                    findings.append(
                        Finding(
                            rule="layer-no-driver",
                            path=rel_path,
                            target=resolved,
                            line=lineno,
                            detail=line.strip(),
                        )
                    )

            # Rule 6c: src/ unconditional include graph edge (including direct self-loops)
            if rel_path in src_nodes and resolved in src_nodes:
                src_graph[rel_path].add(resolved)
                src_edge_lines.setdefault((rel_path, resolved), lineno)

    # Tarjan SCC for Rule 6c (ratcheted per directed edge inside each cycle/SCC)
    for scc in tarjan_scc(src_nodes, src_graph):
        if len(scc) == 1 and scc[0] not in src_graph.get(scc[0], ()):
            continue
        scc_set = set(scc)
        for src in sorted(scc):
            for dst in sorted(src_graph.get(src, ())):
                if dst in scc_set:
                    findings.append(
                        Finding(
                            rule="no-src-include-cycle",
                            path=src,
                            target=dst,
                            line=src_edge_lines[(src, dst)],
                            detail=f"SCC({len(scc)} files): {src} -> {dst}",
                        )
                    )

    # Rule 8 also covers C/C++ files under test/ (without touching include-DAG rules)
    test_root = repo_root / "test"
    if test_root.is_dir():
        for dirpath, dirnames, filenames in os.walk(test_root):
            dirnames[:] = sorted(d for d in dirnames if not d.startswith(".") and d != "build")
            for fname in sorted(filenames):
                if not fname.endswith(SOURCE_EXTS):
                    continue
                full_path = Path(dirpath) / fname
                rel_path = full_path.relative_to(repo_root).as_posix()
                text = full_path.read_text(encoding="utf-8", errors="replace")
                _, raw_code_only = strip_c_comments(text)
                _scan_forbidden_naming(rel_path, raw_code_only, findings)

    findings.sort(key=lambda f: (f.rule, f.path, f.target, f.line))
    return findings


def count_findings(findings: list[Finding]) -> dict[tuple[str, str, str], int]:
    """按 (rule, path, target) 聚合命中次数，生成统一棘轮键值表。
    Aggregate findings by (rule, path, target) for unified baseline ratcheting.
    """
    counts: Counter[tuple[str, str, str]] = Counter()
    for f in findings:
        counts[(f.rule, f.path, f.target)] += 1
    return dict(sorted(counts.items()))


def load_baseline(baseline_path: Path) -> dict[tuple[str, str, str], int]:
    """读取棘轮基线 JSON；若文件不存在且未指定则视为全 0 基线。
    Load the architecture baseline JSON file into a (rule, path, target) -> count mapping.
    """
    if not baseline_path.is_file():
        return {}
    payload = json.loads(baseline_path.read_text(encoding="utf-8"))
    entries = payload.get("entries", [])
    baseline: dict[tuple[str, str, str], int] = {}
    for entry in entries:
        key = (str(entry["rule"]), str(entry["path"]), str(entry["target"]))
        baseline[key] = int(entry["count"])
    return baseline


def write_baseline(baseline_path: Path, counts: dict[tuple[str, str, str], int]) -> None:
    """将当前 (rule, path, target) 计数有序写入棘轮基线 JSON。
    Write sorted (rule, path, target) counts into baseline_path.
    """
    payload = {
        "schema_version": 1,
        "entries": [
            {"rule": rule, "path": path, "target": target, "count": count}
            for (rule, path, target), count in sorted(counts.items())
        ],
    }
    baseline_path.parent.mkdir(parents=True, exist_ok=True)
    baseline_path.write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8", newline="\n"
    )


def evaluate_ratchet(
    findings: list[Finding], baseline: dict[tuple[str, str, str], int]
) -> tuple[list[tuple[tuple[str, str, str], int, int]], list[tuple[tuple[str, str, str], int, int]]]:
    """对比当前命中计数与基线，返回超标项（regressions）与可收紧项（shrinks）。
    Compare actual finding counts with baseline, returning (regressions, shrinks).
    """
    actual = count_findings(findings)
    all_keys = sorted(set(actual) | set(baseline))
    regressions: list[tuple[tuple[str, str, str], int, int]] = []
    shrinks: list[tuple[tuple[str, str, str], int, int]] = []
    for key in all_keys:
        act = actual.get(key, 0)
        base = baseline.get(key, 0)
        if act > base:
            regressions.append((key, act, base))
        elif act < base:
            shrinks.append((key, act, base))
    return regressions, shrinks


def main(argv: list[str] | None = None) -> int:
    """命令行入口：检查 7 条架构边界规则或更新基线。
    CLI entry point: verify all 7 Tier-1 architecture boundary rules or update the baseline.
    """
    parser = argparse.ArgumentParser(description="LibXR Tier-1 static architecture boundary checker")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Repository root directory (defaults to parent of tools/)",
    )
    parser.add_argument(
        "--baseline",
        type=Path,
        default=None,
        help="Path to baseline JSON (defaults to <repo-root>/tools/architecture_baseline.json)",
    )
    parser.add_argument(
        "--update-baseline",
        action="store_true",
        help="Write the current finding counts to the baseline file",
    )
    args = parser.parse_args(argv)

    repo_root = args.repo_root.resolve()
    baseline_path = (
        args.baseline.resolve()
        if args.baseline is not None
        else repo_root / "tools" / "architecture_baseline.json"
    )

    findings = analyze_repository(repo_root)
    counts = count_findings(findings)

    if args.update_baseline:
        write_baseline(baseline_path, counts)
        display_path = (
            baseline_path.relative_to(repo_root).as_posix()
            if baseline_path.is_relative_to(repo_root)
            else baseline_path.as_posix()
        )
        print(
            f"Updated {display_path}: "
            f"{len(counts)} entries, {sum(counts.values())} total findings."
        )
        return 0

    if args.baseline is not None and not baseline_path.is_file():
        print(f"Baseline file not found: {baseline_path.as_posix()}", file=sys.stderr)
        return 2

    baseline = load_baseline(baseline_path)
    regressions, shrinks = evaluate_ratchet(findings, baseline)

    by_key_lines: dict[tuple[str, str, str], list[Finding]] = defaultdict(list)
    for f in findings:
        by_key_lines[(f.rule, f.path, f.target)].append(f)

    if regressions:
        print("Architecture boundary check FAILED (regressions above baseline):", file=sys.stderr)
        for key, act, base in regressions:
            rule, path, target = key
            print(f"  [{rule}] {path} -> {target}: actual={act} > baseline={base}", file=sys.stderr)
            for f in by_key_lines.get(key, []):
                print(f"    {f.path}:{f.line}: {f.detail}", file=sys.stderr)
        return 1

    print(
        f"Architecture boundary check PASSED: {len(findings)} ratcheted legacy finding(s), "
        f"0 new violation(s)."
    )
    if shrinks:
        print(
            f"Note: {len(shrinks)} baseline entry(s) decreased; you can lower "
            f"{baseline_path.name}:"
        )
        for (rule, path, target), act, base in shrinks:
            print(f"  [{rule}] {path} -> {target}: {base} -> {act}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
