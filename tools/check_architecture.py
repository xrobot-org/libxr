#!/usr/bin/env python3
"""LibXR 零编译 Tier-1 静态架构边界检查器。
Zero-build Tier-1 static architecture boundary checker for LibXR.

实现架构规范（Route B）中的 7 条确定性静态阻断检查，并采用按 (rule, path, target)
计数的统一棘轮基线（tools/architecture_baseline.json）：
1. no-umbrella-include: 生产代码（src/、driver/、system/）禁止直接 #include "libxr.hpp"；
2. no-vendor-sdk-in-system: system/* 禁止直接包含已登记的厂商芯片 SDK 头文件；
3. no-byte-atomic-shim: *_atomic_shim.c 禁止恢复 1/2 字节或 __atomic_test_and_set 兼容垫片；
4. no-narrow-atomic: 禁止新增小于 32 位的窄原子类型（std::atomic<bool>/8/16-bit）；
5. no-heavy-stl-in-mcu: MCU 生产文件及非纯宿主分支禁止包含 <stdexcept>/<iostream>/<sstream>/<regex>；
6. include-dag: 强制无条件头文件有向无环图（layer-no-driver、structure-no-mutex、no-src-include-cycle）；
7. no-ifdef-single-core: 禁止独立的 #ifdef LIBXR_SINGLE_CORE / #if defined(LIBXR_SINGLE_CORE) 存在性分支。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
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
    r"hpm_[a-z0-9_]*\.h|"
    r"ti/driverlib/.*|"
    r"ti/devices/.*|"
    r"ti_msp_dl_config\.h|"
    r"esp_[a-z0-9_./]*\.h|"
    r"driver/[a-z0-9_./]*\.h|"
    r"hal/[a-z0-9_./]*\.h|"
    r"soc/[a-z0-9_./]*\.h|"
    r"rom/[a-z0-9_./]*\.h|"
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

NARROW_ATOMIC_TMPL_RE = re.compile(
    r"\bstd::atomic\s*<\s*"
    r"(?:std::)?(bool|u?int(?:8|16)_t|(?:(?:unsigned|signed)\s+)?(?:char|short(?:\s+int)?)|char8_t|char16_t)"
    r"\s*>"
)
NARROW_ATOMIC_ALIAS_RE = re.compile(
    r"\bstd::atomic_(bool|s?char|uchar|u?short|u?int(?:8|16)_t)\b"
)

HEAVY_STL_HEADERS = frozenset({"stdexcept", "iostream", "sstream", "regex"})
HOST_ONLY_COND_RE = re.compile(
    r"\b(?:__linux__|__EMSCRIPTEN__|LIBXR_SYSTEM_POSIX_HOST|__APPLE__|_WIN32|WEBOTS)\b"
)
NEGATED_HOST_COND_RE = re.compile(
    r"!\s*(?:defined\s*\(\s*|defined\s+)?"
    r"(?:__linux__|__EMSCRIPTEN__|LIBXR_SYSTEM_POSIX_HOST|__APPLE__|_WIN32|WEBOTS)\b"
)
INCLUDE_RE = re.compile(r'^\s*#\s*include\s*(?:"([^"]+)"|<([^>]+)>)')
IFDEF_SINGLE_CORE_RE = re.compile(
    r"^\s*#\s*(?:ifdef\s+LIBXR_SINGLE_CORE\b|"
    r"if\s+!?\s*defined\s*(?:\(\s*LIBXR_SINGLE_CORE\s*\)|\s+LIBXR_SINGLE_CORE\b)\s*$)"
)
IF_OPEN_RE = re.compile(r"^\s*#\s*(if|ifdef|ifndef)\b(.*)$")
ELIF_RE = re.compile(r"^\s*#\s*elif\b(.*)$")
ELSE_RE = re.compile(r"^\s*#\s*else\b")
ENDIF_RE = re.compile(r"^\s*#\s*endif\b")
IFNDEF_GUARD_RE = re.compile(r"^\s*#\s*ifndef\s+([A-Za-z_][A-Za-z0-9_]*)\s*$")
DEFINE_RE = re.compile(r"^\s*#\s*define\s+([A-Za-z_][A-Za-z0-9_]*)(?:\s|$)")

RAW_STRING_PREFIX_RE = re.compile(r'(?:u8|u|U|L)?R"([^()\\\s]{0,16})\(')

FLASH_MIDDLEWARE_PREFIXES = ("src/middleware/database/raw/",)
FLASH_MIDDLEWARE_FILES = frozenset(
    {
        "src/middleware/database/raw_sequential.hpp",
        "src/middleware/database/raw_sequential.cpp",
        "src/middleware/database/database.hpp",
    }
)
ALLOWED_SYSTEM_DRIVER_HEADERS = frozenset({"src/driver/timebase.hpp"})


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


def strip_c_comments(text: str) -> str:
    """移除 C/C++ 注释并保留换行数量与原始行号，同时尊重字符串、字符及原始字符串字面量。
    Strip C/C++ comments while preserving newline counts and exact line numbers, respecting
    string, character, and C++ raw string literals.
    """
    out: list[str] = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        # Raw string literal: R"delim(...)delim"
        if ch in ("R", "u", "U", "L"):
            m = RAW_STRING_PREFIX_RE.match(text, i)
            if m and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
                end_marker = f'){m.group(1)}"'
                start = i
                end_idx = text.find(end_marker, m.end())
                if end_idx == -1:
                    out.append(text[start:])
                    break
                out.append(text[start : end_idx + len(end_marker)])
                i = end_idx + len(end_marker)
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
            out.append(text[start:i])
            continue
        if ch == "'" and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
            start = i
            i += 1
            while i < n:
                if text[i] == "\\" and i + 1 < n:
                    i += 2
                    continue
                if text[i] == "'" or text[i] == "\n":
                    if text[i] == "'":
                        i += 1
                    break
                i += 1
            out.append(text[start:i])
            continue
        if ch == "/" and i + 1 < n:
            nxt = text[i + 1]
            if nxt == "/":
                i += 2
                while i < n:
                    if text[i] == "\\" and i + 1 < n and text[i + 1] == "\n":
                        out.append("\n")
                        i += 2
                        continue
                    if (
                        text[i] == "\\"
                        and i + 2 < n
                        and text[i + 1] == "\r"
                        and text[i + 2] == "\n"
                    ):
                        out.append("\n")
                        i += 3
                        continue
                    if text[i] == "\n":
                        break
                    i += 1
                continue
            if nxt == "*":
                i += 2
                while i < n:
                    if text[i] == "*" and i + 1 < n and text[i + 1] == "/":
                        i += 2
                        break
                    if text[i] == "\n":
                        out.append("\n")
                    else:
                        out.append(" ")
                    i += 1
                continue
        out.append(ch)
        i += 1
    return "".join(out)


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
    importer: str, include_str: str, headers: set[str], by_basename: dict[str, list[str]]
) -> str | None:
    """解析双引号 #include 对应的仓库内头文件；若缺失或存在同名歧义则返回 None。
    Resolve a quoted #include to a unique repository header path, returning None if missing or ambiguous.
    """
    norm_inc = include_str.replace("\\", "/").strip()
    if not norm_inc:
        return None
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
        elif ENDIF_RE.match(line):
            depth -= 1
            if depth == 0:
                if idx == last_idx:
                    return (first_idx, last_idx)
                return None
    return None


def _is_host_only_expr(kw: str, expr: str) -> bool:
    """判断预处理器条件表达式是否明显仅针对宿主平台分支。
    Return True when a preprocessor condition clearly gates a host-only branch.
    """
    if kw == "ifndef":
        return False
    return bool(HOST_ONLY_COND_RE.search(expr)) and not bool(NEGATED_HOST_COND_RE.search(expr))


def is_host_platform_file(rel_path: str) -> bool:
    """判断路径是否属于纯宿主平台（driver/linux|webots|webasm 或 system/linux|webots|webasm）。
    Return True if rel_path belongs to a hosted platform (linux, webots, or webasm).
    """
    parts = rel_path.split("/")
    return len(parts) >= 2 and parts[0] in ("driver", "system") and parts[1] in HOST_PLATFORMS


def is_pure_software_layer(rel_path: str) -> bool:
    """判断文件是否属于禁止直接包含外设驱动头文件（timebase.hpp 等豁免除外）的纯软件层。
    Return True when rel_path belongs to a pure software layer forbidden from depending on peripheral drivers.
    """
    if rel_path.startswith(("src/core/", "src/structure/", "system/")):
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


def analyze_repository(repo_root: Path) -> list[Finding]:
    """对仓库执行全套 7 条 Tier-1 静态架构边界检查并返回全部命中项。
    Run all 7 Tier-1 static architecture boundary checks on repo_root and return all findings.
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
        stripped = strip_c_comments(text)
        logical_lines = join_logical_lines(stripped)
        guard_span = detect_include_guard(logical_lines, rel_path)

        is_shim = rel_path.startswith("driver/") and rel_path.endswith("_atomic_shim.c")
        is_mcu_file = not is_host_platform_file(rel_path)
        is_pure_sw = is_pure_software_layer(rel_path)
        is_structure = rel_path.startswith("src/structure/")
        is_tick_cpp = rel_path.startswith("system/") and rel_path.endswith("/tick.cpp")

        # Preprocessor state stacks: list of (is_guard, is_host_branch)
        cond_stack: list[tuple[bool, bool]] = []

        for idx, (lineno, line) in enumerate(logical_lines):
            # Rule 7: standalone #ifdef LIBXR_SINGLE_CORE / #if defined(LIBXR_SINGLE_CORE)
            if IFDEF_SINGLE_CORE_RE.match(line):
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
                is_host = _is_host_only_expr(kw, expr)
                cond_stack.append((is_guard, is_host))
                continue
            m_elif = ELIF_RE.match(line)
            if m_elif:
                if cond_stack:
                    is_guard, _ = cond_stack[-1]
                    cond_stack[-1] = (is_guard, _is_host_only_expr("elif", m_elif.group(1)))
                continue
            if ELSE_RE.match(line):
                if cond_stack:
                    is_guard, was_host = cond_stack[-1]
                    cond_stack[-1] = (is_guard, False if was_host else False)
                continue
            if ENDIF_RE.match(line):
                if cond_stack:
                    cond_stack.pop()
                continue

            in_conditional = any(not is_guard for is_guard, _ in cond_stack)
            in_host_only_branch = any(is_host for _, is_host in cond_stack)

            # Rule 3: deprecated 1/2-byte atomic helpers in *_atomic_shim.c
            if is_shim:
                for m_shim in DEPRECATED_BYTE_SHIM_RE.finditer(line):
                    findings.append(
                        Finding(
                            rule="no-byte-atomic-shim",
                            path=rel_path,
                            target=m_shim.group(0),
                            line=lineno,
                            detail=line.strip(),
                        )
                    )

            # Rule 4: deterministic narrow (< 32-bit) std::atomic in LibXR-owned files
            for m_atomic in NARROW_ATOMIC_TMPL_RE.finditer(line):
                inner = " ".join(m_atomic.group(1).split())
                findings.append(
                    Finding(
                        rule="no-narrow-atomic",
                        path=rel_path,
                        target=f"std::atomic<{inner}>",
                        line=lineno,
                        detail=line.strip(),
                    )
                )
            for m_alias in NARROW_ATOMIC_ALIAS_RE.finditer(line):
                findings.append(
                    Finding(
                        rule="no-narrow-atomic",
                        path=rel_path,
                        target=f"std::atomic_{m_alias.group(1)}",
                        line=lineno,
                        detail=line.strip(),
                    )
                )

            m_inc = INCLUDE_RE.match(line)
            if not m_inc:
                continue
            quoted_inc, system_inc = m_inc.group(1), m_inc.group(2)
            inc_name = (quoted_inc if quoted_inc is not None else system_inc).replace("\\", "/")
            resolved = (
                resolve_include(rel_path, quoted_inc, headers, by_basename)
                if quoted_inc is not None
                else None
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

            # Rule 6: unconditional resolved #include DAG checks
            if quoted_inc is None or in_conditional:
                continue

            # Rule 6b: L0 src/structure/ must not include mutex.hpp
            if is_structure and (resolved == "src/system/mutex.hpp" or Path(quoted_inc).name == "mutex.hpp"):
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

            # Rule 6c: src/ unconditional include graph edge
            if rel_path in src_nodes and resolved in src_nodes and resolved != rel_path:
                src_graph[rel_path].add(resolved)
                src_edge_lines.setdefault((rel_path, resolved), lineno)

    # Tarjan SCC for Rule 6c (ratcheted per directed edge inside each SCC)
    for scc in tarjan_scc(src_nodes, src_graph):
        if len(scc) <= 1:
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
    baseline_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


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
    parser.add_argument(
        "--json",
        action="store_true",
        help="Print machine-readable JSON summary",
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
        if args.json:
            print(
                json.dumps(
                    {
                        "updated": baseline_path.as_posix(),
                        "entry_count": len(counts),
                        "total_findings": sum(counts.values()),
                    },
                    indent=2,
                )
            )
        else:
            print(
                f"Updated {baseline_path.relative_to(repo_root).as_posix()}: "
                f"{len(counts)} entries, {sum(counts.values())} total findings."
            )
        return 0

    baseline = load_baseline(baseline_path)
    regressions, shrinks = evaluate_ratchet(findings, baseline)

    by_key_lines: dict[tuple[str, str, str], list[Finding]] = defaultdict(list)
    for f in findings:
        by_key_lines[(f.rule, f.path, f.target)].append(f)

    if args.json:
        print(
            json.dumps(
                {
                    "ok": len(regressions) == 0,
                    "total_findings": len(findings),
                    "baseline_total": sum(baseline.values()),
                    "regressions": [
                        {
                            "rule": k[0],
                            "path": k[1],
                            "target": k[2],
                            "actual": act,
                            "baseline": base,
                            "lines": [f.line for f in by_key_lines.get(k, [])],
                        }
                        for k, act, base in regressions
                    ],
                    "shrinks": [
                        {"rule": k[0], "path": k[1], "target": k[2], "actual": act, "baseline": base}
                        for k, act, base in shrinks
                    ],
                },
                indent=2,
            )
        )
        return 1 if regressions else 0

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
