# SPDX-License-Identifier: MIT
"""Enforce 4-layer include DAG, anti-coverage-cheat, and banned build flags."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

INCLUDE_RE = re.compile(r'^\s*#\s*include\s+[<"]([^">]+)[">]', re.MULTILINE)
HAL_IDENT_RE = re.compile(r"\bhal_[a-zA-Z0-9_]+\b")
BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)
LINE_COMMENT_RE = re.compile(r"//[^\n]*")

ALLOWED_CORE_STD_HEADERS = {
    "stdint.h",
    "stddef.h",
    "stdbool.h",
    "limits.h",
    "float.h",
    "stdarg.h",
    "inttypes.h",
    "cstdint",
    "cstddef",
    "climits",
}

BANNED_FLAGS = ("-Ofast", "-ffast-math", "-ffinite-math-only")
BANNED_EXCL_TOKENS = ("GCOVR_" + "EXCL", "LCOV_" + "EXCL")


def strip_comments(text: str) -> str:
    text = BLOCK_COMMENT_RE.sub(" ", text)
    return LINE_COMMENT_RE.sub(" ", text)


def is_allowed_core_include(inc: str) -> bool:
    if inc in ALLOWED_CORE_STD_HEADERS:
        return True
    if inc.startswith("etl/") or inc.startswith("core/"):
        return True
    return False


def is_allowed_driver_include(inc: str) -> bool:
    if is_allowed_core_include(inc):
        return True
    return inc == "hal/hal.h"


def main() -> int:
    errors: list[str] = []

    if (ROOT / "lib").exists():
        errors.append("Forbidden directory 'lib/' exists at repo root")
    if (ROOT / "Makefile").exists():
        errors.append("Forbidden 'Makefile' exists at repo root")

    # Check core/
    core_dir = ROOT / "core"
    if core_dir.exists():
        for path in sorted(core_dir.rglob("*")):
            if not path.is_file() or path.suffix not in {".h", ".hpp", ".c", ".cpp"}:
                continue
            rel = path.relative_to(ROOT)
            text = path.read_text(encoding="ascii")
            code = strip_comments(text)
            for inc in INCLUDE_RE.findall(code):
                if not is_allowed_core_include(inc):
                    errors.append(f"{rel}: forbidden include in core/: '{inc}'")
            for hit in HAL_IDENT_RE.findall(code):
                errors.append(f"{rel}: forbidden hal_* symbol reference in core/: '{hit}'")

    # Check drivers/ if present
    drivers_dir = ROOT / "drivers"
    if drivers_dir.exists():
        for path in sorted(drivers_dir.rglob("*")):
            if not path.is_file() or path.suffix not in {".h", ".hpp", ".c", ".cpp"}:
                continue
            rel = path.relative_to(ROOT)
            code = strip_comments(path.read_text(encoding="ascii"))
            for inc in INCLUDE_RE.findall(code):
                if not is_allowed_driver_include(inc):
                    errors.append(f"{rel}: forbidden include in drivers/: '{inc}'")

    # Check banned exclusion tokens across code/tests/scripts
    for sub in ("core", "drivers", "hal", "src", "include", "test"):
        sub_dir = ROOT / sub
        if not sub_dir.exists():
            continue
        for path in sorted(sub_dir.rglob("*")):
            if not path.is_file():
                continue
            text = path.read_text(encoding="ascii")
            for tok in BANNED_EXCL_TOKENS:
                if tok in text:
                    errors.append(f"{path.relative_to(ROOT)}: banned coverage exclusion '{tok}'")

    # Check banned fast-math flags in build/CI files
    build_files = [ROOT / "CMakeLists.txt", ROOT / "platformio.ini"]
    gh_dir = ROOT / ".github"
    if gh_dir.exists():
        build_files.extend(sorted(gh_dir.rglob("*.yml")))
        build_files.extend(sorted(gh_dir.rglob("*.yaml")))

    for bf in build_files:
        if not bf.exists():
            continue
        text = bf.read_text(encoding="ascii")
        for flag in BANNED_FLAGS:
            if flag in text:
                errors.append(f"{bf.relative_to(ROOT)}: banned compiler flag '{flag}'")

    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1

    print("check_layering: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
