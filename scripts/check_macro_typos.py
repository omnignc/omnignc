# SPDX-License-Identifier: MIT
"""Check for common conditional-compilation macro typos and banned test macros in firmware."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

TYPO_PATTERNS = [
    (re.compile(r"\bETL_NO_CHECK\b"), "Did you mean ETL_NO_CHECKS?"),
    (re.compile(r"\bHAL_RODATA\b"), "Did you mean HAL_RODATA_FLASH?"),
    (re.compile(r"\bHAL_FAST\b"), "Did you mean HAL_FAST_CODE?"),
    (re.compile(r"\bHAL_NOINLINE\b"), "Did you mean HAL_NOINLINE_COLD?"),
    (re.compile(r"\bETL_IN_UNIT_TEST\b"), "ETL_IN_UNIT_TEST is banned in firmware sources"),
]


def main() -> int:
    errors: list[str] = []
    for sub in ("core", "drivers", "hal", "src", "include", "boards"):
        sub_dir = ROOT / sub
        if not sub_dir.exists():
            continue
        for path in sorted(sub_dir.rglob("*")):
            if not path.is_file() or path.suffix not in {".h", ".hpp", ".c", ".cpp"}:
                continue
            text = path.read_text(encoding="ascii")
            for idx, line in enumerate(text.splitlines(), start=1):
                for rx, msg in TYPO_PATTERNS:
                    if rx.search(line):
                        errors.append(f"{path.relative_to(ROOT)}:{idx}: {msg}")

    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1

    print("check_macro_typos: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
