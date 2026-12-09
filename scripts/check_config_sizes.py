# SPDX-License-Identifier: MIT
"""Verify persisted Config struct uses fixed-width fields and has a static_assert(sizeof)."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
STATE_H = ROOT / "core" / "state.h"

CONFIG_RE = re.compile(r"struct\s+Config\s*\{(.*?)\};", re.DOTALL)
SIZE_ASSERT_RE = re.compile(r"static_assert\s*\(\s*sizeof\s*\(\s*Config\s*\)\s*==")
FIELD_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s+[a-zA-Z_][a-zA-Z0-9_\[\]]*\s*;")

FIXED_TYPES = {
    "uint8_t",
    "int8_t",
    "uint16_t",
    "int16_t",
    "uint32_t",
    "int32_t",
    "uint64_t",
    "int64_t",
}


def main() -> int:
    text = STATE_H.read_text(encoding="ascii")
    m = CONFIG_RE.search(text)
    if not m:
        print("ERROR: struct Config not found in core/state.h", file=sys.stderr)
        return 1

    if not SIZE_ASSERT_RE.search(text):
        print("ERROR: missing static_assert(sizeof(Config) == ...) in core/state.h", file=sys.stderr)
        return 1

    body = m.group(1)
    field_count = 0
    for line in body.splitlines():
        stripped = line.split("//", 1)[0].strip()
        if not stripped:
            continue
        fm = FIELD_RE.match(stripped)
        if not fm:
            print(f"ERROR: unparsed Config member line: '{stripped}'", file=sys.stderr)
            return 1
        ftype = fm.group(1)
        if ftype not in FIXED_TYPES:
            print(f"ERROR: Config member uses non-fixed-width type '{ftype}'", file=sys.stderr)
            return 1
        field_count += 1

    if field_count == 0:
        print("ERROR: struct Config has no fields", file=sys.stderr)
        return 1

    print(f"check_config_sizes: OK ({field_count} fixed-width fields)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
