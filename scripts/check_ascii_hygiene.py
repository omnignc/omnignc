# SPDX-License-Identifier: MIT
"""Enforce pure ASCII bytes and SPDX-License-Identifier: MIT headers across repo files."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

SKIP_DIRS = {".git", ".pio", "build", "__pycache__", ".venv", ".cache"}
SKIP_FILES = {Path("docs/EXECUTION_PLAN.md")}

ASCII_EXTENSIONS = {
    ".h",
    ".hpp",
    ".c",
    ".cpp",
    ".py",
    ".yml",
    ".yaml",
    ".ini",
    ".json",
    ".md",
}
ASCII_EXACT_NAMES = {"CMakeLists.txt", "LICENSE", ".gitignore"}

SPDX_EXTENSIONS = {".h", ".hpp", ".c", ".cpp", ".py", ".yml", ".yaml", ".ini"}
SPDX_EXACT_NAMES = {"CMakeLists.txt", ".gitignore"}


def should_skip(rel: Path) -> bool:
    if rel in SKIP_FILES:
        return True
    return any((part in SKIP_DIRS) or part.startswith("build") for part in rel.parts)


def main() -> int:
    errors: list[str] = []
    checked = 0

    for path in sorted(ROOT.rglob("*")):
        if not path.is_file():
            continue
        rel = path.relative_to(ROOT)
        if should_skip(rel):
            continue

        is_ascii_target = (path.suffix in ASCII_EXTENSIONS) or (path.name in ASCII_EXACT_NAMES)
        if not is_ascii_target:
            continue

        checked += 1
        raw = path.read_bytes()
        for idx, b in enumerate(raw):
            if b >= 0x80:
                errors.append(f"{rel}: non-ASCII byte 0x{b:02X} at offset {idx}")
                break

        needs_spdx = (path.suffix in SPDX_EXTENSIONS) or (path.name in SPDX_EXACT_NAMES)
        if needs_spdx:
            head_lines = raw.decode("ascii", errors="replace").splitlines()[:5]
            if not any("SPDX-License-Identifier: MIT" in ln for ln in head_lines):
                errors.append(f"{rel}: missing 'SPDX-License-Identifier: MIT' in first 5 lines")

    if errors:
        for err in errors:
            print(f"ERROR: {err}", file=sys.stderr)
        return 1

    print(f"check_ascii_hygiene: OK ({checked} files verified)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
