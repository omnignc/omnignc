# SPDX-License-Identifier: MIT
"""Parse SysV `size -A` output, enforce Flash/RAM budgets, and ban unwanted symbols."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

SECTION_RE = re.compile(r"^\s*(\.\S+)\s+(\d+)\s+")

BANNED_SYMBOLS = {
    "malloc",
    "free",
    "calloc",
    "realloc",
    "atexit",
    "__cxa_atexit",
    "_Znwj",
    "_Znaj",
    "_ZdlPv",
    "__do_global_ctors",
}

SOFT_FLOAT_RE = re.compile(r"__[a-zA-Z0-9_]*sf3$")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Check ELF size and banned symbols.")
    p.add_argument("--elf", required=True, help="Path to ELF binary")
    p.add_argument("--flash-limit", type=int, required=True, help="Max Flash bytes (.text + .data)")
    p.add_argument("--ram-limit", type=int, required=True, help="Max RAM bytes (.data + .bss)")
    p.add_argument("--size-cmd", default="avr-size", help="size executable")
    p.add_argument("--nm-cmd", default="avr-nm", help="nm executable")
    p.add_argument("--allow-soft-float", action="store_true", help="Allow __*sf3 symbols")
    return p.parse_args()


def main() -> int:
    args = parse_args()

    size_out = subprocess.check_output([args.size_cmd, "-A", args.elf], text=True)
    sections: dict[str, int] = {}
    for line in size_out.splitlines():
        m = SECTION_RE.match(line)
        if m:
            sections[m.group(1)] = int(m.group(2))

    text_bytes = sections.get(".text", 0)
    data_bytes = sections.get(".data", 0)
    bss_bytes = sections.get(".bss", 0)
    flash_bytes = text_bytes + data_bytes
    ram_bytes = data_bytes + bss_bytes

    print(
        f"ELF={args.elf} Flash={flash_bytes} B (limit {args.flash_limit} B) "
        f"[.text={text_bytes}, .data={data_bytes}], "
        f"RAM={ram_bytes} B (limit {args.ram_limit} B) [.bss={bss_bytes}]"
    )

    failed = False
    if flash_bytes > args.flash_limit:
        print(f"ERROR: Flash {flash_bytes} > limit {args.flash_limit}", file=sys.stderr)
        failed = True
    if ram_bytes > args.ram_limit:
        print(f"ERROR: RAM {ram_bytes} > limit {args.ram_limit}", file=sys.stderr)
        failed = True

    nm_out = subprocess.check_output([args.nm_cmd, args.elf], text=True)
    found_banned: list[str] = []
    for line in nm_out.splitlines():
        parts = line.strip().split()
        if not parts:
            continue
        sym = parts[-1]
        if sym in BANNED_SYMBOLS or sym.startswith("_GLOBAL__sub_I") or "operator new" in line:
            found_banned.append(sym)
        elif not args.allow_soft_float and SOFT_FLOAT_RE.match(sym):
            found_banned.append(sym)

    if found_banned:
        print(f"ERROR: banned symbols found: {sorted(set(found_banned))}", file=sys.stderr)
        failed = True

    if failed:
        return 1
    print("check_size: OK (0 banned symbols)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
