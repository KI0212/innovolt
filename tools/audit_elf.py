#!/usr/bin/env python3
"""Audit ARM Cortex-M4 ELF for PS 01 hard constraints:
  1. Zero floating-point / VFP instructions in disassembly
  2. Zero soft-float library symbols (__aeabi_f*, __aeabi_d*, etc.)
  3. Total static RAM (data + bss + MSP stack) strictly < 32,768 B
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

SOFT_FLOAT_RE = re.compile(
    r"(__aeabi_f|__aeabi_d|__addsf|__subsf|__mulsf|__divsf|__adddf|__subdf|__muldf|__divdf|__float|__fix)"
)

# ARMv7E-M VFP / FP instructions (disassembly mnemonics)
VFP_MNEMONIC_RE = re.compile(
    r"^\s*[0-9a-f]+:\s+[0-9a-f ]+\t\s*"
    r"(vadd|vsub|vmul|vdiv|vsqrt|vabs|vneg|vcmp|vcvt|vmov|vldr|vstr|vpush|vpop|vldm|vstm|vmrs|vmsr|vfma|vfms|vnmla|vnmls|vnmul|vmla|vmls)\b",
    re.IGNORECASE,
)


def run_cmd(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return res.stdout


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("elf")
    p.add_argument("--objdump", default="arm-none-eabi-objdump")
    p.add_argument("--nm", default="arm-none-eabi-nm")
    p.add_argument("--size", default="arm-none-eabi-size")
    p.add_argument("--max-ram", type=int, default=32768)
    args = p.parse_args()

    # 1. Size check
    size_out = run_cmd([args.size, "-A", args.elf])
    print("=== ELF Section Sizes ===")
    print(size_out.strip())
    data_sz = bss_sz = stack_sz = text_sz = rodata_sz = 0
    for line in size_out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[1].isdigit():
            name, sz = parts[0], int(parts[1])
            if name == ".data":
                data_sz = sz
            elif name == ".bss":
                bss_sz = sz
            elif name == "._stack":
                stack_sz = sz
            elif name in (".isr_vector", ".text"):
                text_sz += sz
            elif name == ".rodata":
                rodata_sz += sz
    total_ram = data_sz + bss_sz + stack_sz
    total_flash = text_sz + rodata_sz + data_sz
    print(f"Summary: FLASH={total_flash} B, SRAM={total_ram} B / {args.max_ram} B "
          f"(headroom={args.max_ram - total_ram} B)")

    failed = False
    if total_ram >= args.max_ram:
        print(f"FAIL: SRAM {total_ram} B >= {args.max_ram} B")
        failed = True

    # 2. Soft-float symbol check
    nm_out = run_cmd([args.nm, args.elf])
    bad_syms = [line.strip() for line in nm_out.splitlines() if SOFT_FLOAT_RE.search(line)]
    if bad_syms:
        print("FAIL: Soft-float symbols found:")
        for s in bad_syms[:20]:
            print("  ", s)
        failed = True
    else:
        print("PASS: 0 soft-float symbols found.")

    # 3. VFP / FPU instruction check
    dis_out = run_cmd([args.objdump, "-d", args.elf])
    bad_ops = [line.strip() for line in dis_out.splitlines() if VFP_MNEMONIC_RE.match(line)]
    if bad_ops:
        print("FAIL: FPU/VFP instructions found:")
        for op in bad_ops[:20]:
            print("  ", op)
        failed = True
    else:
        print("PASS: 0 FPU/VFP instructions found.")

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
