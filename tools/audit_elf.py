#!/usr/bin/env python3
"""Audit ARM Cortex-M4 ELF for PS 01 hard constraints:
  1. Total static RAM (data + bss + MSP stack) strictly < 32,768 B + top RAM symbols
  2. Zero soft-float library symbols (__aeabi_f*, __aeabi_d*, etc.)
  3. Zero floating-point / VFP instructions in disassembly
  4. Clean .ARM.attributes (no hard-FP Tag_FP_arch or VFP ABI args)
  5. Per-function libgcc 64-bit integer division audit for layer2_classify_event
     and layer1_process_half (optional --forbid-l2-div64 gate)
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

ATTR_BAD_FP_RE = re.compile(r"^\s*(Tag_FP_arch|Tag_ABI_VFP_args)\s*:\s*(.+)$", re.IGNORECASE)
FUNC_HDR_RE = re.compile(r"^[0-9a-f]+\s+<([^>]+)>:\s*$")
CALL_TARGET_RE = re.compile(r"\b(?:bl|blx|b|b\.w)\s+[0-9a-f]+\s+<([^>]+)>", re.IGNORECASE)
DIV64_SYMS = ("__aeabi_uldivmod", "__aeabi_ldivmod", "__udivmoddi4", "__divmoddi4")
DIV32_SYMS = ("__aeabi_uidivmod", "__aeabi_idivmod", "__aeabi_uidiv", "__aeabi_idiv")
NM_SYM_RE = re.compile(r"^([0-9a-f]+)\s+([0-9a-f]+)\s+([A-Za-z])\s+(\S+)$")


def run_cmd(cmd: list[str]) -> str:
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return res.stdout


def derive_readelf(objdump_path: str) -> str:
    if objdump_path.endswith("objdump"):
        return objdump_path[: -len("objdump")] + "readelf"
    return "arm-none-eabi-readelf"


def audit_func_divs(dis_out: str, funcs: tuple[str, ...]) -> dict[str, dict[str, int]]:
    counts: dict[str, dict[str, int]] = {fn: {} for fn in funcs}
    cur_fn: str | None = None
    for line in dis_out.splitlines():
        hm = FUNC_HDR_RE.match(line)
        if hm:
            name = hm.group(1)
            cur_fn = name if name in counts else None
            continue
        if cur_fn is None:
            continue
        cm = CALL_TARGET_RE.search(line)
        if cm:
            target = cm.group(1)
            if target in DIV64_SYMS or target in DIV32_SYMS:
                counts[cur_fn][target] = counts[cur_fn].get(target, 0) + 1
    return counts


def print_ram_breakdown(nm_sz_out: str, data_sz: int, bss_sz: int, stack_sz: int, top_n: int = 15) -> None:
    print(f"=== RAM Breakdown: .data={data_sz} B, .bss={bss_sz} B, ._stack={stack_sz} B ===")
    ram_syms: list[tuple[int, int, str, str]] = []
    for line in nm_sz_out.splitlines():
        m = NM_SYM_RE.match(line.strip())
        if not m:
            continue
        addr = int(m.group(1), 16)
        size = int(m.group(2), 16)
        stype = m.group(3)
        name = m.group(4)
        # Filter to SRAM region symbols (.data/.bss/._stack), skip boundary labels like _estack.
        if 0x20000000 <= addr < 0x20008000 and stype in ("b", "B", "d", "D"):
            if name.startswith("_s") or name.startswith("_e"):
                continue
            ram_syms.append((size, addr, stype, name))
    ram_syms.sort(key=lambda item: (-item[0], item[1]))
    print(f"Top {min(top_n, len(ram_syms))} SRAM symbols:")
    for size, addr, stype, name in ram_syms[:top_n]:
        print(f"  0x{addr:08x}  {stype}  {size:6d} B  {name}")


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("elf")
    p.add_argument("--objdump", default="arm-none-eabi-objdump")
    p.add_argument("--nm", default="arm-none-eabi-nm")
    p.add_argument("--size", default="arm-none-eabi-size")
    p.add_argument("--readelf", default=None)
    p.add_argument("--max-ram", type=int, default=32768)
    p.add_argument("--forbid-l2-div64", action="store_true",
                   help="Fail if layer2_classify_event calls 64-bit libgcc division helpers.")
    args = p.parse_args()

    readelf_bin = args.readelf if args.readelf else derive_readelf(args.objdump)

    # 1. Size check + RAM symbol breakdown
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

    nm_sz_out = run_cmd([args.nm, "-S", "--size-sort", args.elf])
    print_ram_breakdown(nm_sz_out, data_sz, bss_sz, stack_sz)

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

    # 3. .ARM.attributes check (verify zero hard-FP / VFP arch attributes)
    attr_out = run_cmd([readelf_bin, "-A", args.elf])
    bad_attrs: list[str] = []
    for line in attr_out.splitlines():
        m = ATTR_BAD_FP_RE.match(line)
        if m:
            tag, val = m.group(1), m.group(2).strip()
            if tag.lower() == "tag_fp_arch" and val.lower() not in ("no", "none", "not used"):
                bad_attrs.append(line.strip())
            elif tag.lower() == "tag_abi_vfp_args" and "vfp" in val.lower():
                bad_attrs.append(line.strip())
    if bad_attrs:
        print("FAIL: Hard-FP / VFP .ARM.attributes detected:")
        for ba in bad_attrs:
            print("  ", ba)
        failed = True
    else:
        print("PASS: .ARM.attributes clean (no Tag_FP_arch / VFP ABI args).")

    # 4. VFP / FPU instruction check + per-function libgcc div audit
    dis_out = run_cmd([args.objdump, "-d", args.elf])
    bad_ops = [line.strip() for line in dis_out.splitlines() if VFP_MNEMONIC_RE.match(line)]
    if bad_ops:
        print("FAIL: FPU/VFP instructions found:")
        for op in bad_ops[:20]:
            print("  ", op)
        failed = True
    else:
        print("PASS: 0 FPU/VFP instructions found.")

    div_counts = audit_func_divs(dis_out, ("layer2_classify_event", "layer1_process_half"))
    print("=== Per-Function libgcc Division Calls ===")
    for fn, calls in div_counts.items():
        if calls:
            summary = ", ".join(f"{k}={v}" for k, v in sorted(calls.items()))
        else:
            summary = "none"
        print(f"  {fn}: {summary}")

    l2_div64 = {k: v for k, v in div_counts["layer2_classify_event"].items() if k in DIV64_SYMS}
    if l2_div64:
        detail = ", ".join(f"{k}={v}" for k, v in sorted(l2_div64.items()))
        if args.forbid_l2_div64:
            print(f"FAIL: layer2_classify_event calls 64-bit libgcc division: {detail}")
            failed = True
        else:
            print(f"WARN: layer2_classify_event calls 64-bit libgcc division: {detail}")
    else:
        print("PASS: layer2_classify_event has 0 64-bit libgcc division calls.")

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
