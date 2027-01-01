#!/usr/bin/env python3
"""In-repo QEMU Cortex-M4 instruction-count benchmark for HemoPulse Layer 1 & Layer 2.

Measures actual executed Thumb-2 instructions (arm-none-eabi-gcc -O2, zero FPU)
under QEMU mps2-an386 across:
  - quiet      (0 events/s, 20 x 512-pair DMA halves)
  - normal     (~5,000 events/s, 0.02 s)
  - high_count (~10,000 events/s, 0.02 s)
  - burst_20k  (~20,000+ events/s, 0.02 s)

Reports steady-state instructions per sample pair (excluding one-time 128-sample
boot warmup) and estimated CPU load @ STM32L476RG 80 MHz (16.0 cycles/pair budget).
NOTE: QEMU counts instructions, not Cortex-M4 pipeline/Flash wait-state stalls.
"""

from __future__ import annotations

import array
import json
import os
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pulse_gen  # noqa: E402
from run_qemu_parity import detect_one_insn_flag, parse_qemu_exec_lines  # noqa: E402

BENCH_DIR = os.path.join("build", "l1_bench")

START_C = """#include <stdint.h>
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
void Reset_Handler(void) {
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    d = &_sbss;
    while (d < &_ebss) *d++ = 0u;
    (void)main();
    for (;;) {}
}
void Default_Handler(void) { for (;;) {} }
__attribute__((section(".isr_vector"), used))
void (*const g_vec[])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler
};
"""

BENCH_C = """#include <stdint.h>
#include "layer1_capture.h"
#include "layer2_classify.h"
#include "uart_cmsdk.h"
static void exit_q(void) {
    static volatile uint32_t p[2] = {0x20026u, 0u};
    __asm volatile("mov r0, #0x20\\nmov r1, %0\\nbkpt #0xAB\\n" : : "r"(p) : "r0", "r1", "memory");
}
extern const uint32_t N_PAIRS;
extern const AdcSamplePair STREAM[];
static Layer1State g_l1;
static Layer2State g_l2;
static PulseEventRing g_ev_ring;
static FlaggedEventRing g_fl_ring;
static AdcSamplePair g_buf[HP_DMA_HALF_SAMPLES];
int main(void) {
    Layer1Config cfg = {4u, 6u, 512u, 4u, 12u, 4080u};
    PulseEvent ev;
    ClassifyResult res;
    uint32_t off = 0u;
    uart0_init();
    layer1_init(&g_l1, &cfg);
    layer2_init(&g_l2, 0u);
    PulseEventRing_init(&g_ev_ring);
    FlaggedEventRing_init(&g_fl_ring);
    while (off < N_PAIRS) {
        uint32_t ch = N_PAIRS - off;
        uint32_t k;
        if (ch > HP_DMA_HALF_SAMPLES) ch = HP_DMA_HALF_SAMPLES;
        for (k = 0u; k < ch; ++k) g_buf[k] = STREAM[off + k];
        layer1_process_half(&g_l1, g_buf, ch, &g_ev_ring);
        while (PulseEventRing_pop(&g_ev_ring, &ev)) {
            layer2_classify_event(&g_l2, &ev, g_l1.sticky_health_flags, &g_fl_ring, &res);
            while (g_fl_ring.head != g_fl_ring.tail) {
                FlaggedEvent tmp;
                (void)FlaggedEventRing_pop(&g_fl_ring, &tmp);
            }
        }
        off += ch;
    }
    uart0_puts("EMITTED="); uart0_put_u32(g_l1.pulses_emitted);
    uart0_puts(" CLASSIFIED="); uart0_put_u32(g_l2.total_events);
    uart0_puts("\\r\\n");
    exit_q();
    return 0;
}
"""

BENCH_LD = """MEMORY {
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 4M
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) } > FLASH
    .data : { _sdata = .; *(.data*) _edata = .; } > SRAM AT> FLASH
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > SRAM
    _estack = ORIGIN(SRAM) + LENGTH(SRAM);
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) }
}
"""


def main() -> int:
    os.makedirs(BENCH_DIR, exist_ok=True)
    with open(os.path.join(BENCH_DIR, "start.c"), "w", encoding="utf-8") as f:
        f.write(START_C)
    with open(os.path.join(BENCH_DIR, "bench.c"), "w", encoding="utf-8") as f:
        f.write(BENCH_C)
    with open(os.path.join(BENCH_DIR, "bench.ld"), "w", encoding="utf-8") as f:
        f.write(BENCH_LD)

    import random
    rng = random.Random(123)
    first_buf_noisy = array.array("H", [max(0, min(4095, int(round(256 + rng.gauss(0.0, 0.5))))) for _ in range(2 * 512)])
    quiet_noisy = array.array("H", [max(0, min(4095, int(round(256 + rng.gauss(0.0, 0.5))))) for _ in range(2 * 20 * 512)])
    cases: list[tuple[str, array.array, int]] = [
        ("first_buf", first_buf_noisy, 0),
        ("quiet", quiet_noisy, 0),
    ]
    for cond in ("normal", "high_count", "burst_20k"):
        sp = pulse_gen.make_condition_spec(cond, "med", "nom", seed=42, duration_s=0.02)
        sp.duration_s = 0.02
        arr, meta = pulse_gen.generate_stream(sp)
        cases.append((cond, arr, int(meta["true_total_events"])))

    l1_prefixes = ("layer1_process_half", "process_half_", "warmup_blk4", "consume_active_",
                   "try_open_", "update_health_", "update_extrema", "emit_event")
    l2_prefixes = ("layer2_classify_event", "extract_features", "conf_from_margin",
                   "norm_margin_q16", "push_flagged", "record_histogram_")

    one_insn = detect_one_insn_flag()
    print(f"Using QEMU flags: {' '.join(one_insn)} -d exec,nochain (no disassembler required)")
    print(f"{'Stream':<12} {'Ev(T/E)':>9} {'L1_ins/p':>9} {'L2_ins/ev':>10} {'L1@80M%':>8} {'L2@80M%':>8} {'Tot@80M%':>9}")
    print("-" * 73)
    results = []
    all_ok = True

    for name, arr, true_ev in cases:
        npairs = len(arr) // 2
        data_c = os.path.join(BENCH_DIR, "data.c")
        with open(data_c, "w", encoding="utf-8") as f:
            f.write('#include "layer1_capture.h"\n')
            f.write(f"const uint32_t N_PAIRS = {npairs}u;\n")
            f.write(f"const AdcSamplePair STREAM[{npairs}] = {{\n")
            for i in range(0, npairs, 16):
                chunk = ",".join(f"{{{arr[2*j]},{arr[2*j+1]}}}" for j in range(i, min(i + 16, npairs)))
                f.write(f"  {chunk},\n")
            f.write("};\n")

        elf = os.path.join(BENCH_DIR, f"{name}.elf")
        subprocess.run([
            "arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
            "-ffreestanding", "-fno-builtin", "-O2", "-Ifirmware/common", "-Ifirmware/target_mps2_an386",
            "-nostdlib", "-nostartfiles", "-T", os.path.join(BENCH_DIR, "bench.ld"),
            "-o", elf,
            os.path.join(BENCH_DIR, "start.c"),
            os.path.join(BENCH_DIR, "bench.c"),
            data_c,
            "firmware/common/q16.c",
            "firmware/common/protocol.c",
            "firmware/common/layer1_capture.c",
            "firmware/common/layer2_classify.c",
            "firmware/target_mps2_an386/libc_min.c",
            "firmware/target_mps2_an386/uart_cmsdk.c",
            "-lgcc",
        ], check=True)

        nm = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
        ranges: dict[str, tuple[int, int]] = {}
        l1_keys: list[str] = []
        l2_keys: list[str] = []
        for ln in nm.splitlines():
            p = ln.split()
            if len(p) != 4:
                continue
            fn = p[3]
            if fn != "layer1_process_half_awd" and fn.startswith(l1_prefixes):
                s = int(p[0], 16)
                ranges[fn] = (s, s + int(p[1], 16))
                l1_keys.append(fn)
            elif fn.startswith(l2_prefixes):
                s = int(p[0], 16)
                ranges[fn] = (s, s + int(p[1], 16))
                l2_keys.append(fn)

        lo = min(a for a, _ in ranges.values())
        hi = max(b for _, b in ranges.values())
        fd, tp = tempfile.mkstemp(prefix="hp_l1b_", suffix=".log")
        os.close(fd)
        fd2, up = tempfile.mkstemp(prefix="hp_l1b_", suffix=".txt")
        os.close(fd2)
        try:
            subprocess.run([
                "timeout", "60", "qemu-system-arm", "-machine", "mps2-an386", "-cpu", "cortex-m4",
                "-nographic", "-monitor", "none", "-serial", f"file:{up}",
                "-icount", "shift=0,align=off,sleep=off",
                "-kernel", elf, "-semihosting-config", "enable=on,target=native",
                *one_insn, "-d", "exec,nochain", "-dfilter", f"0x{lo:x}..0x{hi - 1:x}", "-D", tp,
            ], check=True)
            with open(tp, "r", encoding="utf-8", errors="replace") as f:
                counts = parse_qemu_exec_lines(f.read().splitlines(), ranges)
            uart = open(up, encoding="utf-8", errors="replace").read().strip()
        finally:
            if os.path.exists(tp):
                os.remove(tp)
            if os.path.exists(up):
                os.remove(up)

        em_m = re.search(r"EMITTED=(\d+)", uart)
        emitted = int(em_m.group(1)) if em_m else 0
        # Include ALL L1 instructions including first-buffer warmup (N4 fix).
        l1_ss = sum(counts.get(k, 0) for k in l1_keys)
        l2_tot = sum(counts.get(k, 0) for k in l2_keys)
        l1_ip = l1_ss / npairs
        l2_ie = (l2_tot / emitted) if emitted > 0 else 0.0
        l1_pct = (l1_ip / 16.0) * 100.0
        l2_pct = ((l2_tot / npairs) / 16.0) * 100.0
        tot_pct = l1_pct + l2_pct
        if l1_ss == 0 or (emitted > 0 and l2_tot == 0):
            print(f"ERROR: zero instructions counted for {name} (l1_ss={l1_ss}, l2_tot={l2_tot}, emitted={emitted})")
            all_ok = False
        if tot_pct >= 100.0:
            all_ok = False
        print(f"{name:<12} {true_ev:>4}/{emitted:<4} {l1_ip:>9.2f} {l2_ie:>10.1f} {l1_pct:>7.1f}% {l2_pct:>7.1f}% {tot_pct:>8.1f}%")
        results.append({
            "stream": name,
            "n_pairs": npairs,
            "true_events": true_ev,
            "emitted_events": emitted,
            "l1_ss_insns": l1_ss,
            "l2_insns": l2_tot,
            "l1_insns_per_pair": round(l1_ip, 3),
            "l2_insns_per_event": round(l2_ie, 2),
            "l1_load_pct_80mhz": round(l1_pct, 2),
            "l2_load_pct_80mhz": round(l2_pct, 2),
            "total_load_pct_80mhz": round(tot_pct, 2),
        })

    out_path = os.path.join("build", "qemu_load_report.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump({"note": "QEMU Thumb-2 executed instruction counts (not silicon DWT cycles)", "results": results}, f, indent=2)
    print(f"Wrote {out_path} (all < 100% @ 80 MHz: {'PASS' if all_ok else 'FAIL'})")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
