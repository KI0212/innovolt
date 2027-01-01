#!/usr/bin/env python3
"""3-way bit-exact parity, telemetry integrity, FreeRTOS stress, and QEMU instruction-count suite.

Checks:
  1. Host C == C++ Model == ARM Cortex-M4 QEMU (mps2-an386) across all summary & index fields
  2. Binary CRC-16/CCITT frame stream emitted by QEMU (HPF:<hex>):
       - CRC-16/CCITT-FALSE & monotonic seq_no on every frame
       - HP_MSG_HISTOGRAM reconstruction (128-bin RBC + 64-bin PLT) bit-exact vs Host C JSON
       - HP_MSG_SUMMARY matches ASCII summary & Host C JSON
       - HP_MSG_LOG_DIGEST rolling FNV-1a 32-bit digest matches exact recomputed wire bytes
  3. Boot BIST (bist_ok == 1), NVIC IRQ0 FromISR wakeup, and low-power WFI idle hook (idle_wfi > 0)
  4. Real preemptive FreeRTOS stall & burst stress tests:
       - HP_TEST_STALL_L2 (shared parity stream): l1_drop == 0, max_ring_depth > 1, exact parity
       - HP_TEST_STALL_L3 (shared parity stream): l1_drop == 0, l3_peak_flagged > 0, exact parity
       - HP_TEST_STALL_L3 (overflow stream): l1_drop == 0, l2_telem_drop > 0, HP_FLG_L3_DROP set
       - HP_TEST_BURST (100 halves x 3 dense pulses ≈ 29.3k ev/s): l1_drop == 0
  5. Real QEMU instruction counting (-d in_asm,exec,nochain) for layer2_classify_event
     and layer1_process_half on BOTH standard parity ELF (with BIST upper bound) and
     HP_SKIP_BIST ELF (exact non-BIST executed instructions), verifying 18-field parity
     on both builds
"""

from __future__ import annotations

import array
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile

SAMPLE_PAIRS = 10 * 512  # 10 DMA half-buffers (5,120 pairs = 20 KB .rodata Flash, 0 extra SRAM)

HP_FRAME_SYNC0 = 0xA5
HP_FRAME_SYNC1 = 0x5A
HP_PROTO_VERSION = 0x01
HP_MSG_SUMMARY = 0x01
HP_MSG_FLAGGED = 0x02
HP_MSG_HISTOGRAM = 0x03
HP_MSG_LOG_DIGEST = 0x04
HP_HIST_KIND_RBC = 0
HP_HIST_KIND_PLT = 1
HP_RBC_HIST_BINS = 128
HP_PLT_HIST_BINS = 64
HP_FLG_L3_DROP = 1 << 15
HP_FNV1A_INIT = 2166136261
HP_FNV1A_PRIME = 16777619

STATS_FMT = "<12I5i7IiI"
STATS_FIELDS = (
    "rbc_count",
    "plt_count",
    "rbc_count_corrected",
    "plt_count_corrected",
    "coincident_count",
    "off_axis_count",
    "unknown_count",
    "noise_count",
    "sat_count",
    "bubble_count",
    "total_events",
    "active_flags",
    "mcv_fl_q16",
    "rdw_pct_q16",
    "mpv_fl_q16",
    "coinc_loss_pct_q16",
    "weff_ema_us_q16",
    "l1_drop_cnt",
    "l1_overrun_cnt",
    "l2_telem_drop_cnt",
    "samples_processed",
    "max_classify_cycles",
    "sum_classify_cycles",
    "classify_calls",
    "inv_gain_fl_per_cnt_q16",
    "log_digest",
)

FT_DIR = "third_party/FreeRTOS-Kernel"
TARGET_SRCS = [
    "firmware/common/q16.c",
    "firmware/common/protocol.c",
    "firmware/common/layer1_capture.c",
    "firmware/common/layer2_classify.c",
    "firmware/common/layer3_telemetry.c",
    "firmware/common/selftest.c",
    "firmware/target_mps2_an386/startup_mps2.c",
    "firmware/target_mps2_an386/freertos_hooks.c",
    "firmware/target_mps2_an386/uart_cmsdk.c",
    "firmware/target_mps2_an386/libc_min.c",
    "firmware/target_mps2_an386/main_target.c",
    f"{FT_DIR}/list.c",
    f"{FT_DIR}/queue.c",
    f"{FT_DIR}/tasks.c",
    f"{FT_DIR}/portable/GCC/ARM_CM3/port.c",
]


def clamp_adc(v: int) -> int:
    return 0 if v < 0 else (4095 if v > 4095 else v)


def build_shared_stream() -> array.array:
    ch1 = [256.0] * SAMPLE_PAIRS
    ch2 = [256.0] * SAMPLE_PAIRS
    rng = 0x51F15EED

    def noise() -> int:
        nonlocal rng
        rng = (rng * 1664525 + 1013904223) & 0xFFFFFFFF
        return ((rng >> 28) & 0x7) - 3

    def stamp_gauss(center: float, amp1: float, amp2: float, fwhm_us: float) -> None:
        sig = (fwhm_us / 2.35482) / 0.2
        left = max(0, int(center - 3.6 * sig))
        right = min(SAMPLE_PAIRS - 1, int(center + 3.6 * sig))
        inv = -0.5 / (sig * sig)
        for i in range(left, right + 1):
            w = math.exp((i - center) ** 2 * inv)
            ch1[i] += amp1 * w
            ch2[i] += amp2 * w

    # Half 0: quiet settling baseline (samples 0..511)
    # Half 1: normal RBC (90 fL) + normal PLT (10 fL)
    stamp_gauss(512 + 150, 900.0, 765.0, 12.0)
    stamp_gauss(512 + 390, 100.0, 32.0, 7.5)
    # Half 2: overlap RBC frag (26 fL, k=0.82) + giant PLT (26 fL, k=0.30)
    stamp_gauss(1024 + 150, 260.0, 213.0, 9.5)
    stamp_gauss(1024 + 380, 260.0, 78.0, 10.0)
    # Half 3: ambiguous overlap cell (26 fL, k=0.54 -> UNKNOWN with low confidence)
    stamp_gauss(1536 + 220, 260.0, 140.4, 9.5)
    # Half 4: off-axis M-shaped bimodal RBC (~40% central dip)
    stamp_gauss(2048 + 185, 780.0, 624.0, 11.0)
    stamp_gauss(2048 + 265, 750.0, 600.0, 11.0)
    # Half 5: coincident tall doublet (> 145 fL)
    stamp_gauss(2560 + 220, 920.0, 780.0, 12.0)
    stamp_gauss(2560 + 250, 880.0, 740.0, 12.0)
    # Half 6: normal RBC + normal PLT
    stamp_gauss(3072 + 160, 860.0, 731.0, 11.5)
    stamp_gauss(3072 + 390, 85.0, 27.0, 7.0)
    # Half 7: microcytic RBC (68 fL) + normal PLT (12 fL)
    stamp_gauss(3584 + 160, 680.0, 558.0, 11.0)
    stamp_gauss(3584 + 390, 120.0, 38.0, 7.5)
    # Half 8: off-axis M-shaped bimodal RBC
    stamp_gauss(4096 + 185, 810.0, 648.0, 11.5)
    stamp_gauss(4096 + 268, 780.0, 624.0, 11.5)
    # Half 9: normal RBC + trailing settling quiet zone
    stamp_gauss(4608 + 150, 940.0, 799.0, 12.0)

    out = array.array("H", [0]) * (2 * SAMPLE_PAIRS)
    for i in range(SAMPLE_PAIRS):
        out[2 * i] = clamp_adc(int(round(ch1[i])) + noise())
        out[2 * i + 1] = clamp_adc(int(round(ch2[i])) + noise())
    return out


def write_header_and_bin(samples: array.array, bin_path: str, hdr_path: str) -> None:
    os.makedirs(os.path.dirname(bin_path), exist_ok=True)
    with open(bin_path, "wb") as f:
        samples.tofile(f)
    lines = [
        "/* Auto-generated by tools/run_qemu_parity.py — shared 3-way parity vector. */",
        "#ifndef HEMOPULSE_DEMO_STREAM_H",
        "#define HEMOPULSE_DEMO_STREAM_H",
        "#include \"layer1_capture.h\"",
        f"#define HP_DEMO_STREAM_HALVES {SAMPLE_PAIRS // 512}u",
        f"static const AdcSamplePair HP_DEMO_STREAM[{SAMPLE_PAIRS}] = {{",
    ]
    for i in range(0, SAMPLE_PAIRS, 8):
        chunk = ", ".join(
            f"{{{samples[2*j]}u,{samples[2*j+1]}u}}" for j in range(i, min(i + 8, SAMPLE_PAIRS))
        )
        lines.append(f"    {chunk},")
    lines.extend(["};", "#endif", ""])
    with open(hdr_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def fnv1a_update(h: int, data: bytes) -> int:
    for byte in data:
        h ^= byte
        h = (h * HP_FNV1A_PRIME) & 0xFFFFFFFF
    return h


def parse_qemu_kv(text: str) -> dict[str, int]:
    kv: dict[str, int] = {}
    for m in re.finditer(r"([a-z0-9_]+)=(-?\d+)", text):
        kv[m.group(1)] = int(m.group(2))
    return kv


def extract_and_verify_frames(stdout_text: str) -> tuple[bool, dict]:
    """Extract HPF:<hex> wire bytes between HP_FRAMES_BEGIN / HP_FRAMES_END and verify."""
    lines = stdout_text.splitlines()
    in_frames = False
    saw_begin = False
    saw_end = False
    raw = bytearray()
    for line in lines:
        s = line.strip()
        if s == "HP_FRAMES_BEGIN":
            in_frames = True
            saw_begin = True
            continue
        if s == "HP_FRAMES_END":
            in_frames = False
            saw_end = True
            continue
        if in_frames and s.startswith("HPF:"):
            raw.extend(bytes.fromhex(s[4:]))

    info: dict = {
        "frame_count": 0,
        "flagged_count": 0,
        "hist_chunks": 0,
        "summary_frames": 0,
        "digest_frames": 0,
        "rbc_hist": [0] * HP_RBC_HIST_BINS,
        "plt_hist": [0] * HP_PLT_HIST_BINS,
        "rbc_bins_seen": set(),
        "plt_bins_seen": set(),
        "summary": None,
        "digest": None,
        "wire_bytes": len(raw),
    }

    if not (saw_begin and saw_end and len(raw) > 0):
        print("  FAIL: Missing HP_FRAMES_BEGIN / HP_FRAMES_END or empty frame stream.")
        return False, info

    ok = True
    pos = 0
    expected_seq = 0
    rolling_fnv = HP_FNV1A_INIT
    last_seq = 0
    frames_before_digest = 0
    digest_checked = False

    while pos < len(raw):
        if pos + 10 > len(raw):
            print(f"  FAIL: Truncated frame header at offset {pos}.")
            ok = False
            break
        if raw[pos] != HP_FRAME_SYNC0 or raw[pos + 1] != HP_FRAME_SYNC1:
            print(f"  FAIL: Bad sync bytes at offset {pos}: {raw[pos]:02X} {raw[pos+1]:02X}")
            ok = False
            break
        ver, msg_type, seq_no, plen = struct.unpack_from("<BBHH", raw, pos + 2)
        total = 8 + plen + 2
        if pos + total > len(raw):
            print(f"  FAIL: Truncated frame payload at offset {pos} (need {total}).")
            ok = False
            break
        wire = bytes(raw[pos : pos + total])
        crc_got = struct.unpack_from("<H", wire, 8 + plen)[0]
        crc_exp = crc16_ccitt(wire[2 : 8 + plen])
        if ver != HP_PROTO_VERSION:
            print(f"  FAIL: Bad protocol version {ver} in seq={seq_no}.")
            ok = False
        if crc_got != crc_exp:
            print(f"  FAIL: CRC-16 mismatch in seq={seq_no} (got=0x{crc_got:04X}, exp=0x{crc_exp:04X}).")
            ok = False
        if seq_no != (expected_seq & 0xFFFF):
            print(f"  FAIL: Non-monotonic seq_no (got={seq_no}, exp={expected_seq & 0xFFFF}).")
            ok = False
        expected_seq += 1
        last_seq = seq_no

        payload = wire[8 : 8 + plen]
        if msg_type == HP_MSG_FLAGGED:
            if plen != 24:
                print(f"  FAIL: Bad FLAGGED payload length {plen} (expected 24).")
                ok = False
            info["flagged_count"] += 1
        elif msg_type == HP_MSG_HISTOGRAM:
            if plen != 132:
                print(f"  FAIL: Bad HISTOGRAM payload length {plen} (expected 132).")
                ok = False
            else:
                kind, bin_off, bin_cnt, total_bins = struct.unpack_from("<BBBB", payload, 0)
                bins = struct.unpack_from("<32I", payload, 4)
                if kind == HP_HIST_KIND_RBC and total_bins == HP_RBC_HIST_BINS:
                    for i in range(bin_cnt):
                        info["rbc_hist"][bin_off + i] = bins[i]
                        info["rbc_bins_seen"].add(bin_off + i)
                elif kind == HP_HIST_KIND_PLT and total_bins == HP_PLT_HIST_BINS:
                    for i in range(bin_cnt):
                        info["plt_hist"][bin_off + i] = bins[i]
                        info["plt_bins_seen"].add(bin_off + i)
                else:
                    print(f"  FAIL: Invalid HISTOGRAM chunk kind={kind} total_bins={total_bins}.")
                    ok = False
                info["hist_chunks"] += 1
        elif msg_type == HP_MSG_SUMMARY:
            if plen != struct.calcsize(STATS_FMT):
                print(f"  FAIL: Bad SUMMARY payload length {plen} (expected {struct.calcsize(STATS_FMT)}).")
                ok = False
            else:
                vals = struct.unpack(STATS_FMT, payload)
                info["summary"] = dict(zip(STATS_FIELDS, vals))
                info["summary_frames"] += 1
        elif msg_type == HP_MSG_LOG_DIGEST:
            if plen != 12:
                print(f"  FAIL: Bad LOG_DIGEST payload length {plen} (expected 12).")
                ok = False
            else:
                f_cnt, r_fnv, d_last_seq, _reserved = struct.unpack("<IIHH", payload)
                info["digest"] = {
                    "frame_count": f_cnt,
                    "rolling_fnv1a": r_fnv,
                    "last_seq_no": d_last_seq,
                }
                # Check rolling digest over exact wire bytes preceding this LOG_DIGEST frame.
                if r_fnv != rolling_fnv or f_cnt != frames_before_digest:
                    print(
                        f"  FAIL: LOG_DIGEST mismatch: got(cnt={f_cnt}, fnv=0x{r_fnv:08X}, last_seq={d_last_seq}) "
                        f"vs exp(cnt={frames_before_digest}, fnv=0x{rolling_fnv:08X}, last_seq={(seq_no - 1) & 0xFFFF})"
                    )
                    ok = False
                else:
                    digest_checked = True
                info["digest_frames"] += 1
        else:
            print(f"  FAIL: Unknown msg_type=0x{msg_type:02X} in seq={seq_no}.")
            ok = False

        if msg_type != HP_MSG_LOG_DIGEST:
            rolling_fnv = fnv1a_update(rolling_fnv, wire)
            frames_before_digest += 1
        info["frame_count"] += 1
        pos += total

    if info["hist_chunks"] != 6 or len(info["rbc_bins_seen"]) != HP_RBC_HIST_BINS or len(info["plt_bins_seen"]) != HP_PLT_HIST_BINS:
        print(
            f"  FAIL: Incomplete histogram chunks (chunks={info['hist_chunks']}, "
            f"rbc_bins={len(info['rbc_bins_seen'])}, plt_bins={len(info['plt_bins_seen'])})."
        )
        ok = False
    if info["summary_frames"] != 1:
        print(f"  FAIL: Expected 1 SUMMARY frame, got {info['summary_frames']}.")
        ok = False
    if info["digest_frames"] != 1 or not digest_checked:
        print(f"  FAIL: LOG_DIGEST missing or invalid (count={info['digest_frames']}).")
        ok = False

    if ok:
        print(
            f"  PASS: {info['frame_count']} frames ({info['wire_bytes']} B) verified "
            f"(CRC-16/CCITT + seq_no 0..{last_seq} + FNV-1a=0x{rolling_fnv:08X}; "
            f"flagged={info['flagged_count']}, hist_chunks={info['hist_chunks']}, "
            f"summary={info['summary_frames']}, digest={info['digest_frames']})."
        )
    return ok, info


def compile_target_elf(elf_path: str, extra_defs: list[str]) -> None:
    cmd_cc = [
        "arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
        "-ffreestanding", "-fno-builtin", "-fdata-sections", "-ffunction-sections",
        "-fno-common", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        "-std=c11", "-Wfloat-conversion", "-Wdouble-promotion", "-Wstrict-prototypes",
        *extra_defs,
        "-Ibuild", "-Ifirmware/common", "-Ifirmware/target_mps2_an386",
        f"-I{FT_DIR}/include", f"-I{FT_DIR}/portable/GCC/ARM_CM3",
        "-nostdlib", "-nostartfiles", "-T", "firmware/target_mps2_an386/mps2_an386.ld",
        "-Wl,--gc-sections", "-o", elf_path, *TARGET_SRCS, "-lgcc",
    ]
    subprocess.run(cmd_cc, check=True)


def run_qemu_elf(elf_path: str, timeout_s: int = 20, extra_args: list[str] | None = None) -> str:
    fd, uart_path = tempfile.mkstemp(prefix="hp_qemu_uart_", suffix=".txt")
    os.close(fd)
    try:
        cmd = [
            "timeout", str(timeout_s), "qemu-system-arm",
            "-machine", "mps2-an386", "-cpu", "cortex-m4",
            "-nographic", "-monitor", "none", "-serial", f"file:{uart_path}",
            "-icount", "shift=0,align=off,sleep=off",
            "-kernel", elf_path, "-semihosting-config", "enable=on,target=native",
        ]
        if extra_args:
            cmd.extend(extra_args)
        subprocess.run(cmd, capture_output=True, text=True, check=True)
        with open(uart_path, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    finally:
        if os.path.exists(uart_path):
            os.remove(uart_path)


ASM_LINE_RE = re.compile(
    r"^\s*(?:OBJD-T:\s*)?0x([0-9a-f]+):\s+[0-9a-f]{4}(?:\s?[0-9a-f]{4})?\s+",
    re.IGNORECASE,
)
# Handles QEMU 8.x ([cs_base/pc/flags]), QEMU 9-11+ ([cflags/pc/flags/cs]), and optional 0x.
TRACE_LINE_RE = re.compile(
    r"^Trace\s+\d+:\s+(?:0x)?[0-9a-f]+\s+\[(?:0x)?[0-9a-f]+/(?:0x)?([0-9a-f]+)(?:/|\])",
    re.IGNORECASE,
)


def detect_one_insn_flag() -> list[str]:
    """Return QEMU flag that forces 1 instruction per translation block (zero disassembler needed)."""
    for flags in (["-accel", "tcg,one-insn-per-tb=on"], ["-singlestep"]):
        p = subprocess.run(
            ["qemu-system-arm", *flags, "-machine", "mps2-an386", "-help"],
            capture_output=True, text=True,
        )
        if p.returncode == 0:
            return flags
    raise RuntimeError("QEMU supports neither -accel tcg,one-insn-per-tb=on nor -singlestep")


def parse_qemu_exec_lines(lines: list[str], ranges: dict[str, tuple[int, int]]) -> dict[str, int]:
    """Count executed instructions from QEMU -d exec,nochain with one-insn-per-tb enabled.

    Does NOT depend on QEMU emitting disassembly (works on Ubuntu's QEMU 8.2.2 as well as 11.x).
    """
    insns_by_fn = {fn: 0 for fn in ranges}
    items = list(ranges.items())
    for line in lines:
        tm = TRACE_LINE_RE.match(line)
        if not tm:
            continue
        pc = int(tm.group(1), 16)
        for fn, (s_addr, e_addr) in items:
            if s_addr <= pc < e_addr:
                insns_by_fn[fn] += 1
                break
    return insns_by_fn


def parse_qemu_trace_lines(lines: list[str], ranges: dict[str, tuple[int, int]]) -> dict[str, int]:
    """Parse QEMU -d in_asm,exec,nochain log lines across QEMU 8.2+ and 11.x formats."""
    insns_by_fn = {fn: 0 for fn in ranges}
    tb_counts: dict[int, dict[str, int]] = {}
    in_asm_block = False
    cur_tb_pc: int | None = None
    cur_fn_hits: dict[str, int] = {}

    for line in lines:
        if line.startswith("IN:"):
            if cur_tb_pc is not None and cur_fn_hits:
                tb_counts[cur_tb_pc] = cur_fn_hits
            in_asm_block = True
            cur_tb_pc = None
            cur_fn_hits = {}
            continue
        if in_asm_block:
            am = ASM_LINE_RE.match(line)
            if am:
                addr = int(am.group(1), 16)
                if cur_tb_pc is None:
                    cur_tb_pc = addr
                for fn, (s_addr, e_addr) in ranges.items():
                    if s_addr <= addr < e_addr:
                        cur_fn_hits[fn] = cur_fn_hits.get(fn, 0) + 1
                continue
            if cur_tb_pc is not None and cur_fn_hits:
                tb_counts[cur_tb_pc] = cur_fn_hits
            in_asm_block = False
            cur_tb_pc = None
            cur_fn_hits = {}
        tm = TRACE_LINE_RE.match(line)
        if tm:
            pc = int(tm.group(1), 16)
            hits = tb_counts.get(pc)
            if hits:
                for fn, cnt in hits.items():
                    insns_by_fn[fn] += cnt
    return insns_by_fn


def self_test_trace_parser() -> bool:
    """Verify exec-only (no disassembler) and in_asm+exec parsers on QEMU 8.2.2 and 11.x formats."""
    ranges = {"layer2_classify_event": (0x1000, 0x1100)}
    q82_exec = [
        "Trace 0: 0x7f1234 [00000000/00001000/00000110]",
        "Trace 0: 0x7f1238 [00000000/00001004/00000110]",
    ]
    q11_exec = [
        "Trace 0: 0x7ddeef1e9300 [00800408/0000000000001000/00000110/ff022200] layer2_classify_event",
        "Trace 0: 0x7ddeef1e9340 [00800408/0000000000001004/00000110/ff022200] layer2_classify_event",
    ]
    q82 = [
        "IN: layer2_classify_event",
        "0x00001000:  e92d4ff0  push.w {r4-fp, lr}",
        "0x00001004:  b08b      sub    sp, #0x2c",
        "",
        "Trace 0: 0x7f1234 [00000000/00001000/00000110]",
    ]
    q11 = [
        "IN: layer2_classify_event",
        "0x00001000:  e92d 4ff0  push.w {r4-fp, lr}",
        "0x00001004:  b08b       sub    sp, #0x2c",
        "",
        "Trace 0: 0x7ddeef1e9300 [00800408/0000000000001000/00000110/ff022200] layer2_classify_event",
    ]
    e8 = parse_qemu_exec_lines(q82_exec, ranges)["layer2_classify_event"]
    e11 = parse_qemu_exec_lines(q11_exec, ranges)["layer2_classify_event"]
    r8 = parse_qemu_trace_lines(q82, ranges)["layer2_classify_event"]
    r11 = parse_qemu_trace_lines(q11, ranges)["layer2_classify_event"]
    return e8 == 2 and e11 == 2 and r8 == 2 and r11 == 2


def count_qemu_instructions(
    elf_path: str,
    total_events: int,
    samples_processed: int,
    label: str = "with_bist",
) -> tuple[dict[str, int], bool]:
    """Run QEMU with one-insn-per-tb and -d exec,nochain (no disassembler required) and count
    executed Thumb-2 instructions within layer2_classify_event and all Layer 1 capture functions."""
    nm_out = subprocess.run(
        ["arm-none-eabi-nm", "-S", elf_path], capture_output=True, text=True, check=True
    ).stdout
    l1_prefixes = ("layer1_process_half", "process_half_", "warmup_blk4", "consume_active_",
                   "try_open_", "update_health_", "update_extrema", "emit_event")
    ranges: dict[str, tuple[int, int]] = {}
    l1_keys: list[str] = []
    for line in nm_out.splitlines():
        parts = line.split()
        if len(parts) != 4:
            continue
        name = parts[3]
        if name == "layer2_classify_event":
            start = int(parts[0], 16)
            ranges[name] = (start, start + int(parts[1], 16))
        elif name != "layer1_process_half_awd" and name.startswith(l1_prefixes):
            start = int(parts[0], 16)
            ranges[name] = (start, start + int(parts[1], 16))
            l1_keys.append(name)

    fd, trace_path = tempfile.mkstemp(prefix=f"hp_qemu_trace_{label}_", suffix=".log")
    os.close(fd)

    lo_addr = min(s for s, _ in ranges.values())
    hi_addr = max(e for _, e in ranges.values())
    dfilter = f"0x{lo_addr:x}..0x{hi_addr - 1:x}"
    one_insn = detect_one_insn_flag()
    try:
        run_qemu_elf(
            elf_path,
            timeout_s=60,
            extra_args=[*one_insn, "-d", "exec,nochain", "-dfilter", dfilter, "-D", trace_path],
        )
        with open(trace_path, "r", encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
        raw_counts = parse_qemu_exec_lines(lines, ranges)
        if sum(raw_counts.values()) == 0:
            # Diagnostic preview so any future QEMU trace-format change is obvious immediately.
            print(f"  WARN: 0 instructions matched in {label}; sample log lines:")
            for s in lines[:12]:
                print(f"    {s}")
    finally:
        if os.path.exists(trace_path):
            os.remove(trace_path)

    l2_tot = raw_counts.get("layer2_classify_event", 0)
    l1_tot = sum(raw_counts.get(k, 0) for k in l1_keys)
    insns_by_fn = {"layer2_classify_event": l2_tot, "layer1_process_half": l1_tot}

    is_exact = label == "nobist"
    qual = "exact non-BIST" if is_exact else "upper bound incl. boot BIST"
    avg_lbl = "avg" if is_exact else "upper_bound_avg"
    print(f"\n=== QEMU Executed Instruction Count [{label}] ({' '.join(one_insn)} -d exec,nochain -dfilter) ===")
    if total_events > 0:
        print(
            f"  layer2_classify_event: total={l2_tot} insns, "
            f"{avg_lbl}={l2_tot / total_events:.1f} insns/pulse ({total_events} parity pulses; {qual})"
        )
    else:
        print(f"  layer2_classify_event: total={l2_tot} insns ({qual})")
    if samples_processed > 0:
        print(
            f"  layer1_total_capture:  total={l1_tot} insns, "
            f"{avg_lbl}={l1_tot / samples_processed:.1f} insns/sample-pair ({samples_processed} parity pairs; {qual})"
        )
    else:
        print(f"  layer1_total_capture:  total={l1_tot} insns ({qual})")
    return insns_by_fn, (l2_tot > 0 and l1_tot > 0)


def check_three_way(h: dict, m: dict, q: dict[str, int], label: str) -> bool:
    pairs = [
        ("samples_processed", "samples"),
        ("total_events", "total_events"),
        ("rbc_count", "rbc"),
        ("plt_count", "plt"),
        ("rbc_count_corrected", "rbc_corr"),
        ("plt_count_corrected", "plt_corr"),
        ("coincident_count", "coinc"),
        ("off_axis_count", "off_axis"),
        ("unknown_count", "unknown"),
        ("noise_count", "noise"),
        ("sat_count", "sat"),
        ("bubble_count", "bubble"),
        ("active_flags", "flags"),
        ("mcv_fl_q16", "mcv_q16"),
        ("rdw_pct_q16", "rdw_q16"),
        ("mpv_fl_q16", "mpv_q16"),
        ("coinc_loss_pct_q16", "coinc_loss_q16"),
        ("weff_ema_us_q16", "weff_ema_q16"),
    ]
    ok = True
    print(f"\n=== 3-Way Parity Check: {label} ===")
    for jk, qk in pairs:
        hv = h.get(jk)
        mv = m.get(jk)
        qv = q.get(qk)
        match = (hv is not None and mv is not None and qv is not None and hv == mv == qv)
        print(f"  {jk:<22} host={str(hv):<10} cpp={str(mv):<10} qemu={str(qv):<10} {'OK' if match else 'FAIL'}")
        if not match:
            ok = False
    if q.get("l1_drop", 1) != 0:
        print(f"  FAIL: QEMU l1_drop={q.get('l1_drop')} != 0")
        ok = False
    return ok


def main() -> int:
    bin_path = os.path.join("build", "qemu_parity.bin")
    hdr_path = os.path.join("build", "demo_stream.h")
    host_json = os.path.join("build", "parity_host.json")
    cpp_json = os.path.join("build", "parity_cpp.json")
    elf_parity = os.path.join("build", "hemopulse_mps2_parity.elf")
    elf_nobist = os.path.join("build", "hemopulse_mps2_nobist.elf")
    elf_stall_l2 = os.path.join("build", "hemopulse_mps2_stall_l2.elf")
    elf_stall_l3_par = os.path.join("build", "hemopulse_mps2_stall_l3_parity.elf")
    elf_stall_l3_ovf = os.path.join("build", "hemopulse_mps2_stall_l3_ovf.elf")
    elf_burst = os.path.join("build", "hemopulse_mps2_burst.elf")

    samples = build_shared_stream()
    write_header_and_bin(samples, bin_path, hdr_path)

    # 1. Run Host C and C++ Model
    subprocess.run(["build/hemopulse_host", "--in", bin_path, "--out", host_json], check=True)
    subprocess.run(["build/hemopulse_model", "--in", bin_path, "--out", cpp_json], check=True)
    with open(host_json, encoding="utf-8") as f:
        h = json.load(f)
    with open(cpp_json, encoding="utf-8") as f:
        m = json.load(f)

    # 2. Build & audit main parity ELF (includes selftest.c)
    compile_target_elf(elf_parity, ["-DHP_USE_SHARED_STREAM"])
    subprocess.run([sys.executable, "tools/audit_elf.py", elf_parity], check=True)

    # 3. Run parity ELF on QEMU MPS2-AN386
    stdout_par = run_qemu_elf(elf_parity)
    print("\n=== QEMU Parity Output (frames elided) ===")
    for line in stdout_par.splitlines():
        if not line.startswith("HPF:"):
            print(line)
    q = parse_qemu_kv(stdout_par)

    ok = check_three_way(h, m, q, "Host C vs C++ Model vs QEMU Cortex-M4")

    # 4. Boot BIST, NVIC IRQ0, and WFI Idle Hook checks
    print("\n=== Target Runtime Checks ===")
    checks = [
        ("bist_ok == 1", q.get("bist_ok") == 1, f"bist_ok={q.get('bist_ok')}, bist_mask={q.get('bist_mask')}"),
        ("idle_wfi > 0", q.get("idle_wfi", 0) > 0, f"idle_wfi={q.get('idle_wfi')}"),
        (
            f"dma_irq_cnt == {SAMPLE_PAIRS // 512}",
            q.get("dma_irq_cnt") == SAMPLE_PAIRS // 512,
            f"dma_irq_cnt={q.get('dma_irq_cnt')}",
        ),
        ("dma_irq_ipsr == 16", q.get("dma_irq_ipsr") == 16, f"dma_irq_ipsr={q.get('dma_irq_ipsr')}"),
    ]
    for label, cond, detail in checks:
        print(f"  {label:<24} {'OK' if cond else 'FAIL'}  ({detail})")
        if not cond:
            ok = False

    # 5. Decode and verify binary CRC-16 frames + histograms + summary + FNV-1a digest
    print("\n=== Binary UART Frame Stream Verification ===")
    frames_ok, finfo = extract_and_verify_frames(stdout_par)
    if not frames_ok:
        ok = False

    if finfo["summary"] is not None:
        s_map = [
            ("samples_processed", "samples"),
            ("total_events", "total_events"),
            ("rbc_count", "rbc"),
            ("plt_count", "plt"),
            ("rbc_count_corrected", "rbc_corr"),
            ("plt_count_corrected", "plt_corr"),
            ("coincident_count", "coinc"),
            ("off_axis_count", "off_axis"),
            ("unknown_count", "unknown"),
            ("noise_count", "noise"),
            ("sat_count", "sat"),
            ("bubble_count", "bubble"),
            ("active_flags", "flags"),
            ("mcv_fl_q16", "mcv_q16"),
            ("rdw_pct_q16", "rdw_q16"),
            ("mpv_fl_q16", "mpv_q16"),
            ("coinc_loss_pct_q16", "coinc_loss_q16"),
            ("weff_ema_us_q16", "weff_ema_q16"),
            ("inv_gain_fl_per_cnt_q16", "inv_gain_q16"),
            ("log_digest", "log_digest"),
        ]
        sum_ok = True
        for sk, qk in s_map:
            if finfo["summary"][sk] != q.get(qk):
                print(f"  FAIL: SUMMARY frame {sk}={finfo['summary'][sk]} != ASCII {qk}={q.get(qk)}")
                sum_ok = False
        print(f"  SUMMARY frame == ASCII output: {'OK' if sum_ok else 'FAIL'}")
        if not sum_ok:
            ok = False

    if "rbc_hist" in h and "plt_hist" in h:
        rbc_ok = finfo["rbc_hist"] == h["rbc_hist"]
        plt_ok = finfo["plt_hist"] == h["plt_hist"]
        print(f"  Histogram bit-exact vs Host C: RBC={'OK' if rbc_ok else 'FAIL'}, PLT={'OK' if plt_ok else 'FAIL'}")
        if not (rbc_ok and plt_ok):
            ok = False
    else:
        print("  NOTE: Host C JSON lacks rbc_hist/plt_hist; skipped JSON histogram comparison.")

    # 6. Preemptive FreeRTOS L2-stall (parity stream)
    print("\n=== QEMU FreeRTOS Stress Tests ===")
    compile_target_elf(elf_stall_l2, ["-DHP_USE_SHARED_STREAM", "-DHP_TEST_STALL_L2"])
    q_l2 = parse_qemu_kv(run_qemu_elf(elf_stall_l2))
    l2_ok = check_three_way(h, m, q_l2, "HP_TEST_STALL_L2")
    l2_depth_ok = q_l2.get("max_ring_depth", 0) > 1
    print(f"  STALL_L2 max_ring_depth={q_l2.get('max_ring_depth')} ({'OK' if l2_depth_ok else 'FAIL'}), "
          f"l1_drop={q_l2.get('l1_drop')}")
    if not (l2_ok and l2_depth_ok):
        ok = False

    # 7. Preemptive FreeRTOS L3-stall (parity stream)
    compile_target_elf(elf_stall_l3_par, ["-DHP_USE_SHARED_STREAM", "-DHP_TEST_STALL_L3"])
    q_l3p = parse_qemu_kv(run_qemu_elf(elf_stall_l3_par))
    l3p_ok = check_three_way(h, m, q_l3p, "HP_TEST_STALL_L3 (Parity)")
    l3p_q_ok = q_l3p.get("l3_peak_flagged", 0) > 0
    print(f"  STALL_L3_PARITY l3_peak_flagged={q_l3p.get('l3_peak_flagged')} ({'OK' if l3p_q_ok else 'FAIL'}), "
          f"l1_drop={q_l3p.get('l1_drop')}")
    if not (l3p_ok and l3p_q_ok):
        ok = False

    # 8. Preemptive FreeRTOS L3-stall overflow (90 halves, >64 flagged events)
    compile_target_elf(elf_stall_l3_ovf, ["-DHP_TEST_STALL_L3"])
    q_l3o = parse_qemu_kv(run_qemu_elf(elf_stall_l3_ovf, timeout_s=30))
    l3o_ok = (
        q_l3o.get("l1_drop", 1) == 0
        and q_l3o.get("l2_telem_drop", 0) > 0
        and (q_l3o.get("flags", 0) & HP_FLG_L3_DROP) != 0
    )
    print(
        f"  STALL_L3_OVERFLOW l1_drop={q_l3o.get('l1_drop')} "
        f"l2_telem_drop={q_l3o.get('l2_telem_drop')} "
        f"HP_FLG_L3_DROP={'SET' if (q_l3o.get('flags', 0) & HP_FLG_L3_DROP) else 'CLEAR'} "
        f"({'OK' if l3o_ok else 'FAIL'})"
    )
    if not l3o_ok:
        ok = False

    # 9. Burst test (100 half-buffers x 3 dense pulses ≈ 29.3k ev/s equivalent)
    compile_target_elf(elf_burst, ["-DHP_TEST_BURST"])
    q_burst = parse_qemu_kv(run_qemu_elf(elf_burst, timeout_s=30))
    burst_ok = q_burst.get("l1_drop", 1) == 0 and q_burst.get("total_events", 0) >= 200
    print(
        f"  BURST_100HALVES events={q_burst.get('total_events')} "
        f"max_ring_depth={q_burst.get('max_ring_depth')} "
        f"l1_drop={q_burst.get('l1_drop')} ({'OK' if burst_ok else 'FAIL'})"
    )
    if not burst_ok:
        ok = False

    # 10. Build HP_SKIP_BIST measurement ELF and verify 18-field parity
    compile_target_elf(elf_nobist, ["-DHP_USE_SHARED_STREAM", "-DHP_SKIP_BIST"])
    q_nobist = parse_qemu_kv(run_qemu_elf(elf_nobist))
    nobist_ok = check_three_way(h, m, q_nobist, "HP_SKIP_BIST (Measurement Parity)")
    nobist_bist_ok = q_nobist.get("bist_ok") == 1
    print(f"  HP_SKIP_BIST bist_ok={q_nobist.get('bist_ok')} bist_mask={q_nobist.get('bist_mask')} "
          f"({'OK' if nobist_bist_ok else 'FAIL'})")
    if not (nobist_ok and nobist_bist_ok):
        ok = False

    # 11. Real QEMU instruction counting (with_bist upper bound vs exact non-BIST)
    if not self_test_trace_parser():
        print("  FAIL: QEMU trace parser self-test failed (8.2.2 / 11.x formats).")
        ok = False
    insns_bist, ic_bist_ok = count_qemu_instructions(
        elf_parity, q.get("total_events", 0), q.get("samples", 0), label="with_bist"
    )
    insns_nobist, ic_nobist_ok = count_qemu_instructions(
        elf_nobist, q_nobist.get("total_events", 0), q_nobist.get("samples", 0), label="nobist"
    )
    if not (ic_bist_ok and ic_nobist_ok):
        print("  FAIL: QEMU instruction trace produced 0 counts.")
        ok = False
    else:
        ev_n = q_nobist.get("total_events", 0)
        sp_n = q_nobist.get("samples", 0)
        l2_bist = insns_bist.get("layer2_classify_event", 0)
        l2_no = insns_nobist.get("layer2_classify_event", 0)
        l1_bist = insns_bist.get("layer1_process_half", 0)
        l1_no = insns_nobist.get("layer1_process_half", 0)
        print("\n=== QEMU Instruction Count Delta (with_bist - nobist = BIST overhead) ===")
        l2_diff = l2_bist - l2_no
        l1_diff = l1_bist - l1_no
        if ev_n > 0:
            print(
                f"  layer2_classify_event: nobist={l2_no} ({l2_no / ev_n:.1f}/pulse)  "
                f"with_bist={l2_bist} ({l2_bist / ev_n:.1f}/pulse)  "
                f"delta={l2_diff:+d} ({l2_diff / ev_n:+.1f}/pulse)"
            )
        else:
            print(f"  layer2_classify_event: nobist={l2_no}  with_bist={l2_bist}  delta={l2_diff:+d}")
        if sp_n > 0:
            print(
                f"  layer1_process_half:   nobist={l1_no} ({l1_no / sp_n:.1f}/pair)   "
                f"with_bist={l1_bist} ({l1_bist / sp_n:.1f}/pair)   "
                f"delta={l1_diff:+d} ({l1_diff / sp_n:+.1f}/pair)"
            )
        else:
            print(f"  layer1_process_half:   nobist={l1_no}  with_bist={l1_bist}  delta={l1_diff:+d}")

    print(f"\n3-WAY PARITY & QEMU VERIFICATION: {'PASS' if ok else 'FAIL'}")
    print(
        f"QEMU DWT->CYCCNT max (-icount shift=0): {q.get('max_cyccnt', 0)} "
        f"(note: QEMU TCG does not advance DWT->CYCCNT; see executed instruction counts above)"
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
