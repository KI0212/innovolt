#!/usr/bin/env python3
"""Verify rtl/hemopulse_l1_accel.v bit-for-bit against firmware/common/layer1_capture.c.

Steps:
  1. Export build/qemu_parity.bin -> build/rtl/stream.hex (5,120 dual-12-bit sample pairs).
  2. Compile and run a temporary C reference dumper against layer1_capture.c (in /tmp/hp_l1_ref).
  3. Run Verible syntax & lint checks (when installed).
  4. Run Vivado xvlog -> xelab -> xsim on the parity stream (and a synthetic edge-case stream
     covering CH1/CH2 fault clearing drift, ADC saturation, max-width truncation, bimodal peaks,
     and end-of-stream flush).
  5. Compare every emitted PulseEvent field, sticky_health_flags, and pulses_emitted bit-for-bit.
  6. Run Vivado out-of-context batch synthesis targeting xc7a35ticsg324-1L @ 100 MHz (10.0 ns)
     to extract real LUT, FF, DSP, BRAM, and WNS/Fmax metrics.
  7. Write build/rtl/rtl_report.json and preserve concise logs in build/rtl/.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PARITY_BIN = ROOT / "build" / "qemu_parity.bin"
RTL_DIR = ROOT / "rtl"
RTL_SRC = RTL_DIR / "hemopulse_l1_accel.v"
TB_SRC = RTL_DIR / "tb_hemopulse_l1_accel.v"
OUT_DIR = ROOT / "build" / "rtl"

# Tool discovery (zero hardcoded user/version paths).
# Optional environment overrides: VIVADO_BIN, VERIBLE_BIN, RTL_WORK_DIR.
def _to_wsl_path(win_path: str) -> Path:
    res = subprocess.run(["wslpath", "-u", win_path], capture_output=True, text=True, check=True)
    return Path(res.stdout.strip())


def _to_win_path(posix_path: Path) -> str:
    res = subprocess.run(["wslpath", "-w", str(posix_path)], capture_output=True, text=True, check=True)
    return res.stdout.strip()


def _discover_vivado() -> tuple[str, Path | None, str | None]:
    """Return (mode, bin_dir, win_bin_str), where mode is 'native' or 'wsl_win'."""
    env_bin = os.environ.get("VIVADO_BIN")
    if env_bin:
        p = Path(env_bin)
        if (p / "xvlog").exists():
            return "native", p, None
        if (p / "xvlog.bat").exists():
            win_str = _to_win_path(p) if str(p).startswith("/") else env_bin
            return "wsl_win", p, win_str

    native_xvlog = shutil.which("xvlog")
    if native_xvlog and shutil.which("xelab") and shutil.which("xsim"):
        p = Path(native_xvlog).parent
        # On WSL2, a Windows Vivado bin dir on PATH contains shell stubs named `xvlog`
        # without the Linux `unwrapped/lnx64.o/xvlog` binary; fall through to wsl_win.
        is_win_stub = (p / "xvlog.bat").exists() and not (p / "unwrapped" / "lnx64.o" / "xvlog").exists()
        if not is_win_stub:
            return "native", p, None

    if shutil.which("cmd.exe"):
        bat = shutil.which("xvlog.bat")
        if bat:
            p = Path(bat).parent
            return "wsl_win", p, _to_win_path(p)
        # Fallback: scan standard Xilinx install roots across mounted drives (latest version first).
        for root_cand in (Path("/mnt/c/Xilinx"), Path("/mnt/d/Xilinx")):
            if root_cand.is_dir():
                matches = sorted(root_cand.glob("*/Vivado/bin/xvlog.bat"), reverse=True)
                if not matches:
                    matches = sorted(root_cand.glob("Vivado/*/bin/xvlog.bat"), reverse=True)
                if matches:
                    p = matches[0].parent
                    return "wsl_win", p, _to_win_path(p)
    return "missing", None, None


def _discover_verible() -> tuple[Path | None, Path | None, bool]:
    """Return (syntax_exe, lint_exe, use_win_paths)."""
    env_bin = os.environ.get("VERIBLE_BIN")
    if env_bin:
        p = Path(env_bin)
        if (p / "verible-verilog-syntax").exists() and (p / "verible-verilog-lint").exists():
            return p / "verible-verilog-syntax", p / "verible-verilog-lint", False
        if (p / "verible-verilog-syntax.exe").exists() and (p / "verible-verilog-lint.exe").exists():
            return p / "verible-verilog-syntax.exe", p / "verible-verilog-lint.exe", True

    syn = shutil.which("verible-verilog-syntax")
    lnt = shutil.which("verible-verilog-lint")
    if syn and lnt:
        return Path(syn), Path(lnt), False

    syn_w = shutil.which("verible-verilog-syntax.exe")
    lnt_w = shutil.which("verible-verilog-lint.exe")
    if syn_w and lnt_w:
        return Path(syn_w), Path(lnt_w), True
    return None, None, False


def _choose_work_dir(vivado_mode: str, use_win_verible: bool) -> tuple[Path, str | None]:
    """Choose a temporary staging directory (Windows %TEMP% when using WSL2 interop)."""
    env_dir = os.environ.get("RTL_WORK_DIR")
    if env_dir:
        p = Path(env_dir)
        win_str = _to_win_path(p) if (vivado_mode == "wsl_win" or use_win_verible) else None
        return p, win_str
    if vivado_mode == "wsl_win" or (use_win_verible and shutil.which("cmd.exe")):
        r = subprocess.run(["cmd.exe", "/c", "echo %TEMP%"], capture_output=True, text=True, check=True)
        win_base = r.stdout.strip().splitlines()[-1].strip()
        win_dir = f"{win_base}\\hemopulse_rtl"
        return _to_wsl_path(win_dir), win_dir
    return Path(tempfile.gettempdir()) / "hemopulse_rtl", None

CSV_HEADER = (
    "ts_start,auc_ch1,auc_ch2,width,peak_ch1,peak_ch2,t_peak_ch1,"
    "peak1_ch1,valley_ch1,peak2_ch1,flags,bl1,bl2"
)
CSV_FIELDS = CSV_HEADER.split(",")

REF_DUMPER_C = r"""
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "layer1_capture.h"

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s <stream.bin>\n", argv[0]);
        return 2;
    }
    FILE *fp = fopen(argv[1], "rb");
    if (!fp) {
        perror("fopen");
        return 2;
    }
    fseek(fp, 0, SEEK_END);
    long fsz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsz < 0 || (fsz % 4) != 0) {
        fprintf(stderr, "invalid stream size: %ld\n", fsz);
        fclose(fp);
        return 2;
    }
    uint32_t n = (uint32_t)(fsz / 4);
    AdcSamplePair *buf = (AdcSamplePair *)malloc((size_t)n * sizeof(AdcSamplePair));
    if (!buf) {
        fclose(fp);
        return 2;
    }
    if (fread(buf, sizeof(AdcSamplePair), n, fp) != n) {
        fprintf(stderr, "short read\n");
        free(buf);
        fclose(fp);
        return 2;
    }
    fclose(fp);

    Layer1Config cfg;
    cfg.maf_taps = 4u;
    cfg.min_pulse_samples = 6u;
    cfg.max_pulse_samples = 512u;
    cfg.end_debounce = 4u;
    cfg.thr_hi_min = 12u;
    cfg.sat_level = 4080u;

    static Layer1State st;
    static PulseEventRing ring;
    layer1_init(&st, &cfg);
    PulseEventRing_init(&ring);

    printf("ts_start,auc_ch1,auc_ch2,width,peak_ch1,peak_ch2,t_peak_ch1,"
           "peak1_ch1,valley_ch1,peak2_ch1,flags,bl1,bl2\n");

    uint32_t off = 0u;
    while (off < n) {
        uint32_t chunk = n - off;
        if (chunk > HP_DMA_HALF_SAMPLES) {
            chunk = HP_DMA_HALF_SAMPLES;
        }
        layer1_process_half(&st, &buf[off], chunk, &ring);
        off += chunk;
        PulseEvent ev;
        while (PulseEventRing_pop(&ring, &ev)) {
            printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                   ev.ts_start, ev.auc_ch1, ev.auc_ch2,
                   ev.width_samples, ev.peak_ch1, ev.peak_ch2, ev.t_peak_ch1,
                   ev.peak1_ch1, ev.valley_ch1, ev.peak2_ch1,
                   ev.flags, ev.baseline_ch1, ev.baseline_ch2);
        }
    }

    layer1_flush(&st, &ring);
    PulseEvent ev;
    while (PulseEventRing_pop(&ring, &ev)) {
        printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
               ev.ts_start, ev.auc_ch1, ev.auc_ch2,
               ev.width_samples, ev.peak_ch1, ev.peak_ch2, ev.t_peak_ch1,
               ev.peak1_ch1, ev.valley_ch1, ev.peak2_ch1,
               ev.flags, ev.baseline_ch1, ev.baseline_ch2);
    }

    printf("HEALTH=0x%04x EMITTED=%u\n",
           (unsigned)(st.sticky_health_flags & 0xFFFFu),
           st.pulses_emitted);
    free(buf);
    return 0;
}
"""


def export_bin_to_hex(bin_path: Path, hex_path: Path) -> int:
    raw = bin_path.read_bytes()
    if len(raw) % 4 != 0:
        raise ValueError(f"{bin_path}: byte length {len(raw)} not divisible by 4")
    n = len(raw) // 4
    lines = []
    for i in range(n):
        ch1, ch2 = struct.unpack_from("<HH", raw, i * 4)
        word = ((ch1 & 0x0FFF) << 16) | (ch2 & 0x0FFF)
        lines.append(f"{word:08x}")
    hex_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return n


def build_edge_case_stream(bin_path: Path, hex_path: Path) -> int:
    """Build a 3072-sample (6 x 512) stream exercising faults, sat, drift, bimodal, truncation, and flush."""
    samples: list[tuple[int, int]] = []

    # Half 0 (0..511): nominal baseline 256 with +/-1 ripple (128 warmup + steady idle + bimodal pulse)
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        ch1, ch2 = b, b
        # Bimodal pulse starting around sample 200
        if 200 <= i < 215:
            ch1 = 256 + 180
            ch2 = 256 + 90
        elif 215 <= i < 225:
            ch1 = 256 + 40
            ch2 = 256 + 30
        elif 225 <= i < 245:
            ch1 = 256 + 165
            ch2 = 256 + 85
        samples.append((ch1, ch2))

    # Half 1 (512..1023): saturation spike (>= 4080 for 6 samples) on CH2, normal pulses on CH1
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        ch1, ch2 = b, b
        if 100 <= i < 120:
            ch1 = 256 + 220
            ch2 = 4090 if 104 <= i < 110 else 256 + 110
        samples.append((ch1, ch2))

    # Half 2 (1024..1535): >512-sample pulse starting at 1050 (continues into Half 3 -> TRUNC_END at 512)
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        if i >= 26:
            samples.append((256 + 140, 256 + 70))
        else:
            samples.append((b, b))

    # Half 3 (1536..2047): continue long pulse for 50 samples, then flatline CH1 fault at 256
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        if i < 50:
            samples.append((256 + 140, 256 + 70))
        elif i < 60:
            samples.append((b, b))
        else:
            samples.append((256 + 140, b))

    # Half 4 (2048..2559): flatline rail fault on CH1 (constant 0) and normal ripple on CH2
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        samples.append((0, b))

    # Half 5 (2560..3071): normal baseline then in-progress pulse at end to trigger flush()
    for i in range(512):
        b = 256 + (1 if (i & 1) else -1)
        if i >= 490:
            samples.append((256 + 120, 256 + 60))
        else:
            samples.append((b, b))

    raw = bytearray()
    lines = []
    for ch1, ch2 in samples:
        raw += struct.pack("<HH", ch1, ch2)
        lines.append(f"{((ch1 & 0x0FFF) << 16) | (ch2 & 0x0FFF):08x}")
    bin_path.write_bytes(bytes(raw))
    hex_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return len(samples)


def run_cmd_with_timeout(
    cmd: list[str], cwd: Path | None = None, timeout: int = 120
) -> subprocess.CompletedProcess[str]:
    proc = subprocess.Popen(
        cmd,
        cwd=str(cwd) if cwd else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        errors="replace",
    )
    try:
        stdout, stderr = proc.communicate(timeout=timeout)
        return subprocess.CompletedProcess(cmd, proc.returncode, stdout, stderr)
    except subprocess.TimeoutExpired:
        proc.kill()
        if cmd[0].endswith(".exe") or "cmd.exe" in cmd[0]:
            subprocess.run(
                ["taskkill.exe", "/IM", "vivado.exe", "/F"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        stdout, stderr = proc.communicate()
        raise TimeoutError(f"Command timed out after {timeout}s: {' '.join(cmd)}\n{stdout}\n{stderr}")


def parse_sim_output(text: str) -> tuple[list[dict[str, int]], int | None, int | None]:
    events: list[dict[str, int]] = []
    health: int | None = None
    emitted: int | None = None
    in_csv = False
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if line == CSV_HEADER:
            in_csv = True
            continue
        m = re.match(r"^HEALTH=0x([0-9a-fA-F]+)\s+EMITTED=(\d+)$", line)
        if m:
            health = int(m.group(1), 16)
            emitted = int(m.group(2))
            in_csv = False
            continue
        if in_csv and re.match(r"^\d+(,\d+){12}$", line):
            vals = [int(v) for v in line.split(",")]
            events.append(dict(zip(CSV_FIELDS, vals)))
    return events, health, emitted


def compare_outputs(
    label: str,
    ref_events: list[dict[str, int]],
    ref_health: int | None,
    ref_emitted: int | None,
    rtl_events: list[dict[str, int]],
    rtl_health: int | None,
    rtl_emitted: int | None,
) -> dict[str, object]:
    mismatches: list[str] = []
    if len(ref_events) != len(rtl_events):
        mismatches.append(f"event count mismatch: ref={len(ref_events)} rtl={len(rtl_events)}")
    n_cmp = min(len(ref_events), len(rtl_events))
    exact_events = 0
    for i in range(n_cmp):
        diffs = []
        for f in CSV_FIELDS:
            if ref_events[i][f] != rtl_events[i][f]:
                diffs.append(f"{f}: ref={ref_events[i][f]} rtl={rtl_events[i][f]}")
        if diffs:
            mismatches.append(f"event[{i}]: " + ", ".join(diffs))
        else:
            exact_events += 1
    if ref_health != rtl_health:
        mismatches.append(f"health mismatch: ref=0x{ref_health:04x} rtl=0x{rtl_health:04x}")
    if ref_emitted != rtl_emitted:
        mismatches.append(f"emitted mismatch: ref={ref_emitted} rtl={rtl_emitted}")
    ok = len(mismatches) == 0
    print(
        f"[{label}] {'PASS' if ok else 'FAIL'}: "
        f"{exact_events}/{len(ref_events)} events bit-exact, "
        f"health ref=0x{(ref_health or 0):04x} rtl=0x{(rtl_health or 0):04x}, "
        f"emitted ref={ref_emitted} rtl={rtl_emitted}"
    )
    for mm in mismatches[:20]:
        print(f"  MISMATCH: {mm}")
    return {
        "ok": ok,
        "ref_event_count": len(ref_events),
        "rtl_event_count": len(rtl_events),
        "exact_event_matches": exact_events,
        "ref_health": f"0x{(ref_health or 0):04x}",
        "rtl_health": f"0x{(rtl_health or 0):04x}",
        "ref_emitted": ref_emitted,
        "rtl_emitted": rtl_emitted,
        "mismatches": mismatches,
    }


def run_c_reference(bin_path: Path) -> tuple[list[dict[str, int]], int | None, int | None, str]:
    tmp_dir = Path("/tmp/hp_l1_ref")
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir)
    tmp_dir.mkdir(parents=True, exist_ok=True)
    try:
        src = tmp_dir / "l1_dump.c"
        exe = tmp_dir / "l1_dump"
        src.write_text(REF_DUMPER_C, encoding="ascii")
        comp = run_cmd_with_timeout(
            [
                "gcc",
                "-O2",
                "-Wall",
                "-Wextra",
                "-std=c11",
                f"-I{ROOT / 'firmware' / 'common'}",
                str(src),
                str(ROOT / "firmware" / "common" / "layer1_capture.c"),
                "-o",
                str(exe),
            ],
            timeout=30,
        )
        if comp.returncode != 0:
            raise RuntimeError(f"C reference compile failed:\n{comp.stdout}\n{comp.stderr}")
        res = run_cmd_with_timeout([str(exe), str(bin_path)], timeout=30)
        if res.returncode != 0:
            raise RuntimeError(f"C reference run failed:\n{res.stdout}\n{res.stderr}")
        events, health, emitted = parse_sim_output(res.stdout)
        return events, health, emitted, res.stdout
    finally:
        if tmp_dir.exists():
            shutil.rmtree(tmp_dir, ignore_errors=True)


def run_verible_checks(
    work_dir: Path,
    win_work_str: str | None,
    syn_exe: Path | None,
    lint_exe: Path | None,
    use_win_paths: bool,
) -> dict[str, object]:
    result: dict[str, object] = {"available": syn_exe is not None and lint_exe is not None}
    if not result["available"]:
        print("[verible] skipped (not found)")
        return result

    if use_win_paths and win_work_str:
        target_files = [
            f"{win_work_str}\\hemopulse_l1_accel.v",
            f"{win_work_str}\\tb_hemopulse_l1_accel.v",
        ]
    else:
        target_files = [
            str(work_dir / "hemopulse_l1_accel.v"),
            str(work_dir / "tb_hemopulse_l1_accel.v"),
        ]
    v2001_rules = (
        "--rules=-always-comb,-explicit-parameter-storage-type,"
        "-unpacked-dimensions-range-ordering,-parameter-name-style"
    )
    syn = run_cmd_with_timeout([str(syn_exe)] + target_files, timeout=30)
    lint = run_cmd_with_timeout([str(lint_exe), v2001_rules] + target_files, timeout=30)
    syn_out = (syn.stdout + syn.stderr).strip()
    lint_out = (lint.stdout + lint.stderr).strip()
    lint_lines = [ln for ln in lint_out.splitlines() if ln.strip()]

    result.update(
        {
            "syntax_rc": syn.returncode,
            "syntax_clean": syn.returncode == 0,
            "syntax_output": syn_out,
            "lint_profile": "verilog-2001",
            "excluded_sv_rules": [
                "always-comb",
                "explicit-parameter-storage-type",
                "unpacked-dimensions-range-ordering",
                "parameter-name-style",
            ],
            "lint_rc": lint.returncode,
            "lint_clean": lint.returncode == 0 and len(lint_lines) == 0,
            "lint_warning_count": len(lint_lines),
            "lint_output": lint_out,
        }
    )
    (OUT_DIR / "verible_lint.log").write_text(
        f"=== syntax (rc={syn.returncode}) ===\n{syn_out}\n\n"
        f"=== lint (rc={lint.returncode}) ===\n{lint_out}\n",
        encoding="utf-8",
    )
    print(
        f"[verible] syntax={'OK' if syn.returncode == 0 else 'FAIL'}, "
        f"lint_warnings={len(lint_lines)}"
    )
    return result


def run_vivado_sim(
    hex_path: Path,
    nsamples: int,
    tag: str,
    work_dir: Path,
    vivado_mode: str,
    vivado_bin: Path,
    win_work_str: str | None,
    win_vivado_bin: str | None,
) -> tuple[list[dict[str, int]], int | None, int | None, str]:
    shutil.copy2(hex_path, work_dir / "stream.hex")
    snap = f"tb_{tag}"
    if nsamples == 5120:
        vlog_list = ["hemopulse_l1_accel.v", "tb_hemopulse_l1_accel.v"]
        top_mod = "tb_hemopulse_l1_accel"
    else:
        wrap_name = f"tb_{tag}_wrap.v"
        (work_dir / wrap_name).write_text(
            f"`timescale 1ns / 1ps\n"
            f"module tb_{tag}_wrap;\n"
            f"    tb_hemopulse_l1_accel #(.NUM_SAMPLES({nsamples})) u_tb();\n"
            f"endmodule\n",
            encoding="ascii",
        )
        vlog_list = ["hemopulse_l1_accel.v", "tb_hemopulse_l1_accel.v", wrap_name]
        top_mod = f"tb_{tag}_wrap"

    if vivado_mode == "wsl_win":
        assert win_work_str is not None and win_vivado_bin is not None
        vlog_files = " ".join(vlog_list)
        sim_cmd = (
            f"cd /d {win_work_str} && "
            f"call {win_vivado_bin}\\xvlog.bat {vlog_files} && "
            f"call {win_vivado_bin}\\xelab.bat {top_mod} -s {snap} && "
            f"call {win_vivado_bin}\\xsim.bat {snap} -runall"
        )
        res = run_cmd_with_timeout(["cmd.exe", "/c", sim_cmd], timeout=180)
    else:
        parts = [
            "set -e",
            " ".join([str(vivado_bin / "xvlog")] + vlog_list),
            f"{vivado_bin / 'xelab'} {top_mod} -s {snap}",
            f"{vivado_bin / 'xsim'} {snap} -runall",
        ]
        res = run_cmd_with_timeout(["bash", "-c", " && ".join(parts)], cwd=str(work_dir), timeout=180)
    combined = res.stdout + ("\n" + res.stderr if res.stderr else "")
    (OUT_DIR / f"xsim_{tag}.log").write_text(combined, encoding="utf-8")
    if res.returncode != 0:
        raise RuntimeError(f"Vivado xsim ({tag}) failed (rc={res.returncode}):\n{combined[-2000:]}")
    events, health, emitted = parse_sim_output(combined)
    return events, health, emitted, combined


def parse_vivado_synth_reports(util_text: str, timing_text: str, elapsed_s: float) -> dict[str, object]:
    def grab_int(pattern: str, text: str) -> int | None:
        m = re.search(pattern, text)
        return int(m.group(1)) if m else None

    luts = grab_int(r"\|\s*Slice LUTs\*?\s*\|\s*(\d+)\s*\|", util_text)
    ffs = grab_int(r"\|\s*Slice Registers\s*\|\s*(\d+)\s*\|", util_text)
    bram = re.search(r"\|\s*Block RAM Tile\s*\|\s*([0-9.]+)\s*\|", util_text)
    dsp = grab_int(r"\|\s*DSPs\s*\|\s*(\d+)\s*\|", util_text)

    wns: float | None = None
    m_tns = re.search(
        r"WNS\(ns\)\s+TNS\(ns\).*?\n\s*-+.*?\n\s*(-?[0-9.]+)\s+",
        timing_text,
        re.DOTALL,
    )
    if m_tns:
        wns = float(m_tns.group(1))
    fmax_mhz = (1000.0 / (10.0 - wns)) if (wns is not None and (10.0 - wns) > 0) else None
    return {
        "ok": luts is not None and ffs is not None and wns is not None,
        "part": "xc7a35ticsg324-1L",
        "target_clock_mhz": 100.0,
        "target_period_ns": 10.0,
        "elapsed_s": round(elapsed_s, 2),
        "slice_luts": luts,
        "slice_ffs": ffs,
        "dsp": dsp,
        "bram_tiles": float(bram.group(1)) if bram else None,
        "wns_ns": wns,
        "fmax_mhz": round(fmax_mhz, 2) if fmax_mhz is not None else None,
        "headroom_vs_5msps_at_100mhz": 20.0,
        "headroom_vs_5msps_at_fmax": round(fmax_mhz / 5.0, 2) if fmax_mhz is not None else None,
    }


def run_vivado_synth(
    work_dir: Path,
    vivado_mode: str,
    vivado_bin: Path,
    win_work_str: str | None,
    win_vivado_bin: str | None,
) -> dict[str, object]:
    xdc_path = work_dir / "hemopulse_l1_accel.xdc"
    tcl_path = work_dir / "synth_ooc.tcl"
    xdc_path.write_text("create_clock -period 10.000 -name clk [get_ports clk]\n", encoding="ascii")
    tcl_path.write_text(
        "\n".join(
            [
                "read_verilog hemopulse_l1_accel.v",
                "read_xdc hemopulse_l1_accel.xdc",
                "synth_design -top hemopulse_l1_accel -part xc7a35ticsg324-1L -mode out_of_context",
                "report_utilization -file util_synth.rpt",
                "report_timing_summary -delay_type max -max_paths 5 -file timing_synth.rpt",
                "exit",
            ]
        )
        + "\n",
        encoding="ascii",
    )
    t0 = time.monotonic()
    try:
        if vivado_mode == "wsl_win":
            assert win_work_str is not None and win_vivado_bin is not None
            synth_cmd = (
                f"cd /d {win_work_str} && "
                f"call {win_vivado_bin}\\vivado.bat -mode batch -nojournal -nolog -source synth_ooc.tcl"
            )
            res = run_cmd_with_timeout(["cmd.exe", "/c", synth_cmd], timeout=240)
        else:
            res = run_cmd_with_timeout(
                [str(vivado_bin / "vivado"), "-mode", "batch", "-nojournal", "-nolog", "-source", "synth_ooc.tcl"],
                cwd=str(work_dir),
                timeout=240,
            )
    except TimeoutError as exc:
        print(f"[vivado-synth] TIMEOUT: {exc}")
        return {"ok": False, "error": "timeout"}
    elapsed = time.monotonic() - t0
    combined = res.stdout + ("\n" + res.stderr if res.stderr else "")
    (OUT_DIR / "vivado_synth.log").write_text(combined, encoding="utf-8")
    util_rpt = work_dir / "util_synth.rpt"
    timing_rpt = work_dir / "timing_synth.rpt"
    if res.returncode != 0 or not util_rpt.exists() or not timing_rpt.exists():
        print(f"[vivado-synth] FAIL (rc={res.returncode})")
        return {"ok": False, "rc": res.returncode, "elapsed_s": round(elapsed, 2)}

    util_text = util_rpt.read_text(encoding="utf-8", errors="replace")
    timing_text = timing_rpt.read_text(encoding="utf-8", errors="replace")
    (OUT_DIR / "util_synth.rpt").write_text(util_text, encoding="utf-8")
    (OUT_DIR / "timing_synth.rpt").write_text(timing_text, encoding="utf-8")
    info = parse_vivado_synth_reports(util_text, timing_text, elapsed)
    print(
        f"[vivado-synth] {'OK' if info['ok'] else 'WARN'} in {info['elapsed_s']}s: "
        f"LUT={info['slice_luts']}, FF={info['slice_ffs']}, DSP={info['dsp']}, "
        f"BRAM={info['bram_tiles']}, WNS={info['wns_ns']} ns, Fmax={info['fmax_mhz']} MHz"
    )
    return info


def main() -> int:
    skip_synth = "--no-synth" in sys.argv
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    if not PARITY_BIN.exists():
        print(f"ERROR: missing {PARITY_BIN}", file=sys.stderr)
        return 2

    # 1. Export parity stream & synthetic edge-case stream
    parity_hex = OUT_DIR / "stream.hex"
    n_parity = export_bin_to_hex(PARITY_BIN, parity_hex)
    print(f"[export] {PARITY_BIN.name} -> {parity_hex.relative_to(ROOT)} ({n_parity} sample pairs)")

    edge_bin = OUT_DIR / "edge_stream.bin"
    edge_hex = OUT_DIR / "edge_stream.hex"
    n_edge = build_edge_case_stream(edge_bin, edge_hex)
    print(f"[export] generated synthetic edge stream ({n_edge} sample pairs)")

    # 2. C reference dumps
    ref_ev, ref_h, ref_em, ref_out = run_c_reference(PARITY_BIN)
    (OUT_DIR / "ref_parity.csv").write_text(ref_out, encoding="utf-8")
    edge_ref_ev, edge_ref_h, edge_ref_em, edge_ref_out = run_c_reference(edge_bin)
    (OUT_DIR / "ref_edge.csv").write_text(edge_ref_out, encoding="utf-8")

    # 3. Discover Vivado & Verible dynamically and stage sources in temp directory
    vivado_mode, vivado_bin, win_vivado_bin = _discover_vivado()
    syn_exe, lint_exe, use_win_verible = _discover_verible()
    if vivado_mode == "missing" or vivado_bin is None:
        print(
            "ERROR: Vivado (xvlog/xelab/xsim) not found in PATH or standard Xilinx locations. "
            "Set VIVADO_BIN=/path/to/Vivado/bin and retry.",
            file=sys.stderr,
        )
        return 2
    work_dir, win_work_str = _choose_work_dir(vivado_mode, use_win_verible)
    if work_dir.exists():
        shutil.rmtree(work_dir, ignore_errors=True)
    work_dir.mkdir(parents=True, exist_ok=True)
    try:
        shutil.copy2(RTL_SRC, work_dir / "hemopulse_l1_accel.v")
        shutil.copy2(TB_SRC, work_dir / "tb_hemopulse_l1_accel.v")

        verible_info = run_verible_checks(work_dir, win_work_str, syn_exe, lint_exe, use_win_verible)

        rtl_ev, rtl_h, rtl_em, _ = run_vivado_sim(
            parity_hex, n_parity, "parity", work_dir, vivado_mode, vivado_bin, win_work_str, win_vivado_bin
        )
        parity_cmp = compare_outputs("parity", ref_ev, ref_h, ref_em, rtl_ev, rtl_h, rtl_em)

        edge_rtl_ev, edge_rtl_h, edge_rtl_em, _ = run_vivado_sim(
            edge_hex, n_edge, "edge", work_dir, vivado_mode, vivado_bin, win_work_str, win_vivado_bin
        )
        edge_cmp = compare_outputs(
            "edge", edge_ref_ev, edge_ref_h, edge_ref_em, edge_rtl_ev, edge_rtl_h, edge_rtl_em
        )

        synth_info = (
            {"skipped": True}
            if skip_synth
            else run_vivado_synth(work_dir, vivado_mode, vivado_bin, win_work_str, win_vivado_bin)
        )
    finally:
        shutil.rmtree(work_dir, ignore_errors=True)

    # Clean up temporary edge binary inside build/rtl (keep stream.hex + reports/logs)
    if edge_bin.exists():
        edge_bin.unlink()

    report = {
        "module": "hemopulse_l1_accel",
        "language": "Verilog-2001",
        "parameters": {
            "MAF_TAPS": 4,
            "MIN_PULSE_SAMPLES": 6,
            "MAX_PULSE_SAMPLES": 512,
            "END_DEBOUNCE": 4,
            "THR_HI_MIN": 12,
            "SAT_LEVEL": 4080,
            "NOMINAL_BL": 256,
            "HALF_BUF_SAMPLES": 512,
        },
        "throughput": {
            "samples_per_clock": 1,
            "rtl_msps_at_100mhz": 100.0,
            "adc_target_msps": 5.0,
            "headroom_at_100mhz_vs_5msps": 20.0,
            "cpu_80mhz_cycles_per_sample_budget_at_5msps": 16.0,
            "note": (
                "An 80 MHz Cortex-M4 has only 16 clock cycles per dual-channel sample pair at 5 MSPS; "
                "the RTL pipeline sustains 1 sample pair/clock (0 DSP slices)."
            ),
        },
        "verible": verible_info,
        "parity_sim": parity_cmp,
        "edge_sim": edge_cmp,
        "vivado_synth": synth_info,
    }
    report_path = OUT_DIR / "rtl_report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"[report] wrote {report_path.relative_to(ROOT)}")

    return 0 if (parity_cmp["ok"] and edge_cmp["ok"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
