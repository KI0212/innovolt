# HemoPulse — INNOVOLT PS 01

Real-time dual-channel impedance and forward-scatter pulse analysis in pure C (Q16.16 fixed-point, zero FPU/soft-float) with a matching C++ behavioural model, host mock build, and ARM Cortex-M4 FreeRTOS target for QEMU `mps2-an386`.

> Academic exercise only. Nothing in this repository is intended for clinical or diagnostic use.

## WSL Environment Setup (CachyOS / Arch)

Already present in WSL: `gcc`, `g++`, `make`, `python3`, `git`.

Install the ARM Cortex-M4 cross-toolchain and QEMU:

```bash
sudo pacman -S arm-none-eabi-gcc arm-none-eabi-binutils arm-none-eabi-newlib qemu-system-arm
```

Optional (for the QEMU FreeRTOS target; pinned pure-integer `ARM_CM3` port is used so zero FPU instructions are emitted):

```bash
make fetch-freertos
```

## Quick Start (inside WSL)

```bash
# 1. Train offline FP32 reference & export quantized Q16.16 header (firmware/common/model_params.h)
python3 tools/train_classifier.py

# 2. Build Host C firmware + C++ behavioural model
make host model

# 3. Run unit tests + automated 23-case test bench (accuracy, FP32 error budget, CPU load, burst/stall, C-vs-C++)
make test

# 4. Build ARM Cortex-M4 QEMU (mps2-an386) FreeRTOS ELF, audit FPU/soft-float/SRAM, and run on QEMU
make target audit-elf qemu

# 5. Run 3-way bit-exact parity (Host C == C++ Model == QEMU Cortex-M4) on shared 5,120-sample stream
make parity-qemu

# 6. Run live compound, fault, ambiguous-overlap (UNKNOWN), and domain-shift demo
make demo
```

## Layout

- `docs/` — architecture summary, synthetic pulse model spec, FMEA table, 1-page report, [study guide](docs/study_guide.md)
- `firmware/common/` — pure-C Q16.16 core (`q16`, `spsc_ring`, `protocol`, `layer1_capture`, `layer2_classify`, `layer3_telemetry`, generated `model_params.h`)
- `firmware/host/` — standalone host C binary with mock dual-ADC/DMA/UART and priority scheduler
- `firmware/target_mps2_an386/` — bare-metal startup, 32 KB SRAM linker script, FreeRTOS static-only port (`ARM_CM3`, zero FPU), CMSDK UART0, `DWT->CYCCNT` timing
- `model/` — independent C++17 behavioural model mirroring Q16.16 math + Cortex-M4 cycle-cost model
- `tools/` — `pulse_gen.py`, `train_classifier.py`, `audit_elf.py`, `run_testbench.py`
