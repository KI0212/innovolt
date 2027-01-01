#ifndef HEMOPULSE_CYCLE_MODEL_HPP
#define HEMOPULSE_CYCLE_MODEL_HPP

#include <cstdint>

namespace hemopulse {

/* STM32L476RG (ARM Cortex-M4, Thumb-2, FPU disabled, 80 MHz) instruction/cycle-cost model.
 *
 * Target MCU:
 *   - STM32L476RG @ 80.0 MHz (ART Accelerator 4 WS w/ prefetch+I/D-cache;
 *     5 MSPS budget = 16.0 cycles/sample-pair = 8,192 cycles/512-pair half-buffer;
 *     15 us event classification limit = 1,200 cycles)
 *   - MPS2-AN386 QEMU harness: 25.0 MHz (CI functional/parity & insn-count emulation only)
 *
 * Cost grounding (measured via QEMU -d in_asm,exec,nochain -dfilter on compiled Thumb-2):
 *   - Layer 1 fast-scan blk4/blk8 (maf_taps == 4):
 *       * Quiet half-buffer (idle stride-4 + 4-pt health): ~2.2 insns/pair (~1,135 insns/half)
 *       * Normal stream (~5.2k ev/s):                      ~5.7 insns/pair
 *       * High count (~8.1k ev/s):                         ~6.2 insns/pair
 *       * Peak burst (~21.6k ev/s):                        ~8.2 insns/pair (51.5% @ 80 MHz)
 *     These replace the earlier ~125 insns/pair per-sample polling loop.
 *   - Layer 2 (per isolated PulseEvent, zero 64-bit libgcc div across core firmware):
 *       * Exact non-BIST QEMU measured average: ~223 insns/pulse
 *   - NOTE: QEMU counts executed Thumb-2 instructions, not Cortex-M4 pipeline/Flash/bus stalls.
 *     Record physical DWT->CYCCNT counts on a Nucleo-L476RG board to confirm silicon cycles.
 *
 * STM32L476RG datasheet (DS10198) Run-mode power constants (NOT silicon-measured):
 *   - Internal LDO @ 3.0 V, 100 uA/MHz -> 24.000 mW @ 80 MHz -> 0.3000 nJ/cycle
 *   - External SMPS @ 3.3 V, 39 uA/MHz -> 10.296 mW @ 80 MHz -> 0.1287 nJ/cycle
 */
struct CycleCostParams {
    static constexpr double   kRefClockMHz         = 80.0;
    static constexpr double   kQemuClockMHz        = 25.0;
    static constexpr double   kLdoVoltageV         = 3.0;
    static constexpr double   kLdoUaPerMhz         = 100.0;
    static constexpr double   kLdoPowerMwAt80MHz   = kLdoVoltageV * kLdoUaPerMhz * kRefClockMHz * 1e-3;   // 24.0 mW
    static constexpr double   kLdoEnergyNjPerCycle = kLdoPowerMwAt80MHz / kRefClockMHz;                    // 0.300 nJ/cyc
    static constexpr double   kSmpsVoltageV        = 3.3;
    static constexpr double   kSmpsUaPerMhz        = 39.0;
    static constexpr double   kSmpsPowerMwAt80MHz  = kSmpsVoltageV * kSmpsUaPerMhz * kRefClockMHz * 1e-3; // 10.296 mW
    static constexpr double   kSmpsEnergyNjPerCycle= kSmpsPowerMwAt80MHz / kRefClockMHz;                   // 0.1287 nJ/cyc

    // Layer 1 fast-scan blk4/blk8 (calibrated to QEMU Thumb-2 insn measurements:
    //   quiet=2.26, normal=5.27, high_count=5.79, burst_20k=7.09 insns/pair)
    static constexpr uint32_t kL1SampleLoadMaf     = 4u;   // >>2 = 1.00 insn/pair idle stride-4 scan
    static constexpr uint32_t kL1IdleBaseline     = 0u;   // folded into per-half 4-pt health upkeep
    static constexpr uint32_t kL1IdleMadUpdate    = 0u;   // folded into per-half 4-pt health upkeep
    static constexpr uint32_t kL1ActiveAccum      = 56u;  // blk8 active step (~7 insns/active sample incl. extrema/peak refine)
    static constexpr uint32_t kL1PulseEmit        = 1100u;// try_open + rearm + idle-hit overhead + emit_event() per pulse
    static constexpr uint32_t kL1HalfBufIsr       = 620u; // DMA IRQ + 4-pt health/BL/MAD (~450 insns + ~170 ISR)
    static constexpr uint32_t kL1Awd1QuietHalf    = 580u; // DMA IRQ + O(1) 4-pt quiet health (skips idle scan)

    // Layer 2 (per isolated PulseEvent, zero 64-bit libgcc div; QEMU measured 290.5-301.7 insns/ev)
    static constexpr uint32_t kL2Dequeue          = 36u;
    static constexpr uint32_t kL2FeatureScale     = 136u;
    static constexpr uint32_t kL2DipSymmetry      = 42u;
    static constexpr uint32_t kL2Ch2HealthAndEma  = 32u;
    static constexpr uint32_t kL2ClogWindowUpdate = 14u;
    static constexpr uint32_t kL2TreeGates        = 68u;
    static constexpr uint32_t kL2LinearOverlap    = 40u;
    static constexpr uint32_t kL2HistogramUpdate  = 18u;
    static constexpr uint32_t kL2FlaggedEnqueue   = 52u;
    static constexpr uint32_t kL2FinalizeIndices  = 1650u;
};

struct CycleStats {
    uint64_t l1_total_cycles = 0;      // alias of fast-scan polling total
    uint64_t l1_polling_cycles = 0;    // continuous fast-scan blk4/blk8 @ 5 MSPS
    uint64_t l1_awd1_cycles = 0;       // STM32L4 ADC_AWD1 hardware-gated @ 80 MHz
    uint64_t l1_awd1_quiet_halfs = 0;  // DMA half-buffers serviced via O(1) quiet path
    uint64_t l1_idle_samples = 0;
    uint64_t l1_active_samples = 0;
    uint64_t l1_half_bufs = 0;
    uint64_t l2_total_cycles = 0;
    uint32_t l2_min_cycles = 0xFFFFFFFFu;
    uint32_t l2_max_cycles = 0;
    uint32_t l2_events = 0;
    uint32_t l2_finalize_cycles = CycleCostParams::kL2FinalizeIndices;

    void record_l2_pulse(uint32_t c) {
        l2_total_cycles += c;
        if (c < l2_min_cycles) l2_min_cycles = c;
        if (c > l2_max_cycles) l2_max_cycles = c;
        l2_events++;
    }
};

} // namespace hemopulse

#endif // HEMOPULSE_CYCLE_MODEL_HPP
