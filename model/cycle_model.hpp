#ifndef HEMOPULSE_CYCLE_MODEL_HPP
#define HEMOPULSE_CYCLE_MODEL_HPP

#include <cstdint>

namespace hemopulse {

/* Documented ARM Cortex-M4 (Thumb-2, FPU disabled, zero-wait SRAM) cycle-cost model.
 *
 * Clocks:
 *   - Reference production clock :  80.0 MHz (15 us event limit = 1,200 cycles)
 *   - Headroom clock             : 160.0 MHz (2x margin for burst / future DSP)
 *   - MPS2-AN386 QEMU target     :  25.0 MHz (functional/parity emulation clock)
 *
 * Hardware integer ops (post pure-32-bit q16_ratio_u32 refactor):
 *   - Zero 64-bit __aeabi_uldivmod / __aeabi_ldivmod calls in layer2_classify_event()
 *   - SMULL = 1 cyc, MLS = 1 cyc, UDIV/SDIV = 2..12 cyc (conservative 10 cyc modeled)
 *   - q16_ratio_u32 fast path (num <= 65535): 1x UDIV + shift/clamp
 *   - q16_ratio_u32 full path (num >  65535): up to 3x UDIV + 2x MLS + optional shift loop
 *
 * Illustrative datasheet-based energy estimate (NOT silicon-measured):
 *   - STM32L4-class Cortex-M4 active core @ 1.8 V, ~100 uA/MHz -> ~180 uW/MHz
 *     (STM32L4 datasheets span ~36-100 uA/MHz depending on voltage/mode/caches).
 *   - At 80 MHz: 14.4 mW -> 0.18 nJ/cycle (180 pJ/cycle).
 */
struct CycleCostParams {
    // Reference clocks & illustrative energy parameters
    static constexpr double   kRefClockMHz         = 80.0;
    static constexpr double   kHeadroomClockMHz    = 160.0;
    static constexpr double   kQemuClockMHz        = 25.0;
    static constexpr double   kCorePowerMwAt80MHz  = 14.4;   // illustrative: 100 uA/MHz * 1.8 V * 80 MHz
    static constexpr double   kEnergyNjPerCycle    = kCorePowerMwAt80MHz / kRefClockMHz; // 0.18 nJ/cyc

    // Layer 1 (per sample pair at 5 MSPS; Q16.16 baseline/MAD, conditional bl2 update)
    static constexpr uint32_t kL1SampleLoadMaf     = 6u;   // LDRH x2, MAF sum/shift, min/max/sat
    static constexpr uint32_t kL1IdleBaseline     = 5u;   // Q16.16 idle IIR (bl1 + gated bl2) + threshold cmp
    static constexpr uint32_t kL1IdleMadUpdate    = 7u;   // Q16.16 MAD update + (6*(mad>>12))>>4 every 8th idle
    static constexpr uint32_t kL1ActiveAccum      = 12u;  // AUC/peak/width/sat/extrema update
    static constexpr uint32_t kL1PulseEmit        = 28u;  // build 32B event + atomic SPSC push
    static constexpr uint32_t kL1HalfBufIsr       = 190u; // NVIC entry + FreeRTOS notify + half stats

    // Layer 2 (per isolated PulseEvent, pure 32-bit UDIV — zero libgcc 64-bit div)
    static constexpr uint32_t kL2Dequeue          = 35u;  // SPSC pop + acquire/release barriers
    static constexpr uint32_t kL2FeatureScale     = 112u; // SMULL x2, shifts, 3x pure-32b q16_ratio_u32 (<=3x UDIV ea.)
    static constexpr uint32_t kL2DipSymmetry      = 44u;  // 2x pure-32b q16_ratio_u32 when subpeaks >= 2
    static constexpr uint32_t kL2Ch2HealthAndEma  = 30u;  // Ch2 flat tracking + latch + W_eff EMA (fault-safe)
    static constexpr uint32_t kL2ClogWindowUpdate = 12u;  // 50,000-sample clog window rollover update
    static constexpr uint32_t kL2TreeGates        = 42u;  // Gates 0..5 + adaptive weff_thr + flat-top coinc + off-axis bounds
    static constexpr uint32_t kL2LinearOverlap    = 36u;  // 4x SMULL + sat add + conf LUT
    static constexpr uint32_t kL2HistogramUpdate  = 18u;  // bin index + uint32 increment
    static constexpr uint32_t kL2FlaggedEnqueue   = 52u;  // pack 24B FlaggedEvent + SPSC push
    static constexpr uint32_t kL2FinalizeIndices  = 1520u;// 128 RBC + 64 PLT bins + isqrt_u64 + Poisson LUT + window clog
};

struct CycleStats {
    uint64_t l1_total_cycles = 0;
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
