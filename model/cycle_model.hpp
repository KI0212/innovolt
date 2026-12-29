#ifndef HEMOPULSE_CYCLE_MODEL_HPP
#define HEMOPULSE_CYCLE_MODEL_HPP

#include <cstdint>

namespace hemopulse {

/* Documented ARM Cortex-M4 (Thumb-2, FPU disabled, zero-wait SRAM) cycle-cost model.
 * Reference clock: 80 MHz (15 us limit = 1,200 cycles).
 * Hardware integer ops: SMULL = 1 cyc, UDIV/SDIV = 2..12 cyc (conservative 10 cyc modeled).
 */
struct CycleCostParams {
    // Layer 1 (per sample pair at 5 MSPS)
    static constexpr uint32_t kL1SampleLoadMaf     = 6u;   // LDRH x2, MAF sum/shift, min/max/sat
    static constexpr uint32_t kL1IdleBaseline     = 4u;   // idle IIR update + threshold compare
    static constexpr uint32_t kL1IdleMadUpdate    = 6u;   // every 8th idle sample
    static constexpr uint32_t kL1ActiveAccum      = 12u;  // AUC/peak/width/sat/extrema update
    static constexpr uint32_t kL1PulseEmit        = 28u;  // build 32B event + atomic SPSC push
    static constexpr uint32_t kL1HalfBufIsr       = 190u; // NVIC entry + FreeRTOS notify + half stats

    // Layer 2 (per isolated PulseEvent)
    static constexpr uint32_t kL2Dequeue          = 35u;  // SPSC pop + acquire/release barriers
    static constexpr uint32_t kL2FeatureScale     = 68u;  // SMULL x2, norm shifts, 3x UDIV (W_eff, FF, S_ratio)
    static constexpr uint32_t kL2DipSymmetry      = 28u;  // 2x UDIV when subpeaks >= 2
    static constexpr uint32_t kL2Ch2HealthAndEma  = 24u;  // Ch2 flat tracking + W_eff EMA
    static constexpr uint32_t kL2TreeGates        = 34u;  // Gates 0..5 comparisons
    static constexpr uint32_t kL2LinearOverlap    = 36u;  // 4x SMULL + sat add + conf LUT
    static constexpr uint32_t kL2HistogramUpdate  = 18u;  // bin index + uint32 increment
    static constexpr uint32_t kL2FlaggedEnqueue   = 52u;  // pack 24B FlaggedEvent + SPSC push
    static constexpr uint32_t kL2FinalizeIndices  = 1450u;// 128 RBC + 64 PLT bins + isqrt_u64 + Poisson LUT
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
