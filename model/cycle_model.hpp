#ifndef HEMOPULSE_CYCLE_MODEL_HPP
#define HEMOPULSE_CYCLE_MODEL_HPP

#include <cstdint>

namespace hemopulse {

/* Documented STM32L476RG (ARM Cortex-M4, Thumb-2, FPU disabled, 80 MHz) cycle-cost model.
 *
 * Target MCU:
 *   - STM32L476RG @ 80.0 MHz (ART Accelerator 0-wait-state Flash; 15 us event limit = 1,200 cycles)
 *   - Built-in ADC_AWD1 hardware Analog Watchdog monitors 5 MSPS stream in 0 CPU cycles
 *   - MPS2-AN386 QEMU harness: 25.0 MHz (CI functional/parity emulation only)
 *
 * Hardware integer ops (pure-32-bit q16_ratio_u32 refactor):
 *   - Zero 64-bit __aeabi_uldivmod / __aeabi_ldivmod calls in layer2_classify_event()
 *   - SMULL = 1 cyc, MLS = 1 cyc, UDIV/SDIV = 2..12 cyc (conservative 10 cyc modeled)
 *   - q16_ratio_u32 fast path (num <= 65535): 1x UDIV + shift/clamp
 *   - q16_ratio_u32 full path (num >  65535): up to 3x UDIV + 2x MLS + optional shift loop
 *
 * STM32L476RG datasheet (DS10198) Run-mode power constants (NOT silicon-measured):
 *   - Internal LDO @ 3.0 V, 100 uA/MHz -> 24.000 mW @ 80 MHz -> 0.3000 nJ/cycle
 *   - External SMPS @ 3.3 V, 39 uA/MHz -> 10.296 mW @ 80 MHz -> 0.1287 nJ/cycle
 */
struct CycleCostParams {
    // STM32L476RG clock & DS10198 Run-mode power constants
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

    // Layer 1 (per sample pair at 5 MSPS; Q16.16 baseline/MAD, conditional bl2 update)
    static constexpr uint32_t kL1SampleLoadMaf     = 6u;   // LDRH x2, MAF sum/shift, min/max/sat
    static constexpr uint32_t kL1IdleBaseline     = 5u;   // Q16.16 idle IIR (bl1 + gated bl2) + threshold cmp
    static constexpr uint32_t kL1IdleMadUpdate    = 7u;   // Q16.16 MAD update + (6*(mad>>12))>>4 every 8th idle
    static constexpr uint32_t kL1ActiveAccum      = 12u;  // AUC/peak/width/sat/extrema update
    static constexpr uint32_t kL1PulseEmit        = 28u;  // build 32B event + atomic SPSC push
    static constexpr uint32_t kL1HalfBufIsr       = 190u; // NVIC entry + FreeRTOS notify + half stats
    static constexpr uint32_t kL1Awd1QuietHalf    = 220u; // DMA IRQ + 8-pt health/baseline + MAF tail prime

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
    uint64_t l1_total_cycles = 0;      // alias of polling total
    uint64_t l1_polling_cycles = 0;    // continuous per-sample software loop @ 5 MSPS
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
