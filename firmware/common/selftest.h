#ifndef HEMOPULSE_SELFTEST_H
#define HEMOPULSE_SELFTEST_H

#include <stdint.h>
#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"

#define HP_BIST_ALL_PASS_MASK 0x3FFu

/* Run 10-point Built-In Self-Test (BIST) reusing the caller's existing static state
 * (zero extra static SRAM, small bounded stack). Re-initializes l1 (default config),
 * l2, l3, ev_ring, and fl_ring before returning.
 *
 * Bitmask in *out_passed_mask:
 *   bit 0: q16_ratio_u32 / q16_div_sat / hp_isqrt_u64 / Poisson LUT sanity
 *   bit 1: CRC-16/CCITT + FNV-1a known-answer vectors
 *   bit 2: Synthetic normal RBC -> HP_CLS_RBC
 *   bit 3: Synthetic normal PLT -> HP_CLS_PLT
 *   bit 4: Synthetic off-axis M-shape -> HP_CLS_OFF_AXIS
 *   bit 5: Synthetic coincident doublet (>145 fL) -> HP_CLS_COINCIDENT
 *   bit 6: Synthetic bubble -> HP_CLS_BUBBLE
 *   bit 7: Synthetic ambiguous overlap -> HP_CLS_UNKNOWN + HP_FEAT_MARGIN_LOW
 *   bit 8: layer2_calibrate_from_bead acceptance/rejection & gain sanity
 *   bit 9: Layer 3 partial-write resumable framing + LOG_DIGEST verification
 *
 * Returns 1 iff all 10 bits (0x3FFu) pass. */
int hp_run_bist(Layer1State *l1, Layer2State *l2, Layer3State *l3,
                PulseEventRing *ev_ring, FlaggedEventRing *fl_ring,
                uint32_t *out_passed_mask);

#endif /* HEMOPULSE_SELFTEST_H */
