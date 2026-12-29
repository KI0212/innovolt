#ifndef HEMOPULSE_MODEL_HPP
#define HEMOPULSE_MODEL_HPP

#include <array>
#include <cstdint>
#include <vector>
#include "cycle_model.hpp"

namespace hemopulse {

constexpr uint32_t kModelRbcHistBins = 128u;
constexpr uint32_t kModelPltHistBins = 64u;

struct SamplePair {
    uint16_t ch1;
    uint16_t ch2;
};

struct EventRecord {
    uint32_t ts_start;
    uint8_t  class_id;
    uint8_t  confidence_q8;
    uint16_t feature_mask;
    int32_t  height_fl_q16;
    int32_t  weff_us_q16;
    int32_t  form_factor_q16;
    int32_t  scatter_ratio_q16;
    int32_t  dip_depth_q16;
    uint16_t width_samples;
    uint16_t flags;
};

struct ModelSummary {
    uint32_t rbc_count = 0;
    uint32_t plt_count = 0;
    uint32_t rbc_count_corrected = 0;
    uint32_t plt_count_corrected = 0;
    uint32_t coincident_count = 0;
    uint32_t off_axis_count = 0;
    uint32_t unknown_count = 0;
    uint32_t noise_count = 0;
    uint32_t sat_count = 0;
    uint32_t bubble_count = 0;
    uint32_t total_events = 0;
    uint32_t active_flags = 0;
    int32_t  mcv_fl_q16 = 0;
    int32_t  rdw_pct_q16 = 0;
    int32_t  mpv_fl_q16 = 0;
    int32_t  coinc_loss_pct_q16 = 0;
    int32_t  weff_ema_us_q16 = 0;
    int32_t  inv_gain_fl_per_cnt_q16 = 0;
    uint32_t samples_processed = 0;
    std::array<uint32_t, kModelRbcHistBins> rbc_hist{};
    std::array<uint32_t, kModelPltHistBins> plt_hist{};
    CycleStats cycles{};
    std::vector<EventRecord> events;
};

class HemoPulseModel {
public:
    explicit HemoPulseModel(uint8_t maf_taps = 4u, bool baseline_mode = false,
                            int32_t inv_gain_q16 = 0);

    // Run full dual-channel sample stream through independent C++ Q16.16 model.
    ModelSummary run_stream(const std::vector<SamplePair>& samples);

private:
    uint8_t maf_taps_;
    uint8_t maf_shift_;
    bool baseline_mode_;
    int32_t inv_gain_q16_;
    bool calibrated_;
    uint16_t min_pulse_samples_ = 6u;
    uint16_t max_pulse_samples_ = 512u;
    uint16_t end_debounce_ = 4u;
    uint16_t thr_hi_min_ = 12u;
    uint16_t sat_level_ = 4080u;
};

} // namespace hemopulse

#endif // HEMOPULSE_MODEL_HPP
