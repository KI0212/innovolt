#include "hemopulse_model.hpp"

#include <algorithm>
#include <array>
#include <cstdint>

extern "C" {
#include "model_params.h"
}

namespace hemopulse {
namespace {

constexpr uint32_t kHalfBufSamples = 512u;
constexpr uint32_t kRbcBins = 128u;
constexpr uint32_t kPltBins = 64u;

constexpr uint16_t kEvfSatCh1 = 1u << 0;
constexpr uint16_t kEvfSatCh2 = 1u << 1;
constexpr uint16_t kEvfTruncStart = 1u << 2;
constexpr uint16_t kEvfTruncEnd = 1u << 3;
constexpr uint16_t kEvfDriftCh1 = 1u << 6;
constexpr uint16_t kEvfDriftCh2 = 1u << 7;
constexpr uint16_t kEvfSubpeakShift = 8u;
constexpr uint16_t kEvfSubpeakMask = 0x03u << kEvfSubpeakShift;

constexpr uint8_t kClsRbc = 0u;
constexpr uint8_t kClsPlt = 1u;
constexpr uint8_t kClsCoinc = 2u;
constexpr uint8_t kClsOffAxis = 3u;
constexpr uint8_t kClsUnknown = 4u;
constexpr uint8_t kClsNoise = 5u;
constexpr uint8_t kClsSat = 6u;
constexpr uint8_t kClsBubble = 7u;

constexpr uint16_t kFeatVol = 1u << 0;
constexpr uint16_t kFeatWeff = 1u << 1;
constexpr uint16_t kFeatFf = 1u << 2;
constexpr uint16_t kFeatSratio = 1u << 3;
constexpr uint16_t kFeatDip = 1u << 4;
constexpr uint16_t kFeatSubpeak = 1u << 5;
constexpr uint16_t kFeatSat = 1u << 6;
constexpr uint16_t kFeatFault = 1u << 7;
constexpr uint16_t kFeatMarginLow = 1u << 8;

constexpr uint32_t kFlgMicro = 1u << 0;
constexpr uint32_t kFlgMacro = 1u << 1;
constexpr uint32_t kFlgAniso = 1u << 2;
constexpr uint32_t kFlgClog = 1u << 3;
constexpr uint32_t kFlgBubble = 1u << 4;
constexpr uint32_t kFlgDrift1 = 1u << 5;
constexpr uint32_t kFlgDrift2 = 1u << 6;
constexpr uint32_t kFlgSat1 = 1u << 7;
constexpr uint32_t kFlgSat2 = 1u << 8;
constexpr uint32_t kFlgFault1 = 1u << 9;
constexpr uint32_t kFlgFault2 = 1u << 10;
constexpr uint32_t kFlgHighConc = 1u << 11;
constexpr uint32_t kFlgAutoDilute = 1u << 12;

constexpr int32_t kQMax = 2147483647;
constexpr int32_t kQMin = -2147483647 - 1;

inline int32_t qsat(int64_t x) {
    if (x > static_cast<int64_t>(kQMax)) return kQMax;
    if (x < static_cast<int64_t>(kQMin)) return kQMin;
    return static_cast<int32_t>(x);
}

inline int32_t qint(int32_t x) {
    if (x > 32767) return kQMax;
    if (x < -32768) return kQMin;
    return static_cast<int32_t>(static_cast<uint32_t>(x) << 16);
}

inline int32_t qadd(int32_t a, int32_t b) { return qsat(static_cast<int64_t>(a) + b); }
inline int32_t qmul(int32_t a, int32_t b) { return qsat((static_cast<int64_t>(a) * b) >> 16); }
inline int32_t qabs(int32_t x) { return x == kQMin ? kQMax : (x < 0 ? -x : x); }

inline int32_t qdiv(int32_t a, int32_t b) {
    if (b == 0) return a >= 0 ? kQMax : kQMin;
    bool neg = (a < 0) ^ (b < 0);
    uint64_t ua = a < 0 ? static_cast<uint64_t>(-static_cast<int64_t>(a)) : static_cast<uint64_t>(a);
    uint64_t ub = b < 0 ? static_cast<uint64_t>(-static_cast<int64_t>(b)) : static_cast<uint64_t>(b);
    uint64_t q = (ua << 16) / ub;
    if (neg) {
        if (q >= static_cast<uint64_t>(kQMax) + 1ULL) return kQMin;
        return static_cast<int32_t>(-static_cast<int64_t>(q));
    }
    return q > static_cast<uint64_t>(kQMax) ? kQMax : static_cast<int32_t>(q);
}

inline int32_t qratio(uint32_t num, uint32_t den) {
    if (den == 0u) return kQMax;
    uint64_t q = (static_cast<uint64_t>(num) << 16) / den;
    return q > static_cast<uint64_t>(kQMax) ? kQMax : static_cast<int32_t>(q);
}

uint32_t isqrt_u64(uint64_t n) {
    uint64_t op = n, res = 0ULL, one = 1ULL << 62;
    while (one > op) one >>= 2;
    while (one != 0ULL) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }
    return static_cast<uint32_t>(res);
}

uint8_t conf_lut_lookup(int32_t abs_m) {
    if (abs_m <= 0) return HP_CONF_LUT[0];
    if (abs_m >= HP_OVL_MAX_MARGIN_Q16) return HP_CONF_LUT[HP_CONF_LUT_SIZE - 1u];
    int32_t idx = static_cast<int32_t>(
        (static_cast<int64_t>(abs_m) * HP_CONF_LUT_SIZE) / HP_OVL_MAX_MARGIN_Q16);
    idx = std::clamp(idx, 0, HP_CONF_LUT_SIZE - 1);
    return HP_CONF_LUT[idx];
}

int32_t poisson_lut_lookup(int32_t x_q16) {
    if (x_q16 <= 0) return 0;
    if (x_q16 >= HP_THR_POISSON_X_MAX_Q16) return HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u];
    uint64_t pos_q16 = (static_cast<uint64_t>(x_q16) * (HP_POISSON_LUT_SIZE - 1u) << 16) /
                       static_cast<uint64_t>(HP_THR_POISSON_X_MAX_Q16);
    uint32_t idx = static_cast<uint32_t>(pos_q16 >> 16);
    uint32_t frac = static_cast<uint32_t>(pos_q16 & 0xFFFFu);
    if (idx >= HP_POISSON_LUT_SIZE - 1u) return HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u];
    int32_t y0 = HP_POISSON_LUT[idx];
    int32_t y1 = HP_POISSON_LUT[idx + 1u];
    return qadd(y0, static_cast<int32_t>((static_cast<int64_t>(y1 - y0) * frac) >> 16));
}

struct RawPulse {
    uint32_t ts_start;
    uint32_t auc1;
    uint32_t auc2;
    uint16_t width;
    uint16_t peak1;
    uint16_t peak2;
    uint16_t first_pk;
    uint16_t valley;
    uint16_t second_pk;
    uint16_t flags;
};

} // namespace

HemoPulseModel::HemoPulseModel(uint8_t maf_taps, bool baseline_mode)
    : maf_taps_(maf_taps), baseline_mode_(baseline_mode) {
    if (maf_taps_ == 8u) maf_shift_ = 3u;
    else if (maf_taps_ == 4u) maf_shift_ = 2u;
    else if (maf_taps_ == 2u) maf_shift_ = 1u;
    else { maf_taps_ = 1u; maf_shift_ = 0u; }
}

ModelSummary HemoPulseModel::run_stream(const std::vector<SamplePair>& samples) {
    ModelSummary out{};
    out.samples_processed = static_cast<uint32_t>(samples.size());

    // Layer 1 state
    std::array<uint16_t, 8> mb1{}, mb2{};
    uint32_t msum1 = 0u, msum2 = 0u;
    uint8_t midx = 0u, mfilled = 0u;
    int32_t bl1_q4 = static_cast<int32_t>(HP_NOMINAL_BASELINE_CNT) << 4;
    int32_t bl2_q4 = static_cast<int32_t>(HP_NOMINAL_BASELINE_CNT) << 4;
    int32_t mad1_q4 = 32;
    uint32_t idle_samples = 0u;
    uint8_t state = 0u;
    uint16_t end_hold = 0u;
    uint16_t thr_hi = thr_hi_min_;
    uint16_t thr_lo = static_cast<uint16_t>(thr_hi_min_ >> 1);
    uint8_t mask = static_cast<uint8_t>(maf_taps_ - 1u);

    RawPulse cur{};
    uint8_t pk_state = 0u, subpeaks = 0u;
    uint16_t lmax = 0u, lmin = 0u;
    uint32_t health_flags = 0u;
    std::vector<RawPulse> raw_events;

    auto emit = [&]() {
        if (cur.width >= min_pulse_samples_) {
            uint16_t sp = subpeaks > 3u ? 3u : subpeaks;
            cur.flags = static_cast<uint16_t>((cur.flags & ~kEvfSubpeakMask) | (sp << kEvfSubpeakShift));
            raw_events.push_back(cur);
            out.cycles.l1_total_cycles += CycleCostParams::kL1PulseEmit;
        }
        state = 0u;
        end_hold = 0u;
    };

    const uint32_t n_total = static_cast<uint32_t>(samples.size());
    for (uint32_t off = 0u; off < n_total; off += kHalfBufSamples) {
        uint32_t chunk = std::min(kHalfBufSamples, n_total - off);
        uint16_t min1 = 0xFFFFu, max1 = 0u, min2 = 0xFFFFu, max2 = 0u;
        uint32_t sat1_h = 0u, sat2_h = 0u;
        out.cycles.l1_half_bufs++;
        out.cycles.l1_total_cycles += CycleCostParams::kL1HalfBufIsr;

        for (uint32_t k = 0u; k < chunk; ++k) {
            uint32_t i = off + k;
            uint16_t r1 = samples[i].ch1;
            uint16_t r2 = samples[i].ch2;
            min1 = std::min(min1, r1); max1 = std::max(max1, r1);
            min2 = std::min(min2, r2); max2 = std::max(max2, r2);
            if (r1 >= sat_level_) sat1_h++;
            if (r2 >= sat_level_) sat2_h++;
            out.cycles.l1_total_cycles += CycleCostParams::kL1SampleLoadMaf;

            uint16_t y1 = r1, y2 = r2;
            if (maf_taps_ > 1u) {
                msum1 += static_cast<uint32_t>(r1) - mb1[midx];
                msum2 += static_cast<uint32_t>(r2) - mb2[midx];
                mb1[midx] = r1;
                mb2[midx] = r2;
                midx = static_cast<uint8_t>((midx + 1u) & mask);
                if (mfilled < maf_taps_) {
                    mfilled++;
                } else {
                    y1 = static_cast<uint16_t>(msum1 >> maf_shift_);
                    y2 = static_cast<uint16_t>(msum2 >> maf_shift_);
                }
            }

            if (i == 0u) {
                bl1_q4 = static_cast<int32_t>(r1) << 4;
                bl2_q4 = static_cast<int32_t>(r2) << 4;
            }
            int32_t bl1 = bl1_q4 >> 4;
            int32_t bl2 = bl2_q4 >> 4;
            int32_t d1 = static_cast<int32_t>(y1) - bl1;
            int32_t d2 = static_cast<int32_t>(y2) - bl2;
            uint16_t rel1 = d1 > 0 ? static_cast<uint16_t>(d1) : 0u;
            uint16_t rel2 = d2 > 0 ? static_cast<uint16_t>(d2) : 0u;

            if (state == 0u) {
                out.cycles.l1_idle_samples++;
                out.cycles.l1_total_cycles += CycleCostParams::kL1IdleBaseline;
                if (idle_samples < 128u) {
                    bl1_q4 += ((static_cast<int32_t>(y1) << 4) - bl1_q4) >> 3;
                    bl2_q4 += ((static_cast<int32_t>(y2) << 4) - bl2_q4) >> 3;
                    int32_t ad = d1 < 0 ? -d1 : d1;
                    mad1_q4 += ((ad << 4) - mad1_q4) >> 4;
                    idle_samples++;
                    continue;
                }
                if (rel1 >= thr_hi) {
                    state = 1u;
                    end_hold = 0u;
                    cur = RawPulse{};
                    cur.ts_start = i;
                    cur.auc1 = rel1;
                    cur.auc2 = rel2;
                    cur.width = 1u;
                    cur.peak1 = rel1;
                    cur.peak2 = rel2;
                    cur.first_pk = rel1;
                    cur.valley = rel1;
                    if (r1 >= sat_level_) cur.flags |= kEvfSatCh1;
                    if (r2 >= sat_level_) cur.flags |= kEvfSatCh2;
                    if (bl1 < 128 || bl1 > 512) cur.flags |= kEvfDriftCh1;
                    if (bl2 < 128 || bl2 > 512) cur.flags |= kEvfDriftCh2;
                    pk_state = 0u;
                    subpeaks = 1u;
                    lmax = rel1;
                    lmin = rel1;
                } else {
                    bl1_q4 += ((static_cast<int32_t>(y1) << 4) - bl1_q4) >> 8;
                    bl2_q4 += ((static_cast<int32_t>(y2) << 4) - bl2_q4) >> 8;
                    if ((idle_samples & 7u) == 0u) {
                        out.cycles.l1_total_cycles += CycleCostParams::kL1IdleMadUpdate;
                        int32_t ad = d1 < 0 ? -d1 : d1;
                        mad1_q4 += ((ad << 4) - mad1_q4) >> 6;
                        int32_t est_hi = (6 * mad1_q4) >> 4;
                        if (est_hi < static_cast<int32_t>(thr_hi_min_)) est_hi = static_cast<int32_t>(thr_hi_min_);
                        if (est_hi > 160) est_hi = 160;
                        thr_hi = static_cast<uint16_t>(est_hi);
                        thr_lo = static_cast<uint16_t>(est_hi >> 1);
                    }
                    idle_samples++;
                }
            } else {
                out.cycles.l1_active_samples++;
                out.cycles.l1_total_cycles += CycleCostParams::kL1ActiveAccum;
                uint16_t pk_hyst = static_cast<uint16_t>(thr_hi << 1);
                if (pk_hyst < 20u) pk_hyst = 20u;
                cur.auc1 += rel1;
                cur.auc2 += rel2;
                if (rel1 > cur.peak1) cur.peak1 = rel1;
                if (rel2 > cur.peak2) cur.peak2 = rel2;
                if (r1 >= sat_level_) cur.flags |= kEvfSatCh1;
                if (r2 >= sat_level_) cur.flags |= kEvfSatCh2;
                cur.width++;

                if (pk_state == 0u) {
                    if (rel1 > lmax) {
                        lmax = rel1;
                        cur.first_pk = rel1;
                    } else if (static_cast<uint32_t>(rel1) + pk_hyst <= static_cast<uint32_t>(lmax)) {
                        cur.first_pk = lmax;
                        lmin = rel1;
                        pk_state = 1u;
                    }
                } else if (pk_state == 1u) {
                    if (rel1 < lmin) {
                        lmin = rel1;
                    } else if (rel1 >= static_cast<uint16_t>(lmin + pk_hyst)) {
                        cur.valley = lmin;
                        lmax = rel1;
                        cur.second_pk = rel1;
                        if (subpeaks < 3u) subpeaks++;
                        pk_state = 2u;
                    }
                } else if (pk_state == 2u) {
                    if (rel1 > lmax) {
                        lmax = rel1;
                        cur.second_pk = rel1;
                    } else if (static_cast<uint32_t>(rel1) + pk_hyst <= static_cast<uint32_t>(lmax)) {
                        cur.second_pk = lmax;
                        lmin = rel1;
                        pk_state = 3u;
                    }
                } else {
                    if (rel1 < lmin) {
                        lmin = rel1;
                    } else if (rel1 >= static_cast<uint16_t>(lmin + pk_hyst)) {
                        if (subpeaks < 3u) subpeaks++;
                        lmax = rel1;
                        pk_state = 2u;
                    }
                }

                if (cur.width >= max_pulse_samples_) {
                    cur.flags |= kEvfTruncEnd;
                    emit();
                } else if (rel1 < thr_lo) {
                    state = 2u;
                    end_hold++;
                    if (end_hold >= end_debounce_) emit();
                } else {
                    state = 1u;
                    end_hold = 0u;
                }
            }
        }

        if (chunk >= 64u) {
            if (max1 == min1 || min1 >= sat_level_ || max1 == 0u) health_flags |= kFlgFault1;
            if (max2 == min2 || min2 >= sat_level_ || max2 == 0u) health_flags |= kFlgFault2;
            int32_t bl1_cur = bl1_q4 >> 4;
            int32_t bl2_cur = bl2_q4 >> 4;
            if (bl1_cur < 128 || bl1_cur > 512) health_flags |= kFlgDrift1;
            if (bl2_cur < 128 || bl2_cur > 512) health_flags |= kFlgDrift2;
            if (sat1_h >= 4u && (health_flags & kFlgFault1) == 0u) health_flags |= kFlgSat1;
            if (sat2_h >= 4u && (health_flags & kFlgFault2) == 0u) health_flags |= kFlgSat2;
        }
    }
    if (state != 0u) {
        cur.flags |= kEvfTruncEnd;
        emit();
    }

    // Layer 2 state
    std::array<uint32_t, kRbcBins> rbc_hist{};
    std::array<uint32_t, kPltBins> plt_hist{};
    int32_t weff_ema = 0;
    uint32_t weff_ema_n = 0u;
    uint32_t rbc_like_seen = 0u;
    uint32_t ch2_zero_seen = 0u;
    uint32_t flags = health_flags;

    auto add_rbc_hist = [&](int32_t vol_q16) {
        int32_t bin = (vol_q16 / 65536) >> 1;
        bin = std::clamp(bin, 0, static_cast<int32_t>(kRbcBins - 1u));
        rbc_hist[bin]++;
    };
    auto add_plt_hist = [&](int32_t vol_q16) {
        int32_t bin = vol_q16 >> 15;
        bin = std::clamp(bin, 0, static_cast<int32_t>(kPltBins - 1u));
        plt_hist[bin]++;
    };

    out.events.reserve(raw_events.size());
    for (const auto& ev : raw_events) {
        uint32_t cyc = CycleCostParams::kL2Dequeue + CycleCostParams::kL2FeatureScale +
                       CycleCostParams::kL2Ch2HealthAndEma + CycleCostParams::kL2TreeGates;
        uint32_t sp = (ev.flags & kEvfSubpeakMask) >> kEvfSubpeakShift;
        int32_t h_fl = qmul(qint(static_cast<int32_t>(ev.peak1)), HP_INV_GAIN_FL_PER_CNT_Q16);
        int32_t w_us = qmul(qint(static_cast<int32_t>(ev.width)), HP_DT_US_Q16);
        int32_t weff = ev.peak1 > 0u ? qmul(qratio(ev.auc1, ev.peak1), HP_DT_US_Q16) : 0;
        int32_t ff = (ev.peak1 > 0u && ev.width > 0u) ? qratio(ev.auc1, static_cast<uint32_t>(ev.peak1) * ev.width) : 0;
        int32_t sr = ev.auc1 > 0u ? qratio(ev.auc2, ev.auc1) : 0;
        int32_t dip = 0, sym = 0;
        if (sp >= 2u && ev.first_pk > 0u && ev.second_pk > 0u) {
            cyc += CycleCostParams::kL2DipSymmetry;
            uint32_t minp = std::min(ev.first_pk, ev.second_pk);
            uint32_t maxp = std::max(ev.first_pk, ev.second_pk);
            sym = qratio(minp, maxp);
            if (ev.valley < minp) dip = qratio(minp - ev.valley, minp);
        }

        out.total_events++;
        if (h_fl >= HP_THR_RBC_LOWER_VOL_Q16 && h_fl < HP_THR_COINC_VOL_Q16) {
            rbc_like_seen++;
            if (ev.auc2 < static_cast<uint32_t>(ev.width) * 3u) ch2_zero_seen++;
        }
        if (sp <= 1u && h_fl >= HP_THR_RBC_LOWER_VOL_Q16 && h_fl < HP_THR_COINC_VOL_Q16 &&
            (ev.flags & kEvfSatCh1) == 0u && sr >= HP_THR_RBC_MIN_SRATIO_Q16) {
            if (weff_ema_n == 0u) weff_ema = weff;
            else if (weff_ema_n < 16u) weff_ema = qadd(weff_ema, (weff - weff_ema) >> 2);
            else weff_ema = qadd(weff_ema, (weff - weff_ema) >> 4);
            weff_ema_n++;
        }

        uint8_t cls = kClsUnknown, conf = 128u;
        uint16_t fmask = 0u;
        bool pushed = false;

        if ((health_flags & kFlgFault1) != 0u) {
            cls = kClsSat; conf = 250u; fmask = kFeatFault; out.sat_count++; pushed = true;
        } else if (baseline_mode_) {
            if ((ev.flags & kEvfSatCh1) != 0u) {
                cls = kClsSat; conf = 240u; fmask = kFeatSat; out.sat_count++; pushed = true;
            } else if (h_fl < HP_THR_NOISE_VOL_Q16) {
                cls = kClsNoise; conf = 200u; fmask = kFeatVol; out.noise_count++; pushed = true;
            } else if (h_fl < qint(25)) {
                cls = kClsPlt; conf = 200u; fmask = kFeatVol; out.plt_count++;
                add_plt_hist(h_fl); cyc += CycleCostParams::kL2HistogramUpdate;
            } else if (h_fl <= qint(140)) {
                cls = kClsRbc; conf = 210u; fmask = kFeatVol; out.rbc_count++;
                add_rbc_hist(h_fl); cyc += CycleCostParams::kL2HistogramUpdate;
            } else {
                cls = kClsCoinc; conf = 190u; fmask = kFeatVol; out.coincident_count++; pushed = true;
            }
        } else if (h_fl >= HP_THR_BUBBLE_VOL_Q16 && sr < HP_THR_BUBBLE_SRATIO_Q16 &&
                   (health_flags & kFlgFault2) == 0u) {
            cls = kClsBubble; conf = 242u;
            fmask = static_cast<uint16_t>(kFeatVol | kFeatSratio | ((ev.flags & kEvfSatCh1) ? kFeatSat : 0u));
            out.bubble_count++; flags |= kFlgBubble; pushed = true;
        } else if ((ev.flags & (kEvfSatCh1 | kEvfTruncStart | kEvfTruncEnd)) != 0u) {
            cls = kClsSat; conf = 245u; fmask = kFeatSat; out.sat_count++; pushed = true;
        } else if (h_fl < HP_THR_NOISE_VOL_Q16 || w_us < HP_THR_MIN_WIDTH_US_Q16) {
            cls = kClsNoise; conf = 225u; fmask = kFeatVol | kFeatWeff; out.noise_count++; pushed = true;
        } else if (sp >= 2u && dip >= HP_THR_OFFAXIS_DIP_Q16 && sym >= HP_THR_OFFAXIS_SYM_Q16 &&
                   weff >= HP_THR_OFFAXIS_WEFF_Q16 && h_fl < HP_THR_COINC_VOL_Q16) {
            cls = kClsOffAxis; conf = 232u; fmask = kFeatSubpeak | kFeatDip | kFeatWeff;
            out.off_axis_count++; pushed = true;
        } else {
            int32_t weff_thr = HP_THR_COINC_WEFF_US_Q16;
            if (weff_ema_n >= 4u) {
                int32_t ad = qadd(weff_ema, qint(3));
                if (ad > weff_thr) weff_thr = ad;
            }
            if (h_fl >= HP_THR_COINC_VOL_Q16 || weff >= weff_thr || (sp >= 2u && dip >= 6554)) {
                cls = kClsCoinc; conf = 228u;
                fmask = static_cast<uint16_t>(kFeatWeff | (h_fl >= HP_THR_COINC_VOL_Q16 ? kFeatVol : 0u) |
                                              (sp >= 2u ? kFeatSubpeak : 0u));
                out.coincident_count++; pushed = true;
            } else if (h_fl < HP_THR_PLT_UPPER_VOL_Q16) {
                if ((health_flags & kFlgFault2) != 0u) {
                    cls = kClsPlt; conf = 185u; fmask = kFeatVol | kFeatFault;
                    out.plt_count++; add_plt_hist(h_fl); pushed = true;
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else if (sr <= HP_THR_PLT_MAX_SRATIO_Q16) {
                    cls = kClsPlt; conf = 240u; fmask = kFeatVol | kFeatSratio;
                    out.plt_count++; add_plt_hist(h_fl);
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else {
                    cls = kClsUnknown; conf = 96u; fmask = kFeatVol | kFeatSratio | kFeatMarginLow;
                    out.unknown_count++; pushed = true;
                }
            } else if (h_fl >= HP_THR_RBC_LOWER_VOL_Q16) {
                if ((health_flags & kFlgFault2) != 0u) {
                    cls = kClsRbc; conf = 195u; fmask = kFeatVol | kFeatFault;
                    out.rbc_count++; add_rbc_hist(h_fl); pushed = true;
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else if (sr >= HP_THR_RBC_MIN_SRATIO_Q16) {
                    cls = kClsRbc; conf = 245u; fmask = kFeatVol | kFeatSratio;
                    out.rbc_count++; add_rbc_hist(h_fl);
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else {
                    cls = kClsUnknown; conf = 100u; fmask = kFeatVol | kFeatSratio | kFeatMarginLow;
                    out.unknown_count++; pushed = true;
                }
            } else {
                if ((health_flags & kFlgFault2) != 0u) {
                    cls = kClsUnknown; conf = 64u; fmask = kFeatVol | kFeatFault | kFeatMarginLow;
                    out.unknown_count++; pushed = true;
                } else {
                    cyc += CycleCostParams::kL2LinearOverlap;
                    int32_t score = HP_OVL_BIAS_Q16;
                    score = qadd(score, qmul(HP_OVL_W_VOL_Q16, h_fl));
                    score = qadd(score, qmul(HP_OVL_W_SRATIO_Q16, sr));
                    score = qadd(score, qmul(HP_OVL_W_WEFF_Q16, weff));
                    score = qadd(score, qmul(HP_OVL_W_FF_Q16, ff));
                    int32_t abs_s = qabs(score);
                    conf = conf_lut_lookup(abs_s);
                    fmask = kFeatVol | kFeatSratio | kFeatWeff | kFeatFf;
                    if (abs_s < HP_OVL_ABSTAIN_MARGIN_Q16) {
                        cls = kClsUnknown; fmask |= kFeatMarginLow;
                        out.unknown_count++; pushed = true;
                    } else if (score >= 0) {
                        cls = kClsRbc; out.rbc_count++; add_rbc_hist(h_fl);
                        cyc += CycleCostParams::kL2HistogramUpdate;
                    } else {
                        cls = kClsPlt; out.plt_count++; add_plt_hist(h_fl);
                        cyc += CycleCostParams::kL2HistogramUpdate;
                    }
                }
            }
        }
        if (pushed) cyc += CycleCostParams::kL2FlaggedEnqueue;
        out.cycles.record_l2_pulse(cyc);
        out.events.push_back(EventRecord{
            ev.ts_start, cls, conf, fmask, h_fl, weff, ff, sr, dip, ev.width, ev.flags
        });
    }

    // Finalize snapshot indices & flags
    if (rbc_like_seen >= 16u && ch2_zero_seen * 2u >= rbc_like_seen) flags |= kFlgFault2;
    out.weff_ema_us_q16 = weff_ema;
    out.rbc_count_corrected = out.rbc_count;
    out.plt_count_corrected = out.plt_count;

    uint32_t obs_events = out.rbc_count + out.plt_count + out.coincident_count;
    if ((flags & kFlgFault1) == 0u) {
        uint64_t sum_v = 0ULL;
        uint32_t tot_r = 0u;
        for (uint32_t i = 0u; i < kRbcBins; ++i) {
            if (rbc_hist[i]) { sum_v += static_cast<uint64_t>(2u * i + 1u) * rbc_hist[i]; tot_r += rbc_hist[i]; }
        }
        if (tot_r > 0u) {
            int32_t mean_q16 = static_cast<int32_t>((sum_v << 16) / tot_r);
            out.mcv_fl_q16 = mean_q16;
            uint64_t sum_sq_q8 = 0ULL;
            for (uint32_t i = 0u; i < kRbcBins; ++i) {
                if (rbc_hist[i]) {
                    int32_t diff_q4 = static_cast<int32_t>((2u * i + 1u) << 4) - (mean_q16 >> 12);
                    int64_t sq = static_cast<int64_t>(diff_q4) * diff_q4;
                    sum_sq_q8 += static_cast<uint64_t>(sq) * rbc_hist[i];
                }
            }
            uint32_t sd_q4 = isqrt_u64(sum_sq_q8 / tot_r);
            int32_t sd_q16 = static_cast<int32_t>(sd_q4 << 12);
            if (mean_q16 > 0) out.rdw_pct_q16 = qmul(qdiv(sd_q16, mean_q16), qint(100));
        }

        uint64_t sum_p = 0ULL;
        uint32_t tot_p = 0u;
        for (uint32_t i = 0u; i < kPltBins; ++i) {
            if (plt_hist[i]) { sum_p += static_cast<uint64_t>(2u * i + 1u) * plt_hist[i]; tot_p += plt_hist[i]; }
        }
        if (tot_p > 0u) out.mpv_fl_q16 = static_cast<int32_t>((sum_p << 14) / tot_p);

        if (out.rbc_count >= HP_MIN_RBC_FOR_INDICES) {
            if (out.mcv_fl_q16 < HP_THR_MICROCYTIC_MCV_Q16) flags |= kFlgMicro;
            if (out.mcv_fl_q16 > HP_THR_MACROCYTIC_MCV_Q16) flags |= kFlgMacro;
            if (out.rdw_pct_q16 > HP_THR_ANISO_RDW_Q16) flags |= kFlgAniso;
        }
        if (weff_ema_n >= 8u && n_total > 0u) {
            uint32_t obs_rate_hz = static_cast<uint32_t>((static_cast<uint64_t>(out.total_events) * 5000000ULL) / n_total);
            bool rate_dropped = (obs_rate_hz < 4500u);
            if ((weff_ema >= HP_THR_CLOG_WEFF_US_Q16 && rate_dropped) ||
                (weff_ema >= HP_THR_CLOG_WEFF_HARD_Q16)) {
                flags |= kFlgClog;
            }
        }

        if (n_total > 0u && obs_events > 0u) {
            uint64_t x_num = static_cast<uint64_t>(obs_events) * 50ULL;
            int32_t x_q16 = static_cast<int32_t>((x_num << 16) / n_total);
            int32_t u_q16 = poisson_lut_lookup(x_q16);
            if (u_q16 > x_q16 && u_q16 > 0) {
                out.coinc_loss_pct_q16 = qmul(qdiv(u_q16 - x_q16, u_q16), qint(100));
                if (x_q16 > 0) {
                    uint64_t cf = (static_cast<uint64_t>(u_q16) << 16) / static_cast<uint64_t>(x_q16);
                    out.rbc_count_corrected = static_cast<uint32_t>((static_cast<uint64_t>(out.rbc_count) * cf) >> 16);
                    out.plt_count_corrected = static_cast<uint32_t>((static_cast<uint64_t>(out.plt_count) * cf) >> 16);
                }
            }
            if (x_q16 >= HP_THR_POISSON_FOLD_Q16) flags |= (kFlgHighConc | kFlgAutoDilute);
        }
        if (obs_events > 0u && out.coincident_count > 0u) {
            int32_t obs_loss = qmul(qratio(out.coincident_count, obs_events), qint(100));
            if (obs_loss > out.coinc_loss_pct_q16) out.coinc_loss_pct_q16 = obs_loss;
        }
        if (out.coinc_loss_pct_q16 >= HP_THR_AUTO_DILUTE_PCT_Q16) flags |= (kFlgHighConc | kFlgAutoDilute);
    } else {
        out.rbc_count = 0u;
        out.plt_count = 0u;
        out.rbc_count_corrected = 0u;
        out.plt_count_corrected = 0u;
    }

    if (out.bubble_count > 0u) flags |= kFlgBubble;
    out.active_flags = flags;
    return out;
}

} // namespace hemopulse
