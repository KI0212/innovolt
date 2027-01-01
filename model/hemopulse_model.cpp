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
constexpr uint32_t kRbcBins = kModelRbcHistBins;
constexpr uint32_t kPltBins = kModelPltHistBins;
constexpr uint32_t kClogWinSamples = 50000u;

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
constexpr uint32_t kFlgCalibrated = 1u << 17;
constexpr uint32_t kFlgAutoGainReduce = 1u << 18;

constexpr int32_t kQMax = 2147483647;
constexpr int32_t kQMin = -2147483647 - 1;
constexpr int32_t kWeffClogPivotQ16   = 1114112;  // 17.0 us
constexpr int32_t kWeffAdaptLoQ16     = 996147;   // 15.2 us
constexpr int32_t kWeffAdaptDeltaQ16  = 163840;   //  2.5 us
constexpr int32_t kWeffAdaptHiDelQ16  = 327680;   //  5.0 us
constexpr int32_t kOffAxisDipMaxQ16   = 42598;    //  0.65
constexpr int32_t kOffAxisMaxWidthQ16 = 3670016;  // 56.0 us
constexpr int32_t kOffAxisMaxWeffQ16  = 1736704;  // 26.5 us
constexpr int32_t kFlatTopFfMinQ16    = 28180;    //  0.43
constexpr int32_t kCoincMinFfQ16      = 19661;    //  0.30
constexpr uint64_t kPoissonIdxScaleQ16 = 23119438ULL;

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

/* Pure 32-bit unsigned ratio in Q16.16 — mirrors firmware q16_ratio_u32() bit-for-bit. */
inline int32_t qratio(uint32_t num, uint32_t den) {
    if (den == 0u) return kQMax;
    if (num <= 0xFFFFu) {
        uint32_t q = (num << 16) / den;
        return (q > static_cast<uint32_t>(kQMax)) ? kQMax : static_cast<int32_t>(q);
    }
    uint32_t q_int = num / den;
    if (q_int > 32767u) return kQMax;
    uint32_t rem = num - q_int * den;
    if (rem == 0u) return static_cast<int32_t>(q_int << 16);
    while (den > 0x00FFFFFFu) {
        rem >>= 1;
        den >>= 1;
    }
    uint32_t frac;
    if (rem >= den) {
        frac = 0xFFFFu;
    } else {
        uint32_t hi = (rem << 8) / den;
        uint32_t r2 = (rem << 8) - hi * den;
        uint32_t lo = (r2 << 8) / den;
        frac = (hi << 8) | lo;
    }
    uint32_t q = (q_int << 16) | frac;
    return (q > static_cast<uint32_t>(kQMax)) ? kQMax : static_cast<int32_t>(q);
}

inline int32_t qdiv(int32_t a, int32_t b) {
    if (b == 0) return a >= 0 ? kQMax : kQMin;
    bool neg = (a < 0) ^ (b < 0);
    uint32_t ua = a < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(a)) : static_cast<uint32_t>(a);
    uint32_t ub = b < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(b)) : static_cast<uint32_t>(b);
    uint32_t q;
    if (ua <= 0xFFFFu) {
        q = (ua << 16) / ub;
    } else {
        uint32_t qi = ua / ub;
        if (qi > 32767u) {
            q = 0x80000000u;
        } else {
            uint32_t rem = ua - qi * ub;
            if (rem == 0u) {
                q = qi << 16;
            } else {
                while (ub > 0x00FFFFFFu) {
                    rem >>= 1;
                    ub >>= 1;
                }
                uint32_t frac;
                if (rem >= ub) {
                    frac = 0xFFFFu;
                } else {
                    uint32_t hi = (rem << 8) / ub;
                    uint32_t r2 = (rem << 8) - hi * ub;
                    uint32_t lo = (r2 << 8) / ub;
                    frac = (hi << 8) | lo;
                }
                q = (qi << 16) | frac;
            }
        }
    }
    if (neg) {
        if (q >= static_cast<uint32_t>(kQMax) + 1u) return kQMin;
        return static_cast<int32_t>(-static_cast<int32_t>(q));
    }
    return q > static_cast<uint32_t>(kQMax) ? kQMax : static_cast<int32_t>(q);
}

inline int32_t norm_margin_q16(int32_t raw_margin_q16, int32_t scale_q16) {
    if (raw_margin_q16 <= 0 || scale_q16 <= 0) return 0;
    int32_t r = qdiv(raw_margin_q16, scale_q16);
    if (r > qint(1)) r = qint(1);
    return qmul(r, HP_OVL_MAX_MARGIN_Q16);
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
    uint32_t idx = static_cast<uint32_t>(abs_m) / static_cast<uint32_t>(HP_OVL_MAX_MARGIN_Q16 / HP_CONF_LUT_SIZE);
    if (idx >= HP_CONF_LUT_SIZE) idx = HP_CONF_LUT_SIZE - 1u;
    return HP_CONF_LUT[idx];
}

int32_t poisson_lut_lookup(int32_t x_q16) {
    if (x_q16 <= 0) return 0;
    if (x_q16 >= HP_THR_POISSON_X_MAX_Q16) return HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u];
    uint64_t pos_q16 = (static_cast<uint64_t>(static_cast<uint32_t>(x_q16)) * kPoissonIdxScaleQ16) >> 16;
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
    uint32_t l1_health_at_drain;
};

} // namespace

HemoPulseModel::HemoPulseModel(uint8_t maf_taps, bool baseline_mode, int32_t inv_gain_q16)
    : maf_taps_(maf_taps), baseline_mode_(baseline_mode) {
    if (maf_taps_ == 8u) maf_shift_ = 3u;
    else if (maf_taps_ == 4u) maf_shift_ = 2u;
    else if (maf_taps_ == 2u) maf_shift_ = 1u;
    else { maf_taps_ = 1u; maf_shift_ = 0u; }

    if (inv_gain_q16 > 0) {
        inv_gain_q16_ = inv_gain_q16;
        calibrated_ = (inv_gain_q16 != HP_INV_GAIN_FL_PER_CNT_Q16);
    } else {
        inv_gain_q16_ = HP_INV_GAIN_FL_PER_CNT_Q16;
        calibrated_ = false;
    }
}

ModelSummary HemoPulseModel::run_stream(const std::vector<SamplePair>& samples) {
    ModelSummary out{};
    out.samples_processed = static_cast<uint32_t>(samples.size());
    out.inv_gain_fl_per_cnt_q16 = inv_gain_q16_;

    // Layer 1 state (mirrors firmware/common/layer1_capture.c bit-for-bit)
    std::array<uint16_t, 8> mb1{}, mb2{};
    uint32_t msum1 = 0u, msum2 = 0u;
    uint8_t midx = 0u, mfilled = 0u;
    int32_t bl1_q16 = static_cast<int32_t>(HP_NOMINAL_BASELINE_CNT) << 16;
    int32_t bl2_q16 = static_cast<int32_t>(HP_NOMINAL_BASELINE_CNT) << 16;
    int32_t mad1_q16 = 2 << 16;
    uint32_t idle_samples = 0u;
    uint8_t state = 0u;
    uint8_t rearm = 0u;
    uint16_t rearm_min = 0u;
    uint16_t end_hold = 0u;
    uint16_t thr_hi = thr_hi_min_;
    uint16_t thr_lo = static_cast<uint16_t>(thr_hi_min_ >> 1);
    uint8_t mask = static_cast<uint8_t>(maf_taps_ - 1u);
    uint8_t ch1_flat_streak = 0u, ch2_flat_streak = 0u;

    RawPulse cur{};
    uint8_t pk_state = 0u, subpeaks = 0u;
    uint16_t lmax = 0u, lmin = 0u;
    uint32_t health_flags = 0u;
    std::vector<RawPulse> raw_events;

    auto emit = [&]() {
        if (cur.width >= min_pulse_samples_) {
            uint16_t sp = subpeaks > 3u ? 3u : subpeaks;
            cur.flags = static_cast<uint16_t>((cur.flags & ~kEvfSubpeakMask) | (sp << kEvfSubpeakShift));
            cur.l1_health_at_drain = 0xFFFFFFFFu;
            raw_events.push_back(cur);
            out.cycles.l1_total_cycles += CycleCostParams::kL1PulseEmit;
        }
        state = 0u;
        end_hold = 0u;
    };

    auto update_extrema = [&](uint16_t rel1, uint32_t pk_hyst) {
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
            } else if (static_cast<uint32_t>(rel1) >= static_cast<uint32_t>(lmin) + pk_hyst) {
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
            } else if (static_cast<uint32_t>(rel1) >= static_cast<uint32_t>(lmin) + pk_hyst) {
                if (subpeaks < 3u) subpeaks++;
                lmax = rel1;
                pk_state = 2u;
            }
        }
    };

    auto update_health = [&](uint32_t chunk, uint16_t min1, uint16_t max1,
                             uint16_t min2, uint16_t max2,
                             uint32_t sat1_h, uint32_t sat2_h,
                             uint32_t sat_thr, uint8_t flat_req) {
        if (chunk >= 64u) {
            bool flat1 = (max1 == min1) || (min1 >= sat_level_) || (max1 == 0u);
            bool flat2 = (max2 == min2) || (min2 >= sat_level_) || (max2 == 0u);
            if (flat1) { if (ch1_flat_streak < 255u) ch1_flat_streak++; } else ch1_flat_streak = 0u;
            if (flat2) { if (ch2_flat_streak < 255u) ch2_flat_streak++; } else ch2_flat_streak = 0u;
            if (ch1_flat_streak >= flat_req) health_flags |= kFlgFault1;
            if (ch2_flat_streak >= flat_req) health_flags |= kFlgFault2;
            int32_t bl1_cur = bl1_q16 >> 16;
            int32_t bl2_cur = bl2_q16 >> 16;
            if ((health_flags & kFlgFault1) != 0u) health_flags &= ~kFlgDrift1;
            else if (bl1_cur < 128 || bl1_cur > 512) health_flags |= kFlgDrift1;
            if ((health_flags & kFlgFault2) != 0u) health_flags &= ~kFlgDrift2;
            else if (bl2_cur < 128 || bl2_cur > 512) health_flags |= kFlgDrift2;
            if (sat1_h >= sat_thr && (health_flags & kFlgFault1) == 0u) health_flags |= kFlgSat1;
            if (sat2_h >= sat_thr && (health_flags & kFlgFault2) == 0u) health_flags |= kFlgSat2;
        }
    };

    const uint32_t n_total = static_cast<uint32_t>(samples.size());
    for (uint32_t off = 0u; off < n_total; off += kHalfBufSamples) {
        uint32_t chunk = std::min(kHalfBufSamples, n_total - off);
        const uint64_t half_l1_start = out.cycles.l1_total_cycles;
        const bool awd_idle_warmed = (state == 0u && rearm == 0u && idle_samples >= 128u);
        const int32_t awd_bl1 = bl1_q16 >> 16;
        const int32_t awd_thr = std::min(16, std::max(12, static_cast<int32_t>(thr_hi)));
        const int32_t awd_lo = 1;
        const int32_t awd_hi = std::min(static_cast<int32_t>(sat_level_) - 1, awd_bl1 + awd_thr);
        bool awd_triggered = false;
        for (uint32_t k = 0u; k < chunk; ++k) {
            int32_t r1 = static_cast<int32_t>(samples[off + k].ch1);
            if (r1 >= awd_hi || r1 < awd_lo) { awd_triggered = true; break; }
        }
        out.cycles.l1_half_bufs++;
        out.cycles.l1_total_cycles += CycleCostParams::kL1HalfBufIsr;

        bool used_blk4 = false;
        uint32_t orig_off = off;
        uint32_t orig_chunk = chunk;
        if (maf_taps_ == 4u && chunk >= 16u && (chunk & 3u) == 0u) {
            uint32_t warm_off = 0u;
            if (idle_samples < 128u) {
                uint32_t rem = 128u - idle_samples;
                uint32_t take = std::min(rem, chunk);
                uint32_t end = take & ~3u;
                if (off == 0u && end > 0u) {
                    bl1_q16 = static_cast<int32_t>(samples[0].ch1) << 16;
                    bl2_q16 = static_cast<int32_t>(samples[0].ch2) << 16;
                }
                for (uint32_t w = 0u; w < end; w += 4u) {
                    int32_t y1 = static_cast<int32_t>(samples[off + w].ch1);
                    int32_t y2 = static_cast<int32_t>(samples[off + w].ch2);
                    int32_t d1 = y1 - (bl1_q16 >> 16);
                    int32_t ad = (d1 < 0 ? -d1 : d1) >> 1;
                    bl1_q16 += ((y1 << 16) - bl1_q16) >> 2;
                    bl2_q16 += ((y2 << 16) - bl2_q16) >> 2;
                    mad1_q16 += ((ad << 16) - mad1_q16) >> 3;
                }
                int32_t est_hi = (6 * (mad1_q16 >> 12)) >> 4;
                if (est_hi < static_cast<int32_t>(thr_hi_min_)) est_hi = static_cast<int32_t>(thr_hi_min_);
                if (est_hi > 160) est_hi = 160;
                thr_hi = static_cast<uint16_t>(est_hi);
                thr_lo = static_cast<uint16_t>(est_hi >> 1);
                idle_samples += end;
                warm_off = end;
            }
            const uint32_t blk_off = off + warm_off;
            const uint32_t blk_chunk = chunk - warm_off;
            if (blk_chunk == 0u) {
                continue;
            }
            if (blk_chunk >= 16u) {
                used_blk4 = true;
                off = blk_off;
                chunk = blk_chunk;
            } else {
                off = blk_off;
                chunk = blk_chunk;
            }
        }
        if (used_blk4) {
            uint32_t i = 0u;
            uint32_t sat1_half = 0u, sat2_half = 0u;
            uint32_t idle_scanned = 0u;
            uint32_t back_guard = 0u;
            const uint32_t base_total = off;
            const int32_t bl1 = bl1_q16 >> 16;
            const int32_t bl2 = bl2_q16 >> 16;
            const uint32_t thr_lo_base = thr_lo;
            const uint32_t sat_x4 = static_cast<uint32_t>(sat_level_) << 2;
            uint32_t pk_hyst = static_cast<uint32_t>(thr_hi << 1);
            if (pk_hyst < 20u) pk_hyst = 20u;
            int32_t hi_cnt = bl1 + static_cast<int32_t>(thr_hi);
            if (hi_cnt >= static_cast<int32_t>(sat_level_)) hi_cnt = static_cast<int32_t>(sat_level_) - 1;
            if (hi_cnt < 2) hi_cnt = 2;
            uint32_t span = static_cast<uint32_t>(hi_cnt) - 1u;

            auto try_open = [&](uint32_t pos, uint16_t sub_base) -> bool {
                uint32_t s1 = static_cast<uint32_t>(samples[off + pos].ch1) +
                              samples[off + pos + 1u].ch1 + samples[off + pos + 2u].ch1 + samples[off + pos + 3u].ch1;
                int32_t d1 = static_cast<int32_t>(s1 >> 2) - bl1;
                uint16_t rel1 = d1 > 0 ? static_cast<uint16_t>(d1) : 0u;
                if (rel1 < thr_hi) return false;
                uint32_t s2 = static_cast<uint32_t>(samples[off + pos].ch2) +
                              samples[off + pos + 1u].ch2 + samples[off + pos + 2u].ch2 + samples[off + pos + 3u].ch2;
                int32_t d2 = static_cast<int32_t>(s2 >> 2) - bl2;
                uint16_t rel2 = d2 > 0 ? static_cast<uint16_t>(d2) : 0u;
                uint16_t sub1 = (sub_base > 0u && rel1 > sub_base) ? static_cast<uint16_t>(rel1 - sub_base) : rel1;
                uint16_t flg = 0u;
                if (s1 >= sat_x4 || samples[off + pos].ch1 >= sat_level_) { sat1_half += 4u; flg |= kEvfSatCh1; }
                if (s2 >= sat_x4 || samples[off + pos].ch2 >= sat_level_) { sat2_half += 4u; flg |= kEvfSatCh2; }
                if (bl1 < 128 || bl1 > 512) flg |= kEvfDriftCh1;
                if (bl2 < 128 || bl2 > 512) flg |= kEvfDriftCh2;
                state = 1u;
                cur = RawPulse{};
                cur.ts_start = base_total + pos;
                cur.auc1 = static_cast<uint32_t>(sub1) << 2;
                cur.auc2 = static_cast<uint32_t>(rel2) << 2;
                cur.width = 4u;
                cur.peak1 = sub1;
                cur.peak2 = rel2;
                cur.flags = flg;
                pk_state = 0u;
                subpeaks = 1u;
                lmax = sub1;
                lmin = sub1;
                cur.first_pk = sub1;
                cur.valley = sub1;
                return true;
            };

            auto consume_active = [&](uint32_t pos) -> uint32_t {
                uint32_t end_aligned = chunk & ~3u;
                uint32_t auc1 = cur.auc1 >> 2;
                uint32_t auc2 = cur.auc2 >> 2;
                uint32_t width = cur.width;
                uint32_t pk1 = cur.peak1;
                uint32_t pk2 = cur.peak2;
                while (pos + 8u <= end_aligned) {
                    uint32_t c0 = samples[off + pos].ch1, c1 = samples[off + pos + 2u].ch1;
                    uint32_t c2 = samples[off + pos + 4u].ch1, c3 = samples[off + pos + 6u].ch1;
                    uint32_t s1 = c0 + c1 + c2 + c3;
                    uint32_t s2 = static_cast<uint32_t>(samples[off + pos].ch2) +
                                  samples[off + pos + 2u].ch2 + samples[off + pos + 4u].ch2 + samples[off + pos + 6u].ch2;
                    int32_t d1 = static_cast<int32_t>(s1 >> 2) - bl1;
                    int32_t d2 = static_cast<int32_t>(s2 >> 2) - bl2;
                    uint32_t rel1 = d1 > 0 ? static_cast<uint32_t>(d1) : 0u;
                    uint32_t rel2 = d2 > 0 ? static_cast<uint32_t>(d2) : 0u;
                    uint32_t thr_lo_dyn = pk1 >> 4;
                    if (thr_lo_dyn < thr_lo_base) thr_lo_dyn = thr_lo_base;
                    auc1 += rel1 << 1;
                    auc2 += rel2 << 1;
                    if (rel1 > pk1) {
                        uint32_t p01 = (c0 + c1) >> 1;
                        uint32_t p23 = (c2 + c3) >> 1;
                        uint32_t pmax = std::max(p01, p23);
                        int32_t dp = static_cast<int32_t>(pmax) - bl1;
                        uint32_t p_rel = dp > 0 ? static_cast<uint32_t>(dp) : rel1;
                        pk1 = std::max(pk1, p_rel);
                    }
                    if (rel2 > pk2) pk2 = rel2;
                    if (s1 >= sat_x4) { sat1_half += 8u; cur.flags |= kEvfSatCh1; }
                    if (s2 >= sat_x4) { sat2_half += 8u; cur.flags |= kEvfSatCh2; }
                    width += 8u;
                    update_extrema(static_cast<uint16_t>(rel1), pk_hyst);
                    out.cycles.l1_active_samples += 8u;
                    out.cycles.l1_total_cycles += CycleCostParams::kL1ActiveAccum;
                    pos += 8u;
                    if (width >= max_pulse_samples_ || rel1 < thr_lo_dyn) {
                        if (width >= max_pulse_samples_) cur.flags |= kEvfTruncEnd;
                        cur.auc1 = auc1 << 2;
                        cur.auc2 = auc2 << 2;
                        cur.width = static_cast<uint16_t>(width);
                        cur.peak1 = static_cast<uint16_t>(pk1);
                        cur.peak2 = static_cast<uint16_t>(pk2);
                        emit();
                        if (rel1 >= thr_lo_base) { rearm = 1u; rearm_min = static_cast<uint16_t>(rel1); }
                        else { rearm = 0u; rearm_min = 0u; }
                        return pos;
                    }
                }
                if (pos + 4u <= end_aligned) {
                    uint32_t s1 = static_cast<uint32_t>(samples[off + pos].ch1) +
                                  samples[off + pos + 1u].ch1 + samples[off + pos + 2u].ch1 + samples[off + pos + 3u].ch1;
                    uint32_t s2 = static_cast<uint32_t>(samples[off + pos].ch2) +
                                  samples[off + pos + 1u].ch2 + samples[off + pos + 2u].ch2 + samples[off + pos + 3u].ch2;
                    int32_t d1 = static_cast<int32_t>(s1 >> 2) - bl1;
                    int32_t d2 = static_cast<int32_t>(s2 >> 2) - bl2;
                    uint32_t rel1 = d1 > 0 ? static_cast<uint32_t>(d1) : 0u;
                    uint32_t rel2 = d2 > 0 ? static_cast<uint32_t>(d2) : 0u;
                    uint32_t thr_lo_dyn = pk1 >> 4;
                    if (thr_lo_dyn < thr_lo_base) thr_lo_dyn = thr_lo_base;
                    auc1 += rel1;
                    auc2 += rel2;
                    if (rel1 > pk1) pk1 = rel1;
                    if (rel2 > pk2) pk2 = rel2;
                    if (s1 >= sat_x4) { sat1_half += 4u; cur.flags |= kEvfSatCh1; }
                    if (s2 >= sat_x4) { sat2_half += 4u; cur.flags |= kEvfSatCh2; }
                    width += 4u;
                    update_extrema(static_cast<uint16_t>(rel1), pk_hyst);
                    out.cycles.l1_active_samples += 4u;
                    out.cycles.l1_total_cycles += CycleCostParams::kL1ActiveAccum;
                    pos += 4u;
                    if (width >= max_pulse_samples_ || rel1 < thr_lo_dyn) {
                        if (width >= max_pulse_samples_) cur.flags |= kEvfTruncEnd;
                        cur.auc1 = auc1 << 2;
                        cur.auc2 = auc2 << 2;
                        cur.width = static_cast<uint16_t>(width);
                        cur.peak1 = static_cast<uint16_t>(pk1);
                        cur.peak2 = static_cast<uint16_t>(pk2);
                        emit();
                        rearm = (rel1 >= thr_lo_base) ? 1u : 0u;
                        rearm_min = (rel1 >= thr_lo_base) ? static_cast<uint16_t>(rel1) : 0u;
                        return pos;
                    }
                }
                cur.auc1 = auc1 << 2;
                cur.auc2 = auc2 << 2;
                cur.width = static_cast<uint16_t>(width);
                cur.peak1 = static_cast<uint16_t>(pk1);
                cur.peak2 = static_cast<uint16_t>(pk2);
                return pos;
            };

            while (i + 3u < chunk) {
                if (state != 0u) { i = consume_active(i); continue; }
                if (rearm != 0u) {
                    uint32_t s1 = static_cast<uint32_t>(samples[off + i].ch1) +
                                  samples[off + i + 1u].ch1 + samples[off + i + 2u].ch1 + samples[off + i + 3u].ch1;
                    int32_t d1 = static_cast<int32_t>(s1 >> 2) - bl1;
                    uint16_t rel1 = d1 > 0 ? static_cast<uint16_t>(d1) : 0u;
                    uint16_t rmin = rearm_min;
                    if (rel1 < thr_lo_base) {
                        rearm = 0u; rearm_min = 0u; i += 4u; idle_scanned += 4u;
                    } else if (rel1 <= rmin) {
                        rearm_min = rel1; i += 4u;
                    } else if (static_cast<uint32_t>(rel1) >= static_cast<uint32_t>(rmin) + static_cast<uint32_t>(thr_hi << 1)) {
                        rearm = 0u; rearm_min = 0u;
                        if (try_open(i, rmin)) { i += 4u; i = consume_active(i); }
                        else i += 4u;
                    } else {
                        i += 4u;
                    }
                    continue;
                }
                while (i + 15u < chunk) {
                    uint32_t a = static_cast<uint32_t>(samples[off + i].ch1) - 1u;
                    uint32_t b = static_cast<uint32_t>(samples[off + i + 4u].ch1) - 1u;
                    uint32_t c = static_cast<uint32_t>(samples[off + i + 8u].ch1) - 1u;
                    uint32_t d = static_cast<uint32_t>(samples[off + i + 12u].ch1) - 1u;
                    if ((a | b | c | d) > span) {
                        if (a > span) break;
                        if (b > span) { i += 4u; idle_scanned += 4u; break; }
                        if (c > span) { i += 8u; idle_scanned += 8u; break; }
                        i += 12u; idle_scanned += 12u; break;
                    }
                    i += 16u;
                    idle_scanned += 16u;
                }
                if (i + 3u >= chunk) break;
                if (static_cast<uint32_t>(samples[off + i].ch1) - 1u <= span) {
                    i += 4u; idle_scanned += 4u; continue;
                }
                if (i >= back_guard + 4u) {
                    i -= 4u;
                    back_guard = i + 8u;
                    if (idle_scanned >= 4u) idle_scanned -= 4u;
                } else {
                    back_guard = i + 4u;
                }
                if (try_open(i, 0u)) { i += 4u; i = consume_active(i); }
                else { i += 4u; idle_scanned += 4u; }
            }

            idle_samples += idle_scanned;
            out.cycles.l1_idle_samples += idle_scanned;
            out.cycles.l1_total_cycles += (static_cast<uint64_t>(idle_scanned) * CycleCostParams::kL1SampleLoadMaf) >> 2;
            if (state != 0u && chunk >= 4u) {
                msum1 = 0u; msum2 = 0u;
                for (uint32_t k = 0u; k < 4u; ++k) {
                    mb1[k] = samples[off + chunk - 4u + k].ch1;
                    mb2[k] = samples[off + chunk - 4u + k].ch2;
                    msum1 += mb1[k];
                    msum2 += mb2[k];
                }
                midx = 0u; mfilled = 4u;
            }

            // 4-point skewed health, baseline, and MAD update (exact match to update_health_4pt)
            uint16_t min1 = 0xFFFFu, max1 = 0u, min2 = 0xFFFFu, max2 = 0u;
            uint32_t sat1_cnt = sat1_half, sat2_cnt = sat2_half;
            uint32_t step = (chunk >= 4u) ? (chunk >> 2) : 1u;
            uint32_t pts = (chunk >= 4u) ? 4u : chunk;
            uint32_t mad_hits = 0u;
            for (uint32_t k = 0u; k < pts; ++k) {
                uint32_t idx = (chunk >= 64u) ? (k * step + (k << 2) + k) : (k * step);
                uint16_t r1 = samples[off + idx].ch1;
                uint16_t r2 = samples[off + idx].ch2;
                int32_t d1 = static_cast<int32_t>(r1) - (bl1_q16 >> 16);
                int32_t d2 = static_cast<int32_t>(r2) - (bl2_q16 >> 16);
                min1 = std::min(min1, r1); max1 = std::max(max1, r1);
                min2 = std::min(min2, r2); max2 = std::max(max2, r2);
                if (sat1_half == 0u && r1 >= sat_level_) sat1_cnt++;
                if (sat2_half == 0u && r2 >= sat_level_) sat2_cnt++;
                if (r1 > 0u && r1 < sat_level_ && d1 < static_cast<int32_t>(thr_hi)) {
                    bl1_q16 += ((static_cast<int32_t>(r1) << 16) - bl1_q16) >> 3;
                    int32_t ad = (d1 < 0 ? -d1 : d1) >> 1;
                    mad1_q16 += ((ad << 16) - mad1_q16) >> 4;
                    mad_hits++;
                }
                if (r2 > 0u && r2 < sat_level_ && d2 < static_cast<int32_t>(thr_hi)) {
                    bl2_q16 += ((static_cast<int32_t>(r2) << 16) - bl2_q16) >> 3;
                }
            }
            if (chunk >= 64u) {
                if ((ch1_flat_streak < 3u) &&
                    ((max1 == min1) || (min1 >= sat_level_) || (max1 == 0u))) {
                    for (uint32_t j = 0u; j < chunk; ++j) {
                        uint16_t v = samples[off + j].ch1;
                        if (v < min1) min1 = v;
                        if (v > max1) max1 = v;
                        if ((max1 != min1) && (min1 < sat_level_) && (max1 != 0u)) break;
                    }
                }
                if ((ch2_flat_streak < 3u) &&
                    ((max2 == min2) || (min2 >= sat_level_) || (max2 == 0u))) {
                    for (uint32_t j = 0u; j < chunk; ++j) {
                        uint16_t v = samples[off + j].ch2;
                        if (v < min2) min2 = v;
                        if (v > max2) max2 = v;
                        if ((max2 != min2) && (min2 < sat_level_) && (max2 != 0u)) break;
                    }
                }
            }
            if (mad_hits > 0u) {
                int32_t est_hi = (6 * (mad1_q16 >> 12)) >> 4;
                if (est_hi < static_cast<int32_t>(thr_hi_min_)) est_hi = static_cast<int32_t>(thr_hi_min_);
                if (est_hi > 160) est_hi = 160;
                thr_hi = static_cast<uint16_t>(est_hi);
                thr_lo = static_cast<uint16_t>(est_hi >> 1);
            }
            update_health(chunk, min1, max1, min2, max2, sat1_cnt, sat2_cnt, 4u, 3u);
            off = orig_off;
            chunk = orig_chunk;
        } else {
            uint16_t min1 = 0xFFFFu, max1 = 0u, min2 = 0xFFFFu, max2 = 0u;
            uint32_t sat1_h = 0u, sat2_h = 0u;
            for (uint32_t k = 0u; k < chunk; ++k) {
                uint32_t i = off + k;
                uint16_t r1 = samples[i].ch1;
                uint16_t r2 = samples[i].ch2;
                min1 = std::min(min1, r1); max1 = std::max(max1, r1);
                min2 = std::min(min2, r2); max2 = std::max(max2, r2);
                if (r1 >= sat_level_) sat1_h++;
                if (r2 >= sat_level_) sat2_h++;
                uint16_t y1 = r1, y2 = r2;
                if (maf_taps_ > 1u) {
                    msum1 += static_cast<uint32_t>(r1) - mb1[midx];
                    msum2 += static_cast<uint32_t>(r2) - mb2[midx];
                    mb1[midx] = r1;
                    mb2[midx] = r2;
                    midx = static_cast<uint8_t>((midx + 1u) & mask);
                    if (mfilled < maf_taps_) mfilled++;
                    else {
                        y1 = static_cast<uint16_t>(msum1 >> maf_shift_);
                        y2 = static_cast<uint16_t>(msum2 >> maf_shift_);
                    }
                }
                if (i == 0u) {
                    bl1_q16 = static_cast<int32_t>(r1) << 16;
                    bl2_q16 = static_cast<int32_t>(r2) << 16;
                }
                int32_t bl1 = bl1_q16 >> 16;
                int32_t bl2 = bl2_q16 >> 16;
                int32_t d1 = static_cast<int32_t>(y1) - bl1;
                int32_t d2 = static_cast<int32_t>(y2) - bl2;
                uint16_t rel1 = d1 > 0 ? static_cast<uint16_t>(d1) : 0u;
                uint16_t rel2 = d2 > 0 ? static_cast<uint16_t>(d2) : 0u;
                if (state == 0u) {
                    out.cycles.l1_idle_samples++;
                    if (idle_samples < 128u) {
                        bl1_q16 += ((static_cast<int32_t>(y1) << 16) - bl1_q16) >> 3;
                        bl2_q16 += ((static_cast<int32_t>(y2) << 16) - bl2_q16) >> 3;
                        int32_t ad = d1 < 0 ? -d1 : d1;
                        mad1_q16 += ((ad << 16) - mad1_q16) >> 4;
                        idle_samples++;
                        continue;
                    }
                    if (rel1 >= thr_hi) {
                        state = 1u; end_hold = 0u; cur = RawPulse{};
                        cur.ts_start = i; cur.auc1 = rel1; cur.auc2 = rel2;
                        cur.width = 1u; cur.peak1 = rel1; cur.peak2 = rel2;
                        cur.first_pk = rel1; cur.valley = rel1;
                        if (r1 >= sat_level_) cur.flags |= kEvfSatCh1;
                        if (r2 >= sat_level_) cur.flags |= kEvfSatCh2;
                        if (bl1 < 128 || bl1 > 512) cur.flags |= kEvfDriftCh1;
                        if (bl2 < 128 || bl2 > 512) cur.flags |= kEvfDriftCh2;
                        pk_state = 0u; subpeaks = 1u; lmax = rel1; lmin = rel1;
                    } else {
                        bl1_q16 += ((static_cast<int32_t>(y1) << 16) - bl1_q16) >> 8;
                        if (rel2 < thr_hi) bl2_q16 += ((static_cast<int32_t>(y2) << 16) - bl2_q16) >> 8;
                        if ((idle_samples & 7u) == 0u) {
                            int32_t ad = d1 < 0 ? -d1 : d1;
                            mad1_q16 += ((ad << 16) - mad1_q16) >> 6;
                            int32_t est_hi = (6 * (mad1_q16 >> 12)) >> 4;
                            if (est_hi < static_cast<int32_t>(thr_hi_min_)) est_hi = static_cast<int32_t>(thr_hi_min_);
                            if (est_hi > 160) est_hi = 160;
                            thr_hi = static_cast<uint16_t>(est_hi);
                            thr_lo = static_cast<uint16_t>(est_hi >> 1);
                        }
                        idle_samples++;
                    }
                } else {
                    out.cycles.l1_active_samples++;
                    uint16_t pk_hyst = static_cast<uint16_t>(thr_hi << 1);
                    if (pk_hyst < 20u) pk_hyst = 20u;
                    cur.auc1 += rel1; cur.auc2 += rel2;
                    if (rel1 > cur.peak1) cur.peak1 = rel1;
                    if (rel2 > cur.peak2) cur.peak2 = rel2;
                    if (r1 >= sat_level_) cur.flags |= kEvfSatCh1;
                    if (r2 >= sat_level_) cur.flags |= kEvfSatCh2;
                    cur.width++;
                    update_extrema(rel1, pk_hyst);
                    if (cur.width >= max_pulse_samples_) { cur.flags |= kEvfTruncEnd; emit(); }
                    else if (rel1 < thr_lo) {
                        state = 2u; end_hold++;
                        if (end_hold >= end_debounce_) emit();
                    } else { state = 1u; end_hold = 0u; }
                }
            }
            update_health(chunk, min1, max1, min2, max2, sat1_h, sat2_h, 4u, 1u);
            off = orig_off;
            chunk = orig_chunk;
        }

        const uint64_t half_polling_cyc = out.cycles.l1_total_cycles - half_l1_start;
        if (!awd_idle_warmed || awd_triggered) {
            out.cycles.l1_awd1_cycles += half_polling_cyc;
        } else {
            out.cycles.l1_awd1_cycles += CycleCostParams::kL1Awd1QuietHalf;
            out.cycles.l1_awd1_quiet_halfs++;
        }
        for (size_t eidx = raw_events.size(); eidx > 0u; --eidx) {
            if (raw_events[eidx - 1u].l1_health_at_drain != 0xFFFFFFFFu) break;
            raw_events[eidx - 1u].l1_health_at_drain = health_flags;
        }
    }
    out.cycles.l1_polling_cycles = out.cycles.l1_total_cycles;
    if (state != 0u) {
        cur.flags |= kEvfTruncEnd;
        emit();
    }
    for (size_t eidx = raw_events.size(); eidx > 0u; --eidx) {
        if (raw_events[eidx - 1u].l1_health_at_drain != 0xFFFFFFFFu) break;
        raw_events[eidx - 1u].l1_health_at_drain = health_flags;
    }

    // Layer 2 state
    std::array<uint32_t, kRbcBins> rbc_hist{};
    std::array<uint32_t, kPltBins> plt_hist{};
    int32_t weff_ema = 0;
    uint32_t weff_ema_n = 0u;
    uint32_t rbc_like_seen = 0u, ch2_zero_seen = 0u;
    uint16_t ch2_consec_zero = 0u;
    bool ch2_fault_latched = false;
    uint32_t flags = health_flags | (calibrated_ ? kFlgCalibrated : 0u);

    uint32_t cur_win_idx = 0u, cur_win_events = 0u;
    uint32_t win_cnt_0 = 0u, win_cnt_last = 0u;
    bool has_win_0 = false, has_win_last = false;

    auto add_rbc_hist = [&](int32_t vol_q16) {
        int32_t bin = std::clamp((vol_q16 / 65536) >> 1, 0, static_cast<int32_t>(kRbcBins - 1u));
        rbc_hist[bin]++;
    };
    auto add_plt_hist = [&](int32_t vol_q16) {
        int32_t bin = std::clamp(vol_q16 >> 15, 0, static_cast<int32_t>(kPltBins - 1u));
        plt_hist[bin]++;
    };

    out.events.reserve(raw_events.size());
    for (const auto& ev : raw_events) {
        uint32_t cyc = CycleCostParams::kL2Dequeue + CycleCostParams::kL2FeatureScale +
                       CycleCostParams::kL2Ch2HealthAndEma + CycleCostParams::kL2ClogWindowUpdate +
                       CycleCostParams::kL2TreeGates;
        uint32_t sp = (ev.flags & kEvfSubpeakMask) >> kEvfSubpeakShift;
        int32_t h_fl = qmul(qint(static_cast<int32_t>(ev.peak1)), inv_gain_q16_);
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

        uint32_t widx = ev.ts_start / kClogWinSamples;
        if (widx == cur_win_idx) cur_win_events++;
        else {
            if (!has_win_0) { if (cur_win_events > 0u) { win_cnt_0 = cur_win_events; has_win_0 = true; } }
            else { win_cnt_last = cur_win_events; has_win_last = true; }
            if (widx > cur_win_idx + 1u && has_win_0) { win_cnt_last = 0u; has_win_last = true; }
            cur_win_idx = widx; cur_win_events = 1u;
        }

        out.total_events++;
        if (h_fl >= HP_THR_RBC_LOWER_VOL_Q16 && h_fl < HP_THR_COINC_VOL_Q16) {
            rbc_like_seen++;
            if (ev.auc2 < static_cast<uint32_t>(ev.width) * 3u) {
                ch2_zero_seen++;
                if (ch2_consec_zero < 65535u) ch2_consec_zero++;
            } else {
                ch2_consec_zero = 0u;
            }
        }
        if (ch2_consec_zero >= 12u || (rbc_like_seen >= 16u && ch2_zero_seen * 2u >= rbc_like_seen)) {
            ch2_fault_latched = true;
            flags |= kFlgFault2;
        }
        bool ch2_fault = ((ev.l1_health_at_drain & kFlgFault2) != 0u) || ch2_fault_latched;

        if (sp <= 1u && h_fl >= HP_THR_RBC_LOWER_VOL_Q16 && h_fl < HP_THR_COINC_VOL_Q16 &&
            (ev.flags & kEvfSatCh1) == 0u && (ch2_fault || sr >= HP_THR_RBC_MIN_SRATIO_Q16)) {
            if (weff_ema_n == 0u) weff_ema = weff;
            else if (weff_ema_n < 16u) weff_ema = qadd(weff_ema, (weff - weff_ema) >> 2);
            else weff_ema = qadd(weff_ema, (weff - weff_ema) >> 4);
            weff_ema_n++;
        }

        uint8_t cls = kClsUnknown, conf = HP_CONF_LUT[0];
        uint16_t fmask = 0u;
        bool pushed = false;

        if ((ev.l1_health_at_drain & kFlgFault1) != 0u) {
            cls = kClsSat; conf = conf_lut_lookup(HP_OVL_MAX_MARGIN_Q16); fmask = kFeatFault;
            out.sat_count++; pushed = true;
        } else if (baseline_mode_) {
            if ((ev.flags & kEvfSatCh1) != 0u) {
                cls = kClsSat; conf = conf_lut_lookup(HP_OVL_MAX_MARGIN_Q16); fmask = kFeatSat;
                out.sat_count++; pushed = true;
            } else if (h_fl < HP_THR_NOISE_VOL_Q16) {
                cls = kClsNoise; conf = conf_lut_lookup(norm_margin_q16(HP_THR_NOISE_VOL_Q16 - h_fl, qint(1)));
                fmask = kFeatVol; out.noise_count++; pushed = true;
            } else if (h_fl < qint(25)) {
                cls = kClsPlt; conf = conf_lut_lookup(norm_margin_q16(qint(25) - h_fl, qint(10)));
                fmask = kFeatVol; out.plt_count++; add_plt_hist(h_fl); cyc += CycleCostParams::kL2HistogramUpdate;
            } else if (h_fl <= qint(140)) {
                int32_t m = std::min(norm_margin_q16(h_fl - qint(25), qint(25)),
                                     norm_margin_q16(qint(140) - h_fl, qint(25)));
                cls = kClsRbc; conf = conf_lut_lookup(m); fmask = kFeatVol; out.rbc_count++;
                add_rbc_hist(h_fl); cyc += CycleCostParams::kL2HistogramUpdate;
            } else {
                cls = kClsCoinc; conf = conf_lut_lookup(norm_margin_q16(h_fl - qint(140), qint(25)));
                fmask = kFeatVol; out.coincident_count++; pushed = true;
            }
        } else if (h_fl >= HP_THR_BUBBLE_VOL_Q16 && sr < HP_THR_BUBBLE_SRATIO_Q16 && !ch2_fault) {
            int32_t mv = norm_margin_q16(h_fl - HP_THR_BUBBLE_VOL_Q16, qint(25));
            int32_t ms = norm_margin_q16(HP_THR_BUBBLE_SRATIO_Q16 - sr, 6554);
            cls = kClsBubble; conf = conf_lut_lookup(std::min(mv, ms));
            fmask = static_cast<uint16_t>(kFeatVol | kFeatSratio | ((ev.flags & kEvfSatCh1) ? kFeatSat : 0u));
            out.bubble_count++; flags |= kFlgBubble; pushed = true;
        } else if ((ev.flags & kEvfSatCh1) != 0u) {
            cls = kClsSat; conf = conf_lut_lookup(HP_OVL_MAX_MARGIN_Q16); fmask = kFeatSat;
            out.sat_count++; pushed = true;
        } else if ((ev.flags & (kEvfTruncStart | kEvfTruncEnd)) != 0u) {
            cls = kClsCoinc; conf = conf_lut_lookup(norm_margin_q16(w_us - qint(40), qint(40)));
            fmask = kFeatWeff | kFeatVol; out.coincident_count++; pushed = true;
        } else if (h_fl < HP_THR_NOISE_VOL_Q16 || w_us < HP_THR_MIN_WIDTH_US_Q16) {
            int32_t mv = norm_margin_q16(HP_THR_NOISE_VOL_Q16 - h_fl, qint(1));
            int32_t mw = norm_margin_q16(HP_THR_MIN_WIDTH_US_Q16 - w_us, 52429);
            cls = kClsNoise; conf = conf_lut_lookup(std::max(mv, mw));
            fmask = kFeatVol | kFeatWeff; out.noise_count++; pushed = true;
        } else if (sp >= 2u && dip >= HP_THR_OFFAXIS_DIP_Q16 && dip <= kOffAxisDipMaxQ16 &&
                   sym >= HP_THR_OFFAXIS_SYM_Q16 &&
                   weff >= HP_THR_OFFAXIS_WEFF_Q16 && weff <= kOffAxisMaxWeffQ16 &&
                   w_us <= kOffAxisMaxWidthQ16 &&
                   h_fl < HP_THR_COINC_VOL_Q16) {
            int32_t md = std::min(norm_margin_q16(dip - HP_THR_OFFAXIS_DIP_Q16, 13107),
                                  norm_margin_q16(kOffAxisDipMaxQ16 - dip, 13107));
            int32_t ms = norm_margin_q16(sym - HP_THR_OFFAXIS_SYM_Q16, 13107);
            int32_t mv = norm_margin_q16(HP_THR_COINC_VOL_Q16 - h_fl, qint(25));
            cls = kClsOffAxis; conf = conf_lut_lookup(std::min(std::min(md, ms), mv));
            fmask = kFeatSubpeak | kFeatDip | kFeatWeff;
            out.off_axis_count++;
            out.rbc_count++; // Off-axis M-shape is still an RBC; volume excluded from rbc_hist.
            pushed = true;
        } else {
            int32_t weff_thr = HP_THR_COINC_WEFF_US_Q16;
            if (weff_ema_n >= 4u) {
                if (weff_ema >= kWeffClogPivotQ16) {
                    int32_t ad = qadd(weff_ema, kWeffAdaptHiDelQ16);
                    if (ad > weff_thr) weff_thr = ad;
                } else {
                    int32_t ad = qadd(weff_ema, kWeffAdaptDeltaQ16);
                    if (ad < kWeffAdaptLoQ16) ad = kWeffAdaptLoQ16;
                    if (ad < weff_thr) weff_thr = ad;
                }
            }
            bool flat_top_coinc = (weff_ema < kWeffClogPivotQ16 && h_fl >= qint(120) && ff >= kFlatTopFfMinQ16);
            bool weff_coinc = (weff >= weff_thr && ff >= kCoincMinFfQ16);
            if (h_fl >= HP_THR_COINC_VOL_Q16 || weff_coinc || flat_top_coinc ||
                (sp >= 2u && dip >= 6554)) {
                int32_t mv = norm_margin_q16(h_fl - HP_THR_COINC_VOL_Q16, qint(25));
                int32_t mw = weff_coinc ? norm_margin_q16(weff - weff_thr, qint(3)) : 0;
                int32_t md = (sp >= 2u) ? norm_margin_q16(dip - 6554, 13107) : 0;
                int32_t mf = flat_top_coinc ? norm_margin_q16(ff - kFlatTopFfMinQ16, 6554) : 0;
                cls = kClsCoinc; conf = conf_lut_lookup(std::max(std::max(mv, mw), std::max(md, mf)));
                fmask = static_cast<uint16_t>(
                    kFeatWeff |
                    ((h_fl >= HP_THR_COINC_VOL_Q16 || flat_top_coinc) ? kFeatVol : 0u) |
                    (flat_top_coinc ? kFeatFf : 0u) |
                    (sp >= 2u ? kFeatSubpeak : 0u));
                out.coincident_count++; pushed = true;
            } else if (h_fl < HP_THR_PLT_UPPER_VOL_Q16) {
                int32_t mv = std::min(norm_margin_q16(HP_THR_PLT_UPPER_VOL_Q16 - h_fl, qint(6)),
                                      norm_margin_q16(h_fl - HP_THR_NOISE_VOL_Q16, qint(4)));
                if (ch2_fault) {
                    cls = kClsPlt; conf = conf_lut_lookup(mv >> 1); fmask = kFeatVol | kFeatFault;
                    out.plt_count++; add_plt_hist(h_fl); pushed = true;
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else if (sr <= HP_THR_PLT_MAX_SRATIO_Q16) {
                    int32_t ms = norm_margin_q16(HP_THR_PLT_MAX_SRATIO_Q16 - sr, 16384);
                    cls = kClsPlt; conf = conf_lut_lookup(std::min(mv, ms));
                    fmask = kFeatVol | kFeatSratio;
                    out.plt_count++; add_plt_hist(h_fl);
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else {
                    int32_t ms = norm_margin_q16(sr - HP_THR_PLT_MAX_SRATIO_Q16, 16384);
                    cls = kClsUnknown; conf = conf_lut_lookup(ms >> 2);
                    fmask = kFeatVol | kFeatSratio | kFeatMarginLow;
                    out.unknown_count++; pushed = true;
                }
            } else if (h_fl >= HP_THR_RBC_LOWER_VOL_Q16) {
                int32_t mv = std::min(norm_margin_q16(h_fl - HP_THR_RBC_LOWER_VOL_Q16, qint(20)),
                                      norm_margin_q16(HP_THR_COINC_VOL_Q16 - h_fl, qint(25)));
                if (ch2_fault) {
                    cls = kClsRbc; conf = conf_lut_lookup(mv >> 1); fmask = kFeatVol | kFeatFault;
                    out.rbc_count++; add_rbc_hist(h_fl); pushed = true;
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else if (sr >= HP_THR_RBC_MIN_SRATIO_Q16) {
                    int32_t ms = norm_margin_q16(sr - HP_THR_RBC_MIN_SRATIO_Q16, 16384);
                    cls = kClsRbc; conf = conf_lut_lookup(std::min(mv, ms));
                    fmask = kFeatVol | kFeatSratio;
                    out.rbc_count++; add_rbc_hist(h_fl);
                    cyc += CycleCostParams::kL2HistogramUpdate;
                } else {
                    int32_t ms = norm_margin_q16(HP_THR_RBC_MIN_SRATIO_Q16 - sr, 16384);
                    cls = kClsUnknown; conf = conf_lut_lookup(ms >> 2);
                    fmask = kFeatVol | kFeatSratio | kFeatMarginLow;
                    out.unknown_count++; pushed = true;
                }
            } else {
                if (ch2_fault) {
                    cls = kClsUnknown; conf = HP_CONF_LUT[0]; fmask = kFeatVol | kFeatFault | kFeatMarginLow;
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

    if (ch2_fault_latched || ch2_consec_zero >= 12u ||
        (rbc_like_seen >= 16u && ch2_zero_seen * 2u >= rbc_like_seen)) {
        ch2_fault_latched = true;
        flags |= kFlgFault2;
    }
    out.weff_ema_us_q16 = weff_ema;
    out.rbc_count_corrected = out.rbc_count;
    out.plt_count_corrected = out.plt_count;
    out.rbc_hist = rbc_hist;
    out.plt_hist = plt_hist;

    uint32_t obs_single = out.rbc_count + out.plt_count;
    uint32_t obs_events = obs_single + out.coincident_count;
    if ((flags & kFlgFault1) == 0u) {
        uint32_t obs_rate_hz = (n_total > 0u)
            ? static_cast<uint32_t>((static_cast<uint64_t>(out.total_events) * 5000000ULL) / n_total)
            : 0u;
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
            uint32_t w0 = win_cnt_0, wl = win_cnt_last;
            bool hw0 = has_win_0, hwl = has_win_last;
            if (hw0 && cur_win_idx >= 1u && n_total >= cur_win_idx * kClogWinSamples + 45000u) {
                wl = cur_win_events; hwl = true;
            }
            bool rate_drop_rel = (hw0 && hwl && w0 >= 12u && (wl * 4u <= w0 * 3u));
            bool rate_dropped = rate_drop_rel || (obs_rate_hz < 4500u && weff_ema >= HP_THR_CLOG_WEFF_US_Q16);
            if ((weff_ema >= HP_THR_CLOG_WEFF_US_Q16 && rate_dropped) ||
                (weff_ema >= HP_THR_CLOG_WEFF_HARD_Q16)) {
                flags |= kFlgClog;
            }
        }

        bool sat_corrupted_conc = ((flags & (kFlgSat1 | kFlgSat2)) != 0u) &&
                                  (out.sat_count * 4u >= out.total_events) &&
                                  (obs_rate_hz < 12000u);
        if (sat_corrupted_conc ||
            (((flags & (kFlgSat1 | kFlgSat2)) != 0u) &&
             out.total_events > 0u &&
             (static_cast<uint64_t>(out.sat_count) * 20ULL >=
              static_cast<uint64_t>(out.total_events) * 3ULL))) {
            flags |= kFlgAutoGainReduce;
        }
        if (!sat_corrupted_conc) {
            uint32_t n_poisson = obs_events;
            if (n_total > 0u && obs_events > 0u) {
                uint64_t x_num = static_cast<uint64_t>(obs_events) * 50ULL;
                int32_t x_q16 = static_cast<int32_t>((x_num << 16) / n_total);
                int32_t u_q16 = poisson_lut_lookup(x_q16);
                if (u_q16 > x_q16 && u_q16 > 0 && x_q16 > 0) {
                    out.coinc_loss_pct_q16 = qmul(qdiv(u_q16 - x_q16, u_q16), qint(100));
                    n_poisson = static_cast<uint32_t>(
                        (static_cast<uint64_t>(obs_events) * static_cast<uint32_t>(u_q16)) /
                        static_cast<uint32_t>(x_q16));
                }
                if (x_q16 >= HP_THR_POISSON_FOLD_Q16) flags |= (kFlgHighConc | kFlgAutoDilute);
            }
            if (obs_events > 0u && out.coincident_count > 0u) {
                int32_t obs_loss = qmul(qratio(out.coincident_count, obs_events), qint(100));
                if (obs_loss > out.coinc_loss_pct_q16) out.coinc_loss_pct_q16 = obs_loss;
            }
            if (out.coinc_loss_pct_q16 >= HP_THR_AUTO_DILUTE_PCT_Q16) {
                flags |= (kFlgHighConc | kFlgAutoDilute);
            }
            if (out.coincident_count > 0u || n_poisson > obs_events) {
                uint32_t coinc = out.coincident_count;
                uint32_t n_doublet = obs_single + 2u * coinc;
                uint32_t n_target = n_doublet;
                uint32_t rbc_bias = coinc >> 1;
                if (obs_single > 0u && coinc > 0u) {
                    uint32_t n_geom = static_cast<uint32_t>(
                        (static_cast<uint64_t>(obs_events) * static_cast<uint64_t>(obs_events) +
                         static_cast<uint64_t>(obs_single >> 1)) /
                        static_cast<uint64_t>(obs_single));
                    uint32_t cap = obs_events * 4u;
                    if (n_geom > cap) n_geom = cap;
                    if (n_geom > n_target) n_target = n_geom;
                }
                if (n_poisson > n_target && coinc > 0u) {
                    uint32_t cap = obs_events * 4u;
                    n_target = (n_poisson > cap) ? cap : n_poisson;
                }
                if (n_target > obs_single) {
                    uint32_t rem = n_target - obs_single - rbc_bias;
                    uint32_t add_rbc = rem;
                    uint32_t add_plt = 0u;
                    if (obs_single > 0u) {
                        add_rbc = static_cast<uint32_t>(
                            (static_cast<uint64_t>(rem) * static_cast<uint64_t>(out.rbc_count) +
                             static_cast<uint64_t>(obs_single >> 1)) /
                            static_cast<uint64_t>(obs_single));
                        add_plt = rem - add_rbc;
                    }
                    out.rbc_count_corrected = out.rbc_count + rbc_bias + add_rbc;
                    out.plt_count_corrected = out.plt_count + add_plt;
                }
            }
        }
    } else {
        out.rbc_count = 0u;
        out.plt_count = 0u;
        out.rbc_count_corrected = 0u;
        out.plt_count_corrected = 0u;
        out.mcv_fl_q16 = 0;
        out.rdw_pct_q16 = 0;
        out.mpv_fl_q16 = 0;
        out.coinc_loss_pct_q16 = 0;
        out.rbc_hist.fill(0u);
        out.plt_hist.fill(0u);
    }

    if (out.bubble_count > 0u) flags |= kFlgBubble;
    out.active_flags = flags;
    return out;
}

} // namespace hemopulse
