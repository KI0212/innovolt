#include "hemopulse_model.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

static void print_usage(const char* prog) {
    std::fprintf(stderr,
        "Usage: %s --in <stream.bin> [--out <summary.json>] [--events <events.csv>] "
        "[--maf-taps 1|2|4|8] [--baseline-mode] [--inv-gain-q16 <q16>]\n", prog);
}

static void write_u32_array(std::FILE* of, const uint32_t* arr, size_t n) {
    std::fprintf(of, "[");
    for (size_t i = 0; i < n; ++i) {
        std::fprintf(of, "%s%u", (i == 0 ? "" : ", "), arr[i]);
    }
    std::fprintf(of, "]");
}

int main(int argc, char** argv) {
    std::string in_path, out_path, ev_path;
    uint8_t maf_taps = 4u;
    bool baseline_mode = false;
    int32_t inv_gain_q16 = 0;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--in" && i + 1 < argc) in_path = argv[++i];
        else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
        else if (a == "--events" && i + 1 < argc) ev_path = argv[++i];
        else if (a == "--maf-taps" && i + 1 < argc) maf_taps = static_cast<uint8_t>(std::atoi(argv[++i]));
        else if (a == "--baseline-mode") baseline_mode = true;
        else if (a == "--inv-gain-q16" && i + 1 < argc) inv_gain_q16 = static_cast<int32_t>(std::strtol(argv[++i], nullptr, 10));
        else { print_usage(argv[0]); return 1; }
    }
    if (in_path.empty()) { print_usage(argv[0]); return 1; }

    std::ifstream ifs(in_path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        std::fprintf(stderr, "Failed to open input: %s\n", in_path.c_str());
        return 1;
    }
    auto sz = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    size_t n_pairs = static_cast<size_t>(sz) / sizeof(hemopulse::SamplePair);
    std::vector<hemopulse::SamplePair> samples(n_pairs);
    if (n_pairs > 0 && !ifs.read(reinterpret_cast<char*>(samples.data()), static_cast<std::streamsize>(n_pairs * sizeof(hemopulse::SamplePair)))) {
        std::fprintf(stderr, "Failed to read input: %s\n", in_path.c_str());
        return 1;
    }

    hemopulse::HemoPulseModel model(maf_taps, baseline_mode, inv_gain_q16);
    auto s = model.run_stream(samples);

    if (!ev_path.empty()) {
        std::FILE* ef = std::fopen(ev_path.c_str(), "w");
        if (!ef) return 1;
        std::fprintf(ef, "ts_start,class_id,confidence_q8,feature_mask,height_fl_q16,weff_us_q16,form_factor_q16,scatter_ratio_q16,dip_depth_q16,width_samples,flags\n");
        for (const auto& e : s.events) {
            std::fprintf(ef, "%u,%u,%u,%u,%d,%d,%d,%d,%d,%u,%u\n",
                e.ts_start, e.class_id, e.confidence_q8, e.feature_mask,
                e.height_fl_q16, e.weff_us_q16, e.form_factor_q16,
                e.scatter_ratio_q16, e.dip_depth_q16, e.width_samples, e.flags);
        }
        std::fclose(ef);
    }

    double mean_l2_cyc = s.cycles.l2_events ? static_cast<double>(s.cycles.l2_total_cycles) / s.cycles.l2_events : 0.0;
    double l1_cyc_per_sample = s.samples_processed ? static_cast<double>(s.cycles.l1_polling_cycles) / s.samples_processed : 0.0;
    double l1_awd1_cyc_per_sample = s.samples_processed ? static_cast<double>(s.cycles.l1_awd1_cycles) / s.samples_processed : 0.0;
    double l1_awd1_quiet_half_frac = s.cycles.l1_half_bufs ? static_cast<double>(s.cycles.l1_awd1_quiet_halfs) / s.cycles.l1_half_bufs : 0.0;
    double est_l2_energy_nj_ldo = mean_l2_cyc * hemopulse::CycleCostParams::kLdoEnergyNjPerCycle;
    double est_l2_energy_nj_smps = mean_l2_cyc * hemopulse::CycleCostParams::kSmpsEnergyNjPerCycle;
    double l1_awd1_cyc_per_pulse = s.cycles.l2_events ? static_cast<double>(s.cycles.l1_awd1_cycles) / s.cycles.l2_events : 0.0;
    double est_total_energy_nj_ldo = (mean_l2_cyc + l1_awd1_cyc_per_pulse) * hemopulse::CycleCostParams::kLdoEnergyNjPerCycle;
    double est_total_energy_nj_smps = (mean_l2_cyc + l1_awd1_cyc_per_pulse) * hemopulse::CycleCostParams::kSmpsEnergyNjPerCycle;

    std::FILE* of = out_path.empty() ? stdout : std::fopen(out_path.c_str(), "w");
    if (!of) return 1;
    std::fprintf(of,
        "{\n"
        "  \"source\": \"cpp_model\",\n"
        "  \"samples_processed\": %u,\n"
        "  \"total_events\": %u,\n"
        "  \"rbc_count\": %u,\n"
        "  \"plt_count\": %u,\n"
        "  \"rbc_count_corrected\": %u,\n"
        "  \"plt_count_corrected\": %u,\n"
        "  \"coincident_count\": %u,\n"
        "  \"off_axis_count\": %u,\n"
        "  \"unknown_count\": %u,\n"
        "  \"noise_count\": %u,\n"
        "  \"sat_count\": %u,\n"
        "  \"bubble_count\": %u,\n"
        "  \"active_flags\": %u,\n"
        "  \"mcv_fl_q16\": %d,\n"
        "  \"rdw_pct_q16\": %d,\n"
        "  \"mpv_fl_q16\": %d,\n"
        "  \"coinc_loss_pct_q16\": %d,\n"
        "  \"weff_ema_us_q16\": %d,\n"
        "  \"inv_gain_fl_per_cnt_q16\": %d,\n"
        "  \"l1_cycles_per_sample_est\": %.2f,\n"
        "  \"l1_awd1_cycles_per_sample_est\": %.2f,\n"
        "  \"l1_awd1_quiet_half_frac\": %.4f,\n"
        "  \"l2_mean_cycles_est\": %.2f,\n"
        "  \"l2_max_cycles_est\": %u,\n"
        "  \"l2_min_cycles_est\": %u,\n"
        "  \"est_energy_nj_per_pulse_ldo\": %.2f,\n"
        "  \"est_energy_nj_per_pulse_smps\": %.2f,\n"
        "  \"est_total_energy_nj_per_pulse_ldo\": %.2f,\n"
        "  \"est_total_energy_nj_per_pulse_smps\": %.2f,\n"
        "  \"est_energy_nj_per_pulse\": %.2f,\n"
        "  \"est_total_energy_nj_per_pulse\": %.2f,\n"
        "  \"rbc_hist\": ",
        s.samples_processed, s.total_events, s.rbc_count, s.plt_count,
        s.rbc_count_corrected, s.plt_count_corrected, s.coincident_count,
        s.off_axis_count, s.unknown_count, s.noise_count, s.sat_count,
        s.bubble_count, s.active_flags, s.mcv_fl_q16, s.rdw_pct_q16,
        s.mpv_fl_q16, s.coinc_loss_pct_q16, s.weff_ema_us_q16,
        s.inv_gain_fl_per_cnt_q16,
        l1_cyc_per_sample, l1_awd1_cyc_per_sample, l1_awd1_quiet_half_frac,
        mean_l2_cyc, s.cycles.l2_max_cycles,
        s.cycles.l2_events ? s.cycles.l2_min_cycles : 0u,
        est_l2_energy_nj_ldo, est_l2_energy_nj_smps,
        est_total_energy_nj_ldo, est_total_energy_nj_smps,
        est_l2_energy_nj_ldo, est_total_energy_nj_ldo);
    write_u32_array(of, s.rbc_hist.data(), s.rbc_hist.size());
    std::fprintf(of, ",\n  \"plt_hist\": ");
    write_u32_array(of, s.plt_hist.data(), s.plt_hist.size());
    std::fprintf(of, "\n}\n");
    if (!out_path.empty()) std::fclose(of);
    return 0;
}
