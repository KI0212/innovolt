#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"
#include "mock_platform.h"

/* Static firmware RAM allocations (mirrors embedded Cortex-M4 static-only layout). */
static MockDma          g_dma;
static PulseEventRing   g_event_ring;
static FlaggedEventRing g_flagged_ring;
static Layer1State      g_l1;
static Layer2State      g_l2;
static Layer3State      g_l3;

static uint8_t          g_uart_backing[262144];
static MockUartSink     g_uart;

static void usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s --in <stream.bin> [--out <summary.json>] [--events <events.csv>] "
            "[--uart-out <frames.bin>] [--maf-taps 1|2|4|8] [--baseline-mode] "
            "[--stall-l3] [--stall-l2-ms <ms>]\n", prog);
}

static uint32_t drain_layer2(FILE *ev_fp) {
    PulseEvent ev;
    ClassifyResult res;
    uint32_t count = 0u;
    while (PulseEventRing_pop(&g_event_ring, &ev)) {
        layer2_classify_event(&g_l2, &ev, g_l1.sticky_health_flags, &g_flagged_ring, &res);
        count++;
        if (ev_fp != NULL) {
            fprintf(ev_fp, "%u,%u,%u,%u,%d,%d,%d,%d,%d,%u,%u\n",
                    ev.ts_start, res.class_id, res.confidence_q8, res.feature_mask,
                    res.feat.height_fl_q16, res.feat.weff_us_q16, res.feat.form_factor_q16,
                    res.feat.scatter_ratio_q16, res.feat.dip_depth_q16,
                    ev.width_samples, ev.flags);
        }
    }
    return count;
}

int main(int argc, char **argv) {
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *ev_path = NULL;
    const char *uart_path = NULL;
    uint8_t maf_taps = 4u;
    uint8_t baseline_mode = 0u;
    int stall_l3 = 0;
    uint32_t stall_l2_ms = 0u;
    int i;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--events") == 0 && i + 1 < argc) {
            ev_path = argv[++i];
        } else if (strcmp(argv[i], "--uart-out") == 0 && i + 1 < argc) {
            uart_path = argv[++i];
        } else if (strcmp(argv[i], "--maf-taps") == 0 && i + 1 < argc) {
            maf_taps = (uint8_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--baseline-mode") == 0) {
            baseline_mode = 1u;
        } else if (strcmp(argv[i], "--stall-l3") == 0) {
            stall_l3 = 1;
        } else if (strcmp(argv[i], "--stall-l2-ms") == 0 && i + 1 < argc) {
            stall_l2_ms = (uint32_t)atoi(argv[++i]);
        } else {
            usage(argv[0]);
            return 1;
        }
    }
    if (in_path == NULL) {
        usage(argv[0]);
        return 1;
    }

    FILE *fin = fopen(in_path, "rb");
    if (fin == NULL) {
        fprintf(stderr, "Failed to open input: %s\n", in_path);
        return 1;
    }
    fseek(fin, 0, SEEK_END);
    long fsz = ftell(fin);
    fseek(fin, 0, SEEK_SET);
    uint32_t n_pairs = (uint32_t)((size_t)fsz / sizeof(AdcSamplePair));
    AdcSamplePair *stream = (AdcSamplePair *)malloc((size_t)n_pairs * sizeof(AdcSamplePair));
    if (stream == NULL) {
        fclose(fin);
        return 1;
    }
    if (fread(stream, sizeof(AdcSamplePair), n_pairs, fin) != n_pairs) {
        fprintf(stderr, "Failed to read input: %s\n", in_path);
        free(stream);
        fclose(fin);
        return 1;
    }
    fclose(fin);

    FILE *ev_fp = NULL;
    if (ev_path != NULL) {
        ev_fp = fopen(ev_path, "w");
        if (ev_fp != NULL) {
            fprintf(ev_fp, "ts_start,class_id,confidence_q8,feature_mask,height_fl_q16,weff_us_q16,form_factor_q16,scatter_ratio_q16,dip_depth_q16,width_samples,flags\n");
        }
    }

    /* Initialize mock hardware + 3-layer firmware stack. */
    mock_dma_init(&g_dma);
    mock_uart_init(&g_uart, g_uart_backing, (uint32_t)sizeof(g_uart_backing));
    PulseEventRing_init(&g_event_ring);
    FlaggedEventRing_init(&g_flagged_ring);

    Layer1Config cfg;
    cfg.maf_taps = maf_taps;
    cfg.min_pulse_samples = 6u;
    cfg.max_pulse_samples = 512u;
    cfg.end_debounce = 4u;
    cfg.thr_hi_min = 12u;
    cfg.sat_level = 4080u;
    layer1_init(&g_l1, &cfg);
    layer2_init(&g_l2, baseline_mode);
    layer3_init(&g_l3);

    /* Simulate DMA half-transfer cadence (512 sample pairs = 102.4 us @ 5 MSPS).
     * Layer 1 ALWAYS runs first (highest priority). If stall_l2_ms > 0, Layer 2
     * is paused for that duration (in sample time) to prove L1 buffer resilience. */
    uint32_t stall_l2_samples = stall_l2_ms * 5000u; /* 5 MSPS = 5,000 samples/ms */
    uint32_t stall_start = n_pairs / 4u;
    uint32_t stall_end = stall_start + stall_l2_samples;
    uint32_t off = 0u;

    while (off < n_pairs) {
        uint32_t chunk = n_pairs - off;
        uint8_t dma_idx = 0u;
        const AdcSamplePair *half;
        if (chunk > HP_DMA_HALF_SAMPLES) {
            chunk = HP_DMA_HALF_SAMPLES;
        }
        half = mock_dma_fill_half(&g_dma, &stream[off], chunk, &dma_idx);
        (void)dma_idx;

        /* Layer 1 (highest priority): never blocked by Layer 2 or 3. */
        layer1_process_half(&g_l1, half, chunk, &g_event_ring);

        /* Layer 2 (medium priority): pauses only during injected stall test. */
        if (stall_l2_ms == 0u || off < stall_start || off >= stall_end) {
            (void)drain_layer2(ev_fp);
        }

        /* Layer 3 (lowest priority): disabled during stall-L3 test. */
        if (!stall_l3) {
            (void)layer3_drain_flagged(&g_l3, &g_flagged_ring, 8u, mock_uart_write, &g_uart);
        }
        off += chunk;
    }

    layer1_flush(&g_l1, &g_event_ring);
    (void)drain_layer2(ev_fp);
    layer2_finalize_snapshot(&g_l2, g_l1.sticky_health_flags, g_l1.total_samples,
                             g_l1.l1_drop_cnt, g_l1.l1_overrun_cnt);

    if (!stall_l3) {
        (void)layer3_drain_flagged(&g_l3, &g_flagged_ring, HP_FLAGGED_RING_CAP, mock_uart_write, &g_uart);
        (void)layer3_publish_summary(&g_l3, &g_l2, mock_uart_write, &g_uart);
    }

    if (uart_path != NULL && g_uart.len > 0u) {
        FILE *fu = fopen(uart_path, "wb");
        if (fu != NULL) {
            (void)fwrite(g_uart.buf, 1u, g_uart.len, fu);
            fclose(fu);
        }
    }
    if (ev_fp != NULL) {
        fclose(ev_fp);
    }

    StatsSnapshot snap;
    (void)layer2_read_snapshot(&g_l2, &snap);

    FILE *fout = (out_path != NULL) ? fopen(out_path, "w") : stdout;
    if (fout != NULL) {
        uint32_t static_ram_bytes = (uint32_t)(
            sizeof(g_dma.buf) + sizeof(g_event_ring) + sizeof(g_flagged_ring) +
            sizeof(g_l1) + sizeof(g_l2) + sizeof(g_l3));
        fprintf(fout,
                "{\n"
                "  \"source\": \"host_c\",\n"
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
                "  \"l1_drop_cnt\": %u,\n"
                "  \"l1_overrun_cnt\": %u,\n"
                "  \"l2_telem_drop_cnt\": %u,\n"
                "  \"max_event_ring_depth\": %u,\n"
                "  \"uart_frames_sent\": %u,\n"
                "  \"uart_bytes_sent\": %u,\n"
                "  \"fw_data_struct_bytes\": %u\n"
                "}\n",
                snap.samples_processed, snap.total_events, snap.rbc_count, snap.plt_count,
                snap.rbc_count_corrected, snap.plt_count_corrected, snap.coincident_count,
                snap.off_axis_count, snap.unknown_count, snap.noise_count, snap.sat_count,
                snap.bubble_count, snap.active_flags, snap.mcv_fl_q16, snap.rdw_pct_q16,
                snap.mpv_fl_q16, snap.coinc_loss_pct_q16, snap.weff_ema_us_q16,
                snap.l1_drop_cnt, snap.l1_overrun_cnt, snap.l2_telem_drop_cnt,
                (uint32_t)g_l1.max_ring_depth, g_l3.frames_sent, g_uart.len,
                static_ram_bytes);
        if (out_path != NULL) {
            fclose(fout);
        }
    }

    free(stream);
    return 0;
}
