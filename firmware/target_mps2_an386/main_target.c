#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"
#include "uart_cmsdk.h"

/* DWT cycle counter registers (ARMv7-M CoreDebug / DWT). */
#define DEMCR       (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL    (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004u)

/* Static-only FreeRTOS tasks & stacks (strictly enforcing PS priority hierarchy). */
#define STACK_L1_WORDS  256u
#define STACK_L2_WORDS  384u
#define STACK_L3_WORDS  384u

static StaticTask_t g_tcb_l1;
static StaticTask_t g_tcb_l2;
static StaticTask_t g_tcb_l3;
static StackType_t  g_stk_l1[STACK_L1_WORDS];
static StackType_t  g_stk_l2[STACK_L2_WORDS];
static StackType_t  g_stk_l3[STACK_L3_WORDS];

static TaskHandle_t g_h_l1;
static TaskHandle_t g_h_l2;
static TaskHandle_t g_h_l3;

/* Static firmware data structures (< 32 KB total SRAM enforced by linker). */
static AdcSamplePair    g_dma_buf[2][HP_DMA_HALF_SAMPLES];
static PulseEventRing   g_event_ring;
static FlaggedEventRing g_flagged_ring;
static Layer1State      g_l1;
static Layer2State      g_l2;
static Layer3State      g_l3;

static volatile uint32_t g_run_done = 0u;
static volatile uint32_t g_uart_bytes_tx = 0u;
static volatile uint32_t g_uart_frames_tx = 0u;

#ifndef HP_USE_SHARED_STREAM
/* Deterministic integer-only synthetic test waveform generator (zero float). */
static uint32_t g_rng = 0x12345678u;
static int32_t next_noise(void) {
    g_rng = g_rng * 1664525u + 1013904223u;
    return (int32_t)((g_rng >> 28) & 0x7u) - 3; /* approx [-3..+4] counts */
}

static uint16_t clamp_adc(int32_t v) {
    if (v < 0) return 0u;
    if (v > 4095) return 4095u;
    return (uint16_t)v;
}

/* Stamp a symmetric parabolic pulse into a DMA half-buffer (pure integer). */
static void stamp_para(AdcSamplePair *buf, uint32_t n, int32_t center, int32_t hw,
                       int32_t amp1, int32_t amp2) {
    int32_t k;
    for (k = -hw; k <= hw; ++k) {
        int32_t idx = center + k;
        if (idx >= 0 && (uint32_t)idx < n) {
            int32_t num = (hw * hw) - (k * k);
            int32_t den = hw * hw;
            int32_t v1 = (amp1 * num) / den;
            int32_t v2 = (amp2 * num) / den;
            buf[idx].ch1 = clamp_adc((int32_t)buf[idx].ch1 + v1);
            buf[idx].ch2 = clamp_adc((int32_t)buf[idx].ch2 + v2);
        }
    }
}

/* Fill one 512-sample DMA half-buffer with baseline + deterministic pulses. */
static void fill_demo_half(AdcSamplePair *buf, uint32_t half_idx) {
    uint32_t i;
    for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
        buf[i].ch1 = clamp_adc(256 + next_noise());
        buf[i].ch2 = clamp_adc(256 + next_noise());
    }
    if (half_idx == 0u) {
        return; /* Settling half-buffer */
    }
    if ((half_idx % 4u) == 1u) {
        /* Normal RBC (90 fL -> 900 counts, Ch2/Ch1 ~ 0.85) + Normal PLT (10 fL -> 100 counts, ~0.32) */
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 120, 42, 900, 765);
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 360, 26, 100, 32);
    } else if ((half_idx % 4u) == 2u) {
        /* Overlap-zone RBC fragment (26 fL, high scatter 0.82) + Giant PLT (26 fL, low scatter 0.30) */
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 130, 32, 260, 213);
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 360, 32, 260, 78);
    } else if ((half_idx % 4u) == 3u) {
        /* Off-axis M-shaped bimodal RBC (~39% central dip, continuous above thr_lo) */
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 175, 48, 780, 624);
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 255, 48, 760, 608);
    } else {
        /* Coincident tall doublet (> 145 fL) */
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 220, 50, 920, 780);
        stamp_para(buf, HP_DMA_HALF_SAMPLES, 245, 50, 880, 740);
    }
}
#endif /* HP_USE_SHARED_STREAM */

static void qemu_semihost_exit(uint32_t code) {
    /* On ARMv7-M semihosting, SYS_EXIT_EXTENDED (0x20) takes a 2-word block
     * {ADP_Stopped_ApplicationExit, exit_code} and exits QEMU cleanly with code 0. */
    static volatile uint32_t params[2];
    params[0] = 0x20026u;
    params[1] = code;
    __asm volatile (
        "mov r0, #0x20\n"
        "mov r1, %0\n"
        "bkpt #0xAB\n"
        : : "r"(params) : "r0", "r1", "memory"
    );
}

static uint32_t count_uart_write(const uint8_t *data, uint32_t len, void *ctx) {
    (void)data;
    (void)ctx;
    g_uart_bytes_tx += len;
    return len;
}

/* Layer 1: Highest priority. Zero classifier logic. Never blocks on L2/L3. */
#ifdef HP_USE_SHARED_STREAM
#include "demo_stream.h"
#endif

static void Pulse_ISR_Task(void *arg) {
    uint32_t half_idx;
#ifdef HP_USE_SHARED_STREAM
    const uint32_t total_halves = HP_DEMO_STREAM_HALVES;
#else
    const uint32_t total_halves = 21u; /* 1 settling + 20 active half-buffers */
#endif
    (void)arg;

    for (half_idx = 0u; half_idx < total_halves; ++half_idx) {
        uint8_t buf_sel = (uint8_t)(half_idx & 1u);
#ifdef HP_USE_SHARED_STREAM
        uint32_t j;
        uint32_t base = half_idx * HP_DMA_HALF_SAMPLES;
        for (j = 0u; j < HP_DMA_HALF_SAMPLES; ++j) {
            g_dma_buf[buf_sel][j] = HP_DEMO_STREAM[base + j];
        }
#else
        fill_demo_half(g_dma_buf[buf_sel], half_idx);
#endif
        layer1_process_half(&g_l1, g_dma_buf[buf_sel], HP_DMA_HALF_SAMPLES, &g_event_ring);
        xTaskNotifyGive(g_h_l2);
        vTaskDelay(1u);
    }
    layer1_flush(&g_l1, &g_event_ring);
    g_run_done = 1u;
    xTaskNotifyGive(g_h_l2);
    for (;;) {
        vTaskDelay(100u);
    }
}

/* Layer 2: Medium priority. Q16.16 feature extraction, classification, indices. */
static void Classify_Task(void *arg) {
    PulseEvent ev;
    ClassifyResult res;
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, 5u);
        while (PulseEventRing_pop(&g_event_ring, &ev)) {
            uint32_t c0 = DWT_CYCCNT;
            layer2_classify_event(&g_l2, &ev, g_l1.sticky_health_flags, &g_flagged_ring, &res);
            uint32_t dt = DWT_CYCCNT - c0;
            g_l2.classify_calls++;
            g_l2.sum_classify_cycles += dt;
            if (dt > g_l2.max_classify_cycles) {
                g_l2.max_classify_cycles = dt;
            }
        }
        if (g_run_done != 0u && PulseEventRing_count(&g_event_ring) == 0u) {
            layer2_finalize_snapshot(&g_l2, g_l1.sticky_health_flags, g_l1.total_samples,
                                     g_l1.l1_drop_cnt, g_l1.l1_overrun_cnt);
            xTaskNotifyGive(g_h_l3);
            for (;;) {
                vTaskDelay(100u);
            }
        }
    }
}

/* Layer 3: Lowest priority. Non-blocking CRC-protected telemetry + summary printout. */
static void Telemetry_Task(void *arg) {
    StatsSnapshot snap;
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, 10u);
        (void)layer3_drain_flagged(&g_l3, &g_flagged_ring, 8u, count_uart_write, (void *)0);
        if (g_run_done != 0u && FlaggedEventRing_count(&g_flagged_ring) == 0u) {
            (void)layer3_publish_summary(&g_l3, &g_l2, count_uart_write, (void *)0);
            g_uart_frames_tx = g_l3.frames_sent;
            if (layer2_read_snapshot(&g_l2, &snap)) {
                uart0_puts("HEMOPULSE_QEMU_DONE\r\n");
                uart0_puts("total_events="); uart0_put_u32(snap.total_events); uart0_puts("\r\n");
                uart0_puts("rbc="); uart0_put_u32(snap.rbc_count);
                uart0_puts(" plt="); uart0_put_u32(snap.plt_count);
                uart0_puts(" coinc="); uart0_put_u32(snap.coincident_count);
                uart0_puts(" off_axis="); uart0_put_u32(snap.off_axis_count);
                uart0_puts(" unknown="); uart0_put_u32(snap.unknown_count); uart0_puts("\r\n");
                uart0_puts("mcv_q16="); uart0_put_u32((uint32_t)snap.mcv_fl_q16);
                uart0_puts(" rdw_q16="); uart0_put_u32((uint32_t)snap.rdw_pct_q16);
                uart0_puts(" mpv_q16="); uart0_put_u32((uint32_t)snap.mpv_fl_q16); uart0_puts("\r\n");
                uart0_puts("flags="); uart0_put_u32(snap.active_flags);
                uart0_puts(" l1_drop="); uart0_put_u32(snap.l1_drop_cnt);
                uart0_puts(" max_cyccnt="); uart0_put_u32(snap.max_classify_cycles); uart0_puts("\r\n");
                uart0_puts("uart_frames="); uart0_put_u32(g_uart_frames_tx);
                uart0_puts(" uart_bytes="); uart0_put_u32(g_uart_bytes_tx); uart0_puts("\r\n");
                uart0_puts("hwm_l1_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l1));
                uart0_puts(" hwm_l2_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l2));
                uart0_puts(" hwm_l3_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l3));
                uart0_puts("\r\n");
            }
            qemu_semihost_exit(0u);
        }
    }
}

int main(void) {
    Layer1Config cfg;
    uart0_init();

    /* Enable DWT->CYCCNT cycle counter for per-pulse classification timing. */
    DEMCR |= (1u << 24);
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;

    PulseEventRing_init(&g_event_ring);
    FlaggedEventRing_init(&g_flagged_ring);

    cfg.maf_taps = 4u;
    cfg.min_pulse_samples = 6u;
    cfg.max_pulse_samples = 512u;
    cfg.end_debounce = 4u;
    cfg.thr_hi_min = 12u;
    cfg.sat_level = 4080u;
    layer1_init(&g_l1, &cfg);
    layer2_init(&g_l2, 0u);
    layer3_init(&g_l3);

    g_h_l1 = xTaskCreateStatic(Pulse_ISR_Task, "PulseISR", STACK_L1_WORDS,
                               (void *)0, 4u, g_stk_l1, &g_tcb_l1);
    g_h_l2 = xTaskCreateStatic(Classify_Task, "Classify", STACK_L2_WORDS,
                               (void *)0, 2u, g_stk_l2, &g_tcb_l2);
    g_h_l3 = xTaskCreateStatic(Telemetry_Task, "Telemetry", STACK_L3_WORDS,
                               (void *)0, 1u, g_stk_l3, &g_tcb_l3);

    vTaskStartScheduler();
    for (;;) {
    }
}
