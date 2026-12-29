#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"
#include "selftest.h"
#include "uart_cmsdk.h"

/* MPS2-AN386 hardware clock vs nominal 5 MSPS hematology reference clock. */
#define HP_MPS2_HW_CLK_HZ   25000000u
#define HP_REF_CLK_HZ       80000000u

/* DWT cycle counter registers (ARMv7-M CoreDebug / DWT). */
#define DEMCR       (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL    (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004u)

/* Cortex-M4 NVIC & Software Trigger Interrupt Register (STIR) for DMA IRQ0. */
#define NVIC_ISER0  (*(volatile uint32_t *)0xE000E100u)
#define NVIC_IPR    ((volatile uint8_t *)0xE000E400u)
#define SCB_STIR    (*(volatile uint32_t *)0xE000EF00u)
#define HP_DMA_IRQ_NUM      0u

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

/* Idle-hook WFI counter defined in freertos_hooks.c. */
extern volatile uint32_t g_idle_wfi_cnt;

/* Boot BIST status and latched health flags. */
static volatile uint32_t g_bist_ok = 0u;
static volatile uint32_t g_bist_mask = 0u;
static volatile uint32_t g_boot_health_flags = 0u;

/* Interrupt-driven DMA half-transfer ping-pong handshake state. */
static volatile uint32_t g_dma_feeder_armed = 0u;
static volatile uint32_t g_dma_tick_div = 0u;
static volatile uint32_t g_dma_write_idx = 0u;
static volatile uint32_t g_dma_read_idx = 0u;
static volatile uint32_t g_dma_irq_cnt = 0u;
static volatile uint32_t g_dma_irq_ipsr_last = 0u;

static volatile uint32_t g_run_done = 0u;
static volatile uint32_t g_l2_done = 0u;
static volatile uint32_t g_l3_peak_flagged = 0u;
static volatile uint32_t g_uart_bytes_tx = 0u;
static volatile uint32_t g_uart_frames_tx = 0u;

#ifdef HP_USE_SHARED_STREAM
#include "demo_stream.h"
#endif

static uint32_t hp_total_halves(void) {
#if defined(HP_TEST_BURST)
    return 100u;
#elif defined(HP_USE_SHARED_STREAM)
    return HP_DEMO_STREAM_HALVES;
#elif defined(HP_TEST_STALL_L3)
    /* 1 settling + 89 off-axis pulses (> 64 FlaggedEventRing cap -> forces L3 drop). */
    return 90u;
#else
    return 21u; /* 1 settling + 20 active half-buffers */
#endif
}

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
#if defined(HP_TEST_BURST)
    /* Dense burst: 3 non-overlapping pulses per 102.4 us half-buffer (~29.3k ev/s). */
    stamp_para(buf, HP_DMA_HALF_SAMPLES, 90, 28, 900, 765);
    stamp_para(buf, HP_DMA_HALF_SAMPLES, 250, 24, 110, 35);
    stamp_para(buf, HP_DMA_HALF_SAMPLES, 410, 28, 860, 731);
#elif defined(HP_TEST_STALL_L3)
    /* Every active half emits an off-axis bimodal pulse so >64 flagged events queue. */
    stamp_para(buf, HP_DMA_HALF_SAMPLES, 175, 48, 780, 624);
    stamp_para(buf, HP_DMA_HALF_SAMPLES, 255, 48, 760, 608);
#else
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
#endif
}
#endif /* HP_USE_SHARED_STREAM */

static void fill_half_buffer(AdcSamplePair *buf, uint32_t half_idx) {
#ifdef HP_USE_SHARED_STREAM
    uint32_t j;
    uint32_t base = half_idx * HP_DMA_HALF_SAMPLES;
    for (j = 0u; j < HP_DMA_HALF_SAMPLES; ++j) {
        buf[j] = HP_DEMO_STREAM[base + j];
    }
#else
    fill_demo_half(buf, half_idx);
#endif
}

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

/* Emit raw binary CRC-16/CCITT protocol bytes as hex-framed lines over UART0.
 * Called exclusively from Telemetry_Task (single writer, no interleaving). */
static uint32_t hex_uart_write(const uint8_t *data, uint32_t len, void *ctx) {
    uint32_t i;
    (void)ctx;
    uart0_puts("HPF:");
    for (i = 0u; i < len; ++i) {
        uart0_put_hex8(data[i]);
    }
    uart0_puts("\r\n");
    g_uart_bytes_tx += len;
    return len;
}

static void init_layer1_cfg(Layer1Config *cfg) {
    cfg->maf_taps = 4u;
    cfg->min_pulse_samples = 6u;
    cfg->max_pulse_samples = 512u;
    cfg->end_debounce = 4u;
    cfg->thr_hi_min = 12u;
    cfg->sat_level = 4080u;
}

/* External IRQ0 handler (vector table slot 16): runs in Handler mode (IPSR == 16).
 * Validates NVIC->FreeRTOS FromISR wakeup path with zero polling. */
void DMA_HalfTransfer_IRQHandler(void) {
    BaseType_t woken = pdFALSE;
    uint32_t ipsr;
    __asm volatile ("mrs %0, ipsr" : "=r"(ipsr));
    g_dma_irq_ipsr_last = ipsr;
    g_dma_irq_cnt++;
    if (g_h_l1 != (TaskHandle_t)0) {
        vTaskNotifyGiveFromISR(g_h_l1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* Periodic simulated DMA peripheral engine driven by FreeRTOS SysTick.
 * Fills the next ping-pong half-buffer and raises NVIC IRQ0 via SCB->STIR. */
void vApplicationTickHook(void) {
    uint32_t w;
    uint32_t r;
    if (__atomic_load_n(&g_dma_feeder_armed, __ATOMIC_ACQUIRE) == 0u) {
        return;
    }
#if !defined(HP_TEST_BURST)
    /* Deliver one DMA half-buffer every 2 ticks so Idle WFI executes between halves. */
    if ((g_dma_tick_div++ & 1u) != 0u) {
        return;
    }
#endif
    w = __atomic_load_n(&g_dma_write_idx, __ATOMIC_RELAXED);
    r = __atomic_load_n(&g_dma_read_idx, __ATOMIC_ACQUIRE);
    if (w < hp_total_halves() && (w - r) < 2u) {
        fill_half_buffer(g_dma_buf[w & 1u], w);
        __atomic_store_n(&g_dma_write_idx, w + 1u, __ATOMIC_RELEASE);
        __asm volatile ("dmb" ::: "memory");
        SCB_STIR = HP_DMA_IRQ_NUM;
    }
}

/* Layer 1: Highest priority. Woken strictly by DMA_HalfTransfer_IRQHandler. */
static void Pulse_ISR_Task(void *arg) {
    const uint32_t total_halves = hp_total_halves();
    (void)arg;

    __atomic_store_n(&g_dma_feeder_armed, 1u, __ATOMIC_RELEASE);

    for (;;) {
        uint32_t r = __atomic_load_n(&g_dma_read_idx, __ATOMIC_RELAXED);
        uint32_t w = __atomic_load_n(&g_dma_write_idx, __ATOMIC_ACQUIRE);
        if (r >= total_halves) {
            break;
        }
        if (r == w) {
            /* Zero polling: sleep until DMA_HalfTransfer_IRQHandler notifies us. */
            (void)ulTaskNotifyTake(pdFALSE, 20u);
            continue;
        }
        layer1_process_half(&g_l1, g_dma_buf[r & 1u], HP_DMA_HALF_SAMPLES, &g_event_ring);
        __atomic_store_n(&g_dma_read_idx, r + 1u, __ATOMIC_RELEASE);
        xTaskNotifyGive(g_h_l2);
    }

    __atomic_store_n(&g_dma_feeder_armed, 0u, __ATOMIC_RELEASE);
    layer1_flush(&g_l1, &g_event_ring);
    __atomic_store_n(&g_run_done, 1u, __ATOMIC_RELEASE);
    xTaskNotifyGive(g_h_l2);
    for (;;) {
        vTaskDelay(100u);
    }
}

/* Layer 2: Medium priority. Q16.16 feature extraction, classification, indices. */
static void Classify_Task(void *arg) {
    PulseEvent ev;
    ClassifyResult res;
#ifdef HP_TEST_STALL_L2
    uint32_t stalled_once = 0u;
#endif
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, 5u);
#ifdef HP_TEST_STALL_L2
        if (stalled_once == 0u && __atomic_load_n(&g_dma_irq_cnt, __ATOMIC_ACQUIRE) >= 2u) {
            stalled_once = 1u;
            /* Delay Classify_Task mid-stream so Pulse_ISR_Task preempts and fills event ring. */
            vTaskDelay(12u);
        }
#endif
        while (PulseEventRing_pop(&g_event_ring, &ev)) {
            uint32_t hflags = __atomic_load_n(&g_l1.sticky_health_flags, __ATOMIC_ACQUIRE)
                              | g_boot_health_flags;
            uint32_t c0 = DWT_CYCCNT;
            layer2_classify_event(&g_l2, &ev, hflags, &g_flagged_ring, &res);
            uint32_t dt = DWT_CYCCNT - c0;
            g_l2.classify_calls++;
            g_l2.sum_classify_cycles += dt;
            if (dt > g_l2.max_classify_cycles) {
                g_l2.max_classify_cycles = dt;
            }
        }
        if (__atomic_load_n(&g_run_done, __ATOMIC_ACQUIRE) != 0u &&
            PulseEventRing_count(&g_event_ring) == 0u) {
            uint32_t hflags = __atomic_load_n(&g_l1.sticky_health_flags, __ATOMIC_ACQUIRE)
                              | g_boot_health_flags;
            layer2_finalize_snapshot(&g_l2, hflags, g_l1.total_samples,
                                     g_l1.l1_drop_cnt, g_l1.l1_overrun_cnt);
            __atomic_store_n(&g_l2_done, 1u, __ATOMIC_RELEASE);
#ifdef HP_TEST_STALL_L3
            vTaskResume(g_h_l3);
#else
            xTaskNotifyGive(g_h_l3);
#endif
            for (;;) {
                vTaskDelay(100u);
            }
        }
    }
}

static void record_l3_peak(void) {
    uint32_t q = FlaggedEventRing_count(&g_flagged_ring);
    if (q > g_l3_peak_flagged) {
        g_l3_peak_flagged = q;
    }
}

/* Layer 3: Lowest priority. Non-blocking CRC-protected telemetry + summary printout. */
static void Telemetry_Task(void *arg) {
    StatsSnapshot snap;
    (void)arg;

    uart0_puts("HP_FRAMES_BEGIN\r\n");

    for (;;) {
        record_l3_peak();
        (void)layer3_drain_flagged(&g_l3, &g_flagged_ring, 8u, hex_uart_write, (void *)0);
        (void)layer3_flush_pending(&g_l3, hex_uart_write, (void *)0);

        if (__atomic_load_n(&g_l2_done, __ATOMIC_ACQUIRE) != 0u &&
            FlaggedEventRing_count(&g_flagged_ring) == 0u) {
            (void)layer3_publish_histograms(&g_l3, &g_l2, hex_uart_write, (void *)0);
            (void)layer3_flush_pending(&g_l3, hex_uart_write, (void *)0);
            (void)layer3_publish_summary(&g_l3, &g_l2, hex_uart_write, (void *)0);
            (void)layer3_flush_pending(&g_l3, hex_uart_write, (void *)0);
            (void)layer3_publish_log_digest(&g_l3, hex_uart_write, (void *)0);
            (void)layer3_flush_pending(&g_l3, hex_uart_write, (void *)0);
            uart0_puts("HP_FRAMES_END\r\n");

            g_uart_frames_tx = g_l3.frames_sent;
            if (layer2_read_snapshot(&g_l2, &snap)) {
                uart0_puts("HEMOPULSE_QEMU_DONE\r\n");
                uart0_puts("hw_clk_hz="); uart0_put_u32(HP_MPS2_HW_CLK_HZ);
                uart0_puts(" ref_clk_hz="); uart0_put_u32(HP_REF_CLK_HZ); uart0_puts("\r\n");
                uart0_puts("bist_ok="); uart0_put_u32(g_bist_ok);
                uart0_puts(" bist_mask="); uart0_put_u32(g_bist_mask); uart0_puts("\r\n");
                uart0_puts("samples="); uart0_put_u32(snap.samples_processed);
                uart0_puts(" total_events="); uart0_put_u32(snap.total_events); uart0_puts("\r\n");
                uart0_puts("rbc="); uart0_put_u32(snap.rbc_count);
                uart0_puts(" plt="); uart0_put_u32(snap.plt_count);
                uart0_puts(" rbc_corr="); uart0_put_u32(snap.rbc_count_corrected);
                uart0_puts(" plt_corr="); uart0_put_u32(snap.plt_count_corrected); uart0_puts("\r\n");
                uart0_puts("coinc="); uart0_put_u32(snap.coincident_count);
                uart0_puts(" off_axis="); uart0_put_u32(snap.off_axis_count);
                uart0_puts(" unknown="); uart0_put_u32(snap.unknown_count);
                uart0_puts(" noise="); uart0_put_u32(snap.noise_count);
                uart0_puts(" sat="); uart0_put_u32(snap.sat_count);
                uart0_puts(" bubble="); uart0_put_u32(snap.bubble_count); uart0_puts("\r\n");
                uart0_puts("mcv_q16="); uart0_put_i32(snap.mcv_fl_q16);
                uart0_puts(" rdw_q16="); uart0_put_i32(snap.rdw_pct_q16);
                uart0_puts(" mpv_q16="); uart0_put_i32(snap.mpv_fl_q16);
                uart0_puts(" coinc_loss_q16="); uart0_put_i32(snap.coinc_loss_pct_q16);
                uart0_puts(" weff_ema_q16="); uart0_put_i32(snap.weff_ema_us_q16); uart0_puts("\r\n");
                uart0_puts("inv_gain_q16="); uart0_put_i32(snap.inv_gain_fl_per_cnt_q16);
                uart0_puts(" log_digest="); uart0_put_u32(snap.log_digest); uart0_puts("\r\n");
                uart0_puts("flags="); uart0_put_u32(snap.active_flags);
                uart0_puts(" l1_drop="); uart0_put_u32(snap.l1_drop_cnt);
                uart0_puts(" l1_overrun="); uart0_put_u32(snap.l1_overrun_cnt);
                uart0_puts(" l2_telem_drop="); uart0_put_u32(snap.l2_telem_drop_cnt); uart0_puts("\r\n");
                uart0_puts("max_ring_depth="); uart0_put_u32((uint32_t)g_l1.max_ring_depth);
                uart0_puts(" l3_peak_flagged="); uart0_put_u32(g_l3_peak_flagged);
                uart0_puts(" max_cyccnt="); uart0_put_u32(snap.max_classify_cycles); uart0_puts("\r\n");
                uart0_puts("dma_irq_cnt="); uart0_put_u32(g_dma_irq_cnt);
                uart0_puts(" dma_irq_ipsr="); uart0_put_u32(g_dma_irq_ipsr_last);
                uart0_puts(" idle_wfi="); uart0_put_u32(g_idle_wfi_cnt); uart0_puts("\r\n");
                uart0_puts("uart_frames="); uart0_put_u32(g_uart_frames_tx);
                uart0_puts(" uart_bytes="); uart0_put_u32(g_uart_bytes_tx); uart0_puts("\r\n");
                uart0_puts("hwm_l1_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l1));
                uart0_puts(" hwm_l2_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l2));
                uart0_puts(" hwm_l3_w="); uart0_put_u32((uint32_t)uxTaskGetStackHighWaterMark(g_h_l3));
                uart0_puts("\r\n");
            }
            qemu_semihost_exit(0u);
        }
        (void)ulTaskNotifyTake(pdTRUE, 10u);
    }
}

int main(void) {
    Layer1Config cfg;
    uint32_t bist_mask = 0u;
    int bist_ret;

    uart0_init();

    /* Enable DWT->CYCCNT cycle counter for per-pulse classification timing. */
    DEMCR |= (1u << 24);
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;

    /* Run power-on BIST reusing static structures (0 extra SRAM). */
#ifndef HP_SKIP_BIST
    bist_ret = hp_run_bist(&g_l1, &g_l2, &g_l3, &g_event_ring, &g_flagged_ring, &bist_mask);
    g_bist_mask = bist_mask;
    if (bist_ret != 0) {
        g_bist_ok = 1u;
    } else {
        g_bist_ok = 0u;
        g_boot_health_flags |= HP_FLG_BIST_FAIL;
    }
#else
    bist_ret = 1;
    (void)bist_ret;
    (void)bist_mask;
    g_bist_mask = 0u;
    g_bist_ok = 1u; /* bist_ok stays 1 when boot BIST is skipped for timing measurement */
#endif

    uart0_puts("HEMOPULSE_BOOT hw_clk_hz="); uart0_put_u32(HP_MPS2_HW_CLK_HZ);
    uart0_puts(" ref_clk_hz="); uart0_put_u32(HP_REF_CLK_HZ);
    uart0_puts(" bist_ok="); uart0_put_u32(g_bist_ok);
    uart0_puts(" bist_mask="); uart0_put_u32(g_bist_mask);
    uart0_puts("\r\n");

    /* Re-initialize pipeline state cleanly after BIST. */
    PulseEventRing_init(&g_event_ring);
    FlaggedEventRing_init(&g_flagged_ring);
    init_layer1_cfg(&cfg);
    layer1_init(&g_l1, &cfg);
    layer2_init(&g_l2, 0u);
    layer3_init(&g_l3);

    /* Configure NVIC IRQ0 (DMA half-transfer) at valid FreeRTOS FromISR priority. */
    NVIC_IPR[HP_DMA_IRQ_NUM] = (uint8_t)configMAX_SYSCALL_INTERRUPT_PRIORITY;
    __asm volatile ("dsb; isb");
    NVIC_ISER0 = (1u << HP_DMA_IRQ_NUM);

    g_h_l1 = xTaskCreateStatic(Pulse_ISR_Task, "PulseISR", STACK_L1_WORDS,
                               (void *)0, 4u, g_stk_l1, &g_tcb_l1);
    g_h_l2 = xTaskCreateStatic(Classify_Task, "Classify", STACK_L2_WORDS,
                               (void *)0, 2u, g_stk_l2, &g_tcb_l2);
    g_h_l3 = xTaskCreateStatic(Telemetry_Task, "Telemetry", STACK_L3_WORDS,
                               (void *)0, 1u, g_stk_l3, &g_tcb_l3);

#ifdef HP_TEST_STALL_L3
    /* Suspend Telemetry_Task before scheduler starts; Classify_Task resumes after L2 finishes. */
    vTaskSuspend(g_h_l3);
#endif

    vTaskStartScheduler();
    for (;;) {
    }
}
