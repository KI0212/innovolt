#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"
#include "selftest.h"
#include "stm32l4_hw.h"

/* DWT cycle counter registers (ARMv7-M CoreDebug / DWT — live on STM32L4 silicon). */
#define DEMCR       (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL    (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT  (*(volatile uint32_t *)0xE0001004u)

/* Periodic telemetry summary interval in DMA half-buffers (~102.4 ms @ 5 MSPS, 512/half). */
#define HP_SUMMARY_PERIOD_HALVES  1000u

/* Static-only FreeRTOS tasks & stacks (strictly enforcing PS 01 priority hierarchy). */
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

/* Static firmware data structures (< 32 KB total SRAM enforced by stm32l476rg.ld). */
static AdcSamplePair    g_dma_buf[2][HP_DMA_HALF_SAMPLES];
static PulseEventRing   g_event_ring;
static FlaggedEventRing g_flagged_ring;
static Layer1State      g_l1;
static Layer2State      g_l2;
static Layer3State      g_l3;
static HpCmdDecoder     g_cmd_dec;

/* Boot BIST state and latched health flags. */
static volatile uint32_t g_bist_ok = 0u;
static volatile uint32_t g_bist_mask = 0u;
static volatile uint32_t g_boot_health_flags = 0u;

/* Hardware AWD1 + DMA1_Channel1 ping-pong handshake state. */
static volatile uint32_t g_awd_hit_half = 0u;
static volatile uint8_t  g_half_awd_flag[2];
static volatile uint32_t g_half_pending_mask = 0u;
static volatile uint32_t g_dma_irq_cnt = 0u;
static volatile uint32_t g_dma_te_cnt = 0u;
static volatile uint32_t g_awd_irq_cnt = 0u;
static volatile uint32_t g_awd_skipped_halves = 0u;
static volatile uint32_t g_summary_req = 0u;

/* Host-command atomic flags (set in Telemetry_Task, consumed via 3-stage drain handshake).
 * Producers NEVER call *_Ring_init() while a lower-priority consumer may be mid-pop:
 *   L1 pauses -> resets L1 -> notifies L2;
 *   L2 drains g_event_ring (sole consumer) -> pauses -> resets L2 -> notifies L3;
 *   L3 drains g_flagged_ring (sole consumer) -> resets L3 -> resumes L2 & L1. */
static volatile uint32_t g_cmd_l1_reset_req = 0u;
static volatile uint32_t g_cmd_l1_clear_fault_req = 0u;
static volatile uint32_t g_cmd_l2_reset_req = 0u;
static volatile uint32_t g_cmd_l2_clear_fault_req = 0u;
static volatile uint32_t g_cmd_l3_reset_req = 0u;
static volatile uint32_t g_l1_paused = 0u;
static volatile uint32_t g_l2_paused = 0u;

/* Live silicon DWT->CYCCNT profiling for Layer 1 (read via SWD/debugger or telemetry). */
static volatile uint32_t g_l1_max_cycles = 0u;
static volatile uint32_t g_l1_sum_cycles = 0u;
static volatile uint32_t g_l1_half_calls = 0u;

static void init_layer1_cfg(Layer1Config *cfg) {
    cfg->maf_taps = 4u;
    cfg->min_pulse_samples = 6u;
    cfg->max_pulse_samples = 512u;
    cfg->end_debounce = 4u;
    cfg->thr_hi_min = 12u;
    cfg->sat_level = 4080u;
}

/* External IRQ18 (vector slot 34): ADC1 Analog Watchdog 1 wakeup.
 * Disables AWD1IE immediately on first hit so a channel held outside the window
 * fires at most ONCE per DMA half-buffer (zero task starvation). Re-enabled in
 * DMA1_Channel1_IRQHandler when swapping half-buffers. */
void ADC1_2_IRQHandler(void) {
    if ((ADC1_ISR & ADC_ISR_AWD1) != 0u) {
        ADC1_IER &= ~ADC_IER_AWD1IE;
        ADC1_ISR = ADC_ISR_AWD1;
        g_awd_hit_half = 1u;
        g_awd_irq_cnt++;
    }
}

/* External IRQ38 (vector slot 54): USART2 TXE/RXNE interrupt ring handler. */
void USART2_IRQHandler(void) {
    stm32l4_usart2_irq_handler();
}

/* External IRQ11 (vector slot 27): DMA1_Channel1 half/full circular transfer ISR.
 * Equal NVIC priority with ADC1_2 prevents races on g_awd_hit_half and AWD1IE. */
void DMA1_Channel1_IRQHandler(void) {
    BaseType_t woken = pdFALSE;
    uint32_t isr = DMA1_ISR;
    uint32_t notify = 0u;

    if ((isr & DMA_ISR_TEIF1) != 0u) {
        DMA1_IFCR = DMA_IFCR_CTEIF1;
        g_dma_te_cnt++;
        (void)__atomic_fetch_or(&g_l1.sticky_health_flags, HP_FLG_L1_OVERRUN, __ATOMIC_RELEASE);
    }

    if ((isr & DMA_ISR_HTIF1) != 0u) {
        uint32_t prev;
        DMA1_IFCR = DMA_IFCR_CHTIF1;
        g_half_awd_flag[0] = (uint8_t)g_awd_hit_half;
        g_awd_hit_half = 0u;
        ADC1_ISR = ADC_ISR_AWD1;
        ADC1_IER |= ADC_IER_AWD1IE;
        prev = __atomic_fetch_or(&g_half_pending_mask, (1u << 0), __ATOMIC_RELEASE);
        if ((prev & (1u << 0)) != 0u) {
            g_l1.l1_overrun_cnt++;
            (void)__atomic_fetch_or(&g_l1.sticky_health_flags, HP_FLG_L1_OVERRUN, __ATOMIC_RELEASE);
        }
        g_dma_irq_cnt++;
        notify = 1u;
    }

    if ((isr & DMA_ISR_TCIF1) != 0u) {
        uint32_t prev;
        DMA1_IFCR = DMA_IFCR_CTCIF1;
        g_half_awd_flag[1] = (uint8_t)g_awd_hit_half;
        g_awd_hit_half = 0u;
        ADC1_ISR = ADC_ISR_AWD1;
        ADC1_IER |= ADC_IER_AWD1IE;
        prev = __atomic_fetch_or(&g_half_pending_mask, (1u << 1), __ATOMIC_RELEASE);
        if ((prev & (1u << 1)) != 0u) {
            g_l1.l1_overrun_cnt++;
            (void)__atomic_fetch_or(&g_l1.sticky_health_flags, HP_FLG_L1_OVERRUN, __ATOMIC_RELEASE);
        }
        g_dma_irq_cnt++;
        notify = 1u;
    }

    if (notify != 0u && g_h_l1 != (TaskHandle_t)0) {
        vTaskNotifyGiveFromISR(g_h_l1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* Layer 1 (Priority 4): woken strictly by DMA1_Channel1_IRQHandler.
 * Uses hardware ADC_AWD1 wakeup gating + fast blk4/blk8 threshold-crossing scan. */
static void Pulse_ISR_Task(void *arg) {
    uint32_t next_half = 0u;
    uint32_t halves_seen = 0u;
    (void)arg;

    stm32l4_capture_start();

    for (;;) {
        uint32_t pending = __atomic_load_n(&g_half_pending_mask, __ATOMIC_ACQUIRE);
        if (pending == 0u) {
            (void)ulTaskNotifyTake(pdFALSE, 20u);
            continue;
        }

        while (pending != 0u) {
            uint32_t half_idx;
            uint8_t  awd_hit;
            int32_t  bl1;
            int32_t  awd_hi_off;
            uint32_t c0;
            uint32_t dt;

            if (__atomic_exchange_n(&g_cmd_l1_reset_req, 0u, __ATOMIC_ACQ_REL) != 0u) {
                __atomic_store_n(&g_l1_paused, 1u, __ATOMIC_RELEASE);
                layer1_reset_run(&g_l1);
                g_l1_max_cycles = 0u;
                g_l1_sum_cycles = 0u;
                g_l1_half_calls = 0u;
                g_awd_skipped_halves = 0u;
                halves_seen = 0u;
                __atomic_store_n(&g_cmd_l2_reset_req, 1u, __ATOMIC_RELEASE);
                xTaskNotifyGive(g_h_l2);
            }
            if (__atomic_exchange_n(&g_cmd_l1_clear_fault_req, 0u, __ATOMIC_ACQ_REL) != 0u) {
                layer1_clear_faults(&g_l1);
                __atomic_store_n(&g_cmd_l2_clear_fault_req, 1u, __ATOMIC_RELEASE);
                xTaskNotifyGive(g_h_l2);
            }

            if ((pending & (1u << next_half)) != 0u) {
                half_idx = next_half;
            } else {
                half_idx = next_half ^ 1u;
            }
            next_half = half_idx ^ 1u;

            awd_hit = g_half_awd_flag[half_idx];
            (void)__atomic_fetch_and(&g_half_pending_mask, ~(1u << half_idx), __ATOMIC_ACQ_REL);

            if (__atomic_load_n(&g_l1_paused, __ATOMIC_ACQUIRE) != 0u) {
                pending = __atomic_load_n(&g_half_pending_mask, __ATOMIC_ACQUIRE);
                continue;
            }

            if (awd_hit == 0u && g_l1.state == 0u && g_l1.rearm_active == 0u && g_l1.idle_samples >= 128u) {
                g_awd_skipped_halves++;
            }

            c0 = DWT_CYCCNT;
            layer1_process_half_awd(&g_l1, g_dma_buf[half_idx], HP_DMA_HALF_SAMPLES,
                                    awd_hit, &g_event_ring);
            dt = DWT_CYCCNT - c0;
            g_l1_half_calls++;
            g_l1_sum_cycles += dt;
            if (dt > g_l1_max_cycles) {
                g_l1_max_cycles = dt;
            }

            /* Tight raw-sample AWD1 window: [1, min(sat_level - 1, bl1 + clamp(thr_hi, 12, 16))]
             * catches rail-low (0), rail-high (4095), and 2.0 fL platelets (+20 counts). */
            bl1 = g_l1.bl1_q16 >> 16;
            awd_hi_off = (int32_t)g_l1.thr_hi_cur;
            if (awd_hi_off < 12) awd_hi_off = 12;
            if (awd_hi_off > 16) awd_hi_off = 16;
            if (bl1 + awd_hi_off >= (int32_t)g_l1.cfg.sat_level) {
                awd_hi_off = (int32_t)g_l1.cfg.sat_level - 1 - bl1;
            }
            stm32l4_awd1_set_window(1, bl1 + awd_hi_off);

            halves_seen++;
            if (PulseEventRing_count(&g_event_ring) > 0u) {
                xTaskNotifyGive(g_h_l2);
            }
            if ((halves_seen % HP_SUMMARY_PERIOD_HALVES) == 0u) {
                __atomic_store_n(&g_summary_req, 1u, __ATOMIC_RELEASE);
                xTaskNotifyGive(g_h_l2);
            }

            pending = __atomic_load_n(&g_half_pending_mask, __ATOMIC_ACQUIRE);
        }
    }
}

/* Layer 2 (Priority 2): Q16.16 feature extraction, classification, and indices. */
static void Classify_Task(void *arg) {
    PulseEvent ev;
    ClassifyResult res;
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, 20u);

        if (__atomic_exchange_n(&g_cmd_l2_reset_req, 0u, __ATOMIC_ACQ_REL) != 0u) {
            /* Sole consumer drains g_event_ring safely (tail = head, never zeroes head). */
            PulseEventRing_drain(&g_event_ring);
            __atomic_store_n(&g_l2_paused, 1u, __ATOMIC_RELEASE);
            layer2_reset_run(&g_l2);
            __atomic_store_n(&g_cmd_l3_reset_req, 1u, __ATOMIC_RELEASE);
            xTaskNotifyGive(g_h_l3);
        }
        if (__atomic_exchange_n(&g_cmd_l2_clear_fault_req, 0u, __ATOMIC_ACQ_REL) != 0u) {
            layer2_clear_faults(&g_l2);
        }

        if (__atomic_load_n(&g_l2_paused, __ATOMIC_ACQUIRE) != 0u) {
            continue;
        }

        while (PulseEventRing_pop(&g_event_ring, &ev)) {
            if (__atomic_load_n(&g_cmd_l2_reset_req, __ATOMIC_ACQUIRE) != 0u) {
                break;
            }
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

        if (FlaggedEventRing_count(&g_flagged_ring) > 0u ||
            __atomic_load_n(&g_summary_req, __ATOMIC_ACQUIRE) != 0u) {
            if (__atomic_load_n(&g_summary_req, __ATOMIC_ACQUIRE) != 0u) {
                uint32_t hflags = __atomic_load_n(&g_l1.sticky_health_flags, __ATOMIC_ACQUIRE)
                                  | g_boot_health_flags;
                layer2_finalize_snapshot(&g_l2, hflags, g_l1.total_samples,
                                         g_l1.l1_drop_cnt, g_l1.l1_overrun_cnt);
            }
            xTaskNotifyGive(g_h_l3);
        }
    }
}

/* Layer 3 (Priority 1): interrupt-driven CRC-16/CCITT binary telemetry + RX command parser. */
static void Telemetry_Task(void *arg) {
    uint8_t pub_stage = 0u; /* 0=idle/histograms, 1=summary, 2=log_digest */
    uint8_t rx_byte = 0u;
    (void)arg;

    for (;;) {
        while (stm32l4_usart2_read_byte(&rx_byte) != 0) {
            uint8_t cmd = hp_cmd_decoder_feed(&g_cmd_dec, rx_byte);
            if (cmd == HP_CMD_START_RESET) {
                __atomic_store_n(&g_cmd_l1_reset_req, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&g_summary_req, 0u, __ATOMIC_RELEASE);
                pub_stage = 0u;
                xTaskNotifyGive(g_h_l1);
            } else if (cmd == HP_CMD_CLEAR_FAULTS) {
                __atomic_store_n(&g_cmd_l1_clear_fault_req, 1u, __ATOMIC_RELEASE);
            } else if (cmd == HP_CMD_REQUEST_SUMMARY) {
                __atomic_store_n(&g_summary_req, 1u, __ATOMIC_RELEASE);
                xTaskNotifyGive(g_h_l2);
            }
        }

        if (__atomic_exchange_n(&g_cmd_l3_reset_req, 0u, __ATOMIC_ACQ_REL) != 0u) {
            /* Sole consumer drains g_flagged_ring safely, resets L3, then resumes L2 & L1. */
            FlaggedEventRing_drain(&g_flagged_ring);
            layer3_reset_run(&g_l3);
            pub_stage = 0u;
            __atomic_store_n(&g_l2_paused, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&g_l1_paused, 0u, __ATOMIC_RELEASE);
            xTaskNotifyGive(g_h_l2);
            xTaskNotifyGive(g_h_l1);
        }

        if (pub_stage == 0u) {
            (void)layer3_drain_flagged(&g_l3, &g_flagged_ring, 16u,
                                       stm32l4_usart2_write_nonblock, (void *)0);
            (void)layer3_flush_pending(&g_l3, stm32l4_usart2_write_nonblock, (void *)0);
        }

        if (__atomic_load_n(&g_summary_req, __ATOMIC_ACQUIRE) != 0u) {
            if (pub_stage == 0u && g_l3.tx_len == 0u) {
                if (layer3_publish_histograms(&g_l3, &g_l2,
                                              stm32l4_usart2_write_nonblock, (void *)0) != 0) {
                    pub_stage = 1u;
                }
            } else if (pub_stage == 0u) {
                (void)layer3_flush_pending(&g_l3, stm32l4_usart2_write_nonblock, (void *)0);
            }
            if (pub_stage == 1u) {
                if (layer3_publish_summary(&g_l3, &g_l2,
                                           stm32l4_usart2_write_nonblock, (void *)0) != 0) {
                    pub_stage = 2u;
                }
            }
            if (pub_stage == 2u) {
                if (layer3_publish_log_digest(&g_l3,
                                              stm32l4_usart2_write_nonblock, (void *)0) != 0) {
                    pub_stage = 0u;
                    __atomic_store_n(&g_summary_req, 0u, __ATOMIC_RELEASE);
                }
            }
        }

        (void)ulTaskNotifyTake(pdTRUE, 5u);
    }
}

int main(void) {
    Layer1Config cfg;
    uint32_t bist_mask = 0u;
    int bist_ret;

    /* 1. Bring STM32L476RG up to 80 MHz HCLK (Flash ART + 4 WS) and init USART2 @ 2 Mbaud. */
    stm32l4_clock_80mhz_init();
    stm32l4_usart2_init();

    /* 2. Enable ARMv7-M DWT->CYCCNT for real hardware per-half L1 and per-pulse L2 profiling. */
    DEMCR |= (1u << 24);
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;

    /* 3. Run 10-point power-on BIST reusing static pipeline structures (0 extra SRAM). */
    bist_ret = hp_run_bist(&g_l1, &g_l2, &g_l3, &g_event_ring, &g_flagged_ring, &bist_mask);
    g_bist_mask = bist_mask;
    if (bist_ret != 0) {
        g_bist_ok = 1u;
    } else {
        g_bist_ok = 0u;
        g_boot_health_flags |= HP_FLG_BIST_FAIL;
    }

    /* 4. Re-initialize pipeline and command decoder cleanly after BIST. */
    PulseEventRing_init(&g_event_ring);
    FlaggedEventRing_init(&g_flagged_ring);
    init_layer1_cfg(&cfg);
    layer1_init(&g_l1, &cfg);
    layer2_init(&g_l2, 0u);
    layer3_init(&g_l3);
    hp_cmd_decoder_init(&g_cmd_dec);

    /* 5. Configure dual simultaneous ADC1+ADC2 (5 MSPS TIM2_TRGO, AWD1 Ch5) + circular DMA1_Ch1. */
    stm32l4_adc_dma_init(&g_dma_buf[0][0], 2u * HP_DMA_HALF_SAMPLES);
    stm32l4_awd1_set_window(1, 256 + 16);

    /* 6. Create static-only FreeRTOS tasks matching PS 01 priority hierarchy. */
    g_h_l1 = xTaskCreateStatic(Pulse_ISR_Task, "PulseISR", STACK_L1_WORDS,
                               (void *)0, 4u, g_stk_l1, &g_tcb_l1);
    g_h_l2 = xTaskCreateStatic(Classify_Task, "Classify", STACK_L2_WORDS,
                               (void *)0, 2u, g_stk_l2, &g_tcb_l2);
    g_h_l3 = xTaskCreateStatic(Telemetry_Task, "Telemetry", STACK_L3_WORDS,
                               (void *)0, 1u, g_stk_l3, &g_tcb_l3);

    /* 7. Enable DMA1_Channel1, ADC1_2 (equal priority 5 so no race on g_awd_hit_half / AWD1IE),
     *    and USART2 IRQ (lower priority 6 for TX/RX rings). */
    stm32l4_nvic_enable_irq(STM32L4_IRQN_DMA1_CH1, (uint8_t)configMAX_SYSCALL_INTERRUPT_PRIORITY);
    stm32l4_nvic_enable_irq(STM32L4_IRQN_ADC1_2, (uint8_t)configMAX_SYSCALL_INTERRUPT_PRIORITY);
    stm32l4_nvic_enable_irq(STM32L4_IRQN_USART2,
                            (uint8_t)((configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1u) << (8u - configPRIO_BITS)));

    vTaskStartScheduler();
    for (;;) {
    }
}
