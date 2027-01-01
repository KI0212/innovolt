#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);
void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);

void Default_Handler(void) {
    for (;;) {
        __asm volatile ("wfi");
    }
}

/* Weak-aliased peripheral IRQ handlers bound in main_stm32l4.c (RM0351 Table 58). */
void DMA1_Channel1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void ADC1_2_IRQHandler(void)        __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)          __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void)        __attribute__((weak, alias("Default_Handler")));

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    volatile uint32_t *cpacr = (volatile uint32_t *)0xE000ED88u;

    /* Explicitly disable Cortex-M4 FPU (CP10/CP11 = no access). */
    *cpacr &= ~(0xFu << 20);
    __asm volatile ("dsb; isb");

    while (dst < &_edata) {
        *dst++ = *src++;
    }
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }

    (void)main();
    for (;;) {
        __asm volatile ("wfi");
    }
}

/* STM32L476RG vector table: 16 core exceptions + 82 external IRQs (RM0351 Table 58). */
__attribute__((section(".isr_vector"), used))
void (*const g_vector_table[16 + 82])(void) = {
    /* Core exceptions (slots 0..15) */
    (void (*)(void))&_estack,      /*  0: Initial MSP */
    Reset_Handler,                 /*  1: Reset */
    Default_Handler,               /*  2: NMI */
    Default_Handler,               /*  3: HardFault */
    Default_Handler,               /*  4: MemManage */
    Default_Handler,               /*  5: BusFault */
    Default_Handler,               /*  6: UsageFault */
    0, 0, 0, 0,                    /*  7..10: Reserved */
    SVC_Handler,                   /* 11: SVCall */
    Default_Handler,               /* 12: DebugMon */
    0,                             /* 13: Reserved */
    PendSV_Handler,                /* 14: PendSV */
    SysTick_Handler,               /* 15: SysTick */

    /* External IRQs 0..9 (slots 16..25) */
    Default_Handler,               /* 16 / IRQ  0: WWDG */
    Default_Handler,               /* 17 / IRQ  1: PVD_PVM */
    Default_Handler,               /* 18 / IRQ  2: TAMP_STAMP */
    Default_Handler,               /* 19 / IRQ  3: RTC_WKUP */
    Default_Handler,               /* 20 / IRQ  4: FLASH */
    Default_Handler,               /* 21 / IRQ  5: RCC */
    Default_Handler,               /* 22 / IRQ  6: EXTI0 */
    Default_Handler,               /* 23 / IRQ  7: EXTI1 */
    Default_Handler,               /* 24 / IRQ  8: EXTI2 */
    Default_Handler,               /* 25 / IRQ  9: EXTI3 */

    /* External IRQs 10..19 (slots 26..35) */
    Default_Handler,               /* 26 / IRQ 10: EXTI4 */
    DMA1_Channel1_IRQHandler,      /* 27 / IRQ 11: DMA1_Channel1 (ADC1/2 CDR circular DMA) */
    Default_Handler,               /* 28 / IRQ 12: DMA1_Channel2 */
    Default_Handler,               /* 29 / IRQ 13: DMA1_Channel3 */
    Default_Handler,               /* 30 / IRQ 14: DMA1_Channel4 */
    Default_Handler,               /* 31 / IRQ 15: DMA1_Channel5 */
    Default_Handler,               /* 32 / IRQ 16: DMA1_Channel6 */
    Default_Handler,               /* 33 / IRQ 17: DMA1_Channel7 */
    ADC1_2_IRQHandler,             /* 34 / IRQ 18: ADC1_2 (ADC_AWD1 analog watchdog wakeup) */
    Default_Handler,               /* 35 / IRQ 19: CAN1_TX */

    /* External IRQs 20..29 (slots 36..45) */
    Default_Handler,               /* 36 / IRQ 20: CAN1_RX0 */
    Default_Handler,               /* 37 / IRQ 21: CAN1_RX1 */
    Default_Handler,               /* 38 / IRQ 22: CAN1_SCE */
    Default_Handler,               /* 39 / IRQ 23: EXTI9_5 */
    Default_Handler,               /* 40 / IRQ 24: TIM1_BRK_TIM15 */
    Default_Handler,               /* 41 / IRQ 25: TIM1_UP_TIM16 */
    Default_Handler,               /* 42 / IRQ 26: TIM1_TRG_COM_TIM17 */
    Default_Handler,               /* 43 / IRQ 27: TIM1_CC */
    TIM2_IRQHandler,               /* 44 / IRQ 28: TIM2 (5 MSPS TRGO pace generator) */
    Default_Handler,               /* 45 / IRQ 29: TIM3 */

    /* External IRQs 30..39 (slots 46..55) */
    Default_Handler,               /* 46 / IRQ 30: TIM4 */
    Default_Handler,               /* 47 / IRQ 31: I2C1_EV */
    Default_Handler,               /* 48 / IRQ 32: I2C1_ER */
    Default_Handler,               /* 49 / IRQ 33: I2C2_EV */
    Default_Handler,               /* 50 / IRQ 34: I2C2_ER */
    Default_Handler,               /* 51 / IRQ 35: SPI1 */
    Default_Handler,               /* 52 / IRQ 36: SPI2 */
    Default_Handler,               /* 53 / IRQ 37: USART1 */
    USART2_IRQHandler,             /* 54 / IRQ 38: USART2 (ST-Link VCP telemetry) */
    Default_Handler,               /* 55 / IRQ 39: USART3 */

    /* External IRQs 40..49 (slots 56..65) */
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,

    /* External IRQs 50..59 (slots 66..75) */
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,

    /* External IRQs 60..69 (slots 76..85) */
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,

    /* External IRQs 70..79 (slots 86..95) */
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,

    /* External IRQs 80..81 (slots 96..97) */
    Default_Handler,               /* 96 / IRQ 80: RNG */
    Default_Handler                /* 97 / IRQ 81: FPU */
};
