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

void DMA_HalfTransfer_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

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

__attribute__((section(".isr_vector"), used))
void (*const g_vector_table[16 + 32])(void) = {
    (void (*)(void))&_estack,
    Reset_Handler,
    Default_Handler,              /* NMI */
    Default_Handler,              /* HardFault */
    Default_Handler,              /* MemManage */
    Default_Handler,              /* BusFault */
    Default_Handler,              /* UsageFault */
    0, 0, 0, 0,
    SVC_Handler,
    Default_Handler,              /* DebugMon */
    0,
    PendSV_Handler,
    SysTick_Handler,
    /* External IRQ0: simulated DMA half-transfer complete interrupt */
    DMA_HalfTransfer_IRQHandler,
    Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler
};
