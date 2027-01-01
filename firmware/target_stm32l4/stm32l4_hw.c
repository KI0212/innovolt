#include "stm32l4_hw.h"

/* Cortex-M4 NVIC registers. */
#define NVIC_ISER_BASE  ((volatile uint32_t *)0xE000E100u)
#define NVIC_IPR_BASE   ((volatile uint8_t *)0xE000E400u)

/* Small busy-wait (~20 us at 80 MHz for ADC internal voltage regulator startup). */
static void delay_cycles(uint32_t loops) {
    while (loops-- > 0u) {
        __asm volatile ("nop");
    }
}

void stm32l4_clock_80mhz_init(void) {
    /* 1. Enable PWR clock and ensure Voltage Scaling Range 1 (required for 80 MHz). */
    RCC_APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC_APB1ENR1;
    PWR_CR1 = (PWR_CR1 & ~PWR_CR1_VOS_MASK) | PWR_CR1_VOS_RANGE1;
    while ((PWR_SR2 & PWR_SR2_VOSF) != 0u) {
    }

    /* 2. Enable Flash ART Accelerator (prefetch + I-cache + D-cache) and 4 wait states
     *    before raising SYSCLK above 64 MHz (RM0351 Table 11, Vcore Range 1). */
    FLASH_ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_4WS;
    while ((FLASH_ACR & 0x7u) != FLASH_ACR_LATENCY_4WS) {
    }

    /* 3. Enable HSI16 (16 MHz internal RC oscillator) and wait for stability. */
    RCC_CR |= RCC_CR_HSION;
    while ((RCC_CR & RCC_CR_HSIRDY) == 0u) {
    }

    /* 4. Configure PLL: HSI16 (16 MHz) / PLLM(2) = 8 MHz -> * PLLN(20) = 160 MHz VCO
     *    -> / PLLR(2) = 80.000 MHz SYSCLK/HCLK/PCLK1/PCLK2. */
    RCC_CR &= ~RCC_CR_PLLON;
    while ((RCC_CR & RCC_CR_PLLRDY) != 0u) {
    }
    RCC_PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI |
                  RCC_PLLCFGR_PLLM_2 |
                  RCC_PLLCFGR_PLLN_20 |
                  RCC_PLLCFGR_PLLR_2 |
                  RCC_PLLCFGR_PLLREN;

    RCC_CR |= RCC_CR_PLLON;
    while ((RCC_CR & RCC_CR_PLLRDY) == 0u) {
    }

    /* 5. Keep HPRE=/1, PPRE1=/1, PPRE2=/1 and switch SYSCLK to PLL. */
    RCC_CFGR = (RCC_CFGR & ~0x3FF0u & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_PLL;
    while ((RCC_CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_PLL) {
    }
}

void stm32l4_usart2_init(void) {
    uint32_t moder;
    uint32_t ospeedr;
    uint32_t afrl;

    /* Enable GPIOA (AHB2) and USART2 (APB1) clocks. */
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC_APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC_APB1ENR1;

    /* PA2 = USART2_TX (AF7), PA3 = USART2_RX (AF7) — Nucleo-L476RG ST-Link VCP. */
    moder = GPIOA_MODER;
    moder &= ~((0x3u << (2u * 2u)) | (0x3u << (3u * 2u)));
    moder |= (0x2u << (2u * 2u)) | (0x2u << (3u * 2u));
    GPIOA_MODER = moder;

    ospeedr = GPIOA_OSPEEDR;
    ospeedr &= ~((0x3u << (2u * 2u)) | (0x3u << (3u * 2u)));
    ospeedr |= (0x2u << (2u * 2u)) | (0x2u << (3u * 2u));
    GPIOA_OSPEEDR = ospeedr;

    afrl = GPIOA_AFRL;
    afrl &= ~((0xFu << (2u * 4u)) | (0xFu << (3u * 4u)));
    afrl |= (7u << (2u * 4u)) | (7u << (3u * 4u));
    GPIOA_AFRL = afrl;

    /* Disable USART2 during configuration; 80 MHz / 115200 = 694.44 -> BRR = 694. */
    USART2_CR1 = 0u;
    USART2_BRR = 694u;
    USART2_CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

uint32_t stm32l4_usart2_write_nonblock(const uint8_t *data, uint32_t len, void *ctx) {
    uint32_t i = 0u;
    (void)ctx;
    while (i < len && (USART2_ISR & USART_ISR_TXE) != 0u) {
        USART2_TDR = (uint32_t)data[i];
        i++;
    }
    return i;
}

static void adc_wakeup_and_calibrate(volatile uint32_t *cr, volatile uint32_t *isr) {
    /* Exit deep power-down and enable internal voltage regulator. */
    *cr &= ~ADC_CR_DEEPPWD;
    *cr |= ADC_CR_ADVREGEN;
    delay_cycles(400u); /* >= 20 us at 80 MHz (t_ADCVREG_STUP). */

    /* Single-ended calibration before ADEN=1. */
    *cr &= ~ADC_CR_ADCALDIF;
    *cr |= ADC_CR_ADCAL;
    while ((*cr & ADC_CR_ADCAL) != 0u) {
    }

    /* Enable ADC and wait for ADRDY. */
    *isr = ADC_ISR_ADRDY;
    *cr |= ADC_CR_ADEN;
    while ((*isr & ADC_ISR_ADRDY) == 0u) {
    }
}

void stm32l4_awd1_set_window(int32_t low_cnt, int32_t high_cnt) {
    uint32_t lo;
    uint32_t hi;
    if (low_cnt < 0) {
        low_cnt = 0;
    } else if (low_cnt > 4095) {
        low_cnt = 4095;
    }
    if (high_cnt < low_cnt) {
        high_cnt = low_cnt;
    } else if (high_cnt > 4095) {
        high_cnt = 4095;
    }
    lo = (uint32_t)low_cnt;
    hi = (uint32_t)high_cnt;
    ADC1_TR1 = (hi << 16) | lo;
    ADC1_ISR = ADC_ISR_AWD1;
}

void stm32l4_adc_dma_init(AdcSamplePair *dma_buf, uint32_t total_pairs) {
    uint32_t moder;

    /* 1. Enable peripheral clocks for GPIOA, DMA1, ADC12, and TIM2. */
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC_AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_ADCEN;
    RCC_APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC_AHB2ENR;

    /* 2. PA0 (ADC12_IN5, Ch1 impedance) and PA1 (ADC12_IN6, Ch2 scatter) in analog mode.
     *    STM32L47x/L48x requires closing GPIOA->ASCR analog switches explicitly. */
    moder = GPIOA_MODER;
    moder |= (0x3u << (0u * 2u)) | (0x3u << (1u * 2u));
    GPIOA_MODER = moder;
    GPIOA_ASCR |= (1u << 0) | (1u << 1);

    /* 3. Route ADC1 request (Req 0 per RM0351 Table 41) to DMA1_Channel1. */
    DMA1_CH1_CCR = 0u;
    DMA1_IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CTCIF1 | DMA_IFCR_CHTIF1 | DMA_IFCR_CTEIF1;
    DMA1_CSELR = (DMA1_CSELR & ~0xFu) | 0u;
    DMA1_CH1_CPAR = ADC_CDR_ADDR;
    DMA1_CH1_CMAR = (uint32_t)(uintptr_t)dma_buf;
    DMA1_CH1_CNDTR = total_pairs;
    DMA1_CH1_CCR = DMA_CCR_PL_VERYHIGH |
                   DMA_CCR_MSIZE_32BIT |
                   DMA_CCR_PSIZE_32BIT |
                   DMA_CCR_MINC |
                   DMA_CCR_CIRC |
                   DMA_CCR_HTIE |
                   DMA_CCR_TCIE;

    /* 4. Configure ADC common clock (synchronous HCLK/1 = 80 MHz) and Dual Regular
     *    Simultaneous mode with circular 32-bit DMA packing [ch2:16 | ch1:16]. */
    ADC_CCR = ADC_CCR_CKMODE_HCLK_1 |
              ADC_CCR_MDMA_12BIT |
              ADC_CCR_DMACFG_CIRC |
              ADC_CCR_DUAL_REG_SIM;

    /* 5. Wake up and calibrate ADC1 (master) and ADC2 (slave). */
    adc_wakeup_and_calibrate(&ADC1_CR, &ADC1_ISR);
    adc_wakeup_and_calibrate(&ADC2_CR, &ADC2_ISR);

    /* 6. Sampling time: 2.5 cycles (SMP=0) -> 2.5 + 12.5 = 15 ADC cycles/conv.
     *    Fits cleanly inside 16 HCLK cycles @ 80 MHz -> 5.000 MSPS exact. */
    ADC1_SMPR1 = 0u;
    ADC2_SMPR1 = 0u;

    /* Regular sequence length L=0 (1 conversion): ADC1 SQ1=Ch5 (PA0), ADC2 SQ1=Ch6 (PA1). */
    ADC1_SQR1 = (5u << 6);
    ADC2_SQR1 = (6u << 6);

    /* Configure TIM2_TRGO rising-edge trigger + 12-bit + OVRMOD + AWD1 on ADC1 Ch5. */
    ADC1_CFGR = ADC_CFGR_RES_12BIT |
                ADC_CFGR_EXTSEL_TIM2_TRGO |
                ADC_CFGR_EXTEN_RISING |
                ADC_CFGR_OVRMOD |
                ADC_CFGR_AWD1SGL |
                ADC_CFGR_AWD1EN |
                (5u << ADC_CFGR_AWD1CH_SHIFT);
    ADC2_CFGR = ADC_CFGR_RES_12BIT | ADC_CFGR_OVRMOD;

    /* Default AWD1 window around nominal 256-count baseline before firmware updates it. */
    stm32l4_awd1_set_window(256 - 24, 256 + 24);
    ADC1_IER = ADC_IER_AWD1IE;

    /* 7. Configure TIM2 to emit Update Event TRGO at 80 MHz / ((0+1)*(15+1)) = 5.000 MSPS. */
    TIM2_CR1 = 0u;
    TIM2_PSC = 0u;
    TIM2_ARR = 15u;
    TIM2_CR2 = TIM2_CR2_MMS_UPDATE;
    TIM2_EGR = TIM2_EGR_UG;

    /* Enable DMA1_Channel1 now; conversions wait until TIM2 starts. */
    DMA1_CH1_CCR |= DMA_CCR_EN;
}

void stm32l4_capture_start(void) {
    ADC1_ISR = ADC_ISR_AWD1;
    ADC1_CR |= ADC_CR_ADSTART;
    TIM2_CR1 |= TIM2_CR1_CEN;
}

void stm32l4_nvic_enable_irq(uint32_t irqn, uint8_t prio_byte) {
    if (irqn >= 82u) {
        return;
    }
    NVIC_IPR_BASE[irqn] = prio_byte;
    __asm volatile ("dsb; isb");
    NVIC_ISER_BASE[irqn >> 5] = (1u << (irqn & 31u));
}
