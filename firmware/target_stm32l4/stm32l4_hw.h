#ifndef HEMOPULSE_STM32L4_HW_H
#define HEMOPULSE_STM32L4_HW_H

/* Bare-metal register definitions and peripheral drivers for STMicroelectronics
 * STM32L476RG (Reference Manual RM0351, Nucleo-L476RG pinout).
 *
 * NOTE: This module is bare-metal RM0351 register code designed to compile and
 * audit cleanly offline (arm-none-eabi-gcc, zero float, zero heap, < 32 KB SRAM)
 * and flash directly onto STM32L476RG / Nucleo-L476RG silicon.
 */

#include <stdint.h>
#include "layer1_capture.h"

/* Core & nominal system clocks. */
#define STM32L4_HCLK_HZ         80000000u
#define STM32L4_ADC_SAMPLE_HZ   5000000u
#define STM32L4_USART2_BAUD     2000000u /* 80 MHz / 40 = 2.000 Mbaud exact (0.00% err, 200 KB/s) */

/* RM0351 peripheral base addresses. */
#define TIM2_BASE               0x40000000u
#define USART2_BASE             0x40004400u
#define PWR_BASE                0x40007000u
#define DMA1_BASE               0x40020000u
#define DMA1_Channel1_BASE      0x40020008u
#define DMA1_CSELR_BASE         0x400200A8u
#define RCC_BASE                0x40021000u
#define FLASH_BASE              0x40022000u
#define GPIOA_BASE              0x48000000u
#define ADC1_BASE               0x50040000u
#define ADC2_BASE               0x50040100u
#define ADC_CSR_ADDR            0x50040300u
#define ADC_CCR_ADDR            0x50040308u
#define ADC_CDR_ADDR            0x5004030Cu

/* FLASH_ACR register (RM0351 Sec 3.7.1). */
#define FLASH_ACR               (*(volatile uint32_t *)(FLASH_BASE + 0x00u))
#define FLASH_ACR_LATENCY_4WS   (4u << 0)
#define FLASH_ACR_PRFTEN        (1u << 8)
#define FLASH_ACR_ICEN          (1u << 9)
#define FLASH_ACR_DCEN          (1u << 10)

/* PWR registers (RM0351 Sec 5.4). */
#define PWR_CR1                 (*(volatile uint32_t *)(PWR_BASE + 0x00u))
#define PWR_SR2                 (*(volatile uint32_t *)(PWR_BASE + 0x14u))
#define PWR_CR1_VOS_MASK        (0x3u << 9)
#define PWR_CR1_VOS_RANGE1      (0x1u << 9)
#define PWR_SR2_VOSF            (1u << 10)

/* RCC registers (RM0351 Sec 6.4). */
#define RCC_CR                  (*(volatile uint32_t *)(RCC_BASE + 0x00u))
#define RCC_CFGR                (*(volatile uint32_t *)(RCC_BASE + 0x08u))
#define RCC_PLLCFGR             (*(volatile uint32_t *)(RCC_BASE + 0x0Cu))
#define RCC_AHB1ENR             (*(volatile uint32_t *)(RCC_BASE + 0x48u))
#define RCC_AHB2ENR             (*(volatile uint32_t *)(RCC_BASE + 0x4Cu))
#define RCC_APB1ENR1            (*(volatile uint32_t *)(RCC_BASE + 0x58u))
#define RCC_CCIPR               (*(volatile uint32_t *)(RCC_BASE + 0x88u))

#define RCC_CR_HSION            (1u << 8)
#define RCC_CR_HSIRDY           (1u << 10)
#define RCC_CR_PLLON            (1u << 24)
#define RCC_CR_PLLRDY           (1u << 25)

#define RCC_CFGR_SW_MASK        (0x3u << 0)
#define RCC_CFGR_SW_PLL         (0x3u << 0)
#define RCC_CFGR_SWS_MASK       (0x3u << 2)
#define RCC_CFGR_SWS_PLL        (0x3u << 2)

#define RCC_PLLCFGR_PLLSRC_HSI  (2u << 0)   /* 16 MHz HSI16 */
#define RCC_PLLCFGR_PLLM_2      (1u << 4)   /* M = PLLM + 1 = 2 -> 8 MHz */
#define RCC_PLLCFGR_PLLN_20     (20u << 8)  /* N = 20 -> 160 MHz VCO */
#define RCC_PLLCFGR_PLLREN      (1u << 24)  /* Enable PLLCLK (R) output */
#define RCC_PLLCFGR_PLLR_2      (0u << 25)  /* R = 2*(PLLR+1) = 2 -> 80 MHz */

#define RCC_AHB1ENR_DMA1EN      (1u << 0)
#define RCC_AHB2ENR_GPIOAEN     (1u << 0)
#define RCC_AHB2ENR_ADCEN       (1u << 13)
#define RCC_APB1ENR1_TIM2EN     (1u << 0)
#define RCC_APB1ENR1_USART2EN   (1u << 17)
#define RCC_APB1ENR1_PWREN      (1u << 28)

/* GPIOA registers (RM0351 Sec 8.5). */
#define GPIOA_MODER             (*(volatile uint32_t *)(GPIOA_BASE + 0x00u))
#define GPIOA_OSPEEDR           (*(volatile uint32_t *)(GPIOA_BASE + 0x08u))
#define GPIOA_AFRL              (*(volatile uint32_t *)(GPIOA_BASE + 0x20u))
#define GPIOA_ASCR              (*(volatile uint32_t *)(GPIOA_BASE + 0x2Cu))

/* ADC1, ADC2, and common registers (RM0351 Sec 18.7). */
#define ADC1_ISR                (*(volatile uint32_t *)(ADC1_BASE + 0x00u))
#define ADC1_IER                (*(volatile uint32_t *)(ADC1_BASE + 0x04u))
#define ADC1_CR                 (*(volatile uint32_t *)(ADC1_BASE + 0x08u))
#define ADC1_CFGR               (*(volatile uint32_t *)(ADC1_BASE + 0x0Cu))
#define ADC1_SMPR1              (*(volatile uint32_t *)(ADC1_BASE + 0x14u))
#define ADC1_TR1                (*(volatile uint32_t *)(ADC1_BASE + 0x20u))
#define ADC1_SQR1               (*(volatile uint32_t *)(ADC1_BASE + 0x30u))

#define ADC2_ISR                (*(volatile uint32_t *)(ADC2_BASE + 0x00u))
#define ADC2_CR                 (*(volatile uint32_t *)(ADC2_BASE + 0x08u))
#define ADC2_CFGR               (*(volatile uint32_t *)(ADC2_BASE + 0x0Cu))
#define ADC2_SMPR1              (*(volatile uint32_t *)(ADC2_BASE + 0x14u))
#define ADC2_SQR1               (*(volatile uint32_t *)(ADC2_BASE + 0x30u))

#define ADC_CSR                 (*(volatile uint32_t *)ADC_CSR_ADDR)
#define ADC_CCR                 (*(volatile uint32_t *)ADC_CCR_ADDR)
#define ADC_CDR                 (*(volatile uint32_t *)ADC_CDR_ADDR)

#define ADC_ISR_ADRDY           (1u << 0)
#define ADC_ISR_AWD1            (1u << 7)
#define ADC_IER_AWD1IE          (1u << 7)

#define ADC_CR_ADEN             (1u << 0)
#define ADC_CR_ADDIS            (1u << 1)
#define ADC_CR_ADSTART          (1u << 2)
#define ADC_CR_ADVREGEN         (1u << 28)
#define ADC_CR_DEEPPWD          (1u << 29)
#define ADC_CR_ADCALDIF         (1u << 30)
#define ADC_CR_ADCAL            (1u << 31)

#define ADC_CFGR_RES_12BIT      (0x0u << 3)
#define ADC_CFGR_EXTSEL_TIM2_TRGO (11u << 6)  /* RM0351 Table 91: EXT11 = TIM2_TRGO */
#define ADC_CFGR_EXTEN_RISING   (0x1u << 10)
#define ADC_CFGR_OVRMOD         (1u << 12)
#define ADC_CFGR_AWD1SGL        (1u << 22)
#define ADC_CFGR_AWD1EN         (1u << 23)
#define ADC_CFGR_AWD1CH_SHIFT   26u

#define ADC_CCR_DUAL_REG_SIM    (0x6u << 0)   /* 0b00110: regular simultaneous mode */
#define ADC_CCR_DMACFG_CIRC     (1u << 13)    /* Circular DMA requests */
#define ADC_CCR_MDMA_12BIT      (0x2u << 14)  /* 0b10: [ch2:16 | ch1:16] 32-bit CDR packing */
#define ADC_CCR_CKMODE_HCLK_1   (0x1u << 16)  /* Synchronous HCLK/1 = 80 MHz */

/* TIM2 registers (RM0351 Sec 26.4). */
#define TIM2_CR1                (*(volatile uint32_t *)(TIM2_BASE + 0x00u))
#define TIM2_CR2                (*(volatile uint32_t *)(TIM2_BASE + 0x04u))
#define TIM2_EGR                (*(volatile uint32_t *)(TIM2_BASE + 0x14u))
#define TIM2_PSC                (*(volatile uint32_t *)(TIM2_BASE + 0x28u))
#define TIM2_ARR                (*(volatile uint32_t *)(TIM2_BASE + 0x2Cu))

#define TIM2_CR1_CEN            (1u << 0)
#define TIM2_CR2_MMS_UPDATE     (0x2u << 4)   /* TRGO = Update Event */
#define TIM2_EGR_UG             (1u << 0)

/* DMA1 & DMA1_Channel1 registers (RM0351 Sec 11.4). */
#define DMA1_ISR                (*(volatile uint32_t *)(DMA1_BASE + 0x00u))
#define DMA1_IFCR               (*(volatile uint32_t *)(DMA1_BASE + 0x04u))
#define DMA1_CH1_CCR            (*(volatile uint32_t *)(DMA1_Channel1_BASE + 0x00u))
#define DMA1_CH1_CNDTR          (*(volatile uint32_t *)(DMA1_Channel1_BASE + 0x04u))
#define DMA1_CH1_CPAR           (*(volatile uint32_t *)(DMA1_Channel1_BASE + 0x08u))
#define DMA1_CH1_CMAR           (*(volatile uint32_t *)(DMA1_Channel1_BASE + 0x0Cu))
#define DMA1_CSELR              (*(volatile uint32_t *)DMA1_CSELR_BASE)

#define DMA_ISR_GIF1            (1u << 0)
#define DMA_ISR_TCIF1           (1u << 1)
#define DMA_ISR_HTIF1           (1u << 2)
#define DMA_ISR_TEIF1           (1u << 3)
#define DMA_IFCR_CGIF1          (1u << 0)
#define DMA_IFCR_CTCIF1         (1u << 1)
#define DMA_IFCR_CHTIF1         (1u << 2)
#define DMA_IFCR_CTEIF1         (1u << 3)

#define DMA_CCR_EN              (1u << 0)
#define DMA_CCR_TCIE            (1u << 1)
#define DMA_CCR_HTIE            (1u << 2)
#define DMA_CCR_CIRC            (1u << 5)
#define DMA_CCR_MINC            (1u << 7)
#define DMA_CCR_PSIZE_32BIT     (0x2u << 8)
#define DMA_CCR_MSIZE_32BIT     (0x2u << 10)
#define DMA_CCR_PL_VERYHIGH     (0x3u << 12)

/* USART2 registers (RM0351 Sec 40.8). */
#define USART2_CR1              (*(volatile uint32_t *)(USART2_BASE + 0x00u))
#define USART2_BRR              (*(volatile uint32_t *)(USART2_BASE + 0x0Cu))
#define USART2_ISR              (*(volatile uint32_t *)(USART2_BASE + 0x1Cu))
#define USART2_ICR              (*(volatile uint32_t *)(USART2_BASE + 0x20u))
#define USART2_RDR              (*(volatile uint32_t *)(USART2_BASE + 0x24u))
#define USART2_TDR              (*(volatile uint32_t *)(USART2_BASE + 0x28u))

#define USART_CR1_UE            (1u << 0)
#define USART_CR1_RE            (1u << 2)
#define USART_CR1_TE            (1u << 3)
#define USART_CR1_RXNEIE        (1u << 5)
#define USART_CR1_TXEIE         (1u << 7)
#define USART_ISR_ORE           (1u << 3)
#define USART_ISR_RXNE          (1u << 5)
#define USART_ISR_TXE           (1u << 7)
#define USART_ICR_ORECF         (1u << 3)

/* STM32L476RG NVIC IRQ numbers (RM0351 Table 58). */
#define STM32L4_IRQN_DMA1_CH1   11u
#define STM32L4_IRQN_ADC1_2     18u
#define STM32L4_IRQN_TIM2       28u
#define STM32L4_IRQN_USART2     38u

/* Configure HSI16 -> PLL (M=2, N=20, R=2) = 80 MHz HCLK with Flash ART + 4 wait states. */
void stm32l4_clock_80mhz_init(void);

/* Configure PA2/PA3 (AF7) and USART2 @ 2.000 Mbaud (8N1, BRR = 40 @ 80 MHz)
 * with interrupt-driven lock-free TX (2 KB) and RX command (64 B) ring buffers. */
void stm32l4_usart2_init(void);

/* Non-blocking USART2 write into the TX-interrupt ring matching hp_uart_write_fn;
 * enables TXEIE and returns bytes queued immediately (zero busy-wait). */
uint32_t stm32l4_usart2_write_nonblock(const uint8_t *data, uint32_t len, void *ctx);

/* Pop one byte from the RXNE interrupt command ring (returns 1 if byte read, 0 if empty). */
int stm32l4_usart2_read_byte(uint8_t *out_byte);

/* TX drop counter for backpressure diagnostics. */
uint32_t stm32l4_usart2_tx_drops(void);

/* USART2 TXE/RXNE ISR helper (called from USART2_IRQHandler). */
void stm32l4_usart2_irq_handler(void);

/* Initialize PA0/PA1 analog inputs (with STM32L476 ASCR switches), dual regular
 * simultaneous ADC1+ADC2 (5 MSPS TIM2_TRGO pace, 12-bit, ADC_AWD1 on Ch5), and
 * circular 32-bit DMA1_Channel1 writing [ch2:16 | ch1:16] pairs into dma_buf.
 * Leaves TIM2 halted until stm32l4_capture_start() is called.
 */
void stm32l4_adc_dma_init(AdcSamplePair *dma_buf, uint32_t total_pairs);

/* Arm ADC1/ADC2 regular conversion triggers and start TIM2 @ 5.000 MSPS. */
void stm32l4_capture_start(void);

/* Program ADC1_TR1 Analog Watchdog 1 window [low_cnt, high_cnt] clamped to [0, 4095]. */
void stm32l4_awd1_set_window(int32_t low_cnt, int32_t high_cnt);

/* Set NVIC priority byte and enable external IRQ (0..81). */
void stm32l4_nvic_enable_irq(uint32_t irqn, uint8_t prio_byte);

#endif /* HEMOPULSE_STM32L4_HW_H */
