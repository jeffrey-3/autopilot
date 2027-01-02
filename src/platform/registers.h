#pragma once

#include <stdint.h>

/* -------------------------------------------------------------------------- */
/* Peripheral base addresses                                                   */
/* -------------------------------------------------------------------------- */
#define PERIPH_BASE        (0x40000000UL)
#define APB1PERIPH_BASE    (PERIPH_BASE)
#define APB2PERIPH_BASE    (PERIPH_BASE + 0x00010000UL)
#define AHB2PERIPH_BASE    (PERIPH_BASE + 0x08000000UL)

#define RCC_BASE           (0x58000000UL)
#define PWR_BASE           (0x58000400UL)
#define SUBGHZSPI_BASE     (0x58010000UL)
#define GPIOA_BASE         (AHB2PERIPH_BASE + 0x0000UL)
#define GPIOB_BASE         (AHB2PERIPH_BASE + 0x0400UL)
#define GPIOC_BASE         (AHB2PERIPH_BASE + 0x0800UL)
#define GPIOH_BASE         (AHB2PERIPH_BASE + 0x1C00UL)
#define TIM2_BASE          (APB1PERIPH_BASE + 0x0000UL)
#define I2C1_BASE          (APB1PERIPH_BASE + 0x5400UL)
#define USART2_BASE        (APB1PERIPH_BASE + 0x4400UL)
#define LPUART1_BASE       (APB1PERIPH_BASE + 0x8000UL)
#define TIM1_BASE          (APB2PERIPH_BASE + 0x2C00UL)
#define TIM16_BASE         (APB2PERIPH_BASE + 0x4400UL)
#define TIM17_BASE         (APB2PERIPH_BASE + 0x4800UL)
#define USART1_BASE        (APB2PERIPH_BASE + 0x3800UL)
#define ADC1_BASE          (APB2PERIPH_BASE + 0x2400UL)
#define ADC1_COMMON_BASE   (ADC1_BASE + 0x308UL)

/* System memory */
#define VREFINT_CAL_ADDR   (0x1FFF75AAUL) /* VREFINT factory calibration @ 3.0 V (30 C), 16-bit */

/* -------------------------------------------------------------------------- */
/* Register access helpers                                                     */
/* -------------------------------------------------------------------------- */
#define REG32(addr)        (*(volatile uint32_t *)(addr))

/* -------------------------------------------------------------------------- */
/* FLASH                                                                       */
/* -------------------------------------------------------------------------- */
#define FLASH_R_BASE          (0x58004000UL)
#define FLASH_ACR_OFFSET      (0x00UL)

#define FLASH_ACR             REG32(FLASH_R_BASE + FLASH_ACR_OFFSET)

#define FLASH_ACR_LATENCY_MASK (0x7UL << 0)
#define FLASH_ACR_LATENCY_1WS  (0x1UL << 0)

/* -------------------------------------------------------------------------- */
/* RCC                                                                         */
/* -------------------------------------------------------------------------- */
#define RCC_CR_OFFSET         (0x00UL)
#define RCC_CFGR_OFFSET       (0x08UL)
#define RCC_AHB2ENR_OFFSET    (0x4CUL)
#define RCC_APB1ENR1_OFFSET   (0x58UL)
#define RCC_APB1ENR2_OFFSET   (0x5CUL)
#define RCC_APB2ENR_OFFSET    (0x60UL)
#define RCC_APB3ENR_OFFSET    (0x64UL)
#define RCC_CCIPR_OFFSET      (0x88UL)
#define RCC_CSR_OFFSET        (0x94UL)

#define RCC_CR                REG32(RCC_BASE + RCC_CR_OFFSET)
#define RCC_CFGR              REG32(RCC_BASE + RCC_CFGR_OFFSET)
#define RCC_AHB2ENR           REG32(RCC_BASE + RCC_AHB2ENR_OFFSET)
#define RCC_APB1ENR1          REG32(RCC_BASE + RCC_APB1ENR1_OFFSET)
#define RCC_APB1ENR2          REG32(RCC_BASE + RCC_APB1ENR2_OFFSET)
#define RCC_APB2ENR           REG32(RCC_BASE + RCC_APB2ENR_OFFSET)
#define RCC_APB3ENR           REG32(RCC_BASE + RCC_APB3ENR_OFFSET)
#define RCC_CCIPR             REG32(RCC_BASE + RCC_CCIPR_OFFSET)
#define RCC_CSR               REG32(RCC_BASE + RCC_CSR_OFFSET)

#define RCC_CR_HSION          (1UL << 8)  /* HSI16 (16 MHz) oscillator enable */
#define RCC_CR_HSIRDY         (1UL << 10) /* HSI16 oscillator ready */
#define RCC_CR_HSEON          (1UL << 16) /* HSE32 (32 MHz) oscillator enable */
#define RCC_CR_HSERDY         (1UL << 17) /* HSE32 oscillator ready */
#define RCC_CR_HSEPRE         (1UL << 20) /* HSE32 SYSCLK prescaler: 0 = /1, 1 = /2 */
#define RCC_CR_HSEBYPPWR      (1UL << 21) /* TCXO input on OSC_IN / PB0-VDDTCXO */

#define RCC_CFGR_SW_MASK      (0x3UL << 0)
#define RCC_CFGR_SW_HSE32     (0x2UL << 0)
#define RCC_CFGR_SWS_MASK     (0x3UL << 2)
#define RCC_CFGR_SWS_HSI16    (0x1UL << 2)
#define RCC_CFGR_SWS_HSE32    (0x2UL << 2)

#define RCC_AHB2ENR_GPIOAEN   (1UL << 0)
#define RCC_AHB2ENR_GPIOBEN   (1UL << 1)
#define RCC_AHB2ENR_GPIOCEN   (1UL << 2)
#define RCC_AHB2ENR_GPIOHEN   (1UL << 7)

#define RCC_APB1ENR1_TIM2EN   (1UL << 0)
#define RCC_APB1ENR1_USART2EN (1UL << 17)
#define RCC_APB1ENR1_I2C1EN   (1UL << 21)

#define RCC_APB1ENR2_LPUART1EN (1UL << 0)

#define RCC_APB2ENR_USART1EN  (1UL << 14)
#define RCC_APB2ENR_ADCEN     (1UL << 9)
#define RCC_APB2ENR_TIM1EN    (1UL << 11)
#define RCC_APB2ENR_TIM16EN   (1UL << 17)
#define RCC_APB2ENR_TIM17EN   (1UL << 18)

#define RCC_APB3ENR_SUBGHZSPIEN (1UL << 0)

#define RCC_CSR_RFRSTF        (1UL << 14) /* radio in reset status */
#define RCC_CSR_RFRST         (1UL << 15) /* radio reset active */

/* RCC_CCIPR kernel clock mux fields (00 = PCLK for USART1/USART2/LPUART1) */
#define RCC_CCIPR_USART1SEL_Pos   (0U)
#define RCC_CCIPR_USART1SEL_Msk   (0x3UL << RCC_CCIPR_USART1SEL_Pos)
#define RCC_CCIPR_USART1SEL       RCC_CCIPR_USART1SEL_Msk

#define RCC_CCIPR_USART2SEL_Pos   (2U)
#define RCC_CCIPR_USART2SEL_Msk   (0x3UL << RCC_CCIPR_USART2SEL_Pos)
#define RCC_CCIPR_USART2SEL       RCC_CCIPR_USART2SEL_Msk

#define RCC_CCIPR_LPUART1SEL_Pos  (10U)
#define RCC_CCIPR_LPUART1SEL_Msk  (0x3UL << RCC_CCIPR_LPUART1SEL_Pos)
#define RCC_CCIPR_LPUART1SEL      RCC_CCIPR_LPUART1SEL_Msk

/* ADCSEL: 00 = none, 01 = HSI16, 10 = PLLPCLK, 11 = SYSCLK */
#define RCC_CCIPR_ADCSEL_Pos      (28U)
#define RCC_CCIPR_ADCSEL_MASK     (0x3UL << RCC_CCIPR_ADCSEL_Pos)
#define RCC_CCIPR_ADCSEL_HSI      (0x1UL << RCC_CCIPR_ADCSEL_Pos)

/* -------------------------------------------------------------------------- */
/* PWR                                                                         */
/* -------------------------------------------------------------------------- */
#define PWR_CR1_OFFSET        (0x00UL)
#define PWR_SR2_OFFSET        (0x14UL)
#define PWR_SCR_OFFSET        (0x18UL)
#define PWR_SUBGHZSPICR_OFFSET (0x90UL)

#define PWR_CR1               REG32(PWR_BASE + PWR_CR1_OFFSET)
#define PWR_SR2               REG32(PWR_BASE + PWR_SR2_OFFSET)
#define PWR_SCR               REG32(PWR_BASE + PWR_SCR_OFFSET)
#define PWR_SUBGHZSPICR       REG32(PWR_BASE + PWR_SUBGHZSPICR_OFFSET)

#define PWR_CR1_SUBGHZSPINSSSEL (1UL << 3) /* 0 = software NSS */
#define PWR_SR2_RFBUSYS       (1UL << 1)
#define PWR_SR2_RFBUSYMS      (1UL << 2)
#define PWR_SCR_CWRFBUSYF     (1UL << 11)
#define PWR_SUBGHZSPICR_NSS   (1UL << 15) /* 1 = NSS high (unselected) */

/* -------------------------------------------------------------------------- */
/* SUBGHZSPI (internal sub-GHz radio SPI)                                      */
/* -------------------------------------------------------------------------- */
#define SUBGHZSPI_CR1_OFFSET  (0x00UL)
#define SUBGHZSPI_CR2_OFFSET  (0x04UL)
#define SUBGHZSPI_SR_OFFSET   (0x08UL)
#define SUBGHZSPI_DR_OFFSET   (0x0CUL)

#define SUBGHZSPI_CR1         REG32(SUBGHZSPI_BASE + SUBGHZSPI_CR1_OFFSET)
#define SUBGHZSPI_CR2         REG32(SUBGHZSPI_BASE + SUBGHZSPI_CR2_OFFSET)
#define SUBGHZSPI_SR          REG32(SUBGHZSPI_BASE + SUBGHZSPI_SR_OFFSET)
#define SUBGHZSPI_DR          REG32(SUBGHZSPI_BASE + SUBGHZSPI_DR_OFFSET)
#define SUBGHZSPI_DR_ADDR     (SUBGHZSPI_BASE + SUBGHZSPI_DR_OFFSET)

#define SUBGHZSPI_CR1_MSTR    (1UL << 2)
#define SUBGHZSPI_CR1_BR_DIV8 (0x2UL << 3) /* PCLK / 8 = 4 MHz */
#define SUBGHZSPI_CR1_SPE     (1UL << 6)
#define SUBGHZSPI_CR1_SSI     (1UL << 8)
#define SUBGHZSPI_CR1_SSM     (1UL << 9)

#define SUBGHZSPI_CR2_DS_8BIT (0x7UL << 8)
#define SUBGHZSPI_CR2_FRXTH   (1UL << 12)

#define SUBGHZSPI_SR_RXNE     (1UL << 0)
#define SUBGHZSPI_SR_TXE      (1UL << 1)

/* -------------------------------------------------------------------------- */
/* GPIO                                                                        */
/* -------------------------------------------------------------------------- */
#define GPIO_MODER_OFFSET     (0x00UL)
#define GPIO_OTYPER_OFFSET    (0x04UL)
#define GPIO_OSPEEDR_OFFSET   (0x08UL)
#define GPIO_PUPDR_OFFSET     (0x0CUL)
#define GPIO_IDR_OFFSET       (0x10UL)
#define GPIO_ODR_OFFSET       (0x14UL)
#define GPIO_BSRR_OFFSET      (0x18UL)
#define GPIO_AFRL_OFFSET      (0x20UL)
#define GPIO_AFRH_OFFSET      (0x24UL)

#define GPIO_MODER_MODE_INPUT     (0x0UL)
#define GPIO_MODER_MODE_OUTPUT    (0x1UL)
#define GPIO_MODER_MODE_AF        (0x2UL)
#define GPIO_MODER_MODE_ANALOG    (0x3UL)

#define GPIO_OTYPER_PUSH_PULL     (0x0UL)
#define GPIO_OTYPER_OPEN_DRAIN    (0x1UL)

#define GPIO_OSPEEDR_HIGH         (0x2UL)

#define GPIO_PUPDR_NONE           (0x0UL)
#define GPIO_PUPDR_PULLUP         (0x1UL)

/* Convenience register accessors by base */
#define GPIO_MODER(base)      REG32((base) + GPIO_MODER_OFFSET)
#define GPIO_OTYPER(base)     REG32((base) + GPIO_OTYPER_OFFSET)
#define GPIO_OSPEEDR(base)    REG32((base) + GPIO_OSPEEDR_OFFSET)
#define GPIO_PUPDR(base)      REG32((base) + GPIO_PUPDR_OFFSET)
#define GPIO_IDR(base)        REG32((base) + GPIO_IDR_OFFSET)
#define GPIO_ODR(base)        REG32((base) + GPIO_ODR_OFFSET)
#define GPIO_BSRR(base)       REG32((base) + GPIO_BSRR_OFFSET)
#define GPIO_AFRL(base)       REG32((base) + GPIO_AFRL_OFFSET)
#define GPIO_AFRH(base)       REG32((base) + GPIO_AFRH_OFFSET)

/* -------------------------------------------------------------------------- */
/* I2C1                                                                        */
/* -------------------------------------------------------------------------- */
#define I2C_CR1_OFFSET        (0x00UL)
#define I2C_CR2_OFFSET        (0x04UL)
#define I2C_TIMINGR_OFFSET    (0x10UL)
#define I2C_ISR_OFFSET        (0x18UL)
#define I2C_ICR_OFFSET        (0x1CUL)
#define I2C_RXDR_OFFSET       (0x24UL)
#define I2C_TXDR_OFFSET       (0x28UL)

#define I2C_CR1_PE            (1UL << 0)

#define I2C_CR2_RD_WRN        (1UL << 10)
#define I2C_CR2_START         (1UL << 13)
#define I2C_CR2_STOP          (1UL << 14)
#define I2C_CR2_NACK          (1UL << 15)
#define I2C_CR2_NBYTES_Pos    (16U)
#define I2C_CR2_NBYTES_Msk    (0xFFUL << I2C_CR2_NBYTES_Pos)
#define I2C_CR2_AUTOEND       (1UL << 25)
#define I2C_CR2_SADD_Pos      (0U)

#define I2C_ISR_TXE           (1UL << 0)
#define I2C_ISR_TXIS          (1UL << 1)
#define I2C_ISR_RXNE          (1UL << 2)
#define I2C_ISR_ADDR          (1UL << 3)
#define I2C_ISR_NACKF         (1UL << 4)
#define I2C_ISR_STOPF         (1UL << 5)
#define I2C_ISR_TC            (1UL << 6)
#define I2C_ISR_TCR           (1UL << 7)
#define I2C_ISR_BERR          (1UL << 8)
#define I2C_ISR_ARLO          (1UL << 9)
#define I2C_ISR_OVR           (1UL << 10)
#define I2C_ISR_BUSY          (1UL << 15)

#define I2C_ICR_ADDRCF        (1UL << 3)
#define I2C_ICR_NACKCF        (1UL << 4)
#define I2C_ICR_STOPCF        (1UL << 5)
#define I2C_ICR_BERRCF        (1UL << 8)
#define I2C_ICR_ARLOCF        (1UL << 9)
#define I2C_ICR_OVRCF         (1UL << 10)

/* Convenience register accessors */
#define I2C1_CR1              REG32(I2C1_BASE + I2C_CR1_OFFSET)
#define I2C1_CR2              REG32(I2C1_BASE + I2C_CR2_OFFSET)
#define I2C1_TIMINGR          REG32(I2C1_BASE + I2C_TIMINGR_OFFSET)
#define I2C1_ISR              REG32(I2C1_BASE + I2C_ISR_OFFSET)
#define I2C1_ICR              REG32(I2C1_BASE + I2C_ICR_OFFSET)
#define I2C1_RXDR             REG32(I2C1_BASE + I2C_RXDR_OFFSET)
#define I2C1_TXDR             REG32(I2C1_BASE + I2C_TXDR_OFFSET)

/* -------------------------------------------------------------------------- */
/* USART1 / USART2 / LPUART1                                                   */
/* -------------------------------------------------------------------------- */
#define USART_CR1_OFFSET      (0x00UL)
#define USART_CR2_OFFSET      (0x04UL)
#define USART_BRR_OFFSET      (0x0CUL)
#define USART_ISR_OFFSET      (0x1CUL)
#define USART_RDR_OFFSET      (0x24UL)
#define USART_TDR_OFFSET      (0x28UL)
#define LPUART_PRESC_OFFSET   (0x2CUL)

#define USART_CR1_UE          (1UL << 0)
#define USART_CR1_RE          (1UL << 2)
#define USART_CR1_TE          (1UL << 3)
#define USART_CR1_RXNEIE      (1UL << 5)
#define USART_CR1_TXEIE       (1UL << 7)

#define USART_ISR_ORE         (1UL << 3)
#define USART_ISR_RXNE        (1UL << 5)
#define USART_ISR_TC          (1UL << 6)
#define USART_ISR_TXE         (1UL << 7)

#define USART_BRR_BRR_Pos     (0U)
#define USART_BRR_BRR_Msk     (0xFFFFUL << USART_BRR_BRR_Pos)

#define LPUART_BRR_BRR_Pos    (0U)
#define LPUART_BRR_BRR_Msk    (0xFFFFFUL << LPUART_BRR_BRR_Pos)
#define LPUART_BRR_MIN        (0x300UL)

/* Convenience register accessors */
#define USART_CR1(base)       REG32((base) + USART_CR1_OFFSET)
#define USART_CR2(base)       REG32((base) + USART_CR2_OFFSET)
#define USART_BRR(base)       REG32((base) + USART_BRR_OFFSET)
#define USART_ISR(base)       REG32((base) + USART_ISR_OFFSET)
#define USART_RDR(base)       REG32((base) + USART_RDR_OFFSET)
#define USART_TDR(base)       REG32((base) + USART_TDR_OFFSET)
#define LPUART_PRESC(base)    REG32((base) + LPUART_PRESC_OFFSET)

#define USART1_CR1            REG32(USART1_BASE + USART_CR1_OFFSET)
#define USART1_CR2            REG32(USART1_BASE + USART_CR2_OFFSET)
#define USART1_BRR            REG32(USART1_BASE + USART_BRR_OFFSET)
#define USART1_ISR            REG32(USART1_BASE + USART_ISR_OFFSET)
#define USART1_TDR            REG32(USART1_BASE + USART_TDR_OFFSET)

#define USART2_CR1            REG32(USART2_BASE + USART_CR1_OFFSET)
#define USART2_CR2            REG32(USART2_BASE + USART_CR2_OFFSET)
#define USART2_BRR            REG32(USART2_BASE + USART_BRR_OFFSET)
#define USART2_ISR            REG32(USART2_BASE + USART_ISR_OFFSET)
#define USART2_TDR            REG32(USART2_BASE + USART_TDR_OFFSET)

#define LPUART1_CR1           REG32(LPUART1_BASE + USART_CR1_OFFSET)
#define LPUART1_CR2           REG32(LPUART1_BASE + USART_CR2_OFFSET)
#define LPUART1_BRR           REG32(LPUART1_BASE + USART_BRR_OFFSET)
#define LPUART1_ISR           REG32(LPUART1_BASE + USART_ISR_OFFSET)
#define LPUART1_TDR           REG32(LPUART1_BASE + USART_TDR_OFFSET)

/* -------------------------------------------------------------------------- */
/* TIM1 / TIM2 / TIM16 / TIM17                                                 */
/* -------------------------------------------------------------------------- */
#define TIM_CR1_OFFSET        (0x00UL)
#define TIM_EGR_OFFSET        (0x14UL)
#define TIM_CCMR1_OFFSET      (0x18UL)
#define TIM_CCMR2_OFFSET      (0x1CUL)
#define TIM_CCER_OFFSET       (0x20UL)
#define TIM_PSC_OFFSET        (0x28UL)
#define TIM_ARR_OFFSET        (0x2CUL)
#define TIM_CNT_OFFSET        (0x24UL)
#define TIM_CCR1_OFFSET       (0x34UL)
#define TIM_BDTR_OFFSET       (0x44UL)

#define TIM_CR1_CEN           (1UL << 0)
#define TIM_CR1_ARPE          (1UL << 7)
#define TIM_EGR_UG            (1UL << 0)
#define TIM_BDTR_MOE          (1UL << 15)

#define TIM_OCM_PWM1          (6UL << 0) /* OCxM = 110: PWM mode 1, high while CNT < CCR */

#define TIM_CR1(base)         REG32((base) + TIM_CR1_OFFSET)
#define TIM_EGR(base)         REG32((base) + TIM_EGR_OFFSET)
#define TIM_CCMR1(base)       REG32((base) + TIM_CCMR1_OFFSET)
#define TIM_CCMR2(base)       REG32((base) + TIM_CCMR2_OFFSET)
#define TIM_CCER(base)        REG32((base) + TIM_CCER_OFFSET)
#define TIM_CNT(base)         REG32((base) + TIM_CNT_OFFSET)
#define TIM_PSC(base)         REG32((base) + TIM_PSC_OFFSET)
#define TIM_ARR(base)         REG32((base) + TIM_ARR_OFFSET)
#define TIM_CCR(base, ch)     REG32((base) + TIM_CCR1_OFFSET + 4UL * ((ch) - 1U))
#define TIM_BDTR(base)        REG32((base) + TIM_BDTR_OFFSET)

/* -------------------------------------------------------------------------- */
/* ADC1 (STM32WL ADC, STM32G0/L0-style CHSELR register map)                   */
/* -------------------------------------------------------------------------- */
#define ADC_ISR_OFFSET        (0x00UL)
#define ADC_IER_OFFSET        (0x04UL)
#define ADC_CR_OFFSET         (0x08UL)
#define ADC_CFGR1_OFFSET      (0x0CUL)
#define ADC_CFGR2_OFFSET      (0x10UL)
#define ADC_SMPR_OFFSET       (0x14UL)
#define ADC_CHSELR_OFFSET     (0x28UL)
#define ADC_DR_OFFSET         (0x40UL)
#define ADC_CALFACT_OFFSET    (0xB4UL)
#define ADC_CCR_OFFSET        (0x308UL) /* offset from ADC1_BASE to ADC common CCR */

#define ADC_ISR_ADRDY         (1UL << 0)
#define ADC_ISR_EOSMP         (1UL << 1)
#define ADC_ISR_EOC           (1UL << 2)
#define ADC_ISR_EOS           (1UL << 3)
#define ADC_ISR_OVR           (1UL << 4)
#define ADC_ISR_EOCAL         (1UL << 11)
#define ADC_ISR_CCRDY         (1UL << 13)

#define ADC_CR_ADEN           (1UL << 0)
#define ADC_CR_ADDIS          (1UL << 1)
#define ADC_CR_ADSTART        (1UL << 2)
#define ADC_CR_ADSTP          (1UL << 4)
#define ADC_CR_ADVREGEN       (1UL << 28)
#define ADC_CR_ADCAL          (1UL << 31)

/* CR bits with HW property "rs": write 0 has no effect */
#define ADC_CR_RS_MASK        (ADC_CR_ADCAL | ADC_CR_ADEN | ADC_CR_ADDIS | ADC_CR_ADSTART | ADC_CR_ADSTP)

/* CFGR2 CKMODE = 00 selects the asynchronous kernel clock (RCC ADCSEL). */

#define ADC_SMPR_SMP1_MASK    (0x7UL)
#define ADC_SMPR_SMP2_Pos     (4U)
#define ADC_SMPR_SMP2_MASK    (0x7UL << ADC_SMPR_SMP2_Pos)
#define ADC_SMPR_SMPSEL_Pos   (8U) /* SMPSEL[channel]: 0 = SMP1, 1 = SMP2 */
#define ADC_SMPR_SMP1_MAX     (7UL) /* 160.5 ADC clock cycles */

#define ADC_CCR_PRESC_MASK    (0xFUL << 18) /* asynchronous clock prescaler */
#define ADC_CCR_VREFEN        (1UL << 22)

#define ADC1_ISR              REG32(ADC1_BASE + ADC_ISR_OFFSET)
#define ADC1_IER              REG32(ADC1_BASE + ADC_IER_OFFSET)
#define ADC1_CR               REG32(ADC1_BASE + ADC_CR_OFFSET)
#define ADC1_CFGR1            REG32(ADC1_BASE + ADC_CFGR1_OFFSET)
#define ADC1_CFGR2            REG32(ADC1_BASE + ADC_CFGR2_OFFSET)
#define ADC1_SMPR             REG32(ADC1_BASE + ADC_SMPR_OFFSET)
#define ADC1_CHSELR           REG32(ADC1_BASE + ADC_CHSELR_OFFSET)
#define ADC1_DR               REG32(ADC1_BASE + ADC_DR_OFFSET)
#define ADC1_CALFACT          REG32(ADC1_BASE + ADC_CALFACT_OFFSET)
#define ADC1_CCR              REG32(ADC1_BASE + ADC_CCR_OFFSET)

/* -------------------------------------------------------------------------- */
/* Cortex-M4 SysTick (free-running time base)                                  */
/* -------------------------------------------------------------------------- */
#define SYSTICK_BASE          (0xE000E010UL)
#define SYST_CSR              REG32(SYSTICK_BASE + 0x00UL)
#define SYST_RVR              REG32(SYSTICK_BASE + 0x04UL)
#define SYST_CVR              REG32(SYSTICK_BASE + 0x08UL)
#define SYST_CSR_ENABLE       (1UL << 0)
#define SYST_CSR_TICKINT      (1UL << 1)
#define SYST_CSR_CLKSOURCE    (1UL << 2)

/* -------------------------------------------------------------------------- */
/* Cortex-M4 NVIC and STM32WLE5 interrupt numbers (vector slot = 16 + IRQn)    */
/* -------------------------------------------------------------------------- */
#define NVIC_BASE             (0xE000E100UL)
#define NVIC_ISER(n)          REG32(NVIC_BASE + 4UL * (n))

#define USART1_IRQn           (36U) /* verified on STM32WLE5 hardware */
#define USART2_IRQn           (37U)
#define LPUART1_IRQn          (38U)
