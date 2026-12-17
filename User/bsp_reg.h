/*
 * bsp_reg.h —— 公共寄存器定义（寄存器级，沿用原工程，不使用标准库）
 * 野火 F103 指南者 STM32F103ZE / Cortex-M3 / 72MHz
 */
#ifndef __BSP_REG_H
#define __BSP_REG_H

#include <stdint.h>

/* ---------------- 寄存器类型 ---------------- */
typedef struct { volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR; } RCC_TypeDef;
typedef struct { volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR; } GPIO_TypeDef;
typedef struct { volatile uint32_t EVCR, MAPR, EXTICR1, EXTICR2, EXTICR3, EXTICR4; } AFIO_TypeDef;
typedef struct { volatile uint32_t IMR, EMR, RTSR, FTSR, SWIER, PR; } EXTI_TypeDef;
typedef struct { volatile uint32_t ACR, KEY0, KEY1, SR; } FLASH_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR; } TIM_TypeDef;
typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_TypeDef;

/* ---------------- 基址 ---------------- */
#define RCC_BASE   0x40021000UL
#define AFIO_BASE  0x40010000UL
#define EXTI_BASE  0x40010400UL
#define GPIOA_BASE 0x40010800UL
#define GPIOB_BASE 0x40010C00UL
#define GPIOC_BASE 0x40011000UL
#define GPIOE_BASE 0x40011800UL
#define FLASH_BASE 0x40022000UL
#define TIM3_BASE  0x40000400UL
#define TIM1_BASE  0x40012C00UL
#define USART1_BASE 0x40013800UL

#define RCC     ((RCC_TypeDef  *)RCC_BASE)
#define AFIO    ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI    ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA   ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB   ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC   ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOE   ((GPIO_TypeDef *)GPIOE_BASE)
#define FLASH   ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3    ((TIM_TypeDef  *)TIM3_BASE)
#define TIM1    ((TIM_TypeDef  *)TIM1_BASE)
#define USART1  ((USART_TypeDef*)USART1_BASE)

/* ---------------- NVIC ---------------- */
#define NVIC_ISER0 (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1 (*((volatile uint32_t *)0xE000E104UL))
#define NVIC_ICER0 (*((volatile uint32_t *)0xE000E180UL))
#define NVIC_ICER1 (*((volatile uint32_t *)0xE000E184UL))

/* ---------------- DWT 周期计数器（DHT11 微秒计时） ---------------- */
#define DEMCR      (*((volatile uint32_t *)0xE000EDFCUL))
#define DWT_CTRL   (*((volatile uint32_t *)0xE0001000UL))
#define DWT_CYCCNT (*((volatile uint32_t *)0xE0001004UL))

/* ---------------- 时钟位 ---------------- */
#define AFIO_EN (1UL<<0)
#define GPIOA_EN (1UL<<2)
#define GPIOB_EN (1UL<<3)
#define GPIOC_EN (1UL<<4)
#define GPIOE_EN (1UL<<6)
#define TIM1_EN (1UL<<11)
#define USART1_EN (1UL<<14)
#define TIM3_EN (1UL<<1)
#define TIM3_PARTIAL_REMAP (2UL<<10)
#define HSE_START (1UL<<16)
#define HSE_READY (1UL<<17)
#define PLL_START (1UL<<24)
#define PLL_READY (1UL<<25)
#define PLLSRC_HSE (1UL<<16)
#define PLLMUL_X9 (7UL<<18)
#define PLL_AS_SYSCLK (2UL<<0)
#define PLL_SYSCLK_RDY (2UL<<2)
#define APB1_DIV2 (4UL<<8)
#define FLASH_LATENCY_2 (2UL<<0)
#define FLASH_PRFTBE (1UL<<4)

/* ---------------- 按键 / EXTI ---------------- */
#define KEY1_PIN (1UL<<0)      /* PA0  / K1 */
#define KEY2_PIN (1UL<<13)     /* PC13 / K2 */
#define EXTI0_LINE (1UL<<0)
#define EXTI13_LINE (1UL<<13)
#define EXTI_SRC_PA 0x0UL
#define EXTI_SRC_PC 0x2UL
#define EXTI0_IRQn 6UL
#define USART1_IRQn 37UL
#define EXTI15_10_IRQn 40UL

/* ---------------- 串口 ---------------- */
#define USART_BRR_115200 0x271UL
#define USART_SR_RXNE (1UL<<5)
#define USART_SR_TXE (1UL<<7)
#define USART_CR1_UE (1UL<<13)
#define USART_CR1_TE (1UL<<3)
#define USART_CR1_RE (1UL<<2)
#define USART_CR1_RXNEIE (1UL<<5)
#define USART_CR1_TXEIE (1UL<<7)

/* ---------------- 通用常量 ---------------- */
#define TX_BUF_SIZE 512UL
#define CMD_BUF_SIZE 32UL
#define PWM_PERIOD 256UL
#define BEEP_TIM_ARR 35999UL
#define BEEP_TIM_CCR 18000UL
#define RAINBOW_COLORS 7UL

/* ---------------- DHT11 时序常量（DWT 周期） ---------------- */
#define DHT_20MS 1440000UL
#define DHT_200US 14400UL
#define DHT_ONE_MIN 3600UL
#define DHT_RES_LOW_MIN 3600UL
#define DHT_RES_LOW_MAX 9360UL
#define DHT_RES_HIGH_MIN 3600UL
#define DHT_RES_HIGH_MAX 9360UL

#endif /* __BSP_REG_H */
