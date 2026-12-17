/*
 * bsp_beep.c —— 蜂鸣器驱动（PA8=TIM1_CH1，72MHz/36000=2kHz PWM）
 */
#include "bsp_reg.h"
#include "bsp_beep.h"

static volatile uint8_t s_beep_on;

void BEEP_Init(void)
{
    RCC->APB2ENR |= GPIOA_EN | TIM1_EN;
    GPIOA->CRH &= ~((uint32_t)0xFUL);
    GPIOA->CRH |= 0xBUL;                      /* PA8 复用推挽 */

    TIM1->CR1=0UL; TIM1->PSC=0UL; TIM1->ARR=BEEP_TIM_ARR; TIM1->CCR1=0UL;
    TIM1->CCMR1 = ((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM1->CCER = 1UL; TIM1->BDTR = (1UL<<15); TIM1->EGR = 1UL;
    TIM1->CR1 = ((uint32_t)1UL<<7)|1UL;
    s_beep_on = 0u;
}

void BEEP_Set(uint8_t on)
{
    TIM1->CCR1 = (on != 0u) ? BEEP_TIM_CCR : 0UL;
    s_beep_on = on;
    TIM1->EGR = 1UL;
}
