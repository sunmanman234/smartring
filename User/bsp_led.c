/*
 * bsp_led.c —— RGB 七彩灯驱动
 *   R:PB5=TIM3_CH2  G:PB0=TIM3_CH3  B:PB1=TIM3_CH4（部分重映射），共阳极低有效
 */
#include "bsp_reg.h"
#include "bsp_led.h"

void LED_GPIO_Init(void)
{
    /* 使能 AFIO / GPIOB / TIM3 时钟 */
    RCC->APB2ENR |= AFIO_EN | GPIOB_EN;
    RCC->APB1ENR |= TIM3_EN;

    /* PB5/PB0/PB1 先推挽输出并置高（灭） */
    GPIOB->BSRR = (1UL<<5)|(1UL<<0)|(1UL<<1);
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0x2UL<<0)|((uint32_t)0x2UL<<4)|((uint32_t)0x2UL<<20));

    /* TIM3 PWM：部分重映射，ARR=PWM_PERIOD-1，CH2/3/4 PWM 模式1 */
    AFIO->MAPR &= ~((uint32_t)(0x3UL<<10));
    AFIO->MAPR |= TIM3_PARTIAL_REMAP;
    TIM3->PSC=0UL; TIM3->ARR=PWM_PERIOD-1UL;
    TIM3->CCR2=0UL; TIM3->CCR3=0UL; TIM3->CCR4=0UL;
    TIM3->CCMR1 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11);
    TIM3->CCMR2 = ((uint32_t)6UL<<12)|((uint32_t)1UL<<11)|((uint32_t)6UL<<4)|((uint32_t)1UL<<3);
    TIM3->CCER = ((uint32_t)1UL<<4)|((uint32_t)1UL<<5)|((uint32_t)1UL<<8)|
                 ((uint32_t)1UL<<9)|((uint32_t)1UL<<12)|((uint32_t)1UL<<13);
    TIM3->EGR = 1UL; TIM3->CR1 = ((uint32_t)1UL<<7)|1UL;

    /* PB5/PB0/PB1 切复用推挽，交给 TIM3 */
    GPIOB->CRL &= ~(((uint32_t)0xFUL<<0)|((uint32_t)0xFUL<<4)|((uint32_t)0xFUL<<20));
    GPIOB->CRL |=  (((uint32_t)0xBUL<<0)|((uint32_t)0xBUL<<4)|((uint32_t)0xBUL<<20));
}

void LED_SetRGB(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint32_t)r;   /* PB5 */
    TIM3->CCR3 = (uint32_t)g;   /* PB0 */
    TIM3->CCR4 = (uint32_t)b;   /* PB1 */
}
