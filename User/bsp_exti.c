/*
 * bsp_exti.c —— 按键 EXTI 驱动与中断服务函数
 * 中断只置标志并关掉本线中断，消抖/动作由 key_task 完成。
 */
#include "bsp_reg.h"
#include "bsp_exti.h"

volatile uint8_t g_req_k1;
volatile uint8_t g_req_k2;

void EXTI_Key_Init(void)
{
    RCC->APB2ENR |= AFIO_EN | GPIOA_EN | GPIOC_EN;

    /* PA0 浮空输入（K1） */
    GPIOA->CRL &= ~((uint32_t)0xFUL);
    GPIOA->CRL |= (1UL<<2);
    /* PC13 输入（K2） */
    GPIOC->CRH &= ~((uint32_t)0xFUL<<20);
    GPIOC->CRH |= ((uint32_t)0x4UL<<20);

    AFIO->EXTICR1 &= ~((uint32_t)0xFUL);       AFIO->EXTICR1 |= (EXTI_SRC_PA<<0);
    AFIO->EXTICR4 &= ~((uint32_t)0xFUL<<4);    AFIO->EXTICR4 |= (EXTI_SRC_PC<<4);
    EXTI->RTSR |= EXTI0_LINE|EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE|EXTI13_LINE);
    EXTI->IMR  |= EXTI0_LINE|EXTI13_LINE;
    EXTI->PR    = EXTI0_LINE|EXTI13_LINE;
    NVIC_ISER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL << ((EXTI15_10_IRQn-32UL) & 0x1FUL));

    g_req_k1 = 0u;
    g_req_k2 = 0u;
}

void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI0_LINE;
    EXTI->IMR &= ~EXTI0_LINE;
    g_req_k1 = 1u;
}

void EXTI15_10_IRQHandler(void)
{
    if ((EXTI->PR & EXTI13_LINE) != 0UL)
    {
        EXTI->PR = EXTI13_LINE;
        EXTI->IMR &= ~EXTI13_LINE;
        g_req_k2 = 1u;
    }
}
