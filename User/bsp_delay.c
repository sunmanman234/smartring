/*
 * bsp_delay.c —— DWT 微秒延时
 * Cortex-M3 的 DWT->CYCCNT 在 72MHz 下每周期 1/72 us，1us = 72 周期。
 */
#include "bsp_reg.h"
#include "bsp_delay.h"

#define DWT_CYCLES_PER_US 72UL

void Delay_Init(void)
{
    DEMCR |= (1UL << 24);       /* 使能 DWT */
    DWT_CYCCNT = 0UL;
    DWT_CTRL |= 1UL;            /* 使能周期计数器 */
}

void Delay_us(uint32_t us)
{
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = us * DWT_CYCLES_PER_US;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}
