/*
 * bsp_delay.h —— 基于 DWT 周期计数器的微秒延时（72MHz 下 1us=72 周期）
 * 主要供 DHT11 单总线时序使用。
 */
#ifndef __BSP_DELAY_H
#define __BSP_DELAY_H

#include <stdint.h>

void Delay_Init(void);
void Delay_us(uint32_t us);

#endif /* __BSP_DELAY_H */
