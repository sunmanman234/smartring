/*
 * bsp_beep.h —— 蜂鸣器（PA8 = TIM1_CH1，2kHz PWM）
 */
#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include <stdint.h>

void BEEP_Init(void);
void BEEP_Set(uint8_t on);

#endif /* __BSP_BEEP_H */
