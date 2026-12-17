/*
 * bsp_exti.h —— 按键外部中断（K1=PA0/EXTI0，K2=PC13/EXTI13，上升沿）
 * 中断里只置请求标志，实际动作交给 key_task 完成。
 */
#ifndef __BSP_EXTI_H
#define __BSP_EXTI_H

#include <stdint.h>

extern volatile uint8_t g_req_k1;
extern volatile uint8_t g_req_k2;

void EXTI_Key_Init(void);

#endif /* __BSP_EXTI_H */
