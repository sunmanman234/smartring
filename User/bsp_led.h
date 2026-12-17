/*
 * bsp_led.h —— RGB 七彩灯（TIM3_CH2/3/4 部分重映射，共阳极低有效）
 *   R:PB5  G:PB0  B:PB1
 */
#ifndef __BSP_LED_H
#define __BSP_LED_H

#include <stdint.h>

void LED_GPIO_Init(void);       /* GPIO + TIM3 PWM 初始化，最后切到复用推挽 */
void LED_SetRGB(uint8_t r, uint8_t g, uint8_t b);

#endif /* __BSP_LED_H */
