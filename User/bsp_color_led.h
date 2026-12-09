#ifndef __BSP_COLOR_LED_H
#define __BSP_COLOR_LED_H

#include "stm32f10x.h"

/******************************************************************************
  * 七彩 RGB 灯驱动（野火 F103 指南者）
  *
  * 硬件：RGB 共阳接法（阳极接 3V3，阴极接 GPIO，低电平点亮）
  *
  *   LED1（板载）：
  *     R -> PB5 -> TIM3_CH2（需 TIM3 部分重映射）
  *     G -> PB0 -> TIM3_CH3
  *     B -> PB1 -> TIM3_CH4
  *
  *   LED2（外接）：
  *     R -> PB6 -> TIM4_CH1
  *     G -> PB7 -> TIM4_CH2
  *     B -> PB8 -> TIM4_CH3
  *
  * 只需一路时：main.c 里改用 ColorLED_SetHue(COLOR_LED1, hue) 即可，
  *            外接那路不接线也不影响板载灯。
  ******************************************************************************/

/* RGB 灯编号 */
typedef enum
{
    COLOR_LED1 = 0,                 /* 板载 RGB：TIM3 */
    COLOR_LED2,                     /* 外接 RGB：TIM4 */
    COLOR_LED_NUM
} ColorLED_TypeDef;

/* 亮度范围：0~255，数值越大越亮 */
#define COLOR_LED_MAX   255

/* 初始化两路 RGB 的 GPIO 与 PWM */
void ColorLED_Init(void);

/* 设置某一路的 RGB 亮度（0~255） */
void ColorLED_SetColor(ColorLED_TypeDef led, uint8_t r, uint8_t g, uint8_t b);

/* 设置某一路的色相（0~359），饱和度/亮度最大，内部转成 RGB */
void ColorLED_SetHue(ColorLED_TypeDef led, uint16_t hue);

/* 两路同步设置为同一色相 */
void ColorLED_AllSetHue(uint16_t hue);

/* 关闭某一路 / 关闭全部 */
void ColorLED_Off(ColorLED_TypeDef led);
void ColorLED_AllOff(void);

#endif /* __BSP_COLOR_LED_H */
