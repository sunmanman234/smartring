#include "bsp_color_led.h"

/******************************************************************************
  * 七彩 RGB 灯驱动实现
  *
  * TIM3 时钟 72MHz / 72 = 1MHz，ARR=255 -> PWM 约 3.9kHz
  * TIM4 同上。共阳灯低电平点亮，PWM 极性设为 Low：CCR 越大越亮。
  ******************************************************************************/

/* ---- 板载 RGB：TIM3_CH2/CH3/CH4 ---- */
#define LED1_TIM          TIM3
#define LED1_TIM_CLK      RCC_APB1Periph_TIM3
#define LED1_GPIO_PORT    GPIOB
#define LED1_GPIO_CLK     RCC_APB2Periph_GPIOB
#define LED1_R_PIN        GPIO_Pin_5        /* CH2，部分重映射 */
#define LED1_G_PIN        GPIO_Pin_0        /* CH3 */
#define LED1_B_PIN        GPIO_Pin_1        /* CH4 */

/* ---- 外接 RGB：TIM4_CH1/CH2/CH3（无需重映射） ---- */
#define LED2_TIM          TIM4
#define LED2_TIM_CLK      RCC_APB1Periph_TIM4
#define LED2_GPIO_PORT    GPIOB
#define LED2_GPIO_CLK     RCC_APB2Periph_GPIOB
#define LED2_R_PIN        GPIO_Pin_6        /* CH1 */
#define LED2_G_PIN        GPIO_Pin_7        /* CH2 */
#define LED2_B_PIN        GPIO_Pin_8        /* CH3 */

#define LED_PWM_PERIOD    255

/**
  * @brief  初始化一路 RGB 的 GPIO
  * @param  port  GPIO 端口
  * @param  pin   三个引脚（R/G/B）
  */
static void ColorLED_GPIO_Config(GPIO_TypeDef* port, uint16_t pin)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    GPIO_InitStructure.GPIO_Pin   = pin;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;    /* 复用推挽输出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(port, &GPIO_InitStructure);
}

/**
  * @brief  初始化一路定时器 PWM（三个通道）
  * @param  TIMx  定时器
  * @param  clk   定时器时钟
  */
static void ColorLED_TIM_Config(TIM_TypeDef* TIMx, uint32_t clk)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef        TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(clk, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler     = 72 - 1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period        = LED_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIMx, &TIM_TimeBaseStructure);

    /* 共阳：低电平有效，CCR 越大越亮 */
    TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse        = 0;
    TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_Low;

    TIM_OC1Init(TIMx, &TIM_OCInitStructure);
    TIM_OC2Init(TIMx, &TIM_OCInitStructure);
    TIM_OC3Init(TIMx, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIMx, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIMx, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIMx, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIMx, ENABLE);

    TIM_Cmd(TIMx, ENABLE);
}

/**
  * @brief  初始化两路 RGB 灯
  */
void ColorLED_Init(void)
{
    /* 板载：GPIOB + AFIO 时钟，开启 TIM3 部分重映射（PB5 作 CH2） */
    RCC_APB2PeriphClockCmd(LED1_GPIO_CLK | LED2_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    ColorLED_GPIO_Config(LED1_GPIO_PORT, LED1_R_PIN | LED1_G_PIN | LED1_B_PIN);
    ColorLED_GPIO_Config(LED2_GPIO_PORT, LED2_R_PIN | LED2_G_PIN | LED2_B_PIN);

    ColorLED_TIM_Config(LED1_TIM, LED1_TIM_CLK);
    ColorLED_TIM_Config(LED2_TIM, LED2_TIM_CLK);

    ColorLED_AllOff();
}

/**
  * @brief  设置某一路 RGB 亮度
  */
void ColorLED_SetColor(ColorLED_TypeDef led, uint8_t r, uint8_t g, uint8_t b)
{
    TIM_TypeDef* tim = (led == COLOR_LED1) ? LED1_TIM : LED2_TIM;

    /* 板载：CH2=R, CH3=G, CH4=B；外接：CH1=R, CH2=G, CH3=B */
    if (led == COLOR_LED1)
    {
        TIM_SetCompare2(tim, r);
        TIM_SetCompare3(tim, g);
        TIM_SetCompare4(tim, b);
    }
    else
    {
        TIM_SetCompare1(tim, r);
        TIM_SetCompare2(tim, g);
        TIM_SetCompare3(tim, b);
    }
}

/**
  * @brief  色相（0~359）转 RGB 并设置到指定灯
  *         0红 60黄 120绿 180青 240蓝 300紫 360回红
  */
void ColorLED_SetHue(ColorLED_TypeDef led, uint16_t hue)
{
    uint8_t sector = hue / 60;                                    /* 0~5 扇区 */
    uint8_t t = (uint8_t)((uint32_t)(hue % 60) * 255 / 60);        /* 0~254 */
    uint8_t r, g, b;

    switch (sector)
    {
        case 0:  r = 255;     g = t;       b = 0;      break;  /* 红 -> 黄 */
        case 1:  r = 255 - t; g = 255;     b = 0;      break;  /* 黄 -> 绿 */
        case 2:  r = 0;       g = 255;     b = t;      break;  /* 绿 -> 青 */
        case 3:  r = 0;       g = 255 - t; b = 255;    break;  /* 青 -> 蓝 */
        case 4:  r = t;       g = 0;       b = 255;    break;  /* 蓝 -> 紫 */
        default: r = 255;     g = 0;       b = 255 - t; break;  /* 紫 -> 红 */
    }

    ColorLED_SetColor(led, r, g, b);
}

/**
  * @brief  两路同步设为同一色相
  */
void ColorLED_AllSetHue(uint16_t hue)
{
    ColorLED_SetHue(COLOR_LED1, hue);
    ColorLED_SetHue(COLOR_LED2, hue);
}

/**
  * @brief  关闭某一路
  */
void ColorLED_Off(ColorLED_TypeDef led)
{
    ColorLED_SetColor(led, 0, 0, 0);
}

/**
  * @brief  关闭全部
  */
void ColorLED_AllOff(void)
{
    ColorLED_Off(COLOR_LED1);
    ColorLED_Off(COLOR_LED2);
}
