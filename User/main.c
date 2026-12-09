#include "stm32f10x.h"

/******************************************************************************
  * 八色逐色显示（野火 F103 指南者板载 RGB 灯）
  *
  * 硬件：RGB 为共阳接法（阳极接 3V3，阴极接 GPIO，低电平点亮）
  *   R -> PB5 -> TIM3_CH2（需开启 TIM3 部分重映射）
  *   G -> PB0 -> TIM3_CH3
  *   B -> PB1 -> TIM3_CH4
  *
  * 效果：红、橙、黄、绿、青、蓝、紫、白 八种颜色逐个显示，
  *       每色保持 COLOR_HOLD_MS 毫秒后切换到下一色，循环往复。
  *       不做渐变过渡。
  ******************************************************************************/

#define RGB_TIM          TIM3
#define RGB_TIM_CLK      RCC_APB1Periph_TIM3
#define RGB_PWM_PERIOD   255                 /* 亮度 0~255 */

/* 每种颜色保持的时间（ms）：1000 = 每色亮 1 秒 */
#define COLOR_HOLD_MS    1000

/* 八色 RGB888 数值：{R, G, B}，数值越大越亮 */
static const uint8_t COLOR_TABLE[8][3] =
{
    {255,   0,   0},    /* 红 */
    {255, 128,   0},    /* 橙 */
    {255, 255,   0},    /* 黄 */
    {  0, 255,   0},    /* 绿 */
    {  0, 255, 255},    /* 青 */
    {  0,   0, 255},    /* 蓝 */
    {128,   0, 255},    /* 紫 */
    {255, 255, 255}     /* 白（三色全亮）*/
};

/**
  * @brief  毫秒级延时（使用 SysTick 轮询，不占用中断）
  * @param  ms  延时的毫秒数
  */
static void Delay_ms(uint32_t ms)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;          /* 关闭 SysTick */

    /* 选择 HCLK 作为 SysTick 时钟：SystemCoreClock 通常为 72MHz */
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;       /* 1ms 重装值 */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (ms--)
    {
        /* 计数到 0 时 COUNTFLAG 置 1，读取 CTRL 会自动清零 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
        {
        }
    }

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;          /* 关闭 SysTick */
}

/**
  * @brief  初始化 RGB 灯 GPIO（PB0/PB1/PB5 复用推挽输出）
  */
static void RGB_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* PB5 用作 TIM3_CH2，必须开启 TIM3 部分重映射 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;    /* 复用推挽输出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
  * @brief  初始化 TIM3 PWM（72MHz / 72 = 1MHz，周期 256 -> 约 3.9kHz）
  */
static void RGB_TIM3_Config(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef        TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RGB_TIM_CLK, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler     = 72 - 1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period        = RGB_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(RGB_TIM, &TIM_TimeBaseStructure);

    /* 共阳灯低电平点亮，故输出极性设为 Low：CCR 越大，亮的时间越长 */
    TIM_OCStructInit(&TIM_OCInitStructure);              /* 结构体清零，避免随机值 */
    TIM_OCInitStructure.TIM_OCMode       = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState  = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse        = 0;
    TIM_OCInitStructure.TIM_OCPolarity   = TIM_OCPolarity_Low;

    TIM_OC2Init(RGB_TIM, &TIM_OCInitStructure);         /* PB5 -> CH2 -> R */
    TIM_OC3Init(RGB_TIM, &TIM_OCInitStructure);         /* PB0 -> CH3 -> G */
    TIM_OC4Init(RGB_TIM, &TIM_OCInitStructure);         /* PB1 -> CH4 -> B */

    TIM_OC2PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(RGB_TIM, ENABLE);

    TIM_Cmd(RGB_TIM, ENABLE);
}

/**
  * @brief  设置 RGB 三路亮度（0~255，数值越大越亮）
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(RGB_TIM, r);
    TIM_SetCompare3(RGB_TIM, g);
    TIM_SetCompare4(RGB_TIM, b);
}

int main(void)
{
    uint8_t i;

    RGB_GPIO_Config();
    RGB_TIM3_Config();

    while (1)
    {
        /* 八色逐个显示，每色保持 COLOR_HOLD_MS 后切换到下一色 */
        for (i = 0; i < 8; i++)
        {
            RGB_SetColor(COLOR_TABLE[i][0],   /* R */
                         COLOR_TABLE[i][1],   /* G */
                         COLOR_TABLE[i][2]);  /* B */
            Delay_ms(COLOR_HOLD_MS);
        }
    }
}

/*********************************************END OF FILE**********************/
