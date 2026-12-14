#include "stm32f10x.h"

/******************************************************************************
  * K1 / K2 双按键开关控制 —— 外部中断（EXTI）版本（野火 F103 指南者）
  *
  * 硬件连接：
  *   按键 K1 -> PA0 -> EXTI0     按键 K2 -> PC13 -> EXTI13（按下为高电平，外部下拉）
  *   蜂鸣器  -> PA8    （PA8=1 三极管导通，蜂鸣器响；PA8=0 灭）
  *   七彩灯 RGB 共阳：R=PB5, G=PB0, B=PB1 -> TIM3_CH2/3/4（需 TIM3 部分重映射）
  *
  * 功能（两路完全独立）：
  *   K1：按一次七彩灯亮（八色逐个循环），再按一次灭
  *   K2：按一次蜂鸣器响，再按一次灭
  *
  * 中断机制说明：
  *   按键检测走外部中断，不再由主循环轮询。按下瞬间产生上升沿触发 EXTI，
  *   在中断服务函数（stm32f10x_it.c）中消抖并置按键确认标志，
  *   主循环只根据标志翻转灯/蜂鸣器状态，响应及时且不阻塞。
  *   彩灯换色仍用 SysTick 提供的 1ms 时基（轮询 COUNTFLAG，不占中断）。
  ******************************************************************************/

/* ============ 按键中断产生的确认标志（在 stm32f10x_it.c 中被置位） ============ */
volatile uint8_t g_led_key_pressed  = 0;    /* K1 按下确认 */
volatile uint8_t g_beep_key_pressed = 0;    /* K2 按下确认 */

/* ============ 按键 ============ */
#define KEY1_PORT        GPIOA
#define KEY1_CLK         RCC_APB2Periph_GPIOA
#define KEY1_PIN         GPIO_Pin_0
#define KEY1_PORT_SRC    GPIO_PortSourceGPIOA
#define KEY1_PIN_SRC     GPIO_PinSource0
#define KEY1_LINE        EXTI_Line0
#define KEY1_IRQn        EXTI0_IRQn

#define KEY2_PORT        GPIOC
#define KEY2_CLK         RCC_APB2Periph_GPIOC
#define KEY2_PIN         GPIO_Pin_13
#define KEY2_PORT_SRC    GPIO_PortSourceGPIOC
#define KEY2_PIN_SRC     GPIO_PinSource13
#define KEY2_LINE        EXTI_Line13
#define KEY2_IRQn        EXTI15_10_IRQn      /* EXTI10~15 共用此中断向量 */

/* ============ 蜂鸣器 ============ */
#define BEEP_PORT        GPIOA
#define BEEP_CLK         RCC_APB2Periph_GPIOA
#define BEEP_PIN         GPIO_Pin_8
#define BEEP_ON()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/* ============ 七彩灯 ============ */
#define RGB_TIM          TIM3
#define RGB_TIM_CLK      RCC_APB1Periph_TIM3
#define RGB_PWM_PERIOD   255               /* 亮度 0~255 */
#define COLOR_HOLD_MS    1000              /* 每色保持时间：1 秒 */

/* 八色 RGB888：{R, G, B}，数值越大越亮（共阳低电平点亮，CCR 越大越亮） */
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
#define COLOR_COUNT  (sizeof(COLOR_TABLE) / sizeof(COLOR_TABLE[0]))

/* ============ 全局 1ms 时基（供彩灯换色使用） ============ */
static volatile uint32_t g_ms = 0;

/**
  * @brief  初始化 SysTick 为自由运行的 1ms 时基（不开启中断）
  */
static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/**
  * @brief  阻塞等待 1ms，并推进全局时基
  */
static void Delay_1ms(void)
{
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
    g_ms++;
}

/**
  * @brief  初始化按键 GPIO（PA0、PC13 浮空输入，外部已下拉）
  */
static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_CLK | KEY2_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/**
  * @brief  配置按键外部中断（上升沿触发，NVIC 使能）
  * @note   EXTI 时钟来自 AFIO，需先使能 AFIO 时钟；
  *         PC13 属于 EXTI10~15，与 PA0 用不同的中断向量。
  */
static void KEY_EXTI_Config(void)
{
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 优先级分组：2 位抢占、2 位子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    /* --- K1: PA0 -> EXTI0 --- */
    GPIO_EXTILineConfig(KEY1_PORT_SRC, KEY1_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = KEY1_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;   /* 按下：低->高 */
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* --- K2: PC13 -> EXTI13 --- */
    GPIO_EXTILineConfig(KEY2_PORT_SRC, KEY2_PIN_SRC);
    EXTI_InitStructure.EXTI_Line    = KEY2_LINE;
    EXTI_Init(&EXTI_InitStructure); /* 其余参数与 K1 相同：中断模式、上升沿、使能 */

    /* --- NVIC: EXTI0 --- */
    NVIC_InitStructure.NVIC_IRQChannel                   = KEY1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* --- NVIC: EXTI15_10（包含 EXTI13）--- */
    NVIC_InitStructure.NVIC_IRQChannel = KEY2_IRQn;
    NVIC_Init(&NVIC_InitStructure);     /* 其余参数不变 */
}

/**
  * @brief  初始化蜂鸣器 GPIO（PA8 推挽输出，默认关闭）
  */
static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

/**
  * @brief  初始化七彩灯 GPIO（PB0/PB1/PB5 复用推挽输出）
  */
static void RGB_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* PB5 用作 TIM3_CH2，必须开启 TIM3 部分重映射 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
  * @brief  初始化 TIM3 PWM（72MHz/72=1MHz，周期 256 -> 约 3.9kHz）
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

    /* 共阳灯低电平点亮，输出极性设为 Low：CCR 越大，亮的时间越长 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_Low;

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
  * @brief  设置 RGB 三路亮度（0~255）
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(RGB_TIM, r);
    TIM_SetCompare3(RGB_TIM, g);
    TIM_SetCompare4(RGB_TIM, b);
}

int main(void)
{
    uint8_t  led_on  = 0;                   /* 七彩灯开关：上电默认灭 */
    uint8_t  beep_on = 0;                   /* 蜂鸣器开关：上电默认灭 */
    uint8_t  color_idx = 0;                 /* 当前颜色序号 */
    uint32_t last_color_ms = 0;             /* 上次换色时刻 */

    SysTick_Init();
    KEY_GPIO_Config();
    KEY_EXTI_Config();
    BEEP_GPIO_Config();
    RGB_GPIO_Config();
    RGB_TIM3_Config();

    RGB_SetColor(0, 0, 0);                  /* 上电灯灭 */
    BEEP_OFF();                             /* 上电蜂鸣器不响 */

    while (1)
    {
        Delay_1ms();                        /* 推进 1ms 时基 */

        /* ---- K1 中断确认标志：翻转七彩灯 ---- */
        if (g_led_key_pressed)
        {
            g_led_key_pressed = 0;          /* 清标志，等待下一次按下 */
            led_on = !led_on;
            if (led_on)
            {
                color_idx = 0;
                last_color_ms = g_ms;
                RGB_SetColor(COLOR_TABLE[0][0], COLOR_TABLE[0][1], COLOR_TABLE[0][2]);
            }
            else
            {
                RGB_SetColor(0, 0, 0);      /* 灭灯 */
            }
        }

        /* ---- K2 中断确认标志：翻转蜂鸣器 ---- */
        if (g_beep_key_pressed)
        {
            g_beep_key_pressed = 0;         /* 清标志，等待下一次按下 */
            beep_on = !beep_on;
            if (beep_on)
            {
                BEEP_ON();                  /* 持续响 */
            }
            else
            {
                BEEP_OFF();                 /* 灭 */
            }
        }

        /* ---- 七彩灯：仅在点亮状态下按节拍换色，与蜂鸣器互不干扰 ---- */
        if (led_on && ((g_ms - last_color_ms) >= COLOR_HOLD_MS))
        {
            last_color_ms = g_ms;
            color_idx++;
            if (color_idx >= COLOR_COUNT)
            {
                color_idx = 0;
            }
            RGB_SetColor(COLOR_TABLE[color_idx][0],
                         COLOR_TABLE[color_idx][1],
                         COLOR_TABLE[color_idx][2]);
        }
    }
}

/*********************************************END OF FILE**********************/
