#include "stm32f10x.h"

/******************************************************************************
  * 蜂鸣器驱动说明（依据“野火_指南者”原理图）：
  *   PA8 --1K电阻--> Q4(S8050)基极，Q4发射极接GND，集电极接蜂鸣器负端，
  *   蜂鸣器正端接3V3，并并联1N4148续流二极管。
  *   所以：PA8 = 1 时三极管导通，蜂鸣器响；PA8 = 0 时蜂鸣器不响。
  * 本程序上电后循环发出 SOS 求救信号：··· --- ···（三短、三长、三短），
  * 每轮间隔 7 个时间单位后重复。
  ******************************************************************************/

#define BEEP_GPIO_PORT   GPIOA
#define BEEP_GPIO_CLK    RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN    GPIO_Pin_8

#define BEEP_ON()        GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

/* 摩斯电码时序（以 BEEP_UNIT_MS 为 1 个时间单位）：
 * 点 = 1 单位，划 = 3 单位，符号间隔 = 1 单位，字母间隔 = 3 单位，
 * 一轮 SOS 发完后间隔 7 单位再重复。 */
#define BEEP_UNIT_MS     100
#define BEEP_DOT_MS      (BEEP_UNIT_MS * 1)
#define BEEP_DASH_MS     (BEEP_UNIT_MS * 3)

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
  * @brief  初始化蜂鸣器 GPIO（PA8 推挽输出）
  */
static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;   /* 推挽输出 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF();                                         /* 默认不响 */
}

/**
  * @brief  鸣叫指定时长后静音
  * @param  ms  响的时间（毫秒）
  */
static void BEEP_Tone(uint16_t ms)
{
    BEEP_ON();
    Delay_ms(ms);
    BEEP_OFF();
}

/**
  * @brief  发出一遍 SOS 求救信号：··· --- ···
  *         点 100ms，划 300ms，符号间隔 100ms，字母间隔 300ms
  */
static void BEEP_SOS(void)
{
    uint8_t i;

    /* S: · · · */
    for (i = 0; i < 3; i++)
    {
        BEEP_Tone(BEEP_DOT_MS);
        Delay_ms(BEEP_UNIT_MS);
    }
    Delay_ms(BEEP_UNIT_MS * 2);                 /* 补足字母间隔至 3 单位 */

    /* O: — — — */
    for (i = 0; i < 3; i++)
    {
        BEEP_Tone(BEEP_DASH_MS);
        Delay_ms(BEEP_UNIT_MS);
    }
    Delay_ms(BEEP_UNIT_MS * 2);                 /* 补足字母间隔至 3 单位 */

    /* S: · · · */
    for (i = 0; i < 3; i++)
    {
        BEEP_Tone(BEEP_DOT_MS);
        Delay_ms(BEEP_UNIT_MS);
    }
}

int main(void)
{
    BEEP_GPIO_Config();

    while (1)
    {
        BEEP_SOS();                             /* 发送一遍 SOS */
        Delay_ms(BEEP_UNIT_MS * 7);             /* 间隔 7 个时间单位后重复 */
    }
}

/*********************************************END OF FILE**********************/
