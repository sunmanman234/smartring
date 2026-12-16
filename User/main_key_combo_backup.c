#include "stm32f10x.h"

/******************************************************************************
  * 温湿度监测 + 按键控制灯/蜂鸣器（野火 F103 指南者 / STM32F103ZE）
  *
  * 功能：
  *   1) 每 2 秒读取 DHT11 温湿度，USART1（115200-8-N-1）打印到野火调试助手
  *   2) K1(PA0)：按一次 RGB 灯亮（八色循环），再按一次灭
  *   3) K2(PC13)：按一次蜂鸣器响，再按一次停
  *   4) 按键动作同时回显到串口，方便在调试助手里确认
  *
  * 硬件连接：
  *   DHT11  DATA -> PB12（用 STM32 内部上拉，无需外接电阻）
  *   K1 -> PA0      K2 -> PC13      （按下为高，外部下拉）
  *   蜂鸣器 -> PA8 （高电平响）
  *   RGB 共阳：R=PB5, G=PB0, B=PB1（TIM3_CH2/3/4，部分重映射）
  *   USART1: TX=PA9, RX=PA10
  *
  * 时基设计：SysTick 设为 1us 自由运行，Delay_us 每拍同时推进 g_ms，
  *          因此 DHT11 的阻塞读取不会影响按键消抖和彩灯换色计时。
  ******************************************************************************/

/*==================== 用户配置 ====================*/
#define DHT11_GPIO_PORT      GPIOB
#define DHT11_GPIO_CLK       RCC_APB2Periph_GPIOB
#define DHT11_GPIO_PIN       GPIO_Pin_12
#define READ_INTERVAL_MS     2000        /* 温湿度读取间隔（DHT11 最小 1 秒） */
#define USART1_BAUDRATE      115200

/*==================== 按键 ====================*/
#define KEY1_PORT        GPIOA
#define KEY1_CLK         RCC_APB2Periph_GPIOA
#define KEY1_PIN         GPIO_Pin_0
#define KEY2_PORT        GPIOC
#define KEY2_CLK         RCC_APB2Periph_GPIOC
#define KEY2_PIN         GPIO_Pin_13
#define KEY_ON           1
#define KEY_OFF          0
#define KEY_DEBOUNCE_MS  20
#define KEY_READ(port, pin)  GPIO_ReadInputDataBit(port, pin)

/*==================== 蜂鸣器 ====================*/
#define BEEP_PORT        GPIOA
#define BEEP_CLK         RCC_APB2Periph_GPIOA
#define BEEP_PIN         GPIO_Pin_8
#define BEEP_ON()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()       GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

/*==================== 七彩灯 ====================*/
#define RGB_TIM          TIM3
#define RGB_TIM_CLK      RCC_APB1Periph_TIM3
#define RGB_PWM_PERIOD   255
#define COLOR_HOLD_MS    1000
static const uint8_t COLOR_TABLE[8][3] =
{
    {255,   0,   0}, {255, 128,   0}, {255, 255,   0}, {  0, 255,   0},
    {  0, 255, 255}, {  0,   0, 255}, {128,   0, 255}, {255, 255, 255}
};
#define COLOR_COUNT  (sizeof(COLOR_TABLE) / sizeof(COLOR_TABLE[0]))

/*==================== 数据结构 ====================*/
typedef struct
{
    uint8_t humidity_int;
    uint8_t humidity_dec;
    uint8_t temp_int;
    uint8_t temp_dec;
} DHT11_Data;

typedef struct
{
    uint8_t  last_raw;
    uint32_t change_ms;
    uint8_t  stable;
} Key_TypeDef;

/*==================== 全局时基 ====================*/
static volatile uint32_t g_us = 0;
static volatile uint32_t g_ms = 0;

static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = (SystemCoreClock / 1000000) - 1;   /* 1us */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/** @brief 推进 1us，并累计到 1ms */
static void Tick_1us(void)
{
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
    g_us++;
    if (g_us >= 1000)
    {
        g_us = 0;
        g_ms++;
    }
}

static void Delay_us(uint32_t us)
{
    while (us--)
    {
        Tick_1us();
    }
}

static void Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        Delay_us(1000);
    }
}

/*==================== USART1 ====================*/
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1 | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = USART1_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}

static void SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, ch);
}

static void SendStr(const char *str)
{
    while (*str)
    {
        SendByte((uint8_t)*str++);
    }
}

static void SendNum(uint16_t num)
{
    char buf[8];
    uint8_t i = 0;
    if (num == 0)
    {
        SendByte('0');
        return;
    }
    while (num > 0)
    {
        buf[i++] = (char)('0' + (num % 10));
        num /= 10;
    }
    while (i--)
    {
        SendByte((uint8_t)buf[i]);
    }
}

/*==================== 按键 ====================*/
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

static uint8_t KEY_Scan(Key_TypeDef *key, uint8_t raw)
{
    uint8_t event = 0;
    if (raw != key->last_raw)
    {
        key->last_raw = raw;
        key->change_ms = g_ms;
    }
    else if ((g_ms - key->change_ms) >= KEY_DEBOUNCE_MS)
    {
        if ((raw == KEY_ON) && (key->stable == 0))
        {
            key->stable = 1;
            event = 1;
        }
        else if (raw == KEY_OFF)
        {
            key->stable = 0;
        }
    }
    return event;
}

/*==================== 蜂鸣器 / RGB ====================*/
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

static void RGB_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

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
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_Low;   /* 共阳 */
    TIM_OC2Init(RGB_TIM, &TIM_OCInitStructure);
    TIM_OC3Init(RGB_TIM, &TIM_OCInitStructure);
    TIM_OC4Init(RGB_TIM, &TIM_OCInitStructure);
    TIM_OC2PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(RGB_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(RGB_TIM, ENABLE);
    TIM_Cmd(RGB_TIM, ENABLE);
}

static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(RGB_TIM, r);
    TIM_SetCompare3(RGB_TIM, g);
    TIM_SetCompare4(RGB_TIM, b);
}

/*==================== DHT11 驱动 ====================*/
#define DHT11_LOW()   GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_HIGH()  GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_READ()  GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)

/** @brief output=1 推挽输出；output=0 上拉输入（内部上拉，无需外接电阻） */
static void DHT11_Mode(uint8_t output)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin   = DHT11_GPIO_PIN;
    g.GPIO_Mode  = output ? GPIO_Mode_Out_PP : GPIO_Mode_IPU;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &g);
}

static void DHT11_GPIO_Config(void)
{
    RCC_APB2PeriphClockCmd(DHT11_GPIO_CLK, ENABLE);
    DHT11_Mode(1);
    DHT11_HIGH();
}

static void DHT11_LineCheck(void)
{
    DHT11_Mode(0);
    Delay_us(20);
    if (DHT11_READ() == 0)
    {
        SendStr("[Warn] DATA idle LOW -> check wiring (short to GND / wrong pin)\r\n");
    }
    else
    {
        SendStr("[Info] DATA idle HIGH (OK)\r\n");
    }
    DHT11_Mode(1);
    DHT11_HIGH();
}

static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, byte = 0;
    uint16_t t;
    for (i = 0; i < 8; i++)
    {
        t = 0;
        while (DHT11_READ() == 0)
        {
            if (++t > 200) break;
            Delay_us(1);
        }
        Delay_us(40);
        byte <<= 1;
        if (DHT11_READ() == 1)
        {
            byte |= 1;
        }
        t = 0;
        while (DHT11_READ() == 1)
        {
            if (++t > 200) break;
            Delay_us(1);
        }
    }
    return byte;
}

/** @retval 0=成功, 1=无应答低, 2=无应答高, 3=校验失败 */
static uint8_t DHT11_Read(DHT11_Data *data)
{
    uint8_t buf[5], i;
    uint16_t t;
    DHT11_Mode(1);
    DHT11_LOW();
    Delay_ms(20);
    DHT11_HIGH();
    Delay_us(30);
    DHT11_Mode(0);

    t = 0;
    while (DHT11_READ() == 1)
    {
        if (++t > 200) return 1;
        Delay_us(1);
    }
    t = 0;
    while (DHT11_READ() == 0)
    {
        if (++t > 200) return 2;
        Delay_us(1);
    }
    for (i = 0; i < 5; i++)
    {
        buf[i] = DHT11_ReadByte();
    }
    DHT11_Mode(1);
    DHT11_HIGH();

    if (buf[4] != (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]))
    {
        return 3;
    }
    data->humidity_int = buf[0];
    data->humidity_dec = buf[1];
    data->temp_int     = buf[2];
    data->temp_dec     = buf[3];
    return 0;
}

/*==================== 主函数 ====================*/
int main(void)
{
    static Key_TypeDef key1 = {KEY_OFF, 0, 0};
    static Key_TypeDef key2 = {KEY_OFF, 0, 0};
    DHT11_Data data;
    uint8_t ret;
    uint8_t led_on = 0, beep_on = 0;
    uint8_t color_idx = 0;
    uint32_t last_color_ms = 0;
    uint32_t last_read_ms = 0;

    SysTick_Init();
    USART1_Config();
    KEY_GPIO_Config();
    BEEP_GPIO_Config();
    RGB_GPIO_Config();
    RGB_TIM3_Config();
    DHT11_GPIO_Config();

    RGB_SetColor(0, 0, 0);   /* 灯灭 */
    BEEP_OFF();              /* 蜂鸣器停 */

    SendStr("\r\n================================\r\n");
    SendStr("  DHT11 + KEY1/KEY2 + LED/BEEP\r\n");
    SendStr("  USART1 115200 8-N-1\r\n");
    SendStr("================================\r\n");
    SendStr("K1(PA0): LED on/off   K2(PC13): BEEP on/off\r\n");

    Delay_ms(1000);          /* DHT11 上电稳定 */
    DHT11_LineCheck();       /* DATA 线自检 */

    last_read_ms = g_ms;

    while (1)
    {
        /* ---- K1：切换七彩灯 ---- */
        if (KEY_Scan(&key1, KEY_READ(KEY1_PORT, KEY1_PIN)))
        {
            led_on = !led_on;
            if (led_on)
            {
                color_idx = 0;
                last_color_ms = g_ms;
                RGB_SetColor(COLOR_TABLE[0][0], COLOR_TABLE[0][1], COLOR_TABLE[0][2]);
                SendStr("[KEY1] LED ON (8-color cycle)\r\n");
            }
            else
            {
                RGB_SetColor(0, 0, 0);
                SendStr("[KEY1] LED OFF\r\n");
            }
        }

        /* ---- K2：切换蜂鸣器 ---- */
        if (KEY_Scan(&key2, KEY_READ(KEY2_PORT, KEY2_PIN)))
        {
            beep_on = !beep_on;
            if (beep_on)
            {
                BEEP_ON();
                SendStr("[KEY2] BEEP ON\r\n");
            }
            else
            {
                BEEP_OFF();
                SendStr("[KEY2] BEEP OFF\r\n");
            }
        }

        /* ---- 彩灯换色 ---- */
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

        /* ---- 每 2 秒读一次温湿度 ---- */
        if ((g_ms - last_read_ms) >= READ_INTERVAL_MS)
        {
            last_read_ms = g_ms;
            ret = DHT11_Read(&data);
            if (ret == 0)
            {
                SendStr("Temperature: ");
                SendNum(data.temp_int);
                SendStr(".");
                SendNum(data.temp_dec);
                SendStr(" C\r\nHumidity:    ");
                SendNum(data.humidity_int);
                SendStr(".");
                SendNum(data.humidity_dec);
                SendStr(" %\r\n--------------------------------\r\n");
            }
            else if (ret == 1)
            {
                SendStr("[Error 1] no ACK low: check VCC/GND, DATA pin, sensor type\r\n");
            }
            else if (ret == 2)
            {
                SendStr("[Error 2] no ACK high: check wiring / pull-up\r\n");
            }
            else
            {
                SendStr("[Error 3] checksum: data disturbed, retry later\r\n");
            }
        }
    }
}

/*********************************************END OF FILE**********************/
