#include "stm32f10x.h"

/******************************************************************************
  * SysTick 精准 500ms 闪灯 + 串口命令 + DHT11 温湿度（野火 F103 指南者/STM32F103ZE）
  *
  * 【功能一】SysTick 精准定时闪灯（保留原功能）
  *   上电默认：板载 RGB 灯 亮500ms -> 灭500ms -> 亮500ms... 交替循环。
  *
  * 【功能二】串口命令（USART1 115200-8-N-1，保留原功能）
  *   1: 灯常亮   2: 灯灭   3: 蜂鸣器响   4: 蜂鸣器停
  *   0: 全部关闭   5: 恢复 500ms 闪烁   ?: 菜单
  *
  * 【功能三】DHT11 温湿度采集（新增）
  *   每 2 秒读取一次，串口打印教室温度/湿度。
 *   OUT(数据脚) 接 PE6（你标注的 "E6 / JP4"）；若读不到，把下方宏改成 PE4
 *   （野火板载温湿度接口的备选脚）。
  *
  * 【硬件】
  *   USART1: TX=PA9, RX=PA10（板载 USB 转串口）
  *   RGB 共阳低电平点亮：R=PB5, G=PB0, B=PB1
  *   蜂鸣器: PA8（高电平响）
  *   DHT11: VCC->3.3V, GND->GND, OUT(SDA)->PE6（用内部上拉，无需外接电阻）
  *
  * 【时基设计】SysTick 配置为 1us 自由运行，polling COUNTFLAG：
  *   - Delay_us/Delay_ms 供 DHT11 严格时序使用
  *   - Tick_1us 内累计 1000us -> g_ms，供 500ms 闪灯计时
  *   三者共用同一时基，互不干扰。
  ******************************************************************************/

/* ==================== 串口参数 ==================== */
#define USART1_BAUDRATE      115200
#define USART1_GPIO_CLK      RCC_APB2Periph_GPIOA
#define USART1_CLK           RCC_APB2Periph_USART1
#define USART1_TX_PIN        GPIO_Pin_9
#define USART1_RX_PIN        GPIO_Pin_10

/* ==================== DHT11 引脚（自动探测）==================== */
/* 上电后依次尝试下列引脚，哪个收到传感器应答就锁定用哪个。
 * 覆盖：PE6(板载温湿度口) / PE4(E4/JP4) / PB12(早期默认)。
 * 探测结果会打印到串口，一次烧录即可确定真实接线。 */
typedef struct
{
    GPIO_TypeDef       *port;
    uint32_t            clk;
    uint16_t            pin;
    const char         *name;
} DHT11_PinCfg;

static const DHT11_PinCfg DHT11_PINS[] = {
    { GPIOE, RCC_APB2Periph_GPIOE, GPIO_Pin_6,  "PE6" },
    { GPIOE, RCC_APB2Periph_GPIOE, GPIO_Pin_4,  "PE4" },
    { GPIOB, RCC_APB2Periph_GPIOB, GPIO_Pin_12, "PB12" }
};
#define DHT11_PIN_COUNT   (sizeof(DHT11_PINS) / sizeof(DHT11_PINS[0]))

/* 当前探测到的引脚索引，0 为默认探测起点 */
static uint8_t g_dht_pin_index = 0;

/* ==================== 板载 RGB 灯（共阳，低电平点亮）==================== */
#define LED_GPIO_PORT        GPIOB
#define LED_GPIO_CLK         RCC_APB2Periph_GPIOB
#define LED_R_PIN            GPIO_Pin_5
#define LED_G_PIN            GPIO_Pin_0
#define LED_B_PIN            GPIO_Pin_1
#define LED_ALL_PIN          (LED_R_PIN | LED_G_PIN | LED_B_PIN)
#define LED_ON()             GPIO_ResetBits(LED_GPIO_PORT, LED_ALL_PIN)
#define LED_OFF()            GPIO_SetBits(LED_GPIO_PORT, LED_ALL_PIN)

/* ==================== 蜂鸣器（PA8，高电平响）==================== */
#define BEEP_GPIO_PORT       GPIOA
#define BEEP_GPIO_CLK        RCC_APB2Periph_GPIOA
#define BEEP_PIN             GPIO_Pin_8
#define BEEP_ON()            GPIO_SetBits(BEEP_GPIO_PORT, BEEP_PIN)
#define BEEP_OFF()           GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_PIN)

/* ==================== 灯的工作模式 ==================== */
typedef enum
{
    LED_MODE_BLINK = 0,
    LED_MODE_ON,
    LED_MODE_OFF
} LedMode_TypeDef;
#define BLINK_HALF_PERIOD_MS   500

/* ==================== DHT11 数据结构 ==================== */
typedef struct
{
    uint8_t humidity_int, humidity_dec;
    uint8_t temp_int, temp_dec, check_sum;
    uint8_t raw[5];                 /* 原始5字节，调试用 */
} DHT11_Data;

/* 温湿度字节顺序：
 *   0 = 标准 DHT11（湿度在前）：b0/b1=湿度, b2/b3=温度
 *   1 = 交换（温度在前）：b0/b1=温度, b2/b3=湿度
 * 你反馈"湿度显示15"很像教室温度15度，故默认 1。
 * 若打印出来数值仍不对，把本宏改成 0 再编译烧录即可。 */
#define DHT11_SWAP_TEMP_HUMI    1

/* ==================== 全局状态 ==================== */
static volatile uint32_t g_us = 0;
static volatile uint32_t g_ms = 0;
static volatile uint8_t  g_rx_byte = 0;
static volatile uint8_t  g_rx_flag = 0;
static LedMode_TypeDef   g_led_mode   = LED_MODE_BLINK;
static uint8_t           g_led_on     = 0;
static uint32_t          g_blink_ms   = 0;
#define DHT11_READ_INTERVAL_MS  2000

/* ==================== SysTick：1us 自由运行时基 ==================== */
static void SysTick_Init(void)
{
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = (SystemCoreClock / 1000000) - 1;   /* 72MHz -> 1us */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/** @brief 推进 1us，并累计到 ms */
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

/* ==================== GPIO 初始化 ==================== */
static void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);
    g.GPIO_Pin   = LED_ALL_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &g);
    LED_OFF();
}

static void BEEP_GPIO_Config(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);
    g.GPIO_Pin   = BEEP_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &g);
    BEEP_OFF();
}

/* ==================== USART1 ==================== */
static void USART1_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(USART1_GPIO_CLK | USART1_CLK | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = USART1_TX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = USART1_RX_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = USART1_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t dat = (uint8_t)USART_ReceiveData(USART1);
        if ((dat != '\r') && (dat != '\n'))
        {
            g_rx_byte = dat;
            g_rx_flag = 1;
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

static void USART1_SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, ch);
}

static void USART1_SendString(const char *str)
{
    while (*str)
    {
        USART1_SendByte((uint8_t)(*str));
        str++;
    }
}

static void USART1_SendNumber(uint16_t num)
{
    char buf[8];
    uint8_t i = 0;
    if (num == 0) { USART1_SendByte('0'); return; }
    while (num > 0)
    {
        buf[i++] = (char)('0' + (num % 10));
        num /= 10;
    }
    while (i--)
    {
        USART1_SendByte((uint8_t)buf[i]);
    }
}

static void PrintMenu(void)
{
    USART1_SendString("\r\n=== 500ms LED + USART cmd + DHT11 ===\r\n");
    USART1_SendString("Baud 115200 8-N-1. Commands:\r\n");
    USART1_SendString("1: LED ON   2: LED OFF\r\n");
    USART1_SendString("3: BEEP ON  4: BEEP OFF\r\n");
    USART1_SendString("0: ALL OFF  5: LED 500ms blink  ?: menu\r\n");
}

/* ==================== DHT11 驱动 ==================== */
/* 通过当前探测到的引脚索引访问 GPIO */
#define DHT11_PORT()  (DHT11_PINS[g_dht_pin_index].port)
#define DHT11_CLK()   (DHT11_PINS[g_dht_pin_index].clk)
#define DHT11_PIN()   (DHT11_PINS[g_dht_pin_index].pin)
#define DHT11_LOW()   GPIO_ResetBits(DHT11_PORT(), DHT11_PIN())
#define DHT11_HIGH()  GPIO_SetBits(DHT11_PORT(), DHT11_PIN())
#define DHT11_READ()  GPIO_ReadInputDataBit(DHT11_PORT(), DHT11_PIN())

/** @brief output=1 推挽输出；output=0 上拉输入（内部上拉） */
static void DHT11_Mode(uint8_t output)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin   = DHT11_PIN();
    g.GPIO_Mode  = output ? GPIO_Mode_Out_PP : GPIO_Mode_IPU;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT(), &g);
}

static void DHT11_GPIO_Config(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE | RCC_APB2Periph_GPIOB, ENABLE);
    DHT11_Mode(1);       /* 以当前索引(默认0=PE6)初始化 */
    DHT11_HIGH();
}

/** @brief 探测当前引脚是否有 DHT11 应答（发起始信号后是否拉低）
  * @retval 1=有应答 0=无应答
  */
static uint8_t DHT11_ProbeCurrentPin(void)
{
    uint16_t t;
    DHT11_Mode(1);
    DHT11_LOW();
    Delay_ms(20);
    DHT11_HIGH();
    Delay_us(30);
    DHT11_Mode(0);                          /* 上拉输入 */

    t = 0;
    while (DHT11_READ() == 1) { if (++t > 200) return 0; Delay_us(1); }  /* 等应答低 */
    /* 收到低电平 -> 认为有传感器 */
    DHT11_Mode(1);
    DHT11_HIGH();
    return 1;
}

/** @brief 依次探测所有候选引脚，找到有应答的就锁定
  * @retval 1=找到 0=都没应答
  */
static uint8_t DHT11_AutoDetect(void)
{
    uint8_t i;
    for (i = 0; i < DHT11_PIN_COUNT; i++)
    {
        g_dht_pin_index = i;
        Delay_ms(50);                       /* 每个引脚探测前稍作稳定 */
        if (DHT11_ProbeCurrentPin())
        {
            return 1;                       /* 锁定在 i */
        }
    }
    g_dht_pin_index = 0;                    /* 没找到，回到默认 */
    return 0;
}

static uint8_t DHT11_ReadByte(void)
{
    uint8_t i, byte = 0;
    uint16_t t;
    for (i = 0; i < 8; i++)
    {
        t = 0;
        while (DHT11_READ() == 0) { if (++t > 200) break; Delay_us(1); }
        Delay_us(40);                       /* > 数据0的高电平时间(24us) */
        byte <<= 1;
        if (DHT11_READ() == 1) { byte |= 1; }
        t = 0;
        while (DHT11_READ() == 1) { if (++t > 200) break; Delay_us(1); }
    }
    return byte;
}

/** @retval 0=成功 1=无应答低 2=无应答高 3=校验失败 */
static uint8_t DHT11_Read(DHT11_Data *data)
{
    uint8_t buf[5], i;
    uint16_t t;

    DHT11_Mode(1);
    DHT11_LOW();
    Delay_ms(20);                           /* 起始信号拉低 20ms (18~30ms) */
    DHT11_HIGH();
    Delay_us(30);                           /* 释放总线 30us */
    DHT11_Mode(0);                          /* 上拉输入，等应答 */

    t = 0;
    while (DHT11_READ() == 1) { if (++t > 200) return 1; Delay_us(1); }  /* 应答低 ~83us */
    t = 0;
    while (DHT11_READ() == 0) { if (++t > 200) return 2; Delay_us(1); }  /* 应答高 ~87us */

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
    data->raw[0] = buf[0];
    data->raw[1] = buf[1];
    data->raw[2] = buf[2];
    data->raw[3] = buf[3];
    data->raw[4] = buf[4];

#if DHT11_SWAP_TEMP_HUMI
    /* 非标顺序：温度在前、湿度在后 */
    data->temp_int     = buf[0];
    data->temp_dec     = buf[1];
    data->humidity_int = buf[2];
    data->humidity_dec = buf[3];
#else
    /* 标准 DHT11：湿度在前、温度在后 */
    data->humidity_int = buf[0];
    data->humidity_dec = buf[1];
    data->temp_int     = buf[2];
    data->temp_dec     = buf[3];
#endif
    data->check_sum    = buf[4];
    return 0;
}

/* ==================== 灯状态切换 ==================== */
static void LED_WriteState(uint8_t on)
{
    g_led_on = on;
    if (on) { LED_ON(); }
    else    { LED_OFF(); }
}

/* ==================== 主函数 ==================== */
int main(void)
{
    DHT11_Data dht;
    uint8_t cmd, ret;
    uint32_t last_dht_ms;

    SysTick_Init();
    USART1_Config();
    LED_GPIO_Config();
    BEEP_GPIO_Config();
    DHT11_GPIO_Config();

    g_led_mode = LED_MODE_BLINK;
    g_blink_ms = g_ms;
    LED_WriteState(0);
    BEEP_OFF();

    PrintMenu();
    USART1_SendString("DHT11 auto-detect: PE6 / PE4 / PB12 ...\r\n");

    Delay_ms(2000);                         /* DHT11 上电需等 2s 稳定 */

    /* 自动探测传感器接在哪个引脚 */
    if (DHT11_AutoDetect())
    {
        USART1_SendString("[OK] DHT11 found on ");
        USART1_SendString((char *)DHT11_PINS[g_dht_pin_index].name);
        USART1_SendString("\r\n");
    }
    else
    {
        USART1_SendString("[Warn] DHT11 no answer on any pin.\r\n");
        USART1_SendString("       Check VCC=3.3V / GND / OUT wiring.\r\n");
    }
    last_dht_ms = g_ms;

    while (1)
    {
        Tick_1us();                         /* 推进 1us 时基（含 ms 进位） */

        /* ---- 自动模式：精准 500ms 亮灭交替 ---- */
        if ((g_led_mode == LED_MODE_BLINK) &&
            ((uint32_t)(g_ms - g_blink_ms) >= BLINK_HALF_PERIOD_MS))
        {
            g_blink_ms = g_ms;
            LED_WriteState(!g_led_on);
        }

        /* ---- 串口命令 ---- */
        if (g_rx_flag)
        {
            g_rx_flag = 0;
            cmd = g_rx_byte;
            switch (cmd)
            {
                case '1':
                    g_led_mode = LED_MODE_ON;
                    LED_WriteState(1);
                    USART1_SendString("LED ON\r\n");
                    break;
                case '2':
                    g_led_mode = LED_MODE_OFF;
                    LED_WriteState(0);
                    USART1_SendString("LED OFF\r\n");
                    break;
                case '3':
                    BEEP_ON();
                    USART1_SendString("BEEP ON\r\n");
                    break;
                case '4':
                    BEEP_OFF();
                    USART1_SendString("BEEP OFF\r\n");
                    break;
                case '0':
                    g_led_mode = LED_MODE_OFF;
                    LED_WriteState(0);
                    BEEP_OFF();
                    USART1_SendString("ALL OFF\r\n");
                    break;
                case '5':
                    g_led_mode = LED_MODE_BLINK;
                    g_blink_ms = g_ms;
                    LED_WriteState(0);
                    USART1_SendString("LED 500ms BLINK\r\n");
                    break;
                case '?':
                    PrintMenu();
                    break;
                default:
                    USART1_SendString("Unknown cmd\r\n");
                    break;
            }
        }

        /* ---- 每 2 秒读一次 DHT11，打印教室温湿度 ---- */
        if ((uint32_t)(g_ms - last_dht_ms) >= DHT11_READ_INTERVAL_MS)
        {
            last_dht_ms = g_ms;
            ret = DHT11_Read(&dht);
            if (ret == 0)
            {
                USART1_SendString("Classroom Temp: ");
                USART1_SendNumber(dht.temp_int);
                USART1_SendString(".");
                USART1_SendNumber(dht.temp_dec);
                USART1_SendString(" C\r\nClassroom Humi: ");
                USART1_SendNumber(dht.humidity_int);
                USART1_SendString(".");
                USART1_SendNumber(dht.humidity_dec);
                USART1_SendString(" %RH\r\n");
                USART1_SendString("[Raw] ");
                USART1_SendNumber(dht.raw[0]);
                USART1_SendString(",");
                USART1_SendNumber(dht.raw[1]);
                USART1_SendString(",");
                USART1_SendNumber(dht.raw[2]);
                USART1_SendString(",");
                USART1_SendNumber(dht.raw[3]);
                USART1_SendString(",");
                USART1_SendNumber(dht.raw[4]);
                USART1_SendString("\r\n------------------------\r\n");
            }
            else if (ret == 1)
            {
                USART1_SendString("[Err1] No ACK low on ");
                USART1_SendString((char *)DHT11_PINS[g_dht_pin_index].name);
                USART1_SendString(" -> re-detect next cycle\r\n");
                DHT11_AutoDetect();         /* 运行中再探测一次，自动适配插拔 */
            }
            else if (ret == 2)
            {
                USART1_SendString("[Err2] No ACK high -> check wiring/pull-up\r\n");
            }
            else
            {
                USART1_SendString("[Err3] Checksum error -> retry\r\n");
            }
        }
    }
}

/*********************************************END OF FILE**********************/
